//! Minimal AutoCAD R2000 (ASCII) DXF rewriting: parse the host's flat-pattern DXF text, route
//! the entities whose geometry matches a mark's contour to a named layer, and declare that layer
//! when the table has none.

use crate::geom;

const MARK_LAYER: &str = "3";

/// Routes every entity whose curve lies on one of `loops` (mm) to the layer `MARK_LAYER`.
/// `to_mm` converts the file's units to mm (1.0 for mm, 25.4 for inches). Returns the rewritten
/// text and the number of moved entities.
pub fn route_to_layer(text: &str, loops: &[Vec<[f64; 2]>], to_mm: f64) -> (String, usize) {
    if loops.is_empty() {
        return (text.to_string(), 0);
    }
    let mut lines: Vec<String> = text.lines().map(str::to_string).collect();
    let n = lines.len();
    let code = |i: usize| lines.get(i).map(|s| s.trim()).and_then(|s| s.parse::<i32>().ok());
    let val = |i: usize| lines.get(i).map(|s| s.trim());

    // Dense point sets for the mark loops, in file units: resampled ~every 0.05mm, plus the
    // original vertices, so that nothing on a contour is ever further than ~0.025mm away.
    let dense: Vec<Vec<[f64; 2]>> = loops
        .iter()
        .map(|l| {
            let per: f64 = l
                .iter()
                .zip(l.iter().cycle())
                .map(|(a, b)| geom::dist2(a, b) / to_mm)
                .sum();
            let count = (per / 0.05).ceil().clamp(512.0, 8192.0) as usize;
            let mut v: Vec<[f64; 2]> =
                geom::resample_closed(l, count).iter().map(|p| [p[0] / to_mm, p[1] / to_mm]).collect();
            v.extend(l.iter().map(|p| [p[0] / to_mm, p[1] / to_mm]));
            v
        })
        .collect();

    // Find the LAYER table (a `0 TABLE` record whose `2` value is `LAYER`): its declared layer
    // names and the line of its closing `ENDTAB`, where a new layer record is spliced in.
    let mut layer_names: Vec<String> = Vec::new();
    let mut layer_table_end: Option<usize> = None;
    let mut i = 0;
    while i + 1 < n {
        if code(i) == Some(0) && val(i + 1) == Some("TABLE") {
            // The table name is the record's `2` value.
            let mut j = i + 2;
            let mut table_name = None;
            while j + 1 < n && code(j) != Some(0) {
                if code(j) == Some(2) && table_name.is_none() {
                    table_name = val(j + 1);
                }
                j += 2;
            }
            if table_name == Some("LAYER") {
                let mut k = j;
                while k + 1 < n {
                    match (code(k), val(k + 1)) {
                        (Some(0), Some("LAYER")) => {
                            // The layer name is this entry's `2` value.
                            let mut m = k + 2;
                            while m + 1 < n && code(m) != Some(0) {
                                if code(m) == Some(2) {
                                    if let Some(name) = val(m + 1) {
                                        layer_names.push(name.to_string());
                                    }
                                    break;
                                }
                                m += 2;
                            }
                            k = m;
                        }
                        (Some(0), Some("ENDTAB")) => {
                            layer_table_end = Some(k + 1);
                            break;
                        }
                        _ => k += 2,
                    }
                }
                break;
            }
            i = j;
        } else {
            i += 2;
        }
    }

    // Entities: kind, its LAYER (code 8) value line, and its field lines.
    const ENTITY_KINDS: &[&str] = &[
        "LINE", "LWPOLYLINE", "CIRCLE", "ARC", "ELLIPSE", "SPLINE", "POINT", "TEXT", "MTEXT", "DIMENSION", "INSERT",
    ];
    struct Entity {
        kind: String,
        layer_line: usize,
        fields: Vec<(i32, usize)>,
    }
    let mut entities: Vec<Entity> = Vec::new();
    let mut in_entities = false;
    i = 0;
    while i + 1 < n {
        if code(i) == Some(0) {
            match val(i + 1) {
                Some("SECTION") => {
                    in_entities = i + 3 < n && code(i + 2) == Some(2) && val(i + 3) == Some("ENTITIES");
                }
                Some("ENDSEC") => in_entities = false,
                Some(kind) if in_entities && ENTITY_KINDS.contains(&kind) => {
                    // The layer's value line: the code-8 line plus one.
                    let layer_line = (i + 2..i + 400).find(|&k| k + 1 < n && code(k) == Some(8)).map(|k| k + 1).unwrap_or(i + 2);
                    let mut fields = Vec::new();
                    let mut k = i + 2;
                    // The record ends at the next `0 <known>` or `0 SECTION`/`ENDSEC`.
                    while k + 1 < n {
                        if code(k) == Some(0) {
                            let v = val(k + 1).unwrap_or("");
                            if v == "ENDSEC" || v == "SECTION" || (v != "0" && ENTITY_KINDS.contains(&v)) {
                                break;
                            }
                        }
                        if let (Some(c), Some(_v)) = (code(k), val(k + 1)) {
                            fields.push((c, k + 1));
                        }
                        k += 2;
                    }
                    entities.push(Entity { kind: kind.to_string(), layer_line, fields });
                    i = k;
                    continue;
                }
                _ => {}
            }
        }
        i += 2;
    }


    // Sample each routable entity into file-unit points.
    let mut moved = 0usize;
    for ent in entities.iter_mut() {
        let layer = field_val(&lines, &ent.fields, 8).unwrap_or_default();
        if !layer.starts_with("POCKET_") && layer != "0" {
            continue;
        }
        let samples: Vec<[f64; 2]> = match ent.kind.as_str() {
            "LINE" => {
                let a = f3v(&lines, &ent.fields, 10);
                let b = f3v(&lines, &ent.fields, 11);
                match (a, b) {
                    (Some(a), Some(b)) => vec![a, b],
                    _ => Vec::new(),
                }
            }
            "CIRCLE" => {
                let c = f3v(&lines, &ent.fields, 10);
                match c {
                    Some(c) => {
                        let r = numv(&lines, &ent.fields, 40, "0");
                        (0..64)
                            .map(|k| {
                                let a = k as f64 / 64.0 * std::f64::consts::TAU;
                                [c[0] + r * a.cos(), c[1] + r * a.sin()]
                            })
                            .collect()
                    }
                    None => Vec::new(),
                }
            }
            "ARC" => {
                let c = f3v(&lines, &ent.fields, 10);
                match c {
                    Some(c) => {
                        let r = numv(&lines, &ent.fields, 40, "0");
                        let a0 = numv(&lines, &ent.fields, 100, "0");
                        let mut a1 = numv(&lines, &ent.fields, 110, "360");
                        while a1 <= a0 {
                            a1 += 360.0;
                        }
                        let steps = ((a1 - a0) / 5.0).ceil() as usize;
                        (0..=steps.clamp(2, 128))
                            .map(|k| {
                                let a = (a0 + (a1 - a0) * k as f64 / steps as f64) * std::f64::consts::PI / 180.0;
                                [c[0] + r * a.cos(), c[1] + r * a.sin()]
                            })
                            .collect()
                    }
                    None => Vec::new(),
                }
            }
            "LWPOLYLINE" => lw_polyline_samples(&ent.fields, &lines),
            "ELLIPSE" => {
                let c = f3v(&lines, &ent.fields, 10);
                let maj_end = f3v(&lines, &ent.fields, 11);
                match (c, maj_end) {
                    (Some(c), Some(maj_end)) => {
                        let rx = geom::dist2(&c, &maj_end).max(1e-9);
                        let th = (maj_end[1] - c[1]).atan2(maj_end[0] - c[0]);
                        let q = numv(&lines, &ent.fields, 42, "1");
                        let t0 = numv(&lines, &ent.fields, 100, "0");
                        let mut t1 = numv(&lines, &ent.fields, 110, "6.283185307179586");
                        while t1 <= t0 {
                            t1 += std::f64::consts::TAU;
                        }
                        (0..=96)
                            .map(|k| {
                                let t = t0 + (t1 - t0) * k as f64 / 96.0;
                                let (ct, st) = (t.cos(), t.sin());
                                [
                                    c[0] + rx * ct * th.cos() - rx * q * st * th.sin(),
                                    c[1] + rx * ct * th.sin() + rx * q * st * th.cos(),
                                ]
                            })
                            .collect()
                    }
                    _ => Vec::new(),
                }
            }
            "SPLINE" => spline_samples(&ent.fields, &lines),
            _ => Vec::new(),
        };
        if samples.len() < 2 {
            continue;
        }
        // Which mark loop does the whole entity lie on?
        let mut best: Option<(usize, f64)> = None;
        let mut second: f64 = f64::INFINITY;
        for (li, loop_pts) in dense.iter().enumerate() {
            let dmax = samples
                .iter()
                .map(|s| geom::min_dist_to_polyline(s, loop_pts))
                .fold(0.0_f64, f64::max);
            match best {
                Some((_, b)) if dmax < b => {
                    second = b;
                    best = Some((li, dmax));
                }
                Some((_, b)) => second = second.min(b.min(dmax)),
                None => best = Some((li, dmax)),
            }
        }
        let Some((li, dmax)) = best else { continue };
        // `dmax` and `second` are in file units; the dense cloud is spaced ~0.05 file units, so an
        // on-contour sample is never further than ~0.025 from it.
        if dmax > 0.03 {
            continue;
        }
        if second != f64::INFINITY && second - dmax < 0.02 {
            continue; // ambiguous: sits on two mark contours
        }
        let _ = li;
        lines[ent.layer_line] = MARK_LAYER.to_string();
        moved += 1;
    }

    if !layer_names.iter().any(|l| l == MARK_LAYER) {
        if let Some(end) = layer_table_end {
            let entry = [
                "0", "LAYER", "2", MARK_LAYER, "70", "0", "62", "3", "6", "CONTINUOUS",
            ];
            lines.splice(end..end, entry.iter().map(|s| s.to_string()));
        }
    }
    (lines.join("\n"), moved)
}

fn field_val(lines: &[String], fields: &[(i32, usize)], c: i32) -> Option<String> {
    fields.iter().find(|(k, _)| *k == c).and_then(|(_, v)| lines.get(*v).map(|s| s.trim().to_string()))
}

fn f3v(lines: &[String], fields: &[(i32, usize)], c: i32) -> Option<[f64; 2]> {
    let x = field_val(lines, fields, c)?.parse::<f64>().ok()?;
    let y = field_val(lines, fields, c + 10)?.parse::<f64>().ok()?;
    Some([x, y])
}

fn numv(lines: &[String], fields: &[(i32, usize)], c: i32, default: &str) -> f64 {
    field_val(lines, fields, c).and_then(|s| s.parse::<f64>().ok()).unwrap_or_else(|| default.parse().unwrap_or(0.0))
}

fn lw_polyline_samples(fields: &[(i32, usize)], lines: &[String]) -> Vec<[f64; 2]> {
    let closed = fields
        .iter()
        .find(|(c, _)| *c == 70)
        .and_then(|(_, v)| lines[*v - 1].trim().parse::<i32>().ok())
        .map_or(false, |f| f & 1 != 0);
    // Vertices: consecutive (10, 20[, 42 bulge]) triples.
    let mut verts: Vec<(f64, f64, f64)> = Vec::new();
    let mut i = 0;
    let pairs: Vec<(i32, &str)> = fields.iter().map(|(c, v)| (*c, lines[*v - 1].trim())).collect();
    while i < pairs.len() {
        if pairs[i].0 == 10 {
            let x = pairs[i].1.parse().ok();
            if i + 1 < pairs.len() && pairs[i + 1].0 == 20 {
                let y = pairs[i + 1].1.parse().ok();
                if let (Some(x), Some(y)) = (x, y) {
                    let bulge = if i + 2 < pairs.len() && pairs[i + 2].0 == 42 {
                        pairs[i + 2].1.parse().unwrap_or(0.0)
                    } else {
                        0.0
                    };
                    verts.push((x, y, bulge));
                    i += if i + 2 < pairs.len() && pairs[i + 2].0 == 42 { 3 } else { 2 };
                    continue;
                }
            }
        }
        i += 1;
    }
    if verts.len() < 2 {
        return Vec::new();
    }
    let mut out: Vec<[f64; 2]> = Vec::new();
    let n = verts.len() + if closed { 1 } else { 0 };
    for k in 0..n {
        let (x0, y0, b) = verts[k % verts.len()];
        let (x1, y1, _) = verts[(k + 1) % verts.len()];
        if b.abs() < 1e-6 {
            out.push([x0, y0]);
            out.push([(x0 + x1) / 2.0, (y0 + y1) / 2.0]);
        } else {
            // The bulged arc from (x0, y0) to (x1, y1).
            let z0 = complex(x0, y0);
            let z1 = complex(x1, y1);
            let theta = 4.0 * b.atan();
            let e = complex(theta.cos(), theta.sin());
            let one = complex(1.0, 0.0);
            let c = (z0 - e * z1) / (one - e);
            let phi0 = (z0 - c).arg();
            let r = (z0 - c).abs();
            let steps = (theta.abs() / 0.09).ceil() as usize;
            for s in 0..=steps.clamp(2, 96) {
                let a = phi0 + theta * s as f64 / steps as f64;
                let p = c + r * complex(a.cos(), a.sin());
                out.push([p.re, p.im]);
            }
        }
    }
    out
}

#[derive(Clone, Copy)]
struct C {
    re: f64,
    im: f64,
}

fn complex(re: f64, im: f64) -> C {
    C { re, im }
}

impl C {
    fn add(self, o: C) -> C {
        complex(self.re + o.re, self.im + o.im)
    }
    fn sub(self, o: C) -> C {
        complex(self.re - o.re, self.im - o.im)
    }
    fn mul(self, o: C) -> C {
        complex(self.re * o.re - self.im * o.im, self.re * o.im + self.im * o.re)
    }
    fn scale(self, s: f64) -> C {
        complex(self.re * s, self.im * s)
    }
    fn abs(self) -> f64 {
        self.re.hypot(self.im)
    }
    fn arg(self) -> f64 {
        self.im.atan2(self.re)
    }
}

impl std::ops::Add for C {
    type Output = C;
    fn add(self, o: C) -> C {
        C::add(self, o)
    }
}
impl std::ops::Sub for C {
    type Output = C;
    fn sub(self, o: C) -> C {
        C::sub(self, o)
    }
}
impl std::ops::Mul for C {
    type Output = C;
    fn mul(self, o: C) -> C {
        C::mul(self, o)
    }
}
impl std::ops::Mul<f64> for C {
    type Output = C;
    fn mul(self, o: f64) -> C {
        C::scale(self, o)
    }
}
impl std::ops::Mul<C> for f64 {
    type Output = C;
    fn mul(self, o: C) -> C {
        o.scale(self)
    }
}
impl std::ops::Div for C {
    type Output = C;
    fn div(self, o: C) -> C {
        let d = o.re * o.re + o.im * o.im;
        complex((self.re * o.re + self.im * o.im) / d, (self.im * o.re - self.re * o.im) / d)
    }
}

/// A rational B-spline's samples: the fit points when the record has them, else the control
/// points' curve sampled over the clamped interior knot range.
fn spline_samples(fields: &[(i32, usize)], lines: &[String]) -> Vec<[f64; 2]> {
    let pairs: Vec<(i32, &str)> = fields.iter().map(|(c, v)| (*c, lines[*v - 1].trim())).collect();
    let get = |c: i32| pairs.iter().find(|(k, _)| *k == c).map(|(_, v)| *v);
    let degree = get(42).and_then(|s| s.parse::<i32>().ok()).unwrap_or(3).max(1) as usize;
    let n_knots = get(72).and_then(|s| s.parse::<i32>().ok()).unwrap_or(0) as usize;
    let n_ctrl = get(73).and_then(|s| s.parse::<i32>().ok()).unwrap_or(0) as usize;
    let n_weights = get(75).and_then(|s| s.parse::<i32>().ok()).unwrap_or(0) as usize;
    let n_fit = get(74).and_then(|s| s.parse::<i32>().ok()).unwrap_or(0) as usize;
    let mut knots: Vec<f64> = Vec::new();
    let mut ctrl: Vec<[f64; 2]> = Vec::new();
    let mut weights: Vec<f64> = Vec::new();
    let mut fit: Vec<[f64; 2]> = Vec::new();
    let mut i = 0;
    while i < pairs.len() {
        match pairs[i].0 {
            40 if knots.len() < n_knots => {
                if let Ok(v) = pairs[i].1.parse() {
                    knots.push(v);
                }
                i += 1;
            }
            10 if ctrl.len() < n_ctrl && i + 1 < pairs.len() && pairs[i + 1].0 == 20 => {
                let x: f64 = pairs[i].1.parse().unwrap_or(0.0);
                let y: f64 = pairs[i + 1].1.parse().unwrap_or(0.0);
                ctrl.push([x, y]);
                i += 2;
            }
            11 if fit.len() < n_fit && i + 1 < pairs.len() && pairs[i + 1].0 == 21 => {
                let x: f64 = pairs[i].1.parse().unwrap_or(0.0);
                let y: f64 = pairs[i + 1].1.parse().unwrap_or(0.0);
                fit.push([x, y]);
                i += 2;
            }
            43 if weights.len() < n_weights => {
                if let Ok(v) = pairs[i].1.parse() {
                    weights.push(v);
                }
                i += 1;
            }
            _ => i += 1,
        }
    }
    if fit.len() >= 2 {
        return fit;
    }
    if ctrl.len() < 2 || knots.len() < n_knots || n_knots < ctrl.len() + degree {
        return Vec::new();
    }
    if weights.is_empty() {
        weights = vec![1.0; ctrl.len()];
    }
    let u0 = knots[degree];
    let u1 = knots[n_knots - 1 - degree];
    let mut out = Vec::new();
    for k in 0..=128 {
        let t = u0 + (u1 - u0) * k as f64 / 128.0;
        if let Some(p) = bspline(ctrl.as_slice(), &knots, &weights, degree, t) {
            out.push(p);
        }
    }
    out
}

/// Rational B-spline evaluation at parameter `t` by the basis functions.
fn bspline(ctrl: &[[f64; 2]], knots: &[f64], weights: &[f64], p: usize, t: f64) -> Option<[f64; 2]> {
    let n = ctrl.len();
    if n == 0 {
        return None;
    }
    let u0 = knots[p];
    let un = knots[knots.len() - 1 - p];
    if t < u0 - 1e-12 || t > un + 1e-12 {
        return None;
    }
    let t = t.clamp(u0, un);
    let mut num = [0.0, 0.0];
    let mut wsum = 0.0;
    for i in 0..n {
        let b = basis(knots, p, i, t);
        if b.abs() > 1e-30 {
            num[0] += b * ctrl[i][0] * weights[i];
            num[1] += b * ctrl[i][1] * weights[i];
            wsum += b * weights[i];
        }
    }
    if wsum.abs() < 1e-30 {
        return None;
    }
    Some([num[0] / wsum, num[1] / wsum])
}

/// The degree-p B-spline basis function N_{i,p}(t) by Cox-de Boor, on the knot vector `knots`.
fn basis(knots: &[f64], p: usize, i: usize, t: f64) -> f64 {
    if p == 0 {
        return if t >= knots[i] && t < knots[i + 1] { 1.0 } else { 0.0 };
    }
    let mut v = 0.0;
    let d1 = knots[i + p] - knots[i];
    if d1 > 1e-30 {
        v += ((t - knots[i]) / d1) * basis(knots, p - 1, i, t);
    }
    let d2 = knots[i + p + 1] - knots[i + 1];
    if d2 > 1e-30 {
        v += ((knots[i + p + 1] - t) / d2) * basis(knots, p - 1, i + 1, t);
    }
    v
}
