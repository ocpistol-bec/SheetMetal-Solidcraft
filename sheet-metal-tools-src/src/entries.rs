//! The five ribbon entries: cut, corner-round, corner-chamfer, mark, export-marked-dxf.

use serde_json::{Value, json};

use crate::corners;
use crate::dxf;
use crate::geom;
use crate::reads::{self, Pick};
use crate::craft::plugin::types::{FieldFailure, PluginError};

const MARK_DEPTH_MM: f64 = 0.0254;

pub fn bad(field: &str, reason: impl ToString) -> PluginError {
    PluginError::InvalidInput(FieldFailure { field: field.into(), reason: reason.to_string() })
}

fn str_of(v: &Value, key: &str) -> Option<String> {
    v.get(key).and_then(|x| x.as_str()).map(str::to_string)
}

fn num_of(v: &Value, key: &str) -> Option<f64> {
    v.get(key).and_then(|x| x.as_f64())
}

// --------------------------------------------------------------------------- marks (storage)

#[derive(Clone, Debug)]
pub struct Mark {
    pub id: String,
    pub body: String,
    pub side: String,
    pub depth_mm: f64,
    /// The flat-coordinate outline (mm) as the sheet held it when the mark was cut.
    pub outline: Vec<[f64; 2]>,
    pub cutouts: Vec<Vec<[f64; 2]>>,
    pub feature: String,
}

fn load_marks() -> Result<Vec<Mark>, PluginError> {
    let v = reads::run("storage.get", &json!({}))?;
    let mut out = Vec::new();
    for m in v.get("document").and_then(|d| d.get("marks")).and_then(|x| x.as_array()).unwrap_or(&Vec::new()) {
        out.push(Mark {
            id: str_of(m, "id").unwrap_or_default(),
            body: str_of(m, "body").unwrap_or_default(),
            side: str_of(m, "side").unwrap_or_default(),
            depth_mm: num_of(m, "depth_mm").unwrap_or(MARK_DEPTH_MM),
            outline: m.get("outline").and_then(reads::ring).unwrap_or_default(),
            cutouts: m
                .get("cutouts")
                .and_then(|x| x.as_array())
                .map(|a| a.iter().filter_map(reads::ring).collect())
                .unwrap_or_default(),
            feature: str_of(m, "feature").unwrap_or_default(),
        });
    }
    Ok(out)
}

fn save_marks(marks: &[Mark]) -> Result<(), PluginError> {
    let arr: Vec<Value> = marks
        .iter()
        .map(|m| {
            json!({
                "id": m.id, "body": m.body, "side": m.side, "depth_mm": m.depth_mm,
                "outline": m.outline, "cutouts": m.cutouts, "feature": m.feature,
            })
        })
        .collect();
    reads::run("storage.patch", &json!({"patch": {"marks": arr}}))?;
    Ok(())
}

fn next_mark_id(marks: &[Mark]) -> String {
    let max_n = marks
        .iter()
        .filter_map(|m| m.id.strip_prefix('m').and_then(|s| s.parse::<usize>().ok()))
        .max()
        .unwrap_or(0);
    format!("m{}", max_n + 1)
}

// --------------------------------------------------------------------------- shared sheet-face lookup

struct SheetFace {
    index: usize,
    normal: [f64; 3],
    point: [f64; 3],
}

fn sketch_normal(sk: &reads::Sketch) -> [f64; 3] {
    geom::normalize3(&geom::cross3(&sk.world_x, &sk.world_y))
}

/// An interior point of the profile's outer loop (in the sketch plane): the midpoint of its
/// longest edge, offset to the edge's interior side.
fn interior_point_2d(outer: &[[f64; 2]]) -> [f64; 2] {
    if outer.len() < 3 {
        return [0.0; 2];
    }
    let ccw = geom::signed_area2(outer) > 0.0;
    let mut best = 0usize;
    let mut best_len = -1.0f64;
    for i in 0..outer.len() {
        let l = geom::dist2(&outer[i], &outer[(i + 1) % outer.len()]);
        if l > best_len {
            best_len = l;
            best = i;
        }
    }
    let a = outer[best];
    let b = outer[(best + 1) % outer.len()];
    let mid = [(a[0] + b[0]) / 2.0, (a[1] + b[1]) / 2.0];
    let d = geom::sub2(&b, &a);
    let l = best_len.max(1e-9);
    // Right of the edge direction; the interior is left for a CCW loop.
    let dir = [d[1] / l, -d[0] / l];
    let side = if ccw { 1.0 } else { -1.0 };
    [mid[0] + side * dir[0] * l * 0.02, mid[1] + side * dir[1] * l * 0.02]
}

/// The sheet panel face the profile's sketch lies on: a planar wide face (one of a panel's two
/// faces, one thickness apart) coplanar with the sketch, with the profile's interior point on it.
fn face_for_profile(body: &str, sk: &reads::Sketch, prof: &reads::SketchProfile) -> Result<SheetFace, PluginError> {
    let faces = reads::faces(body)?;
    let flat = reads::flat_pattern(Some(body))?;
    let wide = corners::wide_face_indexes(&faces, flat.thickness);
    let n_sk = sketch_normal(sk);
    let candidates: Vec<&reads::Face> = faces
        .iter()
        .filter(|f| f.normal.is_some() && wide.contains(&f.index) && geom::dot3(&n_sk, f.normal.as_ref().unwrap()).abs() > 0.9999)
        .collect();
    if candidates.is_empty() {
        return Err(bad(
            "profiles",
            "the profile's sketch plane is not on one of the sheet's faces: sketch it on the face you want to work on",
        ));
    }
    // The sketch plane lies exactly on one of these faces; pick the coplanar one. A notch profile
    // may straddle the sheet edge, so its interior point is not a reliable probe — coplanarity is.
    let coplanar: Vec<&reads::Face> = candidates
        .iter()
        .filter(|f| {
            let n = f.normal.unwrap();
            geom::dot3(&geom::sub3(&sk.world_origin, &f.point), &n).abs() <= 1e-3
        })
        .copied()
        .collect();
    let face = if coplanar.len() == 1 {
        coplanar[0]
    } else if coplanar.len() > 1 {
        // Several coplanar panel faces: the profile sits on the one containing its interior.
        let interior = reads::lift(sk, interior_point_2d(&prof.outer));
        let cls = reads::classify(body, None, &[interior])
            .map_err(|_| bad("profiles", "the profile probe could not classify the model"))?;
        let Some(c) = cls.first() else {
            return Err(bad("profiles", "a classify reply is missing"));
        };
        let Some(face_name) = c.face.as_deref() else {
            return Err(bad("profiles", "the profile touches the sheet's outline: it must lie strictly inside a face"));
        };
        coplanar.iter().find(|f| f.name.as_deref() == Some(face_name)).copied()
            .ok_or_else(|| bad("profiles", "the profile's face is not a sheet panel face: pick the broad face, not a rim"))?
    } else {
        return Err(bad("profiles", "the profile is not on the sheet's surface: its sketch plane misses every sheet face"));
    };
    Ok(SheetFace { index: face.index, normal: face.normal.unwrap(), point: face.point })
}

/// The face's boundary loops in 3D (the outline first, then each hole on that face).
fn face_boundary(body: &str, face_index: usize, faces: &[reads::Face]) -> Result<Vec<Vec<[f64; 3]>>, PluginError> {
    let edges = reads::edges(body, faces)?;
    // Each boundary edge as its two endpoints.
    let segs: Vec<([f64; 3], [f64; 3])> = edges
        .iter()
        .filter(|e| e.faces.len() == 2 && e.faces.contains(&face_index))
        .filter_map(|e| {
            let a = e.start?;
            let b = e.end?;
            Some((a, b))
        })
        .collect();
    const EPS: f64 = 1e-6;
    let same = |a: &[f64; 3], b: &[f64; 3]| geom::dist3(a, b) <= EPS;
    let mut loops: Vec<Vec<[f64; 3]>> = Vec::new();
    let mut used = vec![false; segs.len()];
    for i in 0..segs.len() {
        if used[i] {
            continue;
        }
        used[i] = true;
        let start = segs[i].0;
        let mut loop_pts: Vec<[f64; 3]> = vec![segs[i].0, segs[i].1];
        let mut cur = segs[i].1;
        loop {
            let mut found: Option<usize> = None;
            for j in 0..segs.len() {
                if !used[j] && (same(&segs[j].0, &cur) || same(&segs[j].1, &cur)) {
                    found = Some(j);
                    break;
                }
            }
            let Some(j) = found else {
                break;
            };
            used[j] = true;
            let next = if same(&segs[j].0, &cur) { segs[j].1 } else { segs[j].0 };
            if same(&next, &start) {
                loop_pts.push(next);
                break;
            }
            loop_pts.push(next);
            cur = next;
        }
        if loop_pts.len() >= 4 && same(&loop_pts[0], loop_pts.last().unwrap()) {
            loop_pts.pop();
            loops.push(loop_pts);
        }
    }
    // Largest loop first: it is the outline.
    loops.sort_by(|a, b| b.len().cmp(&a.len()));
    if loops.is_empty() {
        return Err(bad("profiles", "the face has no readable boundary"));
    }
    Ok(loops)
}

/// Whether the world point `w` lies strictly in the face material described by `loops`
/// (outline first, holes after), projected on the sketch plane, with a `margin` clearance from
/// every boundary.
fn in_face_material(w: &[f64; 3], sk: &reads::Sketch, loops: &[Vec<[f64; 3]>], margin: f64) -> bool {
    let rel = geom::sub3(w, &sk.world_origin);
    let p2 = [geom::dot3(&rel, &sk.world_x), geom::dot3(&rel, &sk.world_y)];
    let loop2 = |lp: &Vec<[f64; 3]>| {
        lp.iter()
            .map(|q| {
                let r = geom::sub3(q, &sk.world_origin);
                [geom::dot3(&r, &sk.world_x), geom::dot3(&r, &sk.world_y)]
            })
            .collect::<Vec<_>>()
    };
    if !geom::point_in_poly(&p2, &loop2(&loops[0])) || geom::dist_to_poly_boundary(&p2, &loop2(&loops[0])) <= margin {
        return false;
    }
    for hole in loops.iter().skip(1) {
        let h = loop2(hole);
        if geom::point_in_poly(&p2, &h) || geom::dist_to_poly_boundary(&p2, &h) <= margin {
            return false;
        }
    }
    true
}

// --------------------------------------------------------------------------- cut

/// Cuts one or more closed profiles through the sheet's thickness, perpendicular to the
/// sketch's plane. One `solid.extrude` (operation cut) = one undo step.
pub fn cut(params: &Value) -> Result<Value, PluginError> {
    let profiles = reads::parse_picks(&params["profiles"], "profiles", &["profile"])?;
    let bodies = reads::parse_picks(&params["body"], "body", &["body"])?;
    let body = match bodies.as_slice() {
        [Pick::Body(b)] => b.clone(),
        _ => return Err(bad("body", "pick exactly one sheet body")),
    };
    let sk_ids: Vec<u64> = profiles
        .iter()
        .map(|p| match p {
            Pick::Profile { sketch, .. } => *sketch,
            _ => u64::MAX,
        })
        .collect();
    if sk_ids.is_empty() || sk_ids.len() != profiles.len() || !sk_ids.iter().all(|s| *s == sk_ids[0]) {
        return Err(bad("profiles", "the profiles must come from one sketch on the sheet face"));
    }
    let sk_id = sk_ids[0];
    let sk = reads::sketch(sk_id)?;
    let indices: Vec<usize> = profiles
        .iter()
        .map(|p| match p {
            Pick::Profile { index, .. } => *index,
            _ => usize::MAX,
        })
        .collect();
    if !indices.iter().all(|i| sk.profiles.iter().any(|p| p.index == *i)) {
        return Err(bad("profiles", "a picked profile is not in its sketch anymore"));
    }
    let t_sheet = reads::flat_pattern(Some(&body))? .thickness;
    let t = num_of(params, "thickness").unwrap_or(t_sheet);
    if !(0.0 < t && t <= t_sheet + 1e-6) {
        return Err(bad(
            "thickness",
            format!("the cut goes through the sheet's {t_sheet} mm thickness: the depth must be at most that"),
        ));
    }
    let first = &sk.profiles.iter().find(|p| p.index == indices[0]).ok_or_else(|| bad("profiles", "a picked profile is not in its sketch"))?;
    let face = face_for_profile(&body, &sk, first)?;
    let direction = if geom::dot3(&sketch_normal(&sk), &face.normal) > 0.0 {
        "negative"
    } else {
        "positive"
    };
    let reply = reads::run(
        "solid.extrude",
        &json!({
            "sketch": sk_id,
            "profiles": indices,
            "operation": "cut",
            "distance": t,
            "direction": direction,
            "targets": [body.as_str()],
            "name": "Cut",
        }),
    )?;
    Ok(json!({
        "feature": num_of(&reply, "feature"),
        "name": str_of(&reply, "name"),
        "body": body,
        "through_mm": t,
        "sheet_thickness_mm": t_sheet,
    }))
}

// --------------------------------------------------------------------------- corners

pub fn corner(params: &Value, chamfer: bool) -> Result<Value, PluginError> {
    let picks = reads::parse_picks(&params["corners"], "corners", &["edge"])?;
    let mut body: Option<&str> = None;
    for p in &picks {
        match p {
            Pick::Edge { body: b, .. } => match body {
                None => body = Some(b),
                Some(x) if x == b => {}
                _ => return Err(bad("corners", "the corners must be on one body")),
            },
            _ => return Err(bad("corners", "every corner must be an edge pick")),
        }
    }
    let body = body.ok_or_else(|| bad("corners", "no corners picked"))?;
    let amount = num_of(params, if chamfer { "setback" } else { "radius" })
        .ok_or_else(|| bad(if chamfer { "setback" } else { "radius" }, "must be a number"))?;
    if !(amount > 0.0) {
        return Err(bad(if chamfer { "setback" } else { "radius" }, "must be a positive length in mm"));
    }
    let flat = reads::flat_pattern(Some(body))?;
    let faces = reads::faces(body)?;
    let edges = reads::edges(body, &faces)?;
    let pick_refs: Vec<(usize, [f64; 3])> = picks
        .iter()
        .map(|p| match p {
            Pick::Edge { index, point, .. } => (*index, *point),
            _ => unreachable!(),
        })
        .collect();
    let (corners, rejects) = corners::classify(body, &flat, &faces, &edges, &pick_refs)?;
    if !rejects.is_empty() {
        return Err(bad("corners", rejects.join("; ")));
    }
    if corners.is_empty() {
        return Err(bad("corners", "no corner survived the checks"));
    }
    let pts: Vec<[f64; 3]> = corners.iter().map(|c| c.point).collect();
    let (cmd, name, key) = if chamfer {
        ("solid.chamfer", "Corner Chamfer", "distance")
    } else {
        ("solid.fillet", "Corner Round", "radius")
    };
    let reply = reads::run(cmd, &json!({ "edges": pts, key: amount, "body": body, "name": name }))?;
    Ok(json!({
        "feature": num_of(&reply, "feature"),
        "name": str_of(&reply, "name"),
        "body": body,
        "kind": if chamfer { "chamfer" } else { "round" },
        "corners": corners.len(),
    }))
}

// --------------------------------------------------------------------------- mark

pub fn mark(params: &Value) -> Result<Value, PluginError> {
    let picks = reads::parse_picks(&params["profiles"], "profiles", &["profile"])?;
    let [prof] = picks.as_slice() else {
        return Err(bad("profiles", "pick exactly one closed profile"));
    };
    let Pick::Profile { sketch: sk_id, index } = prof else {
        return Err(bad("profiles", "a profile pick is needed"));
    };
    let depth = num_of(params, "depth").unwrap_or(MARK_DEPTH_MM);
    if (depth - MARK_DEPTH_MM).abs() > 1e-9 {
        return Err(bad("depth", "the mark is a fixed 0.0254 mm (0.001 in) recess"));
    }
    let sk = reads::sketch(*sk_id)?;
    let prof = sk
        .profiles
        .iter()
        .find(|p| p.index == *index)
        .ok_or_else(|| bad("profiles", "the picked profile is not in its sketch"))?;
    let bodies = body_names()?;
    let mut found: Option<(String, SheetFace, reads::Flat)> = None;
    for b in &bodies {
        let faces = match reads::faces(b) {
            Ok(f) => f,
            Err(e) => return Err(e),
        };
        let flat = match reads::flat_pattern(Some(b)) {
            Ok(f) => f,
            Err(_) => continue, // not a sheet metal body
        };
        let wide = corners::wide_face_indexes(&faces, flat.thickness);
        let n_sk = sketch_normal(&sk);
        // The sketch plane lies on exactly one panel face: the wide face coplanar with it.
        let on_plane: Vec<&reads::Face> = faces
            .iter()
            .filter(|f| {
                let Some(n) = f.normal else { return false };
                wide.contains(&f.index)
                    && geom::dot3(&n_sk, &n).abs() > 0.9999
                    && geom::dot3(&geom::sub3(&sk.world_origin, &f.point), &n).abs() <= 1e-3
            })
            .collect();
        let [f] = on_plane.as_slice() else {
            continue;
        };
        found = Some((b.clone(), SheetFace { index: f.index, normal: f.normal.unwrap(), point: f.point }, flat));
        break;
    }
    let Some((body, face, flat)) = found else {
        return Err(bad("profiles", "the profile is not on a sheet metal face: sketch it on the broad face of a sheet panel"));
    };
    if flat.thickness <= MARK_DEPTH_MM + 1e-6 {
        return Err(bad("profiles", format!("the sheet is {} mm thick: a 0.001 in mark would break through", flat.thickness)));
    }
    let faces = reads::faces(&body)?;
    let boundary = face_boundary(&body, face.index, &faces)?;
    for loop2d in std::iter::once(&prof.outer).chain(prof.holes.iter()) {
        for pt in loop2d {
            let w = reads::lift(&sk, *pt);
            if !in_face_material(&w, &sk, &boundary, 1e-3) {
                return Err(bad("profiles", "the profile crosses the sheet boundary: it must lie strictly inside the face"));
            }
        }
    }
    let direction = if geom::dot3(&sketch_normal(&sk), &face.normal) > 0.0 {
        "negative"
    } else {
        "positive"
    };
    let before: Vec<Vec<[f64; 2]>> = flat.pockets.iter().map(|p| p.outline.clone()).collect();
    let reply = reads::run(
        "solid.extrude",
        &json!({
            "sketch": sk_id,
            "profiles": [prof.index],
            "operation": "cut",
            "distance": depth,
            "direction": direction,
            "targets": [body.as_str()],
            "name": "SheetMetalMark",
        }),
    )?;
    let after = reads::flat_pattern(Some(&body))?;
    let new_pocket = after
        .pockets
        .iter()
        .find(|p| (p.depth_mm - MARK_DEPTH_MM).abs() <= 0.005
            && !before.iter().any(|b| geom::loop_shape_distance(b, &p.outline, 64) <= 0.0005))
        .ok_or_else(|| bad("profiles", "the recess did not show up in the flat pattern: the sheet refused the mark"))?;
    let marks = load_marks()?;
    let id = next_mark_id(&marks);
    let mut marks = marks;
    marks.push(Mark {
        id: id.clone(),
        body: body.clone(),
        side: new_pocket.side.clone(),
        depth_mm: MARK_DEPTH_MM,
        outline: new_pocket.outline.clone(),
        cutouts: new_pocket.cutouts.clone(),
        feature: str_of(&reply, "name").unwrap_or_else(|| "SheetMetalMark".into()),
    });
    save_marks(&marks)?;
    Ok(json!({
        "feature": num_of(&reply, "feature"),
        "name": str_of(&reply, "name"),
        "mark": id,
        "body": body,
        "side": new_pocket.side,
        "depth_mm": MARK_DEPTH_MM,
    }))
}

pub fn body_names() -> Result<Vec<String>, PluginError> {
    let v = reads::run("model.body_features", &json!({}))?;
    let mut out = Vec::new();
    if let Some(a) = v.get("bodies").and_then(|x| x.as_array()) {
        for b in a {
            if let Some(n) = b.get("body").and_then(|x| x.as_str()) {
                out.push(n.to_string());
            }
        }
    }
    Ok(out)
}

// --------------------------------------------------------------------------- export-marked-dxf

pub fn export_marked_dxf(params: &Value) -> Result<Value, PluginError> {
    let units = str_of(params, "units").unwrap_or_else(|| "mm".into());
    let curves = str_of(params, "curves").unwrap_or_else(|| "exact".into());
    let body_want = str_of(params, "body").unwrap_or_default();
    let file = str_of(params, "file").unwrap_or_else(|| "flat-marked.dxf".into());
    if units != "mm" && units != "inches" {
        return Err(bad("units", "`units` must be mm or inches"));
    }
    if curves != "exact" && curves != "arcs" {
        return Err(bad("curves", "`curves` must be exact or arcs"));
    }
    validate_file_name(&file)?;
    let marks = load_marks()?;
    let default_body = reads::flat_pattern(None)?;
    let (export_body, flat) = if body_want.is_empty() {
        (default_body.body.clone(), default_body)
    } else {
        let f = reads::flat_pattern(Some(&body_want))?;
        (body_want.clone(), f)
    };
    let scale = if units == "inches" { 1.0 / 25.4 } else { 1.0 };
    // Match each mark of this body to its current pocket: the exact stored flat outline first,
    // then a congruent one (the flat moves when parameters or bends change).
    let candidates: Vec<usize> = flat
        .pockets
        .iter()
        .enumerate()
        .filter(|(_, p)| (p.depth_mm - MARK_DEPTH_MM).abs() <= 0.002)
        .map(|(i, _)| i)
        .collect();
    let mut used = vec![false; flat.pockets.len()];
    let mut matched: Vec<&reads::Pocket> = Vec::new();
    let mut missing: Vec<String> = Vec::new();
    for m in marks.iter().filter(|m| m.body == export_body) {
        let pick = candidates.iter().copied().find(|&i| !used[i] && geom::loop_shape_distance(&m.outline, &flat.pockets[i].outline, 64) <= 0.001)
            .or_else(|| {
                candidates
                    .iter()
                    .copied()
                    .filter(|&i| !used[i])
                    .map(|i| (geom::loop_shape_distance(&m.outline, &flat.pockets[i].outline, 64), i))
                    .filter(|(d, _)| *d <= 0.003)
                    .min_by(|a, b| a.0.partial_cmp(&b.0).unwrap_or(std::cmp::Ordering::Equal))
                    .map(|(_, i)| i)
            });
        if let Some(i) = pick {
            used[i] = true;
            matched.push(&flat.pockets[i]);
        } else {
            missing.push(m.id.clone());
        }
    }
    let mut target_loops: Vec<Vec<[f64; 2]>> = Vec::new();
    for p in &matched {
        target_loops.push(p.outline.clone());
        for c in &p.cutouts {
            target_loops.push(c.clone());
        }
    }
    let mut args = json!({"units": units, "curves": curves});
    if !body_want.is_empty() {
        args["body"] = json!(body_want);
    }
    let reply = reads::run("sheet.export_dxf", &args)?;
    let text = match reply.get("dxf").and_then(|d| d.as_str()) {
        Some(t) => t.to_string(),
        None => return Err(bad("sheet.export_dxf", "the host returned no DXF text")),
    };
    let (text, moved) = dxf::route_to_layer(&text, &target_loops, scale);
    crate::craft::plugin::files::write_file("exports", &file, text.as_bytes())?;
    Ok(json!({
        "file": format!("grant:exports/{file}"),
        "body": export_body,
        "marks_matched": matched.len(),
        "marks_missing": missing,
        "entities_moved": moved,
    }))
}

fn validate_file_name(file: &str) -> Result<(), PluginError> {
    if file.is_empty() || file.len() > 255 {
        return Err(bad("file", "the file name must be 1–255 characters"));
    }
    if file.contains('/') || file.starts_with('.') || file == ".." {
        return Err(bad("file", "one flat file name: no slashes or leading dot"));
    }
    if !file.chars().all(|c| c.is_alphanumeric() || "-_.".contains(c)) {
        return Err(bad("file", "the file name may use letters, digits, dashes, dots and underscores"));
    }
    Ok(())
}

// --------------------------------------------------------------------------- dialog hooks

/// The cut dialog's Thickness field: show the sheet's thickness, locked. The hook runs as a read
/// entry, so only read commands may be used here: the thickness is the minimum separation of a
/// planar face's antiparallel partner — a sheet panel's two broad faces.
pub fn cut_hook(values: &Value) -> Value {
    let body = values
        .get("body")
        .and_then(|x| x.as_array())
        .and_then(|a| a.first())
        .and_then(|x| x.get("name"))
        .and_then(|x| x.as_str())
        .map(str::to_string);
    let t = body
        .as_ref()
        .and_then(|b| reads::faces(b).ok())
        .and_then(|faces| thickness_from_faces(&faces))
        .unwrap_or(1.0);
    json!({"fields": {"thickness": {"default": t, "enabled": false}}})
}

fn thickness_from_faces(faces: &[reads::Face]) -> Option<f64> {
    let mut best = f64::INFINITY;
    for f in faces {
        let Some(n) = f.normal else { continue };
        for g in faces {
            if g.index == f.index {
                continue;
            }
            let Some(m) = g.normal else { continue };
            if geom::dot3(&n, &m) < -0.9999 {
                let d = geom::dot3(&geom::sub3(&f.point, &g.point), &n);
                if (1e-3..).contains(&d) && d < best {
                    best = d;
                }
            }
        }
    }
    (best != f64::INFINITY).then_some(best)
}

pub fn mark_hook(_values: &Value) -> Value {
    json!({"fields": {"depth": {"default": MARK_DEPTH_MM, "enabled": false}}})
}
