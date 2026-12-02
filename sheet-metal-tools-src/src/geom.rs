//! Shared 2D/3D helpers: vectors, sampling, loop canonicalisation and similarity matching.

pub fn v2(x: f64, y: f64) -> [f64; 2] {
    [x, y]
}

pub fn add2(a: &[f64; 2], b: &[f64; 2]) -> [f64; 2] {
    [a[0] + b[0], a[1] + b[1]]
}

pub fn sub2(a: &[f64; 2], b: &[f64; 2]) -> [f64; 2] {
    [a[0] - b[0], a[1] - b[1]]
}

pub fn scale2(a: &[f64; 2], s: f64) -> [f64; 2] {
    [a[0] * s, a[1] * s]
}

pub fn len2(a: &[f64; 2]) -> f64 {
    (a[0] * a[0] + a[1] * a[1]).sqrt()
}

pub fn dist2(a: &[f64; 2], b: &[f64; 2]) -> f64 {
    len2(&sub2(a, b))
}

pub fn add3(a: &[f64; 3], b: &[f64; 3]) -> [f64; 3] {
    [a[0] + b[0], a[1] + b[1], a[2] + b[2]]
}

pub fn sub3(a: &[f64; 3], b: &[f64; 3]) -> [f64; 3] {
    [a[0] - b[0], a[1] - b[1], a[2] - b[2]]
}

pub fn scale3(a: &[f64; 3], s: f64) -> [f64; 3] {
    [a[0] * s, a[1] * s, a[2] * s]
}

pub fn dot3(a: &[f64; 3], b: &[f64; 3]) -> f64 {
    a[0] * b[0] + a[1] * b[1] + a[2] * b[2]
}

pub fn cross3(a: &[f64; 3], b: &[f64; 3]) -> [f64; 3] {
    [a[1] * b[2] - a[2] * b[1], a[2] * b[0] - a[0] * b[2], a[0] * b[1] - a[1] * b[0]]
}

pub fn len3(a: &[f64; 3]) -> f64 {
    (dot3(a, a)).sqrt()
}

pub fn dist3(a: &[f64; 3], b: &[f64; 3]) -> f64 {
    len3(&sub3(a, b))
}

pub fn normalize3(a: &[f64; 3]) -> [f64; 3] {
    let l = len3(a);
    if l == 0.0 {
        [0.0, 0.0, 1.0]
    } else {
        scale3(a, 1.0 / l)
    }
}

/// The signed area of a 2D polygon (positive when counter-clockwise).
pub fn signed_area2(poly: &[[f64; 2]]) -> f64 {
    let mut a = 0.0;
    for i in 0..poly.len() {
        let p = &poly[i];
        let q = &poly[(i + 1) % poly.len()];
        a += p[0] * q[1] - q[0] * p[1];
    }
    a * 0.5
}

/// Whether `p` is strictly inside the polygon (winding test; `on` counts as not inside).
pub fn point_in_poly(p: &[f64; 2], poly: &[[f64; 2]]) -> bool {
    let mut inside = false;
    let n = poly.len();
    if n < 3 {
        return false;
    }
    let mut j = n - 1;
    for i in 0..n {
        let a = &poly[i];
        let b = &poly[j];
        let crosses = (a[1] > p[1]) != (b[1] > p[1]);
        let x_at = (b[0] - a[0]) * (p[1] - a[1]) / (b[1] - a[1]) + a[0];
        if crosses && p[0] < x_at {
            inside = !inside;
        }
        j = i;
    }
    inside
}

/// The distance from `p` to the polygon's boundary, 0.0 when on a segment.
pub fn dist_to_poly_boundary(p: &[f64; 2], poly: &[[f64; 2]]) -> f64 {
    let mut best = f64::INFINITY;
    let n = poly.len();
    for i in 0..n {
        let a = &poly[i];
        let b = &poly[(i + 1) % n];
        let ab = sub2(b, a);
        let l2 = dot3(&[ab[0], ab[1], 0.0], &[ab[0], ab[1], 0.0]);
        let t = if l2 == 0.0 { 0.0 } else { ((p[0] - a[0]) * ab[0] + (p[1] - a[1]) * ab[1]) / l2 }.clamp(0.0, 1.0);
        let q = [a[0] + t * ab[0], a[1] + t * ab[1]];
        best = best.min(dist2(p, &q));
    }
    best
}

/// Resamples the closed polyline `pts` to `n` evenly spaced points (arc-length parameterised).
pub fn resample_closed(pts: &[[f64; 2]], n: usize) -> Vec<[f64; 2]> {
    if pts.is_empty() {
        return Vec::new();
    }
    if pts.len() == 1 {
        return vec![pts[0]];
    }
    let total: f64 = (0..pts.len()).map(|i| dist2(&pts[i], &pts[(i + 1) % pts.len()])).sum();
    if total == 0.0 {
        return vec![pts[0]];
    }
    let step = total / n as f64;
    let mut out = Vec::with_capacity(n);
    let mut acc = 0.0;
    let mut i = 0usize;
    for k in 0..n {
        let target = ((k as f64 + 0.5) * step).rem_euclid(total);
        while acc + dist2(&pts[i], &pts[(i + 1) % pts.len()]) < target {
            acc += dist2(&pts[i], &pts[(i + 1) % pts.len()]);
            i = (i + 1) % pts.len();
        }
        let rem = target - acc;
        let ab = sub2(&pts[(i + 1) % pts.len()], &pts[i]);
        let l = dist2(&pts[i], &pts[(i + 1) % pts.len()]);
        let t = if l == 0.0 { 0.0 } else { rem / l };
        out.push([pts[i][0] + t * ab[0], pts[i][1] + t * ab[1]]);
    }
    out
}

/// Centroid of the points.
pub fn centroid(pts: &[[f64; 2]]) -> [f64; 2] {
    let n = pts.len().max(1) as f64;
    let mut c = [0.0, 0.0];
    for p in pts {
        c = add2(&c, &scale2(p, 1.0 / n));
    }
    c
}

/// The distance from `p` to the polyline `poly`'s segments (treated as open or closed by the
/// caller: the last-to-first segment is included when the point set is a loop).
pub fn min_dist_to_polyline(p: &[f64; 2], poly: &[[f64; 2]]) -> f64 {
    let mut best = f64::INFINITY;
    let n = poly.len();
    if n == 0 {
        return best;
    }
    if n == 1 {
        return dist2(p, &poly[0]);
    }
    for i in 0..n {
        let a = &poly[i];
        let b = &poly[(i + 1) % n];
        let ab = sub2(b, a);
        let l2 = ab[0] * ab[0] + ab[1] * ab[1];
        let t = if l2 == 0.0 {
            0.0
        } else {
            ((p[0] - a[0]) * ab[0] + (p[1] - a[1]) * ab[1]) / l2
        }
        .clamp(0.0, 1.0);
        let q = [a[0] + t * ab[0], a[1] + t * ab[1]];
        best = best.min(dist2(p, &q));
    }
    best
}

/// The best fit of `a` onto `b` by a pure translation + rotation (or + reflection), as the RMS
/// distance in the points' own units. Assumes `a` and `b` are the same length and correspond
/// point for point.
pub fn similarity_rms(a: &[[f64; 2]], b: &[[f64; 2]]) -> f64 {
    if a.len() != b.len() || a.len() < 3 {
        return f64::INFINITY;
    }
    let ca = centroid(a);
    let cb = centroid(b);
    let mut sum_direct = [0.0, 0.0, 0.0, 0.0];
    let mut sum_z = 0.0;
    for (u, v) in a.iter().zip(b.iter()) {
        let x = u[0] - ca[0];
        let y = u[1] - ca[1];
        let tx = v[0] - cb[0];
        let ty = v[1] - cb[1];
        // w = alpha * z: alpha = (sum z w̄)/(sum |z|²); the imaginary term is sum(y·tx − x·ty).
        sum_direct[0] += tx * x + ty * y;
        sum_direct[1] += ty * x - tx * y;
        sum_z += x * x + y * y;
    }
    let direct = if sum_z == 0.0 {
        [0.0, 0.0]
    } else {
        [sum_direct[0] / sum_z, sum_direct[1] / sum_z]
    };
    // w = alpha * z (reflection): alpha = (sum w z)/(sum |z|²)
    let mut re = 0.0;
    let mut im = 0.0;
    for (u, v) in a.iter().zip(b.iter()) {
        let x = u[0] - ca[0];
        let y = u[1] - ca[1];
        let tx = v[0] - cb[0];
        let ty = v[1] - cb[1];
        re += tx * x - ty * y;
        im += tx * y + ty * x;
    }
    let mirror = if sum_z == 0.0 {
        [0.0, 0.0]
    } else {
        [re / sum_z, im / sum_z]
    };
    let rms = |alpha: &[f64; 2], reflected: bool| -> f64 {
        let mut s = 0.0;
        for (u, v) in a.iter().zip(b.iter()) {
            let x = u[0] - ca[0];
            let y = u[1] - ca[1];
            let (x1, y1) = if reflected {
                (x, -y)
            } else {
                (x, y)
            };
            // `x1`/`y1` are already centered on `ca`; the similarity maps them to the `cb` frame.
            let rx = alpha[0] * x1 - alpha[1] * y1 + cb[0];
            let ry = alpha[0] * y1 + alpha[1] * x1 + cb[1];
            s += (rx - v[0]) * (rx - v[0]) + (ry - v[1]) * (ry - v[1]);
        }
        (s / a.len() as f64).sqrt()
    };
    rms(&direct, false).min(rms(&mirror, true))
}

/// Canonicalises a closed loop for shape comparison: resampled to `n` points, counter-clockwise,
/// starting at the point furthest in +y (ties broken to +x) relative to the centroid.
pub fn canonical_loop(pts: &[[f64; 2]], n: usize) -> Vec<[f64; 2]> {
    let r = resample_closed(pts, n);
    let mut poly = r;
    if signed_area2(&poly) < 0.0 {
        poly.reverse();
    }
    let c = centroid(&poly);
    let mut best = 0usize;
    for i in 1..poly.len() {
        let dy = poly[i][1] - c[1];
        let by = poly[best][1] - c[1];
        if dy > by || (dy == by && poly[i][0] > poly[best][0]) {
            best = i;
        }
    }
    let mut out = poly[best..].to_vec();
    out.extend_from_slice(&poly[..best]);
    out
}

/// The maximum symmetric distance between the two loops after the best point-for-point
/// canonical alignment: resamples both to `n`, then the minimal RMS similarity (translation,
/// rotation, optional reflection) times a small factor. Returns the RMS in the points' units.
pub fn loop_shape_distance(a: &[[f64; 2]], b: &[[f64; 2]], n: usize) -> f64 {
    if a.len() < 3 || b.len() < 3 {
        return f64::INFINITY;
    }
    let ca = canonical_loop(a, n);
    let cb = canonical_loop(b, n);
    similarity_rms(&ca, &cb)
}
