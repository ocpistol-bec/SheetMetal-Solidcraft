//! Outside-corner classification for Corner Round / Corner Chamfer.
//!
//! An eligible pick is the short through-thickness edge at a convex corner of the sheet's flat
//! outline. Everything is read from exact host geometry: `model.edges`, `model.faces` and
//! `inspect.classify_points`, with the sheet's thickness from `sheet.flat_pattern`.

use std::collections::BTreeSet;

use crate::geom;
use crate::reads::{self, Edge, Face, Flat};
use crate::craft::plugin::types::PluginError;

pub struct Corner {
    /// A point on the edge (the pick's own point), as `solid.fillet`'s / `solid.chamfer`'s
    /// `edges` takes it.
    pub point: [f64; 3],
}

#[derive(Clone, Copy)]
struct Wide {
    index: usize,
    normal: [f64; 3],
}

/// The planar faces that are sheet panels' broad faces: each has an antiparallel partner
/// exactly one thickness away (the panel's other face).
fn wide_faces(faces: &[Face], t: f64) -> Vec<Wide> {
    wide_face_indexes(faces, t)
        .into_iter()
        .filter_map(|i| faces.iter().find(|f| f.index == i).and_then(|f| f.normal).map(|n| Wide { index: i, normal: n }))
        .collect()
}

/// The indexes of the sheet panels' broad faces (see [`wide_faces`]).
pub fn wide_face_indexes(faces: &[Face], t: f64) -> std::collections::BTreeSet<usize> {
    let tol = 1e-4 * t + 1e-6;
    faces
        .iter()
        .filter(|f| {
            let Some(n) = f.normal else { return false };
            faces.iter().any(|g| {
                g.index != f.index
                    && g.normal.is_some_and(|gn| {
                        geom::dot3(&n, &gn) < -0.9999
                            && (geom::dot3(&geom::sub3(&f.point, &g.point), &n) - t).abs() <= tol
                    })
            })
        })
        .map(|f| f.index)
        .collect()
}

/// The edges incident at the vertex `v`.
fn incident<'a>(edges: &'a [Edge], v: &[f64; 3]) -> Vec<&'a Edge> {
    const EPS: f64 = 1e-6;
    edges
        .iter()
        .filter(|e| e.start.as_ref().is_some_and(|s| geom::dist3(s, v) <= EPS)
            || e.end.as_ref().is_some_and(|s| geom::dist3(s, v) <= EPS))
        .collect()
}

/// The distance from `p` to the segment `a`-`b`.
fn dist_to_segment(p: &[f64; 3], a: &[f64; 3], b: &[f64; 3]) -> f64 {
    let ab = geom::sub3(b, a);
    let l2 = geom::dot3(&ab, &ab);
    if l2 == 0.0 {
        return geom::dist3(p, a);
    }
    let t = (geom::dot3(&geom::sub3(p, a), &ab) / l2).clamp(0.0, 1.0);
    geom::dist3(p, &geom::add3(a, &geom::scale3(&ab, t)))
}

/// Classifies each picked edge (`index`, pick `point`) on the sheet body. One rejection reason
/// per refused pick, in pick order; the accepted corners come back ready to pass to
/// `solid.fillet` / `solid.chamfer`.
pub fn classify(
    body: &str,
    flat: &Flat,
    faces: &[Face],
    edges: &[Edge],
    picks: &[(usize, [f64; 3])],
) -> Result<(Vec<Corner>, Vec<String>), PluginError> {
    let wides = wide_faces(faces, flat.thickness);
    let mut corners = Vec::new();
    let mut rejects = Vec::new();
    for (n, (edge_index, point)) in picks.iter().enumerate() {
        let r = match classify_one(body, *edge_index, point, flat.thickness, &edges, &wides) {
            Ok(()) => None,
            Err(r) => Some(r),
        };
        match r {
            None => corners.push(Corner { point: *point }),
            Some(why) => rejects.push(format!("corner {} (edge {edge_index}): {why}", n + 1)),
        }
    }
    Ok((corners, rejects))
}

fn classify_one(body: &str, edge_index: usize, point: &[f64; 3], t: f64, edges: &[Edge], wides: &[Wide]) -> Result<(), String> {
    let len_tol = 1e-4 * t + 1e-6;
    let wide_at = |i: usize| wides.iter().find(|w| w.index == i);
    let e = edges
        .iter()
        .find(|e| e.index == edge_index && e.faces.len() == 2)
        .ok_or_else(|| "the edge is no longer there".to_string())?;
    let (Some(s), Some(en)) = (e.start, e.end) else {
        return Err("it is not a straight edge".into());
    };
    if dist_to_segment(point, &s, &en) > 1e-3 * e.length.max(1.0) + 1e-6 {
        return Err("the pick no longer sits on that edge".into());
    }
    if (e.length - t).abs() > len_tol {
        return Err("it is a long rim or bend edge, not the short edge through the thickness".into());
    }
    let dir = geom::normalize3(&geom::sub3(&en, &s));
    let mut panel_normals: [Option<[f64; 3]>; 2] = [None, None];
    for (k, v) in [s, en].iter().enumerate() {
        let inc = incident(edges, v);
        if inc.is_empty() {
            return Err("the edge's end is not shared with the panel's outline".into());
        }
        let mut fset = BTreeSet::new();
        for i in &inc {
            for f in &i.faces {
                fset.insert(*f);
            }
        }
        // A flat-outline corner vertex meets exactly three faces: the panel's broad face and the
        // two rims. A vertex on a fold meets the bend faces too (four or more) and is not a
        // roundable corner.
        if fset.len() != 3 {
            return Err(if fset.len() > 3 {
                "it is on a fold: the corner vertex meets the bend, not the sheet outline".into()
            } else {
                "the edge's end is not on the sheet outline".into()
            });
        }
        let wide_here: Vec<&Wide> = fset.iter().filter_map(|&i| wide_at(i)).collect();
        let [w] = wide_here.as_slice() else {
            return Err(match wide_here.len() {
                0 => "it is not on a sheet panel's corner".into(),
                _ => "its end sits where two panels' broad faces meet (a bend or flange end)".into(),
            });
        };
        if (geom::dot3(&dir, &w.normal).abs() - 1.0).abs() > 1e-3 {
            return Err("it does not run square to the sheet face".into());
        }
        let longs: Vec<&Edge> = inc.iter().map(|i| *i).filter(|i| i.index != edge_index && i.faces.contains(&w.index)).collect();
        let [e1, e2] = longs.as_slice() else {
            return Err("the outline does not turn there: not a corner".into());
        };
        let u = geom::normalize3(&vec_from(v, e1));
        let vv = geom::normalize3(&vec_from(v, e2));
        if geom::dot3(&u, &vv) < -0.9999 {
            return Err("the outline runs straight through that point".into());
        }
        for x in [e1, e2] {
            let (fa, fb) = (x.faces[0], x.faces[1]);
            if let (Some(a), Some(b)) = (wide_at(fa), wide_at(fb)) {
                // A long edge whose two faces are both broad faces is a bend crease, unless the
                // faces are one panel's own pair.
                if geom::dot3(&a.normal, &b.normal) > -0.999 {
                    return Err("it is on a bend".into());
                }
            }
        }
        // The material must sit in the corner's wedge: probe just inside the face, offset from the
        // vertex along both outline directions (the interior of the panel).
        let d = (0.005f64 * e1.length.min(e2.length)).clamp(1e-3, 1.0);
        let eps = (0.1 * t).max(1e-4);
        let p = geom::add3(
            v,
            &geom::add3(&geom::scale3(&u, d), &geom::scale3(&vv, d)),
        );
        let p = geom::sub3(&p, &geom::scale3(&w.normal, eps));
        let cls = reads::classify(body, None, &[p])
            .map_err(|_| "the corner probe could not classify the model".to_string())?;
        let Some(c) = cls.first() else {
            return Err("the corner probe got no reply".into());
        };
        if c.class == reads::Class::Outside {
            return Err("it is a hole or notch corner: the material is on the other side".into());
        }
        panel_normals[k] = Some(w.normal);
    }
    let (Some(n1), Some(n2)) = (panel_normals[0], panel_normals[1]) else {
        return Err("the edge's ends are not on one panel's two faces".into());
    };
    if geom::dot3(&n1, &n2) > -0.9999 {
        return Err("the edge's ends are not on one panel's two faces".into());
    }
    Ok(())
}

fn vec_from(v: &[f64; 3], e: &Edge) -> [f64; 3] {
    // The direction from the vertex into the edge's interior (toward the farther endpoint).
    let a = e.start.unwrap_or(*v);
    let b = e.end.unwrap_or(*v);
    if geom::dist3(&a, v) <= geom::dist3(&b, v) {
        geom::sub3(&b, v)
    } else {
        geom::sub3(&a, v)
    }
}
