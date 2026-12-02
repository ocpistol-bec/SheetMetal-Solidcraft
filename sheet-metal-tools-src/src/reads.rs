//! Typed wrappers over the host's read commands and the selection references the dialog sends.

use crate::craft::plugin::commands;
use crate::craft::plugin::types::{FieldFailure, PluginError};
use serde_json::{Value, json};

use crate::geom;

pub fn run(cmd: &str, args: &Value) -> Result<Value, PluginError> {
    let out = commands::run(cmd, &args.to_string())?;
    serde_json::from_str(&out).map_err(|e| PluginError::InvalidInput(FieldFailure {
        field: cmd.to_string(),
        reason: format!("a reply from `{cmd}` is not JSON: {e}"),
    }))
}

pub fn num(v: &Value, field: &str) -> Option<f64> {
    v.get(field).and_then(|x| x.as_f64())
}

pub fn num_arr(v: &Value, field: &str) -> Option<Vec<f64>> {
    v.get(field).and_then(|x| x.as_array()).and_then(|a| {
        let mut out = Vec::with_capacity(a.len());
        for x in a {
            out.push(x.as_f64()?);
        }
        Some(out)
    })
}

fn pt3(v: &Value, field: &str) -> Option<[f64; 3]> {
    let a = v.get(field)? .as_array()?;
    Some([a[0].as_f64()?, a[1].as_f64()?, a[2].as_f64()?])
}

fn pt2(v: &Value) -> Option<[f64; 2]> {
    let a = v.as_array()?;
    Some([a[0].as_f64()?, a[1].as_f64()?])
}

/// The references a selection field sends, in pick order.
#[derive(Clone, Debug)]
pub enum Pick {
    Body(String),
    Edge { body: String, index: usize, point: [f64; 3] },
    Face { body: String, index: usize, point: [f64; 3] },
    Profile { sketch: u64, index: usize },
}

impl Pick {
    pub fn body_name(&self) -> Option<&str> {
        match self {
            Pick::Body(b) | Pick::Edge { body: b, .. } | Pick::Face { body: b, .. } => Some(b),
            Pick::Profile { .. } => None,
        }
    }
}

/// Parses one array-valued selection field into picks; `what` names the field for errors.
pub fn parse_picks(v: &Value, what: &str, allowed: &[&str]) -> Result<Vec<Pick>, PluginError> {
    let mut out = Vec::new();
    for item in v.as_array().ok_or_else(|| bad(what, "must be a list of picks"))? {
        let t = item.get("type").and_then(|x| x.as_str()).unwrap_or("");
        if !allowed.iter().any(|a| *a == t) {
            return Err(bad(what, format!("a pick of type `{t}` is not allowed here")));
        }
        match t {
            "body" => out.push(Pick::Body(
                item.get("name").and_then(|x| x.as_str()).unwrap_or("").to_string(),
            )),
            "edge" => out.push(Pick::Edge {
                body: item.get("body").and_then(|x| x.as_str()).unwrap_or("").to_string(),
                index: item.get("index").and_then(|x| x.as_u64()).unwrap_or(u64::MAX) as usize,
                point: pt3(item, "point").unwrap_or([0.0; 3]),
            }),
            "face" => out.push(Pick::Face {
                body: item.get("body").and_then(|x| x.as_str()).unwrap_or("").to_string(),
                index: item.get("index").and_then(|x| x.as_u64()).unwrap_or(u64::MAX) as usize,
                point: pt3(item, "point").unwrap_or([0.0; 3]),
            }),
            "profile" => out.push(Pick::Profile {
                sketch: item.get("sketch").and_then(|x| x.as_u64()).unwrap_or(u64::MAX),
                index: item.get("index").and_then(|x| x.as_u64()).unwrap_or(u64::MAX) as usize,
            }),
            _ => {}
        }
    }
    Ok(out)
}

pub fn bad(field: &str, reason: impl ToString) -> PluginError {
    PluginError::InvalidInput(FieldFailure { field: field.into(), reason: reason.to_string() })
}

#[derive(Clone, Debug)]
pub struct Face {
    pub index: usize,
    /// The persistent name (`model.faces`'s `name`), when any.
    pub name: Option<String>,
    pub area: f64,
    pub point: [f64; 3],
    /// The outward unit normal when the face is planar.
    pub normal: Option<[f64; 3]>,
    /// The cylinder's origin, axis and radius when the face is cylindrical.
    pub cylinder: Option<([f64; 3], [f64; 3], f64)>,
}

pub fn faces(body: &str) -> Result<Vec<Face>, PluginError> {
    let v = run("model.faces", &json!({"body": body}))?;
    let mut out = Vec::new();
    for f in v.get("faces").and_then(|x| x.as_array()).unwrap_or(&Vec::new()) {
        let cyl = f
            .get("cylinder")
            .filter(|c| !c.is_null())
            .map(|c| {
                (
                    pt3(c, "origin").unwrap_or([0.0; 3]),
                    pt3(c, "axis").unwrap_or([0.0, 0.0, 1.0]),
                    num(c, "radius").unwrap_or(0.0),
                )
            })
;
        out.push(Face {
            index: f.get("index").and_then(|x| x.as_u64()).unwrap_or(u64::MAX) as usize,
            name: f.get("name").filter(|x| !x.is_null()).and_then(|x| x.as_str()).map(str::to_string),
            area: num(f, "area").unwrap_or(0.0),
            point: pt3(f, "point").unwrap_or([0.0; 3]),
            normal: f.get("plane_normal").filter(|x| !x.is_null()).and_then(|x| x.as_array()).and_then(|a| {
                Some([a[0].as_f64()?, a[1].as_f64()?, a[2].as_f64()?])
            }),
            cylinder: cyl,
        });
    }
    Ok(out)
}

#[derive(Clone, Debug)]
pub struct Edge {
    pub index: usize,
    /// The two faces the edge joins, by index (numbered when repeated); none when the edge
    /// has no faces.
    pub faces: Vec<usize>,
    pub mid: [f64; 3],
    pub length: f64,
    pub start: Option<[f64; 3]>,
    pub end: Option<[f64; 3]>,
}

/// `model.edges` names the faces an edge joins (`"<face name>|<face name>"`); resolve those names
/// to the `model.faces` indexes via `faces`.
pub fn edges(body: &str, faces: &[Face]) -> Result<Vec<Edge>, PluginError> {
    use std::collections::BTreeMap;
    let by_name: BTreeMap<&str, usize> = faces
        .iter()
        .filter_map(|f| f.name.as_deref().map(|n| (n, f.index)))
        .collect();
    let v = run("model.edges", &json!({"body": body}))?;
    let mut out = Vec::new();
    for e in v.get("edges").and_then(|x| x.as_array()).unwrap_or(&Vec::new()) {
        let faces_out = e
            .get("name")
            .filter(|x| !x.is_null())
            .and_then(|x| x.as_str())
            .map(|s| s.split('|').filter_map(|n| by_name.get(n).copied()).collect())
            .unwrap_or_default();
        out.push(Edge {
            index: e.get("index").and_then(|x| x.as_u64()).unwrap_or(u64::MAX) as usize,
            faces: faces_out,
            mid: pt3(e, "mid").unwrap_or([0.0; 3]),
            length: num(e, "length").unwrap_or(0.0),
            start: e.get("start").filter(|x| !x.is_null()).and_then(|x| x.as_array()).and_then(|a| {
                Some([a[0].as_f64()?, a[1].as_f64()?, a[2].as_f64()?])
            }),
            end: e.get("end").filter(|x| !x.is_null()).and_then(|x| x.as_array()).and_then(|a| {
                Some([a[0].as_f64()?, a[1].as_f64()?, a[2].as_f64()?])
            }),
        });
    }
    Ok(out)
}

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Class {
    Inside,
    Outside,
    On,
}

#[derive(Clone, Debug)]
pub struct PointClass {
    pub class: Class,
    /// The persistent face name (`model.faces`'s `name`) when the class is `On`.
    pub face: Option<String>,
    /// The outward unit normal when the class is `On`.
    pub normal: Option<[f64; 3]>,
}

/// Classifies `points` (world mm) against `body`; `face` (a persistent face name) steers the
/// normal at boundary points, `None` finds the face automatically.
pub fn classify(body: &str, face: Option<&str>, points: &[[f64; 3]]) -> Result<Vec<PointClass>, PluginError> {
    let mut all = Vec::with_capacity(points.len());
    for chunk in points.chunks(256) {
        let mut args = json!({"body": body, "points": chunk});
        if let Some(f) = face {
            args["face"] = json!(f);
        }
        let v = run("inspect.classify_points", &args)?;
        for r in v.get("results").and_then(|x| x.as_array()).unwrap_or(&Vec::new()) {
            let c = r.get("class").and_then(|x| x.as_str()).unwrap_or("");
            let face = r.get("face").and_then(|x| x.as_str()).map(str::to_string);
            let normal = r
                .get("normal")
                .filter(|x| !x.is_null())
                .and_then(|x| x.as_array())
                .and_then(|a| Some([a[0].as_f64()?, a[1].as_f64()?, a[2].as_f64()?]));
            all.push(match c {
                "inside" => PointClass { class: Class::Inside, face: None, normal: None },
                "outside" => PointClass { class: Class::Outside, face: None, normal: None },
                "on" => PointClass { class: Class::On, face, normal },
                other => return Err(bad("inspect.classify_points", format!("an unknown class `{other}`"))),
            });
        }
    }
    if all.len() != points.len() {
        return Err(bad("inspect.classify_points", "a point's result is missing"));
    }
    Ok(all)
}

pub struct Pocket {
    /// The outer contour, flat coordinates in mm (0.001 mm resolution).
    pub outline: Vec<[f64; 2]>,
    /// Each hole's contour, flat coordinates in mm.
    pub cutouts: Vec<Vec<[f64; 2]>>,
    pub side: String,
    pub depth_mm: f64,
}

pub struct Flat {
    pub body: String,
    pub thickness: f64,
    pub pockets: Vec<Pocket>,
    pub unfolded: bool,
}

/// One ring: an array of `[x, y]` points.
pub fn ring(v: &Value) -> Option<Vec<[f64; 2]>> {
    let a = v.as_array()?;
    let mut out = Vec::with_capacity(a.len());
    for p in a {
        out.push(pt2(p)?);
    }
    Some(out)
}

/// An array of rings.
pub fn loops(v: &Value) -> Option<Vec<Vec<[f64; 2]>>> {
    let a = v.as_array()?;
    let mut out = Vec::with_capacity(a.len());
    for ring in a {
        let pts = ring.as_array()?;
        let mut loop_pts = Vec::with_capacity(pts.len());
        for p in pts {
            loop_pts.push(pt2(p)?);
        }
        out.push(loop_pts);
    }
    Some(out)
}

pub fn flat_pattern(body: Option<&str>) -> Result<Flat, PluginError> {
    let mut args = json!({});
    if let Some(b) = body {
        args["body"] = json!(b);
    }
    let v = run("sheet.flat_pattern", &args)?;
    let mut pockets = Vec::new();
    for p in v.get("pockets").and_then(|x| x.as_array()).unwrap_or(&Vec::new()) {
        let outline = p.get("outline").and_then(ring).unwrap_or_default();
        let cutouts = p.get("cutouts").and_then(loops).unwrap_or_default();
        pockets.push(Pocket {
            outline,
            cutouts,
            side: p.get("side").and_then(|x| x.as_str()).unwrap_or("").to_string(),
            depth_mm: num(p, "depth_mm").unwrap_or(0.0),
        });
    }
    Ok(Flat {
        body: v.get("body").and_then(|x| x.as_str()).unwrap_or("").to_string(),
        thickness: num(&v, "thickness").unwrap_or(0.0),
        pockets,
        unfolded: v.get("unfolded").and_then(|x| x.as_bool()).unwrap_or(false),
    })
}

/// The active sheet rule's thickness in mm, when any rule is active.
pub fn active_rule_thickness() -> Result<Option<f64>, PluginError> {
    let v = run("sheet.rules", &json!({}))?;
    let active = v.get("active").and_then(|x| x.as_str()).unwrap_or("");
    for r in v.get("rules").and_then(|x| x.as_array()).unwrap_or(&Vec::new()) {
        let name = r.get("rule").and_then(|x| x.get("name")).and_then(|x| x.as_str()).unwrap_or("");
        if name == active {
            return Ok(r.get("values").and_then(|x| x.get("thickness")).and_then(|x| x.as_f64()));
        }
    }
    Ok(None)
}

pub struct Sketch {
    pub world_origin: [f64; 3],
    pub world_x: [f64; 3],
    pub world_y: [f64; 3],
    pub profiles: Vec<SketchProfile>,
}

pub struct SketchProfile {
    pub index: usize,
    pub area_mm2: f64,
    /// The outer loop's 2D points in the sketch's plane (mm), from its curves.
    pub outer: Vec<[f64; 2]>,
    /// Each hole's 2D points in the sketch's plane.
    pub holes: Vec<Vec<[f64; 2]>>,
}

/// Reads a sketch's plane and the drawn outlines of its profiles (lines and arcs resampled).
pub fn sketch(id: u64) -> Result<Sketch, PluginError> {
    let v = run("sketch.inspect", &json!({"sketch": id}))?;
    let wp = v.get("world_plane").unwrap_or(&Value::Null);
    let origin = pt3(wp, "origin").unwrap_or([0.0; 3]);
    let x = pt3(wp, "x_dir").unwrap_or([1.0, 0.0, 0.0]);
    let y = pt3(wp, "y_dir").unwrap_or([0.0, 1.0, 0.0]);
    // Sketch point ids to their positions in the sketch plane.
    let mut point_at: std::collections::BTreeMap<String, [f64; 2]> = std::collections::BTreeMap::new();
    for p in v.get("points").and_then(|x| x.as_array()).unwrap_or(&Vec::new()) {
        if let (Some(id), Some(at)) = (p.get("id").and_then(|x| x.as_str()), num_arr(p, "at")) {
            if at.len() == 2 {
                point_at.insert(id.to_string(), [at[0], at[1]]);
            }
        }
    }
    // A curve endpoint: its `_at` position, falling back to its point's position.
    let end_at = |c: &Value, field: &str, id_field: &str| -> Option<[f64; 2]> {
        if let Some(a) = num_arr(c, field) {
            if a.len() == 2 {
                return Some([a[0], a[1]]);
            }
        }
        c.get(id_field).and_then(|x| x.as_str()).and_then(|s| point_at.get(s).copied())
    };
    // Curve ids to their 2D samples in the sketch plane.
    let mut curves: Vec<(String, Vec<[f64; 2]>)> = Vec::new();
    for c in v.get("curves").and_then(|x| x.as_array()).unwrap_or(&Vec::new()) {
        let cid = c.get("id").and_then(|x| x.as_str()).unwrap_or("").to_string();
        let mut pts: Vec<[f64; 2]> = Vec::new();
        match c.get("type").and_then(|x| x.as_str()).unwrap_or("") {
            "line" => {
                if let (Some(s), Some(e)) = (end_at(c, "start_at", "start"), end_at(c, "end_at", "end")) {
                    pts.push(s);
                    pts.push(e);
                }
            }
            "circle" => {
                if let (Some(cen), Some(r)) = (num_arr(c, "center_at"), num(c, "radius")) {
                    if cen.len() == 2 {
                        for k in 0..96 {
                            let a = k as f64 / 96.0 * std::f64::consts::TAU;
                            pts.push([cen[0] + r * a.cos(), cen[1] + r * a.sin()]);
                        }
                    }
                }
            }
            "arc" => {
                // The reply names the centre and both ends, not the sweep: sample both candidate
                // arcs. The boundary test accepts a profile when every sampled point of either
                // candidate is strictly inside; a drawn arc that crosses the boundary is refused
                // by the host's read-back regardless.
                let cen = num_arr(c, "center_at").filter(|a| a.len() == 2).map(|a| [a[0], a[1]]);
                if let (Some(cen), Some(r), Some(s0), Some(s1)) =
                    (cen, num(c, "radius"), end_at(c, "start_at", "start"), end_at(c, "end_at", "end"))
                {
                    let a0 = (s0[1] - cen[1]).atan2(s0[0] - cen[0]);
                    let a1 = (s1[1] - cen[1]).atan2(s1[0] - cen[0]);
                    let mut sweep = a1 - a0;
                    while sweep <= 0.0 {
                        sweep += std::f64::consts::TAU;
                    }
                    for &sw in &[sweep, std::f64::consts::TAU - sweep] {
                        let steps = (sw / 5.0).ceil() as usize;
                        let steps = steps.clamp(2, 256);
                        for k in 0..=steps {
                            let a = a0 + sw * k as f64 / steps as f64;
                            pts.push([cen[0] + r * a.cos(), cen[1] + r * a.sin()]);
                        }
                    }
                }
            }
            "ellipse" => {
                let cen = num_arr(c, "center_at").filter(|a| a.len() == 2).map(|a| [a[0], a[1]]);
                let maj = num_arr(c, "major_at").filter(|a| a.len() == 2).map(|a| [a[0], a[1]]);
                if let (Some(cen), Some(maj), Some(rm)) = (cen, maj, num(c, "minor_radius")) {
                    let rx = geom::dist2(&cen, &maj).max(1e-9);
                    let th = (maj[1] - cen[1]).atan2(maj[0] - cen[0]);
                    for k in 0..96 {
                        let a = k as f64 / 96.0 * std::f64::consts::TAU;
                        let ca = a.cos();
                        let sa = a.sin();
                        pts.push([cen[0] + rx * ca * th.cos() - rm * sa * th.sin(), cen[1] + rx * ca * th.sin() + rm * sa * th.cos()]);
                    }
                }
            }
            "spline" => {
                if let Some(a) = c.get("points_at").and_then(|x| x.as_array()) {
                    for p in a {
                        if !p.is_null() {
                            if let Some(pt) = pt2(p) {
                                pts.push(pt);
                            }
                        }
                    }
                }
                if pts.is_empty() {
                    return Err(bad("sketch.inspect", "a spline curve has no readable points"));
                }
            }
            "conic" => {
                // Sampled as the quadratic through its ends with the apex as control point:
                // close enough for the inside-boundary test; the host's read-back is exact.
                if let (Some(s0), Some(s1), Some(ap)) = (num_arr(c, "start_at"), num_arr(c, "end_at"), num_arr(c, "apex_at")) {
                    if s0.len() == 2 && s1.len() == 2 && ap.len() == 2 {
                        for k in 0..=32 {
                            let t = k as f64 / 32.0;
                            let u = 1.0 - t;
                            pts.push([u * u * s0[0] + 2.0 * u * t * ap[0] + t * t * s1[0], u * u * s0[1] + 2.0 * u * t * ap[1] + t * t * s1[1]]);
                        }
                    }
                }
                if pts.is_empty() {
                    return Err(bad("sketch.inspect", "a conic curve has no readable points"));
                }
            }
            other => {
                return Err(bad("sketch.inspect", format!("a curve of type `{other}` has no readable points")));
            }
        }
        curves.push((cid, pts));
    }
    let loop_of = |ids: &Vec<String>| -> Vec<[f64; 2]> {
        let mut out = Vec::new();
        for id in ids {
            if let Some((_, pts)) = curves.iter().find(|(k, _)| k == id) {
                if !out.is_empty() {
                    out.pop();
                }
                out.extend_from_slice(pts);
            }
        }
        out
    };
    let mut profiles = Vec::new();
    for p in v.get("profiles").and_then(|x| x.as_array()).unwrap_or(&Vec::new()) {
        let outer_ids: Vec<String> = p
            .get("curves")
            .and_then(|x| x.as_array())
            .map(|a| a.iter().filter_map(|x| x.as_str().map(String::from)).collect())
            .unwrap_or_default();
        let holes: Vec<Vec<String>> = p
            .get("holes")
            .and_then(|x| x.as_array())
            .map(|a| {
                a.iter()
                    .map(|h| {
                        h.as_array()
                            .map(|hh| hh.iter().filter_map(|x| x.as_str().map(String::from)).collect())
                            .unwrap_or_default()
                    })
                    .collect()
            })
            .unwrap_or_default();
        profiles.push(SketchProfile {
            index: p.get("index").and_then(|x| x.as_u64()).unwrap_or(u64::MAX) as usize,
            area_mm2: num(p, "area_mm2").unwrap_or(0.0),
            outer: loop_of(&outer_ids),
            holes: holes.iter().map(loop_of).collect(),
        });
    }
    Ok(Sketch { world_origin: origin, world_x: x, world_y: y, profiles })
}

/// Lifts sketch-plane points (mm) to world mm on the sketch's world plane.
pub fn lift(s: &Sketch, p: [f64; 2]) -> [f64; 3] {
    geom::add3(
        &s.world_origin,
        &geom::add3(&geom::scale3(&s.world_x, p[0]), &geom::scale3(&s.world_y, p[1])),
    )
}
