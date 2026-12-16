//! Check a part's rebuilt feature tree against the solid SolidWorks saved (port of
//! `sw2sc/verify.py`).
//!
//! The feature tree read by `features` is written as SolidCraft features and evaluated; it is
//! used only when its volume, surface area and bounding box match the part's own solid within
//! 0.1 %, followed by geometric evidence. Native checks use two-way boolean differences within
//! the same relative volume tolerance; an unavailable boolean needs exact matching face geometry,
//! which never overrides a measured mismatch. The read-only host always compares every face's
//! exact surface, area and centre. What the file leaves open (an extrude's direction, which plane
//! a sketch uses, a fillet's edges …) is settled by trying candidates and keeping one that matches.
//! SolidCraft is reached through [`Evaluator`]: `solidcraft-cli` natively, or the plugin host's
//! `evaluate` interface inside the importer.

use serde_json::{json, Value};

use crate::features::Feature;

pub const REL: f64 = 1e-3;
pub const SAME: f64 = 1e-6;
pub const MAX_FILLET_CHOICES: usize = 10;
/// Seconds a part's rebuild search may take; past it the part keeps its solid.
pub const TIME_BUDGET: f64 = 60.0;

/// A design's content as a cache key: the search asks the same prefix for its edges and faces
/// again and again while trying a blend's candidates, and each host call stages the whole design.
pub fn design_key(d: &Value) -> u64 {
    use std::hash::{Hash, Hasher};
    let mut h = std::collections::hash_map::DefaultHasher::new();
    if let Ok(b) = serde_json::to_vec(d) {
        b.hash(&mut h);
    }
    h.finish()
}

/// What an evaluation of a design says: its total volume and area, its box, and the timeline's
/// errors.
#[derive(Clone, Debug, Default, PartialEq)]
pub struct Eval {
    pub volume: Option<f64>,
    pub area: Option<f64>,
    pub lo: Option<[f64; 3]>,
    pub hi: Option<[f64; 3]>,
    pub errors: Vec<String>,
    /// The first body's centre of mass.
    pub com: Option<[f64; 3]>,
    /// The bodies' names, in order.
    pub bodies: Vec<String>,
}

/// SolidCraft, as the rebuild check uses it.
pub trait Evaluator {
    /// The design's numbers, or None when it couldn't be evaluated at all.
    fn evaluate(&mut self, design: &Value) -> Option<Eval>;
    /// `model.edges` on the design: the edges with their names and mid points.
    fn edges(&mut self, design: &Value) -> Option<Value>;
    /// `model.faces` on the design.
    fn faces(&mut self, design: &Value) -> Option<Value>;
    /// Volume of target minus tool, or None when that difference cannot be checked.
    fn difference_volume(&mut self, target: &Value, tool: &Value) -> Option<f64>;
    /// Final geometric acceptance. A read-only host can replace boolean differences with
    /// position-sensitive face geometry; it must not fall back to volume and area alone.
    fn shape_matches(&mut self, reference: &Value, candidate: &Value) -> bool {
        same_shape(self, reference, candidate)
    }
    /// Seconds since some fixed start (for the time budget).
    fn now(&self) -> f64;
}

/// The numbers of `solidcraft-cli eval`'s reply (or the same shape): `total.volume_mm3`,
/// `total.area_mm2`, each body's `bbox`, the timeline's errors.
pub fn eval_from(d: &Value) -> Eval {
    let t = &d["total"];
    let boxes: Vec<&Value> = d["bodies"].as_array().map_or(vec![], |b| b.iter().filter_map(|x| x.get("bbox").filter(|v| !v.is_null())).collect());
    let side = |key: &str, pick: fn(f64, f64) -> f64| -> Option<[f64; 3]> {
        if boxes.is_empty() {
            return None;
        }
        let mut out = [0.0; 3];
        for (k, o) in out.iter_mut().enumerate() {
            *o = boxes.iter().filter_map(|bx| bx[key][k].as_f64()).reduce(pick)?;
        }
        Some(out)
    };
    let errors = d["timeline"].as_array().map_or(vec![], |tl| {
        tl.iter().filter_map(|s| s.get("error").filter(|e| !e.is_null() && e.as_str() != Some("")).map(|e| e.as_str().map_or(e.to_string(), String::from))).collect()
    });
    let com = boxes_com(d);
    let bodies = d["bodies"].as_array().map_or(vec![], |b| b.iter().filter_map(|x| x.get("name").and_then(Value::as_str).map(String::from)).collect());
    Eval { volume: t["volume_mm3"].as_f64(), area: t["area_mm2"].as_f64(), lo: side("min", f64::min), hi: side("max", f64::max), errors, com, bodies }
}

fn boxes_com(d: &Value) -> Option<[f64; 3]> {
    let c = d["bodies"].as_array()?.iter().find_map(|b| b.get("center_of_mass").filter(|c| c.is_array()))?;
    Some([c[0].as_f64()?, c[1].as_f64()?, c[2].as_f64()?])
}

fn close(x: f64, y: f64) -> bool {
    (x - y).abs() <= REL * x.abs().max(y.abs()).max(1.0)
}

/// Whether `a` (a rebuild) is the same solid as `b` (the part's own).
pub fn same(a: Option<&Eval>, b: Option<&Eval>) -> bool {
    let (Some(a), Some(b)) = (a, b) else { return false };
    let nz = |v: Option<f64>| v.is_some_and(|x| x != 0.0);
    if !nz(a.volume) || !a.errors.is_empty() || !nz(a.area) || !nz(b.area) {
        return false;
    }
    // a reference imported as open faces has no volume: its area and box still say it all
    if nz(b.volume) && !close(a.volume.unwrap(), b.volume.unwrap()) {
        return false;
    }
    if !close(a.area.unwrap(), b.area.unwrap()) {
        return false;
    }
    if let (Some(alo), Some(ahi), Some(blo), Some(bhi)) = (a.lo, a.hi, b.lo, b.hi) {
        let size = (0..3).map(|k| bhi[k] - blo[k]).fold(f64::NEG_INFINITY, f64::max).max(1.0);
        return (0..3).all(|k| (alo[k] - blo[k]).abs() <= REL * size && (ahi[k] - bhi[k]).abs() <= REL * size);
    }
    true
}

/// Both directions must be checked and within the same relative volume tolerance.
pub fn shape_differences_within(extra: Option<f64>, missing: Option<f64>, reference_volume: f64) -> bool {
    let (Some(extra), Some(missing)) = (extra, missing) else { return false };
    let tolerance = REL * reference_volume.abs().max(1.0);
    extra.abs() <= tolerance && missing.abs() <= tolerance
}

/// Metric agreement followed by actual geometric difference in both directions.
pub fn same_shape<E: Evaluator + ?Sized>(ev: &mut E, reference: &Value, candidate: &Value) -> bool {
    let Some(volume) = ev.evaluate(reference).and_then(|r| r.volume).filter(|v| *v != 0.0) else { return false };
    let extra = ev.difference_volume(candidate, reference);
    let missing = ev.difference_volume(reference, candidate);
    let tolerance = REL * volume.abs().max(1.0);
    if extra.is_some_and(|v| v.abs() > tolerance) || missing.is_some_and(|v| v.abs() > tolerance) {
        return false;   // a measured mismatch is never overridden by the inspection fallback
    }
    if extra.is_some() && missing.is_some() {
        return true;
    }
    same_shape_by_faces(ev, reference, candidate)
}

fn axial_sign(value: &mut Value) {
    let Some(values) = value.as_array_mut().filter(|a| a.len() == 3) else { return };
    let negative = values.iter().filter_map(Value::as_f64).find(|v| v.abs() > 1e-12).is_some_and(|v| v < 0.0);
    if negative {
        for value in values {
            if let Some(v) = value.as_f64() {
                *value = json!(-v);
            }
        }
    }
}

fn canonical_face(face: &Value) -> Option<Value> {
    let mut face = face.as_object()?.clone();
    face.remove("name");
    face.remove("index");
    face.remove("exact");
    // A point anywhere on a face's infinite surface is not a stable boundary measurement.
    face.remove("point");
    if let Some(normal) = face.get_mut("plane_normal") {
        axial_sign(normal);
    }
    for key in ["cylinder", "torus", "cone"] {
        let Some(shape) = face.get_mut(key) else { continue };
        let Some(shape) = shape.as_object_mut() else { return None };
        let axis_value = shape.get_mut("axis")?;
        axial_sign(axis_value);
        let axis = axis_value.as_array()?.iter().map(Value::as_f64).collect::<Option<Vec<_>>>()?;
        if axis.len() != 3 {
            return None;
        }
        if key == "cylinder" {
            // Moving a cylinder's origin along its axis describes the same infinite surface.
            let origin = shape.get("origin")?.as_array()?.iter().map(Value::as_f64).collect::<Option<Vec<_>>>()?;
            if origin.len() != 3 {
                return None;
            }
            let along = axis.iter().zip(&origin).map(|(a, p)| a * p).sum::<f64>();
            shape.insert("origin".into(), json!(origin.iter().zip(&axis).map(|(p, a)| p - along * a).collect::<Vec<_>>()));
        }
    }
    Some(Value::Object(face))
}

/// Faces of the same analytic surface (a boolean union can split one saved face into several
/// coplanar or coaxial pieces), so they are merged before the face-by-face check.
fn same_surface(a: &Value, b: &Value, tol: f64) -> bool {
    let types = (a.get("surface_type").and_then(Value::as_str), b.get("surface_type").and_then(Value::as_str));
    let close_vec = |x: &Value, y: &Value| -> bool {
        let (Some(x), Some(y)) = (x.as_array(), y.as_array()) else { return false };
        x.len() == y.len() && x.iter().zip(y).all(|(p, q)| match (p.as_f64(), q.as_f64()) {
            (Some(p), Some(q)) => (p - q).abs() <= tol,
            _ => false,
        })
    };
    match types {
        (Some("plane"), Some("plane")) => {
            let (a, b) = (a, b);
            let (Some(na), Some(nb)) = (a.get("plane_normal"), b.get("plane_normal")) else { return false };
            if !close_vec(na, nb) { return false; }
            let offset = |f: &Value, n: &Value| -> Option<f64> {
                let n = n.as_array()?;
                let c = f.get("centroid")?.as_array()?;
                (n.len() == 3 && c.len() == 3).then(|| n.iter().zip(c).filter_map(|(x, y)| Some(x.as_f64()? * y.as_f64()?)).sum())
            };
            match (offset(a, na), offset(b, nb)) {
                (Some(x), Some(y)) => (x - y).abs() <= tol,
                _ => false,
            }
        }
        (Some("cylinder"), Some("cylinder")) => {
            let (Some(ca), Some(cb)) = (a.get("cylinder"), b.get("cylinder")) else { return false };
            let (Some(ra), Some(rb)) = (ca.get("radius").and_then(Value::as_f64), cb.get("radius").and_then(Value::as_f64)) else { return false };
            (ra - rb).abs() <= tol
                && ca.get("axis").is_some_and(|x| cb.get("axis").is_some_and(|y| close_vec(x, y)))
                && ca.get("origin").is_some_and(|x| cb.get("origin").is_some_and(|y| close_vec(x, y)))
        }
        _ => false,
    }
}

fn merge_surfaces(faces: Vec<Value>, tol: f64) -> Vec<Value> {
    struct Group {
        face: Value,
        area: f64,
        weighted: [f64; 3],
    }
    let mut groups: Vec<Group> = Vec::new();
    for f in faces {
        let area = f["area"].as_f64().unwrap_or(0.0);
        let at = |i: usize| f["centroid"].get(i).and_then(Value::as_f64).unwrap_or(0.0);
        let centroid = [at(0), at(1), at(2)];
        // `area * centroid`, accumulated so the group's centroid stays its area-weighted mean
        let weighted = [area * centroid[0], area * centroid[1], area * centroid[2]];
        if let Some(g) = groups.iter_mut().find(|g| same_surface(&g.face, &f, tol)) {
            g.area += area;
            g.weighted[0] += weighted[0];
            g.weighted[1] += weighted[1];
            g.weighted[2] += weighted[2];
            continue;
        }
        groups.push(Group { face: f, area, weighted });
    }
    groups
        .into_iter()
        .map(|g| {
            let mut face = g.face;
            let total = g.area;
            let mean = |x: f64| if total != 0.0 { x / total } else { 0.0 };
            face["area"] = json!(total);
            face["centroid"] = json!([mean(g.weighted[0]), mean(g.weighted[1]), mean(g.weighted[2])]);
            face
        })
        .collect()
}

fn geometry_close(a: &Value, b: &Value, key: &str, scale: f64) -> bool {
    match (a, b) {
        (Value::Number(a), Value::Number(b)) => {
            let (Some(a), Some(b)) = (a.as_f64(), b.as_f64()) else { return false };
            let tolerance = REL * if key == "area" { a.abs().max(b.abs()).max(1.0) } else { scale };
            (a - b).abs() <= tolerance
        }
        (Value::Array(a), Value::Array(b)) => {
            a.len() == b.len() && a.iter().zip(b).all(|(x, y)| geometry_close(x, y, key, scale))
        }
        (Value::Object(a), Value::Object(b)) => {
            a.len() == b.len() && a.iter().all(|(k, x)| b.get(k).is_some_and(|y| geometry_close(x, y, k, scale)))
        }
        _ => a == b,
    }
}

/// Position-sensitive face geometry for hosts whose private evaluation permits only inspection.
/// Every saved face must match a distinct rebuilt face's surface, area and centre. Missing or
/// unsupported face information rejects the rebuild; this never falls back to totals alone.
pub fn check_shape_by_faces<E: Evaluator + ?Sized>(ev: &mut E, reference: &Value, candidate: &Value) -> Result<(), &'static str> {
    let (Some(a), Some(b)) = (ev.evaluate(candidate), ev.evaluate(reference)) else {
        return Err("face check: evaluation failed");
    };
    if !same(Some(&a), Some(&b)) {
        return Err("face check: measurements differ");
    }
    let scale = match (b.lo, b.hi) {
        (Some(lo), Some(hi)) => (0..3).map(|k| hi[k] - lo[k]).fold(f64::NEG_INFINITY, f64::max).max(1.0),
        _ => return Err("face check: no reference bounds"),
    };
    let (Some(reference_faces), Some(candidate_faces)) = (ev.faces(reference), ev.faces(candidate)) else {
        return Err("face check: inspection unavailable");
    };
    let (Some(reference_faces), Some(candidate_faces)) = (reference_faces.as_array(), candidate_faces.as_array()) else {
        return Err("face check: inspection did not return arrays");
    };
    if reference_faces.is_empty() || candidate_faces.is_empty() {
        return Err("face check: no faces or different face counts");
    }
    // A face of a boolean split (a cylinder cut into two pieces) can be reported with
    // `exact: false` while still giving its whole analytic surface, area and centre (the two
    // halves of F7:side:c1 on a split face). Require an analytic surface there too, so a fitted or
    // unsupported face is still refused.
    let has_surface = |f: &Value| -> bool {
        f.get("plane_normal").is_some_and(|n| n.as_array().is_some_and(|a| a.len() == 3 && a.iter().all(|x| x.is_number())))
            || ["cylinder", "torus", "cone"].iter().any(|k| {
                f.get(*k).and_then(|s| s.get("axis")).and_then(Value::as_array).is_some_and(|a| a.len() == 3 && a.iter().all(|x| x.is_number()))
            })
    };
    if reference_faces.iter().chain(candidate_faces).any(|f| !f["exact"].as_bool().unwrap_or(false) && !has_surface(f)) {
        return Err("face check: a face has no exact geometry");
    }
    let Some(wanted) = reference_faces.iter().map(canonical_face).collect::<Option<Vec<_>>>() else {
        return Err("face check: invalid reference face");
    };
    let Some(remaining) = candidate_faces.iter().map(canonical_face).collect::<Option<Vec<_>>>() else {
        return Err("face check: invalid rebuilt face");
    };
    // a boolean union splits a face along the other body's outline, while the saved solid may
    // keep it whole (or the other way around): compare the merged pieces of one surface
    let surf_tol = (scale * 1e-4).max(1e-6);
    let wanted = merge_surfaces(wanted, surf_tol);
    let mut remaining = merge_surfaces(remaining, surf_tol);
    if wanted.len() != remaining.len() {
        return Err("face check: no faces or different face counts");
    }
    for face in wanted {
        let Some(index) = remaining.iter().position(|other| geometry_close(&face, other, "", scale)) else {
            return Err("face check: no matching rebuilt face");
        };
        remaining.remove(index);
    }
    Ok(())
}

pub fn same_shape_by_faces<E: Evaluator + ?Sized>(ev: &mut E, reference: &Value, candidate: &Value) -> bool {
    check_shape_by_faces(ev, reference, candidate).is_ok()
}

/// How far apart two evaluations are, for keeping the closest attempt.
pub fn gap(a: &Eval, b: &Eval) -> f64 {
    let (va, vb) = (a.volume.unwrap_or(0.0), b.volume.unwrap_or(0.0));
    let (aa, ab) = (a.area.unwrap_or(0.0), b.area.unwrap_or(0.0));
    (va - vb).abs() / vb.abs().max(1e-9) + (aa - ab).abs() / ab.abs().max(1e-9) + if a.errors.is_empty() { 0.0 } else { 1.0 }
}

/// Whether the tree is read whole: nothing TBD, every sketch on a plane with no problems, and a
/// feature that makes a solid.
pub fn fully_decoded(feats: &[Feature]) -> bool {
    if feats.is_empty() {
        return false;
    }
    if feats.iter().any(|f| f.kind == "tbd" || (!f.reason.is_empty() && f.kind != "absorbed")) {
        return false;
    }
    if feats.iter().any(|f| f.kind == "sketch" && f.sketch.as_ref().is_none_or(|s| s.planes.is_empty() || !s.problems.is_empty())) {
        return false;
    }
    // an import is a solid to build on when its body as imported is in the file
    if feats.iter().any(|f| f.kind == "import" && f.import_body.is_none()) {
        return false;
    }
    feats.iter().any(|f| ["boss", "cut", "revolve", "revcut", "sweep", "sheetbase"].contains(&f.kind.as_str()))
}

/// Why a rebuild doesn't match, in the shape of a cause.
pub fn mismatch_signature(ours: Option<&Eval>, rf: Option<&Eval>) -> String {
    let Some(ours) = ours else { return "no build to compare".into() };
    if let Some(msg) = ours.errors.first() {
        let msg = msg.strip_prefix("not supported yet: ").unwrap_or(msg);
        return format!("does not build: {}", msg.split(". ").next().unwrap_or(""));
    }
    let (Some(ov), Some(r)) = (ours.volume.filter(|v| *v != 0.0), rf) else { return "no volume to compare".into() };
    let Some(rv) = r.volume.filter(|v| *v != 0.0) else { return "no volume to compare".into() };
    let dv = (ov - rv) / rv.abs();
    let da = match (ours.area, r.area.filter(|a| *a != 0.0)) {
        (Some(oa), Some(ra)) => (oa - ra) / ra.abs(),
        _ => 0.0,
    };
    let pct = |x: f64, d: usize| format!("{:+.*}%", d, x * 100.0);
    if dv.abs() <= REL && da.abs() > REL {
        return format!("same volume, area {}: a fillet or chamfer is missing or wrong", pct(da, 1));
    }
    if dv > REL {
        return format!("too much material ({}): a loop is an island, or a cut didn't take", pct(dv, 1));
    }
    if dv < -REL {
        return format!("too little material ({}): a feature is missing, or its direction is wrong", pct(dv, 1));
    }
    if let (Some(ol), Some(oh), Some(rl), Some(rh)) = (ours.lo, ours.hi, r.lo, r.hi) {
        let d: Vec<f64> = (0..3).map(|k| ol[k] - rl[k]).chain((0..3).map(|k| oh[k] - rh[k])).collect();
        if d.iter().any(|x| x.abs() > 0.1) {
            return format!("volume and area agree, the box doesn't: {} mm (lo, hi)", d.iter().map(|x| format!("{x:+.2}")).collect::<Vec<_>>().join(", "));
        }
    }
    format!("close but not within 0.1 %: volume {}, area {}", pct(dv, 2), pct(da, 2))
}

#[cfg(test)]
mod tests {
    use super::*;
    use serde_json::json;
    use std::collections::VecDeque;

    #[test]
    fn shape_differences_require_both_directions_within_tolerance() {
        assert!(!shape_differences_within(None, None, 1.0));
        assert!(!shape_differences_within(Some(0.0), None, 1000.0));
        assert!(shape_differences_within(Some(0.5), Some(0.5), 1000.0));
        assert!(!shape_differences_within(Some(2.0), Some(0.0), 1000.0));
        assert!(!shape_differences_within(Some(0.0), Some(-2.0), 1000.0));
    }

    #[derive(Default)]
    struct DifferenceEval {
        differences: VecDeque<Option<f64>>,
        calls: Vec<String>,
    }

    impl Evaluator for DifferenceEval {
        fn evaluate(&mut self, _design: &Value) -> Option<Eval> {
            Some(Eval { volume: Some(1000.0), ..Default::default() })
        }
        fn edges(&mut self, _design: &Value) -> Option<Value> { Some(json!([])) }
        fn faces(&mut self, _design: &Value) -> Option<Value> { Some(json!([])) }
        fn difference_volume(&mut self, target: &Value, tool: &Value) -> Option<f64> {
            self.calls.push(format!("{}-{}", target["id"].as_str().unwrap(), tool["id"].as_str().unwrap()));
            self.differences.pop_front().unwrap_or(None)
        }
        fn now(&self) -> f64 { 0.0 }
    }

    #[test]
    fn same_shape_checks_candidate_minus_reference_then_the_reverse() {
        let mut ev = DifferenceEval { differences: VecDeque::from([Some(0.0), Some(0.0)]), ..Default::default() };
        assert!(same_shape(&mut ev, &json!({"id": "reference"}), &json!({"id": "candidate"})));
        assert_eq!(ev.calls, ["candidate-reference", "reference-candidate"]);
    }

    #[test]
    fn face_geometry_is_position_sensitive_but_ignores_surface_orientation() {
        let face = json!({"name": "F1", "index": 1, "point": [5.0, 5.0, 0.0], "area": 100.0,
                          "centroid": [0.0, 0.0, 0.0], "plane_normal": [0.0, 0.0, -1.0], "exact": true});
        let mut equivalent = face.clone();
        equivalent["name"] = json!("another name");
        equivalent["index"] = json!(7);
        equivalent["point"] = json!([20.0, 20.0, 0.0]);
        equivalent["plane_normal"] = json!([0.0, 0.0, 1.0]);
        equivalent["exact"] = json!(false); // a split analytic face may be reported so
        let mut shifted = face.clone();
        shifted["centroid"] = json!([0.0, 0.0, 20.0]);
        let (a, b, c) = (canonical_face(&face).unwrap(), canonical_face(&equivalent).unwrap(), canonical_face(&shifted).unwrap());
        assert!(geometry_close(&a, &b, "", 100.0));
        assert!(!geometry_close(&a, &c, "", 100.0));
    }

    #[test]
    fn curved_surface_axes_ignore_their_sign() {
        let torus = json!({"name": "F1", "exact": true, "area": 1.0, "centroid": [0.0, 0.0, 0.0],
                           "torus": {"axis": [0.0, 1.0, 0.0], "center": [0.0, 2.5, 0.0],
                                     "major": 1.9, "minor": 0.1}});
        let mut flipped = torus.clone();
        flipped["torus"]["axis"] = json!([0.0, -1.0, 0.0]);
        let cone = json!({"name": "F2", "exact": true, "area": 1.0, "centroid": [0.0, 0.0, 0.0],
                          "cone": {"axis": [0.0, 1.0, 0.0], "apex": [0.0, 0.0, 0.0], "half_angle_deg": 45.0}});
        let mut cone2 = cone.clone();
        cone2["cone"]["axis"] = json!([0.0, -1.0, 0.0]);
        assert!(geometry_close(&canonical_face(&torus).unwrap(), &canonical_face(&flipped).unwrap(), "", 10.0));
        assert!(geometry_close(&canonical_face(&cone).unwrap(), &canonical_face(&cone2).unwrap(), "", 10.0));
    }

    #[test]
    fn same_shape_rejects_a_failed_difference() {
        let mut ev = DifferenceEval { differences: VecDeque::from([None, Some(0.0)]), ..Default::default() };
        assert!(!same_shape(&mut ev, &json!({"id": "reference"}), &json!({"id": "candidate"})));
        assert_eq!(ev.calls.len(), 2);
    }
}
