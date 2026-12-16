//! SolidCraft designs from the features read (port of the writer half of `sw2sc/features.py`:
//! `sketch_feature`, the constraints, loops, `extrude_feature`, `design` and `design_tail`).
//!
//! The rebuild check's choices travel as JSON values keyed like the Python's dicts: `choices`
//! holds each extrude's `[direction, operation]`, a revolve's `[axis index, sign]` and
//! `arcs:<sketch>` flips; `picks` (the Python's `fillets`) holds the rest (`flip:`, `hole:`,
//! `mirror:` … and a fillet's edges under its name).

use std::collections::{BTreeSet, HashMap, HashSet};

use indexmap::IndexMap;
use serde_json::{json, Map, Value};

use crate::features::sketch::{select_sketch_loops, with_centres};
use crate::features::{Feature, Handle, LocalOffset, Sketch, SketchText};
use crate::pyfmt::{g, repr, round};

pub type Choices = HashMap<String, Value>;

/// The rebuild check's picks: JSON values by key (as the Python's `fillets` dict), and the
/// assignments of SolidWorks faces earlier fillets left open (the Python's `fillets[""]`).
#[derive(Clone, Debug, Default)]
pub struct Picks {
    pub v: IndexMap<String, Value>,
    pub known: Option<std::rc::Rc<Vec<crate::fillets::Amap>>>,
}

impl Picks {
    pub fn new() -> Self {
        Self::default()
    }

    pub fn get(&self, k: &str) -> Option<&Value> {
        self.v.get(k)
    }

    /// A copy with `k` set.
    pub fn with(&self, k: &str, v: Value) -> Self {
        let mut p = self.clone();
        p.v.insert(k.to_string(), v);
        p
    }
}

fn dist(a: (f64, f64), b: (f64, f64)) -> f64 {
    (a.0 - b.0).hypot(a.1 - b.1)
}

fn key9(p: (f64, f64)) -> (i64, i64) {
    // Python's (round(x, 9), round(y, 9)) as a hashable key
    ((round(p.0, 9) * 1e9).round() as i64, (round(p.1, 9) * 1e9).round() as i64)
}

/// A SolidCraft parameter name for SolidWorks' `D1@Sketch2`: `Sketch2_D1`.
pub fn param_name(sketch: &str, dim: &str) -> String {
    let n: String = format!("{sketch}_{dim}").chars().map(|c| if c.is_alphanumeric() || c == '_' { c } else { '_' }).collect();
    // a leading digit would be read as a number by SolidCraft's expressions (see the Python)
    if n.chars().next().is_some_and(|c| c.is_ascii_digit()) { format!("_{n}") } else { n }
}

/// For each OFFSETEDGE offset of the sketch, the earlier sketch curve its source circle is:
/// matched in model space (centre and radius) among the sketch features emitted so far.
/// Returns output curve id -> (source sketch feature id, source curve id). Port of `_proj_sources`.
fn proj_sources(sk: &Sketch, emitted: &[Value]) -> HashMap<String, (i64, String)> {
    let mut out = HashMap::new();
    if sk.edge_offsets.is_empty() {
        return out;
    }
    let Some(([x0, y0, _], t)) = sk.plane() else { return out };
    let flip = sk.flip_frame;
    let (x, y) = if flip { (x0.map(|c| -c), y0.map(|c| -c)) } else { (x0, y0) };
    let o = [t[0] * 1000.0, t[1] * 1000.0, t[2] * 1000.0];
    let world = |cx: f64, cy: f64| -> [f64; 3] {
        let u = if flip { -cx * 1000.0 } else { cx * 1000.0 };
        let v = cy * 1000.0;
        [o[0] + u * x[0] + v * y[0], o[1] + u * x[1] + v * y[1], o[2] + u * x[2] + v * y[2]]
    };
    let arr3 = |v: &Value| -> Option<[f64; 3]> { Some([v.get(0)?.as_f64()?, v.get(1)?.as_f64()?, v.get(2)?.as_f64()?]) };
    for e in &sk.edge_offsets {
        let wc = world(e.center.0, e.center.1);
        let mut hits: Vec<(i64, String)> = Vec::new();
        for g in emitted {
            if g["type"].as_str() != Some("sketch") || g["plane"]["type"].as_str() != Some("custom") {
                continue;
            }
            let Some(id) = g["id"].as_i64() else { continue };
            let pp = &g["plane"]["plane"];
            let (Some(origin), Some(xd), Some(yd)) = (arr3(&pp["origin"]), arr3(&pp["x_dir"]), arr3(&pp["y_dir"])) else { continue };
            let Some(pts) = g["sketch"]["points"].as_array() else { continue };
            let Some(curves) = g["sketch"]["curves"].as_array() else { continue };
            for c in curves {
                if c["type"].as_str() != Some("circle") {
                    continue;
                }
                let Some(pos) = c["c"].as_u64().and_then(|i| pts.get(i as usize)).and_then(|p| p["pos"].as_array()) else { continue };
                let (Some(px), Some(py)) = (pos.first().and_then(Value::as_f64), pos.get(1).and_then(Value::as_f64)) else { continue };
                let cc = [origin[0] + px * xd[0] + py * yd[0], origin[1] + px * xd[1] + py * yd[1], origin[2] + px * xd[2] + py * yd[2]];
                let d = ((cc[0] - wc[0]).powi(2) + (cc[1] - wc[1]).powi(2) + (cc[2] - wc[2]).powi(2)).sqrt();
                if d < 1e-6 && (c["r"].as_f64().unwrap_or(f64::NAN) - e.radius * 1000.0).abs() < 1e-6 {
                    hits.push((id, c["id"].as_str().unwrap_or("").to_string()));
                }
            }
        }
        if hits.len() == 1 {
            out.insert(e.out.clone(), hits.remove(0));
        }
    }
    out
}

/// One edge offset as the design writes it: its output circle, source circle and dimension.
struct EdgePlan {
    out: String,
    n: usize,
    ctr: u32,
    radius: f64,
    out_radius: f64,
    param: String,
    value: f64,
    reverse: bool,
    distance: f64,
    src_sketch: i64,
    src_curve: String,
}

/// The sketch's edge-referenced offsets as a native SolidCraft offset plan: None unless the sketch
/// is nothing but such offsets, each with its dim and a resolved source (port of `_edge_offset_plan`).
fn edge_offset_plan(sk: &Sketch) -> Option<Vec<EdgePlan>> {
    let entries = &sk.edge_offsets;
    let dims: Vec<&crate::features::Dim> = sk.dims.iter().filter(|d| d.cls == "sgOffsetDim").collect();
    if entries.is_empty() || dims.len() != entries.len() || sk.circles.len() != entries.len() || !sk.lines.is_empty() || !sk.arcs.is_empty() {
        return None;
    }
    let mut used = vec![false; entries.len()];
    let mut plan: Vec<EdgePlan> = Vec::new();
    for d in dims {
        let val = d.value;
        // a dim takes the entry whose backed-up distance is its value; else the next in order
        let mut pick = entries.iter().enumerate().position(|(j, e)| !used[j] && e.dist.is_some_and(|x| (x - val.abs()).abs() < 1e-7));
        if pick.is_none() {
            pick = (0..entries.len()).find(|&j| !used[j]);
        }
        let p = pick?;
        used[p] = true;
        let e = &entries[p];
        let n = e.out.strip_prefix('c')?.parse::<usize>().ok()?.checked_sub(1)?;
        let &(ctr, r_out) = sk.circles.get(n)?;
        let &cpt = sk.points.get(&ctr)?;
        if dist(cpt, e.center) > 1e-7 {
            return None;
        }
        let &(src_sketch, ref src_curve) = sk.proj_sources.get(&e.out)?;
        plan.push(EdgePlan {
            out: e.out.clone(),
            n,
            ctr,
            radius: e.radius,
            out_radius: r_out,
            param: param_name(&sk.name, &d.name),
            value: round(val * 1000.0, 9),
            reverse: r_out > e.radius,
            distance: round((e.radius - r_out) * 1000.0, 9),
            src_sketch,
            src_curve: src_curve.clone(),
        });
    }
    let ctrs: HashSet<u32> = plan.iter().map(|p| p.ctr).collect();
    if ctrs.len() != plan.len() {
        return None;
    }
    Some(plan)
}

/// The sketch as SolidCraft's own offsets: each source circle an earlier sketch's curve projected
/// in (a project link), each output circle the offset SolidCraft makes from it, driven by the
/// SolidWorks offset dimension (port of `_offset_sketch_feature`).
fn offset_sketch_feature(sk: &mut Sketch, fid: i64, plan: &[EdgePlan]) -> Value {
    let ([x, y, _n], t) = sk.plane().expect("a sketch with a plane");
    let flip = sk.flip_frame;
    let (x, y) = if flip { (x.map(|c| -c), y.map(|c| -c)) } else { (x, y) };
    let points = sk.points.clone();
    let construction = sk.construction_circles.clone();
    let n_out = sk.circles.len();
    let circles = sk.circles.clone();
    let mut pts: Vec<Value> = vec![json!({"fixed": true, "id": "origin", "pos": [0.0, 0.0]})];
    let mut index: IndexMap<u32, usize> = IndexMap::new();
    let pt = |pid: u32, link: Option<String>, pts: &mut Vec<Value>, index: &mut IndexMap<u32, usize>| -> usize {
        if let Some(&i) = index.get(&pid) {
            return i;
        }
        let (u, v) = points[&pid];
        let mut p = json!({"fixed": true, "id": format!("p{}", pts.len()),
                           "pos": [if flip { -u * 1000.0 } else { u * 1000.0 }, v * 1000.0]});
        if let Some(l) = link {
            p["link"] = json!(l);
        }
        let i = pts.len();
        index.insert(pid, i);
        pts.push(p);
        i
    };
    let (mut curves, mut links, mut offsets, mut cons, mut params): (Vec<Value>, Vec<Value>, Vec<Value>, Vec<Value>, Vec<Value>) =
        (Vec::new(), Vec::new(), Vec::new(), Vec::new(), Vec::new());
    for (i, e) in plan.iter().enumerate() {
        let c = pt(e.ctr, Some(format!("j{}", i + 1)), &mut pts, &mut index);
        let sid = format!("c{}", n_out + i + 1);
        curves.push(json!({"c": c, "construction": true, "id": sid, "link": format!("j{}", i + 1),
                           "r": e.radius * 1000.0, "type": "circle"}));
        links.push(json!({"id": format!("j{}", i + 1), "kind": "project",
                          "source": {"curve": e.src_curve, "sketch": e.src_sketch, "type": "sketch_curve"}}));
        offsets.push(json!({"closed": true, "distance": e.distance, "outputs": [e.out], "sources": [[sid, true]]}));
        cons.push(json!({"id": format!("k{}", i + 1), "output": e.out, "param": e.param,
                         "reverse": e.reverse, "type": "offset_distance", "value": e.value}));
        params.push(json!({"name": e.param, "expr": repr(e.value), "model": true, "unit": "mm"}));
    }
    for e in plan {
        let c = pt(e.ctr, None, &mut pts, &mut index);
        let r = circles.get(e.n).map_or(e.out_radius, |c| c.1);
        curves.push(json!({"c": c, "construction": construction.contains(&e.n), "id": e.out,
                           "r": r * 1000.0, "type": "circle"}));
    }
    let plane = json!({"type": "custom", "plane": {"origin": [t[0] * 1000.0, t[1] * 1000.0, t[2] * 1000.0], "x_dir": x, "y_dir": y}});
    let (k, j, c, p) = (cons.len(), links.len(), curves.len(), pts.len() - 1);
    sk.params = params;
    json!({"id": fid, "name": sk.name, "plane": plane, "suppressed": false, "type": "sketch",
           "sketch": {"constraints": cons, "curves": curves, "links": links, "offsets": offsets, "points": pts,
                      "counters": {"a": 0, "c": c, "j": j, "k": k, "l": 0, "p": p}}})
}

/// A sketch drawn with SolidWorks' Offset Entities from curves backed up in the same sketch:
/// source lines/arcs as construction geometry, each output curve a SolidCraft `offsets` entry and
/// an `offset_distance` constraint driven by the sketch's offset dimension (port of
/// `_local_offset_sketch_feature`).
fn local_offset_sketch_feature(sk: &mut Sketch, fid: i64, plan: &[LocalOffset]) -> Value {
    let ([x0, y0, _n], t) = sk.plane().expect("a sketch with a plane");
    let flip = sk.flip_frame;
    let (x, y) = if flip { (x0.map(|c| -c), y0.map(|c| -c)) } else { (x0, y0) };
    let plan = plan.to_vec();
    let points = sk.points.clone();
    let mut pts: Vec<Value> = Vec::new();
    let mut index: IndexMap<(i64, i64), usize> = IndexMap::new();
    let pt = |pos: (f64, f64), fixed: bool, pts: &mut Vec<Value>, index: &mut IndexMap<(i64, i64), usize>| -> usize {
        let key = key9(pos);
        if let Some(&i) = index.get(&key) {
            return i;
        }
        let i = pts.len();
        index.insert(key, i);
        pts.push(json!({"fixed": fixed, "id": format!("p{i}"),
                        "pos": [if flip { -pos.0 * 1000.0 } else { pos.0 * 1000.0 }, pos.1 * 1000.0]}));
        i
    };
    let mut curves: Vec<Value> = Vec::new();
    for (i, e) in plan.iter().enumerate() {
        let sid = format!("s{}", i + 1);
        if e.kind == "arc" {
            let (a, b, c) = (pt(e.src[0], true, &mut pts, &mut index),
                             pt(e.src[1], true, &mut pts, &mut index),
                             pt(e.src[2], true, &mut pts, &mut index));
            curves.push(json!({"a": a, "b": b, "c": c, "construction": true, "id": sid, "type": "arc"}));
        } else {
            let (a, b) = (pt(e.src[0], true, &mut pts, &mut index),
                          pt(e.src[1], true, &mut pts, &mut index));
            curves.push(json!({"a": a, "b": b, "construction": true, "id": sid, "type": "line"}));
        }
    }
    for e in &plan {
        if let Some(n) = e.out.strip_prefix('a').and_then(|s| s.parse::<usize>().ok()).map(|n| n - 1) {
            let (a, c, ctr) = sk.arcs[n];
            let (a, c) = arc_ends(sk, a, c, ctr);
            let (ia, ic, ictr) = (pt(points[&a], false, &mut pts, &mut index),
                                  pt(points[&c], false, &mut pts, &mut index),
                                  pt(points[&ctr], false, &mut pts, &mut index));
            curves.push(json!({"a": ia, "b": ic, "c": ictr, "construction": false,
                               "id": e.out, "type": "arc"}));
        } else if let Some(n) = e.out.strip_prefix('l').and_then(|s| s.parse::<usize>().ok()).map(|n| n - 1) {
            let (a, c) = sk.lines[n];
            let (ia, ic) = (pt(points[&a], false, &mut pts, &mut index),
                            pt(points[&c], false, &mut pts, &mut index));
            curves.push(json!({"a": ia, "b": ic, "construction": false,
                               "id": e.out, "type": "line"}));
        }
    }
    let offsets: Vec<Value> = plan.iter().enumerate().map(|(i, e)| json!({
        "closed": false, "distance": round(e.distance * 1000.0, 9),
        "outputs": [e.out], "sources": [[format!("s{}", i + 1), true]]
    })).collect();
    let value = round(plan[0].value, 9);
    let param = param_name(&sk.name, "D1");
    let cons: Vec<Value> = plan.iter().enumerate().map(|(i, e)| json!({
        "id": format!("k{}", i + 1), "output": e.out, "param": param,
        "reverse": false, "value": value, "type": "offset_distance"
    })).collect();
    sk.params = vec![json!({"name": param, "expr": repr(value), "model": true, "unit": "mm"})];
    let plane = json!({"type": "custom", "plane": {"origin": [t[0] * 1000.0, t[1] * 1000.0, t[2] * 1000.0],
                                                    "x_dir": x, "y_dir": y}});
    let (k, p) = (cons.len(), pts.len() - 1);
    let counters = json!({"a": curves.iter().filter(|c| c["type"] == "arc").count(),
                          "c": 0, "k": k, "l": curves.iter().filter(|c| c["type"] == "line").count(), "p": p});
    json!({"id": fid, "name": sk.name, "plane": plane, "suppressed": false, "type": "sketch",
           "sketch": {"constraints": cons, "curves": curves, "offsets": offsets, "points": pts,
                      "counters": counters}})
}

/// A SolidCraft sketch feature: the sketch on a custom plane (origin, x and y directions in
/// model space, mm), its points and curves. Sets the sketch's params, offsets, skips.
pub fn sketch_feature(sk: &mut Sketch, fid: i64, constraints: bool) -> Value {
    let ([x, y, _n], t) = sk.plane().expect("a sketch with a plane");
    if constraints {
        if let Some(plan) = edge_offset_plan(sk) {
            return offset_sketch_feature(sk, fid, &plan);
        }
        if !sk.local_offsets.is_empty() {
            let plan = sk.local_offsets.clone();
            return local_offset_sketch_feature(sk, fid, &plan);
        }
    }
    // the frame turned a half turn: a face plane's x and y directions may be read either way
    // round, and the turn puts the sketch on the plane origin's other side
    let (x, y) = if sk.flip_frame { (x.map(|c| -c), y.map(|c| -c)) } else { (x, y) };
    let mut pts: Vec<Value> = vec![json!({"fixed": true, "id": "origin", "pos": [0.0, 0.0]})];
    let mut index: IndexMap<u32, usize> = IndexMap::new();
    let points = sk.points.clone();
    let origin_points = sk.origin_points.clone();
    let pt = |pid: u32, pts: &mut Vec<Value>, index: &mut IndexMap<u32, usize>| -> usize {
        if let Some(&i) = index.get(&pid) {
            return i;
        }
        let (u, v) = points[&pid];
        if (pid == 1 || origin_points.contains(&pid)) && u.abs() < 1e-12 && v.abs() < 1e-12 {
            index.insert(pid, 0); // SolidWorks' point 1 and an external origin ref are the sketch origin
            return 0;
        }
        let i = pts.len();
        index.insert(pid, i);
        pts.push(json!({"fixed": false, "id": format!("p{pid}"), "pos": [u * 1000.0, v * 1000.0]}));
        i
    };
    let mut curves: Vec<Value> = Vec::new();
    for (n, &(a, c)) in sk.lines.iter().enumerate() {
        let (ia, ic) = (pt(a, &mut pts, &mut index), pt(c, &mut pts, &mut index));
        curves.push(json!({"a": ia, "b": ic, "construction": sk.construction.contains(&n), "id": format!("l{}", n + 1), "type": "line"}));
    }
    for (n, &(a, c, ctr)) in sk.arcs.iter().enumerate() {
        let (a, c) = arc_ends(sk, a, c, ctr);
        let (ia, ic, ictr) = (pt(a, &mut pts, &mut index), pt(c, &mut pts, &mut index), pt(ctr, &mut pts, &mut index));
        curves.push(json!({"a": ia, "b": ic, "c": ictr, "construction": sk.construction_arcs.contains(&n), "id": format!("a{}", n + 1), "type": "arc"}));
    }
    for (n, &(ctr, r)) in sk.circles.iter().enumerate() {
        let ic = pt(ctr, &mut pts, &mut index);
        curves.push(json!({"c": ic, "construction": sk.construction_circles.contains(&n), "id": format!("c{}", n + 1), "r": r * 1000.0, "type": "circle"}));
    }
    let mut ids: Vec<u32> = sk.points.keys().copied().collect();
    ids.sort();
    for pid in ids {
        pt(pid, &mut pts, &mut index);
    }
    if sk.flip_frame {
        // the sketch mirrored back across the turned frame: the same place as the plane's own
        // frame with its y direction the other way
        for p in &mut pts {
            if let Some(pos) = p.get_mut("pos").and_then(Value::as_array_mut) {
                if let Some(Some(u)) = pos.first().map(Value::as_f64) {
                    pos[0] = json!(-u);
                }
            }
        }
    }
    let plane = json!({"type": "custom", "plane": {"origin": [t[0] * 1000.0, t[1] * 1000.0, t[2] * 1000.0], "x_dir": x, "y_dir": y}});
    let (cons, params) = if constraints { sketch_constraints(sk, &index, &mut curves) } else { (vec![], vec![]) };
    sk.params = params;
    let k = cons.len();
    let mut body = json!({"constraints": cons, "curves": curves, "points": pts,
                          "counters": {"a": sk.arcs.len(), "c": sk.circles.len(), "k": k, "l": sk.lines.len()}});
    if let Some(t) = &sk.text {
        body["links"] = json!([text_link(t)]);
    }
    json!({"id": fid, "name": sk.name, "plane": plane, "suppressed": false, "type": "sketch",
           "sketch": body})
}

/// A SolidCraft text link for a sketch text: the words, font, capital height and anchor.
/// SolidCraft lays the letters out from the font (the design keeps no glyph curves), the way
/// SolidWorks draws them from the same font. `<rNNN>` is the text's rotation, stored in radians;
/// a rotated text is centred on its anchor, as SolidWorks' own display outline is.
fn text_link(t: &SketchText) -> Value {
    let mm = |v: f64| (v * 1e12).round() / 1e9;
    let mut source = json!({"type": "text", "text": t.text, "font": t.font,
                            "height": mm(t.height),
                            "at": [mm(t.at.0), mm(t.at.1)],
                            "angle": (t.angle.to_radians() * 1e12).round() / 1e12});
    if t.angle != 0.0 {
        source["style"] = json!({"align": "center"});
    }
    json!({"id": "j1", "kind": "text", "source": source})
}

fn curve_key(kind: &str, h: u32) -> (String, u16) {
    (kind.to_string(), h as u16)
}

fn dimension_point_options(handles: &[Handle], p: &IndexMap<u32, (f64, f64)>, order: &[u32], mode: &str) -> Vec<Vec<u32>> {
    let mut seen = HashSet::new();
    let mut out = Vec::new();
    for h in handles {
        if h.cls != "sgPointHandle" || !seen.insert((h.cls.clone(), h.id)) {
            continue;
        }
        let mut options = Vec::new();
        if mode == "offset" {
            if let Some(pid) = h.id.checked_add(1).filter(|pid| p.contains_key(pid)) {
                options.push(pid);
            }
        } else if mode == "direct" {
            if h.id == 0 || p.contains_key(&h.id) {
                options.push(h.id);
            }
        } else if mode == "position1" && h.id == 0 {
            options.push(0);
        } else {
            let index = if mode == "position1" { h.id.checked_sub(1).map(|v| v as usize) } else { Some(h.id as usize) };
            if let Some(pid) = index.and_then(|index| order.get(index)).filter(|pid| **pid == 0 || p.contains_key(*pid)) {
                options.push(*pid);
            }
        }
        out.push(options);
    }
    out
}

fn point_distance(cls: &str, val: f64, a: u32, b: u32, p: &IndexMap<u32, (f64, f64)>, pidx: impl Fn(u32) -> Option<usize>) -> Option<Map<String, Value>> {
    let ((ax, ay), (bx, by)) = (p[&a], p[&b]);
    let (pi, qi) = (pidx(a)?, pidx(b)?);
    if cls == "sgPntPntHorDist" {
        if ((bx - ax).abs() - val).abs() < 1e-9 {
            let (a, b) = if bx >= ax { (pi, qi) } else { (qi, pi) };
            return Some(obj(json!({"type": "distance_x", "p": a, "q": b})));
        }
        return None;
    }
    if cls == "sgPntPntVertDist" {
        if ((by - ay).abs() - val).abs() < 1e-9 {
            let (a, b) = if by >= ay { (pi, qi) } else { (qi, pi) };
            return Some(obj(json!({"type": "distance_y", "p": a, "q": b})));
        }
        return None;
    }
    if ((bx - ax).hypot(by - ay) - val).abs() < 1e-9 {
        return Some(obj(json!({"type": "distance", "p": pi, "q": qi})));
    }
    None
}

/// The sketch's dimensions as SolidCraft driving dimensions, each with a model parameter named
/// after the SolidWorks one; a dimension whose value doesn't match a reading is left out.
/// The dimension loop, run twice: phase 1 with the point handles' curve table and the
/// value searches; phase 2 (per unwritten dimension, with the curve records' numbering
/// overlaid) without them — they ran in phase 1, and the materialized record curves
/// would only add candidates.
#[allow(clippy::too_many_arguments)]
fn run_dims(sk: &mut Sketch, dims: &[crate::features::Dim], index: &IndexMap<u32, usize>, curves: &mut Vec<Value>,
            cons: &mut Vec<Value>, params: &mut Vec<Value>,
            offset_done: &mut HashSet<String>, origin_horizontal: bool, phase2: bool, record_skips: bool) -> Vec<crate::features::Dim> {
    let mut unwritten: Vec<crate::features::Dim> = Vec::new();
    let cindex: HashMap<String, usize> = curves.iter().enumerate().map(|(n, c)| (c["id"].as_str().unwrap().to_string(), n)).collect();
    let mut p = sk.points.clone();
    p.entry(0).or_insert((0.0, 0.0));
    let order = if sk.point_order.is_empty() { sk.points.keys().copied().collect::<Vec<_>>() } else { sk.point_order.clone() };
    let mut origin: Vec<u32> = vec![0];
    origin.extend(p.iter().filter(|(pid, (u, v))| (**pid == 1 || sk.origin_points.contains(*pid)) && u.abs() < 1e-12 && v.abs() < 1e-12).map(|(k, _)| *k));
    let pidx = |pid: u32| -> Option<usize> { if origin.contains(&pid) { Some(0) } else { index.get(&pid).copied() } };
    for d in dims.iter().cloned() {
        let mut curve_seen = HashSet::new();
        let mut crv: Vec<(String, u16)> = d
            .handles
            .iter()
            .filter(|h| h.cls == "sgLineHandle" || h.cls == "sgArcHandle")
            .map(|h| curve_key(if h.cls == "sgLineHandle" { "line" } else { "arc" }, h.id))
            .filter(|key| curve_seen.insert(key.clone()))
            .collect();
        // a handle whose class wasn't read takes the curve table's, where exactly one fits
        for h in d.handles.iter().filter(|h| h.cls.is_empty()) {
            let (lk, ak) = (curve_key("line", h.id), curve_key("arc", h.id));
            let (has_l, has_a) = (sk.curve_of.contains_key(&lk), sk.curve_of.contains_key(&ak));
            if has_l != has_a {
                let key = if has_l { lk } else { ak };
                if !crv.contains(&key) {
                    crv.push(key);
                }
            }
        }
        let (val, cls) = (d.value, d.cls.as_str());
        let mm = val * 1000.0;
        let mut con: Option<Map<String, Value>> = None;
        if origin_horizontal && ["sgLLDist", "sgPntLineDist"].contains(&cls) && crv.iter().any(|(kind, h)| kind == "line" && *h == 0) {
            let factor = if sk.diameter_names.contains(&d.name) { 2.0 } else { 1.0 };
            if cls == "sgLLDist" {
                let other: Vec<String> = crv.iter().filter(|(_, h)| *h != 0 && sk.curve_of.contains_key(&("line".into(), *h))).map(|(_kind, h)| sk.curve_of[&("line".into(), *h)].clone()).collect();
                if other.len() == 1 && other[0].starts_with('l') && cindex.contains_key(&other[0]) {
                    if let Some(&(a, b)) = other[0][1..].parse::<usize>().ok().and_then(|n| sk.lines.get(n.saturating_sub(1))) {
                        if (p[&a].1 - p[&b].1).abs() < 1e-9 {
                            for pid in [a, b] {
                                if (p[&pid].1.abs() * factor - val.abs()).abs() < 1e-9 {
                                    if let Some(pi) = pidx(pid) {
                                        let (first, second) = if p[&pid].1 >= 0.0 { (0, pi) } else { (pi, 0) };
                                        con = Some(obj(json!({"type": "distance_y", "p": first, "q": second})));
                                        break;
                                    }
                                }
                            }
                        }
                    }
                }
            } else {
                let pts = dimension_point_options(&d.handles, &p, &order, "offset");
                if pts.len() == 1 && pts[0].len() == 1 {
                    let pid = pts[0][0];
                    if (p[&pid].1.abs() * factor - val.abs()).abs() < 1e-9 {
                        if let Some(pi) = pidx(pid) {
                            let (first, second) = if p[&pid].1 >= 0.0 { (0, pi) } else { (pi, 0) };
                            con = Some(obj(json!({"type": "distance_y", "p": first, "q": second})));
                        }
                    }
                }
            }
            if con.is_some() && factor == 2.0 {
                let pname = param_name(&sk.name, &d.name);
                let radial = format!("{pname}_radial");
                let mut c = con.take().unwrap();
                c.insert("id".into(), json!(format!("k{}", cons.len() + 1)));
                c.insert("param".into(), json!(radial.clone()));
                c.insert("value".into(), json!(round(mm.abs() / 2.0, 9)));
                cons.push(Value::Object(c));
                params.push(json!({"name": pname.clone(), "expr": repr(round(mm, 9)), "model": true, "unit": "mm"}));
                params.push(json!({"name": radial, "expr": format!("{pname} / 2"), "model": true, "unit": "mm"}));
                continue;
            }
        } else if ["sgPntPntDist", "sgPntPntHorDist", "sgPntPntVertDist"].contains(&cls) && !crv.iter().any(|(kind, _)| kind == "arc")
            && (crv.is_empty() || !crv.iter().all(|(kind, _)| kind == "line")) {
            for mode in ["offset", "direct", "position", "position1"] {
                let pts = dimension_point_options(&d.handles, &p, &order, mode);
                let mut matches = IndexMap::new();
                if pts.len() == 2 && pts.iter().all(|options| !options.is_empty()) {
                    for &a in &pts[0] {
                        for &b in &pts[1] {
                            if let Some(candidate) = point_distance(cls, val, a, b, &p, pidx) {
                                if let Ok(key) = serde_json::to_string(&candidate) {
                                    matches.entry(key).or_insert(candidate);
                                }
                            }
                        }
                    }
                }
                let matched = !matches.is_empty();
                if matches.len() == 1 {
                    con = matches.into_iter().next().map(|(_, value)| value);
                }
                if matched {
                    break;
                }
            }
        } else if cls == "sgPntPntDist" && crv.len() == 2 && crv.iter().all(|(kind, h)| kind == "arc" && sk.curve_of.contains_key(&(kind.clone(), *h))) {
            let mut centres = Vec::new();
            for curve in &crv {
                let cid = &sk.curve_of[curve];
                if cid.starts_with('a') {
                    if let Some(&(_a, _b, ctr)) = cid[1..].parse::<usize>().ok().and_then(|n| sk.arcs.get(n.saturating_sub(1))) {
                        centres.push(ctr);
                    }
                } else if cid.starts_with('c') {
                    if let Some(&(ctr, _r)) = cid[1..].parse::<usize>().ok().and_then(|n| sk.circles.get(n.saturating_sub(1))) {
                        centres.push(ctr);
                    }
                }
            }
            if centres.len() == 2 && centres[0] != centres[1] {
                con = point_distance(cls, val, centres[0], centres[1], &p, pidx);
            }
        } else if ["sgPntPntDist", "sgPntPntHorDist", "sgPntPntVertDist"].contains(&cls)
            && crv.len() == 1 && crv[0].0 == "arc" && d.handles.iter().any(|h| h.cls == "sgPointHandle") {
            let cid = sk.curve_of.get(&("arc".to_string(), crv[0].1)).cloned();
            let centre = cid.and_then(|cid| {
                if cid.starts_with('c') {
                    cid[1..].parse::<usize>().ok().and_then(|n| sk.circles.get(n.saturating_sub(1))).map(|c| c.0)
                } else if cid.starts_with('a') {
                    cid[1..].parse::<usize>().ok().and_then(|n| sk.arcs.get(n.saturating_sub(1))).map(|&(_, _, ctr)| ctr)
                } else {
                    None
                }
            });
            if let Some(centre) = centre {
                for mode in ["offset", "direct", "position", "position1"] {
                    let pts = dimension_point_options(&d.handles, &p, &order, mode);
                    let mut matches = IndexMap::new();
                    if pts.len() == 1 {
                        for &a in &pts[0] {
                            if let Some(candidate) = point_distance(cls, val, a, centre, &p, pidx) {
                                if let Ok(key) = serde_json::to_string(&candidate) {
                                    matches.entry(key).or_insert(candidate);
                                }
                            }
                        }
                    }
                    let matched = !matches.is_empty();
                    if matches.len() == 1 {
                        con = matches.into_iter().next().map(|(_, value)| value);
                    }
                    if matched {
                        break;
                    }
                }
            }
        } else if cls == "sgPntPntDist" && crv.len() == 2 && crv.iter().all(|(kind, _)| kind == "line") {
            let mut matches = Vec::new();
            for curve in &crv {
                if let Some(cid) = sk.curve_of.get(curve).filter(|cid| cid.starts_with('l')) {
                    if let Some(&(a, b)) = cid[1..].parse::<usize>().ok().and_then(|n| sk.lines.get(n.saturating_sub(1))) {
                        if (dist(p[&a], p[&b]) - val).abs() < 1e-9 {
                            matches.push((a, b));
                        }
                    }
                }
            }
            if matches.len() == 1 {
                con = point_distance(cls, val, matches[0].0, matches[0].1, &p, pidx);
            } else if crv.len() == 2 && crv.iter().all(|curve| sk.curve_of.contains_key(curve)) {
                let cids = crv.iter().map(|curve| sk.curve_of[curve].clone()).collect::<Vec<_>>();
                if cids[0] != cids[1] && cids.iter().all(|cid| cid.starts_with('l') && cindex.contains_key(cid)) {
                    let lines = cids.clone().into_iter().map(|cid| cid[1..].parse::<usize>().ok().and_then(|n| sk.lines.get(n.saturating_sub(1)).copied())).collect::<Vec<_>>();
                    if let [Some((a, b)), Some((c, d))] = lines.as_slice() {
                        let (pa, pb, pc, pd) = (p[a], p[b], p[c], p[d]);
                        let (u, v) = ((pb.0 - pa.0, pb.1 - pa.1), (pd.0 - pc.0, pd.1 - pc.1));
                        let (lu, lv) = (u.0.hypot(u.1), v.0.hypot(v.1));
                        if lu > 0.0 && lv > 0.0 && (u.0 * v.1 - u.1 * v.0).abs() <= 1e-9 * lu * lv {
                            for pid in [a, b] {
                                let distance = ((p[pid].0 - pc.0) * v.1 - (p[pid].1 - pc.1) * v.0).abs() / lv;
                                if (distance - val.abs()).abs() < 1e-9 {
                                    cons.push(json!({"type": "parallel", "a": cindex[&cids[0]], "b": cindex[&cids[1]], "id": format!("k{}", cons.len() + 1)}));
                                    con = Some(obj(json!({"type": "point_line_distance", "p": pidx(*pid).unwrap(), "l": cindex[&cids[1]]})));
                                    break;
                                }
                            }
                        }
                    }
                }
            }
        } else if cls == "sgCircleDim" && crv.len() == 1 && crv[0].0 == "arc" && sk.curve_of.contains_key(&crv[0]) {
            let cid = sk.curve_of[&crv[0]].clone();
            let c = &curves[cindex[&cid]];
            let mut r = c.get("r").and_then(Value::as_f64);
            if r.is_none() {
                // an arc: its radius from its points
                let ci = c["c"].as_u64().unwrap() as usize;
                let ai = c["a"].as_u64().unwrap() as usize;
                let ctr = index.iter().find(|(_, v)| **v == ci).map(|(k, _)| *k);
                let st = index.iter().find(|(_, v)| **v == ai).map(|(k, _)| *k);
                if let (Some(ctr), Some(st)) = (ctr, st) {
                    r = Some(dist(p[&st], p[&ctr]) * 1000.0);
                }
            }
            if let Some(r) = r {
                if (r - mm).abs() < 1e-6 {
                    con = Some(obj(json!({"type": "radius", "c": cindex[&cid]})));
                } else if (2.0 * r - mm).abs() < 1e-6 {
                    con = Some(obj(json!({"type": "diameter", "c": cindex[&cid]})));
                }
            }
        } else if cls == "sgPntLineDist" && crv.len() == 2 && crv.iter().any(|(kind, _)| kind == "arc") && crv.iter().any(|(kind, _)| kind == "line") && crv.iter().all(|key| sk.curve_of.contains_key(key)) {
            let arc_key = crv.iter().find(|(kind, _)| kind == "arc").unwrap();
            let line_key = crv.iter().find(|(kind, _)| kind == "line").unwrap();
            let arc_cid = &sk.curve_of[arc_key];
            let line_cid = &sk.curve_of[line_key];
            let centre = if arc_cid.starts_with('a') {
                arc_cid[1..].parse::<usize>().ok().and_then(|n| sk.arcs.get(n.saturating_sub(1))).map(|a| a.2)
            } else if arc_cid.starts_with('c') {
                arc_cid[1..].parse::<usize>().ok().and_then(|n| sk.circles.get(n.saturating_sub(1))).map(|c| c.0)
            } else {
                None
            };
            if let (Some(centre), true) = (centre, line_cid.starts_with('l') && cindex.contains_key(line_cid)) {
                if let Some(&(a, b)) = line_cid[1..].parse::<usize>().ok().and_then(|n| sk.lines.get(n.saturating_sub(1))) {
                    let (pa, pb, p) = (p[&a], p[&b], p[&centre]);
                    let (dx, dy) = (pb.0 - pa.0, pb.1 - pa.1);
                    let length = dx.hypot(dy);
                    let distance = if length > 0.0 { ((p.0 - pa.0) * dy - (p.1 - pa.1) * dx).abs() / length } else { -1.0 };
                    if (distance - val).abs() < 1e-9 {
                        if let Some(pi) = pidx(centre) {
                            con = Some(obj(json!({"type": "point_line_distance", "p": pi, "l": cindex[line_cid]})));
                        }
                    }
                }
            }
        } else if ["sgPntLineDist", "sgPntPntDist"].contains(&cls) && crv.len() == 1 && crv[0].0 == "line" && d.handles.iter().filter(|h| h.cls == "sgPointHandle").count() == 1 {
            for mode in ["offset", "direct", "position", "position1"] {
                let pts = dimension_point_options(&d.handles, &p, &order, mode);
                let mut matches = IndexMap::new();
                for options in &pts {
                    for &pid in options {
                        for curve in &crv {
                            if curve.0 != "line" {
                                continue;
                            }
                            let Some(cid) = sk.curve_of.get(curve) else { continue };
                            let Some(&ci) = cindex.get(cid) else { continue };
                            let Some(&(a, b)) = cid[1..].parse::<usize>().ok().and_then(|n| sk.lines.get(n.saturating_sub(1))) else { continue };
                            let (pa, pb) = (p[&a], p[&b]);
                            let (dx, dy) = (pb.0 - pa.0, pb.1 - pa.1);
                            let length = dx.hypot(dy);
                            let distance = if length > 0.0 { ((p[&pid].0 - pa.0) * dy - (p[&pid].1 - pa.1) * dx).abs() / length } else { -1.0 };
                            if let Some(pi) = pidx(pid) {
                                if (distance - val).abs() < 1e-9 {
                                    let candidate = obj(json!({"type": "point_line_distance", "p": pi, "l": ci}));
                                    if let Ok(key) = serde_json::to_string(&candidate) {
                                        matches.entry(key).or_insert(candidate);
                                    }
                                }
                            }
                        }
                    }
                }
                let matched = !matches.is_empty();
                if matches.len() == 1 {
                    con = matches.into_iter().next().map(|(_, value)| value);
                }
                if matched {
                    break;
                }
            }
        } else if cls == "sgAnglDim" && crv.len() == 2 && crv.iter().all(|(kind, h)| kind == "line" && sk.curve_of.contains_key(&(kind.clone(), *h))) {
            let cids = [sk.curve_of[&crv[0]].clone(), sk.curve_of[&crv[1]].clone()];
            if cids[0] != cids[1] && cids.iter().all(|cid| cid.starts_with('l') && cindex.contains_key(cid)) {
                let lines = cids.clone().map(|cid| cid[1..].parse::<usize>().ok().and_then(|n| sk.lines.get(n.saturating_sub(1)).copied()));
                if let [Some((a0, b0)), Some((a1, b1))] = lines {
                    let directions = [(a0, b0), (a1, b1)].map(|(a, b)| {
                        let (pa, pb) = (p[&a], p[&b]);
                        (pb.1 - pa.1).atan2(pb.0 - pa.0)
                    });
                    let delta = directions[1] - directions[0];
                    let turn = delta.sin().atan2(delta.cos());
                    if (turn - val).abs() < 1e-9 {
                        con = Some(obj(json!({"type": "angle", "a": cindex[&cids[0]], "b": cindex[&cids[1]], "flip": false})));
                    }
                }
            }
        } else if cls == "sgLLDist" && crv.len() == 2 && crv.iter().all(|c| sk.curve_of.contains_key(c)) {
            let cids = [sk.curve_of[&crv[0]].clone(), sk.curve_of[&crv[1]].clone()];
            if cids[0] != cids[1] && cids.iter().all(|cid| cid.starts_with('l') && cindex.contains_key(cid)) {
                let lines = cids.clone().map(|cid| cid[1..].parse::<usize>().ok().and_then(|n| sk.lines.get(n.saturating_sub(1)).copied()));
                if let [Some((a, b)), Some((c, d))] = lines {
                    let (pa, pb, pc, pd) = (p[&a], p[&b], p[&c], p[&d]);
                    let (u, v) = ((pb.0 - pa.0, pb.1 - pa.1), (pd.0 - pc.0, pd.1 - pc.1));
                    let (lu, lv) = (u.0.hypot(u.1), v.0.hypot(v.1));
                    if lu > 0.0 && lv > 0.0 && (u.0 * v.1 - u.1 * v.0).abs() <= 1e-9 * lu * lv {
                        for pid in [a, b] {
                            let distance = ((p[&pid].0 - pc.0) * v.1 - (p[&pid].1 - pc.1) * v.0).abs() / lv;
                            if (distance - val.abs()).abs() < 1e-9 {
                                if let Some(pi) = pidx(pid) {
                                    cons.push(json!({"type": "parallel", "a": cindex[&cids[0]], "b": cindex[&cids[1]], "id": format!("k{}", cons.len() + 1)}));
                                    con = Some(obj(json!({"type": "point_line_distance", "p": pi, "l": cindex[&cids[1]]})));
                                    break;
                                }
                            }
                        }
                    }
                }
            }
        }
        if !phase2
            && con.is_none()
            && ["sgPntPntDist", "sgPntPntHorDist", "sgPntPntVertDist"].contains(&cls)
            && d.handles.iter().filter(|h| h.cls == "sgPointHandle").count() == 2
        {
            // the handles resolved to no points that fit: the pair is found by the saved value —
            // two emitted point positions at exactly that measure; when several pairs share the
            // measure the first in point order is still a true dimension of the sketch
            let mut reps: IndexMap<(i64, i64), u32> = IndexMap::new();
            let mut sorted_pids: Vec<u32> = p.keys().copied().collect();
            sorted_pids.sort_unstable();
            for pid in sorted_pids {
                if pidx(pid).is_some() {
                    let key = ((p[&pid].0 * 1e9).round() as i64, (p[&pid].1 * 1e9).round() as i64);
                    reps.entry(key).or_insert(pid);
                }
            }
            let mut keys: Vec<(i64, i64)> = reps.keys().copied().collect();
            keys.sort_unstable();
            let ids: Vec<u32> = keys.iter().map(|k| reps[k]).collect();
            let mut matches: Vec<(u32, u32)> = Vec::new();
            for x in 0..ids.len() {
                for y in (x + 1)..ids.len() {
                    let (a, b) = (ids[x], ids[y]);
                    let ((ax, ay), (bx, by)) = (p[&a], p[&b]);
                    let meas = if cls == "sgPntPntDist" { (bx - ax).hypot(by - ay) } else if cls == "sgPntPntHorDist" { (bx - ax).abs() } else { (by - ay).abs() };
                    if (meas - val).abs() < 1e-9 {
                        matches.push((a, b));
                    }
                }
            }
            if !matches.is_empty() {
                con = point_distance(cls, val, matches[0].0, matches[0].1, &p, &pidx);
            }
        }
        if !phase2 && con.is_none() && cls == "sgLLDist" && crv.len() == 2 {
            // the handles named no lines read, or lines that don't fit: the pair is found by the
            // saved value instead — two emitted lines exactly parallel at exactly that distance,
            // and only one such pair
            let mut matches: Vec<(usize, usize, u32)> = Vec::new();
            for i in 0..sk.lines.len() {
                for j in (i + 1)..sk.lines.len() {
                    let (ci, cj) = (format!("l{}", i + 1), format!("l{}", j + 1));
                    if !cindex.contains_key(&ci) || !cindex.contains_key(&cj) {
                        continue;
                    }
                    let ((a, b), (c, d)) = (sk.lines[i], sk.lines[j]);
                    let (pa, pb, pc, pd) = (p[&a], p[&b], p[&c], p[&d]);
                    let (u, v) = ((pb.0 - pa.0, pb.1 - pa.1), (pd.0 - pc.0, pd.1 - pc.1));
                    let (lu, lv) = (u.0.hypot(u.1), v.0.hypot(v.1));
                    if !(lu > 0.0 && lv > 0.0 && (u.0 * v.1 - u.1 * v.0).abs() <= 1e-9 * lu * lv) {
                        continue;
                    }
                    let distances = [a, b].map(|pid| ((p[&pid].0 - pc.0) * v.1 - (p[&pid].1 - pc.1) * v.0).abs() / lv);
                    if distances.iter().all(|distance| (distance - val.abs()).abs() < 1e-9) {
                        if let Some(pid) = [a, b].into_iter().find(|pid| pidx(*pid).is_some()) {
                            matches.push((i, j, pid));
                        }
                    }
                }
            }
            if matches.len() == 1 {
                let (i, j, pid) = matches[0];
                cons.push(json!({"type": "parallel", "a": cindex[&format!("l{}", i + 1)], "b": cindex[&format!("l{}", j + 1)], "id": format!("k{}", cons.len() + 1)}));
                con = Some(obj(json!({"type": "point_line_distance", "p": pidx(pid), "l": cindex[&format!("l{}", j + 1)]})));
            }
        } if cls == "sgSkOffsetDim" {
            let pname = param_name(&sk.name, &d.name);
            let (off, lp, sources) = offset_constraints(sk, index, &cindex, val, &pname, offset_done);
            if !off.is_empty() {
                sk.offsets.push(json!({"loop": lp, "sources": sources, "param": pname, "value": round(mm, 9)}));
                for mut c in off {
                    c.insert("id".into(), json!(format!("k{}", cons.len() + 1)));
                    cons.push(Value::Object(c));
                }
                params.push(json!({"name": pname, "expr": repr(round(mm, 9)), "model": true, "unit": "mm"}));
                continue;
            }
        }
        let Some(mut c) = con else {
            if record_skips {
                sk.dims_skipped.push(format!("{} ({})", d.name, cls));
            } else {
                unwritten.push(d.clone());
            }
            continue;
        };
        let pname = param_name(&sk.name, &d.name);
        c.insert("id".into(), json!(format!("k{}", cons.len() + 1)));
        c.insert("param".into(), json!(pname));
        let is_angle = cls == "sgAnglDim";
        c.insert("value".into(), json!(if is_angle { val } else { round(mm, 9) }));
        cons.push(Value::Object(c));
        params.push(json!({"name": pname, "expr": if is_angle { format!("{} deg", repr(round(val.to_degrees(), 9))) } else { repr(round(mm, 9)) },
                           "model": true, "unit": if is_angle { "deg" } else { "mm" }}));
    }
    unwritten
}

fn sketch_constraints(sk: &mut Sketch, index: &IndexMap<u32, usize>, curves: &mut Vec<Value>) -> (Vec<Value>, Vec<Value>) {
    let mut p = sk.points.clone();
    p.entry(0).or_insert((0.0, 0.0));
    let order = if sk.point_order.is_empty() { sk.points.keys().copied().collect::<Vec<_>>() } else { sk.point_order.clone() };
    let cindex: HashMap<String, usize> = curves.iter().enumerate().map(|(n, c)| (c["id"].as_str().unwrap().to_string(), n)).collect();
    let mut cons: Vec<Value> = Vec::new();
    let mut params: Vec<Value> = Vec::new();
    sk.dims_skipped = vec![];
    sk.offsets = vec![];
    let mut offset_done: HashSet<String> = HashSet::new();
    let mut origin: Vec<u32> = vec![0];
    origin.extend(p.iter().filter(|(pid, (u, v))| (**pid == 1 || sk.origin_points.contains(*pid)) && u.abs() < 1e-12 && v.abs() < 1e-12).map(|(k, _)| *k));
    let origin_horizontal = sk.origin_external && !sk.curve_of.contains_key(&curve_key("line", 0))
        && p.iter().any(|(pid, (u, v))| *pid != 0 && u.abs() < 1e-12 && v.abs() < 1e-12)
        && sk.relations.iter().any(|r| r.kind == 4 && r.groups.iter().any(|g| g.len() == 1 && g[0].cls == "line" && g[0].id == 0));
    let pidx = |pid: u32| -> Option<usize> { if origin.contains(&pid) { Some(0) } else { index.get(&pid).copied() } };
    let mut unwritten = run_dims(sk, &sk.dims.clone(), index, curves, &mut cons, &mut params, &mut offset_done, origin_horizontal, false, false);
    // phase 2: the curve records' own numbering, per dimension — record curves are materialized
    // as construction from the file's own endpoints and overlaid for this dimension's handles
    // only, so no other dimension's reading can change
    for d in std::mem::take(&mut unwritten) {
        let mut overlay: Vec<((String, u16), String)> = Vec::new();
        for h in &d.handles {
            let kind = if h.cls == "sgLineHandle" { "line" } else if h.cls == "sgArcHandle" { "arc" } else { continue };
            let key = (kind.to_string(), h.id as u16);
            if !sk.srec_geom.contains_key(&key) {
                continue;
            }
            if !sk.srec_of.contains_key(&key) {
                let (pa, pc, pk) = sk.srec_geom[&key];
                let cid;
                if let Some(pk) = pk {
                    if pa == pc {
                        continue; // a full circle record: the circle is already emitted
                    }
                    let Some(&ik) = index.get(&pk) else { continue };
                    let dup = sk.arcs.iter().position(|&(a2, c2, k2)| k2 == pk && ((a2 == pa && c2 == pc) || (a2 == pc && c2 == pa)));
                    if let Some(n) = dup {
                        cid = format!("a{}", n + 1);
                    } else {
                        let (a2, c2) = arc_ends(sk, pa, pc, pk);
                        let (Some(&ia2), Some(&ic2)) = (index.get(&a2), index.get(&c2)) else { continue };
                        sk.arcs.push((pa, pc, pk));
                        let n = sk.arcs.len() - 1;
                        sk.construction_arcs.insert(n);
                        let new_cid = format!("a{}", n + 1);
                        curves.push(json!({"a": ia2, "b": ic2, "c": ik, "construction": true, "id": new_cid, "type": "arc"}));
                        cid = new_cid;
                    }
                } else {
                    let (Some(&ia), Some(&ic)) = (index.get(&pa), index.get(&pc)) else { continue };
                    let dup = sk.lines.iter().position(|&(a2, c2)| (a2 == pa && c2 == pc) || (a2 == pc && c2 == pa));
                    if let Some(n) = dup {
                        cid = format!("l{}", n + 1);
                    } else {
                        sk.lines.push((pa, pc));
                        let n = sk.lines.len() - 1;
                        sk.construction.insert(n);
                        let new_cid = format!("l{}", n + 1);
                        curves.push(json!({"a": ia, "b": ic, "construction": true, "id": new_cid, "type": "line"}));
                        cid = new_cid;
                    }
                }
                sk.srec_of.insert(key.clone(), cid);
            }
            overlay.push((key.clone(), sk.srec_of[&key].clone()));
        }
        if overlay.is_empty() {
            sk.dims_skipped.push(format!("{} ({})", d.name, d.cls));
            continue;
        }
        let mut saved = Vec::new();
        for (k, v) in &overlay {
            saved.push((k.clone(), sk.curve_of.get(k).cloned()));
            sk.curve_of.insert(k.clone(), v.clone());
        }
        let mut left = run_dims(sk, std::slice::from_ref(&d), index, curves, &mut cons, &mut params, &mut offset_done, origin_horizontal, true, true);
        for (k, old) in saved {
            match old {
                Some(v) => { sk.curve_of.insert(k, v); }
                None => { sk.curve_of.remove(&k); }
            }
        }
        if !left.is_empty() {
            sk.dims_skipped.push(format!("{} ({})", d.name, d.cls));
        }
    }
    for mut c in relation_constraints(sk, index, curves) {
        c.insert("id".into(), json!(format!("k{}", cons.len() + 1)));
        cons.push(Value::Object(c));
    }
    (cons, params)
}

fn obj(v: Value) -> Map<String, Value> {
    match v {
        Value::Object(m) => m,
        _ => Map::new(),
    }
}

/// An offset (`sgSkOffsetDim`) as SolidCraft constraints: parallel + point-line distance for
/// lines, concentric for arcs, tangent where an offset arc meets an offset line. Nothing if any
/// offset curve has no partner.
fn offset_constraints(
    sk: &Sketch, index: &IndexMap<u32, usize>, cindex: &HashMap<String, usize>, val: f64, pname: &str, done: &mut HashSet<String>,
) -> (Vec<Map<String, Value>>, Vec<String>, Vec<String>) {
    let p = &sk.points;
    let mut named: HashSet<Option<String>> = HashSet::new();
    for r in &sk.relations {
        for grp in &r.groups {
            for h in grp {
                if h.cls != "point" {
                    named.insert(sk.curve_of.get(&curve_key(&h.cls, h.id)).cloned());
                }
            }
        }
    }
    for d in &sk.dims {
        for h in &d.handles {
            if h.cls == "sgLineHandle" || h.cls == "sgArcHandle" {
                named.insert(sk.curve_of.get(&curve_key(if h.cls == "sgLineHandle" { "line" } else { "arc" }, h.id)).cloned());
            }
        }
    }
    let lines: IndexMap<String, (u32, u32)> =
        sk.lines.iter().enumerate().filter(|(n, _)| !sk.construction.contains(n)).map(|(n, l)| (format!("l{}", n + 1), *l)).collect();
    let mut arcs: IndexMap<String, ((f64, f64), f64)> =
        sk.arcs.iter().enumerate().map(|(n, a)| (format!("a{}", n + 1), (p[&a.2], dist(p[&a.0], p[&a.2])))).collect();
    for (n, (c, r)) in sk.circles.iter().enumerate() {
        arcs.insert(format!("c{}", n + 1), (p[c], *r));
    }
    let all: Vec<String> = lines.keys().chain(arcs.keys()).cloned().collect();
    let unnamed: BTreeSet<String> =
        all.iter().filter(|k| !named.contains(&Some((*k).clone())) && !done.contains(*k) && cindex.contains_key(*k)).cloned().collect();
    if unnamed.is_empty() {
        return (vec![], vec![], vec![]);
    }
    // the whole loop an unnamed curve is on is the offset
    let mut free: Vec<String> = Vec::new();
    for (ids, _poly) in loops(sk) {
        if ids.iter().any(|i| unnamed.contains(i)) {
            free.extend(ids.iter().filter(|k| !done.contains(*k) && cindex.contains_key(*k)).cloned());
        }
    }
    for k in &unnamed {
        if !free.contains(k) {
            free.push(k.clone());
        }
    }
    let named: HashSet<String> = all.iter().filter(|k| !free.contains(k)).cloned().collect();
    const T: f64 = 1e-7;
    let dist_pl = |q: (f64, f64), ln: (u32, u32)| -> f64 {
        let ((ax, ay), (bx, by)) = (p[&ln.0], p[&ln.1]);
        let l = (bx - ax).hypot(by - ay);
        if l != 0.0 { ((q.0 - ax) * (by - ay) - (q.1 - ay) * (bx - ax)).abs() / l } else { -1.0 }
    };
    let mut out: Vec<Map<String, Value>> = Vec::new();
    let mut sources: Vec<String> = Vec::new();
    for k in &free {
        if let Some(&(a, b)) = lines.get(k) {
            let partner = lines
                .iter()
                .find(|(k2, ln2)| named.contains(*k2) && (dist_pl(p[&a], **ln2) - val).abs() < T && (dist_pl(p[&b], **ln2) - val).abs() < T)
                .map(|(k2, _)| k2.clone());
            let Some(partner) = partner else { return (vec![], vec![], vec![]) };
            out.push(obj(json!({"type": "parallel", "a": cindex[k], "b": cindex[&partner]})));
            out.push(obj(json!({"type": "point_line_distance", "p": index[&a], "l": cindex[&partner], "param": pname, "value": round(val * 1000.0, 9)})));
            sources.push(partner);
        } else {
            let (c, r) = arcs[k];
            let partner = arcs
                .iter()
                .find(|(k2, (c2, r2))| named.contains(*k2) && dist(c, *c2) < T && ((r - r2).abs() - val).abs() < T)
                .map(|(k2, _)| k2.clone());
            let Some(partner) = partner else { return (vec![], vec![], vec![]) };
            out.push(obj(json!({"type": "concentric", "a": cindex[k], "b": cindex[&partner]})));
            sources.push(partner);
            if let Some(n) = k.strip_prefix('a') {
                let n: usize = n.parse::<usize>().unwrap() - 1;
                let (s0, e0, ctr) = sk.arcs[n];
                for (kl, &(la, lb)) in &lines {
                    if !free.contains(kl) {
                        continue;
                    }
                    for end in [s0, e0] {
                        if (end == la || end == lb) && (dist_pl(p[&ctr], (la, lb)) - r).abs() < T {
                            out.push(obj(json!({"type": "tangent", "a": cindex[k], "b": cindex[kl]})));
                        }
                    }
                }
            }
        }
    }
    done.extend(free.iter().cloned());
    (out, free, sources)
}

#[derive(Clone, Copy)]
enum Ent {
    Point(usize, (f64, f64)),
    Line(usize, ((f64, f64), (f64, f64))),
    Arc(usize, ((f64, f64), f64)),
}

impl Ent {
    fn idx(&self) -> usize {
        match self {
            Ent::Point(i, _) | Ent::Line(i, _) | Ent::Arc(i, _) => *i,
        }
    }
}

/// The sketch's relations as SolidCraft constraints (types decoded: 4 horizontal, 5 vertical,
/// 6 tangent, 7 parallel, 8 perpendicular, 9 coincident / on curve, 12 midpoint, 13 at two lines'
/// intersection, 14 / 57 equal, 27 collinear, 28 concentric, 11 symmetric, 25 / 26 level or
/// plumb), written only when they hold in the sketch as read.
fn relation_constraints_mode(sk: &mut Sketch, index: &IndexMap<u32, usize>, curves: &[Value], point_mode: &str, tol: f64, cdelta: i64, stable: bool, stable_map: Option<&HashMap<(String, u16), bool>>) -> Vec<Map<String, Value>> {
    let p = sk.points.clone();
    let order = if sk.point_order.is_empty() { sk.points.keys().copied().collect::<Vec<_>>() } else { sk.point_order.clone() };
    let cindex: HashMap<String, usize> = curves.iter().enumerate().map(|(n, c)| (c["id"].as_str().unwrap().to_string(), n)).collect();
    #[allow(non_snake_case)]
    let T: f64 = tol;
    let mut out: Vec<Map<String, Value>> = Vec::new();
    sk.relations_skipped = 0;
    let ent = |kind: &str, hid: u32, mode: &str| -> Option<Ent> {
        if kind == "sgSketch" {
            let pid = sk.raw_point_ids.get(hid as usize).copied().flatten()?;
            if !p.contains_key(&pid) || !index.contains_key(&pid) {
                return None;
            }
            return Some(Ent::Point(index[&pid], p[&pid]));
        }
        if kind == "point" {
            let pid = match mode {
                "offset" => hid.checked_add(1),
                "direct" => Some(hid),
                "position" => order.get(hid as usize).copied(),
                "rawpos" => sk.raw_point_ids.get(hid as usize).copied().flatten(),
                _ => hid.checked_sub(1).and_then(|h| order.get(h as usize).copied()),
            }?;
            if !p.contains_key(&pid) || !index.contains_key(&pid) {
                return None;
            }
            return Some(Ent::Point(index[&pid], p[&pid]));
        }
        let use_rec = stable_map.map_or(stable, |m| m.get(&(kind.to_string(), hid as u16)).copied().unwrap_or(stable));
        let key = if use_rec {
            sk.srec_of.get(&(kind.to_string(), hid as u16))?
        } else {
            sk.curve_of.get(&curve_key(kind, (hid as i64 + cdelta) as u32))?
        };
        let ci = *cindex.get(key)?;
        let n: usize = key[1..].parse::<usize>().ok()? - 1;
        match &key[..1] {
            "l" => {
                let (a, b) = sk.lines[n];
                Some(Ent::Line(ci, (p[&a], p[&b])))
            }
            "a" => {
                let (a, _b, c) = sk.arcs[n];
                Some(Ent::Arc(ci, (p[&c], dist(p[&a], p[&c]))))
            }
            _ => {
                let (c, r) = sk.circles[n];
                Some(Ent::Arc(ci, (p[&c], r)))
            }
        }
    };
    let dv = |l: ((f64, f64), (f64, f64))| (l.1 .0 - l.0 .0, l.1 .1 - l.0 .1);
    let on_line = |q: (f64, f64), l: ((f64, f64), (f64, f64))| {
        let d = dv(l);
        let n = d.0.hypot(d.1);
        n > T && ((q.0 - l.0 .0) * d.1 - (q.1 - l.0 .1) * d.0).abs() <= T * n
    };
    let cross_dot = |l1, l2| {
        let (u, v) = (dv(l1), dv(l2));
        let n = u.0.hypot(u.1) * v.0.hypot(v.1);
        if n != 0.0 { ((u.0 * v.1 - u.1 * v.0).abs() / n, (u.0 * v.0 + u.1 * v.1).abs() / n) } else { (1.0, 1.0) }
    };
    let mut skipped = 0;
    for rel in sk.relations.clone() {
        let t = rel.kind;
        for grp in &rel.groups {
            let es: Vec<Option<Ent>> = grp.iter().map(|h| ent(&h.cls, h.id, point_mode)).collect();
            if es.is_empty() || es.iter().any(Option::is_none) {
                skipped += 1;
                continue;
            }
            let es: Vec<Ent> = es.into_iter().map(Option::unwrap).collect();
            let ls: Vec<(usize, ((f64, f64), (f64, f64)))> = es.iter().filter_map(|e| if let Ent::Line(i, l) = e { Some((*i, *l)) } else { None }).collect();
            let as_: Vec<(usize, ((f64, f64), f64))> = es.iter().filter_map(|e| if let Ent::Arc(i, a) = e { Some((*i, *a)) } else { None }).collect();
            let ps: Vec<(usize, (f64, f64))> = es.iter().filter_map(|e| if let Ent::Point(i, q) = e { Some((*i, *q)) } else { None }).collect();
            let mut con: Option<Vec<Value>> = None;
            // horizontal / vertical on one or more lines: the file can store the relation with
            // several lines in one group (measured on the Idea parts), and may list points lying
            // on them too; each named line takes its own constraint, and every one must hold as read
            if (t == 4 || t == 5) && !ls.is_empty() {
                let axis = if t == 4 { 1 } else { 0 };
                if ls.iter().all(|(_, l)| { let v = dv(*l); [v.0, v.1][axis].abs() < T }) {
                    let ty = if t == 4 { "horizontal" } else { "vertical" };
                    con = Some(ls.iter().map(|(i, _)| json!({"type": ty, "l": i})).collect());
                }
            } else if t == 6 && es.len() == 2 && ps.is_empty() {
                if as_.len() == 1 && ls.len() == 1 {
                    let ((c, r), l) = (as_[0].1, ls[0].1);
                    let d = dv(l);
                    let n = d.0.hypot(d.1);
                    if n != 0.0 && (((c.0 - l.0 .0) * d.1 - (c.1 - l.0 .1) * d.0).abs() / n - r).abs() < T {
                        con = Some(vec![json!({"type": "tangent", "a": es[0].idx(), "b": es[1].idx()})]);
                    }
                } else if as_.len() == 2 {
                    let dd = dist(as_[0].1 .0, as_[1].1 .0);
                    if (dd - (as_[0].1 .1 + as_[1].1 .1)).abs() < T || (dd - (as_[0].1 .1 - as_[1].1 .1).abs()).abs() < T {
                        con = Some(vec![json!({"type": "tangent", "a": es[0].idx(), "b": es[1].idx()})]);
                    }
                }
            } else if (t == 7 || t == 8 || t == 27) && ls.len() == 2 && es.len() == 2 {
                let (c_, d_) = cross_dot(ls[0].1, ls[1].1);
                if t == 7 && c_ < T {
                    con = Some(vec![json!({"type": "parallel", "a": ls[0].0, "b": ls[1].0})]);
                } else if t == 8 && d_ < T {
                    con = Some(vec![json!({"type": "perpendicular", "a": ls[0].0, "b": ls[1].0})]);
                } else if t == 27 && c_ < T && on_line(ls[1].1 .0, ls[0].1) {
                    con = Some(vec![json!({"type": "collinear", "a": ls[0].0, "b": ls[1].0})]);
                }
            } else if (t == 14 || t == 56 || t == 57) && es.len() == 2 && ps.is_empty() {
                if ls.len() == 2 {
                    let (a, b) = (dv(ls[0].1), dv(ls[1].1));
                    if (a.0.hypot(a.1) - b.0.hypot(b.1)).abs() < T {
                        con = Some(vec![json!({"type": "equal", "a": ls[0].0, "b": ls[1].0})]);
                    }
                } else if as_.len() == 2 && (as_[0].1 .1 - as_[1].1 .1).abs() < T {
                    con = Some(vec![json!({"type": "equal", "a": as_[0].0, "b": as_[1].0})]);
                }
            } else if t == 28 && as_.len() == 2 && es.len() == 2 && dist(as_[0].1 .0, as_[1].1 .0) < T {
                con = Some(vec![json!({"type": "concentric", "a": as_[0].0, "b": as_[1].0})]);
            } else if (t == 9 || t == 12) && es.len() == 2 {
                if ps.len() == 2 && dist(ps[0].1, ps[1].1) < T && ps[0].0 != ps[1].0 {
                    con = Some(vec![json!({"type": "coincident", "p": ps[0].0, "q": ps[1].0})]);
                } else if ps.len() == 1 && ls.len() == 1 && on_line(ps[0].1, ls[0].1) {
                    let l = ls[0].1;
                    let m = ((l.0 .0 + l.1 .0) / 2.0, (l.0 .1 + l.1 .1) / 2.0);
                    con = Some(vec![if t == 12 && dist(ps[0].1, m) < T {
                        json!({"type": "midpoint", "p": ps[0].0, "l": ls[0].0})
                    } else {
                        json!({"type": "point_on_curve", "p": ps[0].0, "c": ls[0].0})
                    }]);
                } else if ps.len() == 1 && as_.len() == 1 && (dist(ps[0].1, as_[0].1 .0) - as_[0].1 .1).abs() < T {
                    con = Some(vec![json!({"type": "point_on_curve", "p": ps[0].0, "c": as_[0].0})]);
                }
            } else if t == 13 && ps.len() == 1 && ls.len() + as_.len() == 2 && es.len() == 3
                && ls.iter().all(|l| on_line(ps[0].1, l.1))
                && as_.iter().all(|a| ((ps[0].1 .0 - a.1 .0 .0).hypot(ps[0].1 .1 - a.1 .0 .1) - a.1 .1).abs() < T)
            {
                // a point at two curves' intersection: on both lines and/or arcs
                con = Some(ls.iter().map(|l| json!({"type": "point_on_curve", "p": ps[0].0, "c": l.0}))
                    .chain(as_.iter().map(|a| json!({"type": "point_on_curve", "p": ps[0].0, "c": a.0})))
                    .collect());
            } else if t == 11 && ps.len() == 2 && ls.len() == 1 {
                let (a, b) = (ps[0].1, ps[1].1);
                let m = ((a.0 + b.0) / 2.0, (a.1 + b.1) / 2.0);
                let ab = (b.0 - a.0, b.1 - a.1);
                let d = dv(ls[0].1);
                if on_line(m, ls[0].1) && (ab.0 * d.0 + ab.1 * d.1).abs() < T * ab.0.hypot(ab.1).max(T) * d.0.hypot(d.1) {
                    con = Some(vec![json!({"type": "symmetric", "p": ps[0].0, "q": ps[1].0, "l": ls[0].0})]);
                }
            } else if t == 11 && as_.len() == 2 && ls.len() == 1 && es.len() == 3 {
                // arcs symmetric about a line: their centres mirror in it and their radii are
                // equal. The centres are written as the sketch points they are.
                let ((c1, r1), (c2, r2)) = (as_[0].1, as_[1].1);
                let m = ((c1.0 + c2.0) / 2.0, (c1.1 + c2.1) / 2.0);
                let ab = (c2.0 - c1.0, c2.1 - c1.1);
                let d = dv(ls[0].1);
                let p1 = p.iter().find(|(k, v)| **v == c1 && index.contains_key(*k)).map(|(k, _)| *k);
                let p2 = p.iter().find(|(k, v)| **v == c2 && index.contains_key(*k)).map(|(k, _)| *k);
                if let (Some(p1), Some(p2)) = (p1, p2) {
                    if (r1 - r2).abs() < T
                        && on_line(m, ls[0].1)
                        && (ab.0 * d.0 + ab.1 * d.1).abs() < T * ab.0.hypot(ab.1).max(T) * d.0.hypot(d.1)
                    {
                        con = Some(vec![json!({"type": "symmetric", "p": index[&p1], "q": index[&p2], "l": ls[0].0}),
                                        json!({"type": "equal", "a": as_[0].0, "b": as_[1].0})]);
                    }
                }
            } else if (t == 25 || t == 26) && ps.len() == 2 && es.len() == 2 {
                if (ps[0].1 .1 - ps[1].1 .1).abs() < T {
                    con = Some(vec![json!({"type": "horizontal_points", "p": ps[0].0, "q": ps[1].0})]);
                } else if (ps[0].1 .0 - ps[1].1 .0).abs() < T {
                    con = Some(vec![json!({"type": "vertical_points", "p": ps[0].0, "q": ps[1].0})]);
                }
            }
            match con {
                None => skipped += 1,
                Some(cs) => out.extend(cs.into_iter().map(obj)),
            }
        }
    }
    sk.relations_skipped = skipped;
    // one constraint once (a relation can be stored twice)
    let mut seen: HashSet<String> = HashSet::new();
    out.into_iter()
        .filter(|c| {
            let mut items: Vec<(&String, &Value)> = c.iter().collect();
            items.sort_by(|a, b| a.0.cmp(b.0));
            seen.insert(serde_json::to_string(&items).unwrap())
        })
        .collect()
}

fn relation_constraints(sk: &mut Sketch, index: &IndexMap<u32, usize>, curves: &mut Vec<Value>) -> Vec<Map<String, Value>> {
    let mut out = Vec::new();
    let mut skipped = 0;
    sk.relations_written = 0;
    // curve records a relation references, materialized as construction lines from the file's
    // own endpoints (after the dimensions are written, so they cannot disturb them); the
    // relation's own geometry check then decides whether its handle means such a record
    {
        let mut want: std::collections::BTreeSet<(String, u16)> = std::collections::BTreeSet::new();
        for rel in &sk.relations {
            if rel.kind == 16 {
                continue; // OFFSETEDGE: its handles are entity handles, not this sketch's curves
            }
            for g in &rel.groups {
                for h in g {
                    if h.cls == "line" || h.cls == "arc" {
                        want.insert((h.cls.clone(), h.id as u16));
                    }
                }
            }
        }
        for key in want {
            if sk.srec_of.contains_key(&key) {
                continue;
            }
            let Some(&(pa, pc, pk)) = sk.srec_geom.get(&key) else { continue };
            let (Some(&ia), Some(&ic)) = (index.get(&pa), index.get(&pc)) else { continue };
            if let Some(pk) = pk {
                if pa == pc {
                    continue;
                }
                let (Some(&ik),) = (index.get(&pk),) else { continue };
                let dup = sk.arcs.iter().position(|&(a2, c2, k2)| k2 == pk && ((a2 == pa && c2 == pc) || (a2 == pc && c2 == pa)));
                if let Some(n) = dup {
                    let cid = format!("a{}", n + 1);
                    sk.srec_of.insert(key, cid);
                } else {
                    let (a2, c2) = arc_ends(sk, pa, pc, pk);
                    let (Some(&ia2), Some(&ic2)) = (index.get(&a2), index.get(&c2)) else { continue };
                    sk.arcs.push((pa, pc, pk));
                    let n = sk.arcs.len() - 1;
                    sk.construction_arcs.insert(n);
                    let cid = format!("a{}", n + 1);
                    curves.push(json!({"a": ia2, "b": ic2, "c": ik, "construction": true, "id": cid, "type": "arc"}));
                    sk.srec_of.insert(key, cid);
                }
            } else {
                let dup = sk.lines.iter().position(|&(a2, c2)| (a2 == pa && c2 == pc) || (a2 == pc && c2 == pa));
                if let Some(n) = dup {
                    let cid = format!("l{}", n + 1);
                    sk.srec_of.insert(key, cid);
                } else {
                    sk.lines.push((pa, pc));
                    let n = sk.lines.len() - 1;
                    sk.construction.insert(n);
                    let cid = format!("l{}", n + 1);
                    curves.push(json!({"a": ia, "b": ic, "construction": true, "id": cid, "type": "line"}));
                    sk.srec_of.insert(key, cid);
                }
            }
        }
    }
    for rel in sk.relations.clone() {
        let groups: Vec<Vec<Handle>> = rel.groups.iter().flat_map(|grp| {
            if (rel.kind == 4 || rel.kind == 5) && grp.len() > 1 && grp.iter().all(|h| h.cls == "line") {
                grp.iter().cloned().map(|h| vec![h]).collect::<Vec<_>>()
            } else {
                vec![grp.clone()]
            }
        }).collect();
        for grp in groups {
            let mut written: Option<Vec<Map<String, Value>>> = None;
            let mut ambiguous = false;
            'tables: for stable in [false, true] {
                // the point handles' curve ids first; the curve records' own ids only when
                // nothing validates (a relation's handle can use either numbering)
                if stable && sk.srec_of.is_empty() {
                    break;
                }
                for cdelta in [0i64, 1, -1] {
                    if stable && cdelta != 0 {
                        break;
                    }
                    // the curve handles' numbering can be shifted like the points'; the file's own
                    // numbering (0) is tried first and a shifted reading only when nothing validates
                    for tol in [1e-9, 5e-5] {
                        // exact first; the 0.05 mm pass only when no reading holds exactly (see the Python)
                        let mut matches: IndexMap<String, Vec<Map<String, Value>>> = IndexMap::new();
                        for mode in ["offset", "direct", "position", "position1", "rawpos"] {
                            let mut trial = sk.clone();
                            trial.relations = vec![crate::features::Relation { kind: rel.kind, groups: vec![grp.clone()] }];
                            let cons = relation_constraints_mode(&mut trial, index, curves, mode, tol, cdelta, stable, None);
                            if !cons.is_empty() {
                                matches.entry(serde_json::to_string(&cons).unwrap()).or_insert(cons);
                                if mode == "offset" {
                                    break;
                                }
                            }
                        }
                        if matches.len() == 1 {
                            written = Some(matches.into_iter().next().unwrap().1);
                            break 'tables;
                        }
                        if !matches.is_empty() {
                            ambiguous = true;
                            break;   // ambiguous at this tolerance: more tolerance won't disambiguate
                        }
                    }
                    if written.is_some() || ambiguous {
                        break;       // written, or ambiguous: another reading must not override either
                    }
                }
                if written.is_some() || ambiguous {
                    break;
                }
            }
            // a relation can number one curve by the point handles and another by the curve
            // records (measured on the samples): every mixed assignment is tried, and only one
            // may validate across all of them
            if written.is_none() && !ambiguous {
                let cvs: Vec<(String, u16)> = grp.iter().filter(|h| h.cls == "line" || h.cls == "arc").map(|h| (h.cls.clone(), h.id as u16)).collect();
                if cvs.len() >= 2 {
                    let avail: Vec<Vec<bool>> = cvs.iter().map(|kh| {
                        [false, true].iter().copied().filter(|&u| {
                            if u { sk.srec_of.contains_key(kh) } else { sk.curve_of.contains_key(&(kh.0.clone(), kh.1)) }
                        }).collect()
                    }).collect();
                    if avail.iter().all(|a| !a.is_empty()) {
                        let n = cvs.len();
                        let mut mixed: IndexMap<String, Vec<Map<String, Value>>> = IndexMap::new();
                        for mask in 0..(1usize << n) {
                            let combo: Vec<bool> = (0..n).map(|b| (mask >> b) & 1 == 1).collect();
                            if combo.iter().all(|&u| u) || combo.iter().all(|&u| !u) {
                                continue;   // the uniform readings already ran
                            }
                            let smap: HashMap<(String, u16), bool> = cvs.iter().cloned().zip(combo.iter().copied()).collect();
                            for tol in [1e-9, 5e-5] {
                                let mut mm: IndexMap<String, Vec<Map<String, Value>>> = IndexMap::new();
                                for mode in ["offset", "direct", "position", "position1", "rawpos"] {
                                    let mut trial = sk.clone();
                                    trial.relations = vec![crate::features::Relation { kind: rel.kind, groups: vec![grp.clone()] }];
                                    let got = relation_constraints_mode(&mut trial, index, curves, mode, tol, 0, false, Some(&smap));
                                    if !got.is_empty() {
                                        mm.entry(serde_json::to_string(&got).unwrap()).or_insert(got);
                                        if mode == "offset" {
                                            break;
                                        }
                                    }
                                }
                                if !mm.is_empty() {
                                    mixed.extend(mm);
                                    break;
                                }
                            }
                        }
                        if mixed.len() == 1 {
                            written = Some(mixed.into_iter().next().unwrap().1);
                        }
                    }
                }
            }
            if let Some(cons) = written {
                out.extend(cons);
                sk.relations_written += 1;
            } else {
                skipped += 1;
            }
        }
    }
    sk.relations_skipped = skipped;
    let mut seen: HashSet<String> = HashSet::new();
    out.into_iter()
        .filter(|c| {
            let mut items: Vec<(&String, &Value)> = c.iter().collect();
            items.sort_by(|a, b| a.0.cmp(b.0));
            seen.insert(serde_json::to_string(&items).unwrap())
        })
        .collect()
}

/// (start, end) so that the arc runs anticlockwise from start to end as drawn.
pub fn arc_ends(sk: &Sketch, a: u32, c: u32, ctr: u32) -> (u32, u32) {
    if let Some(&(s, e, c)) = sk.arc_orient.get(&(a.min(c), a.max(c))) {
        if c == ctr {
            return (s, e);
        }
    }
    let p = &sk.points;
    let key = |pid: u32| key9(p[&pid]);
    let (cx, cy) = p[&ctr];
    for (e, other) in [(a, c), (c, a)] {
        for &(l1, l2) in &sk.lines {
            if key(e) != key(l1) && key(e) != key(l2) {
                continue;
            }
            let o = if key(e) == key(l1) { l2 } else { l1 };
            let (dx, dy) = (p[&e].0 - p[&o].0, p[&e].1 - p[&o].1);
            let (rx, ry) = (p[&e].0 - cx, p[&e].1 - cy);
            let l = dx.hypot(dy) * rx.hypot(ry);
            if l == 0.0 || (dx * rx + dy * ry).abs() > 1e-6 * l {
                continue;
            }
            let ccw_leaves = -ry * dx + rx * dy > 0.0;
            return if ccw_leaves { (e, other) } else { (other, e) };
        }
    }
    let ((ax, ay), (bx, by)) = (p[&a], p[&c]);
    let sweep = ((by - cy).atan2(bx - cx) - (ay - cy).atan2(ax - cx)).rem_euclid(2.0 * std::f64::consts::PI);
    if sweep > std::f64::consts::PI + 1e-12 { (c, a) } else { (a, c) }
}

pub type Poly = Vec<(f64, f64)>;

/// Closed loops of the sketch's curves: (curve ids as sketch_feature names them, a polygon
/// through the loop for nesting tests).
pub fn loops(sk: &Sketch) -> Vec<(Vec<String>, Poly)> {
    use std::f64::consts::PI;
    let p = &sk.points;
    let mut edges: Vec<(String, u32, u32, Poly)> = Vec::new();
    for (n, &(a, c)) in sk.lines.iter().enumerate() {
        if !sk.construction.contains(&n) {
            edges.push((format!("l{}", n + 1), a, c, vec![p[&a], p[&c]]));
        }
    }
    for (n, &(a, c, ctr)) in sk.arcs.iter().enumerate() {
        if sk.construction_arcs.contains(&n) {
            continue; // construction arcs bound no profile, as construction lines
        }
        let (cx, cy) = p[&ctr];
        let r = (p[&a].0 - cx).hypot(p[&a].1 - cy);
        let (a2, c2) = arc_ends(sk, a, c, ctr);
        let t0 = (p[&a2].1 - cy).atan2(p[&a2].0 - cx);
        let mut t1 = (p[&c2].1 - cy).atan2(p[&c2].0 - cx);
        if t1 <= t0 {
            t1 += 2.0 * PI;
        }
        let k = 2.max(((t1 - t0) / (PI / 8.0)).ceil() as usize);
        let poly = (0..=k).map(|i| {
            let t = t0 + (t1 - t0) * i as f64 / k as f64;
            (cx + r * t.cos(), cy + r * t.sin())
        });
        edges.push((format!("a{}", n + 1), a, c, poly.collect()));
    }
    let mut out: Vec<(Vec<String>, Poly)> = Vec::new();
    for (n, &(ctr, r)) in sk.circles.iter().enumerate() {
        if sk.construction_circles.contains(&n) {
            continue; // construction circles bound no profile either
        }
        let (cx, cy) = p[&ctr];
        out.push((
            vec![format!("c{}", n + 1)],
            (0..16).map(|k| (cx + r * (2.0 * PI * k as f64 / 16.0).cos(), cy + r * (2.0 * PI * k as f64 / 16.0).sin())).collect(),
        ));
    }
    let key = |pid: u32| key9(p[&pid]);
    let mut at: HashMap<(i64, i64), Vec<usize>> = HashMap::new();
    for (i, e) in edges.iter().enumerate() {
        at.entry(key(e.1)).or_default().push(i);
        at.entry(key(e.2)).or_default().push(i);
    }
    let mut used: HashSet<String> = HashSet::new();
    for e in &edges {
        if used.contains(&e.0) {
            continue;
        }
        let mut ids = vec![e.0.clone()];
        let mut poly = e.3.clone();
        let mut here = key(e.2);
        used.insert(e.0.clone());
        let start = key(e.1);
        let mut ok = false;
        for _ in 0..edges.len() {
            if here == start {
                ok = true;
                break;
            }
            let nxt: Vec<usize> = at.get(&here).map_or(vec![], |v| v.iter().copied().filter(|&i| !used.contains(&edges[i].0)).collect());
            if nxt.len() != 1 {
                break;
            }
            let x = &edges[nxt[0]];
            used.insert(x.0.clone());
            ids.push(x.0.clone());
            let fwd = key(x.1) == here;
            if fwd {
                poly.extend(x.3.iter().copied());
            } else {
                poly.extend(x.3.iter().rev().copied());
            }
            here = if fwd { key(x.2) } else { key(x.1) };
        }
        if ok {
            out.push((ids, poly));
        }
    }
    out
}

pub fn inside(pt: (f64, f64), poly: &[(f64, f64)]) -> bool {
    let (x, y) = pt;
    let mut c = false;
    let n = poly.len();
    for i in 0..n {
        let ((x1, y1), (x2, y2)) = (poly[i], poly[(i + 1) % n]);
        let dy = if y2 - y1 != 0.0 { y2 - y1 } else { 1e-30 };
        if (y1 > y) != (y2 > y) && x < (x2 - x1) * (y - y1) / dy + x1 {
            c = !c;
        }
    }
    c
}

/// Lines a revolve can turn about: the sketch's lines on no closed loop, centrelines first.
pub fn revolve_axes(sk: &Sketch) -> Vec<String> {
    let in_loops: HashSet<String> = loops(sk).into_iter().flat_map(|(ids, _)| ids).collect();
    let mut free: Vec<usize> = (0..sk.lines.len()).filter(|n| !in_loops.contains(&format!("l{}", n + 1))).collect();
    free.sort_by_key(|n| !sk.construction.contains(n)); // stable
    free.into_iter().map(|n| format!("l{}", n + 1)).collect()
}

/// What a revolve may turn about, most likely first.
pub fn revolve_axis_options(sk: &Sketch) -> Vec<Value> {
    let free = revolve_axes(sk);
    let in_loops: BTreeSet<String> = loops(sk).into_iter().flat_map(|(ids, _)| ids).filter(|c| c.starts_with('l')).collect();
    let mut out: Vec<Value> = free.iter().map(|c| json!({"type": "sketch_line", "curve": c})).collect();
    out.push(json!({"type": "sketch_axis", "axis": "x"}));
    out.push(json!({"type": "sketch_axis", "axis": "y"}));
    out.extend(in_loops.iter().map(|c| json!({"type": "sketch_line", "curve": c})));
    out
}

/// The loops to extrude: those nested inside an even number of others.
pub fn profile_loops(sk: &Sketch) -> Vec<Vec<String>> {
    profile_loops_skip(sk, &[])
}

/// A sweep cut of one round profile along a path that lies in the profile's own plane, which
/// SolidCraft's sweep refuses ("the profile lies along the path"). The fix: sweep a synthetic
/// profile on a plane SQUARE to the path at its start instead — the native sweep then computes
/// the mitre exactly. Returns (origin mm, x_dir, y_dir, [cx, cy] mm, radius mm, ordered path
/// curve ids) for that perpendicular profile and the full path, or None when it isn't this case.
/// Both planes come from the sketches' chosen planes, so they follow the rebuild's plane choices.
/// Python `_sweep_perp_profile`.
#[allow(clippy::type_complexity)]
fn sweep_perp_profile(prof: &Sketch, path: &Sketch) -> Option<([f64; 3], [f64; 3], [f64; 3], [f64; 2], f64, Vec<String>)> {
    if prof.circles.len() != 1 || (0..prof.lines.len()).any(|n| !prof.construction.contains(&n)) || !prof.arcs.is_empty() {
        return None;
    }
    let ([px, py, pn], pt) = prof.plane()?;
    let ([qx, qy, _qn], qt) = path.plane()?;
    if !path.arcs.is_empty() {
        return None;
    }
    let lines: Vec<(usize, (f64, f64), (f64, f64))> =
        (0..path.lines.len()).filter(|n| !path.construction.contains(n)).map(|n| (n, path.points[&path.lines[n].0], path.points[&path.lines[n].1])).collect();
    if lines.is_empty() {
        return None;
    }
    let dot = |a: [f64; 3], c: [f64; 3]| a[0] * c[0] + a[1] * c[1] + a[2] * c[2];
    let sub = |a: [f64; 3], c: [f64; 3]| [a[0] - c[0], a[1] - c[1], a[2] - c[2]];
    let cross = |a: [f64; 3], c: [f64; 3]| [a[1] * c[2] - a[2] * c[1], a[2] * c[0] - a[0] * c[2], a[0] * c[1] - a[1] * c[0]];
    let d3 = |a: [f64; 3], c: [f64; 3]| dot(sub(a, c), sub(a, c)).sqrt();
    let pworld = |p: (f64, f64)| [0, 1, 2].map(|k| qt[k] + p.0 * qx[k] + p.1 * qy[k]);
    let segs3d: Vec<(usize, [f64; 3], [f64; 3])> = lines.iter().map(|&(n, a, b)| (n, pworld(a), pworld(b))).collect();
    for (_, a, b) in &segs3d {
        let d = sub(*b, *a);
        let l = dot(d, d).sqrt();
        if l < 1e-12 || dot(d, pn).abs() > 1e-6 * l {
            return None;
        }
    }
    let mut chain = vec![segs3d[0]];
    let mut rest: Vec<(usize, [f64; 3], [f64; 3])> = segs3d[1..].to_vec();
    while !rest.is_empty() {
        let end = chain.last().unwrap().2;
        let pos = rest.iter().position(|s| d3(s.1, end) < 1e-9 || d3(s.2, end) < 1e-9)?;
        let mut nxt = rest.remove(pos);
        if d3(nxt.2, end) < 1e-9 {
            nxt = (nxt.0, nxt.2, nxt.1);
        }
        chain.push(nxt);
    }
    let (ctr, radius) = prof.circles[0];
    let c3d = [0, 1, 2].map(|k| pt[k] + prof.points[&ctr].0 * px[k] + prof.points[&ctr].1 * py[k]);
    if d3(chain.last().unwrap().2, c3d) < d3(chain[0].1, c3d) {
        chain = chain.into_iter().rev().map(|(n, a, b)| (n, b, a)).collect();
    }
    let start = chain[0].1;
    let d = sub(chain[0].2, start);
    let l = dot(d, d).sqrt();
    let dirv = [d[0] / l, d[1] / l, d[2] / l];
    let refv = if dirv[2].abs() < 0.9 { [0.0, 0.0, 1.0] } else { [1.0, 0.0, 0.0] };
    let xd = cross(dirv, refv);
    let xn = dot(xd, xd).sqrt();
    let x_dir = [xd[0] / xn, xd[1] / xn, xd[2] / xn];
    let y_dir = cross(dirv, x_dir);
    let off = sub(c3d, start);
    let cx = dot(off, x_dir) * 1000.0;
    let cy = dot(off, y_dir) * 1000.0;
    let path_ids: Vec<String> = chain.iter().map(|(n, _a, _b)| format!("l{}", n + 1)).collect();
    Some((start.map(|c| c * 1000.0), x_dir.map(|c| round(c, 12)), y_dir.map(|c| round(c, 12)), [round(cx, 9), round(cy, 9)], round(radius * 1000.0, 9), path_ids))
}

/// `profile_loops` with the loops using a curve in `skip` left out before the nesting is worked out.
pub fn profile_loops_skip(sk: &Sketch, skip: &[String]) -> Vec<Vec<String>> {
    let lps: Vec<(Vec<String>, Poly)> = loops(sk).into_iter().filter(|(ids, _)| !ids.iter().any(|c| skip.contains(c))).collect();
    let mut out = Vec::new();
    for (i, (ids, poly)) in lps.iter().enumerate() {
        let mut probe = poly[0];
        let n = poly.len();
        'edges: for j in 0..n {
            let ((x1, y1), (x2, y2)) = (poly[j], poly[(j + 1) % n]);
            let l = (x2 - x1).hypot(y2 - y1);
            if l < 1e-9 {
                continue;
            }
            let (mx, my, nx, ny) = ((x1 + x2) / 2.0, (y1 + y2) / 2.0, -(y2 - y1) / l, (x2 - x1) / l);
            for sgn in [1.0, -1.0] {
                let q = (mx + sgn * nx * 1e-6, my + sgn * ny * 1e-6);
                if inside(q, poly) {
                    probe = q;
                    break 'edges;
                }
            }
        }
        let depth = lps.iter().enumerate().filter(|(j, (_, p2))| *j != i && inside(probe, p2)).count();
        if depth % 2 == 0 {
            out.push(ids.clone());
        }
    }
    out
}

/// An extrude: `to` up to a face (a point on it), else through all or the feature's depth.
pub fn extrude_feature(f: &Feature, fid: i64, sketch_id: i64, direction: &str, operation: &str, lps: &[Vec<String>], to: Option<&Value>) -> Value {
    let direction = if f.mid_plane { "symmetric" } else { direction };
    let prof = if lps.is_empty() { json!({"type": "all"}) } else { json!({"type": "curves", "loops": lps}) };
    let extent = if let Some(to) = to {
        let distance = if f.end_type == Some(5) { f.depth_mm.map(|d| repr(round(d, 9))).unwrap_or_else(|| "0".into()) } else { "0".into() };
        json!({"convention": "total_distance", "direction": direction, "distance": distance, "to": to})
    } else if f.through_all {
        json!({"convention": "total_distance", "direction": direction, "distance": "0", "through_all": true})
    } else {
        json!({"convention": "total_distance", "direction": direction, "distance": repr(round(f.depth_mm.unwrap_or(0.0), 9))})
    };
    let mut g = json!({"id": fid, "name": f.name, "type": "extrude", "sketch": sketch_id, "suppressed": false,
                       "operation": operation, "profiles": prof, "extent": extent});
    if operation == "new_body" {
        g["body_names"] = json!([f.name]);
    }
    g
}

/// A Hole Wizard slot hole: SolidCraft's hole tool only drills round holes, so write the through
/// slot (and its counterbore when it has one) as cuts of stadium profiles on the placement
/// sketch's plane. A line spans the slot's overall length; its end-arc centres sit half its
/// length less the hole radius either side of its midpoint (port of `_slot_hole_features`).
fn slot_hole_features(f: &Feature, sk: &Sketch, fid: i64, through: bool, flip: bool) -> Vec<Value> {
    let hnum = |k: &str| {
        f.hole.get(k).and_then(|v| v.as_f64().or_else(|| v.as_str().and_then(|s| s.parse::<f64>().ok())))
    };
    let Some(dia) = hnum("diameter").filter(|d| *d > 0.0) else { return vec![] };
    let Some(([px, py, pn], t)) = sk.plane() else { return vec![] };
    let lines: Vec<(u32, u32)> = sk.lines.iter().enumerate().filter(|(n, _)| !sk.construction.contains(n)).map(|(_, &l)| l).collect();
    if lines.is_empty() {
        return vec![];
    }
    let r = dia / 2000.0;
    let direction = if flip { "positive" } else { "negative" };
    let depth = hnum("depth");
    let cb = hnum("cb_diameter");
    let cbd = hnum("cb_depth");
    let multi = lines.len() > 1;
    let mut out: Vec<Value> = Vec::new();
    let mut nid = fid;
    let mut add_layer = |label: &str, radius_m: f64, c1: (f64, f64), c2: (f64, f64), ux: f64, uy: f64, depth_mm: Option<f64>, is_through: bool| {
        let (pxp, pyp) = (-uy, ux);
        let p0 = (c1.0 - pxp * radius_m, c1.1 - pyp * radius_m);
        let p1 = (c2.0 - pxp * radius_m, c2.1 - pyp * radius_m);
        let p2 = (c2.0 + pxp * radius_m, c2.1 + pyp * radius_m);
        let p3 = (c1.0 + pxp * radius_m, c1.1 + pyp * radius_m);
        let mut s2 = Sketch::new(&format!("{label} sketch"), f.offset);
        s2.add_plane(&([px, py, pn], t), "hole slot", false);
        s2.points.insert(1, p0);
        s2.points.insert(2, p1);
        s2.points.insert(3, p2);
        s2.points.insert(4, p3);
        s2.points.insert(5, c1);
        s2.points.insert(6, c2);
        s2.lines = vec![(1, 2), (3, 4)];
        s2.arcs = vec![(2, 3, 6), (4, 1, 5)];
        let mut g = sketch_feature(&mut s2, nid, false);
        g["name"] = json!(format!("{label} sketch"));
        out.push(g);
        nid += 1;
        let extent = if is_through || depth_mm.is_none() {
            json!({"convention": "total_distance", "direction": direction, "distance": "0", "through_all": true})
        } else {
            json!({"convention": "total_distance", "direction": direction, "distance": repr(round(depth_mm.unwrap(), 9))})
        };
        out.push(json!({"id": nid, "name": label, "type": "extrude", "suppressed": false, "sketch": nid - 1,
                        "operation": "cut", "profiles": {"type": "curves", "loops": [["l1", "a1", "l2", "a2"]]},
                        "extent": extent}));
        nid += 1;
    };
    for (idx, &(a, cid)) in lines.iter().enumerate() {
        let (Some(&pa), Some(&pc)) = (sk.points.get(&a), sk.points.get(&cid)) else { continue };
        let (dx, dy) = (pc.0 - pa.0, pc.1 - pa.1);
        let l = (dx * dx + dy * dy).sqrt();
        if l <= 2.0 * r + 1e-12 {
            continue;
        }
        let (ux, uy) = (dx / l, dy / l);
        let (mx, my) = ((pa.0 + pc.0) / 2.0, (pa.1 + pc.1) / 2.0);
        let half = l / 2.0 - r;
        let c1 = (mx - ux * half, my - uy * half);
        let c2 = (mx + ux * half, my + uy * half);
        let base = if multi { format!("{} slot {}", f.name, idx + 1) } else { format!("{} slot", f.name) };
        add_layer(&base, r, c1, c2, ux, uy, depth, through);
        if let (Some(cb), Some(cbd)) = (cb, cbd) {
            let rc = cb / 2000.0;
            if rc > r {
                add_layer(&format!("{base} counterbore"), rc, c1, c2, ux, uy, Some(cbd), false);
            }
        }
    }
    out
}

#[allow(clippy::too_many_arguments)]
fn pending(
    name: &str,
    feats: &mut [Feature],
    planes: &HashMap<String, usize>,
    choices: &Choices,
    constraints: bool,
    selected: &HashMap<String, Vec<Vec<String>>>,
    face_of: &HashMap<String, ([f64; 3], [f64; 3])>,
    mut out: Vec<Value>,
    mut nid: i64,
    f: &str,
) -> Value {
    // the sketches after the pending feature too: a sketch makes no solid, so the design still
    // evaluates the same, and the sketches' dimensions are delivered rather than counted missing
    let have: std::collections::HashSet<String> = out.iter().filter_map(|g| g["name"].as_str().map(String::from)).collect();
    for fi in 0..feats.len() {
        if feats[fi].kind != "sketch" || feats[fi].sketch.is_none() || have.contains(&feats[fi].name) {
            continue;
        }
        let choice = planes.get(&feats[fi].name).copied().unwrap_or(0);
        let flips: Vec<usize> = choices.get(&format!("arcs:{}", feats[fi].name)).and_then(Value::as_array).map_or(vec![], |a| a.iter().filter_map(|x| x.as_u64().map(|v| v as usize)).collect());
        let fm = &mut feats[fi];
        let skm = fm.sketch.as_mut().unwrap();
        skm.choice = choice;
        let mut sk = with_centres(skm, &flips);
        if let Some(loops) = selected.get(&fm.name) {
            sk = select_sketch_loops(&sk, loops);
        }
        if sk.planes.is_empty() {
            continue;
        }
        let body = out.iter().find_map(|g| g.get("body_names").and_then(|b| b.get(0)).and_then(Value::as_str).map(String::from));
        if !(face_of.contains_key(&fm.name) && body.is_some()) && !sk.edge_offsets.is_empty() {
            sk.proj_sources = proj_sources(&sk, &out);
        }
        match (face_of.get(&fm.name), body) {
            (Some((p, n)), Some(body)) => {
                let g = face_sketch(&fm.name, nid, *p, *n, &body);
                sketch_feature(&mut sk, nid, constraints); // (its params as for any sketch)
                out.push(g);
            }
            _ => out.push(sketch_feature(&mut sk, nid, constraints)),
        }
        skm.params = sk.params.clone();
        skm.relations_written = skm.relations_written.max(sk.relations_written);
        skm.relations_skipped = sk.relations_skipped;
        nid += 1;
    }
    let mut d = design_tail(name, feats, out, nid);
    d["pending"] = json!(f);
    d
}

fn by_name(out: &[Value]) -> HashMap<String, Value> {
    out.iter().map(|x| (x["name"].as_str().unwrap_or("").to_string(), x["id"].clone())).collect()
}

/// A single-body SolidCraft design from fully decoded features. `choices` gives each extrude's
/// [direction, operation] by name (default positive, new body first then join / cut); `upto`
/// stops after that feature. A feature whose choice the rebuild check makes in the design so far
/// (a fillet's edges, a mirror's plane …) and that isn't in `picks` ends the design there, with
/// `"pending": <its name>`.
/// A sketch on a flat face of the body, its outline projected from the face: an extrude of model
/// edges a SolidWorks sketch selects (see the Python). `p` a point on the face, `n` its normal, mm.
fn face_sketch(name: &str, fid: i64, p: [f64; 3], n: [f64; 3], body: &str) -> Value {
    let a = if n[2].abs() < 0.9 { [0.0, 0.0, 1.0] } else { [1.0, 0.0, 0.0] };
    let x = [a[1] * n[2] - a[2] * n[1], a[2] * n[0] - a[0] * n[2], a[0] * n[1] - a[1] * n[0]];
    let ln = (x[0] * x[0] + x[1] * x[1] + x[2] * x[2]).sqrt();
    let x = [x[0] / ln, x[1] / ln, x[2] / ln];
    let y = [n[1] * x[2] - n[2] * x[1], n[2] * x[0] - n[0] * x[2], n[0] * x[1] - n[1] * x[0]];
    json!({"id": fid, "name": name, "type": "sketch", "suppressed": false,
           "plane": {"type": "custom", "plane": {"origin": p, "x_dir": x, "y_dir": y}},
           "sketch": {"points": [{"id": "origin", "pos": [0.0, 0.0], "fixed": true}], "curves": [], "constraints": [],
                      "links": [{"id": "j1", "kind": "project", "source": {"type": "face", "body": body, "at": p}}],
                      "counters": {"j": 1, "l": 0, "p": 0}}})
}

/// mm: half the side of the square a flipped cut takes from (past any part).
pub const FLIP_SQUARE: f64 = 10000.0;

pub fn design(name: &str, feats: &mut [Feature], choices: &Choices, planes: &HashMap<String, usize>, constraints: bool, picks: &Picks, upto: Option<&str>) -> Value {
    let mut out: Vec<Value> = Vec::new();
    let mut ids: HashMap<String, i64> = HashMap::new();
    let mut sk_of: HashMap<String, Sketch> = HashMap::new();
    let mut nid: i64 = 1;
    let mut first = true;
    let mut selected: HashMap<String, Vec<Vec<String>>> = HashMap::new();
    for f in feats.iter() {
        if let (Some(profile), Some(loops)) = (f.profile.as_ref(), f.selected_loops.as_ref()) {
            if !profile.is_empty() {
                selected.insert(profile.clone(), loops.clone());
            }
        }
    }
    let pick = |k: &str| picks.get(k).filter(|v| !v.is_null());
    // the face each extrude of model edges is of (chosen in the rebuild), by its sketch
    let three = |v: &Value| -> Option<[f64; 3]> {
        let a = v.as_array()?;
        Some([a.first()?.as_f64()?, a.get(1)?.as_f64()?, a.get(2)?.as_f64()?])
    };
    let mut face_of: HashMap<String, ([f64; 3], [f64; 3])> = HashMap::new();
    for f in feats.iter() {
        if f.from_face && (f.kind == "boss" || f.kind == "cut") {
            if let (Some(prof), Some(v)) = (f.profile.as_ref(), pick(&format!("face:{}", f.name))) {
                if let (Some(p), Some(n)) = (v.get(0).and_then(three), v.get(1).and_then(three)) {
                    face_of.insert(prof.clone(), (p, n));
                }
            }
        }
    }
    for fi in 0..feats.len() {
        let f = &feats[fi];
        let kind = f.kind.clone();
        match kind.as_str() {
            "sketch" => {
                let choice = planes.get(&f.name).copied().unwrap_or(0);
                let flips: Vec<usize> = choices.get(&format!("arcs:{}", f.name)).and_then(Value::as_array).map_or(vec![], |a| a.iter().filter_map(|x| x.as_u64().map(|v| v as usize)).collect());
                let fm = &mut feats[fi];
                let skm = fm.sketch.as_mut().unwrap();
                skm.choice = choice;
                skm.flip_frame = pick(&format!("flipframe:{}", fm.name)).is_some();
                let mut sk = with_centres(skm, &flips);
                if let Some(loops) = selected.get(&fm.name) {
                    sk = select_sketch_loops(&sk, loops);
                }
                if sk.planes.is_empty() {
                    let why = format!("{} (no sketch plane)", fm.name);
                    return pending(name, feats, planes, choices, constraints, &selected, &face_of, out, nid, &why);
                }
                let body = out.iter().find_map(|g| g.get("body_names").and_then(|b| b.get(0)).and_then(Value::as_str).map(String::from));
                if !(face_of.contains_key(&fm.name) && body.is_some()) && !sk.edge_offsets.is_empty() {
                    sk.proj_sources = proj_sources(&sk, &out);
                }
                match (face_of.get(&fm.name), body) {
                    (Some((p, n)), Some(body)) => {
                        let g = face_sketch(&fm.name, nid, *p, *n, &body);
                        sketch_feature(&mut sk, nid, constraints); // (its params as for any sketch)
                        out.push(g);
                    }
                    _ => out.push(sketch_feature(&mut sk, nid, constraints)),
                }
                // (a copy with an arc turned holds them)
                skm.params = sk.params.clone();
                skm.dims_skipped = sk.dims_skipped.clone();
                skm.offsets = sk.offsets.clone();
                skm.relations_skipped = sk.relations_skipped;
                skm.relations_written = skm.relations_written.max(sk.relations_written);
                ids.insert(fm.name.clone(), nid);
                sk_of.insert(fm.name.clone(), sk);
            }
            "boss" | "cut" => {
                let (d, op) = match choices.get(&f.name).and_then(Value::as_array) {
                    Some(a) => (a[0].as_str().unwrap_or("positive").to_string(), a.get(1).and_then(Value::as_str).map(String::from)),
                    None => ("positive".to_string(), None),
                };
                let op = op.unwrap_or_else(|| if first { "new_body".into() } else if f.kind == "cut" { "cut".into() } else { "join".into() });
                if f.end_type == Some(5) && pick(&format!("to:{}", f.name)).is_none() {
                    return pending(name, feats, planes, choices, constraints, &selected, &face_of, out, nid, &f.name.clone());
                }
                let prof = f.profile.clone().unwrap_or_default();
                let sk = &sk_of[&prof];
                // loops the search leaves out (a stray curve reaching past the part)
                let skip: Vec<String> = pick(&format!("drop:{}", f.name))
                    .and_then(Value::as_array)
                    .map(|a| a.iter().filter_map(|x| x.as_str().map(String::from)).collect())
                    .unwrap_or_default();
                let mut g = extrude_feature(f, nid, ids[&prof], &d, &op, &profile_loops_skip(sk, &skip), pick(&format!("to:{}", f.name)));
                if f.kind == "cut" && pick(&format!("flipside:{}", f.name)).and_then(Value::as_bool).unwrap_or(false) {
                    // flip side to cut: the profile kept, the rest taken. A square far round the
                    // sketch's loops makes them holes in one region, cut instead (see the Python)
                    if let Some(mut sk_g) = out.iter().find(|x| x["id"] == json!(ids[&prof])).cloned() {
                        sk_g["id"] = json!(nid);
                        sk_g["name"] = json!(format!("{} outside", f.name));
                        let sq = FLIP_SQUARE;
                        let k0 = sk_g["sketch"]["points"].as_array().map_or(0, |a| a.len());
                        let nl = sk_g["sketch"]["counters"]["l"].as_i64().unwrap_or(0);
                        for (n, (a, b)) in [(-1.0, -1.0), (1.0, -1.0), (1.0, 1.0), (-1.0, 1.0)].into_iter().enumerate() {
                            sk_g["sketch"]["points"].as_array_mut().unwrap().push(json!({"fixed": true, "id": format!("q{n}"), "pos": [a * sq, b * sq]}));
                        }
                        for n in 0..4 {
                            sk_g["sketch"]["curves"].as_array_mut().unwrap().push(json!({"a": k0 + n, "b": k0 + (n + 1) % 4, "construction": false,
                                                                                         "id": format!("l{}", nl + n as i64 + 1), "type": "line"}));
                        }
                        sk_g["sketch"]["counters"]["l"] = json!(nl + 4);
                        out.push(sk_g);
                        nid += 1;
                        g["id"] = json!(nid);
                        g["sketch"] = json!(nid - 1);
                        g["profiles"] = json!({"type": "curves", "loops": [(0..4).map(|n| format!("l{}", nl + n + 1)).collect::<Vec<_>>()]});
                    }
                }
                if let Some(span) = pick(&format!("span:{}", f.name)).and_then(Value::as_f64) {
                    g["extent"] = json!({"convention": "total_distance", "direction": d, "distance": repr(round(span, 9))});
                }
                if let Some(start) = pick(&format!("start:{}", f.name)).and_then(Value::as_f64) {
                    // starting at a face of the body so far (verify)
                    g["extent"]["start_offset"] = json!(repr(round(start, 9)));
                }
                if let Some(th) = f.thin_mm.filter(|v| *v != 0.0) {
                    let mut cur: Vec<String> = (0..sk.lines.len()).filter(|n| !sk.construction.contains(n)).map(|n| format!("l{}", n + 1)).collect();
                    cur.extend((0..sk.arcs.len()).map(|n| format!("a{}", n + 1)));
                    cur.extend((0..sk.circles.len()).map(|n| format!("c{}", n + 1)));
                    let side = pick(&format!("thin:{}", f.name)).and_then(Value::as_str).unwrap_or("center").to_string();
                    g["thin"] = json!({"curves": cur, "thickness": repr(th), "side": side});
                    g["profiles"] = json!({"type": "all"});
                }
                out.push(g);
                first = false;
            }
            "revolve" | "revcut" => {
                let prof = f.profile.clone().unwrap_or_default();
                let sk = &sk_of[&prof];
                let axes = revolve_axis_options(sk);
                let (ai, sign) = match choices.get(&f.name).and_then(Value::as_array) {
                    Some(a) => (a[0].as_i64().unwrap_or(0), a[1].as_f64().unwrap_or(1.0)),
                    None => (0, 1.0),
                };
                let op = if first { "new_body" } else if f.kind == "revcut" { "cut" } else { "join" };
                let mut g = json!({"id": nid, "name": f.name, "type": "revolve", "sketch": ids[&prof], "suppressed": false,
                                   "operation": op, "profiles": {"type": "curves", "loops": profile_loops(sk)},
                                   "axis": axes[ai.rem_euclid(axes.len() as i64) as usize],
                                   "angle": repr(round(sign * f.angle_deg, 9)), "convention": "sketch_normal"});
                if op == "new_body" {
                    g["body_names"] = json!([f.name]);
                }
                out.push(g);
                first = false;
            }
            "fillet" | "chamfer" => {
                // a chamfer on a concave edge adds material: written as the extruded fill(s) the
                // fillets module works out (`fillchamfer:<name>`), see the Python
                let fill = if f.kind == "chamfer" { pick(&format!("fillchamfer:{}", f.name)) } else { None };
                let groups: Vec<Value> = fill.and_then(|v| v.get("groups")).and_then(Value::as_array).cloned().unwrap_or_default();
                let split: Vec<Value> = if f.kind == "chamfer" {
                    pick(&format!("splitflip:{}", f.name)).and_then(Value::as_array).cloned().unwrap_or_default()
                } else {
                    Vec::new()
                };
                if !groups.is_empty() {
                    for (gi, grp) in groups.iter().enumerate() {
                        let mut pts: Vec<Value> = vec![json!({"fixed": true, "id": "origin", "pos": [0.0, 0.0]})];
                        let mut curves: Vec<Value> = Vec::new();
                        let mut loops: Vec<Vec<String>> = Vec::new();
                        for tri in grp["triangles"].as_array().cloned().unwrap_or_default() {
                            let mut idx: Vec<usize> = Vec::new();
                            let uv = tri.as_array().cloned().unwrap_or_default();
                            for k in 0..3 {
                                idx.push(pts.len());
                                let p = uv.get(k).cloned().unwrap_or(json!([0.0, 0.0]));
                                pts.push(json!({"fixed": false, "id": format!("p{}", pts.len()), "pos": p}));
                            }
                            let n0 = curves.len();
                            for k in 0..3 {
                                curves.push(json!({"a": idx[k], "b": idx[(k + 1) % 3], "construction": false,
                                                   "id": format!("l{}", n0 + k + 1), "type": "line"}));
                            }
                            loops.push((0..3).map(|k| format!("l{}", n0 + k + 1)).collect());
                        }
                        let plane = &grp["plane"];
                        let plane = if plane.is_object() { plane.clone() } else {
                            json!({"origin": grp["origin"], "x_dir": grp["x_dir"], "y_dir": grp["y_dir"]})
                        };
                        out.push(json!({"id": nid, "name": format!("{} fill", f.name), "plane": {"type": "custom", "plane": plane},
                                        "suppressed": false, "type": "sketch",
                                        "sketch": {"constraints": [], "curves": curves, "points": pts,
                                                   "counters": {"a": 0, "c": 0, "k": 0, "l": curves.len()}}}));
                        nid += 1;
                        let nm = if groups.len() == 1 { f.name.clone() } else { format!("{} ({})", f.name, gi + 1) };
                        out.push(json!({"id": nid, "name": nm, "type": "extrude", "sketch": nid - 1,
                                        "suppressed": false, "operation": "join",
                                        "profiles": {"type": "curves", "loops": loops},
                                        "extent": {"convention": "total_distance", "direction": "positive",
                                                   "distance": repr(round(grp["distance"].as_f64().unwrap_or(0.0), 9))}}));
                        nid += 1;
                    }
                    nid -= 1;
                } else if !split.is_empty() {
                    // one-sided chamfer cut in normal-sign groups, each with SolidCraft's own flip
                    for (gi, grp) in split.iter().enumerate() {
                        let edges = grp["edges"].as_array().cloned().unwrap_or_default();
                        if edges.is_empty() {
                            continue;
                        }
                        let mut once: IndexMap<String, Value> = IndexMap::new();
                        for e in &edges {
                            once.insert(e.as_array().and_then(|a| a.get(1)).and_then(Value::as_str).unwrap_or("").to_string(),
                                        e.as_array().and_then(|a| a.first()).cloned().unwrap_or(Value::Null));
                        }
                        let nm = if gi == 0 { f.name.clone() } else { format!("{} ({})", f.name, gi + 1) };
                        let mut g = json!({"id": nid, "name": nm, "type": f.kind, "suppressed": false,
                                           "edges": once.values().cloned().collect::<Vec<_>>(),
                                           "edge_names": once.keys().cloned().collect::<Vec<_>>()});
                        g["distance"] = json!(repr(round(f.radius_mm.unwrap_or(0.0), 9)));
                        if let Some(d2) = f.chamfer_mm2 {
                            g["distance2"] = json!(repr(round(d2, 9)));
                        } else if let Some(a) = f.chamfer_deg.filter(|a| (a - 45.0).abs() > 1e-9) {
                            g["angle"] = json!(format!("{} deg", repr(round(a, 9))));
                        }
                        if grp["flip"].as_bool().unwrap_or(false) {
                            g["flip"] = json!(true);
                        }
                        out.push(g);
                        nid += 1;
                    }
                    nid -= 1;
                } else {
                    let Some(picked) = pick(&f.name).and_then(Value::as_array) else {
                        return pending(name, feats, planes, choices, constraints, &selected, &face_of, out, nid, &feats[fi].name.clone());
                    };
                    // an edge two SolidWorks faces share: once (the last of each name, in first order)
                    let mut once: IndexMap<String, Value> = IndexMap::new();
                    for e in picked {
                        once.insert(e[1].as_str().unwrap_or("").to_string(), e[0].clone());
                    }
                    let mut g = json!({"id": nid, "name": f.name, "type": f.kind, "suppressed": false,
                                       "edges": once.values().cloned().collect::<Vec<_>>(), "edge_names": once.keys().cloned().collect::<Vec<_>>()});
                    if f.kind == "fillet" {
                        g["tangent_chain"] = json!(false);
                        g["radius"] = json!(repr(round(f.radius_mm.unwrap_or(0.0), 9)));
                    } else {
                        g["distance"] = json!(repr(round(f.radius_mm.unwrap_or(0.0), 9)));
                        if let Some(d2) = f.chamfer_mm2 {
                            g["distance2"] = json!(repr(round(d2, 9)));
                        } else if let Some(a) = f.chamfer_deg.filter(|a| (a - 45.0).abs() > 1e-9) {
                            g["angle"] = json!(format!("{} deg", repr(round(a, 9))));
                        }
                        if pick(&format!("flip:{}", f.name)).and_then(Value::as_bool).unwrap_or(false) {
                            g["flip"] = json!(true);
                        }
                    }
                    out.push(g);
                }
            }
            "draft" | "moveface" => {
                // its faces (a draft's neutral plane and pull) are found in the design so far (search)
                let Some(got) = pick(&format!("{}:{}", f.kind, f.name)) else {
                    return pending(name, feats, planes, choices, constraints, &selected, &face_of, out, nid, &feats[fi].name.clone());
                };
                let num = |v: &Value| v.as_f64().unwrap_or(0.0);
                if f.kind == "draft" {
                    let pull: Vec<f64> = got[2].as_array().map(|a| a.iter().map(num).collect()).unwrap_or_default();
                    let a = if pull[0].abs() < 0.9 { [1.0, 0.0, 0.0] } else { [0.0, 1.0, 0.0] };
                    let dot: f64 = (0..3).map(|k| a[k] * pull[k]).sum();
                    let x0 = [0, 1, 2].map(|k| a[k] - dot * pull[k]);
                    let ln = x0.iter().map(|c| c * c).sum::<f64>().sqrt();
                    let x = x0.map(|c| c / ln);
                    let y = [pull[1] * x[2] - pull[2] * x[1], pull[2] * x[0] - pull[0] * x[2], pull[0] * x[1] - pull[1] * x[0]];
                    out.push(json!({"id": nid, "name": f.name, "type": "draft", "suppressed": false,
                                    "faces": got[0], "angle": format!("{} deg", repr(round(f.draft_deg.unwrap_or(0.0), 9))),
                                    "neutral": {"type": "custom", "plane": {"origin": got[1], "x_dir": x, "y_dir": y}},
                                    "pull": got[2]}));
                } else {
                    let d = repr(round(f.move_mm.unwrap_or(0.0), 9));
                    out.push(json!({"id": nid, "name": f.name, "type": "offset_face", "suppressed": false,
                                    "faces": got[0], "distance": if num(&got[1]) > 0.0 { d.clone() } else { format!("-{d}") }}));
                }
            }
            "sheetbase" => {
                let prof = f.profile.clone().unwrap_or_default();
                let sk = &sk_of[&prof];
                if !profile_loops(sk).is_empty() {
                    out.push(json!({"id": nid, "name": f.name, "type": "sheet_base", "sketch": ids[&prof],
                                    "profiles": {"type": "all"}, "suppressed": false}));
                } else {
                    let mut cur: Vec<String> = (0..sk.lines.len()).filter(|n| !sk.construction.contains(n)).map(|n| format!("l{}", n + 1)).collect();
                    cur.extend((0..sk.arcs.len()).filter(|n| !sk.construction_arcs.contains(n)).map(|n| format!("a{}", n + 1)));
                    cur.extend((0..sk.circles.len()).filter(|n| !sk.construction_circles.contains(n)).map(|n| format!("c{}", n + 1)));
                    out.push(json!({"id": nid, "name": f.name, "type": "sheet_contour", "sketch": ids[&prof],
                                    "curves": cur, "distance": repr(round(f.depth_mm.unwrap_or(0.0), 9)), "suppressed": false}));
                }
                first = false;
            }
            "shell" => {
                let Some(got) = pick(&format!("shell:{}", f.name)) else {
                    return pending(name, feats, planes, choices, constraints, &selected, &face_of, out, nid, &feats[fi].name.clone());
                };
                out.push(json!({"id": nid, "name": f.name, "type": "shell", "suppressed": false,
                                "faces": got, "thickness": repr(f.thin_mm.unwrap_or(0.0))}));
            }
            "sweep" | "sweepcut" => {
                let swap = pick(&format!("swap:{}", f.name)).and_then(Value::as_bool).unwrap_or(false);
                let (prof, path) = if swap { (f.path.clone(), f.profile.clone()) } else { (f.profile.clone(), f.path.clone()) };
                let (prof, path) = (prof.unwrap_or_default(), path.unwrap_or_default());
                let psk = &sk_of[&path];
                let mut path_curves: Vec<String> = (0..psk.lines.len()).filter(|n| !psk.construction.contains(n)).map(|n| format!("l{}", n + 1)).collect();
                path_curves.extend((0..psk.arcs.len()).map(|n| format!("a{}", n + 1)));
                let op = if first { "new_body" } else if f.kind == "sweepcut" { "cut" } else { "join" };
                let perp = if f.kind == "sweepcut" && !first { sweep_perp_profile(&sk_of[&prof], psk) } else { None };
                if let Some((origin, x_dir, y_dir, [cx, cy], rad, path_ids)) = perp {
                    // the path lies in the profile's plane, which SolidCraft's sweep refuses: sweep
                    // a synthetic profile square to the path at its start instead, and the native
                    // sweep computes the mitre exactly
                    let on_origin = cx.abs() < 1e-9 && cy.abs() < 1e-9;
                    let mut pts = vec![json!({"fixed": true, "id": "origin", "pos": [0.0, 0.0]})];
                    if !on_origin {
                        pts.push(json!({"fixed": false, "id": "p1", "pos": [cx, cy]}));
                    }
                    out.push(json!({"id": nid, "name": format!("{} profile", f.name), "type": "sketch", "suppressed": false,
                                    "plane": {"type": "custom", "plane": {"origin": origin, "x_dir": x_dir, "y_dir": y_dir}},
                                    "sketch": {"constraints": [], "points": pts,
                                               "curves": [{"c": if on_origin { 0 } else { 1 }, "construction": false, "id": "c1", "r": rad, "type": "circle"}]}}));
                    let prof_id = nid;
                    nid += 1;
                    out.push(json!({"id": nid, "name": f.name, "type": "sweep", "suppressed": false, "sketch": prof_id,
                                    "profiles": {"type": "curves", "loops": [["c1"]]},
                                    "path_sketch": ids[&path], "path": path_ids, "operation": op}));
                } else {
                    let lps = profile_loops(&sk_of[&prof]);
                    let profiles = if lps.is_empty() { json!({"type": "all"}) } else { json!({"type": "curves", "loops": lps}) };
                    let mut g = json!({"id": nid, "name": f.name, "type": "sweep", "suppressed": false, "sketch": ids[&prof],
                                       "profiles": profiles, "path_sketch": ids[&path], "path": path_curves, "operation": op});
                    if op == "new_body" {
                        g["body_names"] = json!([f.name]);
                    }
                    out.push(g);
                }
                first = false;
            }
            "move" => {
                // the part's body moved as SolidWorks moved it (rotation, then translation)
                let body = out.iter().find_map(|x| x.get("body_names").and_then(|b| b.get(0)).cloned());
                let rotation = f.rotation.unwrap_or([1.0, 0.0, 0.0, 0.0, 1.0, 0.0, 0.0, 0.0, 1.0]);
                let t = f.translate.unwrap_or([0.0; 3]);
                if (0..9).any(|k| (rotation[k] - if k % 4 == 0 { 1.0 } else { 0.0 }).abs() > 1e-9) {
                    out.push(json!({"id": nid, "name": f.name, "type": "move", "suppressed": false,
                        "bodies": body.map_or(vec![], |b| vec![b]),
                        "matrix": [rotation[0..3].iter().copied().chain([t[0]]).collect::<Vec<_>>(),
                                   rotation[3..6].iter().copied().chain([t[1]]).collect::<Vec<_>>(),
                                   rotation[6..9].iter().copied().chain([t[2]]).collect::<Vec<_>>(), [0.0, 0.0, 0.0, 1.0]]}));
                } else {
                    out.push(json!({"id": nid, "name": f.name, "type": "move", "suppressed": false,
                        "bodies": body.map_or(vec![], |b| vec![b]), "translate": t.map(|x| repr(round(x, 9)))}));
                }
            }
            "scale" => {
                let Some(got) = pick(&format!("scale:{}", f.name)).cloned() else {
                    return pending(name, feats, planes, choices, constraints, &selected, &face_of, out, nid, &feats[fi].name.clone());
                };
                let body = out.iter().find_map(|x| x.get("body_names").and_then(|b| b.get(0)).cloned());
                let [sx, sy, sz] = f.scale.unwrap_or([1.0; 3]);
                let mut g = json!({"id": nid, "name": f.name, "type": "scale", "suppressed": false,
                                   "bodies": body.map_or(vec![], |b| vec![b]), "origin": got});
                if (sx - sy).abs() < 1e-12 && (sx - sz).abs() < 1e-12 {
                    g["factor"] = json!(repr(sx));
                } else {
                    g["factors"] = json!([repr(sx), repr(sy), repr(sz)]);
                }
                out.push(g);
            }
            "dome" => {
                let Some(got) = pick(&format!("dome:{}", f.name)).and_then(Value::as_array).cloned() else {
                    return pending(name, feats, planes, choices, constraints, &selected, &face_of, out, nid, &feats[fi].name.clone());
                };
                // SolidCraft has no dome feature; it makes domes as a revolve of an arc: a quarter
                // profile on a plane through the face's axis, turned about it
                let v3 = |v: &Value| -> [f64; 3] { [0, 1, 2].map(|i| v[i].as_f64().unwrap_or(0.0)) };
                let (c, n, r) = (v3(&got[0]), v3(&got[1]), got[2].as_f64().unwrap_or(0.0));
                let h = f.dome_mm.unwrap_or(0.0);
                let u0 = if n[0].abs() < 0.9 { [1.0, 0.0, 0.0] } else { [0.0, 1.0, 0.0] };
                let dt = u0[0] * n[0] + u0[1] * n[1] + u0[2] * n[2];
                let u = [u0[0] - dt * n[0], u0[1] - dt * n[1], u0[2] - dt * n[2]];
                let ln = (u[0] * u[0] + u[1] * u[1] + u[2] * u[2]).sqrt();
                let u = [u[0] / ln, u[1] / ln, u[2] / ln];
                let big = (r * r + h * h) / (2.0 * h);
                out.push(json!({"id": nid, "name": format!("{} profile", f.name), "type": "sketch", "suppressed": false,
                    "plane": {"type": "custom", "plane": {"origin": c, "x_dir": u, "y_dir": n}},
                    "sketch": {"constraints": [], "curves": [
                        {"a": 0, "b": 1, "construction": false, "id": "l1", "type": "line"},
                        {"a": 1, "b": 2, "c": 3, "construction": false, "id": "a1", "type": "arc"},
                        {"a": 2, "b": 0, "construction": false, "id": "l2", "type": "line"}],
                      "points": [{"fixed": true, "id": "origin", "pos": [0.0, 0.0]}, {"fixed": false, "id": "rim", "pos": [r, 0.0]},
                                 {"fixed": false, "id": "apex", "pos": [0.0, h]}, {"fixed": false, "id": "ctr", "pos": [0.0, h - big]}],
                      "counters": {"a": 1, "c": 0, "k": 0, "l": 2}}}));
                nid += 1;
                out.push(json!({"id": nid, "name": f.name, "type": "revolve", "sketch": nid - 1, "suppressed": false,
                    "operation": "join", "profiles": {"type": "curves", "loops": [["l1", "a1", "l2"]]},
                    "axis": {"type": "sketch_line", "curve": "l2"}, "angle": "360", "convention": "sketch_normal"}));
            }
            "rib" => {
                // its free-edge chain on its mid plane, then SolidCraft's rib (ported from
                // cadkit-kernel crates/ck-swedit/src/rib.rs, MIT OR Apache-2.0); side and ends
                // chosen in the rebuild
                let got = pick(&format!("rib:{}", f.name)).and_then(Value::as_array).cloned();
                let flip = got.as_ref().and_then(|g| g.first()).and_then(Value::as_bool).unwrap_or(false);
                let extend = got.as_ref().and_then(|g| g.get(1)).and_then(Value::as_bool).unwrap_or(true);
                let (o, x, y, ch) = f.rib.clone().unwrap_or_default();
                let pts: Vec<Value> = ch.iter().enumerate().map(|(k, p)| json!({"fixed": false, "id": format!("p{k}"), "pos": [round(p[0], 9), round(p[1], 9)]})).collect();
                let curves: Vec<Value> = (0..ch.len().saturating_sub(1)).map(|k| json!({"a": k, "b": k + 1, "construction": false, "id": format!("l{}", k + 1), "type": "line"})).collect();
                let ids: Vec<String> = (0..curves.len()).map(|k| format!("l{}", k + 1)).collect();
                out.push(json!({"id": nid, "name": format!("{} profile", f.name), "type": "sketch", "suppressed": false,
                    "plane": {"type": "custom", "plane": {"origin": o, "x_dir": x, "y_dir": y}},
                    "sketch": {"constraints": [], "curves": curves, "points": pts,
                      "counters": {"a": 0, "c": 0, "k": 0, "l": ids.len()}}}));
                nid += 1;
                let mut g = json!({"id": nid, "name": f.name, "type": "rib", "sketch": nid - 1, "suppressed": false,
                    "curves": ids, "thickness": repr(round(f.thin_mm.unwrap_or(0.0), 9))});
                if flip {
                    g["flip"] = json!(true);
                }
                if extend {
                    g["extend"] = json!(true);
                }
                out.push(g);
            }
            "pattern" => {
                let Some(got) = pick(&format!("pattern:{}", f.name)).and_then(Value::as_array).cloned() else {
                    return pending(name, feats, planes, choices, constraints, &selected, &face_of, out, nid, &feats[fi].name.clone());
                };
                // one SolidWorks feature can be several SolidCraft features (a split chamfer, a
                // concave chamfer's fill): repeat all of them when the seed names it
                let mut feats_ids: Vec<Value> = Vec::new();
                if let Some(w) = got[1].as_array() {
                    for n in w {
                        let n = n.as_str().unwrap_or("");
                        for x in &out {
                            let nm = x["name"].as_str().unwrap_or("");
                            let suffixed = nm.strip_prefix(&format!("{} (", n)).and_then(|s| s.strip_suffix(')'))
                                .is_some_and(|s| !s.is_empty() && s.chars().all(|c| c.is_ascii_digit()));
                            if nm == n || suffixed {
                                feats_ids.push(x["id"].clone());
                            }
                        }
                    }
                }
                out.push(json!({"id": nid, "name": f.name, "type": "pattern", "suppressed": false, "features": feats_ids, "pattern": got[0]}));
            }
            "thread" => {
                let Some(got) = pick(&format!("thread:{}", f.name)).and_then(Value::as_array).cloned() else {
                    return pending(name, feats, planes, choices, constraints, &selected, &face_of, out, nid, &feats[fi].name.clone());
                };
                let t = &f.thread;
                let num = |k: &str| t.get(k).and_then(Value::as_f64).unwrap_or(0.0);
                let mut g = json!({"id": nid, "name": f.name, "type": "thread", "suppressed": false, "face": got[0], "from": got[1],
                                   "designation": format!("M{}x{}", g(num("diameter")), g(num("pitch")))});
                if let Some(l) = t.get("length").and_then(Value::as_f64) {
                    g["length"] = json!(repr(l));
                }
                g["modeled"] = json!(true);
                g["continuous_flanks"] = json!(true);
                out.push(g);
            }
            "mirror" => {
                let Some(got) = pick(&format!("mirror:{}", f.name)).and_then(Value::as_array).cloned() else {
                    return pending(name, feats, planes, choices, constraints, &selected, &face_of, out, nid, &feats[fi].name.clone());
                };
                let (plane, what) = (&got[0], &got[1]);
                let mut g = json!({"id": nid, "name": f.name, "type": "mirror", "suppressed": false, "plane": {"type": "custom", "plane": plane}});
                if what.as_str() == Some("body") {
                    let body = out.iter().find_map(|x| x.get("body_names").and_then(|b| b.get(0)).cloned());
                    g["features"] = json!([]);
                    g["bodies"] = json!(body.map_or(vec![], |b| vec![b]));
                    g["combine"] = json!(true);
                } else {
                    let bn = by_name(&out);
                    g["features"] = json!(what.as_array().map_or(vec![], |w| w.iter().filter_map(|n| bn.get(n.as_str().unwrap_or("")).cloned()).collect::<Vec<_>>()));
                }
                out.push(g);
            }
            "split" => {
                let Some(got) = pick(&format!("split:{}", f.name)).and_then(Value::as_array).cloned() else {
                    return pending(name, feats, planes, choices, constraints, &selected, &face_of, out, nid, &feats[fi].name.clone());
                };
                let (tool, keep) = (&got[0], got[1].as_i64());
                let body = out.iter().find_map(|x| x.get("body_names").and_then(|b| b.get(0)).and_then(Value::as_str).map(str::to_string)).unwrap_or_default();
                let mut g = json!({"id": nid, "name": f.name, "type": "split", "suppressed": false, "body": body,
                                   "plane": {"type": "origin", "name": "XY"}});
                if let Some(line) = tool.get("line") {
                    g["sketch"] = json!(ids[f.profile.as_deref().unwrap_or("")]);
                    g["line"] = line.clone();
                } else {
                    g["plane"] = json!({"type": "custom", "plane": tool["plane"]});
                }
                out.push(g);
                if let Some(k) = keep {
                    // the other piece removed (SolidCraft names it "<body> (1)")
                    nid += 1;
                    let gone = if k == 0 { format!("{body} (1)") } else { body.clone() };
                    out.push(json!({"id": nid, "name": format!("{} (removed)", f.name), "type": "remove", "suppressed": false, "bodies": [gone]}));
                }
            }
            "surfcut" => {
                // the cutting sheets imported (the first under the boundary surface's name where
                // it made it), the solid split by each in turn; the pieces all stay — the delete
                // body feature after it removes what SolidWorks removed
                let imp_nm = feats[..fi].iter().rev().find(|x| x.cls == "moNetBlend_c").map(|x| x.name.clone()).unwrap_or_else(|| format!("{} surface", f.name));
                let body = out.iter().find_map(|x| x.get("body_names").and_then(|b| b.get(0)).and_then(Value::as_str).map(str::to_string)).unwrap_or_default();
                for (k, (txt, pt)) in f.sheets.iter().enumerate() {
                    let nm_k = if k == 0 { imp_nm.clone() } else { format!("{} ({})", imp_nm, k + 1) };
                    out.push(json!({"id": nid, "name": nm_k, "type": "import", "suppressed": false, "file": format!("{nm_k}.step"), "step": txt}));
                    nid += 1;
                    let sp_name = if k == 0 { f.name.clone() } else { format!("{} ({})", f.name, k + 1) };
                    out.push(json!({"id": nid, "name": sp_name, "type": "split", "suppressed": false, "body": body,
                                    "plane": {"type": "origin", "name": "XY"}, "tool": {"body": nm_k, "point": pt}}));
                    nid += 1;
                }
                nid -= 1; // the shared increment below counts the last one
            }
            "deletebody" => {
                let Some(gone) = pick(&format!("deletebody:{}", f.name)).cloned() else {
                    return pending(name, feats, planes, choices, constraints, &selected, &face_of, out, nid, &feats[fi].name.clone());
                };
                let bodies = if gone.is_array() { gone } else { json!([gone]) };
                out.push(json!({"id": nid, "name": f.name, "type": "remove", "suppressed": false, "bodies": bodies}));
            }
            "hole" => {
                let (through, flip) = match pick(&format!("hole:{}", f.name)).and_then(Value::as_array) {
                    Some(a) => (a[0].as_bool().unwrap_or(false), a[1].as_bool().unwrap_or(false)),
                    None => (false, false),
                };
                let h = &f.hole;
                let deg = |v: Option<&Value>, dflt: &str| v.map_or(dflt.to_string(), crate::pyfmt::str_num);
                let hstr = |k: &str| h.get(k).map(crate::pyfmt::str_num).unwrap_or_default();
                let prof = f.profile.clone().unwrap_or_default();
                let slot_feats = if f.points3d.is_empty() {
                    sk_of.get(&prof).map(|sk| slot_hole_features(f, sk, nid, through, flip)).unwrap_or_default()
                } else {
                    Vec::new()
                };
                if !slot_feats.is_empty() {
                    let n = slot_feats.len() as i64;
                    out.extend(slot_feats);
                    nid += n - 1;
                } else if !f.points3d.is_empty() {
                    // one SolidCraft hole per 3D placement point (the face isn't a sketch plane),
                    // each on the axis the part's own solid gives it (hole_point_axes)
                    for (k, (pt, a)) in f.hole_axes.iter().enumerate() {
                        let mut g = json!({"id": nid, "name": if k == 0 { f.name.clone() } else { format!("{} ({})", f.name, k + 1) },
                                           "type": "hole", "suppressed": false, "diameter": hstr("diameter"),
                                           "direction": if flip { a.map(|c| -c) } else { *a },
                                           "position": pt.map(|c| c * 1000.0)});
                        if h.contains_key("depth") && !through {
                            g["depth"] = json!(hstr("depth"));
                        }
                        if h.contains_key("cs_diameter") {
                            g["hole"] = json!({"type": "countersink", "cs_diameter": hstr("cs_diameter"),
                                               "cs_angle": format!("{} deg", deg(h.get("cs_angle"), "90"))});
                        } else if h.contains_key("cb_diameter") {
                            g["hole"] = json!({"type": "counterbore", "cb_diameter": hstr("cb_diameter"),
                                               "cb_depth": hstr("cb_depth")});
                        } else if h.contains_key("tip_angle") && g.get("depth").is_some() {
                            g["hole"] = json!({"type": "drilled", "tip_angle": format!("{} deg", deg(h.get("tip_angle"), ""))});
                        }
                        if let Some(t) = h.get("thread") {
                            g["thread"] = t.clone();
                        }
                        out.push(g);
                        nid += 1;
                    }
                    if Some(feats[fi].name.as_str()) == upto {
                        break;
                    }
                    continue;
                } else {
                let sk = &sk_of[&prof];
                let ([px, py, nrm], t) = sk.plane().unwrap();
                let mut pids: Vec<u32> = sk.points.keys().copied().collect();
                pids.sort();
                // a 3D placement sketch's first point is its origin and still a hole point
                if !sk.planes.iter().any(|(_f, how)| how.contains("3D sketch's points")) {
                    pids.retain(|q| !(*q == 1 && sk.points[q].0.abs().max(sk.points[q].1.abs()) < 1e-12));
                }
                // the hole points are the sketch's own points, not the ends or centres of curves
                let on_curve: HashSet<u32> = sk.lines.iter().flat_map(|l| [l.0, l.1]).chain(sk.arcs.iter().flat_map(|a| [a.0, a.1, a.2])).chain(sk.circles.iter().map(|c| c.0)).collect();
                let own: Vec<u32> = pids.iter().copied().filter(|q| !on_curve.contains(q)).collect();
                if !own.is_empty() {
                    pids = own;
                }
                if let Some(chosen) = pick(&format!("holepts:{}", f.name)).and_then(Value::as_array) {
                    let ch: Vec<u32> = chosen.iter().filter_map(|x| x.as_u64().map(|v| v as u32)).collect();
                    let sel: Vec<u32> = pids.iter().copied().filter(|q| ch.contains(q)).collect();
                    if !sel.is_empty() {
                        pids = sel;
                    }
                }
                // its only point the sketch's origin (a hole on a part's axis): SolidCraft's fixed origin point
                let origin_only = pids.is_empty() && sk.points.contains_key(&1);
                let position: Value = if let Some(q) = pids.first() {
                    let (u, v) = sk.points[q];
                    json!((0..3).map(|k| t[k] * 1000.0 + u * 1000.0 * px[k] + v * 1000.0 * py[k]).collect::<Vec<f64>>())
                } else if origin_only {
                    json!((0..3).map(|k| t[k] * 1000.0).collect::<Vec<f64>>())
                } else {
                    json!([0, 0, 0])
                };
                let mut hole_ids: Vec<String> = pids
                    .iter()
                    .map(|q| {
                        if (*q == 1 || sk.origin_points.contains(q)) && sk.points[q].0.abs().max(sk.points[q].1.abs()) < 1e-12 {
                            "origin".to_string()   // the sketch writer maps a point 1 at (0, 0) to its origin point
                        } else {
                            format!("p{q}")
                        }
                    })
                    .collect();
                if origin_only {
                    hole_ids.push("origin".into());
                }
                let mut points = json!({"sketch": ids[&prof], "ids": hole_ids});
                if flip {
                    points["flip"] = json!(true);
                }
                let mut g = json!({"id": nid, "name": f.name, "type": "hole", "suppressed": false,
                                   "diameter": hstr("diameter"), "direction": [-nrm[0], -nrm[1], -nrm[2]],
                                   "position": position, "points": points});
                if h.contains_key("depth") && !through {
                    g["depth"] = json!(hstr("depth"));
                }
                if h.contains_key("cs_diameter") {
                    g["hole"] = json!({"type": "countersink", "cs_diameter": hstr("cs_diameter"),
                                       "cs_angle": format!("{} deg", deg(h.get("cs_angle"), "90"))});
                } else if h.contains_key("cb_diameter") {
                    g["hole"] = json!({"type": "counterbore", "cb_diameter": hstr("cb_diameter"),
                                       "cb_depth": hstr("cb_depth")});
                } else if h.contains_key("tip_angle") && g.get("depth").is_some() {
                    g["hole"] = json!({"type": "drilled", "tip_angle": format!("{} deg", deg(h.get("tip_angle"), ""))});
                }
                if let Some(t) = h.get("thread") {
                    g["thread"] = t.clone();
                }
                out.push(g);
                }
            }
            "import" => {
                // the body as it was imported, the features after it built on it
                let fm = &mut feats[fi];
                if fm.import_step.is_none() {
                    if let Some(body) = &fm.import_body {
                        fm.import_step = Some(crate::step::body_step(body, &fm.name).unwrap_or_default());
                    }
                }
                out.push(json!({"id": nid, "name": fm.name, "type": "import", "suppressed": false,
                                "file": format!("{}.step", fm.name), "step": fm.import_step.clone().unwrap_or_default()}));
                first = false;
            }
            "plane" => {
                let ([x, y, _n], t) = f.frame.unwrap();
                let base = json!({"type": "custom", "plane": {"origin": [t[0] * 1000.0, t[1] * 1000.0, t[2] * 1000.0], "x_dir": x, "y_dir": y}});
                out.push(json!({"id": nid, "name": f.name, "type": "construction_plane", "suppressed": false,
                                "plane": {"type": "offset", "base": base, "distance": "0"}}));
            }
            _ => {}
        }
        nid += 1;
        if Some(feats[fi].name.as_str()) == upto {
            break;
        }
    }
    design_tail(name, feats, out, nid)
}

/// The design from its features: only sketch dimensions are driving model parameters; feature
/// sizes (extrudes, fillets, chamfers, holes, drafts, offsets, sheet contours) are literals.
pub fn design_tail(name: &str, feats: &[Feature], out: Vec<Value>, nid: i64) -> Value {
    let written: HashSet<String> = out.iter().map(|g| g["name"].as_str().unwrap_or("").to_string()).collect();
    let mut params: Vec<Value> = Vec::new();
    for f in feats.iter().filter(|f| f.kind == "sketch" && written.contains(&f.name)) {
        params.extend(f.sketch.as_ref().unwrap().params.iter().cloned());
    }
    let mut d = json!({"format": "solidcraft/55", "name": name, "units": "mm", "params": params, "features": out, "next_id": nid});
    let rules: Vec<&Feature> = feats.iter().filter(|f| f.kind == "sheetrule" && f.rule.is_some()).collect();
    if !rules.is_empty() {
        d["sheet"] = json!({"rules": rules.iter().map(|f| {
            let r = f.rule.as_ref().unwrap();
            json!({"name": f.name, "thickness": format!("{} mm", repr(round(r.thickness, 9))),
                   "k_factor": repr(round(r.k_factor, 9)), "bend_radius": format!("{} mm", repr(round(r.bend_radius, 9)))})
        }).collect::<Vec<Value>>(), "active": rules[0].name});
    }
    d
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn fillet_blends_only_the_file_selected_edges() {
        let mut f = Feature::new("fillet", "Fillet1", 0, crate::features::FILLET);
        f.radius_mm = Some(0.15);
        let mut feats = vec![f];
        let picks = Picks::new().with("Fillet1", json!([[[0, 0, 0], "edge"]]));
        let d = design("Part", &mut feats, &Choices::new(), &HashMap::new(), true, &picks, None);
        assert_eq!(d["features"].as_array().unwrap().last().unwrap()["tangent_chain"], json!(false));
    }

    #[test]
    fn through_all_both_ways_is_symmetric() {
        let mut f = Feature::new("boss", "Boss1", 0, crate::features::BOSS);
        f.end_type = Some(9);
        f.through_all = true;
        f.mid_plane = true;
        let written = extrude_feature(&f, 2, 1, "positive", "new_body", &[], None);
        assert_eq!(written["extent"], json!({"convention": "total_distance", "direction": "symmetric", "distance": "0", "through_all": true}));
    }

    #[test]
    fn offset_from_surface_uses_the_saved_offset() {
        let mut f = Feature::new("boss", "Boss1", 0, crate::features::BOSS);
        f.end_type = Some(5);
        f.depth_mm = Some(12.7);
        let written = extrude_feature(&f, 2, 1, "positive", "join", &[], Some(&json!([0.0, 0.0, 0.0])));
        assert_eq!(written["extent"]["distance"], "12.7");
        assert_eq!(written["extent"]["to"], json!([0.0, 0.0, 0.0]));
    }

    #[test]
    fn offset_from_surface_waits_for_a_face_choice() {
        let mut sk = Sketch::new("S", 0);
        sk.points.extend([(1, (0.0, 0.0)), (2, (0.010, 0.0))]);
        sk.lines = vec![(1, 2)];
        sk.add_plane(&(crate::features::FRONT, [0.0; 3]), "test", false);
        let mut sketch_feature = Feature::new("sketch", "S", 0, crate::features::SKETCH);
        sketch_feature.sketch = Some(sk);
        let mut boss = Feature::new("boss", "Boss1", 1, crate::features::BOSS);
        boss.profile = Some("S".into());
        boss.end_type = Some(5);
        boss.depth_mm = Some(12.7);
        let mut feats = vec![sketch_feature, boss];
        let written = design("case", &mut feats, &Choices::new(), &HashMap::new(), true, &Picks::new(), None);
        assert_eq!(written["pending"], "Boss1");
    }

    #[test]
    fn mid_plane_extrude_is_symmetric_even_with_a_one_sided_choice() {
        let mut f = Feature::new("boss", "Boss-Extrude1", 0, crate::features::BOSS);
        f.depth_mm = Some(55.0);
        f.mid_plane = true;
        let g = extrude_feature(&f, 2, 1, "positive", "new_body", &[], None);
        assert_eq!(g["extent"]["direction"], "symmetric");
        assert_eq!(g["extent"]["distance"], "55.0");
    }

    #[test]
    fn design_marks_a_sketch_without_a_plane_pending() {
        let mut sk = Sketch::new("S", 0);
        sk.points.insert(1, (0.0, 0.0));
        let mut feature = Feature::new("sketch", "S", 0, crate::features::SKETCH);
        feature.sketch = Some(sk);
        let mut feats = vec![feature];
        let written = design("case", &mut feats, &Choices::new(), &HashMap::new(), true, &Picks::new(), None);
        assert_eq!(written["pending"], "S (no sketch plane)");
    }

    #[test]
    fn design_writes_only_the_features_selected_contours() {
        let mut sk = Sketch::new("Sketch1", 0);
        sk.points.extend([
            (1, (0.0, 0.0)),
            (2, (0.01, 0.0)),
            (3, (0.01, 0.01)),
            (4, (0.0, 0.01)),
            (5, (0.005, 0.005)),
        ]);
        sk.lines = vec![(1, 2), (2, 3), (3, 4), (4, 1)];
        sk.circles = vec![(5, 0.002)];
        sk.add_plane(&(crate::features::FRONT, [0.0; 3]), "test", false);
        let mut sketch = Feature::new("sketch", "Sketch1", 0, crate::features::SKETCH);
        sketch.sketch = Some(sk);
        let mut boss = Feature::new("boss", "Boss1", 1, crate::features::BOSS);
        boss.profile = Some("Sketch1".into());
        boss.depth_mm = Some(5.0);
        boss.selected_loops = Some(vec![vec!["l1".into(), "l2".into(), "l3".into(), "l4".into()]]);
        let mut feats = vec![sketch, boss];
        let d = design("Part", &mut feats, &Choices::new(), &HashMap::new(), true, &Picks::new(), None);
        let written = &d["features"][0]["sketch"];
        assert_eq!(written["counters"]["l"], 4);
        assert_eq!(written["counters"]["c"], 0);
        assert_eq!(written["curves"].as_array().unwrap().len(), 4);
        assert_eq!(d["features"][1]["profiles"]["loops"], json!([["l1", "l2", "l3", "l4"]]));
    }

    #[test]
    fn arc_centre_can_drive_a_point_line_distance() {
        let mut sk = Sketch::new("S", 0);
        sk.points.extend([(1, (0.0, 0.0)), (2, (0.010, 0.0)), (3, (0.0, 0.005))]);
        sk.lines = vec![(1, 2)];
        sk.circles = vec![(3, 0.002)];
        sk.curve_of.extend([(("line".into(), 2), "l1".into()), (("arc".into(), 7), "c1".into())]);
        sk.dims = vec![crate::features::Dim { name: "D8".into(), cls: "sgPntLineDist".into(), value: 0.005,
            handles: vec![Handle { cls: "sgArcHandle".into(), id: 7 }, Handle { cls: "sgLineHandle".into(), id: 2 }] }];
        sk.add_plane(&(crate::features::FRONT, [0.0; 3]), "test", false);
        let written = sketch_feature(&mut sk, 1, true);
        assert_eq!(sk.params[0]["name"], "S_D8");
        assert_eq!(written["sketch"]["constraints"][0]["type"], "point_line_distance");
    }

    #[test]
    fn point_line_distance_can_use_generic_point_distance_class() {
        let mut sk = Sketch::new("S", 0);
        sk.points.extend([(1, (0.0, 0.0)), (2, (0.005, 0.0)), (3, (0.005, 0.004))]);
        sk.lines = vec![(2, 3)];
        sk.curve_of.insert(("line".into(), 2), "l1".into());
        sk.dims = vec![crate::features::Dim { name: "D5".into(), cls: "sgPntPntDist".into(), value: 0.005,
            handles: vec![Handle { cls: "sgPointHandle".into(), id: 0 }, Handle { cls: "sgLineHandle".into(), id: 2 }] }];
        sk.add_plane(&(crate::features::FRONT, [0.0; 3]), "test", false);
        let written = sketch_feature(&mut sk, 1, true);
        assert_eq!(sk.params[0]["name"], "S_D5");
        assert_eq!(written["sketch"]["constraints"][0]["type"], "point_line_distance");
    }

    #[test]
    fn dimensions_use_only_references_that_match_the_saved_geometry() {
        let mut sk = Sketch::new("S", 0);
        sk.points.extend([(4, (-0.019, 0.0)), (5, (0.019, 0.0)), (6, (0.0, 0.0))]);
        sk.circles = vec![(4, 0.002), (5, 0.002)];
        sk.add_plane(&(crate::features::FRONT, [0.0; 3]), "test", false);
        sk.dims = vec![crate::features::Dim { name: "D3".into(), cls: "sgPntPntDist".into(), value: 0.038,
            handles: vec![Handle { cls: "sgPointHandle".into(), id: 5 }, Handle { cls: "sgPointHandle".into(), id: 4 }] }];
        let _d = sketch_feature(&mut sk, 1, true);
        assert_eq!(sk.params[0]["name"], "S_D3");
        sk.dims[0].value = 0.039;
        let _d = sketch_feature(&mut sk, 1, true);
        assert!(sk.params.is_empty());
        assert_eq!(sk.dims_skipped, ["D3 (sgPntPntDist)"]);

        let mut sk = Sketch::new("S", 0);
        sk.points.extend([(2, (-0.005, 0.070)), (3, (0.005, 0.070))]);
        sk.lines = vec![(2, 3)];
        sk.curve_of.insert(("line".into(), 2), "l1".into());
        sk.add_plane(&(crate::features::FRONT, [0.0; 3]), "test", false);
        sk.dims = vec![crate::features::Dim { name: "D4".into(), cls: "sgPntLineDist".into(), value: 0.070,
            handles: vec![Handle { cls: "sgPointHandle".into(), id: 0 }, Handle { cls: "sgLineHandle".into(), id: 2 }] }];
        let d = sketch_feature(&mut sk, 1, true);
        assert_eq!(sk.params[0]["name"], "S_D4");
        assert_eq!(d["sketch"]["constraints"][0]["type"], "point_line_distance");

        for (cls, value) in [("sgPntPntDist", 0.010), ("sgPntPntVertDist", 10.0f64.hypot(10.0) / 1000.0)] {
            let mut diagonal = Sketch::new("S", 0);
            diagonal.points.extend([(1, (0.0, 0.0)), (2, (0.010, 0.010))]);
            diagonal.add_plane(&(crate::features::FRONT, [0.0; 3]), "test", false);
            diagonal.dims = vec![crate::features::Dim { name: "D9".into(), cls: cls.into(), value,
                handles: vec![Handle { cls: "sgPointHandle".into(), id: 0 }, Handle { cls: "sgPointHandle".into(), id: 1 }] }];
            let _d = sketch_feature(&mut diagonal, 1, true);
            assert!(diagonal.params.is_empty());
        }

        let mut preferred = Sketch::new("S", 0);
        preferred.points.extend([(1, (0.0, 0.0)), (2, (0.010, 0.0)), (3, (0.020, 0.0))]);
        preferred.add_plane(&(crate::features::FRONT, [0.0; 3]), "test", false);
        preferred.dims = vec![crate::features::Dim { name: "D1".into(), cls: "sgPntPntDist".into(), value: 0.010,
            handles: vec![Handle { cls: "sgPointHandle".into(), id: 1 }, Handle { cls: "sgPointHandle".into(), id: 2 }] }];
        let d = sketch_feature(&mut preferred, 1, true);
        assert_eq!(preferred.params[0]["name"], "S_D1");
        assert_eq!((d["sketch"]["constraints"][0]["p"].as_u64(), d["sketch"]["constraints"][0]["q"].as_u64()), (Some(1), Some(2)));

        let mut positioned = Sketch::new("S", 0);
        positioned.points.extend([(1, (0.0, 0.0)), (2, (0.099, 0.0)), (4, (0.020, 0.0)), (5, (0.030, 0.0)), (6, (0.010, 0.0))]);
        positioned.add_plane(&(crate::features::FRONT, [0.0; 3]), "test", false);
        positioned.dims = vec![crate::features::Dim { name: "D2".into(), cls: "sgPntPntDist".into(), value: 0.010,
            handles: vec![Handle { cls: "sgPointHandle".into(), id: 4 }, Handle { cls: "sgPointHandle".into(), id: 0 }] }];
        let _d = sketch_feature(&mut positioned, 1, true);
        assert_eq!(positioned.params[0]["name"], "S_D2");

        let mut one_based = Sketch::new("S", 0);
        one_based.points.extend([(1, (0.0, 0.0)), (2, (0.099, 0.0)), (4, (0.020, 0.0)), (8, (0.010, 0.0)), (6, (0.030, 0.0))]);
        one_based.add_plane(&(crate::features::FRONT, [0.0; 3]), "test", false);
        one_based.dims = vec![crate::features::Dim { name: "D3".into(), cls: "sgPntPntDist".into(), value: 0.010,
            handles: vec![Handle { cls: "sgPointHandle".into(), id: 4 }, Handle { cls: "sgPointHandle".into(), id: 0 }] }];
        let _d = sketch_feature(&mut one_based, 1, true);
        assert_eq!(one_based.params[0]["name"], "S_D3");
    }

    #[test]
    fn point_distance_fallback_accepts_a_tied_measure_in_point_order() {
        let mut sk = Sketch::new("S", 0);
        sk.points.extend([(1, (0.100, 0.0)), (2, (0.100, 0.010)), (3, (0.120, 0.100)), (4, (0.120, 0.110))]);
        sk.add_plane(&(crate::features::FRONT, [0.0; 3]), "test", false);
        sk.dims = vec![crate::features::Dim { name: "D2".into(), cls: "sgPntPntDist".into(), value: 0.010,
            handles: vec![Handle { cls: "sgPointHandle".into(), id: 998 }, Handle { cls: "sgPointHandle".into(), id: 999 }] }];
        let written = sketch_feature(&mut sk, 1, true);
        assert_eq!(sk.params[0]["name"], "S_D2");
        assert!(sk.dims_skipped.is_empty());
        assert_eq!(written["sketch"]["constraints"][0]["type"], "distance");
    }

    #[test]
    fn vertical_relation_allows_extra_point_operands() {
        let mut sk = Sketch::new("S", 0);
        sk.points.extend([(1, (0.0, 0.0)), (2, (0.0, 0.010)), (3, (0.0, 0.005))]);
        sk.lines = vec![(1, 2)];
        sk.curve_of.insert(("line".into(), 4), "l1".into());
        sk.relations = vec![crate::features::Relation { kind: 5, groups: vec![vec![
            Handle { cls: "line".into(), id: 4 },
            Handle { cls: "point".into(), id: 1 },
            Handle { cls: "point".into(), id: 3 },
        ]] }];
        sk.add_plane(&(crate::features::FRONT, [0.0; 3]), "test", false);
        let written = sketch_feature(&mut sk, 1, true);
        assert_eq!(sk.relations_skipped, 0);
        assert_eq!(written["sketch"]["constraints"][0]["type"], "vertical");
    }

    #[test]
    fn external_origin_reference_point_is_written_as_the_fixed_origin() {
        let mut sk = Sketch::new("S", 0);
        sk.points.extend([(8, (0.0, 0.0)), (9, (0.015, 0.0)), (10, (0.0, 0.0))]);
        sk.lines = vec![(8, 9)];
        sk.origin_points.insert(10);
        sk.raw_point_ids = vec![Some(8), Some(9), Some(10)];
        sk.relations = vec![crate::features::Relation { kind: 9, groups: vec![vec![
            Handle { cls: "point".into(), id: 2 }, Handle { cls: "point".into(), id: 0 },
        ]] }];
        sk.add_plane(&(crate::features::FRONT, [0.0; 3]), "test", false);
        let written = sketch_feature(&mut sk, 1, true);
        let ids: Vec<&str> = written["sketch"]["points"].as_array().unwrap().iter().map(|p| p["id"].as_str().unwrap()).collect();
        assert_eq!(ids, ["origin", "p8", "p9"]);
        assert_eq!(written["sketch"]["constraints"][0], json!({"type": "coincident", "p": 0, "q": 1, "id": "k1"}));
    }

    #[test]
    fn contour_filter_preserves_positional_dimension_references() {
        let mut sk = Sketch::new("S", 0);
        sk.points.extend([(9, (0.099, 0.0)), (20, (0.0, 0.0)), (4, (0.005, 0.0)), (8, (0.010, 0.0))]);
        sk.lines = vec![(20, 4), (4, 8)];
        sk.dims = vec![crate::features::Dim { name: "D5".into(), cls: "sgPntPntDist".into(), value: 0.005,
            handles: vec![Handle { cls: "sgPointHandle".into(), id: 1 }, Handle { cls: "sgPointHandle".into(), id: 2 }] }];
        sk.add_plane(&(crate::features::FRONT, [0.0; 3]), "test", false);
        let mut selected = crate::features::sketch::select_sketch_loops(&sk, &[vec!["l1".into()]]);
        let written = sketch_feature(&mut selected, 1, true);
        assert_eq!(selected.params[0]["name"], "S_D5");
        assert_eq!(selected.point_order, [9, 20, 4, 8]);
        assert_eq!(written["sketch"]["constraints"][0]["type"], "distance");
    }

    #[test]
    fn arc_centres_can_drive_a_point_distance() {
        let mut sk = Sketch::new("S", 0);
        sk.points.extend([(1, (0.0, 0.0)), (2, (0.010, 0.0))]);
        sk.circles = vec![(1, 0.002), (2, 0.003)];
        sk.curve_of.extend([(("arc".into(), 4), "c1".into()), (("arc".into(), 7), "c2".into())]);
        sk.dims = vec![crate::features::Dim { name: "D8".into(), cls: "sgPntPntDist".into(), value: 0.010,
            handles: vec![Handle { cls: "sgArcHandle".into(), id: 4 }, Handle { cls: "sgArcHandle".into(), id: 7 }] }];
        sk.add_plane(&(crate::features::FRONT, [0.0; 3]), "test", false);
        let written = sketch_feature(&mut sk, 1, true);
        assert_eq!(sk.params[0]["name"], "S_D8");
        assert_eq!(written["sketch"]["constraints"][0]["type"], "distance");
    }

    #[test]
    fn unique_line_length_can_drive_a_point_distance() {
        let mut sk = Sketch::new("S", 0);
        sk.points.extend([(1, (0.0, 0.0)), (2, (0.010, 0.0)), (3, (0.0, 0.0)), (4, (0.020, 0.0))]);
        sk.lines = vec![(1, 2), (3, 4)];
        sk.curve_of.extend([(("line".into(), 4), "l1".into()), (("line".into(), 0), "l2".into())]);
        sk.dims = vec![crate::features::Dim { name: "D5".into(), cls: "sgPntPntDist".into(), value: 0.010,
            handles: vec![Handle { cls: "sgLineHandle".into(), id: 4 }, Handle { cls: "sgLineHandle".into(), id: 0 }] }];
        sk.add_plane(&(crate::features::FRONT, [0.0; 3]), "test", false);
        let written = sketch_feature(&mut sk, 1, true);
        assert_eq!(sk.params[0]["name"], "S_D5");
        assert_eq!(written["sketch"]["constraints"][0]["type"], "distance");
        sk.lines[1] = (3, 2);
        sketch_feature(&mut sk, 1, true);
        assert!(sk.params.is_empty());
    }

    #[test]
    fn generic_point_distance_can_use_parallel_line_separation() {
        let mut sk = Sketch::new("S", 0);
        sk.points.extend([(1, (0.0, 0.0)), (2, (0.010, 0.0)), (3, (0.0, 0.003)), (4, (0.020, 0.003))]);
        sk.lines = vec![(1, 2), (3, 4)];
        sk.curve_of.extend([(("line".into(), 2), "l1".into()), (("line".into(), 1), "l2".into())]);
        sk.dims = vec![crate::features::Dim { name: "D5".into(), cls: "sgPntPntDist".into(), value: 0.003,
            handles: vec![Handle { cls: "sgLineHandle".into(), id: 2 }, Handle { cls: "sgLineHandle".into(), id: 1 }] }];
        sk.add_plane(&(crate::features::FRONT, [0.0; 3]), "test", false);
        let written = sketch_feature(&mut sk, 1, true);
        assert_eq!(sk.params[0]["name"], "S_D5");
        assert_eq!(written["sketch"]["constraints"][0]["type"], "parallel");
        assert_eq!(written["sketch"]["constraints"][1]["type"], "point_line_distance");
    }

    #[test]
    fn origin_horizontal_diameter_uses_a_derived_radial_parameter() {
        let mut sk = Sketch::new("S", 0);
        sk.points.extend([(9, (0.0, 0.0)), (2, (0.0, 0.002)), (3, (0.010, 0.002))]);
        sk.lines = vec![(2, 3)];
        sk.curve_of.insert(("line".into(), 5), "l1".into());
        sk.relations = vec![crate::features::Relation { kind: 4, groups: vec![vec![Handle { cls: "line".into(), id: 0 }]] }];
        sk.origin_external = true;
        sk.diameter_names.insert("D4".into());
        sk.dims = vec![crate::features::Dim { name: "D4".into(), cls: "sgLLDist".into(), value: 0.004,
            handles: vec![Handle { cls: "sgLineHandle".into(), id: 5 }, Handle { cls: "sgLineHandle".into(), id: 0 }] }];
        sk.add_plane(&(crate::features::FRONT, [0.0; 3]), "test", false);
        let written = sketch_feature(&mut sk, 1, true);
        assert_eq!(sk.params[0]["expr"], "4.0");
        assert_eq!(sk.params[1]["expr"], "S_D4 / 2");
        assert_eq!(written["sketch"]["constraints"][0]["value"], 2.0);
        sk.relations.clear();
        sketch_feature(&mut sk, 1, true);
        assert!(sk.params.is_empty());
    }

    #[test]
    fn contour_filter_retains_circle_dimension_references_as_construction() {
        let mut sk = Sketch::new("S", 0);
        sk.points.extend([(1, (0.0, 0.0)), (2, (0.010, 0.0))]);
        sk.lines = vec![(1, 2)];
        sk.circles = vec![(1, 0.002)];
        sk.curve_of.extend([(("line".into(), 1), "l1".into()), (("arc".into(), 7), "c1".into())]);
        sk.dims = vec![crate::features::Dim { name: "D7".into(), cls: "sgCircleDim".into(), value: 0.004,
            handles: vec![Handle { cls: "sgArcHandle".into(), id: 7 }] }];
        sk.add_plane(&(crate::features::FRONT, [0.0; 3]), "test", false);
        let mut selected = crate::features::sketch::select_sketch_loops(&sk, &[vec!["l1".into()]]);
        let written = sketch_feature(&mut selected, 1, true);
        assert_eq!(selected.params[0]["name"], "S_D7");
        assert_eq!(selected.construction_circles.into_iter().collect::<Vec<_>>(), [0]);
        assert_eq!(written["sketch"]["curves"][1]["construction"], true);
    }

    #[test]
    fn line_distance_needs_two_parallel_lines_and_the_matching_separation() {
        let mut sk = Sketch::new("S", 0);
        sk.points.extend([(1, (0.0, 0.0)), (2, (0.010, 0.0)), (3, (0.0, 0.003)), (4, (0.010, 0.003))]);
        sk.lines = vec![(1, 2), (3, 4)];
        sk.curve_of.extend([(("line".into(), 2), "l1".into()), (("line".into(), 1), "l2".into())]);
        sk.add_plane(&(crate::features::FRONT, [0.0; 3]), "test", false);
        sk.dims = vec![crate::features::Dim { name: "D1".into(), cls: "sgLLDist".into(), value: 0.003,
            handles: vec![Handle { cls: "sgLineHandle".into(), id: 2 }, Handle { cls: "sgLineHandle".into(), id: 1 }] }];
        let d = sketch_feature(&mut sk, 1, true);
        assert_eq!(sk.params[0]["name"], "S_D1");
        let types: Vec<&str> = d["sketch"]["constraints"].as_array().unwrap().iter().filter_map(|c| c["type"].as_str()).collect();
        assert_eq!(types, ["parallel", "point_line_distance"]);
        sk.dims[0].value = 0.004;
        let _d = sketch_feature(&mut sk, 1, true);
        assert!(sk.params.is_empty());
        sk.dims[0].value = 0.003;
        sk.dims[0].handles.truncate(1);
        let _d = sketch_feature(&mut sk, 1, true);
        assert!(sk.params.is_empty());
    }

    #[test]
    fn contour_filter_retains_line_dimension_references_as_construction() {
        let mut sk = Sketch::new("S", 0);
        sk.points.extend([(1, (0.0, 0.0)), (2, (0.010, 0.0)), (3, (0.0, 0.003)), (4, (0.010, 0.003))]);
        sk.lines = vec![(1, 2), (3, 4)];
        sk.curve_of.extend([(("line".into(), 2), "l1".into()), (("line".into(), 1), "l2".into())]);
        sk.dims = vec![crate::features::Dim { name: "D1".into(), cls: "sgLLDist".into(), value: 0.003,
            handles: vec![Handle { cls: "sgLineHandle".into(), id: 2 }, Handle { cls: "sgLineHandle".into(), id: 1 }] }];
        sk.add_plane(&(crate::features::FRONT, [0.0; 3]), "test", false);
        let mut selected = crate::features::sketch::select_sketch_loops(&sk, &[vec!["l1".into()]]);
        sketch_feature(&mut selected, 1, true);
        assert_eq!(selected.params[0]["name"], "S_D1");
        assert_eq!(selected.construction.into_iter().collect::<Vec<_>>(), [1]);
        assert_eq!(selected.lines.len(), 2);
    }

    #[test]
    fn contour_filter_retains_point_line_reference_beyond_profile_span() {
        let mut sk = Sketch::new("S", 0);
        sk.points.extend([(1, (0.0, 0.0)), (2, (0.010, 0.0)), (3, (0.005, 0.0)), (4, (0.005, 0.004))]);
        sk.lines = vec![(1, 2), (3, 4)];
        sk.curve_of.extend([(("line".into(), 1), "l1".into()), (("line".into(), 2), "l2".into())]);
        sk.dims = vec![crate::features::Dim { name: "D6".into(), cls: "sgPntLineDist".into(), value: 0.005,
            handles: vec![Handle { cls: "sgPointHandle".into(), id: 0 }, Handle { cls: "sgLineHandle".into(), id: 2 }] }];
        sk.add_plane(&(crate::features::FRONT, [0.0; 3]), "test", false);
        let mut selected = crate::features::sketch::select_sketch_loops(&sk, &[vec!["l1".into()]]);
        sketch_feature(&mut selected, 1, true);
        assert_eq!(selected.params[0]["name"], "S_D6");
        assert_eq!(selected.construction.into_iter().collect::<Vec<_>>(), [1]);
        assert_eq!(selected.lines.len(), 2);
    }

    #[test]
    fn relation_uses_only_a_unique_resolving_point_reading() {
        let mut sk = Sketch::new("S", 0);
        sk.points.extend([(8, (0.0, 0.0)), (9, (0.0, 0.0))]);
        sk.relations = vec![crate::features::Relation { kind: 9, groups: vec![vec![
            Handle { cls: "point".into(), id: 8 }, Handle { cls: "point".into(), id: 9 },
        ]] }];
        sk.add_plane(&(crate::features::FRONT, [0.0; 3]), "test", false);
        let written = sketch_feature(&mut sk, 1, true);
        assert_eq!(written["sketch"]["constraints"][0]["type"], "coincident");
        assert_eq!(sk.relations_skipped, 0);
    }

    #[test]
    fn angle_dimension_uses_an_exact_directed_line_angle() {
        let mut sk = Sketch::new("S", 0);
        sk.points.extend([(1, (0.0, 0.0)), (2, (0.010, 0.0)), (3, (0.0, 0.0)),
                          (4, (0.010 * (std::f64::consts::PI / 6.0).cos(), 0.010 * (std::f64::consts::PI / 6.0).sin()))]);
        sk.lines = vec![(1, 2), (3, 4)];
        sk.curve_of.extend([(("line".into(), 1), "l1".into()), (("line".into(), 0), "l2".into())]);
        sk.add_plane(&(crate::features::FRONT, [0.0; 3]), "test", false);
        sk.dims = vec![crate::features::Dim { name: "D1".into(), cls: "sgAnglDim".into(), value: std::f64::consts::PI / 6.0,
            handles: vec![Handle { cls: "sgLineHandle".into(), id: 1 }, Handle { cls: "sgLineHandle".into(), id: 0 }, Handle { cls: "sgLineHandle".into(), id: 0 }] }];
        let d = sketch_feature(&mut sk, 1, true);
        assert_eq!(d["sketch"]["constraints"][0]["type"], "angle");
        assert_eq!(sk.params, [json!({"name": "S_D1", "expr": "30.0 deg", "model": true, "unit": "deg"})]);
        sk.dims[0].value += 1e-6;
        let _d = sketch_feature(&mut sk, 1, true);
        assert!(sk.params.is_empty());
    }

    #[test]
    fn edge_offset_sketch_is_written_as_a_solidcraft_offset() {
        use crate::features::EdgeOffset;
        let mut sk = Sketch::new("S", 0);
        sk.points.extend([(8, (0.0, 0.0059)), (19, (0.0, 0.003))]);
        sk.circles = vec![(8, 0.000475), (19, 0.000475)];
        sk.dims = vec![
            crate::features::Dim { name: "D1".into(), cls: "sgOffsetDim".into(), value: 0.000025, handles: vec![] },
            crate::features::Dim { name: "D2".into(), cls: "sgOffsetDim".into(), value: 0.000025, handles: vec![] },
        ];
        sk.edge_offsets = vec![
            EdgeOffset { out: "c1".into(), center: (0.0, 0.0059), radius: 0.0005, dist: Some(0.000025) },
            EdgeOffset { out: "c2".into(), center: (0.0, 0.003), radius: 0.0005, dist: Some(0.000025) },
        ];
        sk.proj_sources.extend([("c1".to_string(), (7i64, "c2".to_string())), ("c2".to_string(), (7, "c1".to_string()))]);
        sk.add_plane(&(crate::features::FRONT, [0.0; 3]), "test", false);
        let g = sketch_feature(&mut sk, 3, true);
        let body = &g["sketch"];
        assert_eq!(body["links"], json!([
            {"id": "j1", "kind": "project", "source": {"curve": "c2", "sketch": 7, "type": "sketch_curve"}},
            {"id": "j2", "kind": "project", "source": {"curve": "c1", "sketch": 7, "type": "sketch_curve"}},
        ]));
        assert_eq!(body["offsets"], json!([
            {"closed": true, "distance": 0.025, "outputs": ["c1"], "sources": [["c3", true]]},
            {"closed": true, "distance": 0.025, "outputs": ["c2"], "sources": [["c4", true]]},
        ]));
        assert_eq!(body["constraints"][0], json!({"id": "k1", "output": "c1", "param": "S_D1", "reverse": false, "type": "offset_distance", "value": 0.025}));
        assert_eq!(sk.params, [json!({"name": "S_D1", "expr": "0.025", "model": true, "unit": "mm"}),
                               json!({"name": "S_D2", "expr": "0.025", "model": true, "unit": "mm"})]);
        let pts = body["points"].as_array().unwrap();
        assert_eq!(pts.len(), 3);
        assert_eq!((pts[1]["id"].as_str(), pts[1]["fixed"].as_bool(), pts[1]["link"].as_str()), (Some("p1"), Some(true), Some("j1")));
        assert_eq!((pts[2]["id"].as_str(), pts[2]["fixed"].as_bool(), pts[2]["link"].as_str()), (Some("p2"), Some(true), Some("j2")));
        assert!((pts[1]["pos"][1].as_f64().unwrap() - 5.9).abs() < 1e-9);
        assert!((pts[2]["pos"][1].as_f64().unwrap() - 3.0).abs() < 1e-9);
        let ids: Vec<&str> = body["curves"].as_array().unwrap().iter().map(|c| c["id"].as_str().unwrap()).collect();
        assert_eq!(ids, ["c3", "c4", "c1", "c2"]);
        assert_eq!(body["counters"], json!({"a": 0, "c": 4, "j": 2, "k": 2, "l": 0, "p": 2}));
    }

    #[test]
    fn edge_offset_source_resolves_to_an_earlier_sketch_circle() {
        use crate::features::EdgeOffset;
        let mut s2 = Sketch::new("S2", 0);
        s2.points.extend([(2, (0.0, 0.0059)), (3, (0.0, 0.003))]);
        s2.circles = vec![(2, 0.0005), (3, 0.0005)];
        s2.add_plane(&(crate::features::FRONT, [0.0; 3]), "test", false);
        let g2 = sketch_feature(&mut s2, 1, true);
        let mut s3 = Sketch::new("S3", 0);
        s3.edge_offsets = vec![EdgeOffset { out: "c1".into(), center: (0.0, 0.0059), radius: 0.0005, dist: None }];
        s3.add_plane(&(crate::features::FRONT, [0.0; 3]), "test", false);
        assert_eq!(proj_sources(&s3, &[g2]).get("c1"), Some(&(1, "c1".to_string())));
    }

    #[test]
    fn local_offset_sketch_is_written_as_a_solidcraft_offset() {
        let mut sk = Sketch::new("S", 0);
        sk.points.extend([
            (1, (0.0, 0.0)), (2, (0.01, 0.0)), (3, (0.01, 0.01)), (4, (0.005, 0.005)),
        ]);
        sk.lines = vec![(1, 2)];
        sk.arcs = vec![(2, 3, 4)];
        sk.local_offsets = vec![
            LocalOffset { out: "l1".into(), kind: "line".into(),
                          src: vec![(0.0, 0.0), (0.01, 0.0)], distance: 0.001, value: 1.0 },
            LocalOffset { out: "a1".into(), kind: "arc".into(),
                          src: vec![(0.01, 0.0), (0.01, 0.01), (0.005, 0.005)], distance: 0.001, value: 1.0 },
        ];
        sk.add_plane(&(crate::features::FRONT, [0.0; 3]), "test", false);
        let g = sketch_feature(&mut sk, 1, true);
        let body = &g["sketch"];
        assert_eq!(body["offsets"], json!([
            {"closed": false, "distance": 1.0, "outputs": ["l1"], "sources": [["s1", true]]},
            {"closed": false, "distance": 1.0, "outputs": ["a1"], "sources": [["s2", true]]},
        ]));
        assert_eq!(body["constraints"], json!([
            {"id": "k1", "output": "l1", "param": "S_D1", "reverse": false, "type": "offset_distance", "value": 1.0},
            {"id": "k2", "output": "a1", "param": "S_D1", "reverse": false, "type": "offset_distance", "value": 1.0},
        ]));
        assert_eq!(sk.params, [json!({"name": "S_D1", "expr": "1.0", "model": true, "unit": "mm"})]);
        let curves: HashMap<&str, &Value> = body["curves"].as_array().unwrap().iter()
            .map(|c| (c["id"].as_str().unwrap(), c)).collect();
        assert!(curves["s1"]["construction"].as_bool().unwrap());
        assert!(curves["s2"]["construction"].as_bool().unwrap());
        assert!(!curves["l1"]["construction"].as_bool().unwrap());
        assert!(!curves["a1"]["construction"].as_bool().unwrap());
        assert_eq!(body["counters"], json!({"a": 2, "c": 0, "k": 2, "l": 2, "p": 3}));
    }
}
