//! A fillet's edges in the rebuilt SolidCraft design (port of `sw2sc/fillets.py`).
//!
//! SolidWorks names a fillet's edges by the faces meeting there: a face swept by a sketch entity
//! of a feature, or a feature's end face (0 start, 1 end). SolidCraft names an edge the same way
//! (`F5:side:l3|F5:top`, `model.edges`). Which of our sketch curves an entity number is, and which
//! end face is SolidCraft's start or top, are solved for: an assignment is kept when every edge
//! SolidWorks names is an edge of the rebuilt body.

use std::collections::{BTreeSet, HashMap, HashSet};
use std::sync::OnceLock;

use regex::Regex;
use serde_json::{json, Value};

use crate::features::{Edge, FaceRef, Feature};
use crate::verify::Evaluator;

pub const MAX_SOLUTIONS: usize = 40;
pub const BUDGET: usize = 200_000;

/// A SolidCraft face: (side | end | blend, design feature id, curve / start|top|bottom|end / edge).
pub type ScFace = (&'static str, i64, String);
pub type ScPair = (ScFace, ScFace);
/// An edge of the body: its two faces, its mid point, its name.
pub type ScEdge = (ScPair, Value, String);
/// SolidWorks face -> SolidCraft face.
pub type Amap = HashMap<FaceRef, ScFace>;

fn face_re() -> &'static Regex {
    static R: OnceLock<Regex> = OnceLock::new();
    R.get_or_init(|| Regex::new(r"^F(\d+):(?:side:([A-Za-z]+\d+)(?:#\[[^\]]*\])?|(start|top|bottom|end)(?:#\[[^\]]*\])?|blend\((.*)\))$").unwrap())
}

fn pattern_suffix() -> &'static Regex {
    static R: OnceLock<Regex> = OnceLock::new();
    R.get_or_init(|| Regex::new(r"(?:@F\d+\.\d+)+$").unwrap())
}

/// An edge name's two faces: split at the `|` outside parentheses.
fn split(name: &str) -> Vec<String> {
    let (mut parts, mut depth, mut cur) = (Vec::new(), 0i32, String::new());
    for ch in name.chars() {
        if ch == '|' && depth == 0 {
            parts.push(std::mem::take(&mut cur));
            continue;
        }
        depth += (ch == '(') as i32 - (ch == ')') as i32;
        cur.push(ch);
    }
    parts.push(cur);
    parts
}

/// (kind, feature id, which) for each of an edge's two faces.
pub fn faces(name: &str) -> Option<ScPair> {
    let mut out = Vec::new();
    for part in split(name) {
        // a face of a pattern / mirror copy carries the copy suffix (`@F7.1`): the base face is
        // what SolidWorks' own face references name
        let part = pattern_suffix().replace(&part, "").into_owned();
        let m = face_re().captures(&part)?;
        let fid: i64 = m[1].parse().ok()?;
        out.push(if let Some(c) = m.get(2) {
            ("side", fid, c.as_str().to_string())
        } else if let Some(c) = m.get(3) {
            ("end", fid, c.as_str().to_string())
        } else {
            ("blend", fid, m.get(4).map_or(String::new(), |c| c.as_str().to_string()))
        });
    }
    if out.len() == 2 {
        let b = out.pop().unwrap();
        Some((out.pop().unwrap(), b))
    } else {
        None
    }
}

/// Every edge of the design's bodies: (faces, mid point, name).
pub fn body_edges(design: &Value, ev: &mut dyn Evaluator) -> Option<Vec<ScEdge>> {
    body_edges_full(design, ev).map(|x| x.0)
}

/// Every edge as the host gives it (records with start, end, mid, name), for the chamfer fills.
pub fn body_edges_full(design: &Value, ev: &mut dyn Evaluator) -> Option<(Vec<ScEdge>, Vec<(Value, String)>, Vec<Value>)> {
    let all = ev.edges(design)?;
    let mut out = Vec::new();
    let mut raw = Vec::new();
    for e in all.as_array()? {
        let name = e.get("name").and_then(Value::as_str).unwrap_or("");
        if !e["mid"].is_null() {
            raw.push((e["mid"].clone(), name.to_string()));
        }
        if let Some(fc) = faces(name) {
            out.push((fc, e["mid"].clone(), name.to_string()));
        }
    }
    Some((out, raw, all.as_array()?.clone()))
}

/// The same, and every edge as (mid point, name), those whose faces aren't read too (a hole's
/// bore); see the Python.
pub fn body_edges_raw(design: &Value, ev: &mut dyn Evaluator) -> Option<(Vec<ScEdge>, Vec<(Value, String)>)> {
    body_edges_full(design, ev).map(|x| (x.0, x.1))
}

/// Every face of the design's bodies as `model.faces` gives it.
pub fn body_faces(design: &Value, ev: &mut dyn Evaluator) -> Vec<Value> {
    ev.faces(design).and_then(|v| v.as_array().cloned()).unwrap_or_default()
}

fn key_pair(a: &ScFace, b: &ScFace) -> (ScFace, ScFace) {
    if a <= b { (a.clone(), b.clone()) } else { (b.clone(), a.clone()) }
}

/// One answer: the SolidCraft edges (mid point, name) in SolidWorks' order, with every
/// assignment that reaches them.
pub type Solution = (Vec<(Value, String)>, Vec<Amap>);

/// Assignments of SolidWorks faces to SolidCraft's that make every edge in `sw_edges` an edge of
/// `sc_edges` (see the Python for the search).
#[allow(clippy::too_many_arguments)]
pub fn solve(
    sw_edges: &[Edge], sc_edges: &[ScEdge], design_id: &HashMap<u32, i64>, sketch_curves: &HashMap<i64, Vec<String>>,
    known: Option<&[Amap]>, blends: &HashMap<i64, Vec<String>>, ends: &[Edge], all_edges: &[ScEdge],
    local_ids: &HashMap<i64, HashMap<u32, String>>,
) -> Vec<Solution> {
    let all_edges = if all_edges.is_empty() { sc_edges } else { all_edges };
    let touching: HashSet<(ScFace, ScFace)> = all_edges.iter().map(|(fc, _, _)| key_pair(&fc.0, &fc.1)).collect();
    // (face ref, face ref) pairs that must touch: an edge's end faces border its faces
    let mut borders: HashMap<FaceRef, HashSet<FaceRef>> = HashMap::new();
    for ((a, b), e2) in sw_edges.iter().zip(ends.iter()) {
        for x in [e2.0, e2.1] {
            for y in [*a, *b] {
                if x != y && x.side && y.side {
                    borders.entry(x).or_default().insert(y);
                    borders.entry(y).or_default().insert(x);
                }
            }
        }
    }
    // a curve whose face comes in pieces can be several SolidWorks entities
    static PIECE: OnceLock<Regex> = OnceLock::new();
    let piece = PIECE.get_or_init(|| Regex::new(r"F(\d+):side:([A-Za-z]+\d+)(#\[[^\]]*\])").unwrap());
    let mut pieces: HashMap<(i64, String), HashSet<String>> = HashMap::new();
    for (_fc, _m, name) in all_edges {
        for m in piece.captures_iter(name) {
            pieces.entry((m[1].parse().unwrap_or(0), m[2].to_string())).or_default().insert(m[3].to_string());
        }
    }
    let split_n: HashMap<(i64, String), usize> = pieces.into_iter().map(|(k, v)| (k, v.len())).collect();
    let no_borders = HashSet::new();
    let fits = |r: &FaceRef, face: &ScFace, amap: &Amap| -> Option<Amap> {
        let d = *design_id.get(&r.fid)?;
        if face.1 != d {
            return None;
        }
        if let Some(have) = amap.get(r) {
            return if have == face { Some(Amap::new()) } else { None };
        }
        if r.side {
            let is_blend = blends.contains_key(&d);
            let want = if is_blend { "blend" } else { "side" };
            let pool: &[String] = if is_blend { &blends[&d] } else { sketch_curves.get(&d).map_or(&[][..], |v| v.as_slice()) };
            if face.0 != want || !pool.contains(&face.2) {
                return None;
            }
            if let Some(lm) = local_ids.get(&d) {
                if let Some(direct) = lm.get(&r.v) {
                    if face.2 != *direct {
                        return None; // the sketch entity number names another curve
                    }
                }
            }
            let bs = borders.get(r).unwrap_or(&no_borders);
            for nb in bs {
                if let Some(other) = amap.get(nb) {
                    if other != face && !touching.contains(&key_pair(face, other)) {
                        return None; // SolidWorks says these faces meet; these SolidCraft faces don't
                    }
                }
            }
            let sharers: Vec<&FaceRef> = amap.iter().filter(|(r2, val)| *r2 != r && r2.side && r2.fid == r.fid && *val == face).map(|(r2, _)| r2).collect();
            let cap = split_n.get(&(face.1, face.2.clone())).copied().unwrap_or(1);
            if sharers.len() >= cap && !sharers.iter().all(|x| bs.contains(*x)) {
                return None; // other entities have that curve already
            }
            let mut m = Amap::new();
            m.insert(*r, face.clone());
            return Some(m);
        }
        if face.0 != "end" {
            return None;
        }
        let other = amap.get(&FaceRef { side: false, fid: r.fid, v: 1u32.wrapping_sub(r.v) });
        if other.is_some_and(|o| o.2 == face.2) {
            return None; // start and end are two faces
        }
        let mut m = Amap::new();
        m.insert(*r, face.clone());
        Some(m)
    };
    let kinds_fit = |r: &FaceRef, face: &ScFace| -> bool {
        let Some(&d) = design_id.get(&r.fid) else { return false };
        if face.1 != d {
            return false;
        }
        if !r.side {
            return face.0 == "end";
        }
        face.0 == if blends.contains_key(&d) { "blend" } else { "side" }
    };
    // each SolidWorks edge's possible SolidCraft edges, by kind and feature alone
    let pool: Vec<Vec<&ScEdge>> = sw_edges
        .iter()
        // (an edge SolidWorks gives as one face twice, a cylinder's rim: any edge of that face)
        .map(|(a, b)| {
            sc_edges
                .iter()
                .filter(|e| {
                    (kinds_fit(a, &e.0 .0) && kinds_fit(b, &e.0 .1))
                        || (kinds_fit(a, &e.0 .1) && kinds_fit(b, &e.0 .0))
                        || (a == b && (kinds_fit(a, &e.0 .0) || kinds_fit(a, &e.0 .1)))
                })
                .collect()
        })
        .collect();

    struct Ctx<'a> {
        solutions: Vec<(Vec<(Value, String)>, Amap)>,
        work: usize,
        sw_edges: &'a [Edge],
    }
    type Opt = ((Value, String), Amap);
    let matches = |ctx: &mut Ctx, i: usize, amap: &Amap, used: &BTreeSet<String>| -> Vec<Opt> {
        let (a, b) = ctx.sw_edges[i];
        let mut out: Vec<Opt> = Vec::new();
        for (fc, mid, name) in &pool[i] {
            ctx.work += 1;
            for (f1, f2) in [(&fc.0, &fc.1), (&fc.1, &fc.0)] {
                let Some(b1) = fits(&a, f1, amap) else { continue };
                let b2 = if a == b {
                    // SolidWorks gives one face for it (a cylinder's rim between its end and its
                    // side): an edge of that face, the other face left open
                    Default::default()
                } else {
                    let mut m2 = amap.clone();
                    m2.extend(b1.iter().map(|(k, v)| (*k, v.clone())));
                    let Some(b2) = fits(&b, f2, &m2) else { continue };
                    b2
                };
                if used.contains(name) {
                    // an edge already taken: only by an entity sharing its curve with a neighbour
                    let shared = [(&a, f1), (&b, f2)].iter().any(|(r, fb)| r.side && amap.iter().any(|(r2, v)| r2 != *r && v == *fb));
                    if !shared {
                        continue;
                    }
                }
                let mut binds = b1.clone();
                binds.extend(b2);
                out.push(((mid.clone(), name.clone()), binds));
            }
        }
        // faces no other entity has first: sharing a split curve is the exception
        let vals: Vec<&ScFace> = amap.values().collect();
        out.sort_by_key(|o| o.1.values().filter(|fc| vals.contains(fc)).count());
        out
    };
    fn walk(
        ctx: &mut Ctx, left: Vec<usize>, amap: Amap, used: BTreeSet<String>, picked: HashMap<usize, (Value, String)>,
        matches: &dyn Fn(&mut Ctx, usize, &Amap, &BTreeSet<String>) -> Vec<Opt>,
    ) {
        if ctx.solutions.len() >= MAX_SOLUTIONS || ctx.work > BUDGET {
            return;
        }
        if left.is_empty() {
            let n = ctx.sw_edges.len();
            ctx.solutions.push(((0..n).map(|i| picked[&i].clone()).collect(), amap));
            return;
        }
        let mut best: Option<(usize, Vec<Opt>)> = None;
        for &i in &left {
            let opts = matches(ctx, i, &amap, &used);
            if opts.is_empty() {
                return; // this branch can't name that edge
            }
            if best.as_ref().is_none_or(|b| opts.len() < b.1.len()) {
                best = Some((i, opts));
            }
        }
        let (i, opts) = best.unwrap();
        let rest: Vec<usize> = left.iter().copied().filter(|j| *j != i).collect();
        for (e, binds) in opts {
            let mut m = amap.clone();
            m.extend(binds);
            let mut u = used.clone();
            u.insert(e.1.clone());
            let mut p = picked.clone();
            p.insert(i, e);
            walk(ctx, rest.clone(), m, u, p, matches);
        }
    }
    let mut ctx = Ctx { solutions: Vec::new(), work: 0, sw_edges };
    // restarts: each way of placing the most constrained edge is searched on its own budget
    let every: Vec<usize> = (0..sw_edges.len()).collect();
    let empty = [Amap::new()];
    let starts: &[Amap] = match known {
        Some(k) if !k.is_empty() => k,
        _ => &empty,
    };
    for k in starts {
        let firsts: Vec<(usize, Vec<Opt>)> = every.iter().map(|&i| (i, matches(&mut ctx, i, k, &BTreeSet::new()))).collect();
        if firsts.iter().any(|(_, o)| o.is_empty()) {
            continue;
        }
        let (i0, opts) = firsts.into_iter().min_by_key(|x| x.1.len()).unwrap();
        for (e, binds) in opts {
            ctx.work = 0;
            let mut m = k.clone();
            m.extend(binds);
            let mut used = BTreeSet::new();
            used.insert(e.1.clone());
            let mut p = HashMap::new();
            p.insert(i0, e);
            walk(&mut ctx, every.iter().copied().filter(|j| *j != i0).collect(), m, used, p, &matches);
            if ctx.solutions.len() >= MAX_SOLUTIONS {
                break;
            }
        }
    }
    // the same edges reached by different assignments are one answer, keeping the assignments
    let mut groups: Vec<(BTreeSet<String>, Solution)> = Vec::new();
    for (s, amap) in ctx.solutions {
        let key: BTreeSet<String> = s.iter().map(|x| x.1.clone()).collect();
        let g = match groups.iter().position(|g| g.0 == key) {
            Some(i) => i,
            None => {
                groups.push((key, (s, vec![])));
                groups.len() - 1
            }
        };
        if !groups[g].1 .1.contains(&amap) {
            groups[g].1 .1.push(amap);
        }
    }
    groups.into_iter().map(|g| g.1).collect()
}

/// The edge sets the fillet could round in the design `prefix` (everything before it), each with
/// the assignments that reach it. Smooth edges (an arc running on from a line) are left out.
pub fn candidates(prefix: &Value, fillet: &Feature, feats: &[Feature], ev: &mut dyn Evaluator, known: Option<&[Amap]>) -> Vec<Solution> {
    candidates_full(prefix, fillet, feats, ev, known).0
}

/// The same and the host's edge records, for the chamfer fills (see the Python `chamfer_fills`).
pub fn candidates_full(prefix: &Value, fillet: &Feature, feats: &[Feature], ev: &mut dyn Evaluator, known: Option<&[Amap]>) -> (Vec<Solution>, Vec<Value>) {
    let Some((every, raw, full)) = body_edges_full(prefix, ev) else { return (vec![], vec![]) };
    if every.is_empty() {
        return (vec![], full);
    }
    let smooth = smooth_pairs(prefix);
    let sc: Vec<ScEdge> = every
        .iter()
        .filter(|e| {
            let (a, b) = &e.0;
            !(a.0 == "side" && b.0 == "side" && smooth.contains(&(a.1, key2(&a.2, &b.2))))
        })
        .cloned()
        .collect();
    let feats_json = prefix["features"].as_array().cloned().unwrap_or_default();
    let by_name: HashMap<&str, &Value> = feats_json.iter().map(|f| (f["name"].as_str().unwrap_or(""), f)).collect();
    let design_id: HashMap<u32, i64> = feats.iter().filter_map(|f| by_name.get(f.name.as_str()).map(|g| (f.fid, g["id"].as_i64().unwrap_or(0)))).collect();
    let sketches: HashMap<i64, &Value> = feats_json.iter().filter(|f| f["type"] == "sketch").map(|f| (f["id"].as_i64().unwrap_or(0), f)).collect();
    let mut curves: HashMap<i64, Vec<String>> = HashMap::new();
    for f in &feats_json {
        if let Some(sk) = f.get("sketch").and_then(Value::as_i64).and_then(|i| sketches.get(&i)) {
            let ids: Vec<String> = sk["sketch"]["curves"].as_array().map_or(vec![], |cs| {
                cs.iter().filter(|c| !c.get("construction").and_then(Value::as_bool).unwrap_or(false)).map(|c| c["id"].as_str().unwrap_or("").to_string()).collect()
            });
            curves.insert(f["id"].as_i64().unwrap_or(0), ids);
        }
    }
    let blends: HashMap<i64, Vec<String>> = feats_json
        .iter()
        .filter(|f| f["type"] == "fillet")
        .map(|f| (f["id"].as_i64().unwrap_or(0), f["edge_names"].as_array().map_or(vec![], |a| a.iter().map(|x| x.as_str().unwrap_or("").to_string()).collect())))
        .collect();
    // side faces whose maker's record gives the sketch curve directly (see the Python): bind them
    // so the search does not have to guess between look-alike profile curves
    let mut fixed: Amap = HashMap::new();
    for f in feats {
        if f.side_curves.is_empty() {
            continue;
        }
        let Some(&d) = design_id.get(&f.fid) else { continue };
        for (a, b) in &fillet.edges {
            for r in [a, b] {
                if r.side {
                    if let Some(curve) = f.side_curves.get(&r.v) {
                        fixed.insert(*r, ("side", d, curve.clone()));
                    }
                }
            }
        }
    }
    let decoded: Vec<Amap> = if fixed.is_empty() {
        Vec::new()
    } else {
        let mut base: Vec<Amap> = known.map(|k| k.to_vec()).unwrap_or_else(|| vec![Amap::new()]);
        for k in base.iter_mut() {
            for (a, b) in &fixed {
                k.insert(*a, b.clone());
            }
        }
        base
    };
    let known_in: Option<&[Amap]> = if decoded.is_empty() { known } else { Some(&decoded) };
    let sketch_by_name: HashMap<&str, &crate::features::Sketch> =
        feats.iter().filter_map(|f| f.sketch.as_ref().map(|s| (f.name.as_str(), s))).collect();
    let mut local_ids: HashMap<i64, HashMap<u32, String>> = HashMap::new();
    for f in feats {
        let Some(prof) = &f.profile else { continue };
        let Some(&d) = design_id.get(&f.fid) else { continue };
        let Some(sk) = sketch_by_name.get(prof.as_str()) else { continue };
        let mut inv: HashMap<u32, String> = HashMap::new();
        for (cid, local) in &sk.local_of {
            if *local != 0 {
                inv.entry(*local).or_insert_with(|| cid.clone());
            }
        }
        if !inv.is_empty() {
            local_ids.insert(d, inv);
        }
    }
    let mut out = solve(&fillet.edges, &sc, &design_id, &curves, known_in, &blends, &fillet.edge_ends, &every, &local_ids);
    let mid_of = |m: &Value| -> [f64; 3] { [0, 1, 2].map(|k| m.get(k).and_then(Value::as_f64).unwrap_or(f64::NAN)) };
    let off_axis = |m: [f64; 3], p: [f64; 3], d: [f64; 3]| -> f64 {
        let w = [m[0] - p[0], m[1] - p[1], m[2] - p[2]];
        let t = w[0] * d[0] + w[1] * d[1] + w[2] * d[2];
        (w[0] * w[0] + w[1] * w[1] + w[2] * w[2] - t * t).max(0.0).sqrt()
    };
    let names = |v: &[(Value, String)]| -> Vec<String> {
        let mut n: Vec<String> = v.iter().map(|x| x.1.clone()).collect();
        n.sort();
        n
    };
    // the edges its own faces in the part's solid round: the nearest edge to each axis, tried first
    if !fillet.round_axes.is_empty() {
        let mut got: Vec<(Value, String)> = Vec::new();
        for (p, d, r) in &fillet.round_axes {
            // (a seam, one face meeting itself, is no edge to round)
            let mut near: Vec<(f64, &Value, &String)> =
                raw.iter().filter(|e| split(&e.1).len() == 2).map(|e| (off_axis(mid_of(&e.0), *p, *d), &e.0, &e.1)).collect();
            // (ties, a hole's two rims both a radius off: the one nearer the face's point along the axis)
            let along = |m: [f64; 3]| ((m[0] - p[0]) * d[0] + (m[1] - p[1]) * d[1] + (m[2] - p[2]) * d[2]).abs();
            let r6 = |x: f64| (x * 1e3).round() / 1e3;
            // a chamfer's cone: the edge it bevels lies at the cone's own radius (see the Python)
            let cham = fillet.kind == "chamfer";
            let score = |o: f64| if cham { (o - r).abs() } else { o };
            near.sort_by(|a, b| {
                (r6(score(a.0)), along(mid_of(a.1))).partial_cmp(&(r6(score(b.0)), along(mid_of(b.1)))).unwrap_or(std::cmp::Ordering::Equal)
            });
            near.retain(|x| if cham { (x.0 - r).abs() <= 0.01 } else { r * 0.999 <= x.0 && x.0 <= 3.0 * r });
            let Some(first) = near.first() else {
                got.clear();
                break;
            };
            let item = (first.1.clone(), first.2.clone());
            if !got.contains(&item) {
                got.push(item);
            }
        }
        if !got.is_empty() {
            let key = names(&got);
            out.retain(|o| names(&o.0) != key);
            out.insert(0, (got, vec![]));
            return (out, full);
        }
    }
    // the edges on the lines the face tags give (the sharp edges it rounds), tried first
    if !fillet.edge_lines.is_empty() && fillet.edge_lines.iter().all(Option::is_some) {
        let lines: Vec<[[f64; 3]; 2]> = fillet.edge_lines.iter().flatten().copied().collect();
        let mut got: Vec<(Value, String)> = Vec::new();
        for [p, d] in &lines {
            for e in &every {
                if off_axis(mid_of(&e.1), *p, *d) <= 1e-3 {
                    let item = (e.1.clone(), e.2.clone());
                    if !got.contains(&item) {
                        got.push(item);
                    }
                }
            }
        }
        if !got.is_empty() && lines.iter().all(|[p, d]| got.iter().any(|(m, _)| off_axis(mid_of(m), *p, *d) <= 1e-3)) {
            let key = names(&got);
            out.retain(|o| names(&o.0) != key);
            out.insert(0, (got, vec![]));
        }
    }
    if out.is_empty() && !fillet.edges.is_empty() {
        // A referenced side face can be merged into an earlier feature's face in the rebuild
        // (SolidWorks keeps them apart, SolidCraft unites coplanar ones), so its name is gone.
        // Find the edge geometrically: the face that is present (usually the feature's end face)
        // with any side face, then try the combinations (see the Python).
        let mut have: HashSet<(&'static str, i64)> = HashSet::new();
        for (fc, _, _) in &sc {
            have.insert((fc.0 .0, fc.0 .1));
            have.insert((fc.1 .0, fc.1 .1));
        }
        // an edge whose referenced feature has no face in the body built so far (a feature
        // that cuts nothing, a no-op boss extrude) cannot be picked: leave it out and solve the rest
        let edges_use: Vec<Edge> = fillet
            .edges
            .iter()
            .filter(|(a, b)| {
                [a, b].iter().all(|r| design_id.get(&r.fid).is_none_or(|d| have.contains(&(r.kind(), *d))))
            })
            .cloned()
            .collect();
        if edges_use.len() < fillet.edges.len() && !edges_use.is_empty() {
            let ends_use: Vec<Edge> = if fillet.edge_ends.len() == fillet.edges.len() {
                fillet.edge_ends.iter().zip(&fillet.edges).filter(|(_e, pair)| edges_use.contains(pair)).map(|(e, _)| *e).collect()
            } else {
                vec![]
            };
            out = solve(&edges_use, &sc, &design_id, &curves, known, &blends, &ends_use, &every, &local_ids);
        }
        let pool_edges: Vec<Edge> = if out.is_empty() { edges_use.clone() } else { Vec::new() };
        let design_id2 = &design_id;
        let known = |r: &FaceRef| -> Option<i64> {
            design_id2.get(&r.fid).copied().filter(|d| have.contains(&(r.kind(), *d)))
        };
        let mut pools: Vec<Vec<(Value, String)>> = Vec::new();
        let mut possible = true;
        for (a, b) in &pool_edges {
            let (ka, kb) = (known(a), known(b));
            let mut got: Vec<(Value, String)> = Vec::new();
            for (fc, mid, name) in &sc {
                for (f1, f2) in [(&fc.0, &fc.1), (&fc.1, &fc.0)] {
                    let ok1 = match ka {
                        Some(d) => f1.1 == d && f1.0 == a.kind(),
                        None => a.side && f1.0 == "side",
                    };
                    let ok2 = match kb {
                        Some(d) => f2.1 == d && f2.0 == b.kind(),
                        None => b.side && f2.0 == "side",
                    };
                    if ok1 && ok2 {
                        got.push((mid.clone(), name.clone()));
                    }
                }
            }
            if got.is_empty() {
                possible = false;
                break;
            }
            pools.push(got);
        }
        if possible && !pools.is_empty() {
            fn combine(
                i: usize, pools: &[Vec<(Value, String)>], chosen: &mut Vec<(Value, String)>,
                seen: &mut HashSet<String>, out: &mut Vec<Solution>,
            ) {
                if i == pools.len() {
                    out.push((chosen.clone(), vec![]));
                    return;
                }
                for (mid, name) in &pools[i] {
                    if seen.contains(name) {
                        continue;
                    }
                    chosen.push((mid.clone(), name.clone()));
                    seen.insert(name.clone());
                    combine(i + 1, pools, chosen, seen, out);
                    seen.remove(name);
                    chosen.pop();
                    if out.len() >= MAX_SOLUTIONS {
                        return;
                    }
                }
            }
            combine(0, &pools, &mut Vec::new(), &mut HashSet::new(), &mut out);
        }
        if out.is_empty() {
            // a side face can be merged into an earlier feature's coplanar face (a later boss's
            // wall merges into an earlier boss's): match that reference to any side face and
            // let the other references' exact curves pick the edge (see the Python)
            let face_has: HashSet<(&'static str, i64, String)> = sc.iter()
                .flat_map(|(fc, _, _)| [fc.0.clone(), fc.1.clone()])
                .map(|f| (f.0, f.1, f.2.split("#[").next().unwrap_or("").to_string()))
                .collect();
            let ref_face = |r: &FaceRef| -> Option<ScFace> {
                if !r.side {
                    return None;
                }
                let d = *design_id.get(&r.fid)?;
                let curve = local_ids.get(&d)?.get(&r.v)?.clone();
                Some(("side", d, curve))
            };
            let mut present: HashMap<FaceRef, bool> = HashMap::new();
            for (a, b) in &fillet.edges {
                for r in [a, b] {
                    present.entry(*r).or_insert_with(|| match ref_face(r) {
                        None => true,
                        Some(rf) => face_has.contains(&(rf.0, rf.1, rf.2)),
                    });
                }
            }
            if present.values().any(|v| !*v) {
                let match2 = |r: &FaceRef, face: &ScFace, wild: bool| -> bool {
                    if wild {
                        return r.side && face.0 == "side";
                    }
                    let Some(&d) = design_id.get(&r.fid) else { return false };
                    if face.1 != d || face.0 != r.kind() {
                        return false;
                    }
                    match ref_face(r) {
                        Some(rf) => face.2.split("#[").next().unwrap_or("") == rf.2,
                        None => true,
                    }
                };
                let mut pools2: Vec<Vec<(Value, String)>> = Vec::new();
                let mut possible2 = true;
                for (a, b) in &fillet.edges {
                    let (wa, wb) = (!present[a], !present[b]);
                    let mut got: Vec<(Value, String)> = Vec::new();
                    for (fc, mid, name) in &sc {
                        for (f1, f2) in [(&fc.0, &fc.1), (&fc.1, &fc.0)] {
                            if match2(a, f1, wa) && match2(b, f2, wb) {
                                got.push((mid.clone(), name.clone()));
                            }
                        }
                    }
                    if got.is_empty() {
                        possible2 = false;
                        break;
                    }
                    pools2.push(got);
                }
                if possible2 && !pools2.is_empty() {
                    fn combine2(
                        i: usize, pools: &[Vec<(Value, String)>], chosen: &mut Vec<(Value, String)>,
                        seen: &mut HashSet<String>, out: &mut Vec<Solution>,
                    ) {
                        if i == pools.len() {
                            out.push((chosen.clone(), vec![]));
                            return;
                        }
                        for (mid, name) in &pools[i] {
                            if seen.contains(name) {
                                continue;
                            }
                            chosen.push((mid.clone(), name.clone()));
                            seen.insert(name.clone());
                            combine2(i + 1, pools, chosen, seen, out);
                            seen.remove(name);
                            chosen.pop();
                            if out.len() >= MAX_SOLUTIONS {
                                return;
                            }
                        }
                    }
                    combine2(0, &pools2, &mut Vec::new(), &mut HashSet::new(), &mut out);
                }
            }
        }
    }
    (out, full)
}

/// The edge groups a one-sided chamfer can be cut in (port of the Python `chamfer_variants`):
/// SolidCraft picks the reference face per edge from the face normal, so edges whose side faces
/// point different ways need their own flip. Group by the sign of the side face's model Z normal
/// and return every flip assignment, preferred ones first; each variant is a JSON array of
/// {"edges": [[mid, name], ...], "flip": bool}.
pub fn chamfer_variants(edges: &[(Value, String)], face_list: &[Value]) -> Option<Vec<Value>> {
    let mut by_name: HashMap<&str, &Value> = HashMap::new();
    for face in face_list {
        if let Some(n) = face.get("name").and_then(Value::as_str) {
            by_name.entry(n).or_insert(face);
        }
    }
    let mut groups: [Vec<(Value, String)>; 3] = [Vec::new(), Vec::new(), Vec::new()];
    for (mid, name) in edges {
        let parts = split(name);
        let pair = faces(name)?;
        if parts.len() != 2 {
            return None;
        }
        let side_part = if pair.0 .0 == "side" {
            &parts[0]
        } else if pair.1 .0 == "side" {
            &parts[1]
        } else {
            return None;
        };
        let face = by_name.get(side_part.as_str())?;
        let normal = face.get("plane_normal").filter(|v| !v.is_null())?;
        let nz = normal.get(2).and_then(Value::as_f64)?;
        let idx = if nz > 1e-6 { 0 } else if nz < -1e-6 { 1 } else { 2 };
        groups[idx].push((mid.clone(), name.clone()));
    }
    let present: Vec<usize> = (0..3).filter(|&i| !groups[i].is_empty()).collect();
    if present.is_empty() {
        return None;
    }
    let pref: [[bool; 2]; 3] = [[false, true], [true, false], [true, false]];
    let n = present.len();
    let mut out = Vec::new();
    for mask in 0..(1usize << n) {
        let mut variant = Vec::new();
        for (j, &gi) in present.iter().enumerate() {
            let bit = (mask >> (n - 1 - j)) & 1;
            let edges_json: Vec<Value> = groups[gi].iter().map(|(m, nm)| json!([m, nm])).collect();
            variant.push(json!({"edges": edges_json, "flip": pref[gi][bit]}));
        }
        out.push(Value::Array(variant));
    }
    Some(out)
}

/// The extruded fills an added-material (concave-edge) chamfer makes, for one candidate edge
/// set (port of the Python `chamfer_fills`). SolidCraft's chamfer only cuts; the wedge SolidWorks
/// adds on a concave edge is written as a boss triangle extruded along the edge.
pub fn chamfer_fills(
    _prefix: &Value, fillet: &Feature, edges: &[(Value, String)], flip: bool, faces: &[Value], full: &[Value],
) -> Option<Value> {
    if fillet.kind != "chamfer" {
        return None;
    }
    let d1 = fillet.radius_mm?;
    let d2 = match (fillet.chamfer_mm2, fillet.chamfer_deg) {
        (Some(x), _) => x,
        (None, Some(a)) => d1 * a.to_radians().tan(),
        _ => d1,
    };
    if !(d1 > 0.0) || !(d2 > 0.0) {
        return None;
    }
    let v3 = |v: &Value| -> [f64; 3] { [0, 1, 2].map(|k| v.get(k).and_then(Value::as_f64).unwrap_or(0.0)) };
    let sub = |a: [f64; 3], b: [f64; 3]| -> [f64; 3] { [a[0] - b[0], a[1] - b[1], a[2] - b[2]] };
    let dot = |a: [f64; 3], b: [f64; 3]| -> f64 { a[0] * b[0] + a[1] * b[1] + a[2] * b[2] };
    let cross = |a: [f64; 3], b: [f64; 3]| -> [f64; 3] {
        [a[1] * b[2] - a[2] * b[1], a[2] * b[0] - a[0] * b[2], a[0] * b[1] - a[1] * b[0]]
    };
    let unit = |a: [f64; 3]| -> Option<[f64; 3]> {
        let n = dot(a, a).sqrt();
        if n > 1e-12 { Some(a.map(|x| x / n)) } else { None }
    };
    let mut by_name: HashMap<&str, Vec<&Value>> = HashMap::new();
    for face in faces {
        if let Some(n) = face.get("name").and_then(Value::as_str) {
            by_name.entry(n).or_default().push(face);
        }
    }
    let mut groups: Vec<(String, Value)> = Vec::new();
    let mut seen: HashSet<(String, String)> = HashSet::new();
    for (mid_v, name) in edges {
        let parts = split(name);
        if parts.len() != 2 {
            continue;
        }
        let mid = v3(mid_v);
        let mk = (name.clone(), format!("{:.6},{:.6},{:.6}", mid[0], mid[1], mid[2]));
        if !seen.insert(mk) {
            continue;
        }
        let fa = by_name
            .get(parts[0].as_str())
            .and_then(|v| v.iter().find(|f| f.get("plane_normal").is_some_and(|n| !n.is_null())))
            .copied()?;
        let fb = by_name
            .get(parts[1].as_str())
            .and_then(|v| v.iter().find(|f| f.get("plane_normal").is_some_and(|n| !n.is_null())))
            .copied()?;
        let mut rec: Option<&Value> = None;
        let mut best = f64::INFINITY;
        for r in full {
            if r.get("name").and_then(Value::as_str) != Some(name.as_str()) {
                continue;
            }
            if r["start"].is_null() || r["end"].is_null() {
                continue;
            }
            let m = v3(&r["mid"]);
            let d = (0..3).map(|k| (m[k] - mid[k]).powi(2)).sum::<f64>();
            if d < best {
                best = d;
                rec = Some(r);
            }
        }
        let rec = rec?;
        let mut e = unit(sub(v3(&rec["end"]), v3(&rec["start"])))?;
        let big = (0..3).max_by(|&a, &b| e[a].abs().partial_cmp(&e[b].abs()).unwrap_or(std::cmp::Ordering::Equal)).unwrap_or(0);
        if e[big] < 0.0 {
            e = e.map(|x| -x);
        }
        let n_a = unit(v3(&fa["plane_normal"]))?;
        let n_b = unit(v3(&fb["plane_normal"]))?;
        let mut v_a = unit(cross(n_a, e))?;
        let mut v_b = unit(cross(n_b, e))?;
        if dot(v_a, sub(v3(&fa["centroid"]), mid)) < 0.0 {
            v_a = v_a.map(|x| -x);
        }
        if dot(v_b, sub(v3(&fb["centroid"]), mid)) < 0.0 {
            v_b = v_b.map(|x| -x);
        }
        if dot(v_a, n_b) <= 1e-6 || dot(v_b, n_a) <= 1e-6 {
            return None;
        }
        let (da, db) = if flip { (d2, d1) } else { (d1, d2) };
        let pa = [mid[0] + da * v_a[0], mid[1] + da * v_a[1], mid[2] + da * v_a[2]];
        let pb = [mid[0] + db * v_b[0], mid[1] + db * v_b[1], mid[2] + db * v_b[2]];
        let mut ts: Vec<f64> = Vec::new();
        for r in full {
            if r["start"].is_null() || r["end"].is_null() {
                continue;
            }
            let rp = split(r.get("name").and_then(Value::as_str).unwrap_or(""));
            if rp.contains(&parts[0]) || rp.contains(&parts[1]) {
                ts.push(dot(v3(&r["start"]), e));
                ts.push(dot(v3(&r["end"]), e));
            }
        }
        if ts.is_empty() {
            return None;
        }
        let tmin = ts.iter().copied().fold(f64::INFINITY, f64::min);
        let tmax = ts.iter().copied().fold(f64::NEG_INFINITY, f64::max);
        if tmax - tmin <= 1e-9 {
            return None;
        }
        let axis = if e[0].abs() < 0.9 { [1.0, 0.0, 0.0] } else { [0.0, 1.0, 0.0] };
        let x = unit(sub(axis, e.map(|x| x * dot(axis, e))))?;
        let y = cross(e, x);
        let origin = e.map(|x| x * tmin);
        let mut tri = [mid, pa, pb].map(|p| {
            let w = sub(p, origin);
            [dot(w, x), dot(w, y)]
        });
        let area2 = (tri[1][0] - tri[0][0]) * (tri[2][1] - tri[0][1])
            - (tri[2][0] - tri[0][0]) * (tri[1][1] - tri[0][1]);
        if area2.abs() <= 1e-9 {
            return None;
        }
        if area2 < 0.0 {
            tri.swap(1, 2);
        }
        let key = format!("{:.9?}|{:.9}|{:.9}", e, tmin, tmax);
        if let Some((_, g)) = groups.iter_mut().find(|(k, _)| *k == key) {
            if let Some(a) = g["triangles"].as_array_mut() {
                a.push(json!(tri));
            }
        } else {
            groups.push((key, json!({"triangles": [tri], "origin": origin, "x_dir": x, "y_dir": y,
                                         "distance": tmax - tmin})));
        }
    }
    if groups.is_empty() {
        return None;
    }
    Some(json!({"groups": groups.into_iter().map(|(_, g)| g).collect::<Vec<_>>()}))
}

/// One `fillchamfer` from per-group fills: triangles on the same axis line are combined (port of
/// the Python `merge_fills`).
pub fn merge_fills(parts: &[Value]) -> Option<Value> {
    let r9 = |v: &Value| -> String {
        v.as_array().map_or(String::new(), |a| a.iter().map(|x| format!("{:.9}", x.as_f64().unwrap_or(0.0))).collect::<Vec<_>>().join(","))
    };
    let mut groups: Vec<(String, Value)> = Vec::new();
    for part in parts {
        for g in part.get("groups").and_then(Value::as_array).into_iter().flatten() {
            let dist = g.get("distance").and_then(Value::as_f64).unwrap_or(0.0);
            let key = format!("{}|{}|{}|{:.9}", r9(&g["origin"]), r9(&g["x_dir"]), r9(&g["y_dir"]), dist);
            let tris = g.get("triangles").and_then(Value::as_array).cloned().unwrap_or_default();
            if let Some((_, host)) = groups.iter_mut().find(|(k, _)| *k == key) {
                if let Some(a) = host["triangles"].as_array_mut() {
                    a.extend(tris);
                }
            } else {
                groups.push((key, json!({"triangles": tris, "origin": g["origin"], "x_dir": g["x_dir"],
                                         "y_dir": g["y_dir"], "distance": g["distance"]})));
            }
        }
    }
    (!groups.is_empty()).then(|| json!({"groups": groups.into_iter().map(|(_, g)| g).collect::<Vec<_>>()}))
}

fn key2(a: &str, b: &str) -> (String, String) {
    if a <= b { (a.into(), b.into()) } else { (b.into(), a.into()) }
}

/// (extrude id, {curve, curve}) for curves of its sketch that meet tangentially.
fn smooth_pairs(design: &Value) -> HashSet<(i64, (String, String))> {
    let mut out = HashSet::new();
    let feats = design["features"].as_array().cloned().unwrap_or_default();
    let sketches: HashMap<i64, &Value> = feats.iter().filter(|f| f["type"] == "sketch").map(|f| (f["id"].as_i64().unwrap_or(0), &f["sketch"])).collect();
    for f in &feats {
        let Some(sk) = f.get("sketch").and_then(Value::as_i64).and_then(|i| sketches.get(&i)) else { continue };
        let pts: Vec<(f64, f64)> = sk["points"].as_array().map_or(vec![], |ps| ps.iter().map(|p| (p["pos"][0].as_f64().unwrap_or(0.0), p["pos"][1].as_f64().unwrap_or(0.0))).collect());
        let mut ends: Vec<((i64, i64), Vec<(String, (f64, f64))>)> = Vec::new();
        for c in sk["curves"].as_array().cloned().unwrap_or_default() {
            let ty = c["type"].as_str().unwrap_or("");
            if c.get("construction").and_then(Value::as_bool).unwrap_or(false) || !(ty == "line" || ty == "arc") {
                continue;
            }
            for k in ["a", "b"] {
                let p = pts[c[k].as_u64().unwrap_or(0) as usize];
                let t = if ty == "line" {
                    let q = pts[c[if k == "a" { "b" } else { "a" }].as_u64().unwrap_or(0) as usize];
                    (q.0 - p.0, q.1 - p.1)
                } else {
                    let o = pts[c["c"].as_u64().unwrap_or(0) as usize];
                    (-(p.1 - o.1), p.0 - o.0)
                };
                let key = ((crate::pyfmt::round(p.0, 6) * 1e6).round() as i64, (crate::pyfmt::round(p.1, 6) * 1e6).round() as i64);
                let id = c["id"].as_str().unwrap_or("").to_string();
                match ends.iter_mut().find(|e| e.0 == key) {
                    Some(e) => e.1.push((id, t)),
                    None => ends.push((key, vec![(id, t)])),
                }
            }
        }
        for (_, here) in &ends {
            for i in 0..here.len() {
                for (c2, t2) in &here[i + 1..] {
                    let (c1, t1) = &here[i];
                    let n = t1.0.hypot(t1.1) * t2.0.hypot(t2.1);
                    if n != 0.0 && (t1.0 * t2.1 - t1.1 * t2.0).abs() <= 1e-6 * n {
                        out.insert((f["id"].as_i64().unwrap_or(0), key2(c1, c2)));
                    }
                }
            }
        }
    }
    out
}
