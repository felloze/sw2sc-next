//! Patterns whose seed includes a chamfer or a fillet (port of
//! `sw2sc.verify.expand_pattern_blends`).
//!
//! SolidCraft's pattern marks the blend faces it creates as `exact: false` (its `model.faces`
//! gives no exact analytic surface for them), and the host's face check rejects a face that is
//! not exact even when its surface, area and centre match. The surrounding seed features still
//! pattern normally, so leave the blends out of every pattern and apply the same blend to the
//! copies of its edges at each pattern position.

use std::collections::{HashMap, HashSet};

use serde_json::{json, Value};

use crate::fillets;
use crate::verify::Evaluator;

fn num(value: Option<&Value>, default: f64) -> f64 {
    match value {
        Some(Value::Number(n)) => n.as_f64().unwrap_or(default),
        Some(Value::String(s)) => s.trim().parse().unwrap_or(default),
        _ => default,
    }
}

fn vec3(value: &Value) -> Option<[f64; 3]> {
    let a = value.as_array()?;
    if a.len() != 3 {
        return None;
    }
    Some([a[0].as_f64()?, a[1].as_f64()?, a[2].as_f64()?])
}

/// The translations a rectangular pattern puts its seed features at (the base position included);
/// None for a pattern this expansion does not handle.
pub fn pattern_placements(pat: &Value) -> Option<Vec<[f64; 3]>> {
    if pat.get("type").and_then(Value::as_str) != Some("rectangular") {
        return None;
    }
    let dir1 = vec3(pat.get("dir1")?)?;
    let n1 = num(pat.get("count1"), 1.0).round() as i64;
    let n2 = num(pat.get("count2"), 1.0).round() as i64;
    let s1 = num(pat.get("spacing1"), 0.0);
    let s2 = num(pat.get("spacing2"), 0.0);
    let dir2 = pat.get("dir2").and_then(vec3);
    if n1 < 1 || n2 < 1 || (n2 > 1 && dir2.is_none()) {
        return None;
    }
    let dir2 = dir2.unwrap_or([0.0; 3]);
    let mut out = Vec::new();
    for i in 0..n1 {
        for j in 0..n2 {
            out.push((0..3).map(|k| i as f64 * s1 * dir1[k] + j as f64 * s2 * dir2[k]).collect::<Vec<_>>().try_into().ok()?);
        }
    }
    Some(out)
}

fn add_offset(offsets: &mut Vec<[f64; 3]>, offset: [f64; 3]) {
    if !offsets.iter().any(|o| (0..3).all(|k| (o[k] - offset[k]).abs() <= 1e-9)) {
        offsets.push(offset);
    }
}

fn is_blend(f: &Value) -> bool {
    matches!(f.get("type").and_then(Value::as_str), Some("fillet" | "chamfer"))
}

/// The expansion of a design and the template that turns any design with the same patterns and
/// patterned blends into its expansion (port of the Python `_expand_template`).
pub fn expand_template(design: &Value, ev: &mut dyn Evaluator) -> Option<(Value, Value)> {
    let feats = design.get("features")?.as_array()?;
    let by_id: HashMap<i64, &Value> = feats.iter().filter_map(|f| Some((f.get("id")?.as_i64()?, f))).collect();

    // For each pattern, the feature ids it repeats and the translated positions of each: a pattern
    // of an earlier pattern shifts every copy that earlier pattern made.
    let mut effects: HashMap<i64, Option<HashMap<i64, Vec<[f64; 3]>>>> = HashMap::new();
    for f in feats {
        if f.get("type").and_then(Value::as_str) != Some("pattern") {
            continue;
        }
        let pid = f.get("id").and_then(Value::as_i64).unwrap_or(0);
        let placements = pattern_placements(&f["pattern"]);
        let mut eff: HashMap<i64, Vec<[f64; 3]>> = HashMap::new();
        let mut ok = placements.is_some();
        if let Some(placements) = placements {
            if let Some(seeds) = f.get("features").and_then(Value::as_array) {
                for seed in seeds {
                    let Some(s) = seed.as_i64() else { continue };
                    let Some(sf) = by_id.get(&s) else { continue };
                    if sf.get("type").and_then(Value::as_str) == Some("pattern") {
                        match effects.get(&s) {
                            Some(Some(src)) => {
                                for (g, src_offsets) in src {
                                    let target = eff.entry(*g).or_default();
                                    for o in src_offsets {
                                        for off in &placements {
                                            add_offset(target, [o[0] + off[0], o[1] + off[1], o[2] + off[2]]);
                                        }
                                    }
                                }
                            }
                            _ => {
                                ok = false;
                                break;
                            }
                        }
                    } else {
                        let target = eff.entry(s).or_default();
                        for off in &placements {
                            add_offset(target, *off);
                        }
                    }
                }
            }
        }
        effects.insert(pid, if ok { Some(eff) } else { None });
    }

    // A pattern this expansion cannot read may copy a blend: leave the whole design alone.
    for f in feats {
        if f.get("type").and_then(Value::as_str) != Some("pattern") {
            continue;
        }
        let pid = f.get("id").and_then(Value::as_i64).unwrap_or(0);
        if !matches!(effects.get(&pid), Some(None)) {
            continue;
        }
        let mut stack: Vec<i64> = f.get("features").and_then(Value::as_array).map(|a| a.iter().filter_map(Value::as_i64).collect()).unwrap_or_else(Vec::new);
        let mut seen: HashSet<i64> = HashSet::new();
        while let Some(s) = stack.pop() {
            if !seen.insert(s) {
                continue;
            }
            let Some(sf) = by_id.get(&s) else { continue };
            if is_blend(sf) {
                return None;
            }
            if sf.get("type").and_then(Value::as_str) == Some("pattern") {
                stack.extend(sf.get("features").and_then(Value::as_array).map(|a| a.iter().filter_map(Value::as_i64).collect::<Vec<_>>()).unwrap_or_default());
            }
        }
    }

    let mut instances: HashMap<i64, Vec<[f64; 3]>> = HashMap::new();
    for eff in effects.values().flatten() {
        for (g, offsets) in eff {
            if !by_id.get(g).is_some_and(|f| is_blend(f)) {
                continue;
            }
            let inst = instances.entry(*g).or_default();
            add_offset(inst, [0.0, 0.0, 0.0]);
            for off in offsets {
                add_offset(inst, *off);
            }
        }
    }
    if !instances.values().any(|offs| offs.iter().any(|o| o.iter().any(|c| c.abs() > 1e-9))) {
        return None;
    }

    let mut new = design.clone();
    {
        let nf = new.get_mut("features")?.as_array_mut()?;
        for f in nf.iter_mut() {
            if f.get("type").and_then(Value::as_str) == Some("pattern") {
                if let Some(list) = f.get_mut("features").and_then(Value::as_array_mut) {
                    list.retain(|id| !id.as_i64().and_then(|i| by_id.get(&i)).is_some_and(|sf| is_blend(sf)));
                }
            }
        }
        let empty: HashSet<i64> = nf.iter()
            .filter(|f| f.get("type").and_then(Value::as_str) == Some("pattern")
                && f.get("features").and_then(Value::as_array).is_none_or(|a| a.is_empty()))
            .filter_map(|f| f.get("id").and_then(Value::as_i64))
            .collect();
        if !empty.is_empty() {
            nf.retain(|f| !f.get("id").and_then(Value::as_i64).is_some_and(|i| empty.contains(&i)));
            for f in nf.iter_mut() {
                if f.get("type").and_then(Value::as_str) == Some("pattern") {
                    if let Some(list) = f.get_mut("features").and_then(Value::as_array_mut) {
                        list.retain(|id| !id.as_i64().is_some_and(|i| empty.contains(&i)));
                    }
                }
            }
        }
    }
    let nby: HashMap<i64, Value> = new["features"].as_array()?.iter().filter_map(|f| Some((f.get("id")?.as_i64()?, f.clone()))).collect();

    // the sharp edges the copies sit on are found on the body without any blend: the base blends
    // stay in the design, but rebuilding them just to read the edges costs seconds on a body
    // with many chamfers
    let mut probe = new.clone();
    if let Some(list) = probe.get_mut("features").and_then(Value::as_array_mut) {
        list.retain(|f| !is_blend(f));
    }
    let (_edges, raw) = fillets::body_edges_raw(&probe, ev)?;
    let points: Vec<([f64; 3], String)> = raw.iter().filter_map(|(mid, name)| {
        let m = vec3(mid)?;
        Some((m, name.clone()))
    }).collect();
    if points.is_empty() {
        return None;
    }
    let nearest = |target: [f64; 3]| -> Option<([f64; 3], String)> {
        let mut best: Option<([f64; 3], String)> = None;
        let mut best2 = f64::INFINITY;
        for (mid, name) in &points {
            let d2 = (0..3).map(|k| (mid[k] - target[k]).powi(2)).sum::<f64>();
            if d2 < best2 {
                best2 = d2;
                best = Some((*mid, name.clone()));
            }
        }
        if best2 <= 1e-8 { best } else { None }
    };

    let max_id = feats.iter().filter_map(|f| f.get("id").and_then(Value::as_i64)).max().unwrap_or(0);
    let mut nid = new.get("next_id").and_then(Value::as_i64).unwrap_or(max_id + 1);
    let mut used_names: HashSet<String> = feats.iter().filter_map(|f| f.get("name").and_then(Value::as_str).map(String::from)).collect();
    let mut order: Vec<(i64, Vec<[f64; 3]>)> = instances.into_iter().collect();
    order.sort_by_key(|(id, _)| *id);
    let nf = new.get_mut("features")?.as_array_mut()?;
    for (fid, mut offsets) in order {
        let Some(blend) = nby.get(&fid).cloned() else { return None };
        let edges = blend.get("edges")?.as_array()?;
        if edges.is_empty() {
            return None;
        }
        offsets.sort_by(|a, b| a.partial_cmp(b).unwrap_or(std::cmp::Ordering::Equal));
        for off in offsets {
            if off.iter().all(|c| c.abs() <= 1e-9) {
                continue;
            }
            let mut new_edges = Vec::new();
            let mut new_names = Vec::new();
            for mid in edges {
                let m = vec3(mid)?;
                let target = [m[0] + off[0], m[1] + off[1], m[2] + off[2]];
                let (got_mid, got_name) = nearest(target)?;
                new_edges.push(json!(got_mid));
                new_names.push(got_name);
            }
            let mut copy = blend.clone();
            copy["id"] = json!(nid);
            let base_name = blend.get("name").and_then(Value::as_str).or_else(|| blend.get("type").and_then(Value::as_str)).unwrap_or("blend");
            let mut k = 1;
            let name = loop {
                let candidate = format!("{base_name} (copy {k})");
                if !used_names.contains(&candidate) {
                    break candidate;
                }
                k += 1;
            };
            used_names.insert(name.clone());
            copy["name"] = json!(name);
            copy["edges"] = json!(new_edges);
            copy["edge_names"] = json!(new_names);
            nf.push(copy);
            nid += 1;
        }
    }
    let existing_next = new.get("next_id").and_then(Value::as_i64).unwrap_or(1);
    new["next_id"] = json!(nid.max(existing_next));

    // Copies of one blend size become one feature, placed where the last of them was (at the end,
    // after the patterns that copied them); a blend with no copies stays where it was.
    let key_of = |f: &Value| -> String {
        let s = |k: &str| match f.get(k) {
            Some(Value::String(s)) => format!("s:{s}"),
            Some(v) => format!("j:{v}"),
            None => "None".into(),
        };
        format!("{}|{}|{}|{}|{}", f["type"].as_str().unwrap_or(""), s("radius"), s("distance"), s("angle"),
                f.get("flip").and_then(Value::as_bool).unwrap_or(false))
    };
    let nf = new.get_mut("features")?.as_array_mut()?;
    let mut groups: Vec<(String, Vec<usize>)> = Vec::new();
    for (i, f) in nf.iter().enumerate() {
        if is_blend(f) {
            let key = key_of(f);
            match groups.iter_mut().find(|g| g.0 == key) {
                Some(g) => g.1.push(i),
                None => groups.push((key, vec![i])),
            }
        }
    }
    let mut drop: HashSet<usize> = HashSet::new();
    for (_key, group) in &groups {
        if group.len() < 2 {
            continue;
        }
        let host_i = *group.last().unwrap();
        let mut edges: Vec<Value> = Vec::new();
        let mut names: Vec<Value> = Vec::new();
        let mut any_names = false;
        for &i in group {
            if let Some(e) = nf[i].get("edges").and_then(Value::as_array) {
                edges.extend(e.iter().cloned());
            }
            if let Some(n) = nf[i].get("edge_names").and_then(Value::as_array) {
                any_names = true;
                names.extend(n.iter().cloned());
            }
        }
        let base = nf[host_i].get("name").and_then(Value::as_str)
            .or_else(|| nf[host_i].get("type").and_then(Value::as_str)).unwrap_or("blend");
        let merged_name = format!("{} (all)", base.split(" (copy").next().unwrap_or(base));
        let host = &mut nf[host_i];
        host["edges"] = json!(edges);
        if any_names {
            host["edge_names"] = json!(names);
        }
        host["name"] = json!(merged_name);
        for &i in &group[..group.len() - 1] {
            drop.insert(i);
        }
    }
    if !drop.is_empty() {
        let mut i = 0usize;
        nf.retain(|_| {
            let keep = !drop.contains(&i);
            i += 1;
            keep
        });
    }
    let raw_ids: HashSet<i64> = feats.iter().filter_map(|f| f.get("id").and_then(Value::as_i64)).collect();
    let new_ids: HashSet<i64> = nf.iter().filter_map(|f| f.get("id").and_then(Value::as_i64)).collect();
    let mut removed: Vec<i64> = raw_ids.difference(&new_ids).copied().collect();
    removed.sort();
    let mut pat_map = serde_json::Map::new();
    for f in nf.iter() {
        if f.get("type").and_then(Value::as_str) == Some("pattern") {
            if let Some(id) = f.get("id").and_then(Value::as_i64).filter(|i| raw_ids.contains(i)) {
                pat_map.insert(id.to_string(), json!(f.get("features").and_then(Value::as_array).cloned().unwrap_or_default()));
            }
        }
    }
    let appended: Vec<Value> = nf.iter().filter(|f| !f.get("id").and_then(Value::as_i64).is_some_and(|i| raw_ids.contains(&i)))
        .map(|f| {
            let mut o = f.as_object().cloned().unwrap_or_default();
            o.remove("id");
            Value::Object(o)
        })
        .collect();
    let template = json!({"removed": removed, "patterns": Value::Object(pat_map), "appended": appended});
    Some((new, template))
}

/// The design with the blends patterned by explicit copies, or None when there is nothing to
/// expand (or the pattern cannot be handled).
pub fn expand_pattern_blends(design: &Value, ev: &mut dyn Evaluator) -> Option<Value> {
    expand_template(design, ev).map(|x| x.0)
}

/// What a design's blend expansion depends on: its patterns and the blend features they repeat
/// (through nested patterns), with those features' edges (port of the Python `_expand_skeleton`).
pub fn expand_skeleton(design: &Value) -> Option<String> {
    let feats = design.get("features")?.as_array()?;
    let by_id: HashMap<i64, &Value> = feats.iter().filter_map(|f| Some((f.get("id")?.as_i64()?, f))).collect();
    let mut referenced: std::collections::BTreeSet<i64> = std::collections::BTreeSet::new();
    let mut seen: HashSet<i64> = HashSet::new();
    let mut stack: Vec<&Value> = feats.iter().filter(|f| f.get("type").and_then(Value::as_str) == Some("pattern")).collect();
    while let Some(p) = stack.pop() {
        for s in p.get("features").and_then(Value::as_array).into_iter().flatten().filter_map(Value::as_i64) {
            if !seen.insert(s) {
                continue;
            }
            let Some(sf) = by_id.get(&s) else { continue };
            match sf.get("type").and_then(Value::as_str) {
                Some("pattern") => stack.push(sf),
                Some("fillet") | Some("chamfer") => {
                    referenced.insert(s);
                }
                _ => {}
            }
        }
    }
    if referenced.is_empty() {
        return None;
    }
    let patterns: Vec<Value> = feats.iter()
        .filter(|f| f.get("type").and_then(Value::as_str) == Some("pattern"))
        .map(|f| json!([f.get("id").cloned().unwrap_or(Value::Null), f.get("pattern").cloned().unwrap_or(Value::Null),
                        f.get("features").cloned().unwrap_or_else(|| json!([]))]))
        .collect();
    let blends: Vec<&Value> = referenced.iter().filter_map(|i| by_id.get(i).copied()).collect();
    Some(json!({"patterns": patterns, "blends": blends}).to_string())
}

/// The design with an earlier expansion's copied blend features: its patterns lose the blend
/// seeds, the blends merged into copies are dropped and the copies (with fresh ids) go last
/// (port of the Python `_apply_template`).
pub fn apply_template(d: &Value, template: &Value) -> Value {
    let mut new = d.clone();
    let removed: HashSet<i64> = template.get("removed").and_then(Value::as_array)
        .map(|a| a.iter().filter_map(Value::as_i64).collect()).unwrap_or_default();
    let patterns: HashMap<String, Vec<Value>> = template.get("patterns").and_then(Value::as_object)
        .map(|o| o.iter().map(|(k, v)| (k.clone(), v.as_array().cloned().unwrap_or_default())).collect()).unwrap_or_default();
    let next0 = new.get("next_id").and_then(Value::as_i64).unwrap_or(1);
    let mut nid;
    {
        let nf = match new.get_mut("features").and_then(Value::as_array_mut) {
            Some(nf) => nf,
            None => return new,
        };
        if !removed.is_empty() {
            nf.retain(|f| !f.get("id").and_then(Value::as_i64).is_some_and(|i| removed.contains(&i)));
        }
        for f in nf.iter_mut() {
            if f.get("type").and_then(Value::as_str) == Some("pattern") {
                if let Some(kept) = patterns.get(&f.get("id").and_then(Value::as_i64).unwrap_or(0).to_string()) {
                    f["features"] = Value::Array(kept.clone());
                }
            }
        }
        let max_id = nf.iter().filter_map(|f| f.get("id").and_then(Value::as_i64)).max().unwrap_or(0);
        nid = (max_id.max(next0 - 1) + 1).max(next0);
        if let Some(app) = template.get("appended").and_then(Value::as_array) {
            for tf in app {
                let mut c = tf.clone();
                c["id"] = json!(nid);
                nid += 1;
                nf.push(c);
            }
        }
    }
    let next = nid.max(next0);
    if let Some(o) = new.as_object_mut() {
        o.insert("next_id".into(), json!(next));
    }
    new
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::verify::Eval;

    struct EdgeEvaluator {
        edges: Value,
    }

    impl Evaluator for EdgeEvaluator {
        fn evaluate(&mut self, _design: &Value) -> Option<Eval> {
            None
        }

        fn edges(&mut self, _design: &Value) -> Option<Value> {
            Some(self.edges.clone())
        }

        fn faces(&mut self, _design: &Value) -> Option<Value> {
            None
        }

        fn difference_volume(&mut self, _target: &Value, _tool: &Value) -> Option<f64> {
            None
        }

        fn now(&self) -> f64 {
            0.0
        }
    }

    fn pattern_design() -> Value {
        json!({
            "format": "solidcraft/55", "name": "Part", "units": "mm", "params": [],
            "features": [
                {"id": 1, "name": "Box", "type": "extrude", "suppressed": false},
                {"id": 2, "name": "Chamfer1", "type": "chamfer", "suppressed": false,
                 "edges": [[0.0, 0.0, 0.0]], "edge_names": ["e0"], "distance": "1.0"},
                {"id": 3, "name": "Pattern1", "type": "pattern", "suppressed": false,
                 "features": [1, 2],
                 "pattern": {"type": "rectangular", "dir1": [1, 0, 0], "count1": "2", "spacing1": "10"}},
            ],
            "next_id": 4,
        })
    }

    #[test]
    fn pattern_blend_copies_become_explicit_blends() {
        let design = pattern_design();
        let mut ev = EdgeEvaluator {
            edges: json!([
                {"mid": [0.0, 0.0, 0.0], "name": "e0"},
                {"mid": [10.0, 0.0, 0.0], "name": "e10"},
            ]),
        };
        let expanded = expand_pattern_blends(&design, &mut ev).expect("expanded");
        let pattern = expanded["features"].as_array().unwrap().iter().find(|f| f["type"] == "pattern").unwrap();
        assert_eq!(pattern["features"], json!([1]));
        // the copy and its seed share one chamfer size: they become one feature with both edges
        let blends: Vec<&Value> = expanded["features"].as_array().unwrap().iter().filter(|f| f["type"] == "chamfer").collect();
        assert_eq!(blends.len(), 1);
        assert_eq!(blends[0]["name"], json!("Chamfer1 (all)"));
        assert_eq!(blends[0]["edges"], json!([[0.0, 0.0, 0.0], [10.0, 0.0, 0.0]]));
        assert_eq!(blends[0]["edge_names"], json!(["e0", "e10"]));
        assert_eq!(blends[0]["distance"], json!("1.0"));
        assert_eq!(expanded["next_id"], json!(5));
        assert_eq!(design["features"].as_array().unwrap().len(), 3);
    }

    #[test]
    fn nested_patterns_shift_every_copy() {
        let design = json!({
            "format": "solidcraft/55", "name": "Part", "units": "mm", "params": [],
            "features": [
                {"id": 1, "name": "Box", "type": "extrude", "suppressed": false},
                {"id": 2, "name": "Chamfer1", "type": "chamfer", "suppressed": false,
                 "edges": [[0.0, 0.0, 0.0]], "edge_names": ["e0"], "distance": "1.0"},
                {"id": 3, "name": "Pattern1", "type": "pattern", "suppressed": false,
                 "features": [1, 2],
                 "pattern": {"type": "rectangular", "dir1": [0, 0, 1], "count1": "2", "spacing1": "7"}},
                {"id": 4, "name": "Pattern2", "type": "pattern", "suppressed": false,
                 "features": [1, 2, 3],
                 "pattern": {"type": "rectangular", "dir1": [0, 0, 1], "count1": "2", "spacing1": "20"}},
            ],
            "next_id": 5,
        });
        let mut ev = EdgeEvaluator {
            edges: json!([
                {"mid": [0.0, 0.0, 0.0], "name": "e0"},
                {"mid": [0.0, 0.0, 7.0], "name": "e7"},
                {"mid": [0.0, 0.0, 20.0], "name": "e20"},
                {"mid": [0.0, 0.0, 27.0], "name": "e27"},
            ]),
        };
        let expanded = expand_pattern_blends(&design, &mut ev).expect("expanded");
        let mut copies: Vec<[f64; 3]> = expanded["features"].as_array().unwrap().iter()
            .filter(|f| f["type"] == "chamfer")
            .flat_map(|f| f["edges"].as_array().cloned().unwrap_or_default())
            .map(|e| vec3(&e).unwrap())
            .collect();
        copies.sort_by(|a, b| a.partial_cmp(b).unwrap());
        assert_eq!(copies, vec![[0.0, 0.0, 0.0], [0.0, 0.0, 7.0], [0.0, 0.0, 20.0], [0.0, 0.0, 27.0]]);
    }

    #[test]
    fn template_applies_the_same_expansion_to_another_body() {
        let design = pattern_design();
        let mut ev = EdgeEvaluator {
            edges: json!([
                {"mid": [0.0, 0.0, 0.0], "name": "e0"},
                {"mid": [10.0, 0.0, 0.0], "name": "e10"},
            ]),
        };
        let (expanded, template) = expand_template(&design, &mut ev).expect("expanded");
        let skey = expand_skeleton(&design).expect("skeleton");
        // another design with the same pattern and blend skeleton but a different body feature
        let mut other = design.clone();
        other["features"][0]["name"] = json!("Box2");
        other["features"][0]["depth"] = json!("20");
        assert_eq!(expand_skeleton(&other).as_deref(), Some(skey.as_str()));
        let applied = apply_template(&other, &template);
        assert_eq!(applied["features"][0]["name"], json!("Box2"));
        let pattern = applied["features"].as_array().unwrap().iter().find(|f| f["type"] == "pattern").unwrap();
        assert_eq!(pattern["features"], json!([1]));
        let chamfer = applied["features"].as_array().unwrap().iter().find(|f| f["type"] == "chamfer").unwrap();
        assert_eq!(chamfer["name"], json!("Chamfer1 (all)"));
        assert_eq!(chamfer["edges"], expanded["features"].as_array().unwrap().iter().find(|f| f["type"] == "chamfer").unwrap()["edges"]);
    }

    #[test]
    fn circular_patterns_are_left_alone() {
        let design = json!({
            "format": "solidcraft/55", "name": "Part", "units": "mm", "params": [],
            "features": [
                {"id": 1, "name": "Box", "type": "extrude", "suppressed": false},
                {"id": 2, "name": "Chamfer1", "type": "chamfer", "suppressed": false,
                 "edges": [[0.0, 0.0, 0.0]], "edge_names": ["e0"], "distance": "1.0"},
                {"id": 3, "name": "Pattern1", "type": "pattern", "suppressed": false,
                 "features": [1, 2],
                 "pattern": {"type": "circular", "count": "4", "angle": "90 deg"}},
            ],
            "next_id": 4,
        });
        let mut ev = EdgeEvaluator { edges: json!([]) };
        assert!(expand_pattern_blends(&design, &mut ev).is_none());
    }
}
