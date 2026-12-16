//! A SolidWorks part as a SolidCraft design with its feature tree (port of the part path of
//! `solidcraft.convert` and `_feature_tree` in `sw2sc/solidcraft.py`).
//!
//! The tree read from the file is used when every feature converts and its rebuild matches the
//! solid SolidWorks saved (read from the part's Parasolid body); otherwise the part keeps that
//! solid, and the report says which features are still TBD.

use std::collections::HashMap;

use serde_json::{json, Value};

use crate::features::{read, Feature};
use crate::i18n::{self, Lang};
use crate::search::{rebuild, Outcome};
use crate::step::{part_to_step, part_to_step_config, VERSION};
use crate::stepasm::{mat_mul, Placement, StepAssembly};
use crate::swfile::SwFile;
use crate::verify::{fully_decoded, mismatch_signature, same, Evaluator};

pub const FORMAT: &str = "solidcraft/28";
pub const METADATA_KEY: &str = "io.sw2sc.solidworks";

/// What happened to the part, for the import report.
#[derive(Debug, Default)]
pub struct Report {
    /// The tree was rebuilt and matches the solid.
    pub tree: bool,
    pub summary: String,
    /// (severity, title, subject, message, code)
    pub items: Vec<(String, String, String, String, String)>,
    pub details: Value,
    /// Language the summary and items are presented in (`En` unless set).
    pub lang: Lang,
}

impl Report {
    fn item(&mut self, severity: &str, title: &str, subject: &str, message: &str, code: &str) {
        self.items.push((severity.into(), title.into(), subject.into(), message.into(), code.into()));
    }

    pub fn set_lang(&mut self, lang: Lang) {
        self.lang = lang;
    }

    /// The loss report SolidCraft's importer interface takes.
    pub fn to_json(&self) -> Value {
        let lang = self.lang;
        json!({
            "summary": self.summary,
            "items": self.items.iter().map(|(s, t, sub, m, c)| json!({
                "severity": s,
                "title": i18n::localize_title(lang, t),
                "subject": sub,
                "message": i18n::localize_message(lang, m),
                "code": c,
            })).collect::<Vec<_>>(),
            "details": self.details,
        })
    }
}

/// The feature tree for the design's metadata: each feature's name, kind and whether it converted.
pub fn tree_summary(feats: &[Feature]) -> Vec<Value> {
    feats
        .iter()
        .map(|f| {
            let sk_bad = f.kind == "sketch" && f.sketch.as_ref().is_some_and(|s| s.planes.is_empty() || !s.problems.is_empty());
            let tbd = f.kind == "tbd" || !f.reason.is_empty() || sk_bad;
            // an absorbed feature is in the tree, making no solid (an unused sketch, a reference
            // axis …): no blocker
            let status = if f.kind == "absorbed" { "kept" } else if tbd { "tbd" } else { "read" };
            let mut item = json!({"name": f.name, "kind": f.kind, "status": status});
            if status == "kept" && !f.reason.is_empty() {
                item["why"] = json!(f.reason);
            }
            if status == "tbd" {
                let why = if !f.reason.is_empty() {
                    f.reason.clone()
                } else if let Some(s) = f.sketch.as_ref().filter(|s| !s.problems.is_empty()) {
                    s.problems.join("; ")
                } else if f.kind == "sketch" {
                    "sketch plane not read".into()
                } else {
                    String::new()
                };
                item["why"] = json!(why);
                if f.kind == "tbd" {
                    item["solidworks_class"] = json!(f.cls);
                }
            }
            item
        })
        .collect()
}

fn identity() -> Value {
    json!([[1.0, 0, 0, 0], [0, 1.0, 0, 0], [0, 0, 1.0, 0], [0, 0, 0, 1.0]])
}

/// The part as SolidCraft design JSON, with the loss report.
pub fn convert_part(sw: &SwFile, name: &str, file_name: &str, ev: &mut dyn Evaluator) -> Result<(Value, Report), String> {
    convert_part_with_lang(sw, name, file_name, ev, Lang::En)
}

/// Same as [`convert_part`], with the report's user-facing text in `lang`.
pub fn convert_part_with_lang(sw: &SwFile, name: &str, file_name: &str, ev: &mut dyn Evaluator, lang: Lang) -> Result<(Value, Report), String> {
    let (mut design, rep) = convert_part_inner(sw, name, file_name, ev, lang)?;
    // the rebuild check above works in SolidWorks' Y-up frame (the imported solid and the
    // rebuilt features share it); the finished design is turned to SolidCraft's Z-up world
    stand_up_design(&mut design);
    Ok((design, rep))
}

fn convert_part_inner(sw: &SwFile, name: &str, file_name: &str, ev: &mut dyn Evaluator, lang: Lang) -> Result<(Value, Report), String> {
    let mut rep = Report::default();
    rep.lang = lang;
    // KeyWords names the configurations and gives the `id` used in each Config-N stream. More
    // than one saved solid becomes more than one import feature, selected by a config table.
    let keywords = sw.xml(KEYWORDS_STREAM).unwrap_or_default();
    let (_, config_names, _) = crate::model::parse_keywords(&keywords);
    let config_ids = crate::model::parse_config_ids(&keywords);
    let mut variants: Vec<(String, String)> = Vec::new();
    let mut variant_of: Vec<usize> = Vec::new();
    for (cname, idx) in config_names.iter().zip(config_ids.iter()) {
        let (text, _warnings, _left) = crate::step::part_to_step_config(sw, cname, Some(*idx));
        variant_of.push(if text.is_some() { variants.len() } else { 0 });
        if let Some(t) = text {
            variants.push((cname.clone(), t));
        }
    }
    let multi = variants.len() > 1;
    let (step, warnings, left_out) = if multi {
        (Some(variants[variant_of[0]].1.clone()), Vec::new(), 0)
    } else {
        part_to_step(sw, name)
    };
    for w in warnings.iter().filter(|w| !w.starts_with("face ")) {
        rep.item("info", "Notes from reading the geometry", name, w, "geometry");
    }
    if left_out > 0 {
        rep.item("degraded", "Faces left out of the solid", name, &format!("{left_out} faces left out; the body will be open"), "faces_left_out");
    }
    let Some(step) = step else {
        return Err(warnings.first().cloned().unwrap_or_else(|| "no geometry in the part".into()));
    };
    let (features, next_id, table) = if multi {
        let active = variant_of[0];
        let mut feats = Vec::new();
        let mut columns = Vec::new();
        let mut fid = 3;
        for (vi, (cname, text)) in variants.iter().enumerate() {
            feats.push(json!({"id": fid, "name": format!("{name} ({cname})"), "suppressed": vi != active,
                              "component": 1, "type": "import", "file": file_name, "step": text}));
            columns.push(json!({"suppress": fid}));
            fid += 1;
        }
        let mut rows = Vec::new();
        for (cname, vi) in config_names.iter().zip(&variant_of) {
            let cells: Vec<&str> = (0..variants.len()).map(|k| if k == *vi { "false" } else { "true" }).collect();
            rows.push(json!({"id": fid, "name": cname, "cells": cells}));
            fid += 1;
        }
        (json!(feats), fid, Some(json!({"columns": columns, "rows": rows, "active": config_names[0]})))
    } else {
        (json!([{"id": 3, "name": name, "suppressed": false, "component": 1, "type": "import", "file": file_name, "step": step}]), 4, None)
    };
    let mut base = json!({
        "format": FORMAT, "name": name, "units": "mm", "params": [],
        "metadata": {METADATA_KEY: {"converter": format!("sw2sc {} (plugin)", VERSION.trim())}},
        "components": [{"id": 1, "name": name, "parent": 0, "metadata": {METADATA_KEY: {"file": file_name}}}],
        "occurrences": [{"id": 2, "component": 1, "parent": 0, "name": format!("{name}:1"), "transform": identity(), "grounded": true}],
        "features": features,
        "next_id": next_id,
    });
    if let Some(table) = table {
        base["configs"] = table;
        rep.summary = i18n::summary_configurations(rep.lang, name, variants.len());
        rep.item("info", "Configurations kept as geometries", name,
                 "each configuration keeps its own saved solid; the feature tree is left out", "configurations");
        return Ok((base, rep));
    }
    let feats = match read(sw) {
        Some(f) => f,
        None => {
            rep.summary = i18n::summary_solid_only_unnumbered(rep.lang, name);
            rep.item("dropped", "Feature tree not read", name, "the file's feature stream isn't numbered yet; the part comes in as its solid", "tree_not_read");
            return Ok((base, rep));
        }
    };
    let mut design = base;
    let summary = tree_summary(&feats);
    design["metadata"][METADATA_KEY]["feature_tree"] = json!(summary);
    for s in &summary {
        let (name, why) = (s["name"].as_str().unwrap_or(""), s["why"].as_str().unwrap_or(""));
        if s["status"] == "tbd" {
            rep.item("dropped", "Features not converted yet", name, why, "feature_tbd");
        } else if s["status"] == "kept" {
            // the host refuses an empty item message: an absorbed sketch with no reason still says why
            let why = if why.is_empty() { "absorbed: the sketch makes no solid of its own" } else { why };
            rep.item("info", "Kept in the tree, making no solid", name, why, "feature_kept");
        }
    }
    let mut feats = feats;
    let decoded = fully_decoded(&feats);
    let (built, outcome): (Option<Value>, Outcome) = if decoded { rebuild(&mut feats, &design, name, ev) } else { (None, Outcome::default()) };
    rep.details = json!({
        "feature_tree": summary,
        "rebuild": {"tries": outcome.tries, "timed_out": outcome.timed_out,
                    "closest": if built.is_none() && decoded { json!(mismatch_signature(outcome.closest.as_ref(), outcome.reference.as_ref())) } else { Value::Null }},
    });
    let Some(built) = built else {
        if decoded {
            rep.summary = i18n::summary_solid_tree_no_match(rep.lang, name);
            rep.item("degraded", "Feature tree read but not used", name,
                     &format!("its rebuild didn't match the part's own solid: {}", mismatch_signature(outcome.closest.as_ref(), outcome.reference.as_ref())),
                     "tree_mismatch");
        } else if feats.iter().all(|f| ["import", "sketch", "plane", "absorbed"].contains(&f.kind.as_str()))
            && (feats.is_empty() || feats.iter().any(|f| f.kind == "import"))
        {
            // an imported body, or a mirror of another part file: no history in this file to rebuild
            rep.summary = i18n::summary_solid_no_history(rep.lang, name);
            rep.item("info", "No feature history in this file", name, "an imported body, or a part derived from another part file", "no_history");
        } else {
            rep.summary = i18n::summary_solid_tree_partial(rep.lang, name);
        }
        return Ok((design, rep));
    };
    // the rebuilt features, numbered after the part's own, in its component
    let base_id = design["next_id"].as_i64().unwrap_or(4);
    let feats_out = renumbered_features(&built, base_id);
    let mut final_design = design.clone();
    final_design["format"] = built["format"].clone();
    final_design["next_id"] = json!(base_id + feats_out.len() as i64);
    let mut params = design["params"].as_array().cloned().unwrap_or_default();
    params.extend(built["params"].as_array().cloned().unwrap_or_default());
    final_design["params"] = json!(params);
    final_design["features"] = json!(feats_out);
    // the final design, components and all, must still match the imported solid
    let a = ev.evaluate(&design);
    let b = ev.evaluate(&final_design);
    if !same(b.as_ref(), a.as_ref()) {
        rep.summary = i18n::summary_solid_tree_mismatch(rep.lang, name);
        rep.item("degraded", "Feature tree read but not used", name, "the rebuilt design, placed in its component, didn't match the solid", "tree_mismatch");
        return Ok((design, rep));
    }
    rep.tree = true;
    let n = feats_out.len();
    rep.summary = i18n::summary_rebuilt(rep.lang, name, n);
    Ok((final_design, rep))
}

/// The rebuilt features, renumbered after the part's own ids and placed in its component. Every
/// reference a feature makes to another feature follows the renumbering: its sketch, a hole's
/// sketch, a fillet's edge names, and a mirror's or pattern's repeated features.
pub fn renumbered_features(built: &Value, base_id: i64) -> Vec<Value> {
    let bf = built["features"].as_array().cloned().unwrap_or_default();
    let remap: HashMap<i64, i64> = bf.iter().enumerate().map(|(i, f)| (f["id"].as_i64().unwrap_or(0), base_id + i as i64)).collect();
            let fref = regex::Regex::new(r"F(\d+):").unwrap();
            let fpat = regex::Regex::new(r"@F(\d+)\.").unwrap();
    let mut feats_out = Vec::new();
    for f in &bf {
        let mut g = f.clone();
        g["id"] = json!(remap[&f["id"].as_i64().unwrap_or(0)]);
        if let Some(s) = g.get("sketch").and_then(Value::as_i64) {
            g["sketch"] = json!(remap.get(&s).copied().unwrap_or(s));
        }
        if let Some(s) = g.get("points").and_then(|p| p.get("sketch")).and_then(Value::as_i64) {
            g["points"]["sketch"] = json!(remap.get(&s).copied().unwrap_or(s)); // a hole's sketch
        }
        if let Some(names) = g.get("edge_names").and_then(Value::as_array).cloned() {
            // a fillet's edges are named after the features that made them
            let renamed: Vec<Value> = names
                .iter()
                .map(|n| {
                    let n = n.as_str().unwrap_or("");
                    let n = fref.replace_all(n, |c: &regex::Captures| {
                        let id: i64 = c[1].parse().unwrap_or(0);
                        format!("F{}:", remap.get(&id).copied().unwrap_or(id))
                    }).into_owned();
                    json!(fpat.replace_all(&n, |c: &regex::Captures| {
                        let id: i64 = c[1].parse().unwrap_or(0);
                        format!("@F{}.", remap.get(&id).copied().unwrap_or(id))
                    }).into_owned())
                })
                .collect();
            g["edge_names"] = json!(renamed);
        }
        if let Some(ids) = g.get("features").and_then(Value::as_array).cloned() {
            // a mirror's or pattern's features are the features they repeat
            let mapped: Vec<Value> = ids
                .iter()
                .map(|v| v.as_i64().map_or_else(|| v.clone(), |id| json!(remap.get(&id).copied().unwrap_or(id))))
                .collect();
            g["features"] = json!(mapped);
        }
        if let Some(links) = g.pointer("/sketch/links").and_then(Value::as_array).cloned() {
            // a projection link names the sketch feature whose curve it projects
            let mapped: Vec<Value> = links
                .iter()
                .map(|ln| {
                    let mut ln = ln.clone();
                    if let Some(s) = ln.get("source").and_then(|src| src.get("sketch")).and_then(Value::as_i64) {
                        ln["source"]["sketch"] = json!(remap.get(&s).copied().unwrap_or(s));
                    }
                    ln
                })
                .collect();
            g["sketch"]["links"] = json!(mapped);
        }
        g["component"] = json!(1);
        feats_out.push(g);
    }
    feats_out
}

/// SolidCraft's `Mat`: the images of X, Y, Z and the translation, as columns (`m[col][row]`), in
/// millimetres. Port of `_matrix` in `solidcraft.py`.
pub type Mat = [[f64; 4]; 4];

pub const IDENTITY: Mat = [[1.0, 0.0, 0.0, 0.0], [0.0, 1.0, 0.0, 0.0], [0.0, 0.0, 1.0, 0.0], [0.0, 0.0, 0.0, 1.0]];

/// The 16 stored numbers (metres) as a SolidCraft placement. Anything but 16 numbers is the
/// identity: the instance is placed, but not where the file says.
pub fn matrix(t: &[f64]) -> Mat {
    if t.len() != 16 {
        return IDENTITY;
    }
    let mut m = [[0.0; 4]; 4];
    for c in 0..3 {
        for r in 0..4 {
            m[c][r] = t[4 * c + r];
        }
        m[c][3] = 0.0;
    }
    m[3] = [t[12] * 1000.0, t[13] * 1000.0, t[14] * 1000.0, 1.0];
    m
}

/// A rigid placement: finite, unit-length orthogonal axes, right-handed, translation in range.
pub fn is_placement(m: &Mat) -> bool {
    let ax: [&[f64]; 3] = [&m[0][..3], &m[1][..3], &m[2][..3]];
    let dot = |a: &[f64], b: &[f64]| a.iter().zip(b).map(|(x, y)| x * y).sum::<f64>();
    m.iter().all(|r| r.iter().all(|v| v.is_finite()))
        && ax.iter().all(|a| (dot(a, a) - 1.0).abs() < 1e-6)
        && dot(ax[0], ax[1]).abs() < 1e-6
        && dot(ax[0], ax[2]).abs() < 1e-6
        && dot(ax[1], ax[2]).abs() < 1e-6
        && dot(&cross(ax[0], ax[1]), ax[2]) > 0.0
        && m[3][..3].iter().all(|v| v.abs() <= 1e9)
}

fn cross(a: &[f64], b: &[f64]) -> [f64; 3] {
    [a[1] * b[2] - a[2] * b[1], a[2] * b[0] - a[0] * b[2], a[0] * b[1] - a[1] * b[0]]
}

/// Re-orthonormalise a nearly-rigid rotation (stored values carry float noise). Gram-Schmidt on
/// X then Y, Z rebuilt from the two, translation kept. Port of `_orthonormalise`.
pub fn orthonormalise(m: &Mat) -> Mat {
    let norm = |v: [f64; 3]| {
        let n = (v[0] * v[0] + v[1] * v[1] + v[2] * v[2]).sqrt();
        let d = if n == 0.0 { 1.0 } else { n };
        [v[0] / d, v[1] / d, v[2] / d]
    };
    let x = norm([m[0][0], m[0][1], m[0][2]]);
    let y0 = [m[1][0], m[1][1], m[1][2]];
    let d = x[0] * y0[0] + x[1] * y0[1] + x[2] * y0[2];
    let y = norm([y0[0] - d * x[0], y0[1] - d * x[1], y0[2] - d * x[2]]);
    let z = cross(&x, &y);
    [[x[0], x[1], x[2], 0.0], [y[0], y[1], y[2], 0.0], [z[0], z[1], z[2], 0.0], m[3]]
}

pub fn matrix_json(m: &Mat) -> Value {
    json!(m.iter().map(|c| json!(c.to_vec())).collect::<Vec<_>>())
}

/// SolidWorks is Y-up; SolidCraft's world is Z-up. One rotation, +90 degrees about X, maps
/// (x, y, z) to (x, -z, y): SolidWorks' Y (up) becomes SolidCraft's Z (up). Column-major.
pub const Y_UP_TO_Z_UP: Mat = [[1.0, 0.0, 0.0, 0.0], [0.0, 0.0, 1.0, 0.0], [0.0, -1.0, 0.0, 0.0], [0.0, 0.0, 0.0, 1.0]];

/// A placement in SolidWorks' Y-up frame turned into SolidCraft's Z-up frame: the rotation is
/// applied on the left of the column-major matrix (columns are the images of X, Y, Z and the
/// translation in millimetres). Port of `_stand_up` in `solidcraft.py`.
pub fn stand_up(m: &Mat) -> Mat {
    mat_mul(&Y_UP_TO_Z_UP, m)
}

/// Stand a design up in SolidCraft's Z-up world: only root-level occurrences turn, because a
/// nested occurrence is relative to the component that holds it (and a linked subassembly's own
/// design gets its own root turn). Port of `_stand_up_design` in `solidcraft.py`.
pub fn stand_up_design(design: &mut Value) {
    let Some(occs) = design.get_mut("occurrences").and_then(Value::as_array_mut) else { return };
    for o in occs.iter_mut() {
        if o.get("parent").and_then(Value::as_i64).unwrap_or(0) != 0 {
            continue;
        }
        let Some(cols) = o.get("transform").and_then(Value::as_array) else { continue };
        if cols.len() != 4 {
            continue;
        }
        let mut m = IDENTITY;
        let mut ok = true;
        for (c, col) in cols.iter().enumerate() {
            let Some(vals) = col.as_array().filter(|v| v.len() == 4) else { ok = false; break };
            for (r, v) in vals.iter().enumerate() {
                match v.as_f64() {
                    Some(x) => m[c][r] = x,
                    None => ok = false,
                }
            }
        }
        if ok {
            o["transform"] = matrix_json(&stand_up(&m));
        }
    }
}

/// Stand a design up before it is staged in the host's evaluate session, so the preview shown
/// while the tree is searched has the same Z-up orientation as the finished design. A design
/// with root occurrences turns them, as `stand_up_design` does; a feature-only candidate has no
/// occurrence, so it gets one root occurrence carrying the rotation and its features placed in
/// that component.
pub fn stand_up_evaluated(design: &mut Value) {
    if design.get("occurrences").and_then(Value::as_array).is_some_and(|a| !a.is_empty()) {
        stand_up_design(design);
        return;
    }
    let name = design.get("name").and_then(Value::as_str).unwrap_or("Part").to_string();
    if let Some(feats) = design.get_mut("features").and_then(Value::as_array_mut) {
        for f in feats.iter_mut() {
            if f.get("component").is_none() {
                f["component"] = json!(1);
            }
        }
    }
    design["components"] = json!([{"id": 1, "name": name}]);
    design["occurrences"] = json!([{"id": 2, "component": 1, "parent": 0, "name": format!("{name}:1"),
                                     "transform": matrix_json(&Y_UP_TO_Z_UP), "grounded": true}]);
}

/// How deep a subassembly may nest, how many placements a design may hold, and how many times the
/// queue and the hidden-path walk may spin. The caps stop a cyclic or pathological file from
/// running the importer out of its deadline.
const MAX_DEPTH: usize = 64;
const MAX_OCCURRENCES: usize = 200_000;
const MAX_QUEUE: usize = 10_000;
const MAX_PATHS: usize = 10_000;

/// SolidWorks custom property name (lower-case, trimmed) → SolidCraft well-known key.
/// Port of `WELL_KNOWN` in `solidcraft.py`.
fn well_known(name: &str) -> Option<&'static str> {
    Some(match name {
        "description" => "description",
        "partno" | "part number" | "partnumber" | "part_number" | "number" => "part_number",
        "revision" | "rev" => "revision",
        "author" | "drawnby" | "drawn by" => "author",
        "company" | "companyname" => "organization",
        "project" => "project",
        _ => return None,
    })
}

/// Drop control characters, trim, and cap at 4096 UTF-8 bytes without cutting a character — `_text`.
fn prop_text(v: &str) -> String {
    let t: String = v.chars().filter(|c| *c >= ' ' || *c == '\t').collect::<String>().trim().to_string();
    let mut cut = t.len().min(MAX_TEXT);
    while cut > 0 && !t.is_char_boundary(cut) {
        cut -= 1;
    }
    t[..cut].to_string()
}

const MAX_TEXT: usize = 4096;

/// Well-known metadata and free properties, as `_split_props`: an empty value is dropped, the
/// first holder of a well-known key keeps it and a later one with the same key becomes a free
/// property, and a name longer than 128 bytes is cut. Port of `solidcraft._split_props`.
pub fn split_props(custom: &[(String, String)]) -> (Value, Value) {
    let mut meta = serde_json::Map::new();
    let mut free = serde_json::Map::new();
    for (k, v) in custom {
        let v = prop_text(&v.trim_matches('"').trim_matches(|c| c == '“' || c == '”'));
        if v.is_empty() {
            continue;
        }
        match well_known(&k.trim().to_lowercase()) {
            Some(key) if !meta.contains_key(key) => {
                meta.insert(key.into(), json!(v));
            }
            _ => {
                let mut name = prop_text(k);
                let mut cut = name.len().min(128);
                while cut > 0 && !name.is_char_boundary(cut) {
                    cut -= 1;
                }
                name.truncate(cut);
                free.insert(if name.is_empty() { "property".into() } else { name }, json!(v));
            }
        }
    }
    (Value::Object(meta), Value::Object(free))
}

/// What a referenced file contributes: its custom properties, the version that saved it, its
/// material, its configuration names and its own feature tree (`_source_meta`'s inputs).
fn file_meta(sw: &SwFile) -> (Vec<(String, String)>, String, Option<String>, Vec<String>, Vec<crate::model::Feature>) {
    let custom = sw
        .xml(crate::props::CUSTOM_STREAM)
        .map(|x| crate::props::from_custom_xml(&x))
        .unwrap_or_default();
    let version = sw
        .xml(crate::model::TREE_STREAM)
        .and_then(|x| crate::model::root_attr(&x, "swVersion"))
        .or_else(|| sw.xml("swXmlContents/Features").and_then(|x| crate::model::root_attr(&x, "swVersion")))
        .unwrap_or_default();
    let (feats, configs, material) = sw
        .xml(KEYWORDS_STREAM)
        .map(|x| crate::model::parse_keywords(&x))
        .unwrap_or_else(|| (Vec::new(), Vec::new(), None));
    (custom, version, material, configs, feats)
}

pub const KEYWORDS_STREAM: &str = "swXmlContents/KeyWords";
/// The cap on one metadata value, and the step it is cut by when exceeded — `_source_meta`.
const MAX_VALUE_BYTES: usize = 60 * 1024;

/// A document's feature tree as it is written into a component's metadata: name, kind and what it
/// consumes, and nothing that was not read from the file.
pub fn feature_list(feats: &[crate::model::Feature]) -> Vec<Value> {
    feats
        .iter()
        .map(|f| {
            let mut v = json!({"id": f.id, "name": f.name, "type": f.ftype});
            if !f.consumes.is_empty() {
                v["consumes"] = json!(f.consumes);
            }
            if !f.dimensions.is_empty() {
                let mut dims = serde_json::Map::new();
                for (k, v) in &f.dimensions {
                    dims.insert(k.clone(), json!(v));
                }
                v["dimensions"] = Value::Object(dims);
            }
            v
        })
        .collect()
}

/// The metadata the reference writes for a document, shortened until it fits the value cap.
/// Port of `_source_meta`, including the way it drops the tail of the tree rather than each
/// feature's detail, and warns once per cut.
fn source_meta(
    rep: &mut Report,
    doc_name: &str,
    file: &str,
    configuration: &str,
    version: &str,
    container: &str,
    material: Option<&str>,
    configs: &[String],
    feats: &[crate::model::Feature],
) -> Value {
    let mut info = json!({
        "source_file": file, "configuration": configuration,
        "solidworks_version": version, "container": container,
    });
    if let Some(m) = material {
        info["material"] = json!(m);
    }
    if !configs.is_empty() {
        info["configurations"] = json!(&configs[..configs.len().min(256)]);
    }
    let mut list = feature_list(feats);
    while !list.is_empty() && serde_json::to_string(&list).map(|s| s.len()).unwrap_or(0) > MAX_VALUE_BYTES {
        let keep = list.len() * 3 / 4;
        list.truncate(keep);
        rep.item("info", "Feature tree truncated", doc_name,
                 &format!("the tree was cut to {} entries (metadata size limit)", keep), "meta_truncated");
    }
    if !list.is_empty() {
        info["features"] = json!(list);
    }
    info
}

/// What a link says about one referenced file: the path of the design it stands for, relative to
/// the design being written (`/` separators, as `validate` requires of a link), and the SHA-256 of
/// the file behind it.
///
/// The geometry is not the caller's to hand over, as it is to Python's `link_for` (which reads a
/// design it wrote earlier): this crate converts each part itself, and builds the STEP assembly of a
/// linked subassembly from the tree, because the solids are only known in the pass below.
pub type Linked = (String, String);

/// An assembly as SolidCraft design JSON: one component per definition, one occurrence per
/// placement, and every part's solid embedded as a STEP import feature in its own component.
///
/// Port of the assembly branch of `solidcraft.convert` (`solidcraft.py:236-399`) with
/// `feature_tree` off. Without `link_for` each subassembly is expanded here and each part
/// contributes its saved solid, not its feature tree. With it, as in the vault, a part links to its
/// own design and a subassembly becomes one linked component placed by a STEP assembly of its
/// parts: its children stay in that design instead of repeating as components here.
///
/// `load(name)` returns the bytes of a file named beside the assembly, or None. It is called once
/// per file name; the caller decides how a file is found (the plugin asks the host, the command
/// line reads its folder). `link_for(name, bytes)` is asked once for each file it may link, with
/// the bytes `load` returned.
pub fn convert_assembly(
    sw: &SwFile,
    name: &str,
    file_name: &str,
    with_geometry: bool,
    load: &mut dyn FnMut(&str) -> Option<Vec<u8>>,
    link_for: Option<&mut dyn FnMut(&str, &[u8]) -> Option<Linked>>,
) -> Result<(Value, Report), String> {
    convert_assembly_with_lang(sw, name, file_name, with_geometry, load, link_for, Lang::En)
}

/// Same as [`convert_assembly`], with the report's user-facing text in `lang`.
pub fn convert_assembly_with_lang(
    sw: &SwFile,
    name: &str,
    file_name: &str,
    with_geometry: bool,
    load: &mut dyn FnMut(&str) -> Option<Vec<u8>>,
    mut link_for: Option<&mut dyn FnMut(&str, &[u8]) -> Option<Linked>>,
    lang: Lang,
) -> Result<(Value, Report), String> {
    let mut rep = Report::default();
    rep.lang = lang;
    let xml = sw
        .xml(crate::model::TREE_STREAM)
        .ok_or_else(|| format!("{}: no assembly tree in this file", name))?;
    let tree = crate::model::parse_tree(&xml);
    if tree.models.is_empty() {
        return Err(format!("{}: the assembly tree holds no definitions", name));
    }
    // Each placed reference names the configuration of the child it points at. The file carries
    // no other child-configuration data, so this is what selects a part's saved solid.
    let mut child_configs: HashMap<String, String> = HashMap::new();
    for md in tree.models.values() {
        for r in &md.refs {
            if let Some(child) = tree.get(&r.model_ref) {
                let base = crate::model::base_name(&child.file_path);
                if !base.is_empty() && !r.configuration.is_empty() {
                    child_configs.entry(base.to_ascii_lowercase()).or_insert_with(|| r.configuration.clone());
                }
            }
        }
    }
    let mut next_id = 1i64;
    // A macro, not a closure: `next_id` is read again after the last id is taken.
    macro_rules! nid {
        () => {{
            let taken = next_id;
            next_id += 1;
            taken
        }};
    }
    let mut design = json!({
        "format": FORMAT, "name": name, "units": "mm", "params": [], "features": [],
        "components": [], "occurrences": [],
        "metadata": {METADATA_KEY: {"converter": format!("sw2sc {} (plugin)", VERSION.trim())}},
    });

    // The assembly's own properties go on the design, as `solidcraft.convert` does: well-known
    // ones as design metadata, the rest under the converter's namespace.
    let (top_custom, top_version, top_material, top_configs, top_feats) = file_meta(sw);
    let (top_meta, top_free) = split_props(&top_custom);
    if let Some(o) = top_meta.as_object() {
        for (k, v) in o {
            design["metadata"][k] = v.clone();
        }
    }
    let top_src = source_meta(
        &mut rep,
        name,
        crate::model::base_name(file_name),
        top_configs.first().map(|s| s.as_str()).unwrap_or(""),
        &top_version,
        sw.container,
        top_material.as_deref(),
        &top_configs,
        &top_feats,
    );
    if let Some(o) = top_src.as_object() {
        for (k, v) in o {
            design["metadata"][METADATA_KEY][k] = v.clone();
        }
    }
    if let Some(o) = top_free.as_object() {
        if !o.is_empty() {
            design["metadata"][METADATA_KEY]["properties"] = Value::Object(o.clone());
        }
    }

    let mut comp_of: HashMap<String, i64> = HashMap::new();
    comp_of.insert(tree.root.clone(), 0);
    let mut components: std::collections::BTreeMap<i64, Value> = std::collections::BTreeMap::new();
    let mut part_files: std::collections::BTreeMap<i64, (String, String)> = std::collections::BTreeMap::new();
    let mut hidden: Vec<(i64, i64)> = Vec::new();
    let mut cache: HashMap<String, Option<Vec<u8>>> = HashMap::new();
    // One host call per file name, kept for the geometry pass. A macro so `cache` is not held
    // borrowed while the tree is walked.
    macro_rules! read_file {
        ($n:expr) => {{
            let want: &str = $n;
            match cache.get(want) {
                Some(hit) => hit.clone(),
                None => {
                    let got = load(want);
                    cache.insert(want.to_string(), got.clone());
                    got
                }
            }
        }};
    }
    let mut definitions_read = 0;
    let mut definitions_missing = 0;
    let mut subs_linked = 0usize;
    let mut parts_linked = 0usize;
    // Which definitions were made into links rather than expanded, and which component and Import
    // feature each one holds: (model id, component, feature id). The assembled STEP of a linked
    // subassembly is written once its parts' solids are known, in the geometry pass below, so its
    // feature is reserved here and filled there.
    let mut linked_asm: std::collections::HashSet<String> = std::collections::HashSet::new();
    let mut linked_subs: Vec<(String, i64, i64)> = Vec::new();
    let mut unlinked: Vec<(i64, i64)> = Vec::new();
    // A definition's component, made once: a part used four times is one component placed four
    // times, which is what SolidCraft's Browser and bill of materials want.
    macro_rules! component_for {
        ($mid:expr, $parent:expr) => {{
            let mid: &str = $mid;
            let md = match tree.get(mid) {
                Some(m) => m,
                None => return Err(format!("{}: the tree points at a missing definition", name)),
            };
            if let Some(seen) = comp_of.get(mid) {
                *seen
            } else {
                let cid = nid!();
                comp_of.insert(mid.to_string(), cid);
                let short = if md.file_path.is_empty() {
                    md.name.clone()
                } else {
                    crate::model::document_name(&md.file_path)
                };
                let mut comp = json!({"id": cid, "name": short, "parent": $parent});
                let mut comp_meta = serde_json::Map::new();
                let base = crate::model::base_name(&md.file_path).to_string();
                let is_asm = md.doc_type.eq_ignore_ascii_case("Assembly") || base.to_lowercase().ends_with(".sldasm");
                let mut src = Value::Object(serde_json::Map::new());
                if !base.is_empty() {
                    match read_file!(&base) {
                        Some(bytes) => {
                            definitions_read += 1;
                            match SwFile::from_bytes(&base, &bytes) {
                                Ok(doc) => {
                                    let (custom, version, material, configs, feats) = file_meta(&doc);
                                    let (meta, free) = split_props(&custom);
                                    if let Some(o) = meta.as_object() {
                                        for (k, v) in o {
                                            comp_meta.insert(k.clone(), v.clone());
                                        }
                                    }
                                    if let Some(o) = free.as_object() {
                                        if !o.is_empty() {
                                            comp["properties"] = Value::Object(o.clone());
                                        }
                                    }
                                    src = source_meta(
                                        &mut rep, &short, &base, &md.configuration, &version,
                                        doc.container, material.as_deref(), &configs, &feats,
                                    );
                                    // A subassembly's structure is already in this tree: its file is
                                    // read for metadata and then dropped, so only parts hold memory.
                                    if is_asm {
                                        // Linked: one component, one Import feature reserved for the
                                        // STEP assembly of its parts, and no descent below it.
                                        let got = match (with_geometry, link_for.as_mut()) {
                                            (true, Some(lf)) => lf(&base, &bytes),
                                            _ => None,
                                        };
                                        if let Some((rel, sha)) = got {
                                            let fid = nid!();
                                            design["features"].as_array_mut().unwrap().push(json!({
                                                "id": fid, "name": short, "suppressed": false,
                                                "component": cid, "type": "import", "file": rel, "step": "",
                                            }));
                                            link_component(&mut design, cid, &rel, fid, &sha);
                                            linked_asm.insert(mid.to_string());
                                            linked_subs.push((mid.to_string(), cid, fid));
                                            subs_linked += 1;
                                        }
                                        cache.remove(&base);
                                    } else {
                                        part_files.insert(cid, (base.clone(), short.clone()));
                                    }
                                }
                                Err(e) => {
                                    cache.remove(&base);
                                    rep.item("degraded", "Referenced file unreadable", &short, &e.0, "unreadable");
                                    src = json!({"source_file": base, "configuration": md.configuration});
                                }
                            }
                        }
                        None => {
                            definitions_missing += 1;
                            src = json!({"source_file": base, "configuration": md.configuration});
                            rep.item(
                                "degraded",
                                if is_asm { "Subassembly file not found" } else { "Referenced file not found" },
                                &short,
                                "structure kept; its properties and geometry are missing (keep the part files beside the assembly)",
                                "part_missing",
                            );
                        }
                    }
                }
                src["document_type"] = json!(md.doc_type);
                if md.bbox.len() == 6 {
                    src["bounding_box_mm"] = json!(md.bbox.iter().map(|v| (v * 1000.0 * 1e6).round() / 1e6).collect::<Vec<_>>());
                }
                comp_meta.insert(METADATA_KEY.into(), src);
                comp["metadata"] = Value::Object(comp_meta);
                components.insert(cid, comp);
                cid
            }
        }};
    }

    let mut queue: std::collections::VecDeque<(String, i64, usize)> = std::collections::VecDeque::new();
    queue.push_back((tree.root.clone(), 0, 0));
    let mut expanded: std::collections::HashSet<String> = std::collections::HashSet::new();
    let mut occ_count = 0usize;
    let mut spins = 0usize;
    while let Some((mid, comp_id, depth)) = queue.pop_front() {
        spins += 1;
        if spins > MAX_QUEUE {
            rep.item("degraded", "Assembly processing stopped", name,
                     &format!("the tree exceeded {} placements to walk; stopped to prevent a loop", MAX_QUEUE),
                     "queue_capped");
            break;
        }
        if !expanded.insert(mid.clone()) {
            continue;
        }
        if depth > MAX_DEPTH {
            rep.item("degraded", "Assembly nested too deep", &mid,
                     &format!("nested deeper than {} levels; stopped there", MAX_DEPTH), "too_deep");
            continue;
        }
        let md = match tree.get(&mid) {
            Some(m) => m.clone(),
            None => continue,
        };
        for r in &md.refs {
            if !tree.has(&r.model_ref) {
                rep.item("degraded", "Instance points at a missing definition",
                         &format!("{}<{}>", r.name, r.number), &md.name, "missing_definition");
                continue;
            }
            let child_comp = component_for!(&r.model_ref, comp_id);
            let mut m = matrix(&r.transform);
            if !is_placement(&m) {
                m = orthonormalise(&m);
                if !is_placement(&m) {
                    rep.item("degraded", "Non-rigid transform", &format!("{}<{}>", r.name, r.number),
                             &md.name, "placed at origin");
                    m = IDENTITY;
                }
            }
            occ_count += 1;
            if occ_count > MAX_OCCURRENCES {
                return Err(format!("{}: too many occurrences", name));
            }
            let oid = nid!();
            design["occurrences"].as_array_mut().unwrap().push(json!({
                "id": oid, "component": child_comp, "parent": comp_id,
                "name": format!("{}:{}", r.name, r.number), "transform": matrix_json(&m), "grounded": true,
            }));
            if r.suppressed {
                rep.item("info", "Suppressed in SolidWorks", &format!("{}<{}>", r.name, r.number),
                         &md.name, "kept hidden");
            }
            // The saved tree carries one hidden/suppressed state, not a per-configuration
            // visibility table; keep those placements out with a global hidden path.
            if r.hidden || r.suppressed {
                hidden.push((comp_id, oid));
            }
            if !linked_asm.contains(&r.model_ref) {
                queue.push_back((r.model_ref.clone(), child_comp, depth + 1));
            }
        }
    }
    let used: std::collections::HashSet<i64> = design["occurrences"].as_array().unwrap().iter()
        .filter_map(|o| o["component"].as_i64()).collect();
    components.retain(|k, _| used.contains(k));
    part_files.retain(|k, _| used.contains(k));
    linked_subs.retain(|t| used.contains(&t.1));
    design["features"].as_array_mut().unwrap().retain(|f| {
        f["component"].as_i64().is_some_and(|c| used.contains(&c))
    });
    if let Some(links) = design["links"].as_object_mut() {
        links.retain(|k, _| k.parse::<i64>().is_ok_and(|c| used.contains(&c)));
    }
    design["components"] = json!(components.values().cloned().collect::<Vec<_>>());

    // SolidCraft hides by full occurrence path from the root, so one path per placement of the
    // parent component; a hidden instance inside a subassembly placed twice is hidden twice.
    let mut occ_into: HashMap<i64, Vec<(i64, i64)>> = HashMap::new();
    for o in design["occurrences"].as_array().unwrap() {
        let (oid, cid, parent) =
            (o["id"].as_i64().unwrap(), o["component"].as_i64().unwrap(), o["parent"].as_i64().unwrap());
        occ_into.entry(cid).or_default().push((oid, parent));
    }
    let mut memo: HashMap<i64, Vec<Vec<i64>>> = HashMap::new();
    memo.insert(0, vec![vec![]]);
    let mut out_hidden: Vec<Vec<i64>> = Vec::new();
    for (comp_id, oid) in &hidden {
        for p in paths_to(*comp_id, 0, &occ_into, &mut memo).iter().take(MAX_PATHS) {
            let mut q = p.clone();
            q.push(*oid);
            out_hidden.push(q);
        }
    }
    if !out_hidden.is_empty() {
        design["visibility"] = json!({"hidden_occurrences": out_hidden});
    }

    let mut stats = json!({
        "components": design["components"].as_array().unwrap().len(),
        "occurrences": design["occurrences"].as_array().unwrap().len(),
        "hidden": out_hidden.len(),
        "definitions_read": definitions_read,
        "definitions_missing": definitions_missing,
        "parts_with_geometry": 0,
        "faces_left_out": 0,
    });
    let mut config_columns: Vec<Value> = Vec::new();
    let mut config_cells: HashMap<String, Vec<String>> = top_configs.iter()
        .map(|n| (n.clone(), Vec::new())).collect();
    if with_geometry {
        let mut steps: HashMap<String, Option<String>> = HashMap::new();
        let mut left_out_total = 0i64;
        for (cid, (file, pname)) in part_files.iter() {
            let (cid, file, pname) = (*cid, file.clone(), pname.clone());
            let got = match (link_for.as_mut(), cache.get(&file).and_then(|v| v.as_ref())) {
                (Some(lf), Some(bytes)) => lf(&file, bytes),
                _ => None,
            };
            let file_name = match &got { Some((rel, _)) => rel.clone(), None => file.clone() };
            let variants = assembly_part_variants(&file, &pname, &top_configs, &child_configs, load, &mut cache,
                                                  &mut rep, &mut left_out_total);
            let fid;
            if let Some((variants, selection, states)) = variants {
                let active = selection.first().copied().unwrap_or(0);
                let mut fids = Vec::new();
                for (vi, (cname, text)) in variants.iter().enumerate() {
                    let id = nid!();
                    fids.push(id);
                    let hidden = states.first().is_some_and(|s| s == "suppressed");
                    design["features"].as_array_mut().unwrap().push(json!({
                        "id": id, "name": format!("{pname} ({cname})"), "suppressed": vi != active || hidden,
                        "component": cid, "type": "import", "file": file_name, "step": text,
                    }));
                }
                config_columns.extend(fids.iter().map(|f| json!({"suppress": f})));
                for (cname, (vi, state)) in top_configs.iter().zip(selection.iter().zip(states.iter())) {
                    config_cells.entry(cname.clone()).or_default().extend(
                        (0..fids.len()).map(|k| if k == *vi && state != "suppressed" { "false".to_string() } else { "true".to_string() }));
                }
                fid = fids[active];
            } else {
                let Some(step) = part_step(&file, &pname, load, &mut cache, &mut steps, &mut rep, &mut left_out_total)
                else {
                    continue;
                };
                fid = nid!();
                design["features"].as_array_mut().unwrap().push(json!({
                    "id": fid, "name": pname, "suppressed": false, "component": cid,
                    "type": "import", "file": file_name, "step": step,
                }));
            }
            match got {
                Some((rel, sha)) => {
                    link_component(&mut design, cid, &rel, fid, &sha);
                    parts_linked += 1;
                }
                None => stats["parts_with_geometry"] = json!(stats["parts_with_geometry"].as_i64().unwrap_or(0) + 1),
            }
        }
        // A linked subassembly's own geometry: every part it holds, placed as the tree places it,
        // combined into one STEP. The reference takes this from the subassembly's design file; the
        // top file carries the same subtree, so it is taken from here instead.
        for (mid, cid, fid) in linked_subs.iter() {
            let source = tree.models.get(mid).map(|m| m.file_path.as_str()).unwrap_or("");
            let key = crate::model::base_name(source).to_ascii_lowercase();
            let subcfg = child_configs.get(&key).cloned().unwrap_or_default();
            let short = match design["components"].as_array().unwrap().iter().find(|c| c["id"] == *cid) {
                Some(c) => c["name"].as_str().unwrap_or("").to_string(),
                None => String::new(),
            };
            // The reference in this tree names the child configuration; nothing in the file gives
            // a different one per parent configuration, so the linked solid is composed once.
            let mut leaves: Vec<Placement> = Vec::new();
            collect_leaves(&tree, mid, &IDENTITY, 0, load, &mut cache, &mut steps, &mut rep,
                           &mut left_out_total, &mut leaves, &child_configs);
            let mut variants: Vec<(String, String)> = Vec::new();
            let mut selection: Vec<Option<usize>> = Vec::new();
            let mut states: Vec<String> = Vec::new();
            let known: HashMap<String, String> = steps.iter()
                .filter_map(|(k, v)| v.clone().map(|v| (k.clone(), v))).collect();
            if leaves.is_empty() {
                rep.item("degraded", "Subassembly geometry not written", &short,
                         "its parts have no saved solid in this tree", "sub_link_step");
                selection.resize(top_configs.len(), None);
                states.resize(top_configs.len(), "normal".to_string());
            } else {
                match StepAssembly::new(&short).write(&leaves, &known) {
                    Ok(text) => {
                        variants.push((subcfg, text));
                        selection.resize(top_configs.len(), Some(0));
                        states.resize(top_configs.len(), "normal".to_string());
                    }
                    Err(e) => {
                        rep.item("degraded", "Subassembly geometry not written", &short, &e, "sub_link_step");
                        selection.resize(top_configs.len(), None);
                        states.resize(top_configs.len(), "normal".to_string());
                    }
                }
            }
            if variants.is_empty() {
                design["features"].as_array_mut().unwrap().retain(|f| f["id"] != *fid);
                design["links"].as_object_mut().unwrap().remove(&cid.to_string());
                unlinked.push((*cid, *fid));
                continue;
            }
            let active = selection.first().copied().flatten().unwrap_or(0);
            let mut fids = vec![*fid];
            if let Some(f) = design["features"].as_array_mut().unwrap().iter_mut().find(|f| f["id"] == *fid) {
                f["name"] = json!(if variants.len() > 1 { format!("{short} ({})", variants[active].0) } else { short.clone() });
                f["step"] = json!(variants[active].1);
                f["suppressed"] = json!(states.first().is_some_and(|s| s == "suppressed"));
            }
            for (cname, text) in variants.iter().skip(1) {
                let id = nid!();
                fids.push(id);
                design["features"].as_array_mut().unwrap().push(json!({
                    "id": id, "name": format!("{short} ({cname})"), "suppressed": true,
                    "component": *cid, "type": "import", "file": short, "step": text,
                }));
            }
            config_columns.extend(fids.iter().map(|f| json!({"suppress": f})));
            for (cn, (vi, state)) in top_configs.iter().zip(selection.iter().zip(states.iter())) {
                config_cells.entry(cn.clone()).or_default().extend((0..fids.len()).map(|k| {
                    if state == "suppressed" || vi.is_none() || k != vi.unwrap() { "true".to_string() } else { "false".to_string() }
                }));
            }
        }
        // A link whose Import feature did not survive is no link at all: `validate` requires a link
        // to name a feature of its own component, so both go together.
        if !unlinked.is_empty() {
            let feats: Vec<Value> = design["features"]
                .as_array()
                .unwrap()
                .iter()
                .filter(|f| !unlinked.iter().any(|(_, fid)| f["id"] == *fid))
                .cloned()
                .collect();
            design["features"] = Value::Array(feats);
            if let Some(map) = design["links"].as_object_mut() {
                for (cid, _) in &unlinked {
                    map.remove(&cid.to_string());
                }
            }
            subs_linked -= unlinked.len().min(subs_linked);
        }
        stats["faces_left_out"] = json!(left_out_total);
    } else {
        rep.item("info", "Geometry not converted", name, "components hold structure only", "no_geometry");
    }
    if subs_linked > 0 {
        stats["subassemblies_linked"] = json!(subs_linked);
    }
    if parts_linked > 0 {
        stats["parts_linked"] = json!(parts_linked);
    }
    if subs_linked > 0 || parts_linked > 0 {
        rep.item(
            "info",
            "Links name designs this import does not write",
            name,
            "each link points at a file beside this design, made by converting that part or subassembly on its own; its geometry is embedded here too, so the design opens as it stands",
            "links_unwritten",
        );
    }
    if design.get("configs").is_none() && top_configs.len() > 1 {
        // Names become real configurations; same-named part configurations add suppress columns.
        let mut rows = Vec::new();
        for cname in &top_configs {
            rows.push(json!({"id": nid!(), "name": cname,
                             "cells": config_cells.get(cname).cloned().unwrap_or_default()}));
        }
        design["configs"] = json!({"columns": config_columns, "rows": rows, "active": top_configs[0]});
    }
    design["next_id"] = json!(next_id);
    rep.details = json!({"stats": stats});
    let num = |key: &str| stats[key].as_u64().unwrap_or(0) as usize;
    rep.summary = i18n::summary_assembly(
        rep.lang,
        name,
        num("components"),
        num("occurrences"),
        num("parts_with_geometry"),
        stats.get("subassemblies_linked").and_then(Value::as_u64).unwrap_or(0) as usize,
        stats.get("parts_linked").and_then(Value::as_u64).unwrap_or(0) as usize,
    );
    stand_up_design(&mut design);
    Ok((design, rep))
}

/// The `links` entry a component carries: the design it stands for, the Import feature that places
/// its bodies, and the hash of the file behind the link. Port of
/// `design.setdefault("links", {})[str(cid)] = {...}`.
fn link_component(design: &mut Value, cid: i64, path: &str, feature: i64, sha: &str) {
    if design.get("links").is_none() {
        design["links"] = json!({});
    }
    design["links"][cid.to_string()] = json!({"path": path, "feature": feature, "file_sha256": sha});
}

/// A part's saved solid as STEP text, converted once per file. Port of the geometry loop's body,
/// memoized because a linked subassembly needs the solid of every part inside it, including the
/// parts that have no component of their own in this design.
fn part_step(
    file: &str,
    pname: &str,
    load: &mut dyn FnMut(&str) -> Option<Vec<u8>>,
    cache: &mut HashMap<String, Option<Vec<u8>>>,
    steps: &mut HashMap<String, Option<String>>,
    rep: &mut Report,
    left_out: &mut i64,
) -> Option<String> {
    if let Some(hit) = steps.get(file) {
        return hit.clone();
    }
    let bytes = match cache.get(file) {
        Some(found) => found.clone(),
        None => {
            let got = load(file);
            cache.insert(file.to_string(), got.clone());
            got
        }
    };
    let got = bytes.and_then(|bytes| {
        let sw = match SwFile::from_bytes(file, &bytes) {
            Ok(s) => s,
            Err(e) => {
                rep.item("degraded", "Referenced file unreadable", pname, &e.0, "geometry_unreadable");
                return None;
            }
        };
        let (step, warnings, out) = crate::step::part_to_step(&sw, pname);
        for w in warnings.iter().filter(|w| !w.starts_with("face ")) {
            rep.item("info", "Notes from reading the geometry", pname, w, "geometry");
        }
        if out > 0 {
            rep.item(
                "degraded",
                "Faces left out of the solid",
                pname,
                &format!("{out} faces left out; the body will be open"),
                "faces_left_out",
            );
            *left_out += out as i64;
        }
        step
    });
    steps.insert(file.to_string(), got.clone());
    got
}

/// The configuration named on the placed reference selects the part's solid; a same-named
/// configuration is the fallback. Ports `assembly_part_variants`.
#[allow(clippy::too_many_arguments)]
fn assembly_part_variants(
    file: &str,
    pname: &str,
    top_configs: &[String],
    child_configs: &HashMap<String, String>,
    load: &mut dyn FnMut(&str) -> Option<Vec<u8>>,
    cache: &mut HashMap<String, Option<Vec<u8>>>,
    rep: &mut Report,
    left_out: &mut i64,
) -> Option<(Vec<(String, String)>, Vec<usize>, Vec<String>)> {
    if top_configs.len() < 2 {
        return None;
    }
    let bytes = match cache.get(file) {
        Some(found) => found.clone(),
        None => {
            let got = load(file);
            cache.insert(file.to_string(), got.clone());
            got
        }
    }?;
    let sw = SwFile::from_bytes(file, &bytes).ok()?;
    let keywords = sw.xml(KEYWORDS_STREAM).unwrap_or_default();
    let (_, names, _) = crate::model::parse_keywords(&keywords);
    let ids = crate::model::parse_config_ids(&keywords);
    let mut texts: Vec<(String, String)> = Vec::new();
    for (name, idx) in names.iter().zip(ids.iter()) {
        let (step, warnings, out) = part_to_step_config(&sw, pname, Some(*idx));
        for w in warnings.iter().filter(|w| !w.starts_with("face ")) {
            rep.item("info", "Notes from reading the geometry", pname, w, "geometry");
        }
        if out > 0 {
            rep.item("degraded", "Faces left out of the solid", pname,
                     &format!("{out} faces left out; the body will be open"), "faces_left_out");
            *left_out += out as i64;
        }
        if let Some(t) = step {
            texts.push((name.clone(), t));
        }
    }
    if texts.is_empty() {
        return None;
    }
    let key = file.rsplit(['\\', '/']).next().unwrap_or(file).to_ascii_lowercase();
    let mut variants: Vec<(String, String)> = Vec::new();
    let mut seen: HashMap<String, usize> = HashMap::new();
    let mut states: Vec<String> = Vec::new();
    let selection: Vec<usize> = top_configs.iter().map(|cn| {
        let wanted = child_configs.get(&key).map(|s| s.as_str())
            .filter(|w| !w.is_empty())
            .unwrap_or_else(|| if texts.iter().any(|(n, _)| n == cn) { cn } else { "" });
        states.push("normal".to_string());
        let chosen = texts.iter().find(|(n, _)| n == wanted)
            .or_else(|| texts.iter().find(|(n, _)| n == &names[0]))
            .unwrap_or(&texts[0]);
        let vi = if let Some(&vi) = seen.get(&chosen.1) {
            vi
        } else {
            let vi = variants.len();
            seen.insert(chosen.1.clone(), vi);
            variants.push(chosen.clone());
            vi
        };
        vi
    }).collect();
    let switching = variants.len() > 1 || states.iter().any(|s| s == "suppressed");
    switching.then_some((variants, selection, states))
}

/// A part's solid under one named configuration, for composing a linked subassembly from the
/// configuration named on its instance. Port of `step_for_config` in `solidcraft.py`.
fn part_step_named(
    file: &str,
    pname: &str,
    cname: &str,
    load: &mut dyn FnMut(&str) -> Option<Vec<u8>>,
    cache: &mut HashMap<String, Option<Vec<u8>>>,
    steps: &mut HashMap<String, Option<String>>,
    rep: &mut Report,
    left_out: &mut i64,
) -> Option<String> {
    let bytes = match cache.get(file) {
        Some(found) => found.clone(),
        None => {
            let got = load(file);
            cache.insert(file.to_string(), got.clone());
            got
        }
    }?;
    let sw = SwFile::from_bytes(file, &bytes).ok()?;
    let keywords = sw.xml(KEYWORDS_STREAM).unwrap_or_default();
    let (_, names, _) = crate::model::parse_keywords(&keywords);
    let ids = crate::model::parse_config_ids(&keywords);
    let idx = names.iter().position(|n| n == cname).and_then(|i| ids.get(i).copied());
    let (mut step, warnings, out) = part_to_step_config(&sw, pname, idx);
    if step.is_none() {
        // SolidWorks can use a configuration with no saved solid of its own. An "装配"
        // configuration is normally mirrored by a "图纸" one of the same design; prefer that
        // before the first solid so the moving contact takes the pose the owner confirmed.
        let twin = cname.strip_suffix("装配").map(|s| format!("{s}图纸"));
        let fallback_idx = twin.as_ref().and_then(|t| names.iter().position(|n| n == t))
            .and_then(|i| ids.get(i).copied())
            .or_else(|| ids.first().copied().filter(|f| idx != Some(*f)));
        if let Some(fallback) = fallback_idx {
            step = part_to_step_config(&sw, pname, Some(fallback)).0;
            let label = names.iter().zip(&ids).find(|(_, id)| **id == fallback)
                .map(|(n, _)| n.as_str()).unwrap_or("first");
            rep.item("degraded", "No saved solid for configuration", pname,
                     &format!("{cname}: using {label}"), "config_no_solid");
        }
    }
    for w in warnings.iter().filter(|w| !w.starts_with("face ")) {
        rep.item("info", "Notes from reading the geometry", pname, w, "geometry");
    }
    if out > 0 {
        rep.item("degraded", "Faces left out of the solid", pname,
                 &format!("{out} faces left out; the body will be open"), "faces_left_out");
        *left_out += out as i64;
    }
    steps.insert(file.to_string(), step.clone());
    step
}

/// Every part placement inside a definition, in that definition's own frame, with the hidden and
/// suppressed instances left out. Port of `stepasm.leaf_placements`: the reference walks the design
/// it wrote for the subassembly, this walks the subtree the top file carries, in the same order
/// (a component's own parts as it is reached, then what it contains).
#[allow(clippy::too_many_arguments)]
fn collect_leaves(
    tree: &crate::model::Tree,
    mid: &str,
    m: &Mat,
    depth: usize,
    load: &mut dyn FnMut(&str) -> Option<Vec<u8>>,
    cache: &mut HashMap<String, Option<Vec<u8>>>,
    steps: &mut HashMap<String, Option<String>>,
    rep: &mut Report,
    left_out: &mut i64,
    out: &mut Vec<Placement>,
    child_configs: &HashMap<String, String>,
) {
    let md = match tree.get(mid) {
        Some(x) => x.clone(),
        None => return,
    };
    if depth > MAX_DEPTH || out.len() >= MAX_OCCURRENCES {
        rep.item(
            "degraded",
            "Subassembly too large to place",
            &md.name,
            &format!("stopped after {} levels and {} placements", MAX_DEPTH, out.len()),
            "sub_link_capped",
        );
        return;
    }
    for r in &md.refs {
        if !tree.has(&r.model_ref) {
            continue;
        }
        let child = match tree.get(&r.model_ref) {
            Some(x) => x,
            None => continue,
        };
        let base = crate::model::base_name(&child.file_path).to_string();
        // The tree holds the state the document saved. There is no per-configuration visibility
        // table in the file to override it with.
        if r.hidden || r.suppressed {
            continue;
        }
        let mut placed = matrix(&r.transform);
        if !is_placement(&placed) {
            placed = orthonormalise(&placed);
            if !is_placement(&placed) {
                placed = IDENTITY;
            }
        }
        let at = mat_mul(m, &placed);
        let is_asm = child.doc_type.eq_ignore_ascii_case("Assembly") || base.to_lowercase().ends_with(".sldasm");
        if is_asm {
            collect_leaves(tree, &r.model_ref, &at, depth + 1, load, cache, steps, rep, left_out, out, child_configs);
            continue;
        }
        let short = if child.file_path.is_empty() {
            child.name.clone()
        } else {
            crate::model::document_name(&child.file_path)
        };
        let wanted = child_configs.get(&base.to_ascii_lowercase()).map(|s| s.as_str()).unwrap_or("");
        let got = if wanted.is_empty() {
            part_step(&base, &short, load, cache, steps, rep, left_out)
        } else {
            part_step_named(&base, &short, wanted, load, cache, steps, rep, left_out)
        };
        if got.is_some() {
            // named as the reference names it: by the document, not by the instance, so the same
            // part reads the same wherever it is placed
            out.push(Placement { name: short, key: base, mat: at });
        }
    }
}

/// Every path from the root to an occurrence of component `c`, as lists of occurrence ids.
/// Port of the `paths_to` closure in `solidcraft.convert`: `occ_into` maps a component to its own
/// placements `(occurrence id, component it sits in)`, so a path is built by walking up to the
/// parent component and appending the placement. Memoized on the component, capped in depth by
/// `MAX_DEPTH` and in width by `MAX_PATHS`, which is also what stops a component that contains
/// itself.
fn paths_to(
    c: i64,
    depth: usize,
    occ_into: &HashMap<i64, Vec<(i64, i64)>>,
    memo: &mut HashMap<i64, Vec<Vec<i64>>>,
) -> Vec<Vec<i64>> {
    if let Some(hit) = memo.get(&c) {
        return hit.clone();
    }
    let mut out: Vec<Vec<i64>> = Vec::new();
    if depth <= MAX_DEPTH {
        for (oid, parent) in occ_into.get(&c).map(|v| v.as_slice()).unwrap_or(&[]) {
            for mut p in paths_to(*parent, depth + 1, occ_into, memo) {
                if out.len() >= MAX_PATHS {
                    break;
                }
                p.push(*oid);
                out.push(p);
            }
        }
    }
    memo.insert(c, out.clone());
    out
}


#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn matrix_lays_out_columns_and_moves_metres_to_mm() {
        let t: Vec<f64> = (1..=16).map(|v| v as f64).collect();
        let m = matrix(&t);
        // The stored order is four groups of four: X, Y, Z, translation. The fourth of each
        // rotation column is not the caller's to keep, and the translation arrives in mm.
        assert_eq!(m, [[1.0, 2.0, 3.0, 0.0], [5.0, 6.0, 7.0, 0.0], [9.0, 10.0, 11.0, 0.0],
                       [13_000.0, 14_000.0, 15_000.0, 1.0]]);
        assert_eq!(matrix(&[]), IDENTITY, "no numbers is no placement");
        assert_eq!(matrix(&[1.0; 15]), IDENTITY, "15 numbers is not a matrix");
    }

    #[test]
    fn stand_up_turns_solidworks_y_up_into_solidcraft_z_up() {
        let up = stand_up(&IDENTITY);
        assert_eq!(up, Y_UP_TO_Z_UP, "the identity turns +90 degrees about X");
        assert!(is_placement(&up));
        // A placement in SolidWorks' frame: translation 5 mm along Y.
        let mut m = IDENTITY;
        m[3] = [0.0, 5.0, 0.0, 1.0];
        let up = stand_up(&m);
        assert!(is_placement(&up));
        // (0, 5, 0) becomes (0, 0, 5): SolidWorks' Y is SolidCraft's Z.
        assert_eq!(up[3], [0.0, 0.0, 5.0, 1.0]);
        // A point along SolidWorks' Z (-2) lands on SolidCraft's Y (+2).
        let mut mz = IDENTITY;
        mz[3] = [0.0, 0.0, -2.0, 1.0];
        assert_eq!(stand_up(&mz)[3], [0.0, 2.0, 0.0, 1.0]);
        // Composing a placement keeps its own rotation: X stays X, Y turns into Z.
        let turned = [[0.0, 1.0, 0.0, 0.0], [-1.0, 0.0, 0.0, 0.0], [0.0, 0.0, 1.0, 0.0], [1.0, 2.0, 3.0, 1.0]];
        let up = stand_up(&turned);
        assert!(is_placement(&up));
        // column 0 (image of local X) is turned: (0, 1, 0) -> (0, 0, 1)
        assert_eq!(up[0][..3], [0.0, 0.0, 1.0]);
        // column 1 (image of local Y) is turned: (-1, 0, 0) -> (-1, 0, 0)
        assert_eq!(up[1][..3], [-1.0, 0.0, 0.0]);
        // translation (1, 2, 3) -> (1, -3, 2)
        assert_eq!(up[3], [1.0, -3.0, 2.0, 1.0]);
    }

    #[test]
    fn stand_up_design_turns_only_root_occurrences() {
        let nested = [[1.0, 0.0, 0.0, 0.0], [0.0, 1.0, 0.0, 0.0], [0.0, 0.0, 1.0, 0.0], [7.0, 0.0, 0.0, 1.0]];
        let mut d = json!({
            "occurrences": [
                {"id": 2, "component": 1, "parent": 0, "name": "A:1", "transform": matrix_json(&IDENTITY)},
                {"id": 3, "component": 2, "parent": 1, "name": "B:1", "transform": matrix_json(&nested)},
            ]
        });
        stand_up_design(&mut d);
        assert_eq!(d["occurrences"][0]["transform"], matrix_json(&Y_UP_TO_Z_UP));
        assert_eq!(d["occurrences"][1]["transform"], matrix_json(&nested), "a nested placement is relative");
        let mut no_occs = json!({"features": []});
        stand_up_design(&mut no_occs);
        assert_eq!(no_occs, json!({"features": []}));
    }

    #[test]
    fn stand_up_evaluated_wraps_a_feature_only_candidate_in_a_turned_occurrence() {
        let mut d = json!({"name": "Part", "features": [{"id": 1, "type": "sketch"}, {"id": 2, "type": "extrude"}]});
        stand_up_evaluated(&mut d);
        assert_eq!(d["occurrences"][0]["parent"], 0);
        assert_eq!(d["occurrences"][0]["transform"], matrix_json(&Y_UP_TO_Z_UP));
        assert_eq!(d["components"][0]["id"], 1);
        assert!(d["features"].as_array().unwrap().iter().all(|f| f["component"] == 1));
        // a design that already has root occurrences only turns them
        let mut full = json!({"occurrences": [{"id": 2, "component": 1, "parent": 0, "transform": matrix_json(&IDENTITY)}]});
        stand_up_evaluated(&mut full);
        assert_eq!(full["occurrences"][0]["transform"], matrix_json(&Y_UP_TO_Z_UP));
        assert!(full.get("components").is_none());
    }

    #[test]
    fn placement_needs_a_rigid_right_handed_frame() {
        assert!(is_placement(&IDENTITY));
        let mut scaled = IDENTITY;
        scaled[0][0] = 2.0;
        assert!(!is_placement(&scaled), "a scaled rotation is not a placement");
        let mut mirrored = IDENTITY;
        mirrored[2][2] = -1.0;
        assert!(!is_placement(&mirrored), "a mirror is left-handed");
        let mut nan = IDENTITY;
        nan[1][1] = f64::NAN;
        assert!(!is_placement(&nan));
        let mut far = IDENTITY;
        far[3][0] = 1e12;
        assert!(!is_placement(&far), "a translation beyond 1e9 mm is a bad record");
        // A 90 degree turn about Z is rigid and right-handed.
        let turned = [[0.0, 1.0, 0.0, 0.0], [-1.0, 0.0, 0.0, 0.0], [0.0, 0.0, 1.0, 0.0], [1.0, 2.0, 3.0, 1.0]];
        assert!(is_placement(&turned));
    }

    #[test]
    fn orthonormalise_repairs_a_noisy_rotation_and_keeps_the_translation() {
        // The noise SolidWorks saves: unit axes a few e-7 off, and a Z that is not quite square.
        // Off by 1e-4: outside the 1e-6 the reference allows, inside what a repair converges on.
        let noisy = [
            [1.0001, 0.0002, 0.0, 0.0],
            [-0.0003, 1.0002, 0.0, 0.0],
            [0.0, 0.0, 0.9999, 0.0],
            [10.0, -20.0, 30.0, 1.0],
        ];
        assert!(!is_placement(&noisy), "as stored it fails the unit-length test");
        let m = orthonormalise(&noisy);
        assert!(is_placement(&m), "re-orthonormalised it is a placement");
        assert!((m[0][0] * m[0][0] + m[0][1] * m[0][1] + m[0][2] * m[0][2] - 1.0).abs() < 1e-12);
        assert_eq!(m[3], noisy[3], "the translation is left alone");
        assert_eq!(orthonormalise(&[[0.0; 4]; 4])[0], [0.0, 0.0, 0.0, 0.0], "a zero axis stays zero");
    }

    #[test]
    fn a_tree_too_big_for_the_value_budget_is_cut_from_the_tail() {
        // 400 features with names long enough to pass 60 KiB, so the cut has to happen.
        let feats: Vec<crate::model::Feature> = (0..400)
            .map(|i| crate::model::Feature {
                id: i,
                name: "a-fairly-long-feature-name".repeat(3),
                kind: "Feature".into(),
                ftype: "Extrusion".into(),
                consumes: vec![1, 2],
                dimensions: vec![("D1".into(), "0.00123456789".into())],
            })
            .collect();
        let mut rep = Report::default();
        let meta = source_meta(&mut rep, "Part A", "part.SLDPRT", "Default", "14000", "v2015", None, &[], &feats);
        let kept = meta["features"].as_array().unwrap().len();
        assert!(kept < 400, "the tail is dropped, not each entry's detail: {kept} of 400 kept");
        assert!(serde_json::to_string(&meta["features"]).unwrap().len() <= MAX_VALUE_BYTES);
        assert!(rep.items.iter().any(|(_, t, ..)| t == "Feature tree truncated"));
        // A small tree is written whole, with its material and configurations, and warns for nothing.
        let mut rep = Report::default();
        let small = source_meta(
            &mut rep, "Part B", "p.SLDPRT", "", "", "",
            Some("steel"), &["Default".to_string()], &feats[..3],
        );
        assert_eq!(small["features"].as_array().unwrap().len(), 3);
        assert_eq!(small["material"], json!("steel"));
        assert_eq!(small["configurations"], json!(["Default"]));
        assert!(!rep.items.iter().any(|(_, t, ..)| t == "Feature tree truncated"));
    }

    #[test]
    fn split_props_sorts_well_known_from_free() {
        let c = |k: &str, v: &str| (k.to_string(), v.to_string());
        let (meta, free) = split_props(&[
            c("Description", "  coil former "),
            c("PART NUMBER", "\"HAA-01.02\""),
            c("Rev", "C"),
            c("Drawn By", "—"),
            c("Company", "ACME"),
            c("Weight", "0.009<$5$0.0086$>"),
            c("材料", "PA66-GF30"),
            c("Blank", "   "),
            c("Part Number", "second one loses the key"),
        ]);
        assert_eq!(
            meta,
            json!({"description": "coil former", "part_number": "HAA-01.02", "revision": "C",
                   "author": "—", "organization": "ACME"})
        );
        // A second property under a name already taken as well-known stays a free property, and
        // an empty value is dropped rather than written.
        let f = free.as_object().unwrap();
        assert_eq!(f["Weight"], json!("0.009<$5$0.0086$>"));
        assert_eq!(f["材料"], json!("PA66-GF30"));
        assert_eq!(f["Part Number"], json!("second one loses the key"));
        assert!(!f.contains_key("Blank"), "empty values are not properties");
        assert_eq!(f.len(), 3);
    }

    #[test]
    fn a_long_value_is_cut_at_a_character_edge() {
        let long = "閥".repeat(3000); // three bytes each, so 4096 bytes cuts mid-character
        let (meta, _) = split_props(&[("Description".to_string(), long.clone())]);
        let kept = meta["description"].as_str().unwrap();
        assert_eq!(kept.len(), 4095, "1365 whole characters fit in the 4096-byte budget");
        assert!(long.starts_with(kept));
    }

    #[test]
    fn mirror_and_pattern_feature_references_follow_the_renumbering() {
        let built = json!({"features": [
            {"id": 1, "name": "Sketch1", "type": "sketch"},
            {"id": 2, "name": "Boss-Extrude1", "type": "extrude", "sketch": 1},
            {"id": 3, "name": "Mirror1", "type": "mirror", "features": [2]},
            {"id": 4, "name": "FIX_1", "type": "pattern", "features": [2, 3]},
            {"id": 5, "name": "Chamfer1", "type": "chamfer",
             "edge_names": ["F2:top@F4.1|F2:side:l1@F3.2"]},
        ]});
        let out = renumbered_features(&built, 4);
        assert_eq!(out[1]["sketch"], json!(4));
        assert_eq!(out[2]["features"], json!([5]));
        assert_eq!(out[3]["features"], json!([5, 6]));
        assert_eq!(out[4]["edge_names"], json!(["F5:top@F7.1|F5:side:l1@F6.2"]));
    }
}
