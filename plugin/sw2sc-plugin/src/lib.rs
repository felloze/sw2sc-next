//! The SolidCraft importer: a SolidWorks part (`.sldprt`) in, a SolidCraft design out, with its
//! feature tree where the tree rebuilds to the part's own solid.
//!
//! The converter is `sw2sc-core`; this crate gives it SolidCraft through the importer world:
//! the file through `source`, the result through `design`, and the rebuild check through
//! `evaluate` (the staged design measured in a private session, as `solidcraft-cli eval` does).

wit_bindgen::generate!({ path: "wit", world: "importer-plugin" });

use craft::plugin::types::{FieldFailure, PluginError};
use craft::plugin::{clock, control, design, evaluate, log, source};
use exports::craft::plugin::importer::Guest;
use serde_json::{json, Value};
use sw2sc_core::convert::{convert_assembly_with_lang, convert_part_with_lang, stand_up_evaluated};
use sw2sc_core::i18n::Lang;
use sw2sc_core::swfile::{self, SwFile};
use sw2sc_core::verify::{check_shape_by_faces, eval_from, Eval, Evaluator};

const CHUNK: usize = 1 << 20;
/// How many referenced files one probe run asks the host for.
const PROBE_CAP: usize = 400;
/// How many of them it reads right through, to price the chunked read in host calls and bytes.
const READ_CAP: usize = 12;
const TREE_STREAM: &str = sw2sc_core::model::TREE_STREAM;
/// The largest part this plugin will hold in memory at once. The guest asks for 1 GiB and the
/// assembly's own file is already in it; beyond this a part is reported as missing geometry
/// rather than taking the whole run down.
const MAX_SIBLING: usize = 192 << 20;

/// Explicit `zh`/`en` from the dialog options; `auto` (or an unknown value) returns None.
fn chosen_lang(opts: &Value) -> Option<Lang> {
    opts.get("language").and_then(Value::as_str).and_then(Lang::parse)
}

/// The `auto` setting follows the opened document's language: SolidCraft's plugin sandbox exposes
/// neither the host nor the system locale, so the document SolidWorks saved (Chinese feature and
/// configuration names for a Chinese UI) is the only locale hint the importer can read.
fn resolve_lang(opts: &Value, sw: &SwFile) -> Lang {
    chosen_lang(opts).unwrap_or_else(|| Lang::from_document(sw))
}

struct HostEvaluator {
    /// `clock::now()` when the import started (the host clock is in seconds).
    start_s: u64,
    /// Evaluations so far: a second each at least, so the time budget runs out even where the
    /// clock reads 0 (a plugin whose clock permission wasn't granted).
    evals: std::cell::Cell<u64>,
    shape_failure: Option<&'static str>,
    /// Language for progress messages and the report.
    lang: Lang,
    /// Evaluations, faces and edges already asked for, by the design's content: the search asks
    /// for the same design again (a prefix's numbers, the reference's faces for the acceptance
    /// check), and each host call stages and rebuilds it.
    eval_cache: std::collections::HashMap<u64, Option<Eval>>,
    faces_cache: std::collections::HashMap<u64, Option<Value>>,
    edges_cache: std::collections::HashMap<u64, Option<Value>>,
}

fn design_key(d: &Value) -> u64 {
    use std::hash::{Hash, Hasher};
    let mut h = std::collections::hash_map::DefaultHasher::new();
    if let Ok(b) = serde_json::to_vec(d) {
        b.hash(&mut h);
    }
    h.finish()
}

impl HostEvaluator {
    /// Stage a design and run commands on it, one reply per command (None for a failed one).
    fn run(&mut self, d: &Value, commands: &[(&str, Value)]) -> Option<Vec<Value>> {
        self.evals.set(self.evals.get() + 1);
        let n = self.evals.get();
        if n % 5 == 1 {
            // the search can take a minute: say what it's doing (its budget is 60 s)
            let f = (self.now() / sw2sc_core::verify::TIME_BUDGET).min(1.0) as f32;
            let msg = if self.lang.is_zh() {
                format!("正在重建特征树：已尝试 {n} 个设计")
            } else {
                format!("Rebuilding the feature tree: {n} designs tried")
            };
            control::progress(0.15 + 0.8 * f, &msg);
        }
        evaluate::reset();
        let mut staged = d.clone();
        stand_up_evaluated(&mut staged);
        let bytes = serde_json::to_vec(&staged).ok()?;
        for chunk in bytes.chunks(CHUNK) {
            evaluate::stage(chunk).ok()?;
        }
        let mut out = Vec::new();
        for (cmd, args) in commands {
            let reply = evaluate::run(cmd, &args.to_string()).ok()?;
            let v: Value = serde_json::from_str(&reply).ok()?;
            if v.get("error").is_some_and(|e| !e.is_null()) && v.as_object().is_some_and(|o| o.len() == 1) {
                return None;
            }
            out.push(v);
        }
        Some(out)
    }

    fn per_body(&mut self, d: &Value, what: &str) -> Option<Value> {
        let r = self.run(d, &[("inspect.measure", json!({}))])?;
        let names: Vec<String> = r[0]["bodies"].as_array()?.iter().filter_map(|b| b["name"].as_str().map(String::from)).collect();
        if names.is_empty() {
            return None;
        }
        let cmds: Vec<(&str, Value)> = names.iter().map(|n| (if what == "edges" { "model.edges" } else { "model.faces" }, json!({"body": n}))).collect();
        // (the design is staged already: a run after staging uses it; staging again would reset)
        let mut all = Vec::new();
        for (cmd, args) in cmds {
            let reply = evaluate::run(cmd, &args.to_string()).ok()?;
            let v: Value = serde_json::from_str(&reply).ok()?;
            all.extend(v[what].as_array().cloned().unwrap_or_default());
        }
        Some(Value::Array(all))
    }
}

/// A point or direction from the host's Z-up staging frame back into SolidWorks' Y-up frame:
/// (X, Y, Z) -> (X, Z, -Y).
fn unrotate_vec(v: &mut Value) {
    let Some(a) = v.as_array_mut() else { return };
    if a.len() < 3 {
        return;
    }
    let (Some(x), Some(y), Some(z)) = (a[0].as_f64(), a[1].as_f64(), a[2].as_f64()) else { return };
    a[0] = json!(x);
    a[1] = json!(z);
    a[2] = json!(-y);
}

/// Turn the coordinates the host reports for a staged (stood-up) design back into the
/// SolidWorks frame the search and the feature records use.
fn unrotate_fields(v: &mut Value, keys: &[&str]) {
    match v {
        Value::Array(a) => {
            for x in a.iter_mut() {
                unrotate_fields(x, keys);
            }
        }
        Value::Object(o) => {
            for (k, val) in o.iter_mut() {
                if keys.contains(&k.as_str()) {
                    unrotate_vec(val);
                } else {
                    unrotate_fields(val, keys);
                }
            }
        }
        _ => {}
    }
}

fn sw_eval(mut e: Eval) -> Eval {
    if let (Some(lo), Some(hi)) = (e.lo, e.hi) {
        e.lo = Some([lo[0], lo[2], -hi[1]]);
        e.hi = Some([hi[0], hi[2], -lo[1]]);
    }
    if let Some(c) = e.com {
        e.com = Some([c[0], c[2], -c[1]]);
    }
    e
}

impl Evaluator for HostEvaluator {
    fn evaluate(&mut self, d: &Value) -> Option<Eval> {
        let key = design_key(d);
        if let Some(r) = self.eval_cache.get(&key) {
            return r.clone();
        }
        let r = self.run(d, &[("inspect.measure", json!({})), ("document.inspect", json!({}))]).map(|r| {
            let merged = json!({"bodies": r[0]["bodies"], "total": r[0]["total"], "timeline": r[1]["timeline"]});
            sw_eval(eval_from(&merged))
        });
        self.eval_cache.insert(key, r.clone());
        r
    }

    fn edges(&mut self, d: &Value) -> Option<Value> {
        let key = design_key(d);
        if let Some(r) = self.edges_cache.get(&key) {
            return r.clone();
        }
        let r = self.per_body(d, "edges").map(|mut v| {
            unrotate_fields(&mut v, &["start", "end", "mid"]);
            v
        });
        self.edges_cache.insert(key, r.clone());
        r
    }

    fn faces(&mut self, d: &Value) -> Option<Value> {
        let key = design_key(d);
        if let Some(r) = self.faces_cache.get(&key) {
            return r.clone();
        }
        let r = self.per_body(d, "faces").map(|mut v| {
            unrotate_fields(&mut v, &["centroid", "point", "plane_normal", "origin", "axis", "center", "apex"]);
            v
        });
        self.faces_cache.insert(key, r.clone());
        r
    }

    fn difference_volume(&mut self, _target: &Value, _tool: &Value) -> Option<f64> {
        None
    }

    fn shape_matches(&mut self, reference: &Value, candidate: &Value) -> bool {
        // The host permits read-only inspection only, not insertion or boolean commands.
        let result = check_shape_by_faces(self, reference, candidate);
        self.shape_failure = result.err();
        result.is_ok()
    }

    fn now(&self) -> f64 {
        if control::cancelled() {
            return f64::INFINITY; // the user cancelled: the search's time is up
        }
        // `clock::now()` is Unix seconds, not milliseconds: dividing by 1000 made the elapsed
        // time read 0 and the max() below counted every host call as a second, timing the
        // search out after about 60 evaluations (~10 s) instead of the 60 s budget.
        let elapsed = clock::now().saturating_sub(self.start_s) as f64;
        if elapsed > 0.0 { elapsed } else { self.evals.get() as f64 }
    }
}

fn invalid(field: &str, reason: impl ToString) -> PluginError {
    PluginError::InvalidInput(FieldFailure { field: field.into(), reason: reason.to_string() })
}

/// An assembly: named `.sldasm`, or a file holding assembly streams without the feature stream a
/// part has.
fn is_assembly(name: &str, sw: &SwFile) -> bool {
    if name.rsplit('.').next().is_some_and(|e| e.eq_ignore_ascii_case("sldasm")) {
        return true;
    }
    sw.streams.keys().any(|k| k.contains("Assembly")) && !sw.streams.contains_key(sw2sc_core::features::STREAM)
}

/// Non-overlapping hits of `needle` in `hay`.
fn count_all(hay: &str, needle: &str) -> usize {
    let (h, n) = (hay.as_bytes(), needle.as_bytes());
    let mut at = 0;
    let mut hits = 0;
    while let Some(i) = swfile::find(h, n, at) {
        hits += 1;
        at = i + n.len();
    }
    hits
}

/// The `swPath` attributes of the tree's `swFile` elements, in document order. These are absolute
/// paths on the machine that saved the assembly, so only their file names are usable.
fn sw_file_paths(xml: &str) -> Vec<String> {
    let needle = b"swPath=\"";
    let bytes = xml.as_bytes();
    let mut out = Vec::new();
    let mut at = 0;
    while let Some(i) = swfile::find(bytes, needle, at) {
        let rest = &xml[i + needle.len()..];
        let end = rest.find('"').unwrap_or(0);
        if end > 0 {
            out.push(rest[..end].to_string());
        }
        at = i + needle.len() + end + 1;
    }
    out
}

fn base_name(path: &str) -> &str {
    path.rsplit(['/', '\\']).next().unwrap_or(path)
}

/// The first step of assembly support: what the host lets an importer reach beside the assembly.
///
/// Nothing converts yet. The numbers below decide the shape of the work — whether the referenced
/// parts are reachable at all, and how many an assembly names that its own folder does not hold —
/// so the run ends in `unsupported` rather than handing over a half-made design.
fn probe_assembly(sw: &SwFile, outside_too: bool, lang: Lang) -> PluginError {
    let Some(xml) = sw.xml(TREE_STREAM) else {
        let msg = if lang.is_zh() {
            format!("此装配中没有 {TREE_STREAM} 流")
        } else {
            format!("no {TREE_STREAM} stream in this assembly")
        };
        return PluginError::Unsupported(msg);
    };
    let models = count_all(&xml, "<swModel");
    let references = count_all(&xml, "<swReference");
    let parts = count_all(&xml, "swDocType=\"Part\"");
    let subassemblies = count_all(&xml, "swDocType=\"Assembly\"");
    let mut names: Vec<String> = Vec::new();
    for p in sw_file_paths(&xml) {
        let n = base_name(&p).to_string();
        if !n.is_empty() && !names.iter().any(|q| q.eq_ignore_ascii_case(&n)) {
            names.push(n);
        }
    }
    let named = names.len();
    if lang.is_zh() {
        log::log(
            log::Level::Info,
            &format!("assembly probe: {models} 个模型（{parts} 个零件，{subassemblies} 个装配），{references} 个引用，{named} 个命名文件"),
        );
    } else {
        log::log(
            log::Level::Info,
            &format!("assembly probe: {models} models ({parts} parts, {subassemblies} assemblies), {references} references, {named} files named"),
        );
    }
    control::progress(0.6, lang.pick("Asking the host for the files beside the assembly", "正在向宿主请求装配旁的文件"));
    let mut found = 0;
    let mut resolved = 0;
    let mut missing = 0;
    let mut refused = 0;
    let mut read_calls = 0;
    let mut read_kib = 0;
    let mut first_refusal = String::new();
    for (i, n) in names.iter().take(PROBE_CAP).enumerate() {
        match source::size(n) {
            Ok(Some(_)) => found += 1,
            Ok(None) => missing += 1,
            Err(e) => {
                refused += 1;
                if first_refusal.is_empty() {
                    first_refusal = format!("size({n}): {e:?}");
                }
                continue;
            }
        }
        if matches!(source::resolve(n), Ok(Some(_))) {
            resolved += 1;
        }
        // Read the first few right through: this is what opening every part costs, per 1 MiB call.
        if i < READ_CAP {
            let mut at = 0u64;
            while let Ok(b) = source::read(n, at, CHUNK as u32) {
                if b.is_empty() {
                    break;
                }
                read_calls += 1;
                read_kib += b.len() / 1024;
                at += b.len() as u64;
            }
        }
    }
    let asked = found + missing + refused;
    // The host's own boundary, checked only when asked: a refused path ends the whole import, so
    // the guest cannot catch it. `tests/outside_folder.json` expects that refusal instead.
    let outside = match outside_too {
        false => lang.pick("not asked", "未请求").to_string(),
        true => match source::size("../outside.sldprt") {
            Ok(_) => lang.pick("accepted", "已接受").to_string(),
            Err(e) => format!("{}: {e:?}", lang.pick("refused", "已拒绝")),
        },
    };
    let shown = first_refusal.chars().take(160).collect::<String>();
    let text = if lang.is_zh() {
        format!(
            "assembly probe: {models} 个模型，{references} 个引用，{named} 个命名文件，\
             向宿主询问 {asked} 个：找到 {found}，已解析 {resolved}，缺失 {missing}，\
             被拒绝 {refused}；{read_calls} 次读取共 {read_kib} KiB。目录之外：{outside}。{shown}"
        )
    } else {
        format!(
            "assembly probe: {models} models, {references} references, {named} files named, \
             {asked} asked the host for: {found} found, {resolved} resolved, {missing} missing, \
             {refused} refused; {read_calls} read calls moved {read_kib} KiB. outside the folder: {outside}. {shown}"
        )
    };
    log::log(log::Level::Info, &text);
    PluginError::Unsupported(text)
}

struct Importer;

/// A referenced file beside the assembly, read in 1 MiB chunks. None when the folder does not hold
/// it, or holds it under another spelling of the name.
///
/// `resolve` comes first because the tree stores the path as the machine that saved the assembly
/// spelled it, and the host matches a name ignoring case: asking for the resolved name is what
/// makes `PART.SLDPRT` found from a tree that says `Part.Sldprt`.
fn sibling(name: &str, lang: Lang) -> Option<Vec<u8>> {
    let path = source::resolve(name).ok().flatten()?;
    let size = source::size(&path).ok().flatten()? as usize;
    if size > MAX_SIBLING {
        return None;
    }
    let mut out = Vec::with_capacity(size.min(MAX_SIBLING));
    let mut at = 0u64;
    while let Ok(chunk) = source::read(&path, at, CHUNK as u32) {
        if chunk.is_empty() {
            break;
        }
        out.extend_from_slice(&chunk);
        at += chunk.len() as u64;
    }
    let msg = if lang.is_zh() { format!("正在读取 {}", base_name(&path)) } else { format!("Reading {}", base_name(&path)) };
    control::progress(0.2 + 0.55 * (at as f64 / size.max(1) as f64).min(1.0) as f32, &msg);
    Some(out)
}

/// An assembly opened as its own design: components, placements and each part's solid, with the
/// loss report. No rebuild check: an assembly has no single solid to compare against, and the
/// parts come in as the solids SolidWorks saved rather than as rebuilt trees.
///
/// With `link`, each part and each subassembly also carries a link to a design of its own, named
/// after its file beside this one, and a subassembly's children are placed by a combined STEP
/// rather than repeated as components here. The importer writes one design and cannot make the
/// others, so the link is unfollowable until those designs exist: the geometry is embedded as
/// well, which is what the opened design shows.
fn import_assembly(sw: &SwFile, name: &str, file_name: &str, link: bool, lang: Lang) -> Result<String, PluginError> {
    control::progress(0.2, lang.pick("Reading the assembly tree", "正在读取装配树"));
    let mut load = |n: &str| sibling(n, lang);
    let mut linked = |n: &str, b: &[u8]| Some((format!("{n}.solidcraft"), sw2sc_core::sha::sha256_hex(b)));
    let (d, report) = convert_assembly_with_lang(sw, name, file_name, true, &mut load, if link { Some(&mut linked) } else { None }, lang)
        .map_err(|e| PluginError::Unsupported(e))?;
    control::progress(0.9, lang.pick("Writing the design", "正在写入设计"));
    let text = serde_json::to_vec(&d).map_err(|e| invalid("design", e))?;
    for chunk in text.chunks(CHUNK) {
        design::write(chunk)?;
    }
    Ok(report.to_json().to_string())
}

impl Guest for Importer {
    fn import_file(_entry: String, file: source::FileInfo, options: String) -> Result<String, PluginError> {
        let opts: Value = serde_json::from_str(&options).unwrap_or_else(|_| json!({}));
        let explicit = chosen_lang(&opts);
        let mut bytes = Vec::with_capacity(file.size as usize);
        while (bytes.len() as u64) < file.size {
            let chunk = source::read("", bytes.len() as u64, CHUNK as u32)?;
            if chunk.is_empty() {
                break;
            }
            bytes.extend_from_slice(&chunk);
            let msg = explicit.unwrap_or(Lang::En).pick("Reading the part", "正在读取零件");
            control::progress(0.1 * bytes.len() as f32 / file.size.max(1) as f32, msg);
        }
        let name = file.name.rsplit_once('.').map_or(file.name.as_str(), |(n, _)| n).to_string();
        let sw = SwFile::from_bytes(&file.name, &bytes).map_err(|e| invalid("file", e.0))?;
        let lang = resolve_lang(&opts, &sw);
        if is_assembly(&file.name, &sw) {
            if opts["probe_files"].as_bool().unwrap_or(false) {
                return Err(probe_assembly(&sw, opts["probe_outside"].as_bool().unwrap_or(false), lang));
            }
            return import_assembly(&sw, &name, &file.name, opts["link_subassemblies"].as_bool().unwrap_or(true), lang);
        }
        control::progress(0.15, lang.pick("Reading the feature tree and the solid", "正在读取特征树和实体"));
        let mut ev = HostEvaluator { start_s: clock::now(), evals: std::cell::Cell::new(0), shape_failure: None, lang,
            eval_cache: std::collections::HashMap::new(), faces_cache: std::collections::HashMap::new(), edges_cache: std::collections::HashMap::new() };
        let (d, mut report) = convert_part_with_lang(&sw, &name, &file.name, &mut ev, lang).map_err(|e| PluginError::Unsupported(e))?;
        if let Some(reason) = ev.shape_failure {
            report.details["host_shape_check"] = json!(reason);
        }
        log::log(log::Level::Info, &report.summary);
        control::progress(0.95, lang.pick("Writing the design", "正在写入设计"));
        let text = serde_json::to_vec(&d).map_err(|e| invalid("design", e))?;
        for chunk in text.chunks(CHUNK) {
            design::write(chunk)?;
        }
        Ok(report.to_json().to_string())
    }
}

export!(Importer);
