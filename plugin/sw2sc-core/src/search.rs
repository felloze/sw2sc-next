//! The rebuild search (port of `rebuild`, `_search`, `_sequential`, `_with_fillets`,
//! `_mirror_planes` and `_prefix` in `sw2sc/verify.py`).
//!
//! Python's generators become a recursive `step` that hands each complete design to a sink; the
//! sink judges it and says whether to stop.

use std::collections::{BTreeSet, HashMap, HashSet};
use std::rc::Rc;

use serde_json::{json, Value};

use crate::design::{self, design, Choices, Picks};
use crate::features::Feature;
use crate::fillets::{self, Amap};
use crate::pyfmt::{g, repr, round};
use crate::verify::{fully_decoded, gap, same, Eval, Evaluator, MAX_FILLET_CHOICES, REL, SAME, TIME_BUDGET};

pub const MAX_TRIES: usize = 120;

/// How the search went, for the import report.
#[derive(Clone, Debug, Default)]
pub struct Outcome {
    pub reference: Option<Eval>,
    /// The closest candidate evaluated.
    pub closest: Option<Eval>,
    pub tries: usize,
    pub timed_out: bool,
}

/// The evaluator as the search uses it: past the time budget it evaluates nothing more, so the
/// loops still running end at once instead of trying every remaining option.
struct Timed<'a> {
    inner: &'a mut dyn Evaluator,
    deadline: f64,
}

impl Evaluator for Timed<'_> {
    fn evaluate(&mut self, design: &Value) -> Option<Eval> {
        if self.inner.now() > self.deadline { None } else { self.inner.evaluate(design) }
    }
    fn edges(&mut self, design: &Value) -> Option<Value> {
        if self.inner.now() > self.deadline { None } else { self.inner.edges(design) }
    }
    fn faces(&mut self, design: &Value) -> Option<Value> {
        if self.inner.now() > self.deadline { None } else { self.inner.faces(design) }
    }
    fn difference_volume(&mut self, target: &Value, tool: &Value) -> Option<f64> {
        if self.inner.now() > self.deadline { None } else { self.inner.difference_volume(target, tool) }
    }
    fn shape_matches(&mut self, reference: &Value, candidate: &Value) -> bool {
        self.inner.now() <= self.deadline && self.inner.shape_matches(reference, candidate)
    }
    fn now(&self) -> f64 {
        self.inner.now()
    }
}

struct Ctx<'a> {
    name: String,
    feats: &'a mut Vec<Feature>,
    planes: HashMap<String, usize>,
    constraints: bool,
    /// The costly cut fallbacks (face endpoints, flipped frame/side, inferred start offsets) are
    /// tried only after every ordinary path has been searched.
    exotic: bool,
    ev: &'a mut dyn Evaluator,
    reference: &'a Value,
    rf: Option<Eval>,
    deadline: f64,
    out: Outcome,
    /// The box check's second pass: a partial build may lie outside the part's box when a cut
    /// still to come could trim it (an imported blank wider than the part).
    relax_box: bool,
    /// The strict pass stopped such a build, so the second pass is worth running.
    box_blocked: bool,
    /// How far the sequential build got: the index in `feats` of the furthest feature it tried
    /// (`feats.len()` once it made a whole design).
    reach: Option<usize>,
    /// Evaluations and face lists already made, by the design's content: the same prefix is
    /// asked for again at every step of the search, and each evaluation is a kernel call.
    evals: HashMap<u64, Option<Eval>>,
    faces: HashMap<u64, Vec<Value>>,
    /// Expansion of each design's patterned blends, by content (None: none to expand).
    expanded: HashMap<u64, Option<Value>>,
    /// Pattern-and-blend skeleton key -> expansion template.
    expand_cache: HashMap<String, Value>,
    /// Designs whose expansion came from a template (its edges were read on another body).
    expand_reused: HashSet<u64>,
    /// The reference part's faces, read once: pattern direction evidence compares against them.
    ref_faces: Option<Vec<Value>>,
    /// Partial builds that stopped with these choices: later branches reaching the same state
    /// stop at the same feature, whatever they choose afterwards.
    dead: HashSet<String>,
}

/// A design's content as a cache key.
fn dkey(d: &Value) -> u64 {
    crate::verify::design_key(d)
}

/// Python's `round(x, 6)` as a key part.
fn k6(x: Option<f64>) -> i64 {
    (round(x.unwrap_or(0.0), 6) * 1e6).round() as i64
}

/// A partial build's state before step `i`: everything that determines what the next feature can
/// do. The planes alone are not enough — the choices made for earlier extrudes, fillets and faces
/// change the body too.
fn prefix_state(ctx: &Ctx, sh: &Shared, i: usize, choices: &Choices, picks: &Picks) -> String {
    let upto = &sh.order[..(i + 1).min(sh.order.len())];
    let names_now: HashSet<&str> = upto.iter().map(|f| f.name.as_str()).collect();
    // The sketch plane (and an arc's chosen centre) of the feature at step `i` is part of what
    // that step can try, so it belongs to the state too; otherwise a plane choice that failed
    // once would hide the same feature's other plane choice in a later outer pass.
    let mut sketches: Vec<&str> = Vec::new();
    for f in upto {
        for n in [f.profile.as_deref(), f.path.as_deref()].into_iter().flatten() {
            if !sketches.contains(&n) {
                sketches.push(n);
            }
        }
    }
    let mut cs: Vec<(&str, &Value)> = choices.iter()
        .filter(|(k, _)| names_now.contains(k.as_str())
            || sketches.iter().any(|n| **k == format!("arcs:{n}")))
        .map(|(k, v)| (k.as_str(), v))
        .collect();
    cs.sort_by_key(|(k, _)| *k);
    fn name_of(k: &str) -> &str { k.rsplit_once(':').map_or(k, |(_, n)| n) }
    let mut ps: Vec<(&str, &Value)> = picks.v.iter()
        .filter(|(k, _)| names_now.contains(name_of(k)))
        .map(|(k, v)| (k.as_str(), v))
        .collect();
    ps.sort_by_key(|(k, _)| *k);
    let planes: Vec<(&str, usize)> = sketches.iter()
        .map(|n| (*n, ctx.planes.get(*n).copied().unwrap_or(0)))
        .collect();
    serde_json::to_string(&json!({"i": i, "constraints": ctx.constraints, "relax": ctx.relax_box,
                                  "choices": cs, "picks": ps, "planes": planes})).unwrap_or_default()
}

impl Ctx<'_> {
    fn late(&mut self) -> bool {
        let late = self.ev.now() > self.deadline;
        self.out.timed_out |= late;
        late
    }

    fn design(&mut self, choices: &Choices, picks: &Picks, upto: Option<&str>) -> Value {
        let mut d = design(&self.name, self.feats, choices, &self.planes, self.constraints, picks, upto);
        if let Some(o) = d.as_object_mut() {
            o.remove("pending");
        }
        d
    }

    fn prefix(&mut self, choices: &Choices, picks: &Picks, upto: &str) -> (Value, Option<Eval>) {
        let d = self.design(choices, picks, Some(upto));
        let r = self.eval_design(&d);
        (d, r)
    }

    /// The design with its patterned blend copies explicit and merged, remembered by content;
    /// the design itself when it has no patterned blends (port of the Python `_expanded`).
    fn expanded_for(&mut self, d: &Value) -> Value {
        let key = dkey(d);
        if let Some(e) = self.expanded.get(&key) {
            return e.clone().unwrap_or_else(|| d.clone());
        }
        let Some(skey) = crate::pattern::expand_skeleton(d) else {
            self.expanded.insert(key, None);
            return d.clone();
        };
        if let Some(tpl) = self.expand_cache.get(&skey).cloned() {
            let e = crate::pattern::apply_template(d, &tpl);
            self.expanded.insert(key, Some(e.clone()));
            self.expand_reused.insert(key);
            return e;
        }
        match crate::pattern::expand_template(d, self.ev) {
            Some((e, tpl)) => {
                self.expand_cache.insert(skey, tpl);
                self.expanded.insert(key, Some(e.clone()));
                e
            }
            None => {
                self.expanded.insert(key, None);
                d.clone()
            }
        }
    }

    /// `ev.evaluate`, remembered by the design's content. A design whose patterns copy blends is
    /// evaluated as its expansion (the same solid with exact blend faces).
    fn eval_design(&mut self, d: &Value) -> Option<Eval> {
        if self.ev.now() > self.deadline {
            return None; // the same answer `Timed` gives: past the budget nothing more is evaluated
        }
        if std::env::var_os("SW2SC_NO_EVAL_CACHE").is_some() {
            return self.ev.evaluate(d);
        }
        let key = dkey(d);
        if let Some(e) = self.evals.get(&key) {
            return e.clone();
        }
        let e = self.expanded_for(d);
        let mut r = self.ev.evaluate(&e);
        if r.as_ref().is_some_and(|x| !x.errors.is_empty()) && self.expand_reused.contains(&key) {
            // the reused blend edges were read on an earlier body and a later feature changed
            // them: expand this design on its own body instead
            if let Some((e2, _tpl)) = crate::pattern::expand_template(d, self.ev) {
                let r2 = self.ev.evaluate(&e2);
                if r2.as_ref().is_some_and(|x| x.errors.is_empty()) {
                    self.expanded.insert(key, Some(e2));
                    r = r2;
                }
            }
        }
        self.evals.insert(key, r.clone());
        r
    }

    /// `fillets::body_faces` of the design's expansion, remembered by its content.
    fn body_faces(&mut self, d: &Value) -> Vec<Value> {
        if self.ev.now() > self.deadline {
            return Vec::new();
        }
        let key = dkey(d);
        if let Some(f) = self.faces.get(&key) {
            return f.clone();
        }
        let e = self.expanded_for(d);
        let f = fillets::body_faces(&e, self.ev);
        self.faces.insert(key, f.clone());
        f
    }

    /// The reference part's faces, read once per rebuild.
    fn reference_faces(&mut self) -> Vec<Value> {
        if self.ref_faces.is_none() {
            let f = self.ev.faces(self.reference).and_then(|v| v.as_array().cloned()).unwrap_or_default();
            self.ref_faces = Some(f);
        }
        self.ref_faces.clone().unwrap_or_default()
    }

    /// Evaluate a candidate, remember how close it came, and say whether it matches; a candidate
    /// that measures as the reference is expanded so its patterned blend faces carry exact
    /// geometry when the host's face check asks for it (port of the Python `_accept_candidate`).
    fn judge(&mut self, d: &mut Value) -> bool {
        let key = dkey(d);
        let r = match self.evals.get(&key) {
            Some(e) => e.clone(),
            None => self.eval_design(d),
        };
        self.out.tries += 1;
        if let (Some(r), Some(rf)) = (&r, &self.rf) {
            if self.out.closest.as_ref().is_none_or(|c| gap(r, rf) < gap(c, rf)) {
                self.out.closest = Some(r.clone());
            }
        }
        if !same(r.as_ref(), self.rf.as_ref()) {
            return false;
        }
        let expanded = match self.expanded.get(&key) {
            Some(e) => e.clone().unwrap_or_else(|| d.clone()),
            None => self.expanded_for(d),
        };
        if self.ev.shape_matches(self.reference, &expanded) {
            *d = expanded;
            return true;
        }
        // the face check didn't hold up: check the design as built, the way it used to be
        crate::verify::same_shape(self.ev, self.reference, d)
    }

    fn by_fname(&self, n: &str) -> Option<&Feature> {
        self.feats.iter().find(|x| x.name == n)
    }
}

type Sink<'s> = dyn FnMut(&mut Ctx, Value) -> bool + 's;

/// Cartesian product of `sizes` (each index running 0..size), in itertools.product's order.
struct Product {
    sizes: Vec<usize>,
    current: Vec<usize>,
    started: bool,
    done: bool,
}

impl Product {
    fn new(sizes: &[usize]) -> Self {
        Self { sizes: sizes.to_vec(), current: vec![0; sizes.len()], started: false,
               done: sizes.contains(&0) }
    }
}

impl Iterator for Product {
    type Item = Vec<usize>;

    fn next(&mut self) -> Option<Self::Item> {
        if self.done || (self.started && self.sizes.is_empty()) {
            return None;
        }
        self.started = true;
        let out = self.current.clone();
        for i in (0..self.sizes.len()).rev() {
            if self.current[i] + 1 < self.sizes[i] {
                self.current[i] += 1;
                return Some(out);
            }
            self.current[i] = 0;
            if i == 0 {
                self.done = true;
            }
        }
        self.done = true;
        Some(out)
    }
}

/// The feature tree as a SolidCraft design whose rebuild matches `reference` (a design with the
/// part's own solid), or None; and how the search went.
pub fn rebuild(feats: &mut Vec<Feature>, reference: &Value, name: &str, ev: &mut dyn Evaluator) -> (Option<Value>, Outcome) {
    let mut outcome = Outcome::default();
    if !fully_decoded(feats) {
        return (None, outcome);
    }
    let rf = ev.evaluate(reference);
    outcome.reference = rf.clone();
    let Some(rf) = rf.filter(|r| r.volume.is_some_and(|v| v != 0.0) || r.area.is_some_and(|a| a != 0.0)) else {
        return (None, outcome);
    };
    let deadline = ev.now() + TIME_BUDGET;
    let mut timed = Timed { inner: ev, deadline };
    let mut ctx = Ctx {
        name: name.into(), feats, planes: HashMap::new(), constraints: true, exotic: false,
        ev: &mut timed, reference, rf: Some(rf), deadline, out: outcome,
        relax_box: false, box_blocked: false, reach: None, evals: HashMap::new(), faces: HashMap::new(),
        expanded: HashMap::new(), expand_cache: HashMap::new(), expand_reused: HashSet::new(), ref_faces: None,
        dead: HashSet::new(),
    };
    // a part with a surface cut or a body delete discards pieces the box check can't foresee:
    // the relaxed pass (which admits them) goes first, with the full budget
    let relax_first = ctx.feats.iter().any(|f| f.kind == "surfcut" || f.kind == "deletebody");
    for constraints in [true, false] {
        // without the sketches' constraints only if they spoil it
        ctx.constraints = constraints;
        // the same two-phase order as the Python: ordinary cut options across every path first,
        // then the expensive face-endpoint / flipped-frame / start-offset fallbacks
        for exotic in [false, true] {
            ctx.exotic = exotic;
            if relax_first {
                ctx.relax_box = true;
                let found = search(&mut ctx);
                ctx.relax_box = false;
                ctx.box_blocked = false;
                if let Some(d) = found {
                    return (Some(d), ctx.out);
                }
            }
            if let Some(d) = search(&mut ctx) {
                return (Some(d), ctx.out);
            }
            if ctx.box_blocked && !relax_first {
                ctx.relax_box = true;
                let found = search(&mut ctx);
                ctx.relax_box = false;
                ctx.box_blocked = false;
                if let Some(d) = found {
                    return (Some(d), ctx.out);
                }
            }
        }
    }
    (None, ctx.out)
}

/// Try the candidates the file leaves open (sketch planes, revolve axes and sides, extrude
/// directions); the first design whose rebuild matches, or None.
fn search(ctx: &mut Ctx) -> Option<Value> {
    let extr: Vec<String> = ctx.feats.iter().filter(|f| f.kind == "boss" || f.kind == "cut").map(|f| f.name.clone()).collect();
    let revs: Vec<String> = ctx.feats.iter().filter(|f| f.kind == "revolve" || f.kind == "revcut").map(|f| f.name.clone()).collect();
    let sk_list: Vec<(String, usize, Vec<usize>)> = ctx
        .feats
        .iter()
        .filter(|f| f.kind == "sketch")
        .map(|f| {
            let s = f.sketch.as_ref().unwrap();
            (f.name.clone(), s.planes.len(), s.alt_centres.keys().copied().collect())
        })
        .collect();
    let rev_opts: Vec<Vec<(usize, i64)>> = revs
        .iter()
        .map(|r| {
            let f = ctx.by_fname(r).unwrap();
            let sk = ctx.by_fname(f.profile.as_deref().unwrap_or("")).and_then(|s| s.sketch.as_ref());
            let n = sk.map_or(0, |s| design::revolve_axis_options(s).len()).min(8);
            (0..n).flat_map(|a| [(a, 1), (a, -1)]).collect()
        })
        .collect();
    // arcs whose centre the file leaves open: none turned first, then each sketch's alone, then all
    let alts: Vec<&(String, usize, Vec<usize>)> = sk_list.iter().filter(|s| !s.2.is_empty()).collect();
    let mut arc_opts: Vec<Vec<(String, Vec<usize>)>> = vec![vec![]];
    for s in &alts {
        arc_opts.push(vec![(format!("arcs:{}", s.0), s.2.clone())]);
        if s.2.len() > 1 {
            for n in &s.2 {
                arc_opts.push(vec![(format!("arcs:{}", s.0), vec![*n])]);
            }
        }
    }
    if alts.len() > 1 {
        arc_opts.push(alts.iter().map(|s| (format!("arcs:{}", s.0), s.2.clone())).collect());
    }
    // every part is built in sequence (see the Python): plain extrude-and-cut parts used to try
    // direction sets only, and missed a boss read as a cut, starts from a face, stray loops
    let seq = true;
    let options = ["positive", "negative", "symmetric"];
    let mut tries = 0usize;
    let mut done: HashSet<String> = HashSet::new();
    // plane sets whose sequence stopped short: (arc and revolve choices, the planes of the
    // sketches before the feature it got stuck at). What is built up to there depends only on
    // those, so a later set with the same planes for them stops there too and is skipped
    let mut stuck: Vec<(String, Vec<(usize, usize)>)> = Vec::new();
    // each sketch's planes, those that put its geometry inside the part's box first (a sketch on
    // a face of the part lies on the part; a cut's outline may reach past it, so it only
    // orders); a hole placement's axis through the body when its point is on/in the part, and
    // away from it when the point is outside
    let hole_sketches: HashSet<&str> = ctx.feats.iter().filter(|f| f.kind == "hole").filter_map(|f| f.profile.as_deref()).collect();
    let plane_orders: Vec<Vec<usize>> = sk_list
        .iter()
        .map(|(name, n, _)| {
            let sk = ctx.by_fname(name).and_then(|f| f.sketch.as_ref()).unwrap();
            let score = |k: usize| -> (f64, f64, f64) {
                let Some(rf) = ctx.rf.as_ref() else { return (0.0, 0.0, 0.0) };
                let (Some(lo), Some(hi)) = (rf.lo, rf.hi) else { return (0.0, 0.0, 0.0) };
                let (frame, _how) = &sk.planes[k];
                let ([x, y, nrm], t) = *frame;
                let mut lpts: Vec<(f64, f64)> = sk.points.values().copied().collect();
                for &(c, r) in &sk.circles {
                    if let Some(&(cu, cv)) = sk.points.get(&c) {
                        for j in 0..16 {
                            let a = 2.0 * std::f64::consts::PI * j as f64 / 16.0;
                            lpts.push((cu + r * a.cos(), cv + r * a.sin()));
                        }
                    }
                }
                for &(a, b, c) in &sk.arcs {
                    if let (Some(&(ax, ay)), Some(&(bx, by)), Some(&(cx, cy))) = (sk.points.get(&a), sk.points.get(&b), sk.points.get(&c)) {
                        lpts.push(((ax + bx + cx) / 3.0, (ay + by + cy) / 3.0));
                    }
                }
                let mut wpts: Vec<[f64; 3]> = Vec::new();
                let mut out_dist = 0.0;
                for &(u, v) in &lpts {
                    let w = [0, 1, 2].map(|i| (t[i] + u * x[i] + v * y[i]) * 1000.0);
                    wpts.push(w);
                    out_dist += (0..3).map(|i| (lo[i] - w[i]).max(0.0).max(w[i] - hi[i])).sum::<f64>();
                }
                // the extrude's positive normal end too: a plane whose +normal puts the profile
                // outside the part is the reversed candidate (its opposite points into the part)
                for f2 in ctx.feats.iter() {
                    if f2.profile.as_deref() != Some(name.as_str()) || !["boss", "cut"].contains(&f2.kind.as_str()) {
                        continue;
                    }
                    let Some(depth) = f2.depth_mm.filter(|d| *d > 0.0) else { continue };
                    if f2.through_all || f2.mid_plane {
                        continue;
                    }
                    let w = [0, 1, 2].map(|i| t[i] * 1000.0 + nrm[i] * depth);
                    out_dist += (0..3).map(|i| (lo[i] - w[i]).max(0.0).max(w[i] - hi[i])).sum::<f64>();
                }
                let mut bp = 0.0;
                let mut axis = 0.0;
                if hole_sketches.contains(name.as_str()) {
                    let tol = REL * (0..3).map(|i| hi[i] - lo[i]).fold(f64::NEG_INFINITY, f64::max).max(1.0) + 1e-6;
                    // a hole sits on a face: the plane whose normal points out of the part at that
                    // boundary (so -normal drills into the material) is the face's plane
                    for w in &wpts {
                        for i in 0..3 {
                            if nrm[i] != 0.0 && nrm[i].abs() > 1.0 - 1e-6 {
                                if (w[i] - lo[i]).abs() <= tol && nrm[i] > 0.0 {
                                    bp += 1.0;
                                }
                                if (w[i] - hi[i]).abs() <= tol && nrm[i] < 0.0 {
                                    bp += 1.0;
                                }
                            } else if (w[i] - lo[i]).abs() <= tol || (w[i] - hi[i]).abs() <= tol {
                                bp += 1.0;
                            }
                        }
                    }
                    let p = wpts.first().copied().unwrap_or_else(|| t.map(|c| c * 1000.0));
                    let cen = [0, 1, 2].map(|i| (lo[i] + hi[i]) / 2.0);
                    let vv = [0, 1, 2].map(|i| cen[i] - p[i]);
                    let proj: f64 = (0..3).map(|i| vv[i] * nrm[i]).sum();
                    let perp = ((0..3).map(|i| (vv[i] - proj * nrm[i]).powi(2)).sum::<f64>()).max(0.0).sqrt();
                    let inside = (0..3).all(|i| lo[i] - tol <= p[i] && p[i] <= hi[i] + tol);
                    if inside {
                        axis = perp;
                    } else {
                        let span = (0..3).map(|i| hi[i] - lo[i]).fold(1.0f64, f64::max) * 2.0;
                        let mut near = f64::INFINITY;
                        for j in 0..=80 {
                            let k2 = (j as f64 / 80.0 * 2.0 - 1.0) * span * 1.5;
                            let q = [0, 1, 2].map(|i| p[i] + k2 * nrm[i]);
                            let d = ((0..3).map(|i| (lo[i] - q[i]).max(0.0).max(q[i] - hi[i]).powi(2)).sum::<f64>()).sqrt();
                            near = near.min(d);
                        }
                        axis = -near;
                    }
                }
                (out_dist, bp, axis)
            };
            let mut ks: Vec<usize> = (0..*n).collect();
            ks.sort_by(|a, b| score(*a).partial_cmp(&score(*b)).unwrap_or(std::cmp::Ordering::Equal)); // stable
            ks
        })
        .collect();
    let plane_sets = Product::new(&sk_list.iter().map(|s| s.1).collect::<Vec<_>>())
        .map(|pc| pc.iter().enumerate().map(|(j, k)| plane_orders[j][*k]).collect::<Vec<usize>>());
    // Revolve choices are iterated afresh for each sketch-plane choice.
    // built in sequence, each extrude's direction is chosen as it is built: one set is enough
    let dir_sets = if seq { vec![vec![0; extr.len()]] } else { Product::new(&vec![3; extr.len()]).collect() };
    for pc in plane_sets {
        for ac in &arc_opts {
            for rc in Product::new(&rev_opts.iter().map(|o| o.len()).collect::<Vec<_>>()) {
                for dc in &dir_sets {
                    if ctx.late() {
                        return None;
                    }
                    if ctx.box_blocked && !ctx.relax_box {
                        return None; // a later cut may trim the part: retry with the relaxed box now
                    }
                    let key = format!("{pc:?}|{ac:?}|{rc:?}");
                    if seq && done.contains(&key) {
                        continue; // directions are chosen in sequence: once per plane/arc/revolve choice
                    }
                    let rest = format!("{ac:?}|{rc:?}");
                    if seq && stuck.iter().any(|(k0, fixed)| *k0 == rest && fixed.iter().all(|(j, v)| pc[*j] == *v)) {
                        continue;
                    }
                    tries += 1;
                    if tries > MAX_TRIES {
                        return None;
                    }
                    let mut choices: Choices = HashMap::new();
                    for (k, v) in ac {
                        choices.insert(k.clone(), json!(v));
                    }
                    for (f, c) in extr.iter().zip(dc) {
                        choices.insert(f.clone(), json!([options[*c], null]));
                    }
                    for ((f, i), opts) in revs.iter().zip(&rc).zip(&rev_opts) {
                        let (a, s) = opts[*i];
                        choices.insert(f.clone(), json!([a, s]));
                    }
                    ctx.planes = sk_list.iter().zip(&pc).map(|(s, i)| (s.0.clone(), *i)).collect();
                    let mut found: Option<Value> = None;
                    let mut count = tries;
                    let mut sink = |c: &mut Ctx, mut d: Value| -> bool {
                        if c.judge(&mut d) {
                            found = Some(d);
                            return true;
                        }
                        count += 1;
                        count > MAX_TRIES
                    };
                    if seq {
                        done.insert(key);
                        ctx.reach = None;
                        sequential(ctx, &choices, &mut sink);
                        let reached = ctx.reach.take();
                        if let Some(at) = reached.filter(|&at| at < ctx.feats.len()) {
                            if !ctx.late() {
                                let before: HashSet<&str> = ctx.feats[..at].iter().map(|x| x.name.as_str()).collect();
                                let fixed = sk_list.iter().enumerate().filter(|(_, s)| before.contains(s.0.as_str())).map(|(j, _)| (j, pc[j])).collect();
                                stuck.push((rest, fixed));
                            }
                        }
                    } else {
                        with_fillets(ctx, &choices, &Picks::new(), &mut sink);
                    }
                    tries = count;
                    if found.is_some() {
                        return found;
                    }
                    if tries > MAX_TRIES {
                        return None;
                    }
                }
            }
        }
    }
    None
}

/// The curves of the sketch's loops that reach past the part's box, the sketch on `plane`.
fn outside_loops(sk: &crate::features::Sketch, plane: &crate::features::Frame, rf: Option<&Eval>) -> Vec<String> {
    let Some(rf) = rf else { return vec![] };
    let (Some(rlo), Some(rhi)) = (rf.lo, rf.hi) else { return vec![] };
    let ([ax, ay, _n], t) = *plane;
    let tol = REL * (0..3).map(|k| rhi[k] - rlo[k]).fold(f64::NEG_INFINITY, f64::max).max(1.0) + 1e-6;
    let mut out_ids: Vec<String> = Vec::new();
    for (ids, poly) in design::loops(sk) {
        for &(u, v) in &poly {
            let w = [0, 1, 2].map(|k| (t[k] + u * ax[k] + v * ay[k]) * 1000.0);
            if (0..3).any(|k| w[k] < rlo[k] - tol || w[k] > rhi[k] + tol) {
                out_ids.extend(ids.iter().cloned());
                break;
            }
        }
    }
    out_ids.sort();
    out_ids.dedup();
    out_ids
}

fn flips_for(f: &Feature, tol: f64) -> Vec<bool> {
    if f.kind == "chamfer" && (f.chamfer_mm2.is_some() || f.chamfer_deg.is_some_and(|a| (a - 45.0).abs() > tol)) {
        vec![false, true]
    } else {
        vec![false]
    }
}

fn edges_value(edges: &[(Value, String)]) -> Value {
    Value::Array(edges.iter().map(|(m, n)| json!([m, n])).collect())
}

/// Every complete design for these choices, each fillet's edges found in the design built up to
/// it, trying the edge sets that fit (a few at most), in order. Returns true to stop.
fn with_fillets(ctx: &mut Ctx, choices: &Choices, picks: &Picks, sink: &mut Sink) -> bool {
    let mut d = design(&ctx.name, ctx.feats, choices, &ctx.planes, ctx.constraints, picks, None);
    let pending = d.as_object_mut().and_then(|o| o.remove("pending"));
    let Some(pending) = pending.and_then(|p| p.as_str().map(String::from)) else {
        return sink(ctx, d);
    };
    let f = ctx.by_fname(&pending).unwrap().clone();
    let known = picks.known.clone();
    let cands = fillets::candidates(&d, &f, ctx.feats, ctx.ev, known.as_deref().map(|v| v.as_slice()));
    for (edges, amaps) in cands.into_iter().take(MAX_FILLET_CHOICES) {
        let amaps: Rc<Vec<Amap>> = Rc::new(amaps);
        for flip in flips_for(&f, 1e-9) {
            let mut p2 = picks.with(&pending, edges_value(&edges)).with(&format!("flip:{pending}"), json!(flip));
            p2.known = Some(amaps.clone());
            if with_fillets(ctx, choices, &p2, sink) {
                return true;
            }
        }
    }
    false
}

/// Planes a mirror may be about: those its record names, then the planar faces of the body built
/// so far whose name fits the face SolidWorks names, then every other planar face, then the
/// three planes through the origin.
fn mirror_planes(ctx: &mut Ctx, f: &Feature, choices: &Choices, picks: &Picks) -> Vec<Value> {
    let mut out: Vec<Value> = Vec::new();
    let mut add = |origin: [f64; 3], x: [f64; 3], y: [f64; 3]| {
        let pl = json!({"origin": origin.map(|c| round(c, 9)), "x_dir": x.map(|c| round(c, 12)), "y_dir": y.map(|c| round(c, 12))});
        if !out.contains(&pl) {
            out.push(pl);
        }
    };
    for ([x, y, _n], t) in &f.mirror_planes {
        add([t[0] * 1000.0, t[1] * 1000.0, t[2] * 1000.0], *x, *y);
    }
    let d = ctx.design(choices, picks, None);
    let faces = ctx.body_faces(&d);
    let want = want_face(ctx, f, &d);
    let mut planar: Vec<&Value> = faces.iter().filter(|x| x.get("plane_normal").is_some_and(|n| !n.is_null())).collect();
    planar.sort_by_key(|x| !fits_face(x, &want)); // stable
    for face in planar {
        let n = v3(&face["plane_normal"]);
        let a = if n[0].abs() < 0.9 { [1.0, 0.0, 0.0] } else { [0.0, 1.0, 0.0] };
        let dt = a[0] * n[0] + a[1] * n[1] + a[2] * n[2];
        let x = [a[0] - dt * n[0], a[1] - dt * n[1], a[2] - dt * n[2]];
        let ln = (x[0] * x[0] + x[1] * x[1] + x[2] * x[2]).sqrt();
        let x = [x[0] / ln, x[1] / ln, x[2] / ln];
        let y = [n[1] * x[2] - n[2] * x[1], n[2] * x[0] - n[0] * x[2], n[0] * x[1] - n[1] * x[0]];
        add(v3(&face["centroid"]), x, y);
    }
    for (x, y) in [([1.0, 0.0, 0.0], [0.0, 1.0, 0.0]), ([0.0, 1.0, 0.0], [0.0, 0.0, 1.0]), ([0.0, 0.0, 1.0], [1.0, 0.0, 0.0])] {
        add([0.0; 3], x, y);
    }
    out.truncate(24);
    out
}

fn v3(v: &Value) -> [f64; 3] {
    [0, 1, 2].map(|i| v[i].as_f64().unwrap_or(0.0))
}

/// (kind, design id) of the face SolidWorks names for a mirror or shell, when its feature is in
/// the design.
fn want_face(ctx: &Ctx, f: &Feature, d: &Value) -> Option<(&'static str, Option<i64>)> {
    let mf = f.mirror_face?;
    let src = ctx.feats.iter().find(|x| x.fid == mf.fid).map(|x| x.name.clone());
    let id = src.and_then(|s| d["features"].as_array()?.iter().find(|g| g["name"] == s.as_str()).and_then(|g| g["id"].as_i64()));
    Some((mf.kind(), id))
}

fn fits_face(face: &Value, want: &Option<(&'static str, Option<i64>)>) -> bool {
    let Some((kind, id)) = want else { return false };
    let Some(name) = face.get("name").and_then(Value::as_str) else { return false };
    let Some(fc) = fillets::faces(&format!("{name}|{name}")) else { return false };
    fc.0 .0 == *kind && Some(fc.0 .1) == *id
}

/// Complete designs, built feature by feature (see the Python's `_sequential`).
fn sequential(ctx: &mut Ctx, choices: &Choices, sink: &mut Sink) -> bool {
    use std::f64::consts::PI;
    let order: Vec<Feature> = ctx
        .feats
        .iter()
        .filter(|f| ["boss", "cut", "revolve", "revcut", "fillet", "chamfer", "hole", "mirror", "thread", "pattern", "dome", "rib", "split", "sweep", "sweepcut", "shell", "scale", "draft", "moveface", "surfcut", "deletebody"].contains(&f.kind.as_str()))
        .cloned()
        .collect();
    // a through-all boss's depth is unbounded in principle, but it can't add more than its profile
    // swept across the whole part: bound it by the part's extent so the "too small" prune can fire
    // on a body a wrong choice has shrunk. Generous (2x the box diagonal, and depth <= diagonal),
    // so no correct body is pruned. See the Python.
    let ext = ctx.rf.as_ref().and_then(|r| match (r.lo, r.hi) {
        (Some(lo), Some(hi)) => Some(2.0 * ((hi[0] - lo[0]).powi(2) + (hi[1] - lo[1]).powi(2) + (hi[2] - lo[2]).powi(2)).sqrt()),
        _ => None,
    });
    let most = |f: &Feature, feats: &[Feature]| -> Option<f64> {
        let sk = feats.iter().find(|x| Some(&x.name) == f.profile.as_ref()).and_then(|x| x.sketch.as_ref())?;
        if !(f.kind == "boss" || f.kind == "cut") {
            return None;
        }
        let mut area = 0.0;
        for (_ids, poly) in design::loops(sk) {
            let n = poly.len();
            let a: f64 = (0..n).map(|i| poly[i].0 * poly[(i + 1) % n].1 - poly[(i + 1) % n].0 * poly[i].1).sum::<f64>().abs() / 2.0;
            area += a * 1e6;
        }
        let p = &sk.points;
        area += sk.arcs.iter().map(|(a, _b, c)| PI * ((p[a].0 - p[c].0).hypot(p[a].1 - p[c].1) * 1000.0).powi(2) / 2.0).sum::<f64>();
        area += sk.circles.iter().map(|(_c, r)| PI * (r * 1000.0).powi(2)).sum::<f64>();
        if f.through_all || f.depth_mm.is_none_or(|d| d == 0.0) {
            return ext.map(|e| area * e);
        }
        Some(area * f.depth_mm.unwrap() * 1.05)
    };
    let mut adds: Vec<Option<f64>> = Vec::new();
    let mut takes: Vec<Option<f64>> = Vec::new();
    // the most a fillet or chamfer can add: a concave fillet fills the corner ((1 - pi/4) r^2 per
    // unit length), a concave chamfer its wedge; bounded generously by r^2 times the box diagonal
    // for every edge it names (None when its size or the box is unknown). See the Python.
    let diag = ctx.rf.as_ref().and_then(|r| match (r.lo, r.hi) {
        (Some(lo), Some(hi)) => Some(((hi[0] - lo[0]).powi(2) + (hi[1] - lo[1]).powi(2) + (hi[2] - lo[2]).powi(2)).sqrt()),
        _ => None,
    });
    let blend_add = |f: &Feature| -> Option<f64> {
        if f.kind != "fillet" && f.kind != "chamfer" {
            return Some(0.0);
        }
        let r = f.radius_mm.unwrap_or(0.0).max(f.chamfer_mm2.unwrap_or(0.0));
        if r == 0.0 { return None; }
        let diag = diag?;
        Some(r * r * diag * f.edges.len().max(1) as f64)
    };
    for i in 0..=order.len() {
        let rest = &order[i..];
        let a: Vec<Option<f64>> = rest.iter().filter(|f| f.kind == "boss" || f.kind == "revolve" || f.alt_kind.as_deref() == Some("boss")).map(|f| most(f, ctx.feats)).collect();
        let b: Vec<Option<f64>> = rest.iter().filter(|f| f.kind == "fillet" || f.kind == "chamfer").map(&blend_add).collect();
        let t: Vec<Option<f64>> = rest.iter().filter(|f| f.kind == "cut" || f.kind == "revcut" || f.kind == "hole" || f.alt_kind.as_deref() == Some("cut")).map(|f| most(f, ctx.feats)).collect();
        adds.push(if a.iter().chain(b.iter()).any(Option::is_none) { None } else { Some(a.iter().map(|x| x.unwrap()).sum::<f64>() + b.iter().map(|x| x.unwrap()).sum::<f64>()) });
        takes.push(if t.iter().any(Option::is_none) || rest.iter().any(|f| ["hole", "split", "surfcut", "deletebody"].contains(&f.kind.as_str())) { None } else { Some(t.iter().map(|x| x.unwrap()).sum()) });
    }
    // a scale changes the solid's size and place: before it, neither the volume bounds nor the
    // part's box say anything about the solid built so far
    let first_scale = order.iter().position(|f| f.kind == "scale").unwrap_or(order.len());
    // whether a cut is still to come after each step: material outside the part's box can still go
    let cut_after: Vec<bool> = order
        .iter()
        .map(|f| {
            let at = ctx.feats.iter().position(|x| x.name == f.name).unwrap_or(0);
            ctx.feats[at + 1..].iter().any(|x| ["cut", "hole", "revcut", "sweepcut", "split", "surfcut", "deletebody"].contains(&x.kind.as_str()) || x.alt_kind.as_deref() == Some("cut"))
        })
        .collect();
    // whether anything still to come after each step can add material (and so grow the solid's
    // box): cuts, holes, fillets, chamfers and shells never reach past the solid they work on
    let add_after: Vec<bool> = order
        .iter()
        .map(|f| {
            let at = ctx.feats.iter().position(|x| x.name == f.name).unwrap_or(0);
            ctx.feats[at + 1..].iter().any(|x| {
                ["boss", "revolve", "sweep", "mirror", "pattern", "thread", "dome", "rib", "scale", "import"].contains(&x.kind.as_str())
                    || x.alt_kind.as_deref() == Some("boss")
            })
        })
        .collect();
    // a convex fillet or chamfer trims corners: the body before it may reach past the finished
    // part's box by at most its radius (see the Python)
    let trim_after: Vec<f64> = order
        .iter()
        .map(|f| {
            let at = ctx.feats.iter().position(|x| x.name == f.name).unwrap_or(0);
            ctx.feats[at + 1..].iter()
                .filter(|x| x.kind == "fillet" || x.kind == "chamfer")
                .map(|x| x.radius_mm.unwrap_or(0.0).max(x.chamfer_mm2.unwrap_or(0.0)))
                .fold(0.0, f64::max)
        })
        .collect();
    let shared = Shared { order, adds, takes, first_scale, cut_after, add_after, trim_after };
    step(ctx, &shared, 0, choices, &Picks::new(), None, sink)
}

struct Shared {
    first_scale: usize,
    cut_after: Vec<bool>,
    add_after: Vec<bool>,
    trim_after: Vec<f64>,
    order: Vec<Feature>,
    adds: Vec<Option<f64>>,
    takes: Vec<Option<f64>>,
}

impl Shared {
    /// The part's own numbers for the box check at step i, or none while a scale is still to
    /// come (or, in the second pass, a cut that could trim it).
    fn box_rf<'a>(&self, rf: Option<&'a Eval>, i: usize, relax: bool) -> Option<&'a Eval> {
        if self.first_scale != self.order.len() || (relax && self.cut_after[i]) || self.order.get(i + 1..).is_some_and(|r| r.iter().any(|x| ["split", "surfcut", "deletebody"].contains(&x.kind.as_str()))) { None } else { rf }
    }

    /// Can the solid after step i still become the part?
    fn reachable(&self, rf: Option<&Eval>, r: &Eval, i: usize) -> bool {
        if self.first_scale < self.order.len() && i < self.first_scale {
            return true;
        }
        let Some(target) = rf.and_then(|x| x.volume).filter(|v| *v != 0.0) else { return true };
        let v = r.volume.unwrap_or(0.0);
        if let Some(a) = self.adds[i + 1] {
            if v + a < target * (1.0 - REL) {
                return false;
            }
        }
        if let Some(t) = self.takes[i + 1] {
            if !self.order[i + 1..].iter().any(|f| f.kind == "fillet" || f.kind == "chamfer") && v - t > target * (1.0 + REL) {
                return false;
            }
        }
        true
    }
}

/// `ok` at step i, noting when the box check alone stopped a build a later cut could trim.
fn ok_at(ctx: &mut Ctx, sh: &Shared, r: &Option<Eval>, i: usize) -> bool {
    let rf = ctx.rf.clone();
    let trim = sh.trim_after.get(i).copied().unwrap_or(0.0);
    if ok_tol(sh.box_rf(rf.as_ref(), i, ctx.relax_box), r, trim) {
        // with nothing left that adds material, a build that falls short of the part's box can't
        // become the part (a boss read as a cut: the part goes on past it)
        if let (Some(rf), Some(r)) = (rf.as_ref(), r.as_ref()) {
            if let (Some(rlo), Some(rhi), Some(lo), Some(hi)) = (rf.lo, rf.hi, r.lo, r.hi) {
                if sh.first_scale == sh.order.len() && !sh.add_after[i] {
                    let tol = REL * (0..3).map(|k| rhi[k] - rlo[k]).fold(f64::NEG_INFINITY, f64::max).max(1.0);
                    if (0..3).any(|k| lo[k] > rlo[k] + tol || hi[k] < rhi[k] - tol) {
                        return false;
                    }
                }
            }
        }
        return true;
    }
    if sh.cut_after[i] && ok(None, r) {
        ctx.box_blocked = true;
    }
    false
}

/// A partial build that can still become the part: it built, and lies inside the part's box.
fn ok(rf: Option<&Eval>, r: &Option<Eval>) -> bool {
    ok_tol(rf, r, 0.0)
}

fn ok_tol(rf: Option<&Eval>, r: &Option<Eval>, extra_tol: f64) -> bool {
    let Some(r) = r else { return false };
    if !r.errors.is_empty() || r.volume.is_none_or(|v| v == 0.0) {
        return false;
    }
    if let (Some(rf), Some(lo), Some(hi)) = (rf, r.lo, r.hi) {
        if let (Some(rlo), Some(rhi)) = (rf.lo, rf.hi) {
            let size = (0..3).map(|k| rhi[k] - rlo[k]).fold(f64::NEG_INFINITY, f64::max).max(1.0);
            let tol = REL * size + extra_tol;
            if (0..3).any(|k| lo[k] < rlo[k] - tol || hi[k] > rhi[k] + tol) {
                return false;
            }
        }
    }
    true
}

/// Try a pick for step i: build up to the feature, and go on with it when it is a new solid that
/// can still become the part. Returns true to stop.
#[allow(clippy::too_many_arguments)]
/// The ways a draft or a move face can have been made, most faces first, found by where its
/// faces end up (see the Python `verify.face_moves`): a draft as [face points, a point of its
/// neutral plane, its pull], a move face as [face points, +1 out / -1 in].
pub fn face_moves(f: &Feature, faces: &[Value], lo: Option<[f64; 3]>, hi: Option<[f64; 3]>) -> Vec<Value> {
    let v3 = |v: &Value| -> [f64; 3] { [0, 1, 2].map(|k| v[k].as_f64().unwrap_or(0.0)) };
    let dot = |a: &[f64; 3], b: &[f64; 3]| a[0] * b[0] + a[1] * b[1] + a[2] * b[2];
    let near = |a: &[f64; 3], b: &[f64; 3]| (0..3).map(|k| (a[k] - b[k]).abs()).fold(0.0, f64::max) < 1e-5;
    let size = match (lo, hi) {
        (Some(l), Some(h)) => (0..3).map(|k| h[k] - l[k]).fold(1.0, f64::max),
        _ => 1000.0,
    };
    let tol = 1e-6 * size + 1e-4;
    let fin = &f.final_planes;
    let faces: Vec<([f64; 3], [f64; 3])> = faces.iter().map(|x| (v3(&x["plane_normal"]), v3(&x["point"]))).collect();
    if f.kind == "draft" {
        let t = f.draft_deg.unwrap_or(0.0).to_radians();
        // (axis, sign, level as round(level, 4)) -> points, in the order first found
        let mut groups: Vec<((usize, i64, i64), f64, Vec<[f64; 3]>)> = Vec::new();
        for (m, q) in &faces {
            for ax in 0..3 {
                if m[ax].abs() > 1e-6 {
                    continue;
                }
                for s in [1i64, -1] {
                    let mut e = [0.0; 3];
                    e[ax] = s as f64;
                    let n = [0, 1, 2].map(|k| m[k] * t.cos() + e[k] * t.sin());
                    for (nn, r) in fin {
                        if !near(nn, &n) {
                            continue;
                        }
                        let h = dot(&n, &[r[0] - q[0], r[1] - q[1], r[2] - q[2]]) / t.sin();
                        let level = q[ax] + s as f64 * h;
                        if let (Some(l), Some(hh)) = (lo, hi) {
                            if !(l[ax] - tol <= level && level <= hh[ax] + tol) {
                                continue;
                            }
                        }
                        let key = (ax, s, (crate::features::py_round(level, 4) * 1e4).round() as i64);
                        let gi = match groups.iter().position(|g| g.0 == key) {
                            Some(gi) => gi,
                            None => {
                                groups.push((key, crate::features::py_round(level, 4), Vec::new()));
                                groups.len() - 1
                            }
                        };
                        if !groups[gi].2.iter().any(|p| near(p, q)) {
                            groups[gi].2.push(*q);
                        }
                    }
                }
            }
        }
        // most faces first; ties in key order (as the Python's sorted dict items)
        groups.sort_by(|a, b| b.2.len().cmp(&a.2.len()).then(a.0.cmp(&b.0)));
        return groups
            .into_iter()
            .map(|((ax, s, _), level, pts)| {
                let mut o = [0.0; 3];
                o[ax] = level;
                let mut pull = [0.0; 3];
                pull[ax] = s as f64;
                json!([pts, o, pull])
            })
            .collect();
    }
    let d = f.move_mm.unwrap_or(0.0);
    let (mut strict, mut loose): (Vec<Vec<[f64; 3]>>, Vec<Vec<[f64; 3]>>) = (vec![vec![], vec![]], vec![vec![], vec![]]);
    for (m, q) in &faces {
        let here = dot(m, q);
        let stays = fin.iter().any(|(nn, r)| near(nn, m) && (dot(nn, r) - here).abs() < tol);
        for (si, sgn) in [1.0, -1.0].into_iter().enumerate() {
            if fin.iter().any(|(nn, r)| near(nn, m) && (dot(nn, r) - here - sgn * d).abs() < tol) {
                loose[si].push(*q);
                if !stays {
                    strict[si].push(*q);
                }
            }
        }
    }
    let mut out: Vec<(Vec<[f64; 3]>, f64, bool)> = Vec::new();
    for (si, sgn) in [1.0, -1.0].into_iter().enumerate() {
        for (pts, st) in [(&strict[si], true), (&loose[si], false)] {
            if !pts.is_empty() && !out.iter().any(|o| &o.0 == pts && o.1 == sgn) {
                out.push((pts.clone(), sgn, st));
            }
        }
    }
    out.sort_by(|a, b| (!a.2).cmp(&!b.2).then(b.0.len().cmp(&a.0.len())));
    out.into_iter().map(|(pts, sgn, _)| json!([pts, sgn as i64])).collect()
}

fn try_pick(ctx: &mut Ctx, sh: &Shared, i: usize, choices: &Choices, p2: Picks, seen: &mut Vec<(i64, i64)>, reach: bool, sink: &mut Sink) -> bool {
    let f = &sh.order[i];
    let (_d, r) = ctx.prefix(choices, &p2, &f.name.clone());
    if !ok_at(ctx, sh, &r, i) {
        return false;
    }
    let r = r.unwrap();
    if reach && !sh.reachable(ctx.rf.as_ref(), &r, i) {
        return false;
    }
    let key = (k6(r.volume), k6(r.area));
    if seen.contains(&key) {
        return false;
    }
    seen.push(key);
    step(ctx, sh, i + 1, choices, &p2, r.volume, sink)
}

#[allow(clippy::too_many_arguments)]
fn step(ctx: &mut Ctx, sh: &Shared, i: usize, choices: &Choices, picks: &Picks, vol: Option<f64>, sink: &mut Sink) -> bool {
    if std::env::var_os("SW2SC_TRACE").is_some() {
        let name = sh.order.get(i).map(|f| f.name.as_str()).unwrap_or("END");
        eprintln!("TRACE t={:.1} i={} {}", ctx.ev.now(), i, name);
    }
    if ctx.late() {
        return false;
    }
    if ctx.box_blocked && !ctx.relax_box {
        return false;
    }
    let at = if i < sh.order.len() { ctx.feats.iter().position(|x| x.name == sh.order[i].name).unwrap_or(0) } else { ctx.feats.len() };
    ctx.reach = Some(ctx.reach.map_or(at, |r| r.max(at)));
    let state = prefix_state(ctx, sh, i, choices, picks);
    if ctx.dead.contains(&state) {
        return false;
    }
    if i == sh.order.len() {
        let d = ctx.design(choices, picks, None);
        return sink(ctx, d);
    }
    let f = sh.order[i].clone();
    let rf = ctx.rf.clone();
    match f.kind.as_str() {
        "boss" | "cut" => {
            let mut seen: Vec<(i64, i64, Vec<i64>)> = Vec::new();
            let at = ctx.feats.iter().position(|x| x.name == f.name).unwrap_or(0);
            let first = !sh.order[..i].iter().any(|x| ["boss", "cut", "revolve", "revcut", "sweep"].contains(&x.kind.as_str()))
                && !ctx.feats[..at].iter().any(|x| x.kind == "import");
            let mut ops: Vec<Option<&str>> = vec![None];
            if let Some(alt) = f.alt_kind.as_deref() {
                if !first {
                    // a boss read as a cut may merge into the body or make one of its own
                    // (SolidWorks' "merge result" unchecked), so both are tried; a name that
                    // says boss is tried as a boss first
                    if alt == "boss" {
                        ops = vec![Some("join"), Some("new_body"), None];
                    } else {
                        ops.push(Some("cut"));
                    }
                }
            }
            if f.from_face {
                // its sketch has no curves of its own (model edges it selects): an extrude of a face
                // of the body so far, each flat one tried, both ways (see the Python)
                if first || at == 0 {
                    return false;
                }
                let prev = ctx.feats[at - 1].name.clone();
                let d_pre = ctx.design(choices, picks, Some(&prev));
                let faces: Vec<Value> = ctx.body_faces(&d_pre).into_iter().filter(|x| x.get("plane_normal").is_some_and(|n| !n.is_null())).take(16).collect();
                let mut unchanged: Option<(Choices, Picks, Option<f64>)> = None;
                for x in &faces {
                    for opt in ["positive", "negative"] {
                        for op in &ops {
                            let mut c2 = choices.clone();
                            c2.insert(f.name.clone(), json!([opt, op]));
                            let p2 = picks.with(&format!("face:{}", f.name), json!([x["point"], x["plane_normal"]]));
                            let (_d, r) = ctx.prefix(&c2, &p2, &f.name);
                            if !ok_at(ctx, sh, &r, i) {
                                continue;
                            }
                            let r = r.unwrap();
                            if let Some(vol) = vol {
                                if (r.volume.unwrap_or(0.0) - vol).abs() <= SAME * vol.max(1.0) {
                                    if unchanged.is_none() {
                                        unchanged = Some((c2.clone(), p2.clone(), r.volume));
                                    }
                                    continue;
                                }
                            }
                            if !sh.reachable(rf.as_ref(), &r, i) {
                                continue;
                            }
                            let bx: Vec<i64> = r.lo.iter().chain(r.hi.iter()).flat_map(|a| a.iter().map(|v| k6(Some(*v)))).collect();
                            let key = (k6(r.volume), k6(r.area), bx);
                            if seen.contains(&key) {
                                continue;
                            }
                            seen.push(key);
                            if step(ctx, sh, i + 1, &c2, &p2, r.volume, sink) {
                                return true;
                            }
                        }
                    }
                }
                if seen.is_empty() {
                    if let Some((c2, p2, v)) = unchanged {
                        return step(ctx, sh, i + 1, &c2, &p2, v, sink);
                    }
                    ctx.dead.insert(state.clone());
                }
                return false;
            }
            // no depth in the file: through all, or up to a flat face of the body so far
            let mut tos: Vec<Option<Value>> = vec![None];
            if (f.end_type == Some(4) || f.end_type == Some(5) || f.through_all) && !first {
                let d0 = ctx.design(choices, picks, None);
                let faces = ctx.body_faces(&d0);
                let planar: Vec<&Value> = faces.iter().filter(|x| x.get("plane_normal").is_some_and(|n| !n.is_null())).collect();
                // SolidWorks' Up To Surface (4) and Offset From Surface (5) name the surface they
                // end at: try those faces first (and, for a named end condition, only those)
                let mut named: Vec<Value> = Vec::new();
                if (f.end_type == Some(4) || f.end_type == Some(5)) && !f.end_faces.is_empty() {
                    let by: HashMap<String, u64> = d0["features"].as_array().map(|a| a.iter().filter_map(|g| Some((g["name"].as_str()?.to_string(), g["id"].as_u64()?))).collect()).unwrap_or_default();
                    for (_kind, fid, ent) in &f.end_faces {
                        let Some(src) = ctx.feats.iter().find(|x| x.fid == *fid).map(|x| x.name.clone()) else { continue };
                        let Some(&d_id) = by.get(&src) else { continue };
                        for x in &planar {
                            let nm = x["name"].as_str().unwrap_or("");
                            if !nm.starts_with(&format!("F{}:", d_id)) {
                                continue;
                            }
                            let head = nm.split('#').next().unwrap_or("").split('@').next().unwrap_or("");
                            let ok = (*ent == 1 && (head.starts_with(&format!("F{}:top", d_id)) || head.starts_with(&format!("F{}:bottom", d_id))))
                                || (*ent == 0 && head.starts_with(&format!("F{}:start", d_id)));
                            if ok {
                                let pt = x["point"].clone();
                                if !named.contains(&pt) {
                                    named.push(pt);
                                }
                            }
                        }
                    }
                }
                if !named.is_empty() {
                    tos.extend(named.into_iter().map(Some));
                } else if ctx.exotic && f.end_type != Some(4) {
                    // the file's named end faces stay in the first pass; guessing every flat
                    // face is a fallback, one kernel call apiece
                    tos.extend(planar.iter().take(16).map(|x| Some(x["point"].clone())));
                }
            }
            // the sketch plane's normal: an Offset From Surface end is offset by its depth from
            // the face it names, along the extrude direction
            let sk_n: Option<[f64; 3]> = ctx.by_fname(f.profile.as_deref().unwrap_or("")).cloned().and_then(|sk_f| {
                let sk = sk_f.sketch.as_ref()?;
                if sk.planes.is_empty() {
                    return None;
                }
                Some((sk.planes[ctx.planes.get(&sk_f.name).copied().unwrap_or(0).min(sk.planes.len() - 1)].0).0[2])
            });
            // a boss through all reaches as far as the body does: the distance from its sketch
            // plane to the body's box
            let mut spans: HashMap<&str, f64> = HashMap::new();
            if i > 0 && f.through_all && !first && f.kind == "boss" {
                let prev = sh.order[i - 1].name.clone();
                let (_d0, r0) = ctx.prefix(choices, picks, &prev);
                let sk_f = ctx.by_fname(f.profile.as_deref().unwrap_or("")).cloned();
                if let (Some(r0), Some(sk_f)) = (r0, sk_f) {
                    let sk = sk_f.sketch.as_ref().unwrap();
                    if let (Some(lo), Some(hi), false) = (r0.lo, r0.hi, sk.planes.is_empty()) {
                        let pl = &sk.planes[ctx.planes.get(&sk_f.name).copied().unwrap_or(0).min(sk.planes.len() - 1)];
                        let ([_x, _y, n], t) = pl.0;
                        let o = [t[0] * 1000.0, t[1] * 1000.0, t[2] * 1000.0];
                        let mut reach = Vec::new();
                        for a in [lo[0], hi[0]] {
                            for b in [lo[1], hi[1]] {
                                for c in [lo[2], hi[2]] {
                                    reach.push((a - o[0]) * n[0] + (b - o[1]) * n[1] + (c - o[2]) * n[2]);
                                }
                            }
                        }
                        let up = reach.iter().copied().fold(f64::NEG_INFINITY, f64::max);
                        let down = -reach.iter().copied().fold(f64::INFINITY, f64::min);
                        spans.insert("positive", up);
                        spans.insert("negative", down);
                        spans.insert("symmetric", 2.0 * up.max(down));
                    }
                }
            }
            // a sketch whose plane reads through the origin may be on a face of the body so far
            // whose plane wasn't stored: it is tried from each side of the body's box along its normal
            let mut starts: Vec<f64> = Vec::new();
            if ctx.exotic && i > 0 && !first && !f.through_all && f.depth_mm.is_some_and(|d| d != 0.0) {
                let sk_f = ctx.by_fname(f.profile.as_deref().unwrap_or("")).cloned();
                let pl = sk_f.as_ref().and_then(|x| {
                    let sk = x.sketch.as_ref()?;
                    (!sk.planes.is_empty()).then(|| sk.planes[ctx.planes.get(&x.name).copied().unwrap_or(0).min(sk.planes.len() - 1)].0)
                });
                if let Some(([_x, _y, n], t)) = pl.filter(|p| p.1.iter().all(|c| c.abs() < 1e-12)) {
                    let _ = t;
                    let prev = sh.order[i - 1].name.clone();
                    let (d_pre, r0) = ctx.prefix(choices, picks, &prev);
                    if let Some((Some(lo), Some(hi))) = r0.map(|r| (r.lo, r.hi)) {
                        let mut along = Vec::new();
                        for a in [lo[0], hi[0]] {
                            for b in [lo[1], hi[1]] {
                                for c in [lo[2], hi[2]] {
                                    along.push(a * n[0] + b * n[1] + c * n[2]);
                                }
                            }
                        }
                        let up = along.iter().copied().fold(f64::NEG_INFINITY, f64::max);
                        let down = along.iter().copied().fold(f64::INFINITY, f64::min);
                        // the sides of the body's box, then its flat faces parallel to the sketch (a
                        // pocket's floor), at most 8
                        let mut cands = vec![up, down];
                        if !d_pre.is_null() {
                            for x in ctx.body_faces(&d_pre) {
                                let Some(pn) = x.get("plane_normal").and_then(Value::as_array) else { continue };
                                let pn: Vec<f64> = pn.iter().filter_map(Value::as_f64).collect();
                                let pt: Vec<f64> = x.get("point").and_then(Value::as_array).map(|a| a.iter().filter_map(Value::as_f64).collect()).unwrap_or_default();
                                if pn.len() == 3 && pt.len() == 3 && (pn[0] * n[0] + pn[1] * n[1] + pn[2] * n[2]).abs() > 1.0 - 1e-9 {
                                    cands.push(pt[0] * n[0] + pt[1] * n[1] + pt[2] * n[2]);
                                }
                            }
                        }
                        for v in cands {
                            if v.abs() > 1e-6 && starts.iter().all(|w| (v - w).abs() > 1e-6) && starts.len() < 8 {
                                starts.push(v);
                            }
                        }
                    }
                }
            }
            // a boss can't reach past the part: loops of its sketch that do (a stray circle read
            // with the outline) are also tried left out, all together
            let mut drops: Vec<Option<Vec<String>>> = vec![None];
            if f.kind == "boss" && !f.thin_mm.is_some_and(|t| t != 0.0) {
                if let Some(sk_f) = ctx.by_fname(f.profile.as_deref().unwrap_or("")).cloned() {
                    let sk = sk_f.sketch.as_ref().unwrap();
                    if !sk.planes.is_empty() {
                        let pl = sk.planes[ctx.planes.get(&sk_f.name).copied().unwrap_or(0).min(sk.planes.len() - 1)].0;
                        let out_ids = outside_loops(sk, &pl, rf.as_ref());
                        if !out_ids.is_empty() && design::loops(sk).iter().any(|(ids, _)| !ids.iter().any(|c| out_ids.contains(c))) {
                            drops.push(Some(out_ids));
                        }
                    }
                }
            }
            let sides: Vec<Option<&str>> = if f.thin_mm.is_some_and(|t| t != 0.0) { vec![Some("center"), Some("inside"), Some("outside")] } else { vec![None] };
            // For a cut, the side of its sketch plane that holds material is the side the solid's
            // centre of mass is on: cutting toward it first skips the direction that removes
            // nothing. When the sketch sits on a face of the body so far, the face's outward
            // normal says which side is empty (a pocket's floor has material below it, though
            // the bulk of the part is above).
            let mut opts: Vec<&str> = if f.mid_plane { vec!["symmetric"] } else { vec!["positive", "negative", "symmetric"] };
            if f.kind == "cut" && !f.mid_plane && !first && f.profile.is_some() {
                if let Some(sk_f) = ctx.by_fname(f.profile.as_deref().unwrap_or("")).cloned() {
                    if let Some(pl) = sk_f.sketch.as_ref().filter(|s| !s.planes.is_empty()).map(|s| s.planes[ctx.planes.get(&sk_f.name).copied().unwrap_or(0).min(s.planes.len() - 1)].0) {
                        let prev = sh.order[i - 1].name.clone();
                        let d_prev = ctx.design(choices, picks, Some(&prev));
                        let ([ax, ay, n], t) = pl;
                        let p0 = [t[0] * 1000.0, t[1] * 1000.0, t[2] * 1000.0];
                        let mut pts: Vec<[f64; 3]> = Vec::new();
                        for (_ids, poly) in design::loops(sk_f.sketch.as_ref().unwrap()) {
                            for &(u, v) in &poly {
                                pts.push([0, 1, 2].map(|k| (t[k] + u * ax[k] + v * ay[k]) * 1000.0));
                            }
                        }
                        let pc = (!pts.is_empty()).then(|| [0, 1, 2].map(|k| pts.iter().map(|p| p[k]).sum::<f64>() / pts.len() as f64));
                        let mut best: Option<(f64, f64)> = None;
                        for face in ctx.body_faces(&d_prev) {
                            let (Some(fnv), Some(fpv)) = (face.get("plane_normal").filter(|v| !v.is_null()), face.get("point").filter(|v| !v.is_null())) else { continue };
                            let (fn3, fp) = (v3(fnv), v3(fpv));
                            if (0..3).map(|k| fn3[k] * n[k]).sum::<f64>().abs() < 1.0 - 1e-6 {
                                continue;
                            }
                            if (0..3).map(|k| (fp[k] - p0[k]) * n[k]).sum::<f64>().abs() > 0.05 {
                                continue;
                            }
                            let fc = face.get("centroid").filter(|v| !v.is_null()).map(v3).unwrap_or(fp);
                            let dist = match pc {
                                Some(pc) => (0..3).map(|k| (fc[k] - pc[k]).powi(2)).sum::<f64>(),
                                None => 0.0,
                            };
                            let dot = (0..3).map(|k| fn3[k] * n[k]).sum::<f64>();
                            if best.is_none_or(|(bd, _)| dist < bd) {
                                best = Some((dist, dot));
                            }
                        }
                        let mut side: Option<f64> = best.map(|(_, dot)| if dot > 0.0 { -1.0 } else { 1.0 });
                        if side.is_none() {
                            let r_prev = ctx.eval_design(&d_prev);
                            if let Some(com) = r_prev.and_then(|r| r.com) {
                                side = Some((0..3).map(|k| (com[k] - p0[k]) * n[k]).sum::<f64>());
                            }
                        }
                        if let Some(side) = side.filter(|s| s.abs() > 1e-6) {
                            opts = if side > 0.0 { vec!["positive", "negative", "symmetric"] } else { vec!["negative", "positive", "symmetric"] };
                        }
                    }
                }
            }
            let mut unchanged: Option<(Choices, Picks, Option<f64>)> = None;
            let mut any_way = false;
            // a cut may keep its profile and take the rest (SolidWorks' flip side to cut): tried last
            let flips: Vec<bool> = if ctx.exotic && f.kind == "cut" && !first && !f.thin_mm.is_some_and(|t| t != 0.0) { vec![false, true] } else { vec![false] };
            // a cut whose sketch plane's frame reads either way round: the other turn puts its
            // tool on the plane origin's other side
            let frames: Vec<bool> = if ctx.exotic && f.kind == "cut" && !first && f.profile.is_some() { vec![false, true] } else { vec![false] };
            for &fr in &frames {
            for &fl in &flips {
                for side in &sides {
                    for to in &tos {
                        for op in &ops {
                            // An extrude from its recorded plane is tried for every direction
                            // before the inferred start offsets (a start offset can yield the
                            // same volume and area from the wrong place).
                            let start_choices = std::iter::once(None).chain(starts.iter().map(|s| Some(*s))).collect::<Vec<_>>();
                            for st in start_choices {
                            for &opt in &opts {
                                let mut sps: Vec<Option<f64>> = vec![None];
                                if let Some(&s) = spans.get(opt).filter(|s| **s > 1e-6) {
                                    sps.push(Some(s));
                                }
                                for sp in sps {
                                for dr in &drops {
                                    if ctx.box_blocked && !ctx.relax_box {
                                        return false;
                                    }
                                    let dr = dr.clone();
                                    if fl && (to.is_some() || dr.is_some()) {
                                        continue;
                                    }
                                    if dr.is_some() && to.is_some() {
                                        continue;
                                    }
                                    if to.is_some() && (opt == "symmetric" || sp.is_some()) {
                                        continue;
                                    }
                                    if st.is_some() && (to.is_some() || sp.is_some()) {
                                        continue;
                                    }
                                    let mut c2 = choices.clone();
                                    c2.insert(f.name.clone(), json!([opt, op]));
                                    let mut p_to = picks.clone();
                                    if let Some(to) = to {
                                        let mut tp = to.clone();
                                        if f.end_type == Some(5) && (opt == "positive" || opt == "negative") {
                                            if let (Some(n), Some(d)) = (sk_n, f.depth_mm.filter(|d| *d != 0.0)) {
                                                let sgn = if opt == "positive" { 1.0 } else { -1.0 };
                                                if let Some(arr) = tp.as_array_mut() {
                                                    for k in 0..3 {
                                                        if let Some(v) = arr.get(k).and_then(|v| v.as_f64()) {
                                                            arr[k] = json!(v - sgn * d * n[k]);
                                                        }
                                                    }
                                                }
                                            }
                                        }
                                        p_to = p_to.with(&format!("to:{}", f.name), tp);
                                    }
                                    if let Some(sp) = sp {
                                        p_to = p_to.with(&format!("span:{}", f.name), json!(sp));
                                    }
                                    if let Some(st) = st {
                                        p_to = p_to.with(&format!("start:{}", f.name), json!(st));
                                    }
                                    if let Some(dr) = &dr {
                                        p_to = p_to.with(&format!("drop:{}", f.name), json!(dr));
                                    }
                                    if let Some(side) = side {
                                        p_to = p_to.with(&format!("thin:{}", f.name), json!(side));
                                    }
                                    if fl {
                                        p_to = p_to.with(&format!("flipside:{}", f.name), json!(true));
                                    }
                                    if fr {
                                        if let Some(prof) = &f.profile {
                                            p_to = p_to.with(&format!("flipframe:{}", prof), json!(true));
                                        }
                                    }
                                    let (_d, r) = ctx.prefix(&c2, &p_to, &f.name);
                                    if !ok_at(ctx, sh, &r, i) {
                                        continue;
                                    }
                                    let r = r.unwrap();
                                    let v = r.volume.unwrap_or(0.0);
                                    if let Some(vol) = vol {
                                        if (v - vol).abs() <= SAME * vol.max(1.0) {
                                            // a way that changes nothing (a cut pointing away) is
                                            // tried after the ways that do change the solid
                                            if unchanged.is_none() && sh.reachable(rf.as_ref(), &r, i) {
                                                let p_noop = p_to.with(&format!("noop:{}", f.name), json!(true));
                                                unchanged = Some((c2.clone(), p_noop, r.volume));
                                            }
                                            continue;
                                        }
                                    }
                                    if !sh.reachable(rf.as_ref(), &r, i) {
                                        continue;
                                    }
                                    let bx: Vec<i64> = r.lo.iter().chain(r.hi.iter()).flat_map(|a| a.iter().map(|x| k6(Some(*x)))).collect();
                                    let key = (k6(r.volume), k6(r.area), bx);
                                    if seen.contains(&key) {
                                        continue; // the same solid another way: one is enough
                                    }
                                    seen.push(key);
                                    any_way = true;
                                    if step(ctx, sh, i + 1, &c2, &p_to, r.volume, sink) {
                                        return true;
                                    }
                                }
                                }
                            }
                            }
                        }
                    }
                }
            }
            }
            // no way of it changes the solid (a boss inside one before it, from the same sketch):
            // it adds nothing, and the rest goes on from the solid as it was
            if let Some((c2, p_to, v)) = unchanged {
                any_way = true;
                if step(ctx, sh, i + 1, &c2, &p_to, v, sink) {
                    return true;
                }
            }
            if !any_way {
                ctx.dead.insert(state.clone());
            }
            false
        }
        "revolve" | "revcut" => {
            // the sketch, axis and angle come from the feature and its sketch; the outer search
            // chooses between the axes the sketch records and the two directions
            let (_d, r) = ctx.prefix(choices, picks, &f.name);
            if !ok_at(ctx, sh, &r, i) {
                return false;
            }
            let r = r.unwrap();
            if !sh.reachable(rf.as_ref(), &r, i) {
                return false;
            }
            step(ctx, sh, i + 1, choices, picks, r.volume, sink)
        }
        "shell" => {
            // open at each flat face of the body so far (those fitting the face SolidWorks names first)
            let d0 = ctx.design(choices, picks, None);
            let want = want_face(ctx, &f, &d0).map(|(k, id)| (k, id));
            let faces = ctx.body_faces(&d0);
            let mut flat: Vec<&Value> = faces.iter().filter(|x| x.get("plane_normal").is_some_and(|n| !n.is_null())).collect();
            flat.sort_by_key(|x| !fits_face(x, &want));
            let mut seen = Vec::new();
            for face in flat.into_iter().take(16) {
                let p2 = picks.with(&format!("shell:{}", f.name), json!([face["point"]]));
                if try_pick(ctx, sh, i, choices, p2, &mut seen, true, sink) {
                    return true;
                }
            }
            false
        }
        "draft" | "moveface" => {
            // the faces of the body so far that end up as the part's own faces once drafted or moved
            let (d0, r0) = ctx.prefix(choices, picks, &f.name.clone());
            let faces = ctx.body_faces(&d0);
            let flat: Vec<Value> = faces.into_iter().filter(|x| x.get("plane_normal").is_some_and(|n| !n.is_null())).collect();
            let (lo, hi) = r0.as_ref().map_or((None, None), |r| (r.lo, r.hi));
            let v0 = r0.as_ref().and_then(|r| r.volume);
            let mut seen: Vec<(i64, i64)> = Vec::new();
            for opt in face_moves(&f, &flat, lo, hi).into_iter().take(8) {
                let p2 = picks.with(&format!("{}:{}", f.kind, f.name), opt);
                let (_d, r) = ctx.prefix(choices, &p2, &f.name);
                if !ok_at(ctx, sh, &r, i) {
                    continue;
                }
                let r = r.unwrap();
                if !sh.reachable(rf.as_ref(), &r, i) {
                    continue;
                }
                if let (Some(v0), Some(v)) = (v0, r.volume) {
                    if v0 != 0.0 && (v - v0).abs() <= SAME * v0.max(1.0) {
                        continue; // it changed nothing: not those faces
                    }
                }
                let key = (k6(r.volume), k6(r.area));
                if seen.contains(&key) {
                    continue;
                }
                seen.push(key);
                if step(ctx, sh, i + 1, choices, &p2, r.volume, sink) {
                    return true;
                }
            }
            false
        }
        "sweep" | "sweepcut" => {
            let mut seen = Vec::new();
            for swap in [false, true] {
                let p2 = picks.with(&format!("swap:{}", f.name), json!(swap));
                if try_pick(ctx, sh, i, choices, p2, &mut seen, true, sink) {
                    return true;
                }
            }
            false
        }
        "scale" => {
            // about the origin, the centre of mass or the middle of the box of the solid so far
            let mut origins: Vec<Value> = vec![json!([0.0, 0.0, 0.0])];
            if i > 0 {
                let prev = sh.order[i - 1].name.clone();
                if let (_, Some(r0)) = ctx.prefix(choices, picks, &prev) {
                    if let Some(c) = r0.com {
                        origins.push(json!(c));
                    }
                    if let (Some(lo), Some(hi)) = (r0.lo, r0.hi) {
                        origins.push(json!([0, 1, 2].map(|k| (lo[k] + hi[k]) / 2.0)));
                    }
                }
            }
            let mut seen: Vec<(i64, i64)> = Vec::new();
            let mut boxes: Vec<Vec<i64>> = Vec::new();
            for o in origins {
                let p2 = picks.with(&format!("scale:{}", f.name), o);
                let (_d, r) = ctx.prefix(choices, &p2, &f.name);
                if !ok_at(ctx, sh, &r, i) {
                    continue;
                }
                let r = r.unwrap();
                if !sh.reachable(rf.as_ref(), &r, i) {
                    continue;
                }
                let bx: Vec<i64> = r.lo.iter().flat_map(|a| a.iter().map(|x| k6(Some(*x)))).collect();
                let key = (k6(r.volume), k6(r.area));
                if seen.iter().zip(&boxes).any(|(s, b)| *s == key && *b == bx) {
                    continue;
                }
                seen.push(key);
                boxes.push(bx);
                if step(ctx, sh, i + 1, choices, &p2, r.volume, sink) {
                    return true;
                }
            }
            false
        }
        "rib" => {
            // which side of its free edge the wall fills, and whether the ends run on to the body
            let mut seen = Vec::new();
            for (flip, extend) in [(false, true), (true, true), (false, false), (true, false)] {
                let p2 = picks.with(&format!("rib:{}", f.name), json!([flip, extend]));
                if try_pick(ctx, sh, i, choices, p2, &mut seen, true, sink) {
                    return true;
                }
            }
            false
        }
        "dome" => {
            // on a flat face (the area decides its radius)
            let d0 = ctx.design(choices, picks, None);
            let faces = ctx.body_faces(&d0);
            let mut seen = Vec::new();
            for face in &faces {
                let Some(n) = face.get("plane_normal").filter(|n| !n.is_null()) else { continue };
                let n = v3(n);
                let c = face["centroid"].clone();
                let r = (face["area"].as_f64().unwrap_or(0.0) / std::f64::consts::PI).sqrt();
                for sgn in [1.0, -1.0] {
                    let nn = [sgn * n[0], sgn * n[1], sgn * n[2]];
                    let p2 = picks.with(&format!("dome:{}", f.name), json!([c, nn, r]));
                    if try_pick(ctx, sh, i, choices, p2, &mut seen, true, sink) {
                        return true;
                    }
                }
            }
            false
        }
        "pattern" => {
            // what it repeats: SolidWorks stores the seed features themselves, not decoded yet;
            // the file's patterns repeat a run of the features before them, so try each suffix
            // (see the Python). A suffix may include an earlier pattern.
            let mut whats: Vec<Vec<String>> = Vec::new();
            let seq = &sh.order[..i];
            let cutting = |k: &str| ["cut", "revcut", "hole", "sweepcut", "surfcut", "deletebody"].contains(&k);
            let mut starts: Vec<usize> = (0..seq.len()).collect();
            starts.sort_by_key(|&k| (if cutting(&seq[k].kind) { 0 } else { 1 }, -(k as i64)));
            for k in starts {
                let names: Vec<String> = seq[k..].iter().map(|x| x.name.clone()).collect();
                if !names.is_empty() && !whats.contains(&names) {
                    whats.push(names);
                }
            }
            if !f.pattern_seed.is_empty() && f.pattern_seed.iter().all(|n| seq.iter().any(|x| &x.name == n)) {
                // the features the record's seed id list names come first; the suffixes stay as
                // a fallback when that list didn't decode or doesn't build
                let seed = f.pattern_seed.clone();
                whats.retain(|w| w != &seed);
                whats.insert(0, seed);
            }
            let pt = &f.pattern;
            let num = |k: &str| pt.get(k).and_then(Value::as_f64);
            let mut pats: Vec<Value> = Vec::new();
            if pt.get("kind").and_then(Value::as_str) == Some("linear") {
                let axes: Vec<[f64; 3]> = if let Some(path) = &f.path {
                    ctx.by_fname(path).and_then(|x| x.sketch.as_ref()).map(|sk| {
                        let choice = ctx.planes.get(path).copied().unwrap_or(0);
                        crate::features::straight_pattern_directions(sk, choice)
                    }).unwrap_or_default()
                } else {
                    // the pattern's own edges first (a slanted pattern among them), then the axes
                    let mut axes = f.pattern_dirs.clone();
                    axes.extend([[1.0, 0.0, 0.0], [-1.0, 0.0, 0.0], [0.0, 1.0, 0.0], [0.0, -1.0, 0.0], [0.0, 0.0, 1.0], [0.0, 0.0, -1.0]]);
                    let mut seen: Vec<[f64; 3]> = Vec::new();
                    for a in axes {
                        if !seen.contains(&a) {
                            seen.push(a);
                        }
                    }
                    seen
                };
                let int_repr = |x: f64| format!("{}", x.trunc() as i64);
                for a in axes.iter().copied() {
                    let p = json!({"type": "rectangular", "dir1": a.map(|x| round(x, 12)), "count1": int_repr(num("count1").unwrap_or(0.0)), "spacing1": repr(num("spacing1").unwrap_or(0.0))});
                    if num("count2").is_some_and(|c| c.trunc() as i64 > 1) && num("spacing2").is_some_and(|s| s != 0.0) {
                        for a2 in axes.iter().copied() {
                            if (a[0] * a2[0] + a[1] * a2[1] + a[2] * a2[2]).abs() < 1e-9 {
                                let mut q = p.clone();
                                q["dir2"] = json!(a2.map(|x| round(x, 12)));
                                q["count2"] = json!(int_repr(num("count2").unwrap()));
                                q["spacing2"] = json!(repr(num("spacing2").unwrap()));
                                pats.push(q);
                            }
                        }
                    } else {
                        pats.push(p);
                    }
                }
            } else {
                let d0 = ctx.design(choices, picks, None);
                let faces = ctx.body_faces(&d0);
                let mut lines: Vec<([f64; 3], [f64; 3])> =
                    faces.iter().filter_map(|c| c.get("cylinder").filter(|v| !v.is_null()).map(|cy| (v3(&cy["origin"]), v3(&cy["axis"])))).collect();
                lines.extend([([0.0; 3], [1.0, 0.0, 0.0]), ([0.0; 3], [0.0, 1.0, 0.0]), ([0.0; 3], [0.0, 0.0, 1.0])]);
                let n = num("count1").unwrap_or(0.0).trunc() as i64;
                let ang = num("angle").unwrap_or(0.0);
                let mut totals = vec![ang];
                if ang * (n - 1) as f64 <= 360.0 && n > 1 && ang < 360.0 {
                    totals.push(ang * (n - 1) as f64);
                }
                for (o, a) in &lines {
                    for tot in &totals {
                        let pc = json!({"type": "circular", "origin": o.map(|c| round(c, 9)), "axis": a.map(|c| round(c, 12)), "count": n.to_string(), "angle": format!("{} deg", g(*tot))});
                        if !pats.contains(&pc) {
                            pats.push(pc);
                        }
                    }
                }
            }
            // A copy of a seed face that lands outside the part's box cannot be in the part: that
            // direction/sign is wrong, so drop it without a kernel call.
            let rf_bounds: Option<([f64; 3], [f64; 3])> = ctx.rf.as_ref().and_then(|r| r.lo.zip(r.hi));
            let mut box_tol: Option<f64> = None;
            let mut did: HashMap<String, i64> = HashMap::new();
            let mut seed_pts: HashMap<i64, Vec<[f64; 3]>> = HashMap::new();
            let rectangular = pats.iter().any(|p| p.get("type").and_then(Value::as_str) == Some("rectangular"));
            if let (Some((lo, hi)), true) = (rf_bounds, rectangular) {
                let size = (0..3).map(|k| hi[k] - lo[k]).fold(f64::NEG_INFINITY, f64::max).max(1.0);
                box_tol = Some(REL * size + 1e-6);
                let d0 = ctx.design(choices, picks, None);
                if let Some(fs) = d0.get("features").and_then(Value::as_array) {
                    for g in fs {
                        if let (Some(nm), Some(id)) = (g["name"].as_str(), g["id"].as_i64()) {
                            did.insert(nm.to_string(), id);
                        }
                    }
                }
                for face in ctx.body_faces(&d0) {
                    let Some(nm) = face.get("name").and_then(Value::as_str) else { continue };
                    if !nm.starts_with('F') {
                        continue;
                    }
                    let Some(colon) = nm.find(':') else { continue };
                    let Ok(fid) = nm[1..colon].parse::<i64>() else { continue };
                    if let Some(c) = face.get("centroid").filter(|c| c.is_array()) {
                        seed_pts.entry(fid).or_default().push(v3(c));
                    }
                }
            }
            // the reference part's face centroids, for the pattern direction evidence
            let mut near_grid: Option<(f64, HashMap<(i64, i64, i64), Vec<[f64; 3]>>)> = None;
            if rectangular && ctx.rf.is_some() {
                let centroids: Vec<[f64; 3]> = ctx.reference_faces().iter()
                    .filter_map(|fc| fc.get("centroid").filter(|c| c.is_array()).map(v3)).collect();
                if !centroids.is_empty() {
                    let tol = 0.01;
                    let cell = (tol * 2.0_f64).max(0.02);
                    let mut grid: HashMap<(i64, i64, i64), Vec<[f64; 3]>> = HashMap::new();
                    for c in centroids {
                        let key = ((c[0] / cell).floor() as i64, (c[1] / cell).floor() as i64, (c[2] / cell).floor() as i64);
                        grid.entry(key).or_default().push(c);
                    }
                    near_grid = Some((tol, grid));
                }
            }
            let near = |p: [f64; 3]| -> bool {
                let Some((tol, grid)) = &near_grid else { return false };
                let cell = (*tol * 2.0_f64).max(0.02);
                let k = ((p[0] / cell).floor() as i64, (p[1] / cell).floor() as i64, (p[2] / cell).floor() as i64);
                for dx in -1..=1 {
                    for dy in -1..=1 {
                        for dz in -1..=1 {
                            if let Some(cs) = grid.get(&(k.0 + dx, k.1 + dy, k.2 + dz)) {
                                for c in cs {
                                    if (0..3).all(|i| (p[i] - c[i]).abs() <= *tol) {
                                        return true;
                                    }
                                }
                            }
                        }
                    }
                }
                false
            };
            let what_pts = |what: &Vec<String>| -> Vec<[f64; 3]> {
                let mut pts: Vec<[f64; 3]> = Vec::new();
                for nm in what {
                    if let Some(id) = did.get(nm) {
                        if let Some(ps) = seed_pts.get(id) {
                            pts.extend(ps.iter().copied());
                        }
                    }
                }
                pts
            };
            let pat_fits = |p: &Value, what: &Vec<String>| -> bool {
                let (Some(box_tol), Some((lo, hi))) = (box_tol, rf_bounds) else { return true };
                if p.get("type").and_then(Value::as_str) != Some("rectangular") {
                    return true;
                }
                let Some(offs) = crate::pattern::pattern_placements(p) else { return true };
                if offs.is_empty() {
                    return true;
                }
                let pts = what_pts(what);
                if pts.is_empty() {
                    return true;
                }
                for off in &offs {
                    for c in &pts {
                        if (0..3).any(|k| c[k] + off[k] < lo[k] - box_tol || c[k] + off[k] > hi[k] + box_tol) {
                            return false;
                        }
                    }
                }
                true
            };
            // How many of the seed features' faces land on faces of the part when moved by the
            // pattern's copies: the right direction and sign puts every copy on the part.
            let pat_hits = |p: &Value, what: &Vec<String>| -> usize {
                if near_grid.is_none() {
                    return 0;
                }
                let offs: Vec<[f64; 3]> = crate::pattern::pattern_placements(p).unwrap_or_default().into_iter()
                    .filter(|o| o.iter().any(|c| c.abs() > 1e-9)).collect();
                let pts = what_pts(what);
                if offs.is_empty() || pts.is_empty() {
                    return 0;
                }
                let mut hits = 0;
                for off in &offs {
                    for c in &pts {
                        if near([c[0] + off[0], c[1] + off[1], c[2] + off[2]]) {
                            hits += 1;
                        }
                    }
                }
                hits
            };
            // Each way is followed at once (depth first), so a seed that fits is not made to
            // wait for every other seed's patterns to be evaluated first.
            let mut seen = Vec::new();
            for what in &whats {
                if !pats.is_empty() && what.iter().all(|n| picks.get(&format!("noop:{n}")).and_then(Value::as_bool) == Some(true)) {
                    // the pattern repeats only features that changed nothing (a no-op tapped hole)
                    let p2 = picks.with(&format!("pattern:{}", f.name), json!([pats[0], what]));
                    let (_d, r) = ctx.prefix(choices, &p2, &f.name.clone());
                    if ok_at(ctx, sh, &r, i) {
                        if let Some(r) = r {
                            if sh.reachable(ctx.rf.as_ref(), &r, i) && step(ctx, sh, i + 1, choices, &p2, r.volume, sink) {
                                return true;
                            }
                        }
                    }
                    continue;
                }
                let mut fits: Vec<&Value> = pats.iter().filter(|x| pat_fits(x, what)).take(40).collect();
                if near_grid.is_some() && fits.len() > 1 {
                    let mut scored: Vec<(usize, usize, &Value)> = fits.iter().enumerate()
                        .map(|(k, x)| (pat_hits(x, what), k, *x)).collect();
                    if scored.iter().any(|(h, _, _)| *h > 0) {
                        // the directions whose copies land on the part's own faces first; a
                        // direction whose copies land on none of them is not the pattern's
                        scored.retain(|(h, _, _)| *h > 0);
                        scored.sort_by_key(|(h, k, _)| (std::cmp::Reverse(*h), *k));
                        fits = scored.into_iter().map(|(_, _, x)| x).collect();
                    }
                }
                for p in fits {
                    let p2 = picks.with(&format!("pattern:{}", f.name), json!([p, what]));
                    let (_d, r) = ctx.prefix(choices, &p2, &f.name.clone());
                    if !ok_at(ctx, sh, &r, i) {
                        continue;
                    }
                    let r = r.unwrap();
                    if !sh.reachable(ctx.rf.as_ref(), &r, i) {
                        continue;
                    }
                    let key = (k6(r.volume), k6(r.area));
                    if seen.contains(&key) {
                        continue;
                    }
                    seen.push(key);
                    if step(ctx, sh, i + 1, choices, &p2, r.volume, sink) {
                        return true;
                    }
                }
            }
            false
        }
        "thread" => {
            // on a cylinder of the body so far about its size, from either end
            let d0 = ctx.design(choices, picks, None);
            let faces = ctx.body_faces(&d0);
            let r_major = f.thread.get("diameter").and_then(Value::as_f64).unwrap_or(0.0) / 2.0;
            let mut seen = Vec::new();
            for face in &faces {
                let Some(cyl) = face.get("cylinder").filter(|c| !c.is_null()) else { continue };
                let rad = cyl["radius"].as_f64().unwrap_or(0.0);
                if !(0.7 * r_major <= rad && rad <= 1.05 * r_major) {
                    continue;
                }
                let (ax, c, pt) = (v3(&cyl["axis"]), v3(&face["centroid"]), v3(&face["point"]));
                let h = face["area"].as_f64().unwrap_or(0.0) / (2.0 * std::f64::consts::PI * rad);
                let along: f64 = (0..3).map(|k| (pt[k] - c[k]) * ax[k]).sum();
                let rim = [0, 1, 2].map(|k| pt[k] - along * ax[k]);
                for sgn in [1.0, -1.0] {
                    let start = [0, 1, 2].map(|k| rim[k] + sgn * (h / 2.0 - 1e-3) * ax[k]);
                    let p2 = picks.with(&format!("thread:{}", f.name), json!([pt, start]));
                    if try_pick(ctx, sh, i, choices, p2, &mut seen, true, sink) {
                        return true;
                    }
                }
            }
            false
        }
        "mirror" => {
            let solid: Vec<&Feature> = sh.order[..i].iter().filter(|x| ["boss", "cut", "hole", "fillet", "chamfer"].contains(&x.kind.as_str())).collect();
            let last_boss = solid.iter().enumerate().filter(|(_, x)| x.kind == "boss").map(|(k, _)| k).max().unwrap_or(0);
            let names = |s: &[&Feature]| s.iter().map(|x| x.name.clone()).collect::<Vec<_>>();
            let sets = [names(&solid[(last_boss + 1).min(solid.len())..]), names(&solid[1.min(solid.len())..]), names(&solid[solid.len().saturating_sub(1)..])];
            let mut whats: Vec<Value> = Vec::new();
            for (k, s) in sets.iter().enumerate() {
                if !s.is_empty() && !sets[..k].contains(s) {
                    whats.push(json!(s));
                }
            }
            whats.push(json!("body"));
            let planes = mirror_planes(ctx, &f, choices, picks);
            let mut seen = Vec::new();
            for what in &whats {
                for plane in &planes {
                    let p2 = picks.with(&format!("mirror:{}", f.name), json!([plane, what]));
                    if try_pick(ctx, sh, i, choices, p2, &mut seen, true, sink) {
                        return true;
                    }
                }
            }
            false
        }
        "split" => {
            // each tool it may be (the planes its record names, else each straight line of its
            // sketch), keeping both pieces, the first or the second
            let mut tools: Vec<Value> = Vec::new();
            for ([x, y, _n], t) in &f.mirror_planes {
                let o = [t[0] * 1000.0, t[1] * 1000.0, t[2] * 1000.0].map(|c| round(c, 9));
                let pl = json!({"origin": o, "x_dir": x.map(|c| round(c, 12)), "y_dir": y.map(|c| round(c, 12))});
                let tl = json!({"plane": pl});
                if !tools.contains(&tl) {
                    tools.push(tl);
                }
            }
            if let Some(sk) = f.profile.as_deref().and_then(|p| ctx.by_fname(p)).and_then(|x| x.sketch.clone()) {
                tools.extend((0..sk.lines.len()).filter(|n| !sk.construction.contains(n)).map(|n| json!({"line": format!("l{}", n + 1)})));
            }
            let mut seen = Vec::new();
            for tool in &tools {
                for keep in [Value::Null, json!(0), json!(1)] {
                    let p2 = picks.with(&format!("split:{}", f.name), json!([tool, keep]));
                    if try_pick(ctx, sh, i, choices, p2, &mut seen, true, sink) {
                        return true;
                    }
                }
            }
            false
        }
        "surfcut" => {
            // the splits are deterministic (one per sheet); the pieces all stay for the delete
            let (_d, r) = ctx.prefix(choices, picks, &f.name.clone());
            if !ok_at(ctx, sh, &r, i) {
                return false;
            }
            let r = r.unwrap();
            if !sh.reachable(ctx.rf.as_ref(), &r, i) {
                return false;
            }
            step(ctx, sh, i + 1, choices, picks, r.volume, sink)
        }
        "deletebody" => {
            // which body or bodies it removed: the split-off pieces (one cut can leave several),
            // any one body, or the cutting sheets
            let (_d, r0) = ctx.prefix(choices, picks, &f.name.clone());
            let names: Vec<String> = r0.map(|r| r.bodies).unwrap_or_default();
            let mut cands: Vec<Value> = names.iter().map(|n| json!([n])).collect();
            let offcuts: Vec<&String> = names.iter().filter(|n| n.contains("(1)")).collect();
            if offcuts.len() > 1 {
                cands.insert(0, json!(offcuts));
            }
            let mut seen = Vec::new();
            for gone in cands {
                let p2 = picks.with(&format!("deletebody:{}", f.name), gone);
                if try_pick(ctx, sh, i, choices, p2, &mut seen, true, sink) {
                    return true;
                }
            }
            false
        }
        "hole" => {
            // blind or through all, drilled one way or the other, at which of its sketch's points
            let mut seen: Vec<(i64, i64)> = Vec::new();
            let mut unchanged: Option<(Picks, Option<f64>)> = None;
            let mut opts: Vec<(Picks, bool)> = Vec::new();
            if !f.points3d.is_empty() {
                // 3D-placed: each point's axis is the solid's own (no point sets to choose)
                for (a, c) in [(false, false), (false, true), (true, false), (true, true)] {
                    opts.push((picks.with(&format!("hole:{}", f.name), json!([a, c])), a));
                }
            } else {
                let sk = ctx.by_fname(f.profile.as_deref().unwrap_or("")).and_then(|x| x.sketch.clone()).unwrap();
                let mut ids: Vec<u32> = sk.points.keys().copied().collect();
                ids.sort();
                let mut uniq: Vec<((i64, i64), u32)> = Vec::new();
                for pid in ids {
                    let (u, v) = sk.points[&pid];
                    let key = ((round(u, 9) * 1e9).round() as i64, (round(v, 9) * 1e9).round() as i64);
                    if !uniq.iter().any(|x| x.0 == key) {
                        uniq.push((key, pid));
                    }
                }
                let keep: BTreeSet<u32> = uniq.iter().map(|x| x.1).collect();
                let flag = |p: &u32| sk.point_flags.get(p).copied();
                let cands = [
                    keep.iter().filter(|p| flag(p) == Some(2)).copied().collect::<BTreeSet<_>>(),
                    keep.iter().filter(|p| matches!(flag(p), Some(1) | Some(2))).copied().collect(),
                    keep.iter().filter(|p| flag(p) == Some(1)).copied().collect(),
                    // a point the user placed has a non-zero flag (1, 2, and 4 seen: a Hole
                    // Wizard's second point); solidworks-made points (0) are the face's corners
                    keep.iter().filter(|p| flag(p).is_some_and(|f| f != 0)).copied().collect(),
                    keep.clone(),
                ];
                let mut sets: Vec<BTreeSet<u32>> = Vec::new();
                for (k, s) in cands.iter().enumerate() {
                    if !s.is_empty() && !cands[..k].contains(s) {
                        sets.push(s.clone());
                    }
                }
                for s in &sets {
                    for (a, c) in [(false, false), (false, true), (true, false), (true, true)] {
                        opts.push((picks.with(&format!("hole:{}", f.name), json!([a, c])).with(&format!("holepts:{}", f.name), json!(s)), a));
                    }
                }
            }
            for (p2, through) in opts {
                if through && !f.hole.contains_key("depth") && !seen.is_empty() {
                    break; // (the Python's break leaves the hole's loop)
                }
                let (_d, r) = ctx.prefix(choices, &p2, &f.name);
                if !ok_at(ctx, sh, &r, i) {
                    continue;
                }
                let r = r.unwrap();
                if let Some(vol) = vol {
                    if r.volume.unwrap_or(0.0) >= vol - SAME * vol.max(1.0) {
                        // a hole that cuts nothing (its placement misses the body, as a 3D-placed
                        // tapped hole can): the solid goes on as it was
                        if unchanged.is_none() {
                            let p_noop = p2.with(&format!("noop:{}", f.name), json!(true));
                            unchanged = Some((p_noop, r.volume));
                        }
                        continue;
                    }
                }
                let key = (k6(r.volume), k6(r.area));
                if seen.contains(&key) {
                    continue;
                }
                seen.push(key);
                if step(ctx, sh, i + 1, choices, &p2, r.volume, sink) {
                    return true;
                }
            }
            if seen.is_empty() {
                if let Some((p2, v)) = unchanged {
                    return step(ctx, sh, i + 1, choices, &p2, v, sink);
                }
            }
            false
        }
        _ => {
            // a fillet or chamfer: each edge set that fits, both sides for a one-sided chamfer.
            // The design up to the previous feature is the one already evaluated for this step:
            // sketches after it don't change the solid.
            let mut d = if i > 0 {
                ctx.design(choices, picks, Some(&sh.order[i - 1].name))
            } else {
                let d = ctx.design(choices, picks, None);
                let pending = d.get("pending").and_then(Value::as_str).map(String::from);
                if pending.as_deref() != Some(f.name.as_str()) {
                    return false;
                }
                d
            };
            if let Some(o) = d.as_object_mut() {
                o.remove("pending");
            }
            let known = picks.known.clone();
            let faces = if f.kind == "chamfer" { ctx.body_faces(&d) } else { Vec::new() };
            let flips = flips_for(&f, 1e-6);
            let asymmetric = flips.len() > 1;
            let (cands, full) = fillets::candidates_full(&d, &f, ctx.feats, ctx.ev, known.as_deref().map(|v| v.as_slice()));
            // the first pass keeps the two best edge sets per blend; the second pass still tries
            // every candidate, so a blend that isn't scored first is never lost
            let cand_limit = if ctx.exotic { MAX_FILLET_CHOICES } else { 1.min(MAX_FILLET_CHOICES) };
            for (edges, amaps) in cands.into_iter().take(cand_limit) {
                let amaps = Rc::new(amaps);
                // SolidCraft picks a one-sided chamfer's reference face per edge from the face
                // normal; edges facing different ways need their own flip, so split them into
                // normal-sign groups and try each flip assignment (preferred ones first).
                let mut variants: Vec<Vec<(Vec<(Value, String)>, bool)>> = Vec::new();
                if asymmetric && f.kind == "chamfer" {
                    if let Some(vs) = fillets::chamfer_variants(&edges, &faces) {
                        for v in vs {
                            let mut groups: Vec<(Vec<(Value, String)>, bool)> = Vec::new();
                            for g in v.as_array().cloned().unwrap_or_default() {
                                let eds: Vec<(Value, String)> = g["edges"].as_array().cloned().unwrap_or_default().iter()
                                    .filter_map(|e| {
                                        let a = e.as_array()?;
                                        Some((a.first()?.clone(), a.get(1)?.as_str()?.to_string()))
                                    }).collect();
                                groups.push((eds, g["flip"].as_bool().unwrap_or(false)));
                            }
                            variants.push(groups);
                        }
                    }
                }
                if variants.is_empty() {
                    variants = flips.iter().map(|&flip| vec![(edges.clone(), flip)]).collect();
                }
                for groups in variants {
                    let only = if groups.len() == 1 { Some(groups[0].1) } else { None };
                    let mut p2 = picks.with(&f.name, edges_value(&edges))
                        .with(&format!("flip:{}", f.name), json!(only.unwrap_or(groups[0].1)));
                    if asymmetric {
                        let split: Vec<Value> = groups.iter()
                            .map(|(es, fl)| json!({"edges": edges_value(es), "flip": fl}))
                            .collect();
                        p2 = p2.with(&format!("splitflip:{}", f.name), Value::Array(split));
                    }
                    p2.known = Some(amaps.clone());
                    // A concave-edge chamfer adds material, which SolidCraft's chamfer cannot
                    // make. `chamfer_fills` returns None unless every edge is a flat concave
                    // edge, so when every group fills we skip the native attempt that would only
                    // fail a kernel call. (Split groups each have their own flip; merge their
                    // wedges into one fill.)
                    let mut fill: Option<Value> = None;
                    if f.kind == "chamfer" {
                        let parts: Vec<Option<Value>> = groups.iter()
                            .map(|(es, fl)| fillets::chamfer_fills(&d, &f, es, *fl, &faces, &full))
                            .collect();
                        if !parts.is_empty() && parts.iter().all(Option::is_some) {
                            let parts: Vec<Value> = parts.into_iter().flatten().collect();
                            fill = fillets::merge_fills(&parts);
                        }
                    }
                    if let Some(fill) = fill {
                        let p3 = p2.with(&format!("fillchamfer:{}", f.name), fill);
                        let (_d3, r3) = ctx.prefix(choices, &p3, &f.name);
                        if ok_at(ctx, sh, &r3, i) && sh.reachable(rf.as_ref(), r3.as_ref().unwrap(), i)
                            && step(ctx, sh, i + 1, choices, &p3, r3.unwrap().volume, sink)
                        {
                            return true;
                        }
                    } else {
                        let (_d, r) = ctx.prefix(choices, &p2, &f.name);
                        if ok_at(ctx, sh, &r, i) && sh.reachable(rf.as_ref(), r.as_ref().unwrap(), i)
                            && step(ctx, sh, i + 1, choices, &p2, r.unwrap().volume, sink)
                        {
                            return true;
                        }
                    }
                }
            }
            false
        }
    }
}


#[cfg(test)]
mod tests {
    use super::*;
    use crate::features::Sketch;

    struct EvalAll;
    impl crate::verify::Evaluator for EvalAll {
        fn evaluate(&mut self, _design: &Value) -> Option<crate::verify::Eval> {
            Some(crate::verify::Eval { volume: Some(100.0), area: Some(100.0), ..Default::default() })
        }
        fn edges(&mut self, _design: &Value) -> Option<Value> { Some(json!([])) }
        fn faces(&mut self, _design: &Value) -> Option<Value> { Some(json!([])) }
        fn difference_volume(&mut self, _target: &Value, _tool: &Value) -> Option<f64> { Some(0.0) }
        fn now(&self) -> f64 { 0.0 }
    }

    struct RejectShape;
    impl crate::verify::Evaluator for RejectShape {
        fn evaluate(&mut self, _design: &Value) -> Option<crate::verify::Eval> {
            Some(crate::verify::Eval { volume: Some(100.0), area: Some(100.0), ..Default::default() })
        }
        fn edges(&mut self, _design: &Value) -> Option<Value> { Some(json!([])) }
        fn faces(&mut self, _design: &Value) -> Option<Value> { Some(json!([])) }
        fn difference_volume(&mut self, _target: &Value, _tool: &Value) -> Option<f64> { None }
        fn now(&self) -> f64 { 0.0 }
    }

    #[test]
    fn through_all_after_import_does_not_use_previous_feature() {
        let mut imported = Feature::new("import", "Imported Body", 0, "moBaseBody_c");
        imported.import_body = Some(vec![]);
        let mut sketch = Sketch::new("Sketch1", 1);
        sketch.add_plane(&(crate::features::FRONT, [0.0; 3]), "test", false);
        let mut sk = Feature::new("sketch", "Sketch1", 1, "moProfileFeature_c");
        sk.sketch = Some(sketch);
        let mut boss = Feature::new("boss", "Boss-Extrude1", 2, "moExtrusion_c");
        boss.profile = Some("Sketch1".into());
        boss.through_all = true;
        let mut feats = vec![imported, sk, boss];
        let _ = rebuild(&mut feats, &json!({"features": []}), "t", &mut EvalAll);
    }

    #[test]
    fn rebuild_cannot_accept_when_the_shape_check_fails() {
        let mut sketch = Sketch::new("Sketch1", 0);
        sketch.add_plane(&(crate::features::FRONT, [0.0; 3]), "test", false);
        let mut sk = Feature::new("sketch", "Sketch1", 0, "moProfileFeature_c");
        sk.sketch = Some(sketch);
        let mut boss = Feature::new("boss", "Boss-Extrude1", 1, "moExtrusion_c");
        boss.profile = Some("Sketch1".into());
        boss.depth_mm = Some(10.0);
        let mut feats = vec![sk, boss];
        let (built, _) = rebuild(&mut feats, &json!({"features": []}), "Box", &mut RejectShape);
        assert!(built.is_none());
    }

    struct AcceptInspectedShape;
    impl crate::verify::Evaluator for AcceptInspectedShape {
        fn evaluate(&mut self, design: &Value) -> Option<crate::verify::Eval> { EvalAll.evaluate(design) }
        fn edges(&mut self, _design: &Value) -> Option<Value> { Some(json!([])) }
        fn faces(&mut self, _design: &Value) -> Option<Value> { Some(json!([])) }
        fn difference_volume(&mut self, _target: &Value, _tool: &Value) -> Option<f64> { None }
        fn shape_matches(&mut self, _reference: &Value, _candidate: &Value) -> bool { true }
        fn now(&self) -> f64 { 0.0 }
    }

    #[test]
    fn timed_evaluator_forwards_the_hosts_shape_check() {
        let mut inner = AcceptInspectedShape;
        let mut timed = Timed { inner: &mut inner, deadline: 10.0 };
        assert!(timed.shape_matches(&json!({}), &json!({})));
    }

    #[test]
    fn product_is_lazy_and_ordered() {
        let mut p = Product::new(&[2, 2]);
        assert_eq!(p.next(), Some(vec![0, 0]));
        assert_eq!(p.next(), Some(vec![0, 1]));
        assert_eq!(p.next(), Some(vec![1, 0]));
        assert_eq!(p.next(), Some(vec![1, 1]));
        assert_eq!(p.next(), None);
        assert_eq!(Product::new(&[0]).next(), None);
        let mut empty = Product::new(&[]);
        assert_eq!(empty.next(), Some(vec![]));
        assert_eq!(empty.next(), None);
    }

    #[test]
    fn prefix_state_ignores_choices_of_features_still_to_come() {
        let mut feats = vec![
            Feature::new("sketch", "S1", 0, "moProfileFeature_c"),
            Feature::new("boss", "B1", 1, "moExtrusion_c"),
            Feature::new("sketch", "S2", 2, "moProfileFeature_c"),
        ];
        let sh = Shared {
            order: feats.clone(), adds: vec![], takes: vec![], first_scale: 3,
            cut_after: vec![false; 3], add_after: vec![false; 3], trim_after: vec![0.0; 3],
        };
        let mut ev = EvalAll;
        let reference = json!({});
        let ctx = Ctx {
            name: "t".into(), feats: &mut feats,
            planes: HashMap::from([("S1".to_string(), 1), ("S2".to_string(), 2)]),
            constraints: true, exotic: true, ev: &mut ev, reference: &reference, rf: None, deadline: 0.0,
            out: Outcome::default(), relax_box: false, box_blocked: false, reach: None,
            evals: HashMap::new(), faces: HashMap::new(), expanded: HashMap::new(), expand_cache: HashMap::new(),
            expand_reused: HashSet::new(), ref_faces: None, dead: HashSet::new(),
        };
        let mut choices: Choices = HashMap::new();
        choices.insert("B1".into(), json!(["positive", null]));
        choices.insert("B2".into(), json!(["negative", null]));
        let picks = Picks::new().with("face:B1", json!([1.0, 2.0, 3.0])).with("face:B2", json!([9.0]));
        let a = prefix_state(&ctx, &sh, 2, &choices, &picks);
        let mut later = choices.clone();
        later.insert("B2".into(), json!(["symmetric", null]));
        assert_eq!(a, prefix_state(&ctx, &sh, 2, &later, &picks.with("face:B2", json!([0.0]))));
        let changed = picks.with("face:B1", json!([4.0, 2.0, 3.0]));
        assert_ne!(a, prefix_state(&ctx, &sh, 2, &choices, &changed));
    }

    #[test]
    fn prefix_state_includes_the_current_features_sketch_plane() {
        let mut f1 = Feature::new("boss", "B1", 1, "moExtrusion_c");
        f1.profile = Some("S1".into());
        let mut f2 = Feature::new("boss", "B2", 2, "moExtrusion_c");
        f2.profile = Some("S2".into());
        let mut feats = vec![f1, f2];
        let sh = Shared {
            order: feats.clone(), adds: vec![], takes: vec![], first_scale: 2,
            cut_after: vec![false; 2], add_after: vec![false; 2], trim_after: vec![0.0; 2],
        };
        let mut ev = EvalAll;
        let reference = json!({});
        let mut ctx = Ctx {
            name: "t".into(), feats: &mut feats,
            planes: HashMap::from([("S1".to_string(), 0), ("S2".to_string(), 0)]),
            constraints: true, exotic: true, ev: &mut ev, reference: &reference, rf: None, deadline: 0.0,
            out: Outcome::default(), relax_box: false, box_blocked: false, reach: None,
            evals: HashMap::new(), faces: HashMap::new(), expanded: HashMap::new(), expand_cache: HashMap::new(),
            expand_reused: HashSet::new(), ref_faces: None, dead: HashSet::new(),
        };
        let state = prefix_state(&ctx, &sh, 0, &Choices::new(), &Picks::new());
        ctx.planes.insert("S1".into(), 1);
        assert_ne!(state, prefix_state(&ctx, &sh, 0, &Choices::new(), &Picks::new()));
        ctx.planes = HashMap::from([("S1".to_string(), 0), ("S2".to_string(), 1)]);
        assert_eq!(state, prefix_state(&ctx, &sh, 0, &Choices::new(), &Picks::new()));
    }
}
