//! Sketch entities: points, curves, centres, construction lines, dimensions and relations
//! (port of `_read_sketch` and its helpers in `sw2sc/features.py`).

use std::collections::{HashMap, HashSet};
use std::sync::OnceLock;

use indexmap::IndexMap;
use regex::bytes::Regex;

use super::planes::{finditer, utf16};
use super::{f64_at, find_in, u16_at, u32_at, Dim, EdgeOffset, Handle, LocalOffset, Relation, Sketch, SketchText, TOL};

/// Class tag (`0x8000 | number`) -> class name.
pub type Tags = HashMap<u32, String>;

pub fn class_tags(recs: &[crate::archive::Record]) -> Tags {
    let mut t = Tags::new();
    for r in recs.iter().filter(|r| r.new_class) {
        t.insert(0x8000 | (r.number - 1) as u32, r.cls.clone());
    }
    t
}

const LINE: &str = "sgLineHandle";
const ARC: &str = "sgArcHandle";
const EXT_REF: &[u8] = b"moSketchExtRef_w";
const ORIGIN_NAME: &[u8] = &[80, 0, 111, 0, 105, 0, 110, 0, 116, 0, 49, 0, 64, 0, 79, 0, 114, 0, 105, 0, 103, 0, 105, 0, 110, 0];

fn hypot(a: (f64, f64), c: (f64, f64)) -> f64 {
    (a.0 - c.0).hypot(a.1 - c.1)
}

/// The curves the sketch's region records name, as (kind, curve id): the closed shape
/// SolidWorks made. Each curve is written `<tag> <id> FF FF FF FF 00 00`, the tag being the
/// file's own number for `sgLineHandle` / `sgArcHandle`.
pub fn region_curves(b: &[u8], s: usize, e: usize, tags: &Tags) -> Vec<(String, u16)> {
    let mut out: Vec<(String, u16)> = Vec::new();
    let mut i = find_in(b, b"moSketchRegion_c", s, e);
    while let Some(at) = i {
        let j = at + b"moSketchRegion_c".len();
        let stop = match find_in(b, b"moSketchChain_c", j, e) {
            Some(x) if x > 0 => x,
            _ => e.min(j + 8192),
        };
        let words: Vec<u16> = (j..j.max(stop.saturating_sub(1))).step_by(2).map(|k| u16_at(b, k)).collect();
        for k in 0..words.len().saturating_sub(3) {
            if let Some(cls) = tags.get(&(words[k] as u32)) {
                if (cls == ARC || cls == LINE) && words[k + 1] < 4000 && words[k + 2] == 0xFFFF && words[k + 3] == 0xFFFF {
                    let item = ((if cls == ARC { "arc" } else { "line" }).to_string(), words[k + 1]);
                    if !out.contains(&item) {
                        out.push(item);
                    }
                }
            }
        }
        i = find_in(b, b"moSketchRegion_c", stop, e);
    }
    out
}

/// The points a sketch's `moSketchChain_c` record names, in order: a `u16` count, then that many
/// `u32` point ids.
pub fn chain_points(b: &[u8], s: usize, e: usize) -> Vec<u32> {
    let mut out = Vec::new();
    let Some(i) = find_in(b, b"moSketchChain_c", s, e) else { return out };
    let j = i + b"moSketchChain_c".len();
    let n = u16_at(b, j) as usize;
    if !(0 < n && n < 4096) || j + 2 + 4 * n > b.len() {
        return out;
    }
    for k in 0..n {
        let pid = u32_at(b, j + 2 + 4 * k);
        if pid == 0xFFFF_FFFF {
            return out; // a count that ran past the record: nothing to trust
        }
        out.push(pid);
    }
    out
}

/// Points (u32 id, `FF FF 1F 00`, …, `1E 00`, x, y) and the curves each lies on (handles: class
/// tag or new-class header, u16 curve id, FF FF FF FF, 4 zero bytes). Where the numbering has
/// drifted, handle classes brought in inline here take the tags in order; `learned` carries such
/// tags from sketch to sketch.
pub fn read_sketch(b: &[u8], base: &Tags, sk: &mut Sketch, s: usize, e: usize, learned: Option<&mut Tags>, old: bool) {
    let mut trial: Tags = learned.as_deref().cloned().unwrap_or_default();
    let (tags2, listed) = read_sketch_once(b, base, sk, s, e, Some(&mut trial), &Tags::new(), old);
    // an arc tag whose two-point curves find no centre is the line class (see the Python)
    static FAIL: OnceLock<regex::Regex> = OnceLock::new();
    let re = FAIL.get_or_init(|| regex::Regex::new(r"^arc (\d+): no centre found \(ends \[\d+, \d+\]\)$").unwrap());
    let fails: HashSet<u16> = sk.problems.iter().filter_map(|p| re.captures(p).and_then(|c| c[1].parse().ok())).collect();
    if fails.len() >= 2 {
        for (t, cids) in &listed {
            if tags2.get(t).map(String::as_str) != Some(ARC)
                || !cids.keys().any(|c| fails.contains(c))
                || cids.values().any(|ps| ps.iter().collect::<HashSet<_>>().len() != 2)
            {
                continue;
            }
            let mut sk2 = Sketch::new(&sk.name, sk.offset);
            sk2.end = sk.end;
            let mut trial2: Tags = learned.as_deref().cloned().unwrap_or_default();
            let force: Tags = [(*t, LINE.to_string())].into_iter().collect();
            read_sketch_once(b, base, &mut sk2, s, e, Some(&mut trial2), &force, old);
            let nc = |k: &Sketch| k.problems.iter().filter(|p| p.contains("no centre found")).count();
            if nc(&sk2) < nc(sk) && sk2.problems.len() < sk.problems.len() {
                *sk = sk2;
                trial = trial2;
            }
            break;
        }
    }
    if let Some(l) = learned {
        l.extend(trial);
    }
}

/// One reading of a sketch; `force` gives tags a class whatever the numbering says. Returns the
/// tags used and each tag's curves (tag -> curve id -> points).
#[allow(clippy::type_complexity)]
fn read_sketch_once(
    b: &[u8],
    base: &Tags,
    sk: &mut Sketch,
    s: usize,
    e: usize,
    mut learned: Option<&mut Tags>,
    force: &Tags,
    old: bool,
) -> (Tags, IndexMap<u32, IndexMap<u16, Vec<u32>>>) {
    let mut tags = base.clone();
    if let Some(l) = learned.as_deref() {
        tags.extend(l.iter().map(|(k, v)| (*k, v.clone())));
    }
    tags.extend(force.iter().map(|(k, v)| (*k, v.clone())));
    let mut inline: Vec<String> = Vec::new();
    let mut unknown: IndexMap<(u32, u16), Vec<u32>> = IndexMap::new();
    let mut curves: IndexMap<(String, u16), Vec<u32>> = IndexMap::new();
    let mut plain: Vec<u32> = Vec::new();
    // every handle in a point's list: (tag or None, class brought in, curve id, point)
    let mut entries: Vec<(Option<u32>, Option<String>, u16, u32)> = Vec::new();
    let mut pts_order: Vec<u32> = Vec::new();
    let e2 = e.min(b.len());
    let mut from = s;
    // (files before about 2010 write `07` where later ones write `1F`)
    while let Some(i) = find_point_mark(b, from, e2) {
        from = i + 1;
        let Some(j) = find_in(b, &[0x1e, 0x00], i + 30, i + 80) else { continue };
        // the point's x, y follow `F0 3F 1E 00`; newer files put 8 zero bytes before the `1E 00`
        let ok = b.get(j.wrapping_sub(2)..j) == Some(&[0xf0, 0x3f][..])
            || (j >= 10 && b[j - 10..j - 8] == [0xf0, 0x3f] && b[j - 8..j] == [0u8; 8]);
        if j + 22 > b.len() || !ok || i < 4 {
            continue;
        }
        let pid = u32_at(b, i - 4);
        if pid == 0xFFFF_FFFF {
            continue; // positions of dimension text, not points
        }
        let (x, y) = (f64_at(b, j + 2), f64_at(b, j + 10));
        if !(x.abs() < 100.0 && y.abs() < 100.0) {
            continue;
        }
        sk.points.insert(pid, (x, y));
        if i + 18 <= b.len() {
            sk.point_flags.insert(pid, b[i + 17]);
        }
        let mut k = j + 18 + 4;
        let mut n_on = 0;
        pts_order.push(pid);
        for _ in 0..16 {
            let tag: Option<u32>;
            let cname: String;
            if b.get(k..k + 2) == Some(&[0xff, 0xff][..]) {
                let ln = u16_at(b, k + 4) as usize;
                cname = b.get(k + 6..(k + 6 + ln).min(b.len())).map_or(String::new(), |x| x.iter().map(|&c| c as char).collect());
                tag = None; // (a class brought in here: no tag)
                if cname.ends_with("Handle") && !inline.contains(&cname) {
                    inline.push(cname.clone());
                }
                k += 6 + ln;
            } else {
                if k + 2 > b.len() {
                    break;
                }
                let t = u16_at(b, k) as u32;
                if t & 0x8000 == 0 || t == 0xFFFF {
                    break;
                }
                tag = Some(t);
                cname = tags.get(&t).cloned().unwrap_or_default();
                k += 2;
            }
            let cid = u16_at(b, k);
            if b.get(k + 2..k + 6) != Some(&[0xff; 4][..]) {
                break;
            }
            entries.push((tag, if tag.is_none() { Some(cname.clone()) } else { None }, cid, pid));
            if cname == LINE || cname == ARC {
                curves.entry((cname, cid)).or_default().push(pid);
                n_on += 1;
            } else if let Some(t) = tag {
                unknown.entry((t, cid)).or_default().push(pid); // a handle whose class isn't known
            }
            k += 10;
        }
        if n_on == 0 {
            plain.push(pid);
        }
    }
    // Handle tags of no known class: classes brought in inline here take them in order, the
    // earliest class the smallest tag. Checked: a line has two ends.
    let mut by_tag: IndexMap<u32, Vec<(u16, Vec<u32>)>> = IndexMap::new();
    for ((t, cid), ps) in &unknown {
        by_tag.entry(*t).or_default().push((*cid, ps.clone()));
    }
    let order: Vec<String> = inline.iter().filter(|c| *c == LINE || *c == ARC).cloned().collect();
    // The same where the numbering is off by a class or so: a tag it gives a class this sketch
    // brings in is no more certain than one it doesn't know.
    let curve_cls = |c: Option<&String>| c.is_some_and(|c| c == LINE || c == ARC);
    let mut listed: IndexMap<u32, IndexMap<u16, Vec<u32>>> = IndexMap::new();
    for (t, _c, cid, pid) in &entries {
        if let Some(t) = t {
            listed.entry(*t).or_default().entry(*cid).or_default().push(*pid);
        }
    }
    let learned_has = |t: &u32| learned.as_deref().is_some_and(|l| l.contains_key(t));
    let mut cand: Vec<u32> = listed
        .keys()
        .filter(|t| !learned_has(t) && !(curve_cls(tags.get(t)) && !order.contains(tags.get(t).unwrap())))
        .copied()
        .collect();
    cand.sort();
    let distinct = |ps: &Vec<u32>| ps.iter().collect::<HashSet<_>>().len();
    if !order.is_empty()
        && cand.len() == order.len()
        && cand.iter().any(|t| curve_cls(tags.get(t)))
        && !cand.iter().zip(&order).any(|(t, c)| c == LINE && listed[t].values().any(|ps| distinct(ps) > 2))
    {
        let give: HashMap<u32, String> = cand.iter().copied().zip(order.iter().cloned()).collect();
        curves = IndexMap::new();
        for (t, c, cid, pid) in &entries {
            let nm = match t {
                None => c.clone().unwrap_or_default(),
                Some(t) => give.get(t).cloned().or_else(|| tags.get(t).cloned()).unwrap_or_default(),
            };
            if nm == LINE || nm == ARC {
                curves.entry((nm, *cid)).or_default().push(*pid);
            }
        }
        tags.extend(give);
        let on: HashSet<u32> = curves.values().flatten().copied().collect();
        plain = pts_order.iter().filter(|x| !on.contains(x)).copied().collect();
        by_tag = IndexMap::new();
    }
    let mut utags: Vec<u32> = by_tag.keys().copied().collect();
    utags.sort();
    if !order.is_empty() && utags.len() == order.len() {
        let bad = utags.iter().zip(&order).any(|(t, c)| c == LINE && by_tag[t].iter().any(|(_c, ps)| distinct(ps) > 2));
        if !bad {
            for (t, cname) in utags.iter().zip(&order) {
                for (cid, ps) in &by_tag[t] {
                    curves.entry((cname.clone(), *cid)).or_default().extend(ps);
                }
                tags.insert(*t, cname.clone());
            }
            let on: HashSet<u32> = by_tag.values().flat_map(|items| items.iter().flat_map(|(_c, ps)| ps.iter().copied())).collect();
            plain.retain(|x| !on.contains(x));
            by_tag = IndexMap::new();
        }
    }
    // an unknown handle tag every curve of which has one point only is a circle's
    for (t, items) in &by_tag {
        if items.iter().all(|(_c, ps)| distinct(ps) == 1) {
            for (cid, ps) in items {
                let key = (ARC.to_string(), *cid);
                if !curves.contains_key(&key) {
                    curves.insert(key, ps.clone());
                    if let Some(pos) = plain.iter().position(|x| *x == ps[0]) {
                        plain.remove(pos);
                    }
                    tags.insert(*t, ARC.into());
                }
            }
        }
    }
    if let Some(l) = learned.as_deref_mut() {
        for (t, v) in &tags {
            if base.get(t) != Some(v) && v.ends_with("Handle") {
                l.insert(*t, v.clone());
            }
        }
    }
    sk.region = region_curves(b, s, e, &tags);
    sk.chain = chain_points(b, s, e);
    place_curves(sk, &curves, &plain);
    let partial: IndexMap<u16, Vec<u32>> = sk_partial(&curves);
    // every located point record is the file's own: ones the curve reading didn't use are kept
    // too, so relations and dimensions can resolve operands that reference them (inert otherwise).
    // The record positions are also kept: a relation's point handle can be such a position.
    {
        let ents = entities(b, s, e);
        let mut first_pos: HashMap<u32, usize> = HashMap::new();
        let mut raw_ids: Vec<Option<u32>> = Vec::new();
        for x in &ents {
            if let Ent::P(pid, px, py, located) = x {
                let ok = *located && *pid != 0xFFFF_FFFF && !first_pos.contains_key(pid);
                first_pos.entry(*pid).or_insert(raw_ids.len());
                raw_ids.push(if ok { Some(*pid) } else { None });
                if ok && !sk.points.contains_key(pid) {
                    sk.points.insert(*pid, (*px, *py));
                }
            }
        }
        sk.raw_point_ids = raw_ids;
        origin_ref_points(b, sk, s, e);
        // the curve records' own id space: relation handles sometimes number curves by these
        // cids rather than by the point handles' curve ids (measured on the samples)
        let mut srec_geom: HashMap<(String, u16), (u32, u32, Option<u32>)> = HashMap::new();
        for x in &ents {
            if let Ent::S(cid, a, c, _flag, tail, _local, _sense) = x {
                if *cid == 0xFFFF_FFFF || *cid > 0xFFFF {
                    continue;
                }
                let (pa, pc) = (sk.raw_point_ids.get(*a as usize).copied().flatten(), sk.raw_point_ids.get(*c as usize).copied().flatten());
                let (Some(pa), Some(pc)) = (pa, pc) else { continue };
                if !sk.points.contains_key(&pa) || !sk.points.contains_key(&pc) {
                    continue;
                }
                if tail[1] == 0xFFFE {
                    let pk = sk.raw_point_ids.get(tail[0] as usize).copied().flatten();
                    let Some(pk) = pk else { continue };
                    if pk == pa || pk == pc || !sk.points.contains_key(&pk) {
                        continue;
                    }
                    let dd = |a: (f64, f64), b: (f64, f64)| (a.0 - b.0).hypot(a.1 - b.1);
                    let r = dd(sk.points[&pk], sk.points[&pa]);
                    if r < TOL || (dd(sk.points[&pk], sk.points[&pc]) - r).abs() > 1e-6 * r.max(1e-3) {
                        continue;
                    }
                    srec_geom.insert(("arc".to_string(), *cid as u16), (pa, pc, Some(pk)));
                } else if pa != pc {
                    srec_geom.insert(("line".to_string(), *cid as u16), (pa, pc, None));
                }
            }
        }
    sk.srec_geom = srec_geom;
    }
    read_segments(b, sk, s, e, &partial, old);
    curves_from_records(b, sk, s, e);
    for x in &entities(b, s, e) {
        let Ent::S(cid, a, c, _flag, tail, _local, sense) = x else { continue };
        if *cid == 0xFFFF_FFFF || *cid > 0xFFFF || tail[1] != 0xFFFE {
            continue;
        }
        let (Some(pa), Some(pc), Some(pk)) = (
            sk.raw_point_ids.get(*a as usize).copied().flatten(),
            sk.raw_point_ids.get(*c as usize).copied().flatten(),
            sk.raw_point_ids.get(tail[0] as usize).copied().flatten(),
        ) else { continue };
        if pa == pc || !sk.points.contains_key(&pa) || !sk.points.contains_key(&pc) || !sk.points.contains_key(&pk) {
            continue;
        }
        let (start, end) = if *sense >= 0 { (pa, pc) } else { (pc, pa) };
        sk.arc_orient.insert((pa.min(pc), pa.max(pc)), (start, end, pk));
    }
    circles_from_records(sk);
    let raw_points: Vec<(u32, f64, f64)> = entities(b, s, e).iter().filter_map(|x| {
        if let Ent::P(pid, x, y, true) = x {
            (*pid != 0xFFFF_FFFF).then_some((*pid, *x, *y))
        } else {
            None
        }
    }).collect();
    for &(pid, x, y) in &raw_points {
        sk.points.entry(pid).or_insert((x, y));
    }
    let mut seen = HashSet::new();
    let mut order = Vec::new();
    for &(pid, _, _) in &raw_points {
        if seen.insert(pid) {
            order.push(pid);
        }
    }
    for &pid in sk.points.keys() {
        if seen.insert(pid) {
            order.push(pid);
        }
    }
    sk.point_order = order;
    // a line read with one end only is left out and noted
    let (one_ended, rest): (Vec<String>, Vec<String>) = sk.problems.drain(..).partition(|x| is_one_end(x));
    sk.problems = rest;
    sk.dropped.extend(one_ended);
    tangent_centres(sk);
    alternative_centres(sk);
    if tags.values().any(|v| v == "sgTextHandle") && find_in(b, b"sgTextHandle", s, e).is_some() {
        // the words and their style are stored, not the letters' outlines: the design keeps a
        // text link and SolidCraft draws the letters from the same font
        sk.text = read_text(b, sk, s, e);
        if sk.text.is_none() {
            sk.problems.push("sketch text: the words or their font could not be read".into());
        }
    }
    read_dimensions(b, &tags, base, sk, s, e);
    dimensioned_circles(sk);
    read_relations(b, &tags, sk, s, e);
    sk.origin_external = find_in(b, ORIGIN_NAME, s, e).is_some();
    recover_dimension_lines(sk);
    recover_dimension_circles(sk);
    recover_attachment_lines(b, sk, s, e);
    recover_relation_lines(b, sk, s, e);
    recover_axis_operands(sk);
    centres_from_relations(sk);
    link_edge_offsets(b, sk, s, e);
    link_local_offsets(b, sk, s, e);
    (tags, listed)
}

/// The source arcs an Offset Entities of a model edge or another sketch's curve keeps in the
/// sketch (`moArcBackedUpData_c`): the arc's rim point (written twice), its centre, then the
/// `sgEntHandle` of the source with the offset distance (see the Python `_backed_up_arcs`).
/// Returns handle id -> (centre, radius, distance). The class is declared inline once and tagged
/// afterwards, so blocks are found by the header every backed-up record carries (three -12345
/// sentinels and the version 13000).
fn backed_up_arcs(b: &[u8], s: usize, e: usize) -> HashMap<u16, ((f64, f64), f64, Option<f64>)> {
    let mut out = HashMap::new();
    let sig: Vec<u8> = [0xc7u8, 0xcf, 0xff, 0xff].repeat(3);
    let mut heads: Vec<usize> = Vec::new();
    let mut from = s;
    while let Some(m) = find_in(b, &sig, from, e) {
        heads.push(m + sig.len());
        from = m + 1;
    }
    for n in 0..heads.len() {
        let at = heads[n];
        let mut end = (at + 400).min(e).min(b.len());
        if n + 1 < heads.len() {
            end = end.min(heads[n + 1]);
        }
        let mut points: Vec<(f64, f64)> = Vec::new();
        let mut k = at;
        while k < end {
            let Some(p) = find_in(b, &[0xee, 0x80], k, end) else { break };
            if p + 18 <= b.len() {
                let (x, y) = (f64_at(b, p + 2), f64_at(b, p + 10));
                if x.is_finite() && y.is_finite() && x.abs() < 100.0 && y.abs() < 100.0 {
                    points.push((x, y));
                    k = p + 18;
                    continue;
                }
            }
            k = p + 1;
        }
        let mut hid: Option<u16> = None;
        let mut dist: Option<f64> = None;
        let mut pos = at;
        while let Some(p) = find_in(b, &[0xec, 0x81], pos, end) {
            if p + 12 <= b.len() && b[p + 4..p + 8] == [0xff; 4] && b[p + 8..p + 12] == [0u8; 4] {
                hid = Some(u16_at(b, p + 2));
                if p + 20 <= b.len() {
                    let d = f64_at(b, p + 12);
                    if d.is_finite() && d != 0.0 && d.abs() < 1.0 {
                        dist = Some(d.abs());
                    }
                }
                break;
            }
            pos = p + 1;
        }
        let mut uniq: Vec<(f64, f64)> = Vec::new();
        for pt in &points {
            if !uniq.contains(pt) {
                uniq.push(*pt);
            }
        }
        if let Some(h) = hid {
            if uniq.len() >= 2 {
                let (center, rim) = (uniq[uniq.len() - 1], uniq[0]);
                let radius = hypot(center, rim);
                if radius > TOL {
                    out.insert(h, (center, radius, dist));
                }
            }
        }
    }
    out
}

#[derive(Clone, Debug)]
struct BackedCurve {
    kind: String,
    points: Vec<(f64, f64)>,
    center: Option<(f64, f64)>,
    radius: f64,
}

/// The source curves an Offset Entities command keeps in its own sketch (`moLineBackedUpData_c`
/// and `moArcBackedUpData_c`), as points in metres (port of `_backed_up_curves` in the Python).
/// Each block starts with three -12345 sentinels; its curve's points follow `f8 80`/`ee 80` as
/// three doubles. The class name is inline only in the first block of each kind, so later blocks
/// are identified by how many points they carry.
fn backed_up_curves(b: &[u8], s: usize, e: usize) -> Vec<BackedCurve> {
    let sig: Vec<u8> = [0xc7u8, 0xcf, 0xff, 0xff].repeat(3);
    let mut heads: Vec<usize> = Vec::new();
    let mut from = s;
    while let Some(m) = find_in(b, &sig, from, e) {
        heads.push(m + sig.len());
        from = m + 1;
    }
    let mut out: Vec<BackedCurve> = Vec::new();
    for (n, &at) in heads.iter().enumerate() {
        let mut stop = (at + 400).min(e).min(b.len());
        if n + 1 < heads.len() {
            stop = stop.min(heads[n + 1]);
        }
        let is_line = find_in(b, b"moLineBackedUpData_c", at, stop).is_some();
        let is_arc = find_in(b, b"moArcBackedUpData_c", at, stop).is_some();
        let mut pts: Vec<(f64, f64)> = Vec::new();
        let mut k = at;
        while k < stop {
            let p = [find_in(b, &[0xf8, 0x80], k, stop), find_in(b, &[0xee, 0x80], k, stop)]
                .into_iter().flatten().min();
            let Some(p) = p else { break };
            if p + 26 <= b.len() {
                let (x, y, z) = (f64_at(b, p + 2), f64_at(b, p + 10), f64_at(b, p + 18));
                if [x, y, z].iter().all(|v| v.is_finite() && v.abs() < 100.0) {
                    if !pts.contains(&(x, y)) {
                        pts.push((x, y));
                    }
                }
            }
            k = p + 1;
        }
        if pts.len() < 2 {
            continue;
        }
        let kind = if is_line { "line" } else if is_arc { "arc" } else if pts.len() >= 3 { "arc" } else { "line" };
        let (center, radius) = if kind == "arc" && pts.len() >= 3 {
            let c = *pts.last().unwrap();
            (Some(c), hypot(pts[0], c))
        } else {
            (None, 0.0)
        };
        out.push(BackedCurve { kind: kind.into(), points: pts, center, radius });
    }
    out
}

/// Offset Entities within one sketch: match each normal output curve to the line/arc the file
/// backed up as its source (a parallel line the offset distance away, or a concentric arc with
/// the radius reduced by it), and keep the plan only when it covers the whole outline (port of
/// `_link_local_offsets`). The writer emits the sources as construction geometry with SolidCraft
/// `offsets` and `offset_distance` constraints.
fn link_local_offsets(b: &[u8], sk: &mut Sketch, s: usize, e: usize) {
    sk.local_offsets.clear();
    let src = backed_up_curves(b, s, e);
    if src.is_empty() {
        return;
    }
    let mut dims: HashMap<String, f64> = HashMap::new();
    let mut from = s;
    while let Some(m) = find_in(b, b"sgOffsetDim", from, e) {
        from = m + 1;
        let stop = (m + 400).min(e);
        for (j, nm) in parameter_records(b, m, stop) {
            let Some(v) = param_value(b, j.saturating_sub(2)) else { continue };
            if v != 0.0 && v.abs() < 1.0 {
                dims.insert(nm, v.abs());
            }
        }
    }
    let want = dims.values().copied().fold(f64::INFINITY, f64::min);
    let want = if want.is_finite() { Some(want) } else { None };
    let mut plan: Vec<LocalOffset> = Vec::new();
    for (n, &(a, c, ctr)) in sk.arcs.iter().enumerate() {
        if sk.construction_arcs.contains(&n) {
            continue;
        }
        let (Some(&cen), Some(&p0)) = (sk.points.get(&ctr), sk.points.get(&a)) else { continue };
        let rad = hypot(p0, cen);
        for item in &src {
            let Some(ic) = item.center else { continue };
            if item.kind != "arc" || hypot(ic, cen) > 1e-7 {
                continue;
            }
            let d = item.radius - rad;
            if d <= TOL || want.is_some_and(|w| (d - w).abs() > 1e-7) {
                continue;
            }
            plan.push(LocalOffset { out: format!("a{}", n + 1), kind: "arc".into(),
                                     src: item.points.clone(), distance: d, value: d * 1000.0 });
            break;
        }
    }
    for (n, &(a, c)) in sk.lines.iter().enumerate() {
        if sk.construction.contains(&n) {
            continue;
        }
        let (Some(&p), Some(&q)) = (sk.points.get(&a), sk.points.get(&c)) else { continue };
        let (dx, dy) = (q.0 - p.0, q.1 - p.1);
        let len = dx.hypot(dy);
        if len < TOL {
            continue;
        }
        let (nx, ny) = (-dy / len, dx / len);
        for item in &src {
            if item.kind != "line" || item.points.len() < 2 {
                continue;
            }
            let (u, v) = (item.points[0], item.points[1]);
            let (ux, uy) = (v.0 - u.0, v.1 - u.1);
            let ul = ux.hypot(uy);
            if ul < TOL || (dx * uy - dy * ux).abs() > 1e-7 * len * ul {
                continue;
            }
            let d1 = (p.0 - u.0) * nx + (p.1 - u.1) * ny;
            let d2 = (q.0 - u.0) * nx + (q.1 - u.1) * ny;
            if (d1 - d2).abs() > 1e-7 || d1.abs() <= TOL {
                continue;
            }
            let d = d1.abs();
            if want.is_some_and(|w| (d - w).abs() > 1e-7) {
                continue;
            }
            plan.push(LocalOffset { out: format!("l{}", n + 1), kind: "line".into(),
                                     src: item.points.clone(), distance: d, value: d * 1000.0 });
            break;
        }
    }
    let lines = (0..sk.lines.len()).filter(|n| !sk.construction.contains(n)).count();
    let arcs = (0..sk.arcs.len()).filter(|n| !sk.construction_arcs.contains(n)).count();
    if !plan.is_empty()
        && plan.iter().filter(|e| e.kind == "line").count() == lines
        && plan.iter().filter(|e| e.kind == "arc").count() == arcs
    {
        sk.local_offsets = plan;
    }
}

/// OFFSETEDGE relations (type 16): an offset circle and the arc it was offset from, whose geometry
/// the sketch backs up (a model edge or another sketch's curve is not among its own curves). Kept
/// when the source arc is concentric with the output circle and their radii differ by the offset
/// distance; the offset dimensions are the D… parameters after the sketch's `sgOffsetDim` class
/// record (see the Python `_link_edge_offsets`).
fn link_edge_offsets(b: &[u8], sk: &mut Sketch, s: usize, e: usize) {
    sk.edge_offsets.clear();
    let arcs = backed_up_arcs(b, s, e);
    if arcs.is_empty() {
        return;
    }
    let mut found: Vec<EdgeOffset> = Vec::new();
    for rel in &sk.relations {
        if rel.kind != 16 {
            continue;
        }
        for g in &rel.groups {
            if g.len() != 2 || !g.iter().all(|h| h.cls == "arc" || h.cls == "line") {
                continue;
            }
            let hs: Vec<u16> = g.iter().map(|h| h.id as u16).collect();
            if hs[0] == hs[1] {
                continue;
            }
            let outs: Vec<(u16, String)> = hs
                .iter()
                .map(|&h| {
                    let cid = sk.curve_of.get(&("arc".to_string(), h)).or_else(|| sk.curve_of.get(&("line".to_string(), h))).cloned();
                    (h, cid)
                })
                .filter_map(|(h, cid)| cid.filter(|c| c.starts_with('c')).map(|c| (h, c)))
                .collect();
            if outs.len() != 1 {
                continue;
            }
            let (h_out, cid) = &outs[0];
            let h_src = *hs.iter().find(|h| *h != h_out).unwrap();
            let Some(&(center, radius, dist)) = arcs.get(&h_src) else { continue };
            let Some(n) = cid[1..].parse::<usize>().ok().and_then(|n| n.checked_sub(1)) else { continue };
            let Some(&(ctr, r_out)) = sk.circles.get(n) else { continue };
            let Some(&cpt) = sk.points.get(&ctr) else { continue };
            if hypot(cpt, center) > 1e-7 {
                continue;
            }
            if let Some(d) = dist {
                if ((radius - r_out).abs() - d).abs() > 1e-7 {
                    continue;
                }
            }
            found.push(EdgeOffset { out: cid.clone(), center, radius, dist });
        }
    }
    if found.is_empty() {
        return;
    }
    let mut have: HashSet<String> = sk.dims.iter().map(|d| d.name.clone()).collect();
    let mut from = s;
    while let Some(m) = find_in(b, b"sgOffsetDim", from, e) {
        from = m + 1;
        let stop = (m + 400).min(e);
        for (j, nm) in parameter_records(b, m, stop) {
            if have.contains(&nm) {
                continue;
            }
            let Some(v) = param_value(b, j.saturating_sub(2)) else { continue };
            if !(v != 0.0 && v.abs() < 1.0) {
                continue;
            }
            sk.dims.push(Dim { name: nm.clone(), cls: "sgOffsetDim".into(), value: v, handles: vec![] });
            have.insert(nm);
        }
    }
    sk.edge_offsets = found;
}

/// Projected model edges SolidWorks stored with a dimension's attachment (F-038): two
/// coordinate pairs exactly 24 bytes apart, in a region that holds the dimension's value at
/// least twice. Only geometry — whether a line is the dimension's target is decided by the
/// caller, on an exact distance match.
fn attachment_lines(b: &[u8], s: usize, e: usize, v: f64) -> Vec<((f64, f64), (f64, f64))> {
    if v == 0.0 {
        return Vec::new();
    }
    let needle = v.to_le_bytes();
    let mut hits = Vec::new();
    let mut i = s;
    while i + 8 <= e {
        match b[i..e - 8].windows(8).position(|w| w == needle) {
            Some(p) => {
                hits.push(i + p);
                i += p + 8;
            }
            None => break,
        }
    }
    if hits.len() < 2 {
        return Vec::new();
    }
    let lo = hits[0].saturating_sub(1200).max(s);
    let hi = (hits[hits.len() - 1] + 200).min(e);
    let f64_at = |o: usize| f64::from_le_bytes(b[o..o + 8].try_into().unwrap());
    let mut out = Vec::new();
    let mut o = lo;
    while o + 40 <= hi {
        let (x1, y1, x2, y2) = (f64_at(o), f64_at(o + 8), f64_at(o + 24), f64_at(o + 32));
        if [x1, y1, x2, y2].iter().all(|c| c.is_finite() && c.abs() < 10.0)
            && (x2 - x1).hypot(y2 - y1) > 1e-9
            && (x1.abs() > 1e-12 || y1.abs() > 1e-12)
        {
            out.push(((x1, y1), (x2, y2)));
        }
        o += 1;
    }
    out
}

/// A symmetric relation whose axis line names no line read can reference the sketch's own
/// X or Y axis — a built-in entity, not stored with the sketch's curves. The axis is taken only
/// when the relation's own points mirror in it exactly (and in only one of the two axes); it is
/// emitted as a construction line through the origin, its extent spanning the sketch (the
/// constraint targets the infinite axis; the segment's length changes nothing).
fn recover_axis_operands(sk: &mut Sketch) {
    let order = if sk.point_order.is_empty() { sk.points.keys().copied().collect::<Vec<_>>() } else { sk.point_order.clone() };
    let rp = |sk: &Sketch, h: u32, mode: &str| -> Option<u32> {
        let pid = match mode {
            "offset" => h.checked_add(1),
            "direct" => Some(h),
            "position" => order.get(h as usize).copied(),
            "rawpos" => sk.raw_point_ids.get(h as usize).copied().flatten(),
            _ => h.checked_sub(1).and_then(|x| order.get(x as usize).copied()),
        }?;
        if sk.points.contains_key(&pid) { Some(pid) } else { None }
    };
    let rels = sk.relations.clone();
    for rel in &rels {
        if rel.kind != 11 {
            continue;
        }
        for g in &rel.groups {
            let lns: Vec<u32> = g.iter().filter(|h| h.cls == "line").map(|h| h.id).collect();
            let pts: Vec<u32> = g.iter().filter(|h| h.cls == "point").map(|h| h.id).collect();
            if lns.len() != 1 || pts.len() != 2 {
                continue;
            }
            let hid = lns[0];
            if [0i64, 1, -1].iter().any(|d| sk.curve_of.contains_key(&("line".to_string(), (hid as i64 + d) as u16))) {
                continue;
            }
            let mut axes: HashSet<&str> = HashSet::new();
            for mode in ["offset", "direct", "position", "position1", "rawpos"] {
                let (Some(a), Some(c)) = (rp(sk, pts[0], mode), rp(sk, pts[1], mode)) else { continue };
                if a == c {
                    continue;
                }
                let (pa, pb) = (sk.points[&a], sk.points[&c]);
                if (pa.1 + pb.1).abs() < 1e-9 && (pa.0 - pb.0).abs() < 1e-9 && (pa.0.abs() > 1e-9 || pa.1.abs() > 1e-9) {
                    axes.insert("x");
                }
                if (pa.0 + pb.0).abs() < 1e-9 && (pa.1 - pb.1).abs() < 1e-9 && (pa.0.abs() > 1e-9 || pa.1.abs() > 1e-9) {
                    axes.insert("y");
                }
            }
            if axes.len() != 1 {
                continue;
            }
            let axis = *axes.iter().next().unwrap();
            let span = sk.points.values().map(|v| v.0.abs().max(v.1.abs())).fold(0.0f64, f64::max) * 2.0 + 0.001;
            let ends = if axis == "x" { [(-span, 0.0), (span, 0.0)] } else { [(0.0, -span), (0.0, span)] };
            let mut ids = Vec::new();
            for xy in ends {
                let existing = sk.points.iter().find(|(_, v)| (**v).0.hypot(0.0) >= 0.0 && ((*v).0 - xy.0).hypot((*v).1 - xy.1) < 1e-12).map(|(q, _)| *q);
                match existing {
                    Some(q) => ids.push(q),
                    None => {
                        let nid = sk.points.keys().max().copied().unwrap_or(0) + 1;
                        sk.points.insert(nid, xy);
                        ids.push(nid);
                    }
                }
            }
            sk.lines.push((ids[0], ids[1]));
            let n = sk.lines.len() - 1;
            sk.construction.insert(n);
            sk.curve_of.insert(("line".to_string(), hid as u16), format!("l{}", n + 1));
        }
    }
}

/// A horizontal/vertical relation whose line handle names no line read can reference a line
/// only the sketch's curve records carry. The record's line is taken only when it is exactly
/// horizontal / vertical as the relation says — the relation is the file's own, so its geometry
/// corroborates the handle reading — and it is added as a construction line from the file's own
/// endpoints (an existing identical line is reused).
fn recover_relation_lines(b: &[u8], sk: &mut Sketch, s: usize, e: usize) {
    let mut want: HashMap<u32, HashSet<u32>> = HashMap::new();
    for rel in &sk.relations {
        if rel.kind != 4 && rel.kind != 5 {
            continue;
        }
        for g in &rel.groups {
            for h in g {
                if h.cls == "line"
                    && ![0i64, 1, -1].iter().any(|d| sk.curve_of.contains_key(&("line".to_string(), (h.id as i64 + d) as u16)))
                {
                    want.entry(h.id).or_default().insert(rel.kind);
                }
            }
        }
    }
    if want.is_empty() {
        return;
    }
    let ents = entities(b, s, e);
    let pts: Vec<(u32, f64, f64, bool)> = ents.iter().filter_map(|x| if let Ent::P(pid, px, py, l) = x { Some((*pid, *px, *py, *l)) } else { None }).collect();
    let mut first: HashMap<u32, usize> = HashMap::new();
    for (k, x) in pts.iter().enumerate() {
        first.entry(x.0).or_insert(k);
    }
    let pid_of = |k: usize| -> Option<u32> {
        let x = pts.get(k)?;
        if !x.3 || x.0 == 0xFFFF_FFFF || first[&x.0] != k {
            return None;
        }
        Some(x.0)
    };
    for x in &ents {
        if want.is_empty() {
            return;
        }
        let Ent::S(cid, a, c, _flag, tail, _local, _sense) = x else { continue };
        if !want.contains_key(cid) || tail[1] == 0xFFFE {
            continue;
        }
        let (Some(pa), Some(pc)) = (pid_of(*a as usize), pid_of(*c as usize)) else { continue };
        if pa == pc || !sk.points.contains_key(&pa) || !sk.points.contains_key(&pc) {
            continue;
        }
        let ((x1, y1), (x2, y2)) = (sk.points[&pa], sk.points[&pc]);
        let horizontal = (y1 - y2).abs() < 1e-9;
        let vertical = (x1 - x2).abs() < 1e-9;
        let types = &want[cid];
        if !((types.contains(&4) && horizontal) || (types.contains(&5) && vertical)) {
            continue;
        }
        let existing = sk.lines.iter().position(|&(a2, c2)| (a2 == pa && c2 == pc) || (a2 == pc && c2 == pa));
        let n = match existing {
            Some(n) => n,
            None => {
                sk.lines.push((pa, pc));
                let n = sk.lines.len() - 1;
                sk.construction.insert(n);
                n
            }
        };
        sk.curve_of.insert(("line".to_string(), *cid as u16), format!("l{}", n + 1));
        want.remove(cid);
    }
}

/// An sgLLDist whose one line handle names no line read can reference projected model
/// geometry: the sketch stores the dimension's attachment — the projected edge's endpoints and
/// the measured value (F-038). The stored line is taken only when it is exactly parallel to the
/// resolved line at exactly the saved distance, and only one stored line fits. It is added as a
/// construction line from the file's own coordinates.
fn recover_attachment_lines(b: &[u8], sk: &mut Sketch, s: usize, e: usize) {
    let dims = sk.dims.clone();
    for d in &dims {
        if d.cls != "sgLLDist" {
            continue;
        }
        let lhs: Vec<u16> = d.handles.iter().filter(|h| h.cls == "sgLineHandle").map(|h| h.id as u16).collect();
        if lhs.len() != 2 {
            continue;
        }
        let resolved: Vec<Option<String>> = lhs.iter().map(|h| sk.curve_of.get(&("line".to_string(), *h)).cloned()).collect();
        let missing: Vec<u16> = lhs.iter().zip(&resolved).filter(|(_, c)| c.is_none()).map(|(h, _)| *h).collect();
        let got: Vec<&String> = resolved.iter().flatten().collect();
        if missing.len() != 1 || got.len() != 1 || !got[0].starts_with('l') {
            continue;
        }
        let Some(&(a, bb)) = got[0][1..].parse::<usize>().ok().and_then(|n| sk.lines.get(n.saturating_sub(1))) else { continue };
        let (pa, pb) = (sk.points[&a], sk.points[&bb]);
        let u = (pb.0 - pa.0, pb.1 - pa.1);
        let lu = u.0.hypot(u.1);
        if lu < 1e-12 {
            continue;
        }
        let mut cands: Vec<((f64, f64), (f64, f64))> = Vec::new();
        for line in attachment_lines(b, s, e, d.value) {
            let ((x1, y1), (x2, y2)) = line;
            let w = (x2 - x1, y2 - y1);
            let lw = w.0.hypot(w.1);
            if lw < 1e-12 || (u.0 * w.1 - u.1 * w.0).abs() > 1e-9 * lu * lw {
                continue;
            }
            let dists = [(pa, w), (pb, w)].map(|(p, w)| ((p.0 - x1) * w.1 - (p.1 - y1) * w.0).abs() / lw);
            if dists.iter().all(|dist| (dist - d.value.abs()).abs() < 1e-9) && !cands.contains(&line) {
                cands.push(line);
            }
        }
        if cands.len() != 1 {
            continue;
        }
        let ((x1, y1), (x2, y2)) = cands[0];
        let mut ids = Vec::new();
        for xy in [(x1, y1), (x2, y2)] {
            let existing = sk.points.iter().find(|(_, p)| (p.0 - xy.0).hypot(p.1 - xy.1) < 1e-12).map(|(q, _)| *q);
            match existing {
                Some(q) => ids.push(q),
                None => {
                    let nid = sk.points.keys().max().copied().unwrap_or(0) + 1;
                    sk.points.insert(nid, xy);
                    ids.push(nid);
                }
            }
        }
        sk.lines.push((ids[0], ids[1]));
        let n = sk.lines.len() - 1;
        sk.construction.insert(n);
        sk.curve_of.insert(("line".to_string(), missing[0]), format!("l{}", n + 1));
    }
}

fn is_one_end(x: &str) -> bool {
    // `line \d+ has 1 end points`
    x.strip_prefix("line ")
        .and_then(|r| r.strip_suffix(" has 1 end points"))
        .is_some_and(|d| !d.is_empty() && d.bytes().all(|c| c.is_ascii_digit()))
}

fn sk_partial(curves: &IndexMap<(String, u16), Vec<u32>>) -> IndexMap<u16, Vec<u32>> {
    let mut p = IndexMap::new();
    for ((cn, cid), ps) in curves {
        let ps = dedup(ps);
        if cn == LINE && ps.len() != 2 {
            p.insert(*cid, ps);
        }
    }
    p
}

fn dedup(ps: &[u32]) -> Vec<u32> {
    let mut out: Vec<u32> = Vec::new();
    for p in ps {
        if !out.contains(p) {
            out.push(*p);
        }
    }
    out
}

/// Lines, arcs and circles from the curves read, with each arc's and circle's centre.
fn place_curves(sk: &mut Sketch, curves: &IndexMap<(String, u16), Vec<u32>>, plain: &[u32]) {
    let p = sk.points.clone();
    let d = |a: u32, c: u32| hypot(p[&a], p[&c]);
    let mut used: HashSet<u32> = HashSet::new();
    let line_ends: Vec<(u32, u32)> = curves
        .iter()
        .filter(|((cn, _), ps)| cn == LINE && dedup(ps).len() == 2)
        .map(|(_, ps)| {
            let v = dedup(ps);
            (v[0], v[1])
        })
        .collect();
    // a circle's point and its centre are numbered one after the other
    let one_end: HashSet<u32> =
        curves.iter().filter(|((cn, _), ps)| cn == ARC && dedup(ps).len() == 1).map(|(_, ps)| ps[0]).collect();
    let on_arc: HashSet<u32> = curves.iter().filter(|((cn, _), _)| cn == ARC).flat_map(|(_, ps)| ps.iter().copied()).collect();
    let reserved: HashSet<u32> = one_end
        .iter()
        .filter(|q| p.contains_key(&(**q + 1)) && !on_arc.contains(&(**q + 1)) && d(**q, **q + 1) > TOL)
        .map(|q| q + 1)
        .collect();
    let tangent_joins = |c: u32, ends: &[u32]| -> i32 {
        let mut n = 0;
        for &e in ends {
            for &(a2, b2) in &line_ends {
                if e == a2 || e == b2 {
                    let o = if e == a2 { b2 } else { a2 };
                    let (ux, uy) = (p[&o].0 - p[&e].0, p[&o].1 - p[&e].1);
                    let (rx, ry) = (p[&e].0 - p[&c].0, p[&e].1 - p[&c].1);
                    if (ux * rx + uy * ry).abs() <= 1e-6 * ux.hypot(uy) * rx.hypot(ry) {
                        n += 1;
                    }
                }
            }
        }
        n
    };
    let centre_for = |ends: &[u32], used: &HashSet<u32>| -> Option<u32> {
        let top = *ends.iter().max().unwrap();
        if ends.len() == 1 && reserved.contains(&(top + 1)) {
            return Some(top + 1);
        }
        let by_dist = |v: &mut Vec<u32>, to: u32| v.sort_by(|a, c| d(*a, to).total_cmp(&d(*c, to)));
        if ends.len() == 1 && one_end.contains(&(top + 1)) {
            let mut near: Vec<u32> = p.keys().copied().filter(|c| !on_arc.contains(c) && !reserved.contains(c) && d(*c, top) > TOL).collect();
            by_dist(&mut near, top);
            if let Some(n) = near.first() {
                return Some(*n);
            }
        }
        if ends.len() == 1 {
            let mut cands: Vec<u32> = plain.iter().copied().filter(|c| *c > top && !used.contains(c) && !reserved.contains(c) && d(*c, ends[0]) > TOL).collect();
            cands.sort();
            if cands.is_empty() {
                cands = plain.iter().copied().filter(|c| *c > top && d(*c, ends[0]) > TOL).collect();
                cands.sort();
            }
            if cands.is_empty() {
                let mut near: Vec<u32> = plain.iter().copied().filter(|c| !used.contains(c) && d(*c, ends[0]) > TOL).collect();
                by_dist(&mut near, ends[0]);
                if near.is_empty() {
                    near = plain.iter().copied().filter(|c| d(*c, ends[0]) > TOL).collect();
                    by_dist(&mut near, ends[0]);
                }
                return near.first().copied();
            }
            return Some(cands[0]);
        }
        let eq = |c: u32| (d(c, ends[0]) - d(c, ends[1])).abs() < TOL && d(c, ends[0]) > TOL;
        let mut cands: Vec<u32> = plain.iter().copied().filter(|c| eq(*c)).collect();
        if cands.is_empty() {
            cands = plain.iter().copied().filter(|c| eq(*c)).collect();
        }
        if cands.is_empty() {
            cands = p.keys().copied().filter(|c| !ends.contains(c) && eq(*c)).collect();
        }
        cands.into_iter().min_by(|a, c| {
            let ka = (-tangent_joins(*a, ends), !used.contains(a), *a <= top, d(*a, ends[0]), *a);
            let kc = (-tangent_joins(*c, ends), !used.contains(c), *c <= top, d(*c, ends[0]), *c);
            ka.0.cmp(&kc.0).then(ka.1.cmp(&kc.1)).then(ka.2.cmp(&kc.2)).then(ka.3.total_cmp(&kc.3)).then(ka.4.cmp(&kc.4))
        })
    };
    let mut items: Vec<(&(String, u16), &Vec<u32>)> = curves.iter().collect();
    items.sort_by_key(|(_, ps)| *ps.iter().max().unwrap()); // stable, as Python's sorted
    for ((cname, cid), ps) in items {
        let ps = dedup(ps);
        if cname == LINE {
            if ps.len() == 2 {
                sk.lines.push((ps[0], ps[1]));
                sk.curve_of.insert(("line".into(), *cid), format!("l{}", sk.lines.len()));
            } else {
                sk.problems.push(format!("line {cid} has {} end points", ps.len()));
            }
        } else if ps.len() == 1 || ps.len() == 2 {
            let Some(c) = centre_for(&ps, &used) else {
                sk.problems.push(format!("arc {cid}: no centre found (ends {})", py_list(&ps)));
                continue;
            };
            used.insert(c);
            if ps.len() == 2 {
                sk.arcs.push((ps[0], ps[1], c));
                sk.curve_of.insert(("arc".into(), *cid), format!("a{}", sk.arcs.len()));
            } else {
                sk.circles.push((c, d(c, ps[0])));
                sk.curve_of.insert(("arc".into(), *cid), format!("c{}", sk.circles.len()));
            }
        } else {
            sk.problems.push(format!("arc {cid} has {} points", ps.len()));
        }
    }
}

pub fn py_list(v: &[u32]) -> String {
    format!("[{}]", v.iter().map(|x| x.to_string()).collect::<Vec<_>>().join(", "))
}

/// A circle read from one point whose centre wasn't found: a missing point numbered next to the
/// circle's point that a coincident relation (9) puts on a point read is its centre.
/// A circle whose radius is none of the sketch's circle dimensions, where it has some: through
/// the point it was read through, the one point at a dimensioned radius is its centre (see the Python).
fn dimensioned_circles(sk: &mut Sketch) {
    let mut radii: Vec<f64> = sk.dims.iter().filter(|d| d.cls == "sgCircleDim" && d.value != 0.0).map(|d| d.value.abs() / 2.0).collect();
    radii.sort_by(|a, b| a.partial_cmp(b).unwrap());
    radii.dedup();
    if radii.is_empty() {
        return;
    }
    let p = sk.points.clone();
    let d = |a: u32, c: u32| (p[&a].0 - p[&c].0).hypot(p[&a].1 - p[&c].1);
    let mut ids: Vec<u32> = p.keys().copied().collect();
    ids.sort();
    for n in 0..sk.circles.len() {
        let (c, r) = sk.circles[n];
        if radii.iter().any(|rr| (r - rr).abs() <= 1e-9) {
            continue;
        }
        let through: Vec<u32> = ids.iter().copied().filter(|&q| q != c && (d(c, q) - r).abs() <= 1e-9).collect();
        if through.len() != 1 {
            continue;
        }
        let t = through[0];
        let centres: Vec<u32> = sk.circles.iter().enumerate().filter(|(k, _)| *k != n).map(|(_, cc)| cc.0).collect();
        let mut hits: Vec<(u32, f64)> = Vec::new();
        for &q in &ids {
            for &rr in &radii {
                if q != t && q != c && !centres.contains(&q) && (d(q, t) - rr).abs() <= 1e-9 {
                    hits.push((q, rr));
                }
            }
        }
        if hits.len() == 1 {
            sk.circles[n] = hits[0];
        }
    }
}

fn centres_from_relations(sk: &mut Sketch) {
    for pr in sk.problems.clone() {
        let Some(rest) = pr.strip_prefix("arc ") else { continue };
        let Some((cid, ends)) = rest.split_once(": no centre found (ends [") else { continue };
        let Some(ends) = ends.strip_suffix("])") else { continue };
        let (Ok(cid), Ok(end)) = (cid.parse::<u16>(), ends.parse::<u32>()) else { continue };
        let mut at: Option<u32> = None;
        for r in &sk.relations {
            if r.kind != 9 {
                continue;
            }
            for g in &r.groups {
                let ids: Vec<u32> = g.iter().filter(|h| h.cls == "point").map(|h| h.id + 1).collect();
                if ids.len() != 2 {
                    continue;
                }
                for (a, c) in [(ids[0], ids[1]), (ids[1], ids[0])] {
                    if (a + 1 == end || a == end + 1) && !sk.points.contains_key(&a) && sk.points.contains_key(&c) && c != end && at.is_none() {
                        at = Some(c);
                    }
                }
            }
        }
        let Some(at) = at else { continue };
        let r = hypot(sk.points[&at], sk.points[&end]);
        if r < TOL {
            continue;
        }
        sk.problems.retain(|x| *x != pr);
        sk.circles.push((at, r));
        sk.curve_of.insert(("arc".into(), cid), format!("c{}", sk.circles.len()));
    }
}

/// Recover unresolved line-distance references from their saved relations. A reference is built
/// only from incidence points whose line is fixed by at least two points, or by an orientation and
/// one point. Every distance using the reference must match exactly.
fn recover_dimension_lines(sk: &mut Sketch) {
    fn point_option(handle: u32, mode: &str, p: &IndexMap<u32, (f64, f64)>, order: &[u32]) -> Option<u32> {
        let pid = match mode {
            "offset" => handle.checked_add(1),
            "direct" => Some(handle),
            "position" => order.get(handle as usize).copied(),
            _ => handle.checked_sub(1).and_then(|h| order.get(h as usize).copied()),
        }?;
        p.contains_key(&pid).then_some(pid)
    }

    fn on_curve(sk: &Sketch, p: &IndexMap<u32, (f64, f64)>, pid: u32, kind: &str, hid: u32) -> bool {
        let Some(cid) = sk.curve_of.get(&(kind.to_string(), hid as u16)).filter(|cid| !cid.is_empty()) else { return false };
        if kind == "line" && cid.starts_with('l') {
            let Some(&(a, b)) = cid[1..].parse::<usize>().ok().and_then(|n| sk.lines.get(n.saturating_sub(1))) else { return false };
            let (Some(&pa), Some(&pb), Some(&point)) = (p.get(&a), p.get(&b), p.get(&pid)) else { return false };
            let (dx, dy) = (pb.0 - pa.0, pb.1 - pa.1);
            let length = dx.hypot(dy);
            return length > 0.0 && ((point.0 - pa.0) * dy - (point.1 - pa.1) * dx).abs() <= 1e-9 * length;
        }
        if kind == "arc" {
            let Some(n) = cid[1..].parse::<usize>().ok().map(|n| n.saturating_sub(1)) else { return false };
            let (centre, radius) = if cid.starts_with('a') {
                let Some(&(a, _b, centre)) = sk.arcs.get(n) else { return false };
                let (Some(&pa), Some(&pc)) = (p.get(&a), p.get(&centre)) else { return false };
                (centre, hypot(pa, pc))
            } else {
                let Some(&(centre, radius)) = sk.circles.get(n) else { return false };
                (centre, radius)
            };
            let (Some(&point), Some(&pc)) = (p.get(&pid), p.get(&centre)) else { return false };
            return (hypot(point, pc) - radius).abs() <= 1e-9;
        }
        false
    }

    fn make_candidate(
        points: &[u32],
        orientation: Option<&str>,
        p: &mut IndexMap<u32, (f64, f64)>,
        sketch_points: &mut IndexMap<u32, (f64, f64)>,
    ) -> Option<(u32, u32)> {
        let unique = dedup(points);
        if unique.len() >= 2 {
            for (i, &a) in unique.iter().enumerate() {
                for &b in &unique[i + 1..] {
                    if hypot(p[&a], p[&b]) > TOL {
                        return Some((a, b));
                    }
                }
            }
            return None;
        }
        if unique.len() != 1 || orientation.is_none() {
            return None;
        }
        let a = unique[0];
        let (u, v) = p[&a];
        let horizontal = orientation == Some("horizontal");
        let mut ids: Vec<u32> = p.keys().copied().collect();
        ids.sort();
        let existing = ids.into_iter().find(|&pid| {
            pid != a && if horizontal { (p[&pid].1 - v).abs() < 1e-12 } else { (p[&pid].0 - u).abs() < 1e-12 }
        });
        let b = existing.unwrap_or_else(|| {
            let b = p.keys().max().copied().unwrap_or(0) + 1;
            let point = if horizontal { (u + 0.01, v) } else { (u, v + 0.01) };
            p.insert(b, point);
            sketch_points.insert(b, point);
            b
        });
        Some((a, b))
    }

    fn line_of(sk: &Sketch, handle: u32, proposed: &HashMap<u32, (u32, u32)>) -> Option<(u32, u32)> {
        if let Some(cid) = sk.curve_of.get(&("line".to_string(), handle as u16)) {
            if !cid.starts_with('l') {
                return None;
            }
            return cid[1..].parse::<usize>().ok().and_then(|n| sk.lines.get(n.saturating_sub(1))).copied();
        }
        proposed.get(&handle).copied()
    }

    fn valid_distance(sk: &Sketch, p: &IndexMap<u32, (f64, f64)>, dim: &Dim, proposed: &HashMap<u32, (u32, u32)>) -> bool {
        let lines: Vec<Option<(u32, u32)>> = dim.handles.iter().filter(|h| h.cls == "sgLineHandle").map(|h| line_of(sk, h.id, proposed)).collect();
        if lines.len() != 2 || lines.iter().any(Option::is_none) || lines[0] == lines[1] {
            return false;
        }
        let ((a, b), (c, d)) = (lines[0].unwrap(), lines[1].unwrap());
        let (pa, pb, pc, pd) = (p[&a], p[&b], p[&c], p[&d]);
        let (u, v) = ((pb.0 - pa.0, pb.1 - pa.1), (pd.0 - pc.0, pd.1 - pc.1));
        let (lu, lv) = (u.0.hypot(u.1), v.0.hypot(v.1));
        if lu == 0.0 || lv == 0.0 || (u.0 * v.1 - u.1 * v.0).abs() > 1e-9 * lu * lv {
            return false;
        }
        let distance = ((pc.0 - pa.0) * v.1 - (pc.1 - pa.1) * v.0).abs() / lv;
        (distance - dim.value.abs()).abs() < 1e-9
    }

    let mut p = sk.points.clone();
    p.entry(0).or_insert((0.0, 0.0));
    let order = if sk.point_order.is_empty() { sk.points.keys().copied().collect::<Vec<_>>() } else { sk.point_order.clone() };
    let mut missing: Vec<u32> = sk.dims.iter().filter(|d| d.cls == "sgLLDist").flat_map(|d| &d.handles)
        .filter(|h| h.cls == "sgLineHandle" && !sk.curve_of.contains_key(&("line".to_string(), h.id as u16)))
        .map(|h| h.id).collect();
    missing.sort();
    missing.dedup();
    if missing.is_empty() {
        return;
    }

    let mut candidates: IndexMap<u32, Vec<(u32, u32)>> = IndexMap::new();
    for &hid in &missing {
        let mut orientations = Vec::new();
        let mut incidence: IndexMap<(u32, &'static str), Vec<u32>> = IndexMap::new();
        for relation in &sk.relations {
            for group in &relation.groups {
                if !group.iter().any(|h| h.cls == "line" && h.id == hid) {
                    continue;
                }
                if matches!(relation.kind, 4 | 5) && group.len() == 1 {
                    orientations.push(if relation.kind == 4 { "horizontal" } else { "vertical" });
                    continue;
                }
                if !matches!(relation.kind, 9 | 12 | 13) {
                    continue;
                }
                let points: Vec<u32> = group.iter().filter(|h| h.cls == "point").map(|h| h.id).collect();
                let others: Vec<&Handle> = group.iter().filter(|h| h.cls != "point").collect();
                for mode in ["offset", "direct", "position", "position1"] {
                    let mut resolved = Vec::new();
                    for &hid2 in &points {
                        let Some(pid) = point_option(hid2, mode, &p, &order) else {
                            resolved.clear();
                            break;
                        };
                        if relation.kind == 13 && !others.is_empty() && !others.iter().any(|h| on_curve(sk, &p, pid, &h.cls, h.id)) {
                            resolved.clear();
                            break;
                        }
                        resolved.push(pid);
                    }
                    if !resolved.is_empty() {
                        incidence.entry((hid, mode)).or_default().extend(resolved);
                    }
                }
            }
        }
        let mut found = Vec::new();
        let orientation_options = if orientations.is_empty() { vec![None] } else { orientations.iter().map(|o| Some(*o)).collect() };
        for orientation in orientation_options {
            for points in incidence.values() {
                let Some((a, b)) = make_candidate(points, orientation, &mut p, &mut sk.points) else { continue };
                let (pa, pb) = (p[&a], p[&b]);
                if hypot(pa, pb) < TOL {
                    continue;
                }
                let mut same = false;
                for &(oa, ob) in &found {
                    let (oa, ob) = (p[&oa], p[&ob]);
                    let cross = ((pb.0 - pa.0) * (ob.1 - oa.1) - (pb.1 - pa.1) * (ob.0 - oa.0)).abs();
                    let scale = hypot(pa, pb) * hypot(oa, ob);
                    let same_point = ((pa.0 - oa.0) * (ob.1 - oa.1) - (pa.1 - oa.1) * (ob.0 - oa.0)).abs() <= 1e-9 * hypot(oa, ob);
                    if scale > 0.0 && cross <= 1e-9 * scale && same_point {
                        same = true;
                        break;
                    }
                }
                if !same {
                    found.push((a, b));
                }
            }
        }
        if !found.is_empty() {
            candidates.insert(hid, found);
        }
    }

    let mut accepted: HashMap<u32, (u32, u32)> = HashMap::new();
    for (&hid, options) in &candidates {
        let uses: Vec<&Dim> = sk.dims.iter().filter(|d| {
            d.cls == "sgLLDist" && d.handles.iter().any(|h| h.cls == "sgLineHandle" && h.id == hid)
        }).collect();
        let other_missing = uses.iter().any(|d| {
            d.handles.iter().any(|h| h.cls == "sgLineHandle" && h.id != hid && candidates.contains_key(&h.id))
        });
        if other_missing {
            continue;
        }
        let valid: Vec<(u32, u32)> = options.iter().copied().filter(|line| {
            let proposed = HashMap::from([(hid, *line)]);
            uses.iter().all(|d| valid_distance(sk, &p, d, &proposed))
        }).collect();
        if valid.len() == 1 {
            accepted.insert(hid, valid[0]);
        }
    }
    let mut unresolved_pairs: Vec<(&Dim, Vec<u32>)> = Vec::new();
    for dim in &sk.dims {
        if dim.cls != "sgLLDist" {
            continue;
        }
        let pair: Vec<u32> = dim.handles.iter().filter(|h| h.cls == "sgLineHandle" && candidates.contains_key(&h.id)).map(|h| h.id).collect();
        if pair.len() == 2 {
            unresolved_pairs.push((dim, pair));
        }
    }
    for (_, pair) in &unresolved_pairs {
        let mut valid_pairs = Vec::new();
        for &a in &candidates[&pair[0]] {
            for &b in &candidates[&pair[1]] {
                let proposed = HashMap::from([(pair[0], a), (pair[1], b)]);
                if unresolved_pairs.iter().all(|(dim, _)| valid_distance(sk, &p, dim, &proposed)) {
                    valid_pairs.push(proposed);
                }
            }
        }
        if valid_pairs.len() == 1 {
            accepted.extend(valid_pairs.remove(0));
        }
    }

    let mut accepted: Vec<(u32, (u32, u32))> = accepted.into_iter().collect();
    accepted.sort_by_key(|(hid, _)| *hid);
    for (hid, (a, b)) in accepted {
        sk.lines.push((a, b));
        sk.construction.insert(sk.lines.len() - 1);
        sk.curve_of.insert(("line".into(), hid as u16), format!("l{}", sk.lines.len()));
    }
}

/// An arc's other possible centre: the mirror of the centre across the chord, kept where no line
/// meets the arc tangentially at either end (a tangency would settle it).
/// An arc whose centre, as read, leaves every line meeting it at a corner, where another point
/// of the sketch is as far from both its ends and makes every one of those lines tangent: that
/// point is its centre (see the Python).
pub fn tangent_centres(sk: &mut Sketch) {
    let p = sk.points.clone();
    let tangent = |e: u32, o: u32, cx: f64, cy: f64| -> bool {
        let (ux, uy) = (p[&o].0 - p[&e].0, p[&o].1 - p[&e].1);
        let (rx, ry) = (p[&e].0 - cx, p[&e].1 - cy);
        (ux * rx + uy * ry).abs() <= 1e-6 * ux.hypot(uy) * rx.hypot(ry)
    };
    let mut ids: Vec<u32> = p.keys().copied().collect();
    ids.sort();
    for n in 0..sk.arcs.len() {
        let (a, c, ctr) = sk.arcs[n];
        let mut meet: Vec<(u32, u32)> = Vec::new();
        for &(la, lb) in &sk.lines {
            for e in [a, c] {
                if e == la || e == lb {
                    meet.push((e, if e == la { lb } else { la }));
                }
            }
        }
        if meet.is_empty() || meet.iter().any(|&(e, o)| tangent(e, o, p[&ctr].0, p[&ctr].1)) {
            continue;
        }
        for &q in &ids {
            if q == a || q == c || q == ctr {
                continue;
            }
            let (qx, qy) = p[&q];
            let da = (p[&a].0 - qx).hypot(p[&a].1 - qy);
            let dc = (p[&c].0 - qx).hypot(p[&c].1 - qy);
            if da > TOL && (da - dc).abs() <= 1e-6 * da && meet.iter().all(|&(e, o)| tangent(e, o, qx, qy)) {
                sk.arcs[n] = (a, c, q);
                break;
            }
        }
    }
}

pub fn alternative_centres(sk: &mut Sketch) {
    let p = &sk.points;
    let mut alts = Vec::new();
    for (n, &(a, c, ctr)) in sk.arcs.iter().enumerate() {
        let ((ax, ay), (bx, by), (cx, cy)) = (p[&a], p[&c], p[&ctr]);
        let chord = (bx - ax).hypot(by - ay);
        if chord < TOL {
            continue;
        }
        let mut tangent = false;
        for &(la, lb) in &sk.lines {
            for e in [a, c] {
                if e == la || e == lb {
                    let o = if e == la { lb } else { la };
                    let (ux, uy) = (p[&o].0 - p[&e].0, p[&o].1 - p[&e].1);
                    let (rx, ry) = (p[&e].0 - cx, p[&e].1 - cy);
                    if (ux * rx + uy * ry).abs() <= 1e-6 * ux.hypot(uy) * rx.hypot(ry) {
                        tangent = true;
                    }
                }
            }
        }
        if tangent {
            continue;
        }
        let (dx, dy) = ((bx - ax) / chord, (by - ay) / chord);
        let t = (cx - ax) * dx + (cy - ay) * dy;
        let (fx, fy) = (ax + t * dx, ay + t * dy);
        let (mx, my) = (2.0 * fx - cx, 2.0 * fy - cy);
        if (mx - cx).hypot(my - cy) > TOL {
            alts.push((n, (mx, my)));
        }
    }
    for (n, m) in alts {
        sk.alt_centres.insert(n, m);
    }
}

/// Keep confirmed contours and their dimensions, with reference lines as construction and no
/// unrelated points. Repeated handles on a dimension are one reference.
pub fn select_sketch_loops(sk: &Sketch, loops: &[Vec<String>]) -> Sketch {
    let mut keep: HashSet<String> = loops.iter().flatten().cloned().collect();
    let mut p = sk.points.clone();
    p.entry(0).or_insert((0.0, 0.0));
    let mut contour_points = HashSet::new();
    for cid in &keep {
        if cid.starts_with('l') {
            if let Some(line) = cid[1..].parse::<usize>().ok().and_then(|n| sk.lines.get(n.saturating_sub(1))) {
                contour_points.extend([line.0, line.1]);
            }
        } else if cid.starts_with('a') {
            if let Some(arc) = cid[1..].parse::<usize>().ok().and_then(|n| sk.arcs.get(n.saturating_sub(1))) {
                contour_points.extend([arc.0, arc.1, arc.2]);
            }
        } else if cid.starts_with('c') {
            if let Some(circle) = cid[1..].parse::<usize>().ok().and_then(|n| sk.circles.get(n.saturating_sub(1))) {
                contour_points.insert(circle.0);
            }
        }
    }
    let mut reference_lines = HashSet::new();
    for d in &sk.dims {
        if d.cls != "sgPntLineDist" {
            continue;
        }
        let mut seen = HashSet::new();
        let mut points: Vec<Vec<u32>> = Vec::new();
        for h in &d.handles {
            if h.cls != "sgPointHandle" || !seen.insert((h.cls.clone(), h.id)) {
                continue;
            }
            let mut options = Vec::new();
            if h.id == 0 {
                options.push(0);
            }
            for pid in [Some(h.id), h.id.checked_add(1)].into_iter().flatten() {
                if p.contains_key(&pid) && !options.contains(&pid) {
                    options.push(pid);
                }
            }
            points.push(options);
        }
        let mut curves = Vec::new();
        for h in &d.handles {
            let key = ("line".to_string(), h.id as u16);
            if h.cls == "sgLineHandle" && sk.curve_of.contains_key(&key) && !curves.contains(&key) {
                curves.push(key);
            }
        }
        for options in points {
            for pid in options {
                for curve in &curves {
                    let Some(cid) = sk.curve_of.get(curve) else { continue };
                    let Some(&(a, b)) = cid[1..].parse::<usize>().ok().and_then(|n| sk.lines.get(n.saturating_sub(1))) else { continue };
                    let (pa, pb) = (p[&a], p[&b]);
                    let (dx, dy) = (pb.0 - pa.0, pb.1 - pa.1);
                    let length = dx.hypot(dy);
                    let distance = if length > 0.0 { ((p[&pid].0 - pa.0) * dy - (p[&pid].1 - pa.1) * dx).abs() / length } else { -1.0 };
                    if (distance - d.value).abs() < 1e-9 {
                        let normal = (-dy / length, dx / length);
                        let projections: Vec<f64> = contour_points.iter().map(|pid| p[pid].0 * normal.0 + p[pid].1 * normal.1).collect();
                        let span = projections.iter().copied().reduce(f64::max).unwrap_or(0.0) - projections.iter().copied().reduce(f64::min).unwrap_or(0.0);
                        if keep.contains(cid) || (span - d.value.abs()).abs() < 1e-9 {
                            reference_lines.insert(cid.clone());
                        }
                    }
                }
            }
        }
    }
    let mut reference_curves = HashSet::new();
    for d in &sk.dims {
        if d.cls == "sgLLDist" || d.cls == "sgAnglDim" || d.cls == "sgPntLineDist" {
            for h in &d.handles {
                if h.cls == "sgLineHandle" {
                    if let Some(cid) = sk.curve_of.get(&("line".to_string(), h.id as u16)).filter(|cid| cid.starts_with('l')) {
                        reference_lines.insert(cid.clone());
                    }
                }
            }
        }
        if d.cls == "sgCircleDim" || d.cls == "sgPntLineDist" {
            // (an arc-centre-to-line dimension names both, so this is not an else)
            for h in &d.handles {
                if h.cls == "sgArcHandle" {
                    if let Some(cid) = sk.curve_of.get(&("arc".to_string(), h.id as u16)).filter(|cid| cid.starts_with('a') || cid.starts_with('c')) {
                        reference_curves.insert(cid.clone());
                    }
                }
            }
        }
    }
    // a relation's curves are kept too (as construction), so the clone can carry the
    // constraints; the selected loops alone stay profile geometry
    for rel in &sk.relations {
        for g in &rel.groups {
            for h in g {
                if h.cls == "line" {
                    if let Some(cid) = sk.curve_of.get(&("line".to_string(), h.id as u16)).filter(|cid| cid.starts_with('l')) {
                        reference_lines.insert(cid.clone());
                    }
                } else if h.cls == "arc" {
                    if let Some(cid) = sk.curve_of.get(&("arc".to_string(), h.id as u16)).filter(|cid| cid.starts_with('a') || cid.starts_with('c')) {
                        reference_curves.insert(cid.clone());
                    }
                }
            }
        }
    }
    let added_references: HashSet<String> = reference_lines.difference(&keep).cloned().collect();
    let added_curve_references: HashSet<String> = reference_curves.difference(&keep).cloned().collect();
    keep.extend(reference_lines.iter().cloned());
    keep.extend(reference_curves.iter().cloned());
    let mut out = sk.clone();
    out.point_order = if sk.point_order.is_empty() { sk.points.keys().copied().collect() } else { sk.point_order.clone() };
    let mut new_lines = HashMap::new();
    out.lines.clear();
    for (old, &(a, c)) in sk.lines.iter().enumerate() {
        if keep.contains(&format!("l{}", old + 1)) {
            new_lines.insert(old, out.lines.len());
            out.lines.push((a, c));
        }
    }
    out.construction = sk.construction.iter().filter_map(|old| new_lines.get(old).copied()).collect();
    for (old, new) in &new_lines {
        if added_references.contains(&format!("l{}", old + 1)) {
            out.construction.insert(*new);
        }
    }
    let arc_old: Vec<usize> = (0..sk.arcs.len()).filter(|n| keep.contains(&format!("a{}", n + 1))).collect();
    let circle_old: Vec<usize> = (0..sk.circles.len()).filter(|n| keep.contains(&format!("c{}", n + 1))).collect();
    out.arcs = arc_old.iter().map(|&n| sk.arcs[n]).collect();
    out.circles = circle_old.iter().map(|&n| sk.circles[n]).collect();
    out.construction_arcs = (0..arc_old.len()).filter(|&new| added_curve_references.contains(&format!("a{}", arc_old[new] + 1))).collect();
    out.construction_circles = (0..circle_old.len()).filter(|&new| added_curve_references.contains(&format!("c{}", circle_old[new] + 1))).collect();
    let mut renumbered = HashMap::new();
    for (old, new) in &new_lines {
        renumbered.insert(format!("l{}", old + 1), format!("l{}", new + 1));
    }
    let mut new = 0;
    for old in 0..sk.arcs.len() {
        if keep.contains(&format!("a{}", old + 1)) {
            new += 1;
            renumbered.insert(format!("a{}", old + 1), format!("a{new}"));
        }
    }
    new = 0;
    for old in 0..sk.circles.len() {
        if keep.contains(&format!("c{}", old + 1)) {
            new += 1;
            renumbered.insert(format!("c{}", old + 1), format!("c{new}"));
        }
    }
    out.curve_of = sk.curve_of.iter().filter_map(|(key, value)| renumbered.get(value).map(|v| (key.clone(), v.clone()))).collect();
    out.local_of = sk.local_of.iter().filter_map(|(key, value)| renumbered.get(key).map(|v| (v.clone(), *value))).collect();
    let allowed: HashSet<(String, u16)> = out.curve_of.keys().cloned().collect();
    let relevant = |groups: &[Vec<Handle>]| groups.iter().flatten().all(|h| h.cls == "point" || allowed.contains(&(h.cls.clone(), h.id as u16)));
    let candidate_relations: Vec<Relation> = sk.relations.iter().filter(|r| relevant(&r.groups)).cloned().collect();
    out.dims = Vec::new();
    for d in &sk.dims {
        let mut seen = HashSet::new();
        let handles: Vec<Handle> = d.handles.iter().filter(|h| seen.insert((*h).clone())).cloned().collect();
        let raw = handles.iter().map(|h| Handle {
            cls: match h.cls.as_str() {
                "sgPointHandle" => "point",
                "sgLineHandle" => "line",
                "sgArcHandle" => "arc",
                other => other,
            }.into(),
            id: h.id,
        }).collect::<Vec<_>>();
        if handles.is_empty() || relevant(&[raw]) {
            let mut dim = d.clone();
            dim.handles = handles;
            out.dims.push(dim);
        }
    }
    let mut used = HashSet::new();
    for &(a, b) in &out.lines {
        used.extend([a, b]);
    }
    for &(a, b, centre) in &out.arcs {
        used.extend([a, b, centre]);
    }
    used.extend(out.circles.iter().map(|c| c.0));
    let mut keep_point = |used: &mut HashSet<u32>, hid: u32| {
        if hid == 0 {
            used.insert(0);
        } else {
            used.extend([Some(hid), hid.checked_add(1)].into_iter().flatten().filter(|pid| p.contains_key(pid)));
        }
        for index in [Some(hid as usize), hid.checked_sub(1).map(|v| v as usize)].into_iter().flatten() {
            if let Some(pid) = out.point_order.get(index).filter(|pid| p.contains_key(*pid)) {
                used.insert(*pid);
            }
        }
    };
    for d in &out.dims {
        for h in &d.handles {
            if h.cls == "sgPointHandle" {
                keep_point(&mut used, h.id);
            }
        }
    }
    // a relation's points under every numbering reading (inert when kept; the writer's
    // unique-match discipline still decides which reading is written)
    for rel in &sk.relations {
        for g in &rel.groups {
            for h in g {
                if h.cls == "point" {
                    keep_point(&mut used, h.id);
                }
            }
        }
    }
    out.relations = Vec::new();
    for relation in candidate_relations {
        let mut kept = Vec::new();
        for group in relation.groups {
            let has_curve = group.iter().any(|h| h.cls != "point");
            let points: Vec<u32> = group.iter().filter(|h| h.cls == "point").filter_map(|h| h.id.checked_add(1)).filter(|pid| p.contains_key(pid)).collect();
            if has_curve || (!points.is_empty() && points.iter().all(|pid| used.contains(pid))) {
                kept.push(group);
                if has_curve {
                    used.extend(points);
                }
            }
        }
        if !kept.is_empty() {
            out.relations.push(Relation { kind: relation.kind, groups: kept });
        }
    }
    used.remove(&0);
    out.points.retain(|pid, _| used.contains(pid));
    let kept_points = &out.points;
    out.origin_points.retain(|pid| kept_points.contains_key(pid));
    out.offsets.clear();
    out
}

/// Recover a diameter dimension whose missing construction circle is fixed by two intersections.
pub fn recover_dimension_circles(sk: &mut Sketch) {
    let mut p = sk.points.clone();
    p.entry(0).or_insert((0.0, 0.0));
    let order = if sk.point_order.is_empty() { sk.points.keys().copied().collect::<Vec<_>>() } else { sk.point_order.clone() };
    let point_options = |handle: u32, mode: &str| -> Vec<u32> {
        let pid = match mode {
            "offset" => handle.checked_add(1),
            "direct" => Some(handle),
            "position" => order.get(handle as usize).copied(),
            _ => handle.checked_sub(1).and_then(|h| order.get(h as usize).copied()),
        };
        pid.filter(|pid| p.contains_key(pid)).into_iter().collect()
    };
    fn arc_centre(sk: &Sketch, hid: u32) -> Option<u32> {
        let cid = sk.curve_of.get(&("arc".to_string(), hid as u16))?;
        if cid.starts_with('c') {
            cid[1..].parse::<usize>().ok().and_then(|n| sk.circles.get(n.saturating_sub(1))).map(|c| c.0)
        } else if cid.starts_with('a') {
            cid[1..].parse::<usize>().ok().and_then(|n| sk.arcs.get(n.saturating_sub(1))).map(|a| a.2)
        } else {
            None
        }
    }
    fn arc_radius(sk: &Sketch, p: &IndexMap<u32, (f64, f64)>, hid: u32) -> Option<f64> {
        let cid = sk.curve_of.get(&("arc".to_string(), hid as u16))?;
        if cid.starts_with('c') {
            cid[1..].parse::<usize>().ok().and_then(|n| sk.circles.get(n.saturating_sub(1))).map(|c| c.1)
        } else if cid.starts_with('a') {
            cid[1..].parse::<usize>().ok().and_then(|n| sk.arcs.get(n.saturating_sub(1))).map(|&(a, _b, centre)| {
                let (pa, pc) = (p[&a], p[&centre]);
                (pa.0 - pc.0).hypot(pa.1 - pc.1)
            })
        } else {
            None
        }
    }
    for dim in sk.dims.clone() {
        if dim.cls != "sgCircleDim" || !sk.diameter_names.contains(&dim.name) || dim.handles.len() != 1 || dim.handles[0].cls != "sgArcHandle" {
            continue;
        }
        let hid = dim.handles[0].id;
        if sk.curve_of.contains_key(&("arc".to_string(), hid as u16)) {
            continue;
        }
        let mut points = Vec::new();
        for relation in &sk.relations {
            if relation.kind != 13 {
                continue;
            }
            for group in &relation.groups {
                if !group.iter().any(|h| h.cls == "arc" && h.id == hid) {
                    continue;
                }
                let others: Vec<u32> = group.iter().filter(|h| h.cls == "arc" && h.id != hid && sk.curve_of.contains_key(&("arc".to_string(), h.id as u16))).map(|h| h.id).collect();
                if others.len() != 1 {
                    continue;
                }
                let (Some(radius), Some(centre)) = (arc_radius(sk, &p, others[0]), arc_centre(sk, others[0])) else { continue };
                for point_handle in group.iter().filter(|h| h.cls == "point") {
                    for mode in ["offset", "direct", "position", "position1"] {
                        let options = point_options(point_handle.id, mode);
                        if options.len() != 1 {
                            continue;
                        }
                        let pid = options[0];
                        let (pa, pc) = (p[&pid], p[&centre]);
                        if ((pa.0 - pc.0).hypot(pa.1 - pc.1) - radius).abs() < 1e-9 {
                            points.push(pid);
                            break;
                        }
                    }
                }
            }
        }
        points.sort_unstable();
        points.dedup();
        if points.len() != 2 {
            continue;
        }
        let (pa, pb) = (p[&points[0]], p[&points[1]]);
        let centre = ((pa.0 + pb.0) / 2.0, (pa.1 + pb.1) / 2.0);
        let radius = (pa.0 - pb.0).hypot(pa.1 - pb.1) / 2.0;
        let centre_pid = p.iter().find(|(_, point)| (point.0 - centre.0).hypot(point.1 - centre.1) < 1e-12).map(|(pid, _)| *pid);
        if centre_pid.is_none() || (2.0 * radius - dim.value.abs()).abs() >= 1e-9 {
            continue;
        }
        if points.iter().any(|pid| {
            let point = p[pid];
            ((point.0 - centre.0).hypot(point.1 - centre.1) - radius).abs() >= 1e-9
        }) {
            continue;
        }
        sk.circles.push((centre_pid.unwrap(), radius));
        sk.construction_circles.insert(sk.circles.len() - 1);
        sk.curve_of.insert(("arc".to_string(), hid as u16), format!("c{}", sk.circles.len()));
    }
}

/// The sketch with the arcs in `flips` turned about their alternative centre.
pub fn with_centres(sk: &Sketch, flips: &[usize]) -> Sketch {
    let mut s2 = sk.clone();
    for &n in flips {
        if let Some(&m) = sk.alt_centres.get(&n) {
            let pid = 10_000_000 + n as u32; // a point of its own (no record holds the true centre)
            s2.points.insert(pid, m);
            let (a, c, _) = s2.arcs[n];
            s2.arcs[n] = (a, c, pid);
        }
    }
    s2
}

/// The next point record's `FF FF 1F 00` (older files: `FF FF 07 00`) in `b[lo..hi]`.
fn find_point_mark(b: &[u8], lo: usize, hi: usize) -> Option<usize> {
    let mut from = lo;
    while let Some(i) = find_in(b, &[0xff, 0xff], from, hi) {
        if i + 4 <= hi && matches!(b[i + 2], 0x07 | 0x1f) && b[i + 3] == 0 {
            return Some(i);
        }
        from = i + 1;
    }
    None
}

/// Construction lines, from the sketch's segment records (see the Python for the layout). The
/// references number points by file age (F-039): `point id - 1` in 2015+ files, positions in the
/// point-record list in pre-2015 ones. A file upgraded from pre-2015 keeps the old numbering in
/// the sketches it already had even though its stream now has the modern start number, so both
/// readings are tried per sketch and the one matching more of the edges already read wins (ties
/// go to the file age's). Used only when at least half of a sketch's normal records, and at least
/// two, give the ends of a line or arc already read.
fn read_segments(b: &[u8], sk: &mut Sketch, s: usize, e: usize, partial: &IndexMap<u16, Vec<u32>>, old: bool) {
    // pre-2015 numbering: positions in the point-record list; an id written twice (its first
    // record is the sketch's point) maps only from its first position.
    let pts: Vec<u32> = entities(b, s, e)
        .into_iter()
        .filter_map(|x| if let Ent::P(id, ..) = x { Some(id) } else { None })
        .collect();
    let mut first: HashMap<u32, usize> = HashMap::new();
    for (n, &id) in pts.iter().enumerate() {
        first.entry(id).or_insert(n);
    }
    let pos2id: Vec<Option<u32>> = (0..pts.len())
        .map(|n| if pts[n] != 0xFFFF_FFFF && first[&pts[n]] == n { Some(pts[n]) } else { None })
        .collect();
    let mut raw: Vec<(u32, u32, u32, u16, usize, Option<u32>, Option<[u16; 6]>, Option<u32>)> = Vec::new();
    let mut from = s;
    while let Some(i) = find_in(b, &[0xff, 0xff, 0x1f, 0x00], from, e) {
        from = i + 1;
        if i < s + 4 {
            continue;
        }
        let cid = u32_at(b, i - 4);
        if cid > 0xFFFF {
            continue;
        }
        let local = if i >= 8 { Some(u32_at(b, i - 8)) } else { None };
        let attr = if i >= 12 { Some(u32_at(b, i - 12)) } else { None };
        let Some(j) = find_in(b, &[0xf0, 0x3f], i, i + 80) else { continue };
        if b.get(j + 2..j + 4) == Some(&[0x1e, 0x00][..]) || b.get(j + 10..j + 12) == Some(&[0x1e, 0x00][..]) {
            continue; // a point record
        }
        let k = j + 2 + if b.get(j + 2..j + 10) == Some(&[0u8; 8][..]) { 8 } else { 0 };
        if k + 6 > b.len() {
            continue;
        }
        let (a, c, flag) = (u16_at(b, k) as u32, u16_at(b, k + 2) as u32, u16_at(b, k + 4));
        let tail = if k + 32 <= b.len() {
            Some(std::array::from_fn(|t| u16_at(b, k + 20 + 2 * t)))
        } else {
            None
        };
        raw.push((cid, a, c, flag, i, local, tail, attr));
    }
    let key2 = |x: u32, y: u32| if x <= y { (x, y) } else { (y, x) };
    let mut pairs: HashSet<(u32, u32)> =
        sk.lines.iter().map(|l| key2(l.0, l.1)).chain(sk.arcs.iter().map(|a| key2(a.0, a.1))).collect();
    // a full circle's segment record names its rim point twice (a == c): its pair is that point
    for &(ctr, r) in &sk.circles {
        if let Some(&p) = sk.points.get(&ctr) {
            for (&pid, &q) in sk.points.iter() {
                if (hypot(q, p) - r).abs() <= TOL {
                    pairs.insert(key2(pid, pid));
                }
            }
        }
    }
    let reading = |pos: bool| -> Option<(Vec<(u32, u32, u32, u16, usize, Option<u32>, Option<[u16; 6]>, Option<u32>)>, usize)> {
        let mut segs: Vec<(u32, u32, u32, u16, usize, Option<u32>, Option<[u16; 6]>, Option<u32>)> = Vec::new();
        for &(cid, a, c, flag, off, local, tail, attr) in &raw {
            if pos {
                if a as usize >= pos2id.len() || c as usize >= pos2id.len() {
                    continue;
                }
                let (Some(pa), Some(pc)) = (pos2id[a as usize], pos2id[c as usize]) else { continue };
                segs.push((cid, pa, pc, flag, off, local, tail, attr));
            } else {
                segs.push((cid, a + 1, c + 1, flag, off, local, tail, attr));
            }
        }
        let normal: Vec<(u32, u32)> = segs.iter().filter(|x| x.3 == 1).map(|x| key2(x.1, x.2)).collect();
        if normal.is_empty() {
            return None;
        }
        let good = normal.iter().filter(|pr| pairs.contains(pr)).count();
        (good >= normal.len().min(2) && 2 * good >= normal.len()).then_some((segs, good))
    };
    let mut chosen: Option<(bool, Vec<(u32, u32, u32, u16, usize, Option<u32>, Option<[u16; 6]>, Option<u32>)>, usize)> = None;
    for pos in if old { [true, false] } else { [false, true] } {
        if let Some((segs, good)) = reading(pos) {
            if chosen.as_ref().map_or(true, |c| good > c.2) {
                chosen = Some((pos, segs, good));
            }
        }
    }
    let Some((pos_mode, segs, _good)) = chosen else { return };
    // a flag-0 record with no attributes at all is an internal helper segment SolidWorks keeps
    // for relations or dimensions, not a construction line shown in the sketch (see the Python)
    let hidden = |flag: u16, attr: Option<u32>, local: Option<u32>| flag == 0 && attr == Some(0) && local == Some(0);
    for &(_cid, a, c, flag, _off, local, _tail, attr) in &segs {
        if hidden(flag, attr, local) && a != c {
            sk.srec_geom.retain(|k, v| !(k.0 == "line" && key2(v.0, v.1) == key2(a, c)));
        }
    }
    // A sketch can write the same pair twice: a curve's own segment (flag 1) and a construction
    // one sharing its ends (flag 0). A normal record written after the construction record
    // supersedes it (a rounded-rectangle offset sketch would otherwise mark all four sides of
    // its rounded rectangle construction). A sketch fillet also keeps the straight corner line it replaced alongside
    // the arc: the arc is the profile, so a line with the arc's exact ends is construction.
    let mut normals: HashMap<(u32, u32), usize> = HashMap::new();
    for &(_cid, a, c, flag, off, _local, _tail, _attr) in &segs {
        if flag == 1 {
            normals.insert(key2(a, c), off);
        }
    }
    let arc_ends: HashSet<(u32, u32)> = sk.arcs.iter().map(|a| key2(a.0, a.1)).collect();
    let construction = |flag: u16, pr: (u32, u32), off: usize| {
        flag == 0 && (arc_ends.contains(&pr) || normals.get(&pr).copied().unwrap_or(0) <= off)
    };
    if pos_mode {
        // pre-2015: match a record to an already-read line by its end points, not its curve id
        // (segment and point-handle curve ids are numbered apart here).
        let mut by_pair: HashMap<(u32, u32), usize> =
            sk.lines.iter().enumerate().map(|(n, l)| (key2(l.0, l.1), n)).collect();
        let mut used: HashSet<u16> = HashSet::new();
        for &(cid, a, c, flag, off, local, _tail, attr) in &segs {
            if hidden(flag, attr, local) {
                continue;
            }
            if a == c || !sk.points.contains_key(&a) || !sk.points.contains_key(&c) || hypot(sk.points[&a], sk.points[&c]) < TOL {
                continue;
            }
            let pr = key2(a, c);
            if let Some(&n) = by_pair.get(&pr) {
                if construction(flag, pr, off) {
                    sk.construction.insert(n);
                }
                continue;
            }
            let hit = partial
                .iter()
                .find(|(h, ps)| !used.contains(*h) && ps.iter().all(|x| *x == a || *x == c))
                .map(|(h, ps)| (*h, ps.len()));
            if hit.is_none() && flag != 0 {
                continue; // a normal line the point handles did not read; the handles are the source
            }
            sk.lines.push((a, c));
            by_pair.insert(pr, sk.lines.len() - 1);
            let key = ("line".to_string(), cid as u16);
            if !sk.curve_of.contains_key(&key) {
                // (don't overwrite a point handle's curve id)
                sk.curve_of.insert(key, format!("l{}", sk.lines.len()));
            }
            if let Some((h, n)) = hit {
                let gone = format!("line {h} has {n} end points");
                sk.problems.retain(|p| *p != gone);
                used.insert(h);
            }
            if construction(flag, pr, off) {
                sk.construction.insert(sk.lines.len() - 1);
            }
        }
        record_segment_locals(sk, &segs, pos_mode, &pos2id);
        return;
    }
    for &(cid, a, c, flag, off, local, _tail, attr) in &segs {
        if hidden(flag, attr, local) {
            continue;
        }
        if a == c || !sk.points.contains_key(&a) || !sk.points.contains_key(&c) || hypot(sk.points[&a], sk.points[&c]) < TOL {
            continue;
        }
        let key = ("line".to_string(), cid as u16);
        if let Some(cur) = sk.curve_of.get(&key).cloned() {
            let n: usize = cur[1..].parse::<usize>().unwrap_or(1) - 1;
            if construction(flag, key2(a, c), off) && cur.starts_with('l') && key2(sk.lines[n].0, sk.lines[n].1) == key2(a, c) {
                sk.construction.insert(n);
            }
            continue;
        }
        if let Some(pp) = partial.get(&(cid as u16)) {
            if pp.iter().all(|x| *x == a || *x == c) {
                sk.lines.push((a, c));
                sk.curve_of.insert(key, format!("l{}", sk.lines.len()));
                let gone = format!("line {cid} has {} end points", pp.len());
                sk.problems.retain(|pr| *pr != gone);
                if flag == 0 {
                    sk.construction.insert(sk.lines.len() - 1);
                }
                continue;
            }
        }
        if flag != 0 || sk.lines.iter().any(|l| key2(l.0, l.1) == key2(a, c)) {
            continue;
        }
        sk.lines.push((a, c));
        sk.construction.insert(sk.lines.len() - 1);
        sk.curve_of.insert(key, format!("l{}", sk.lines.len()));
    }
    record_segment_locals(sk, &segs, pos_mode, &pos2id);
}

/// The sketch entity number face refs use (`moFromSktEntSurfIdRep_c,<feature>,<entity>`) is the
/// u32 just before each segment record's curve id: map it to the curve it names (see the Python
/// `_read_segments`' `record_locals`).
fn record_segment_locals(
    sk: &mut Sketch,
    segs: &[(u32, u32, u32, u16, usize, Option<u32>, Option<[u16; 6]>, Option<u32>)],
    pos_mode: bool,
    pos2id: &[Option<u32>],
) {
    let key2 = |x: u32, y: u32| if x <= y { (x, y) } else { (y, x) };
    for &(_cid, a, c, _flag, _off, local, tail, _attr) in segs {
        let Some(local) = local else { continue };
        if a == c {
            if let Some(tail) = tail.filter(|t| t[1] == 0xFFFE) {
                let ctr = if pos_mode {
                    pos2id.get(tail[0] as usize).copied().flatten()
                } else {
                    Some(tail[0] as u32 + 1)
                };
                if let Some(ctr) = ctr {
                    for (n, (cc, _r)) in sk.circles.iter().enumerate() {
                        if *cc == ctr {
                            sk.local_of.entry(format!("c{}", n + 1)).or_insert(local);
                        }
                    }
                }
            }
            continue;
        }
        if !sk.points.contains_key(&a) || !sk.points.contains_key(&c) {
            continue;
        }
        let pr = key2(a, c);
        if let Some(n) = sk.lines.iter().position(|l| key2(l.0, l.1) == pr) {
            sk.local_of.insert(format!("l{}", n + 1), local);
            continue;
        }
        if let Some((n, _)) = sk.arcs.iter().enumerate().find(|(_, ar)| key2(ar.0, ar.1) == pr) {
            if let Some(tail) = tail.filter(|t| t[1] == 0xFFFE) {
                let mid = if pos_mode {
                    pos2id.get(tail[0] as usize).copied().flatten()
                } else {
                    Some(tail[0] as u32 + 1)
                };
                if let Some(mid) = mid {
                    if mid != sk.arcs[n].2 {
                        continue;
                    }
                }
            }
            sk.local_of.insert(format!("a{}", n + 1), local);
        }
    }
}

const DIM_CLASSES: [&str; 8] = [
    "sgPntPntDist", "sgPntPntHorDist", "sgPntPntVertDist", "sgCircleDim", "sgPntLineDist", "sgLLDist", "sgAnglDim",
    "sgSkOffsetDim",
];

/// The value of a dimension's parameter record starting at s (see the Python for the layout), in
/// metres or radians.
pub fn param_value(b: &[u8], s: usize) -> Option<f64> {
    let mut i = find_in(b, &[0xff, 0xfe, 0xff], s, s + 16)?;
    i += 4 + 2 * *b.get(i + 3)? as usize + 8;
    if b.get(i..i + 4) != Some(&[0xff; 4][..]) {
        return None;
    }
    let mut j = i + 8;
    if b.get(j..j + 3) == Some(&[0xff, 0xfe, 0xff][..]) {
        j += 4 + 2 * *b.get(j + 3)? as usize;
    }
    if b.get(j..j + 2) == Some(&[0, 0][..]) && j + 10 <= b.len() {
        return Some(f64_at(b, j + 2));
    }
    // saved by SolidWorks 2012: `FF FF FF FF`, 2 zero bytes and the double (see the Python)
    if b.get(i + 4..i + 6) == Some(&[0, 0][..]) && i + 14 <= b.len() {
        return Some(f64_at(b, i + 6));
    }
    None
}

fn rel_head() -> &'static Regex {
    static R: OnceLock<Regex> = OnceLock::new();
    R.get_or_init(|| Regex::new(r"(?s-u)([\x00-\xff])\x00\x00\x00\x02\x00\x00\x00(?:\x00\x00){1,2}\xfe\xff\x00\x00").unwrap())
}

fn handle_re() -> &'static Regex {
    static R: OnceLock<Regex> = OnceLock::new();
    R.get_or_init(|| Regex::new(r"(?s-u)([\x00-\xff][\x80-\xff])([\x00-\xff]{2})\xff\xff\xff\xff\x00\x00\x00\x00").unwrap())
}

pub(super) fn parameter_records(b: &[u8], s: usize, e: usize) -> Vec<(usize, String)> {
    let mut out = Vec::new();
    let mut from = s;
    while let Some(j) = find_in(b, &[0xff, 0xfe, 0xff], from, e) {
        from = j + 1;
        let Some(&ln) = b.get(j + 3) else { continue };
        if !(1..=32).contains(&ln) || j + 4 + 2 * ln as usize > b.len() {
            continue;
        }
        let nm = utf16(&b[j + 4..j + 4 + 2 * ln as usize]);
        if nm.starts_with('D') && nm.len() > 1 && nm[1..].bytes().all(|c| c.is_ascii_digit()) {
            out.push((j, nm));
        }
    }
    out
}

pub(super) fn dimension_handles(b: &[u8], tags: &Tags, j: usize, end: usize, parameters: &[(usize, String)]) -> Vec<Handle> {
    let mut end = parameters.iter().filter(|(at, _)| *at > j).map(|(at, _)| *at).min().unwrap_or(end).min(end).min(b.len());
    if j < end {
        if let Some(m) = rel_head().find(&b[j..end]) {
            end = j + m.start();
        }
    }
    let mut handles = Vec::new();
    let mut k = j;
    while k + 12 <= end && k + 12 <= b.len() {
        if b[k + 1] & 0x80 != 0 && b[k + 4..k + 8] == [0xff; 4] && b[k + 8..k + 12] == [0u8; 4] {
            let mut cname = tags.get(&(u16_at(b, k) as u32)).cloned().unwrap_or_default();
            if cname == "moOriginProfileFeature_c" {
                cname = "sgPointHandle".into();
            }
            handles.push(Handle { cls: cname, id: u16_at(b, k + 2) as u32 });
            k += 12;
        } else {
            if !handles.is_empty() {
                break;
            }
            k += 1;
        }
    }
    handles
}

/// Read each dimension class's current parameter and only the handles before the next parameter.
fn read_dimensions(b: &[u8], raw_tags: &Tags, declared: &Tags, sk: &mut Sketch, s: usize, e: usize) {
    let e = e.min(b.len());
    let mut estimated = raw_tags.clone();
    if let Some(point_tag) = declared.iter().find(|(_, cls)| *cls == "sgPointHandle").map(|(tag, _)| *tag) {
        for curve_cls in ["sgLineHandle", "sgArcHandle"] {
            let Some(curve_tag) = declared.iter().find(|(_, cls)| *cls == curve_cls).map(|(tag, _)| *tag) else { continue };
            let Some(observed) = raw_tags.iter().filter(|(_, cls)| *cls == curve_cls).map(|(tag, _)| *tag).min() else { continue };
            let want = observed as i64 - (curve_tag as i64 - point_tag as i64);
            let mut unknown = HashSet::new();
            for rel in rel_head().captures_iter(&b[s..e]) {
                let start = s + rel.get(0).unwrap().end();
                let end = e.min(start + 200);
                for h in handle_re().captures_iter(&b[start..end]) {
                    let tag = u16_at(b, start + h.get(1).unwrap().start()) as u32;
                    if !matches!(raw_tags.get(&tag).map(String::as_str), Some("sgPointHandle" | "sgLineHandle" | "sgArcHandle")) {
                        unknown.insert(tag);
                    }
                }
            }
            if let Some(tag) = unknown.into_iter().filter(|tag| (*tag as i64 - want).abs() <= 6).min_by_key(|tag| (*tag as i64 - want).abs()) {
                estimated.insert(tag, "sgPointHandle".into());
            }
            break;
        }
    }
    let tags = &estimated;
    let mut starts: Vec<(usize, String, usize)> = Vec::new();
    let mut boundaries: Vec<(usize, Option<String>)> = Vec::new();
    let mut from = s;
    while let Some(i) = find_in(b, &[0xff, 0xff, 0x01, 0x00], from, e) {
        from = i + 1;
        if b.get(i + 5) != Some(&0) || i + 6 > e {
            continue;
        }
        let n = b[i + 4] as usize;
        let name: String = b[(i + 6).min(b.len())..(i + 6 + n).min(b.len())].iter().map(|&c| c as char).collect();
        if name.as_bytes().first().is_some_and(|c| c.is_ascii_alphabetic()) && name.bytes().all(|c| c.is_ascii_alphanumeric() || c == b'_') {
            boundaries.push((i, DIM_CLASSES.contains(&name.as_str()).then(|| name.clone())));
        }
        if DIM_CLASSES.contains(&name.as_str()) {
            starts.push((i, name, i + 6 + n));
        }
    }
    let tag_of: HashMap<&str, u32> = tags.iter().map(|(k, v)| (v.as_str(), *k)).collect();
    for cls in DIM_CLASSES {
        let Some(&t) = tag_of.get(cls) else { continue };
        if t > 0xFFFF {
            continue;
        }
        let mut needle = (t as u16).to_le_bytes().to_vec();
        needle.extend_from_slice(&[0, 0, 0, 0]);
        let mut from = s;
        while let Some(i) = find_in(b, &needle, from, e) {
            from = i + needle.len();
            starts.push((i, cls.to_string(), i + 2));
            boundaries.push((i, Some(cls.to_string())));
        }
    }
    boundaries.sort();
    let parameters = parameter_records(b, s, e);
    for &(j, _) in &parameters {
        if j < s + 10 || b[j - 8..j - 4] != [0; 4] || u16_at(b, j - 10) & 0x8000 == 0 {
            continue;
        }
        if let Some(Some(cls)) = boundaries.iter().filter(|(at, _)| *at <= j - 10).map(|(_, cls)| cls).last() {
            let handles = dimension_handles(b, tags, j, e, &parameters);
            let count = |kind: &str| handles.iter().filter(|h| h.cls == kind).count();
            let compatible = match cls.as_str() {
                "sgPntPntDist" | "sgPntPntHorDist" | "sgPntPntVertDist" => count("sgPointHandle") >= 2,
                "sgLLDist" | "sgAnglDim" => count("sgLineHandle") >= 2,
                "sgCircleDim" => count("sgArcHandle") >= 1,
                "sgPntLineDist" => count("sgPointHandle") >= 1 && count("sgLineHandle") >= 1,
                _ => false,
            };
            if compatible {
                starts.push((j - 10, cls.clone(), j - 2));
            }
        }
    }
    starts.sort();
    let mut found: IndexMap<String, (String, f64, Vec<Handle>)> = IndexMap::new();
    for n in 0..starts.len() {
        let (i, ref cls, data) = starts[n];
        let end = if n + 1 < starts.len() { starts[n + 1].0 } else { e.min(i + 600) };
        let Some(first) = find_in(b, &[0xff, 0xfe, 0xff], data, data + 40) else { continue };
        let ln = *b.get(first + 3).unwrap_or(&0) as usize;
        let nm = utf16(&b[(first + 4).min(b.len())..(first + 4 + 2 * ln).min(b.len())]);
        let Some(j) = parameters.iter().filter(|(at, name)| *at >= data && *at < end && name == &nm).map(|(at, _)| *at).last() else { continue };
        let Some(v) = param_value(b, j.saturating_sub(2)) else { continue };
        if nm.is_empty() {
            continue;
        }
        let handles = dimension_handles(b, tags, j, end, &parameters);
        found.insert(nm, (cls.clone(), v, handles));
    }
    let order = if sk.point_order.is_empty() { sk.points.keys().copied().collect::<Vec<_>>() } else { sk.point_order.clone() };
    let mut raw_points: Vec<(u32, f64, f64, bool)> = entities(b, s, e).iter().filter_map(|x| {
        if let Ent::P(pid, x, y, located) = x { Some((*pid, *x, *y, *located)) } else { None }
    }).collect();
    if raw_points.is_empty() {
        raw_points.extend(order.iter().map(|pid| (*pid, sk.points[pid].0, sk.points[pid].1, true)));
    }
    for &(j, ref nm) in &parameters {
        if found.contains_key(nm) {
            continue;
        }
        let handles = dimension_handles(b, tags, j, e, &parameters);
        let kinds: Vec<&str> = handles.iter().map(|h| h.cls.as_str()).collect();
        let Some(v) = param_value(b, j.saturating_sub(2)) else { continue };
        if kinds == ["sgPointHandle", "sgPointHandle"] {
            // the handles' numbering differs by file: the record position (with the record's own
            // coordinates checked against the point), the point id directly, or the position one
            // back. Each reading is taken only when its measure equals the saved value exactly;
            // the first reading that fits is used (the same discipline as the writer's modes).
            let mut readings: Vec<([(f64, f64); 2], Vec<Handle>)> = Vec::new();
            let positions: Vec<Vec<usize>> = handles.iter().map(|h| {
                let mut candidates = Vec::new();
                if let Some(&(pid, x, y, true)) = raw_points.get(h.id as usize) {
                    if pid != 0xFFFF_FFFF {
                        candidates.extend(order.iter().enumerate().filter(|(_, q)| {
                            sk.points.get(*q).is_some_and(|p| **q == pid && (p.0 - x).hypot(p.1 - y) < 1e-12)
                        }).map(|(i, _)| i));
                    }
                }
                candidates
            }).collect();
            if positions.iter().all(|candidates| candidates.len() == 1) {
                let pts = [raw_points[handles[0].id as usize], raw_points[handles[1].id as usize]];
                readings.push(([(pts[0].1, pts[0].2), (pts[1].1, pts[1].2)],
                               positions.into_iter().map(|candidates| Handle { cls: "sgPointHandle".into(), id: candidates[0] as u32 }).collect()));
            }
            if handles.iter().all(|h| sk.points.contains_key(&h.id)) {
                readings.push(([sk.points[&handles[0].id], sk.points[&handles[1].id]],
                               handles.iter().map(|h| Handle { cls: "sgPointHandle".into(), id: h.id }).collect()));
            }
            // handle 0 can name the origin (the writer reads it so): (0, 0) with the measure checked
            if handles.iter().any(|h| h.id == 0) && handles.iter().all(|h| h.id == 0 || sk.points.contains_key(&h.id)) {
                let pt = |h: &Handle| if h.id == 0 { (0.0, 0.0) } else { sk.points[&h.id] };
                readings.push(([pt(&handles[0]), pt(&handles[1])],
                               handles.iter().map(|h| Handle { cls: "sgPointHandle".into(), id: h.id }).collect()));
            }
            if handles.iter().all(|h| h.id > 0 && (h.id as usize) <= order.len() && sk.points.contains_key(&order[h.id as usize - 1])) {
                readings.push(([sk.points[&order[handles[0].id as usize - 1]], sk.points[&order[handles[1].id as usize - 1]]],
                               handles.iter().map(|h| Handle { cls: "sgPointHandle".into(), id: order[h.id as usize - 1] }).collect()));
            }
            for (pts, normalized) in readings {
                let (dx, dy) = (pts[1].0 - pts[0].0, pts[1].1 - pts[0].1);
                let measures = [("sgPntPntDist", dx.hypot(dy)), ("sgPntPntHorDist", dx.abs()), ("sgPntPntVertDist", dy.abs())];
                if let Some((cls, _)) = measures.into_iter().find(|(_, measure)| (measure - v).abs() < 1e-9) {
                    found.insert(nm.clone(), (cls.into(), v, normalized));
                    break;
                }
            }
        } else if kinds.len() == 2 && kinds.iter().all(|k| *k == "sgPointHandle" || *k == "sgArcHandle") {
            // a distance whose end is a circle/arc entity names that entity's centre (see the Python)
            let endpoints = |kind: &str, h: u32| -> Vec<((f64, f64), Handle)> {
                if kind == "sgArcHandle" {
                    let cid = sk.curve_of.get(&("arc".to_string(), h as u16)).cloned();
                    let centre = cid.and_then(|cid| {
                        if cid.starts_with('c') {
                            cid[1..].parse::<usize>().ok().and_then(|n| sk.circles.get(n.saturating_sub(1))).map(|c| c.0)
                        } else if cid.starts_with('a') {
                            cid[1..].parse::<usize>().ok().and_then(|n| sk.arcs.get(n.saturating_sub(1))).map(|&(_, _, ctr)| ctr)
                        } else {
                            None
                        }
                    });
                    return centre.filter(|c| sk.points.contains_key(c))
                        .map(|c| vec![(sk.points[&c], Handle { cls: "sgArcHandle".into(), id: h })])
                        .unwrap_or_default();
                }
                let mut out = Vec::new();
                if let Some(&(pid, x, y, true)) = raw_points.get(h as usize) {
                    if pid != 0xFFFF_FFFF {
                        let candidates: Vec<usize> = order.iter().enumerate().filter(|(_, q)| {
                            sk.points.get(*q).is_some_and(|p| **q == pid && (p.0 - x).hypot(p.1 - y) < 1e-12)
                        }).map(|(i, _)| i).collect();
                        if candidates.len() == 1 {
                            out.push((sk.points[&pid], Handle { cls: "sgPointHandle".into(), id: candidates[0] as u32 }));
                        }
                    }
                }
                if sk.points.contains_key(&h) {
                    out.push((sk.points[&h], Handle { cls: "sgPointHandle".into(), id: h }));
                }
                if h == 0 {
                    out.push(((0.0, 0.0), Handle { cls: "sgPointHandle".into(), id: 0 }));
                }
                if h > 0 && (h as usize) <= order.len() && sk.points.contains_key(&order[h as usize - 1]) {
                    out.push((sk.points[&order[h as usize - 1]], Handle { cls: "sgPointHandle".into(), id: order[h as usize - 1] }));
                }
                out
            };
            let mut readings: IndexMap<String, (String, f64, Vec<Handle>)> = IndexMap::new();
            for (p0, n0) in endpoints(&handles[0].cls, handles[0].id) {
                for (p1, n1) in endpoints(&handles[1].cls, handles[1].id) {
                    let (dx, dy) = (p1.0 - p0.0, p1.1 - p0.1);
                    let measures = [("sgPntPntDist", dx.hypot(dy)), ("sgPntPntHorDist", dx.abs()), ("sgPntPntVertDist", dy.abs())];
                    if let Some((cls, _)) = measures.into_iter().find(|(_, measure)| (measure - v).abs() < 1e-9) {
                        let normalized = vec![n0.clone(), n1.clone()];
                        let key = format!("{cls}:{:?}", normalized.iter().map(|h| (h.cls.clone(), h.id)).collect::<Vec<_>>());
                        readings.entry(key).or_insert((cls.into(), v, normalized));
                    }
                }
            }
            if readings.len() == 1 {
                let (_, val) = readings.into_iter().next().unwrap();
                found.insert(nm.clone(), val);
            }
        } else if kinds == ["sgLineHandle", "sgLineHandle"] {
            let keys = handles.iter().map(|h| ("line".to_string(), h.id as u16)).collect::<Vec<_>>();
            if keys.iter().all(|key| sk.curve_of.contains_key(key)) {
                let cids = keys.iter().map(|key| sk.curve_of[key].clone()).collect::<Vec<_>>();
                if cids[0] != cids[1] && cids.iter().all(|cid| cid.starts_with('l')) {
                    let lines = cids.into_iter().map(|cid| cid[1..].parse::<usize>().ok().and_then(|n| sk.lines.get(n.saturating_sub(1)).copied())).collect::<Vec<_>>();
                    if let [Some((a, b)), Some((c, d))] = lines.as_slice() {
                        let (pa, pb, pc, pd) = (sk.points[a], sk.points[b], sk.points[c], sk.points[d]);
                        let (u, w) = ((pb.0 - pa.0, pb.1 - pa.1), (pd.0 - pc.0, pd.1 - pc.1));
                        let (lu, lw) = (u.0.hypot(u.1), w.0.hypot(w.1));
                        if lu > 0.0 && lw > 0.0 && (u.0 * w.1 - u.1 * w.0).abs() < 1e-9 * lu * lw {
                            let distance = ((pc.0 - pa.0) * w.1 - (pc.1 - pa.1) * w.0).abs() / lw;
                            if (distance - v.abs()).abs() < 1e-9 {
                                found.insert(nm.clone(), ("sgLLDist".into(), v, handles));
                            }
                        }
                    }
                }
            }
        } else if kinds == ["sgPointHandle", "sgLineHandle"] {
            let h = handles[0].id as usize;
            let mut candidates = Vec::new();
            if let Some(&(pid, x, y, true)) = raw_points.get(h) {
                if pid != 0xFFFF_FFFF {
                    candidates.extend(order.iter().enumerate().filter(|(_, q)| {
                        sk.points.get(*q).is_some_and(|p| **q == pid && (p.0 - x).hypot(p.1 - y) < 1e-12)
                    }).map(|(i, _)| i));
                }
            }
            let key = ("line".to_string(), handles[1].id as u16);
            let cid = sk.curve_of.get(&key).cloned();
            if candidates.len() == 1 {
                if let Some(cid) = cid.filter(|cid| cid.starts_with('l')) {
                    if let Some(&(a, b)) = cid[1..].parse::<usize>().ok().and_then(|n| sk.lines.get(n.saturating_sub(1))) {
                        let (p, pa, pb) = (raw_points[h], sk.points[&a], sk.points[&b]);
                        let (dx, dy) = (pb.0 - pa.0, pb.1 - pa.1);
                        let length = dx.hypot(dy);
                        let distance = if length > 0.0 { ((p.1 - pa.0) * dy - (p.2 - pa.1) * dx).abs() / length } else { -1.0 };
                        if (distance - v).abs() < 1e-9 {
                            let normalized = vec![Handle { cls: "sgPointHandle".into(), id: candidates[0] as u32 }, handles[1].clone()];
                            found.insert(nm.clone(), ("sgPntLineDist".into(), v, normalized));
                        }
                    }
                }
            }
            if !found.contains_key(nm) && sk.curve_of.get(&key).is_none() {
                // the line can be projected model geometry: SolidWorks stores the dimension's
                // attachment — the projected edge's endpoints and the measured value — in the
                // sketch's records (F-038, see the Python). Unique (line, anchor) only.
                let mut anchors: Vec<u32> = Vec::new();
                if let Some(&(pid, x, y, true)) = raw_points.get(h) {
                    if pid != 0xFFFF_FFFF {
                        let cands: Vec<u32> = order.iter().filter(|q| sk.points.get(*q).is_some_and(|p| **q == pid && (p.0 - x).hypot(p.1 - y) < 1e-12)).copied().collect();
                        if cands.len() == 1 {
                            anchors.push(cands[0]);
                        }
                    }
                }
                if sk.points.contains_key(&(h as u32)) {
                    anchors.push(h as u32);
                }
                if h > 0 && h <= order.len() && sk.points.contains_key(&order[h - 1]) {
                    anchors.push(order[h - 1]);
                }
                if h == 0 {
                    anchors.push(0);
                }
                let mut ptab = sk.points.clone();
                ptab.entry(0).or_insert((0.0, 0.0));
                anchors.sort_unstable();
                anchors.dedup();
                let mut combos: Vec<((f64, f64), (f64, f64), u32)> = Vec::new();
                for line in attachment_lines(b, s, e, v) {
                    let ((x1, y1), (x2, y2)) = line;
                    let (dx, dy) = (x2 - x1, y2 - y1);
                    let length = dx.hypot(dy);
                    for &pid in &anchors {
                        let pa = ptab[&pid];
                        let distance = if length > 0.0 { ((pa.0 - x1) * dy - (pa.1 - y1) * dx).abs() / length } else { -1.0 };
                        if (distance - v).abs() < 1e-9 && !combos.contains(&(line.0, line.1, pid)) {
                            combos.push((line.0, line.1, pid));
                        }
                    }
                }
                if combos.len() == 1 {
                    let ((x1, y1), (x2, y2), pid) = combos[0];
                    let mut new_ids = Vec::new();
                    for xy in [(x1, y1), (x2, y2)] {
                        let existing = sk.points.iter().find(|(_, p2)| (p2.0 - xy.0).hypot(p2.1 - xy.1) < 1e-12).map(|(q, _)| *q);
                        match existing {
                            Some(q) => new_ids.push(q),
                            None => {
                                let nid = sk.points.keys().max().copied().unwrap_or(0) + 1;
                                sk.points.insert(nid, xy);
                                new_ids.push(nid);
                            }
                        }
                    }
                    sk.lines.push((new_ids[0], new_ids[1]));
                    let n = sk.lines.len() - 1;
                    sk.construction.insert(n);
                    sk.curve_of.insert(key.clone(), format!("l{}", n + 1));
                    let normalized = vec![Handle { cls: "sgPointHandle".into(), id: pid }, handles[1].clone()];
                    found.insert(nm.clone(), ("sgPntLineDist".into(), v, normalized));
                }
            }
        } else if kinds == ["sgArcHandle"] {
            let key = ("arc".to_string(), handles[0].id as u16);
            let cid = sk.curve_of.get(&key).cloned();
            let mut r = None;
            if let Some(cid) = cid {
                if cid.starts_with('c') {
                    r = cid[1..].parse::<usize>().ok().and_then(|n| sk.circles.get(n.saturating_sub(1))).map(|c| c.1);
                } else if cid.starts_with('a') {
                    r = cid[1..].parse::<usize>().ok().and_then(|n| sk.arcs.get(n.saturating_sub(1))).map(|&(a, _b, ctr)| {
                        let (pa, pc) = (sk.points[&a], sk.points[&ctr]);
                        (pa.0 - pc.0).hypot(pa.1 - pc.1)
                    });
                }
            }
            if r.is_some_and(|r| (r - v).abs() < 1e-9 || (2.0 * r - v).abs() < 1e-9) {
                found.insert(nm.clone(), ("sgCircleDim".into(), v, handles));
            }
        }
    }
    for (_nm, (cls, v, handles)) in found.iter_mut() {
        if !matches!(cls.as_str(), "sgPntPntDist" | "sgPntPntHorDist" | "sgPntPntVertDist") || handles.is_empty() || handles.iter().any(|h| h.cls != "sgSketch") {
            continue;
        }
        let positions: Vec<Vec<usize>> = handles.iter().map(|h| {
            let mut candidates = Vec::new();
            if let Some(&(pid, x, y, true)) = raw_points.get(h.id as usize) {
                if pid != 0xFFFF_FFFF {
                    candidates.extend(order.iter().enumerate().filter(|(_, q)| {
                        sk.points.get(*q).is_some_and(|p| **q == pid && (p.0 - x).hypot(p.1 - y) < 1e-12)
                    }).map(|(i, _)| i));
                }
            }
            candidates
        }).collect();
        if positions.len() != 2 || positions.iter().any(|candidates| candidates.len() != 1) {
            continue;
        }
        let (pa, pb) = (raw_points[handles[0].id as usize], raw_points[handles[1].id as usize]);
        let (dx, dy) = (pb.1 - pa.1, pb.2 - pa.2);
        let measure = match cls.as_str() {
            "sgPntPntDist" => dx.hypot(dy),
            "sgPntPntHorDist" => dx.abs(),
            _ => dy.abs(),
        };
        if (measure - *v).abs() < 1e-9 {
            *handles = positions.into_iter().map(|candidates| Handle { cls: "sgPointHandle".into(), id: candidates[0] as u32 }).collect();
        }
    }
    sk.dims = found.into_iter().map(|(nm, (cls, v, h))| Dim { name: nm, cls, value: v, handles: h }).collect();
}

/// The sketch's relations: u32 type, u32 2, 4 zero bytes, `FE FF 00 00`, then handles to the
/// entities related, in groups that end with an `FFFF FFFF` pair. Stored raw: (type, groups of
/// (kind, id)) with kind point / line / arc.
fn read_relations(b: &[u8], tags: &Tags, sk: &mut Sketch, s: usize, e: usize) {
    let e = e.min(b.len());
    if s >= e {
        return;
    }
    let heads: Vec<(usize, usize, u8)> = rel_head()
        .captures_iter(&b[s..e])
        .map(|c| {
            let m = c.get(0).unwrap();
            (s + m.start(), s + m.end(), c.get(1).unwrap().as_bytes()[0])
        })
        .collect();
    for (n, &(_st, mend, kind)) in heads.iter().enumerate() {
        let end = if n + 1 < heads.len() { heads[n + 1].0 } else { e.min(mend + 200) };
        let (mut groups, mut cur): (Vec<Vec<Handle>>, Vec<Handle>) = (vec![], vec![]);
        let hi = end.min(mend + 200);
        for at in finditer(handle_re(), b, mend, hi) {
            let tag = u16_at(b, at) as u32;
            let hid = u16_at(b, at + 2) as u32;
            if tag == 0xFFFF {
                if !cur.is_empty() {
                    groups.push(std::mem::take(&mut cur));
                }
                continue;
            }
            let cls = tags.get(&tag).cloned().unwrap_or_default();
            let kind = match cls.as_str() {
                "sgPointHandle" => "point".to_string(),
                "sgLineHandle" => "line".to_string(),
                "sgArcHandle" => "arc".to_string(),
                "" => "?".to_string(),
                c => c.to_string(),
            };
            cur.push(Handle { cls: kind, id: hid });
        }
        if !cur.is_empty() {
            groups.push(cur);
        }
        sk.relations.push(Relation { kind: kind as u32, groups });
    }
}


/// Curve-handle tags for a file whose numbering has drifted before its first sketch (NIST FTC 06),
/// as `_handle_tags_file`: only where no handle tag in any point's list is one the numbering
/// gives a curve class, those tags take the curve classes in the order the stream brings them in.
pub fn handle_tags_file(b: &[u8], tags: &Tags, recs: &[crate::archive::Record]) -> Tags {
    let curve = |c: Option<&String>| matches!(c.map(|s| s.as_str()), Some("sgLineHandle") | Some("sgArcHandle"));
    let mut seen: std::collections::BTreeSet<u32> = std::collections::BTreeSet::new();
    let mut from = 0;
    while let Some(i) = find_in(b, &[0xff, 0xff, 0x1f, 0x00], from, b.len()) {
        from = i + 1;
        let Some(j) = find_in(b, &[0x1e, 0x00], i + 30, i + 80) else { continue };
        let ok = b.get(j.wrapping_sub(2)..j) == Some(&[0xf0, 0x3f][..])
            || (j >= 10 && b[j - 10..j - 8] == [0xf0, 0x3f] && b[j - 8..j] == [0u8; 8]);
        if j + 22 > b.len() || !ok {
            continue;
        }
        let mut k = j + 22;
        for _ in 0..16 {
            if k + 12 > b.len() {
                break;
            }
            let t = u16_at(b, k) as u32;
            if t & 0x8000 == 0 || t == 0xFFFF || b[k + 4..k + 8] != [0xff; 4] {
                break;
            }
            seen.insert(t);
            k += 12;
        }
    }
    let mut out = Tags::new();
    if seen.is_empty() || seen.iter().any(|t| curve(tags.get(t))) {
        return out;
    }
    let mut order: Vec<String> = Vec::new();
    for r in recs {
        if r.new_class && curve(Some(&r.cls)) && !order.contains(&r.cls) {
            order.push(r.cls.clone());
        }
    }
    if order.len() == seen.len() {
        out.extend(seen.into_iter().zip(order));
    }
    out
}

/// A sketch record: a point (id, x, y, located) or a curve (id, first end, last end, flag, tail,
/// the sketch entity number face refs use).
enum Ent {
    P(u32, f64, f64, bool),
    S(u32, u16, u16, u16, [u16; 6], Option<u32>, i32),
}

/// Point records carrying an external sketch reference at the origin: SolidWorks stores an
/// origin relation's point that way. They are the fixed origin, not floating sketch points.
fn origin_ref_points(b: &[u8], sk: &mut Sketch, s: usize, e: usize) {
    let mut at = find_in(b, EXT_REF, s, e);
    while let Some(i) = at {
        let mut j = s.max(4);
        let mut last = None;
        while j < i {
            let Some(h) = find_in(b, &[0xff, 0xff], j, i) else { break };
            if h + 37 <= b.len()
                && b[h + 2] <= 0x40 && b[h + 3] == 0 && (1..=8).contains(&b[h + 4])
                && b[h + 5..h + 13] == [0xff; 8]
                && b[h + 13..h + 17] == [0x00, 0x00, 0x80, 0xbf]
                && b[h + 33..h + 35] == [0x80, 0xbf]
            {
                last = Some(h);
                j = h + 13;
            } else {
                j = h + 1;
            }
        }
        if let Some(h) = last.filter(|h| *h >= 4) {
            let pid = u32_at(b, h - 4);
            if let Some(&(u, v)) = sk.points.get(&pid) {
                if u.abs() < 1e-12 && v.abs() < 1e-12 {
                    sk.origin_points.insert(pid);
                }
            }
        }
        at = find_in(b, EXT_REF, i + 1, e);
    }
}

/// A sketch's point and curve records in order (see the Python `_entities`).
/// Ported from cadkit-kernel crates/ck-sldprt/src/sketch.rs `entities`, MIT OR Apache-2.0.
fn entities(b: &[u8], s: usize, e: usize) -> Vec<Ent> {
    let e = e.min(b.len());
    let mut heads = Vec::new();
    let mut i = s.max(4);
    while let Some(j) = find_in(b, &[0xff, 0xff], i, e) {
        if j + 13 > e {
            break;
        }
        if b[j + 2] <= 0x40 && b[j + 3] == 0 && (1..=8).contains(&b[j + 4]) && b[j + 5..j + 13] == [0xff; 8] {
            heads.push(j);
            i = j + 13;
        } else {
            i = j + 1;
        }
    }
    let (mut w, mut wo) = (0usize, 0usize);
    for &h in &heads {
        let Some(r) = find_in(b, &[0xf0, 0x3f], h + 13, (h + 4096).min(b.len())) else { continue };
        if b.get(r + 2..r + 4) == Some(&[0x1e, 0x00]) {
            wo += 1;
        } else if b.get(r + 2..r + 10) == Some(&[0; 8]) && b.get(r + 10..r + 12) == Some(&[0x1e, 0x00]) {
            w += 1;
        }
    }
    let zeros = if w + wo > 0 { w >= wo } else { true };
    let mut out = Vec::new();
    for (n, &h) in heads.iter().enumerate() {
        let end = heads.get(n + 1).copied().unwrap_or(b.len()).min(h + 4096);
        if b.get(h + 13..h + 17) != Some(&[0, 0, 0x80, 0xbf]) || b.get(h + 33..h + 35) != Some(&[0x80, 0xbf]) {
            continue;
        }
        let pid = u32_at(b, h - 4);
        if b.get(h + 35..h + 37) != Some(&[0, 0]) {
            let mut o = h + 35;
            let mut found = None;
            while found.is_none() {
                let Some(q) = find_in(b, &[0xf0, 0x3f], o, end) else { break };
                let k = q + 2 + if zeros { 8 } else { 0 };
                if (!zeros || b.get(q + 2..q + 10) == Some(&[0; 8])) && b.get(k..k + 2) == Some(&[0x1e, 0x00]) && k + 18 <= b.len() {
                    let (x, y) = (f64_at(b, k + 2), f64_at(b, k + 10));
                    if x.is_finite() && y.is_finite() {
                        found = Some((x, y));
                    }
                }
                o = q + 1;
            }
            let (x, y) = found.unwrap_or((0.0, 0.0));
            out.push(Ent::P(pid, x, y, found.is_some()));
            continue;
        }
        let Some(r) = find_in(b, &[0xf0, 0x3f], h + 13, end) else { continue };
        let mut k = r + 2;
        if zeros {
            if b.get(k..k + 8) != Some(&[0; 8]) {
                continue;
            }
            k += 8;
        }
        if b.get(k..k + 2) == Some(&[0x1e, 0x00]) {
            if k + 18 > b.len() {
                continue;
            }
            let (x, y) = (f64_at(b, k + 2), f64_at(b, k + 10));
            if x.is_finite() && y.is_finite() {
                out.push(Ent::P(pid, x, y, true));
            }
        } else if k + 32 <= b.len() {
            let tail: [u16; 6] = std::array::from_fn(|t| u16_at(b, k + 20 + 2 * t));
            let local = if h >= 8 { Some(u32_at(b, h - 8)) } else { None };
            let sense = u32_at(b, k + 16) as i32;
            out.push(Ent::S(pid, u16_at(b, k), u16_at(b, k + 2), u16_at(b, k + 4), tail, local, sense));
        }
    }
    out
}

/// Where the handle reading leaves curves unread, the sketch's curve records instead (see the
/// Python `_curves_from_records`). After cadkit-kernel crates/ck-sldprt/src/sketch.rs
/// `build_sketch`, MIT OR Apache-2.0.
fn curves_from_records(b: &[u8], sk: &mut Sketch, s: usize, e: usize) {
    static BAD: OnceLock<regex::Regex> = OnceLock::new();
    let re = BAD.get_or_init(|| regex::Regex::new(r"^(?:arc \d+: no centre found .*|(line|arc) \d+ has \d+ (end )?points)$").unwrap());
    let bad: Vec<String> = sk.problems.iter().filter(|p| re.is_match(p)).cloned().collect();
    if (!sk.lines.is_empty() || !sk.arcs.is_empty() || !sk.circles.is_empty()) && bad.is_empty() {
        return;
    }
    let ents = entities(b, s, e);
    let pts: Vec<(u32, f64, f64, bool)> = ents.iter().filter_map(|x| if let Ent::P(a, b, c, d) = x { Some((*a, *b, *c, *d)) } else { None }).collect();
    let segs: Vec<(u32, u16, u16, u16, [u16; 6], Option<u32>)> =
        ents.iter().filter_map(|x| if let Ent::S(a, b, c, d, t, l, _sense) = x { Some((*a, *b, *c, *d, *t, *l)) } else { None }).filter(|x| x.0 != 0xFFFF_FFFF).collect();
    if segs.is_empty() {
        return;
    }
    let n = pts.len();
    let mut first: HashMap<u32, usize> = HashMap::new();
    for (k, x) in pts.iter().enumerate() {
        first.entry(x.0).or_insert(k);
    }
    let mut points = sk.points.clone();
    let (mut lines, mut arcs, mut circles) = (Vec::new(), Vec::new(), Vec::new());
    let mut cons = std::collections::BTreeSet::new();
    let mut curve_of: IndexMap<(String, u16), String> = IndexMap::new();
    let mut local_of: IndexMap<String, u32> = IndexMap::new();
    let mut dropped = Vec::new();
    let pid = |k: usize, points: &mut IndexMap<u32, (f64, f64)>| -> Option<u32> {
        if k >= n || !pts[k].3 || pts[k].0 == 0xFFFF_FFFF || first[&pts[k].0] != k {
            return None;
        }
        points.insert(pts[k].0, (pts[k].1, pts[k].2));
        Some(pts[k].0)
    };
    let dist = |p: (f64, f64), q: (f64, f64)| (p.0 - q.0).hypot(p.1 - q.1);
    for &(cid, a, c, flag, tail, local) in &segs {
        let (a, c) = (a as usize, c as usize);
        if flag > 1 || a >= n || c >= n || cid > 0xFFFF {
            return;
        }
        let (Some(pa), Some(pc)) = (pid(a, &mut points), pid(c, &mut points)) else { return };
        if tail[1] == 0xFFFE {
            let Some(pk) = pid(tail[0] as usize, &mut points) else { return };
            if pk == pa || pk == pc {
                return;
            }
            let r = dist(points[&pk], points[&pa]);
            if r < TOL || (dist(points[&pk], points[&pc]) - r).abs() > 1e-6 * r.max(1e-3) {
                return;
            }
            if flag == 0 {
                dropped.push(format!("construction arc {cid}"));
                continue;
            }
            if pa == pc {
                circles.push((pk, r));
                let cid_s = format!("c{}", circles.len());
                if let Some(l) = local {
                    local_of.insert(cid_s.clone(), l);
                }
                curve_of.insert(("arc".into(), cid as u16), cid_s);
            } else {
                arcs.push((pa, pc, pk));
                let cid_s = format!("a{}", arcs.len());
                if let Some(l) = local {
                    local_of.insert(cid_s.clone(), l);
                }
                curve_of.insert(("arc".into(), cid as u16), cid_s);
            }
        } else if a == c {
            return;
        } else {
            if dist(points[&pa], points[&pc]) < TOL {
                return;
            }
            lines.push((pa, pc));
            if flag == 0 {
                cons.insert(lines.len() - 1);
            }
            let cid_s = format!("l{}", lines.len());
            if let Some(l) = local {
                local_of.insert(cid_s.clone(), l);
            }
            curve_of.insert(("line".into(), cid as u16), cid_s);
        }
    }
    if lines.is_empty() && arcs.is_empty() && circles.is_empty() {
        return;
    }
    sk.points = points;
    sk.lines = lines;
    sk.arcs = arcs;
    sk.circles = circles;
    sk.construction = cons;
    sk.curve_of = curve_of;
    sk.local_of = local_of;
    sk.problems.retain(|p| !bad.contains(p));
    sk.dropped.extend(dropped);
}

/// Correct a circle the point handles read with the wrong centre from the sketch's own
/// full-circle records (port of `sketchread._circles_from_records`). A record names the circle's
/// point, its coincident end and its centre; a circle changes only when exactly one record circle
/// passes through the point it was read through, so an ambiguous reading is left alone.
fn circles_from_records(sk: &mut Sketch) {
    if sk.circles.is_empty() || sk.srec_geom.is_empty() {
        return;
    }
    let mut records: Vec<(u32, f64)> = Vec::new();
    for ((kind, _cid), &(pa, pc, pk)) in &sk.srec_geom {
        if kind != "arc" || pa != pc {
            continue;
        }
        let Some(pk) = pk else { continue };
        let (Some(&p), Some(&c)) = (sk.points.get(&pa), sk.points.get(&pk)) else { continue };
        let r = (p.0 - c.0).hypot(p.1 - c.1);
        if r < TOL {
            continue;
        }
        if !records.iter().any(|&(q, rr)| q == pk && (r - rr).abs() <= 1e-9) {
            records.push((pk, r));
        }
    }
    let circles = sk.circles.clone();
    for (n, (ctr, radius)) in circles.into_iter().enumerate() {
        let Some(&center) = sk.points.get(&ctr) else { continue };
        let through: Vec<u32> = sk.points.iter()
            .filter(|(&pid, &p)| pid != ctr && ((p.0 - center.0).hypot(p.1 - center.1) - radius).abs() <= 1e-9)
            .map(|(&pid, _)| pid)
            .collect();
        if through.is_empty() {
            continue;
        }
        let mut matches: Vec<(u32, f64)> = Vec::new();
        for &(pk, r) in &records {
            let Some(&c) = sk.points.get(&pk) else { continue };
            if through.iter().any(|&tp| {
                let p = sk.points[&tp];
                ((p.0 - c.0).hypot(p.1 - c.1) - r).abs() <= 1e-6
            }) && !matches.iter().any(|&(q, rr)| q == pk && (rr - r).abs() <= 1e-9) {
                matches.push((pk, r));
            }
        }
        if matches.len() == 1 {
            let (pk, r) = matches[0];
            if pk != ctr || (r - radius).abs() > 1e-9 {
                sk.circles[n] = (pk, r);
            }
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn contour_selection_filters_geometry_and_its_relations() {
        let mut sk = Sketch::new("S", 0);
        sk.points.extend([
            (1, (0.0, 0.0)),
            (2, (0.01, 0.0)),
            (3, (0.01, 0.01)),
            (4, (0.0, 0.01)),
            (5, (0.005, 0.005)),
            (6, (0.007, 0.005)),
        ]);
        sk.lines = vec![(1, 2), (2, 3), (3, 4), (4, 1)];
        sk.circles = vec![(5, 0.002)];
        sk.curve_of.insert(("arc".into(), 7), "c1".into());
        sk.curve_of.insert(("line".into(), 1), "l1".into());
        sk.relations = vec![
            Relation { kind: 9, groups: vec![vec![Handle { cls: "arc".into(), id: 7 }]] },
            Relation { kind: 1, groups: vec![vec![Handle { cls: "line".into(), id: 1 }]] },
        ];
        let selected = select_sketch_loops(&sk, &[vec!["l1".into(), "l2".into(), "l3".into(), "l4".into()]]);
        assert_eq!(selected.lines.len(), 4);
        // the arc a relation names is kept (as construction) so the clone can carry the relation
        assert_eq!(selected.circles, [(5, 0.002)]);
        assert!(selected.construction_circles.contains(&0));
        assert_eq!(selected.relations.len(), 2);
        assert_eq!(selected.points.keys().copied().collect::<std::collections::BTreeSet<_>>(), [1, 2, 3, 4, 5].into());
    }

    #[test]
    fn external_point_beyond_legacy_scanner_window_is_merged() {
        let mut raw = vec![0u8; 160];
        raw[0..4].copy_from_slice(&7u32.to_le_bytes());
        raw[4..9].copy_from_slice(&[0xff, 0xff, 0x1f, 0, 1]);
        raw[9..17].copy_from_slice(&[0xff; 8]);
        raw[17..21].copy_from_slice(&[0, 0, 0x80, 0xbf]);
        raw[37..39].copy_from_slice(&[0x80, 0xbf]);
        let name = b"sgExternalPointWithALongClassName_c";
        let mut record = vec![0xff, 0xff, 1, 0, name.len() as u8, 0];
        record.extend(name);
        raw[39..39 + record.len()].copy_from_slice(&record);
        let at = 39 + record.len() + 20;
        raw[at..at + 2].copy_from_slice(&[0xf0, 0x3f]);
        raw[at + 10..at + 12].copy_from_slice(&[0x1e, 0]);
        raw[at + 12..at + 20].copy_from_slice(&0.005f64.to_le_bytes());
        raw[at + 20..at + 28].copy_from_slice(&0.006f64.to_le_bytes());
        raw.extend(ORIGIN_NAME);
        let mut sk = Sketch::new("S", 0);
        sk.end = raw.len();
        read_sketch(&raw, &Tags::new(), &mut sk, 0, raw.len(), None, false);
        assert_eq!(sk.points[&7], (0.005, 0.006));
        assert_eq!(sk.point_order, [7]);
        assert!(sk.origin_external);
    }

    fn parameter(name: &str, value: f64) -> Vec<u8> {
        let mut out = vec![0xff, 0xfe, 0xff, name.len() as u8];
        out.extend(name.encode_utf16().flat_map(u16::to_le_bytes));
        out.extend([0; 8]);
        out.extend([0xff; 4]);
        out.extend([0; 4]);
        out.extend([0xff, 0xfe, 0xff, 0, 0, 0]);
        out.extend(value.to_le_bytes());
        out
    }

    #[test]
    fn untyped_dimension_uses_saved_positions_and_exact_value() {
        let mut raw = parameter("D9", 0.0365125);
        for id in [0u16, 1] {
            raw.extend(0x80b4u16.to_le_bytes());
            raw.extend(id.to_le_bytes());
            raw.extend([0xff; 4]);
            raw.extend([0; 4]);
        }
        let mut sk = Sketch::new("S", 0);
        sk.points.extend([(20, (0.0, 0.0)), (24, (0.0, 0.0365125))]);
        sk.point_order = vec![20, 24];
        sk.end = raw.len();
        let tags = [(0x80b4, "sgPointHandle".to_string())].into();
        read_dimensions(&raw, &tags, &tags, &mut sk, 0, raw.len());
        assert_eq!(sk.dims, [Dim { name: "D9".into(), cls: "sgPntPntDist".into(), value: 0.0365125,
            handles: vec![Handle { cls: "sgPointHandle".into(), id: 0 }, Handle { cls: "sgPointHandle".into(), id: 1 }] }]);
    }

    #[test]
    fn drifted_point_tag_is_estimated_from_saved_relation_handles() {
        let mut raw = 9u32.to_le_bytes().to_vec();
        raw.extend(2u32.to_le_bytes());
        raw.extend([0; 4]);
        raw.extend([0xfe, 0xff, 0, 0]);
        raw.extend(0x9000u16.to_le_bytes());
        raw.extend(0u16.to_le_bytes());
        raw.extend([0xff; 4]);
        raw.extend([0; 4]);
        raw.extend(parameter("D9", 0.0365125));
        for id in [0u16, 1] {
            raw.extend(0x9000u16.to_le_bytes());
            raw.extend(id.to_le_bytes());
            raw.extend([0xff; 4]);
            raw.extend([0; 4]);
        }
        let mut sk = Sketch::new("S", 0);
        sk.points.extend([(20, (0.0, 0.0)), (24, (0.0, 0.0365125))]);
        sk.point_order = vec![20, 24];
        sk.end = raw.len();
        let learned = [(0x9000, "moCompRefPlane".to_string()), (0x9002, "sgLineHandle".to_string())].into();
        let declared = [(0x8000, "sgPointHandle".to_string()), (0x8002, "sgLineHandle".to_string())].into();
        read_dimensions(&raw, &learned, &declared, &mut sk, 0, raw.len());
        assert_eq!(sk.dims[0].cls, "sgPntPntDist");
        assert_eq!(sk.dims[0].value, 0.0365125);
    }

    #[test]
    fn dimension_handles_stop_after_the_first_contiguous_run() {
        let mut raw = parameter("D5", 0.004);
        for id in [8u16] {
            raw.extend(0x80c9u16.to_le_bytes());
            raw.extend(id.to_le_bytes());
            raw.extend([0xff; 4]);
            raw.extend([0; 4]);
        }
        raw.push(0);
        raw.extend(0x80c9u16.to_le_bytes());
        raw.extend(9u16.to_le_bytes());
        raw.extend([0xff; 4]);
        raw.extend([0; 4]);
        let parameters = parameter_records(&raw, 0, raw.len());
        let tags = [(0x80c9, "sgArcHandle".to_string())].into();
        let handles = dimension_handles(&raw, &tags, parameters[0].0, raw.len(), &parameters);
        assert_eq!(handles, [Handle { cls: "sgArcHandle".into(), id: 8 }]);
    }

    #[test]
    fn untyped_parallel_line_distance_is_recovered() {
        let mut raw = parameter("D4", 0.003);
        for id in [2u16, 1] {
            raw.extend(0x81cbu16.to_le_bytes());
            raw.extend(id.to_le_bytes());
            raw.extend([0xff; 4]);
            raw.extend([0; 4]);
        }
        let mut sk = Sketch::new("S", 0);
        sk.points.extend([(1, (0.0, 0.0)), (2, (0.010, 0.0)), (3, (0.0, 0.003)), (4, (0.010, 0.003))]);
        sk.lines = vec![(1, 2), (3, 4)];
        sk.curve_of.extend([(("line".into(), 2), "l1".into()), (("line".into(), 1), "l2".into())]);
        sk.end = raw.len();
        let tags = [(0x81cb, "sgLineHandle".to_string())].into();
        read_dimensions(&raw, &tags, &tags, &mut sk, 0, raw.len());
        assert_eq!(sk.dims, [Dim { name: "D4".into(), cls: "sgLLDist".into(), value: 0.003,
            handles: vec![Handle { cls: "sgLineHandle".into(), id: 2 }, Handle { cls: "sgLineHandle".into(), id: 1 }] }]);
    }

    #[test]
    fn untyped_point_line_distance_is_recovered() {
        let mut raw = parameter("D5", 0.005);
        raw.extend(0x80aau16.to_le_bytes());
        raw.extend(0u16.to_le_bytes());
        raw.extend([0xff; 4]);
        raw.extend([0; 4]);
        raw.extend(0x81cbu16.to_le_bytes());
        raw.extend(2u16.to_le_bytes());
        raw.extend([0xff; 4]);
        raw.extend([0; 4]);
        let mut sk = Sketch::new("S", 0);
        sk.points.extend([(1, (0.0, 0.0)), (2, (0.010, 0.0)), (3, (0.005, 0.0)), (4, (0.005, 0.004))]);
        sk.lines = vec![(1, 2), (3, 4)];
        sk.curve_of.insert(("line".into(), 2), "l2".into());
        sk.point_order = vec![1, 2, 3, 4];
        sk.end = raw.len();
        let tags = [(0x80aa, "moOriginProfileFeature_c".to_string()), (0x81cb, "sgLineHandle".to_string())].into();
        read_dimensions(&raw, &tags, &tags, &mut sk, 0, raw.len());
        assert_eq!(sk.dims, [Dim { name: "D5".into(), cls: "sgPntLineDist".into(), value: 0.005,
            handles: vec![Handle { cls: "sgPointHandle".into(), id: 0 }, Handle { cls: "sgLineHandle".into(), id: 2 }] }]);
    }

    #[test]
    fn sg_sketch_operands_are_normalized_to_saved_points() {
        let class = b"sgPntPntDist";
        let mut raw = vec![0xff, 0xff, 1, 0, class.len() as u8, 0];
        raw.extend(class);
        raw.extend(parameter("D3", 0.005));
        for id in [1u16, 2] {
            raw.extend(0x80ddu16.to_le_bytes());
            raw.extend(id.to_le_bytes());
            raw.extend([0xff; 4]);
            raw.extend([0; 4]);
        }
        let mut sk = Sketch::new("S", 0);
        sk.points.extend([(9, (0.0, 0.0)), (20, (0.0, 0.0)), (4, (0.005, 0.0))]);
        sk.point_order = vec![9, 20, 4];
        sk.end = raw.len();
        let tags = [(0x80dd, "sgSketch".to_string())].into();
        read_dimensions(&raw, &tags, &tags, &mut sk, 0, raw.len());
        assert_eq!(sk.dims, [Dim { name: "D3".into(), cls: "sgPntPntDist".into(), value: 0.005,
            handles: vec![Handle { cls: "sgPointHandle".into(), id: 1 }, Handle { cls: "sgPointHandle".into(), id: 2 }] }]);
    }

    #[test]
    fn relation_intersections_can_define_a_construction_circle() {
        let mut sk = Sketch::new("S", 0);
        sk.points.extend([(1, (0.0, 0.0)), (2, (0.003, 0.004)), (3, (0.003, -0.004)), (4, (0.006, 0.0)), (6, (0.003, 0.0))]);
        sk.circles = vec![(1, 0.005), (4, 0.005)];
        sk.curve_of.extend([(("arc".into(), 1), "c1".into()), (("arc".into(), 2), "c2".into())]);
        sk.relations = vec![Relation { kind: 13, groups: vec![
            vec![Handle { cls: "arc".into(), id: 7 }, Handle { cls: "arc".into(), id: 1 }, Handle { cls: "point".into(), id: 1 }],
            vec![Handle { cls: "arc".into(), id: 7 }, Handle { cls: "arc".into(), id: 2 }, Handle { cls: "point".into(), id: 2 }],
        ] }];
        sk.dims = vec![Dim { name: "D7".into(), cls: "sgCircleDim".into(), value: 0.008,
            handles: vec![Handle { cls: "sgArcHandle".into(), id: 7 }] }];
        sk.diameter_names.insert("D7".into());
        recover_dimension_circles(&mut sk);
        assert_eq!(sk.circles.last().copied(), Some((6, 0.004)));
        assert_eq!(sk.curve_of.get(&("arc".to_string(), 7)).map(String::as_str), Some("c3"));
        assert_eq!(sk.construction_circles.into_iter().collect::<Vec<_>>(), [2]);
    }

    #[test]
    fn repeated_dimension_uses_its_current_parameter_and_own_handles() {
        let class = b"sgPntPntDist";
        let mut raw = vec![0xff, 0xff, 1, 0, class.len() as u8, 0];
        raw.extend(class);
        raw.extend(parameter("D3", 0.010));
        raw.extend(parameter("D3", 0.038));
        for id in [5u16, 4] {
            raw.extend(0x80b4u16.to_le_bytes());
            raw.extend(id.to_le_bytes());
            raw.extend([0xff; 4]);
            raw.extend([0; 4]);
        }
        raw.extend(0x81cbu16.to_le_bytes());
        raw.extend(0u16.to_le_bytes());
        raw.extend([0xff; 4]);
        raw.extend([0; 4]);
        let mut sk = Sketch::new("S", 0);
        sk.end = raw.len();
        let tags = [(0x80b4, "sgPointHandle".to_string()), (0x81cb, "sgLineHandle".to_string())].into();
        read_dimensions(&raw, &tags, &tags, &mut sk, 0, raw.len());
        assert_eq!(sk.dims.len(), 1);
        assert_eq!(sk.dims[0].name, "D3");
        assert_eq!(sk.dims[0].value, 0.038);
        assert_eq!(sk.dims[0].handles, [Handle { cls: "sgPointHandle".into(), id: 5 }, Handle { cls: "sgPointHandle".into(), id: 4 }, Handle { cls: "sgLineHandle".into(), id: 0 }]);
    }

    #[test]
    fn later_dimension_object_inherits_the_explicit_class() {
        let class = b"sgPntPntDist";
        let mut raw = vec![0xff, 0xff, 1, 0, class.len() as u8, 0];
        raw.extend(class);
        raw.extend(parameter("D1", 0.010));
        for id in [1u16, 2] {
            raw.extend(0x80b4u16.to_le_bytes());
            raw.extend(id.to_le_bytes());
            raw.extend([0xff; 4]);
            raw.extend([0; 4]);
        }
        raw.extend(0x8123u16.to_le_bytes());
        raw.extend([0; 4]);
        raw.extend([0xf2, 0x81, 0xe1, 0x80]);
        raw.extend(parameter("D2", 0.020));
        for id in [3u16, 4] {
            raw.extend(0x80b4u16.to_le_bytes());
            raw.extend(id.to_le_bytes());
            raw.extend([0xff; 4]);
            raw.extend([0; 4]);
        }
        raw.extend(0x8124u16.to_le_bytes());
        raw.extend([0; 4]);
        raw.extend([0xf2, 0x81, 0xe1, 0x80]);
        raw.extend(parameter("D3", 0.030));
        for id in [5u16, 6] {
            raw.extend(0x81cbu16.to_le_bytes());
            raw.extend(id.to_le_bytes());
            raw.extend([0xff; 4]);
            raw.extend([0; 4]);
        }
        let mut sk = Sketch::new("S", 0);
        sk.end = raw.len();
        let tags = [(0x80b4, "sgPointHandle".to_string()), (0x81cb, "sgLineHandle".to_string())].into();
        read_dimensions(&raw, &tags, &tags, &mut sk, 0, raw.len());
        assert_eq!(sk.dims.iter().map(|d| (d.name.as_str(), d.cls.as_str(), d.value)).collect::<Vec<_>>(), [("D1", "sgPntPntDist", 0.010), ("D2", "sgPntPntDist", 0.020)]);
        assert_eq!(sk.dims[1].handles, [Handle { cls: "sgPointHandle".into(), id: 3 }, Handle { cls: "sgPointHandle".into(), id: 4 }]);
    }

    #[test]
    fn contour_filter_keeps_a_valid_reference_and_renumbers_it() {
        let mut sk = Sketch::new("S", 0);
        sk.points.extend([(1, (0.0, 0.0)), (2, (0.0, 0.070)), (3, (0.123, 0.456)), (4, (0.009, 0.008)), (5, (-0.005, 0.070)), (6, (0.005, 0.070))]);
        sk.lines = vec![(1, 2), (3, 4), (5, 6)];
        sk.curve_of.extend([( (String::from("line"), 1), "l1".into()), (("line".into(), 2), "l2".into()), (("line".into(), 3), "l3".into())]);
        sk.dims = vec![Dim { name: "D4".into(), cls: "sgPntLineDist".into(), value: 0.070,
                             handles: vec![Handle { cls: "sgPointHandle".into(), id: 0 }, Handle { cls: "sgLineHandle".into(), id: 3 }] }];
        sk.relations = vec![Relation { kind: 4, groups: vec![vec![Handle { cls: "point".into(), id: 2 }]] }];
        let selected = select_sketch_loops(&sk, &[vec!["l1".into()]]);
        assert_eq!(selected.curve_of.get(&("line".into(), 3)).map(String::as_str), Some("l2"));
        assert!(selected.construction.contains(&1));
        // the relation's point is kept under every numbering reading (2, 3 and the order slots)
        assert_eq!(selected.points.keys().copied().collect::<std::collections::BTreeSet<_>>(), [1, 2, 3, 5, 6].into());
        // and the relation survives filtering; the writer's checks decide whether it is written
        assert_eq!(selected.relations.len(), 1);
    }

    #[test]
    fn reference_line_recovers_from_two_incidence_points() {
        let mut sk = Sketch::new("S", 0);
        sk.points.extend([(1, (0.0, 0.0)), (2, (0.010, 0.0)), (3, (0.0, 0.003)), (4, (0.010, 0.003)), (5, (0.020, 0.0))]);
        sk.lines = vec![(1, 2)];
        sk.curve_of.insert(("line".into(), 1), "l1".into());
        sk.relations = vec![Relation { kind: 9, groups: vec![
            vec![Handle { cls: "point".into(), id: 2 }, Handle { cls: "line".into(), id: 9 }],
            vec![Handle { cls: "point".into(), id: 3 }, Handle { cls: "line".into(), id: 9 }],
        ] }];
        sk.dims = vec![Dim { name: "D1".into(), cls: "sgLLDist".into(), value: 0.003,
            handles: vec![Handle { cls: "sgLineHandle".into(), id: 1 }, Handle { cls: "sgLineHandle".into(), id: 9 }] }];
        sk.add_plane(&(crate::features::FRONT, [0.0; 3]), "test", false);
        recover_dimension_lines(&mut sk);
        assert_eq!(sk.curve_of.clone().into_iter().collect::<Vec<_>>(), [(("line".into(), 1), "l1".into()), (("line".into(), 9), "l2".into())]);
        assert_eq!(sk.lines, [(1, 2), (3, 4)]);
        assert_eq!(sk.construction, [1].into());
        crate::design::sketch_feature(&mut sk, 1, true);
        assert_eq!(sk.params[0]["name"], "S_D1");
    }

    #[test]
    fn reference_line_recovers_from_orientation_and_intersection() {
        let mut sk = Sketch::new("S", 0);
        sk.points.extend([(1, (0.0, 0.0)), (2, (0.010, 0.0)), (3, (0.005, -0.001)), (4, (0.005, 0.001)), (5, (0.005, 0.004))]);
        sk.lines = vec![(1, 2), (3, 4)];
        sk.curve_of.extend([(("line".into(), 1), "l1".into()), (("line".into(), 2), "l2".into())]);
        sk.relations = vec![
            Relation { kind: 4, groups: vec![vec![Handle { cls: "line".into(), id: 9 }]] },
            Relation { kind: 13, groups: vec![vec![Handle { cls: "point".into(), id: 4 }, Handle { cls: "line".into(), id: 9 }, Handle { cls: "line".into(), id: 2 }]] },
        ];
        sk.dims = vec![Dim { name: "D1".into(), cls: "sgLLDist".into(), value: 0.004,
            handles: vec![Handle { cls: "sgLineHandle".into(), id: 1 }, Handle { cls: "sgLineHandle".into(), id: 9 }] }];
        recover_dimension_lines(&mut sk);
        assert_eq!(sk.curve_of.get(&("line".into(), 9)).map(String::as_str), Some("l3"));
        let &(a, b) = sk.lines.last().unwrap();
        assert!(a == 5 || b == 5);
        assert_eq!([sk.points[&a].1, sk.points[&b].1], [0.004, 0.004]);
        assert_eq!(sk.construction, [2].into());
    }

    #[test]
    fn reference_line_intersection_requires_incidence_on_the_other_line() {
        let mut sk = Sketch::new("S", 0);
        sk.points.extend([(1, (0.0, 0.0)), (2, (0.010, 0.0)), (3, (0.005, -0.001)), (4, (0.005, 0.001)), (5, (0.006, 0.004)), (6, (0.007, 0.004))]);
        sk.lines = vec![(1, 2), (3, 4)];
        sk.curve_of.extend([(("line".into(), 1), "l1".into()), (("line".into(), 2), "l2".into())]);
        sk.relations = vec![
            Relation { kind: 4, groups: vec![vec![Handle { cls: "line".into(), id: 9 }]] },
            Relation { kind: 13, groups: vec![vec![Handle { cls: "point".into(), id: 5 }, Handle { cls: "line".into(), id: 9 }, Handle { cls: "line".into(), id: 2 }]] },
        ];
        sk.dims = vec![Dim { name: "D1".into(), cls: "sgLLDist".into(), value: 0.004,
            handles: vec![Handle { cls: "sgLineHandle".into(), id: 1 }, Handle { cls: "sgLineHandle".into(), id: 9 }] }];
        recover_dimension_lines(&mut sk);
        assert!(!sk.curve_of.contains_key(&("line".into(), 9)));
        assert_eq!(sk.lines.len(), 2);
    }

    #[test]
    fn reference_lines_recover_jointly() {
        let mut sk = Sketch::new("S", 0);
        sk.points.extend([(1, (0.0, 0.0)), (2, (0.010, 0.0)), (3, (0.0, 0.003)), (4, (0.010, 0.003))]);
        sk.relations = vec![Relation { kind: 9, groups: vec![
            vec![Handle { cls: "point".into(), id: 0 }, Handle { cls: "line".into(), id: 10 }],
            vec![Handle { cls: "point".into(), id: 1 }, Handle { cls: "line".into(), id: 10 }],
            vec![Handle { cls: "point".into(), id: 2 }, Handle { cls: "line".into(), id: 20 }],
            vec![Handle { cls: "point".into(), id: 3 }, Handle { cls: "line".into(), id: 20 }],
        ] }];
        sk.dims = vec![Dim { name: "D1".into(), cls: "sgLLDist".into(), value: 0.003,
            handles: vec![Handle { cls: "sgLineHandle".into(), id: 10 }, Handle { cls: "sgLineHandle".into(), id: 20 }] }];
        sk.add_plane(&(crate::features::FRONT, [0.0; 3]), "test", false);
        recover_dimension_lines(&mut sk);
        assert_eq!(sk.lines, [(1, 2), (3, 4)]);
        assert_eq!(sk.construction, [0, 1].into());
        assert_eq!(sk.curve_of.clone().into_iter().collect::<Vec<_>>(), [(("line".into(), 10), "l1".into()), (("line".into(), 20), "l2".into())]);
        crate::design::sketch_feature(&mut sk, 1, true);
        assert_eq!(sk.params[0]["name"], "S_D1");
    }

    #[test]
    fn external_origin_reference_point_is_marked() {
        let mut sk = Sketch::new("S", 0);
        sk.points.insert(10, (0.0, 0.0));
        let mut b = 10u32.to_le_bytes().to_vec();
        b.extend_from_slice(&[0xff, 0xff, 0x1f, 0x00, 0x01]);
        b.extend_from_slice(&[0xff; 8]);
        b.extend_from_slice(&[0x00, 0x00, 0x80, 0xbf]);
        b.extend_from_slice(&[0u8; 16]);
        b.extend_from_slice(&[0x80, 0xbf, 0x00, 0x00]);
        b.extend_from_slice(b"moSketchExtRef_w");
        origin_ref_points(&b, &mut sk, 0, b.len());
        assert_eq!(sk.origin_points.into_iter().collect::<Vec<_>>(), [10]);
    }

    #[test]
    fn reference_line_rejects_multiple_dimension_valid_readings() {
        let mut sk = Sketch::new("S", 0);
        sk.points.extend([(1, (0.0, 0.0015)), (2, (0.010, 0.0015)), (3, (0.0, 0.0)), (4, (0.010, 0.0)), (5, (0.0, 0.003)), (6, (0.010, 0.003))]);
        sk.lines = vec![(1, 2)];
        sk.point_order = vec![1, 2, 5, 6, 3, 4];
        sk.curve_of.insert(("line".into(), 1), "l1".into());
        sk.relations = vec![Relation { kind: 9, groups: vec![
            vec![Handle { cls: "point".into(), id: 2 }, Handle { cls: "line".into(), id: 9 }],
            vec![Handle { cls: "point".into(), id: 3 }, Handle { cls: "line".into(), id: 9 }],
        ] }];
        sk.dims = vec![Dim { name: "D1".into(), cls: "sgLLDist".into(), value: 0.0015,
            handles: vec![Handle { cls: "sgLineHandle".into(), id: 1 }, Handle { cls: "sgLineHandle".into(), id: 9 }] }];
        recover_dimension_lines(&mut sk);
        assert_eq!(sk.curve_of.into_iter().collect::<Vec<_>>(), [(("line".into(), 1), "l1".into())]);
        assert_eq!(sk.lines, [(1, 2)]);
        assert!(sk.construction.is_empty());
    }

    #[test]
    fn circle_record_corrects_a_centre_the_point_handles_read_wrongly() {
        let mut sk = Sketch::new("S", 0);
        sk.points.extend([(1, (0.0, 0.0)), (2, (0.010, 0.0)), (3, (0.0, 0.005)), (4, (0.007, 0.005))]);
        sk.circles = vec![(3, (0.010f64).hypot(0.005))];
        sk.srec_geom.insert(("arc".into(), 1), (2, 2, Some(1)));
        sk.srec_geom.insert(("arc".into(), 2), (4, 4, Some(3)));
        circles_from_records(&mut sk);
        assert_eq!(sk.circles, vec![(1, 0.010)]);
    }

    /// A backed-up source arc block: the header every backed-up record carries, three `ee 80`
    /// points (rim twice, centre) and the source's `sgEntHandle` with its offset distance.
    fn backed_up_block(handle_id: u16, rim: (f64, f64), center: (f64, f64)) -> Vec<u8> {
        let mut v: Vec<u8> = [0xc7u8, 0xcf, 0xff, 0xff].repeat(3);
        v.extend_from_slice(&[0u8; 4]);
        v.extend_from_slice(&13000u32.to_le_bytes());
        v.extend_from_slice(&[0u8; 16]);
        for pt in [rim, rim, center] {
            v.extend_from_slice(&[0xee, 0x80]);
            v.extend_from_slice(&pt.0.to_le_bytes());
            v.extend_from_slice(&pt.1.to_le_bytes());
            v.extend_from_slice(&[0u8; 8]);
        }
        v.extend_from_slice(&[0xec, 0x81]);
        v.extend_from_slice(&handle_id.to_le_bytes());
        v.extend_from_slice(&[0xff; 4]);
        v.extend_from_slice(&[0u8; 4]);
        v.extend_from_slice(&0.000025f64.to_le_bytes());
        v
    }

    fn dim_param(name: &str, value: f64) -> Vec<u8> {
        let mut v = vec![0xff, 0xfe, 0xff, name.len() as u8];
        for c in name.encode_utf16() {
            v.extend_from_slice(&c.to_le_bytes());
        }
        v.extend_from_slice(&[0u8; 8]);
        v.extend_from_slice(&[0xff; 4]);
        v.extend_from_slice(&[0u8; 4]);
        v.extend_from_slice(&[0xff, 0xfe, 0xff, 0x00, 0x00, 0x00]);
        v.extend_from_slice(&value.to_le_bytes());
        v
    }

    #[test]
    fn edge_offset_relation_links_its_backed_up_source_and_dims() {
        let rim = (0.0004781523779815177, 0.0060461858523613695);
        let center = (0.0, 0.005900000000000001);
        let mut b: Vec<u8> = b"\xff\xff\x01\x00\x0b\x00sgOffsetDim".to_vec();
        b.extend_from_slice(&[0x04, 0x81, 0x04, 0x80]);
        b.extend_from_slice(&dim_param("D1", 0.000025));
        b.extend_from_slice(&[0x04, 0x81, 0x04, 0x80]);
        b.extend_from_slice(&dim_param("D2", 0.000025));
        b.extend_from_slice(&backed_up_block(2, rim, center));
        let mut sk = Sketch::new("S", 0);
        sk.points.insert(8, center);
        sk.circles.push((8, 0.00047500000000000054));
        sk.curve_of.insert(("arc".into(), 3), "c1".into());
        sk.relations.push(Relation { kind: 16, groups: vec![vec![
            Handle { cls: "arc".into(), id: 2 },
            Handle { cls: "arc".into(), id: 3 },
        ]] });
        link_edge_offsets(&b, &mut sk, 0, b.len());
        assert_eq!(sk.edge_offsets.len(), 1);
        let e = &sk.edge_offsets[0];
        assert_eq!((e.out.as_str(), e.center), ("c1", center));
        assert!((e.radius - 0.0005).abs() < 1e-9);
        let dims: Vec<(&str, &str)> = sk.dims.iter().map(|d| (d.name.as_str(), d.cls.as_str())).collect();
        assert_eq!(dims, [("D1", "sgOffsetDim"), ("D2", "sgOffsetDim")]);
    }

    #[test]
    fn backed_up_curves_read_the_arc_and_line_an_offset_came_from() {
        let curve_block = |cls: &[u8], pts: &[(f64, f64)]| {
            let mut v: Vec<u8> = [0xc7u8, 0xcf, 0xff, 0xff].repeat(3);
            v.extend_from_slice(cls);
            for (x, y) in pts {
                v.extend_from_slice(&[0xf8, 0x80]);
                v.extend_from_slice(&x.to_le_bytes());
                v.extend_from_slice(&y.to_le_bytes());
                v.extend_from_slice(&0.0f64.to_le_bytes());
                v.extend_from_slice(&[0u8; 8]);
            }
            v
        };
        let arc = curve_block(b"moArcBackedUpData_c", &[(0.005, 0.0), (0.0, 0.005), (0.0, 0.0)]);
        let line = curve_block(b"moLineBackedUpData_c", &[(0.0, 0.0), (0.01, 0.0)]);
        let b = [arc, line].concat();
        let curves = backed_up_curves(&b, 0, b.len());
        assert_eq!(curves.iter().map(|c| c.kind.as_str()).collect::<Vec<_>>(), ["arc", "line"]);
        assert_eq!(curves[0].center, Some((0.0, 0.0)));
        assert!((curves[0].radius - 0.005).abs() < 1e-12);
        assert_eq!(curves[1].points, [(0.0, 0.0), (0.01, 0.0)]);
    }
}

#[cfg(test)]
mod segment_tests {
    // F-039: segment records number their end points by file age (see the Python test_segments).
    use super::*;

    /// One segment record: u32 curve id, `FF FF 1F 00`, `F0 3F`, then the two references, the flag
    /// and two non-zero bytes (so the eight after `F0 3F` are not all zero).
    fn seg(cid: u32, a: u16, c: u16, flag: u16) -> Vec<u8> {
        let mut v = cid.to_le_bytes().to_vec();
        v.extend_from_slice(&[0xff, 0xff, 0x1f, 0x00, 0xf0, 0x3f]);
        v.extend_from_slice(&a.to_le_bytes());
        v.extend_from_slice(&c.to_le_bytes());
        v.extend_from_slice(&flag.to_le_bytes());
        v.extend_from_slice(&[0x01, 0x00]);
        v
    }

    /// One pre-2015 point record in the layout `entities` reads, carrying a point id; `entities`
    /// returns these in buffer order, which is the position numbering the segment records use.
    fn point(pid: u32) -> Vec<u8> {
        let mut v = pid.to_le_bytes().to_vec();
        v.extend_from_slice(&[0xff, 0xff, 0x1f, 0x00, 0x01]);
        v.extend_from_slice(&[0xff; 8]);
        v.extend_from_slice(&[0x00, 0x00, 0x80, 0xbf]);
        v.extend_from_slice(&[0u8; 16]);
        v.extend_from_slice(&[0x80, 0xbf, 0x00, 0x00]);
        v.extend_from_slice(&[0xf0, 0x3f, 0x1e, 0x00]);
        v.extend_from_slice(&2.0f64.to_le_bytes());
        v.extend_from_slice(&3.0f64.to_le_bytes());
        v
    }

    fn triangle() -> Sketch {
        let mut sk = Sketch::new("Sketch1", 0);
        for (id, xy) in [(10u32, (0.0, 0.0)), (20, (10.0, 0.0)), (30, (5.0, 8.0)), (40, (5.0, 0.0)), (50, (5.0, 8.0))] {
            sk.points.insert(id, xy);
        }
        sk.lines = vec![(10, 20), (20, 30), (30, 10)];
        sk
    }

    #[test]
    fn entities_reads_point_ids_in_buffer_order() {
        let mut b = Vec::new();
        for id in [10u32, 20, 30] {
            b.extend(point(id));
        }
        let ids: Vec<u32> = entities(&b, 0, b.len()).into_iter().filter_map(|x| if let Ent::P(id, ..) = x { Some(id) } else { None }).collect();
        assert_eq!(ids, vec![10, 20, 30]);
    }

    #[test]
    fn old_file_positions_decode_to_ids_and_add_centrelines() {
        let mut b = Vec::new();
        for id in [10u32, 20, 30, 40, 50] {
            b.extend(point(id));
        }
        for r in [seg(1, 0, 1, 1), seg(2, 1, 2, 1), seg(3, 2, 0, 1), seg(4, 0, 1, 0), seg(5, 3, 4, 0)] {
            b.extend(r);
        }
        let mut sk = triangle();
        read_segments(&b, &mut sk, 0, b.len(), &IndexMap::new(), true);
        assert!(sk.lines.contains(&(40, 50)), "centreline 40->50 should be read");
        let mut cons: Vec<(u32, u32)> = sk.construction.iter().map(|&n| sk.lines[n]).collect();
        cons.sort();
        assert_eq!(cons, vec![(10, 20), (40, 50)]);
    }

    #[test]
    fn old_file_misread_numbering_reads_nothing() {
        let mut b = Vec::new();
        for id in [10u32, 20, 30, 40, 50] {
            b.extend(point(id));
        }
        for r in [seg(1, 0, 3, 1), seg(2, 3, 4, 0)] {
            b.extend(r);
        }
        let mut sk = triangle();
        read_segments(&b, &mut sk, 0, b.len(), &IndexMap::new(), true);
        assert_eq!(sk.lines, vec![(10, 20), (20, 30), (30, 10)]);
        assert!(sk.construction.is_empty());
    }

    #[test]
    fn new_file_still_uses_id_minus_one() {
        let mut sk = Sketch::new("Sketch1", 0);
        for (id, xy) in [(1u32, (0.0, 0.0)), (2, (10.0, 0.0)), (3, (5.0, 8.0)), (4, (5.0, 0.0))] {
            sk.points.insert(id, xy);
        }
        sk.lines = vec![(1, 2), (2, 3), (3, 1)];
        let mut b = Vec::new();
        for r in [seg(1, 0, 1, 1), seg(2, 1, 2, 1), seg(3, 0, 3, 0)] {
            b.extend(r);
        }
        read_segments(&b, &mut sk, 0, b.len(), &IndexMap::new(), false);
        assert!(sk.lines.contains(&(1, 4)), "centreline ids 1,4 (id-1 scheme) should be read");
        let n = sk.lines.iter().position(|l| *l == (1, 4)).unwrap();
        assert!(sk.construction.contains(&n));
    }

    #[test]
    fn upgraded_file_positional_numbering_is_still_read() {
        // a pre-2015 sketch in a 2015+ stream (the first sketch of an upgraded part): the records keep positions
        let mut b = Vec::new();
        for id in [10u32, 20, 30, 40, 50] {
            b.extend(point(id));
        }
        for r in [seg(1, 0, 1, 1), seg(2, 1, 2, 1), seg(3, 2, 0, 1), seg(4, 0, 1, 0), seg(5, 3, 4, 0)] {
            b.extend(r);
        }
        let mut sk = triangle();
        read_segments(&b, &mut sk, 0, b.len(), &IndexMap::new(), false);
        assert!(sk.lines.contains(&(40, 50)), "centreline 40->50 should be read");
        let mut cons: Vec<(u32, u32)> = sk.construction.iter().map(|&n| sk.lines[n]).collect();
        cons.sort();
        assert_eq!(cons, vec![(10, 20), (40, 50)]);
    }
}

#[cfg(test)]
mod attachment_tests {
    // F-038: dimension attachment records carry projected model edges (see the Python tests).
    use super::*;

    fn attachment(value: f64, p1: (f64, f64), p2: (f64, f64)) -> Vec<u8> {
        let mut b = Vec::new();
        b.extend(p1.0.to_le_bytes());
        b.extend(p1.1.to_le_bytes());
        b.extend([0u8; 8]);
        b.extend(p2.0.to_le_bytes());
        b.extend(p2.1.to_le_bytes());
        b.extend([0u8; 8 + 64]);
        b.extend(value.to_le_bytes());
        b.extend([0u8; 16]);
        b.extend(value.to_le_bytes());
        b
    }

    fn sketch() -> Sketch {
        let mut sk = Sketch::new("Sketch1", 0);
        sk.points.insert(1, (0.0, 0.0));
        sk.points.insert(2, (0.05, 0.0));
        sk.lines = vec![(1, 2)];
        sk.dims = vec![crate::features::Dim { name: "D1".into(), cls: "sgLLDist".into(), value: 0.01,
            handles: vec![Handle { cls: "sgLineHandle".into(), id: 0 }, Handle { cls: "sgLineHandle".into(), id: 7 }] }];
        sk.curve_of.insert(("line".to_string(), 0), "l1".to_string());
        sk
    }

    #[test]
    fn stored_line_extracted() {
        let b = attachment(0.01, (-0.02, 0.01), (0.03, 0.01));
        let lines = attachment_lines(&b, 0, b.len(), 0.01);
        assert!(lines.contains(&((-0.02, 0.01), (0.03, 0.01))));
    }

    #[test]
    fn value_once_is_not_an_attachment() {
        let mut b = Vec::new();
        b.extend((-0.02f64).to_le_bytes());
        b.extend((0.03f64).to_le_bytes());
        b.extend([0u8; 8]);
        b.extend((0.04f64).to_le_bytes());
        b.extend((0.03f64).to_le_bytes());
        b.extend([0u8; 8 + 64]);
        b.extend(0.01f64.to_le_bytes());
        assert!(attachment_lines(&b, 0, b.len(), 0.01).is_empty());
    }

    #[test]
    fn unique_parallel_stored_line_links_the_handle() {
        let mut sk = sketch();
        let b = attachment(0.01, (-0.02, 0.01), (0.03, 0.01));
        recover_attachment_lines(&b, &mut sk, 0, b.len());
        assert_eq!(sk.lines.last(), Some(&(3, 4)));
        assert!(sk.construction.contains(&(sk.lines.len() - 1)));
        assert_eq!(sk.curve_of[&("line".to_string(), 7)], format!("l{}", sk.lines.len()));
        assert_eq!(sk.points[&3], (-0.02, 0.01));
        assert_eq!(sk.points[&4], (0.03, 0.01));
    }

    #[test]
    fn wrong_distance_links_nothing() {
        let mut sk = sketch();
        let b = attachment(0.01, (-0.02, 0.02), (0.03, 0.02));
        recover_attachment_lines(&b, &mut sk, 0, b.len());
        assert_eq!(sk.lines, [(1, 2)]);
        assert!(!sk.curve_of.contains_key(&("line".to_string(), 7)));
    }

    #[test]
    fn two_fitting_lines_are_ambiguous_and_link_nothing() {
        let mut sk = sketch();
        let mut b = attachment(0.01, (-0.02, 0.01), (0.03, 0.01));
        b.extend(attachment(0.01, (-0.04, -0.01), (0.05, -0.01)));
        recover_attachment_lines(&b, &mut sk, 0, b.len());
        assert_eq!(sk.lines, [(1, 2)]);
        assert!(!sk.curve_of.contains_key(&("line".to_string(), 7)));
    }

    #[test]
    fn non_parallel_stored_line_links_nothing() {
        let mut sk = sketch();
        let b = attachment(0.01, (0.0, -0.01), (0.0, 0.03));
        recover_attachment_lines(&b, &mut sk, 0, b.len());
        assert_eq!(sk.lines, [(1, 2)]);
    }
}


// --- sketch text -------------------------------------------------------------------------------

/// SolidWorks' string at `at`: `FF FE FF <len>` and len UTF-16 code units.
fn string_at(b: &[u8], at: usize) -> Option<(String, usize)> {
    if at + 4 > b.len() || &b[at..at + 3] != b"\xff\xfe\xff" {
        return None;
    }
    let n = b[at + 3] as usize;
    let end = at + 4 + 2 * n;
    if end > b.len() {
        return None;
    }
    Some((utf16(&b[at + 4..end]), end))
}

/// The string a record member holds: the member's ASCII name, then `FF FE FF <len>` + UTF-16.
fn named_string(b: &[u8], name: &[u8], s: usize, e: usize) -> Option<(String, usize)> {
    string_at(b, find_in(b, name, s, e)? + name.len())
}

/// `n` doubles at `at`, trying the offsets a record may pad to: the first run whose values all
/// lie in [lo, hi] and are not all zero.
fn doubles_at(b: &[u8], at: usize, lo: f64, hi: f64, n: usize) -> Option<Vec<f64>> {
    for pad in [0usize, 2, 4, 6] {
        let o = at + pad;
        if o + 8 * n > b.len() {
            break;
        }
        let vals: Vec<f64> = (0..n).map(|k| f64_at(b, o + 8 * k)).collect();
        if vals.iter().all(|v| *v >= lo && *v <= hi) && vals.iter().any(|v| *v != 0.0) {
            return Some(vals);
        }
    }
    None
}

/// The words with SolidWorks' `<...>` tags removed, and the rotation a `<rNNN>` tag gives.
fn words_and_angle(raw: &str) -> (String, f64) {
    let mut text = String::new();
    let mut angle = 0.0f64;
    let mut rest = raw;
    while let Some(i) = rest.find('<') {
        text.push_str(&rest[..i]);
        let Some(j) = rest[i..].find('>') else { break };
        if let Some(num) = rest[i + 1..i + j].strip_prefix('r') {
            if let Ok(v) = num.parse::<f64>() {
                angle = v;
            }
        }
        rest = &rest[i + j + 1..];
    }
    text.push_str(rest);
    (text.trim().to_string(), angle)
}

/// The sketch's text: its words and rotation tag (`moDimText_c`), the anchor after them, the
/// font and the capital height (`utCharFormat_c`). The letters are the font's; the sketch stores
/// only a display outline of them.
fn read_text(b: &[u8], sk: &Sketch, s: usize, e: usize) -> Option<SketchText> {
    let (raw, end) = named_string(b, b"moDimText_c", s, e)?;
    let (font, fend) = named_string(b, b"utCharFormat_c", s, e)?;
    if raw.is_empty() || font.is_empty() {
        return None;
    }
    let (text, angle) = words_and_angle(&raw);
    if text.is_empty() {
        return None;
    }
    let height = doubles_at(b, fend, 1e-6, 0.1, 1)?[0];
    let at = match doubles_at(b, end, -1.0, 1.0, 2) {
        Some(v) => (v[0], v[1]),
        None => *sk.points.values().next()?, // the anchor is also the sketch's own point
    };
    Some(SketchText { text, font, height, at, angle })
}
