//! Part STEP files combined into one STEP that places each of them, which is the geometry a linked
//! subassembly carries (port of `sw2sc/stepasm.py`).
//!
//! Each part file keeps its geometry and representations, with its entity numbers shifted, and
//! drops its own product entities. One root product's shape representation places every part with
//! a `MAPPED_ITEM` — the AP214 way of instancing a representation (ISO 10303-43). Only STEP text
//! this crate wrote is combined: `step.rs` emits one entity per line, which is what the line scanner
//! below assumes.

use std::collections::HashMap;

use regex::Regex;

use crate::convert::Mat;
use crate::pyfmt::repr;
use crate::step::VERSION;

/// The entities a part file contributes under its own product, which the assembly replaces with its
/// own (port of `_DROP`).
const DROP: &[&str] = &[
    "APPLICATION_CONTEXT(",
    "APPLICATION_PROTOCOL_DEFINITION(",
    "PRODUCT_CONTEXT(",
    "PRODUCT(",
    "PRODUCT_RELATED_PRODUCT_CATEGORY(",
    "PRODUCT_DEFINITION_FORMATION(",
    "PRODUCT_DEFINITION_CONTEXT(",
    "PRODUCT_DEFINITION(",
    "PRODUCT_DEFINITION_SHAPE(",
    "SHAPE_DEFINITION_REPRESENTATION(",
];

fn entity_re() -> &'static Regex {
    static RE: std::sync::OnceLock<Regex> = std::sync::OnceLock::new();
    RE.get_or_init(|| Regex::new(r"^#(\d+)=(.*);$").unwrap())
}

fn ref_re() -> &'static Regex {
    static RE: std::sync::OnceLock<Regex> = std::sync::OnceLock::new();
    RE.get_or_init(|| Regex::new(r"#(\d+)").unwrap())
}

fn dropped_re() -> &'static Regex {
    static RE: std::sync::OnceLock<Regex> = std::sync::OnceLock::new();
    RE.get_or_init(|| Regex::new(r"#0\b").unwrap())
}

/// Python's `repr(float)` as the assembled file writes it: an exponent keeps its sign and drops its
/// leading zero, and a whole number still shows its point (port of `_num`).
fn num(x: f64) -> String {
    let s = repr(x);
    if let Some(at) = s.find(['e', 'E']) {
        let (m, e) = s.split_at(at);
        let mantissa = if m.contains('.') { m.to_string() } else { format!("{m}.") };
        return format!("{mantissa}E{}", e[1..].parse::<i32>().unwrap_or(0));
    }
    if s.contains('.') {
        s
    } else {
        format!("{s}.")
    }
}

/// A STEP string: printable ASCII, a doubled quote, and everything else an underscore (port of
/// `_str`). Unlike the part writer this one leaves a backslash and a non-ASCII name as `_`.
fn qstr(s: &str) -> String {
    let mut out = String::from("'");
    for ch in s.chars() {
        if ch == '\'' {
            out.push_str("''");
        } else if (32..127).contains(&(ch as u32)) && ch != '\\' {
            out.push(ch);
        } else {
            out.push('_');
        }
    }
    out.push('\'');
    out
}

/// Column-major 4x4 product `a * b` (apply `b`, then `a`). Port of `mat_mul`.
pub fn mat_mul(a: &Mat, b: &Mat) -> Mat {
    let mut out = [[0.0f64; 4]; 4];
    for c in 0..4 {
        for r in 0..4 {
            out[c][r] = (0..4).map(|k| a[k][r] * b[c][k]).sum();
        }
    }
    out
}

/// One placement: the name written on its `MAPPED_ITEM`, the key its STEP text is filed under (the
/// part's file, which is what the reference's object identity amounts to), and the matrix in the
/// design's frame. The text stays in the caller's map, so a part placed ten times is copied once.
#[derive(Debug, Clone)]
pub struct Placement {
    pub name: String,
    pub key: String,
    pub mat: Mat,
}

/// A STEP file made of placed parts.
pub struct StepAssembly {
    name: String,
    lines: Vec<String>,
    /// The representation each part file contributes, by its key: (shape representation, the axis2
    /// placement it carries, geometric context).
    reps: HashMap<String, (String, String, String)>,
    /// The `REPRESENTATION_MAP` written for each part file.
    maps: HashMap<String, String>,
}

impl StepAssembly {
    pub fn new(name: &str) -> Self {
        StepAssembly { name: name.to_string(), lines: Vec::new(), reps: HashMap::new(), maps: HashMap::new() }
    }

    /// Append an entity and return its number.
    fn add(&mut self, text: String) -> String {
        self.lines.push(text);
        format!("#{}", self.lines.len())
    }

    /// Copy a part file's entities in, returning its (representation, origin, context) ids. Port of
    /// `_take`, including the order the entities are written in and the check that nothing left
    /// refers to a dropped one.
    fn take(&mut self, key: &str, step: &str) -> Result<(String, String, String), String> {
        if let Some(hit) = self.reps.get(key) {
            return Ok(hit.clone());
        }
        let body = step.split_once("DATA;").map_or(step, |(_, rest)| rest);
        let body = body.split_once("ENDSEC;").map_or(body, |(head, _)| head);
        let mut entities: Vec<(u64, &str)> = Vec::new();
        for raw in body.lines() {
            // `get`, not the index: the slice has to outlive the `Captures`, which the `&str` the
            // index returns does not.
            if let Some(caps) = entity_re().captures(raw.trim()) {
                let at = caps.get(1).map_or(0, |m| m.as_str().parse().unwrap_or(0));
                let text = caps.get(2).map_or("", |m| m.as_str());
                entities.push((at, text));
            }
        }
        let kept: Vec<(u64, &str)> =
            entities.into_iter().filter(|(_, t)| !DROP.iter().any(|d| t.starts_with(d))).collect();
        let base = self.lines.len();
        let renum: HashMap<u64, usize> = kept.iter().enumerate().map(|(i, (n, _))| (*n, base + i + 1)).collect();
        let mut rep: Option<String> = None;
        let mut origin = String::new();
        let mut ctx = String::new();
        for (n, t) in &kept {
            let out = ref_re().replace_all(t, |c: &regex::Captures| {
                format!("#{}", renum.get(&c[1].parse::<u64>().unwrap_or(0)).copied().unwrap_or(0))
            });
            if dropped_re().is_match(&out) {
                return Err("part STEP refers to a dropped entity".into());
            }
            self.lines.push(out.to_string());
            let shape = t.starts_with("ADVANCED_BREP_SHAPE_REPRESENTATION(")
                || t.starts_with("MANIFOLD_SURFACE_SHAPE_REPRESENTATION(");
            if shape && rep.is_none() {
                let refs: Vec<u64> = ref_re().captures_iter(&out).filter_map(|c| c[1].parse().ok()).collect();
                if refs.is_empty() {
                    return Err("part STEP has no shape representation".into());
                }
                origin = format!("#{}", refs[0]);
                ctx = format!("#{}", refs[refs.len() - 1]);
                rep = Some(format!("#{}", renum[n]));
            }
        }
        let found = (rep.ok_or("part STEP has no shape representation")?, origin, ctx);
        self.reps.insert(key.to_string(), found.clone());
        Ok(found)
    }

    /// The assembled file: every part placed under one product, its geometry taken from `steps`.
    /// Port of `write`; the entity order is part of the output, so it follows the reference step for
    /// step, including that the axis2 placement is written from Z then X.
    pub fn write(&mut self, placements: &[Placement], steps: &HashMap<String, String>) -> Result<String, String> {
        let mut items: Vec<String> = Vec::new();
        let mut ctx = String::new();
        for p in placements {
            let step = steps.get(&p.key).ok_or_else(|| format!("no STEP text for {}", p.key))?;
            let (rep, o, pctx) = self.take(&p.key, step)?;
            if ctx.is_empty() {
                ctx = pctx;
            }
            let map = match self.maps.get(&p.key) {
                Some(id) => id.clone(),
                None => {
                    let id = self.add(format!("REPRESENTATION_MAP({o},{rep})"));
                    self.maps.insert(p.key.clone(), id.clone());
                    id
                }
            };
            let m = &p.mat;
            let loc = self.add(format!("CARTESIAN_POINT('',({},{},{}))", num(m[3][0]), num(m[3][1]), num(m[3][2])));
            let z = self.add(format!("DIRECTION('',({},{},{}))", num(m[2][0]), num(m[2][1]), num(m[2][2])));
            let x = self.add(format!("DIRECTION('',({},{},{}))", num(m[0][0]), num(m[0][1]), num(m[0][2])));
            let target = self.add(format!("AXIS2_PLACEMENT_3D('',{loc},{z},{x})"));
            items.push(self.add(format!("MAPPED_ITEM({},{map},{target})", qstr(&p.name))));
        }
        if items.is_empty() {
            return Err("nothing to place".into());
        }
        let app = self.add("APPLICATION_CONTEXT('automotive design')".into());
        self.add(format!(
            "APPLICATION_PROTOCOL_DEFINITION('international standard','automotive_design',2000,{app})"
        ));
        let pctx = self.add(format!("PRODUCT_CONTEXT('',{app},'mechanical')"));
        let q = qstr(&self.name);
        let prod = self.add(format!("PRODUCT({q},{q},'',({pctx}))"));
        let pdf = self.add(format!("PRODUCT_DEFINITION_FORMATION('','',{prod})"));
        let pdctx = self.add(format!("PRODUCT_DEFINITION_CONTEXT('part definition',{app},'design')"));
        let pd = self.add(format!("PRODUCT_DEFINITION('design','',{pdf},{pdctx})"));
        let pds = self.add(format!("PRODUCT_DEFINITION_SHAPE('','',{pd})"));
        self.add(format!("SHAPE_REPRESENTATION({q},({}),{ctx})", items.join(",")));
        let rep = format!("#{}", self.lines.len());
        self.add(format!("SHAPE_DEFINITION_REPRESENTATION({pds},{rep})"));
        let head = [
            "ISO-10303-21;".to_string(),
            "HEADER;".to_string(),
            "FILE_DESCRIPTION(('assembled by sw2sc'),'2;1');".to_string(),
            format!(
                "FILE_NAME({},{},(''),(''),'sw2sc {}','sw2sc','');",
                qstr(&format!("{}.step", self.name)),
                qstr("1970-01-01T00:00:00"),
                VERSION.trim()
            ),
            "FILE_SCHEMA(('AUTOMOTIVE_DESIGN { 1 0 10303 214 3 1 1 }'));".to_string(),
            "ENDSEC;".to_string(),
            "DATA;".to_string(),
        ];
        let mut out: Vec<String> = head.to_vec();
        for (i, t) in self.lines.iter().enumerate() {
            out.push(format!("#{}={t};", i + 1));
        }
        out.push("ENDSEC;".to_string());
        out.push("END-ISO-10303-21;".to_string());
        out.push(String::new());
        Ok(out.join("\n"))
    }
}

/// A part file in the shape `step.rs` writes it: one entity per line, its own product block, and
/// one advanced B-rep representation whose first argument is the placement and last the context.
#[cfg(test)]
pub const PART: &str = r#"ISO-10303-21;
HEADER;
FILE_DESCRIPTION(('sw2sc part'),'2;1');
FILE_NAME('Bracket.step','2020-01-01T00:00:00',(''),(''),'sw2sc 0.19.0','sw2sc','');
FILE_SCHEMA(('AUTOMOTIVE_DESIGN { 1 0 10303 214 3 1 1 }'));
ENDSEC;
DATA;
#1=APPLICATION_CONTEXT('automotive design');
#2=PRODUCT_CONTEXT('',#1,'mechanical');
#3=PRODUCT('Bracket','Bracket','',(#2));
#4=PRODUCT_DEFINITION_FORMATION('','',#3);
#5=PRODUCT_DEFINITION_CONTEXT('part definition',#1,'design');
#6=PRODUCT_DEFINITION('design','',#4,#5);
#7=PRODUCT_DEFINITION_SHAPE('','',#6);
#8=SHAPE_DEFINITION_REPRESENTATION(#7,#12);
#9=CARTESIAN_POINT('',(0.0,0.0,0.0));
#10=DIRECTION('',(0.0,0.0,1.0));
#11=AXIS2_PLACEMENT_3D('',#9,#10,$);
#12=ADVANCED_BREP_SHAPE_REPRESENTATION('Bracket',(#11,#13),#14);
#13=MANIFOLD_SOLID_BREP('Body',#15);
#14=GEOMETRIC_REPRESENTATION_CONTEXT(3);
#15=CLOSED_SHELL('',(#16));
#16=ADVANCED_FACE('',(#17),#18,.T.);
#17=FACE_OUTER_BOUND('',#19,.T.);
#18=PLANE('',#20);
#19=EDGE_LOOP('',(#21));
#20=AXIS2_PLACEMENT_3D('',#22,#23,#24);
#21=ORIENTED_EDGE('',*,*,#25,.T.);
#22=CARTESIAN_POINT('',(0.0,0.0,0.0));
#23=DIRECTION('',(0.0,0.0,1.0));
#24=DIRECTION('',(1.0,0.0,0.0));
#25=EDGE_CURVE('',*,*,#26,.T.);
#26=LINE('',#22,#27);
#27=VECTOR('',#23,1.0);
ENDSEC;
END-ISO-10303-21;
"#;

#[cfg(test)]
mod tests {
    use super::*;
    use crate::convert::IDENTITY;

    fn steps() -> HashMap<String, String> {
        HashMap::from([("bracket".to_string(), PART.to_string())])
    }

    fn place(name: &str, mat: Mat) -> Placement {
        Placement { name: name.to_string(), key: "bracket".to_string(), mat }
    }

    #[test]
    fn numbers_and_names_are_written_the_way_the_reference_writes_them() {
        assert_eq!(num(1.0), "1.0");
        assert_eq!(num(2.5), "2.5");
        assert_eq!(num(-3.0), "-3.0");
        assert_eq!(num(1e-5), "1.E-5", "an exponent keeps its sign and loses its leading zero");
        assert_eq!(num(1e16), "1.E16");
        assert_eq!(qstr("Bob"), "'Bob'");
        assert_eq!(qstr("A'B"), "'A''B'", "a quote doubles");
        assert_eq!(qstr("支架"), "'__'", "a non-ASCII name becomes underscores");
        assert_eq!(qstr("a\\b"), "'a_b'", "and so does a backslash");
    }

    #[test]
    fn a_part_placed_twice_shares_one_representation_map() {
        let mut shifted = IDENTITY;
        shifted[3] = [10.0, 0.0, 0.0, 1.0];
        let text = StepAssembly::new("Sub").write(&[place("Bracket:1", IDENTITY), place("Bracket:2", shifted)], &steps())
            .expect("a placed assembly");
        assert_eq!(text.matches("MAPPED_ITEM(").count(), 2);
        assert_eq!(text.matches("REPRESENTATION_MAP(").count(), 1, "the part's representation is mapped once");
        assert_eq!(text.matches("ADVANCED_BREP_SHAPE_REPRESENTATION(").count(), 1, "its entities are copied once");
        assert!(text.contains("CARTESIAN_POINT('',(10.0,0.0,0.0))"), "the second placement is written");
        assert!(!text.contains("#0"), "nothing is left pointing at a dropped entity");
        assert!(text.starts_with("ISO-10303-21;\nHEADER;\nFILE_DESCRIPTION(('assembled by sw2sc'),'2;1');\n"));
        assert!(text.ends_with("ENDSEC;\nEND-ISO-10303-21;\n"));
    }

    #[test]
    fn the_part_product_block_is_replaced_by_the_assembly_one() {
        let text = StepAssembly::new("Sub").write(&[place("Bracket:1", IDENTITY)], &steps()).unwrap();
        let body = text.split_once("DATA;").unwrap().1;
        assert!(!body.contains("PRODUCT('Bracket'"), "the part's product is dropped");
        assert!(!body.contains("SHAPE_DEFINITION_REPRESENTATION(#7"), "and so is the link to it");
        assert!(body.contains("PRODUCT('Sub','Sub','',("), "one product for the assembly");
        // every entity number appears once, in order, and no reference points past the last one
        let ids: Vec<u64> = body
            .lines()
            .filter_map(|l| l.trim().strip_prefix('#').and_then(|t| t.split('=').next()?.parse().ok()))
            .collect();
        assert_eq!(ids, (1..=ids.len() as u64).collect::<Vec<_>>(), "renumbered with no gap");
        let highest = ids.len();
        for n in ref_re().captures_iter(&body).filter_map(|c| c[1].parse::<usize>().ok()) {
            assert!(n <= highest, "reference #{n} is beyond the last entity");
        }
    }

    #[test]
    fn a_part_without_a_shape_representation_is_refused() {
        let mut missing = steps();
        missing.insert("bad".to_string(), "ISO-10303-21;\nDATA;\n#1=CARTESIAN_POINT('',(0.0,0.0,0.0));\n".into());
        let p = Placement { name: "Bad:1".into(), key: "bad".into(), mat: IDENTITY };
        assert_eq!(StepAssembly::new("Sub").write(&[p], &missing).err().as_deref(), Some("part STEP has no shape representation"));
        assert_eq!(StepAssembly::new("Sub").write(&[], &steps()).err().as_deref(), Some("nothing to place"));
        let p = Placement { name: "Gone:1".into(), key: "gone".into(), mat: IDENTITY };
        assert!(StepAssembly::new("Sub").write(&[p], &steps()).is_err(), "no text to place");
    }

    #[test]
    fn a_placement_composes_inside_the_one_above_it() {
        let mut turn = IDENTITY;
        turn[0] = [0.0, 1.0, 0.0, 0.0];
        turn[1] = [-1.0, 0.0, 0.0, 0.0];
        let mut shift = IDENTITY;
        shift[3] = [5.0, 0.0, 0.0, 1.0];
        let both = mat_mul(&turn, &shift);
        // the inner move is turned with the parent, so it lands along Y rather than X
        assert_eq!(both[3], [0.0, 5.0, 0.0, 1.0]);
        assert_eq!(mat_mul(&shift, &turn)[3], [5.0, 0.0, 0.0, 1.0], "the order is the reference's");
    }
}
