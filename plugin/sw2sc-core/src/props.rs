//! Custom (user-defined) document properties
//! (port of `props.from_custom_xml` and `props._clean` in `sw2sc/props.py`).
//!
//! SolidWorks 2015+ keeps them in `docProps/custom.xml`, in the Office custom-properties schema:
//! a `propertySection` named `UserDefinedProperties` holding `property` elements with a `name`
//! attribute and the value in a `vt:*` child.
//!
//! The older route is **not ported**: pre-2015 files keep the same properties in the
//! `\x05DocumentSummaryInformation` stream, an OLE property set ([MS-OLEPS]) whose strings are
//! coded in the file's own code page (936, 932 …). This crate deliberately has no code-page
//! dependency, and every file measured so far — 189 of them, both fixtures — is a v2015 container
//! carrying the XML, so the binary path has nothing to be tested against yet. A pre-2015 assembly
//! therefore imports without its custom properties; `convert_assembly` says so in the report.

pub const CUSTOM_STREAM: &str = "docProps/custom.xml";
const MAX_PROPS: usize = 1024;

/// One element found by [`regions`]: its attributes and the text between its tags.
struct Region<'a> {
    attrs: Vec<(String, String)>,
    content: &'a str,
}

impl Region<'_> {
    fn attr(&self, name: &str) -> Option<&str> {
        self.attrs.iter().find(|(k, _)| k == name).map(|(_, v)| v.as_str())
    }
}

/// The user-defined properties of an Office `custom.xml`, as `(name, value)` in document order.
///
/// `ElementTree` refuses a document whose same-named elements nest, and the Office schema does not
/// nest `property` inside `property`, so a region ends at the next closing tag of its own name
/// rather than at a counted match.
pub fn from_custom_xml(text: &str) -> Vec<(String, String)> {
    let mut out: Vec<(String, String)> = Vec::new();
    for section in regions(text, "propertySection") {
        if section.attr("name") != Some("UserDefinedProperties") {
            continue;
        }
        for prop in regions(section.content, "property") {
            let name = prop.attr("name").unwrap_or("");
            if name.is_empty() || (out.len() >= MAX_PROPS && !out.iter().any(|(k, _)| k == name)) {
                continue;
            }
            // A dict on the Python side: a repeated name keeps its first position and takes the
            // later value. Real files do repeat one (a linked property is written twice).
            let value = clean(&itertext(prop.content));
            match out.iter_mut().find(|(k, _)| k == name) {
                Some(slot) => slot.1 = value,
                None => out.push((name.to_string(), value)),
            }
        }
    }
    out
}

/// Every `<tag …>…</tag>` of a document, with its content sliced out.
fn regions<'a>(xml: &'a str, tag: &str) -> Vec<Region<'a>> {
    let mut out = Vec::new();
    let mut at = 0;
    let open = format!("<{tag}");
    while let Some(hit) = crate::swfile::find(xml.as_bytes(), open.as_bytes(), at) {
        let bytes = xml.as_bytes();
        let mut i = hit + open.len();
        // the name has to end its token: `<propertySectionFoo` is another element
        if i < bytes.len() && !(bytes[i].is_ascii_whitespace() || bytes[i] == b'>' || bytes[i] == b'/') {
            at = i;
            continue;
        }
        // find the `>` that ends the start tag, staying out of quoted values
        let mut quote: Option<u8> = None;
        while i < bytes.len() {
            let c = bytes[i];
            match quote {
                Some(q) if c == q => quote = None,
                Some(_) => {}
                None if c == b'"' || c == b'\'' => quote = Some(c),
                None if c == b'>' => break,
                None => {}
            }
            i += 1;
        }
        let head = xml[hit + 1..i.min(bytes.len())].trim_end();
        let self_closed = head.ends_with('/');
        let after_name = &head[tag.len()..];
        let attrs = crate::model::parse_attrs(if self_closed { &after_name[..after_name.len() - 1] } else { after_name });
        if self_closed {
            out.push(Region { attrs, content: "" });
            at = (i + 1).min(bytes.len());
            continue;
        }
        match xml[i + 1..].find(&format!("</{tag}>")) {
            Some(off) => {
                let content = &xml[i + 1..i + 1 + off];
                out.push(Region { attrs, content });
                at = i + 1 + off + tag.len() + 3;
            }
            None => break,
        }
    }
    out
}

/// All the text inside a region, tags dropped: what `"".join(e.itertext())` collects.
fn itertext(body: &str) -> String {
    let mut out = String::with_capacity(body.len());
    let mut inside_tag = false;
    for c in body.chars() {
        match c {
            '<' => inside_tag = true,
            '>' => inside_tag = false,
            _ if !inside_tag => out.push(c),
            _ => {}
        }
    }
    crate::model::unescape(&out)
}

/// Drop control characters and trim, as `_clean` does. Note that this drops newlines too: a
/// multi-line property arrives as one run of text, which is what the reference produces.
pub fn clean(v: &str) -> String {
    v.chars().filter(|c| *c >= ' ' || *c == '\t').collect::<String>().trim().to_string()
}

#[cfg(test)]
mod tests {
    use super::*;

    /// The shape a SolidWorks 2015+ file writes, taken from a real `docProps/custom.xml`: two
    /// sections, a nameless `pid="1"` entry, `IsEquation` attributes, an `FPVals` sibling whose
    /// text `itertext` joins onto the value, a numeric entity, and a number.
    const SAMPLE: &str = r#"<?xml version="1.0" encoding="UTF-8" standalone="yes"?>
<Properties xmlns="http://schemas.openxmlformats.org/officeDocument/2006/custom-properties"
            xmlns:vt="http://schemas.openxmlformats.org/officeDocument/2006/docPropsVTypes">
  <propertySections count="2">
    <propertySection name="DocumentSummaryInformation" fmtid="{D5CDD502-2E9C-101B-9397-08002B2CF9AE}">
      <property name="Title" pid="2"><vt:lpstr>not mine</vt:lpstr></property>
    </propertySection>
    <propertySection name="UserDefinedProperties" fmtid="{D5CDD505-2E9C-101B-9397-08002B2CF9AE}">
      <property name="" pid="1"><vt:i2>65001</vt:i2></property>
      <property name="Description" pid="3" IsEquation="False"><vt:lpstr></vt:lpstr></property>
      <property name="Weight" pid="4" IsEquation="False"><vt:lpstr>0.009</vt:lpstr><FPVals><vt:lpstr>&lt;$5$0.0086$&gt;</vt:lpstr></FPVals></property>
      <property name="材料" pid="5"><vt:lpstr>  PA66&#10;-GF30
        </vt:lpstr></property>
      <property name="Qty" pid="6"><vt:i4>4</vt:i4></property>
      <property name="Blank" pid="7"><vt:lpstr>   </vt:lpstr></property>
    </propertySection>
  </propertySections>
</Properties>"#;

    #[test]
    fn only_the_user_defined_section_is_read_and_names_stay_in_order() {
        let p = from_custom_xml(SAMPLE);
        let names: Vec<&str> = p.iter().map(|(k, _)| k.as_str()).collect();
        assert_eq!(names, ["Description", "Weight", "材料", "Qty", "Blank"]);
        assert!(!names.contains(&"Title"), "the other section is not the user's");
        assert!(!names.contains(&""), "a property with no name is skipped");
    }

    #[test]
    fn values_are_unescaped_cleaned_and_joined_across_children() {
        let p = from_custom_xml(SAMPLE);
        assert_eq!(p[0].1, "", "an empty lpstr is an empty value, kept as written");
        // `itertext` joins the FPVals text onto the value, as the reference does, and the
        // &lt;/&gt; entities resolve to the characters themselves.
        assert_eq!(p[1].1, "0.009<$5$0.0086$>");
        // `&#10;` resolves to a newline, which `clean` then drops.
        assert_eq!(p[2].1, "PA66-GF30");
        assert_eq!(p[3].1, "4", "a number arrives as its text");
        assert_eq!(p[4].1, "", "whitespace alone is an empty value");
    }

    #[test]
    fn shapes_that_hold_nothing() {
        assert_eq!(from_custom_xml("<Properties></Properties>").len(), 0);
        assert_eq!(from_custom_xml("").len(), 0);
        assert_eq!(
            from_custom_xml(r#"<s><propertySection name="Other"><property name="x"><vt:lpstr>1</vt:lpstr></property></propertySection></s>"#)
                .len(),
            0
        );
        // A self-closing property has no value but is still a property of the section.
        let p = from_custom_xml(r#"<s><propertySection name="UserDefinedProperties"><property name="x" pid="2"/></propertySection></s>"#);
        assert_eq!(p, vec![("x".to_string(), String::new())]);
    }
}
