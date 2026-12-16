//! English / Simplified Chinese text for the importer's dialog report and progress messages.
//!
//! SolidCraft runs plugins in a WebAssembly sandbox without a locale interface, so the plugin's
//! `auto` setting reads the document's own language (the language SolidWorks used for its feature
//! and configuration names); an explicit `zh` / `en` option overrides it.

use crate::swfile::SwFile;

/// A UI language supported by the importer.
#[derive(Clone, Copy, Debug, PartialEq, Eq, Default)]
pub enum Lang {
    #[default]
    En,
    Zh,
}

impl Lang {
    /// Parse an explicit option value (`zh`, `zh-CN`, `en`, `en-US`, ...). `auto` returns None.
    pub fn parse(value: &str) -> Option<Lang> {
        match value.trim().to_ascii_lowercase().replace('_', "-").as_str() {
            "zh" | "zh-cn" | "zh-hans" | "zh-sg" | "chinese" | "中文" | "简体中文" => Some(Lang::Zh),
            "en" | "en-us" | "en-gb" | "english" => Some(Lang::En),
            _ => None,
        }
    }

    pub fn code(self) -> &'static str {
        match self {
            Lang::En => "en",
            Lang::Zh => "zh",
        }
    }

    pub fn is_zh(self) -> bool {
        matches!(self, Lang::Zh)
    }

    /// Pick the English or Chinese text for a literal.
    pub fn pick(self, en: &'static str, zh: &'static str) -> &'static str {
        match self {
            Lang::En => en,
            Lang::Zh => zh,
        }
    }

    /// Chinese when the text carries CJK ideographs, English otherwise.
    pub fn from_text(text: &str) -> Lang {
        if text.chars().any(is_cjk) {
            Lang::Zh
        } else {
            Lang::En
        }
    }

    /// The language of a document: Chinese when its own feature/configuration names are Chinese.
    pub fn from_document(sw: &SwFile) -> Lang {
        let mut text = String::new();
        if let Some(xml) = sw.xml(crate::convert::KEYWORDS_STREAM) {
            text.push_str(&xml);
        }
        if let Some(xml) = sw.xml(crate::model::TREE_STREAM) {
            text.push_str(&xml);
        }
        Lang::from_text(&text)
    }
}

fn is_cjk(c: char) -> bool {
    matches!(c as u32, 0x3400..=0x4DBF | 0x4E00..=0x9FFF | 0xF900..=0xFAFF)
}

pub fn summary_configurations(lang: Lang, name: &str, count: usize) -> String {
    match lang {
        Lang::En => format!("{name}: {count} configurations switchable in SolidCraft"),
        Lang::Zh => format!("{name}：可在 SolidCraft 中切换 {count} 个配置"),
    }
}

pub fn summary_solid_only_unnumbered(lang: Lang, name: &str) -> String {
    match lang {
        Lang::En => format!("{name}: the solid only (this file's feature stream isn't numbered yet)"),
        Lang::Zh => format!("{name}：仅实体（此文件的特征流尚未编号）"),
    }
}

pub fn summary_solid_tree_no_match(lang: Lang, name: &str) -> String {
    match lang {
        Lang::En => format!("{name}: its solid, with the feature tree in the metadata (the tree's rebuild didn't match the solid)"),
        Lang::Zh => format!("{name}：仅实体，特征树保存在元数据中（特征树重建结果与实体不匹配）"),
    }
}

pub fn summary_solid_no_history(lang: Lang, name: &str) -> String {
    match lang {
        Lang::En => format!("{name}: its solid (the part has no feature history of its own: an imported or derived body)"),
        Lang::Zh => format!("{name}：仅实体（此零件没有自身特征历史：导入体或派生体）"),
    }
}

pub fn summary_solid_tree_partial(lang: Lang, name: &str) -> String {
    match lang {
        Lang::En => format!("{name}: its solid, with the feature tree in the metadata (not every feature converts yet)"),
        Lang::Zh => format!("{name}：仅实体，特征树保存在元数据中（尚未转换全部特征）"),
    }
}

pub fn summary_solid_tree_mismatch(lang: Lang, name: &str) -> String {
    match lang {
        Lang::En => format!("{name}: its solid, with the feature tree in the metadata (the rebuilt design didn't match)"),
        Lang::Zh => format!("{name}：仅实体，特征树保存在元数据中（重建后的设计不匹配）"),
    }
}

pub fn summary_rebuilt(lang: Lang, name: &str, count: usize) -> String {
    match lang {
        Lang::En => format!("{name}: rebuilt from its {count} features (matches the solid SolidWorks saved)"),
        Lang::Zh => format!("{name}：已根据其 {count} 个特征重建（与 SolidWorks 保存的实体匹配）"),
    }
}

pub fn summary_assembly(lang: Lang, name: &str, components: usize, placements: usize, parts: usize, subs_linked: usize, parts_linked: usize) -> String {
    let mut out = match lang {
        Lang::En => format!("{name}: {components} components, {placements} placements, {parts} parts with geometry"),
        Lang::Zh => format!("{name}：{components} 个组件，{placements} 个实例，{parts} 个带几何体的零件"),
    };
    if subs_linked > 0 || parts_linked > 0 {
        let extra = match lang {
            Lang::En => format!(", {subs_linked} subassemblies linked, {parts_linked} parts linked"),
            Lang::Zh => format!("，已链接 {subs_linked} 个子装配、{parts_linked} 个零件"),
        };
        out += &extra;
    }
    out
}

/// Translate an item title stored in the report's internal English form.
pub fn localize_title(lang: Lang, title: &str) -> String {
    if !lang.is_zh() {
        return title.to_string();
    }
    let zh = match title {
        "Notes from reading the geometry" => "几何读取说明",
        "Faces left out of the solid" => "实体中遗漏的面",
        "Configurations kept as geometries" => "配置保留为独立几何体",
        "Feature tree not read" => "未读取特征树",
        "Features not converted yet" => "尚未转换的特征",
        "Kept in the tree, making no solid" => "保留在树中但不生成实体",
        "Feature tree read but not used" => "已读取特征树但未采用",
        "No feature history in this file" => "此文件没有特征历史",
        "Feature tree truncated" => "特征树已截断",
        "Referenced file unreadable" => "无法读取引用的文件",
        "Subassembly file not found" => "未找到子装配文件",
        "Referenced file not found" => "未找到引用的文件",
        "Assembly processing stopped" => "装配处理已停止",
        "Assembly nested too deep" => "装配嵌套过深",
        "Instance points at a missing definition" => "实例指向缺失的定义",
        "Non-rigid transform" => "非刚性变换",
        "Suppressed in SolidWorks" => "在 SolidWorks 中被压缩",
        "Subassembly geometry not written" => "未写入子装配几何体",
        "Geometry not converted" => "未转换几何体",
        "No saved solid for configuration" => "配置没有保存的实体",
        "Subassembly too large to place" => "子装配过大，无法放置",
        "Links name designs this import does not write" => "链接指向本次导入不会写入的设计",
        _ => return title.to_string(),
    };
    zh.to_string()
}

/// Translate a report item's message (exact phrases and their formatted variants).
pub fn localize_message(lang: Lang, message: &str) -> String {
    if !lang.is_zh() {
        return message.to_string();
    }
    if let Some(n) = message.strip_suffix(" faces left out; the body will be open") {
        if !n.is_empty() && n.chars().all(|c| c.is_ascii_digit()) {
            return format!("遗漏了 {n} 个面；生成的实体将是开放体");
        }
    }
    if let Some(rest) = message.strip_prefix("its rebuild didn't match the part's own solid: ") {
        return format!("其重建结果与该零件自身的实体不匹配：{rest}");
    }
    if let Some(rest) = message.strip_prefix("the tree was cut to ") {
        if let Some(keep) = rest.strip_suffix(" entries (metadata size limit)") {
            return format!("特征树已截断为 {keep} 项（元数据大小限制）");
        }
    }
    if let Some(rest) = message.strip_prefix("the tree exceeded ") {
        if let Some(n) = rest.split_whitespace().next() {
            return format!("树中的实例数量超过 {n}；已停止遍历以防止循环");
        }
    }
    if let Some(rest) = message.strip_prefix("nested deeper than ") {
        if let Some(n) = rest.split_whitespace().next() {
            return format!("嵌套深度超过 {n} 层；已在此停止");
        }
    }
    if let Some(rest) = message.strip_prefix("stopped after ") {
        if let Some(rest) = rest.strip_suffix(" placements") {
            if let Some((levels, count)) = rest.split_once(" levels and ") {
                return format!("已完成 {levels} 层、{count} 个实例后停止");
            }
        }
    }
    if let Some((config, using)) = message.split_once(": using ") {
        return format!("{config}：改用 {using}");
    }
    let zh = match message {
        "each configuration keeps its own saved solid; the feature tree is left out" => "每个配置保留各自保存的实体；特征树不包含在内",
        "the file's feature stream isn't numbered yet; the part comes in as its solid" => "此文件的特征流尚未编号；零件将作为实体导入",
        "the rebuilt design, placed in its component, didn't match the solid" => "重建后的设计放置到组件中后与实体不匹配",
        "an imported body, or a part derived from another part file" => "导入的实体，或从其他零件文件派生的零件",
        "structure kept; its properties and geometry are missing (keep the part files beside the assembly)" => "已保留结构；其属性和几何体缺失（请将零件文件放在装配体旁边）",
        "placed at origin" => "放置在原点",
        "kept hidden" => "保持隐藏",
        "its parts have no saved solid in this tree" => "其零件在此树中没有保存的实体",
        "components hold structure only" => "组件仅包含结构",
        "absorbed: the sketch makes no solid of its own" => "已吸收：此草图自身不生成实体",
        "each link points at a file beside this design, made by converting that part or subassembly on its own; its geometry is embedded here too, so the design opens as it stands" => "每个链接指向本设计旁的文件，该文件由单独转换相应零件或子装配生成；其几何体也已嵌入此处，因此设计可直接打开",
        _ => return message.to_string(),
    };
    zh.to_string()
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn parses_explicit_options_and_keeps_auto_unset() {
        assert_eq!(Lang::parse("zh-CN"), Some(Lang::Zh));
        assert_eq!(Lang::parse("EN_us"), Some(Lang::En));
        assert_eq!(Lang::parse("auto"), None);
        assert_eq!(Lang::parse("fr"), None);
    }

    #[test]
    fn detects_chinese_from_document_names() {
        assert_eq!(Lang::from_text("草图1 切除-拉伸1"), Lang::Zh);
        assert_eq!(Lang::from_text("Sketch1 Boss-Extrude1"), Lang::En);
    }

    #[test]
    fn localizes_summaries_titles_and_messages() {
        assert!(summary_rebuilt(Lang::Zh, "Part A", 7).contains("已根据其 7 个特征重建"));
        assert_eq!(localize_title(Lang::Zh, "Feature tree truncated"), "特征树已截断");
        assert_eq!(localize_title(Lang::En, "Feature tree truncated"), "Feature tree truncated");
        assert_eq!(localize_message(Lang::Zh, "its rebuild didn't match the part's own solid: +1.2 %"), "其重建结果与该零件自身的实体不匹配：+1.2 %");
        assert_eq!(localize_message(Lang::Zh, "3 faces left out; the body will be open"), "遗漏了 3 个面；生成的实体将是开放体");
    }
}
