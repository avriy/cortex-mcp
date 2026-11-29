//! Quad Cortex device & model catalog parsed from embedded `ModelRepo.xml` with `quick-xml`.
//!
//! Maps a grid block's `Model.hash` (`== ModelRepo id`) to its device name, emulated
//! real-world gear (`tm`), category, parameter schema, and JUCE/heuristic taper curves.

use std::collections::BTreeMap;
use std::sync::LazyLock;

use quick_xml::Reader;
use quick_xml::events::{BytesStart, Event};
use serde::{Deserialize, Serialize};

use crate::error::{ProtoError, Result};
use crate::gzip::{GZIP_MAGIC, gunzip};

/// Embedded `ModelRepo.xml` snapshot (CorOS 4.1, 633 models across 33 categories).
pub const MODEL_REPO_XML: &[u8] = include_bytes!("../../../assets/ModelRepo.xml");

/// Reverse-engineered log-taper exponent for positive wide-range frequency/time/ratio parameters
/// (`min > 0 && max / min >= 5.0`) that do not declare an explicit numeric `skew`.
pub const LOG_TAPER: f64 = 1.667;

/// Calibrated symbolic parameter range bounds resolved by Cortex Control's binary table.
pub fn resolve_symbolic_bound(symbol: &str) -> Option<f64> {
    match symbol {
        "MIN_MIXER_DB" => Some(-40.0),
        "MAX_MIXER_DB" => Some(12.0),
        _ => None,
    }
}

/// Calibrated dB range `(min_db, max_db)` for `IOSettings` (`31000`) preamp trim levels.
pub fn io_level_range(param_index: usize, block_hash: u32) -> Option<(f64, f64)> {
    match (block_hash, param_index) {
        (31000, 0) | (31000, 5) => Some((-12.0, 60.0)),
        _ => None,
    }
}

/// Convert normalized `0.0..=1.0` to dB for a calibrated I/O level parameter.
pub fn io_level_to_db(param_index: usize, norm: f64, block_hash: u32) -> Option<f64> {
    let (lo, hi) = io_level_range(param_index, block_hash)?;
    Some(lo + norm * (hi - lo))
}

/// Convert dB to clamped `0.0..=1.0` normalized value for a calibrated I/O level parameter.
pub fn io_level_from_db(param_index: usize, db: f64, block_hash: u32) -> Option<f64> {
    let (lo, hi) = io_level_range(param_index, block_hash)?;
    Some(((db - lo) / (hi - lo)).clamp(0.0, 1.0))
}

/// Metadata and range specification for a single device parameter in `ModelRepo.xml`.
#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
pub struct ParameterSpec {
    /// Zero-based index within the parent model's parameter list (`Param.index` on the wire).
    pub index: usize,
    /// Display parameter name (e.g. `"GAIN"`, `"TREBLE"`, `"OUTPUT"`).
    pub name: String,
    /// Control type (`"float"`, `"switch"`, `"rotarySwitch"`, etc.).
    pub param_type: String,
    /// Raw default value attribute (`defaultValue`).
    pub default_value: Option<String>,
    /// Raw minimum bound (`min`, either a float literal or a symbolic constant like `"MIN_MIXER_DB"`).
    pub min: Option<String>,
    /// Raw maximum bound (`max`, either a float literal or a symbolic constant like `"MAX_MIXER_DB"`).
    pub max: Option<String>,
    /// Display units (`"dB"`, `"%"`, `"Hz"`, `"ms"`, or `""`).
    pub units: String,
    /// Optional JUCE `NormalisableRange` skew factor (`skew` attribute, e.g. `"3.8018"` or `"LIN_SKEW"`).
    pub skew: Option<String>,
    /// Discrete step labels (`stepNames` split on `,`) for switches/selectors.
    pub step_names: Vec<String>,
    /// Number of discrete steps (`steps`) if specified.
    pub steps: Option<u32>,
    /// Whether Cortex Control marks the parameter as hidden (`hidden="true"`).
    pub hidden: bool,
}

impl ParameterSpec {
    /// Resolve `(min, max)` as numeric `f64` bounds (handling both float literals and calibrated symbolic bounds).
    pub fn resolved_bounds(&self) -> Option<(f64, f64)> {
        let lo = parse_bound(self.min.as_deref()?)?;
        let hi = parse_bound(self.max.as_deref()?)?;
        Some((lo, hi))
    }

    /// Return the explicit JUCE numeric skew factor if present and non-unity (`> 0` and `!= 1.0`).
    pub fn numeric_skew(&self) -> Option<f64> {
        let sk: f64 = self.skew.as_deref()?.parse().ok()?;
        if sk <= 0.0 || (sk - 1.0).abs() < 1e-9 {
            None
        } else {
            Some(sk)
        }
    }
}

fn parse_bound(raw: &str) -> Option<f64> {
    raw.parse::<f64>()
        .ok()
        .or_else(|| resolve_symbolic_bound(raw))
}

/// Catalog entry for a single Quad Cortex virtual device / model.
#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
pub struct ModelEntry {
    /// Numeric catalog ID (`Model.id` in XML, equal to `Model.hash` in grid protobuf messages).
    pub hash: u32,
    /// Neural DSP model name (e.g. `"Myth Drive"`, `"Brit 2203"`).
    pub name: String,
    /// Real-gear trademark attribution (e.g. `"Based on Klon® Centaur®"`), or empty string.
    pub tm: String,
    /// Category name (e.g. `"Guitar Overdrive"`, `"Guitar Amplifier"`).
    pub category: String,
    /// Numeric category ID (`Category.id`).
    pub category_id: u32,
    /// Plugin ID (`plugin_id`) if this model belongs to a Neural DSP Archetype/plugin X-update.
    pub plugin_id: Option<u32>,
    /// Legacy model hash that this model supersedes (`replaces`).
    pub replaces: Option<u32>,
    /// Whether this model is marked hidden/internal in `ModelRepo.xml`.
    pub hidden: bool,
    /// Ordered parameter schema for this model.
    pub parameters: Vec<ParameterSpec>,
}

impl ModelEntry {
    /// Alias for `self.hash` (`Model.id` in `ModelRepo.xml`).
    pub fn id(&self) -> u32 {
        self.hash
    }

    /// Formatted name with trademark reference when non-empty (e.g. `"Myth Drive [Based on Klon® Centaur®]"`).
    pub fn display_name(&self) -> String {
        if self.tm.is_empty() {
            self.name.clone()
        } else {
            format!("{} [{}]", self.name, self.tm)
        }
    }

    /// Find a parameter on this model by case-insensitive name.
    pub fn parameter_by_name(&self, name: &str) -> Option<&ParameterSpec> {
        self.parameters
            .iter()
            .find(|p| p.name.eq_ignore_ascii_case(name))
    }
}

/// Summary count of models within a single catalog category.
#[derive(Debug, Clone, PartialEq, Eq, PartialOrd, Ord, Serialize, Deserialize)]
pub struct CategorySummary {
    pub id: u32,
    pub name: String,
    pub model_count: usize,
}

/// Searchable in-memory Quad Cortex device catalog.
#[derive(Debug, Clone)]
pub struct Catalog {
    by_hash: BTreeMap<u32, ModelEntry>,
}

static EMBEDDED_CATALOG: LazyLock<Catalog> = LazyLock::new(|| {
    Catalog::from_xml_bytes(MODEL_REPO_XML).expect("embedded ModelRepo.xml must parse cleanly")
});

impl Catalog {
    /// Return a reference to the lazily-parsed embedded `ModelRepo.xml` catalog.
    pub fn embedded() -> &'static Self {
        &EMBEDDED_CATALOG
    }

    /// Parse a `Catalog` from raw `ModelRepo.xml` bytes using `quick-xml`.
    pub fn from_xml_bytes(xml_bytes: &[u8]) -> Result<Self> {
        let mut reader = Reader::from_reader(xml_bytes);
        reader.config_mut().trim_text(true);

        let mut buf = Vec::new();
        let mut by_hash = BTreeMap::new();

        let mut current_cat_id: u32 = 0;
        let mut current_cat_name = String::new();
        let mut current_model: Option<ModelEntry> = None;

        loop {
            match reader
                .read_event_into(&mut buf)
                .map_err(|e| ProtoError::CatalogXml(e.to_string()))?
            {
                Event::Start(ref e) => match e.name().as_ref() {
                    b"Category" => {
                        let (cid, cname) = parse_category_attrs(e)?;
                        current_cat_id = cid;
                        current_cat_name = cname;
                    }
                    b"Model" => {
                        let mdl = parse_model_attrs(e, current_cat_id, &current_cat_name)?;
                        current_model = Some(mdl);
                    }
                    b"Parameter" => {
                        if let Some(ref mut mdl) = current_model {
                            let param = parse_parameter_attrs(e, mdl.parameters.len())?;
                            mdl.parameters.push(param);
                        }
                    }
                    _ => {}
                },
                Event::Empty(ref e) => match e.name().as_ref() {
                    b"Category" => {
                        // Self-closing <Category .../> has no child models.
                        let _ = parse_category_attrs(e)?;
                    }
                    b"Model" => {
                        // Self-closing <Model .../> with zero child elements (e.g. 12116, 19000, 22004).
                        let mdl = parse_model_attrs(e, current_cat_id, &current_cat_name)?;
                        by_hash.insert(mdl.hash, mdl);
                    }
                    b"Parameter" => {
                        if let Some(ref mut mdl) = current_model {
                            let param = parse_parameter_attrs(e, mdl.parameters.len())?;
                            mdl.parameters.push(param);
                        }
                    }
                    _ => {}
                },
                Event::End(ref e) => {
                    if e.name().as_ref() == b"Model"
                        && let Some(mdl) = current_model.take()
                    {
                        by_hash.insert(mdl.hash, mdl);
                    }
                }
                Event::Eof => break,
                _ => {}
            }
            buf.clear();
        }

        Ok(Self { by_hash })
    }

    /// Parse a live `ModelRepo` message payload (which may be a GZIP+USTAR tar archive containing
    /// `ModelRepo.xml`, or raw XML bytes).
    pub fn from_model_repo_payload(payload: &[u8]) -> Result<Self> {
        let decompressed;
        let raw = if payload.starts_with(&GZIP_MAGIC) {
            decompressed = gunzip(payload)?;
            decompressed.as_slice()
        } else {
            payload
        };

        if let Some(xml_slice) = extract_tar_file(raw, "ModelRepo.xml") {
            Self::from_xml_bytes(xml_slice)
        } else {
            Self::from_xml_bytes(raw)
        }
    }

    /// Total number of models in the catalog.
    pub fn len(&self) -> usize {
        self.by_hash.len()
    }

    /// Whether the catalog contains zero models.
    pub fn is_empty(&self) -> bool {
        self.by_hash.is_empty()
    }

    /// Iterate over all catalog models in ascending `hash` order.
    pub fn models(&self) -> impl Iterator<Item = &ModelEntry> {
        self.by_hash.values()
    }

    /// Look up a model by its numeric `hash` (`0` = empty grid slot -> `None`).
    pub fn lookup(&self, block_hash: u32) -> Option<&ModelEntry> {
        if block_hash == 0 {
            return None;
        }
        self.by_hash.get(&block_hash)
    }

    /// Format a human-readable display string for `block_hash` (`"(empty)"` for `0`,
    /// `"unknown#<hash>"` if missing).
    pub fn name_of(&self, block_hash: u32) -> String {
        if block_hash == 0 {
            return "(empty)".to_string();
        }
        match self.lookup(block_hash) {
            Some(m) => m.display_name(),
            None => format!("unknown#{block_hash}"),
        }
    }

    /// Search models by case-insensitive `query` substring (matching `name` or `tm`)
    /// and/or case-insensitive `category` substring, returning matches ordered by `hash`.
    pub fn search(&self, query: Option<&str>, category: Option<&str>) -> Vec<&ModelEntry> {
        let q = query.unwrap_or("").to_lowercase();
        let c = category.unwrap_or("").to_lowercase();

        self.by_hash
            .values()
            .filter(|m| {
                if !q.is_empty()
                    && !m.name.to_lowercase().contains(&q)
                    && !m.tm.to_lowercase().contains(&q)
                {
                    return false;
                }
                if !c.is_empty() && !m.category.to_lowercase().contains(&c) {
                    return false;
                }
                true
            })
            .collect()
    }

    /// Alias for [`Self::search`] matching `catalog.find(query, category)` in `qc-mcp`.
    pub fn find(&self, query: Option<&str>, category: Option<&str>) -> Vec<&ModelEntry> {
        self.search(query, category)
    }

    /// Return all categories with model counts, sorted by `(category_id, category_name)`.
    pub fn categories(&self) -> Vec<CategorySummary> {
        let mut counts: BTreeMap<(u32, String), usize> = BTreeMap::new();
        for m in self.by_hash.values() {
            *counts
                .entry((m.category_id, m.category.clone()))
                .or_insert(0) += 1;
        }
        counts
            .into_iter()
            .map(|((id, name), model_count)| CategorySummary {
                id,
                name,
                model_count,
            })
            .collect()
    }

    /// Convert a human display parameter value into the normalized `0.0..=1.0` float stored on the QC.
    pub fn to_norm(&self, block_hash: u32, param_index: usize, display_value: f64) -> f64 {
        let Some(model) = self.lookup(block_hash) else {
            return display_value;
        };
        let Some(param) = model.parameters.get(param_index) else {
            return display_value;
        };
        let Some((lo, hi)) = param.resolved_bounds() else {
            return display_value;
        };
        if hi <= lo {
            return display_value;
        }
        let r = ((display_value - lo) / (hi - lo)).clamp(0.0, 1.0);
        if let Some(sk) = param.numeric_skew() {
            r.powf(sk)
        } else if is_log_taper(lo, hi) {
            r.powf(1.0 / LOG_TAPER)
        } else {
            r
        }
    }

    /// Convert a normalized `0.0..=1.0` QC parameter value into its human display value.
    pub fn to_display(&self, block_hash: u32, param_index: usize, norm_value: f64) -> f64 {
        let Some(model) = self.lookup(block_hash) else {
            return norm_value;
        };
        let Some(param) = model.parameters.get(param_index) else {
            return norm_value;
        };
        let Some((lo, hi)) = param.resolved_bounds() else {
            return norm_value;
        };
        let r = if let Some(sk) = param.numeric_skew() {
            norm_value.clamp(0.0, 1.0).powf(1.0 / sk)
        } else if is_log_taper(lo, hi) {
            norm_value.powf(LOG_TAPER)
        } else {
            norm_value
        };
        lo + r * (hi - lo)
    }
}

fn is_log_taper(lo: f64, hi: f64) -> bool {
    lo > 0.0 && (hi / lo) >= 5.0
}

fn parse_category_attrs(e: &BytesStart<'_>) -> Result<(u32, String)> {
    let mut id: Option<u32> = None;
    let mut name = String::new();
    for attr_res in e.attributes() {
        let attr = attr_res.map_err(|err| ProtoError::CatalogXml(err.to_string()))?;
        let val = attr
            .unescape_value()
            .map_err(|err| ProtoError::CatalogXml(err.to_string()))?;
        match attr.key.as_ref() {
            b"id" => {
                id = Some(val.parse::<u32>().map_err(|err| {
                    ProtoError::CatalogXml(format!("invalid Category id {val:?}: {err}"))
                })?);
            }
            b"name" => name = val.into_owned(),
            _ => {}
        }
    }
    let cid = id.ok_or_else(|| ProtoError::CatalogXml("Category missing id attribute".into()))?;
    Ok((cid, name))
}

fn parse_model_attrs(e: &BytesStart<'_>, cat_id: u32, cat_name: &str) -> Result<ModelEntry> {
    let mut hash: Option<u32> = None;
    let mut name = String::new();
    let mut tm = String::new();
    let mut plugin_id: Option<u32> = None;
    let mut replaces: Option<u32> = None;
    let mut hidden = false;

    for attr_res in e.attributes() {
        let attr = attr_res.map_err(|err| ProtoError::CatalogXml(err.to_string()))?;
        let val = attr
            .unescape_value()
            .map_err(|err| ProtoError::CatalogXml(err.to_string()))?;
        match attr.key.as_ref() {
            b"id" => {
                hash = Some(val.parse::<u32>().map_err(|err| {
                    ProtoError::CatalogXml(format!("invalid Model id {val:?}: {err}"))
                })?);
            }
            b"name" => name = val.into_owned(),
            b"tm" => tm = val.into_owned(),
            b"plugin_id" => plugin_id = val.parse::<u32>().ok(),
            b"replaces" => replaces = val.parse::<u32>().ok(),
            b"hidden" | b"internal" if val.eq_ignore_ascii_case("true") || val == "1" => {
                hidden = true;
            }
            _ => {}
        }
    }

    let hash = hash.ok_or_else(|| ProtoError::CatalogXml("Model missing id attribute".into()))?;
    Ok(ModelEntry {
        hash,
        name,
        tm,
        category: cat_name.to_string(),
        category_id: cat_id,
        plugin_id,
        replaces,
        hidden,
        parameters: Vec::new(),
    })
}

fn parse_parameter_attrs(e: &BytesStart<'_>, index: usize) -> Result<ParameterSpec> {
    let mut name = String::new();
    let mut param_type = String::new();
    let mut default_value = None;
    let mut min = None;
    let mut max = None;
    let mut units = String::new();
    let mut skew = None;
    let mut step_names = Vec::new();
    let mut steps = None;
    let mut hidden = false;

    for attr_res in e.attributes() {
        let attr = attr_res.map_err(|err| ProtoError::CatalogXml(err.to_string()))?;
        let val = attr
            .unescape_value()
            .map_err(|err| ProtoError::CatalogXml(err.to_string()))?;
        match attr.key.as_ref() {
            b"name" => name = val.into_owned(),
            b"type" => param_type = val.into_owned(),
            b"defaultValue" => default_value = Some(val.into_owned()),
            b"min" => min = Some(val.into_owned()),
            b"max" => max = Some(val.into_owned()),
            b"units" => units = val.into_owned(),
            b"skew" => skew = Some(val.into_owned()),
            b"stepNames" => {
                if !val.is_empty() {
                    step_names = val.split(',').map(|s| s.to_string()).collect();
                }
            }
            b"steps" => steps = val.parse::<u32>().ok(),
            b"hidden" => hidden = val.eq_ignore_ascii_case("true") || val == "1",
            _ => {}
        }
    }

    Ok(ParameterSpec {
        index,
        name,
        param_type,
        default_value,
        min,
        max,
        units,
        skew,
        step_names,
        steps,
        hidden,
    })
}

/// Minimal USTAR tar extractor for finding `target_name` inside an uncompressed tar stream.
fn extract_tar_file<'a>(tar_bytes: &'a [u8], target_name: &str) -> Option<&'a [u8]> {
    let mut offset = 0usize;
    while offset + 512 <= tar_bytes.len() {
        let header = &tar_bytes[offset..offset + 512];
        if header.iter().all(|&b| b == 0) {
            break;
        }
        let name_end = header[..100].iter().position(|&b| b == 0).unwrap_or(100);
        let name = std::str::from_utf8(&header[..name_end]).ok()?;
        let size_str = std::str::from_utf8(&header[124..136])
            .ok()?
            .trim_matches(|c: char| c == '\0' || c.is_ascii_whitespace());
        let size = usize::from_str_radix(size_str, 8).ok()?;
        let data_start = offset + 512;
        let data_end = data_start.checked_add(size)?;
        if data_end > tar_bytes.len() {
            return None;
        }
        let clean_name = name.trim_start_matches("./");
        if clean_name == target_name || clean_name.ends_with(&format!("/{target_name}")) {
            return Some(&tar_bytes[data_start..data_end]);
        }
        let padded_blocks = size.div_ceil(512) * 512;
        offset = data_start.checked_add(padded_blocks)?;
    }
    None
}

// --- Module-level convenience wrappers around `Catalog::embedded()` ---

/// Access the embedded device catalog singleton.
pub fn catalog() -> &'static Catalog {
    Catalog::embedded()
}

/// Look up a device model by `block_hash` in the embedded catalog (`0` -> `None`).
pub fn lookup(block_hash: u32) -> Option<&'static ModelEntry> {
    catalog().lookup(block_hash)
}

/// Format a human-readable model name for `block_hash` using the embedded catalog.
pub fn name_of(block_hash: u32) -> String {
    catalog().name_of(block_hash)
}

/// Search the embedded catalog by case-insensitive `query` (matching `name` or `tm`) and/or `category`.
pub fn find(query: Option<&str>, category: Option<&str>) -> Vec<&'static ModelEntry> {
    catalog().find(query, category)
}

/// List all categories and model counts in the embedded catalog.
pub fn categories() -> Vec<CategorySummary> {
    catalog().categories()
}

/// Convert a display parameter value to normalized `0.0..=1.0` using the embedded catalog.
pub fn to_norm(block_hash: u32, param_index: usize, display_value: f64) -> f64 {
    catalog().to_norm(block_hash, param_index, display_value)
}

/// Convert a normalized `0.0..=1.0` parameter value to display units using the embedded catalog.
pub fn to_display(block_hash: u32, param_index: usize, norm_value: f64) -> f64 {
    catalog().to_display(block_hash, param_index, norm_value)
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn embedded_catalog_parses_all_633_models_and_32_populated_categories() {
        let cat = catalog();
        assert_eq!(cat.len(), 633);
        // 33 <Category> elements in ModelRepo.xml, 1 hidden empty category (id=15 "Tuner") -> 32 populated.
        let cats = cat.categories();
        assert_eq!(cats.len(), 32);
        let sum: usize = cats.iter().map(|c| c.model_count).sum();
        assert_eq!(sum, 633);

        // Verify self-closing <Model .../> entries are present too!
        assert!(cat.lookup(12116).is_some());
        assert!(cat.lookup(19000).is_some());
        assert!(cat.lookup(22004).is_some());
    }

    #[test]
    fn from_model_repo_payload_loads_gzipped_tar_xml() {
        let xml = br#"<?xml version="1.0"?><Models><Category id="0" name="Drive"><Model id="7" name="Test OD" tm="Based on Test"><Parameter name="GAIN" type="float" defaultValue="5" min="0" max="10" units=""/></Model></Category></Models>"#;
        let mut tar = vec![0u8; 512];
        let fname = b"ModelRepo.xml";
        tar[..fname.len()].copy_from_slice(fname);
        let octal_size = format!("{:011o}\0", xml.len());
        tar[124..136].copy_from_slice(octal_size.as_bytes());
        tar.extend_from_slice(xml);
        tar.resize(512 + xml.len().div_ceil(512) * 512 + 1024, 0);

        let compressed = crate::gzip::gzip_bytes(&tar);
        let parsed = Catalog::from_model_repo_payload(&compressed).expect("tar.gz catalog parse");
        assert_eq!(parsed.len(), 1);
        assert_eq!(parsed.lookup(7).unwrap().name, "Test OD");
    }

    #[test]
    fn lookup_and_name_of_match_protocol_conventions() {
        assert!(lookup(0).is_none());
        assert_eq!(name_of(0), "(empty)");
        assert_eq!(name_of(999_999), "unknown#999999");

        let myth = lookup(1).expect("Myth Drive hash=1");
        assert_eq!(myth.name, "Myth Drive");
        assert_eq!(myth.tm, "Based on Klon® Centaur®");
        assert_eq!(myth.category, "Guitar Overdrive");
        assert_eq!(myth.parameters.len(), 3);
        assert_eq!(myth.parameters[0].name, "GAIN");
        assert_eq!(myth.parameters[1].name, "TREBLE");
        assert_eq!(myth.parameters[2].name, "LEVEL");
        assert_eq!(name_of(1), "Myth Drive [Based on Klon® Centaur®]");
    }

    #[test]
    fn search_by_name_trademark_and_category() {
        // Search by real-gear trademark ("Klon")
        let klons = find(Some("klon"), None);
        assert!(!klons.is_empty());
        assert!(klons.iter().any(|m| m.hash == 1 && m.name == "Myth Drive"));

        // Search by name + category filter
        let brit_amps = find(Some("brit 2203"), Some("guitar amplifier"));
        assert_eq!(brit_amps.len(), 1);
        assert_eq!(brit_amps[0].hash, 1001);
        assert!(brit_amps[0].tm.contains("JCM800"));

        // Category-only filter returns sorted hashes
        let overdrives = find(None, Some("Guitar Overdrive"));
        assert!(overdrives.len() > 20);
        for pair in overdrives.windows(2) {
            assert!(pair[0].hash < pair[1].hash);
        }
    }

    #[test]
    fn parameter_taper_skew_symbolic_and_io_conversions() {
        // Brit 2203 (1001) param 6 = OUTPUT (-60..+12 dB, skew=3.8018): 0 dB -> norm ~ 0.5000!
        let norm_zero_db = to_norm(1001, 6, 0.0);
        assert!(
            (norm_zero_db - 0.5).abs() < 1e-3,
            "expected ~0.5 at 0 dB unity detent, got {norm_zero_db}"
        );
        let disp_back = to_display(1001, 6, norm_zero_db);
        assert!((disp_back - 0.0).abs() < 1e-6);

        // Lane Output Control (23000) param 0 = VOLUME (MIN_MIXER_DB=-40 .. MAX_MIXER_DB=+12):
        // 0.5 -> -14.0 dB, 0.769230783 -> 0.0 dB
        assert!((to_display(23000, 0, 0.5) - (-14.0)).abs() < 1e-6);
        assert!((to_display(23000, 0, 0.769230783) - 0.0).abs() < 1e-5);

        // Calibrated I/O preamp trim (31000, idx 0): 0.1666667 -> 0.0 dB
        let db = io_level_to_db(0, 1.0 / 6.0, 31000).unwrap();
        assert!(db.abs() < 1e-9);
        let n = io_level_from_db(0, 24.0, 31000).unwrap();
        assert!((n - 0.5).abs() < 1e-9);
    }
}
