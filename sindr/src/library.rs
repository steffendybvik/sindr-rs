//! Parts and modules from files: a [`Library`] of [`Block`]s.
//!
//! A part (a real component) and a module (a board of parts) are both a
//! block: pins are its ports, its models or levels of detail are variants,
//! and what an instance may set are its [`params`](Block::params). A file
//! describes one in TOML:
//!
//! ```toml
//! format = "1.0"
//!
//! [part]                    # or [module]
//! name = "R-0603"
//! pins = ["1", "2"]
//! footprint = "Resistor_SMD:R_0603_1608Metric"
//! ratings = { power = 0.1 }
//!
//! [params]
//! r = { default = 10e3, range = [0, inf], unit = "ohm" }
//!
//! [[body]]                  # or [variants.<name>] each with a body
//! type = "resistor"
//! id = "R"
//! nodes = ["1", "2"]
//! resistance = "{r}"        # read per instance when flattened
//! ```
//!
//! Elements are written as in sindr's JSON. Any field may be `"{expr}"`,
//! an expression of the block's parameters: it becomes a
//! [`Binding`], and the element holds the value at
//! the defaults until an instance is flattened. Unknown keys in the file's
//! own tables are errors, since they are usually typos; free part data goes
//! in `fields`.
//!
//! Load files into a [`Library`], later ones replacing earlier ones of the
//! same name (a project's own parts over a shared set), then
//! [`Circuit::place`] an instance: the block, and any it places, are copied
//! into the circuit, which then stands on its own.

use std::collections::BTreeMap;

use serde::Deserialize;

use crate::circuit::{Circuit, CircuitElement};
use crate::design::{Binding, Block, Instance, Param, Part, Ratings, Thermal, Variant};

/// The format versions [`Library::load_str`] reads.
pub const FORMAT_MAJOR: u32 = 1;

/// Blocks loaded from part and module files, by name.
#[derive(Debug, Clone, Default)]
pub struct Library {
    blocks: BTreeMap<String, Block>,
    provenance: BTreeMap<String, BTreeMap<String, Provenance>>,
}

/// Where a variant's model came from, as its file says.
#[derive(Debug, Clone, PartialEq, Eq, Deserialize)]
#[serde(deny_unknown_fields)]
#[non_exhaustive]
pub struct Provenance {
    /// `generic`, `datasheet`, `fitted`, `vendor` or `measured`.
    pub source: String,
    /// `none`, `golden` (checked against ngspice) or `measured`.
    #[serde(default = "unverified")]
    pub verified: String,
    /// What the model was fitted to, or anything else worth knowing.
    #[serde(default)]
    pub note: Option<String>,
}

fn unverified() -> String {
    "none".into()
}

/// Why a file didn't load or an instance couldn't be placed.
#[derive(Debug, Clone, PartialEq, thiserror::Error)]
#[non_exhaustive]
pub enum LibraryError {
    /// The text isn't TOML, or doesn't have the file's shape.
    #[error("{0}")]
    Syntax(String),
    /// A format version this sindr doesn't read.
    #[error("format `{0}`: this sindr reads format {FORMAT_MAJOR}.x")]
    Format(String),
    /// The file's content doesn't make a block.
    #[error("`{name}`: {reason}")]
    Invalid {
        /// The part or module.
        name: String,
        /// Why.
        reason: String,
    },
    /// [`Circuit::place`] names a block the library doesn't have.
    #[error("no part or module named `{0}`")]
    Unknown(String),
}

#[derive(Deserialize)]
#[serde(deny_unknown_fields)]
struct File {
    format: String,
    part: Option<Header>,
    module: Option<Header>,
    #[serde(default)]
    params: BTreeMap<String, ParamFile>,
    #[serde(default)]
    body: Vec<toml::Value>,
    #[serde(default)]
    instances: Vec<InstanceFile>,
    #[serde(default)]
    parts: BTreeMap<String, Part>,
    #[serde(default)]
    variants: BTreeMap<String, VariantFile>,
}

#[derive(Deserialize)]
#[serde(deny_unknown_fields)]
struct Header {
    name: String,
    pins: Vec<String>,
    #[serde(default)]
    description: Option<String>,
    #[serde(default)]
    default_variant: Option<String>,
    #[serde(default)]
    symbol: Option<String>,
    #[serde(default)]
    footprint: Option<String>,
    #[serde(default)]
    datasheet: Option<String>,
    #[serde(default)]
    fields: BTreeMap<String, String>,
    #[serde(default)]
    ratings: Ratings,
    #[serde(default)]
    thermal: Option<Thermal>,
}

#[derive(Deserialize)]
#[serde(deny_unknown_fields)]
struct ParamFile {
    default: f64,
    #[serde(default)]
    range: Option<[f64; 2]>,
    #[serde(default, rename = "final")]
    fixed: bool,
    #[serde(default)]
    unit: Option<String>,
}

#[derive(Deserialize)]
#[serde(deny_unknown_fields)]
struct VariantFile {
    #[serde(default)]
    provenance: Option<Provenance>,
    #[serde(default)]
    body: Vec<toml::Value>,
    #[serde(default)]
    instances: Vec<InstanceFile>,
    #[serde(default)]
    parts: BTreeMap<String, Part>,
}

#[derive(Deserialize)]
#[serde(deny_unknown_fields)]
struct InstanceFile {
    id: String,
    block: String,
    nodes: Vec<String>,
    #[serde(default)]
    variant: Option<String>,
    #[serde(default)]
    params: BTreeMap<String, toml::Value>,
}

/// A body read from a file: elements, with the fields that were
/// expressions as bindings.
struct Body {
    components: Vec<CircuitElement>,
    instances: Vec<Instance>,
    parts: BTreeMap<String, Part>,
    bindings: Vec<Binding>,
}

impl Library {
    /// An empty library.
    pub fn new() -> Self {
        Self::default()
    }

    /// Loads one part or module file's text, replacing any block of the
    /// same name, and gives the name.
    ///
    /// # Errors
    ///
    /// [`LibraryError`] for text that isn't a part or module file, an
    /// unknown format version, or content that doesn't make a block: an
    /// element that doesn't read, a binding naming no parameter, a variant
    /// with a body and no pins in common.
    pub fn load_str(&mut self, text: &str) -> Result<String, LibraryError> {
        let file: File = toml::from_str(text).map_err(|e| LibraryError::Syntax(e.to_string()))?;
        let major = file
            .format
            .split('.')
            .next()
            .and_then(|m| m.parse::<u32>().ok());
        if major != Some(FORMAT_MAJOR) {
            return Err(LibraryError::Format(file.format));
        }
        let (header, is_part) = match (file.part, file.module) {
            (Some(h), None) => (h, true),
            (None, Some(h)) => (h, false),
            _ => {
                return Err(LibraryError::Syntax(
                    "a file has exactly one of [part] or [module]".into(),
                ))
            }
        };
        let name = header.name.clone();
        let invalid = |reason: String| LibraryError::Invalid {
            name: name.clone(),
            reason,
        };

        let params: BTreeMap<String, Param> = file
            .params
            .into_iter()
            .map(|(k, p)| {
                let mut param = Param::new(p.default);
                if let Some([min, max]) = p.range {
                    param = param.with_range(min, max);
                }
                if p.fixed {
                    param = param.fixed();
                }
                param.unit = p.unit;
                (k, param)
            })
            .collect();
        let defaults: std::collections::HashMap<String, f64> = params
            .iter()
            .map(|(k, p)| (k.to_ascii_lowercase(), p.default))
            .collect();

        let mut own =
            read_body(file.body, file.instances, file.parts, &defaults).map_err(invalid)?;
        let mut variants = BTreeMap::new();
        let mut provenance = BTreeMap::new();
        for (vname, v) in file.variants {
            if let Some(p) = v.provenance {
                provenance.insert(vname.clone(), p);
            }
            let body = read_body(v.body, v.instances, v.parts, &defaults)
                .map_err(|e| invalid(format!("variant `{vname}`: {e}")))?;
            variants.insert(vname, body);
        }

        // A block's own body is one of its variants. A file with only
        // [variants] makes its default (or first) the block's own.
        let mut base_variant = None;
        if own.components.is_empty() && own.instances.is_empty() {
            let pick = header
                .default_variant
                .clone()
                .filter(|d| variants.contains_key(d))
                .or_else(|| variants.keys().next().cloned());
            if let Some((name, body)) = pick.and_then(|p| variants.remove_entry(&p)) {
                own = body;
                base_variant = Some(name);
            }
        }
        if let Some(d) = &header.default_variant {
            if Some(d) != base_variant.as_ref() && !variants.contains_key(d) {
                return Err(invalid(format!("default_variant `{d}` isn't a variant")));
            }
        }

        let mut fields = header.fields;
        if let Some(d) = header.description {
            fields.entry("description".into()).or_insert(d);
        }
        if let Some(d) = header.datasheet {
            fields.entry("datasheet".into()).or_insert(d);
        }
        if !is_part {
            fields
                .entry("kind".into())
                .or_insert_with(|| "module".into());
        }
        let block = Block {
            ports: header.pins.clone(),
            components: own.components,
            instances: own.instances,
            parts: own.parts,
            bindings: own.bindings,
            base_variant,
            default_variant: header.default_variant,
            params,
            variants: variants
                .into_iter()
                .map(|(k, b)| {
                    (
                        k,
                        Variant {
                            ports: header.pins.clone(),
                            components: b.components,
                            instances: b.instances,
                            parts: b.parts,
                            bindings: b.bindings,
                        },
                    )
                })
                .collect(),
            part: Some(Part {
                value: Some(header.name.clone()),
                symbol: header.symbol,
                footprint: header.footprint,
                fields,
                ratings: header.ratings,
                thermal: header.thermal,
                ..Part::default()
            }),
        };
        self.blocks.insert(name.clone(), block);
        self.provenance.insert(name.clone(), provenance);
        Ok(name)
    }

    /// Loads every `.toml` file under `dir` (recursively, in path order).
    ///
    /// # Errors
    ///
    /// As [`load_str`](Self::load_str), naming the file, or a directory or
    /// file that can't be read.
    pub fn load_dir(
        &mut self,
        dir: impl AsRef<std::path::Path>,
    ) -> Result<Vec<String>, LibraryError> {
        let mut files = Vec::new();
        collect_toml(dir.as_ref(), &mut files).map_err(|e| LibraryError::Syntax(e.to_string()))?;
        files.sort();
        let mut names = Vec::new();
        for path in files {
            let text =
                std::fs::read_to_string(&path).map_err(|e| LibraryError::Syntax(e.to_string()))?;
            let name = self.load_str(&text).map_err(|e| match e {
                LibraryError::Syntax(m) => LibraryError::Syntax(format!("{}: {m}", path.display())),
                other => other,
            })?;
            names.push(name);
        }
        Ok(names)
    }

    /// The block named `name`.
    pub fn get(&self, name: &str) -> Option<&Block> {
        self.blocks.get(name)
    }

    /// Every block's name.
    pub fn names(&self) -> impl Iterator<Item = &str> {
        self.blocks.keys().map(String::as_str)
    }

    /// Where `name`'s variant `variant` came from, when its file says.
    pub fn provenance(&self, name: &str, variant: &str) -> Option<&Provenance> {
        self.provenance.get(name)?.get(variant)
    }
}

fn collect_toml(dir: &std::path::Path, out: &mut Vec<std::path::PathBuf>) -> std::io::Result<()> {
    for entry in std::fs::read_dir(dir)? {
        let path = entry?.path();
        if path.is_dir() {
            collect_toml(&path, out)?;
        } else if path.extension().is_some_and(|e| e == "toml") {
            out.push(path);
        }
    }
    Ok(())
}

fn read_body(
    elements: Vec<toml::Value>,
    instances: Vec<InstanceFile>,
    parts: BTreeMap<String, Part>,
    defaults: &std::collections::HashMap<String, f64>,
) -> Result<Body, String> {
    let mut body = Body {
        components: Vec::new(),
        instances: Vec::new(),
        parts,
        bindings: Vec::new(),
    };
    for mut value in elements {
        let id = value
            .get("id")
            .and_then(toml::Value::as_str)
            .ok_or("an element without an `id`")?
            .to_string();
        let mut found = Vec::new();
        take_expressions(&mut value, "", &mut found);
        for (field, expr) in found {
            let at_defaults =
                eval_default(&expr, defaults).map_err(|e| format!("{id}.{field}: {e}"))?;
            set_path(&mut value, &field, at_defaults);
            body.bindings.push(Binding::new(id.clone(), field, expr));
        }
        let element: CircuitElement = value
            .try_into()
            .map_err(|e: toml::de::Error| format!("element `{id}`: {}", e.message()))?;
        body.components.push(element);
    }
    for i in instances {
        let mut instance = Instance::new(i.id, i.block, i.nodes);
        instance.variant = i.variant;
        for (k, v) in i.params {
            let expr = match v {
                toml::Value::Float(x) => x.to_string(),
                toml::Value::Integer(x) => x.to_string(),
                toml::Value::String(s) => s,
                other => {
                    return Err(format!(
                        "parameter `{k}` is {other:?}, not a number or \"{{expr}}\""
                    ))
                }
            };
            instance.params.insert(k, expr);
        }
        body.instances.push(instance);
    }
    Ok(body)
}

/// Moves every `"{…}"` string under `value` into `out` as (dotted field,
/// expression).
fn take_expressions(value: &mut toml::Value, at: &str, out: &mut Vec<(String, String)>) {
    match value {
        toml::Value::String(s)
            if s.trim_start().starts_with('{') && s.trim_end().ends_with('}') =>
        {
            out.push((at.to_string(), s.clone()));
        }
        toml::Value::Table(table) => {
            for (k, v) in table.iter_mut() {
                let path = if at.is_empty() {
                    k.clone()
                } else {
                    format!("{at}.{k}")
                };
                take_expressions(v, &path, out);
            }
        }
        _ => {}
    }
}

fn set_path(value: &mut toml::Value, field: &str, x: f64) {
    let mut slot = value;
    for segment in field.split('.') {
        slot = &mut slot[segment];
    }
    *slot = toml::Value::Float(x);
}

fn eval_default(
    expr: &str,
    defaults: &std::collections::HashMap<String, f64>,
) -> Result<f64, String> {
    let text = expr.trim();
    let text = text
        .strip_prefix('{')
        .and_then(|t| t.strip_suffix('}'))
        .unwrap_or(text);
    let parsed = crate::expression::Expression::parse_with(text, &|n| defaults.get(n).copied())
        .map_err(|e| e.to_string())?;
    if !parsed.variables().is_empty() {
        return Err(format!("`{text}` reads a voltage, current or time"));
    }
    Ok(parsed.evaluate(&[]))
}

impl Circuit {
    /// Places `instance` of a block from `library`: copies the block, and
    /// every block its variants place, into [`blocks`](Circuit::blocks),
    /// and adds the instance. The circuit then needs no library to solve.
    ///
    /// # Errors
    ///
    /// [`LibraryError::Unknown`] for a block the library doesn't have, here
    /// or anywhere inside.
    pub fn place(&mut self, library: &Library, instance: Instance) -> Result<(), LibraryError> {
        let mut todo = vec![instance.block.clone()];
        while let Some(name) = todo.pop() {
            if self.blocks.contains_key(&name) {
                continue;
            }
            let block = library
                .get(&name)
                .ok_or_else(|| LibraryError::Unknown(name.clone()))?;
            todo.extend(block.instances.iter().map(|i| i.block.clone()));
            for v in block.variants.values() {
                todo.extend(v.instances.iter().map(|i| i.block.clone()));
            }
            self.blocks.insert(name, block.clone());
        }
        self.instances.push(instance);
        Ok(())
    }
}
