//! Parts and modules from files: a [`Library`] of [`Block`]s.
//!
//! **The file format is experimental.** It is version `0.1`, and a later
//! sindr may change it without reading older files. Files say which version
//! they are, so one it doesn't read is an error, never a misreading.
//!
//! A part (a real component) and a module (a board of parts) are both a
//! block: pins are its ports, its models or levels of detail are variants,
//! and what an instance may set are its [`params`](Block::params). A file
//! describes one in TOML:
//!
//! ```toml
//! format = "0.1"
//!
//! [part]                    # or [module]
//! name = "R-0603"
//! pins = [{ name = "1", numbers = ["1"] }, { name = "2", numbers = ["2"] }]
//! footprint = "Resistor_SMD:R_0603_1608Metric"
//! ratings = { power = 0.1 }
//!
//! [params]
//! r = { default = 10e3, min = 1e-3, unit = "ohm" }
//!
//! [[body]]                  # or [variants.<name>] each with a body
//! type = "resistor"
//! id = "R"
//! nodes = ["1", "2"]
//! resistance = "{r}"        # read per instance when flattened
//! ```
//!
//! # The rules
//!
//! - Elements are written as in sindr's JSON. Any number field may be
//!   `"{expr}"`, an expression of the block's parameters: it becomes a
//!   [`Binding`], and the element holds the value at the defaults until an
//!   instance is flattened. A string that really starts with `{` is written
//!   `"{{…"`. Expressions inside arrays aren't read.
//! - An element key the element doesn't have is an error, as is an unknown
//!   key in the file's own tables, since both are usually typos. Keys
//!   starting with `x-` are for other tools and ignored, in any table but
//!   those whose keys are names (`params`, `nets`, `fields`).
//! - A pin is a name, or `{ name, numbers, type }`: the datasheet's
//!   numbers that carry it (a tab is a second number on its pin) and its
//!   electrical type ([`PinKind`](crate::design::PinKind)). The names are
//!   the block's ports. An instance in a module binds nets by position
//!   (`nodes = [...]`) or by pin name (`nets = { VIN = "vbus" }`). A
//!   pin left open is `"~"` (`GPIO1 = "~"`); by name, one of type
//!   `no_connect` may be left out.
//! - `limits` are absolute maximums on the part's pins, as an IC's
//!   datasheet writes them: `{ kind = "voltage", pins = ["VCC", "GND"], max
//!   = 32 }`, `{ kind = "current", pin = "OUT1", max = 0.04 }`, `{ kind =
//!   "power", max = 0.83 }`, each with `min`, `max` or both. They hold
//!   whatever variant is picked. A part's `thermal` heats every element in
//!   it as one junction.
//! - Parameter names are identifiers, not `pi` or `time`, and unique
//!   without regard to case. Defaults are finite and inside their range.
//!   No number in a file is `nan` or `inf`.
//! - Everything inside an instance is named under it (`X1.U1`), except
//!   the variant's `primary` element, which takes the instance's own id
//!   (`Q1` for the channel, `Q1.BD` for its body diode). `primary` in the
//!   header holds for every variant with an element of that id that doesn't
//!   name its own. If one variant names a primary, every variant must, but
//!   for a vendor model, whose elements the file doesn't know. A `[part]` that is one element in
//!   every variant has that element as its primary without saying so. The
//!   primary is the part, so `[parts.<its id>]` adds to the header's data,
//!   and the tighter of two ratings holds.
//! - A part's pin wins over the circuit's ground of the same name: `GND` in
//!   the body is the pin, whatever net an instance puts it on. `"0"` is
//!   the circuit's ground, whatever the circuit calls it, unless the part
//!   has a pin `0`.
//! - A variant may carry `provenance = { source = "fitted", verified =
//!   "golden", note = "…" }`: see [`Provenance`].
//! - A variant may be a vendor's SPICE model, by reference: `subckt = {
//!   file = "lm358.lib", name = "LM358", pins = ["OUT1", "IN1-", …] }`,
//!   with no body. `pins` gives the part pin of each model port in the
//!   model's port order (or as a table, `{ "1" = "OUT1", … }`), `"~"` for
//!   a port with no part pin. The file is never copied into the library:
//!   [`Library::with_models`] or [`Library::with_model_resolver`] finds it
//!   when an instance is placed, and a file that can't be found is an
//!   error only for an instance that picks that variant. Its provenance is
//!   `vendor` unless it says otherwise.
//!
//! Load files into a [`Library`], later ones replacing earlier ones of the
//! same name (a project's own parts over a shared set), then
//! [`Circuit::place`] an instance: the block, and any it places, are copied
//! into the circuit, which then stands on its own.

use std::collections::{BTreeMap, BTreeSet};
use std::path::{Path, PathBuf};
use std::sync::Arc;

use serde::Deserialize;

use crate::circuit::{Circuit, CircuitElement};
use crate::design::{
    check_params, Binding, Block, BlockParam, Instance, Limit, LimitKind, ModelRef, ModelSource,
    ParamValue, Part, PartBinding, Pin, Provenance, Ratings, Resolved, Scope, Variant,
};
use crate::import::ImportWarning;

/// The file format this sindr reads. It is experimental: while it is `0.x`,
/// only files of exactly this version load.
pub const FORMAT: &str = "0.1";

/// Blocks loaded from part and module files, by name.
#[derive(Clone, Default)]
pub struct Library {
    blocks: BTreeMap<String, Block>,
    models: Option<ModelResolver>,
}

/// Finds a vendor model file's text by the name a part file gives it.
type ModelResolver = Arc<dyn Fn(&str) -> Option<String> + Send + Sync>;

impl std::fmt::Debug for Library {
    fn fmt(&self, f: &mut std::fmt::Formatter<'_>) -> std::fmt::Result {
        f.debug_struct("Library")
            .field("blocks", &self.blocks)
            .field("models", &self.models.as_ref().map(|_| "resolver"))
            .finish()
    }
}

/// Why a file didn't load or an instance couldn't be placed.
#[derive(Debug, Clone, PartialEq, thiserror::Error)]
#[non_exhaustive]
pub enum LibraryError {
    /// The text isn't TOML, or doesn't have the file's shape.
    #[error("{0}")]
    Syntax(String),
    /// A format version this sindr doesn't read.
    #[error("format `{0}`: this sindr reads format {FORMAT}")]
    Format(String),
    /// The file's content doesn't make a block.
    #[error("`{name}`: {reason}")]
    Invalid {
        /// The part or module.
        name: String,
        /// Why.
        reason: String,
    },
    /// A file or directory couldn't be read.
    #[error("{path}: {message}")]
    Io {
        /// The path.
        path: PathBuf,
        /// The system's error.
        message: String,
    },
    /// A file in [`Library::load_dir`] didn't load.
    #[error("{path}: {error}")]
    File {
        /// The file.
        path: PathBuf,
        /// Why.
        error: Box<LibraryError>,
    },
    /// [`Circuit::place`] names a block the library doesn't have.
    #[error("no part or module named `{0}`")]
    Unknown(String),
    /// [`Circuit::place`] would copy a block over a different one of the
    /// same name already in the circuit.
    #[error("the circuit already has a different block named `{0}`")]
    Conflict(String),
    /// [`Circuit::place`] picks a vendor model variant whose model can't
    /// be found or read.
    #[error("`{name}` variant `{variant}`: {reason}")]
    Model {
        /// The part.
        name: String,
        /// The variant.
        variant: String,
        /// Why.
        reason: String,
    },
}

#[derive(Deserialize)]
struct File {
    /// Checked before the rest is read.
    #[serde(rename = "format")]
    _format: String,
    part: Option<Header>,
    module: Option<Header>,
    #[serde(default)]
    params: BTreeMap<String, BlockParam>,
    #[serde(default)]
    derived: BTreeMap<String, String>,
    #[serde(default)]
    body: Vec<toml::Value>,
    #[serde(default)]
    instances: Vec<InstanceFile>,
    #[serde(default)]
    parts: BTreeMap<String, toml::Value>,
    #[serde(default)]
    variants: BTreeMap<String, VariantFile>,
    #[serde(flatten)]
    extra: BTreeMap<String, toml::Value>,
}

/// A pin as a file writes it: a name, or a table with numbers and type.
#[derive(Deserialize)]
#[serde(untagged)]
enum PinFile {
    Name(String),
    Full(Pin),
}

impl PinFile {
    fn into_pin(self) -> Pin {
        match self {
            PinFile::Name(name) => Pin {
                name,
                ..Pin::default()
            },
            PinFile::Full(pin) => pin,
        }
    }
}

#[derive(Deserialize)]
struct Header {
    name: String,
    pins: Vec<PinFile>,
    #[serde(default)]
    description: Option<String>,
    #[serde(default)]
    default_variant: Option<String>,
    #[serde(default)]
    primary: Option<String>,
    #[serde(default)]
    symbol: Option<String>,
    #[serde(default)]
    footprint: Option<String>,
    #[serde(default)]
    datasheet: Option<String>,
    #[serde(default)]
    value: Option<String>,
    #[serde(default)]
    fields: BTreeMap<String, String>,
    #[serde(default)]
    ratings: Option<toml::Value>,
    #[serde(default)]
    thermal: Option<toml::Value>,
    #[serde(default)]
    limits: Vec<LimitFile>,
    #[serde(flatten)]
    extra: BTreeMap<String, toml::Value>,
}

/// A limit as a file writes it: `pins = ["VCC", "GND"]`, or `pin = "OUT1"`.
#[derive(Deserialize)]
#[serde(deny_unknown_fields)]
struct LimitFile {
    kind: LimitKind,
    #[serde(default)]
    pins: Vec<String>,
    #[serde(default)]
    pin: Option<String>,
    #[serde(default)]
    min: Option<f64>,
    #[serde(default)]
    max: Option<f64>,
}

#[derive(Deserialize)]
struct VariantFile {
    #[serde(default)]
    provenance: Option<Provenance>,
    #[serde(default)]
    subckt: Option<ModelRefFile>,
    #[serde(default)]
    primary: Option<String>,
    #[serde(default)]
    body: Vec<toml::Value>,
    #[serde(default)]
    instances: Vec<InstanceFile>,
    #[serde(default)]
    parts: BTreeMap<String, toml::Value>,
    #[serde(flatten)]
    extra: BTreeMap<String, toml::Value>,
}

/// `subckt = { file, name, pins }` on a variant.
#[derive(Deserialize)]
#[serde(deny_unknown_fields)]
struct ModelRefFile {
    file: String,
    name: String,
    pins: ModelPins,
}

/// A model's pin map: part pins in port order, or by port number.
#[derive(Deserialize)]
#[serde(untagged)]
enum ModelPins {
    List(Vec<String>),
    Table(BTreeMap<String, String>),
}

impl ModelRefFile {
    /// The reference, its pins checked against the part's `ports`.
    fn into_ref(self, ports: &[String]) -> Result<ModelRef, String> {
        let pins = match self.pins {
            ModelPins::List(pins) => pins,
            ModelPins::Table(table) => {
                let mut pins = vec![None; table.len()];
                for (port, pin) in table {
                    let slot = port
                        .parse::<usize>()
                        .ok()
                        .and_then(|n| n.checked_sub(1))
                        .and_then(|i| pins.get_mut(i))
                        .ok_or_else(|| {
                            format!("model port `{port}` isn't a number from 1 to the port count")
                        })?;
                    if slot.replace(pin).is_some() {
                        return Err(format!("model port `{port}` is given twice"));
                    }
                }
                pins.into_iter().flatten().collect()
            }
        };
        if let Some(pin) = pins
            .iter()
            .find(|p| *p != ModelRef::UNUSED && !ports.contains(p))
        {
            return Err(format!(
                "the model's pin map names `{pin}`, which isn't a pin"
            ));
        }
        Ok(ModelRef::new(self.file, self.name, pins))
    }
}

#[derive(Deserialize)]
#[serde(deny_unknown_fields)]
struct InstanceFile {
    id: String,
    block: String,
    #[serde(default)]
    nodes: Vec<String>,
    #[serde(default)]
    nets: BTreeMap<String, String>,
    #[serde(default)]
    variant: Option<String>,
    #[serde(default)]
    params: BTreeMap<String, toml::Value>,
    #[serde(default)]
    when: Option<String>,
}

/// A body read from a file: elements, with the fields that were
/// expressions as bindings.
#[derive(Default)]
struct Body {
    components: Vec<CircuitElement>,
    instances: Vec<Instance>,
    parts: BTreeMap<String, Part>,
    bindings: Vec<Binding>,
    provenance: Option<Provenance>,
    primary: Option<String>,
    when: BTreeMap<String, String>,
    model_ref: Option<ModelRef>,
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
    /// unknown format version, an unknown key (a typo), or content that
    /// doesn't make a block: an element that doesn't read, an expression
    /// naming no parameter or with no finite value, a bad parameter
    /// declaration, a default variant that isn't one.
    pub fn load_str(&mut self, text: &str) -> Result<String, LibraryError> {
        let syntax = |e: toml::de::Error| LibraryError::Syntax(e.to_string());
        let mut raw: toml::Value = toml::from_str(text).map_err(syntax)?;
        // First, as another version's file needn't have this one's shape.
        if let Some(theirs) = raw.get("format").and_then(toml::Value::as_str) {
            if theirs != FORMAT {
                return Err(LibraryError::Format(theirs.to_string()));
            }
        }
        // Straight from the text when it can be, so an error gives its line.
        let file: File = if drop_foreign_keys(&mut raw) {
            raw.clone().try_into().map_err(syntax)?
        } else {
            toml::from_str(text).map_err(syntax)?
        };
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
        if let Some(at) = non_finite(&raw, &mut Vec::new()) {
            return Err(invalid(format!("`{at}` isn't a finite number")));
        }
        // Names alone (`pins = ["A", "K"]`) are ports, not physical pins.
        let physical = header.pins.iter().any(|p| matches!(p, PinFile::Full(_)));
        let pins: Vec<Pin> = header.pins.into_iter().map(PinFile::into_pin).collect();
        let mut names = std::collections::HashSet::new();
        let mut numbers = std::collections::HashSet::new();
        for pin in &pins {
            if pin.name.is_empty() || !names.insert(pin.name.as_str()) {
                return Err(invalid(format!(
                    "pin `{}` is empty or named twice",
                    pin.name
                )));
            }
            if let Some(n) = pin.numbers.iter().find(|n| !numbers.insert(n.as_str())) {
                return Err(invalid(format!("pin number `{n}` is on two pins")));
            }
        }
        let ports: Vec<String> = pins.iter().map(|p| p.name.clone()).collect();
        let mut limits = Vec::new();
        for l in header.limits {
            let mut limit = match l.kind {
                LimitKind::Voltage => Limit::voltage("", "", 0.0),
                LimitKind::Current => Limit::current("", 0.0),
                _ => Limit::power(0.0),
            };
            limit.pins = l.pins.into_iter().chain(l.pin).collect();
            limit.min = l.min;
            limit.max = l.max;
            if let Some(reason) = limit.problem(&ports) {
                return Err(invalid(format!("a limit {reason}")));
            }
            limits.push(limit);
        }
        known_keys("the file", &file.extra).map_err(invalid)?;
        known_keys("[part]", &header.extra).map_err(invalid)?;

        let probe = Block {
            params: file.params.clone(),
            derived: file.derived.clone(),
            ..Block::default()
        };
        check_params(&name, &probe).map_err(|e| invalid(e.to_string()))?;
        let defaults = Scope::defaults(&probe).map_err(|e| invalid(format!("derived {e}")))?;

        let mut own =
            read_body(file.body, file.instances, file.parts, &defaults).map_err(invalid)?;
        own.primary = header.primary.clone();
        let mut variants = BTreeMap::new();
        for (vname, v) in file.variants {
            known_keys(&format!("variant `{vname}`"), &v.extra).map_err(invalid)?;
            let mut body = read_body(v.body, v.instances, v.parts, &defaults)
                .map_err(|e| invalid(format!("variant `{vname}`: {e}")))?;
            body.provenance = v.provenance;
            // The header's is every body's that doesn't name its own.
            body.primary = v.primary.or_else(|| {
                let has = |id: &String| body.components.iter().any(|c| c.id() == id);
                header.primary.clone().filter(has)
            });
            if let Some(m) = v.subckt {
                let at = |e: String| invalid(format!("variant `{vname}`: {e}"));
                if !(body.components.is_empty() && body.instances.is_empty()) {
                    return Err(at("has a `subckt`, so it has no body".into()));
                }
                body.model_ref = Some(m.into_ref(&ports).map_err(at)?);
                body.provenance
                    .get_or_insert_with(|| Provenance::new(ModelSource::Vendor));
            }
            variants.insert(vname, body);
        }

        // A block's own body is one of its variants. A file with only
        // [variants] makes its default (or first) the block's own, keeping
        // the file's top-level [parts], which are for every variant.
        // A vendor model is read when placed, so it can't be the own body.
        let mut base_variant = None;
        let mut default_variant = header.default_variant.clone();
        if own.components.is_empty() && own.instances.is_empty() {
            let native = |v: &String| variants.get(v).is_some_and(|b| b.model_ref.is_none());
            let pick = header
                .default_variant
                .clone()
                .filter(native)
                .or_else(|| variants.keys().find(|v| native(v)).cloned());
            if pick.is_none() && default_variant.is_none() {
                // Only vendor models: the first is what an instance gets.
                default_variant = variants.keys().next().cloned();
            }
            if let Some((vname, mut body)) = pick.and_then(|p| variants.remove_entry(&p)) {
                for (id, part) in std::mem::take(&mut own.parts) {
                    let scope = id.split('.').next().unwrap_or(&id);
                    let native = variants.values_mut().filter(|v| {
                        v.components.iter().any(|c| c.id() == id)
                            || v.instances.iter().any(|i| i.id == scope)
                    });
                    for parts in native
                        .map(|v| &mut v.parts)
                        .chain(std::iter::once(&mut body.parts))
                    {
                        parts
                            .entry(id.clone())
                            .and_modify(|given| given.fill(&part))
                            .or_insert_with(|| part.clone());
                    }
                }
                body.primary = body.primary.or(own.primary.take());
                own = body;
                base_variant = Some(vname);
            }
        }
        // A part that is one element in every variant, naming no primary,
        // has that element as its primary: `D1`, not `D1.D`.
        let one = |b: &Body| b.components.len() == 1 && b.instances.is_empty();
        if is_part
            && one(&own)
            && variants.values().all(one)
            && own.primary.is_none()
            && variants.values().all(|b| b.primary.is_none())
        {
            for body in std::iter::once(&mut own).chain(variants.values_mut()) {
                body.primary = Some(body.components[0].id().to_string());
            }
        }
        if let Some(d) = &header.default_variant {
            if Some(d) != base_variant.as_ref() && !variants.contains_key(d) {
                return Err(invalid(format!("default_variant `{d}` isn't a variant")));
            }
        }

        let mut part_bindings = Vec::new();
        let mut value = Some(header.name.clone());
        if let Some(v) = header.value {
            if is_expression(&v) {
                let x = defaults
                    .resolve(&v)
                    .map_err(|e| invalid(format!("value: {e}")))?;
                value = Some(match x {
                    Resolved::Number(x) => crate::design::si_text(x),
                    Resolved::Text(t) => t,
                });
                part_bindings.push(PartBinding::new("value", v));
            } else {
                value = Some(v);
            }
        }
        let thermal = header
            .thermal
            .map(read_checked)
            .transpose()
            .map_err(|e| invalid(format!("thermal {e}")))?;
        let ratings = match header.ratings {
            None => Ratings::default(),
            Some(mut table) => {
                let mut found = Vec::new();
                take_expressions(&mut table, &mut Vec::new(), &mut found)
                    .map_err(|e| invalid(format!("ratings: {e}")))?;
                for (field, expr) in found {
                    let x = defaults
                        .resolve(&expr)
                        .map_err(|e| invalid(format!("ratings.{}: {e}", field.join("."))))?;
                    set_path(&mut table, &field, x);
                    part_bindings.push(PartBinding::new(
                        format!("ratings.{}", field.join(".")),
                        expr,
                    ));
                }
                read_checked(table).map_err(|e| invalid(format!("ratings {e}")))?
            }
        };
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
            ports: ports.clone(),
            components: own.components,
            instances: own.instances,
            parts: own.parts,
            bindings: own.bindings,
            provenance: own.provenance,
            primary: own.primary,
            base_variant,
            default_variant,
            params: file.params,
            variants: variants
                .into_iter()
                .map(|(k, b)| {
                    (
                        k,
                        Variant {
                            ports: ports.clone(),
                            components: b.components,
                            instances: b.instances,
                            parts: b.parts,
                            bindings: b.bindings,
                            provenance: b.provenance,
                            primary: b.primary,
                            when: b.when,
                            model_ref: b.model_ref,
                        },
                    )
                })
                .collect(),
            derived: file.derived,
            when: own.when,
            part_bindings,
            part: Some(Part {
                value,
                symbol: header.symbol,
                footprint: header.footprint,
                fields,
                ratings,
                thermal,
                pins: if physical { pins } else { Vec::new() },
                limits,
                ..Part::default()
            }),
        };
        self.blocks.insert(name.clone(), block);
        Ok(name)
    }

    /// Loads every `.toml` file under `dir` (recursively, in path order,
    /// not following symlinked directories), and gives their names.
    ///
    /// # Errors
    ///
    /// [`LibraryError::Io`] for a directory or file that can't be read, and
    /// [`LibraryError::File`] naming the file for one that doesn't load.
    pub fn load_dir(&mut self, dir: impl AsRef<Path>) -> Result<Vec<String>, LibraryError> {
        let mut files = Vec::new();
        collect_toml(dir.as_ref(), &mut files)?;
        files.sort();
        let mut names = Vec::new();
        for path in files {
            let text = std::fs::read_to_string(&path).map_err(|e| LibraryError::Io {
                path: path.clone(),
                message: e.to_string(),
            })?;
            let name = self.load_str(&text).map_err(|error| LibraryError::File {
                path: path.clone(),
                error: Box::new(error),
            })?;
            names.push(name);
        }
        Ok(names)
    }

    /// Finds vendor model files (a variant's `subckt.file`) in `dir`. A
    /// name that is absolute or climbs out with `..` isn't looked for.
    pub fn with_models(self, dir: impl Into<PathBuf>) -> Self {
        let dir = dir.into();
        self.with_model_resolver(move |file| {
            let path = Path::new(file);
            let inside = path
                .components()
                .all(|c| matches!(c, std::path::Component::Normal(_)));
            if !inside {
                return None;
            }
            std::fs::read_to_string(dir.join(path)).ok()
        })
    }

    /// Finds vendor model files with `resolve`, which gives a file's text
    /// by the name a part file uses, or `None`: in the browser, from what
    /// the user uploaded.
    pub fn with_model_resolver(
        mut self,
        resolve: impl Fn(&str) -> Option<String> + Send + Sync + 'static,
    ) -> Self {
        self.models = Some(Arc::new(resolve));
        self
    }

    /// The block named `name`.
    pub fn get(&self, name: &str) -> Option<&Block> {
        self.blocks.get(name)
    }

    /// Every block's name.
    pub fn names(&self) -> impl Iterator<Item = &str> {
        self.blocks.keys().map(String::as_str)
    }

    /// Where `name`'s variant `variant` (its own body included) came
    /// from, when its file says.
    pub fn provenance(&self, name: &str, variant: &str) -> Option<&Provenance> {
        self.blocks.get(name)?.variant(variant)?.provenance
    }
}

/// The keys a file's nested tables may have, where an unknown one is an
/// error: the table's path (`*` for any key or list item) and its keys.
const NESTED_KEYS: [(&[&str], &[&str]); 6] = [
    (
        &["params", "*"],
        &["default", "choices", "min", "max", "fixed", "unit"],
    ),
    (&["pins", "*"], &["name", "numbers", "type"]),
    (&["limits", "*"], &["kind", "pins", "pin", "min", "max"]),
    (
        &["instances", "*"],
        &["id", "block", "nodes", "nets", "variant", "params", "when"],
    ),
    (&["subckt"], &["file", "name", "pins"]),
    (&["provenance"], &["source", "verified", "note"]),
];

/// Takes other tools' keys (`x-…`) out of `file`'s nested tables. `true`
/// when there were some.
fn drop_foreign_keys(file: &mut toml::Value) -> bool {
    fn clean(table: &mut toml::Value, path: &[&str], known: &[&str]) -> bool {
        let Some((step, rest)) = path.split_first() else {
            let Some(table) = table.as_table_mut() else {
                return false;
            };
            let before = table.len();
            table.retain(|k, _| known.contains(&k) || !k.starts_with("x-"));
            return table.len() < before;
        };
        let mut found = false;
        match table {
            toml::Value::Table(t) => {
                for (_, v) in t.iter_mut().filter(|(k, _)| *step == "*" || k == step) {
                    found |= clean(v, rest, known);
                }
            }
            toml::Value::Array(a) if *step == "*" => {
                for v in a {
                    found |= clean(v, rest, known);
                }
            }
            _ => {}
        }
        found
    }
    // Each place such a table can be: the file, its header, a variant, and
    // either's [parts].
    let places: [&[&str]; 6] = [
        &[],
        &["part"],
        &["module"],
        &["variants", "*"],
        &["parts", "*"],
        &["variants", "*", "parts", "*"],
    ];
    let mut found = false;
    for place in places {
        for (path, known) in NESTED_KEYS {
            found |= clean(file, &[place, path].concat(), known);
        }
    }
    found
}

fn known_keys(what: &str, extra: &BTreeMap<String, toml::Value>) -> Result<(), String> {
    match extra.keys().find(|k| !k.starts_with("x-")) {
        Some(key) => Err(format!("{what} has no key `{key}`")),
        None => Ok(()),
    }
}

fn collect_toml(dir: &Path, out: &mut Vec<PathBuf>) -> Result<(), LibraryError> {
    let io = |path: &Path, e: std::io::Error| LibraryError::Io {
        path: path.to_path_buf(),
        message: e.to_string(),
    };
    for entry in std::fs::read_dir(dir).map_err(|e| io(dir, e))? {
        let entry = entry.map_err(|e| io(dir, e))?;
        let path = entry.path();
        // Not following links keeps a link back up the tree from looping.
        let kind = entry.file_type().map_err(|e| io(&path, e))?;
        if kind.is_dir() {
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
    parts: BTreeMap<String, toml::Value>,
    defaults: &Scope,
) -> Result<Body, String> {
    let mut body = Body::default();
    for (id, part) in parts {
        let part = read_checked(part).map_err(|e| format!("[parts.{id}] {e}"))?;
        body.parts.insert(id, part);
    }
    for mut value in elements {
        let id = value
            .get("id")
            .and_then(toml::Value::as_str)
            .ok_or("an element without an `id`")?
            .to_string();
        let at = |e: String| format!("element `{id}`: {e}");
        // `when` belongs to the body, not the element.
        if let Some(when) = value.as_table_mut().and_then(|t| t.remove("when")) {
            let when = when
                .as_str()
                .ok_or_else(|| at("`when` is an expression in quotes".into()))?;
            defaults
                .resolve(when)
                .map_err(|e| at(format!("when: {e}")))?;
            body.when.insert(id.clone(), when.to_string());
        }
        let mut found = Vec::new();
        take_expressions(&mut value, &mut Vec::new(), &mut found).map_err(at)?;
        for (field, expr) in found {
            let at_defaults = defaults
                .resolve(&expr)
                .map_err(|e| at(format!("`{}`: {e}", field.join("."))))?;
            set_path(&mut value, &field, at_defaults);
            body.bindings
                .push(Binding::new(id.clone(), field.join("."), expr));
        }
        let written = value.clone();
        let element: CircuitElement = value
            .try_into()
            .map_err(|e: toml::de::Error| at(e.message().to_string()))?;
        let back = serde_json::to_value(&element).map_err(|e| at(e.to_string()))?;
        unknown_field(&written, &back, &mut Vec::new()).map_err(at)?;
        body.components.push(element);
    }
    for i in instances {
        if let Some(when) = &i.when {
            defaults
                .resolve(when)
                .map_err(|e| format!("instance `{}` when: {e}", i.id))?;
            body.when.insert(i.id.clone(), when.clone());
        }
        let mut instance = Instance::new(i.id, i.block, i.nodes);
        instance.nets = i.nets;
        instance.variant = i.variant;
        for (k, v) in i.params {
            let given = match v {
                toml::Value::Float(x) => ParamValue::Number(x),
                toml::Value::Boolean(b) => ParamValue::Bool(b),
                toml::Value::Integer(x) => ParamValue::Number(x as f64),
                toml::Value::String(s) => ParamValue::Expr(s),
                other => {
                    return Err(format!(
                        "instance `{}` parameter `{k}` is a {}, not a number or an expression",
                        instance.id,
                        other.type_str()
                    ))
                }
            };
            instance.params.insert(k, given);
        }
        body.instances.push(instance);
    }
    Ok(body)
}

/// `value` read as a `T`, where a key it doesn't know is an error.
fn read_checked<T>(value: toml::Value) -> Result<T, String>
where
    T: serde::de::DeserializeOwned + serde::Serialize,
{
    let written = value.clone();
    let read: T = value
        .try_into()
        .map_err(|e: toml::de::Error| format!("doesn't read: {}", e.message()))?;
    let back = serde_json::to_value(&read).map_err(|e| e.to_string())?;
    unknown_field(&written, &back, &mut Vec::new())?;
    Ok(read)
}

/// The first number in `value` that isn't finite, by its path: no part
/// value is `nan` or `inf`, and JSON can't carry one.
fn non_finite(value: &toml::Value, at: &mut Vec<String>) -> Option<String> {
    let mut inside = |key: String, v: &toml::Value| {
        at.push(key);
        let found = non_finite(v, at);
        at.pop();
        found
    };
    match value {
        toml::Value::Float(x) if !x.is_finite() => Some(at.join(".")),
        toml::Value::Table(t) => t.iter().find_map(|(k, v)| inside(k.clone(), v)),
        toml::Value::Array(a) => a
            .iter()
            .enumerate()
            .find_map(|(i, v)| inside(i.to_string(), v)),
        _ => None,
    }
}

/// A key written under an element that its read-back form doesn't have:
/// a field the element doesn't know.
fn unknown_field(
    written: &toml::Value,
    back: &serde_json::Value,
    at: &mut Vec<String>,
) -> Result<(), String> {
    let toml::Value::Table(table) = written else {
        return Ok(());
    };
    for (k, v) in table {
        if k.starts_with("x-") {
            continue;
        }
        at.push(k.clone());
        match back.get(k) {
            Some(inner) => unknown_field(v, inner, at)?,
            None => return Err(format!("has no field `{}`", at.join("."))),
        }
        at.pop();
    }
    Ok(())
}

fn is_expression(s: &str) -> bool {
    let s = s.trim();
    s.starts_with('{') && !s.starts_with("{{") && s.ends_with('}')
}

/// Moves every `"{…}"` string under `value` into `out` as (field path,
/// expression), and unescapes `"{{…"` to `"{…"`.
fn take_expressions(
    value: &mut toml::Value,
    at: &mut Vec<String>,
    out: &mut Vec<(Vec<String>, String)>,
) -> Result<(), String> {
    match value {
        toml::Value::String(s) if is_expression(s) => {
            if at.iter().any(|k| k.contains('.')) {
                return Err(format!(
                    "`{}` can't hold an expression: its key has a `.`",
                    at.join(".")
                ));
            }
            out.push((at.clone(), s.clone()));
        }
        toml::Value::String(s) if s.trim_start().starts_with("{{") => {
            *s = s.replacen("{{", "{", 1);
        }
        toml::Value::Table(table) => {
            for (k, v) in table.iter_mut() {
                at.push(k.clone());
                take_expressions(v, at, out)?;
                at.pop();
            }
        }
        toml::Value::Array(items)
            if items
                .iter()
                .any(|v| matches!(v, toml::Value::String(s) if is_expression(s))) =>
        {
            return Err(format!(
                "`{}` holds an expression in a list, which isn't read",
                at.join(".")
            ));
        }
        _ => {}
    }
    Ok(())
}

fn set_path(value: &mut toml::Value, field: &[String], x: Resolved) {
    let mut slot = Some(value);
    for segment in field {
        slot = slot.and_then(|v| v.get_mut(segment.as_str()));
    }
    if let Some(slot) = slot {
        *slot = match x {
            Resolved::Number(x) => toml::Value::Float(x),
            Resolved::Text(t) => toml::Value::String(t),
        };
    }
}

impl Circuit {
    /// Places `instance` of a block from `library`: copies the block, and
    /// every block its variants place, into [`blocks`](Circuit::blocks),
    /// and adds the instance. The circuit then needs no library to solve.
    /// A block the circuit already has, the same as the library's, is kept.
    ///
    /// It reads the vendor models of the variants the instance, and every
    /// instance inside it, picks; another variant's model is read when an
    /// instance picks it. Switch a placed instance to a vendor variant by
    /// placing it again: set its [`variant`](Instance::variant) by hand to one
    /// not read yet, and flattening it is
    /// [`DesignError::ModelNotLoaded`](crate::DesignError::ModelNotLoaded).
    /// Returns what was left out of the models it read:
    /// lines sindr doesn't take, and elements outside any `.subckt`. A model
    /// with a warning may not behave as its vendor means it to. A model's
    /// `.global` nets become the circuit's.
    ///
    /// # Errors
    ///
    /// [`LibraryError::Unknown`] for a block the library doesn't have, here
    /// or anywhere inside, and [`LibraryError::Conflict`] for one the
    /// circuit already has with different content, and
    /// [`LibraryError::Model`] for a picked vendor model that can't be read,
    /// or a `.global` net, this model's or one the circuit has, that another
    /// block has as a net of its own. The circuit is then left as it was.
    pub fn place(
        &mut self,
        library: &Library,
        instance: Instance,
    ) -> Result<Vec<ImportWarning>, LibraryError> {
        // Every block it can reach, whole, since a variant not picked now
        // can be picked later.
        let mut needed: BTreeMap<String, Block> = BTreeMap::new();
        let mut todo = vec![instance.block.clone()];
        while let Some(name) = todo.pop() {
            if needed.contains_key(&name) {
                continue;
            }
            let block = library
                .get(&name)
                .ok_or_else(|| LibraryError::Unknown(name.clone()))?
                .clone();
            todo.extend(block.instances.iter().map(|i| i.block.clone()));
            for v in block.variants.values() {
                todo.extend(v.instances.iter().map(|i| i.block.clone()));
            }
            needed.insert(name, block);
        }
        // The variants its instance tree picks: only their vendor models
        // are read, and one that can't be is an error wherever it sits.
        let mut picks: BTreeSet<(String, String)> = BTreeSet::new();
        let mut stack = vec![instance.clone()];
        while let Some(i) = stack.pop() {
            // A model's own `.subckt` blocks aren't in the library.
            let Some(block) = needed.get(&i.block) else {
                continue;
            };
            let vname = block.picked_variant(&i).to_string();
            if !picks.insert((i.block.clone(), vname.clone())) {
                continue;
            }
            // A named variant replaces the block's own body.
            match block.variants.get(&vname) {
                Some(v) => stack.extend(v.instances.iter().cloned()),
                None => stack.extend(block.instances.iter().cloned()),
            }
        }
        let top_variant = needed[&instance.block]
            .picked_variant(&instance)
            .to_string();
        let mut models: BTreeMap<String, Block> = BTreeMap::new();
        let mut globals: Vec<ModelGlobal> = Vec::new();
        let mut warnings = Vec::new();
        for (name, vname) in &picks {
            let Some(v) = needed.get_mut(name).and_then(|b| b.variants.get_mut(vname)) else {
                continue;
            };
            let Some(m) = v
                .model_ref
                .clone()
                .filter(|_| v.components.is_empty() && v.instances.is_empty())
            else {
                continue;
            };
            match self.read_model(library, name, vname, &m, &v.ports) {
                Ok(read) => {
                    v.components = read.components;
                    v.instances = read.instances;
                    models.extend(read.blocks);
                    globals.extend(read.globals.into_iter().map(|net| ModelGlobal {
                        block: name.to_string(),
                        variant: vname.to_string(),
                        net,
                    }));
                    warnings.extend(read.warnings.into_iter().map(|w| ImportWarning {
                        component: instance.id.clone(),
                        message: format!("`{name}` variant `{vname}`: {w}"),
                    }));
                }
                Err(reason) => {
                    // Read when an earlier instance was placed is as good
                    // as read now.
                    let loaded = self
                        .blocks
                        .get(name)
                        .and_then(|b| b.variants.get(vname))
                        .is_some_and(|v| !(v.components.is_empty() && v.instances.is_empty()));
                    if !loaded {
                        return Err(LibraryError::Model {
                            name: name.clone(),
                            variant: vname.clone(),
                            reason,
                        });
                    }
                }
            }
        }
        let mut placed: BTreeMap<String, Block> = BTreeMap::new();
        for (name, mut block) in needed.into_iter().chain(models) {
            if let Some(existing) = self.blocks.get(&name) {
                // A vendor model may have been found for one and not the
                // other: that is the same part, with the model read.
                let mut merged = existing.clone();
                take_models(&mut merged, &block);
                take_models(&mut block, existing);
                if merged != block {
                    return Err(LibraryError::Conflict(name));
                }
            }
            placed.insert(name, block);
        }
        // The circuit's own globals, against the blocks this adds: those it
        // has were checked when they came, and a model read into one renames
        // its own nets away from them.
        for net in &self.globals {
            let old = ModelGlobal {
                block: String::new(),
                variant: String::new(),
                net: net.clone(),
            };
            let fresh = placed.iter().filter(|(n, _)| !self.blocks.contains_key(*n));
            for (name, block) in fresh {
                if old.joins(name, block, &globals) {
                    return Err(LibraryError::Model {
                        name: instance.block.clone(),
                        variant: top_variant.clone(),
                        reason: format!(
                            "the circuit's `.global {net}` would join the net `{net}` inside `{name}`"
                        ),
                    });
                }
            }
        }
        globals.retain(|g| !self.globals.contains(&g.net));
        let kept = self.blocks.iter().filter(|(n, _)| !placed.contains_key(*n));
        for (name, block) in kept.chain(&placed) {
            if let Some(g) = globals.iter().find(|g| g.joins(name, block, &globals)) {
                return Err(LibraryError::Model {
                    name: g.block.clone(),
                    variant: g.variant.clone(),
                    reason: format!(
                        "its `.global {}` would join the net `{}` inside `{name}`",
                        g.net, g.net
                    ),
                });
            }
        }
        self.blocks.extend(placed);
        for g in globals {
            if !self.globals.contains(&g.net) {
                self.globals.push(g.net);
            }
        }
        self.instances.push(instance);
        Ok(warnings)
    }

    /// Reads variant `variant` of `block`'s vendor model `m` into a body
    /// for this circuit: the model's top `.subckt` inlined with its ports
    /// renamed to the part's pins, and the `.subckt`s it places as blocks
    /// named `<block>:<variant>:<name>`.
    #[cfg(feature = "spice")]
    fn read_model(
        &self,
        library: &Library,
        block: &str,
        variant: &str,
        m: &ModelRef,
        pins: &[String],
    ) -> Result<ReadModel, String> {
        use crate::design::SHARED_NET;
        use crate::element::Resistor;
        use crate::import::subckt::{bind_blocks, for_each_net, free_name, parse_model};
        use std::collections::BTreeSet;

        let text = library
            .models
            .as_ref()
            .and_then(|resolve| resolve(&m.file))
            .ok_or_else(|| format!("model file `{}` isn't found", m.file))?;
        let model = parse_model(&text, &m.name, m.pins.len(), block)
            .map_err(|e| format!("model file `{}` {e}", m.file))?;
        let mut warnings = model.warnings;
        if model.outside > 0 {
            warnings.push(format!(
                "{} element{} outside any .subckt ignored",
                model.outside,
                if model.outside == 1 { "" } else { "s" }
            ));
        }
        let prefix = format!("{block}:{variant}:");
        let mut blocks: BTreeMap<String, Block> = model
            .blocks
            .into_iter()
            .map(|(name, mut b)| {
                for i in &mut b.instances {
                    i.block = format!("{prefix}{}", i.block);
                }
                (format!("{prefix}{name}"), b)
            })
            .collect();
        let mut circuit_globals = self.globals.clone();
        circuit_globals.extend(model.globals.iter().cloned());
        bind_blocks(
            &mut blocks,
            &model.ground,
            &model.globals,
            &self.ground_node,
            &circuit_globals,
        );
        let mut top = blocks
            .remove(&format!("{prefix}{}", model.chosen))
            .ok_or_else(|| format!("model file `{}` lost its .subckt", m.file))?;

        // Ports become the part's pins; any other net named like a pin
        // gets a name of its own, so it doesn't join that pin.
        let mut map: BTreeMap<String, String> = BTreeMap::new();
        let mut unused = Vec::new();
        for (port, pin) in top.ports.iter().zip(&m.pins) {
            if pin == ModelRef::UNUSED {
                unused.push(port.clone());
            } else {
                map.insert(port.clone(), pin.clone());
            }
        }
        let mut used = BTreeSet::new();
        for_each_net(&mut top, |n| {
            used.insert(n.clone());
        });
        let shared = |c: &str| c == self.ground_node || circuit_globals.iter().any(|g| g == c);
        let reserved = |c: &str| pins.iter().any(|p| p == c) || shared(c);
        for net in used.clone() {
            if !map.contains_key(&net) && pins.contains(&net) {
                // Ground or a global, not a net of the model's own: still
                // that net, though the part has a pin of the name.
                let to = if shared(&net) {
                    format!("{SHARED_NET}{net}")
                } else {
                    free_name(&net, |c| used.contains(c) || reserved(c))
                };
                used.insert(to.clone());
                map.insert(net, to);
            }
        }
        for_each_net(&mut top, |n| {
            if let Some(to) = map.get(n.as_str()) {
                *n = to.clone();
            }
        });

        // A port with no part pin leaks to ground, as an open IC pin does.
        let mut components = top.components;
        let ground = if pins.contains(&self.ground_node) {
            format!("{SHARED_NET}{}", self.ground_node)
        } else {
            self.ground_node.clone()
        };
        for port in unused {
            let net = map.get(&port).cloned().unwrap_or(port);
            let taken = |id: &str| components.iter().any(|c| c.id() == id);
            let mut id = format!("R_{net}_leak");
            let mut k = 2;
            while taken(&id) {
                id = format!("R_{net}_leak{k}");
                k += 1;
            }
            components.push(CircuitElement::Resistor(Resistor {
                id,
                nodes: [net.into(), ground.clone().into()],
                resistance: crate::import::HIGH_IMPEDANCE_OHMS,
            }));
        }
        Ok(ReadModel {
            components,
            instances: top.instances,
            blocks,
            globals: model.globals,
            warnings,
        })
    }

    #[cfg(not(feature = "spice"))]
    fn read_model(
        &self,
        _: &Library,
        _: &str,
        _: &str,
        _: &ModelRef,
        _: &[String],
    ) -> Result<ReadModel, String> {
        Err("reading a vendor model needs sindr's `spice` feature".into())
    }
}

/// Gives each vendor model `block` has only by reference the body `from`
/// read for the same reference.
fn take_models(block: &mut Block, from: &Block) {
    for (name, v) in &mut block.variants {
        let Some(read) = from.variants.get(name) else {
            continue;
        };
        let unread = v.components.is_empty() && v.instances.is_empty();
        if unread && v.model_ref.is_some() && v.model_ref == read.model_ref {
            v.components.clone_from(&read.components);
            v.instances.clone_from(&read.instances);
        }
    }
}

/// A vendor model read for one circuit: [`Circuit::read_model`].
struct ReadModel {
    components: Vec<CircuitElement>,
    instances: Vec<Instance>,
    blocks: BTreeMap<String, Block>,
    globals: Vec<String>,
    /// What was left out of it.
    warnings: Vec<String>,
}

/// A net the vendor model of `block`'s `variant` declares `.global`.
struct ModelGlobal {
    block: String,
    variant: String,
    net: String,
}

impl ModelGlobal {
    /// Whether this net, made the circuit's, would join one that block
    /// `name` has as its own. A model that declares it too (in `all`) means
    /// the shared one, and a part's pin of the name stays its pin.
    fn joins(&self, name: &str, block: &Block, all: &[ModelGlobal]) -> bool {
        let declared = |scope: &str| {
            all.iter()
                .filter(|g| g.net == self.net)
                .any(|g| scope.starts_with(&format!("{}:{}:", g.block, g.variant)))
        };
        if block.part.is_some() && block.ports.contains(&self.net) {
            return false;
        }
        let uses = |components: &[CircuitElement], instances: &[Instance]| {
            components
                .iter()
                .any(|c| c.nodes().iter().any(|n| **n == *self.net))
                || instances.iter().any(|i| {
                    i.nodes
                        .iter()
                        .chain(i.nets.values())
                        .any(|n| *n == self.net)
                })
        };
        (uses(&block.components, &block.instances) && !declared(name))
            || block.variants.iter().any(|(vname, v)| {
                uses(&v.components, &v.instances) && !declared(&format!("{name}:{vname}:"))
            })
    }
}
