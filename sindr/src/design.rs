//! Design hierarchy and part data: [`Block`], [`Instance`], [`Part`], and
//! [`Circuit::flatten`].
//!
//! A [`Block`] is a reusable definition, what `.subckt` is in SPICE. An
//! [`Instance`] places a block and binds its ports to the caller's nets,
//! what an `X` line is. Inside a block a net name is a port, ground
//! ([`Circuit::ground_node`]), a global ([`Circuit::globals`]), or local to
//! each instance.
//!
//! Flattening names things the way the SPICE parser always has: elements
//! and local nets get the instance path joined with `.` (`x1.x2.r1`,
//! `x1.mid`), ports become the caller's net, and ground and globals are
//! never prefixed. A port named like ground or a global is that net, as in
//! SPICE, unless the block is a part ([`Block::part`]): a part's `GND` pin
//! is the pin, whatever the circuit calls its ground.
//!
//! ```
//! use sindr::{Block, Circuit, CircuitElement, Instance};
//! use sindr::element::{Resistor, VoltageSource};
//!
//! let divider = Block {
//!     ports: vec!["top".into(), "out".into()],
//!     components: vec![
//!         CircuitElement::Resistor(Resistor { id: "R1".into(), nodes: ["top".into(), "out".into()], resistance: 1e3 }),
//!         CircuitElement::Resistor(Resistor { id: "R2".into(), nodes: ["out".into(), "0".into()], resistance: 1e3 }),
//!     ],
//!     ..Block::default()
//! };
//! let mut circuit = Circuit::new(
//!     "0",
//!     vec![CircuitElement::VoltageSource(VoltageSource { id: "V1".into(), nodes: ["in".into(), "0".into()], voltage: 10.0, waveform: None })],
//! );
//! circuit.blocks.insert("divider".into(), divider);
//! circuit.instances.push(Instance::new("X1", "divider", ["in", "mid"]));
//!
//! let flat = circuit.flatten().unwrap();
//! assert!(flat.is_flat());
//! assert_eq!(flat.components[1].id(), "X1.R1");
//! assert_eq!(flat.components[2].nodes(), ["mid", "0"]);
//! ```
//!
//! ## Variants
//!
//! A block can hold several implementations of the same ports: an ideal
//! regulator and the real circuit, say. Its own body is one, named by
//! [`Block::base_variant`]; [`Block::variants`] holds the others. An
//! instance picks one with [`Instance::variant`], and otherwise gets
//! [`Block::default_variant`]. Flattening expands the picked body under the
//! same instance path, so `x1.out` reads back the same whatever was picked.
//!
//! ```
//! use sindr::{Block, Circuit, CircuitElement, Instance, Variant};
//! use sindr::element::{Resistor, VoltageSource};
//!
//! let r = |id: &str, a: &str, b: &str, ohms: f64| {
//!     CircuitElement::Resistor(Resistor { id: id.into(), nodes: [a.into(), b.into()], resistance: ohms })
//! };
//! let mut load = Block {
//!     ports: vec!["a".into()],
//!     components: vec![r("R1", "a", "0", 1e3)],
//!     base_variant: Some("ideal".into()),
//!     ..Block::default()
//! };
//! load.variants.insert("detailed".into(), Variant {
//!     ports: vec!["a".into()],
//!     components: vec![r("Rs", "a", "mid", 10.0), r("R1", "mid", "0", 990.0)],
//!     ..Variant::default()
//! });
//!
//! let mut circuit = Circuit::new("0", vec![]);
//! circuit.blocks.insert("load".into(), load);
//! circuit.instances.push(Instance::new("X1", "load", ["in"]).with_variant("detailed"));
//! assert_eq!(circuit.flatten().unwrap().components[0].id(), "X1.Rs");
//! ```
//!

use std::borrow::Cow;
use std::collections::{BTreeMap, HashMap, HashSet};

use crate::circuit::{Circuit, CircuitElement};
use crate::element::DigitalPin;

/// Separator between instance-path segments in flattened names.
pub const PATH_SEPARATOR: char = '.';

/// Before the name of ground or a global in a part's body, where the plain
/// name is one of the part's pins: `::GND` is the circuit's ground.
pub(crate) const SHARED_NET: &str = "::";

/// What an [`Instance`] binds a pin to that is left open: a net of its own,
/// tied to ground through a pin's leakage (1 GΩ) when the part uses it. In
/// [`Instance::nodes`] it is this only for a part ([`Block::part`]).
pub const OPEN_PIN: &str = "~";

/// An open pin's leakage to ground (S), 1 GΩ: far above a circuit's own
/// resistances, and far below the 1 TΩ a capacitor is at DC, so an open pin
/// behind one sits at ground.
const OPEN_PIN_LEAKAGE: f64 = 1e-9;

/// A reusable block definition: what `.subckt` is in SPICE.
///
/// Set the fields you need and fill the rest with `..Default::default()`,
/// so a field added in a later release doesn't break the literal.
#[cfg_attr(feature = "serde", derive(serde::Serialize, serde::Deserialize))]
#[cfg_attr(feature = "schemars", derive(schemars::JsonSchema))]
#[derive(Debug, Clone, Default, PartialEq)]
pub struct Block {
    /// Port nets, in the order [`Instance::nodes`] binds them.
    pub ports: Vec<String>,
    /// Components inside the block, named in the block's own scope.
    #[cfg_attr(feature = "serde", serde(default))]
    pub components: Vec<CircuitElement>,
    /// Instances of other blocks placed inside this one.
    #[cfg_attr(
        feature = "serde",
        serde(default, skip_serializing_if = "Vec::is_empty")
    )]
    pub instances: Vec<Instance>,
    /// Part data for the block's components and instances, keyed by id.
    #[cfg_attr(
        feature = "serde",
        serde(default, skip_serializing_if = "BTreeMap::is_empty")
    )]
    pub parts: BTreeMap<String, Part>,
    /// Name of the block's own body among its variants. `None` calls it
    /// [`BASE_VARIANT`].
    #[cfg_attr(
        feature = "serde",
        serde(default, skip_serializing_if = "Option::is_none")
    )]
    pub base_variant: Option<String>,
    /// Other implementations of the same ports, by name: an ideal model, a
    /// behavioural one, the real circuit.
    #[cfg_attr(
        feature = "serde",
        serde(default, skip_serializing_if = "BTreeMap::is_empty")
    )]
    pub variants: BTreeMap<String, Variant>,
    /// The variant an instance gets when it names none. `None` is the
    /// block's own body.
    #[cfg_attr(
        feature = "serde",
        serde(default, skip_serializing_if = "Option::is_none")
    )]
    pub default_variant: Option<String>,
    /// What an instance may set, by name: each with a default, and
    /// optionally a range or [`fixed`](BlockParam::fixed). Names are compared
    /// without case.
    #[cfg_attr(
        feature = "serde",
        serde(default, skip_serializing_if = "BTreeMap::is_empty")
    )]
    pub params: BTreeMap<String, BlockParam>,
    /// Element fields of the block's own body set from its parameters when
    /// an instance is flattened. A variant has its own.
    #[cfg_attr(
        feature = "serde",
        serde(default, skip_serializing_if = "Vec::is_empty")
    )]
    pub bindings: Vec<Binding>,
    /// The block's own part data, when the block is a part: what a BOM
    /// lists and what [`check_ratings`](crate::check_ratings) checks. It is
    /// keyed by the instance's path when flattened, and a part whose picked
    /// body is a single element takes the instance's path as that element's
    /// id, so `D1` stays `D1`.
    #[cfg_attr(
        feature = "serde",
        serde(default, skip_serializing_if = "Option::is_none")
    )]
    pub part: Option<Part>,
    /// Where the block's own body came from, as a variant.
    #[cfg_attr(
        feature = "serde",
        serde(default, skip_serializing_if = "Option::is_none")
    )]
    pub provenance: Option<Provenance>,
    /// The element of the block's own body that takes the instance's own
    /// id when flattened (`D1`, not `D1.D`); everything else is named under
    /// it. When any variant has a primary, every variant must.
    #[cfg_attr(
        feature = "serde",
        serde(default, skip_serializing_if = "Option::is_none")
    )]
    pub primary: Option<String>,
    /// Values worked out from the parameters, by name, for bindings to
    /// use (`r_bottom = "{r_top / (vout / 1.25 - 1)}"`). They may use one
    /// another; an instance can't set them.
    #[cfg_attr(
        feature = "serde",
        serde(default, skip_serializing_if = "BTreeMap::is_empty")
    )]
    pub derived: BTreeMap<String, String>,
    /// Elements and instances of the block's own body that are there only
    /// when an expression of the parameters isn't zero, by id: a jumper, a
    /// part fitted or not. A variant has its own.
    #[cfg_attr(
        feature = "serde",
        serde(default, skip_serializing_if = "BTreeMap::is_empty")
    )]
    pub when: BTreeMap<String, String>,
    /// Fields of the block's [`part`](Self::part) set from its parameters
    /// per instance: `value` (a number becomes text, `"4.7k"`), `fields.x`,
    /// or a rating (`ratings.voltage`).
    #[cfg_attr(
        feature = "serde",
        serde(default, skip_serializing_if = "Vec::is_empty")
    )]
    pub part_bindings: Vec<PartBinding>,
}

/// A field of a block's part data set from its parameters per instance:
/// [`Block::part_bindings`].
#[cfg_attr(feature = "serde", derive(serde::Serialize, serde::Deserialize))]
#[cfg_attr(feature = "schemars", derive(schemars::JsonSchema))]
#[derive(Debug, Clone, PartialEq, Eq)]
#[non_exhaustive]
pub struct PartBinding {
    /// The field, as in the part's JSON (`value`, `ratings.voltage`).
    pub field: String,
    /// The value: an expression of the block's parameters.
    pub expr: String,
}

impl PartBinding {
    /// The part's `field` set to `expr`.
    pub fn new(field: impl Into<String>, expr: impl Into<String>) -> Self {
        Self {
            field: field.into(),
            expr: expr.into(),
        }
    }
}

/// What [`Block::base_variant`] is when it isn't set.
pub const BASE_VARIANT: &str = "base";

impl Block {
    /// The name of the block's own body among its variants.
    pub fn base_variant_name(&self) -> &str {
        self.base_variant.as_deref().unwrap_or(BASE_VARIANT)
    }

    /// The ports and body of variant `name`, the block's own body included,
    /// or `None` when it has no variant by that name.
    pub fn variant(&self, name: &str) -> Option<VariantRef<'_>> {
        if name == self.base_variant_name() {
            return Some(VariantRef {
                ports: &self.ports,
                components: &self.components,
                instances: &self.instances,
                parts: &self.parts,
                bindings: &self.bindings,
                provenance: self.provenance.as_ref(),
                primary: self.primary.as_deref(),
                when: &self.when,
                model_ref: None,
            });
        }
        self.variants.get(name).map(|v| VariantRef {
            ports: &v.ports,
            components: &v.components,
            instances: &v.instances,
            parts: &v.parts,
            bindings: &v.bindings,
            provenance: v.provenance.as_ref(),
            primary: v.primary.as_deref(),
            when: &v.when,
            model_ref: v.model_ref.as_ref(),
        })
    }

    /// Whether the block is a part whose pin `port` isn't connected inside.
    fn is_no_connect(&self, port: &str) -> bool {
        self.part.as_ref().is_some_and(|part| {
            part.pins
                .iter()
                .any(|p| p.name == port && p.kind == PinKind::NoConnect)
        })
    }

    /// The name of the variant `instance` picks: its own choice, else the
    /// block's default, else the block's own body. Not checked to exist.
    pub fn picked_variant<'a>(&'a self, instance: &'a Instance) -> &'a str {
        instance
            .variant
            .as_deref()
            .or(self.default_variant.as_deref())
            .unwrap_or_else(|| self.base_variant_name())
    }
}

/// Another implementation of a [`Block`]'s ports, in [`Block::variants`].
///
/// Set the fields you need and fill the rest with `..Default::default()`,
/// so a field added in a later release doesn't break the literal.
#[cfg_attr(feature = "serde", derive(serde::Serialize, serde::Deserialize))]
#[cfg_attr(feature = "schemars", derive(schemars::JsonSchema))]
#[derive(Debug, Clone, Default, PartialEq)]
pub struct Variant {
    /// Port nets: the block's [`ports`](Block::ports), same names in the same
    /// order. Anything else is [`DesignError::VariantPorts`].
    pub ports: Vec<String>,
    /// Components, named in the block's scope.
    #[cfg_attr(feature = "serde", serde(default))]
    pub components: Vec<CircuitElement>,
    /// Instances of other blocks placed inside this variant.
    #[cfg_attr(
        feature = "serde",
        serde(default, skip_serializing_if = "Vec::is_empty")
    )]
    pub instances: Vec<Instance>,
    /// Part data for the variant's components and instances, keyed by id.
    #[cfg_attr(
        feature = "serde",
        serde(default, skip_serializing_if = "BTreeMap::is_empty")
    )]
    pub parts: BTreeMap<String, Part>,
    /// Element fields set from the block's parameters, as
    /// [`Block::bindings`].
    #[cfg_attr(
        feature = "serde",
        serde(default, skip_serializing_if = "Vec::is_empty")
    )]
    pub bindings: Vec<Binding>,
    /// Where this variant's model came from.
    #[cfg_attr(
        feature = "serde",
        serde(default, skip_serializing_if = "Option::is_none")
    )]
    pub provenance: Option<Provenance>,
    /// The element that takes the instance's own id, as
    /// [`Block::primary`].
    #[cfg_attr(
        feature = "serde",
        serde(default, skip_serializing_if = "Option::is_none")
    )]
    pub primary: Option<String>,
    /// Elements and instances present only when an expression isn't zero,
    /// as [`Block::when`].
    #[cfg_attr(
        feature = "serde",
        serde(default, skip_serializing_if = "BTreeMap::is_empty")
    )]
    pub when: BTreeMap<String, String>,
    /// The vendor model this variant is, by reference. Until
    /// [`Circuit::place`](crate::Circuit::place) reads the model into the
    /// body, picking the variant is [`DesignError::ModelNotLoaded`].
    #[cfg_attr(
        feature = "serde",
        serde(default, skip_serializing_if = "Option::is_none")
    )]
    pub model_ref: Option<ModelRef>,
}

/// A vendor's SPICE model of a part, by reference: [`Variant::model_ref`].
/// The file itself is never part of the block; a library's resolver finds
/// it when an instance is placed.
#[cfg_attr(feature = "serde", derive(serde::Serialize, serde::Deserialize))]
#[cfg_attr(feature = "schemars", derive(schemars::JsonSchema))]
#[derive(Debug, Clone, PartialEq, Eq)]
#[non_exhaustive]
pub struct ModelRef {
    /// The model file, as the library's resolver knows it (`lm358.lib`).
    pub file: String,
    /// The `.subckt` in it, matched without regard to case.
    pub name: String,
    /// The part pin each of the model's ports binds to, in the model's
    /// port order. [`ModelRef::UNUSED`] marks a port with no part pin (a
    /// thermal node, a test pin): it gets a net of its own, tied to ground
    /// through a pin's leakage. A part pin left out isn't connected to the
    /// model.
    pub pins: Vec<String>,
}

impl ModelRef {
    /// A model port with no part pin.
    pub const UNUSED: &'static str = "~";

    /// `.subckt` `name` in `file`, with `pins` the part pin of each port.
    pub fn new<P: Into<String>>(
        file: impl Into<String>,
        name: impl Into<String>,
        pins: impl IntoIterator<Item = P>,
    ) -> Self {
        Self {
            file: file.into(),
            name: name.into(),
            pins: pins.into_iter().map(Into::into).collect(),
        }
    }
}

/// One variant of a block, borrowed: [`Block::variant`].
#[derive(Debug, Clone, Copy)]
#[non_exhaustive]
pub struct VariantRef<'a> {
    /// Port nets.
    pub ports: &'a [String],
    /// Components.
    pub components: &'a [CircuitElement],
    /// Instances of other blocks.
    pub instances: &'a [Instance],
    /// Part data, keyed by id.
    pub parts: &'a BTreeMap<String, Part>,
    /// Element fields set from the block's parameters.
    pub bindings: &'a [Binding],
    /// Where the variant's model came from.
    pub provenance: Option<&'a Provenance>,
    /// The element that takes the instance's own id.
    pub primary: Option<&'a str>,
    /// Elements and instances present only when an expression isn't zero.
    pub when: &'a BTreeMap<String, String>,
    /// The vendor model it is, by reference.
    pub model_ref: Option<&'a ModelRef>,
}

impl VariantRef<'_> {
    /// A vendor model by reference whose body hasn't been read yet.
    pub fn is_unloaded(&self) -> bool {
        self.model_ref.is_some() && self.components.is_empty() && self.instances.is_empty()
    }
}

/// One placement of a [`Block`]: what an `X` line is in SPICE. Build one
/// with [`Instance::new`] and the `with_` methods, or as a literal ending
/// in `..Default::default()`.
#[cfg_attr(feature = "serde", derive(serde::Serialize, serde::Deserialize))]
#[cfg_attr(feature = "schemars", derive(schemars::JsonSchema))]
#[derive(Debug, Clone, Default, PartialEq)]
pub struct Instance {
    /// Instance id, unique in its scope (`"X1"`). Prefixes everything inside
    /// it when flattened.
    pub id: String,
    /// Name of the block it places, a key of [`Circuit::blocks`].
    pub block: String,
    /// The caller's nets, bound to [`Block::ports`] by position.
    #[cfg_attr(feature = "serde", serde(default))]
    pub nodes: Vec<String>,
    /// Which of the block's variants to place. `None` is the block's
    /// [`default_variant`](Block::default_variant).
    #[cfg_attr(
        feature = "serde",
        serde(default, skip_serializing_if = "Option::is_none")
    )]
    pub variant: Option<String>,
    /// Values for the block's [`params`](Block::params), by name: a
    /// number, or an expression (`"4.7k"`, `"vdd * 2"`) read in the scope
    /// the instance sits in, so it can use its parent block's parameters.
    #[cfg_attr(
        feature = "serde",
        serde(default, skip_serializing_if = "BTreeMap::is_empty")
    )]
    pub params: BTreeMap<String, ParamValue>,
    /// The caller's nets by the block's port (pin) name, instead of
    /// [`nodes`](Self::nodes) by position: every port bound once. An
    /// instance uses one or the other. A pin left open is bound to
    /// [`OPEN_PIN`]; one of type [`PinKind::NoConnect`] may be left out.
    #[cfg_attr(
        feature = "serde",
        serde(default, skip_serializing_if = "BTreeMap::is_empty")
    )]
    pub nets: BTreeMap<String, String>,
}

/// An instance's value for a block parameter: a number, or an expression
/// of the parameters in the instance's scope. In JSON, a number or a
/// string.
#[cfg_attr(feature = "serde", derive(serde::Serialize, serde::Deserialize))]
#[cfg_attr(feature = "serde", serde(untagged))]
#[cfg_attr(feature = "schemars", derive(schemars::JsonSchema))]
#[derive(Debug, Clone, PartialEq)]
#[non_exhaustive]
pub enum ParamValue {
    /// A value.
    Number(f64),
    /// A yes or no: 1 or 0 in expressions.
    Bool(bool),
    /// An expression (`"4.7k"`, `"{vdd * 2}"`), braces optional; for a
    /// choice parameter, one of its choices.
    Expr(String),
}

impl Instance {
    /// An instance of `block` with `nodes` bound to its ports in order.
    pub fn new<S: Into<String>>(
        id: impl Into<String>,
        block: impl Into<String>,
        nodes: impl IntoIterator<Item = S>,
    ) -> Self {
        Self {
            id: id.into(),
            block: block.into(),
            nodes: nodes.into_iter().map(Into::into).collect(),
            variant: None,
            params: BTreeMap::new(),
            nets: BTreeMap::new(),
        }
    }

    /// An instance of `block` with nets bound to its ports by name:
    /// `[("VIN", "vbus"), ("VOUT", "3v3"), ("GND", "gnd")]`.
    pub fn named<P: Into<String>, N: Into<String>>(
        id: impl Into<String>,
        block: impl Into<String>,
        nets: impl IntoIterator<Item = (P, N)>,
    ) -> Self {
        let mut instance = Self::new(id, block, Vec::<String>::new());
        instance.nets = nets
            .into_iter()
            .map(|(p, n)| (p.into(), n.into()))
            .collect();
        instance
    }

    /// The nets bound to `block`'s ports, in port order: [`nodes`](Self::nodes),
    /// or [`nets`](Self::nets) read by port name, where a pin left open is
    /// [`OPEN_PIN`].
    ///
    /// # Errors
    ///
    /// [`DesignError::PinBinding`] for an instance with both, a port
    /// [`nets`](Self::nets) leaves unbound or a name that isn't a port, and
    /// [`DesignError::PortCount`] for the wrong number of `nodes`.
    pub fn bound_nets<'a>(
        &'a self,
        block: &Block,
        path: &str,
    ) -> Result<Vec<&'a str>, DesignError> {
        let bad = |reason: String| DesignError::PinBinding {
            instance: path.to_string(),
            block: self.block.clone(),
            reason,
        };
        // Nothing bound at all is by name when every pin may be left out.
        let all_open = self.nodes.is_empty() && block.ports.iter().all(|p| block.is_no_connect(p));
        if self.nets.is_empty() && !all_open {
            if block.ports.len() != self.nodes.len() {
                return Err(DesignError::PortCount {
                    instance: path.to_string(),
                    block: self.block.clone(),
                    expected: block.ports.len(),
                    got: self.nodes.len(),
                });
            }
            return Ok(self.nodes.iter().map(String::as_str).collect());
        }
        if !self.nodes.is_empty() {
            return Err(bad("binds nets both by position and by name".into()));
        }
        if let Some(extra) = self.nets.keys().find(|k| !block.ports.contains(k)) {
            return Err(bad(format!("names `{extra}`, which isn't a pin")));
        }
        block
            .ports
            .iter()
            .map(|port| {
                self.nets
                    .get(port)
                    .map(String::as_str)
                    .or_else(|| block.is_no_connect(port).then_some(OPEN_PIN))
                    .ok_or_else(|| {
                        bad(format!(
                            "leaves pin `{port}` unconnected: bind it to `{OPEN_PIN}` if it is open"
                        ))
                    })
            })
            .collect()
    }

    /// This instance, setting the block's parameter `name` to `value`.
    #[must_use]
    pub fn with_param(mut self, name: impl Into<String>, value: f64) -> Self {
        self.params.insert(name.into(), ParamValue::Number(value));
        self
    }

    /// This instance, setting the block's parameter `name` to the
    /// expression `expr`, read in the instance's own scope.
    #[must_use]
    pub fn with_param_expr(mut self, name: impl Into<String>, expr: impl Into<String>) -> Self {
        self.params
            .insert(name.into(), ParamValue::Expr(expr.into()));
        self
    }

    /// This instance, placing the block's variant `name`.
    #[must_use]
    pub fn with_variant(mut self, name: impl Into<String>) -> Self {
        self.variant = Some(name.into());
        self
    }
}

/// A parameter a [`Block`] declares, in [`Block::params`]. Its name is an
/// identifier (letters, digits and `_`, not starting with a digit), other
/// than `pi` and `time`, and unique in the block without regard to case.
#[cfg_attr(feature = "serde", derive(serde::Serialize, serde::Deserialize))]
#[cfg_attr(feature = "serde", serde(deny_unknown_fields))]
#[cfg_attr(feature = "schemars", derive(schemars::JsonSchema))]
#[derive(Debug, Clone, PartialEq)]
#[non_exhaustive]
pub struct BlockParam {
    /// Its value when an instance doesn't set it: a number, a yes or no
    /// (a jumper fitted), or for a choice parameter one of its
    /// [`choices`](Self::choices).
    pub default: ParamValue,
    /// The values a choice parameter may take (`["red", "green"]`). It is
    /// text: it sets a string field whole (`color = "{colour}"`).
    #[cfg_attr(
        feature = "serde",
        serde(default, skip_serializing_if = "Vec::is_empty")
    )]
    pub choices: Vec<String>,
    /// The lowest value an instance may set, inclusive.
    #[cfg_attr(
        feature = "serde",
        serde(default, skip_serializing_if = "Option::is_none")
    )]
    pub min: Option<f64>,
    /// The highest value an instance may set, inclusive.
    #[cfg_attr(
        feature = "serde",
        serde(default, skip_serializing_if = "Option::is_none")
    )]
    pub max: Option<f64>,
    /// Fixed by the block's author: an instance that sets it is an error.
    #[cfg_attr(
        feature = "serde",
        serde(default, skip_serializing_if = "std::ops::Not::not")
    )]
    pub fixed: bool,
    /// Its unit, for people and tools (`"V"`, `"ohm"`). Not checked.
    #[cfg_attr(
        feature = "serde",
        serde(default, skip_serializing_if = "Option::is_none")
    )]
    pub unit: Option<String>,
}

impl BlockParam {
    /// A number parameter defaulting to `default`, with no range.
    pub fn new(default: f64) -> Self {
        Self::with_default(ParamValue::Number(default))
    }

    /// A yes-or-no parameter defaulting to `default`.
    pub fn flag(default: bool) -> Self {
        Self::with_default(ParamValue::Bool(default))
    }

    /// A choice parameter: one of `choices`, defaulting to `default`.
    pub fn choice<S: Into<String>>(
        default: impl Into<String>,
        choices: impl IntoIterator<Item = S>,
    ) -> Self {
        let mut p = Self::with_default(ParamValue::Expr(default.into()));
        p.choices = choices.into_iter().map(Into::into).collect();
        p
    }

    fn with_default(default: ParamValue) -> Self {
        Self {
            default,
            choices: Vec::new(),
            min: None,
            max: None,
            fixed: false,
            unit: None,
        }
    }

    /// This parameter, limited to `min..=max`.
    #[must_use]
    pub fn with_range(mut self, min: f64, max: f64) -> Self {
        self.min = Some(min);
        self.max = Some(max);
        self
    }

    /// This parameter, fixed: no instance may set it.
    #[must_use]
    pub fn with_fixed(mut self) -> Self {
        self.fixed = true;
        self
    }
}

/// Where a variant's model came from, and how far it has been checked.
#[cfg_attr(feature = "serde", derive(serde::Serialize, serde::Deserialize))]
#[cfg_attr(feature = "serde", serde(deny_unknown_fields))]
#[cfg_attr(feature = "schemars", derive(schemars::JsonSchema))]
#[derive(Debug, Clone, PartialEq, Eq)]
#[non_exhaustive]
pub struct Provenance {
    /// Where the model's values came from.
    pub source: ModelSource,
    /// How far they have been checked.
    #[cfg_attr(feature = "serde", serde(default))]
    pub verified: Verification,
    /// What it was fitted to, against what, by whom and when.
    #[cfg_attr(
        feature = "serde",
        serde(default, skip_serializing_if = "Option::is_none")
    )]
    pub note: Option<String>,
}

impl Provenance {
    /// A model from `source`, not yet checked.
    pub fn new(source: ModelSource) -> Self {
        Self {
            source,
            verified: Verification::None,
            note: None,
        }
    }
}

/// Where a model's values came from.
#[cfg_attr(feature = "serde", derive(serde::Serialize, serde::Deserialize))]
#[cfg_attr(feature = "serde", serde(rename_all = "snake_case"))]
#[cfg_attr(feature = "schemars", derive(schemars::JsonSchema))]
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
#[non_exhaustive]
pub enum ModelSource {
    /// A textbook or generic model, not of this part.
    Generic,
    /// Typed in from the datasheet's figures.
    Datasheet,
    /// Fitted to datasheet points (`DiodeModel::from_datasheet` and kin).
    Fitted,
    /// The manufacturer's model, by reference.
    Vendor,
    /// Fitted to measurements of real parts.
    Measured,
}

/// How far a model has been checked.
#[cfg_attr(feature = "serde", derive(serde::Serialize, serde::Deserialize))]
#[cfg_attr(feature = "serde", serde(rename_all = "snake_case"))]
#[cfg_attr(feature = "schemars", derive(schemars::JsonSchema))]
#[derive(Debug, Clone, Copy, Default, PartialEq, Eq)]
#[non_exhaustive]
pub enum Verification {
    /// Not checked.
    #[default]
    None,
    /// Solves the same as ngspice with the same model.
    Golden,
    /// Overlaid on the datasheet's curves, within the envelope in its note.
    Curves,
    /// Checked against real parts on a bench.
    Measured,
}

/// An element field set from a block's parameters when an instance is
/// flattened: `resistance` of `R` to `r`, `model.is` of `D` to `is * 2`.
#[cfg_attr(feature = "serde", derive(serde::Serialize, serde::Deserialize))]
#[cfg_attr(feature = "schemars", derive(schemars::JsonSchema))]
#[derive(Debug, Clone, PartialEq, Eq)]
#[non_exhaustive]
pub struct Binding {
    /// The element's id in the body.
    pub element: String,
    /// The field, as in the element's JSON, with `.` into nested tables
    /// (`resistance`, `model.is`).
    pub field: String,
    /// The value: an expression of the block's parameters.
    pub expr: String,
}

impl Binding {
    /// `element`'s `field` set to `expr`.
    pub fn new(
        element: impl Into<String>,
        field: impl Into<String>,
        expr: impl Into<String>,
    ) -> Self {
        Self {
            element: element.into(),
            field: field.into(),
            expr: expr.into(),
        }
    }
}

/// Part data for a component or instance: what a schematic or BOM needs.
/// The simulator ignores it.
///
/// Set the fields you need and fill the rest with `..Default::default()`,
/// so a field added in a later release doesn't break the literal.
#[cfg_attr(feature = "serde", derive(serde::Serialize, serde::Deserialize))]
#[cfg_attr(feature = "schemars", derive(schemars::JsonSchema))]
#[cfg_attr(feature = "serde", serde(default))]
#[derive(Debug, Clone, Default, PartialEq)]
pub struct Part {
    /// Reference designator (`"R1"`). `None` means the element id is the
    /// reference.
    #[cfg_attr(feature = "serde", serde(skip_serializing_if = "Option::is_none"))]
    pub reference: Option<String>,
    /// Display value (`"10k"`, `"BC547"`).
    #[cfg_attr(feature = "serde", serde(skip_serializing_if = "Option::is_none"))]
    pub value: Option<String>,
    /// Schematic symbol, in whatever form the design tool uses
    /// (`"Device:R"`).
    #[cfg_attr(feature = "serde", serde(skip_serializing_if = "Option::is_none"))]
    pub symbol: Option<String>,
    /// PCB footprint (`"Resistor_SMD:R_0603_1608Metric"`).
    #[cfg_attr(feature = "serde", serde(skip_serializing_if = "Option::is_none"))]
    pub footprint: Option<String>,
    /// Any other fields: manufacturer, MPN, tolerance, …
    #[cfg_attr(feature = "serde", serde(skip_serializing_if = "BTreeMap::is_empty"))]
    pub fields: BTreeMap<String, String>,
    /// Absolute maximum ratings from the datasheet. `sindr::check_ratings`
    /// compares a simulation against them.
    #[cfg_attr(feature = "serde", serde(skip_serializing_if = "Ratings::is_empty"))]
    pub ratings: Ratings,
    /// How the part sheds heat. When set, the solver heats its junction by
    /// the power it dissipates; see [`Thermal`].
    #[cfg_attr(feature = "serde", serde(skip_serializing_if = "Option::is_none"))]
    pub thermal: Option<Thermal>,
    /// The part's physical pins: each a name (a port of its block), the
    /// datasheet numbers that carry it (a tab and its pin, two GND
    /// terminals) and its electrical type.
    #[cfg_attr(
        feature = "serde",
        serde(default, skip_serializing_if = "Vec::is_empty")
    )]
    pub pins: Vec<Pin>,
    /// Absolute maximums written against the part's pins, as an IC's or a
    /// module's datasheet writes them: a voltage between two pins, a
    /// current into one, the whole part's dissipation. Checked by
    /// [`check_ratings`](crate::check_ratings) on every placed instance,
    /// whatever variant it picked.
    #[cfg_attr(
        feature = "serde",
        serde(default, skip_serializing_if = "Vec::is_empty")
    )]
    pub limits: Vec<Limit>,
}

impl Part {
    /// Whether there is anything here to check or to heat it by.
    pub(crate) fn is_rated(&self) -> bool {
        !self.ratings.is_empty() || self.thermal.is_some() || !self.limits.is_empty()
    }

    /// Adds `other`, data for the same physical part: what this one sets
    /// stays, and `both` picks between two ratings of one kind.
    fn join(&mut self, other: &Part, both: fn(f64, f64) -> f64) {
        fn or<T: Clone>(mine: &mut Option<T>, theirs: &Option<T>) {
            if mine.is_none() {
                mine.clone_from(theirs);
            }
        }
        or(&mut self.reference, &other.reference);
        or(&mut self.value, &other.value);
        or(&mut self.symbol, &other.symbol);
        or(&mut self.footprint, &other.footprint);
        or(&mut self.thermal, &other.thermal);
        for (field, value) in &other.fields {
            self.fields
                .entry(field.clone())
                .or_insert_with(|| value.clone());
        }
        if self.pins.is_empty() {
            self.pins.clone_from(&other.pins);
        }
        for limit in &other.limits {
            if !self.limits.contains(limit) {
                self.limits.push(limit.clone());
            }
        }
        self.ratings = self.ratings.joined(&other.ratings, both);
    }

    /// Fills in what this data for a part leaves out from `own`, the data
    /// the part came with: naming a reference doesn't drop a limit. A limit
    /// given on the same pins stands in for the part's.
    pub(crate) fn fill(&mut self, own: &Part) {
        let mut own = own.clone();
        own.limits
            .retain(|l| !self.limits.iter().any(|g| g.replaces(l)));
        self.join(&own, |given, _| given);
    }
}

/// An absolute maximum on a part's pins: [`Part::limits`].
#[cfg_attr(feature = "serde", derive(serde::Serialize, serde::Deserialize))]
#[cfg_attr(feature = "serde", serde(deny_unknown_fields))]
#[cfg_attr(feature = "schemars", derive(schemars::JsonSchema))]
#[derive(Debug, Clone, PartialEq)]
#[non_exhaustive]
pub struct Limit {
    /// What it limits.
    pub kind: LimitKind,
    /// The pins it is measured on: two for a voltage (from the first to the
    /// second), one for a current, none for power.
    #[cfg_attr(
        feature = "serde",
        serde(default, skip_serializing_if = "Vec::is_empty")
    )]
    pub pins: Vec<String>,
    /// The lowest it may go (an input below ground), if limited.
    #[cfg_attr(
        feature = "serde",
        serde(default, skip_serializing_if = "Option::is_none")
    )]
    pub min: Option<f64>,
    /// The highest it may go, if limited. A current with no `min` is
    /// limited both ways: its size, into or out of the pin. With one, both
    /// bounds are signed, and positive is into the pin.
    #[cfg_attr(
        feature = "serde",
        serde(default, skip_serializing_if = "Option::is_none")
    )]
    pub max: Option<f64>,
}

impl Limit {
    /// A voltage from pin `a` to pin `b` of at most `max`.
    pub fn voltage(a: impl Into<String>, b: impl Into<String>, max: f64) -> Self {
        Self {
            kind: LimitKind::Voltage,
            pins: vec![a.into(), b.into()],
            min: None,
            max: Some(max),
        }
    }

    /// A current into or out of `pin` of at most `max`.
    pub fn current(pin: impl Into<String>, max: f64) -> Self {
        Self {
            kind: LimitKind::Current,
            pins: vec![pin.into()],
            min: None,
            max: Some(max),
        }
    }

    /// The whole part's dissipation of at most `max`.
    pub fn power(max: f64) -> Self {
        Self {
            kind: LimitKind::Power,
            pins: Vec::new(),
            min: None,
            max: Some(max),
        }
    }

    /// This limit, with a lowest value too.
    #[must_use]
    pub fn with_min(mut self, min: f64) -> Self {
        self.min = Some(min);
        self
    }

    /// Whether this limit bounds all that `other` does, on the same pins.
    fn replaces(&self, other: &Limit) -> bool {
        self.kind == other.kind
            && self.pins == other.pins
            && (self.min.is_some() || other.min.is_none())
            && (self.max.is_some() || other.max.is_none())
    }

    /// Why this limit can't be checked on a part with `ports`, if it can't.
    pub(crate) fn problem(&self, ports: &[String]) -> Option<String> {
        let want = match self.kind {
            LimitKind::Voltage => 2,
            LimitKind::Current => 1,
            LimitKind::Power => 0,
        };
        if self.pins.len() != want {
            return Some(format!("a {} limit names {want} pins", self.kind.name()));
        }
        if let Some(p) = self.pins.iter().find(|p| !ports.contains(p)) {
            return Some(format!("names `{p}`, which isn't a pin"));
        }
        if self.min.is_none() && self.max.is_none() {
            return Some("has neither min nor max".into());
        }
        if self.min.is_some_and(f64::is_nan) || self.max.is_some_and(f64::is_nan) {
            return Some("has a NaN bound".into());
        }
        if let (Some(min), Some(max)) = (self.min, self.max) {
            if min > max {
                return Some("has min above max".into());
            }
        }
        None
    }
}

/// What a [`Limit`] limits.
#[cfg_attr(feature = "serde", derive(serde::Serialize, serde::Deserialize))]
#[cfg_attr(feature = "serde", serde(rename_all = "snake_case"))]
#[cfg_attr(feature = "schemars", derive(schemars::JsonSchema))]
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
#[non_exhaustive]
pub enum LimitKind {
    /// Volts between two pins.
    Voltage,
    /// Amperes into or out of a pin.
    Current,
    /// Watts the whole part dissipates.
    Power,
}

impl LimitKind {
    fn name(self) -> &'static str {
        match self {
            LimitKind::Voltage => "voltage",
            LimitKind::Current => "current",
            LimitKind::Power => "power",
        }
    }
}

/// A part placed in a design, as flattening leaves it for the checks:
/// its path, its part data, the nets its pins sit on, and the sense
/// source in series with each pin a current limit reads (`None` for a pin
/// the picked variant leaves open, which carries no current).
#[derive(Debug, Clone)]
pub(crate) struct Placed {
    pub(crate) path: String,
    pub(crate) part: Part,
    pub(crate) nets: HashMap<String, String>,
    pub(crate) sense: HashMap<String, Option<String>>,
}

/// A physical pin of a part: [`Part::pins`].
#[cfg_attr(feature = "serde", derive(serde::Serialize, serde::Deserialize))]
#[cfg_attr(feature = "serde", serde(deny_unknown_fields))]
#[cfg_attr(feature = "schemars", derive(schemars::JsonSchema))]
#[derive(Debug, Clone, Default, PartialEq, Eq)]
#[non_exhaustive]
pub struct Pin {
    /// Its name, as the datasheet gives it, and the block's port.
    pub name: String,
    /// The package's pin numbers that carry it (`["2", "4"]` for a
    /// regulator's output and tab).
    #[cfg_attr(
        feature = "serde",
        serde(default, skip_serializing_if = "Vec::is_empty")
    )]
    pub numbers: Vec<String>,
    /// Its electrical type, for an editor's checks. The solver ignores it.
    #[cfg_attr(feature = "serde", serde(default, rename = "type"))]
    pub kind: PinKind,
}

impl Pin {
    /// Pin `name` on package pins `numbers`, of type `kind`.
    pub fn new<S: Into<String>>(
        name: impl Into<String>,
        numbers: impl IntoIterator<Item = S>,
        kind: PinKind,
    ) -> Self {
        Self {
            name: name.into(),
            numbers: numbers.into_iter().map(Into::into).collect(),
            kind,
        }
    }
}

/// A pin's electrical type, as a schematic editor's checks use it.
#[cfg_attr(feature = "serde", derive(serde::Serialize, serde::Deserialize))]
#[cfg_attr(feature = "serde", serde(rename_all = "snake_case"))]
#[cfg_attr(feature = "schemars", derive(schemars::JsonSchema))]
#[derive(Debug, Clone, Copy, Default, PartialEq, Eq)]
#[non_exhaustive]
pub enum PinKind {
    /// A resistor's or capacitor's terminal: no direction.
    #[default]
    Passive,
    /// An input.
    Input,
    /// An output.
    Output,
    /// Either way.
    Bidirectional,
    /// A supply input.
    PowerIn,
    /// A supply output.
    PowerOut,
    /// An open-collector or open-drain output.
    OpenCollector,
    /// Not connected inside.
    NoConnect,
}

/// A part's thermal path to ambient, for self-heating.
///
/// With it, the part's junction runs at `ambient + P·Rθ` in DC, or follows
/// `Cθ·dT/dt = P − (T − ambient)/Rθ` in a transient, and the solver feeds
/// that temperature back into the device (IS and kT/q for diodes, LEDs and
/// BJTs; the thermistor's resistance). The element's own `temperature`
/// field is then ignored.
///
/// Rθ is [`rth_jc`](Self::rth_jc) + [`rth_ca`](Self::rth_ca) when both are
/// set (a part on a heatsink), otherwise [`rth_ja`](Self::rth_ja).
///
/// Set the fields you need and fill the rest with `..Default::default()`,
/// so a field added in a later release doesn't break the literal.
#[cfg_attr(feature = "serde", derive(serde::Serialize, serde::Deserialize))]
#[cfg_attr(feature = "schemars", derive(schemars::JsonSchema))]
#[cfg_attr(feature = "serde", serde(default))]
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct Thermal {
    /// Junction to ambient (K/W), the datasheet's Rθja for the part on its
    /// own.
    #[cfg_attr(feature = "serde", serde(skip_serializing_if = "Option::is_none"))]
    pub rth_ja: Option<f64>,
    /// Junction to case (K/W).
    #[cfg_attr(feature = "serde", serde(skip_serializing_if = "Option::is_none"))]
    pub rth_jc: Option<f64>,
    /// Case to ambient through what the part is mounted on: interface pad
    /// plus heatsink (K/W).
    #[cfg_attr(feature = "serde", serde(skip_serializing_if = "Option::is_none"))]
    pub rth_ca: Option<f64>,
    /// Thermal capacitance (J/K). `None` in a transient means the junction
    /// follows its power with no lag.
    #[cfg_attr(feature = "serde", serde(skip_serializing_if = "Option::is_none"))]
    pub cth: Option<f64>,
    /// Ambient temperature (K). Default 300.15 K (27 °C).
    pub ambient: f64,
}

impl Default for Thermal {
    fn default() -> Self {
        Self {
            rth_ja: None,
            rth_jc: None,
            rth_ca: None,
            cth: None,
            ambient: 300.15,
        }
    }
}

impl Thermal {
    /// A free-standing part: junction to ambient `rth_ja` (K/W).
    pub fn junction_to_ambient(rth_ja: f64) -> Self {
        Self {
            rth_ja: Some(rth_ja),
            ..Self::default()
        }
    }

    /// A part on a heatsink: junction to case `rth_jc` plus case to ambient
    /// `rth_ca` (K/W).
    pub fn on_heatsink(rth_jc: f64, rth_ca: f64) -> Self {
        Self {
            rth_jc: Some(rth_jc),
            rth_ca: Some(rth_ca),
            ..Self::default()
        }
    }

    /// The thermal resistance from junction to ambient (K/W) the solver
    /// uses, or `None` when neither path is set.
    pub fn resistance(&self) -> Option<f64> {
        match (self.rth_jc, self.rth_ca) {
            (Some(jc), Some(ca)) => Some(jc + ca),
            _ => self.rth_ja,
        }
    }
}

/// Absolute maximum ratings: the datasheet limits a part must never pass.
///
/// Every limit is a magnitude in SI units and `None` when unknown. A rating
/// a part needs but doesn't have is reported as unverified, never as a
/// pass. Which ratings a component needs depends on its kind; see
/// `sindr::ratings`.
///
/// Set the fields you need and fill the rest with `..Default::default()`,
/// so a field added in a later release doesn't break the literal.
#[cfg_attr(feature = "serde", derive(serde::Serialize, serde::Deserialize))]
#[cfg_attr(feature = "schemars", derive(schemars::JsonSchema))]
#[cfg_attr(feature = "serde", serde(default))]
#[derive(Debug, Clone, Copy, Default, PartialEq)]
pub struct Ratings {
    /// Power dissipation (W).
    #[cfg_attr(feature = "serde", serde(skip_serializing_if = "Option::is_none"))]
    pub power: Option<f64>,
    /// Voltage across the part (V): a capacitor's rated voltage, a
    /// resistor's working voltage.
    #[cfg_attr(feature = "serde", serde(skip_serializing_if = "Option::is_none"))]
    pub voltage: Option<f64>,
    /// Current through the part (A): an inductor's saturation current.
    #[cfg_attr(feature = "serde", serde(skip_serializing_if = "Option::is_none"))]
    pub current: Option<f64>,
    /// Reverse voltage (V): a diode's cathode above its anode, or a
    /// polarised capacitor's `nodes[1]` above its `nodes[0]` (the `+`
    /// terminal). Most electrolytics allow 1 V or less; set it on a
    /// polarised capacitor's part to have reverse bias flagged.
    #[cfg_attr(feature = "serde", serde(skip_serializing_if = "Option::is_none"))]
    pub reverse_voltage: Option<f64>,
    /// Diode forward current, anode to cathode (A).
    #[cfg_attr(feature = "serde", serde(skip_serializing_if = "Option::is_none"))]
    pub forward_current: Option<f64>,
    /// BJT or IGBT collector–emitter voltage, `|Vce|` (V).
    #[cfg_attr(feature = "serde", serde(skip_serializing_if = "Option::is_none"))]
    pub vce: Option<f64>,
    /// BJT collector–base voltage, `|Vcb|` (V).
    #[cfg_attr(feature = "serde", serde(skip_serializing_if = "Option::is_none"))]
    pub vcb: Option<f64>,
    /// BJT emitter–base voltage, `|Veb|` (V).
    #[cfg_attr(feature = "serde", serde(skip_serializing_if = "Option::is_none"))]
    pub veb: Option<f64>,
    /// BJT or IGBT collector current, `|Ic|` (A).
    #[cfg_attr(feature = "serde", serde(skip_serializing_if = "Option::is_none"))]
    pub ic: Option<f64>,
    /// MOSFET or JFET drain–source voltage, `|Vds|` (V).
    #[cfg_attr(feature = "serde", serde(skip_serializing_if = "Option::is_none"))]
    pub vds: Option<f64>,
    /// MOSFET or JFET gate–source voltage, `|Vgs|`; an IGBT's gate–emitter
    /// voltage (V).
    #[cfg_attr(feature = "serde", serde(skip_serializing_if = "Option::is_none"))]
    pub vgs: Option<f64>,
    /// MOSFET or JFET drain current, `|Id|` (A).
    #[cfg_attr(feature = "serde", serde(skip_serializing_if = "Option::is_none"))]
    pub id: Option<f64>,
    /// Maximum junction temperature (K): 423.15 K for a 150 °C part. Checked
    /// against the junction temperature self-heating reports, so it needs
    /// [`Part::thermal`].
    #[cfg_attr(feature = "serde", serde(skip_serializing_if = "Option::is_none"))]
    pub tj_max: Option<f64>,
}

impl Ratings {
    /// Each rating set on either side, and `both` of the two where both are.
    fn joined(&self, other: &Ratings, both: fn(f64, f64) -> f64) -> Ratings {
        let pick = |a: Option<f64>, b: Option<f64>| match (a, b) {
            (Some(a), Some(b)) => Some(both(a, b)),
            (a, b) => a.or(b),
        };
        Ratings {
            power: pick(self.power, other.power),
            voltage: pick(self.voltage, other.voltage),
            current: pick(self.current, other.current),
            reverse_voltage: pick(self.reverse_voltage, other.reverse_voltage),
            forward_current: pick(self.forward_current, other.forward_current),
            vce: pick(self.vce, other.vce),
            vcb: pick(self.vcb, other.vcb),
            veb: pick(self.veb, other.veb),
            ic: pick(self.ic, other.ic),
            vds: pick(self.vds, other.vds),
            vgs: pick(self.vgs, other.vgs),
            id: pick(self.id, other.id),
            tj_max: pick(self.tj_max, other.tj_max),
        }
    }

    /// `true` when no limit is set.
    pub fn is_empty(&self) -> bool {
        *self == Self::default()
    }
}

/// Why a design can't be flattened.
#[derive(Debug, Clone, PartialEq, Eq, thiserror::Error)]
#[non_exhaustive]
pub enum DesignError {
    /// An instance names a block that isn't in [`Circuit::blocks`].
    #[error("instance `{instance}` places block `{block}`, which is not defined")]
    UnknownBlock {
        /// Full path of the instance (`x1.x2`).
        instance: String,
        /// The missing block.
        block: String,
    },
    /// An instance binds a different number of nets than the block has ports.
    #[error("instance `{instance}` connects {got} nets, but block `{block}` has {expected} ports")]
    PortCount {
        /// Full path of the instance.
        instance: String,
        /// The block it places.
        block: String,
        /// Ports the block declares.
        expected: usize,
        /// Nets the instance binds.
        got: usize,
    },
    /// A block places itself, directly or through other blocks.
    #[error("instance `{instance}` places block `{block}` inside itself")]
    RecursiveBlock {
        /// Full path of the instance that closes the loop.
        instance: String,
        /// The block that recurses.
        block: String,
    },
    /// Two components or instances in one scope share an id.
    #[error("id `{id}` is used twice in {scope}")]
    DuplicateId {
        /// The repeated id.
        id: String,
        /// `"the top level"` or `"block `name`"`.
        scope: String,
    },
    /// An instance, or its block's default, names a variant the block
    /// doesn't have.
    #[error("instance `{instance}` places variant `{variant}` of block `{block}`, which has no such variant")]
    UnknownVariant {
        /// Full path of the instance.
        instance: String,
        /// The block it places.
        block: String,
        /// The missing variant.
        variant: String,
    },
    /// A variant's ports differ from its block's, in name or order.
    #[error(
        "variant `{variant}` of block `{block}` has ports {got:?}, but the block has {expected:?}"
    )]
    VariantPorts {
        /// The block.
        block: String,
        /// The variant whose ports differ.
        variant: String,
        /// The block's ports.
        expected: Vec<String>,
        /// The variant's ports.
        got: Vec<String>,
    },
    /// An instance sets a parameter its block doesn't declare.
    #[error("instance `{instance}` sets `{param}`, which block `{block}` has no parameter for")]
    UnknownParam {
        /// Full path of the instance.
        instance: String,
        /// The block it places.
        block: String,
        /// The parameter.
        param: String,
    },
    /// An instance sets a parameter its block fixes.
    #[error("instance `{instance}` sets `{param}`, which block `{block}` fixes")]
    FixedParam {
        /// Full path of the instance.
        instance: String,
        /// The block it places.
        block: String,
        /// The parameter.
        param: String,
    },
    /// A block declares a parameter it can't have: a name that isn't an
    /// identifier, is reserved or repeats another's without regard to
    /// case, a default that isn't finite, a range with `min > max` or a
    /// NaN bound, or a default outside its range.
    #[error("block `{block}` declares parameter `{param}`: {reason}")]
    BadParam {
        /// The block.
        block: String,
        /// The parameter.
        param: String,
        /// What is wrong.
        reason: String,
    },
    /// An instance's value for a parameter isn't a finite number.
    #[error("instance `{instance}` sets `{param}`: {reason}")]
    ParamValue {
        /// Full path of the instance.
        instance: String,
        /// The parameter.
        param: String,
        /// Why: the expression's error, or the value it came to.
        reason: String,
    },
    /// An instance's value for a parameter is outside its range.
    #[error("instance `{instance}` sets `{param}` to {value}, outside {min}..={max}")]
    ParamOutOfRange {
        /// Full path of the instance.
        instance: String,
        /// The parameter.
        param: String,
        /// The value, as text.
        value: String,
        /// The lowest allowed, as text.
        min: String,
        /// The highest allowed, as text.
        max: String,
    },
    /// A binding can't be applied: it names an element or field that isn't
    /// there, or its expression has no finite value.
    #[error("instance `{instance}`: binding of `{element}.{field}` {reason}")]
    Binding {
        /// Full path of the instance.
        instance: String,
        /// The element's id in the body.
        element: String,
        /// The field.
        field: String,
        /// Why.
        reason: String,
    },
    /// An instance binding nets by pin name names a pin the block doesn't
    /// have, leaves one unbound, or also binds by position.
    #[error("instance `{instance}` of block `{block}` {reason}")]
    PinBinding {
        /// Full path of the instance.
        instance: String,
        /// The block it places.
        block: String,
        /// What is wrong.
        reason: String,
    },
    /// A variant's primary isn't one of its elements, or some variants have
    /// a primary and others don't.
    #[error("variant `{variant}` of block `{block}`: the primary {reason}")]
    Primary {
        /// The block.
        block: String,
        /// The variant.
        variant: String,
        /// What is wrong.
        reason: String,
    },
    /// An instance picks a vendor model variant whose model file hasn't
    /// been read: place it from a library that can find the file.
    #[error("instance `{instance}` picks variant `{variant}` of block `{block}`, whose vendor model `{file}` isn't loaded")]
    ModelNotLoaded {
        /// Full path of the instance.
        instance: String,
        /// The block it places.
        block: String,
        /// The variant.
        variant: String,
        /// The model file it names.
        file: String,
    },
    /// A part's limit names pins it doesn't have, the wrong number of
    /// them, or no usable bound.
    #[error("block `{block}` has a limit that {reason}")]
    BadLimit {
        /// The block.
        block: String,
        /// What is wrong.
        reason: String,
    },
    /// Instances nest deeper than [`MAX_DEPTH`].
    #[error("instance `{instance}` is nested more than {MAX_DEPTH} levels deep")]
    TooDeep {
        /// Full path of the instance.
        instance: String,
    },
    /// Flattening would make more than [`MAX_ELEMENTS`] elements, counting
    /// each instance on the way as one.
    #[error("the design flattens to more than {MAX_ELEMENTS} elements and instances")]
    TooLarge,
}

/// The deepest instances may nest.
pub const MAX_DEPTH: usize = 64;

/// The most elements a design may flatten to.
pub const MAX_ELEMENTS: usize = 10_000_000;

impl Circuit {
    /// Expand every instance into a flat circuit with no instances or
    /// blocks. Names follow the module docs; `parts` keys get the same
    /// prefix as their element, and `globals` carry over.
    ///
    /// Top-level components come first, then each instance's expansion in
    /// order, depth-first.
    ///
    /// # Errors
    ///
    /// [`DesignError`] for an unknown block or variant, a port-count
    /// mismatch, a variant whose ports differ from its block's, a recursive
    /// block, or a repeated id in one scope.
    pub fn flatten(&self) -> Result<Circuit, DesignError> {
        let mut flat = self.flattened()?.into_owned();
        // A circuit with no instances is borrowed as it is, blocks and all.
        flat.blocks.clear();
        Ok(flat)
    }

    /// [`flatten`](Self::flatten), borrowing `self` when it is already flat.
    ///
    /// # Errors
    ///
    /// As [`flatten`](Self::flatten).
    pub fn flattened(&self) -> Result<Cow<'_, Circuit>, DesignError> {
        Ok(self.flattened_placed()?.0)
    }

    /// [`flattened`](Self::flattened), and every placed part with its
    /// pins' nets, for the checks on part data.
    pub(crate) fn flattened_placed(&self) -> Result<(Cow<'_, Circuit>, Vec<Placed>), DesignError> {
        if self.is_flat() {
            return Ok((Cow::Borrowed(self), Vec::new()));
        }
        check_unique(&self.components, &self.instances, || {
            "the top level".to_string()
        })?;
        let mut out = Circuit {
            components: self.components.clone(),
            ground_node: self.ground_node.clone(),
            parts: self.parts.clone(),
            globals: self.globals.clone(),
            ..Circuit::default()
        };
        let mut expander = Expander {
            design: self,
            stack: Vec::new(),
            out: &mut out,
            placed: Vec::new(),
            open: Vec::new(),
        };
        // Counted before anything is built, so a design that would blow
        // up costs nothing to refuse. Only when a cheap bound says it might.
        if self.size_bound() > MAX_ELEMENTS {
            let mut sizes = HashMap::new();
            let mut stack = Vec::new();
            let mut total = self.components.len().saturating_add(self.instances.len());
            for instance in &self.instances {
                total = total.saturating_add(self.size(instance, &mut stack, &mut sizes));
            }
            if total > MAX_ELEMENTS {
                return Err(DesignError::TooLarge);
            }
        }
        let top = Scope::default();
        for instance in &self.instances {
            expander.expand(instance, "", &HashMap::new(), &top)?;
        }
        let mut placed = std::mem::take(&mut expander.placed);
        let open = std::mem::take(&mut expander.open);
        drop_idle_senses(&mut out, &mut placed);
        tie_open_pins(&mut out, &mut placed, &open);
        Ok((Cow::Owned(out), placed))
    }
}

impl Circuit {
    /// At least the sum of [`size`](Self::size) over the design, without
    /// looking a block up: each scope holds at most `c` elements and
    /// instances, `i` of them instances, nested no deeper than [`MAX_DEPTH`] or the number of
    /// blocks (a block twice on one path is recursion).
    fn size_bound(&self) -> usize {
        let (mut c, mut i) = (0, 0);
        for block in self.blocks.values() {
            let bodies = std::iter::once((&block.components, &block.instances)).chain(
                block
                    .variants
                    .values()
                    .map(|v| (&v.components, &v.instances)),
            );
            for (components, instances) in bodies {
                c = c.max(components.len() + instances.len());
                i = i.max(instances.len());
            }
        }
        // One top-level instance: c·(1 + i + i² + …), one term a level.
        let (mut per, mut level) = (0usize, c);
        for _ in 0..MAX_DEPTH.min(self.blocks.len()) {
            per = per.saturating_add(level);
            level = level.saturating_mul(i);
        }
        per.saturating_mul(self.instances.len())
            .saturating_add(self.components.len())
            .saturating_add(self.instances.len())
    }

    /// How many elements and instances `instance` holds at every level,
    /// saturating; 0 for what
    /// [`Expander::expand`] reports as an error (an unknown block or
    /// variant, recursion, too deep).
    fn size<'a>(
        &'a self,
        instance: &'a Instance,
        stack: &mut Vec<&'a str>,
        sizes: &mut HashMap<(&'a str, &'a str), usize>,
    ) -> usize {
        let Some(block) = self.blocks.get(&instance.block) else {
            return 0;
        };
        let picked = block.picked_variant(instance);
        if let Some(&n) = sizes.get(&(instance.block.as_str(), picked)) {
            return n;
        }
        if stack.len() >= MAX_DEPTH || stack.contains(&instance.block.as_str()) {
            return 0;
        }
        let Some(body) = block.variant(picked) else {
            return 0;
        };
        stack.push(&instance.block);
        let mut n = body.components.len() + body.instances.len();
        for child in body.instances {
            n = n.saturating_add(self.size(child, stack, sizes));
        }
        stack.pop();
        sizes.insert((instance.block.as_str(), picked), n);
        n
    }
}

struct Expander<'a> {
    design: &'a Circuit,
    /// Blocks being expanded, outermost first: a repeat is recursion.
    stack: Vec<&'a str>,
    out: &'a mut Circuit,
    placed: Vec<Placed>,
    /// The pins left open: each one's instance path and port.
    open: Vec<(String, String)>,
}

impl<'a> Expander<'a> {
    /// Expand `instance`, which sits in the scope named `parent` (empty at
    /// the top) whose ports bind as `parent_ports` and whose parameters
    /// are `parent_params`.
    fn expand(
        &mut self,
        instance: &'a Instance,
        parent: &str,
        parent_ports: &HashMap<&str, String>,
        parent_params: &Scope,
    ) -> Result<(), DesignError> {
        let path = join(parent, &instance.id);
        let block =
            self.design
                .blocks
                .get(&instance.block)
                .ok_or_else(|| DesignError::UnknownBlock {
                    instance: path.clone(),
                    block: instance.block.clone(),
                })?;
        let bound = instance.bound_nets(block, &path)?;
        if self.stack.len() >= MAX_DEPTH {
            return Err(DesignError::TooDeep { instance: path });
        }
        if self.stack.contains(&instance.block.as_str()) {
            return Err(DesignError::RecursiveBlock {
                instance: path,
                block: instance.block.clone(),
            });
        }
        check_variants(&instance.block, block)?;
        let picked = block.picked_variant(instance);
        let body = block
            .variant(picked)
            .ok_or_else(|| DesignError::UnknownVariant {
                instance: path.clone(),
                block: instance.block.clone(),
                variant: picked.to_string(),
            })?;
        if let (true, Some(m)) = (body.is_unloaded(), body.model_ref) {
            return Err(DesignError::ModelNotLoaded {
                instance: path,
                block: instance.block.clone(),
                variant: picked.to_string(),
                file: m.file.clone(),
            });
        }
        check_unique(body.components, body.instances, || {
            if block.variants.is_empty() {
                format!("block `{}`", instance.block)
            } else {
                format!("variant `{picked}` of block `{}`", instance.block)
            }
        })?;

        let mut ports: HashMap<&str, String> = block
            .ports
            .iter()
            .zip(bound)
            .map(|(port, net)| {
                // A plain block is a `.subckt`, where `~` by position is a
                // net's name, as any other is.
                let may_open = instance.nodes.is_empty() || block.part.is_some();
                let net = if net == OPEN_PIN && may_open {
                    self.open.push((path.clone(), port.clone()));
                    join(&path, port)
                } else {
                    self.net(net, parent, parent_ports)
                };
                (port.as_str(), net)
            })
            .collect();
        check_params(&instance.block, block)?;
        let params = instance_params(block, instance, &path, parent_params)?;
        let bound_part = match &block.part {
            Some(part) => {
                let mut part = part.clone();
                let of_primary = body.primary.and_then(|id| body.parts.get(id));
                for b in &block.part_bindings {
                    let bad = |reason: String| DesignError::Binding {
                        instance: path.clone(),
                        element: "part".into(),
                        field: b.field.clone(),
                        reason,
                    };
                    let value = match params.resolve(&b.expr).map_err(bad)? {
                        // A value or free field is text: `4.7k`.
                        Resolved::Number(x)
                            if b.field == "value" || b.field.starts_with("fields.") =>
                        {
                            Resolved::Text(si_text(x))
                        }
                        other => other,
                    };
                    set_field(&mut part, &b.field, value).map_err(bad)?;
                }
                if let Some(of_primary) = of_primary {
                    part.join(of_primary, f64::min);
                }
                Some(part)
            }
            None => None,
        };
        // An entry for the instance from outside (the user's, or a module's
        // around it) wins field by field.
        let part = match self.out.parts.get(&path) {
            Some(given) => match bound_part {
                Some(own) => {
                    let mut given = given.clone();
                    given.fill(&own);
                    Some(given)
                }
                None => given.is_rated().then(|| given.clone()),
            },
            None => bound_part,
        };
        if let Some(part) = &part {
            self.out.parts.insert(path.clone(), part.clone());
        }
        if let Some(part) = part {
            let outside: HashMap<String, String> = ports
                .iter()
                .map(|(p, n)| ((*p).to_string(), n.clone()))
                .collect();
            // A part's pin wins over ground or a global of the same name: its
            // `GND` is the pin. A plain block's port doesn't, as in SPICE.
            if block.part.is_none() {
                ports.retain(|port, _| !self.is_shared(port));
            } else if !self.is_shared("0") {
                // A part is written without knowing what the circuit calls
                // its ground: `0` in it is that net.
                let ground = self.design.ground_node.clone();
                ports.entry("0").or_insert(ground);
            }
            let mut sense = HashMap::new();
            for limit in &part.limits {
                if let Some(reason) = limit.problem(&block.ports) {
                    return Err(DesignError::BadLimit {
                        block: instance.block.clone(),
                        reason,
                    });
                }
                // A current into a pin is read from a 0 V source in series
                // with it: the outside net to a local one the body sees.
                if limit.kind == LimitKind::Current {
                    let pin = limit.pins[0].as_str();
                    if sense.contains_key(pin) {
                        continue;
                    }
                    let Some(bound) = ports.get_mut(pin) else {
                        continue;
                    };
                    let id = join(&path, &format!("~{pin}"));
                    let inside = id.clone();
                    self.out.components.push(CircuitElement::VoltageSource(
                        crate::element::VoltageSource {
                            id: id.clone(),
                            nodes: [outside[pin].clone().into(), inside.clone().into()],
                            voltage: 0.0,
                            waveform: None,
                        },
                    ));
                    *bound = inside;
                    sense.insert(pin.to_string(), Some(id));
                }
            }
            self.placed.push(Placed {
                path: path.clone(),
                part,
                nets: outside,
                sense,
            });
        } else {
            ports.retain(|port, _| !self.is_shared(port));
        }
        for binding in body.bindings {
            if !body.components.iter().any(|c| c.id() == binding.element) {
                return Err(DesignError::Binding {
                    instance: path.clone(),
                    element: binding.element.clone(),
                    field: binding.field.clone(),
                    reason: "names an element that isn't in the block".into(),
                });
            }
        }
        // The primary element takes the instance's own id (`D1`, not
        // `D1.D`); every other id inside is named under it.
        let local = |id: &str| -> String {
            if body.primary == Some(id) {
                path.clone()
            } else {
                join(&path, id)
            }
        };
        let present = |id: &str| -> Result<bool, DesignError> {
            match body.when.get(id) {
                None => Ok(true),
                Some(expr) => {
                    eval_param(expr, &params.numbers)
                        .map(|x| x != 0.0)
                        .map_err(|reason| DesignError::Binding {
                            instance: path.clone(),
                            element: id.to_string(),
                            field: "when".into(),
                            reason,
                        })
                }
            }
        };
        if self.out.components.len() + body.components.len() > MAX_ELEMENTS {
            return Err(DesignError::TooLarge);
        }

        for component in body.components {
            if !present(component.id())? {
                continue;
            }
            let mut el = component.clone();
            for binding in body.bindings.iter().filter(|b| b.element == component.id()) {
                let bad = |reason: String| DesignError::Binding {
                    instance: path.clone(),
                    element: binding.element.clone(),
                    field: binding.field.clone(),
                    reason,
                };
                let value = params.resolve(&binding.expr).map_err(bad)?;
                set_field(&mut el, &binding.field, value).map_err(bad)?;
            }
            let id = el.id_mut();
            *id = local(id);
            for net in el.nodes_mut() {
                *net = self.net(net, &path, &ports).into();
            }
            if let Some(control) = el.control_nodes_mut() {
                for net in control.iter_mut() {
                    *net = self.net(net, &path, &ports).into();
                }
            }
            if let Some(source) = el.control_source_mut() {
                *source = local(source).into();
            }
            if let CircuitElement::DigitalPin(DigitalPin {
                port: Some(port), ..
            }) = &mut el
            {
                *port = join(&path, port);
            }
            if let Some(expr) = el.expression_mut() {
                expr.rename(|net| self.net(net, &path, &ports), |source| local(source));
            }
            self.out.components.push(el);
        }
        for (id, part) in body.parts {
            self.out
                .parts
                .entry(local(id))
                .and_modify(|given| given.fill(part))
                .or_insert_with(|| part.clone());
        }

        self.stack.push(&instance.block);
        for child in body.instances {
            if !present(&child.id)? {
                continue;
            }
            self.expand(child, &path, &ports, &params)?;
        }
        self.stack.pop();
        Ok(())
    }

    /// The flat name of `net` as seen inside the scope at `path`.
    fn net(&self, net: &str, path: &str, ports: &HashMap<&str, String>) -> String {
        if let Some(bound) = ports.get(net) {
            return bound.clone();
        }
        let shared = net.strip_prefix(SHARED_NET).unwrap_or(net);
        if self.is_shared(shared) {
            return shared.to_string();
        }
        join(path, net)
    }

    /// Whether `net` is ground or a global: the same net in every scope.
    fn is_shared(&self, net: &str) -> bool {
        net == self.design.ground_node || self.design.globals.iter().any(|g| g == net)
    }
}

/// Takes out the sense source of each limited pin the picked variant leaves
/// open. Nothing else sits on its inside net, so it would float; the pin
/// carries no current.
fn drop_idle_senses(out: &mut Circuit, placed: &mut [Placed]) {
    if placed.iter().all(|p| p.sense.is_empty()) {
        return;
    }
    let mut uses: HashMap<String, usize> = HashMap::new();
    for net in out.components.iter().flat_map(CircuitElement::nodes) {
        *uses.entry(net.to_string()).or_default() += 1;
    }
    // Innermost first: a module's pin is open when the only thing on it was
    // a source taken out inside. A source and its inside net share a name.
    let mut outside: HashMap<String, String> = HashMap::new();
    for p in placed.iter_mut().rev() {
        for (pin, sense) in &mut p.sense {
            if let Some(id) = sense.take_if(|id| uses.get(id.as_str()) == Some(&1)) {
                let net = p.nets[pin].clone();
                uses.entry(net.clone()).and_modify(|n| *n -= 1);
                outside.insert(id, net);
            }
        }
    }
    if outside.is_empty() {
        return;
    }
    out.components.retain(|c| !outside.contains_key(c.id()));
    // What only reads the net (a control or an expression) reads the pin.
    let settle = |net: &str| -> String {
        let mut net = net;
        while let Some(next) = outside.get(net) {
            net = next;
        }
        net.to_string()
    };
    for el in &mut out.components {
        for net in el.control_nodes_mut().into_iter().flatten() {
            *net = settle(net.as_str()).into();
        }
        if let Some(expr) = el.expression_mut() {
            expr.rename(settle, |source| source.to_string());
        }
    }
    for net in placed.iter_mut().flat_map(|p| p.nets.values_mut()) {
        *net = settle(net);
    }
}

/// Ties each open pin its part uses to ground through a pin's leakage, so it
/// has a voltage. One nothing is on is at ground, for the limits that name it.
///
/// The leakage is a conductance reading its own voltage, not a [`Resistor`]:
/// it is no part to rate, makes no noise, and sets no time constant.
///
/// [`Resistor`]: crate::element::Resistor
fn tie_open_pins(out: &mut Circuit, placed: &mut [Placed], open: &[(String, String)]) {
    if open.is_empty() {
        return;
    }
    let used: HashSet<String> = out
        .components
        .iter()
        .flat_map(|c| c.all_nodes().into_iter().map(ToString::to_string))
        .collect();
    let ground = out.ground_node.clone();
    for (path, port) in open {
        let net = join(path, port);
        if used.contains(&net) {
            let ends = [net.into(), ground.clone().into()];
            out.components
                .push(CircuitElement::Vccs(crate::element::Vccs {
                    id: join(path, &format!("~{port}~open")),
                    nodes: ends.clone(),
                    control_nodes: ends,
                    gm: OPEN_PIN_LEAKAGE,
                }));
        } else {
            for pin in placed.iter_mut().flat_map(|p| p.nets.values_mut()) {
                if *pin == net {
                    pin.clone_from(&ground);
                }
            }
        }
    }
}

/// `block`'s parameter declarations hold: identifier names, not reserved,
/// unique without case, finite defaults inside their ranges.
pub(crate) fn check_params(name: &str, block: &Block) -> Result<(), DesignError> {
    let mut seen = HashSet::new();
    for (param, decl) in &block.params {
        let bad = |reason: &str| DesignError::BadParam {
            block: name.to_string(),
            param: param.clone(),
            reason: reason.to_string(),
        };
        let mut chars = param.chars();
        let ident = chars
            .next()
            .is_some_and(|c| c.is_ascii_alphabetic() || c == '_')
            && chars.all(|c| c.is_ascii_alphanumeric() || c == '_');
        if !ident {
            return Err(bad("isn't a name: use letters, digits and `_`"));
        }
        let lower = param.to_ascii_lowercase();
        if matches!(lower.as_str(), "pi" | "time") {
            return Err(bad("is reserved in expressions"));
        }
        if !seen.insert(lower) {
            return Err(bad("repeats another parameter's name"));
        }
        let ranged = decl.min.is_some() || decl.max.is_some();
        match &decl.default {
            ParamValue::Number(default) => {
                if !decl.choices.is_empty() {
                    return Err(bad("has choices but a number default"));
                }
                if !default.is_finite() {
                    return Err(bad("has a default that isn't finite"));
                }
                if decl.min.is_some_and(f64::is_nan) || decl.max.is_some_and(f64::is_nan) {
                    return Err(bad("has a NaN bound"));
                }
                if let (Some(min), Some(max)) = (decl.min, decl.max) {
                    if min > max {
                        return Err(bad("has min above max"));
                    }
                }
                if decl.min.is_some_and(|m| *default < m) || decl.max.is_some_and(|m| *default > m)
                {
                    return Err(bad("has its default outside its range"));
                }
            }
            ParamValue::Bool(_) if ranged || !decl.choices.is_empty() => {
                return Err(bad("is a yes or no, so it takes no range or choices"));
            }
            ParamValue::Bool(_) => {}
            ParamValue::Expr(default) => {
                if decl.choices.is_empty() {
                    return Err(bad("has a text default but no choices"));
                }
                if ranged {
                    return Err(bad("is a choice, so it takes no range"));
                }
                if !decl.choices.contains(default) {
                    return Err(bad("has a default that isn't one of its choices"));
                }
            }
        }
    }
    for derived in block.derived.keys() {
        let lower = derived.to_ascii_lowercase();
        let ident = lower
            .chars()
            .next()
            .is_some_and(|c| c.is_ascii_alphabetic() || c == '_')
            && lower.chars().all(|c| c.is_ascii_alphanumeric() || c == '_');
        if !ident || matches!(lower.as_str(), "pi" | "time") || !seen.insert(lower) {
            return Err(DesignError::BadParam {
                block: name.to_string(),
                param: derived.clone(),
                reason: "is derived, and needs a name no parameter has".into(),
            });
        }
    }
    Ok(())
}

/// The parameters in force inside an instance: numbers (bools as 1 or 0)
/// for expressions, and the choices as text.
#[derive(Debug, Clone, Default)]
pub(crate) struct Scope {
    pub(crate) numbers: HashMap<String, f64>,
    pub(crate) texts: HashMap<String, String>,
}

/// What a binding's expression comes to.
pub(crate) enum Resolved {
    Number(f64),
    Text(String),
}

impl Scope {
    /// `block`'s defaults, and its derived values worked out from them.
    #[cfg_attr(not(feature = "library"), allow(dead_code))]
    pub(crate) fn defaults(block: &Block) -> Result<Scope, String> {
        let mut scope = Scope::default();
        for (name, p) in &block.params {
            scope.set(name, &p.default);
        }
        scope.derive(&block.derived)?;
        Ok(scope)
    }

    fn set(&mut self, name: &str, value: &ParamValue) {
        let key = name.to_ascii_lowercase();
        match value {
            ParamValue::Number(x) => {
                self.numbers.insert(key, *x);
            }
            ParamValue::Bool(b) => {
                self.numbers.insert(key, f64::from(u8::from(*b)));
            }
            ParamValue::Expr(t) => {
                self.texts.insert(key, t.clone());
            }
        }
    }

    /// Works out `derived` in whatever order they need one another.
    pub(crate) fn derive(&mut self, derived: &BTreeMap<String, String>) -> Result<(), String> {
        let mut todo: Vec<(&String, &String)> = derived.iter().collect();
        while !todo.is_empty() {
            let before = todo.len();
            let mut last = String::new();
            todo.retain(|(name, expr)| match self.resolve(expr) {
                Ok(Resolved::Number(x)) => {
                    self.numbers.insert(name.to_ascii_lowercase(), x);
                    false
                }
                Ok(Resolved::Text(t)) => {
                    self.texts.insert(name.to_ascii_lowercase(), t);
                    false
                }
                Err(e) => {
                    last = format!("`{name}`: {e}");
                    true
                }
            });
            if todo.len() == before {
                return Err(last);
            }
        }
        Ok(())
    }

    /// `expr` with these parameters: a choice's text when it is just that
    /// choice's name, otherwise a number.
    pub(crate) fn resolve(&self, expr: &str) -> Result<Resolved, String> {
        let text = expr.trim();
        let inner = text
            .strip_prefix('{')
            .and_then(|t| t.strip_suffix('}'))
            .unwrap_or(text)
            .trim();
        if let Some(t) = self.texts.get(&inner.to_ascii_lowercase()) {
            return Ok(Resolved::Text(t.clone()));
        }
        eval_param(expr, &self.numbers).map(Resolved::Number)
    }
}

/// `instance`'s parameters: `block`'s defaults, overridden by what the
/// instance sets (each read in its parent's scope), then `block`'s derived
/// values.
fn instance_params(
    block: &Block,
    instance: &Instance,
    path: &str,
    parent: &Scope,
) -> Result<Scope, DesignError> {
    let mut scope = Scope::default();
    // Most blocks take no parameters: skip the work below.
    if block.params.is_empty() && block.derived.is_empty() && instance.params.is_empty() {
        return Ok(scope);
    }
    for (name, p) in &block.params {
        scope.set(name, &p.default);
    }
    let mut set = HashSet::new();
    for (name, given) in &instance.params {
        let Some(decl) = block
            .params
            .iter()
            .find(|(declared, _)| declared.eq_ignore_ascii_case(name))
            .map(|(_, p)| p)
        else {
            return Err(DesignError::UnknownParam {
                instance: path.to_string(),
                block: instance.block.clone(),
                param: name.clone(),
            });
        };
        if decl.fixed {
            return Err(DesignError::FixedParam {
                instance: path.to_string(),
                block: instance.block.clone(),
                param: name.clone(),
            });
        }
        let bad = |reason: String| DesignError::ParamValue {
            instance: path.to_string(),
            param: name.clone(),
            reason,
        };
        if !set.insert(name.to_ascii_lowercase()) {
            return Err(bad("is set twice, in different case".into()));
        }
        let value = match (&decl.default, given) {
            // A choice: one of its names, or a parent's choice passed down.
            (ParamValue::Expr(_), ParamValue::Expr(e)) => {
                let choice = match parent.resolve(e) {
                    Ok(Resolved::Text(t)) => t,
                    _ => e.trim().to_string(),
                };
                if !decl.choices.contains(&choice) {
                    return Err(bad(format!(
                        "is `{choice}`, not one of {}",
                        decl.choices.join(", ")
                    )));
                }
                ParamValue::Expr(choice)
            }
            (ParamValue::Expr(_), _) => return Err(bad("takes one of its choices".into())),
            (ParamValue::Bool(_), ParamValue::Bool(b)) => ParamValue::Bool(*b),
            (ParamValue::Bool(_), other) => {
                let x = match other {
                    ParamValue::Number(x) => *x,
                    ParamValue::Expr(e) => eval_param(e, &parent.numbers).map_err(bad)?,
                    ParamValue::Bool(_) => unreachable!("matched above"),
                };
                if !(x == 0.0 || x == 1.0) {
                    return Err(bad(format!("is {x}, not a yes or no")));
                }
                ParamValue::Bool(x == 1.0)
            }
            (ParamValue::Number(_), ParamValue::Bool(_)) => {
                return Err(bad("is a number, not a yes or no".into()))
            }
            (ParamValue::Number(_), given) => {
                let value = match given {
                    ParamValue::Number(x) if x.is_finite() => *x,
                    ParamValue::Number(x) => return Err(bad(format!("is {x}"))),
                    ParamValue::Expr(expr) => eval_param(expr, &parent.numbers).map_err(bad)?,
                    ParamValue::Bool(_) => unreachable!("matched above"),
                };
                if decl.min.is_some_and(|min| value < min)
                    || decl.max.is_some_and(|max| value > max)
                {
                    return Err(DesignError::ParamOutOfRange {
                        instance: path.to_string(),
                        param: name.clone(),
                        value: value.to_string(),
                        min: decl.min.unwrap_or(f64::NEG_INFINITY).to_string(),
                        max: decl.max.unwrap_or(f64::INFINITY).to_string(),
                    });
                }
                ParamValue::Number(value)
            }
        };
        scope.set(name, &value);
    }
    scope
        .derive(&block.derived)
        .map_err(|reason| DesignError::ParamValue {
            instance: path.to_string(),
            param: "derived".into(),
            reason,
        })?;
    Ok(scope)
}

/// The value of parameter expression `expr` (with or without `{…}`) with
/// `scope`'s parameters: a constant, so it may not read a voltage, a
/// current or the time.
pub(crate) fn eval_param(expr: &str, scope: &HashMap<String, f64>) -> Result<f64, String> {
    let text = expr.trim();
    let text = text
        .strip_prefix('{')
        .and_then(|t| t.strip_suffix('}'))
        .unwrap_or(text);
    let parsed = crate::expression::Expression::parse_with(text, &|name| scope.get(name).copied())
        .map_err(|e| e.to_string())?;
    if !parsed.variables().is_empty() {
        return Err(format!(
            "`{text}` reads a voltage, current or time; a parameter is a constant"
        ));
    }
    let value = parsed.evaluate(&[]);
    if value.is_finite() {
        Ok(value)
    } else {
        Err(format!("`{text}` is {value}"))
    }
}

/// Sets `target`'s `field` (as in its JSON, `.` into nested tables) to
/// `value`, through its serde form, so it works for every element and for
/// part data without a setter each. A missing table on the way (a `model`
/// left out) is created, and must then deserialise with only what's in it.
#[cfg(feature = "serde")]
fn set_field<T>(target: &mut T, field: &str, value: Resolved) -> Result<(), String>
where
    T: serde::Serialize + serde::de::DeserializeOwned,
{
    use serde_json::{Map, Value};
    fn put(slot: &mut Value, path: &[&str], value: Value) -> Result<(), String> {
        if slot.is_null() {
            *slot = Value::Object(Map::new());
        }
        let Value::Object(table) = slot else {
            return Err(format!("isn't a field: `{}` is inside a value", path[0]));
        };
        let (&first, rest) = path.split_first().ok_or("names no field")?;
        if !rest.is_empty() {
            return put(table.entry(first).or_insert(Value::Null), rest, value);
        }
        table.insert(first.to_string(), value);
        Ok(())
    }
    let value = match value {
        Resolved::Number(x) => Value::from(x),
        Resolved::Text(t) => Value::String(t),
    };
    let mut json = serde_json::to_value(&*target).map_err(|e| e.to_string())?;
    let path: Vec<&str> = field.split('.').collect();
    // Only the element's own: `ratings.id` is a drain current.
    if matches!(path[0], "id" | "type" | "nodes") {
        return Err("can't be set from a parameter".into());
    }
    put(&mut json, &path, value.clone())?;
    let updated: T = serde_json::from_value(json).map_err(|e| format!("doesn't fit: {e}"))?;
    // A field the target doesn't have is dropped on the way back: refuse
    // it, so a misspelt field is an error rather than a no-op.
    let back = serde_json::to_value(&updated).map_err(|e| e.to_string())?;
    let landed = path.iter().try_fold(&back, |v, k| v.get(k));
    let same = match (landed, &value) {
        (Some(Value::Number(a)), Value::Number(b)) => a.as_f64() == b.as_f64(),
        (Some(a), b) => a == b,
        (None, _) => false,
    };
    if !same {
        return Err("names no field it can hold".into());
    }
    *target = updated;
    Ok(())
}

#[cfg(not(feature = "serde"))]
fn set_field<T>(_: &mut T, _: &str, _: Resolved) -> Result<(), String> {
    Err("needs the `serde` feature".into())
}

/// `x` as a part's value text: `220`, `4.7k`, `100n`, `2.2M`.
pub(crate) fn si_text(x: f64) -> String {
    const PREFIXES: [(f64, &str); 9] = [
        (1e12, "T"),
        (1e9, "G"),
        (1e6, "M"),
        (1e3, "k"),
        (1.0, ""),
        (1e-3, "m"),
        (1e-6, "u"),
        (1e-9, "n"),
        (1e-12, "p"),
    ];
    if x == 0.0 || !x.is_finite() {
        return x.to_string();
    }
    let (scale, prefix) = PREFIXES
        .iter()
        // On the value as printed, so 999999.99 is `1M`, not `1000k`.
        .find(|(scale, _)| (x.abs() / scale * 1e4).round() >= 1e4)
        .copied()
        .unwrap_or((1e-12, "p"));
    let digits = format!("{:.4}", x / scale);
    let digits = digits.trim_end_matches('0').trim_end_matches('.');
    format!("{digits}{prefix}")
}

fn join(path: &str, name: &str) -> String {
    if path.is_empty() {
        name.to_string()
    } else {
        format!("{path}{PATH_SEPARATOR}{name}")
    }
}

/// Every variant has the block's ports, and no variant reuses the name of
/// the block's own body.
fn check_variants(name: &str, block: &Block) -> Result<(), DesignError> {
    // Just the block's own body: only its primary to check.
    if block.variants.is_empty() {
        return match block.primary.as_deref() {
            Some(p) if !block.components.iter().any(|c| c.id() == p) => Err(DesignError::Primary {
                block: name.to_string(),
                variant: block.base_variant_name().to_string(),
                reason: format!("names `{p}`, which isn't an element of it"),
            }),
            _ => Ok(()),
        };
    }
    let bodies = std::iter::once(block.base_variant_name())
        .chain(block.variants.keys().map(String::as_str))
        .filter_map(|v| block.variant(v).map(|b| (v, b)))
        // An unread vendor model has no elements to check yet.
        .filter(|(_, b)| !b.is_unloaded());
    let any_primary = bodies.clone().any(|(_, b)| b.primary.is_some());
    for (variant, body) in bodies {
        let bad = |reason: String| DesignError::Primary {
            block: name.to_string(),
            variant: variant.to_string(),
            reason,
        };
        match body.primary {
            Some(p) if !body.components.iter().any(|c| c.id() == p) => {
                return Err(bad(format!("names `{p}`, which isn't an element of it")));
            }
            // A vendor's file names no primary, and whether it has been read
            // doesn't change what the other variants need.
            None if any_primary && body.model_ref.is_none() => {
                return Err(bad("has no primary, though another variant has".into()));
            }
            _ => {}
        }
    }
    for (variant, body) in &block.variants {
        if *variant == block.base_variant_name() {
            return Err(DesignError::DuplicateId {
                id: variant.clone(),
                scope: format!("the variants of block `{name}`"),
            });
        }
        if body.ports != block.ports {
            return Err(DesignError::VariantPorts {
                block: name.to_string(),
                variant: variant.clone(),
                expected: block.ports.clone(),
                got: body.ports.clone(),
            });
        }
    }
    Ok(())
}

fn check_unique(
    components: &[CircuitElement],
    instances: &[Instance],
    scope: impl Fn() -> String,
) -> Result<(), DesignError> {
    let ids = components
        .iter()
        .map(CircuitElement::id)
        .chain(instances.iter().map(|i| i.id.as_str()));
    // A scope that small is cheaper to scan than to hash.
    let small = components.len() + instances.len() <= 16;
    let mut seen = HashSet::new();
    for (i, id) in ids.clone().enumerate() {
        let repeat = if small {
            ids.clone().take(i).any(|earlier| earlier == id)
        } else {
            !seen.insert(id)
        };
        if repeat {
            return Err(DesignError::DuplicateId {
                id: id.to_string(),
                scope: scope(),
            });
        }
    }
    Ok(())
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::element::{Cccs, Resistor, Vcvs};

    #[test]
    fn nan_bounds_and_infinite_defaults_are_refused() {
        let ports = ["A".to_string(), "B".to_string()];
        let limit = Limit::voltage("A", "B", f64::NAN);
        assert_eq!(limit.problem(&ports).as_deref(), Some("has a NaN bound"));
        for param in [
            BlockParam::new(f64::INFINITY),
            BlockParam::new(1.0).with_range(f64::NAN, 2.0),
        ] {
            let block = Block {
                params: [("r".to_string(), param)].into(),
                ..Block::default()
            };
            assert!(matches!(
                check_params("B", &block),
                Err(DesignError::BadParam { .. })
            ));
        }
    }

    #[test]
    fn si_text_picks_its_prefix_after_rounding() {
        assert_eq!(si_text(999_999.99), "1M");
        assert_eq!(si_text(4700.0), "4.7k");
        assert_eq!(si_text(999.0), "999");
        assert_eq!(si_text(0.000_999_999_99), "1m");
    }

    fn r(id: &str, a: &str, b: &str) -> CircuitElement {
        CircuitElement::Resistor(Resistor {
            id: id.into(),
            nodes: [a.into(), b.into()],
            resistance: 1e3,
        })
    }

    /// `stage(p, q)` holds `inner(a, b)` plus R3; `inner` is a two-resistor
    /// chain through a local `mid`. Same shape as the SPICE source-map test.
    fn nested() -> Circuit {
        let mut c = Circuit::new("0", vec![r("R9", "out", "0")]);
        c.blocks.insert(
            "inner".into(),
            Block {
                ports: vec!["a".into(), "b".into()],
                components: vec![r("R1", "a", "mid"), r("R2", "mid", "b")],
                ..Block::default()
            },
        );
        c.blocks.insert(
            "stage".into(),
            Block {
                ports: vec!["p".into(), "q".into()],
                components: vec![r("R3", "n", "q")],
                instances: vec![Instance::new("X2", "inner", ["p", "n"])],
                ..Block::default()
            },
        );
        c.instances
            .push(Instance::new("X1", "stage", ["in", "out"]));
        c
    }

    fn summary(c: &Circuit) -> Vec<(String, Vec<String>)> {
        c.components
            .iter()
            .map(|e| {
                let nodes = e.nodes().iter().map(|n| n.to_string()).collect();
                (e.id().to_string(), nodes)
            })
            .collect()
    }

    fn s(v: &[&str]) -> Vec<String> {
        v.iter().map(|x| x.to_string()).collect()
    }

    #[test]
    fn nested_instances_flatten_with_path_prefixes() {
        let flat = nested().flatten().unwrap();
        assert!(flat.is_flat() && flat.blocks.is_empty());
        assert_eq!(
            summary(&flat),
            vec![
                ("R9".into(), s(&["out", "0"])),
                ("X1.R3".into(), s(&["X1.n", "out"])),
                ("X1.X2.R1".into(), s(&["in", "X1.X2.mid"])),
                ("X1.X2.R2".into(), s(&["X1.X2.mid", "X1.n"])),
            ]
        );
    }

    #[test]
    fn a_flat_circuit_is_borrowed() {
        let c = Circuit::new("0", vec![r("R1", "a", "0")]);
        assert!(matches!(c.flattened().unwrap(), Cow::Borrowed(_)));
        assert_eq!(c.flatten().unwrap(), c);
    }

    #[test]
    fn ground_and_globals_are_never_prefixed() {
        let mut c = Circuit::new("gnd", vec![]);
        c.globals.push("vcc".into());
        c.blocks.insert(
            "b".into(),
            Block {
                components: vec![r("R1", "vcc", "gnd")],
                ..Block::default()
            },
        );
        c.instances
            .push(Instance::new("X1", "b", Vec::<String>::new()));
        let flat = c.flatten().unwrap();
        assert_eq!(flat.components[0].nodes(), ["vcc", "gnd"]);
        assert_eq!(flat.globals, ["vcc"]);
    }

    #[test]
    fn controlled_sources_follow_the_prefix() {
        let mut c = Circuit::new("0", vec![]);
        c.blocks.insert(
            "b".into(),
            Block {
                ports: vec!["in".into()],
                components: vec![
                    CircuitElement::Vcvs(Vcvs {
                        id: "E1".into(),
                        nodes: ["o".into(), "0".into()],
                        control_nodes: ["in".into(), "x".into()],
                        gain: 2.0,
                    }),
                    CircuitElement::Cccs(Cccs {
                        id: "F1".into(),
                        nodes: ["o".into(), "0".into()],
                        control_source: "E1".into(),
                        alpha: 1.0,
                    }),
                ],
                ..Block::default()
            },
        );
        c.instances.push(Instance::new("X1", "b", ["top"]));
        let flat = c.flatten().unwrap();
        assert_eq!(flat.components[0].all_nodes(), ["X1.o", "0", "top", "X1.x"]);
        match &flat.components[1] {
            CircuitElement::Cccs(Cccs { control_source, .. }) => {
                assert_eq!(control_source, "X1.E1")
            }
            other => panic!("unexpected {other:?}"),
        }
    }

    #[test]
    fn parts_get_the_element_prefix() {
        let mut c = nested();
        let part = Part {
            footprint: Some("R_0603".into()),
            ..Part::default()
        };
        c.blocks
            .get_mut("inner")
            .unwrap()
            .parts
            .insert("R1".into(), part.clone());
        c.parts.insert("R9".into(), part.clone());
        let flat = c.flatten().unwrap();
        assert_eq!(flat.parts.get("X1.X2.R1"), Some(&part));
        assert_eq!(flat.parts.get("R9"), Some(&part));
    }

    #[test]
    fn unknown_block_names_the_instance_path() {
        let mut c = nested();
        c.blocks.remove("inner");
        assert_eq!(
            c.flatten(),
            Err(DesignError::UnknownBlock {
                instance: "X1.X2".into(),
                block: "inner".into()
            })
        );
    }

    #[test]
    fn port_count_mismatch_is_an_error() {
        let mut c = nested();
        c.instances[0].nodes.pop();
        assert!(matches!(
            c.flatten(),
            Err(DesignError::PortCount {
                expected: 2,
                got: 1,
                ..
            })
        ));
    }

    #[test]
    fn recursion_is_an_error() {
        let mut c = nested();
        c.blocks
            .get_mut("inner")
            .unwrap()
            .instances
            .push(Instance::new("X9", "stage", ["a", "b"]));
        assert!(matches!(
            c.flatten(),
            Err(DesignError::RecursiveBlock { block, .. }) if block == "stage"
        ));
    }

    #[test]
    fn a_block_used_twice_is_not_recursion() {
        let mut c = nested();
        c.instances
            .push(Instance::new("X3", "stage", ["in", "out2"]));
        let flat = c.flatten().unwrap();
        assert_eq!(flat.components.len(), 7);
    }

    /// Block `w`: ten resistors and ten copies of `child`, with seven empty
    /// blocks beside it, so the size bound passes `MAX_ELEMENTS` and the
    /// exact count runs.
    fn wide(child: Instance) -> Circuit {
        let mut c = Circuit::new("0", vec![]);
        c.blocks.insert(
            "w".into(),
            Block {
                ports: vec!["a".into()],
                components: (0..10).map(|k| r(&format!("R{k}"), "a", "0")).collect(),
                instances: (0..10)
                    .map(|k| Instance {
                        id: format!("X{k}"),
                        ..child.clone()
                    })
                    .collect(),
                ..Block::default()
            },
        );
        for k in 0..7 {
            c.blocks.insert(format!("f{k}"), Block::default());
        }
        c.instances.push(Instance::new("X1", "w", ["n"]));
        c
    }

    #[test]
    fn the_exact_count_skips_what_expansion_refuses() {
        let mut unknown_variant = Instance::new("X", "f0", Vec::<String>::new());
        unknown_variant.variant = Some("nope".into());
        for child in [
            Instance::new("X", "nosuch", ["a"]),
            Instance::new("X", "w", ["a"]),
            unknown_variant,
        ] {
            let c = wide(child);
            assert!(c.size_bound() > MAX_ELEMENTS);
            let e = c.flatten().unwrap_err();
            assert!(!matches!(e, DesignError::TooLarge), "{e}");
        }
    }

    #[test]
    fn a_design_too_large_is_refused_before_it_is_built() {
        // b0 holds ten b1, each ten b2, … eight levels of ten resistors.
        let mut c = Circuit::new("0", vec![]);
        for k in 0..8 {
            c.blocks.insert(
                format!("b{k}"),
                Block {
                    ports: vec!["a".into()],
                    components: (0..10).map(|j| r(&format!("R{j}"), "a", "0")).collect(),
                    instances: if k < 7 {
                        (0..10)
                            .map(|j| Instance::new(format!("X{j}"), format!("b{}", k + 1), ["a"]))
                            .collect()
                    } else {
                        vec![]
                    },
                    ..Block::default()
                },
            );
        }
        c.instances.push(Instance::new("X1", "b0", ["n"]));
        assert!(matches!(c.flatten(), Err(DesignError::TooLarge)));
    }

    #[test]
    fn a_case_and_heatsink_path_adds_up() {
        let t = Thermal {
            rth_jc: Some(2.0),
            rth_ca: Some(30.0),
            ..Thermal::default()
        };
        assert_eq!(t.resistance(), Some(32.0));
    }

    #[test]
    fn a_primary_that_isnt_in_a_plain_block_is_refused() {
        let mut c = nested();
        c.blocks.get_mut("inner").unwrap().primary = Some("NOPE".into());
        let e = c.flatten().unwrap_err();
        assert!(matches!(e, DesignError::Primary { .. }), "{e}");
    }

    #[test]
    fn the_size_bound_is_never_below_the_count() {
        let mut c = nested();
        c.instances
            .push(Instance::new("X3", "stage", ["in", "out2"]));
        let flat = c.flatten().unwrap();
        assert!(c.size_bound() >= flat.components.len());
    }

    #[test]
    fn duplicate_ids_in_one_scope_are_an_error() {
        let mut c = nested();
        c.instances.push(Instance::new("R9", "inner", ["a", "b"]));
        assert!(matches!(
            c.flatten(),
            Err(DesignError::DuplicateId { id, .. }) if id == "R9"
        ));
        // Past 16 ids the check hashes instead of scanning: same answer.
        for k in 0..20 {
            c.components.push(r(&format!("RX{k}"), "a", "b"));
        }
        assert!(matches!(
            c.flatten(),
            Err(DesignError::DuplicateId { id, .. }) if id == "R9"
        ));
    }

    #[test]
    fn duplicate_ids_inside_a_block_name_the_block() {
        // An instance in `stage` reusing a component's id clashes in the
        // block's own scope, before any prefix is applied.
        let mut c = nested();
        c.blocks
            .get_mut("stage")
            .unwrap()
            .instances
            .push(Instance::new("R3", "inner", ["p", "q"]));
        let err = c.flatten().unwrap_err();
        assert_eq!(
            err,
            DesignError::DuplicateId {
                id: "R3".into(),
                scope: "block `stage`".into(),
            }
        );
        assert_eq!(err.to_string(), "id `R3` is used twice in block `stage`");
    }

    #[test]
    fn nets_lists_the_top_level() {
        assert_eq!(nested().nets(), ["0", "in", "out"]);
    }

    #[cfg(feature = "serde")]
    #[test]
    fn serde_round_trips_and_flat_json_is_unchanged() {
        let mut c = nested();
        c.parts.insert(
            "R9".into(),
            Part {
                reference: Some("R1".into()),
                ..Part::default()
            },
        );
        let json = serde_json::to_string(&c).unwrap();
        let back: Circuit = serde_json::from_str(&json).unwrap();
        assert_eq!(back, c);

        let flat = Circuit::new("0", vec![r("R1", "a", "0")]);
        let json = serde_json::to_value(&flat).unwrap();
        let keys: Vec<_> = json.as_object().unwrap().keys().collect();
        assert_eq!(keys, ["components", "ground_node"]);
        let old = r#"{"ground_node":"0","components":[{"type":"resistor","id":"R1","nodes":["a","0"],"resistance":1000.0}]}"#;
        assert_eq!(serde_json::from_str::<Circuit>(old).unwrap(), flat);
    }
}
