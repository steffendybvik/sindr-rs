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
//! never prefixed.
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
    /// optionally a range or [`final`](Param::fixed). Names are compared
    /// without case.
    #[cfg_attr(
        feature = "serde",
        serde(default, skip_serializing_if = "BTreeMap::is_empty")
    )]
    pub params: BTreeMap<String, Param>,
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
            });
        }
        self.variants.get(name).map(|v| VariantRef {
            ports: &v.ports,
            components: &v.components,
            instances: &v.instances,
            parts: &v.parts,
            bindings: &v.bindings,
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
}

/// One variant of a block, borrowed: [`Block::variant`].
#[derive(Debug, Clone, Copy)]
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
}

/// One placement of a [`Block`]: what an `X` line is in SPICE.
#[cfg_attr(feature = "serde", derive(serde::Serialize, serde::Deserialize))]
#[cfg_attr(feature = "schemars", derive(schemars::JsonSchema))]
#[derive(Debug, Clone, PartialEq)]
pub struct Instance {
    /// Instance id, unique in its scope (`"X1"`). Prefixes everything inside
    /// it when flattened.
    pub id: String,
    /// Name of the block it places, a key of [`Circuit::blocks`].
    pub block: String,
    /// The caller's nets, bound to [`Block::ports`] by position.
    pub nodes: Vec<String>,
    /// Which of the block's variants to place. `None` is the block's
    /// [`default_variant`](Block::default_variant).
    #[cfg_attr(
        feature = "serde",
        serde(default, skip_serializing_if = "Option::is_none")
    )]
    pub variant: Option<String>,
    /// Values for the block's [`params`](Block::params), by name: each an
    /// expression (`"220"`, `"4.7k"`, `"vdd * 2"`) read in the scope the
    /// instance sits in, so it can use its parent block's parameters.
    #[cfg_attr(
        feature = "serde",
        serde(default, skip_serializing_if = "BTreeMap::is_empty")
    )]
    pub params: BTreeMap<String, String>,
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
        }
    }

    /// This instance, setting the block's parameter `name` to `value`.
    #[must_use]
    pub fn with_param(self, name: impl Into<String>, value: f64) -> Self {
        // `f64`'s `Display` round-trips exactly.
        self.with_param_expr(name, value.to_string())
    }

    /// This instance, setting the block's parameter `name` to the
    /// expression `expr`, read in the instance's own scope.
    #[must_use]
    pub fn with_param_expr(mut self, name: impl Into<String>, expr: impl Into<String>) -> Self {
        self.params.insert(name.into(), expr.into());
        self
    }

    /// This instance, placing the block's variant `name`.
    #[must_use]
    pub fn with_variant(mut self, name: impl Into<String>) -> Self {
        self.variant = Some(name.into());
        self
    }
}

/// A parameter a [`Block`] declares, in [`Block::params`].
#[cfg_attr(feature = "serde", derive(serde::Serialize, serde::Deserialize))]
#[cfg_attr(feature = "schemars", derive(schemars::JsonSchema))]
#[derive(Debug, Clone, Default, PartialEq)]
#[non_exhaustive]
pub struct Param {
    /// Its value when an instance doesn't set it.
    pub default: f64,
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
        serde(default, rename = "final", skip_serializing_if = "std::ops::Not::not")
    )]
    pub fixed: bool,
    /// Its unit, for people and tools (`"V"`, `"ohm"`). Not checked.
    #[cfg_attr(
        feature = "serde",
        serde(default, skip_serializing_if = "Option::is_none")
    )]
    pub unit: Option<String>,
}

impl Param {
    /// A parameter defaulting to `default`, with no range.
    pub fn new(default: f64) -> Self {
        Self {
            default,
            ..Self::default()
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
    pub fn fixed(mut self) -> Self {
        self.fixed = true;
        self
    }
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
    /// An instance sets a parameter its block marks final.
    #[error("instance `{instance}` sets `{param}`, which block `{block}` fixes")]
    FinalParam {
        /// Full path of the instance.
        instance: String,
        /// The block it places.
        block: String,
        /// The parameter.
        param: String,
    },
    /// A parameter's value, or a binding's, can't be worked out, or is
    /// outside the parameter's range.
    #[error("instance `{instance}`: `{what}` {reason}")]
    Param {
        /// Full path of the instance.
        instance: String,
        /// The parameter, or the bound field (`R.resistance`).
        what: String,
        /// Why.
        reason: String,
    },
}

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
        Ok(self.flattened()?.into_owned())
    }

    /// [`flatten`](Self::flatten), borrowing `self` when it is already flat.
    ///
    /// # Errors
    ///
    /// As [`flatten`](Self::flatten).
    pub fn flattened(&self) -> Result<Cow<'_, Circuit>, DesignError> {
        if self.is_flat() {
            return Ok(Cow::Borrowed(self));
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
        };
        let top = HashMap::new();
        for instance in &self.instances {
            expander.expand(instance, "", &HashMap::new(), &top)?;
        }
        Ok(Cow::Owned(out))
    }
}

struct Expander<'a> {
    design: &'a Circuit,
    /// Blocks being expanded, outermost first: a repeat is recursion.
    stack: Vec<&'a str>,
    out: &'a mut Circuit,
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
        parent_params: &HashMap<String, f64>,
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
        if block.ports.len() != instance.nodes.len() {
            return Err(DesignError::PortCount {
                instance: path,
                block: instance.block.clone(),
                expected: block.ports.len(),
                got: instance.nodes.len(),
            });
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
        check_unique(body.components, body.instances, || {
            if block.variants.is_empty() {
                format!("block `{}`", instance.block)
            } else {
                format!("variant `{picked}` of block `{}`", instance.block)
            }
        })?;

        let ports: HashMap<&str, String> = block
            .ports
            .iter()
            .zip(&instance.nodes)
            .map(|(port, net)| (port.as_str(), self.net(net, parent, parent_ports)))
            .collect();
        let params = instance_params(block, instance, &path, parent_params)?;
        for binding in body.bindings {
            if !body.components.iter().any(|c| c.id() == binding.element) {
                return Err(DesignError::Param {
                    instance: path.clone(),
                    what: format!("{}.{}", binding.element, binding.field),
                    reason: "binds an element that isn't in the block".into(),
                });
            }
        }
        // A part that is one element keeps the instance's name: `D1`, not
        // `D1.D`, so results and its part data meet under one id.
        let single =
            block.part.is_some() && body.components.len() == 1 && body.instances.is_empty();
        if let Some(part) = &block.part {
            self.out.parts.insert(path.clone(), part.clone());
        }

        for component in body.components {
            let mut el = component.clone();
            for binding in body.bindings.iter().filter(|b| b.element == component.id()) {
                let what = || format!("{}.{}", binding.element, binding.field);
                let value =
                    eval_param(&binding.expr, &params).map_err(|reason| DesignError::Param {
                        instance: path.clone(),
                        what: what(),
                        reason,
                    })?;
                set_field(&mut el, &binding.field, value).map_err(|reason| DesignError::Param {
                    instance: path.clone(),
                    what: what(),
                    reason,
                })?;
            }
            let id = el.id_mut();
            *id = if single {
                path.clone()
            } else {
                join(&path, id)
            };
            for net in el.nodes_mut() {
                *net = self.net(net, &path, &ports).into();
            }
            if let Some(control) = el.control_nodes_mut() {
                for net in control.iter_mut() {
                    *net = self.net(net, &path, &ports).into();
                }
            }
            if let Some(source) = el.control_source_mut() {
                *source = join(&path, source).into();
            }
            if let CircuitElement::DigitalPin(DigitalPin {
                port: Some(port), ..
            }) = &mut el
            {
                *port = join(&path, port);
            }
            if let Some(expr) = el.expression_mut() {
                expr.rename(
                    |net| self.net(net, &path, &ports),
                    |source| join(&path, source),
                );
            }
            self.out.components.push(el);
        }
        for (id, part) in body.parts {
            self.out.parts.insert(join(&path, id), part.clone());
        }

        self.stack.push(&instance.block);
        for child in body.instances {
            self.expand(child, &path, &ports, &params)?;
        }
        self.stack.pop();
        Ok(())
    }

    /// The flat name of `net` as seen inside the scope at `path`.
    fn net(&self, net: &str, path: &str, ports: &HashMap<&str, String>) -> String {
        if net == self.design.ground_node || self.design.globals.iter().any(|g| g == net) {
            return net.to_string();
        }
        match ports.get(net) {
            Some(bound) => bound.clone(),
            None => join(path, net),
        }
    }
}

/// `instance`'s parameter values: `block`'s defaults, overridden by what
/// the instance sets, each read in its parent's scope `parent`.
fn instance_params(
    block: &Block,
    instance: &Instance,
    path: &str,
    parent: &HashMap<String, f64>,
) -> Result<HashMap<String, f64>, DesignError> {
    let mut params: HashMap<String, f64> = block
        .params
        .iter()
        .map(|(name, p)| (name.to_ascii_lowercase(), p.default))
        .collect();
    for (name, expr) in &instance.params {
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
            return Err(DesignError::FinalParam {
                instance: path.to_string(),
                block: instance.block.clone(),
                param: name.clone(),
            });
        }
        let bad = |reason: String| DesignError::Param {
            instance: path.to_string(),
            what: name.clone(),
            reason,
        };
        let value = eval_param(expr, parent).map_err(bad)?;
        if decl.min.is_some_and(|min| value < min) || decl.max.is_some_and(|max| value > max) {
            return Err(bad(format!(
                "is {value}, outside {}..={}",
                decl.min.unwrap_or(f64::NEG_INFINITY),
                decl.max.unwrap_or(f64::INFINITY)
            )));
        }
        params.insert(name.to_ascii_lowercase(), value);
    }
    Ok(params)
}

/// The value of parameter expression `expr` (with or without `{…}`) with
/// `scope`'s parameters: a constant, so it may not read a voltage, a
/// current or the time.
fn eval_param(expr: &str, scope: &HashMap<String, f64>) -> Result<f64, String> {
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

/// Sets `element`'s `field` (as in its JSON, `.` into nested tables) to
/// `value`, through its serde form, so it works for every element without a
/// setter each. A missing table on the way (a `model` left out) is created,
/// and must then deserialise with only what's in it.
#[cfg(feature = "serde")]
fn set_field(element: &mut CircuitElement, field: &str, value: f64) -> Result<(), String> {
    use serde_json::{Map, Value};
    fn put(slot: &mut Value, path: &[&str], value: f64) -> Result<(), String> {
        if slot.is_null() {
            *slot = Value::Object(Map::new());
        }
        let Value::Object(table) = slot else {
            return Err(format!("isn't a field: `{}` is inside a value", path[0]));
        };
        match path {
            [last] => {
                if matches!(*last, "id" | "type" | "nodes") {
                    return Err("can't be set from a parameter".into());
                }
                table.insert((*last).to_string(), Value::from(value));
                Ok(())
            }
            [first, rest @ ..] => put(table.entry(*first).or_insert(Value::Null), rest, value),
            [] => Err("names no field".into()),
        }
    }
    let mut json = serde_json::to_value(&*element).map_err(|e| e.to_string())?;
    let path: Vec<&str> = field.split('.').collect();
    put(&mut json, &path, value)?;
    *element = serde_json::from_value(json).map_err(|e| format!("doesn't fit the element: {e}"))?;
    Ok(())
}

#[cfg(not(feature = "serde"))]
fn set_field(_: &mut CircuitElement, _: &str, _: f64) -> Result<(), String> {
    Err("needs the `serde` feature".into())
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
    let mut seen = HashSet::new();
    let ids = components
        .iter()
        .map(CircuitElement::id)
        .chain(instances.iter().map(|i| i.id.as_str()));
    for id in ids {
        if !seen.insert(id) {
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

    #[test]
    fn duplicate_ids_in_one_scope_are_an_error() {
        let mut c = nested();
        c.instances.push(Instance::new("R9", "inner", ["a", "b"]));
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
