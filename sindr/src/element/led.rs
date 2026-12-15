//! A light-emitting diode, its forward drop set by its colour.

use crate::device_params;
use crate::error::SimError;
use crate::handle::NodeId;
use crate::stamp::stamp_diode_companion_at;

use super::{AcBias, AcStamp, Check, Conductance, DcStamp, Device, Report};
use crate::noise::NoiseSources;
use crate::ratings::{RatingKind, RatingProbe};

#[cfg(feature = "spice")]
use crate::spice::export::{shockley, Deck, ExportError};

/// LED. `nodes: [anode, cathode]`. Forward voltage drop depends on
/// `color` (e.g. `"red"` ≈ 1.8 V, `"blue"` ≈ 3.2 V).
#[cfg_attr(feature = "serde", derive(serde::Serialize, serde::Deserialize))]
#[cfg_attr(feature = "schemars", derive(schemars::JsonSchema))]
#[derive(Debug, Clone, PartialEq)]
pub struct Led {
    /// Unique component identifier.
    pub id: String,
    /// Terminals `[anode, cathode]`.
    pub nodes: [NodeId; 2],
    /// Emission colour, any case: `"red"`, `"orange"`, `"amber"`,
    /// `"yellow"`, `"green"`, `"blue"` or `"white"`
    /// ([`led::COLORS`](sindr_devices::led::COLORS)); sets the forward
    /// voltage drop. Any other name is red, and so is the default.
    #[cfg_attr(feature = "serde", serde(default = "red"))]
    pub color: String,
    /// Junction temperature (K), positive and finite. Default 300.15 K.
    /// Sets IS (SPICE temperature scaling) and the thermal voltage kT/q.
    #[cfg_attr(
        feature = "serde",
        serde(default = "super::default_junction_temperature")
    )]
    pub temperature: f64,
}

impl Device for Led {
    device_identity!();

    fn report(&self, r: &mut Report<'_>) {
        let params = crate::device_params::led(&self.color, self.temperature);
        let v = r.across(0, 1);
        r.port(&self.id, v, sindr_devices::diode::diode_current(v, &params));
    }

    fn linearise(&self, b: &AcBias<'_>) -> Vec<Conductance> {
        let params = device_params::led(&self.color, self.temperature);
        let (g_d, _) = sindr_devices::diode::diode_companion(b.across(), &params);
        b.two_terminal(g_d)
    }

    /// All of it is in [`linearise`](Device::linearise).
    fn stamp_ac(&self, _: &mut AcStamp<'_>) {}

    fn noise(&self, n: &mut NoiseSources<'_>) {
        let [a, b] = &self.nodes;
        let i = n.current(&self.id);
        n.shot(&self.id, "", [a, b], i);
    }

    fn needed_ratings(&self) -> &'static [RatingKind] {
        use RatingKind::*;
        &[ReverseVoltage, ForwardCurrent, Power]
    }

    fn rating(&self, kind: RatingKind, m: &RatingProbe<'_>) -> Option<f64> {
        m.junction_rating(kind)
    }

    fn stamp_dc(&self, s: &mut DcStamp<'_>) -> Result<(), SimError> {
        if let Some(vp) = s.v_prev {
            let params = device_params::led(&self.color, self.temperature);
            let nodes = s.nodes();
            stamp_diode_companion_at(s.system, nodes, vp, &params);
        }
        Ok(())
    }

    fn is_nonlinear(&self) -> bool {
        true
    }

    fn validate(&self) -> Result<(), SimError> {
        Check::new(&self.id).positive("temperature", self.temperature, " K")
    }

    #[cfg(feature = "spice")]
    fn spice_letter(&self) -> char {
        'D'
    }

    #[cfg(feature = "spice")]
    fn write_spice(&self, deck: &mut Deck<'_>, name: &str) -> Result<(), ExportError> {
        let mut model = shockley(crate::device_params::led(
            &self.color,
            sindr_devices::diode::T_NOM,
        ));
        // Away from 27 °C the card carries the colour's EG, which its IS
        // scales with; at 27 °C it reads as it always has.
        if (self.temperature - sindr_devices::diode::T_NOM).abs() > 1e-6 {
            model.eg = crate::device_params::led_color_eg(&self.color);
        }
        deck.diode(&self.id, name, &self.nodes, model, self.temperature)
    }
}

#[cfg(feature = "serde")]
fn red() -> String {
    "red".into()
}
