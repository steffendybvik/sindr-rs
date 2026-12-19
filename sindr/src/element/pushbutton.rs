//! A momentary pushbutton, pressed or released.

use crate::error::SimError;
use crate::handle::NodeId;
use crate::stamp::{stamp_resistor_at, SWITCH_R_CLOSED, SWITCH_R_OPEN};

use super::{AcStamp, DcStamp, Device, Report};

#[cfg(feature = "spice")]
use crate::spice::export::{num, switch_resistance, Deck, ExportError};

/// Pushbutton (momentary switch): identical behaviour to Switch.
/// When closed = true, current flows; when false, open circuit.
#[cfg_attr(feature = "serde", derive(serde::Serialize, serde::Deserialize))]
#[cfg_attr(feature = "schemars", derive(schemars::JsonSchema))]
#[derive(Debug, Clone, PartialEq)]
pub struct Pushbutton {
    /// Unique component identifier.
    pub id: String,
    /// Terminals `[a, b]`.
    pub nodes: [NodeId; 2],
    /// When true the button conducts (pressed); when false it is open.
    /// Default open (not pressed).
    #[cfg_attr(feature = "serde", serde(default))]
    pub closed: bool,
}

impl Device for Pushbutton {
    device_identity!();

    fn report(&self, r: &mut Report<'_>) {
        let resistance = if self.closed {
            SWITCH_R_CLOSED
        } else {
            SWITCH_R_OPEN
        };
        let v = r.across(0, 1);
        r.port(&self.id, v, v / resistance);
    }

    fn stamp_ac(&self, s: &mut AcStamp<'_>) {
        let r = if self.closed { 0.01 } else { 1e9 };
        let nodes = s.nodes();
        s.conductance(nodes, 1.0 / r);
    }

    fn stamp_dc(&self, s: &mut DcStamp<'_>) -> Result<(), SimError> {
        let resistance = if self.closed {
            SWITCH_R_CLOSED
        } else {
            SWITCH_R_OPEN
        };
        let nodes = s.nodes();
        stamp_resistor_at(s.system, nodes, resistance);
        Ok(())
    }

    #[cfg(feature = "spice")]
    fn write_spice(&self, deck: &mut Deck<'_>, name: &str) -> Result<(), ExportError> {
        let r = switch_resistance(self.closed);
        deck.two_terminal(name, &self.nodes, num(&self.id, "resistance", r)?)
    }
}
