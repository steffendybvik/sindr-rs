//! A varactor: a diode used for its voltage-dependent junction capacitance.

use crate::error::SimError;
use crate::handle::NodeId;
use crate::stamp::{stamp_companion_at, stamp_resistor_at};

use super::{AcStamp, Check, DcStamp, Device, Report, TranStamp};
use crate::ratings::{RatingKind, RatingProbe};

#[cfg(feature = "spice")]
use crate::spice::export::{unsupported, Deck, ExportError};

/// Varactor diode: voltage-dependent junction capacitance.
/// Open circuit in DC (a 1 TΩ leak); in transient, the charge
/// [`junction_charge`](sindr_devices::varactor::junction_charge) is
/// integrated, so charge is conserved; in AC, its capacitance at the DC
/// bias point.
/// nodes: [anode, cathode]
#[cfg_attr(feature = "serde", derive(serde::Serialize, serde::Deserialize))]
#[cfg_attr(feature = "schemars", derive(schemars::JsonSchema))]
#[derive(Debug, Clone, PartialEq)]
pub struct Varactor {
    /// Unique component identifier.
    pub id: String,
    /// Terminals `[anode, cathode]`.
    pub nodes: [NodeId; 2],
    /// Model parameters (zero-bias capacitance, grading, etc.).
    #[cfg_attr(feature = "serde", serde(default))]
    pub params: sindr_devices::varactor::VaractorParams,
}

impl Device for Varactor {
    device_identity!();

    /// Open at DC. Over a step its current is the rate of change of its
    /// charge; its history holds the charge.
    fn report(&self, r: &mut Report<'_>) {
        let v = r.across(0, 1);
        let Some(step) = r.step() else {
            r.component(&self.id, v, 0.0, 0.0);
            return;
        };
        let history = r.capacitor(0);
        let (q, _) = sindr_devices::varactor::junction_charge(v, &self.params);
        let i = step.integ.charge_current(q, &history);
        r.set_capacitor(0, history.push(q, i));
        r.port(&self.id, v, i);
    }

    /// Its capacitance at the DC bias.
    fn stamp_ac(&self, s: &mut AcStamp<'_>) {
        let c = sindr_devices::varactor::junction_capacitance(s.across(), &self.params);
        let y = s.s * c;
        let nodes = s.nodes();
        s.admittance(nodes, y);
    }

    fn needed_ratings(&self) -> &'static [RatingKind] {
        &[RatingKind::ReverseVoltage]
    }

    fn rating(&self, kind: RatingKind, m: &RatingProbe<'_>) -> Option<f64> {
        m.junction_rating(kind)
    }

    fn stamp_dc(&self, s: &mut DcStamp<'_>) -> Result<(), SimError> {
        // Open at DC: a 1e12 Ω shunt, open for practical purposes.
        let nodes = s.nodes();
        stamp_resistor_at(s.system, nodes, 1e12);
        Ok(())
    }

    /// Its charge, linearised at the Newton iterate.
    fn stamp_transient(&self, s: &mut TranStamp<'_>) -> Result<(), SimError> {
        let nodes = s.nodes();
        let [a, b] = nodes;
        let v = s.voltage(a) - s.voltage(b);
        let (q, c) = sindr_devices::varactor::junction_charge(v, &self.params);
        let (g, i_hist) = s.integ.charge(q, c, v, s.capacitor(0));
        stamp_companion_at(s.system, nodes, g, i_hist);
        Ok(())
    }

    /// Its charge depends on its voltage, so a transient iterates it.
    fn is_nonlinear(&self) -> bool {
        true
    }

    fn validate(&self) -> Result<(), SimError> {
        let check = Check::new(&self.id);
        check.non_negative("params.cj0", self.params.cj0, " F")?;
        check.positive("params.phi", self.params.phi, " V")?;
        check.non_negative("params.m", self.params.m, "")
    }

    fn capacitor_histories(&self) -> usize {
        1
    }

    fn is_reactive(&self) -> bool {
        true
    }

    #[cfg(feature = "spice")]
    fn write_spice(&self, _: &mut Deck<'_>, _: &str) -> Result<(), ExportError> {
        Err(unsupported(
            &self.id,
            "a SPICE diode with junction capacitance also conducts",
        ))
    }
}
