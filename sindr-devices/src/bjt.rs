//! BJT (Bipolar Junction Transistor) device model.
//!
//! Ebers–Moll companion model with Early voltage. Produces a 3×3 conductance
//! / current contribution that an MNA solver stamps for [base, collector,
//! emitter] terminals at each Newton–Raphson iteration.
//!
//! Both NPN and PNP are supported via [`BjtKind`]; the PNP case mirrors NPN
//! through sign conventions on `vbe` and `vbc`.

use crate::diode::thermal_voltage;

/// BJT polarity.
#[cfg_attr(feature = "serde", derive(serde::Serialize, serde::Deserialize))]
#[cfg_attr(feature = "schemars", derive(schemars::JsonSchema))]
#[derive(Debug, Clone, Copy, PartialEq)]
pub enum BjtKind {
    /// NPN (electrons are majority carriers in base region).
    #[cfg_attr(feature = "serde", serde(rename = "npn"))]
    Npn,
    /// PNP (holes are majority carriers in base region).
    #[cfg_attr(feature = "serde", serde(rename = "pnp"))]
    Pnp,
}

/// Operating region of a BJT — useful for diagnostics and circuit
/// classification (amplifier biased "active", switch in "saturation", …).
#[cfg_attr(feature = "serde", derive(serde::Serialize, serde::Deserialize))]
#[cfg_attr(feature = "schemars", derive(schemars::JsonSchema))]
#[cfg_attr(feature = "serde", serde(rename_all = "lowercase"))]
#[derive(Debug, Clone, Copy, PartialEq, Eq, Hash)]
#[non_exhaustive]
pub enum BjtRegion {
    /// Both junctions reverse-biased — negligible currents.
    Cutoff,
    /// Forward-active: BE forward-biased, BC reverse-biased. Linear amplifier region.
    Active,
    /// Both junctions forward-biased — output voltage clamped near `VCE_sat`.
    Saturation,
}

impl BjtRegion {
    /// Lowercase string label for the region (`"cutoff"`, `"active"`, `"saturation"`).
    pub fn as_str(&self) -> &'static str {
        match self {
            BjtRegion::Cutoff => "cutoff",
            BjtRegion::Active => "active",
            BjtRegion::Saturation => "saturation",
        }
    }
}

impl std::fmt::Display for BjtRegion {
    fn fmt(&self, f: &mut std::fmt::Formatter<'_>) -> std::fmt::Result {
        f.write_str(self.as_str())
    }
}

/// Ebers–Moll model parameters for a BJT.
#[derive(Debug, Clone)]
pub struct BjtParams {
    /// Saturation current (A).
    pub is: f64, // Saturation current (A)
    /// Forward current gain (unitless).
    pub bf: f64, // Forward current gain
    /// Forward emission coefficient (unitless).
    pub nf: f64, // Forward emission coefficient
    /// Reverse current gain (unitless).
    pub br: f64, // Reverse current gain
    /// Reverse emission coefficient (unitless).
    pub nr: f64, // Reverse emission coefficient
    /// Forward Early voltage (V). 0.0 = infinite (no Early effect).
    pub vaf: f64, // Forward Early voltage (V). 0.0 = infinite (no Early effect).
    /// Reverse Early voltage (V). 0.0 = infinite.
    pub var: f64, // Reverse Early voltage (V). 0.0 = infinite.
    /// Junction temperature (K). Default 300.15 K = 27°C. Sets the thermal
    /// voltage [`BjtParams::vt`]; `is` is used as given.
    pub temperature: f64, // Junction temperature (K). Default 300.15 K = 27°C.
}

impl BjtParams {
    /// Thermal voltage kT/q (V) at the junction temperature.
    pub fn vt(&self) -> f64 {
        thermal_voltage(self.temperature)
    }

    /// Construct default Ebers–Moll parameters for the given forward gain `bf`.
    pub fn new(bf: f64) -> Self {
        Self {
            is: 1e-14,
            bf,
            nf: 1.0,
            br: 1.0,
            nr: 1.0,
            vaf: 0.0,
            var: 0.0,
            temperature: 300.15,
        }
    }
}

/// Companion model output for one NR iteration.
/// Contains conductances and equivalent currents for MNA stamping.
pub struct BjtCompanion {
    /// B–E forward junction conductance (S).
    pub g_be: f64, // B-E forward junction conductance
    /// B–C reverse junction conductance (S).
    pub g_bc: f64, // B-C reverse junction conductance
    /// Early-voltage output conductance between C and E (S).
    pub g_ce: f64, // Early voltage output conductance between C and E
    /// Collector current at the operating point (A), into the collector, in
    /// the NPN frame: a PNP caller negates it for the physical current.
    pub ic: f64, // collector current at operating point
    /// Base current at the operating point (A), into the base, NPN frame.
    pub ib: f64, // base current at operating point
    /// B–E junction voltage at the operating point (V), for RHS computation.
    pub vbe: f64, // junction voltage (for RHS computation)
    /// B–C junction voltage at the operating point (V), for RHS computation.
    pub vbc: f64, // junction voltage (for RHS computation)
}

/// Evaluate Ebers-Moll transport model at given junction voltages.
/// Returns companion model data for MNA stamping.
///
/// Junction voltages should already be sign-adjusted for PNP
/// (caller passes Vbe_eff and Vbc_eff).
/// The exponent `v/(N·Vt)` past which a junction's exponential is
/// continued linearly, to prevent overflow: 40, about 1.03 V at N = 1. It
/// scales with N, so a junction with NF or NR above 1 stays exponential as
/// far, in current, as one with N = 1.
const MAX_EXPONENT: f64 = 40.0;

/// Evaluate the Ebers–Moll transport model at junction voltages `vbe`/`vbc`
/// (V, sign-adjusted for PNP by the caller), returning the linearised
/// [`BjtCompanion`] for MNA stamping.
///
/// `g_be` and `g_bc` are the exact slopes of the junction currents, with no
/// cap: overshoot is left to the solver's junction voltage limiting. For the
/// full terminal Jacobian, Early effect included, use
/// [`bjt_terminal_jacobian`].
pub fn bjt_companion(vbe: f64, vbc: f64, params: &BjtParams) -> BjtCompanion {
    // Above V_MAX_EXP the exponentials are extrapolated linearly; the
    // conductances are the slopes of exactly those curves, so the companion
    // stays the Newton linearisation of its own currents at any bias.
    let (exp_be, dexp_be) = junction_exp(vbe, params.nf * params.vt());
    let (exp_bc, dexp_bc) = junction_exp(vbc, params.nr * params.vt());

    // Junction currents
    let i_f = params.is * (exp_be - 1.0);
    let i_r = params.is * (exp_bc - 1.0);

    // Junction conductances (derivatives). Overshoot is handled by junction
    // voltage limiting in the solver, not by capping these: a capped slope
    // no longer matches the current and turns Newton into a crawl.
    let g_be = params.is * dexp_be;
    let g_bc = params.is * dexp_bc;

    // Terminal currents (transport model)
    let alpha_r = params.br / (params.br + 1.0);
    let ic = i_f - i_r / alpha_r;
    let ib = i_f / params.bf + i_r / params.br;

    // Early voltage output conductance: g_ce = Ic / VAF
    // When vaf = 0.0, Early effect is disabled (infinite VAF).
    let g_ce = if params.vaf > 0.0 && params.vaf.is_finite() {
        ic.abs() / params.vaf
    } else {
        0.0
    };

    BjtCompanion {
        g_be,
        g_bc,
        g_ce,
        ic,
        ib,
        vbe,
        vbc,
    }
}

/// Exponential term of a junction, `exp(v/n_vt)`, and its derivative with
/// respect to `v`, linearly extrapolated above [`MAX_EXPONENT`]·`n_vt`
/// exactly as in [`bjt_companion`].
fn junction_exp(v: f64, n_vt: f64) -> (f64, f64) {
    let v_max = MAX_EXPONENT * n_vt;
    if v > v_max {
        let e = MAX_EXPONENT.exp();
        (e * (1.0 + (v - v_max) / n_vt), e / n_vt)
    } else {
        let e = (v / n_vt).exp();
        (e, e / n_vt)
    }
}

fn early_enabled(params: &BjtParams) -> bool {
    params.vaf > 0.0 && params.vaf.is_finite()
}

/// Base and collector currents `(ib, ic)` (A), each into its terminal, at
/// junction voltages `vbe`/`vbc` (V). Both are in the NPN frame: for a PNP,
/// pass the negated junction voltages and negate the currents. Includes the
/// Early effect the DC solve applies: `ic = i_tr + |i_tr|/VAF · vce` with
/// `vce = vbe − vbc`.
///
/// This is the large-signal model that [`bjt_terminal_jacobian`]
/// differentiates. The emitter current is `−(ib + ic)`.
pub fn bjt_terminal_currents(vbe: f64, vbc: f64, params: &BjtParams) -> (f64, f64) {
    let (exp_be, _) = junction_exp(vbe, params.nf * params.vt());
    let (exp_bc, _) = junction_exp(vbc, params.nr * params.vt());
    let i_f = params.is * (exp_be - 1.0);
    let i_r = params.is * (exp_bc - 1.0);
    let alpha_r = params.br / (params.br + 1.0);
    let i_tr = i_f - i_r / alpha_r;
    let ib = i_f / params.bf + i_r / params.br;
    let ic = if early_enabled(params) {
        i_tr + i_tr.abs() / params.vaf * (vbe - vbc)
    } else {
        i_tr
    };
    (ib, ic)
}

/// Exact small-signal Jacobian of the BJT terminal currents with respect to
/// the junction voltages, at one operating point.
///
/// These are the true derivatives of [`bjt_terminal_currents`], Early effect
/// included, valid in every region (cutoff, forward-active, saturation,
/// reverse-active). The DC stamp and AC analysis both use them.
///
/// In terms of the node voltages, with `vbe = vb − ve` and `vbc = vb − vc`:
/// `∂I/∂vb = ∂I/∂vbe + ∂I/∂vbc`, `∂I/∂vc = −∂I/∂vbc`, `∂I/∂ve = −∂I/∂vbe`.
/// These entries are the same for NPN and PNP: the polarity sign cancels.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct BjtJacobian {
    /// ∂Ib/∂Vbe (S).
    pub dib_dvbe: f64,
    /// ∂Ib/∂Vbc (S).
    pub dib_dvbc: f64,
    /// ∂Ic/∂Vbe (S).
    pub dic_dvbe: f64,
    /// ∂Ic/∂Vbc (S).
    pub dic_dvbc: f64,
}

impl BjtJacobian {
    /// The 3×3 terminal conductance matrix `∂(Ib, Ic, Ie)/∂(Vb, Vc, Ve)`,
    /// rows and columns ordered [base, collector, emitter]. Rows and columns
    /// each sum to zero (KCL and invariance to a common-mode shift).
    pub fn terminal_matrix(&self) -> [[f64; 3]; 3] {
        let row = |d_vbe: f64, d_vbc: f64| [d_vbe + d_vbc, -d_vbc, -d_vbe];
        let rb = row(self.dib_dvbe, self.dib_dvbc);
        let rc = row(self.dic_dvbe, self.dic_dvbc);
        let re = [-(rb[0] + rc[0]), -(rb[1] + rc[1]), -(rb[2] + rc[2])];
        [rb, rc, re]
    }
}

/// Evaluate the exact terminal Jacobian of [`bjt_terminal_currents`] at
/// junction voltages `vbe`/`vbc` (V, sign-adjusted for PNP).
pub fn bjt_terminal_jacobian(vbe: f64, vbc: f64, params: &BjtParams) -> BjtJacobian {
    let (exp_be, dexp_be) = junction_exp(vbe, params.nf * params.vt());
    let (exp_bc, dexp_bc) = junction_exp(vbc, params.nr * params.vt());
    let g_f = params.is * dexp_be;
    let g_r = params.is * dexp_bc;
    let alpha_r = params.br / (params.br + 1.0);

    let dib_dvbe = g_f / params.bf;
    let dib_dvbc = g_r / params.br;

    // Transport current and its derivatives, before the Early factor.
    let i_tr = params.is * (exp_be - 1.0) - params.is * (exp_bc - 1.0) / alpha_r;
    let ditr_dvbe = g_f;
    let ditr_dvbc = -g_r / alpha_r;

    let (dic_dvbe, dic_dvbc) = if early_enabled(params) {
        // ic = i_tr + |i_tr|·vce/VAF, vce = vbe − vbc
        let vce = vbe - vbc;
        let early = 1.0 + i_tr.signum() * vce / params.vaf;
        let g_o = i_tr.abs() / params.vaf;
        (ditr_dvbe * early + g_o, ditr_dvbc * early - g_o)
    } else {
        (ditr_dvbe, ditr_dvbc)
    };

    BjtJacobian {
        dib_dvbe,
        dib_dvbc,
        dic_dvbe,
        dic_dvbc,
    }
}

/// The derivatives of a BJT's terminal currents and of its terminal Jacobian
/// with respect to one parameter, at fixed junction voltages, in the NPN
/// frame: a PNP caller negates the currents and keeps the Jacobian, as for
/// [`bjt_terminal_currents`] and [`bjt_terminal_jacobian`].
#[derive(Debug, Clone, Copy, PartialEq)]
#[non_exhaustive]
pub struct BjtDerivative {
    /// ∂Ib/∂p: base current (A) per unit of the parameter.
    pub ib: f64,
    /// ∂Ic/∂p: collector current (A) per unit of the parameter.
    pub ic: f64,
    /// ∂J/∂p: each entry of the [`BjtJacobian`] (S) per unit of the
    /// parameter.
    pub jacobian: BjtJacobian,
}

/// [`BjtDerivative`]s with respect to each parameter of [`BjtParams`] the
/// DC model uses, from [`bjt_derivatives`].
#[derive(Debug, Clone, Copy, PartialEq)]
#[non_exhaustive]
pub struct BjtDerivatives {
    /// With respect to `is` (per A).
    pub is: BjtDerivative,
    /// With respect to `bf`.
    pub bf: BjtDerivative,
    /// With respect to `br`.
    pub br: BjtDerivative,
    /// With respect to `nf`.
    pub nf: BjtDerivative,
    /// With respect to `nr`.
    pub nr: BjtDerivative,
    /// With respect to `vaf` (per V). Zero while the Early effect is off
    /// (`vaf` of 0 or infinite).
    pub vaf: BjtDerivative,
}

/// The exact derivatives of [`bjt_terminal_currents`] and
/// [`bjt_terminal_jacobian`] at junction voltages `vbe`/`vbc` (V,
/// sign-adjusted for PNP) with respect to each parameter, for sensitivity
/// analysis.
pub fn bjt_derivatives(vbe: f64, vbc: f64, params: &BjtParams) -> BjtDerivatives {
    let vt = params.vt();
    let f = JunctionExpDerivative::at(vbe, params.nf * vt);
    let r = JunctionExpDerivative::at(vbc, params.nr * vt);
    let (is, bf, br, vaf) = (params.is, params.bf, params.br, params.vaf);
    let i_f = is * (f.e - 1.0);
    let i_r = is * (r.e - 1.0);
    let g_f = is * f.de_dv;
    let g_r = is * r.de_dv;
    let k = 1.0 + 1.0 / br; // 1/α_r
    let i_tr = i_f - k * i_r;
    let vce = vbe - vbc;
    let early_on = early_enabled(params);
    let s = i_tr.signum();
    let early = if early_on { 1.0 + s * vce / vaf } else { 1.0 };

    // One parameter's derivative from those of the model's pieces: i_f,
    // i_r, g_f, g_r (A, S), bf, br and vaf.
    let derivative = |di_f: f64, di_r: f64, dg_f: f64, dg_r: f64, dbf: f64, dbr: f64, dvaf: f64| {
        let dk = -dbr / (br * br);
        let di_tr = di_f - dk * i_r - k * di_r;
        let (dearly, dg_o) = if early_on {
            (
                -s * vce * dvaf / (vaf * vaf),
                s * di_tr / vaf - i_tr.abs() * dvaf / (vaf * vaf),
            )
        } else {
            (0.0, 0.0)
        };
        BjtDerivative {
            ib: di_f / bf - i_f * dbf / (bf * bf) + di_r / br - i_r * dbr / (br * br),
            ic: di_tr * early + i_tr * dearly,
            jacobian: BjtJacobian {
                dib_dvbe: dg_f / bf - g_f * dbf / (bf * bf),
                dib_dvbc: dg_r / br - g_r * dbr / (br * br),
                dic_dvbe: dg_f * early + g_f * dearly + dg_o,
                dic_dvbc: -(dk * g_r + k * dg_r) * early - k * g_r * dearly - dg_o,
            },
        }
    };

    BjtDerivatives {
        is: derivative(f.e - 1.0, r.e - 1.0, f.de_dv, r.de_dv, 0.0, 0.0, 0.0),
        bf: derivative(0.0, 0.0, 0.0, 0.0, 1.0, 0.0, 0.0),
        br: derivative(0.0, 0.0, 0.0, 0.0, 0.0, 1.0, 0.0),
        nf: derivative(
            is * vt * f.de_da,
            0.0,
            is * vt * f.dde_dv_da,
            0.0,
            0.0,
            0.0,
            0.0,
        ),
        nr: derivative(
            0.0,
            is * vt * r.de_da,
            0.0,
            is * vt * r.dde_dv_da,
            0.0,
            0.0,
            0.0,
        ),
        vaf: derivative(0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 1.0),
    }
}

/// [`junction_exp`] and its derivatives with respect to `n_vt`.
struct JunctionExpDerivative {
    e: f64,
    de_dv: f64,
    de_da: f64,
    dde_dv_da: f64,
}

impl JunctionExpDerivative {
    fn at(v: f64, a: f64) -> Self {
        let (e, de_dv) = junction_exp(v, a);
        if v > MAX_EXPONENT * a {
            // e = E0·(1 + (v − 40a)/a) = E0·(v/a − 39) and de/dv = E0/a,
            // with E0 = exp(40) fixed.
            let e0 = MAX_EXPONENT.exp();
            Self {
                e,
                de_dv,
                de_da: -e0 * v / (a * a),
                dde_dv_da: -e0 / (a * a),
            }
        } else {
            Self {
                e,
                de_dv,
                de_da: -v * e / (a * a),
                dde_dv_da: -(e / (a * a)) * (1.0 + v / a),
            }
        }
    }
}

/// Detect operating region from junction voltages.
pub fn detect_region(vbe: f64, vbc: f64) -> BjtRegion {
    if vbe < 0.1 {
        BjtRegion::Cutoff
    } else if vbc < 0.0 {
        BjtRegion::Active
    } else {
        BjtRegion::Saturation
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::diode::V_T;
    use approx::assert_relative_eq;

    #[test]
    fn region_displays_as_its_label() {
        for (region, label) in [
            (BjtRegion::Cutoff, "cutoff"),
            (BjtRegion::Active, "active"),
            (BjtRegion::Saturation, "saturation"),
        ] {
            assert_eq!(region.to_string(), label);
            assert_eq!(region.as_str(), label);
        }
    }

    #[test]
    fn bjt_companion_at_zero_voltages() {
        let params = BjtParams::new(100.0);
        let comp = bjt_companion(0.0, 0.0, &params);

        // At Vbe=0, Vbc=0: exp(0)=1, I_f=0, I_r=0 -> Ic~0, Ib~0
        assert_relative_eq!(comp.ic, 0.0, epsilon = 1e-20);
        assert_relative_eq!(comp.ib, 0.0, epsilon = 1e-20);

        // g_be = IS/(NF*VT) * exp(0) = IS/(NF*VT), small positive
        let expected_g_be = params.is / (params.nf * V_T);
        assert_relative_eq!(comp.g_be, expected_g_be, epsilon = 1e-20);
        assert!(comp.g_be > 0.0);

        // g_bc = IS/(NR*VT) * exp(0) = IS/(NR*VT), small positive
        let expected_g_bc = params.is / (params.nr * V_T);
        assert_relative_eq!(comp.g_bc, expected_g_bc, epsilon = 1e-20);
        assert!(comp.g_bc > 0.0);
    }

    #[test]
    fn bjt_companion_forward_active() {
        let params = BjtParams::new(100.0);
        let comp = bjt_companion(0.7, -5.0, &params);

        // Active region: Ic should be large positive (mA range)
        assert!(comp.ic > 1e-3, "Ic should be in mA range, got {}", comp.ic);

        // Ib should be small positive (Ic/beta range)
        assert!(comp.ib > 0.0);
        assert!(comp.ib < comp.ic);

        // g_be >> g_bc (forward junction strongly conducting, reverse off)
        assert!(
            comp.g_be > comp.g_bc * 1e6,
            "g_be={} should be >> g_bc={}",
            comp.g_be,
            comp.g_bc
        );
    }

    #[test]
    fn detect_region_cutoff() {
        assert_eq!(detect_region(-0.5, -5.0), BjtRegion::Cutoff);
    }

    #[test]
    fn detect_region_active() {
        assert_eq!(detect_region(0.7, -5.0), BjtRegion::Active);
    }

    #[test]
    fn detect_region_saturation() {
        assert_eq!(detect_region(0.7, 0.3), BjtRegion::Saturation);
    }

    /// Companion model at saturation: both junctions forward biased (Vbe=0.7, Vbc=0.3).
    /// Verifies conductances, currents, and KCL.
    #[test]
    fn test_bjt_companion_saturation_both_junctions() {
        let params = BjtParams::new(100.0);
        // Vbe=0.7V (strongly forward), Vbc=0.6V (forward but less)
        let comp = bjt_companion(0.7, 0.6, &params);

        // Both g_be and g_bc should be positive and significant
        assert!(comp.g_be > 1e-3, "g_be={} should be significant", comp.g_be);
        assert!(comp.g_bc > 1e-3, "g_bc={} should be significant", comp.g_bc);

        // g_be > g_bc (forward junction more strongly biased at 0.7V vs 0.6V)
        assert!(
            comp.g_be > comp.g_bc,
            "g_be={} should > g_bc={}",
            comp.g_be,
            comp.g_bc
        );

        // Both junction currents should be positive (both forward)
        let i_f = params.is * ((0.7 / (params.nf * V_T)).exp() - 1.0);
        let i_r = params.is * ((0.6 / (params.nr * V_T)).exp() - 1.0);
        assert!(i_f > 0.0, "i_f should be positive");
        assert!(i_r > 0.0, "i_r should be positive");

        // Ic should be less than in pure active mode (reverse junction subtracts)
        let active_comp = bjt_companion(0.7, -5.0, &params);
        assert!(
            comp.ic < active_comp.ic,
            "Saturation Ic={} should < Active Ic={}",
            comp.ic,
            active_comp.ic
        );

        // KCL: Ic + Ib + Ie = 0, where Ie = -(Ic + Ib)
        let ie = -(comp.ic + comp.ib);
        assert!((comp.ic + comp.ib + ie).abs() < 1e-15, "KCL violated");
    }

    /// BjtParams::new() has vaf=0.0 — Early effect disabled — so g_ce must be 0.0.
    #[test]
    fn bjt_early_voltage_zero_means_no_effect() {
        let params = BjtParams::new(100.0);
        assert_eq!(params.vaf, 0.0);
        let comp = bjt_companion(0.7, -5.0, &params);
        assert_eq!(comp.g_ce, 0.0, "g_ce should be 0 when vaf=0");
    }

    /// With vaf=100V in forward-active region, g_ce = |Ic| / vaf > 0.
    #[test]
    fn bjt_early_voltage_nonzero_adds_conductance() {
        let mut params = BjtParams::new(100.0);
        params.vaf = 100.0;
        let comp = bjt_companion(0.7, -5.0, &params);
        assert!(
            comp.g_ce > 0.0,
            "g_ce should be positive when vaf>0 and Ic>0"
        );
        // g_ce should equal |Ic| / vaf
        let expected_g_ce = comp.ic.abs() / 100.0;
        assert_relative_eq!(comp.g_ce, expected_g_ce, epsilon = 1e-15);
    }

    /// PNP companion outputs should be IDENTICAL to NPN at same effective voltages.
    /// The sign flip happens in stamp.rs, not in bjt_companion.
    #[test]
    fn test_bjt_companion_pnp_sign_convention() {
        let params = BjtParams::new(100.0);

        // Same effective voltages for both
        let npn = bjt_companion(0.7, -5.0, &params);
        let pnp = bjt_companion(0.7, -5.0, &params);

        // Outputs should be identical (bjt_companion doesn't know about NPN/PNP)
        assert_relative_eq!(npn.ic, pnp.ic, epsilon = 1e-15);
        assert_relative_eq!(npn.ib, pnp.ib, epsilon = 1e-15);
        assert_relative_eq!(npn.g_be, pnp.g_be, epsilon = 1e-15);
        assert_relative_eq!(npn.g_bc, pnp.g_bc, epsilon = 1e-15);
    }

    /// Bias points covering cutoff, forward-active, saturation,
    /// reverse-active, and both junctions past the exponential clamp.
    const BIAS_POINTS: [(f64, f64); 7] = [
        (-0.5, -5.0), // cutoff
        (0.0, 0.0),   // zero bias
        (0.65, -5.0), // forward-active
        (0.75, -0.2), // forward-active, near saturation
        (0.75, 0.6),  // saturation
        (-5.0, 0.65), // reverse-active
        (1.2, 1.1),   // both beyond V_MAX_EXP
    ];

    fn params_with_vaf(vaf: f64) -> BjtParams {
        let mut p = BjtParams::new(100.0);
        p.br = 2.0;
        p.nr = 1.2;
        p.vaf = vaf;
        p
    }

    /// Relative comparison with an absolute floor for near-zero conductances.
    fn assert_close(analytic: f64, fd: f64, what: &str, vbe: f64, vbc: f64) {
        let tol = 1e-5 * analytic.abs().max(fd.abs()) + 1e-15;
        assert!(
            (analytic - fd).abs() <= tol,
            "{what} at vbe={vbe}, vbc={vbc}: analytic={analytic:e}, finite difference={fd:e}"
        );
    }

    #[test]
    fn terminal_jacobian_matches_central_finite_difference() {
        for vaf in [0.0, 50.0] {
            let params = params_with_vaf(vaf);
            for (vbe, vbc) in BIAS_POINTS {
                let j = bjt_terminal_jacobian(vbe, vbc, &params);
                let h = 1e-7;
                let (ib_p, ic_p) = bjt_terminal_currents(vbe + h, vbc, &params);
                let (ib_m, ic_m) = bjt_terminal_currents(vbe - h, vbc, &params);
                assert_close(j.dib_dvbe, (ib_p - ib_m) / (2.0 * h), "dIb/dVbe", vbe, vbc);
                assert_close(j.dic_dvbe, (ic_p - ic_m) / (2.0 * h), "dIc/dVbe", vbe, vbc);
                let (ib_p, ic_p) = bjt_terminal_currents(vbe, vbc + h, &params);
                let (ib_m, ic_m) = bjt_terminal_currents(vbe, vbc - h, &params);
                assert_close(j.dib_dvbc, (ib_p - ib_m) / (2.0 * h), "dIb/dVbc", vbe, vbc);
                assert_close(j.dic_dvbc, (ic_p - ic_m) / (2.0 * h), "dIc/dVbc", vbe, vbc);
            }
        }
    }

    #[test]
    fn terminal_matrix_rows_and_columns_sum_to_zero() {
        let params = params_with_vaf(50.0);
        for (vbe, vbc) in BIAS_POINTS {
            let m = bjt_terminal_jacobian(vbe, vbc, &params).terminal_matrix();
            let scale = m.iter().flatten().fold(0.0_f64, |a, x| a.max(x.abs()));
            for (i, r) in m.iter().enumerate() {
                let row: f64 = r.iter().sum();
                let col: f64 = m.iter().map(|r| r[i]).sum();
                assert!(row.abs() <= 1e-12 * scale, "row {i} sums to {row:e}");
                assert!(col.abs() <= 1e-12 * scale, "column {i} sums to {col:e}");
            }
        }
    }

    /// The currents the Jacobian differentiates are the ones the DC solve
    /// converges to: the companion's transport currents plus `g_ce · vce`.
    #[test]
    fn terminal_currents_match_dc_companion_model() {
        for vaf in [0.0, 50.0] {
            let params = params_with_vaf(vaf);
            for (vbe, vbc) in BIAS_POINTS {
                let comp = bjt_companion(vbe, vbc, &params);
                let (ib, ic) = bjt_terminal_currents(vbe, vbc, &params);
                assert_relative_eq!(ib, comp.ib, max_relative = 1e-12);
                assert_relative_eq!(ic, comp.ic + comp.g_ce * (vbe - vbc), max_relative = 1e-12);
            }
        }
    }

    /// Forward-active hybrid-π values: gm ≈ Ic/Vt, gπ ≈ gm/β, g_o ≈ Ic/VAF,
    /// and g_μ (∂Ib/∂Vbc) negligible.
    #[test]
    fn terminal_jacobian_forward_active_hybrid_pi() {
        let mut params = BjtParams::new(100.0);
        params.vaf = 100.0;
        let (vbe, vbc) = (0.65, -5.0);
        let j = bjt_terminal_jacobian(vbe, vbc, &params);
        let (_, ic) = bjt_terminal_currents(vbe, vbc, &params);
        let i_tr = bjt_companion(vbe, vbc, &params).ic;

        // ∂Ic/∂Vce at fixed Vbe: vce enters only through vbc = vbe − vce.
        let g_o = -j.dic_dvbc;
        assert_relative_eq!(g_o, i_tr / 100.0, max_relative = 1e-6);
        let gm = j.dic_dvbe + j.dic_dvbc;
        assert_relative_eq!(gm, ic / V_T, max_relative = 1e-6);
        assert_relative_eq!(j.dib_dvbe, i_tr / (100.0 * V_T), max_relative = 1e-6);
        assert!(j.dib_dvbc.abs() < 1e-20);
    }

    #[test]
    fn bjt_derivatives_match_central_differences() {
        let params = BjtParams {
            is: 3e-15,
            bf: 120.0,
            nf: 1.1,
            br: 4.0,
            nr: 1.3,
            vaf: 60.0,
            var: 0.0,
            temperature: 310.0,
        };
        let no_early = BjtParams {
            vaf: 0.0,
            ..params.clone()
        };
        type Set = fn(&mut BjtParams, f64);
        type Pick = fn(&BjtDerivatives) -> BjtDerivative;
        let setters: [(&str, Set, Pick); 6] = [
            ("is", |p, x| p.is = x, |d| d.is),
            ("bf", |p, x| p.bf = x, |d| d.bf),
            ("br", |p, x| p.br = x, |d| d.br),
            ("nf", |p, x| p.nf = x, |d| d.nf),
            ("nr", |p, x| p.nr = x, |d| d.nr),
            ("vaf", |p, x| p.vaf = x, |d| d.vaf),
        ];
        // Forward active, saturation, reverse active, and past the
        // exponential's linear continuation.
        for (p, vbe, vbc) in [
            (&params, 0.68, -4.0),
            (&params, 0.72, 0.6),
            (&params, -3.0, 0.7),
            (&params, 1.2, -1.0),
            (&no_early, 0.7, -2.0),
        ] {
            let d = bjt_derivatives(vbe, vbc, p);
            for (name, set, pick) in setters {
                let want = pick(&d);
                let x = match name {
                    "is" => p.is,
                    "bf" => p.bf,
                    "br" => p.br,
                    "nf" => p.nf,
                    "nr" => p.nr,
                    _ => p.vaf,
                };
                if name == "vaf" && x == 0.0 {
                    assert_eq!(want.ic, 0.0);
                    continue;
                }
                let h = x.abs() * 1e-6;
                let at = |x: f64| {
                    let mut q = p.clone();
                    set(&mut q, x);
                    (
                        bjt_terminal_currents(vbe, vbc, &q),
                        bjt_terminal_jacobian(vbe, vbc, &q),
                    )
                };
                let ((ib1, ic1), j1) = at(x + h);
                let ((ib0, ic0), j0) = at(x - h);
                let fd = |a: f64, b: f64| (a - b) / (2.0 * h);
                let tol = |got: f64, want: f64, scale: f64| {
                    assert!(
                        (got - want).abs() <= 1e-5 * want.abs() + 1e-9 * scale,
                        "{name} at ({vbe}, {vbc}): {got} vs {want}"
                    );
                };
                let i_scale = ib1.abs().max(ic1.abs()) / x.abs();
                tol(want.ib, fd(ib1, ib0), i_scale);
                tol(want.ic, fd(ic1, ic0), i_scale);
                let m1 = [j1.dib_dvbe, j1.dib_dvbc, j1.dic_dvbe, j1.dic_dvbc];
                let m0 = [j0.dib_dvbe, j0.dib_dvbc, j0.dic_dvbe, j0.dic_dvbc];
                let got = [
                    want.jacobian.dib_dvbe,
                    want.jacobian.dib_dvbc,
                    want.jacobian.dic_dvbe,
                    want.jacobian.dic_dvbc,
                ];
                let g_scale = m1.iter().fold(0.0_f64, |a, b| a.max(b.abs())) / x.abs();
                for k in 0..4 {
                    tol(got[k], fd(m1[k], m0[k]), g_scale);
                }
            }
        }
    }
}
