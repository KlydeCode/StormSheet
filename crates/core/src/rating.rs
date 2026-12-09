//! Component limits (absolute maximum ratings) checked by the simulator's stress evaluation.
//! Units: V, A, W.

use crate::Kind;
use serde::{Deserialize, Serialize};

/// Absolute maximum ratings of a component; `None` = not checked.
#[derive(Clone, Copy, Debug, Default, PartialEq, Serialize, Deserialize)]
#[serde(default)]
pub struct Rating {
    /// Maximum voltage across the main pins (VCE, VDS, VRRM, VIN, capacitor working voltage…).
    #[serde(skip_serializing_if = "Option::is_none")]
    pub vmax: Option<f64>,
    /// Maximum average current (IC, ID, IF(AV), inductor rated current…).
    #[serde(skip_serializing_if = "Option::is_none")]
    pub imax: Option<f64>,
    /// Maximum average dissipation (resistor rating, Ptot).
    #[serde(skip_serializing_if = "Option::is_none")]
    pub pmax: Option<f64>,
}

impl Rating {
    pub const NONE: Rating = Rating { vmax: None, imax: None, pmax: None };

    pub fn is_empty(&self) -> bool {
        *self == Rating::NONE
    }

    /// Standard ratings a generic part of this kind can be given (empty for kinds with none).
    pub fn presets(kind: &Kind) -> Vec<(&'static str, Rating)> {
        let v = |vmax| Rating { vmax: Some(vmax), ..Rating::NONE };
        let i = |imax| Rating { imax: Some(imax), ..Rating::NONE };
        // Resistor: power with the usual max working voltage of that size.
        let r = |pmax, vmax| Rating { pmax: Some(pmax), vmax: Some(vmax), ..Rating::NONE };
        match kind {
            Kind::Resistor { .. } | Kind::Potentiometer { .. } => vec![
                ("0,25 W", r(0.25, 250.0)),
                ("0,5 W", r(0.5, 350.0)),
                ("1 W", r(1.0, 500.0)),
                ("2 W", r(2.0, 500.0)),
                ("5 W", r(5.0, 500.0)),
                ("10 W", r(10.0, 750.0)),
            ],
            Kind::Capacitor { .. } => vec![
                ("16 V", v(16.0)),
                ("25 V", v(25.0)),
                ("50 V", v(50.0)),
                ("63 V", v(63.0)),
                ("100 V", v(100.0)),
                ("250 V", v(250.0)),
                ("400 V", v(400.0)),
                ("630 V", v(630.0)),
            ],
            Kind::Electrolytic { .. } => vec![
                ("6,3 V", v(6.3)),
                ("10 V", v(10.0)),
                ("16 V", v(16.0)),
                ("25 V", v(25.0)),
                ("35 V", v(35.0)),
                ("50 V", v(50.0)),
                ("63 V", v(63.0)),
                ("100 V", v(100.0)),
                ("160 V", v(160.0)),
                ("200 V", v(200.0)),
                ("250 V", v(250.0)),
                ("400 V", v(400.0)),
                ("450 V", v(450.0)),
            ],
            // The blowing current is the kind's own `amps`; the rating is the breaking voltage.
            Kind::Fuse { .. } => vec![("Auto 32 V", v(32.0)), ("5×20 mm 250 V", v(250.0))],
            Kind::Inductor { .. } => vec![
                ("100 mA", i(0.1)),
                ("500 mA", i(0.5)),
                ("1 A", i(1.0)),
                ("2 A", i(2.0)),
                ("5 A", i(5.0)),
                ("10 A", i(10.0)),
            ],
            _ => vec![],
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn presets_are_sane() {
        assert_eq!(Rating::presets(&Kind::Resistor { ohms: 1.0 }).len(), 6);
        assert_eq!(Rating::presets(&Kind::Electrolytic { farads: 1e-6, esr: 0.1 })[0].1.vmax, Some(6.3));
        assert!(Rating::presets(&Kind::Ground).is_empty());
    }

    #[test]
    fn serde_skips_empty_fields() {
        let r = Rating { vmax: Some(50.0), ..Rating::NONE };
        let s = serde_json::to_string(&r).unwrap();
        assert!(!s.contains("imax") && s.contains("vmax"));
        assert_eq!(serde_json::from_str::<Rating>(&s).unwrap(), r);
        assert_eq!(serde_json::from_str::<Rating>("{}").unwrap(), Rating::NONE);
    }
}
