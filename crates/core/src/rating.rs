//! Component limits (absolute maximum ratings and thermal resistances) and the heatsink bank used
//! by the simulator's stress evaluation. Units: V, A, W, °C, K/W, s.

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
    /// Maximum average dissipation (resistor rating, Ptot at 25 °C).
    #[serde(skip_serializing_if = "Option::is_none")]
    pub pmax: Option<f64>,
    /// Maximum junction temperature, °C.
    #[serde(skip_serializing_if = "Option::is_none")]
    pub tj_max: Option<f64>,
    /// Junction-to-case thermal resistance, K/W (used with a heatsink).
    #[serde(skip_serializing_if = "Option::is_none")]
    pub rth_jc: Option<f64>,
    /// Junction-to-ambient thermal resistance in free air, K/W (used without a heatsink).
    #[serde(skip_serializing_if = "Option::is_none")]
    pub rth_ja: Option<f64>,
}

const fn pkg(tj_max: f64, rth_jc: Option<f64>, rth_ja: f64) -> Rating {
    Rating { vmax: None, imax: None, pmax: None, tj_max: Some(tj_max), rth_jc, rth_ja: Some(rth_ja) }
}

// Package thermal data, typical datasheet values (combine with `..TO220` in a part's rating).
/// TO-92 (BC547, 2N3904…): RθJA 200 K/W, RθJC 83 K/W.
pub const TO92: Rating = pkg(150.0, Some(83.3), 200.0);
/// TO-126 (BD139/BD140): RθJC 3,12 K/W, RθJA 100 K/W.
pub const TO126: Rating = pkg(150.0, Some(3.12), 100.0);
/// TO-220 (78xx, TIP120, IRF540N…): RθJC 1–5 K/W (3 retained), RθJA 62,5 K/W.
pub const TO220: Rating = pkg(150.0, Some(3.0), 62.5);
/// TO-247 (power MOSFET/IGBT): RθJC ~0,6 K/W, RθJA 40 K/W.
pub const TO247: Rating = pkg(150.0, Some(0.6), 40.0);
/// TO-3 metal can (2N3055, LM317K): TJ 200 °C, RθJC 1,5 K/W, RθJA 35 K/W.
pub const TO3: Rating = pkg(200.0, Some(1.5), 35.0);
/// DO-41 (1N400x): RθJL 25 K/W (as jc), RθJA 50 K/W (leads 9,5 mm on PCB, Vishay).
pub const DO41: Rating = pkg(150.0, Some(25.0), 50.0);
/// DO-201AD (1N540x): RθJL 8 K/W, RθJA 20 K/W (Vishay).
pub const DO201: Rating = pkg(150.0, Some(8.0), 20.0);
/// DIP-8 (NE555, LM358, TL072): RθJC ~41 K/W, RθJA ~85 K/W.
pub const DIP8: Rating = pkg(150.0, Some(41.0), 85.0);
/// SO-8: RθJC ~40 K/W, RθJA ~125 K/W (minimal copper).
pub const SO8: Rating = pkg(150.0, Some(40.0), 125.0);
/// SOT-23: RθJA ~350 K/W (minimal copper), no usable case side.
pub const SOT23: Rating = pkg(150.0, None, 350.0);
/// SOT-223 (AMS1117…): RθJC 15 K/W, RθJA 90 K/W (minimal copper).
pub const SOT223: Rating = pkg(150.0, Some(15.0), 90.0);
/// D2PAK / TO-263: RθJC 1,5 K/W, RθJA 40 K/W (on 1 in² of copper).
pub const D2PAK: Rating = pkg(150.0, Some(1.5), 40.0);

/// Every package above, for pickers.
pub const PACKAGES: &[(&str, Rating)] = &[
    ("TO-92", TO92),
    ("TO-126", TO126),
    ("TO-220", TO220),
    ("TO-247", TO247),
    ("TO-3", TO3),
    ("DO-41", DO41),
    ("DO-201", DO201),
    ("DIP-8", DIP8),
    ("SO-8", SO8),
    ("SOT-23", SOT23),
    ("SOT-223", SOT223),
    ("D2PAK", D2PAK),
];

/// Case-to-heatsink interface resistance with thermal paste (TO-220 size), K/W.
pub const RTH_CS: f64 = 0.5;
/// Same, dry contact (no paste).
pub const RTH_CS_DRY: f64 = 1.5;

impl Rating {
    pub const NONE: Rating = Rating { vmax: None, imax: None, pmax: None, tj_max: None, rth_jc: None, rth_ja: None };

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

/// A real heatsink reference.
#[derive(Clone, Debug, PartialEq)]
pub struct Heatsink {
    pub name: &'static str,
    /// One-line description, in French.
    pub desc: &'static str,
    /// Sink-to-ambient thermal resistance in natural convection, K/W.
    pub rth_sa: f64,
    /// Thermal time constant, s.
    pub tau_s: f64,
    /// Where the values come from.
    pub source: &'static str,
}

const fn hs(name: &'static str, desc: &'static str, rth_sa: f64, tau_s: f64, source: &'static str) -> Heatsink {
    Heatsink { name, desc, rth_sa, tau_s, source }
}

/// τ = Rth_sa · C, C ≈ 0,9 J/(g·K) × mass of aluminium (mass estimated from the dimensions).
static HEATSINKS: &[Heatsink] = &[
    hs("Fischer FK 220 SA 220", "Petit radiateur TO-220 à ressort, 25 × 20,5 × 7 mm", 25.0, 60.0, "Fischer Elektronik FK 220 SA 220 : 25 K/W ; τ estimé"),
    hs("Aavid 577202B00000G", "Radiateur TO-220 en U, 19 × 13 × 12,7 mm", 24.4, 45.0, "Aavid/Boyd 577202B00000G : 24,4 °C/W convection naturelle ; τ estimé"),
    hs("Fischer FK 222 SA 220", "Radiateur à doigts TO-220, fixation par vis", 20.0, 70.0, "Fischer Elektronik FK 222 SA : 20 K/W ; τ estimé"),
    hs("Fischer FK 224 SA 220-1", "Radiateur TO-220 à clip, 25 × 25,4 × 8,3 mm", 18.0, 65.0, "Fischer Elektronik FK 224 SA 220-1 : 18 K/W ; τ estimé"),
    hs("Aavid ML26AAG", "Radiateur TO-220 pour circuit imprimé, 25 × 15 × 20 mm", 17.9, 80.0, "Aavid ML26AAG : 17,9 °C/W convection naturelle ; τ estimé"),
    hs("Fischer SK 104 25,4", "Profilé TO-220 34,9 × 12,7 mm, longueur 25,4 mm", 14.0, 100.0, "Fischer Elektronik SK 104 25,4 : 14 K/W ; τ estimé"),
    hs("Fischer SK 104 38,1", "Profilé TO-220 34,9 × 12,7 mm, longueur 38,1 mm", 11.0, 110.0, "Fischer Elektronik SK 104 38,1 : 11 K/W ; τ estimé"),
    hs("Fischer SK 104 50,8", "Profilé TO-220 34,9 × 12,7 mm, longueur 50,8 mm", 9.0, 120.0, "Fischer Elektronik SK 104 50,8 : 9 K/W ; τ estimé"),
    hs("Fischer SK 129 25,4", "Profilé TO-220/TO-3P 42 × 25 mm, longueur 25,4 mm", 6.5, 120.0, "Fischer Elektronik SK 129 25,4 : 6,5 K/W ; τ estimé"),
    hs("Fischer SK 129 38,1", "Profilé TO-220/TO-3P 42 × 25 mm, longueur 38,1 mm", 5.0, 135.0, "Fischer Elektronik SK 129 38,1 : 5 K/W ; τ estimé"),
    hs("Fischer SK 129 50,8", "Profilé TO-220/TO-3P 42 × 25 mm, longueur 50,8 mm", 4.0, 150.0, "Fischer Elektronik SK 129 50,8 : 4 K/W ; τ estimé"),
    hs("Fischer SK 01 75 SA", "Grand profilé à ailettes 115 × 26 mm, longueur 75 mm (TO-3, TO-247)", 2.5, 450.0, "Fischer Elektronik SK 01 75 SA : 2,5 K/W ; τ estimé"),
    hs("Radiateur à ailettes 1 K/W", "Grand radiateur à ailettes ~100 × 100 × 50 mm (TO-3, modules)", 1.0, 600.0, "Valeur typique (gamme Fischer SK 72 / SK 47 : 0,6–2 K/W) ; τ estimé"),
];

/// The built-in heatsink bank.
pub fn heatsinks() -> &'static [Heatsink] {
    HEATSINKS
}

/// Heatsink of the bank by name.
pub fn heatsink(name: &str) -> Option<&'static Heatsink> {
    HEATSINKS.iter().find(|h| h.name == name)
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn banks_are_sane() {
        for (i, h) in HEATSINKS.iter().enumerate() {
            assert!(HEATSINKS[i + 1..].iter().all(|o| o.name != h.name), "duplicate {}", h.name);
            assert!(h.rth_sa > 0.0 && h.tau_s > 0.0 && !h.desc.is_empty() && !h.source.is_empty(), "{}", h.name);
        }
        assert!(heatsink("Fischer SK 104 50,8").is_some());
        for (name, r) in PACKAGES {
            assert!(r.tj_max.is_some() && r.rth_ja.is_some(), "{name}");
        }
        assert_eq!(Rating::presets(&Kind::Resistor { ohms: 1.0 }).len(), 6);
        assert_eq!(Rating::presets(&Kind::Electrolytic { farads: 1e-6, esr: 0.1 })[0].1.vmax, Some(6.3));
        assert!(Rating::presets(&Kind::Ground).is_empty());
    }

    #[test]
    fn serde_skips_empty_fields() {
        let r = Rating { vmax: Some(50.0), ..TO220 };
        let s = serde_json::to_string(&r).unwrap();
        assert!(!s.contains("imax") && s.contains("vmax"));
        assert_eq!(serde_json::from_str::<Rating>(&s).unwrap(), r);
        assert_eq!(serde_json::from_str::<Rating>("{}").unwrap(), Rating::NONE);
    }
}
