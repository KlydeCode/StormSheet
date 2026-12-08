//! Built-in bank of real component references: each is a catalogue `Kind` with the parameters of
//! that part, taken from its manufacturer SPICE model or fitted to its datasheet (`source`), plus
//! its absolute maximum ratings and package thermal data (`rating`, `package`).
//!
//! Conventions: `Rating::vmax` is compared with the *peak* voltage the simulator measures, so
//! voltages given in V~ (mains parts: fuses, X2 capacitors, varistors) are stored as peak (×√2);
//! `imax` is the continuous (average) current, `pmax` the dissipation or rated power.

use crate::rating::{D2PAK, DIP8, DO201, DO41, SOT23, SOT223, TO3, TO92, TO126, TO220, TO247};
use crate::{Kind, Rating, VT};
use std::borrow::Cow;
use std::sync::OnceLock;

/// A real component reference (see `parts()`).
#[derive(Clone, Debug, PartialEq)]
pub struct Part {
    /// Manufacturer reference, e.g. "1N4148".
    pub name: &'static str,
    /// Library group, in French.
    pub category: &'static str,
    /// One-line description, in French.
    pub desc: &'static str,
    pub kind: Kind,
    /// Where the parameters come from.
    pub source: &'static str,
    /// Package (TO-220, DO-41, "Radial Ø8×15 mm"…); empty when none applies.
    pub package: &'static str,
    /// Absolute maximum ratings and thermal data (copied to the component when the part is chosen).
    pub rating: Rating,
}

type S = Cow<'static, str>;

/// Literals stay as they are, computed strings are leaked once (the bank lives for the whole run).
fn leak(x: impl Into<S>) -> &'static str {
    match x.into() {
        Cow::Borrowed(b) => b,
        Cow::Owned(o) => Box::leak(o.into_boxed_str()),
    }
}

fn p(name: impl Into<S>, category: &'static str, desc: impl Into<S>, kind: Kind, (package, rating): (&'static str, Rating), source: impl Into<S>) -> Part {
    Part { name: leak(name), category, desc: leak(desc), kind, source: leak(source), package, rating }
}

/// Package name + limits.
fn pk(package: impl Into<S>, rating: Rating) -> (&'static str, Rating) {
    (leak(package), rating)
}

/// `r` with the given limits (0 = not rated).
fn lim(r: Rating, vmax: f64, imax: f64, pmax: f64) -> Rating {
    let o = |x: f64| (x > 0.0).then_some(x);
    Rating { vmax: o(vmax), imax: o(imax), pmax: o(pmax), ..r }
}

/// `r` with its own thermal data: Tj max, RθJC (0 = none, free air only), RθJA.
fn th(r: Rating, tj_max: f64, rth_jc: f64, rth_ja: f64) -> Rating {
    Rating { tj_max: Some(tj_max), rth_jc: (rth_jc > 0.0).then_some(rth_jc), rth_ja: Some(rth_ja), ..r }
}

const fn pkg(tj_max: f64, rth_jc: Option<f64>, rth_ja: f64) -> Rating {
    Rating { vmax: None, imax: None, pmax: None, tj_max: Some(tj_max), rth_jc, rth_ja: Some(rth_ja) }
}

// Packages not in `rating::PACKAGES` (typical datasheet values).
/// DO-35 glass (1N4148, BZX55, DB3): RθJA ~300 K/W (Vishay, leads 4 mm).
const DO35: Rating = pkg(175.0, None, 300.0);
/// 1N400x: same DO-41 body, Tj max 175 °C (Vishay).
const DO41_175: Rating = pkg(175.0, Some(25.0), 50.0);
/// 1 W zener in DO-41 (1N47xxA): Tj max 200 °C.
const DO41_Z: Rating = pkg(200.0, Some(25.0), 50.0);
/// TO-18 metal can (2N2222, 2N2907): from Ptot 0,5 W (ambient) and 1,2 W (case) at Tj 200 °C.
const TO18: Rating = pkg(200.0, Some(146.0), 350.0);
/// DIP-14 (LM324, TL074): RθJA ~80 K/W.
const DIP14: Rating = pkg(150.0, None, 80.0);
/// GBU bridge: RθJC 2,2 K/W, RθJA 22 K/W (Vishay GBU4).
const GBU: Rating = pkg(150.0, Some(2.2), 22.0);
/// KBP / WOM / DB-1 small PCB bridges: no case side, RθJA 25–35 K/W typical.
const KBP: Rating = pkg(150.0, None, 25.0);
const SMALL_BRIDGE: Rating = pkg(150.0, None, 35.0);
/// KBPC chassis bridge: RθJC ~1,5 K/W (bolted to a heatsink), RθJA ~22 K/W.
const KBPC: Rating = pkg(150.0, Some(1.5), 22.0);

const fn diode(is: f64, n: f64, rs: f64, bv: f64) -> Kind {
    Kind::Diode { is, n, rs, bv }
}
const fn npn(beta: f64, is: f64, br: f64, vaf: f64) -> Kind {
    Kind::Npn { beta, is, br, vaf }
}
const fn pnp(beta: f64, is: f64, br: f64, vaf: f64) -> Kind {
    Kind::Pnp { beta, is, br, vaf }
}
const fn led(vf: f64, color: u32) -> Kind {
    Kind::Led { vf, color }
}

/// BJT fitted to the datasheet: gain `hfe`, `vbe` at collector current `ic` gives IS; VAF 100 V, BR 4.
fn bjt(is_npn: bool, hfe: f64, vbe: f64, ic: f64) -> Kind {
    let is = ic * (-vbe / VT).exp();
    if is_npn { npn(hfe, is, 4.0, 100.0) } else { pnp(hfe, is, 4.0, 100.0) }
}

/// Power MOSFET with square-law channel: `k` so that RDS(on) = `rds` at VGS = `vgs` (see the
/// existing parts: the model has no RD/RS). `vth` < 0 gives a P channel.
fn mos(vth: f64, rds: f64, vgs: f64) -> Kind {
    let k = 1.0 / (rds * (vgs - vth.abs()));
    if vth < 0.0 { Kind::PMos { vth, k, lambda: 0.0 } } else { Kind::NMos { vth, k, lambda: 0.0 } }
}

/// French decimal comma, no trailing ".0": 4.7 → "4,7", 100 → "100".
fn fr(x: f64) -> String {
    format!("{x}").replace('.', ",")
}

const DIODES: &str = "Diodes";
const BRIDGES: &str = "Ponts redresseurs";
const LEDS: &str = "LED";
const BJT: &str = "Transistors bipolaires";
const MOS: &str = "MOSFET";
const IGBT: &str = "IGBT";
const THY: &str = "Thyristors et triacs";
const OPTO: &str = "Optocoupleurs";
const REGS: &str = "Régulateurs";
const ICS: &str = "Circuits intégrés";
const SENSORS: &str = "Capteurs";
const ELEC: &str = "Condensateurs chimiques";
const CAPS: &str = "Condensateurs céramiques et film";
const RES: &str = "Résistances";
const POTS: &str = "Potentiomètres";
const INDUCT: &str = "Inductances";
const TRANSFO: &str = "Transformateurs";
const FUSES: &str = "Fusibles";
const PROT: &str = "Protection";
const RELAYS: &str = "Relais";
const XTAL: &str = "Quartz";
const CELLS: &str = "Piles et batteries";
const MOTORS: &str = "Moteurs";
const AUDIO: &str = "Buzzers et haut-parleurs";

static PARTS: OnceLock<Vec<Part>> = OnceLock::new();

/// The built-in bank of real parts, grouped by `category` (categories in order of first appearance).
pub fn parts() -> &'static [Part] {
    PARTS.get_or_init(|| {
        let mut v = Vec::with_capacity(320);
        diodes(&mut v);
        bridges_and_leds(&mut v);
        transistors(&mut v);
        thyristors_and_optos(&mut v);
        regulators_and_ics(&mut v);
        capacitors(&mut v);
        resistors_and_sensors(&mut v);
        magnetics(&mut v);
        protection_and_relays(&mut v);
        sources_and_loads(&mut v);
        v
    })
}

/// Diode BV below: `Kind::Diode` breaks down with 1 mA at `bv`; a model's (BV, IBV) maps to
/// bv = BV − N·VT·ln(IBV / 1 mA) (`parse_spice_models` does this), the values here are already mapped.
fn diodes(v: &mut Vec<Part>) {
    v.push(p("1N4148", DIODES, "Diode de signal rapide 100 V, 200 mA", diode(4.352e-9, 1.906, 0.6458, 110.1), pk("DO-35", lim(DO35, 100.0, 0.2, 0.5)), "Modèle SPICE NXP (IS=4.352n N=1.906 RS=0.6458 BV=110 IBV=100µ) ; limites fiche : VRRM 100 V, IF 200 mA, Ptot 500 mW"));
    for (name, vr) in [("1N4001", 50.0), ("1N4002", 100.0), ("1N4003", 200.0), ("1N4004", 400.0), ("1N4005", 600.0), ("1N4006", 800.0), ("1N4007", 1000.0)] {
        v.push(p(
            name,
            DIODES,
            format!("Diode de redressement {vr} V, 1 A"),
            diode(7.02767e-9, 1.80803, 0.0341512, vr - 0.2),
            pk("DO-41", lim(DO41_175, vr, 1.0, 0.0)),
            format!("Modèle SPICE courant de la série 1N400x (IS=7.02767n N=1.80803 RS=34.15m), VF 0,91 V à 1 A ; BV = VRRM {vr} V ; limites fiche Vishay : IF(AV) 1 A, Tj 175 °C"),
        ));
    }
    v.push(p("1N5408", DIODES, "Diode de redressement 1000 V, 3 A", diode(1e-8, 1.8, 0.031, 999.8), pk("DO-201", lim(DO201, 1000.0, 3.0, 0.0)), "Ajusté sur la fiche Vishay 1N5408 : VF 1,0 V à 3 A (IS=10n N=1,8 RS=31 mΩ) ; VRRM 1000 V, IF(AV) 3 A"));
    v.push(p("UF4007", DIODES, "Diode rapide 1000 V, 1 A (trr 75 ns)", diode(1e-12, 2.0, 0.07, 999.8), pk("DO-41", lim(DO41, 1000.0, 1.0, 0.0)), "Ajusté sur la fiche Vishay UF4007 : VF ≈ 1,5 V à 1 A ; trr 75 ns non modélisé ; VRRM 1000 V, IF(AV) 1 A"));
    v.push(p("FR107", DIODES, "Diode rapide 1000 V, 1 A (trr 500 ns)", diode(2e-10, 2.0, 0.1, 999.8), pk("DO-41", lim(DO41, 1000.0, 1.0, 0.0)), "Ajusté sur la fiche Vishay FR107 : VF ≈ 1,25 V à 1 A (1,3 V max) ; trr 500 ns non modélisé ; VRRM 1000 V, IF(AV) 1 A"));
    let s1 = "Modèle LTspice 1N5819 (IS=31.7µ N=1.373 RS=51m) : VF ≈ 0,42 V à 1 A ; la diode Schottky du simulateur n'a pas de claquage inverse";
    v.push(p("1N5817", DIODES, "Diode Schottky 20 V, 1 A", Kind::Schottky { is: 31.7e-6, n: 1.373, rs: 0.051 }, pk("DO-41", lim(th(DO41, 125.0, 25.0, 50.0), 20.0, 1.0, 0.0)), format!("{s1} ; limites fiche : VRRM 20 V, IF(AV) 1 A, Tj 125 °C")));
    v.push(p("1N5819", DIODES, "Diode Schottky 40 V, 1 A (chute ~0,4 V)", Kind::Schottky { is: 31.7e-6, n: 1.373, rs: 0.051 }, pk("DO-41", lim(th(DO41, 125.0, 25.0, 50.0), 40.0, 1.0, 0.0)), "Bibliothèque LTspice (IS=31.7µ N=1.373 RS=51m) ; fiche : VF ≤ 0,6 V à 1 A ; limites : VRRM 40 V, IF(AV) 1 A, Tj 125 °C"));
    v.push(p("1N5822", DIODES, "Diode Schottky 40 V, 3 A", Kind::Schottky { is: 7e-5, n: 1.3, rs: 0.04 }, pk("DO-201", lim(th(DO201, 125.0, 8.0, 20.0), 40.0, 3.0, 0.0)), "Ajusté sur la fiche : VF ≈ 0,48 V à 3 A (IS=70µ N=1,3 RS=40 mΩ) ; VRRM 40 V, IF(AV) 3 A, Tj 125 °C"));
    v.push(p("SB560", DIODES, "Diode Schottky 60 V, 5 A", Kind::Schottky { is: 1e-4, n: 1.3, rs: 0.05 }, pk("DO-201", lim(DO201, 60.0, 5.0, 0.0)), "Ajusté sur la fiche : VF ≈ 0,6 V à 5 A (IS=100µ N=1,3 RS=50 mΩ) ; VRRM 60 V, IF(AV) 5 A"));
    v.push(p("BAT54", DIODES, "Diode Schottky CMS 30 V, 200 mA (faible chute)", Kind::Schottky { is: 1.3e-8, n: 1.1, rs: 1.5 }, pk("SOT-23", lim(SOT23, 30.0, 0.2, 0.2)), "Ajusté sur la fiche : VF ≈ 0,32 V à 1 mA, 0,4 V à 10 mA (IS=13n N=1,1 RS=1,5 Ω) ; VR 30 V, IF 200 mA, Ptot 200 mW"));
    // Zeners: Ptot 500 mW (BZX55, DO-35) or 1 W (1N47xxA, DO-41); IZ max = Ptot / VZ.
    let zener = |name: &'static str, vz: f64, p_w: f64, src: S| {
        let (package, base) = if p_w < 1.0 { ("DO-35", DO35) } else { ("DO-41", DO41_Z) };
        let imax = (p_w / vz * 1000.0).round() / 1000.0;
        p(name, DIODES, format!("Diode Zener {} V, {} mW", fr(vz), (p_w * 1000.0) as u32), Kind::Zener { vz }, pk(package, lim(base, 0.0, imax, p_w)), src)
    };
    let bzx = |vz: f64| -> S { format!("Fiche Vishay BZX55 : VZ {} V nominal à 5 mA (série C, ±5 %), Ptot 500 mW, Tj 175 °C", fr(vz)).into() };
    for (name, vz) in [("BZX55C3V3", 3.3), ("BZX55C3V9", 3.9), ("BZX55C4V7", 4.7)] {
        v.push(zener(name, vz, 0.5, bzx(vz)));
    }
    v.push(zener("BZX55C5V1", 5.1, 0.5, "Fiche Vishay BZX55 : VZ 4,8–5,4 V à 5 mA ; Ptot 500 mW, Tj 175 °C".into()));
    for (name, vz) in [("BZX55C6V2", 6.2), ("BZX55C6V8", 6.8), ("BZX55C8V2", 8.2), ("BZX55C10", 10.0)] {
        v.push(zener(name, vz, 0.5, bzx(vz)));
    }
    v.push(zener("BZX55C12", 12.0, 0.5, "Fiche Vishay BZX55 : VZ 11,4–12,7 V à 5 mA ; Ptot 500 mW, Tj 175 °C".into()));
    for (name, vz) in [("BZX55C15", 15.0), ("BZX55C18", 18.0), ("BZX55C24", 24.0)] {
        v.push(zener(name, vz, 0.5, bzx(vz)));
    }
    for (name, vz) in [("1N4728A", 3.3), ("1N4733A", 5.1), ("1N4742A", 12.0), ("1N4744A", 15.0), ("1N4749A", 24.0)] {
        v.push(zener(name, vz, 1.0, format!("Fiche Vishay 1N47xxA : VZ {} V nominal (±5 %), Ptot 1 W, Tj 200 °C", fr(vz)).into()));
    }
}

fn bridges_and_leds(v: &mut Vec<Part>) {
    let diodes_note = "diodes du modèle générique (VF ≈ 0,9 V par diode)";
    for (name, desc, pack, r, src) in [
        ("DB107", "Pont redresseur 1000 V, 1 A (DIL 4 broches)", "DB-1", lim(SMALL_BRIDGE, 1000.0, 1.0, 0.0), "VRRM 1000 V, IO 1 A ; RθJA typique du boîtier"),
        ("W04M", "Pont redresseur rond 400 V, 1,5 A", "WOM", lim(SMALL_BRIDGE, 400.0, 1.5, 0.0), "VRRM 400 V, IO 1,5 A ; RθJA typique du boîtier"),
        ("KBP206", "Pont redresseur 600 V, 2 A", "KBP", lim(KBP, 600.0, 2.0, 0.0), "VRRM 600 V, IO 2 A ; RθJA typique du boîtier"),
        ("GBU4J", "Pont redresseur 600 V, 4 A (à visser possible)", "GBU", lim(GBU, 600.0, 4.0, 0.0), "Fiche Vishay GBU4J : VRRM 600 V, IO 4 A, RθJC 2,2 K/W, RθJA 22 K/W"),
        ("KBPC3510", "Pont redresseur de puissance 1000 V, 35 A (sur radiateur)", "KBPC", lim(KBPC, 1000.0, 35.0, 0.0), "VRRM 1000 V, IO 35 A sur radiateur ; RθJC typique de la famille KBPC"),
    ] {
        v.push(p(name, BRIDGES, desc, Kind::Bridge, pk(pack, r), format!("Fiche : {src} ; {diodes_note}")));
    }
    // LED (vf = tension à 10 mA) ; limites typiques 5 mm : VR 5 V, IF 30 mA, Ptot 100 mW.
    let l = lim(Rating::NONE, 5.0, 0.03, 0.1);
    v.push(p("LED rouge 5 mm", LEDS, "LED rouge standard, 2,0 V à 20 mA", led(1.95, 0xff2020), pk("5 mm", l), "Valeur typique LED 5 mm rouge (AlGaInP/GaAsP) : VF 2,0 V à 20 mA ; limites VR 5 V, IF 30 mA"));
    v.push(p("LED verte 5 mm", LEDS, "LED verte standard, 2,1 V à 20 mA", led(2.05, 0x20e020), pk("5 mm", l), "Valeur typique LED 5 mm verte (GaP) : VF 2,1 V à 20 mA ; limites VR 5 V, IF 30 mA"));
    v.push(p("LED jaune 5 mm", LEDS, "LED jaune standard, 2,0 V à 20 mA", led(2.0, 0xffd020), pk("5 mm", l), "Valeur typique LED 5 mm jaune : VF 2,0 V à 20 mA ; limites VR 5 V, IF 30 mA"));
    v.push(p("LED bleue 5 mm", LEDS, "LED bleue InGaN, 3,1 V à 20 mA", led(2.95, 0x3060ff), pk("5 mm", l), "Valeur typique LED 5 mm bleue (InGaN) : VF 3,0–3,2 V à 20 mA ; limites VR 5 V, IF 30 mA"));
    v.push(p("LED blanche 5 mm", LEDS, "LED blanche InGaN, 3,1 V à 20 mA", led(2.95, 0xf0f0ff), pk("5 mm", l), "Valeur typique LED 5 mm blanche (InGaN) : VF 3,0–3,2 V à 20 mA ; limites VR 5 V, IF 30 mA"));
    v.push(p("LED IR 940 nm", LEDS, "LED infrarouge 940 nm, 1,2 V à 20 mA", led(1.15, 0x902020), pk("5 mm", lim(Rating::NONE, 5.0, 0.1, 0.19)), "Fiche Vishay TSAL6200 : VF 1,35 V typ. à 100 mA ; VR 5 V, IF 100 mA, Ptot 190 mW"));
}

fn transistors(v: &mut Vec<Part>) {
    // --- Bipolaires ---
    let bc = npn(294.3, 2.39e-14, 7.946, 63.2);
    v.push(p("BC546", BJT, "NPN petit signal 65 V, 100 mA", bc.clone(), pk("TO-92", lim(TO92, 65.0, 0.1, 0.5)), "Même puce que le BC547B (modèle SPICE NXP) ; seule la tension max change : VCEO 65 V, IC 100 mA, Ptot 500 mW"));
    v.push(p("BC547", BJT, "NPN petit signal 45 V, 100 mA (rang B)", bc.clone(), pk("TO-92", lim(TO92, 45.0, 0.1, 0.5)), "Modèle SPICE Philips/NXP BC547B ; limites fiche : VCEO 45 V, IC 100 mA, Ptot 500 mW"));
    v.push(p("BC548", BJT, "NPN petit signal 30 V, 100 mA", bc.clone(), pk("TO-92", lim(TO92, 30.0, 0.1, 0.5)), "Même puce que le BC547B (modèle SPICE NXP) ; VCEO 30 V, IC 100 mA, Ptot 500 mW"));
    v.push(p("BC549", BJT, "NPN faible bruit 30 V, 100 mA", bc.clone(), pk("TO-92", lim(TO92, 30.0, 0.1, 0.5)), "Même puce que le BC547B (modèle SPICE NXP), version faible bruit ; VCEO 30 V, IC 100 mA, Ptot 500 mW"));
    v.push(p("BC550", BJT, "NPN faible bruit 45 V, 100 mA", bc, pk("TO-92", lim(TO92, 45.0, 0.1, 0.5)), "Même puce que le BC547B (modèle SPICE NXP), version faible bruit ; VCEO 45 V, IC 100 mA, Ptot 500 mW"));
    v.push(p("BC557", BJT, "PNP petit signal 45 V, 100 mA (rang B)", pnp(344.4, 3.83e-14, 14.84, 21.11), pk("TO-92", lim(TO92, 45.0, 0.1, 0.5)), "Modèle SPICE Philips/NXP BC557B ; limites fiche : VCEO 45 V, IC 100 mA, Ptot 500 mW"));
    v.push(p("BC337", BJT, "NPN 45 V, 800 mA (TO-92)", bjt(true, 250.0, 0.70, 0.1), pk("TO-92", lim(TO92, 45.0, 0.8, 0.625)), "Fiche onsemi BC337-25 : hFE 160–400 (250 retenu), VBE ≈ 0,70 V à 100 mA (IS déduit) ; VCEO 45 V, IC 800 mA, Ptot 625 mW"));
    v.push(p("BC327", BJT, "PNP 45 V, 800 mA (TO-92)", bjt(false, 250.0, 0.70, 0.1), pk("TO-92", lim(TO92, 45.0, 0.8, 0.625)), "Fiche onsemi BC327-25 : hFE 160–400 (250 retenu), VBE ≈ 0,70 V à 100 mA (IS déduit) ; VCEO 45 V, IC 800 mA, Ptot 625 mW"));
    v.push(p("S8050", BJT, "NPN 25 V, 500 mA (TO-92)", bjt(true, 200.0, 0.70, 0.1), pk("TO-92", lim(TO92, 25.0, 0.5, 0.625)), "Fiche S8050 : hFE 120–400 (200 retenu), VBE ≈ 0,70 V à 100 mA (IS déduit) ; VCEO 25 V, IC 500 mA, Ptot 625 mW"));
    v.push(p("S8550", BJT, "PNP 25 V, 500 mA (TO-92)", bjt(false, 200.0, 0.70, 0.1), pk("TO-92", lim(TO92, 25.0, 0.5, 0.625)), "Fiche S8550 : hFE 120–400 (200 retenu), VBE ≈ 0,70 V à 100 mA (IS déduit) ; VCEO 25 V, IC 500 mA, Ptot 625 mW"));
    v.push(p("2N2222", BJT, "NPN usage général 30 V, 800 mA", npn(200.0, 1e-14, 3.0, 100.0), pk("TO-18", lim(TO18, 30.0, 0.8, 0.5)), "Modèle SPICE Philips 2N2222 (bibliothèque LTspice) ; limites fiche : VCEO 30 V, IC 800 mA, Ptot 500 mW"));
    v.push(p("2N2222A", BJT, "NPN usage général 40 V, 800 mA", npn(255.9, 14.34e-15, 6.092, 74.03), pk("TO-18", lim(TO18, 40.0, 0.8, 0.5)), "Modèle SPICE LTspice 2N2222 (BF=255.9 IS=14.34f BR=6.092 VAF=74.03) ; limites fiche : VCEO 40 V, IC 800 mA, Ptot 500 mW"));
    v.push(p("2N2907", BJT, "PNP usage général 40 V, 600 mA", pnp(250.0, 1e-14, 3.0, 120.0), pk("TO-18", lim(TO18, 40.0, 0.6, 0.4)), "Modèle SPICE Philips 2N2907 (bibliothèque LTspice) ; limites fiche : VCEO 40 V, IC 600 mA, Ptot 400 mW"));
    v.push(p("2N3904", BJT, "NPN petit signal 40 V, 200 mA", npn(300.0, 1e-14, 4.0, 100.0), pk("TO-92", lim(TO92, 40.0, 0.2, 0.625)), "Modèle SPICE Philips 2N3904 (bibliothèque LTspice) ; limites fiche : VCEO 40 V, IC 200 mA, Ptot 625 mW"));
    v.push(p("2N3906", BJT, "PNP petit signal 40 V, 200 mA", pnp(200.0, 1e-14, 4.0, 100.0), pk("TO-92", lim(TO92, 40.0, 0.2, 0.625)), "Modèle SPICE Philips 2N3906 (bibliothèque LTspice) ; limites fiche : VCEO 40 V, IC 200 mA, Ptot 625 mW"));
    // Puissance : RθJC = (Tj − 25 °C) / Ptot(boîtier à 25 °C), comme les fiches.
    v.push(p("BD139", BJT, "NPN moyenne puissance 80 V, 1,5 A", bjt(true, 100.0, 0.75, 0.15), pk("TO-126", lim(th(TO126, 150.0, 10.0, 100.0), 80.0, 1.5, 12.5)), "Fiche BD139-16 : hFE 100–250 (100 retenu), VBE ≈ 0,75 V à 150 mA (IS déduit) ; VCEO 80 V, IC 1,5 A, Ptot 12,5 W (RθJC 10 K/W)"));
    v.push(p("BD140", BJT, "PNP moyenne puissance 80 V, 1,5 A", bjt(false, 100.0, 0.75, 0.15), pk("TO-126", lim(th(TO126, 150.0, 10.0, 100.0), 80.0, 1.5, 12.5)), "Fiche BD140-16 : hFE 100–250 (100 retenu), VBE ≈ 0,75 V à 150 mA (IS déduit) ; VCEO 80 V, IC 1,5 A, Ptot 12,5 W (RθJC 10 K/W)"));
    v.push(p("TIP31C", BJT, "NPN puissance 100 V, 3 A", bjt(true, 50.0, 0.80, 1.0), pk("TO-220", lim(th(TO220, 150.0, 3.125, 62.5), 100.0, 3.0, 40.0)), "Fiche onsemi TIP31C : hFE ≥ 25 à 1 A (50 typique retenu), VBE ≈ 0,8 V à 1 A (IS déduit) ; VCEO 100 V, IC 3 A, Ptot 40 W"));
    v.push(p("TIP32C", BJT, "PNP puissance 100 V, 3 A", bjt(false, 50.0, 0.80, 1.0), pk("TO-220", lim(th(TO220, 150.0, 3.125, 62.5), 100.0, 3.0, 40.0)), "Fiche onsemi TIP32C : hFE ≥ 25 à 1 A (50 typique retenu), VBE ≈ 0,8 V à 1 A (IS déduit) ; VCEO 100 V, IC 3 A, Ptot 40 W"));
    v.push(p("TIP41C", BJT, "NPN puissance 100 V, 6 A", bjt(true, 50.0, 0.85, 1.0), pk("TO-220", lim(th(TO220, 150.0, 1.92, 62.5), 100.0, 6.0, 65.0)), "Fiche onsemi TIP41C : hFE 15–75 (50 typique retenu), VBE ≈ 0,85 V à 1 A (IS déduit) ; VCEO 100 V, IC 6 A, Ptot 65 W"));
    v.push(p("TIP42C", BJT, "PNP puissance 100 V, 6 A", bjt(false, 50.0, 0.85, 1.0), pk("TO-220", lim(th(TO220, 150.0, 1.92, 62.5), 100.0, 6.0, 65.0)), "Fiche onsemi TIP42C : hFE 15–75 (50 typique retenu), VBE ≈ 0,85 V à 1 A (IS déduit) ; VCEO 100 V, IC 6 A, Ptot 65 W"));
    v.push(p(
        "TIP120",
        BJT,
        "NPN Darlington 60 V, 5 A",
        npn(1000.0, 3.06e-24, 1.0, 0.0),
        pk("TO-220", lim(th(TO220, 150.0, 1.92, 62.5), 60.0, 5.0, 65.0)),
        "Fiche onsemi : hFE ≥ 1000 ; une seule jonction équivalente (VBE 1,4 V à 1 A), VCE(sat) sous-estimé ; VCEO 60 V, IC 5 A, Ptot 65 W",
    ));
    v.push(p("TIP125", BJT, "PNP Darlington 60 V, 5 A", pnp(1000.0, 3.06e-24, 1.0, 0.0), pk("TO-220", lim(th(TO220, 150.0, 1.92, 62.5), 60.0, 5.0, 65.0)), "Complémentaire du TIP120, fiche onsemi : hFE ≥ 1000, même jonction équivalente (VBE 1,4 V à 1 A) ; VCEO 60 V, IC 5 A, Ptot 65 W"));
    v.push(p("TIP3055", BJT, "NPN puissance 60 V, 15 A (TO-247)", bjt(true, 40.0, 1.1, 4.0), pk("TO-247", lim(th(TO247, 150.0, 1.39, 40.0), 60.0, 15.0, 90.0)), "Fiche onsemi TIP3055 : hFE 20–70 à 4 A (40 retenu), VBE ≈ 1,1 V à 4 A (1,8 V max) ; VCEO 60 V, IC 15 A, Ptot 90 W"));
    v.push(p("2N3055", BJT, "NPN puissance 60 V, 15 A (boîtier métal TO-3)", bjt(true, 40.0, 1.1, 4.0), pk("TO-3", lim(th(TO3, 200.0, 1.52, 35.0), 60.0, 15.0, 115.0)), "Fiche onsemi 2N3055 : hFE 20–70 à 4 A (40 retenu), VBE ≈ 1,1 V à 4 A (1,5 V max) ; VCEO 60 V, IC 15 A, Ptot 115 W, Tj 200 °C"));
    v.push(p("MJE13005", BJT, "NPN commutation 400 V, 4 A (alimentations à découpage)", bjt(true, 25.0, 0.85, 1.0), pk("TO-220", lim(th(TO220, 150.0, 1.67, 62.5), 400.0, 4.0, 75.0)), "Fiche onsemi MJE13005 : hFE 10–60 à 1 A (25 retenu), VBE ≈ 0,85 V à 1 A ; VCEO 400 V, IC 4 A, Ptot 75 W"));
    // --- MOSFET (pas de RD/RS dans le modèle : KP ajusté pour retrouver RDS(on)) ---
    v.push(p("IRF540N", MOS, "MOSFET canal N 100 V, 33 A, 44 mΩ", Kind::NMos { vth: 3.0, k: 3.25, lambda: 0.0 }, pk("TO-220", lim(th(TO220, 175.0, 1.15, 62.5), 100.0, 33.0, 130.0)), "Fiche Infineon : VGS(th) 2–4 V (3 V retenu), RDS(on) 44 mΩ à VGS 10 V ; ID 33 A, Ptot 130 W, Tj 175 °C"));
    v.push(p("IRF9540", MOS, "MOSFET canal P 100 V, 19 A, 200 mΩ", Kind::PMos { vth: -3.0, k: 0.71, lambda: 0.0 }, pk("TO-220", lim(th(TO220, 175.0, 1.0, 62.5), 100.0, 19.0, 150.0)), "Fiche Vishay : VGS(th) −2 à −4 V, RDS(on) 0,2 Ω à VGS −10 V ; ID 19 A, Ptot 150 W, Tj 175 °C"));
    v.push(p("IRLZ44N", MOS, "MOSFET canal N logique 55 V, 47 A (commande 5 V)", Kind::NMos { vth: 1.5, k: 11.4, lambda: 0.0 }, pk("TO-220", lim(th(TO220, 175.0, 1.4, 62.5), 55.0, 47.0, 110.0)), "Fiche Infineon : VGS(th) 1–2 V, RDS(on) 25 mΩ à VGS 5 V, 35 mΩ à 4 V ; ID 47 A, Ptot 110 W, Tj 175 °C"));
    v.push(p("2N7000", MOS, "MOSFET canal N petit signal 60 V, 200 mA", Kind::NMos { vth: 2.1, k: 0.105, lambda: 0.0 }, pk("TO-92", lim(th(TO92, 150.0, 83.3, 357.0), 60.0, 0.2, 0.35)), "Fiche onsemi : VGS(th) 2,1 V typ., RDS(on) 1,2 Ω typ. à VGS 10 V ; ID 200 mA, Ptot 350 mW"));
    v.push(p("BS170", MOS, "MOSFET canal N petit signal 60 V, 500 mA", mos(2.1, 1.8, 10.0), pk("TO-92", lim(th(TO92, 150.0, 83.3, 357.0), 60.0, 0.5, 0.35)), "Fiche onsemi BS170 : VGS(th) 0,8–3 V (2,1 V retenu), RDS(on) ≤ 5 Ω à 10 V (1,8 Ω typique retenu) ; ID 500 mA, Ptot 350 mW"));
    v.push(p("IRFZ44N", MOS, "MOSFET canal N 55 V, 49 A, 17,5 mΩ", mos(3.0, 0.0175, 10.0), pk("TO-220", lim(th(TO220, 175.0, 1.6, 62.5), 55.0, 49.0, 94.0)), "Fiche Infineon IRFZ44N : VGS(th) 2–4 V (3 V retenu), RDS(on) 17,5 mΩ max à VGS 10 V ; ID 49 A, Ptot 94 W, Tj 175 °C"));
    v.push(p("IRF3205", MOS, "MOSFET canal N 55 V, 110 A, 8 mΩ", mos(3.0, 0.008, 10.0), pk("TO-220", lim(th(TO220, 175.0, 0.75, 62.5), 55.0, 110.0, 200.0)), "Fiche Infineon IRF3205 : VGS(th) 2–4 V (3 V retenu), RDS(on) 8 mΩ max à VGS 10 V ; ID 110 A (limité par le boîtier), Ptot 200 W, Tj 175 °C"));
    v.push(p("IRF840", MOS, "MOSFET canal N 500 V, 8 A, 0,85 Ω", mos(3.0, 0.85, 10.0), pk("TO-220", lim(th(TO220, 150.0, 1.0, 62.5), 500.0, 8.0, 125.0)), "Fiche Vishay IRF840 : VGS(th) 2–4 V (3 V retenu), RDS(on) 0,85 Ω max à VGS 10 V ; ID 8 A, Ptot 125 W, Tj 150 °C"));
    v.push(p("IRF4905", MOS, "MOSFET canal P 55 V, 74 A, 20 mΩ", mos(-3.0, 0.02, 10.0), pk("TO-220", lim(th(TO220, 175.0, 0.75, 62.5), 55.0, 74.0, 200.0)), "Fiche Infineon IRF4905 : VGS(th) −2 à −4 V (−3 V retenu), RDS(on) 20 mΩ max à VGS −10 V ; ID 74 A (limité par le boîtier), Ptot 200 W, Tj 175 °C"));
    v.push(p("IRLB8721", MOS, "MOSFET canal N logique 30 V, 62 A (commande 4,5 V)", mos(1.8, 0.016, 4.5), pk("TO-220", lim(th(TO220, 175.0, 2.3, 62.5), 30.0, 62.0, 65.0)), "Fiche Infineon IRLB8721 : VGS(th) 1,35–2,35 V (1,8 V retenu), RDS(on) 16 mΩ max à VGS 4,5 V (8,7 mΩ à 10 V) ; ID 62 A, Ptot 65 W, Tj 175 °C"));
    // --- IGBT : k ajusté sur VCE(on) à VGE = 15 V (coude 0,7 V du modèle) ; la diode antiparallèle n'est pas modélisée ---
    v.push(p("IRG4PC40U", IGBT, "IGBT ultra-rapide 600 V, 20 A (TO-247)", Kind::Igbt { vth: 4.5, k: 1.96 }, pk("TO-247", lim(th(TO247, 150.0, 0.77, 40.0), 600.0, 20.0, 160.0)), "Fiche Infineon : VGE(th) 3–6 V (4,5 V retenu), VCE(on) 1,72 V typ. à 20 A, VGE 15 V (k ajusté) ; IC 20 A à 100 °C, Ptot 160 W, RθJC 0,77 K/W"));
    v.push(p("FGA25N120ANTD", IGBT, "IGBT 1200 V, 25 A (TO-3PN, cuisson à induction)", Kind::Igbt { vth: 5.5, k: 2.17 }, pk("TO-247", lim(th(TO247, 150.0, 0.4, 40.0), 1200.0, 25.0, 312.0)), "Fiche Fairchild : VGE(th) 4–7 V (5,5 V retenu), VCE(sat) 2,0 V typ. à 25 A, VGE 15 V (k ajusté) ; IC 25 A à 100 °C, Ptot 312 W ; diode intégrée non modélisée"));
}

fn thyristors_and_optos(v: &mut Vec<Part>) {
    let tri = |name: &'static str, desc: &'static str, igt: f64, ih: f64, pack: &'static str, r: Rating, src: &'static str| p(name, THY, desc, Kind::Triac { igt, ih }, pk(pack, r), src);
    v.push(tri("BT136", "Triac 600 V, 4 A", 5e-3, 1.2e-3, "TO-220", lim(th(TO220, 125.0, 3.0, 62.5), 600.0, 4.0, 0.0), "Fiche NXP BT136-600 : IGT 5 mA typ. (T2+ G+), IH 1,2 mA typ. ; VDRM 600 V, IT(RMS) 4 A, Tj 125 °C"));
    v.push(tri("BT137", "Triac 600 V, 8 A", 5e-3, 1.2e-3, "TO-220", lim(th(TO220, 125.0, 2.0, 62.5), 600.0, 8.0, 0.0), "Famille NXP BT13x : IGT / IH typiques comme le BT136 ; VDRM 600 V, IT(RMS) 8 A, Tj 125 °C"));
    v.push(tri("BT138", "Triac 600 V, 12 A", 5e-3, 1.2e-3, "TO-220", lim(th(TO220, 125.0, 1.5, 62.5), 600.0, 12.0, 0.0), "Famille NXP BT13x : IGT / IH typiques comme le BT136 ; VDRM 600 V, IT(RMS) 12 A, Tj 125 °C"));
    v.push(tri("BTA16-600B", "Triac 600 V, 16 A (boîtier isolé)", 50e-3, 50e-3, "TO-220 isolé", lim(th(TO220, 125.0, 2.1, 62.5), 600.0, 16.0, 0.0), "Fiche ST BTA16-600B : IGT ≤ 50 mA, IH ≤ 50 mA (valeurs maximales retenues) ; VDRM 600 V, IT(RMS) 16 A"));
    v.push(tri("BTA41-600B", "Triac 600 V, 40 A (boîtier isolé)", 50e-3, 80e-3, "TOP-3 isolé", lim(th(TO247, 125.0, 0.8, 40.0), 600.0, 40.0, 0.0), "Fiche ST BTA41-600B : IGT ≤ 50 mA, IH ≤ 80 mA (valeurs maximales retenues) ; VDRM 600 V, IT(RMS) 40 A"));
    v.push(tri("TIC206D", "Triac sensible 400 V, 4 A", 5e-3, 15e-3, "TO-220", lim(th(TO220, 110.0, 3.1, 62.5), 400.0, 4.0, 0.0), "Fiche Bourns TIC206D : IGT ≤ 5 mA (quadrants 1 à 3), IH ≤ 15 mA (maximales retenues) ; VDRM 400 V, IT(RMS) 4 A, Tj 110 °C"));
    v.push(tri("TIC226D", "Triac 400 V, 8 A", 50e-3, 30e-3, "TO-220", lim(th(TO220, 110.0, 1.8, 62.5), 400.0, 8.0, 0.0), "Fiche Bourns TIC226D : IGT ≤ 50 mA (quadrants 1 à 3), IH ≤ 30 mA (maximales retenues) ; VDRM 400 V, IT(RMS) 8 A, Tj 110 °C"));
    let scr = |name: &'static str, desc: &'static str, igt: f64, ih: f64, pack: &'static str, r: Rating, src: &'static str| p(name, THY, desc, Kind::Thyristor { igt, ih }, pk(pack, r), src);
    v.push(scr("BT151", "Thyristor 500 V, 12 A", 2e-3, 7e-3, "TO-220", lim(th(TO220, 125.0, 1.3, 62.5), 500.0, 12.0, 0.0), "Fiche NXP BT151-500R : IGT 2 mA typ., IH 7 mA typ. ; VDRM 500 V, IT(RMS) 12 A, Tj 125 °C"));
    v.push(scr("TYN612", "Thyristor 600 V, 12 A", 15e-3, 40e-3, "TO-220", lim(th(TO220, 125.0, 1.3, 62.5), 600.0, 12.0, 0.0), "Fiche ST TYN612 : IGT ≤ 15 mA, IH ≤ 40 mA (maximales retenues) ; VDRM 600 V, IT(RMS) 12 A"));
    v.push(scr("C106D", "Thyristor sensible 400 V, 4 A", 200e-6, 3e-3, "TO-126", lim(th(TO126, 110.0, 3.0, 75.0), 400.0, 4.0, 0.0), "Fiche onsemi C106D : IGT 200 µA typ., IH 3 mA typ. ; VDRM 400 V, IT(RMS) 4 A"));
    v.push(p("DB3", THY, "Diac de déclenchement 32 V (gradateurs)", Kind::Diac { vbo: 32.0 }, pk("DO-35", lim(th(DO35, 125.0, 0.0, 300.0), 0.0, 0.0, 0.15)), "Fiche ST DB3 : VBO 28–36 V, ΔV ≥ 5 V ; Ptot 150 mW"));
    // --- Optocoupleurs ---
    v.push(p("PC817", OPTO, "Optocoupleur phototransistor", Kind::Optocoupler { ctr: 1.0 }, pk("DIP-4", lim(Rating::NONE, 80.0, 0.05, 0.2)), "Fiche Sharp : CTR 50–600 % selon le rang, 100 % retenu ; VF 1,2 V ; VCEO 80 V, IC 50 mA"));
    v.push(p("4N25", OPTO, "Optocoupleur phototransistor, base accessible (30 V)", Kind::Optocoupler { ctr: 0.2 }, pk("DIP-6", lim(Rating::NONE, 30.0, 0.05, 0.15)), "Fiche Vishay 4N25 : CTR ≥ 20 % à 10 mA (minimum garanti retenu), VCEO 30 V, IC 50 mA, Ptot détecteur 150 mW (valeurs variables selon fabricant)"));
    v.push(p("4N35", OPTO, "Optocoupleur phototransistor, CTR élevé (30 V)", Kind::Optocoupler { ctr: 1.0 }, pk("DIP-6", lim(Rating::NONE, 30.0, 0.05, 0.15)), "Fiche Vishay/Broadcom 4N35 : CTR ≥ 100 % à 10 mA (minimum retenu), VCEO 30 V, IC 50 mA, Ptot détecteur 150 mW (valeurs variables selon fabricant)"));
    let opt = |name: &'static str, desc: &'static str, ift: f64, vdrm: f64, src: &'static str| p(name, OPTO, desc, Kind::OptoTriac { ift }, pk("DIP-6", lim(Rating::NONE, vdrm, 0.1, 0.3)), src);
    v.push(opt("MOC3021", "Optotriac 400 V, IFT 15 mA (sans détection de zéro)", 15e-3, 400.0, "Fiche onsemi MOC3021 : IFT ≤ 15 mA, VDRM 400 V, IT(RMS) 100 mA, Ptot 300 mW"));
    v.push(opt("MOC3023", "Optotriac 400 V, IFT 5 mA (sans détection de zéro)", 5e-3, 400.0, "Fiche onsemi MOC3023 : IFT ≤ 5 mA, VDRM 400 V, IT(RMS) 100 mA, Ptot 300 mW"));
    v.push(opt("MOC3041", "Optotriac 400 V, IFT 15 mA (détection de zéro non modélisée)", 15e-3, 400.0, "Fiche onsemi MOC3041 : IFT ≤ 15 mA, VDRM 400 V ; la détection de passage par zéro n'est pas modélisée"));
    v.push(opt("MOC3063", "Optotriac 600 V, IFT 5 mA (détection de zéro non modélisée)", 5e-3, 600.0, "Fiche onsemi MOC3063 : IFT ≤ 5 mA, VDRM 600 V ; la détection de passage par zéro n'est pas modélisée"));
}

fn regulators_and_ics(v: &mut Vec<Part>) {
    // --- Régulateurs linéaires positifs (µA78xx, TO-220, 1,5 A) ---
    let reg = |name: &'static str, vout: f64, vin_max: f64, iq: f64, src: S| {
        p(name, REGS, format!("Régulateur linéaire {} V, 1 A", fr(vout)), Kind::Regulator { vout, dropout: 2.0, iq }, pk("TO-220", lim(TO220, vin_max, 1.5, 0.0)), src)
    };
    v.push(reg("LM7805", 5.0, 35.0, 4.2e-3, "Fiche TI µA7805 : chute 2 V, IQ 4,2 mA ; VIN max 35 V, IO 1,5 A, Tj 150 °C".into()));
    v.push(reg("LM7809", 9.0, 35.0, 4.3e-3, "Fiche TI µA7809 : chute 2 V, IQ ≈ 4,3 mA ; VIN max 35 V, IO 1,5 A, Tj 150 °C".into()));
    v.push(reg("LM7812", 12.0, 35.0, 4.3e-3, "Fiche TI µA7812 : chute 2 V, IQ 4,3 mA ; VIN max 35 V, IO 1,5 A, Tj 150 °C".into()));
    v.push(reg("LM7815", 15.0, 35.0, 4.4e-3, "Fiche TI µA7815 : chute 2 V, IQ ≈ 4,4 mA ; VIN max 35 V, IO 1,5 A, Tj 150 °C".into()));
    v.push(reg("LM7824", 24.0, 40.0, 4.6e-3, "Fiche TI µA7824 : chute 2 V, IQ ≈ 4,6 mA ; VIN max 40 V, IO 1,5 A, Tj 150 °C".into()));
    // --- Négatifs (µA79xx) : IN et OUT négatifs, GND = 0 V ---
    for (name, vout) in [("LM7905", -5.0), ("LM7912", -12.0), ("LM7915", -15.0)] {
        v.push(p(
            name,
            REGS,
            format!("Régulateur linéaire négatif {} V, 1 A", fr(vout)),
            Kind::Regulator { vout, dropout: 2.0, iq: 1.5e-3 },
            pk("TO-220", lim(TO220, 35.0, 1.5, 0.0)),
            "Fiche TI µA79xx : chute 2 V, IQ ≈ 1,5 mA ; |VIN| max 35 V, IO 1,5 A, Tj 150 °C (brochage 79xx : GND, IN, OUT, le modèle utilise IN / GND / OUT)",
        ));
    }
    v.push(p("LM317", REGS, "Régulateur ajustable 1,25–37 V (broche GND = ADJ)", Kind::Regulator { vout: 1.25, dropout: 2.0, iq: 50e-6 }, pk("TO-220", lim(TO220, 40.0, 1.5, 0.0)), "Fiche TI : VREF 1,25 V, IADJ 50 µA ; écart VIN−VOUT max 40 V, IO 1,5 A"));
    v.push(p("LM337", REGS, "Régulateur ajustable négatif −1,25 à −37 V (broche GND = ADJ)", Kind::Regulator { vout: -1.25, dropout: 2.0, iq: 65e-6 }, pk("TO-220", lim(TO220, 40.0, 1.5, 0.0)), "Fiche TI : VREF −1,25 V, IADJ 65 µA ; écart VIN−VOUT max 40 V, IO 1,5 A"));
    // --- LDO CMS et boîtiers divers ---
    let ldo = |name: &'static str, vout: f64, dropout: f64, vin_max: f64, src: &'static str| {
        p(name, REGS, format!("Régulateur LDO {} V, 1 A, chute {} V (SOT-223)", fr(vout), fr(dropout)), Kind::Regulator { vout, dropout, iq: 5e-3 }, pk("SOT-223", lim(SOT223, vin_max, 1.0, 0.0)), src)
    };
    v.push(ldo("AMS1117-3.3", 3.3, 1.1, 15.0, "Fiche AMS1117 : chute 1,1 V typ. à 800 mA, IQ 5 mA ; VIN max 15 V, IO 1 A"));
    v.push(ldo("AMS1117-5.0", 5.0, 1.1, 15.0, "Fiche AMS1117 : chute 1,1 V typ. à 800 mA, IQ 5 mA ; VIN max 15 V, IO 1 A"));
    v.push(ldo("LM1117-3.3", 3.3, 1.2, 15.0, "Fiche TI LM1117 : chute 1,2 V typ. à 800 mA, IQ 5 mA ; VIN max 15 V, IO 0,8 A"));
    v.push(ldo("LM1117-5.0", 5.0, 1.2, 15.0, "Fiche TI LM1117 : chute 1,2 V typ. à 800 mA, IQ 5 mA ; VIN max 15 V, IO 0,8 A"));
    v.push(p("LM2940-5", REGS, "Régulateur LDO 5 V, 1 A, chute 0,5 V", Kind::Regulator { vout: 5.0, dropout: 0.5, iq: 1.5e-3 }, pk("TO-220", lim(TO220, 26.0, 1.0, 0.0)), "Fiche TI LM2940-5.0 : chute 0,5 V typ. à 1 A, IQ ≈ 1,5 mA à faible charge (≈ 10 mA à 1 A, non modélisé) ; VIN max 26 V, IO 1 A"));
    v.push(p(
        "MCP1700-3.3",
        REGS,
        "Régulateur LDO 3,3 V, 250 mA, très faible consommation",
        Kind::Regulator { vout: 3.3, dropout: 0.178, iq: 1.6e-6 },
        pk("TO-92", lim(th(TO92, 150.0, 0.0, 132.0), 6.0, 0.25, 0.0)),
        "Fiche Microchip MCP1700 : chute 178 mV typ. à 250 mA, IQ 1,6 µA typ. ; VIN max 6 V, IO 250 mA, RθJA 132 K/W (TO-92)",
    ));
    v.push(p("L4940V5", REGS, "Régulateur LDO 5 V, 1,5 A, chute 0,45 V", Kind::Regulator { vout: 5.0, dropout: 0.45, iq: 3e-3 }, pk("TO-220", lim(TO220, 18.0, 1.5, 0.0)), "Fiche ST L4940V5 : chute 0,45 V typ. à 1,5 A, IQ ≈ 3 mA (typique à vide) ; VIN max 18 V, IO 1,5 A"));
    v.push(p("TL431", REGS, "Référence de tension ajustable 2,495–36 V (zener programmable)", Kind::ShuntRef { vref: 2.495 }, pk("TO-92", lim(th(TO92, 150.0, 55.0, 140.0), 37.0, 0.1, 0.0)), "Fiche TI TL431 : VREF 2,495 V (±0,5 % pour la version A), IK mini 1 mA ; VKA max 37 V, IK 100 mA, RθJA 140 K/W (TO-92)"));
    // --- Convertisseurs à découpage (modèle moyenné, Kind::BuckRegulator) ---
    for (name, vout, eff) in [("LM2596-3.3", 3.3, 0.73), ("LM2596-5.0", 5.0, 0.80), ("LM2596-12", 12.0, 0.90)] {
        v.push(p(
            name,
            REGS,
            format!("Convertisseur abaisseur à découpage {} V, 3 A", fr(vout)),
            Kind::BuckRegulator { vout, eff },
            pk("TO-263", lim(D2PAK, 40.0, 3.0, 0.0)),
            "Fiche TI LM2596 : 150 kHz, rendement typ. 73 % (3,3 V), 80 % (5 V), 90 % (12 V) ; VIN max 40 V, IO 3 A ; modèle moyenné, sans ondulation",
        ));
    }
    // --- Circuits intégrés ---
    let op = |name: &'static str, desc: &'static str, gain: f64, pack: &'static str, r: Rating, src: &'static str| p(name, ICS, desc, Kind::OpAmp5 { gain }, pk(pack, r), src);
    v.push(op("LM358", "Double AOP basse consommation (alimentation unique)", 1e5, "DIP-8", lim(DIP8, 32.0, 0.0, 0.0), "Fiche TI : gain 100 dB ; alimentation max 32 V"));
    v.push(op("LM324", "Quadruple AOP basse consommation (alimentation unique)", 1e5, "DIP-14", lim(DIP14, 32.0, 0.0, 0.0), "Fiche TI : gain 100 dB ; alimentation max 32 V"));
    v.push(op("LM741", "AOP classique à alimentation symétrique", 2e5, "DIP-8", lim(DIP8, 44.0, 0.0, 0.5), "Fiche TI : gain 200 V/mV typ. (106 dB) ; alimentation ±22 V max, dissipation 500 mW"));
    v.push(op("TL071", "AOP à entrées JFET, faible bruit", 2e5, "DIP-8", lim(DIP8, 36.0, 0.0, 0.68), "Fiche TI : gain 106 dB ; alimentation ±18 V max, dissipation 680 mW"));
    v.push(op("TL072", "Double AOP à entrées JFET, faible bruit", 2e5, "DIP-8", lim(DIP8, 36.0, 0.0, 0.68), "Fiche TI : gain 106 dB ; alimentation ±18 V max, dissipation 680 mW"));
    v.push(op("TL074", "Quadruple AOP à entrées JFET, faible bruit", 2e5, "DIP-14", lim(DIP14, 36.0, 0.0, 0.68), "Fiche TI : gain 106 dB ; alimentation ±18 V max, dissipation 680 mW"));
    v.push(op("NE5532", "Double AOP audio faible bruit", 1e5, "DIP-8", lim(DIP8, 44.0, 0.0, 0.0), "Fiche TI : gain 100 V/mV typ. (100 dB) ; alimentation ±22 V max"));
    let cmp = |name: &'static str, src: &'static str| {
        p(name, ICS, "Comparateur, sortie collecteur ouvert (modélisée en push-pull 0 / 5 V)", Kind::Comparator { vhigh: 5.0, vlow: 0.0 }, pk("DIP-8", lim(DIP8, 36.0, 0.0, 0.0)), src)
    };
    v.push(cmp("LM393", "Fiche TI : alimentation max 36 V ; sortie collecteur ouvert modélisée en push-pull (pas de résistance de rappel à ajouter)"));
    v.push(cmp("LM311", "Fiche TI : alimentation max 36 V ; sortie collecteur ouvert modélisée en push-pull (pas de résistance de rappel à ajouter)"));
    v.push(p("NE555", ICS, "Temporisateur 555", Kind::Timer555, pk("DIP-8", lim(DIP8, 18.0, 0.2, 0.0)), "Modèle comportemental ; fiche TI : VCC max 18 V, courant de sortie 200 mA"));
    v.push(p("LM555", ICS, "Temporisateur 555 (National / TI)", Kind::Timer555, pk("DIP-8", lim(DIP8, 16.0, 0.2, 0.0)), "Modèle comportemental ; fiche TI LM555 : VCC max 16 V, courant de sortie 200 mA"));
    v.push(p("TLC555", ICS, "Temporisateur 555 CMOS faible consommation (2–18 V)", Kind::Timer555, pk("DIP-8", lim(DIP8, 18.0, 0.0, 0.0)), "Modèle comportemental ; fiche TI TLC555 : VDD max 18 V"));
}

/// Electrolytics: (µF, V, ESR Ω at 100 kHz / 20 °C, radial case). ESR ≈ the impedance at 100 kHz of
/// the Panasonic FR/FC and Nichicon low-ESR 105 °C ranges (400 V: standard 105 °C range); ±30 %.
const ELECTROLYTICS: &[(f64, f64, f64, &str)] = &[
    (1.0, 50.0, 6.0, "Ø5×11"),
    (4.7, 50.0, 2.5, "Ø5×11"),
    (10.0, 16.0, 1.8, "Ø5×11"),
    (10.0, 50.0, 1.6, "Ø5×11"),
    (22.0, 25.0, 0.9, "Ø5×11"),
    (47.0, 25.0, 0.55, "Ø6,3×11"),
    (47.0, 63.0, 0.65, "Ø8×11,5"),
    (100.0, 16.0, 0.32, "Ø6,3×11"),
    (100.0, 25.0, 0.28, "Ø6,3×11"),
    (100.0, 50.0, 0.30, "Ø8×11,5"),
    (220.0, 25.0, 0.14, "Ø8×11,5"),
    (220.0, 35.0, 0.13, "Ø10×12,5"),
    (470.0, 16.0, 0.085, "Ø8×15"),
    (470.0, 25.0, 0.065, "Ø10×16"),
    (470.0, 63.0, 0.055, "Ø16×25"),
    (1000.0, 16.0, 0.045, "Ø10×16"),
    (1000.0, 25.0, 0.034, "Ø10×20"),
    (1000.0, 35.0, 0.030, "Ø12,5×20"),
    (1000.0, 50.0, 0.028, "Ø16×25"),
    (2200.0, 25.0, 0.022, "Ø16×25"),
    (2200.0, 35.0, 0.020, "Ø16×31,5"),
    (4700.0, 25.0, 0.014, "Ø18×35,5"),
    (4700.0, 35.0, 0.013, "Ø22×40"),
    (4.7, 400.0, 10.0, "Ø10×16"),
    (10.0, 400.0, 7.0, "Ø10×20"),
    (22.0, 400.0, 4.0, "Ø12,5×25"),
    (47.0, 400.0, 2.0, "Ø16×31,5"),
    (100.0, 400.0, 1.0, "Ø18×35,5"),
];

/// "34 mΩ" / "1,8 Ω".
fn fr_ohm(x: f64) -> String {
    if x < 1.0 { format!("{} mΩ", fr((x * 1000.0).round())) } else { format!("{} Ω", fr(x)) }
}

fn capacitors(v: &mut Vec<Part>) {
    for &(uf, volts, esr, case) in ELECTROLYTICS {
        v.push(p(
            format!("{} µF {} V", fr(uf), fr(volts)),
            ELEC,
            format!("Condensateur chimique {} µF {} V, ESR {}, radial {case} mm", fr(uf), fr(volts), fr_ohm(esr)),
            Kind::Electrolytic { farads: uf * 1e-6, esr },
            pk(format!("Radial {case} mm"), lim(Rating::NONE, volts, 0.0, 0.0)),
            format!("ESR ≈ impédance à 100 kHz des séries Panasonic FR / Nichicon 105 °C (valeur typique, ±30 %) ; tension de service {} V ; ne pas inverser", fr(volts)),
        ));
    }
    // Céramiques multicouches : les tensions de service des séries courantes.
    for (name, farads, volts, desc) in [
        ("22 pF C0G 50 V", 22e-12, 50.0, "Condensateur céramique 22 pF, C0G (NP0), 50 V"),
        ("100 pF C0G 50 V", 100e-12, 50.0, "Condensateur céramique 100 pF, C0G (NP0), 50 V"),
        ("1 nF X7R 50 V", 1e-9, 50.0, "Condensateur céramique 1 nF, X7R, 50 V"),
        ("10 nF X7R 50 V", 10e-9, 50.0, "Condensateur céramique 10 nF, X7R, 50 V"),
        ("100 nF X7R 50 V", 100e-9, 50.0, "Condensateur céramique de découplage 100 nF, X7R, 50 V"),
        ("1 µF X7R 25 V", 1e-6, 25.0, "Condensateur céramique CMS 1 µF, X7R, 25 V"),
    ] {
        v.push(p(name, CAPS, desc, Kind::Capacitor { farads }, pk("Céramique multicouche", lim(Rating::NONE, volts, 0.0, 0.0)), format!("Valeur nominale ; tension de service {volts} V des séries MLCC courantes (C0G / X7R) ; dérive en tension et en température non modélisée")));
    }
    // Film polyester MKT (Vishay MKT1822 / Wima MKS) : tension continue de service.
    for (name, farads, volts) in [
        ("MKT 100 nF 63 V", 100e-9, 63.0),
        ("MKT 100 nF 250 V", 100e-9, 250.0),
        ("MKT 100 nF 400 V", 100e-9, 400.0),
        ("MKT 1 µF 63 V", 1e-6, 63.0),
        ("MKT 1 µF 250 V", 1e-6, 250.0),
        ("MKT 1 µF 400 V", 1e-6, 400.0),
    ] {
        v.push(p(name, CAPS, format!("Condensateur film polyester {name}, {volts} V continu"), Kind::Capacitor { farads }, pk("Film radial (pas 5–15 mm)", lim(Rating::NONE, volts, 0.0, 0.0)), format!("Valeur nominale ; tension de service {volts} V continu des séries MKT courantes (Vishay MKT1822)")));
    }
    // X2 : 275 V~ = 389 V crête.
    for (name, farads, desc) in [("X2 100 nF 275 V~", 100e-9, "Condensateur antiparasite X2 100 nF, 275 V~ (secteur)"), ("X2 470 nF 275 V~", 470e-9, "Condensateur antiparasite X2 470 nF, 275 V~ (secteur)")] {
        v.push(p(name, CAPS, desc, Kind::Capacitor { farads }, pk("Film X2 radial (pas 15–22,5 mm)", lim(Rating::NONE, 389.0, 0.0, 0.0)), "Valeur nominale ; 275 V~ (norme X2) = 389 V crête ; séries courantes (Vishay MKP339, Kemet R46)"));
    }
}

fn resistors_and_sensors(v: &mut Vec<Part>) {
    // Résistances de puissance : imax = √(Pmax / R).
    let power = |name: &'static str, desc: &'static str, ohms: f64, watts: f64, pack: &'static str, src: &'static str| {
        let imax = ((watts / ohms).sqrt() * 100.0).round() / 100.0;
        p(name, RES, desc, Kind::Resistor { ohms }, pk(pack, lim(Rating::NONE, 0.0, imax, watts)), src)
    };
    v.push(power("Shunt 0,1 Ω 5 W", "Résistance de mesure de courant 0,1 Ω, 5 W, 1 %", 0.1, 5.0, "Axial 5 W", "Valeurs usuelles des shunts bobinés 5 W ; ne dissipe 5 W qu'avec un bon refroidissement"));
    v.push(power("Ciment 10 Ω 5 W", "Résistance bobinée en boîtier céramique (ciment) 10 Ω, 5 W", 10.0, 5.0, "Ciment 22×9×9 mm", "Valeurs usuelles des résistances ciment 5 W ; chauffe fort, laisser de l'air autour"));
    v.push(power("Ciment 0,47 Ω 5 W", "Résistance ciment 0,47 Ω, 5 W (émetteur d'étage de puissance)", 0.47, 5.0, "Ciment 22×9×9 mm", "Valeurs usuelles des résistances ciment 5 W"));
    v.push(power("Aluminium 22 Ω 10 W", "Résistance bobinée en boîtier aluminium 22 Ω, 10 W (sur châssis)", 22.0, 10.0, "Boîtier aluminium", "Valeurs usuelles des résistances en boîtier aluminium (type Arcol HS10) : 10 W seulement montée sur radiateur ou châssis"));
    v.push(power("Aluminium 100 Ω 10 W", "Résistance bobinée en boîtier aluminium 100 Ω, 10 W (sur châssis)", 100.0, 10.0, "Boîtier aluminium", "Valeurs usuelles des résistances en boîtier aluminium (type Arcol HS10) : 10 W seulement montée sur radiateur ou châssis"));
    // Potentiomètres linéaires 16 mm (0,2 W) et ajustable multitours.
    for (ohms, name) in [(1e3, "Potentiomètre 1 kΩ lin."), (10e3, "Potentiomètre 10 kΩ lin."), (100e3, "Potentiomètre 100 kΩ lin.")] {
        v.push(p(name, POTS, format!("{name} (courbe B, 16 mm, 0,2 W)"), Kind::Potentiometer { ohms, pos: 0.5 }, pk("Ø16 mm", lim(Rating::NONE, 200.0, 0.0, 0.2)), "Séries courantes Alpha RV16 / Piher : loi linéaire B, 0,2 W, 200 V max, tolérance 20 %"));
    }
    v.push(p("Ajustable multitours 10 kΩ", POTS, "Potentiomètre ajustable 25 tours 10 kΩ (3296W-1-103)", Kind::Potentiometer { ohms: 10e3, pos: 0.5 }, pk("3296W", lim(Rating::NONE, 0.0, 0.0, 0.5)), "Fiche Bourns 3296W : 0,5 W à 70 °C, tolérance 10 %"));
    // --- Capteurs ---
    v.push(p("NTC 10 kΩ B3950", SENSORS, "Thermistance CTN 10 kΩ à 25 °C, B = 3950 K (mesure de température)", Kind::Thermistor { r25: 10e3, beta: 3950.0, temp_c: 25.0 }, pk("Perle époxy (MF52)", lim(Rating::NONE, 0.0, 0.0, 0.5)), "Série MF52-103 : R25 10 kΩ ±1 %, B25/50 3950 K ; puissance max annoncée 0,5 W (auto-échauffement non modélisé)"));
    for (name, ohms, amps) in [("NTC 5 Ω 3 A (5D-9)", 5.0, 3.0), ("NTC 10 Ω 3 A (10D-11)", 10.0, 3.0), ("NTC 5 Ω 8 A (5D-15)", 5.0, 8.0)] {
        v.push(p(name, SENSORS, format!("CTN limiteur d'appel de courant {} Ω, {} A max", fr(ohms), fr(amps)), Kind::Thermistor { r25: ohms, beta: 3000.0, temp_c: 25.0 }, pk("Disque Ø9–15 mm", lim(Rating::NONE, 0.0, amps, 0.0)), "Séries CTN de puissance « SG / SCK » : R25 et courant max usuels du catalogue (varient selon le fabricant), B ≈ 3000 K ; la baisse de résistance par auto-échauffement n'est pas modélisée"));
    }
    v.push(p("LM35", SENSORS, "Capteur de température 10 mV/°C, −55 à +150 °C", Kind::TempSensor { temp_c: 25.0 }, pk("TO-92", lim(th(TO92, 150.0, 0.0, 180.0), 35.0, 0.01, 0.0)), "Fiche TI LM35 : 10 mV/°C, alimentation 4–30 V (35 V max), RθJA 180 K/W (TO-92)"));
    v.push(p("LDR GL5528", SENSORS, "Photorésistance : 10–20 kΩ à 10 lux, 1 MΩ dans le noir", Kind::Ldr { r_dark: 1e6, r_light: 15e3, light: 0.5 }, pk("Ø5 mm", lim(Rating::NONE, 150.0, 0.0, 0.1)), "Fiche GL5528 : 10–20 kΩ à 10 lux (15 kΩ retenu), 1 MΩ dans l'obscurité, 150 V, 100 mW"));
}

fn magnetics(v: &mut Vec<Part>) {
    // Inductances : courant = le plus faible du courant de saturation et de l'échauffement.
    for (uh, amps) in [(10.0, 3.0), (47.0, 2.0), (100.0, 3.0), (100.0, 1.2), (220.0, 0.9), (470.0, 0.6), (1000.0, 0.45), (4700.0, 0.2), (10000.0, 0.12)] {
        let name = if uh >= 1000.0 { format!("{} mH {} A", fr(uh / 1000.0), fr(amps)) } else { format!("{} µH {} A", fr(uh), fr(amps)) };
        v.push(p(name.clone(), INDUCT, format!("Self de choc {name}"), Kind::Inductor { henries: uh * 1e-6 }, pk(if amps >= 2.0 { "Torique / radial" } else { "Axial / radial" }, lim(Rating::NONE, 0.0, amps, 0.0)), "Ordre de grandeur des selfs courantes (Bourns, Fastron, Würth) ; courant = min(saturation, échauffement) ; résistance série non modélisée"));
    }
    // Transformateurs secteur EI 230 V : tension à vide = Unom (1 + régulation) ; le modèle n'a pas de
    // résistance d'enroulement, le rapport est pris à mi-chemin (écart ≤ régulation/2 de part et d'autre).
    for (vsec, centre, va) in [(9.0, true, 5.0), (9.0, true, 15.0), (12.0, false, 3.0), (12.0, false, 10.0), (12.0, false, 30.0), (12.0, true, 10.0), (12.0, true, 30.0), (12.0, true, 50.0), (15.0, false, 15.0), (15.0, false, 30.0), (24.0, false, 30.0), (24.0, false, 50.0)] {
        let (reg, frac) = match va as u32 {
            0..=4 => (0.30, 0.30),
            5..=9 => (0.25, 0.25),
            10..=14 => (0.20, 0.20),
            15..=29 => (0.16, 0.15),
            30..=49 => (0.12, 0.12),
            _ => (0.10, 0.10),
        };
        let imag = frac * va / 230.0;
        let lp = 230.0 / (2.0 * std::f64::consts::PI * 50.0 * imag);
        let ratio = vsec * (1.0 + reg / 2.0) / 230.0;
        let (name, kind, half) = if centre {
            (format!("230 V / 2×{} V {} VA", fr(vsec), fr(va)), Kind::CenterTapTransformer { lp, ratio }, 2.0)
        } else {
            (format!("230 V / {} V {} VA", fr(vsec), fr(va)), Kind::Transformer { lp, ratio }, 1.0)
        };
        let desc = if centre { format!("Transformateur secteur 230 V, secondaire à point milieu 2×{} V, {} VA", fr(vsec), fr(va)) } else { format!("Transformateur secteur 230 V, secondaire {} V, {} VA", fr(vsec), fr(va)) };
        let imax = (va / (half * vsec) * 1000.0).round() / 1000.0;
        v.push(p(
            name,
            TRANSFO,
            desc,
            kind,
            pk(if va <= 5.0 { "Moulé" } else { "EI à bornes" }, lim(Rating::NONE, 360.0, imax, 0.0)),
            format!("Transformateur EI typique : régulation {} %, courant à vide {} % du courant primaire nominal (lp = {} H) ; primaire jusqu'à 253 V~ (360 V crête) ; sans résistance d'enroulement", fr(reg * 100.0), fr(frac * 100.0), fr((lp * 10.0).round() / 10.0)),
        ));
    }
}

fn protection_and_relays(v: &mut Vec<Part>) {
    // Fusibles 5×20 : rapide (F) et temporisé (T), 250 V~ (354 V crête).
    for slow in [false, true] {
        for amps in [0.1, 0.25, 0.5, 1.0, 2.0, 3.15, 5.0, 10.0] {
            let t = if slow { "T" } else { "F" };
            v.push(p(
                format!("5×20 {t} {} A", fr(amps)),
                FUSES,
                format!("Fusible 5×20 mm {} {} A, 250 V~", if slow { "temporisé (T)" } else { "rapide (F)" }, fr(amps)),
                Kind::Fuse { amps, slow },
                pk("5×20 mm", lim(Rating::NONE, 354.0, 0.0, 0.0)),
                "Fusible verre 5×20 mm, calibres normalisés CEI 60127 ; 250 V~ = 354 V crête ; courbe I²t du modèle (~10 ms à 10×In en F, ~100 ms en T)",
            ));
        }
    }
    // Varistances (V1mA, tension alternative max × √2).
    v.push(p("S14K275", PROT, "Varistance 275 V~ (secteur 230 V)", Kind::Varistor { volts: 430.0 }, pk("Disque Ø14 mm", lim(Rating::NONE, 390.0, 0.0, 0.6)), "Fiche TDK/EPCOS S14K275 : V(1 mA) 430 V ; 275 V~ (390 V crête), puissance moyenne 0,6 W"));
    v.push(p("S10K275", PROT, "Varistance 275 V~ Ø10 mm (secteur 230 V)", Kind::Varistor { volts: 430.0 }, pk("Disque Ø10 mm", lim(Rating::NONE, 390.0, 0.0, 0.4)), "Fiche TDK/EPCOS S10K275 : V(1 mA) 430 V ; 275 V~ (390 V crête), puissance moyenne 0,4 W"));
    v.push(p("S10K150", PROT, "Varistance 150 V~ (secteur 120 V)", Kind::Varistor { volts: 240.0 }, pk("Disque Ø10 mm", lim(Rating::NONE, 212.0, 0.0, 0.4)), "Fiche TDK/EPCOS S10K150 : V(1 mA) 240 V ; 150 V~ (212 V crête), puissance moyenne 0,4 W"));
    // --- Relais : vmax = 110 % de la tension de bobine, imax = pouvoir de coupure du contact ---
    let coil = |volts: f64| lim(Rating::NONE, volts * 1.1, 0.0, 0.0);
    let relay = |name: &'static str, desc: &'static str, kind: Kind, volts: f64, amps: f64, watts: f64, pack: &'static str, src: &'static str| {
        p(name, RELAYS, desc, kind, pk(pack, Rating { imax: Some(amps), pmax: Some(watts), ..coil(volts) }), src)
    };
    let spdt = |coil_ohms, pull_in| Kind::RelaySpdt { coil_ohms, pull_in };
    v.push(relay("SRD-05VDC-SL-C", "Relais 5 V, 1 inverseur (RT), 10 A", spdt(70.0, 3.75), 5.0, 10.0, 0.36, "Songle 19×15×15 mm", "Fiche Songle : bobine 70 Ω, enclenchement ≤ 75 % ; contact 10 A, bobine 110 % max, 0,36 W"));
    v.push(relay("SRD-12VDC-SL-C", "Relais 12 V, 1 inverseur (RT), 10 A", spdt(400.0, 9.0), 12.0, 10.0, 0.36, "Songle 19×15×15 mm", "Fiche Songle : bobine 400 Ω, enclenchement ≤ 75 % ; contact 10 A, bobine 110 % max, 0,36 W"));
    v.push(relay("SRD-24VDC-SL-C", "Relais 24 V, 1 inverseur (RT), 10 A", spdt(1600.0, 18.0), 24.0, 10.0, 0.36, "Songle 19×15×15 mm", "Fiche Songle : bobine 1600 Ω, enclenchement ≤ 75 % ; contact 10 A, bobine 110 % max, 0,36 W"));
    v.push(relay("SRD-05VDC-SL-A", "Relais 5 V, 1 contact travail (NO), 10 A", Kind::Relay { coil_ohms: 70.0, pull_in: 3.75 }, 5.0, 10.0, 0.36, "Songle 19×15×15 mm", "Fiche Songle : bobine 70 Ω, enclenchement ≤ 75 % ; contact 10 A, bobine 110 % max, 0,36 W"));
    v.push(relay("SRD-12VDC-SL-A", "Relais 12 V, 1 contact travail (NO), 10 A", Kind::Relay { coil_ohms: 400.0, pull_in: 9.0 }, 12.0, 10.0, 0.36, "Songle 19×15×15 mm", "Fiche Songle : bobine 400 Ω, enclenchement ≤ 75 % ; contact 10 A, bobine 110 % max, 0,36 W"));
    v.push(relay("G5V-2 5V", "Relais 5 V, 2 inverseurs (2RT), 2 A", Kind::RelayDpdt { coil_ohms: 50.0, pull_in: 3.75, latching: false }, 5.0, 2.0, 0.5, "Omron DIL 20×10 mm", "Fiche Omron G5V-2 : bobine 0,5 W, enclenchement ≤ 75 % ; contact 2 A"));
    v.push(relay("G5V-2 12V", "Relais 12 V, 2 inverseurs (2RT), 2 A", Kind::RelayDpdt { coil_ohms: 288.0, pull_in: 9.0, latching: false }, 12.0, 2.0, 0.5, "Omron DIL 20×10 mm", "Fiche Omron G5V-2 : bobine 0,5 W, enclenchement ≤ 75 % ; contact 2 A"));
    v.push(relay("G5LE-1 5V", "Relais de puissance 5 V, 1 inverseur, 10 A", spdt(62.5, 3.75), 5.0, 10.0, 0.4, "Omron 29×13×16 mm", "Fiche Omron G5LE-1 : bobine 0,4 W (62,5 Ω), enclenchement ≤ 75 % ; contact 10 A"));
    v.push(relay("G5LE-1 12V", "Relais de puissance 12 V, 1 inverseur, 10 A", spdt(360.0, 9.0), 12.0, 10.0, 0.4, "Omron 29×13×16 mm", "Fiche Omron G5LE-1 : bobine 0,4 W (360 Ω), enclenchement ≤ 75 % ; contact 10 A"));
    v.push(relay("G5LE-1 24V", "Relais de puissance 24 V, 1 inverseur, 10 A", spdt(1440.0, 18.0), 24.0, 10.0, 0.4, "Omron 29×13×16 mm", "Fiche Omron G5LE-1 : bobine 0,4 W (1440 Ω), enclenchement ≤ 75 % ; contact 10 A"));
}

fn sources_and_loads(v: &mut Vec<Part>) {
    // Quartz HC-49 / diapason : facteur de qualité typique, résistance série non modélisée.
    for (name, hz, q, pack, drive) in [("Quartz 32,768 kHz", 32768.0, 50000.0, "Diapason 2×6 mm", 1e-6), ("Quartz 4 MHz", 4e6, 40000.0, "HC-49/S", 100e-6), ("Quartz 8 MHz", 8e6, 35000.0, "HC-49/S", 100e-6), ("Quartz 16 MHz", 16e6, 30000.0, "HC-49/S", 100e-6)] {
        v.push(p(name, XTAL, format!("{name} (horloge de microcontrôleur)"), Kind::Crystal { freq: hz, q }, pk(pack, lim(Rating::NONE, 0.0, 0.0, drive)), format!("Fréquence nominale ; Q typique {q} (fiches constructeurs variables) ; niveau d'excitation max {} µW", (drive * 1e6).round())));
    }
    // Piles et batteries : tension nominale, résistance interne d'un élément neuf, courant continu max.
    for (name, desc, volts, r_int, imax, src) in [
        ("9 V 6LR61", "Pile alcaline 9 V (6LR61)", 9.0, 1.7, 0.1, "Fiche Energizer 522 : 9 V, résistance interne ≈ 1,7 Ω à neuf ; courant continu usuel ≤ 100 mA"),
        ("AA LR6 1,5 V", "Pile alcaline AA 1,5 V (LR6)", 1.5, 0.15, 1.0, "Fiche Energizer E91 : 1,5 V, résistance interne ≈ 0,15 Ω à neuf ; courant continu usuel ≤ 1 A"),
        ("AAA LR03 1,5 V", "Pile alcaline AAA 1,5 V (LR03)", 1.5, 0.25, 0.5, "Fiche Energizer E92 : 1,5 V, résistance interne ≈ 0,25 Ω à neuf ; courant continu usuel ≤ 0,5 A"),
        ("AA NiMH 1,2 V", "Accumulateur NiMH AA 1,2 V, 2000 mAh", 1.2, 0.03, 4.0, "Accus NiMH AA courants : 1,2 V, résistance interne ≈ 30 mΩ ; décharge max ≈ 2C"),
        ("18650 Li-ion 3,7 V", "Accumulateur Li-ion 18650, 3,7 V, 2600 mAh", 3.7, 0.04, 5.0, "Cellule 18650 courante (2600 mAh) : 3,7 V nominal, résistance interne ≈ 40 mΩ, décharge continue ≈ 2C"),
        ("Plomb 12 V 7 Ah", "Batterie au plomb étanche 12 V, 7 Ah", 12.0, 0.022, 7.0, "Fiche Yuasa NP7-12 : 12 V, 7 Ah, résistance interne ≈ 22 mΩ (pleine charge), décharge continue ≈ 1C"),
        ("CR2032 3 V", "Pile bouton lithium CR2032, 3 V, 220 mAh", 3.0, 15.0, 0.01, "Fiche Energizer CR2032 : 3 V, résistance interne ≈ 15 Ω à neuf, courant continu ≤ 3 mA (impulsions 10 mA)"),
    ] {
        v.push(p(name, CELLS, desc, Kind::Battery { volts, r_int }, pk("", lim(Rating::NONE, 0.0, imax, 0.0)), src));
    }
    // Moteurs : R, L, k = (U − I0·R) / ω0 d'après la tension nominale, le courant et la vitesse à vide.
    v.push(p("Moteur RS-385 12 V", MOTORS, "Moteur CC à balais RS-385, 12 V, ≈ 11 000 tr/min à vide", Kind::DcMotor { ohms: 3.3, henries: 1.0e-3, k: 0.0102, inertia: 2e-6, load: 0.0 }, pk("Ø27,7×38 mm", lim(Rating::NONE, 15.0, 1.5, 0.0)), "Valeurs typiques d'un RS-385 : 12 V, I0 ≈ 0,08 A, 11 000 tr/min à vide, R ≈ 3,3 Ω (blocage ≈ 3,6 A) ; k = (U − I0·R) / ω0"));
    v.push(p("Moteur RF-300 3 V", MOTORS, "Petit moteur CC RF-300, 3 V, ≈ 9 000 tr/min à vide", Kind::DcMotor { ohms: 3.0, henries: 0.5e-3, k: 0.00296, inertia: 6e-7, load: 0.0 }, pk("Ø24×30 mm", lim(Rating::NONE, 4.5, 0.5, 0.0)), "Valeurs typiques d'un RF-300 : 3 V, I0 ≈ 0,07 A, 9 000 tr/min à vide, R ≈ 3 Ω ; k = (U − I0·R) / ω0"));
    v.push(p("Motoréducteur 12 V 60 tr/min", MOTORS, "Moteur CC à réducteur 12 V, 60 tr/min à vide en sortie", Kind::DcMotor { ohms: 10.0, henries: 5e-3, k: 1.78, inertia: 1e-5, load: 0.0 }, pk("Ø25 mm + réducteur", lim(Rating::NONE, 15.0, 0.6, 0.0)), "Valeurs typiques d'un motoréducteur 12 V de type 25GA370 : I0 ≈ 0,08 A, 60 tr/min en sortie, R ≈ 10 Ω ; k ramené à l'arbre de sortie"));
    // Buzzers (résistance équivalente = U / I) et haut-parleurs.
    v.push(p("Buzzer actif 5 V", AUDIO, "Buzzer piézo actif 5 V, ≈ 30 mA", Kind::Buzzer { ohms: 170.0 }, pk("Ø12 mm", lim(Rating::NONE, 7.0, 0.04, 0.0)), "Fiches courantes : 4–8 V, 30 mA max à 5 V (R équivalente 170 Ω)"));
    v.push(p("Buzzer actif 12 V", AUDIO, "Buzzer piézo actif 12 V, ≈ 25 mA", Kind::Buzzer { ohms: 480.0 }, pk("Ø12 mm", lim(Rating::NONE, 16.0, 0.035, 0.0)), "Fiches courantes : 6–16 V, 25 mA à 12 V (R équivalente 480 Ω)"));
    v.push(p("Buzzer magnétique 5 V", AUDIO, "Buzzer électromagnétique 5 V, bobine 42 Ω", Kind::Buzzer { ohms: 42.0 }, pk("Ø12 mm", lim(Rating::NONE, 6.0, 0.12, 0.0)), "Fiches courantes des buzzers magnétiques (type HCM1206X) : 5 V, bobine 42 Ω, ≈ 90 mA"));
    for (name, ohms, watts, pack) in [("HP 8 Ω 0,5 W", 8.0, 0.5, "Ø57 mm"), ("HP 8 Ω 3 W", 8.0, 3.0, "Ø77 mm"), ("HP 8 Ω 10 W", 8.0, 10.0, "Ø130 mm"), ("HP 4 Ω 3 W", 4.0, 3.0, "Ø77 mm")] {
        v.push(p(name, AUDIO, format!("Haut-parleur {} Ω, {} W RMS", fr(ohms), fr(watts)), Kind::Speaker { ohms }, pk(pack, lim(Rating::NONE, 0.0, (watts / ohms).sqrt(), watts)), "Haut-parleurs courants : impédance nominale, puissance continue (RMS) ; courant max = √(P / Z)"));
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn names_unique_and_kinds_in_catalog() {
        let cat = Kind::catalog();
        for (i, a) in parts().iter().enumerate() {
            assert!(parts()[i + 1..].iter().all(|b| b.name != a.name), "duplicate {}", a.name);
            assert!(!a.desc.is_empty() && !a.source.is_empty() && !a.category.is_empty(), "{}", a.name);
            assert_eq!(a.name, a.name.trim(), "{}", a.name);
            // Every part is a variant the palette knows (same enum variant as a catalogue entry).
            assert!(cat.iter().any(|k| std::mem::discriminant(k) == std::mem::discriminant(&a.kind)), "{}", a.name);
        }
    }

    #[test]
    fn key_references_present() {
        let names = [
            "1N4007", "1N4148", "1N5819", "1N5408", "UF4007", "FR107", "SB560", "BAT54", "BZX55C5V1", "BZX55C24", "1N4733A", "GBU4J", "KBP206", "W04M", "KBPC3510", "BC547", "BC557", "BC337", "BC327", "BC546", "BC550", "BD139", "BD140", "TIP31C",
            "TIP32C", "TIP41C", "TIP42C", "TIP120", "TIP125", "TIP3055", "2N3055", "MJE13005", "2N2222", "2N2222A", "2N3904", "2N3906", "S8050", "S8550", "IRF540N", "IRF9540", "IRFZ44N", "IRF3205", "IRF840", "IRLZ44N", "2N7000", "BS170", "IRF4905",
            "IRLB8721", "IRG4PC40U", "FGA25N120ANTD", "BT136", "BT137", "BT138", "BTA16-600B", "BTA41-600B", "TIC206D", "TIC226D", "BT151", "TYN612", "C106D", "DB3", "MOC3021", "MOC3041", "MOC3063", "PC817", "4N25", "4N35", "LM741", "LM358", "LM324",
            "TL071", "TL072", "TL074", "NE5532", "LM393", "LM311", "NE555", "LM555", "TLC555", "LM35", "LM7805", "LM7809", "LM7812", "LM7815", "LM7824", "LM7905", "LM7912", "LM7915", "LM317", "LM337", "AMS1117-3.3", "AMS1117-5.0", "LM1117-3.3", "LM2940-5",
            "MCP1700-3.3", "L4940V5", "TL431", "10 µF 50 V", "100 µF 25 V", "470 µF 16 V", "1000 µF 25 V", "2200 µF 35 V", "4700 µF 25 V", "47 µF 400 V", "22 pF C0G 50 V", "100 nF X7R 50 V", "MKT 100 nF 63 V", "MKT 1 µF 400 V",
            "X2 470 nF 275 V~", "Shunt 0,1 Ω 5 W", "Ciment 10 Ω 5 W", "Aluminium 22 Ω 10 W", "NTC 10 kΩ B3950", "LDR GL5528", "Potentiomètre 10 kΩ lin.", "5×20 F 1 A", "5×20 T 3,15 A", "S14K275", "SRD-05VDC-SL-C", "G5LE-1 12V", "Quartz 32,768 kHz", "Quartz 16 MHz",
            "100 µH 3 A", "10 mH 0,12 A", "230 V / 2×12 V 30 VA", "230 V / 24 V 50 VA", "9 V 6LR61", "AA LR6 1,5 V", "18650 Li-ion 3,7 V", "Plomb 12 V 7 Ah", "CR2032 3 V", "Moteur RS-385 12 V", "Moteur RF-300 3 V", "Buzzer actif 5 V", "HP 8 Ω 3 W",
        ];
        for name in names {
            assert!(parts().iter().any(|p| p.name == name), "missing {name}");
        }
        assert!(parts().len() >= 120, "{} references", parts().len());
    }

    /// Each part has limits, positive and consistent with its package.
    #[test]
    fn ratings_are_plausible() {
        for a in parts() {
            let r = &a.rating;
            assert!(!r.is_empty(), "{} has no rating", a.name);
            for (what, x) in [("vmax", r.vmax), ("imax", r.imax), ("pmax", r.pmax), ("tj_max", r.tj_max), ("rth_jc", r.rth_jc), ("rth_ja", r.rth_ja)] {
                assert!(x.is_none_or(|x| x.is_finite() && x > 0.0), "{} {what}", a.name);
            }
            if let Some(tj) = r.tj_max {
                assert!((100.0..=250.0).contains(&tj), "{} Tj {tj}", a.name);
                assert!(r.rth_ja.is_some(), "{}: Tj without RθJA", a.name);
            }
            if let (Some(jc), Some(ja)) = (r.rth_jc, r.rth_ja) {
                assert!(jc <= ja, "{}: RθJC {jc} > RθJA {ja}", a.name);
            }
            // Semiconductors and ICs carry a package and a thermal path; electrolytics a voltage.
            if matches!(a.kind, Kind::Npn { .. } | Kind::Pnp { .. } | Kind::NMos { .. } | Kind::PMos { .. } | Kind::Igbt { .. } | Kind::Regulator { .. } | Kind::Triac { .. } | Kind::Thyristor { .. }) {
                assert!(r.vmax.is_some() && r.imax.is_some() && r.tj_max.is_some() && !a.package.is_empty(), "{}", a.name);
            }
            if matches!(a.kind, Kind::Electrolytic { .. } | Kind::Capacitor { .. } | Kind::Fuse { .. } | Kind::Varistor { .. }) {
                assert!(r.vmax.is_some(), "{}", a.name);
            }
            if matches!(a.kind, Kind::Diode { .. } | Kind::Schottky { .. }) {
                assert!(r.imax.is_some() && r.tj_max.is_some(), "{}", a.name);
            }
            // A part can carry at least its own rated current from its rated voltage's order of magnitude.
            if let (Some(p), Some(i), Kind::Resistor { ohms }) = (r.pmax, r.imax, &a.kind) {
                assert!((i * i * ohms - p).abs() / p < 0.05, "{}: imax and pmax disagree", a.name);
            }
        }
    }

    #[test]
    fn parameters_match_the_part() {
        let get = |n: &str| parts().iter().find(|p| p.name == n).unwrap();
        // Electrolytic: the name carries the capacitance and the voltage rating.
        let Kind::Electrolytic { farads, esr } = get("1000 µF 25 V").kind else { panic!() };
        assert!((farads - 1e-3).abs() < 1e-12 && esr > 0.0 && esr < 0.2);
        assert_eq!(get("1000 µF 25 V").rating.vmax, Some(25.0));
        // MOSFET fitted to RDS(on): 1 / (k (VGS − Vth)) at the datasheet gate drive.
        let Kind::NMos { vth, k, .. } = get("IRFZ44N").kind else { panic!() };
        assert!((1.0 / (k * (10.0 - vth)) - 0.0175).abs() < 1e-6);
        // BJT fitted to VBE: IS gives the datasheet VBE at the datasheet current.
        let Kind::Npn { is, .. } = get("BC337").kind else { panic!() };
        assert!((VT * (0.1 / is).ln() - 0.70).abs() < 1e-9);
        // Negative regulators and the adjustable negative one have a negative output.
        for n in ["LM7905", "LM7912", "LM7915", "LM337"] {
            assert!(matches!(get(n).kind, Kind::Regulator { vout, .. } if vout < 0.0), "{n}");
        }
        // Slow fuses are slow, fast ones are not.
        assert!(matches!(get("5×20 T 1 A").kind, Kind::Fuse { amps, slow: true } if amps == 1.0));
        assert!(matches!(get("5×20 F 1 A").kind, Kind::Fuse { slow: false, .. }));
        // Transformer: secondary at rated load between the nominal and the open-circuit voltage.
        let Kind::CenterTapTransformer { lp, ratio } = get("230 V / 2×12 V 30 VA").kind else { panic!() };
        assert!((12.0..12.0 * 1.12).contains(&(ratio * 230.0)) && lp > 10.0, "{ratio} {lp}");
        assert!(matches!(get("TL431").kind, Kind::ShuntRef { vref } if (vref - 2.495).abs() < 1e-9));
    }

    #[test]
    fn categories_are_french_and_grouped() {
        let mut seen: Vec<&str> = vec![];
        for p in parts() {
            if seen.last() != Some(&p.category) {
                assert!(!seen.contains(&p.category), "category {} is split", p.category);
                seen.push(p.category);
            }
        }
        for c in ["Diodes", "Condensateurs chimiques", "Régulateurs", "Fusibles", "Thyristors et triacs", "Transformateurs", "Piles et batteries"] {
            assert!(seen.contains(&c), "{c}");
        }
    }
}
