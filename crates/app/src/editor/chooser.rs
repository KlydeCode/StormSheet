//! "Bibliothèque" window (A, Ctrl+L or the tool-rail button), KiCad "Choose Symbol" style: search,
//! category tree with counts, list, large preview with pin names, recently used row.
//! Shown by the canvas (`Workflow::chooser`); a pick starts placement (burst handled there).
use super::symbols;
use crate::icons::ph;
use crate::theme::palette;
use crate::file::UsedPart;
use circuit::{ConnStyle, Gate, Kind, Rating, Waveform};
use egui::{Context, Key, RichText, Sense, Ui, vec2};
use std::sync::Arc;

pub(super) const GROUPS: [&str; 10] = ["Sources & alimentations", "Passifs", "Semi-conducteurs", "Puissance", "AOP & CI", "Logique", "Commande", "Mesure & sondes", "Étiquettes de réseau", "Connecteurs"];
/// Category of imported SPICE models, last of the real-part categories.
pub(super) const MY_MODELS: &str = "Mes modèles";

pub(super) fn group(k: &Kind) -> usize {
    use Kind::*;
    match k {
        Ground | VoltageSource { .. } | CurrentSource { .. } | Battery { .. } | SymSupply { .. } | Regulator { .. } | Rail { .. } => 0,
        Resistor { .. } | Potentiometer { .. } | Capacitor { .. } | Electrolytic { .. } | Inductor { .. } | Transformer { .. } | Crystal { .. } | Ldr { .. } | Thermistor { .. } => 1,
        Diode { .. } | Led { .. } | Zener { .. } | Schottky { .. } | Npn { .. } | Pnp { .. } | NMos { .. } | PMos { .. } | NJfet { .. } | PJfet { .. } | Igbt { .. } | Optocoupler { .. } => 2,
        Bridge | Fuse { .. } | Relay { .. } | RelaySpdt { .. } | DcMotor { .. } | Thyristor { .. } | Triac { .. } => 3,
        OpAmp { .. } | OpAmp5 { .. } | Comparator { .. } | Timer555 => 4,
        Logic { .. } | DFlipFlop { .. } | LogicInput { .. } | Clock { .. } => 5,
        Switch { .. } | SwitchSpdt { .. } | PushButton { .. } | Lamp { .. } | Buzzer { .. } | Speaker { .. } => 6,
        Voltmeter | Ammeter | Oscilloscope | LogicProbe => 7,
        NetLabel { .. } => 8,
        CenterTapTransformer { .. } => 1,
        RelayDpdt { .. } | Varistor { .. } | Diac { .. } | UniversalMotor { .. } => 3,
        Connector { .. } => 9,
        BuckRegulator { .. } => 0,
        OptoTriac { .. } => 2,
        ShuntRef { .. } | TempSensor { .. } => 4,
    }
}

/// English display name; the generators share one name, so add the waveform (rails: the DC voltage).
pub(super) fn label(k: &Kind) -> String {
    match k {
        Kind::VoltageSource { wave, .. } | Kind::Rail { wave, .. } if *wave != Waveform::Dc => {
            let w = match wave {
                Waveform::Sine => "sine",
                Waveform::Square => "square",
                Waveform::Triangle => "triangle",
                Waveform::Noise => "noise",
                _ => "sawtooth",
            };
            format!("{} ({w})", k.name())
        }
        Kind::Rail { .. } => format!("{} ({})", k.name(), symbols::rail_text(k)),
        _ => k.name().to_string(),
    }
}

/// Short French description.
pub(super) fn describe(k: &Kind) -> &'static str {
    use Kind::*;
    match k {
        Ground => "Référence de potentiel 0 V, indispensable à la simulation.",
        Rail { .. } => "Source à un seul fil, référencée à la masse : rail d'alimentation (+5 V, −12 V…) ou port de signal.",
        Resistor { .. } => "Limite le courant ; valeur en ohms.",
        Potentiometer { .. } => "Résistance réglable avec un curseur.",
        Capacitor { .. } => "Stocke de la charge ; bloque le continu.",
        Electrolytic { .. } => "Condensateur polarisé de forte capacité (respecter le sens).",
        Inductor { .. } => "Bobine : s'oppose aux variations de courant.",
        Transformer { .. } => "Deux bobines couplées ; rapport N2/N1.",
        VoltageSource { wave: Waveform::Dc, .. } => "Source de tension continue réglable.",
        VoltageSource { .. } => "Générateur de signaux : sinus, carré, triangle, dent de scie, bruit.",
        CurrentSource { .. } => "Impose un courant constant dans le circuit.",
        Battery { .. } => "Pile avec résistance interne.",
        SymSupply { .. } => "Alimentation +V / 0 / -V pour les amplificateurs.",
        Regulator { vout, .. } if *vout < 0.0 => "Régulateur linéaire de tension négative (7905, LM337…).",
        Regulator { .. } => "Régulateur linéaire de tension (7805, LM317, LDO…).",
        Diode { .. } => "Ne conduit que de l'anode vers la cathode.",
        Schottky { .. } => "Diode à faible chute de tension (~0,3 V).",
        Zener { .. } => "Diode qui stabilise une tension en inverse.",
        Led { .. } => "Diode électroluminescente : brille quand elle conduit.",
        Npn { .. } | Pnp { .. } => "Transistor bipolaire : amplifie ou commute un courant.",
        NMos { .. } | PMos { .. } => "Transistor MOSFET : commuté par la tension de grille.",
        NJfet { .. } | PJfet { .. } => "Transistor JFET commandé en tension.",
        Igbt { .. } => "Transistor de puissance, grille isolée, sortie bipolaire.",
        Optocoupler { .. } => "Isole deux circuits par la lumière (LED + phototransistor).",
        OpAmp { .. } => "Amplificateur opérationnel idéal (alimentation implicite).",
        OpAmp5 { .. } => "Amplificateur opérationnel avec broches d'alimentation.",
        Comparator { .. } => "Sortie haute ou basse selon quelle entrée est la plus grande.",
        Timer555 => "Circuit NE555 : astable et monostable (8 broches).",
        Logic { .. } => "Porte logique ; sortie 0 ou niveau haut.",
        DFlipFlop { .. } => "Bascule D : mémorise D sur front montant de l'horloge.",
        LogicInput { .. } => "Entrée logique 0/1 ; un clic la bascule.",
        Clock { .. } => "Horloge : signal carré 0 / niveau haut.",
        LogicProbe => "Indicateur d'état logique : 0, 1 ou Z.",
        Switch { .. } => "Interrupteur : un clic ouvre ou ferme le contact.",
        SwitchSpdt { .. } => "Inverseur : relie COM à A ou à B.",
        PushButton { .. } => "Contact fermé tant qu'on maintient le clic.",
        Lamp { .. } => "Lampe : brille selon la puissance reçue.",
        Buzzer { .. } => "Avertisseur sonore.",
        Speaker { .. } => "Haut-parleur : charge de faible impédance.",
        Bridge => "Pont de 4 diodes : redressement double alternance.",
        Fuse { slow: true, .. } => "Fusible temporisé (T) : supporte les appels de courant, fond en ~100 ms à 10×In.",
        Fuse { .. } => "Fusible rapide (F) : fond en ~10 ms à 10×In, jamais au courant nominal.",
        Relay { .. } => "Relais : une bobine ferme un contact (NO).",
        RelaySpdt { .. } => "Relais inverseur : contacts NO et NC.",
        DcMotor { .. } => "Moteur à courant continu, avec inertie et charge.",
        Thyristor { .. } => "Interrupteur à gâchette, reste passant (verrouillage).",
        Triac { .. } => "Thyristor bidirectionnel pour le courant alternatif.",
        Crystal { .. } => "Quartz : résonateur très précis.",
        Ldr { .. } => "Photorésistance : la résistance baisse avec la lumière.",
        Thermistor { .. } => "Thermistance CTN : la résistance baisse avec la chaleur.",
        Voltmeter => "Mesure une tension (impédance infinie).",
        Ammeter => "Mesure un courant (impédance nulle).",
        Oscilloscope => "Affiche deux tensions au cours du temps.",
        NetLabel { .. } => "Étiquette : deux étiquettes de même nom sont reliées.",
        // TODO(round-7 UI): review wording.
        RelayDpdt { .. } => "Relais à deux inverseurs (2RT), option bistable.",
        CenterTapTransformer { .. } => "Transformateur à point milieu : deux demi-secondaires.",
        Varistor { .. } => "Varistance : écrête les surtensions au-delà de sa tension.",
        Diac { .. } => "Diac : se déclenche à sa tension de retournement (gradateurs).",
        Connector { .. } => "Connecteur : barrette ou bornier, une broche par réseau.",
        UniversalMotor { .. } => "Moteur universel (série) : tourne en alternatif comme en continu.",
        ShuntRef { .. } => "Référence de tension ajustable TL431 (zener programmable).",
        BuckRegulator { .. } => "Convertisseur abaisseur à découpage (LM2596), modèle moyen.",
        TempSensor { .. } => "Capteur de température LM35 : 10 mV/°C.",
        OptoTriac { .. } => "Optocoupleur à sortie triac (MOC3021) : commande isolée du secteur.",
    }
}

/// Pin names in `pin_offsets` order, for the preview.
pub fn pin_names(k: &Kind) -> Vec<String> {
    use Kind::*;
    let n = k.pin_offsets().len();
    let names: &[&str] = match k {
        Resistor { .. } | Capacitor { .. } | Inductor { .. } | Switch { .. } | PushButton { .. } | Lamp { .. } | Fuse { .. } | Crystal { .. } | Ldr { .. } | Thermistor { .. } => &["A", "B"],
        Potentiometer { .. } => &["A", "B", "Curseur"],
        Rail { .. } => &["Sortie"],
        Electrolytic { .. } | VoltageSource { .. } | CurrentSource { .. } | Battery { .. } | Voltmeter | Ammeter | Buzzer { .. } | Speaker { .. } | DcMotor { .. } => &["+", "-"],
        Diode { .. } | Led { .. } | Zener { .. } | Schottky { .. } => &["Anode", "Cathode"],
        Transformer { .. } => &["P1+", "P1-", "P2+", "P2-"],
        Npn { .. } | Pnp { .. } => &["C", "B", "E"],
        NMos { .. } | PMos { .. } | NJfet { .. } | PJfet { .. } => &["D", "G", "S"],
        Igbt { .. } => &["C", "G", "E"],
        OpAmp { .. } | Comparator { .. } => &["in+", "in-", "out"],
        OpAmp5 { .. } => &["in+", "in-", "out", "V+", "V-"],
        Logic { gate: Gate::Not | Gate::Buffer, .. } => &["in", "out"],
        Logic { .. } => &["in1", "in2", "out"],
        DFlipFlop { .. } => &["D", "CLK", "Q", "/Q"],
        Oscilloscope => &["CH1", "CH2", "COM"],
        SymSupply { .. } => &["+V", "0", "-V"],
        Regulator { .. } => &["IN", "GND", "OUT"],
        Bridge => &["AC1", "AC2", "+", "-"],
        Relay { .. } => &["Bobine A", "Bobine B", "COM", "NO"],
        RelaySpdt { .. } => &["Bobine A", "Bobine B", "COM", "NO", "NC"],
        Thyristor { .. } => &["Anode", "Cathode", "Gâchette"],
        Triac { .. } => &["MT2", "MT1", "Gâchette"],
        Timer555 => &["GND", "TRIG", "OUT", "RESET", "CTRL", "THR", "DIS", "VCC"],
        SwitchSpdt { .. } => &["COM", "A", "B"],
        Optocoupler { .. } => &["Anode", "Cathode", "C", "E"],
        LogicInput { .. } | Clock { .. } => &["out"],
        LogicProbe => &["in"],
        NetLabel { .. } => &["Réseau"],
        Ground => &["GND"],
        // TODO(round-7 UI): check names against the final symbols.
        RelayDpdt { .. } => &["Bobine A", "Bobine B", "COM1", "NO1", "NC1", "COM2", "NO2", "NC2"],
        CenterTapTransformer { .. } => &["P1", "P2", "S1", "CT", "S2"],
        Varistor { .. } | Diac { .. } => &["A", "B"],
        UniversalMotor { .. } => &["+", "-"],
        Connector { .. } => &[], // numbered 1..n
        ShuntRef { .. } => &["K", "A", "REF"],
        BuckRegulator { .. } => &["IN", "GND", "OUT"],
        TempSensor { .. } => &["+Vs", "OUT", "GND"],
        OptoTriac { .. } => &["Anode", "Cathode", "MT1", "MT2"],
    };
    (0..n).map(|i| names.get(i).map_or_else(|| format!("{}", i + 1), |s| s.to_string())).collect()
}

/// Placement shortcut hints (handled by the canvas).
pub(super) fn hotkey(k: &Kind) -> Option<&'static str> {
    Some(match k {
        Kind::Resistor { .. } => "R",
        Kind::Capacitor { .. } => "C",
        Kind::Inductor { .. } => "L",
        Kind::Diode { .. } => "D",
        Kind::VoltageSource { wave: Waveform::Dc, .. } => "V",
        Kind::Ground => "G",
        _ => return None,
    })
}

/// Lower case, no accents; units are typeable: µ / μ → u, × → x, Ω → ohm ("1000µ" = "1000u", "5×20" = "5x20").
fn norm(s: &str) -> String {
    let mut o = String::with_capacity(s.len());
    for c in s.to_lowercase().chars() {
        match c {
            'é' | 'è' | 'ê' | 'ë' => o.push('e'),
            'à' | 'â' => o.push('a'),
            'ô' => o.push('o'),
            'î' | 'ï' => o.push('i'),
            'û' | 'ù' => o.push('u'),
            'ç' => o.push('c'),
            'µ' | 'μ' => o.push('u'),
            '×' => o.push('x'),
            'ω' => o.push_str("ohm"),
            c => o.push(c),
        }
    }
    o
}

fn words(s: &str) -> impl Iterator<Item = &str> {
    s.split(|c: char| !c.is_alphanumeric()).filter(|w| !w.is_empty())
}

/// One line of the library: a generic part, a real reference (`part`) or an imported model.
#[derive(Clone, Debug, PartialEq)]
pub(super) struct Entry {
    pub kind: Kind,
    /// Real part reference given to `Component::part` when placed.
    pub part: Option<String>,
    /// Index in `groups()`.
    pub group: usize,
    pub title: String,
    pub desc: String,
    /// Where a real part's values come from.
    pub source: Option<String>,
    /// Real part's absolute maximum ratings and thermal data (`Rating::NONE` otherwise).
    pub rating: Rating,
    /// Real part's package ("TO-220", "Radial Ø8×15 mm"…), empty otherwise.
    pub package: String,
}

/// Real-part categories, in `parts()` order, then "Mes modèles".
fn real_cats() -> Vec<&'static str> {
    let mut v: Vec<&'static str> = vec![];
    for p in circuit::parts() {
        if !v.contains(&p.category) {
            v.push(p.category);
        }
    }
    v.push(MY_MODELS);
    v
}

/// Every category: the generic `GROUPS`, then the real-part ones.
pub(super) fn groups() -> Vec<&'static str> {
    GROUPS.iter().copied().chain(real_cats()).collect()
}

fn connector_title(pins: u8, style: ConnStyle) -> String {
    match style {
        ConnStyle::Sil => format!("Barrette SIL 1×{pins}"),
        ConnStyle::Screw => format!("Bornier à vis {pins} points"),
    }
}

/// The whole library: generic catalogue (connectors SIL 1–12 and screw terminals 2–6 listed one
/// by one), the built-in real parts, then the imported `models`.
pub(super) fn entries(models: &[UsedPart]) -> Vec<Entry> {
    let generic = |kind: Kind, title: String| Entry { group: group(&kind), desc: describe(&kind).to_string(), kind, part: None, title, source: None, rating: Rating::NONE, package: String::new() };
    let mut v: Vec<Entry> = Kind::catalog().into_iter().filter(|k| !matches!(k, Kind::Connector { .. })).map(|k| { let t = label(&k); generic(k, t) }).collect();
    for (style, n) in [(ConnStyle::Sil, 1..=12u8), (ConnStyle::Screw, 2..=6)] {
        v.extend(n.map(|pins| generic(Kind::Connector { pins, style }, connector_title(pins, style))));
    }
    let cats = real_cats();
    let real = |c: &str| GROUPS.len() + cats.iter().position(|x| *x == c).unwrap_or(cats.len() - 1);
    v.extend(circuit::parts().iter().map(|p| Entry {
        kind: p.kind.clone(),
        part: Some(p.name.into()),
        group: real(p.category),
        title: p.name.into(),
        desc: p.desc.into(),
        source: Some(p.source.into()),
        rating: p.rating,
        package: p.package.into(),
    }));
    v.extend(models.iter().map(|m| Entry {
        kind: m.kind.clone(),
        part: Some(m.name.clone()),
        group: real(MY_MODELS),
        title: m.name.clone(),
        desc: format!("{} — modèle SPICE importé", m.kind.name()),
        source: Some("Importé depuis un fichier SPICE".into()),
        rating: Rating::NONE,
        package: String::new(),
    }));
    v
}

/// Score of `q` against `e` (higher = better, None = no match): name or reference (also without
/// its spaces, so "1000µ" finds "1000 µF 25 V"), designator prefix, French description, keywords
/// and package ("TO-220").
fn score(q: &str, e: &Entry) -> Option<u32> {
    let name = norm(&e.title);
    let compact: String = name.chars().filter(|c| !c.is_whitespace()).collect();
    let kw = norm(&format!("{} {} {}", e.kind.keywords(), label(&e.kind), e.package));
    let desc = norm(&e.desc);
    if q == norm(e.kind.prefix()) && e.part.is_none() {
        return Some(95);
    }
    if name.starts_with(q) || compact.starts_with(q) {
        return Some(100);
    }
    if words(&name).any(|w| w.starts_with(q)) {
        return Some(80);
    }
    // A reference fragment ("7805", "3055") beats a generic keyword that merely lists it.
    if name.contains(q) || compact.contains(q) {
        return Some(75);
    }
    if words(&kw).any(|w| w.starts_with(q)) {
        return Some(70);
    }
    if words(&desc).any(|w| w.starts_with(q)) {
        return Some(65);
    }
    if kw.contains(q) || desc.contains(q) {
        return Some(50);
    }
    // Fuzzy: all query letters in order in the name.
    let mut it = name.chars();
    q.chars().all(|c| it.any(|n| n == c)).then_some(30)
}

/// Entries matching `query` (every word must match), best first (library order on ties; all of them when empty).
pub(super) fn filter(query: &str, models: &[UsedPart]) -> Vec<Entry> {
    let q = norm(query.trim());
    let qs: Vec<&str> = q.split_whitespace().collect();
    let mut v: Vec<(u32, usize, Entry)> = entries(models)
        .into_iter()
        .enumerate()
        .filter_map(|(i, e)| {
            let s = if qs.is_empty() { 0 } else if qs.len() == 1 { score(&q, &e)? } else { qs.iter().map(|w| score(w, &e)).sum::<Option<u32>>()? };
            Some((s, i, e))
        })
        .collect();
    v.sort_by(|a, b| b.0.cmp(&a.0).then(a.1.cmp(&b.1)));
    v.into_iter().map(|x| x.2).collect()
}

/// French label and unit of a `Kind` field, for the datasheet-like key values.
fn field_name(f: &str) -> (&str, &'static str) {
    match f {
        "ohms" => ("Résistance", "Ω"),
        "coil_ohms" => ("Résistance de bobine", "Ω"),
        "farads" => ("Capacité", "F"),
        "henries" => ("Inductance", "H"),
        "lp" => ("Inductance primaire", "H"),
        "ratio" => ("Rapport de transformation", ""),
        "is" => ("Courant de saturation (IS)", "A"),
        "n" => ("Facteur d'idéalité (N)", ""),
        "rs" => ("Résistance série (RS)", "Ω"),
        "bv" => ("Tension inverse à 1 mA", "V"),
        "vz" => ("Tension Zener", "V"),
        "vf" => ("Tension directe à 10 mA", "V"),
        "beta" => ("Gain β (hFE)", ""),
        "br" => ("Gain inverse (BR)", ""),
        "vaf" => ("Tension d'Early (VAF)", "V"),
        "vth" => ("Tension de seuil VGS(th)", "V"),
        "k" => ("Transconductance k", "A/V²"),
        "lambda" => ("Modulation de canal (λ)", "1/V"),
        "idss" => ("IDSS", "A"),
        "vp" => ("Tension de pincement", "V"),
        "gain" => ("Gain en boucle ouverte", ""),
        "vout" => ("Tension de sortie", "V"),
        "dropout" => ("Tension de déchet", "V"),
        "iq" => ("Courant de repos", "A"),
        "ctr" => ("CTR (Ic / I LED)", ""),
        "igt" => ("Courant de gâchette (IGT)", "A"),
        "ih" => ("Courant de maintien (IH)", "A"),
        "pull_in" => ("Tension d'enclenchement", "V"),
        "volts" => ("Tension", "V"),
        "vbo" => ("Tension de retournement", "V"),
        "amps" => ("Courant", "A"),
        "watts" => ("Puissance", "W"),
        "freq" => ("Fréquence", "Hz"),
        "vhigh" => ("Niveau haut", "V"),
        "pins" => ("Nombre de broches", ""),
        "esr" => ("ESR (résistance série)", "Ω"),
        "slow" => ("Temporisé (T)", ""),
        "vref" => ("Tension de référence", "V"),
        "eff" => ("Rendement", "%"),
        "temp_c" => ("Température", "°C"),
        "ift" => ("Courant LED de déclenchement (IFT)", "A"),
        _ => (f, ""),
    }
}

/// Parameter table of `k` (numbers formatted with SI prefixes), from its serialized fields.
pub(super) fn key_values(k: &Kind) -> Vec<(String, String)> {
    let Ok(serde_json::Value::Object(o)) = serde_json::to_value(k) else { return vec![] };
    let Some(serde_json::Value::Object(fields)) = o.into_iter().next().map(|x| x.1) else { return vec![] };
    fields
        .into_iter()
        .filter_map(|(f, v)| {
            let (name, unit) = field_name(&f);
            let text = match v {
                serde_json::Value::Number(x) if unit == "%" => format!("{:.0} %", x.as_f64()? * 100.0),
                serde_json::Value::Number(x) => super::si::format_si(x.as_f64()?, unit),
                serde_json::Value::Bool(b) => (if b { "oui" } else { "non" }).into(),
                _ => return None, // colours, waveforms, names: shown elsewhere
            };
            Some((name.to_string(), text))
        })
        .collect()
}

/// "62,5" / "0,75": at most 2 decimals, French comma.
fn num(x: f64) -> String {
    format!("{}", (x * 100.0).round() / 100.0).replace('.', ",")
}

/// Package and rated limits of a real part as (label, text) rows; empty for generic parts.
pub(super) fn limits(e: &Entry) -> Vec<(&'static str, String)> {
    let r = &e.rating;
    let mut v = vec![];
    if !e.package.is_empty() {
        v.push(("Boîtier", e.package.clone()));
    }
    let si = |x: f64, unit: &str| super::si::fmt_si(x, unit);
    if let Some(x) = r.vmax {
        v.push(("Tension max", si(x, "V")));
    }
    if let Some(x) = r.imax {
        v.push(("Courant max", si(x, "A")));
    }
    if let Some(x) = r.pmax {
        v.push(("Puissance max", si(x, "W")));
    }
    if let Some(x) = r.tj_max {
        v.push(("Tj max", format!("{} °C", num(x))));
    }
    if let Some(x) = r.rth_jc {
        v.push(("Rth jonction-boîtier", format!("{} K/W", num(x))));
    }
    if let Some(x) = r.rth_ja {
        v.push(("Rth jonction-air", format!("{} K/W", num(x))));
    }
    v
}

pub(super) enum Outcome {
    Open,
    Cancel,
    Pick(Kind),
}

#[derive(Default)]
pub(super) struct Chooser {
    query: String,
    sel: usize,
    cat: Option<usize>,
    /// Search result of the last frame, valid while the query and the imported models stay the same.
    cache: Option<(String, Arc<Vec<UsedPart>>, Arc<Vec<Entry>>)>,
}

const RECENT_ID: &str = "library_recent";
/// Editor -> chooser: the imported models (`Arc<Vec<UsedPart>>`).
pub(super) const MODELS_ID: &str = "library_models";
/// Chooser -> editor: reference of the part just picked (`Option<String>`).
pub(super) const PICKED_ID: &str = "library_picked_part";
/// Chooser -> editor: "Importer des modèles SPICE…" was clicked (`bool`).
pub(super) const IMPORT_ID: &str = "library_import";

fn recents(ctx: &Context) -> Vec<Entry> {
    ctx.data(|d| d.get_temp::<Vec<Entry>>(egui::Id::unique(RECENT_ID))).unwrap_or_default()
}

fn remember(ctx: &Context, e: &Entry) {
    let mut v = recents(ctx);
    v.retain(|x| x.title != e.title);
    v.insert(0, e.clone());
    v.truncate(8);
    ctx.data_mut(|d| d.insert_temp(egui::Id::unique(RECENT_ID), v));
}

/// Draws `k` big with its pin dots and names inside `rect`.
fn preview(ui: &mut Ui, k: &Kind, size: egui::Vec2) {
    let pal = palette(ui.ctx());
    let (r, p) = ui.allocate_painter(size, Sense::hover());
    p.rect(r.rect, 6.0, pal.canvas_bg, egui::Stroke::new(1.0, pal.border), egui::StrokeKind::Inside);
    let (lo, hi) = symbols::bbox(k, 0);
    let s = ((r.rect.width() - 110.0) / (hi.x - lo.x).max(0.1)).min((r.rect.height() - 60.0) / (hi.y - lo.y).max(0.1)).clamp(4.0, 34.0);
    let mid = r.rect.center() - (lo + hi) * 0.5 * s;
    symbols::draw(&p, k, mid, 0, s, pal.symbol);
    for (o, name) in k.pin_offsets().iter().zip(pin_names(k)) {
        let c = mid + egui::vec2(o.0 as f32, o.1 as f32) * s;
        p.circle_filled(c, 3.5, pal.pin);
        let d = c - r.rect.center();
        let (anchor, off) = if d.x.abs() >= d.y.abs() {
            if d.x >= 0.0 { (egui::Align2::LEFT_CENTER, vec2(7.0, 0.0)) } else { (egui::Align2::RIGHT_CENTER, vec2(-7.0, 0.0)) }
        } else if d.y >= 0.0 {
            (egui::Align2::CENTER_TOP, vec2(0.0, 7.0))
        } else {
            (egui::Align2::CENTER_BOTTOM, vec2(0.0, -7.0))
        };
        p.text(c + off, anchor, name, egui::FontId::proportional(12.0), pal.text);
    }
}

impl Chooser {
    pub(super) fn show(&mut self, ctx: &Context) -> Outcome {
        let models = ctx.data(|d| d.get_temp::<Arc<Vec<UsedPart>>>(egui::Id::unique(MODELS_ID))).unwrap_or_default();
        let groups = groups();
        // ~350 entries: score them once per query, not once per frame.
        let hit = matches!(&self.cache, Some((q, m, _)) if *q == self.query && (Arc::ptr_eq(m, &models) || (m.is_empty() && models.is_empty())));
        if !hit {
            self.cache = Some((self.query.clone(), models.clone(), Arc::new(filter(&self.query, &models))));
        }
        let q_items = self.cache.as_ref().map(|c| c.2.clone()).unwrap_or_default();
        let counts: Vec<usize> = (0..groups.len()).map(|g| q_items.iter().filter(|e| e.group == g).count()).collect();
        if self.cat.is_some_and(|c| counts[c] == 0 && groups[c] != MY_MODELS) {
            self.cat = None;
        }
        let items: Vec<&Entry> = q_items.iter().filter(|e| self.cat.is_none_or(|c| e.group == c)).collect();
        let (down, up, enter) = ctx.input_mut(|i| (i.consume_key(Default::default(), Key::ArrowDown), i.consume_key(Default::default(), Key::ArrowUp), i.consume_key(Default::default(), Key::Enter)));
        let moved = down || up;
        if down {
            self.sel += 1;
        }
        if up {
            self.sel = self.sel.saturating_sub(1);
        }
        self.sel = self.sel.min(items.len().saturating_sub(1));
        let mut pick: Option<Entry> = None;
        if enter {
            pick = items.get(self.sel).map(|e| (*e).clone());
        }
        let pal = palette(ctx);
        let screen = ctx.content_rect().size();
        let (w, h) = ((screen.x - 80.0).clamp(660.0, 1040.0), (screen.y - 150.0).clamp(330.0, 600.0));
        let recent = recents(ctx);
        let my_models = groups.len() - 1;
        let m = egui::Modal::new(egui::Id::unique("chooser")).show(ctx, |ui| {
            ui.set_width(w);
            ui.horizontal(|ui| {
                ui.heading(format!("{}  Bibliothèque", ph::BOOKS));
                ui.with_layout(egui::Layout::right_to_left(egui::Align::Center), |ui| {
                    ui.weak("Ctrl+L / A");
                    if ui.button(format!("{}  Importer des modèles SPICE…", ph::FILE_ARROW_DOWN)).on_hover_text("Fichiers .lib, .mod, .txt contenant des cartes .model (diodes, transistors, MOSFET, JFET) : ils rejoignent « Mes modèles »").clicked() {
                        ctx.data_mut(|d| d.insert_temp(egui::Id::unique(IMPORT_ID), true));
                        self.cat = Some(my_models);
                        self.sel = 0;
                    }
                });
            });
            ui.add_space(4.0);
            let r = ui.add(egui::TextEdit::singleline(&mut self.query).hint_text(format!("{}  Rechercher : 1N4007, BC547, résistance, redressement, relais…", ph::MAGNIFYING_GLASS)).desired_width(f32::INFINITY));
            r.request_focus();
            if r.changed() {
                self.sel = 0;
            }
            if !recent.is_empty() {
                ui.add_space(4.0);
                ui.horizontal_wrapped(|ui| {
                    ui.label(RichText::new(format!("{} Récents", ph::CLOCK_COUNTER_CLOCKWISE)).small().weak());
                    for e in &recent {
                        if ui.add(egui::Button::new(RichText::new(&e.title).small()).small()).on_hover_text(&e.desc).clicked() {
                            pick = Some(e.clone());
                        }
                    }
                });
            }
            ui.separator();
            let body_h = h - 130.0;
            let tree_w = 190.0;
            ui.allocate_ui(vec2(w, body_h), |ui| ui.horizontal_top(|ui| {
                // category tree: generic groups, then real references
                ui.allocate_ui(vec2(tree_w, body_h), |ui| egui::ScrollArea::vertical().id_salt("chooser_tree").auto_shrink([false, false]).show(ui, |ui| ui.vertical(|ui| {
                    ui.set_width(tree_w - 8.0);
                    let total: usize = counts.iter().sum();
                    if ui.add(egui::Button::selectable(self.cat.is_none(), format!("Tout  ({total})")).frame_when_inactive(false).min_size(vec2(ui.available_width(), 0.0))).clicked() {
                        self.cat = None;
                        self.sel = 0;
                    }
                    for (g, name) in groups.iter().enumerate() {
                        if g == 0 || g == GROUPS.len() {
                            ui.add_space(4.0);
                            ui.label(RichText::new(if g == 0 { "GÉNÉRIQUES" } else { "RÉFÉRENCES RÉELLES" }).small().strong().color(pal.value_text));
                        }
                        let on = counts[g] > 0 || g == my_models;
                        let t = RichText::new(format!("{name}  ({})", counts[g]));
                        let t = if on { t } else { t.weak() };
                        if ui.add_enabled(on, egui::Button::selectable(self.cat == Some(g), t).frame_when_inactive(false).min_size(vec2(ui.available_width(), 0.0))).clicked() {
                            self.cat = Some(g);
                            self.sel = 0;
                        }
                    }
                })));
                ui.separator();
                // list
                let list_w = (w - tree_w - 320.0 - 40.0).max(240.0);
                ui.allocate_ui(vec2(list_w, body_h), |ui| egui::ScrollArea::vertical().id_salt("chooser_list").auto_shrink([false, false]).show(ui, |ui| {
                    ui.set_width(list_w);
                    ui.vertical(|ui| {
                        if items.is_empty() {
                            ui.label(if self.cat == Some(my_models) && self.query.is_empty() { "Aucun modèle importé : cliquez sur « Importer des modèles SPICE… » en haut." } else { "Aucun composant trouvé." });
                        }
                        for (i, e) in items.iter().enumerate() {
                            let (r, p) = ui.allocate_painter(vec2(ui.available_width(), 38.0), Sense::click());
                            if i == self.sel || r.hovered() {
                                p.rect_filled(r.rect, 4.0, pal.accent.gamma_multiply(if i == self.sel { 0.35 } else { 0.15 }));
                            }
                            // Only the rows on screen are drawn: the symbols are the costly part.
                            if ui.is_rect_visible(r.rect) {
                                let icon = egui::Rect::from_min_size(r.rect.min, vec2(46.0, r.rect.height())).shrink(4.0);
                                super::draw_fit(&p, &e.kind, icon, pal.symbol);
                                let text = p.with_clip_rect(egui::Rect::from_min_max(egui::pos2(icon.right() + 8.0, r.rect.top()), egui::pos2(r.rect.right() - 28.0, r.rect.bottom())));
                                let x = icon.right() + 8.0;
                                text.text(egui::pos2(x, r.rect.top() + 4.0), egui::Align2::LEFT_TOP, &e.title, egui::FontId::proportional(14.0), pal.text);
                                text.text(egui::pos2(x, r.rect.top() + 21.0), egui::Align2::LEFT_TOP, &e.desc, egui::FontId::proportional(11.5), pal.value_text);
                                if let Some(hk) = hotkey(&e.kind).filter(|_| e.part.is_none()) {
                                    p.text(r.rect.right_center() - vec2(8.0, 0.0), egui::Align2::RIGHT_CENTER, hk, egui::FontId::monospace(12.0), pal.value_text);
                                }
                            }
                            r.widget_info(|| egui::WidgetInfo::labeled(egui::Role::Button, true, &e.title));
                            if r.clicked() {
                                self.sel = i;
                            }
                            if r.double_clicked() {
                                pick = Some((*e).clone());
                            }
                            if i == self.sel && moved {
                                r.scroll_to_me(None);
                            }
                        }
                    });
                }));
                ui.separator();
                // preview + key values
                ui.allocate_ui(vec2(320.0, body_h), |ui| egui::ScrollArea::vertical().id_salt("chooser_preview").auto_shrink([false, false]).show(ui, |ui| ui.vertical(|ui| {
                    ui.set_width(310.0);
                    let Some(e) = items.get(self.sel) else { return };
                    preview(ui, &e.kind, vec2(310.0, (body_h - 220.0).clamp(140.0, 220.0)));
                    ui.add_space(4.0);
                    ui.horizontal(|ui| {
                        ui.label(RichText::new(&e.title).strong().size(16.0));
                        if e.part.is_some() {
                            ui.label(RichText::new(label(&e.kind)).small().color(pal.value_text));
                        }
                    });
                    ui.label(&e.desc);
                    if e.part.is_some() || !key_values(&e.kind).is_empty() {
                        ui.add_space(2.0);
                        egui::Grid::new("chooser_kv").num_columns(2).striped(true).spacing([10.0, 3.0]).show(ui, |ui| {
                            for (n, v) in key_values(&e.kind) {
                                ui.label(RichText::new(n).small());
                                ui.label(RichText::new(v).small().monospace().strong());
                                ui.end_row();
                            }
                        });
                    }
                    let lim = limits(e);
                    if !lim.is_empty() {
                        ui.add_space(4.0);
                        ui.label(RichText::new("Boîtier et limites").small().strong());
                        egui::Grid::new("chooser_lim").num_columns(2).striped(true).spacing([10.0, 3.0]).show(ui, |ui| {
                            for (n, v) in lim {
                                ui.label(RichText::new(n).small());
                                ui.label(RichText::new(v).small().monospace().strong());
                                ui.end_row();
                            }
                        });
                    }
                    if let Some(s) = &e.source {
                        ui.label(RichText::new(format!("Source : {s}")).small().weak());
                    }
                    ui.label(RichText::new(format!("{} broche(s) · préfixe {}", e.kind.pin_offsets().len(), e.kind.prefix())).small().weak());
                    ui.add_space(4.0);
                    if ui.button(format!("{}  Placer", ph::PLUS)).on_hover_text("Entrée ou double-clic").clicked() {
                        pick = Some((*e).clone());
                    }
                })));
            }));
            ui.separator();
            ui.weak(format!("{}{} choisir  ·  Entrée / double-clic : placer  ·  Échap : fermer", ph::ARROW_UP, ph::ARROW_DOWN));
        });
        if let Some(e) = pick {
            remember(ctx, &e);
            ctx.data_mut(|d| d.insert_temp(egui::Id::unique(PICKED_ID), e.part.clone()));
            return Outcome::Pick(e.kind);
        }
        if m.should_close() {
            return Outcome::Cancel;
        }
        Outcome::Open
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    fn first(q: &str) -> String {
        filter(q, &[]).first().map(|e| e.title.clone()).unwrap_or_default()
    }

    #[test]
    fn empty_query_lists_everything() {
        let n = Kind::catalog().iter().filter(|k| !matches!(k, Kind::Connector { .. })).count() + 12 + 5 + circuit::parts().len();
        assert_eq!(filter("", &[]).len(), n);
    }

    #[test]
    fn finds_by_english_name_and_number() {
        assert_eq!(first("res"), "Resistor");
        assert_eq!(first("555"), "555 Timer");
        assert_eq!(first("pot"), "Potentiometer");
        assert!(filter("zzzz", &[]).is_empty());
    }

    #[test]
    fn finds_by_french_keyword() {
        assert_eq!(first("ampli"), "Op-Amp");
        assert!(filter("condensateur", &[]).iter().any(|e| matches!(e.kind, Kind::Capacitor { .. })));
        assert!(filter("moteur", &[]).iter().any(|e| matches!(e.kind, Kind::DcMotor { .. })));
        assert!(filter("resistance", &[]).iter().any(|e| matches!(e.kind, Kind::Resistor { .. })));
    }

    #[test]
    fn prefix_and_fuzzy() {
        assert_eq!(first("gnd"), "Ground"); // designator prefix
        assert!(filter("rstr", &[]).iter().any(|e| matches!(e.kind, Kind::Resistor { .. })));
    }

    #[test]
    fn ranks_prefix_before_substring() {
        let v = filter("diode", &[]);
        assert_eq!(v[0].title, "Diode");
        assert!(v.iter().any(|e| e.title == "Zener Diode"));
    }

    #[test]
    fn real_parts_by_reference_and_french_words() {
        let v = filter("1N4007", &[]);
        assert_eq!(v[0].part.as_deref(), Some("1N4007"));
        assert_eq!(v[0].kind, circuit::parts().iter().find(|p| p.name == "1N4007").unwrap().kind);
        assert_eq!(first("bc547"), "BC547");
        assert!(filter("redressement", &[]).iter().any(|e| e.title == "1N4007"));
        assert!(filter("régulateur 5 V", &[]).iter().any(|e| e.title == "LM7805"));
        assert!(filter("relais inverseurs", &[]).iter().any(|e| e.title == "G5V-2 12V"));
        // Grouped by category, after the generic groups.
        let g = groups();
        let e = &filter("BT136", &[])[0];
        assert_eq!(g[e.group], "Thyristors et triacs");
        assert!(e.group >= GROUPS.len() && !key_values(&e.kind).is_empty());
    }

    #[test]
    fn searches_by_value_reference_and_package() {
        // Values, with the unit typed any way: µ, u, μ, without the space.
        for q in ["1000µ", "1000u", "1000μF"] {
            let v = filter(q, &[]);
            assert_eq!(v[0].title, "1000 µF 16 V", "{q}");
            assert!(v.iter().take(4).all(|e| e.title.starts_with("1000 µF")), "{q}");
        }
        assert_eq!(first("100n"), "100 nF X7R 50 V");
        assert_eq!(first("470 µF 16"), "470 µF 16 V");
        assert!(filter("5x20 t", &[]).iter().take(8).all(|e| e.title.starts_with("5×20 T")));
        assert!(filter("10 kΩ", &[]).iter().any(|e| e.title == "Potentiomètre 10 kΩ lin."));
        // References by a part of the name, and the package.
        assert_eq!(first("7805"), "LM7805");
        assert_eq!(first("3055"), "TIP3055");
        let to220 = filter("TO-220", &[]);
        let n = circuit::parts().iter().filter(|p| p.package.starts_with("TO-220")).count();
        assert!(n >= 30 && to220.iter().take(n).all(|e| e.package.starts_with("TO-220")), "{n}");
        assert!(filter("DO-41", &[]).iter().take(5).all(|e| e.package == "DO-41"));
        assert!(filter("zener 12", &[]).iter().any(|e| e.title == "BZX55C12"));
        assert!(filter("chimique", &[]).iter().filter(|e| matches!(e.kind, Kind::Electrolytic { .. })).count() >= 20);
    }

    #[test]
    fn shows_package_and_limits_of_real_parts() {
        let e = filter("LM7805", &[]).remove(0);
        let l = limits(&e);
        let get = |k: &str| l.iter().find(|x| x.0 == k).map(|x| x.1.clone());
        assert_eq!(get("Boîtier").as_deref(), Some("TO-220"));
        assert_eq!(get("Tj max").as_deref(), Some("150 °C"));
        assert_eq!(get("Rth jonction-boîtier").as_deref(), Some("3 K/W"));
        assert_eq!(get("Rth jonction-air").as_deref(), Some("62,5 K/W"));
        assert!(get("Tension max").is_some_and(|v| v.contains("35")), "{l:?}");
        // Generic parts and imported models have no limits.
        assert!(limits(&filter("Resistor", &[])[0]).is_empty());
        // Every real part shows at least one limit.
        assert!(entries(&[]).iter().filter(|e| e.part.is_some()).all(|e| !limits(e).is_empty()));
    }

    #[test]
    fn imported_models_and_connectors() {
        let m = UsedPart { name: "MYDIODE".into(), kind: Kind::Diode { is: 1e-12, n: 2.0, rs: 0.1, bv: 50.0 } };
        let v = filter("mydiode", std::slice::from_ref(&m));
        assert_eq!(v[0].part.as_deref(), Some("MYDIODE"));
        assert_eq!(groups()[v[0].group], MY_MODELS);
        let sil: Vec<Entry> = filter("SIL", &[]).into_iter().filter(|e| matches!(e.kind, Kind::Connector { style: ConnStyle::Sil, .. })).collect();
        assert_eq!(sil.len(), 12);
        assert!(filter("bornier", &[]).iter().filter(|e| matches!(e.kind, Kind::Connector { .. })).count() >= 5);
        assert!(entries(&[]).iter().filter(|e| matches!(e.kind, Kind::Connector { .. })).all(|e| groups()[e.group] == "Connecteurs"));
    }

    #[test]
    fn key_values_of_a_diode() {
        let kv = key_values(&Kind::Diode { is: 4.352e-9, n: 1.906, rs: 0.6458, bv: 110.1 });
        assert_eq!(kv.len(), 4);
        assert!(kv.iter().any(|(n, v)| n.contains("IS") && v.contains("nA")), "{kv:?}");
    }

    #[test]
    fn every_kind_has_a_group_and_pin_names() {
        for k in Kind::catalog() {
            assert!(group(&k) < GROUPS.len());
            assert_eq!(pin_names(&k).len(), k.pin_offsets().len(), "{}", k.name());
        }
    }
}
