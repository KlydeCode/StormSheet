//! Properties panel for one component.
use super::si::{format_si, parse_si};
use circuit::{Component, Gate, Kind, LabelDir, Waveform};
use crate::file::UsedPart;
use crate::icons::ph;
use egui::{Color32, TextEdit, Ui};

#[derive(Default)]
pub struct Outcome {
    /// An edit starts (or a discrete control changed): push an undo snapshot of the pre-edit circuit.
    pub begin: bool,
    pub params: bool,
    pub topology: bool,
}

/// Numeric text field with SI prefixes. The text is kept only while focused.
fn si_field(ui: &mut Ui, out: &mut Outcome, salt: &str, label: &str, v: &mut f64, unit: &str) {
    let l = ui.label(label);
    let id = ui.scope_id().with(("si", salt));
    let mut text = if ui.memory(|m| m.has_focus(id)) {
        ui.data_mut(|d| d.get_temp::<String>(id)).unwrap_or_else(|| format_si(*v, unit))
    } else {
        format_si(*v, unit)
    };
    let r = ui.add(TextEdit::singleline(&mut text).id(id).desired_width(f32::INFINITY).align(egui::Align2::RIGHT_CENTER)).labelled_by(l.id);
    if r.has_focus() {
        ui.data_mut(|d| d.insert_temp(id, text.clone()));
    }
    if r.gained_focus() {
        out.begin = true;
    }
    if r.changed() {
        if let Some(x) = parse_si(&text) {
            *v = x;
            out.params = true;
        }
    }
    ui.end_row();
}

/// Slider row; `scale` converts the stored value to the displayed one (e.g. 100 for %).
fn slider_row(ui: &mut Ui, out: &mut Outcome, label: &str, v: &mut f64, scale: f64, range: std::ops::RangeInclusive<f64>, suffix: &str) {
    ui.label(label);
    let mut x = *v * scale;
    let r = ui.add(egui::Slider::new(&mut x, range).suffix(suffix));
    out.begin |= r.drag_started() || r.gained_focus();
    out.params |= r.changed();
    *v = x / scale;
    ui.end_row();
}

/// Deterministic white-noise sample in -1..=1 for preview index `i`.
fn noise_at(i: u32) -> f64 {
    let x = i.wrapping_mul(2_654_435_761).rotate_left(13).wrapping_mul(2_246_822_519) ^ i;
    (x >> 8) as f64 / (1u32 << 23) as f64 - 1.0
}

/// Two periods of the source waveform, scaled to its real min/max, with the min…max readout.
fn wave_preview(ui: &mut Ui, wave: Waveform, vpp: f64, offset: f64, duty: f64, phase_deg: f64) {
    let (lo, hi) = (offset - vpp.abs() / 2.0, offset + vpp.abs() / 2.0);
    let (r, p) = ui.allocate_painter(egui::vec2(ui.available_width(), 84.0), egui::Sense::hover());
    let col = crate::theme::palette(ui.ctx());
    p.rect(r.rect, 6.0, col.canvas_bg, egui::Stroke::new(1.0, col.border), egui::StrokeKind::Inside);
    let inner = r.rect.shrink2(egui::vec2(10.0, 14.0));
    p.line_segment([egui::pos2(inner.left(), inner.center().y), egui::pos2(inner.right(), inner.center().y)], egui::Stroke::new(1.0, col.grid.gamma_multiply(0.6)));
    const N: usize = 240;
    let pts: Vec<egui::Pos2> = (0..=N)
        .map(|i| {
            let f = 2.0 * i as f64 / N as f64 + phase_deg / 360.0;
            let f = f - f.floor();
            let w = match wave {
                Waveform::Dc => 0.0,
                Waveform::Noise => noise_at((i / 3) as u32),
                Waveform::Sine => (std::f64::consts::TAU * f).sin(),
                Waveform::Square => if f < duty { 1.0 } else { -1.0 },
                Waveform::Triangle => if f < 0.5 { -1.0 + 4.0 * f } else { 3.0 - 4.0 * f },
                Waveform::Sawtooth => -1.0 + 2.0 * f,
            };
            egui::pos2(inner.left() + inner.width() * i as f32 / N as f32, inner.center().y - inner.height() * 0.5 * w as f32)
        })
        .collect();
    p.add(egui::Shape::line(pts, egui::Stroke::new(1.8, col.accent)));
    let f = egui::FontId::proportional(11.0);
    p.text(r.rect.left_top() + egui::vec2(6.0, 2.0), egui::Align2::LEFT_TOP, format_si(hi, "V"), f.clone(), col.value_text);
    p.text(r.rect.left_bottom() + egui::vec2(6.0, -2.0), egui::Align2::LEFT_BOTTOM, format_si(lo, "V"), f, col.value_text);
    ui.label(egui::RichText::new(format!("Min … Max : {} … {}   (crête à crête {})", format_si(lo, "V"), format_si(hi, "V"), format_si(vpp.abs(), "V"))).small().weak());
}

/// Waveform picker (icon buttons) + live preview. Returns nothing: edits `c` and flags `o`.
fn generator_head(ui: &mut Ui, o: &mut Outcome, kind: &mut Kind) {
    let (Kind::VoltageSource { wave, vpp, offset, freq, duty, phase_deg } | Kind::Rail { wave, vpp, offset, freq, duty, phase_deg }) = kind else { return };
    let before = *wave;
    ui.horizontal(|ui| {
        ui.spacing_mut().item_spacing.x = 4.0;
        for (w, icon) in [(Waveform::Dc, ph::MINUS), (Waveform::Sine, ph::WAVE_SINE), (Waveform::Square, ph::WAVE_SQUARE), (Waveform::Triangle, ph::WAVE_TRIANGLE), (Waveform::Sawtooth, ph::WAVE_SAWTOOTH), (Waveform::Noise, ph::WAVEFORM)] {
            let b = egui::Button::new(egui::RichText::new(icon).size(20.0)).selected(*wave == w).min_size(egui::vec2(38.0, 32.0));
            if ui.add(b).on_hover_text(wave_name(w)).clicked() {
                *wave = w;
            }
        }
    });
    ui.label(egui::RichText::new(wave_name(*wave)).small().weak());
    if *wave != before {
        o.begin = true;
        o.params = true;
        // The catalog's DC default has vpp 0 / freq 0; give a waveform a usable swing.
        if *wave != Waveform::Dc && *vpp == 0.0 {
            *vpp = 10.0;
        }
        if *wave != Waveform::Dc && *freq <= 0.0 {
            *freq = 1000.0;
        }
    }
    if *wave != Waveform::Dc {
        ui.add_space(4.0);
        wave_preview(ui, *wave, *vpp, *offset, *duty, *phase_deg);
    }
    ui.add_space(6.0);
}

/// Selectable label-shape button: the real symbol, small.
fn dir_button(ui: &mut Ui, d: LabelDir, selected: bool) -> egui::Response {
    let (r, p) = ui.allocate_painter(egui::vec2(56.0, 30.0), egui::Sense::click());
    r.widget_info(|| egui::WidgetInfo::selected(egui::Role::Button, true, selected, dir_name(d)));
    let col = crate::theme::palette(ui.ctx());
    let fill = if selected { col.accent.gamma_multiply(0.35) } else if r.hovered() { col.accent.gamma_multiply(0.15) } else { col.canvas_bg };
    p.rect(r.rect, 6.0, fill, egui::Stroke::new(if selected { 1.5 } else { 1.0 }, if selected { col.accent } else { col.border }), egui::StrokeKind::Inside);
    super::draw_fit(&p, &Kind::NetLabel { name: "N".into(), dir: d }, r.rect.shrink2(egui::vec2(7.0, 6.0)), col.symbol);
    r
}

pub fn dir_name(d: LabelDir) -> &'static str {
    match d {
        LabelDir::Plain => "Étiquette simple (drapeau)",
        LabelDir::Input => "Entrée : la flèche pointe vers le fil",
        LabelDir::Output => "Sortie : la flèche s'éloigne du fil",
        LabelDir::Bidir => "Bidirectionnelle : double flèche",
    }
}

pub fn wave_name(w: Waveform) -> &'static str {
    match w {
        Waveform::Dc => "Continu",
        Waveform::Noise => "Bruit",
        Waveform::Sine => "Sinus",
        Waveform::Square => "Carré",
        Waveform::Triangle => "Triangle",
        Waveform::Sawtooth => "Dent de scie",
    }
}

fn gate_name(g: Gate) -> &'static str {
    Kind::Logic { gate: g, vhigh: 0.0 }.name()
}

/// Real parts (built-in, then imported `models`) of the same variant as `k`: (reference, parameters).
pub fn same_kind_parts(k: &Kind, models: &[UsedPart]) -> Vec<(String, Kind)> {
    let same = |x: &Kind| std::mem::discriminant(x) == std::mem::discriminant(k);
    let builtin = circuit::parts().iter().filter(|p| same(&p.kind)).map(|p| (p.name.to_string(), p.kind.clone()));
    builtin.chain(models.iter().filter(|m| same(&m.kind)).map(|m| (m.name.clone(), m.kind.clone()))).collect()
}

/// "Modèle" row: switch between the real parts of this kind, or "Personnalisé" (own values).
fn model_row(ui: &mut Ui, c: &mut Component, o: &mut Outcome, list: &[(String, Kind)]) {
    if list.is_empty() && c.part.is_none() {
        return;
    }
    ui.label("Modèle");
    let mut pick: Option<Option<&(String, Kind)>> = None;
    let r = egui::ComboBox::from_id_salt("model").width(ui.available_width()).selected_text(c.part.as_deref().unwrap_or("Personnalisé")).show_ui(ui, |ui| {
        if ui.selectable_label(c.part.is_none(), "Personnalisé").on_hover_text("Valeurs saisies à la main").clicked() {
            pick = Some(None);
        }
        for e in list {
            if ui.selectable_label(c.part.as_ref() == Some(&e.0), &e.0).clicked() {
                pick = Some(Some(e));
            }
        }
    });
    r.response.widget_info(|| egui::WidgetInfo::labeled(egui::Role::ComboBox, true, "Modèle"));
    ui.end_row();
    match pick {
        Some(None) if c.part.is_some() => c.part = None,
        Some(Some((name, k))) if c.part.as_ref() != Some(name) => {
            o.begin = true;
            o.params = true;
            c.kind = k.clone();
            c.part = Some(name.clone());
        }
        _ => {}
    }
}

pub fn show(ui: &mut Ui, c: &mut Component, models: &[UsedPart]) -> Outcome {
    let mut o = Outcome::default();
    let list = same_kind_parts(&c.kind, models);
    generator_head(ui, &mut o, &mut c.kind);
    egui::Grid::new("props_grid").num_columns(2).min_col_width(96.0).spacing([12.0, 8.0]).striped(false).show(ui, |ui| {
        if !matches!(c.kind, Kind::Ground) {
            label_row(ui, c, &mut o);
        }
        model_row(ui, c, &mut o, &list);
        rows(ui, c, &mut o);
    });
    // Values edited by hand: no longer the real part.
    if o.params && c.part.as_ref().is_some_and(|n| list.iter().any(|(m, k)| m == n && *k != c.kind)) {
        c.part = None;
    }
    o
}

fn label_row(ui: &mut Ui, c: &mut Component, o: &mut Outcome) {
    let l = ui.label("Référence");
    let r = ui.add(TextEdit::singleline(&mut c.label).desired_width(f32::INFINITY).align(egui::Align2::RIGHT_CENTER)).labelled_by(l.id);
    o.begin |= r.gained_focus();
    o.params |= r.changed();
    ui.end_row();
}

/// Small grey explanation spanning the value column.
fn hint(ui: &mut Ui, text: &str) {
    ui.label("");
    ui.add(egui::Label::new(egui::RichText::new(text).small().weak()).wrap());
    ui.end_row();
}

fn rows(ui: &mut Ui, c: &mut Component, o: &mut Outcome) {
    match &mut c.kind {
        Kind::NetLabel { name, dir } => {
            let l = ui.label("Nom du réseau");
            let r = ui.add(TextEdit::singleline(name).desired_width(f32::INFINITY).align(egui::Align2::RIGHT_CENTER)).labelled_by(l.id);
            o.begin |= r.gained_focus();
            if r.changed() {
                o.params = true;
                o.topology = true; // same name = same node
            }
            ui.end_row();
            ui.label("Direction");
            ui.horizontal(|ui| {
                ui.spacing_mut().item_spacing.x = 4.0;
                for d in [LabelDir::Plain, LabelDir::Input, LabelDir::Output, LabelDir::Bidir] {
                    if dir_button(ui, d, *dir == d).on_hover_text(dir_name(d)).clicked() && *dir != d {
                        *dir = d;
                        o.begin = true;
                        o.params = true; // purely visual: connectivity is by name
                    }
                }
            });
            ui.end_row();
            hint(ui, &format!("{} (Maj+N change la direction.) Deux étiquettes de même nom sont reliées sans fil.", dir_name(*dir)));
        }
        Kind::Electrolytic { farads, esr } => {
            si_field(ui, o, "c", "Capacité", farads, "F");
            si_field(ui, o, "esr", "ESR (résistance série)", esr, "Ω");
            hint(ui, "Polarisé : le + doit rester au potentiel le plus haut.");
        }
        Kind::RelaySpdt { coil_ohms, pull_in } => {
            si_field(ui, o, "r", "Résistance de bobine", coil_ohms, "Ω");
            si_field(ui, o, "pi", "Tension de collage", pull_in, "V");
            hint(ui, "Au repos COM–NC ; sous tension COM–NO.");
        }
        Kind::SwitchSpdt { to_b } => {
            ui.label("Position");
            ui.horizontal(|ui| {
                for (v, t) in [(false, "COM–A"), (true, "COM–B")] {
                    if ui.selectable_label(*to_b == v, t).clicked() {
                        *to_b = v;
                        o.params = true; // live toggle, not an undoable edit
                    }
                }
            });
            ui.end_row();
        }
        Kind::Optocoupler { ctr } => {
            si_field(ui, o, "ctr", "Rapport de transfert (CTR)", ctr, "");
            hint(ui, "Courant collecteur ≈ CTR × courant de la LED.");
        }
        Kind::Igbt { vth, k } => {
            si_field(ui, o, "vth", "Tension de seuil", vth, "V");
            si_field(ui, o, "k", "Paramètre k (A/V²)", k, "");
        }
        Kind::LogicInput { high, vhigh } => {
            ui.label("Niveau");
            if ui.checkbox(high, if *high { "Haut (1)" } else { "Bas (0)" }).changed() {
                o.params = true; // live toggle
            }
            ui.end_row();
            si_field(ui, o, "vh", "Tension niveau haut", vhigh, "V");
        }
        Kind::LogicProbe => hint(ui, "Indicateur haute impédance : affiche 0, 1 ou Z (non relié)."),
        Kind::Clock { freq, vhigh } => {
            si_field(ui, o, "f", "Fréquence", freq, "Hz");
            si_field(ui, o, "vh", "Tension niveau haut", vhigh, "V");
            hint(ui, "Signal carré 0 / niveau haut, rapport cyclique 50 %.");
        }
        Kind::Resistor { ohms } => si_field(ui, o, "r", "Résistance", ohms, "Ω"),
        Kind::Potentiometer { ohms, pos } => {
            si_field(ui, o, "r", "Résistance", ohms, "Ω");
            slider_row(ui, o, "Curseur", pos, 100.0, 0.0..=100.0, " %");
        }
        Kind::Capacitor { farads } => si_field(ui, o, "c", "Capacité", farads, "F"),
        Kind::Inductor { henries } => si_field(ui, o, "l", "Inductance", henries, "H"),
        Kind::Transformer { lp, ratio } => {
            si_field(ui, o, "lp", "Inductance primaire", lp, "H");
            si_field(ui, o, "n", "Rapport N2/N1", ratio, "");
        }
        Kind::VoltageSource { wave, vpp, offset, freq, duty, phase_deg } | Kind::Rail { wave, vpp, offset, freq, duty, phase_deg } => match wave {
            Waveform::Dc => si_field(ui, o, "off", "Tension", offset, "V"),
            _ => {
                si_field(ui, o, "vpp", "Amplitude (Vpp)", vpp, "V");
                si_field(ui, o, "off", "Offset (continu)", offset, "V");
                si_field(ui, o, "fr", if *wave == Waveform::Noise { "Renouvellement" } else { "Fréquence" }, freq, "Hz");
                if matches!(wave, Waveform::Square) {
                    slider_row(ui, o, "Rapport cyclique", duty, 100.0, 0.0..=100.0, " %");
                }
                if !matches!(wave, Waveform::Noise) {
                    si_field(ui, o, "ph", "Phase", phase_deg, "°");
                }
                if *wave == Waveform::Noise {
                    hint(ui, "Bruit blanc réparti entre offset ± Vpp/2 ; une nouvelle valeur toutes les 1/f.");
                }
            }
        },
        Kind::CurrentSource { amps } => {
            si_field(ui, o, "a", "Courant", amps, "A");
            hint(ui, "Le courant sort par la borne +.");
        }
        Kind::Diode { is, n, rs, bv } => {
            si_field(ui, o, "is", "Courant de saturation", is, "A");
            si_field(ui, o, "n", "Facteur d'idéalité", n, "");
            si_field(ui, o, "rs", "Résistance série", rs, "Ω");
            si_field(ui, o, "bv", "Tension inverse (0 = infinie)", bv, "V");
        }
        Kind::Led { vf, color } => {
            si_field(ui, o, "vf", "Tension directe", vf, "V");
            let mut col = Color32::from_rgb((*color >> 16) as u8, (*color >> 8) as u8, *color as u8);
            ui.label("Couleur");
            if ui.color_edit_button_srgba(&mut col).changed() {
                *color = (col.r() as u32) << 16 | (col.g() as u32) << 8 | col.b() as u32;
                o.begin = true;
                o.params = true;
            }
            ui.end_row();
        }
        Kind::Zener { vz } => si_field(ui, o, "vz", "Tension Zener", vz, "V"),
        Kind::Npn { beta, .. } | Kind::Pnp { beta, .. } => si_field(ui, o, "b", "Gain β", beta, ""),
        Kind::NMos { vth, k, .. } | Kind::PMos { vth, k, .. } => {
            si_field(ui, o, "vth", "Tension de seuil", vth, "V");
            si_field(ui, o, "k", "Paramètre k (A/V²)", k, "");
        }
        Kind::OpAmp { gain, vpos, vneg } => {
            si_field(ui, o, "g", "Gain", gain, "");
            si_field(ui, o, "vp", "Alim. +", vpos, "V");
            si_field(ui, o, "vn", "Alim. −", vneg, "V");
        }
        Kind::Logic { gate, vhigh } => {
            let before = *gate;
            ui.label("Type de porte");
            egui::ComboBox::from_id_salt("gate").width(ui.available_width()).selected_text(gate_name(*gate)).show_ui(ui, |ui| {
                for g in [Gate::And, Gate::Or, Gate::Not, Gate::Nand, Gate::Nor, Gate::Xor, Gate::Xnor, Gate::Buffer] {
                    ui.selectable_value(gate, g, gate_name(g));
                }
            });
            ui.end_row();
            if *gate != before {
                o.begin = true;
                o.params = true;
                o.topology = true; // pin count may change
            }
            si_field(ui, o, "vh", "Niveau haut", vhigh, "V");
        }
        Kind::DFlipFlop { vhigh } => si_field(ui, o, "vh", "Niveau haut", vhigh, "V"),
        Kind::Switch { closed } => {
            ui.label("État");
            if ui.checkbox(closed, "Fermé").changed() {
                o.params = true; // toggling is a live action, not an undoable edit
            }
            ui.end_row();
        }
        Kind::PushButton { pressed } => {
            ui.label("État");
            ui.label(if *pressed { "Enfoncé" } else { "Relâché (clic maintenu = pressé)" });
            ui.end_row();
        }
        Kind::Lamp { ohms, watts } => {
            si_field(ui, o, "r", "Résistance", ohms, "Ω");
            si_field(ui, o, "w", "Puissance nominale", watts, "W");
        }
        Kind::Battery { volts, r_int } => {
            si_field(ui, o, "v", "Tension", volts, "V");
            si_field(ui, o, "ri", "Résistance interne", r_int, "Ω");
        }
        Kind::SymSupply { volts } => si_field(ui, o, "v", "Tension ±", volts, "V"),
        Kind::Regulator { vout, dropout, iq } => {
            si_field(ui, o, "vo", "Tension de sortie", vout, "V");
            si_field(ui, o, "dr", "Tension de déchet", dropout, "V");
            si_field(ui, o, "iq", "Courant de repos (I ADJ)", iq, "A");
            hint(ui, "Tension négative : régulateur 79xx / LM337. LM317 : 1,25 V, la broche GND devient ADJ (Vs = 1,25 × (1 + R2/R1)). LDO : déchet ≤ 1 V.");
        }
        Kind::Fuse { amps, slow } => {
            si_field(ui, o, "a", "Courant nominal", amps, "A");
            ui.label("Type");
            ui.horizontal(|ui| {
                for (v, t) in [(false, "Rapide (F)"), (true, "Temporisé (T)")] {
                    if ui.selectable_label(*slow == v, t).clicked() && *slow != v {
                        *slow = v;
                        o.begin = true;
                        o.params = true;
                    }
                }
            });
            ui.end_row();
            hint(ui, if *slow { "Tient 1×In indéfiniment, fond en ~100 ms à 10×In (appels de courant des moteurs, transfos)." } else { "Tient 1×In indéfiniment, fond en ~10 ms à 10×In." });
        }
        Kind::ShuntRef { vref } => {
            si_field(ui, o, "vref", "Tension de référence", vref, "V");
            hint(ui, "REF relié à K : V(K−A) = Vref. Pont R1 (K–REF) / R2 (REF–A) : V(K−A) = Vref × (1 + R1/R2). Prévoir ≥ 1 mA dans la cathode.");
        }
        Kind::BuckRegulator { vout, eff } => {
            si_field(ui, o, "vo", "Tension de sortie", vout, "V");
            slider_row(ui, o, "Rendement", eff, 100.0, 50.0..=100.0, " %");
            hint(ui, "Modèle moyen (sans ondulation) : régule si Ve > Vs + 1,5 V ; courant d'entrée = Ps / (rendement × Ve).");
        }
        Kind::TempSensor { temp_c } => {
            slider_row(ui, o, "Température", temp_c, 1.0, -55.0..=150.0, " °C");
            hint(ui, "Sortie 10 mV/°C (0 V sous 0 °C), alimentation ≥ 4 V.");
        }
        Kind::OptoTriac { ift } => {
            si_field(ui, o, "ift", "Courant LED de déclenchement (IFT)", ift, "A");
            hint(ui, "Le triac s'amorce tant que la LED reçoit ≥ IFT et conduit jusqu'au passage du courant par zéro.");
        }
        Kind::Relay { coil_ohms, pull_in } => {
            si_field(ui, o, "r", "Résistance de bobine", coil_ohms, "Ω");
            si_field(ui, o, "pi", "Tension de collage", pull_in, "V");
        }
        Kind::DcMotor { ohms, henries, k, inertia, load } => {
            si_field(ui, o, "r", "Résistance d'induit", ohms, "Ω");
            si_field(ui, o, "l", "Inductance d'induit", henries, "H");
            si_field(ui, o, "k", "Constante k (V·s/rad)", k, "");
            si_field(ui, o, "j", "Inertie du rotor (kg·m²)", inertia, "");
            si_field(ui, o, "load", "Charge (couple)", load, "N·m");
            hint(ui, &format!("Couple de décrochage = k·V/R = {} par volt appliqué. Au-delà, le moteur cale.", format_si(*k / ohms.max(1e-9), "N·m")));
        }
        Kind::Thyristor { igt, ih } | Kind::Triac { igt, ih } => {
            si_field(ui, o, "igt", "Courant de gâchette (Igt)", igt, "A");
            si_field(ui, o, "ih", "Courant de maintien (Ih)", ih, "A");
        }
        Kind::Schottky { is, .. } => si_field(ui, o, "is", "Courant de saturation", is, "A"),
        Kind::NJfet { idss, vp } | Kind::PJfet { idss, vp } => {
            si_field(ui, o, "idss", "Idss", idss, "A");
            si_field(ui, o, "vp", "Tension de pincement", vp, "V");
        }
        Kind::Comparator { vhigh, vlow } => {
            si_field(ui, o, "vh", "Sortie haute", vhigh, "V");
            si_field(ui, o, "vl", "Sortie basse", vlow, "V");
        }
        Kind::OpAmp5 { gain } => si_field(ui, o, "g", "Gain", gain, ""),
        Kind::Crystal { freq, q } => {
            si_field(ui, o, "f", "Fréquence", freq, "Hz");
            si_field(ui, o, "q", "Facteur de qualité", q, "");
        }
        Kind::Ldr { r_dark, r_light, light } => {
            si_field(ui, o, "rd", "Résistance dans le noir", r_dark, "Ω");
            si_field(ui, o, "rl", "Résistance en pleine lumière", r_light, "Ω");
            slider_row(ui, o, "Éclairement", light, 100.0, 0.0..=100.0, " %");
        }
        Kind::Thermistor { r25, beta, temp_c } => {
            si_field(ui, o, "r25", "Résistance à 25 °C", r25, "Ω");
            si_field(ui, o, "beta", "Coefficient β (K)", beta, "");
            slider_row(ui, o, "Température", temp_c, 1.0, -40.0..=150.0, " °C");
        }
        Kind::Buzzer { ohms } | Kind::Speaker { ohms } => si_field(ui, o, "r", "Impédance", ohms, "Ω"),
        Kind::Ground | Kind::Voltmeter | Kind::Ammeter | Kind::Oscilloscope | Kind::Bridge | Kind::Timer555 => {}
        Kind::RelayDpdt { coil_ohms, pull_in, latching } => {
            si_field(ui, o, "r", "Résistance de bobine", coil_ohms, "Ω");
            si_field(ui, o, "pi", "Tension de collage", pull_in, "V");
            ui.label("Bistable");
            if ui.checkbox(latching, "Garde sa position hors tension").changed() {
                o.begin = true;
                o.params = true;
            }
            ui.end_row();
            hint(ui, if *latching { "Basculé par +V bobine, ramené par −V bobine." } else { "Au repos COMx–NCx ; sous tension COMx–NOx (les deux inverseurs ensemble)." });
        }
        Kind::CenterTapTransformer { lp, ratio } => {
            si_field(ui, o, "lp", "Inductance primaire", lp, "H");
            si_field(ui, o, "n", "Rapport (demi-secondaire / primaire)", ratio, "");
            hint(ui, "S1–CT et CT–S2 reçoivent chacun rapport × V primaire.");
        }
        Kind::Varistor { volts } => {
            si_field(ui, o, "v", "Tension de varistance (1 mA)", volts, "V");
            hint(ui, "Écrête vers 1,3 × cette tension lors d'une surtension.");
        }
        Kind::Diac { vbo } => si_field(ui, o, "vbo", "Tension de retournement", vbo, "V"),
        Kind::Connector { pins, style } => {
            ui.label("Type");
            ui.horizontal(|ui| {
                for (v, t) in [(circuit::ConnStyle::Sil, "Barrette SIL"), (circuit::ConnStyle::Screw, "Bornier à vis")] {
                    if ui.selectable_label(*style == v, t).clicked() && *style != v {
                        *style = v;
                        o.begin = true;
                        o.params = true;
                    }
                }
            });
            ui.end_row();
            ui.label("Broches");
            let r = ui.add(egui::Slider::new(pins, 1..=12));
            o.begin |= r.drag_started() || r.gained_focus();
            if r.changed() {
                o.params = true;
                o.topology = true; // pin count changes
            }
            ui.end_row();
        }
        Kind::UniversalMotor { ohms, henries, k, inertia, load } => {
            si_field(ui, o, "r", "Résistance (inducteur + induit)", ohms, "Ω");
            si_field(ui, o, "l", "Inductance", henries, "H");
            si_field(ui, o, "k", "Constante k", k, "");
            si_field(ui, o, "j", "Inertie du rotor (kg·m²)", inertia, "");
            si_field(ui, o, "load", "Charge (couple)", load, "N·m");
            hint(ui, "Moteur série : tourne dans le même sens en alternatif comme en continu.");
        }
    }
    if matches!(c.kind, Kind::Rail { .. }) {
        hint(ui, "Source à un seul fil, référencée à la masse : la tension est imposée entre ce point et 0 V.");
    }
}
