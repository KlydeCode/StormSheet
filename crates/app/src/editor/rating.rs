//! "Limites et thermique" section of the inspector: the component's ratings, its heatsink and the
//! live stress evaluation (dissipated power, junction temperature, overstress alerts).
use super::si::{format_si, parse_si};
use crate::theme::palette;
use circuit::{Component, Rating, heatsink, heatsinks, rating::PACKAGES};
use egui::{RichText, TextEdit, Ui};
use sim::stress::{Stress, StressIssue, StressKind};

/// Rating of the built-in part `name` (imported models carry none).
pub fn part_rating(name: &str) -> Rating {
    circuit::parts().iter().find(|p| p.name == name).map_or(Rating::NONE, |p| p.rating)
}

/// A real part was (re)chosen: take its limits; a heatsink needs the junction-to-case resistance.
pub fn adopt_part(c: &mut Component) {
    let Some(name) = &c.part else { return };
    c.rating = part_rating(name);
    if c.rating.rth_jc.is_none() {
        c.heatsink = None;
    }
}

/// "32 V" style readout with a French decimal comma.
fn val(v: f64, unit: &str) -> String {
    let s = format_si(v, unit).replace('.', ",");
    let n = s.find(|ch: char| !(ch.is_ascii_digit() || ch == ',' || ch == '-')).unwrap_or(s.len());
    format!("{} {}", &s[..n], &s[n..])
}

/// Alert text in French with its values, e.g. "Surtension : 32 V > 25 V".
pub fn issue_text(i: &StressIssue) -> String {
    let (what, unit) = match i.what {
        StressKind::OverVoltage => ("Surtension", "V"),
        StressKind::ReverseVoltage => ("Tension inverse sur un électrolytique", "V"),
        StressKind::OverCurrent => ("Surintensité", "A"),
        StressKind::OverPower => ("Puissance dépassée", "W"),
        StressKind::OverTemp => return format!("Surchauffe : Tj {:.0} °C > {:.0} °C", i.value, i.limit),
    };
    format!("{what} : {} > {}", val(i.value, unit), val(i.limit, unit))
}

/// Margin below Tj max where the junction counts as hot (usual derating: 125 °C for a 150 °C part).
pub const TJ_MARGIN: f64 = 25.0;

/// Optional limit: empty text = not checked.
fn opt_field(ui: &mut Ui, begin: &mut bool, changed: &mut bool, label: &str, v: &mut Option<f64>, unit: &str) {
    let l = ui.label(label);
    let id = ui.scope_id().with(("rating", label));
    let shown = v.map_or(String::new(), |x| format_si(x, unit));
    let mut text = if ui.memory(|m| m.has_focus(id)) { ui.data_mut(|d| d.get_temp::<String>(id)).unwrap_or(shown) } else { shown };
    let r = ui.add(TextEdit::singleline(&mut text).id(id).hint_text("non vérifiée").desired_width(f32::INFINITY).align(egui::Align2::RIGHT_CENTER)).labelled_by(l.id);
    if r.has_focus() {
        ui.data_mut(|d| d.insert_temp(id, text.clone()));
    }
    *begin |= r.gained_focus();
    if r.changed() {
        let new = if text.trim().is_empty() { None } else { parse_si(&text).filter(|x| *x > 0.0) };
        if new.is_some() || text.trim().is_empty() {
            *v = new;
            *changed = true;
        }
    }
    ui.end_row();
}

/// Draws the section; returns (begin an undo step, values changed).
pub fn show(ui: &mut Ui, c: &mut Component, i: usize, stress: Option<&Stress>) -> (bool, bool) {
    let (mut begin, mut changed) = (false, false);
    let col = palette(ui.ctx());
    ui.separator();
    ui.label(RichText::new("Limites et thermique").strong());
    let presets = Rating::presets(&c.kind);
    egui::Grid::new("rating_grid").num_columns(2).min_col_width(96.0).spacing([12.0, 8.0]).show(ui, |ui| {
        // Generic passives: standard ratings; other parts: the thermal data of a package.
        let (label, current, list): (&str, Option<&str>, Vec<(&str, Rating)>) = if presets.is_empty() {
            let thermal = |r: &Rating| (r.tj_max, r.rth_jc, r.rth_ja);
            ("Boîtier", PACKAGES.iter().find(|(_, r)| thermal(r) == thermal(&c.rating)).map(|p| p.0), PACKAGES.to_vec())
        } else {
            ("Calibre", presets.iter().find(|(_, r)| *r == c.rating).map(|p| p.0), presets.clone())
        };
        ui.label(label);
        let mut pick = None;
        let r = egui::ComboBox::from_id_salt("rating_preset").width(ui.available_width()).selected_text(current.unwrap_or(if c.rating.is_empty() { "Aucun" } else { "Personnalisé" })).show_ui(ui, |ui| {
            for (n, r) in &list {
                if ui.selectable_label(current == Some(*n), *n).clicked() {
                    pick = Some(*r);
                }
            }
        });
        r.response.widget_info(|| egui::WidgetInfo::labeled(egui::Role::ComboBox, true, label));
        ui.end_row();
        if let Some(r) = pick {
            begin = true;
            changed = true;
            c.rating = if presets.is_empty() { Rating { vmax: c.rating.vmax, imax: c.rating.imax, pmax: c.rating.pmax, ..r } } else { r };
        }
        opt_field(ui, &mut begin, &mut changed, "Tension max", &mut c.rating.vmax, "V");
        opt_field(ui, &mut begin, &mut changed, "Courant max", &mut c.rating.imax, "A");
        opt_field(ui, &mut begin, &mut changed, "Puissance max", &mut c.rating.pmax, "W");
        if let Some(tj) = c.rating.tj_max {
            ui.label("Thermique");
            let mut t = format!("Tj max {tj:.0} °C");
            if let Some(ja) = c.rating.rth_ja {
                t += &format!(" · RθJA {}", val(ja, "K/W"));
            }
            if let Some(jc) = c.rating.rth_jc {
                t += &format!(" · RθJC {}", val(jc, "K/W"));
            }
            ui.label(RichText::new(t).color(col.value_text));
            ui.end_row();
        }
        if c.rating.rth_jc.is_some() {
            ui.label("Radiateur");
            let name = |h: &circuit::Heatsink| format!("{} — {}", h.name, val(h.rth_sa, "K/W"));
            let shown = c.heatsink.as_deref().and_then(heatsink).map_or("Aucun (air libre)".to_string(), name);
            let mut pick = None;
            let r = egui::ComboBox::from_id_salt("heatsink").width(ui.available_width()).selected_text(shown).show_ui(ui, |ui| {
                if ui.selectable_label(c.heatsink.is_none(), "Aucun (air libre)").clicked() {
                    pick = Some(None);
                }
                for h in heatsinks() {
                    if ui.selectable_label(c.heatsink.as_deref() == Some(h.name), name(h)).on_hover_text(format!("{}\n{}", h.desc, h.source)).clicked() {
                        pick = Some(Some(h.name.to_string()));
                    }
                }
            });
            r.response.widget_info(|| egui::WidgetInfo::labeled(egui::Role::ComboBox, true, "Radiateur"));
            ui.end_row();
            if let Some(h) = pick.filter(|h| *h != c.heatsink) {
                c.heatsink = h;
                begin = true;
                changed = true;
            }
        }
        let Some(st) = stress else { return };
        if !c.rating.is_empty() {
            ui.label("P dissipée");
            ui.label(RichText::new(val(st.power(i).max(0.0), "W")).monospace());
            ui.end_row();
        }
        if let (Some(tj), Some(max)) = (st.tj(i), c.rating.tj_max) {
            ui.label("Tj");
            let color = if tj > max { col.error } else if tj > max - TJ_MARGIN { col.warning } else { col.ok };
            ui.horizontal(|ui| {
                ui.label(RichText::new(format!("{tj:.0} °C / {max:.0} °C")).monospace().color(color));
                ui.add(egui::ProgressBar::new((tj / max).clamp(0.0, 1.0) as f32).fill(color).desired_height(10.0));
            });
            ui.end_row();
        }
    });
    if c.rating.is_empty() {
        ui.label(RichText::new("Aucune limite : choisissez un calibre, un boîtier ou un modèle réel pour surveiller ce composant.").small().weak());
    }
    if let Some(st) = stress {
        for issue in st.issues().iter().filter(|x| x.comp == i) {
            ui.label(RichText::new(format!("{}  {}", crate::icons::ph::WARNING_OCTAGON, issue_text(issue))).color(col.error));
        }
    }
    (begin, changed)
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn alert_texts_are_french_with_values() {
        let t = |what, value, limit| issue_text(&StressIssue { comp: 0, what, value, limit });
        assert_eq!(t(StressKind::OverVoltage, 32.0, 25.0), "Surtension : 32 V > 25 V");
        assert_eq!(t(StressKind::OverPower, 0.4, 0.25), "Puissance dépassée : 400 mW > 250 mW");
        assert_eq!(t(StressKind::OverTemp, 243.4, 150.0), "Surchauffe : Tj 243 °C > 150 °C");
        assert_eq!(t(StressKind::OverCurrent, 1.25, 1.0), "Surintensité : 1,25 A > 1 A");
    }

    #[test]
    fn adopting_a_part_takes_its_rating_and_drops_an_unusable_heatsink() {
        let mut c = Component { kind: circuit::Kind::Resistor { ohms: 1.0 }, pos: (0, 0), rot: 0, label: String::new(), part: None, rating: circuit::rating::TO220, heatsink: Some("Fischer SK 104 50,8".into()) };
        adopt_part(&mut c);
        assert_eq!(c.rating, circuit::rating::TO220, "generic: the user's values stay");
        c.part = Some("LM7805".into());
        adopt_part(&mut c);
        assert_eq!(c.rating, part_rating("LM7805"));
        assert_eq!(c.heatsink.is_some(), c.rating.rth_jc.is_some());
    }
}
