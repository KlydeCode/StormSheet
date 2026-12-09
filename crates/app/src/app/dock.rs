use super::*;

impl App {
    pub(super) fn sim_bar(&mut self, ctx: &egui::Context, view: &crate::editor::CanvasView) {
        let col = palette(ctx);
        let pos = egui::pos2(view.rect.center().x, view.rect.top() + 10.0);
        egui::Area::new(egui::Id::unique("sim_bar")).order(egui::Order::Foreground).pivot(Align2::CENTER_TOP).fixed_pos(pos).show(ctx, |ui| {
            egui::Frame::window(ui.style()).corner_radius(14).inner_margin(egui::Margin::symmetric(12, 8)).show(ui, |ui| {
                ui.horizontal(|ui| {
                    let (icon, tip) = if self.running { (ph::PAUSE, "Pause (Espace)") } else { (ph::PLAY, "Lancer (Espace)") };
                    let fill = if self.running { col.warning } else { col.ok };
                    let b = egui::Button::new(RichText::new(icon).size(22.0).color(egui::Color32::BLACK)).fill(fill).min_size(vec2(44.0, 34.0)).corner_radius(10);
                    if ui.add(b).on_hover_text(tip).clicked() {
                        self.toggle_run();
                    }
                    if ui.add(egui::Button::new(RichText::new(ph::ARROW_COUNTER_CLOCKWISE).size(18.0)).min_size(vec2(34.0, 34.0))).on_hover_text("Réinitialiser (t = 0)").clicked() {
                        self.rebuild();
                    }
                    ui.separator();
                    let r = egui::ComboBox::from_id_salt("speed").width(86.0).selected_text(fmt_si(self.speed, "s/s")).show_ui(ui, |ui| {
                        for v in SPEEDS {
                            ui.selectable_value(&mut self.speed, v, fmt_si(v, "s/s"));
                        }
                    });
                    r.response.widget_info(|| egui::WidgetInfo::labeled(egui::Role::ComboBox, true, "Vitesse de simulation"));
                    ui.separator();
                    ui.label(RichText::new(format!("t = {}", fmt_si(self.sim.as_ref().map_or(0.0, |s| s.time()), "s"))).monospace());
                    ui.separator();
                    let (txt, c) = self.run_state(&col);
                    let r = ui.label(RichText::new(format!("{}  {txt}", ph::CIRCLE)).color(c).strong());
                    if let Some(e) = &self.error {
                        r.on_hover_text(e);
                    }
                });
            });
        });
        let Some(msg) = self.error.clone() else { return };
        let target = self.erc.iter().find(|i| i.severity == Severity::Error).and_then(|i| i.component);
        let mut jump = None;
        egui::Area::new(egui::Id::unique("sim_error")).order(egui::Order::Foreground).pivot(Align2::CENTER_TOP).fixed_pos(pos + vec2(0.0, 64.0)).show(ctx, |ui| {
            egui::Frame::new().fill(col.error.gamma_multiply(0.25)).stroke(egui::Stroke::new(1.0, col.error)).corner_radius(8).inner_margin(egui::Margin::symmetric(12, 8)).show(ui, |ui| {
                ui.set_max_width((view.rect.width() - 40.0).clamp(200.0, 620.0));
                ui.horizontal_wrapped(|ui| {
                    ui.label(RichText::new(ph::WARNING_OCTAGON).color(col.error));
                    ui.label(RichText::new(&msg).color(col.text));
                    if let Some(i) = target {
                        if ui.button("Voir le problème").clicked() {
                            jump = Some(i);
                        }
                    }
                });
            });
        });
        if let Some(i) = jump {
            self.editor.select(i);
        }
    }

    pub(super) fn run_state(&self, col: &theme::Palette) -> (&'static str, egui::Color32) {
        match (&self.error, &self.sim, self.running) {
            (Some(_), ..) => ("Erreur", col.error),
            (None, Some(_), true) => ("En cours", col.ok),
            (None, Some(_), false) => ("Pause", col.warning),
            _ => ("Arrêté", col.value_text),
        }
    }

    // ---- right dock: scopes on top, inspector below -----------------------------------

    pub(super) fn probes_view(&mut self, ui: &mut egui::Ui) {
        let mut remove = None;
        ui.horizontal_wrapped(|ui| {
            for (n, p) in self.probes.iter().enumerate() {
                if ui.small_button(format!("{}  {}", ph::X, p.name())).on_hover_text("Retirer cette courbe").clicked() {
                    remove = Some(n);
                }
            }
        });
        if let Some(n) = remove {
            self.probes.remove(n);
            self.sync_probe_traces();
        }
        if !self.probes.is_empty() {
            egui::ScrollArea::both().auto_shrink([false, false]).show(ui, |ui| self.probe_view.ui(ui));
        }
    }

    pub(super) fn scope_area(&mut self, ui: &mut egui::Ui) {
        let col = palette(ui.ctx());
        let mut names: Vec<String> = self.scopes.keys().cloned().collect();
        names.sort();
        ui.horizontal(|ui| {
            ui.label(RichText::new(ph::PULSE).color(col.accent));
            for n in &names {
                let slot = self.scopes.get_mut(n).unwrap();
                let t = if slot.docked { scope_title(n).to_string() } else { format!("{}  {}", scope_title(n), ph::ARROW_SQUARE_OUT) };
                let r = ui.selectable_label(self.scope_sel == *n, t);
                if r.clicked() {
                    self.scope_sel = n.clone();
                    slot.open |= !slot.docked;
                }
                if !slot.docked {
                    r.on_hover_text("Détaché dans une fenêtre");
                }
            }
            if !self.probes.is_empty() && ui.selectable_label(self.scope_sel == PROBES, format!("Sondes ({})", self.probes.len())).clicked() {
                self.scope_sel = PROBES.into();
            }
            ui.with_layout(egui::Layout::right_to_left(egui::Align::Center), |ui| {
                if ui.small_button(ph::CARET_DOUBLE_RIGHT).on_hover_text("Replier le panneau (Ctrl+J)").clicked() {
                    self.prefs.dock_open = false;
                }
                if let Some(slot) = self.scopes.get_mut(&self.scope_sel).filter(|s| s.docked) {
                    if ui.small_button(format!("{}  Détacher", ph::ARROW_SQUARE_OUT)).on_hover_text("Afficher cet oscilloscope dans une fenêtre flottante").clicked() {
                        slot.docked = false;
                        slot.open = true;
                    }
                }
            });
        });
        ui.separator();
        let sel = self.scope_sel.clone();
        match self.scopes.get_mut(&sel) {
            _ if sel == PROBES => self.probes_view(ui),
            Some(slot) if slot.docked => {
                egui::ScrollArea::both().id_salt("dock_scope_view").auto_shrink([false, false]).show(ui, |ui| slot.view.ui(ui));
            }
            Some(slot) => {
                ui.add_space(12.0);
                ui.vertical_centered(|ui| {
                    ui.label(RichText::new(format!("{} est affiché dans une fenêtre.", scope_title(&sel))).weak());
                    if ui.button(format!("{}  Ancrer ici", ph::ARROW_LINE_RIGHT)).clicked() {
                        slot.docked = true;
                        slot.open = false;
                    }
                });
            }
            None => {}
        }
    }

    pub(super) fn dock(&mut self, ui: &mut egui::Ui) {
        let col = palette(ui.ctx());
        if !self.scopes.is_empty() || !self.probes.is_empty() {
            let max = (ui.available_height() - 160.0).max(160.0);
            let r = egui::Panel::top("dock_scope").resizable(true).default_size(self.prefs.dock_scope_h.min(max)).size_range(140.0..=max).show(ui, |ui| self.scope_area(ui));
            let h = r.response.rect.height();
            if (h - self.prefs.dock_scope_h).abs() > 1.0 && !ui.input(|i| i.pointer.any_down()) {
                self.prefs.dock_scope_h = h;
                self.prefs_dirty = true;
            }
        }
        if self.editor.has_selection() {
            let (sim, running, hist, probed) = (&self.sim, self.running, &self.hist, &self.probes);
            let mut want_probe = None;
            ui.add_space(4.0);
            self.editor.inspector(ui, &mut |ui, i, comp| live_panel(ui, i, comp, sim.as_ref(), running, hist, probed, &mut want_probe));
            if let Some(l) = want_probe {
                self.add_probe(&l);
            }
        } else {
            ui.add_space(24.0);
            ui.vertical_centered(|ui| {
                ui.label(RichText::new(ph::CURSOR_CLICK).size(30.0).color(col.value_text));
                ui.label(RichText::new("Aucune sélection").strong());
                ui.label(RichText::new("Cliquez sur un composant pour régler ses valeurs, choisir son modèle réel et suivre ses mesures en direct.").small().weak());
            });
            if self.scopes.is_empty() && self.probes.is_empty() {
                ui.with_layout(egui::Layout::bottom_up(egui::Align::Max), |ui| {
                    if ui.small_button(ph::CARET_DOUBLE_RIGHT).on_hover_text("Replier le panneau (Ctrl+J)").clicked() {
                        self.prefs.dock_open = false;
                    }
                });
            }
        }
    }

    pub(super) fn erc_panel(&mut self, ui: &mut egui::Ui) {
        let col = palette(ui.ctx());
        let mut pick = None;
        ui.horizontal(|ui| {
            let t = if self.stress_issues.is_empty() { format!("Règles électriques ({})", self.erc.len()) } else { format!("Règles électriques ({}) · Contraintes ({})", self.erc.len(), self.stress_issues.len()) };
            ui.label(RichText::new(format!("{}  {t}", ph::WARNING)).strong());
            ui.with_layout(egui::Layout::right_to_left(egui::Align::Center), |ui| {
                if ui.small_button(ph::X).on_hover_text("Masquer (Affichage > Panneau Règles électriques)").clicked() {
                    self.bottom_on = false;
                }
            });
        });
        ui.separator();
        egui::ScrollArea::vertical().auto_shrink([false, false]).show(ui, |ui| {
            for i in self.erc.iter().chain(&self.stress_issues) {
                let (icon, c) = if i.severity == Severity::Error { (ph::WARNING_OCTAGON, col.error) } else { (ph::WARNING, col.warning) };
                if ui.link(RichText::new(format!("{icon} {}", i.message_fr)).color(c)).clicked() {
                    pick = i.component;
                }
            }
        });
        if let Some(i) = pick {
            self.editor.select(i);
        }
    }

    pub(super) fn status_bar(&mut self, ui: &mut egui::Ui) {
        let col = palette(ui.ctx());
        let ctx = ui.ctx().clone();
        ui.horizontal(|ui| {
            let (sel, msg) = self.editor.status_line();
            let zoom = self.editor.view().map_or(100.0, |v| v.zoom / 20.0 * 100.0);
            ui.label(RichText::new(format!("{}  {zoom:.0} %", ph::MAGNIFYING_GLASS))).on_hover_text("Zoom du schéma (molette)");
            ui.separator();
            ui.label(RichText::new(self.cursor.map_or("x –  y –".to_string(), |(x, y)| format!("x {x}  y {y}"))).monospace()).on_hover_text("Position du curseur, en pas de grille");
            ui.separator();
            let (txt, c) = self.run_state(&col);
            ui.label(RichText::new(format!("{}  {txt}", ph::CIRCLE)).color(c));
            ui.label(RichText::new(format!("t = {}  ·  {}", fmt_si(self.sim.as_ref().map_or(0.0, |s| s.time()), "s"), fmt_si(self.speed, "s/s"))).monospace());
            ui.separator();
            let se = self.stress_issues.iter().filter(|i| i.severity == Severity::Error).count();
            let (e, w) = (self.erc_errors() + se, self.erc.len() + self.stress_issues.len() - self.erc_errors() - se);
            if ui.add(egui::Label::new(RichText::new(format!("{}  {e} erreur(s), {w} avert.", ph::WARNING)).color(if e > 0 { col.error } else if w > 0 { col.warning } else { col.ok })).sense(egui::Sense::click())).on_hover_text("Règles électriques : cliquer pour afficher le panneau").clicked() {
                self.bottom_on = true;
            }
            ui.separator();
            ui.label(sel);
            if let Some((m, err)) = msg {
                ui.separator();
                ui.add(egui::Label::new(RichText::new(m).color(if err { col.error } else { col.value_text })).truncate());
            }
            ui.with_layout(egui::Layout::right_to_left(egui::Align::Center), |ui| {
                let (g, tip) = if self.prefs.dark { (ph::SUN, "Passer au thème clair") } else { (ph::MOON, "Passer au thème sombre") };
                if ui.small_button(g).on_hover_text(tip).clicked() {
                    self.set_theme(&ctx, !self.prefs.dark);
                }
                if ui.small_button(ph::GEAR).on_hover_text("Préférences (Ctrl+,)").clicked() {
                    self.prefs_open = Some(PrefTab::General);
                }
            });
        });
    }
}

/// Live measures of the selected component: instantaneous values, last-second statistics, state.
#[allow(clippy::too_many_arguments)]
pub(super) fn live_panel(ui: &mut egui::Ui, i: usize, comp: &circuit::Component, sim: Option<&Simulator>, running: bool, hist: &VecDeque<(f64, f64, f64)>, probed: &[Probe], want_probe: &mut Option<String>) {
    let col = palette(ui.ctx());
    egui::Frame::group(ui.style()).fill(col.card).corner_radius(8).inner_margin(egui::Margin::same(10)).show(ui, |ui| {
        ui.set_width(ui.available_width());
        ui.label(RichText::new("Mesures").heading());
        let has = probed.iter().any(|p| p.label == comp.label);
        let ok = !comp.label.is_empty() && !matches!(comp.kind, Kind::Ground | Kind::Oscilloscope | Kind::NetLabel { .. });
        let b = ui.add_enabled(ok && !has, egui::Button::new(format!("{}  Afficher dans l'oscilloscope", ph::CHART_LINE)));
        if b.clicked() {
            *want_probe = Some(comp.label.clone());
        }
        b.on_hover_text(if has { "Déjà affiché dans l'onglet Sondes du panneau de droite" } else if ok { "Ajoute V(…) et I(…) de ce composant à l'onglet Sondes du panneau de droite" } else { "Donnez d'abord une référence au composant" });
        ui.add_space(4.0);
        let Some(sim) = sim else {
            ui.label(RichText::new("Lancez la simulation pour voir les mesures.").weak());
            return;
        };
        let n = comp.pins().len();
        if n == 2 {
            let (v, cur) = (sim.pin_voltage(i, 0) - sim.pin_voltage(i, 1), sim.pin_current(i, 0));
            ui.columns(3, |c| {
                for (ui, (l, t, k)) in c.iter_mut().zip([("Tension", fmt_si(v, "V"), col.accent), ("Courant", fmt_si(cur, "A"), col.warning), ("Puissance", fmt_si(v * cur, "W"), col.text)]) {
                    ui.vertical(|ui| {
                        ui.label(RichText::new(l).small().weak());
                        ui.label(RichText::new(t).size(17.0).strong().monospace().color(k));
                    });
                }
            });
            ui.add_space(4.0);
        }
        let (v, cur): (Vec<f64>, Vec<f64>) = (0..n).map(|p| (sim.pin_voltage(i, p), sim.pin_current(i, p))).unzip();
        egui::Grid::new("live_pins").num_columns(3).striped(true).spacing([12.0, 4.0]).show(ui, |ui| {
            for h in ["Broche".to_string(), "V / masse".into(), format!("I ({} entre, {} sort)", ph::ARROW_DOWN, ph::ARROW_UP)] {
                ui.label(RichText::new(h).small().weak());
            }
            ui.end_row();
            for (p, name) in pin_names(&comp.kind).into_iter().enumerate() {
                ui.label(name);
                ui.monospace(fmt_si(v[p], "V"));
                ui.monospace(amps_in(cur[p]));
                ui.end_row();
            }
        });
        let mut rows = derived(&comp.kind, &v, &cur, sim.state(i));
        if n != 2 {
            // Σ V·I over the pins: power delivered to the part (implicit supplies return at 0 V).
            rows.push(("Puissance dissipée", fmt_si(v.iter().zip(&cur).map(|(v, i)| v * i).sum(), "W")));
        }
        if !rows.is_empty() {
            ui.add_space(4.0);
            egui::Grid::new("live_derived").num_columns(2).spacing([12.0, 4.0]).show(ui, |ui| {
                for (l, t) in rows {
                    ui.label(RichText::new(l).weak());
                    ui.label(RichText::new(t).monospace().strong());
                    ui.end_row();
                }
            });
        }
        if let Some(t) = state_text(&comp.kind, sim.state(i)) {
            ui.add_space(4.0);
            ui.label(RichText::new(t).strong().color(col.accent));
        }
        if hist.len() > 1 {
            let (vl, il) = if n == 2 { ("V", "I") } else { ("V(1−2)", "I(1)") };
            ui.add_space(6.0);
            ui.label(RichText::new(format!("Sur la dernière seconde{}", if running { "" } else { " (pause)" })).small().weak());
            egui::Grid::new("live_stats").num_columns(4).spacing([12.0, 4.0]).show(ui, |ui| {
                for h in ["", "Crête", "Moyenne", "Efficace"] {
                    ui.label(RichText::new(h).weak());
                }
                ui.end_row();
                for (name, unit, pick) in [(vl, "V", 1usize), (il, "A", 2)] {
                    let x = |s: &(f64, f64, f64)| if pick == 1 { s.1 } else { s.2 };
                    // shortcut: plain sample average (samples are ~uniform in time); upgrade to time-weighted if steps vary a lot.
                    let len = hist.len() as f64;
                    let peak = hist.iter().map(|s| x(s).abs()).fold(0.0, f64::max);
                    let mean = hist.iter().map(x).sum::<f64>() / len;
                    let rms = (hist.iter().map(|s| x(s) * x(s)).sum::<f64>() / len).sqrt();
                    ui.label(name);
                    for v in [peak, mean, rms] {
                        ui.monospace(fmt_si(v, unit));
                    }
                    ui.end_row();
                }
            });
            sparklines(ui, hist, &col);
        }
    });
}

/// Quantities that mean something for this kind, from the pin voltages `v` (to ground), the currents
/// `i` into the pins and `Simulator::state`. Pin order is `Kind::pin_offsets`.
pub(super) fn derived(k: &Kind, v: &[f64], i: &[f64], state: f64) -> Vec<(&'static str, String)> {
    let d = |a: usize, b: usize| v[a] - v[b];
    let vv = |x: f64| fmt_si(x, "V");
    let aa = |x: f64| fmt_si(x, "A");
    // Ratio of two currents, "—" when the denominator is noise.
    let ratio = |a: f64, b: f64| if b.abs() < 1e-12 { "—".to_string() } else { format!("{:.1}", a / b) };
    let on = state > 0.5;
    match *k {
        Kind::Npn { .. } | Kind::Pnp { .. } => vec![("Vbe", vv(d(1, 2))), ("Vce", vv(d(0, 2))), ("Ic", aa(i[0])), ("Ib", aa(i[1])), ("β effectif (Ic/Ib)", ratio(i[0], i[1]))],
        Kind::NMos { .. } | Kind::PMos { .. } | Kind::NJfet { .. } | Kind::PJfet { .. } => vec![("Vgs", vv(d(1, 2))), ("Vds", vv(d(0, 2))), ("Id", aa(i[0])), ("Ig", aa(i[1]))],
        Kind::Igbt { .. } => vec![("Vge", vv(d(1, 2))), ("Vce", vv(d(0, 2))), ("Ic", aa(i[0]))],
        Kind::Transformer { .. } => vec![
            ("V primaire (P1+ − P1−)", vv(d(0, 1))),
            ("I primaire (entre par P1+)", aa(i[0])),
            ("V secondaire (P2+ − P2−)", vv(d(2, 3))),
            ("I secondaire (sort par P2+)", aa(-i[2])),
            ("P primaire", fmt_si(d(0, 1) * i[0], "W")),
            ("P secondaire (fournie)", fmt_si(-d(2, 3) * i[2], "W")),
        ],
        Kind::Relay { .. } | Kind::RelaySpdt { .. } => vec![
            ("V bobine", vv(d(0, 1))),
            ("I bobine", aa(i[0])),
            ("Contact", if matches!(k, Kind::Relay { .. }) { if on { "COM-NO fermé" } else { "COM-NO ouvert" } } else if on { "COM-NO" } else { "COM-NC" }.into()),
            ("I contact (entre par COM)", aa(i[2])),
        ],
        Kind::Bridge => vec![("V AC (AC1 − AC2)", vv(d(0, 1))), ("I AC (entre par AC1)", aa(i[0])), ("V DC (+ − −)", vv(d(2, 3))), ("I DC (sort par +)", aa(-i[2]))],
        Kind::Regulator { .. } => vec![("V entrée (IN − GND)", vv(d(0, 1))), ("I entrée", aa(i[0])), ("V sortie (OUT − GND)", vv(d(2, 1))), ("I sortie", aa(-i[2])), ("Chute IN − OUT", vv(d(0, 2)))],
        Kind::DcMotor { k: km, .. } => vec![("Vitesse", format!("{state:.1} rad/s")), ("Courant", aa(i[0])), ("FCEM (k·ω)", vv(km * state)), ("Couple moteur (k·I)", fmt_si(km * i[0], "N·m"))],
        Kind::Thyristor { .. } | Kind::Triac { .. } => vec![("V principale", vv(d(0, 1))), ("I principal", aa(i[0])), ("I gâchette", aa(i[2]))],
        Kind::OpAmp { .. } | Kind::Comparator { .. } => vec![("V différentielle (in+ − in−)", vv(d(0, 1))), ("V sortie", vv(v[2])), ("I sortie", aa(-i[2]))],
        Kind::OpAmp5 { .. } => vec![("V différentielle (in+ − in−)", vv(d(0, 1))), ("V sortie", vv(v[2])), ("I sortie", aa(-i[2])), ("Alimentation (V+ − V−)", vv(d(3, 4)))],
        Kind::Optocoupler { .. } => vec![("V LED", vv(d(0, 1))), ("I LED", aa(i[0])), ("Vce", vv(d(2, 3))), ("Ic", aa(i[2])), ("CTR effectif (Ic/I LED)", ratio(i[2], i[0]))],
        Kind::Timer555 => vec![("VCC − GND", vv(d(7, 0))), ("V sortie", vv(d(2, 0))), ("I sortie", aa(-i[2])), ("V seuil (THR)", vv(d(5, 0))), ("V déclenchement (TRIG)", vv(d(1, 0)))],
        Kind::Potentiometer { .. } => vec![("V A − B", vv(d(0, 1))), ("V curseur − B", vv(d(2, 1))), ("I curseur", aa(i[2]))],
        Kind::SwitchSpdt { to_b } => vec![("Position", if to_b { "COM-B" } else { "COM-A" }.into()), ("I COM", aa(i[0]))],
        Kind::SymSupply { .. } => vec![("+V − 0", vv(d(0, 1))), ("0 − (−V)", vv(d(1, 2))), ("I sortie +V", aa(-i[0])), ("I sortie −V", aa(-i[2]))],
        _ => vec![],
    }
}

/// V (accent) and I (warning) over the history window, each scaled to its own range.
pub(super) fn sparklines(ui: &mut egui::Ui, hist: &VecDeque<(f64, f64, f64)>, col: &theme::Palette) {
    let (r, p) = ui.allocate_painter(vec2(ui.available_width(), 56.0), egui::Sense::hover());
    p.rect(r.rect, 4.0, col.canvas_bg, egui::Stroke::new(1.0, col.border), egui::StrokeKind::Inside);
    let inner = r.rect.shrink(4.0);
    let (t0, t1) = (hist.front().unwrap().0, hist.back().unwrap().0);
    for (pick, c) in [(1usize, col.accent), (2, col.warning)] {
        let x = |s: &(f64, f64, f64)| if pick == 1 { s.1 } else { s.2 };
        let (lo, hi) = hist.iter().map(x).fold((f64::MAX, f64::MIN), |(a, b), v| (a.min(v), b.max(v)));
        let span = (hi - lo).max(1e-12);
        let pts: Vec<egui::Pos2> = hist.iter().map(|s| egui::pos2(inner.left() + inner.width() * ((s.0 - t0) / (t1 - t0).max(1e-12)) as f32, inner.bottom() - inner.height() * ((x(s) - lo) / span) as f32)).collect();
        p.add(egui::Shape::line(pts, egui::Stroke::new(1.4, c)));
    }
}
