use super::*;

impl App {
    pub(super) fn shortcuts(&mut self, ctx: &egui::Context) {
        let (cmd, cmd_shift) = (Modifiers::COMMAND, Modifiers::COMMAND | Modifiers::SHIFT);
        let [save_as, save, new, open, prefs, quit, dock] = ctx.input_mut(|i| {
            [
                i.consume_key(cmd_shift, Key::S),
                i.consume_key(cmd, Key::S),
                i.consume_key(cmd, Key::N),
                i.consume_key(cmd, Key::O),
                i.consume_key(cmd, Key::Comma),
                i.consume_key(cmd, Key::Q),
                i.consume_key(cmd, Key::J),
            ]
        });
        if save_as || save {
            self.save(save_as);
        }
        if new {
            self.request(Pending::New);
        }
        if open {
            self.request(Pending::Open(None));
        }
        if prefs {
            self.prefs_open = Some(self.prefs_open.unwrap_or(PrefTab::General));
        }
        if quit {
            self.request(Pending::Quit);
        }
        if dock {
            self.prefs.dock_open = !self.prefs.dock_open;
        }
    }

    pub(super) fn menu_bar(&mut self, ui: &mut egui::Ui) {
        let ctx = ui.ctx().clone();
        let item = |ui: &mut egui::Ui, text: String, keys: &str| {
            let r = ui.add(egui::Button::new(text).shortcut_text(keys));
            if r.clicked() {
                ui.close();
            }
            r.clicked()
        };
        egui::MenuBar::new().ui(ui, |ui| {
            ui.menu_button("Fichier", |ui| {
                if item(ui, format!("{}  Nouveau", ph::FILE_PLUS), "Ctrl+N") {
                    self.request(Pending::New);
                }
                if item(ui, format!("{}  Ouvrir…", ph::FOLDER_OPEN), "Ctrl+O") {
                    self.request(Pending::Open(None));
                }
                ui.menu_button(format!("{}  Fichiers récents", ph::CLOCK_COUNTER_CLOCKWISE), |ui| {
                    if self.prefs.recent.is_empty() {
                        ui.label(RichText::new("Aucun fichier récent").weak());
                    }
                    for p in self.prefs.recent.clone() {
                        if ui.button(file_name(&p)).on_hover_text(p.display().to_string()).clicked() {
                            ui.close();
                            if p.exists() {
                                self.request(Pending::Open(Some(p)));
                            } else {
                                self.prefs.recent.retain(|x| *x != p);
                                self.prefs_dirty = true;
                                self.file_error = Some(format!("Le fichier « {} » n'existe plus ; il a été retiré de la liste.", p.display()));
                            }
                        }
                    }
                    if !self.prefs.recent.is_empty() {
                        ui.separator();
                        if ui.button("Effacer la liste").clicked() {
                            self.prefs.recent.clear();
                            self.prefs_dirty = true;
                            ui.close();
                        }
                    }
                });
                ui.menu_button(format!("{}  Exemples", ph::LIGHTBULB), |ui| {
                    for (i, (name, _)) in EXAMPLES.iter().enumerate() {
                        if ui.button(*name).clicked() {
                            self.request(Pending::Example(i));
                            ui.close();
                        }
                    }
                });
                ui.separator();
                if item(ui, format!("{}  Enregistrer", ph::FLOPPY_DISK), "Ctrl+S") {
                    self.save(false);
                }
                if item(ui, "      Enregistrer sous…".into(), "Ctrl+Maj+S") {
                    self.save(true);
                }
                ui.separator();
                if item(ui, format!("{}  Importer des modèles SPICE…", ph::FILE_ARROW_DOWN), "") {
                    self.editor.import_spice();
                }
                ui.separator();
                if item(ui, format!("{}  Préférences…", ph::GEAR), "Ctrl+,") {
                    self.prefs_open = Some(PrefTab::General);
                }
                ui.separator();
                if item(ui, format!("{}  Quitter", ph::SIGN_OUT), "Ctrl+Q") {
                    self.request(Pending::Quit);
                }
            });
            ui.menu_button("Édition", |ui| self.editor.menu_edit(ui));
            ui.menu_button("Affichage", |ui| {
                if ui.radio(self.prefs.dark, "Thème sombre").clicked() {
                    self.set_theme(&ctx, true);
                }
                if ui.radio(!self.prefs.dark, "Thème clair").clicked() {
                    self.set_theme(&ctx, false);
                }
                ui.separator();
                ui.checkbox(&mut self.overlay.opts.dots, "Animation du courant");
                ui.checkbox(&mut self.overlay.opts.colors, "Couleurs de tension");
                ui.checkbox(&mut self.overlay.opts.pin_values, "Valeurs sur les broches").on_hover_text("Écrit la tension et le courant à côté de chaque broche du composant sélectionné");
                ui.separator();
                if item(ui, format!("{}  Bibliothèque…", ph::BOOKS), "Ctrl+L") {
                    self.editor.request_library();
                }
                let dock = if self.prefs.dock_open { "Replier le panneau de droite" } else { "Afficher le panneau de droite" };
                if item(ui, format!("{}  {dock}", ph::SIDEBAR_SIMPLE), "Ctrl+J") {
                    self.prefs.dock_open = !self.prefs.dock_open;
                }
                ui.checkbox(&mut self.bottom_on, "Panneau Règles électriques");
                ui.checkbox(&mut self.editor.parts_open, "Onglet Composants (P)");
                ui.separator();
                let z = ctx.zoom_factor();
                if item(ui, format!("{}  Agrandir l'interface", ph::MAGNIFYING_GLASS_PLUS), "Ctrl+=") {
                    self.set_ui_scale(&ctx, z + 0.1);
                }
                if item(ui, format!("{}  Réduire l'interface", ph::MAGNIFYING_GLASS_MINUS), "Ctrl+-") {
                    self.set_ui_scale(&ctx, z - 0.1);
                }
                if item(ui, "      Taille normale".into(), "Ctrl+0") {
                    self.set_ui_scale(&ctx, 1.0);
                }
            });
            ui.menu_button("Simulation", |ui| {
                if ui.add_enabled(!self.running, egui::Button::new(format!("{}  Lancer", ph::PLAY)).shortcut_text("Espace")).clicked() {
                    self.start();
                    ui.close();
                }
                if ui.add_enabled(self.running, egui::Button::new(format!("{}  Pause", ph::PAUSE)).shortcut_text("Espace")).clicked() {
                    self.running = false;
                    ui.close();
                }
                if item(ui, format!("{}  Réinitialiser (t = 0)", ph::ARROW_COUNTER_CLOCKWISE), "") {
                    self.rebuild();
                }
                ui.menu_button(format!("{}  Démarrage", ph::POWER), |ui| {
                    let modes = [
                        (Start::OperatingPoint, "Point de fonctionnement", "Condensateurs chargés, amplis polarisés dès t = 0 (comme SPICE)"),
                        (Start::PowerOn, "Mise sous tension", "Tout part de zéro à t = 0 : charge des condensateurs, démarrage des moteurs et relais"),
                    ];
                    for (mode, name, tip) in modes {
                        if ui.radio(self.editor.circuit.start == mode, name).on_hover_text(format!("{tip}. Pris en compte à la réinitialisation ; enregistré avec le document.")).clicked() && self.editor.circuit.start != mode {
                            self.editor.circuit.start = mode;
                            self.editor.params_rev += 1; // a document change, applied by « Réinitialiser »
                        }
                    }
                });
                ui.separator();
                ui.menu_button(format!("{}  Vitesse", ph::GAUGE), |ui| {
                    for v in SPEEDS {
                        ui.radio_value(&mut self.speed, v, fmt_si(v, "s/s"));
                    }
                });
                if item(ui, format!("{}  Réglages de simulation…", ph::SLIDERS), "") {
                    self.prefs_open = Some(PrefTab::Sim);
                }
            });
            ui.menu_button("Aide", |ui| {
                if item(ui, format!("{}  Raccourcis clavier", ph::KEYBOARD), "") {
                    self.help_open = true;
                }
                if item(ui, format!("{}  À propos de StormSheet", ph::INFO), "") {
                    self.about_open = true;
                }
            });
        });
    }

    pub(super) fn set_ui_scale(&mut self, ctx: &egui::Context, z: f32) {
        self.prefs.ui_scale = (z * 10.0).round().clamp(7.0, 20.0) / 10.0;
        ctx.set_zoom_factor(self.prefs.ui_scale);
        self.prefs_dirty = true;
    }

    pub(super) fn shortcut_grid(ui: &mut egui::Ui) {
        egui::Grid::new("keys").num_columns(2).striped(true).spacing([24.0, 6.0]).show(ui, |ui| {
            for (k, d) in SHORTCUTS {
                ui.label(RichText::new(k).monospace().strong());
                ui.label(d);
                ui.end_row();
            }
        });
    }

    pub(super) fn help_window(&mut self, ctx: &egui::Context) {
        egui::Window::new(format!("{}  Raccourcis clavier", ph::KEYBOARD)).open(&mut self.help_open).collapsible(false).resizable(false).show(ctx, Self::shortcut_grid);
    }

    pub(super) fn about_window(&mut self, ctx: &egui::Context) {
        let col = palette(ctx);
        egui::Window::new("À propos de StormSheet").open(&mut self.about_open).collapsible(false).resizable(false).anchor(Align2::CENTER_CENTER, egui::Vec2::ZERO).show(ctx, |ui| {
            ui.set_width(380.0);
            ui.vertical_centered(|ui| {
                ui.label(RichText::new(ph::LIGHTNING).size(40.0).color(col.accent));
                ui.label(RichText::new("StormSheet").size(24.0).strong());
                ui.label(RichText::new(format!("Version {}", env!("CARGO_PKG_VERSION"))).color(col.value_text));
                ui.add_space(6.0);
                ui.label("Simulateur de circuits électroniques en temps réel : schéma, simulation transitoire, oscilloscopes et contrôle des règles électriques.");
                ui.add_space(6.0);
                ui.label(RichText::new(format!("{} types de composants · {} références réelles · import de modèles SPICE", Kind::catalog().len(), library::parts().len())).small().weak());
                ui.label(RichText::new("Interface egui / eframe · icônes Phosphor").small().weak());
            });
        });
    }

    // ---- preferences -----------------------------------------------------------------

    pub(super) fn prefs_window(&mut self, ctx: &egui::Context) {
        let Some(mut tab) = self.prefs_open else { return };
        let before = self.prefs.clone();
        let mut open = true;
        egui::Window::new(format!("{}  Préférences", ph::GEAR)).id(egui::Id::unique("prefs")).open(&mut open).collapsible(false).resizable(false).default_width(560.0).anchor(Align2::CENTER_CENTER, egui::Vec2::ZERO).show(ctx, |ui| {
            ui.horizontal(|ui| {
                for (t, name, icon) in [(PrefTab::General, "Général", ph::GEAR_SIX), (PrefTab::Look, "Apparence", ph::PALETTE), (PrefTab::Sim, "Simulation", ph::PULSE), (PrefTab::Keys, "Raccourcis", ph::KEYBOARD)] {
                    if ui.selectable_label(tab == t, format!("{icon}  {name}")).clicked() {
                        tab = t;
                    }
                }
            });
            ui.separator();
            ui.set_min_height(280.0);
            let row = |ui: &mut egui::Ui, label: &str| {
                ui.label(label);
            };
            match tab {
                PrefTab::General => {
                    egui::Grid::new("pref_general").num_columns(2).spacing([24.0, 10.0]).show(ui, |ui| {
                        row(ui, "Langue");
                        ui.add_enabled(false, egui::Button::new("Français"));
                        ui.end_row();
                        row(ui, "Sauvegarde automatique");
                        let r = egui::ComboBox::from_id_salt("autosave").selected_text(if self.prefs.autosave_secs == 0 { "Désactivée".to_string() } else { format!("toutes les {} s", self.prefs.autosave_secs) }).show_ui(ui, |ui| {
                            for s in [0, 30, 60, 120, 300] {
                                ui.selectable_value(&mut self.prefs.autosave_secs, s, if s == 0 { "Désactivée".to_string() } else { format!("toutes les {s} s") });
                            }
                        });
                        r.response.widget_info(|| egui::WidgetInfo::labeled(egui::Role::ComboBox, true, "Sauvegarde automatique"));
                        ui.end_row();
                        row(ui, "Fichiers récents");
                        let n = self.prefs.recent_max;
                        ui.add(egui::Slider::new(&mut self.prefs.recent_max, 1..=20).show_value(false).text(format!("{n} fichiers")));
                        ui.end_row();
                    });
                    ui.add_space(8.0);
                    ui.label(RichText::new("La sauvegarde automatique protège le travail non enregistré (fichier autosave.storm dans le dossier StormSheet de %APPDATA%) ; il est proposé à la récupération au démarrage suivant après une fermeture imprévue.").small().weak());
                }
                PrefTab::Look => {
                    egui::Grid::new("pref_look").num_columns(2).spacing([24.0, 10.0]).show(ui, |ui| {
                        row(ui, "Thème");
                        ui.horizontal(|ui| {
                            if ui.selectable_label(self.prefs.dark, format!("{}  Sombre", ph::MOON)).clicked() {
                                self.set_theme(ctx, true);
                            }
                            if ui.selectable_label(!self.prefs.dark, format!("{}  Clair", ph::SUN)).clicked() {
                                self.set_theme(ctx, false);
                            }
                        });
                        ui.end_row();
                        row(ui, "Taille de l'interface");
                        let mut z = self.prefs.ui_scale * 100.0;
                        let shown = z;
                        if ui.add(egui::Slider::new(&mut z, 70.0..=200.0).step_by(10.0).show_value(false).text(format!("{shown:.0} %"))).changed() {
                            self.set_ui_scale(ctx, z / 100.0);
                        }
                        ui.end_row();
                        row(ui, "Épaisseur des fils");
                        let ww = self.prefs.wire_width;
                        ui.add(egui::Slider::new(&mut self.prefs.wire_width, 0.5..=3.0).step_by(0.25).show_value(false).text(format!("{ww:.2} ×")));
                        ui.end_row();
                        row(ui, "Grille du schéma");
                        ui.checkbox(&mut self.prefs.grid, "Afficher les points de grille");
                        ui.end_row();
                        row(ui, "Courant");
                        if ui.checkbox(&mut self.prefs.current_view, "Animation du courant et couleurs de tension").changed() {
                            self.overlay.opts.dots = self.prefs.current_view;
                            self.overlay.opts.colors = self.prefs.current_view;
                        }
                        ui.end_row();
                    });
                }
                PrefTab::Sim => {
                    egui::Grid::new("pref_sim").num_columns(2).spacing([24.0, 10.0]).show(ui, |ui| {
                        row(ui, "Vitesse par défaut");
                        let r = egui::ComboBox::from_id_salt("pref_speed").selected_text(fmt_si(self.prefs.speed, "s/s")).show_ui(ui, |ui| {
                            for v in SPEEDS {
                                ui.selectable_value(&mut self.prefs.speed, v, fmt_si(v, "s/s"));
                            }
                        });
                        r.response.widget_info(|| egui::WidgetInfo::labeled(egui::Role::ComboBox, true, "Vitesse par défaut"));
                        ui.end_row();
                        row(ui, "Pas maximal");
                        let name = |v: f64| if v == 0.0 { "Automatique".to_string() } else { fmt_si(v, "s") };
                        let r = egui::ComboBox::from_id_salt("pref_step").selected_text(name(self.prefs.max_step)).show_ui(ui, |ui| {
                            for v in MAX_STEPS {
                                ui.selectable_value(&mut self.prefs.max_step, v, name(v));
                            }
                        });
                        r.response.widget_info(|| egui::WidgetInfo::labeled(egui::Role::ComboBox, true, "Pas maximal"));
                        ui.end_row();
                        row(ui, "Précision");
                        ui.horizontal(|ui| {
                            for (p, n, tip) in [(Precision::Rapide, "Rapide", "Tolérance relative 0,1 % : plus fluide sur les gros schémas"), (Precision::Normal, "Normale", "Tolérance relative 0,01 % (par défaut)"), (Precision::Precis, "Précise", "Tolérance relative 0,001 % : plus lent")] {
                                ui.selectable_value(&mut self.prefs.precision, p, n).on_hover_text(tip);
                            }
                        });
                        ui.end_row();
                    });
                    ui.add_space(8.0);
                    ui.label(RichText::new("La vitesse par défaut s'applique aux nouveaux schémas (la barre de simulation la change pour le schéma ouvert). Le pas maximal limite la durée simulée entre deux échantillons des oscilloscopes. La précision s'applique à la prochaine réinitialisation de la simulation.").small().weak());
                }
                PrefTab::Keys => {
                    egui::ScrollArea::vertical().max_height(360.0).show(ui, Self::shortcut_grid);
                }
            }
        });
        self.prefs_open = open.then_some(tab);
        if self.prefs != before {
            self.prefs.recent.truncate(self.prefs.recent_max);
            self.prefs_dirty = true;
        }
    }

    // ---- dialogs ---------------------------------------------------------------------

    pub(super) fn dialogs(&mut self, ctx: &egui::Context) {
        let col = palette(ctx);
        if let Some(p) = self.pending.clone() {
            let name = self.path.as_deref().map_or("Sans titre".to_string(), file_name);
            let mut choice = None;
            let m = egui::Modal::new(egui::Id::unique("confirm")).show(ctx, |ui| {
                ui.set_width(420.0);
                ui.horizontal(|ui| {
                    ui.label(RichText::new(ph::WARNING).size(28.0).color(col.warning));
                    ui.vertical(|ui| {
                        ui.label(RichText::new(format!("Enregistrer les modifications de « {name} » ?")).strong().size(16.0));
                        ui.label("Sinon, les modifications depuis le dernier enregistrement seront perdues.");
                    });
                });
                ui.add_space(10.0);
                ui.with_layout(egui::Layout::right_to_left(egui::Align::Center), |ui| {
                    if ui.add(egui::Button::new(RichText::new("Enregistrer").strong()).fill(col.accent.gamma_multiply(0.5))).clicked() {
                        choice = Some(0);
                    }
                    if ui.button("Ne pas enregistrer").clicked() {
                        choice = Some(1);
                    }
                    if ui.button("Annuler").clicked() {
                        choice = Some(2);
                    }
                });
            });
            match choice {
                Some(0) => {
                    if self.save(false) {
                        self.perform(p);
                    }
                }
                Some(1) => self.perform(p),
                Some(_) => self.pending = None,
                None if m.should_close() => self.pending = None,
                None => {}
            }
        }
        if let Some(f) = &self.recovery {
            let n = f.circuit.components.len();
            let mut choice = None;
            egui::Modal::new(egui::Id::unique("recovery")).show(ctx, |ui| {
                ui.set_width(440.0);
                ui.horizontal(|ui| {
                    ui.label(RichText::new(ph::LIFEBUOY).size(28.0).color(col.accent));
                    ui.vertical(|ui| {
                        ui.label(RichText::new("Récupérer le travail non enregistré ?").strong().size(16.0));
                        ui.label(format!("StormSheet n'a pas été fermé normalement. Une sauvegarde automatique du schéma ({n} composant(s)) est disponible."));
                    });
                });
                ui.add_space(10.0);
                ui.with_layout(egui::Layout::right_to_left(egui::Align::Center), |ui| {
                    if ui.add(egui::Button::new(RichText::new("Récupérer").strong()).fill(col.accent.gamma_multiply(0.5))).clicked() {
                        choice = Some(true);
                    }
                    if ui.button("Ignorer").clicked() {
                        choice = Some(false);
                    }
                });
            });
            match choice {
                Some(true) => {
                    let f = self.recovery.take().unwrap();
                    self.apply_doc(f);
                    self.path = None;
                    self.saved = (u64::MAX, u64::MAX); // recovered = not saved anywhere
                    self.editor.set_status("Schéma récupéré depuis la sauvegarde automatique : enregistrez-le (Ctrl+S).", false);
                }
                Some(false) => {
                    self.recovery = None;
                    self.remove_autosave();
                }
                None => {}
            }
        }
        if let Some(msg) = self.file_error.clone() {
            let m = egui::Modal::new(egui::Id::unique("file_error")).show(ctx, |ui| {
                ui.set_width(420.0);
                ui.horizontal(|ui| {
                    ui.label(RichText::new(ph::WARNING_OCTAGON).size(28.0).color(col.error));
                    ui.add(egui::Label::new(msg).wrap());
                });
                ui.add_space(8.0);
                ui.with_layout(egui::Layout::right_to_left(egui::Align::Center), |ui| ui.button("OK").clicked()).inner
            });
            if m.inner || m.should_close() {
                self.file_error = None;
            }
        }
    }

}
