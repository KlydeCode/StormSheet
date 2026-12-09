use super::*;

impl App {
    /// Fresh simulator at t = 0 (scopes cleared). Stops the run on failure.
    pub(super) fn rebuild(&mut self) {
        self.scopes.values_mut().for_each(|s| s.view.clear());
        self.probe_view.clear();
        self.hist.clear();
        self.sim = None;
        self.editor.stress = None;
        if self.erc_errors() > 0 {
            let first = self.erc.iter().find(|i| i.severity == Severity::Error).map(|i| i.message_fr.clone()).unwrap_or_default();
            self.error = Some(format!("Simulation bloquée : {} erreur(s) électrique(s) — {first}", self.erc_errors()));
            self.running = false;
            return;
        }
        match Simulator::new(&self.editor.circuit) {
            Ok(mut s) => {
                s.set_reltol(self.prefs.precision.reltol());
                self.editor.stress = Some(Stress::new(&self.editor.circuit));
                self.sim = Some(s);
                self.error = None;
            }
            Err(e) => {
                self.error = Some(sim_msg(e));
                self.running = false;
            }
        }
    }

    #[cfg(test)]
    pub(crate) fn add_probe_for_shot(&mut self, label: &str) {
        self.add_probe(label);
    }

    #[cfg(test)]
    pub(crate) fn with_dark(mut self, dark: bool) -> Self {
        self.prefs.dark = dark;
        self
    }

    #[cfg(test)]
    pub(crate) fn without_bottom_panel(mut self) -> Self {
        self.bottom_on = false;
        self
    }

    #[cfg(test)]
    pub(crate) fn mark_dirty_for_shot(&mut self, pending: bool) {
        self.saved = (u64::MAX, u64::MAX);
        if pending {
            self.pending = Some(Pending::New);
        }
    }

    pub(crate) fn start(&mut self) {
        if self.sim.is_none() {
            self.rebuild();
        }
        self.running = self.sim.is_some();
    }

    pub(super) fn toggle_run(&mut self) {
        if self.running {
            self.running = false;
        } else {
            self.start();
        }
    }

    /// React to editor changes: topology -> new simulator, parameters -> `update_params`.
    pub(super) fn sync(&mut self) {
        let now = (self.editor.topology_rev, self.editor.params_rev);
        if self.seen == Some(now) {
            return;
        }
        let topo = self.seen.is_none_or(|s| s.0 != now.0);
        self.seen = Some(now);
        self.erc = erc::check(&self.editor.circuit);
        if topo {
            if self.running {
                self.rebuild();
            } else {
                self.sim = None;
                self.editor.stress = None;
            }
        } else if let Some(s) = &mut self.sim {
            s.update_params(&self.editor.circuit);
        }
        // One scope per oscilloscope label; keep the state of those that remain.
        let labels: Vec<&str> = self.editor.circuit.components.iter().filter(|c| c.kind == Kind::Oscilloscope).map(|c| c.label.as_str()).collect();
        self.scopes.retain(|k, _| labels.contains(&k.as_str()));
        for l in labels {
            self.scopes.entry(l.to_string()).or_insert_with(|| ScopeSlot { view: ScopeView::default(), docked: true, open: false });
        }
        let before = self.probes.len();
        let comps = &self.editor.circuit.components;
        self.probes.retain(|p| comps.iter().any(|c| c.label == p.label));
        if self.probes.len() != before {
            self.sync_probe_traces();
        }
        if !(self.scope_sel == PROBES && !self.probes.is_empty()) && !self.scopes.contains_key(&self.scope_sel) {
            self.scope_sel = self.scopes.keys().min().cloned().unwrap_or_else(|| if self.probes.is_empty() { String::new() } else { PROBES.into() });
        }
    }

    pub(super) fn sync_probe_traces(&mut self) {
        self.probe_view.set_traces(self.probes.iter().map(|p| Trace { name: p.name(), unit: if p.current { "A" } else { "V" } }).collect());
        self.probe_view.clear();
    }

    /// Adds V (and I) of the component labelled `label` to the "Sondes" tab of the dock.
    pub(super) fn add_probe(&mut self, label: &str) {
        for current in [false, true] {
            let p = Probe { label: label.to_string(), current };
            if !self.probes.contains(&p) {
                self.probes.push(p);
            }
        }
        self.sync_probe_traces();
        self.scope_sel = PROBES.into();
        self.prefs.dock_open = true;
    }

    pub(super) fn advance(&mut self, real_dt: f64) {
        let Some(sim) = self.sim.as_mut().filter(|_| self.running) else { return };
        // shortcut: below 1 s/s the stress filters run in real time; AC power averages then follow the waveform at slow speeds.
        let stress_k = 1.0 / self.speed.min(1.0);
        let comps = &self.editor.circuit.components;
        let budget = self.speed * real_dt;
        let fmax = comps.iter().filter_map(|c| match c.kind {
            Kind::VoltageSource { wave, freq, .. } | Kind::Rail { wave, freq, .. } if wave != Waveform::Dc => Some(freq),
            _ => None,
        });
        let fmax = fmax.fold(0.0, f64::max);
        // Chunk = one sim substep (50 per source period) so scopes see every sample; bounded count per frame.
        let chunk = if fmax > 0.0 { (1.0 / (50.0 * fmax)).max(budget / 2000.0) } else { budget / 100.0 };
        // "Pas max" preference: no chunk longer than it (step() substeps inside a chunk as needed).
        let chunk = if self.prefs.max_step > 0.0 { chunk.min(self.prefs.max_step) } else { chunk };
        let scopes: Vec<(&String, usize)> = comps.iter().enumerate().filter(|(_, c)| c.kind == Kind::Oscilloscope).map(|(i, c)| (&c.label, i)).collect();
        let probe_idx: Vec<Option<(usize, bool)>> = self.probes.iter().map(|p| comps.iter().position(|c| c.label == p.label).map(|i| (i, p.current))).collect();
        let mut probe_vals = vec![0.0; probe_idx.len()];
        let sel = self.editor.selected.filter(|&i| i < comps.len());
        if sel != self.hist_sel {
            self.hist.clear();
            self.hist_sel = sel;
        }
        let (t0, mut left) = (Instant::now(), budget);
        while left > 1e-15 && t0.elapsed() < CPU_BUDGET {
            let h = chunk.min(left);
            if let Err(e) = sim.step(h) {
                self.error = Some(sim_msg(e));
                self.running = false;
                return;
            }
            left -= h;
            if let Some(st) = &mut self.editor.stress {
                st.update(sim, &self.editor.circuit, h * stress_k);
            }
            if let Some(i) = sel {
                let t = sim.time();
                self.hist.push_back((t, sim.pin_voltage(i, 0) - sim.pin_voltage(i, 1), sim.pin_current(i, 0)));
                while self.hist.front().is_some_and(|f| t - f.0 > HIST_SPAN) {
                    self.hist.pop_front();
                }
            }
            if !probe_idx.is_empty() {
                for (v, p) in probe_vals.iter_mut().zip(&probe_idx) {
                    *v = match *p {
                        Some((i, false)) => sim.pin_voltage(i, 0) - sim.pin_voltage(i, 1),
                        Some((i, true)) => sim.pin_current(i, 0),
                        None => 0.0,
                    };
                }
                self.probe_view.push_multi(sim.time(), &probe_vals);
            }
            for &(label, i) in &scopes {
                let com = sim.pin_voltage(i, 2);
                if let Some(s) = self.scopes.get_mut(label) {
                    s.view.push(sim.time(), sim.pin_voltage(i, 0) - com, sim.pin_voltage(i, 1) - com);
                }
            }
        }
    }

    /// Overstress (errors) of the last step, for the bottom list.
    pub(super) fn refresh_stress(&mut self) {
        self.stress_issues.clear();
        let Some(st) = &self.editor.stress else { return };
        let comps = &self.editor.circuit.components;
        let name = |i: usize| comps.get(i).map_or(String::new(), |c| if c.label.is_empty() { c.kind.name().to_string() } else { c.label.clone() });
        let issues = st.issues();
        for x in &issues {
            self.stress_issues.push(ErcIssue { severity: Severity::Error, message_fr: format!("{} : {}", name(x.comp), crate::editor::issue_text(x)), component: Some(x.comp) });
        }
    }

}
