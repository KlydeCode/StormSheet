//! Offscreen screenshots of the real app (egui_kittest + wgpu), for agents and humans to LOOK
//! at the UI after a change. Run: `cargo test -p stormsheet shots -- --ignored --nocapture`
//! PNGs land in target/shots/. Add a case here for any new screen you build.
#![cfg(test)]

use crate::app::{App, EXAMPLES};
use circuit::{Circuit, Kind};
use egui_kittest::Harness;

/// Render `app` after `frames` frames (simulation advances while running) and save the PNG.
pub fn shoot(name: &str, app: App, size: (f32, f32), frames: usize) -> std::path::PathBuf {
    shoot_with(name, app, size, frames, |_| {})
}

/// Like `shoot`, with `act` run on the harness after the first frames (typing, clicks…).
pub fn shoot_with(name: &str, app: App, size: (f32, f32), frames: usize, act: impl FnOnce(&mut Harness<'_, App>)) -> std::path::PathBuf {
    let mut h = Harness::builder().with_size(egui::vec2(size.0, size.1)).build_eframe(|_cc| app);
    for _ in 0..3 {
        h.step();
    }
    act(&mut h);
    for _ in 0..frames {
        h.step();
    }
    let img = h.render().expect("wgpu render failed");
    let dir = std::path::Path::new(env!("CARGO_MANIFEST_DIR")).join("../../target/shots");
    std::fs::create_dir_all(&dir).unwrap();
    let path = dir.join(format!("{name}.png"));
    img.save(&path).unwrap();
    println!("screenshot: {}", path.display());
    path
}

pub fn with_example(i: usize) -> App {
    let mut app = App::default();
    app.editor.load(serde_json::from_str(EXAMPLES[i].1).unwrap());
    app.editor.set_view(None); // as Fichier > Exemples: fitted in the canvas
    app
}

#[test]
#[ignore]
fn shots() {
    shoot("empty", App::default(), (1600.0, 900.0), 3);
    // Every example running, dark and light.
    for i in 0..EXAMPLES.len() {
        for (tag, dark) in [("dark", true), ("light", false)] {
            let mut app = with_example(i).with_dark(dark);
            app.start();
            shoot(&format!("example_{i:02}_{tag}"), app, (1600.0, 900.0), 30);
        }
    }
    // Library window, generator inspector, light theme, both target sizes.
    for (tag, dark, size) in [("dark_1920", true, (1920.0, 1080.0)), ("light_1280", false, (1280.0, 720.0)), ("dark_1280", true, (1280.0, 720.0))] {
        let mut app = App::default().with_dark(dark);
        app.editor.request_library();
        shoot(&format!("library_{tag}"), app, size, 8);
        let mut app = with_example(1).with_dark(dark);
        let gen_idx = app.editor.circuit.components.iter().position(|c| matches!(c.kind, circuit::Kind::VoltageSource { .. })).unwrap();
        app.editor.select(gen_idx);
        app.start();
        shoot(&format!("inspector_generator_{tag}"), app, size, 30);
    }
    // Probe added from the inspector, shown in the docked "Oscilloscope" tab.
    let mut app = with_example(0);
    app.add_probe_for_shot("R1");
    app.start();
    shoot("probe_tab", app, (1600.0, 900.0), 30);
    let mut app = with_example(0).with_dark(false);
    app.add_probe_for_shot("R1");
    app.start();
    shoot("probe_tab_light", app, (1600.0, 900.0), 30);
}

/// Professional shell: right dock, preferences, dialogs, real-part library, SPICE import.
#[test]
#[ignore]
fn shots_shell() {
    use crate::app::PrefTab;
    for (tag, dark) in [("dark", true), ("light", false)] {
        // Scope docked on the right, inspector of the selected generator below.
        let mut app = with_example(1).with_dark(dark);
        let g = app.editor.circuit.components.iter().position(|c| matches!(c.kind, circuit::Kind::VoltageSource { .. })).unwrap();
        app.editor.select(g);
        app.start();
        shoot(&format!("shell_dock_{tag}"), app, (1600.0, 900.0), 40);
        for (t, n) in [(PrefTab::General, "general"), (PrefTab::Look, "look"), (PrefTab::Sim, "sim"), (PrefTab::Keys, "keys")] {
            let mut app = App::default().with_dark(dark);
            app.prefs_open = Some(t);
            shoot(&format!("shell_prefs_{n}_{tag}"), app, (1280.0, 800.0), 4);
        }
    }
    // New examples running.
    for i in 21..EXAMPLES.len() {
        let mut app = with_example(i);
        app.start();
        shoot(&format!("example_{i:02}_dark"), app, (1600.0, 900.0), 40);
    }
    // Inspector of a real part with its "Modèle" dropdown.
    let mut app = with_example(24).with_dark(false);
    app.editor.select(7);
    app.start();
    shoot("shell_inspector_real_part_light", app, (1600.0, 900.0), 30);
    // Dialogs: unsaved changes, recovery, file error, about.
    let mut app = with_example(0);
    app.mark_dirty_for_shot(true);
    shoot("shell_confirm", app, (1280.0, 800.0), 4);
    let mut app = App::default();
    app.recovery = crate::file::StormFile::parse(EXAMPLES[9].1).ok();
    shoot("shell_recovery", app, (1280.0, 800.0), 4);
    let mut app = App::default();
    app.file_error = Some("Impossible d'ouvrir « essai.storm » : le fichier n'est pas du JSON valide (EOF while parsing at line 3 column 1).".into());
    shoot("shell_file_error", app, (1280.0, 800.0), 4);
    let mut app = App::default();
    app.about_open = true;
    shoot("shell_about", app, (1280.0, 800.0), 4);
    // Library: search by reference, real-part preview with key values.
    for (q, n) in [("1N4007", "library_1n4007"), ("relais", "library_relais"), ("SIL", "library_connectors")] {
        let mut app = App::default();
        app.editor.request_library();
        shoot_with(n, app, (1600.0, 900.0), 6, |h| {
            h.step();
            h.event(egui::Event::Text(q.into()));
        });
    }
    // SPICE import report.
    let mut app = App::default();
    app.editor.import_text("modeles.lib", ".MODEL 1N4148X D(IS=4.352E-9 N=1.906 BV=110 IBV=0.0001 RS=0.6458 CJO=7.048E-13)
.model BC547X NPN(IS=2.39E-14 BF=294.3 VAF=63.2 BR=7.946 CJE=1.358E-11)
.SUBCKT LM358 1 2 3
.ENDS
.model SW1 SW(Ron=1)
", false);
    shoot("shell_import_report", app, (1280.0, 800.0), 4);
}

#[test]
#[ignore]
fn shots_round5() {
    round5_shots();
}

/// Composants tab, directional labels and rails in all rotations, their inspectors.
fn round5_shots() {
    use circuit::{Circuit, Component, Kind, LabelDir, Waveform};
    let rail = |wave, vpp, offset| Kind::Rail { wave, vpp, offset, freq: 1000.0, duty: 0.5, phase_deg: 0.0 };
    let comp = |kind, pos, rot| Component { kind, pos, rot, label: String::new(), part: None, rating: Default::default(), ref_at: None, value_at: None };
    // Labels: one row per direction, one column per rotation.
    let mut labels = Circuit::default();
    for (r, dir) in [LabelDir::Plain, LabelDir::Input, LabelDir::Output, LabelDir::Bidir].into_iter().enumerate() {
        for rot in 0..4u8 {
            labels.components.push(comp(Kind::NetLabel { name: "SIG".into(), dir }, (-18 + 11 * rot as i32, -12 + 8 * r as i32), rot));
        }
    }
    // Rails: one row per rotation, one column per type.
    let mut rails = Circuit::default();
    let kinds = [rail(Waveform::Dc, 0.0, 5.0), rail(Waveform::Dc, 0.0, -12.0), rail(Waveform::Sine, 10.0, 0.0), rail(Waveform::Square, 5.0, 2.5)];
    for rot in 0..4u8 {
        for (c, k) in kinds.iter().enumerate() {
            rails.components.push(comp(k.clone(), (-20 + 12 * c as i32, -12 + 9 * rot as i32), rot));
        }
    }
    for (tag, dark) in [("dark", true), ("light", false)] {
        for (name, c) in [("labels", &labels), ("rails", &rails)] {
            let mut app = App::default().with_dark(dark).without_bottom_panel();
            app.editor.load(c.clone());
            shoot(&format!("{name}_{tag}"), app, (1280.0, 800.0), 6);
        }
    }
    // Inspectors: label direction picker, signal rail generator panel, negative DC rail.
    for (name, c, idx) in [("inspector_label", &labels, 4usize), ("inspector_rail_signal", &rails, 2), ("inspector_rail_dc", &rails, 1)] {
        let mut app = App::default().without_bottom_panel();
        app.editor.load(c.clone());
        app.editor.select(idx);
        shoot(name, app, (1280.0, 800.0), 6);
    }
    // Composants tab: parts remembered while placing, one being placed again.
    let mut app = with_example(9);
    for k in [
        Kind::Resistor { ohms: 4700.0 },
        Kind::Capacitor { farads: 1e-7 },
        Kind::Led { vf: 2.0, color: 0xff2020 },
        rail(Waveform::Dc, 0.0, 5.0),
        rail(Waveform::Sine, 10.0, 0.0),
        Kind::NetLabel { name: "VCC5".into(), dir: LabelDir::Output },
        Kind::NetLabel { name: "VCC5".into(), dir: LabelDir::Input },
        Kind::Npn { beta: 100.0, is: 1e-14, br: 1.0, vaf: 0.0 },
        Kind::Ground,
    ] {
        app.editor.remember_part_for_shot(&k);
    }
    app.editor.start_place(Kind::Resistor { ohms: 4700.0 });
    shoot("parts_tab", app, (1280.0, 720.0), 6);
    let mut app = with_example(9).with_dark(false);
    app.editor.remember_part_for_shot(&Kind::Resistor { ohms: 4700.0 });
    app.editor.parts_open = true;
    shoot("parts_tab_light_1", app, (1280.0, 720.0), 6);
    shoot("parts_tab_empty", App::default(), (1280.0, 720.0), 4);
}

/// Frame time of `App::ui` (no GPU render) on running examples:
/// `cargo test --release -p stormsheet frame_time -- --ignored --nocapture`.
#[test]
#[ignore]
fn frame_time() {
    for i in [1, 7, 9, 20] {
        let mut app = with_example(i);
        app.add_probe_for_shot(&app.editor.circuit.components[1].label.clone());
        app.start();
        let mut h = Harness::builder().with_size(egui::vec2(1600.0, 900.0)).build_eframe(|_cc| app);
        for _ in 0..20 {
            h.step();
        }
        let (t0, n) = (std::time::Instant::now(), 300);
        for _ in 0..n {
            h.step();
        }
        println!("frame {:<55} {:.3} ms/frame", EXAMPLES[i].0, t0.elapsed().as_secs_f64() * 1e3 / n as f64);
    }
}

/// Inspector "Mesures" of multi-pin parts in running circuits, with "Valeurs sur les broches" on.
#[test]
#[ignore]
fn shots_pins() {
    use circuit::Kind;
    let cases: [(&str, usize, fn(&Kind) -> bool); 4] = [
        ("bjt", 11, |k| matches!(k, Kind::Npn { .. })),
        ("relay", 11, |k| matches!(k, Kind::Relay { .. })),
        ("transformer", 9, |k| matches!(k, Kind::Transformer { .. })),
        ("bridge", 9, |k| matches!(k, Kind::Bridge)),
    ];
    for (name, ex, is) in cases {
        for (tag, dark) in [("dark", true), ("light", false)] {
            let mut app = with_example(ex).with_dark(dark).without_bottom_panel();
            let idx = app.editor.circuit.components.iter().position(|c| is(&c.kind)).unwrap();
            app.editor.select(idx);
            app.overlay.opts.pin_values = true;
            app.start();
            shoot(&format!("pins_{name}_{tag}"), app, (1600.0, 900.0), 40);
        }
    }
}

/// Idle = no repaint: with nothing running, the UI must settle (egui then waits for input).
#[test]
fn idle_ui_settles() {
    for app in [App::default(), with_example(1), with_example(24)] {
        let mut h = Harness::builder().with_size(egui::vec2(1600.0, 900.0)).build_eframe(|_cc| app);
        let steps = h.try_run().unwrap_or_else(|e| panic!("UI never settles while idle: {e:?}"));
        assert!(steps < 10, "{steps} frames to settle");
    }
}

/// The real app, with a probe in the scope tab (moved from the scope crate's `scope_shots`).
#[test]
#[ignore]
fn shots_scope_in_app() {
    let mut app = with_example(0);
    app.add_probe_for_shot("R1");
    app.start();
    shoot("scope_in_app", app, (1600.0, 900.0), 30);
}

fn part(kind: Kind, pos: circuit::Pos, rot: u8) -> circuit::Component {
    circuit::Component { kind, pos, rot, label: String::new(), part: None, rating: Default::default(), ref_at: None, value_at: None }
}
fn rail(wave: circuit::Waveform, vpp: f64, offset: f64) -> Kind {
    Kind::Rail { wave, vpp, offset, freq: 1000.0, duty: 0.5, phase_deg: 0.0 }
}

/// (Moved from schematic::overlay.) Bridge rectifier and relay examples running, dark and light, plus energized relays of each
/// kind in all 4 rotations: target/shots/paths_*.png. Run with --ignored.
#[test]
#[ignore]
fn shots_paths() {
    use crate::shots::{shoot, with_example};
    for (name, ex) in [("bridge", 9), ("relay", 11)] {
        for (tag, dark) in [("dark", true), ("light", false)] {
            let mut app = with_example(ex).with_dark(dark).without_bottom_panel();
            app.start();
            shoot(&format!("paths_{name}_{tag}"), app, (1600.0, 900.0), 40);
        }
    }
    // One row per relay kind, one column per rotation; coils on a 12 V rail, COM on 5 V, contacts unloaded.
    let mut c = Circuit::default();
    let relays = [Kind::Relay { coil_ohms: 400.0, pull_in: 3.5 }, Kind::RelaySpdt { coil_ohms: 400.0, pull_in: 3.5 }, Kind::RelayDpdt { coil_ohms: 400.0, pull_in: 3.5, latching: false }];
    for (r, k) in relays.iter().enumerate() {
        for rot in 0..4u8 {
            let comp = part(k.clone(), (-24 + 14 * rot as i32, -14 + 14 * r as i32), rot);
            let pins = comp.pins();
            c.components.push(comp);
            for (pi, &pp) in pins.iter().enumerate() {
                let nk = match pi {
                    0 => rail(circuit::Waveform::Dc, 0.0, 12.0),
                    1 => Kind::Ground,
                    2 | 5 => rail(circuit::Waveform::Dc, 0.0, 5.0),
                    _ => continue,
                };
                c.components.push(part(nk, pp, 0));
            }
        }
    }
    for (tag, dark) in [("dark", true), ("light", false)] {
        let mut app = App::default().with_dark(dark).without_bottom_panel();
        app.editor.load(c.clone());
        app.start();
        shoot(&format!("paths_relays_{tag}"), app, (1600.0, 1000.0), 40);
    }
}

/// The validated-circuit examples (boost … Wien) running, dark: target/shots/example_NN_dark.png.
#[test]
#[ignore]
fn shots_validated_examples() {
    for i in 25..EXAMPLES.len() {
        let mut app = with_example(i);
        app.start();
        shoot(&format!("example_{i:02}_dark"), app, (1600.0, 900.0), 40);
    }
}
