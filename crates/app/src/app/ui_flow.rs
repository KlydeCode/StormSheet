//! End-to-end UI tests driven like a user (egui_kittest, no GPU): keyboard shortcuts, the library
//! window, mouse clicks on the canvas, Space to run, the inspector's readouts, undo/redo, save/open.
use super::app_tests::{comp, ex, open};
use super::*;
use circuit::Pos;
use egui_kittest::Harness;
use egui_kittest::kittest::Queryable;

fn harness(app: App) -> Harness<'static, App> {
    let mut h = Harness::builder().with_size(egui::vec2(1600.0, 900.0)).build_eframe(|_cc| app);
    h.run_steps(3);
    h
}

/// Screen position of grid point `g` on the canvas of the last frame.
fn at(h: &Harness<'_, App>, g: Pos) -> egui::Pos2 {
    let (o, s) = h.state().canvas;
    o + egui::vec2(g.0 as f32, g.1 as f32) * s
}

fn click(h: &mut Harness<'_, App>, g: Pos) {
    let p = at(h, g);
    h.hover_at(p);
    h.step();
    h.drag_at(p);
    h.step();
    h.drop_at(p);
    h.step();
    h.step();
}

fn key(h: &mut Harness<'_, App>, k: Key) {
    h.key_press(k);
    h.step();
    h.step();
}

/// Selection tool, nothing selected (Escape, then a click on empty canvas).
fn idle(h: &mut Harness<'_, App>) {
    key(h, Key::Escape);
    click(h, (-30, 20));
}

fn wire(h: &mut Harness<'_, App>, a: Pos, b: Pos) {
    key(h, Key::W);
    click(h, a);
    click(h, b);
    idle(h);
}

/// Steps frames until the simulated time passes `t` (bounded).
fn run_to(h: &mut Harness<'_, App>, t: f64) {
    for _ in 0..3000 {
        if h.state().sim.as_ref().is_some_and(|s| s.time() >= t) {
            return;
        }
        assert!(h.state().running, "stopped: {:?}", h.state().error);
        h.step();
    }
    panic!("t = {t} never reached");
}

/// Source + resistor + 1N4148 to ground, built with the keyboard, the library and the mouse.
fn build_diode_circuit(h: &mut Harness<'_, App>) {
    // Quick placement keeps the last rotation: the unrotated parts first.
    for g in [(0, 4), (8, 4)] {
        key(h, Key::G);
        click(h, g);
        idle(h);
    }
    key(h, Key::R);
    click(h, (4, -2));
    idle(h);
    // V: DC source, R while placing turns it (+ on top), click places it at (0, 0).
    key(h, Key::V);
    key(h, Key::R);
    click(h, (0, 0));
    idle(h);
    // A opens the library: search the reference, Enter picks it, R turns it (anode on top).
    key(h, Key::A);
    h.event(egui::Event::Text("1N4148".into()));
    h.step();
    h.step();
    key(h, Key::Enter);
    key(h, Key::R);
    click(h, (8, 0));
    idle(h);
    for (a, b) in [((0, 2), (0, 4)), ((0, -2), (2, -2)), ((6, -2), (8, -2)), ((8, 2), (8, 4))] {
        wire(h, a, b);
    }
}

#[test]
fn build_run_measure_undo_redo_save_open() {
    let mut h = harness(App::default());
    build_diode_circuit(&mut h);
    {
        let app = h.state();
        let c = &app.editor.circuit;
        let kinds: Vec<&str> = c.components.iter().map(|c| c.kind.name()).collect();
        assert_eq!(c.components.len(), 5, "{kinds:?}");
        assert_eq!(c.wires.len(), 4, "{:?}", c.wires);
        let d = c.components.iter().find(|c| matches!(c.kind, Kind::Diode { .. })).expect("no diode");
        assert_eq!(d.part.as_deref(), Some("1N4148"));
        assert!(app.erc.is_empty(), "{:?}", app.erc.iter().map(|i| &i.message_fr).collect::<Vec<_>>());
    }
    // Space runs; select the resistor by clicking it; the inspector shows its live voltage.
    key(&mut h, Key::Space);
    assert!(h.state().running, "{:?}", h.state().error);
    run_to(&mut h, 1e-3);
    let r = h.state().editor.circuit.components.iter().position(|c| matches!(c.kind, Kind::Resistor { .. })).unwrap();
    click(&mut h, (4, -2));
    assert_eq!(h.state().editor.selected, Some(r));
    let read = |h: &Harness<'_, App>| {
        let s = h.state().sim.as_ref().unwrap();
        s.pin_voltage(r, 0) - s.pin_voltage(r, 1)
    };
    let vs = match h.state().editor.circuit.components.iter().find_map(|c| if let Kind::VoltageSource { offset, .. } = c.kind { Some(offset) } else { None }) {
        Some(v) => v,
        None => panic!("no source"),
    };
    let vr = read(&h);
    assert!((0.55..0.8).contains(&(vs - vr)), "diode drop {} (source {vs} V, R {vr} V)", vs - vr);
    let shown = fmt_si(vr, "V");
    assert!(h.query_all_by_label(&shown).next().is_some(), "inspector does not show {shown}");

    // Undo removes the last wire (the diode is left hanging), the run goes on; redo restores it.
    let wires = h.state().editor.circuit.wires.len();
    h.key_press_modifiers(Modifiers::COMMAND, Key::Z);
    h.run_steps(3);
    assert_eq!(h.state().editor.circuit.wires.len(), wires - 1);
    assert!(h.state().running && h.state().erc_errors() == 0, "{:?}", h.state().error);
    assert!(read(&h).abs() < 1e-3, "no current without the diode's return: {} V", read(&h));
    h.key_press_modifiers(Modifiers::COMMAND, Key::Y);
    h.run_steps(3);
    assert_eq!(h.state().editor.circuit.wires.len(), wires);
    let t = h.state().sim.as_ref().unwrap().time();
    run_to(&mut h, t + 1e-4);
    assert!((read(&h) - vr).abs() < 1e-6, "after redo {} V, before {vr} V", read(&h));

    // Save as .storm, open it in a fresh app: same document, same reading.
    let dir = std::env::temp_dir().join(format!("stormsheet_ui_flow_{}", std::process::id()));
    std::fs::create_dir_all(&dir).unwrap();
    let path = dir.join("diode.storm");
    assert!(h.state_mut().save_to(&path), "{:?}", h.state().file_error);
    assert!(!h.state().dirty());
    let mut app = App::default();
    app.open_path(&path);
    assert!(app.file_error.is_none(), "{:?}", app.file_error);
    assert_eq!(app.editor.circuit, h.state().editor.circuit);
    let mut h2 = harness(app);
    key(&mut h2, Key::Space);
    run_to(&mut h2, 1e-3);
    let s = h2.state().sim.as_ref().unwrap();
    assert!((s.pin_voltage(r, 0) - s.pin_voltage(r, 1) - vr).abs() < 1e-6);
    std::fs::remove_dir_all(&dir).ok();
}

/// Change parameters while running, with the mouse: click both logic inputs of the H-bridge.
#[test]
fn click_inputs_while_running_reverses_the_motor() {
    let mut app = open(ex("Pont en H"));
    app.speed = 1.0;
    let (m, in1, in2) = (comp(&app, "M1"), comp(&app, "IN1"), comp(&app, "IN2"));
    let mut h = harness(app);
    key(&mut h, Key::Space);
    run_to(&mut h, 0.3);
    let fwd = h.state().sim.as_ref().unwrap().state(m);
    let (p1, p2) = (h.state().editor.circuit.components[in1].pos, h.state().editor.circuit.components[in2].pos);
    let revs = h.state().editor.params_rev;
    click(&mut h, p1);
    click(&mut h, p2);
    assert!(h.state().editor.params_rev >= revs + 2, "the clicks changed nothing");
    assert!(h.state().running);
    let t = h.state().sim.as_ref().unwrap().time();
    run_to(&mut h, t + 0.4);
    let rev = h.state().sim.as_ref().unwrap().state(m);
    assert!(fwd > 1000.0 && rev < -1000.0, "{fwd} then {rev} rad/s");
}

/// KiCad-style: drag a reference text with the mouse, it stays where dropped (stored on the part),
/// undo puts it back to its automatic place, redo moves it again, a double-click resets it.
#[test]
fn drag_reference_text_undo_redo_and_reset() {
    let mut app = App::default();
    let r = circuit::Component { kind: Kind::Resistor { ohms: 1e3 }, pos: (0, 0), rot: 0, label: "R1".into(), part: None, rating: Default::default(), ref_at: None, value_at: None };
    app.editor.load(circuit::Circuit { components: vec![r], ..Default::default() });
    // 60 frames per second: a double-click is two clicks within 0.3 s (the default step is 0.25 s).
    let mut h = Harness::builder().with_size(egui::vec2(1600.0, 900.0)).with_step_dt(1.0 / 60.0).build_eframe(|_cc| app);
    h.run_steps(3);
    let (o, s) = h.state().canvas;
    let pt = |x: f32, y: f32| o + egui::vec2(x, y) * s;
    // "R1" is drawn over the resistor (box at y -1, text just above it).
    h.hover_at(pt(0.0, -1.5));
    h.step();
    h.drag_at(pt(0.0, -1.5));
    h.step();
    for k in 1..=6 {
        h.hover_at(pt(0.5 * k as f32, -1.5 - 0.5 * k as f32));
        h.step();
    }
    h.drop_at(pt(3.0, -4.5));
    h.run_steps(3);
    let at = h.state().editor.circuit.components[0].ref_at.expect("the text did not move");
    assert!((at[0] - 3.0).abs() < 0.3 && (at[1] + 4.6).abs() < 0.3, "{at:?}");
    assert!(h.state().editor.circuit.components[0].pos == (0, 0), "the part itself stays");
    h.key_press_modifiers(Modifiers::COMMAND, Key::Z);
    h.run_steps(3);
    assert_eq!(h.state().editor.circuit.components[0].ref_at, None, "undo");
    h.key_press_modifiers(Modifiers::COMMAND, Key::Y);
    h.run_steps(3);
    assert_eq!(h.state().editor.circuit.components[0].ref_at, Some(at), "redo");
    // Double-click on the moved text: automatic again.
    let c = pt(at[0], at[1]);
    h.hover_at(c);
    h.step();
    for _ in 0..2 {
        h.drag_at(c);
        h.step();
        h.drop_at(c);
        h.step();
    }
    h.run_steps(2);
    assert_eq!(h.state().editor.selected, Some(0), "a click on the text selects its part");
    assert_eq!(h.state().editor.circuit.components[0].ref_at, None, "double-click reset");
}
