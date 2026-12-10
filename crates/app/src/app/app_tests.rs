//! In-app tests: every example opened as the menu does (`Pending::Example`), run through the
//! app's own loop (`sync` + `advance` once per 60 Hz frame, as `ui` does) at the default speed and
//! faster, then measured from what the user sees: scope and probe traces, voltmeters, inspector rows.
use super::*;
use scope::Measures;

const FRAME: f64 = 1.0 / 60.0;
/// `Prefs::default().speed`, the speed a new user simulates at.
const DEFAULT: f64 = 1e-3;
const FAST: f64 = 1e-1;

pub(super) fn ex(prefix: &str) -> usize {
    EXAMPLES.iter().position(|e| e.0.starts_with(prefix)).unwrap_or_else(|| panic!("no example {prefix}"))
}

/// The example as Fichier > Exemples opens it.
pub(super) fn open(i: usize) -> App {
    let mut app = App::default();
    app.perform(Pending::Example(i));
    assert!(app.file_error.is_none(), "{}: {:?}", EXAMPLES[i].0, app.file_error);
    app
}

pub(super) fn comp(app: &App, label: &str) -> usize {
    app.editor.circuit.components.iter().position(|c| c.label == label).unwrap_or_else(|| panic!("no {label}"))
}

fn sim(app: &App) -> &Simulator {
    app.sim.as_ref().expect("no simulator")
}

/// Starts (if needed) and runs the app's loop frame by frame until the simulated time reaches
/// `t_end`. Any simulation error, stop or ERC block fails.
fn run_until(app: &mut App, t_end: f64) {
    if !app.running {
        app.sync();
        assert_eq!(app.erc_errors(), 0, "{:?}", app.erc);
        app.start();
    }
    for _ in 0..1_000_000 {
        app.sync();
        assert!(app.running && app.error.is_none(), "stopped at t = {:?}: {:?}", app.sim.as_ref().map(|s| s.time()), app.error);
        if sim(app).time() >= t_end - 1e-12 {
            return;
        }
        app.advance(FRAME);
    }
    panic!("never reached t = {t_end}");
}

/// Like the parameter editors of the inspector and the clicks on switches: change a part's value
/// in the document while it runs (`params_rev` makes `sync` call `update_params`).
fn set_kind(app: &mut App, label: &str, f: impl FnOnce(&mut Kind)) {
    let i = comp(app, label);
    f(&mut app.editor.circuit.components[i].kind);
    app.editor.params_rev += 1;
}

/// Scope `label` (or the probe tab when "sondes"), trace `k`, over the last `span` seconds.
fn measure(app: &App, label: &str, k: usize, span: f64) -> Measures {
    let v = if label == PROBES { &app.probe_view } else { &app.scopes[label].view };
    let t1 = v.last_time().expect("no samples");
    v.measures_between(k, t1 - span, t1).expect("no measures")
}

fn check_finite(app: &App, name: &str) {
    let s = sim(app);
    for (ci, c) in app.editor.circuit.components.iter().enumerate() {
        for pi in 0..c.pins().len() {
            assert!(s.pin_voltage(ci, pi).is_finite() && s.pin_current(ci, pi).is_finite(), "{name}: NaN at {} pin {pi}", c.label);
        }
    }
}

fn close(got: f64, want: f64, rel: f64) -> bool {
    (got - want).abs() <= rel * want.abs()
}

/// Every example, two seconds of use at the default speed and at 0.1 s/s: no ERC error, no
/// simulation error or stop, no NaN, no overstressed part, every scope and probe fed.
#[test]
fn every_example_runs_in_the_app_at_two_speeds() {
    for (i, (name, _)) in EXAMPLES.iter().enumerate() {
        for speed in [DEFAULT, FAST] {
            let mut app = open(i);
            app.speed = speed;
            if let Some(l) = app.editor.circuit.components.iter().find(|c| c.pins().len() == 2 && !c.label.is_empty()).map(|c| c.label.clone()) {
                app.add_probe(&l);
            }
            let t0 = Instant::now();
            run_until(&mut app, 2.0 * speed);
            check_finite(&app, name);
            app.refresh_stress();
            assert!(app.stress_issues.is_empty(), "{name} at {speed} s/s: {:?}", app.stress_issues.iter().map(|x| &x.message_fr).collect::<Vec<_>>());
            for (l, s) in &app.scopes {
                assert!(s.view.last_time().is_some_and(|t| t > 0.0), "{name}: scope {l} got no sample");
            }
            if !app.probes.is_empty() {
                assert!(app.probe_view.last_time().is_some(), "{name}: probes got no sample");
            }
            println!("{name:<60} {speed:>6} s/s: {:>7.1} ms", t0.elapsed().as_secs_f64() * 1e3);
        }
    }
}

/// Boost 5 V → 12 V and buck 12 V → 5 V: the voltmeter, probed, averaged over the last 5 ms once
/// the output LC has settled (the converters start from power-on).
#[test]
fn converters_reach_their_output_voltage() {
    for (name, t, want) in [("Convertisseur boost", 60e-3, 12.0), ("Convertisseur buck", 20e-3, 5.0)] {
        let mut app = open(ex(name));
        app.speed = FAST;
        app.add_probe("VM1");
        run_until(&mut app, t);
        let m = measure(&app, PROBES, 0, 5e-3);
        println!("{name}: Vout mean {:.3} V, ripple {:.3} V", m.vmean, m.vpp);
        // Ripple: mostly the I_L ramp through the electrolytic's ESR.
        assert!(close(m.vmean, want, 0.03) && m.vpp < 0.4, "{name}: {m:?}");
        // The voltmeter's instantaneous reading (overlay) agrees with the probe.
        let vm = comp(&app, "VM1");
        let v = sim(&app).pin_voltage(vm, 0) - sim(&app).pin_voltage(vm, 1);
        assert!((v - m.vmean).abs() < m.vpp + 0.01, "{name}: voltmeter {v}");
    }
}

/// H-bridge: the motor spins forward (IN1 low, IN2 high), then both inputs are clicked while it
/// runs and it spins backward at the same speed.
#[test]
fn h_bridge_reverses_the_motor() {
    let mut app = open(ex("Pont en H"));
    app.speed = FAST;
    let m = comp(&app, "M1");
    run_until(&mut app, 0.4);
    let fwd = sim(&app).state(m);
    set_kind(&mut app, "IN1", |k| if let Kind::LogicInput { high, .. } = k { *high = true });
    set_kind(&mut app, "IN2", |k| if let Kind::LogicInput { high, .. } = k { *high = false });
    run_until(&mut app, 0.9);
    let rev = sim(&app).state(m);
    println!("H-bridge: {fwd:.1} rad/s forward, {rev:.1} rad/s backward");
    assert!(fwd > 1000.0 && close(rev, -fwd, 0.01), "{fwd} {rev}");
}

/// NE555 astable (Ra 1 k, Rb 10 k, 10 nF, 12 V), as sim `timer555_drives_a_mosfet` derives it:
/// t_high = ln 2·(Ra + Rb)·C = 76.2 µs, t_low = (Rb + Ra∥10 Ω)·C·ln((2Vcc/3 − Vd)/(Vcc/3 − Vd)),
/// Vd = Vcc·10/(Ra + 10): 70.9 µs, so 6.80 kHz and the gate high 51.8 % of the period. Measured on
/// the scope at the default speed and 10 ms/s; the lamp's drain is low while the gate is high.
#[test]
fn pwm_555_frequency_and_duty_on_the_scope() {
    let (ra, rb, c, vcc) = (1e3, 1e4, 1e-8, 12.0);
    let vd = vcc * 10.0 / (ra + 10.0);
    let (th, tl) = (std::f64::consts::LN_2 * (ra + rb) * c, (rb + ra * 10.0 / (ra + 10.0)) * c * ((2.0 * vcc / 3.0 - vd) / (vcc / 3.0 - vd)).ln());
    let (f0, d0) = (1.0 / (th + tl), th / (th + tl));
    for speed in [DEFAULT, 1e-2] {
        let mut app = open(ex("NE555 en PWM"));
        app.speed = speed;
        run_until(&mut app, 8e-3);
        let (drain, gate) = (measure(&app, "OSC1", 0, 2e-3), measure(&app, "OSC1", 1, 2e-3));
        let (f, d) = (gate.freq.unwrap_or(0.0), gate.duty.unwrap_or(0.0));
        println!("555 at {speed} s/s: {f:.0} Hz, duty {d:.3}, drain duty {:?}", drain.duty);
        assert!(close(f, f0, 5e-3) && close(d, d0, 5e-3), "{speed}: {gate:?} vs {f0} Hz, duty {d0}");
        assert!(drain.duty.is_some_and(|x| (x - (1.0 - d)).abs() < 0.03) && drain.vmax > 11.5 && drain.vmin < 0.5, "{speed}: {drain:?}");
    }
}

/// LM317 with R1 = 1 kΩ (OUT–ADJ) and the pot's 10 kΩ track: Vout = 1.25·(1 + R2/R1) + 50 µA·R2,
/// R2 = (1 − pos)·10 kΩ. pos 0.7 → 5.15 V; turned to 0.4 while running → 9.05 V.
#[test]
fn lm317_follows_its_potentiometer() {
    let vout = |r2: f64| 1.25 * (1.0 + r2 / 1e3) + 50e-6 * r2;
    let mut app = open(ex("Alimentation réglable LM317"));
    let vm = comp(&app, "VM1");
    let read = |app: &App| sim(app).pin_voltage(vm, 0) - sim(app).pin_voltage(vm, 1);
    run_until(&mut app, 5e-3);
    let v1 = read(&app);
    set_kind(&mut app, "P1", |k| if let Kind::Potentiometer { pos, .. } = k { *pos = 0.4 });
    run_until(&mut app, 20e-3);
    let v2 = read(&app);
    println!("LM317: {v1:.4} V then {v2:.4} V");
    assert!(close(v1, vout(3e3), 2e-3) && close(v2, vout(6e3), 2e-3), "{v1} {v2}");
}

/// Op-amp stages: gain = peak-to-peak of CH1 (output) over CH2 (input) on the oscilloscope.
#[test]
fn amplifier_gains_on_the_scope() {
    // Sallen-Key at f0 (Q = 0.707): −3 dB. Common emitter: −RC/(RE + re) with re ≈ 10 Ω.
    for (name, want, tol) in [
        ("Ampli inverseur ×−10", 10.0, 0.02),
        ("Ampli non-inverseur ×11", 11.0, 0.02),
        ("Filtre Sallen-Key", 0.7071, 0.02),
        ("Ampli émetteur commun", 2200.0 / 480.0, 0.05),
        ("Push-pull classe AB", 0.985, 0.02),
    ] {
        for speed in [DEFAULT, FAST] {
            let mut app = open(ex(name));
            app.speed = speed;
            run_until(&mut app, if speed == DEFAULT { 10e-3 } else { 50e-3 });
            let (out, inp) = (measure(&app, "OSC1", 0, 3e-3), measure(&app, "OSC1", 1, 3e-3));
            let g = out.vpp / inp.vpp;
            println!("{name} at {speed} s/s: gain {g:.4} (out {:.3} Vpp, {:?} Hz)", out.vpp, out.freq);
            assert!(close(g, want, tol), "{name} at {speed}: gain {g}");
            assert!(out.freq.is_some_and(|f| close(f, inp.freq.unwrap(), 0.01)), "{name}: {:?} vs {:?}", out.freq, inp.freq);
        }
    }
}

/// Wien bridge: starts by itself from the operating point and oscillates at 1/(2πRC) = 1.59 kHz.
#[test]
fn wien_oscillator_frequency_on_the_scope() {
    for speed in [1e-2, FAST] {
        let mut app = open(ex("Oscillateur à pont de Wien"));
        app.speed = speed;
        run_until(&mut app, 60e-3);
        let m = measure(&app, "OSC1", 0, 5e-3);
        println!("Wien at {speed} s/s: {:?} Hz, {:.2} Vpp", m.freq, m.vpp);
        assert!(m.freq.is_some_and(|f| close(f, 1591.5, 0.05)) && m.vpp > 5.0, "{speed}: {m:?}");
    }
}

