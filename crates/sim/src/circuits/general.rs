//! Whole-circuit tests of the engine: pin currents, floating islands, contact arcs over many
//! random circuits, every library part in a jig, speed.

use crate::testutil::*;

fn mixed() -> Circuit {
    let sine = Kind::VoltageSource { wave: Waveform::Sine, vpp: 10.0, offset: 0.0, freq: 1000.0, duty: 0.5, phase_deg: 0.0 };
    ckt(&[
        (sine, &["vs", "0"]),
        (dc(10.0), &["vcc", "0"]),
        (res(1e3), &["vs", "a"]),
        (Kind::Diode { is: 1e-14, n: 1.0, rs: 0.0, bv: 0.0 }, &["a", "b"]),
        (Kind::Capacitor { farads: 1e-7 }, &["b", "0"]),
        (res(1e4), &["b", "0"]),
        (Kind::Inductor { henries: 1e-2 }, &["a", "l"]),
        (res(500.0), &["l", "0"]),
        (res(1e5), &["a", "base"]),
        (res(1e3), &["vcc", "col"]),
        (Kind::Npn { beta: 100.0, is: 1e-14, br: 1.0, vaf: 0.0 }, &["col", "base", "0"]),
        (res(1e5), &["vcc", "gate"]),
        (res(1e5), &["gate", "0"]),
        (res(1e3), &["vcc", "dr"]),
        (Kind::NMos { vth: 2.0, k: 0.02, lambda: 0.0 }, &["dr", "gate", "0"]),
        (Kind::Transformer { lp: 0.1, ratio: 0.5 }, &["vs", "0", "s", "0"]),
        (res(200.0), &["s", "0"]),
        (Kind::Potentiometer { ohms: 1e4, pos: 0.3 }, &["vcc", "0", "w"]),
        (res(1e3), &["w", "0"]),
        (Kind::Ground, &["0"]),
    ])
}

#[test]
fn pin_currents_sum_to_zero() {
    let c = mixed();
    let mut s = Simulator::new(&c).unwrap();
    for _ in 0..300 {
        s.step(5e-6).unwrap();
        for (i, comp) in c.components.iter().enumerate() {
            let sum: f64 = (0..comp.kind.pin_offsets().len()).map(|p| s.pin_current(i, p)).sum();
            assert!(sum.abs() < 1e-9, "comp {i} {:?} sum {sum}", comp.kind);
        }
    }
}

#[test]
fn floating_loop_without_ground_simulates() {
    // V1 − is the implicit reference: 5 V across 1 kΩ gives 5 mA.
    let c = ckt(&[(dc(5.0), &["a", "b"]), (res(1e3), &["a", "b"])]);
    let s = Simulator::new(&c).unwrap();
    assert!((s.pin_voltage(1, 0) - 5.0).abs() < 1e-6);
    assert!((s.pin_current(1, 0) - 5e-3).abs() < 1e-8);
}

#[test]
fn speed_1000_steps() {
    let c = mixed();
    assert!(c.components.len() >= 20);
    let mut s = Simulator::new(&c).unwrap();
    let t = std::time::Instant::now();
    for _ in 0..1000 {
        s.step(5e-6).unwrap();
    }
    let ms = t.elapsed().as_millis();
    let limit = if cfg!(debug_assertions) { 2000 } else { 100 };
    assert!(ms < limit, "{ms} ms");
}

#[test]
fn state_is_zero_for_plain_parts() {
    let s = Simulator::new(&mixed()).unwrap();
    assert!((0..20).all(|i| s.state(i) == 0.0));
    assert_eq!(s.state(999), 0.0);
}

/// The new parts share one circuit by stacking independent sub-circuits far apart.
fn stacked(parts: &[Circuit]) -> Circuit {
    let mut all = Circuit::default();
    for (n, c) in parts.iter().enumerate() {
        let dy = 4000 * n as i32;
        for k in &c.components {
            let mut k = k.clone();
            k.pos.1 += dy;
            all.components.push(k);
        }
        for w in &c.wires {
            all.wires.push(Wire { a: (w.a.0, w.a.1 + dy), b: (w.b.0, w.b.1 + dy) });
        }
    }
    all
}

#[test]
fn speed_1000_steps_new_parts() {
    let regc = ckt(&[(dc(12.0), &["i", "0"]), (Kind::Regulator { vout: 5.0, dropout: 2.0, iq: 1e-3 }, &["i", "0", "o"]), (res(100.0), &["o", "0"]), (Kind::Ground, &["0"])]);
    let motor = ckt(&[(dc(12.0), &["a", "0"]), (Kind::DcMotor { ohms: 2.0, henries: 1e-3, k: 0.01, inertia: 1e-6, load: 0.0 }, &["a", "0"]), (Kind::Ground, &["0"])]);
    let rly = ckt(&[(dc(5.0), &["c", "0"]), (dc(12.0), &["s", "0"]), (Kind::Relay { coil_ohms: 400.0, pull_in: 3.5 }, &["c", "0", "s", "l"]), (res(1e3), &["l", "0"]), (Kind::Ground, &["0"])]);
    let c = stacked(&[bridge_rc(), astable(), regc, motor, rly]);
    assert!(c.components.len() >= 20, "{}", c.components.len());
    let mut s = Simulator::new(&c).unwrap();
    let t = std::time::Instant::now();
    for _ in 0..1000 {
        s.step(1e-6).unwrap();
    }
    let ms = t.elapsed().as_millis();
    let limit = if cfg!(debug_assertions) { 2000 } else { 100 };
    assert!(ms < limit, "{ms} ms");
}

/// 200 components: sine source, 66 stages of series R and shunt C (+ shunt diode when `diodes`), ground.
fn ladder(diodes: bool) -> Circuit {
    let sine = Kind::VoltageSource { wave: Waveform::Sine, vpp: 2.0, offset: 0.0, freq: 1000.0, duty: 0.5, phase_deg: 0.0 };
    let names: Vec<String> = (0..=66).map(|i| format!("n{i}")).collect();
    let mut parts: Vec<(Kind, Vec<&str>)> = vec![(sine, vec!["n0", "0"]), (Kind::Ground, vec!["0"])];
    for i in 0..66 {
        parts.push((res(100.0), vec![&names[i], &names[i + 1]]));
        parts.push((Kind::Capacitor { farads: 1e-7 }, vec![&names[i + 1], "0"]));
        parts.push(if diodes { (Kind::Diode { is: 1e-14, n: 1.0, rs: 0.0, bv: 0.0 }, vec![&names[i + 1], "0"]) } else { (res(1e4), vec![&names[i + 1], "0"]) });
    }
    let parts: Vec<(Kind, &[&str])> = parts.iter().map(|(k, n)| (k.clone(), n.as_slice())).collect();
    ckt(&parts)
}

/// Sim throughput: `cargo test --release -p stormsheet-sim bench -- --ignored --nocapture`.
#[test]
#[ignore]
fn bench_steps_per_second() {
    let dir = concat!(env!("CARGO_MANIFEST_DIR"), "/../../examples");
    let mut cases: Vec<(String, Circuit)> = std::fs::read_dir(dir)
        .unwrap()
        .map(|e| e.unwrap().path())
        .filter(|p| p.extension().is_some_and(|x| x == "json"))
        .map(|p| (p.file_stem().unwrap().to_string_lossy().into_owned(), serde_json::from_str(&std::fs::read_to_string(&p).unwrap()).unwrap()))
        .collect();
    cases.sort_by(|a, b| a.0.cmp(&b.0));
    cases.push(("synthetic_200_linear".into(), ladder(false)));
    cases.push(("synthetic_200_diodes".into(), ladder(true)));
    for (name, c) in &cases {
        let mut s = Simulator::new(c).unwrap();
        let t0 = std::time::Instant::now();
        let mut n = 0;
        while t0.elapsed().as_secs_f64() < 0.5 {
            s.step(1e-5).unwrap();
            n += 1;
        }
        let rate = n as f64 / t0.elapsed().as_secs_f64();
        let per = s.stats.map(|k| k as f64 / n as f64);
        println!("bench {name:<24} {:>4} comps  {rate:>10.0} steps/s (dt 10 µs)  per call: {:.2} steps {:.2} rejected {:.2} LU", c.components.len(), per[0], per[1], per[2]);
    }
}

/// Random mixes of the examples with an isolated transformer secondary (bridge, diode or none;
/// relay or switch; motor, coil or resistor; with or without flyback diode, smoothing capacitor,
/// ground), contacts toggling: 0.2 s each without a solver error. A failure names its case.
#[test]
fn fuzz_isolated_secondaries_with_contacts() {
    let dir = concat!(env!("CARGO_MANIFEST_DIR"), "/../../examples");
    let mut paths: Vec<_> = std::fs::read_dir(dir).unwrap().map(|e| e.unwrap().path()).filter(|p| p.extension().is_some_and(|x| x == "json")).collect();
    paths.sort();
    let examples: Vec<Circuit> = paths.iter().map(|p| serde_json::from_str(&std::fs::read_to_string(p).unwrap()).unwrap()).collect();
    let mut seed = 0x2545_F491_4F6C_DD1Du64;
    let mut rnd = move || {
        seed ^= seed << 13;
        seed ^= seed >> 7;
        seed ^= seed << 17;
        (seed >> 11) as f64 / (1u64 << 53) as f64
    };
    for case in 0..12 {
        let mut pick = |n: usize| (rnd() * n as f64) as usize;
        let (rect, relay, fly, gnd, cap, coil_diode, prim_gnd) = ([0, 0, 1, 2][pick(4)], pick(2) == 0, pick(2) == 0, pick(4) == 0, pick(3) == 0, pick(4) != 0, pick(3) == 0);
        let load = [motor(0.0), Kind::Inductor { henries: [1e-3, 0.1, 1.0][pick(3)] }, res(10.0)][pick(3)].clone();
        let (vpp, ratio, fsq, every) = ([5.0, 12.0, 30.0][pick(3)], [0.1, 0.5, 2.0][pick(3)], [10.0, 100.0, 1000.0][pick(3)], [500, 1700, 5000][pick(3)]);
        let (pos, neg) = if rect == 2 { ("s1", "s2") } else { ("pos", if rect == 0 { "neg" } else { "s2" }) };
        let sine = Kind::VoltageSource { wave: Waveform::Sine, vpp, offset: 0.0, freq: 1000.0, duty: 0.5, phase_deg: 0.0 };
        let mut parts: Vec<(Kind, Vec<&str>)> = vec![
            (sine, vec!["p1", if prim_gnd { "0" } else { "p2" }]),
            (Kind::Transformer { lp: 0.1, ratio }, vec!["p1", if prim_gnd { "0" } else { "p2" }, "s1", "s2"]),
            (load.clone(), vec!["mp", neg]),
            (Kind::Ground, vec!["0"]),
        ];
        match rect {
            0 => parts.push((Kind::Bridge, vec!["s2", "s1", "pos", "neg"])),
            1 => parts.push((Kind::Diode { is: 1e-14, n: 1.0, rs: 0.0, bv: 0.0 }, vec!["s1", "pos"])),
            _ => {}
        }
        if relay {
            parts.push((Kind::Relay { coil_ohms: 400.0, pull_in: 3.5 }, vec!["v5", "col", pos, "mp"]));
            parts.push((rail(Waveform::Square, 10.0, 0.0, fsq), vec!["sq"]));
            parts.push((rail(Waveform::Dc, 0.0, 5.0, 0.0), vec!["v5"]));
            parts.push((res(1e3), vec!["sq", "b"]));
            parts.push((Kind::Npn { beta: 100.0, is: 1e-14, br: 1.0, vaf: 0.0 }, vec!["col", "b", "0"]));
            if coil_diode {
                parts.push((Kind::Diode { is: 1e-14, n: 1.0, rs: 0.0, bv: 0.0 }, vec!["col", "v5"]));
            }
        } else {
            parts.push((Kind::Switch { closed: true }, vec![pos, "mp"]));
        }
        if fly {
            parts.push((Kind::Diode { is: 1e-14, n: 1.0, rs: 0.0, bv: 0.0 }, vec![neg, "mp"]));
        }
        if cap {
            parts.push((Kind::Electrolytic { farads: 1e-4, esr: 0.0 }, vec![pos, neg]));
        }
        if gnd {
            parts.push((Kind::Ground, vec![neg]));
        }
        let parts: Vec<(Kind, &[&str])> = parts.iter().map(|(k, n)| (k.clone(), n.as_slice())).collect();
        let (e1, e2) = (pick(examples.len()), pick(examples.len()));
        let tag = format!("case {case}: examples {:?}+{:?}, rect {rect} relay {relay} fly {fly} gnd {gnd} cap {cap} coil diode {coil_diode} primary grounded {prim_gnd}, {load:?}, {vpp} Vpp ×{ratio}, square {fsq} Hz, toggles every {every}", paths[e1].file_stem().unwrap(), paths[e2].file_stem().unwrap());
        let mut c = stacked(&[examples[e1].clone(), examples[e2].clone(), ckt(&parts)]);
        let mut s = Simulator::new(&c).unwrap_or_else(|e| panic!("{tag}: {e:?}"));
        for k in 1..=20_000 {
            if k % every == 0 {
                for comp in &mut c.components {
                    match &mut comp.kind {
                        Kind::Switch { closed: b } | Kind::PushButton { pressed: b } | Kind::SwitchSpdt { to_b: b } => *b = !*b,
                        _ => {}
                    }
                }
                s.update_params(&c);
            }
            s.step(1e-5).unwrap_or_else(|e| panic!("{tag}: {e:?} at {} s", s.time()));
        }
        for (ci, k) in c.components.iter().enumerate() {
            for pi in 0..k.pins().len() {
                assert!(s.pin_voltage(ci, pi).is_finite() && s.pin_current(ci, pi).is_finite(), "{tag}: non-finite at {ci}.{pi}");
            }
        }
    }
}

#[test]
fn connector_pins_stay_separate() {
    let conn = |pins| Kind::Connector { pins, style: ConnStyle::Sil };
    let c = ckt(&[(dc(10.0), &["a", "0"]), (conn(2), &["a", "b"]), (res(1e3), &["b", "0"]), (Kind::Ground, &["0"])]);
    let s = Simulator::new(&c).unwrap();
    assert!((s.pin_voltage(1, 0) - 10.0).abs() < 1e-9 && s.pin_voltage(1, 1).abs() < 1e-9);
    assert!((0..2).all(|p| s.pin_current(1, p) == 0.0));
    // 12 ways, all floating: simulates.
    let names: Vec<String> = (0..12).map(|i| format!("n{i}")).collect();
    let names: Vec<&str> = names.iter().map(String::as_str).collect();
    let c = ckt(&[(conn(12), &names), (dc(5.0), &["n0", "0"]), (Kind::Ground, &["0"])]);
    let s = Simulator::new(&c).unwrap();
    assert!((s.pin_voltage(0, 0) - 5.0).abs() < 1e-9 && s.pin_voltage(0, 11).abs() < 1e-6);
}

#[test]
fn every_part_simulates_in_a_test_jig() {
    // Each bank part across a 5 V source through 1 kΩ, its other pins grounded: no solver error.
    for p in parts() {
        let n = p.kind.pin_offsets().len();
        let mut nets: Vec<&str> = vec!["a"; 1];
        nets.extend(std::iter::repeat_n("0", n - 1));
        let c = ckt(&[(dc(5.0), &["v", "0"]), (res(1e3), &["v", "a"]), (p.kind.clone(), &nets), (Kind::Ground, &["0"])]);
        let mut s = Simulator::new(&c).unwrap_or_else(|e| panic!("{}: {e:?}", p.name));
        s.step(1e-4).unwrap_or_else(|e| panic!("{}: {e:?}", p.name));
        assert!(s.pin_voltage(2, 0).is_finite(), "{}", p.name);
    }
}
