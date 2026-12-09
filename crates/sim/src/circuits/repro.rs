//! Circuits users reported (relay, bridge and motor without ground).

use crate::testutil::*;

fn build(fly: bool, gnd: bool, fsq: f64) -> Circuit {
    let sine = Kind::VoltageSource { wave: Waveform::Sine, vpp: 10.0, offset: 0.0, freq: 1000.0, duty: 0.5, phase_deg: 0.0 };
    let sq = Kind::Rail { wave: Waveform::Square, vpp: 10.0, offset: 0.0, freq: fsq, duty: 0.5, phase_deg: 0.0 };
    let v5 = Kind::Rail { wave: Waveform::Dc, vpp: 0.0, offset: 5.0, freq: 0.0, duty: 0.5, phase_deg: 0.0 };
    ckt(&[
        (sine, &["p1", "p2"]),
        (Kind::Transformer { lp: 0.1, ratio: 0.5 }, &["p1", "p2", "s1", "s2"]),
        (Kind::Bridge, &["s2", "s1", "pos", "neg"]),
        (Kind::Relay { coil_ohms: 400.0, pull_in: 3.5 }, &["v5", "col", "pos", "mp"]),
        (Kind::Diode { is: 1e-14, n: 1.0, rs: 0.0, bv: 0.0 }, &["col", "v5"]),
        (Kind::DcMotor { ohms: 2.0, henries: 1e-3, k: 0.01, inertia: 1e-6, load: 0.0 }, &["mp", "neg"]),
        (Kind::Diode { is: 1e-14, n: 1.0, rs: 0.0, bv: 0.0 }, &["neg", if fly { "mp" } else { "nc" }]),
        (sq, &["sq"]),
        (v5, &["v5"]),
        (Kind::Resistor { ohms: 1e3 }, &["sq", "b"]),
        (Kind::Npn { beta: 100.0, is: 1e-14, br: 1.0, vaf: 0.0 }, &["col", "b", "0"]),
        (Kind::Ground, &["0"]),
        (Kind::Ground, &[if gnd { "neg" } else { "0" }]),
    ])
}

#[test]
fn user_relay_bridge_motor() {
    for fsq in [1000.0, 10.0] {
        for (fly, gnd) in [(false, false), (true, false), (false, true), (true, true)] {
            let c = build(fly, gnd, fsq);
            let mut s = Simulator::new(&c).unwrap();
            let (mut toggles, mut gain_on, mut gain_off) = (0, 0.0, 0.0);
            for _ in 0..50_000 {
                let (q, w) = (s.state(3), s.state(5));
                s.step(1e-5).unwrap_or_else(|e| panic!("fsq {fsq} fly {fly} gnd {gnd}: {e:?} at {} s", s.time()));
                *(if q == 1.0 { &mut gain_on } else { &mut gain_off }) += s.state(5) - w;
                toggles += usize::from(s.state(3) != q);
                for (ci, k) in c.components.iter().enumerate() {
                    for pi in 0..k.pins().len() {
                        let v = s.pin_voltage(ci, pi);
                        assert!(v.abs() < 20.0, "fsq {fsq} fly {fly} gnd {gnd}: {v} V at {ci}.{pi}, {} s", s.time());
                    }
                }
            }
            let tag = format!("fsq {fsq} fly {fly} gnd {gnd}");
            assert!((s.time() - 0.5).abs() < 1e-9, "{tag}");
            assert!((toggles as f64 - fsq).abs() <= 2.0, "{tag}: the relay follows the square ({toggles} toggles in 0.5 s)");
            assert!(gain_on > 30.0 && gain_off.abs() < 0.01 * gain_on, "{tag}: the motor speeds up only while the relay is on ({gain_on} vs {gain_off} rad/s)");
        }
    }
}

#[test]
#[ignore]
fn dbg_urbm() {
    let c = build(false, false, 1000.0);
    let mut s = Simulator::new(&c).unwrap();
    while s.time() < 1.52e-3 {
        s.step(1e-5).unwrap();
        if s.time() > 1.47e-3 {
            println!("t {:.9e} q {} i_motor {:.6} v_mp {:.4} v_pos {:.4} v_neg {:.4} v_col {:.4} stats {:?}", s.time(), s.state(3), s.pin_current(5, 0), s.pin_voltage(3, 3), s.pin_voltage(2, 2), s.pin_voltage(2, 3), s.pin_voltage(3, 1), s.stats);
        }
    }
}

/// The same chain with no ground at all and a plain load.
#[test]
fn transformer_bridge_load_without_ground() {
    let sine = Kind::VoltageSource { wave: Waveform::Sine, vpp: 10.0, offset: 0.0, freq: 1000.0, duty: 0.5, phase_deg: 0.0 };
    for l in [Kind::Resistor { ohms: 2.0 }, Kind::DcMotor { ohms: 2.0, henries: 1e-3, k: 0.01, inertia: 1e-6, load: 0.0 }, Kind::Inductor { henries: 1e-3 }] {
        let c = ckt(&[(sine.clone(), &["p1", "p2"]), (Kind::Transformer { lp: 0.1, ratio: 0.5 }, &["p1", "p2", "s1", "s2"]), (Kind::Bridge, &["s2", "s1", "pos", "neg"]), (l.clone(), &["pos", "neg"])]);
        let mut s = Simulator::new(&c).unwrap();
        for _ in 0..20_000 {
            s.step(1e-5).unwrap_or_else(|e| panic!("{l:?}: {e:?} at {} s", s.time()));
        }
        let vout = s.pin_voltage(3, 0) - s.pin_voltage(3, 1);
        assert!(vout > -2.0 && vout < 2.5, "{l:?}: output {vout}");
    }
}
