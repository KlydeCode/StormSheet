//! Logic: gates, D flip-flop, 555 timer, logic input, clock. (The logic probe is a display only.)

use super::{Comp, Discrete, GOUT, Pins};
use crate::engine::{Mna, volt};
use circuit::{Gate, Kind};

fn gate_out(g: Gate, a: bool, b: bool) -> bool {
    match g {
        Gate::And => a && b,
        Gate::Or => a || b,
        Gate::Not => !a,
        Gate::Nand => !(a && b),
        Gate::Nor => !(a || b),
        Gate::Xor => a ^ b,
        Gate::Xnor => !(a ^ b),
        Gate::Buffer => a,
    }
}

pub(super) fn stamp(m: &mut Mna, c: &mut Comp, n: &Pins, t: f64) -> bool {
    match &c.kind {
        Kind::LogicInput { high, vhigh } => {
            c.out[0] = if *high { *vhigh } else { 0.0 };
            m.add(n[0], n[0], GOUT);
            m.rhs(n[0], GOUT * c.out[0]);
        }
        Kind::Clock { freq, vhigh } => {
            c.out[0] = if (freq * t).fract() < 0.5 { *vhigh } else { 0.0 };
            m.add(n[0], n[0], GOUT);
            m.rhs(n[0], GOUT * c.out[0]);
        }
        Kind::Timer555 => {
            m.g(n[7], n[4], 1.0 / 5e3); // internal 5k/5k/5k divider: VCC-CTRL 5k, CTRL-GND 10k
            m.g(n[4], n[0], 1.0 / 1e4);
            m.g(n[3], n[7], 1e-5); // RESET pulled up
            if c.q {
                m.g(n[2], n[7], GOUT);
                m.src(n[2], n[7], 1.5 * GOUT);
            } else {
                m.g(n[2], n[0], GOUT);
                m.src(n[2], n[0], -0.1 * GOUT);
                m.g(n[6], n[0], 0.1); // discharge transistor
            }
        }
        Kind::Logic { .. } => {
            let o = n[c.nd.len() - 1];
            m.add(o, o, GOUT);
            m.rhs(o, GOUT * c.out[0]);
        }
        Kind::DFlipFlop { .. } => {
            for (o, tg) in [(n[2], c.out[0]), (n[3], c.out[1])] {
                m.add(o, o, GOUT);
                m.rhs(o, GOUT * tg);
            }
        }
        _ => {}
    }
    false
}

pub(super) fn current(c: &Comp, x: &[f64], out: &mut [f64]) {
    let v = |k: usize| volt(x, c.nd[k]);
    match &c.kind {
        Kind::LogicInput { .. } | Kind::Clock { .. } => out[0] = GOUT * (v(0) - c.out[0]),
        Kind::Timer555 => {
            let (vc, vg) = (v(4), v(0));
            let (idiv_hi, idiv_lo) = ((v(7) - vc) / 5e3, (vc - vg) / 1e4);
            let ir = (v(3) - v(7)) * 1e-5;
            let io = if c.q { GOUT * (v(2) - v(7) + 1.5) } else { GOUT * (v(2) - vg - 0.1) };
            let idis = if c.q { 0.0 } else { 0.1 * (v(6) - vg) };
            out[0] = -idiv_lo - io * f64::from(!c.q) - idis;
            out[2] = io;
            out[3] = ir;
            out[4] = idiv_lo - idiv_hi;
            out[6] = idis;
            out[7] = idiv_hi - ir - io * f64::from(c.q);
        }
        Kind::Logic { .. } => {
            let o = c.nd.len() - 1;
            out[o] = GOUT * (v(o) - c.out[0]);
        }
        Kind::DFlipFlop { .. } => {
            out[2] = GOUT * (v(2) - c.out[0]);
            out[3] = GOUT * (v(3) - c.out[1]);
        }
        _ => {}
    }
}

/// 555 flip-flop, gate outputs, D flip-flop latching on the clock's rising edge.
pub(super) fn discrete(c: &Comp, x: &[f64], init: bool) -> Discrete {
    let (mut q, mut clk, mut out) = (c.q, c.clk, c.out);
    let v = |k: usize| volt(x, c.nd[k]);
    match c.kind {
        Kind::Timer555 => {
            let w = |k: usize| v(k) - v(0);
            let up = w(4);
            if w(7) < 1.0 || w(3) < 0.7 || w(5) > up {
                q = false;
            } else if w(1) < up / 2.0 {
                q = true;
            }
        }
        Kind::Logic { gate, vhigh } => {
            let hi = |k: usize| v(k) > vhigh / 2.0;
            let b = c.nd.len() > 2 && hi(1);
            out[0] = if gate_out(gate, hi(0), b) { vhigh } else { 0.0 };
        }
        Kind::DFlipFlop { vhigh } => {
            let now = v(1) > vhigh / 2.0;
            if !init && now && !clk {
                q = v(0) > vhigh / 2.0;
            }
            clk = now;
            out = if q { [vhigh, 0.0] } else { [0.0, vhigh] };
        }
        _ => return None,
    }
    Some((q, clk, out, false))
}

#[cfg(test)]
mod tests {
    use crate::testutil::*;

    #[test]
    fn nand_truth_table() {
        let nand = Kind::Logic { gate: Gate::Nand, vhigh: 5.0 };
        let c = ckt(&[(dc(0.0), &["a", "0"]), (dc(0.0), &["b", "0"]), (nand, &["a", "b", "y"]), (Kind::Ground, &["0"])]);
        let mut s = Simulator::new(&c).unwrap();
        for (a, b, y) in [(0.0, 0.0, 5.0), (0.0, 5.0, 5.0), (5.0, 0.0, 5.0), (5.0, 5.0, 0.0)] {
            let mut c2 = c.clone();
            c2.components[0].kind = dc(a);
            c2.components[1].kind = dc(b);
            s.update_params(&c2);
            run(&mut s, 1e-6, 3);
            assert!((s.pin_voltage(2, 2) - y).abs() < 0.01, "{a} {b} -> {}", s.pin_voltage(2, 2));
        }
    }

    #[test]
    fn dff_latches_on_rising_edge() {
        let clk = Kind::VoltageSource { wave: Waveform::Square, vpp: 5.0, offset: 2.5, freq: 1000.0, duty: 0.5, phase_deg: 0.0 };
        let c = ckt(&[(dc(5.0), &["d", "0"]), (clk, &["clk", "0"]), (Kind::DFlipFlop { vhigh: 5.0 }, &["d", "clk", "q", "nq"]), (Kind::Ground, &["0"])]);
        let mut s = Simulator::new(&c).unwrap();
        run(&mut s, 1e-5, 90); // 0.9 ms, before first rising edge
        assert!(s.pin_voltage(2, 2) < 0.1);
        run(&mut s, 1e-5, 15); // 1.05 ms
        assert!((s.pin_voltage(2, 2) - 5.0).abs() < 0.1);
        assert!(s.pin_voltage(2, 3) < 0.1);
        let mut c2 = c.clone();
        c2.components[0].kind = dc(0.0);
        s.update_params(&c2);
        run(&mut s, 1e-5, 75); // 1.8 ms: clock low, no edge yet
        assert!((s.pin_voltage(2, 2) - 5.0).abs() < 0.1);
        run(&mut s, 1e-5, 25); // 2.05 ms: new edge latches D = 0
        assert!(s.pin_voltage(2, 2) < 0.1);
    }

    #[test]
    fn timer555_astable_frequency() {
        let mut s = Simulator::new(&astable()).unwrap();
        let (mut edges, mut prev, mut first, mut last) = (0, false, 0.0, 0.0);
        for _ in 0..6000 {
            s.step(1e-6).unwrap();
            let hi = s.pin_voltage(4, 2) > 2.5;
            if hi && !prev && s.time() > 1e-3 {
                if edges == 0 {
                    first = s.time();
                }
                last = s.time();
                edges += 1;
            }
            prev = hi;
        }
        assert!(edges > 20, "{edges}");
        let f = (edges - 1) as f64 / (last - first);
        let want = 1.44 / (21e3 * 1e-8);
        assert!((f - want).abs() / want < 0.05, "{f} vs {want}");
    }

    #[test]
    fn timer555_reset_and_levels() {
        let mut c = astable();
        c.components[4].kind = Kind::Timer555;
        let mut s = Simulator::new(&c).unwrap();
        let (mut lo, mut hi) = (f64::MAX, f64::MIN);
        for _ in 0..2000 {
            s.step(1e-6).unwrap();
            let v = s.pin_voltage(4, 2);
            (lo, hi) = (lo.min(v), hi.max(v));
        }
        assert!((hi - 3.5).abs() < 0.1 && (0.05..0.2).contains(&lo), "{lo} {hi}");
        // RESET tied to ground: output stays low.
        let c = ckt(&[
            (dc(5.0), &["vcc", "0"]),
            (res(1e3), &["vcc", "dis"]),
            (res(1e4), &["dis", "thr"]),
            (Kind::Capacitor { farads: 1e-8 }, &["thr", "0"]),
            (Kind::Timer555, &["0", "thr", "out", "0", "ctl", "thr", "dis", "vcc"]),
            (Kind::Ground, &["0"]),
        ]);
        let mut s = Simulator::new(&c).unwrap();
        for _ in 0..1000 {
            s.step(1e-6).unwrap();
            assert!(s.pin_voltage(4, 2) < 0.2);
        }
    }

    #[test]
    fn logic_input_and_clock_drive_pin() {
        let c = ckt(&[(Kind::LogicInput { high: true, vhigh: 5.0 }, &["a"]), (Kind::LogicInput { high: false, vhigh: 5.0 }, &["b"]), (Kind::Clock { freq: 1000.0, vhigh: 3.3 }, &["c"]), (Kind::LogicProbe, &["c"]), (Kind::Ground, &["0"])]);
        let mut s = Simulator::new(&c).unwrap();
        s.step(2.5e-4).unwrap(); // first half period: high
        assert!((s.pin_voltage(0, 0) - 5.0).abs() < 1e-3 && s.pin_voltage(1, 0).abs() < 1e-3);
        assert!((s.pin_voltage(2, 0) - 3.3).abs() < 1e-3 && (s.pin_voltage(3, 0) - 3.3).abs() < 1e-3);
        s.step(5e-4).unwrap();
        assert!(s.pin_voltage(2, 0).abs() < 1e-3, "{}", s.pin_voltage(2, 0));
    }
}
