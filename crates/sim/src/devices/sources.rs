//! Sources: voltage source (function generator waveforms), current source, ammeter, rails,
//! battery, symmetric supply. (The clock is a logic output: see `logic`.)

use super::{Comp, Pins};
use crate::engine::{Mna, vsrc};
use circuit::{Kind, Waveform};

/// Value of a voltage source or rail at time `t`; `seed` (the part's index) seeds its noise.
fn wave(kind: &Kind, t: f64, seed: usize) -> f64 {
    let (Kind::VoltageSource { wave, vpp, offset, freq, duty, phase_deg } | Kind::Rail { wave, vpp, offset, freq, duty, phase_deg }) = kind else { return 0.0 };
    let ph = freq * t + phase_deg / 360.0;
    let f = ph - ph.floor();
    let w = match wave {
        Waveform::Dc => return *offset,
        Waveform::Sine => (std::f64::consts::TAU * ph).sin(),
        // Stateless PRNG: one uniform value per 1/freq interval, hashed from (component, interval),
        // so it is reproducible and unaffected by step cutting.
        Waveform::Noise => {
            let mut z = (seed as u64).wrapping_mul(0x9E37_79B9_7F4A_7C15) ^ (ph.floor() as i64 as u64).wrapping_mul(0xD6E8_FEB8_6659_FD93);
            z = (z ^ (z >> 30)).wrapping_mul(0xBF58_476D_1CE4_E5B9);
            z = (z ^ (z >> 27)).wrapping_mul(0x94D0_49BB_1331_11EB);
            z ^= z >> 31;
            (z >> 11) as f64 / (1u64 << 52) as f64 - 1.0
        }
        Waveform::Square => {
            if f < *duty { 1.0 } else { -1.0 }
        }
        Waveform::Triangle => {
            if f < 0.5 { -1.0 + 4.0 * f } else { 3.0 - 4.0 * f }
        }
        Waveform::Sawtooth => -1.0 + 2.0 * f,
    };
    offset + vpp / 2.0 * w
}

pub(super) fn stamp(m: &mut Mna, c: &mut Comp, n: &Pins, t: f64, idx: usize) -> bool {
    match &c.kind {
        Kind::Battery { volts, r_int } => {
            vsrc(m, n[0], n[1], c.br);
            m.add(Some(c.br), Some(c.br), -*r_int);
            m.rhs(Some(c.br), *volts);
        }
        Kind::SymSupply { volts } => {
            vsrc(m, n[0], n[1], c.br);
            m.rhs(Some(c.br), *volts);
            vsrc(m, n[2], n[1], c.br + 1);
            m.rhs(Some(c.br + 1), -*volts);
        }
        Kind::VoltageSource { .. } | Kind::Ammeter => {
            let k = Some(c.br);
            m.add(n[0], k, 1.0);
            m.add(n[1], k, -1.0);
            m.add(k, n[0], 1.0);
            m.add(k, n[1], -1.0);
            m.rhs(k, wave(&c.kind, t, idx));
        }
        Kind::Rail { .. } => {
            let k = Some(c.br);
            if n[0].is_some() {
                m.add(n[0], k, 1.0);
                m.add(k, n[0], 1.0);
                m.rhs(k, wave(&c.kind, t, idx));
            } else {
                // shortcut: rail pin picked as the implicit reference (circuit without ground, see
                // `Circuit::netlist`): no constraint, no current; upgrade by making a Rail imply ground in core.
                m.add(k, k, 1.0);
            }
        }
        Kind::CurrentSource { amps } => m.src(n[0], n[1], -amps),
        _ => {}
    }
    false
}

pub(super) fn current(c: &Comp, x: &[f64], out: &mut [f64]) {
    let br = || if c.br < x.len() { x[c.br] } else { 0.0 };
    match &c.kind {
        Kind::Battery { .. } => (out[0], out[1]) = (br(), -br()),
        Kind::SymSupply { .. } => {
            let (a, b) = (br(), x[c.br + 1]);
            out.copy_from_slice(&[a, -(a + b), b]);
        }
        Kind::VoltageSource { .. } | Kind::Ammeter => (out[0], out[1]) = (br(), -br()),
        Kind::Rail { .. } => out[0] = br(),
        Kind::CurrentSource { amps } => (out[0], out[1]) = (-amps, *amps),
        _ => {}
    }
}

#[cfg(test)]
mod tests {
    use crate::testutil::*;

    #[test]
    fn square_duty_average() {
        let sq = Kind::VoltageSource { wave: Waveform::Square, vpp: 4.0, offset: 2.0, freq: 1000.0, duty: 0.25, phase_deg: 0.0 };
        let c = ckt(&[(sq, &["a", "0"]), (res(1e3), &["a", "0"]), (Kind::Ground, &["0"])]);
        let mut s = Simulator::new(&c).unwrap();
        let mut sum = 0.0;
        for _ in 0..10_000 {
            s.step(1e-6).unwrap();
            sum += s.pin_voltage(1, 0);
        }
        assert!((sum / 10_000.0 - 1.0).abs() < 0.02, "{}", sum / 10_000.0);
    }

    #[test]
    fn battery_under_load() {
        let c = ckt(&[(Kind::Battery { volts: 9.0, r_int: 0.5 }, &["a", "0"]), (res(1.0), &["a", "0"]), (Kind::Ground, &["0"])]);
        let s = Simulator::new(&c).unwrap();
        assert!((s.pin_voltage(1, 0) - 9.0 / 1.5).abs() < 1e-6, "{}", s.pin_voltage(1, 0));
        assert!((s.pin_current(0, 0) + 6.0).abs() < 1e-6);
    }

    #[test]
    fn sym_supply_rails() {
        let c = ckt(&[(Kind::SymSupply { volts: 15.0 }, &["p", "0", "n"]), (res(1e3), &["p", "0"]), (res(1e3), &["n", "0"]), (Kind::Ground, &["0"])]);
        let s = Simulator::new(&c).unwrap();
        assert!((s.pin_voltage(0, 0) - 15.0).abs() < 1e-6);
        assert!((s.pin_voltage(0, 2) + 15.0).abs() < 1e-6);
        let sum: f64 = (0..3).map(|p| s.pin_current(0, p)).sum();
        assert!(sum.abs() < 1e-9);
    }

    fn noise(offset: f64, vpp: f64) -> Kind {
        Kind::VoltageSource { wave: Waveform::Noise, vpp, offset, freq: 1000.0, duty: 0.5, phase_deg: 0.0 }
    }

    #[test]
    fn noise_is_bounded_centered_and_reproducible() {
        let c = ckt(&[(noise(2.0, 4.0), &["a", "0"]), (res(1e3), &["a", "0"]), (Kind::Ground, &["0"])]);
        let sample = || {
            let mut s = Simulator::new(&c).unwrap();
            (0..4000).map(|_| { s.step(1e-3).unwrap(); s.pin_voltage(0, 0) }).collect::<Vec<_>>()
        };
        let (a, b) = (sample(), sample());
        assert_eq!(a, b);
        let mean = a.iter().sum::<f64>() / a.len() as f64;
        let (lo, hi) = a.iter().fold((f64::MAX, f64::MIN), |(l, h), &v| (l.min(v), h.max(v)));
        assert!((mean - 2.0).abs() < 0.1, "mean {mean}");
        assert!(lo >= 0.0 && hi <= 4.0 && lo < 0.2 && hi > 3.8, "{lo}..{hi}");
    }

    #[test]
    fn dc_rail_powers_led_and_resistor() {
        // +5 V rail -> 330 Ω -> red LED -> ground: ~ (5 - 2) / 330 ≈ 9 mA, out of the rail pin.
        let c = ckt(&[(rail(Waveform::Dc, 0.0, 5.0, 0.0), &["vcc"]), (res(330.0), &["vcc", "a"]), (Kind::Led { vf: 2.0, color: 0xff0000 }, &["a", "0"]), (Kind::Ground, &["0"])]);
        let mut s = Simulator::new(&c).unwrap();
        run(&mut s, 1e-4, 10);
        assert!((s.pin_voltage(0, 0) - 5.0).abs() < 1e-9);
        let i = s.pin_current(1, 0);
        assert!(i > 5e-3 && i < 12e-3, "{i}");
        assert!((s.pin_current(0, 0) + i).abs() < 1e-9, "rail delivers the load current: {}", s.pin_current(0, 0));
        assert!((s.pin_current(2, 0) - i).abs() < 1e-6 * i);
        assert!(implicit_ground(&c.components[0].kind));
    }

    #[test]
    fn sine_rail_into_rc() {
        // 1 kHz, 10 Vpp sine rail into an RC low-pass at fc = 1 kHz: output amplitude 5/√2.
        let c = ckt(&[(rail(Waveform::Sine, 10.0, 0.0, 1000.0), &["in"]), (res(1e3), &["in", "out"]), (Kind::Capacitor { farads: 1.0 / (std::f64::consts::TAU * 1e6) }, &["out", "0"]), (Kind::Ground, &["0"])]);
        let mut s = Simulator::new(&c).unwrap();
        run(&mut s, 1e-5, 500); // 5 periods to settle
        let (mut vin, mut vout) = (0.0f64, 0.0f64);
        for _ in 0..200 {
            s.step(1e-5).unwrap();
            vin = vin.max(s.pin_voltage(0, 0).abs());
            vout = vout.max(s.pin_voltage(2, 0).abs());
            assert!((s.pin_current(0, 0) + s.pin_current(1, 0)).abs() < 1e-9, "rail current = resistor current");
        }
        assert!((vin - 5.0).abs() < 0.01, "{vin}");
        assert!((vout - 5.0 / 2f64.sqrt()).abs() < 0.05, "{vout}");
    }

    #[test]
    fn rail_without_ground_does_not_diverge() {
        // No ground: the rail pin is the implicit reference; it must stay finite, not blow up.
        let c = ckt(&[(rail(Waveform::Dc, 0.0, 5.0, 0.0), &["a"]), (res(1e3), &["a", "b"])]);
        let mut s = Simulator::new(&c).unwrap();
        run(&mut s, 1e-4, 3);
        assert!(s.pin_current(0, 0).abs() < 1e-6, "{}", s.pin_current(0, 0));
    }
}
