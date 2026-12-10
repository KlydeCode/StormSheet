//! StormSheet model: the circuit document shared by the simulator, the UI and future PCB crates.
//! Positions are integer grid coordinates (1 unit = one grid step). Pin offsets are
//! given for rotation 0 and rotated by `Component::rot` quarter turns (clockwise, y down).

mod circuit;
mod geometry;
mod kind;
pub mod netlist;
pub mod rating;
pub use circuit::{Circuit, Component, Start, Wire};
pub use geometry::{Pos, on_segment, rotate};
pub use kind::{ConnStyle, Gate, Kind, LabelDir, Waveform};
pub use netlist::{Netlist, uf_find};
pub use rating::Rating;

/// Thermal voltage kT/q at 300 K, used by every junction model.
pub const VT: f64 = 0.025852;

#[cfg(test)]
mod tests {
    use super::*;

    fn comp(kind: Kind, pos: Pos, rot: u8) -> Component {
        Component { kind, pos, rot, label: String::new(), part: None, rating: Rating::NONE, ref_at: None, value_at: None }
    }

    #[test]
    fn divider_netlist() {
        // V1 vertical (rot 1): pins at (0,-2)+ and (0,2)-. R1 from (0,-2) to (4,-2)... via wire.
        let c = Circuit {
            components: vec![
                comp(Kind::catalog()[1].clone(), (0, 0), 1),
                comp(Kind::Resistor { ohms: 1e3 }, (2, -4), 0),
                comp(Kind::Resistor { ohms: 1e3 }, (6, -4), 0),
                comp(Kind::Ground, (0, 2), 0),
            ],
            wires: vec![Wire { a: (0, -2), b: (0, -4) }, Wire { a: (8, -4), b: (8, 2) }, Wire { a: (8, 2), b: (0, 2) }],
            ..Default::default()
        };
        let n = c.netlist();
        assert!(n.has_ground);
        assert_eq!(n.pin_nodes[3], vec![0]);
        assert_eq!(n.pin_nodes[0][0], n.pin_nodes[1][0]); // V+ to R1 via wire
        assert_eq!(n.pin_nodes[0][1], 0); // V- on ground
        assert_eq!(n.pin_nodes[1][1], n.pin_nodes[2][0]); // R1-R2 share a point
        assert_eq!(n.pin_nodes[2][1], 0); // R2 back to ground via two wires
        assert_eq!(n.node_count, 3);
    }

    #[test]
    fn t_junction_and_rotation() {
        assert_eq!(rotate((2, 0), 1), (0, 2));
        let c = Circuit {
            components: vec![comp(Kind::Resistor { ohms: 1.0 }, (0, 5), 1)], // pins (0,3),(0,7)
            wires: vec![Wire { a: (-5, 3), b: (5, 3) }],
            ..Default::default()
        };
        let n = c.netlist();
        assert_eq!(n.pin_nodes[0][0], n.wire_nodes[0]);
        assert!(!n.has_ground);
        assert_eq!(n.pin_nodes[0][0], 0); // implicit reference on the first pin
        assert_eq!(n.node_count, 2);
    }

    #[test]
    fn net_labels_join_nets() {
        let lbl = |n: &str, pos| comp(Kind::NetLabel { name: n.into(), dir: LabelDir::Plain }, pos, 0);
        let c = Circuit {
            components: vec![
                comp(Kind::Resistor { ohms: 1.0 }, (0, 0), 0),  // pins (-2,0) (2,0)
                comp(Kind::Resistor { ohms: 1.0 }, (20, 0), 0), // pins (18,0) (22,0)
                lbl("VCC", (2, 0)),
                lbl("VCC", (18, 0)),
                lbl("GND", (-2, 0)),
                lbl("other", (22, 0)),
            ],
            wires: vec![],
            ..Default::default()
        };
        let n = c.netlist();
        assert_eq!(n.pin_nodes[0][1], n.pin_nodes[1][0]); // VCC joins R1.2 and R2.1
        assert_eq!(n.pin_nodes[0][0], 0); // GND label is ground
        assert!(n.has_ground);
        assert_ne!(n.pin_nodes[1][1], n.pin_nodes[0][1]);
        assert_eq!(n.node_count, 3);
        // Net names and pins per net.
        let vcc = n.pin_nodes[0][1];
        assert_eq!(n.names[0].as_deref(), Some("GND"));
        assert_eq!(n.names[vcc].as_deref(), Some("VCC"));
        assert_eq!(n.names[n.pin_nodes[1][1]].as_deref(), Some("other"));
        assert_eq!(n.net_pins[vcc], vec![(0, 1), (1, 0), (2, 0), (3, 0)]);
        assert_eq!(n.net_pins.iter().map(Vec::len).sum::<usize>(), 8);
        let rail = Kind::Rail { wave: Waveform::Dc, vpp: 0.0, offset: -12.0, freq: 0.0, duty: 0.5, phase_deg: 0.0 };
        let c = Circuit { components: vec![comp(rail, (0, 0), 0)], wires: vec![], ..Default::default() };
        assert_eq!(c.netlist().names, vec![Some("-12V".to_string())]);
    }

    #[test]
    fn mains_preset_and_old_files() {
        let mains = Kind::catalog().into_iter().find(|k| k.name() == "AC Mains").expect("mains preset");
        assert!((mains.mains_rms().unwrap() - 230.0).abs() < 1e-9);
        assert!(matches!(mains, Kind::VoltageSource { freq: 50.0, .. }));
        // A 12 V~ transformer-secondary source is not called mains, a 1 kHz sine has no rms text.
        let src = |vpp, freq| Kind::VoltageSource { wave: Waveform::Sine, vpp, offset: 0.0, freq, duty: 0.5, phase_deg: 0.0 };
        assert_eq!(src(33.9, 50.0).name(), "Function Generator");
        assert!(src(33.9, 50.0).mains_rms().is_some() && src(10.0, 1000.0).mains_rms().is_none());
        // Files written before the SPICE parameters and part references load with the old behaviour.
        let old = r#"{"components":[{"kind":{"Diode":{"is":1e-14,"n":1.0}},"pos":[0,0],"rot":0,"label":"D1"},
            {"kind":{"Npn":{"beta":100.0}},"pos":[9,0],"rot":0,"label":"Q1"},{"kind":{"NMos":{"vth":2.0,"k":0.02}},"pos":[19,0],"rot":0,"label":"Q2"},
            {"kind":{"Regulator":{"vout":5.0,"dropout":2.0}},"pos":[29,0],"rot":0,"label":"U1"},{"kind":{"Schottky":{"is":1e-8}},"pos":[39,0],"rot":0,"label":"D2"},
            {"kind":{"Electrolytic":{"farads":1e-4}},"pos":[49,0],"rot":0,"label":"C1"},{"kind":{"Fuse":{"amps":2.0}},"pos":[59,0],"rot":0,"label":"F1"}],"wires":[]}"#;
        let c: Circuit = serde_json::from_str(old).unwrap();
        let kinds: Vec<&Kind> = c.components.iter().map(|c| &c.kind).collect();
        assert_eq!(kinds[0], &Kind::Diode { is: 1e-14, n: 1.0, rs: 0.0, bv: 0.0 });
        assert_eq!(kinds[1], &Kind::Npn { beta: 100.0, is: 1e-14, br: 1.0, vaf: 0.0 });
        assert_eq!(kinds[2], &Kind::NMos { vth: 2.0, k: 0.02, lambda: 0.0 });
        assert_eq!(kinds[3], &Kind::Regulator { vout: 5.0, dropout: 2.0, iq: 1e-3 });
        assert_eq!(kinds[4], &Kind::Schottky { is: 1e-8, n: 1.05, rs: 0.0 });
        assert_eq!(kinds[5], &Kind::Electrolytic { farads: 1e-4, esr: 0.1 });
        assert_eq!(kinds[6], &Kind::Fuse { amps: 2.0, slow: false });
        assert!(c.components.iter().all(|c| c.part.is_none() && c.rating.is_empty()));
        // Old files that still carry a heatsink field load (unknown fields are ignored) and drop it.
        let old_hs = r#"{"components":[{"kind":{"Resistor":{"ohms":1.0}},"pos":[0,0],"rot":0,"label":"R1","heatsink":"Fischer SK 104 50,8"}],"wires":[]}"#;
        let c_hs: Circuit = serde_json::from_str(old_hs).unwrap();
        assert_eq!(c_hs.components.len(), 1);
        assert!(!serde_json::to_string(&c_hs).unwrap().contains("heatsink"));
        let mut c2 = c.clone();
        c2.components[0].part = Some("1N4148".into());
        let s = serde_json::to_string(&c2).unwrap();
        assert!(s.contains(r#""part":"1N4148""#) && s.matches("part").count() == 1, "None is not written");
        assert_eq!(serde_json::from_str::<Circuit>(&s).unwrap(), c2);
        // Rating round-trips, and only what is set is written.
        c2.components[1].rating = Rating { vmax: Some(45.0), ..Rating::NONE };
        let s = serde_json::to_string(&c2).unwrap();
        assert!(s.matches("rating").count() == 1 && !s.contains("imax"));
        assert_eq!(serde_json::from_str::<Circuit>(&s).unwrap(), c2);
    }

    #[test]
    fn connector_pins_follow_count() {
        let k = |pins| Kind::Connector { pins, style: ConnStyle::Screw };
        assert_eq!(k(1).pin_offsets().len(), 1);
        assert_eq!(k(12).pin_offsets().len(), 12);
        assert_eq!(k(0).pin_offsets().len(), 1);
        assert_eq!(k(40).pin_offsets().len(), 12);
        // Each pin its own net.
        let c = Circuit { components: vec![comp(k(3), (0, 0), 0)], wires: vec![], ..Default::default() };
        let n = c.netlist();
        assert_eq!(n.node_count, 3);
        let mut p = n.pin_nodes[0].clone();
        p.dedup();
        assert_eq!(p.len(), 3);
    }

    #[test]
    fn serde_roundtrip() {
        let c = Circuit { components: Kind::catalog().into_iter().map(|k| comp(k, (0, 0), 0)).collect(), wires: vec![], ..Default::default() };
        let s = serde_json::to_string(&c).unwrap();
        assert_eq!(serde_json::from_str::<Circuit>(&s).unwrap(), c);
        assert!(!s.contains("ref_at") && !s.contains("value_at"), "automatic text positions are not written");
    }

    #[test]
    fn moved_texts_round_trip_and_old_files_load() {
        let mut c = Circuit { components: vec![comp(Kind::Resistor { ohms: 1.0 }, (0, 0), 1)], wires: vec![], ..Default::default() };
        c.components[0].ref_at = Some([1.5, -2.0]);
        let s = serde_json::to_string(&c).unwrap();
        assert!(s.contains(r#""ref_at":[1.5,-2.0]"#) && !s.contains("value_at"), "{s}");
        assert_eq!(serde_json::from_str::<Circuit>(&s).unwrap(), c);
        c.components[0].value_at = Some([0.0, 1.2]);
        assert_eq!(serde_json::from_str::<Circuit>(&serde_json::to_string(&c).unwrap()).unwrap(), c);
        let old: Circuit = serde_json::from_str(r#"{"components":[{"kind":{"Resistor":{"ohms":1.0}},"pos":[0,0],"rot":0,"label":"R1"}],"wires":[]}"#).unwrap();
        assert_eq!((old.components[0].ref_at, old.components[0].value_at), (None, None));
    }
}
