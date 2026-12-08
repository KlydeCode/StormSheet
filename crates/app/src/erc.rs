//! Electrical rule check. Pure function of the circuit; messages are in French.
use circuit::{Circuit, Kind, LabelDir, uf_find};

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Severity {
    Error,
    Warning,
    /// Worth knowing, nothing wrong (a free connector pin).
    Info,
}

#[derive(Clone, Debug, PartialEq)]
pub struct ErcIssue {
    pub severity: Severity,
    pub message_fr: String,
    pub component: Option<usize>,
}

fn name(c: &Circuit, i: usize) -> String {
    let k = &c.components[i];
    if k.label.is_empty() { k.kind.name().to_string() } else { format!("{} ({})", k.label, k.kind.name()) }
}

/// Closing edges of cycles in the graph made of `edges` (component, node a, node b).
fn cycles(n: usize, edges: impl Iterator<Item = (usize, usize, usize)>) -> Vec<(usize, bool)> {
    let mut p: Vec<usize> = (0..n).collect();
    let mut out = vec![];
    for (ci, a, b) in edges {
        let (ra, rb) = (uf_find(&mut p, a), uf_find(&mut p, b));
        if ra == rb {
            out.push((ci, a == b));
        } else {
            p[ra] = rb;
        }
    }
    out
}

pub fn check(c: &Circuit) -> Vec<ErcIssue> {
    let mut v: Vec<ErcIssue> = vec![];
    let mut add = |severity, message_fr: String, component| v.push(ErcIssue { severity, message_fr, component });
    let net = c.netlist();

    // No ground symbol is fine: the netlist picks an implicit 0 V reference (see core).

    // Unconnected pins / nets with a single component pin.
    let mut pins_on = vec![0usize; net.node_count];
    let mut wires_on = vec![0usize; net.node_count];
    net.pin_nodes.iter().flatten().for_each(|&n| pins_on[n] += 1);
    net.wire_nodes.iter().for_each(|&n| wires_on[n] += 1);
    for (ci, comp) in c.components.iter().enumerate() {
        if comp.kind == Kind::Ground || matches!(comp.kind, Kind::NetLabel { .. }) {
            continue; // labels are reported by their own rule below
        }
        for (pi, &n) in net.pin_nodes[ci].iter().enumerate() {
            if pins_on[n] != 1 {
                continue;
            }
            if matches!(comp.kind, Kind::Connector { .. }) {
                // A connector's spare pins are normal: they lead off the board.
                if wires_on[n] == 0 {
                    add(Severity::Info, format!("{} : la borne {} est libre.", name(c, ci), pi + 1), Some(ci));
                }
                continue;
            }
            if wires_on[n] == 0 {
                add(Severity::Warning, format!("{} : la broche {} n'est connectée à rien.", name(c, ci), pi + 1), Some(ci));
            } else {
                add(
                    Severity::Warning,
                    format!("{} : la broche {} est reliée à un fil qui n'aboutit nulle part (un seul composant sur ce réseau).", name(c, ci), pi + 1),
                    Some(ci),
                );
            }
        }
    }

    // Ideal voltage sources / ammeters: parallel or shorted. A battery, each half of a symmetric
    // supply and a regulator output (OUT vs GND, linear or buck) count as ideal sources too.
    let is_v = |k: &Kind| matches!(k, Kind::VoltageSource { .. } | Kind::Ammeter | Kind::Battery { .. } | Kind::SymSupply { .. } | Kind::Regulator { .. } | Kind::BuckRegulator { .. } | Kind::Rail { .. });
    // One edge (component, node a, node b) per ideal source: SymSupply has two (+V/0, 0/-V).
    let source_edges = |k: &Kind, n: &[usize], ci: usize| -> Vec<(usize, usize, usize)> {
        match k {
            Kind::SymSupply { .. } => vec![(ci, n[0], n[1]), (ci, n[1], n[2])],
            Kind::Regulator { .. } | Kind::BuckRegulator { .. } => vec![(ci, n[1], n[2])],
            // A rail is an ideal source from its pin to ground (without a ground symbol the reference is arbitrary: no check).
            Kind::Rail { .. } if net.has_ground => vec![(ci, n[0], 0)],
            Kind::Rail { .. } => vec![],
            _ => vec![(ci, n[0], n[1])],
        }
    };
    let edges = |pred: &dyn Fn(&Kind) -> bool| -> Vec<(usize, usize, usize)> {
        c.components.iter().enumerate().filter(|(_, x)| pred(&x.kind)).flat_map(|(i, x)| source_edges(&x.kind, &net.pin_nodes[i], i)).collect()
    };
    let mut flagged = vec![];
    for (ci, shorted) in cycles(net.node_count, edges(&is_v).into_iter()) {
        if flagged.contains(&ci) {
            continue;
        }
        flagged.push(ci);
        let m = if shorted && matches!(c.components[ci].kind, Kind::Rail { .. }) {
            format!("{} est relié directement à la masse : la source de tension est court-circuitée.", name(c, ci))
        } else if shorted {
            format!("{} est court-circuité (ses deux bornes sont sur le même nœud).", name(c, ci))
        } else if matches!(c.components[ci].kind, Kind::Rail { .. }) {
            format!("{} : plusieurs sources de tension (autre rail, générateur, pile…) sur le même réseau : conflit de tensions idéales.", name(c, ci))
        } else {
            format!("{} est en parallèle avec d'autres sources de tension / ampèremètres : conflit de tensions idéales.", name(c, ci))
        };
        add(Severity::Error, m, Some(ci));
    }
    let with_l = edges(&|k| is_v(k) || matches!(k, Kind::Inductor { .. }));
    for (ci, _) in cycles(net.node_count, with_l.into_iter()) {
        if !flagged.contains(&ci) {
            flagged.push(ci);
            add(Severity::Error, format!("{} ferme une boucle composée uniquement de sources de tension et d'inductances.", name(c, ci)), Some(ci));
        }
    }

    // Capacitor-only cutset: a capacitor terminal with no DC path to ground.
    // shortcut: every pin of a multi-pin part counts as DC-connected (op-amp inputs, gates...); upgrade if false negatives matter.
    if !c.components.is_empty() {
        let mut p: Vec<usize> = (0..net.node_count).collect();
        for (ci, comp) in c.components.iter().enumerate() {
            let n = &net.pin_nodes[ci];
            let groups: Vec<&[usize]> = match comp.kind {
                Kind::Capacitor { .. } | Kind::Electrolytic { .. } | Kind::Voltmeter | Kind::Oscilloscope | Kind::CurrentSource { .. } | Kind::Ground | Kind::Connector { .. } => vec![],
                Kind::Switch { closed: false } | Kind::PushButton { pressed: false } => vec![],
                // relay: coil / contacts (contact may be closed, like a switch; a fuse conducts); optocoupler: LED / transistor or triac
                Kind::Transformer { .. } | Kind::CenterTapTransformer { .. } | Kind::Relay { .. } | Kind::RelaySpdt { .. } | Kind::Optocoupler { .. } | Kind::OptoTriac { .. } => vec![&n[..2], &n[2..]],
                Kind::RelayDpdt { .. } => vec![&n[..2], &n[2..5], &n[5..]],
                _ => vec![&n[..]],
            };
            for g in groups {
                for &x in &g[1..] {
                    let (a, b) = (uf_find(&mut p, g[0]), uf_find(&mut p, x));
                    p[a] = b;
                }
            }
        }
        // A rail is a source to ground: its net has a DC path to node 0.
        for (ci, comp) in c.components.iter().enumerate() {
            if matches!(comp.kind, Kind::Rail { .. }) {
                let (a, b) = (uf_find(&mut p, net.pin_nodes[ci][0]), uf_find(&mut p, 0));
                p[a] = b;
            }
        }
        let g = uf_find(&mut p, 0);
        for (ci, comp) in c.components.iter().enumerate() {
            if matches!(comp.kind, Kind::Capacitor { .. } | Kind::Electrolytic { .. }) && net.pin_nodes[ci].iter().any(|&n| uf_find(&mut p, n) != g) {
                add(
                    Severity::Warning,
                    format!("{} : une borne n'a aucun chemin continu vers la masse (coupe uniquement capacitive), la tension y est indéterminée.", name(c, ci)),
                    Some(ci),
                );
            }
        }
    }

    // Varistor straight across a voltage source: it must clamp only surges, not the normal peak
    // (230 V mains: 325 V peak, a 430 V varistor is right; a 275 V one would conduct every half-wave).
    for (ci, comp) in c.components.iter().enumerate() {
        let Kind::Varistor { volts } = comp.kind else { continue };
        let vn = &net.pin_nodes[ci];
        let peak = c.components.iter().enumerate().filter_map(|(si, s)| match s.kind {
            Kind::VoltageSource { vpp, offset, .. } => {
                let sn = &net.pin_nodes[si];
                ((sn[0] == vn[0] && sn[1] == vn[1]) || (sn[0] == vn[1] && sn[1] == vn[0])).then_some(offset.abs() + vpp / 2.0)
            }
            _ => None,
        });
        if let Some(p) = peak.fold(None, |m: Option<f64>, p| Some(m.map_or(p, |m| m.max(p)))).filter(|&p| p >= volts) {
            add(Severity::Warning, format!("{} : la tension crête de la source ({p:.0} V) dépasse sa tension de varistance ({volts:.0} V), elle conduira en permanence et chauffera.", name(c, ci)), Some(ci));
        }
    }

    // Net labels: a name needs a partner (GND / 0 join the ground net on their own).
    for (ci, comp) in c.components.iter().enumerate() {
        let Kind::NetLabel { name: n, .. } = &comp.kind else { continue };
        let n = n.trim();
        if n.is_empty() {
            add(Severity::Error, format!("{} : l'étiquette n'a pas de nom.", name(c, ci)), Some(ci));
        } else if !matches!(n, "GND" | "0") && c.components.iter().filter(|o| matches!(&o.kind, Kind::NetLabel { name, .. } if name.trim() == n)).count() == 1 {
            add(Severity::Warning, format!("étiquette {n} isolée : aucune autre étiquette du même nom"), Some(ci));
        }
    }

    // Label directions: an Output label needs an Input (or Bidir / plain) partner of the same name, and vice versa.
    // shortcut: names are compared as written (no case folding); a single label is already reported as isolated.
    let mut names: Vec<&str> = c.components.iter().filter_map(|o| if let Kind::NetLabel { name, .. } = &o.kind { Some(name.trim()) } else { None }).collect();
    names.sort();
    names.dedup();
    for n in names.into_iter().filter(|n| !n.is_empty() && !matches!(*n, "GND" | "0")) {
        let dirs: Vec<(usize, LabelDir)> = c.components.iter().enumerate().filter_map(|(i, o)| if let Kind::NetLabel { name, dir } = &o.kind { (name.trim() == n).then_some((i, *dir)) } else { None }).collect();
        let has = |d: LabelDir| dirs.iter().any(|x| x.1 == d);
        let open = |d: LabelDir| dirs.len() > 1 && has(d) && dirs.iter().all(|x| x.1 == d);
        if open(LabelDir::Output) {
            add(Severity::Warning, format!("étiquette {n} : sortie sans entrée du même nom (aucune étiquette « entrée » ne la reçoit)"), dirs.iter().find(|x| x.1 == LabelDir::Output).map(|x| x.0));
        } else if open(LabelDir::Input) {
            add(Severity::Warning, format!("étiquette {n} : entrée sans sortie du même nom (aucune étiquette « sortie » ne l'alimente)"), dirs.iter().find(|x| x.1 == LabelDir::Input).map(|x| x.0));
        }
    }

    // Rails are referenced to ground: without one the 0 V reference is arbitrary.
    if !net.has_ground {
        if let Some(ci) = c.components.iter().position(|o| matches!(o.kind, Kind::Rail { .. })) {
            add(Severity::Warning, format!("{} : aucune masse dans le circuit, un rail est référencé à 0 V (ajoutez une masse).", name(c, ci)), Some(ci));
        }
    }

    // Logic inputs and clocks drive relative to ground: they need a reference.
    let has_source = c.components.iter().any(|k| matches!(k.kind, Kind::VoltageSource { .. } | Kind::Battery { .. } | Kind::SymSupply { .. }));
    if !net.has_ground && !has_source {
        for (ci, comp) in c.components.iter().enumerate() {
            if matches!(comp.kind, Kind::LogicInput { .. } | Kind::Clock { .. }) {
                add(Severity::Warning, format!("{} : aucune référence (pas de masse ni d'autre source), la tension de sortie est indéterminée.", name(c, ci)), Some(ci));
            }
        }
    }

    // Overlapping symbols (bounding boxes shrunk so that neighbours may touch).
    let boxes: Vec<[f32; 4]> = c
        .components
        .iter()
        .map(|k| {
            let (lo, hi) = crate::editor::bbox(&k.kind, k.rot);
            let (x, y) = (k.pos.0 as f32, k.pos.1 as f32);
            [x + lo.x + 0.25, y + lo.y + 0.25, x + hi.x - 0.25, y + hi.y - 0.25]
        })
        .collect();
    for j in 0..boxes.len() {
        for i in 0..j {
            let (a, b) = (boxes[i], boxes[j]);
            if a[0] < b[2] && b[0] < a[2] && a[1] < b[3] && b[1] < a[3] {
                add(Severity::Warning, format!("{} chevauche {}.", name(c, j), name(c, i)), Some(j));
            }
        }
    }

    // Duplicate labels.
    for (j, k) in c.components.iter().enumerate() {
        if !k.label.is_empty() && c.components[..j].iter().any(|o| o.label == k.label) {
            add(Severity::Warning, format!("Le repère « {} » est utilisé par plusieurs composants.", k.label), Some(j));
        }
    }

    v.sort_by_key(|i| i.severity as u8); // stable: errors, then warnings, then infos
    v
}

#[cfg(test)]
mod tests {
    use super::*;
    use circuit::{Component, Wire};

    fn comp(kind: Kind, pos: (i32, i32), rot: u8, label: &str) -> Component {
        Component { kind, pos, rot, label: label.into(), part: None, rating: Default::default(), heatsink: None }
    }
    fn dc() -> Kind {
        Kind::VoltageSource { wave: circuit::Waveform::Dc, vpp: 0.0, offset: 5.0, freq: 0.0, duty: 0.5, phase_deg: 0.0 }
    }
    fn w(a: (i32, i32), b: (i32, i32)) -> Wire {
        Wire { a, b }
    }
    /// V1 - k1 - k2 - back to V1, ground on V1-.
    fn divider(k1: Kind, k2: Kind) -> Circuit {
        Circuit {
            components: vec![comp(dc(), (0, 0), 1, "V1"), comp(k1, (2, -4), 0, "R1"), comp(k2, (6, -4), 0, "R2"), comp(Kind::Ground, (0, 2), 0, "")],
            wires: vec![w((0, -2), (0, -4)), w((8, -4), (8, 2)), w((8, 2), (0, 2))],
        }
    }
    fn r() -> Kind {
        Kind::Resistor { ohms: 1e3 }
    }
    fn msgs(c: &Circuit) -> Vec<String> {
        check(c).into_iter().map(|i| i.message_fr).collect()
    }

    #[test]
    fn valid_circuit_is_clean() {
        assert_eq!(msgs(&divider(r(), r())), Vec::<String>::new());
    }

    #[test]
    fn no_ground_is_allowed() {
        let mut c = divider(r(), r());
        c.components.pop();
        assert_eq!(msgs(&c), Vec::<String>::new());
    }

    #[test]
    fn unconnected_pin() {
        let mut c = divider(r(), r());
        c.components.push(comp(r(), (20, 0), 0, "R3"));
        let i = check(&c);
        assert_eq!(i.iter().filter(|x| x.component == Some(4) && x.message_fr.contains("connectée à rien")).count(), 2);
    }

    #[test]
    fn single_connection_net() {
        let mut c = divider(r(), r());
        c.components.push(comp(r(), (20, 0), 0, "R3"));
        c.wires.push(w((18, 0), (18, -4)));
        assert!(msgs(&c).iter().any(|m| m.contains("un seul composant")));
    }

    #[test]
    fn parallel_and_shorted_sources() {
        let mut c = divider(r(), r());
        c.components.push(comp(dc(), (-4, 0), 1, "V2"));
        c.wires.extend([w((-4, -2), (0, -2)), w((-4, 2), (0, 2))]);
        let i = check(&c);
        assert!(i.iter().any(|x| x.severity == Severity::Error && x.component == Some(4) && x.message_fr.contains("parallèle")));
        let mut c = divider(r(), r());
        c.components.push(comp(dc(), (30, 0), 1, "V2"));
        c.wires.push(w((30, -2), (30, 2)));
        assert!(msgs(&c).iter().any(|m| m.contains("court-circuité")));
    }

    #[test]
    fn source_inductor_loop() {
        let mut c = divider(r(), r());
        c.components.push(comp(Kind::Inductor { henries: 1e-3 }, (-4, 0), 1, "L1"));
        c.wires.extend([w((-4, -2), (0, -2)), w((-4, 2), (0, 2))]);
        let i = check(&c);
        assert!(i.iter().any(|x| x.severity == Severity::Error && x.component == Some(4) && x.message_fr.contains("inductances")));
    }

    #[test]
    fn capacitor_only_cutset() {
        let cap = || Kind::Capacitor { farads: 1e-6 };
        let i = check(&divider(cap(), cap()));
        assert!(i.iter().all(|x| x.severity == Severity::Warning));
        assert!(i.iter().any(|x| x.message_fr.contains("chemin continu")));
        assert!(msgs(&divider(cap(), r())).is_empty());
    }

    #[test]
    fn overlapping_components() {
        let mut c = divider(r(), r());
        c.components.push(comp(r(), (2, -4), 0, "R3"));
        assert!(msgs(&c).iter().any(|m| m.contains("chevauche")));
    }

    #[test]
    fn duplicate_labels() {
        let mut c = divider(r(), r());
        c.components[2].label = "R1".into();
        let i = check(&c);
        assert!(i.iter().any(|x| x.component == Some(2) && x.message_fr.contains("plusieurs composants")));
    }

    #[test]
    fn shorted_battery() {
        let mut c = divider(r(), r());
        c.components.push(comp(Kind::Battery { volts: 9.0, r_int: 0.5 }, (30, 0), 1, "B1"));
        c.wires.push(w((30, -2), (30, 2)));
        assert!(msgs(&c).iter().any(|m| m.contains("B1") && m.contains("court-circuité")));
        // In parallel with the source instead: conflict.
        let mut c = divider(r(), r());
        c.components.push(comp(Kind::Battery { volts: 9.0, r_int: 0.5 }, (-4, 0), 1, "B1"));
        c.wires.extend([w((-4, -2), (0, -2)), w((-4, 2), (0, 2))]);
        assert!(check(&c).iter().any(|x| x.severity == Severity::Error && x.component == Some(4) && x.message_fr.contains("parallèle")));
    }

    #[test]
    fn sym_supply_halves() {
        // Pins +V (0,-3), 0 (2,0), -V (0,3): both halves feed loads, no issue.
        let sym = |p| comp(Kind::SymSupply { volts: 15.0 }, p, 0, "V2");
        let mut c = divider(r(), r());
        c.components.push(sym((30, 0)));
        c.components.push(comp(r(), (36, -3), 0, "R3"));
        c.components.push(comp(r(), (36, 3), 0, "R4"));
        c.wires.extend([w((30, -3), (34, -3)), w((30, 3), (34, 3)), w((38, -3), (40, -3)), w((40, -3), (40, 3)), w((40, 3), (38, 3)), w((32, 0), (40, 0))]);
        assert!(check(&c).iter().all(|x| x.severity == Severity::Warning && !x.message_fr.contains("V2")), "{:?}", msgs(&c));
        // +V tied to -V: the two ideal halves are in parallel.
        c.wires.extend([w((30, -3), (28, -3)), w((28, -3), (28, 3)), w((28, 3), (30, 3))]);
        assert!(check(&c).iter().any(|x| x.severity == Severity::Error && x.message_fr.contains("V2") && x.message_fr.contains("parallèle")));
        // +V tied to the common: the upper half is shorted.
        let mut c = divider(r(), r());
        c.components.push(sym((30, 0)));
        c.wires.extend([w((30, -3), (32, -3)), w((32, -3), (32, 0))]);
        assert!(msgs(&c).iter().any(|m| m.contains("V2") && m.contains("court-circuité")));
    }

    #[test]
    fn regulator_output_is_a_source() {
        // OUT (3,0) / GND (0,2) tied together: shorted output.
        let mut c = divider(r(), r());
        c.components.push(comp(Kind::Regulator { vout: 5.0, dropout: 2.0, iq: 1e-3 }, (30, 0), 0, "U1"));
        c.wires.extend([w((33, 0), (34, 0)), w((34, 0), (34, 2)), w((34, 2), (30, 2))]);
        assert!(msgs(&c).iter().any(|m| m.contains("U1") && m.contains("court-circuité")));
    }

    #[test]
    fn buck_output_is_a_source_and_opto_triac_isolates() {
        let mut c = divider(r(), r());
        c.components.push(comp(Kind::BuckRegulator { vout: 5.0, eff: 0.85 }, (30, 0), 0, "U1"));
        c.wires.extend([w((33, 0), (34, 0)), w((34, 0), (34, 2)), w((34, 2), (30, 2))]);
        assert!(msgs(&c).iter().any(|m| m.contains("U1") && m.contains("court-circuité")));
        // LED (27,-1)/(27,1) across V1, triac MT1 (33,1) / MT2 (33,-1) across a capacitor: no DC path to ground.
        let mut c = divider(r(), r());
        c.components.push(comp(Kind::OptoTriac { ift: 10e-3 }, (30, 0), 0, "U1"));
        c.components.push(comp(Kind::Capacitor { farads: 1e-6 }, (40, 0), 1, "C1"));
        c.wires.extend([w((27, -1), (27, -6)), w((27, -6), (0, -6)), w((0, -6), (0, -4)), w((27, 1), (27, 4)), w((27, 4), (0, 4)), w((0, 4), (0, 2))]);
        c.wires.extend([w((33, -1), (33, -2)), w((33, -2), (40, -2)), w((33, 1), (33, 2)), w((33, 2), (40, 2))]);
        assert!(msgs(&c).iter().any(|m| m.contains("chemin continu")), "triac side isolated from the LED side: {:?}", msgs(&c));
    }

    #[test]
    fn relay_contacts_isolated_from_coil() {
        // Coil across a source, contacts across a capacitor to ground: the contact side keeps its own DC path.
        let relay = Kind::Relay { coil_ohms: 400.0, pull_in: 3.5 };
        let mut c = divider(r(), r());
        c.components.push(comp(relay, (30, 0), 0, "K1"));
        c.components.push(comp(Kind::Capacitor { farads: 1e-6 }, (40, 0), 1, "C1"));
        // Coil (27,-2)/(27,2) across V1; contacts COM (33,2) / NO (33,-2) to the capacitor.
        c.wires.extend([w((27, -2), (27, -6)), w((27, -6), (0, -6)), w((0, -6), (0, -4)), w((27, 2), (27, 4)), w((27, 4), (0, 4)), w((0, 4), (0, 2))]);
        c.wires.extend([w((33, -2), (40, -2)), w((33, 2), (40, 2))]);
        assert!(msgs(&c).iter().any(|m| m.contains("chemin continu")), "contacts are not wired to the coil side: {:?}", msgs(&c));
    }

    #[test]
    fn net_label_rules() {
        let lbl = |n: &str, pos| comp(Kind::NetLabel { name: n.into(), dir: Default::default() }, pos, 0, "");
        let mut c = divider(r(), r());
        c.components.push(lbl("N3", (0, -4)));
        assert!(msgs(&c).iter().any(|m| m == "étiquette N3 isolée : aucune autre étiquette du même nom"));
        c.components.push(lbl("N3", (0, 2)));
        assert!(!msgs(&c).iter().any(|m| m.contains("isolée")), "{:?}", msgs(&c));
        let mut c = divider(r(), r());
        c.components.push(lbl("GND", (0, 2)));
        assert!(!msgs(&c).iter().any(|m| m.contains("isolée")));
        c.components.push(lbl("  ", (0, -4)));
        assert!(check(&c).iter().any(|x| x.severity == Severity::Error && x.message_fr.contains("pas de nom")));
    }

    fn rail(offset: f64) -> Kind {
        Kind::Rail { wave: circuit::Waveform::Dc, vpp: 0.0, offset, freq: 0.0, duty: 0.5, phase_deg: 0.0 }
    }

    #[test]
    fn rail_rules() {
        // A rail feeding a load: R (2,0)-(6,0), ground under its right pin, rail on its left pin.
        let base = |offset| Circuit {
            components: vec![comp(rail(offset), (0, 0), 0, "PWR1"), comp(r(), (4, 0), 0, "R1"), comp(Kind::Ground, (6, 2), 0, "")],
            wires: vec![w((0, 0), (2, 0)), w((6, 0), (6, 2))],
        };
        assert_eq!(msgs(&base(5.0)), Vec::<String>::new());
        // Two rails with different voltages on the same net: error on the second.
        let mut c = base(5.0);
        c.components.push(comp(rail(12.0), (0, -4), 0, "PWR2"));
        c.wires.push(w((0, -4), (0, 0)));
        let i = check(&c);
        assert!(i.iter().any(|x| x.severity == Severity::Error && x.component == Some(3) && x.message_fr.contains("conflit")), "{i:?}");
        // The same rail twice on one net is still two ideal sources in parallel.
        c.components[3].kind = rail(5.0);
        assert!(check(&c).iter().any(|x| x.severity == Severity::Error && x.message_fr.contains("conflit")));
        // A rail wired to ground is a short.
        let mut c = base(5.0);
        c.wires.push(w((0, 0), (0, 4)));
        c.wires.push(w((0, 4), (6, 4)));
        c.wires.push(w((6, 4), (6, 2)));
        assert!(check(&c).iter().any(|x| x.severity == Severity::Error && x.component == Some(0) && x.message_fr.contains("masse")), "{:?}", msgs(&c));
        // No ground symbol: only a warning, never an error.
        let mut c = base(5.0);
        c.components.pop();
        c.wires.pop();
        let i = check(&c);
        assert!(i.iter().all(|x| x.severity == Severity::Warning) && i.iter().any(|x| x.message_fr.contains("aucune masse")), "{i:?}");
    }

    #[test]
    fn label_direction_rules() {
        let lbl = |n: &str, dir, pos| comp(Kind::NetLabel { name: n.into(), dir }, pos, 0, "");
        let base = |a, b| {
            let mut c = divider(r(), r());
            c.components.push(lbl("SIG", a, (0, -4)));
            c.components.push(lbl("SIG", b, (0, 2)));
            c
        };
        let dir_msgs = |c: &Circuit| msgs(c).into_iter().filter(|m| m.contains("sans")).collect::<Vec<_>>();
        assert!(dir_msgs(&base(LabelDir::Output, LabelDir::Input)).is_empty());
        assert!(dir_msgs(&base(LabelDir::Output, LabelDir::Bidir)).is_empty());
        assert!(dir_msgs(&base(LabelDir::Output, LabelDir::Plain)).is_empty());
        assert_eq!(dir_msgs(&base(LabelDir::Output, LabelDir::Output)).len(), 1);
        assert!(dir_msgs(&base(LabelDir::Input, LabelDir::Input))[0].contains("entrée sans sortie"));
    }

    #[test]
    fn logic_parts_need_a_reference() {
        let clk = comp(Kind::Clock { freq: 1e3, vhigh: 5.0 }, (0, 0), 0, "CK1");
        let probe = comp(Kind::LogicProbe, (6, 0), 0, "P1");
        let c = Circuit { components: vec![clk.clone(), probe], wires: vec![w((2, 0), (6, 0))] };
        assert!(msgs(&c).iter().any(|m| m.contains("CK1") && m.contains("référence")), "{:?}", msgs(&c));
        let mut g = c.clone();
        g.components.push(comp(Kind::Ground, (4, 2), 0, ""));
        g.wires.push(w((4, 0), (4, 2)));
        assert!(!msgs(&g).iter().any(|m| m.contains("référence")));
    }

    #[test]
    fn electrolytic_and_spdt_dc_paths() {
        let el = || Kind::Electrolytic { farads: 1e-4, esr: 0.1 };
        assert!(msgs(&divider(el(), el())).iter().any(|m| m.contains("chemin continu")));
        assert!(msgs(&divider(el(), r())).is_empty());
        // SPDT relay: contacts are a separate side, like Relay.
        let mut c = divider(r(), r());
        c.components.push(comp(Kind::RelaySpdt { coil_ohms: 400.0, pull_in: 3.5 }, (30, 0), 0, "K1"));
        c.components.push(comp(Kind::Capacitor { farads: 1e-6 }, (40, 0), 1, "C1"));
        c.wires.extend([w((27, -2), (27, -6)), w((27, -6), (0, -6)), w((0, -6), (0, -4)), w((27, 2), (27, 4)), w((27, 4), (0, 4)), w((0, 4), (0, 2))]);
        c.wires.extend([w((33, -2), (40, -2)), w((33, 2), (40, 2))]);
        assert!(msgs(&c).iter().any(|m| m.contains("chemin continu")), "{:?}", msgs(&c));
    }

    #[test]
    fn connector_free_pins_are_info() {
        let mut c = divider(r(), r());
        c.components.push(comp(Kind::Connector { pins: 3, style: circuit::ConnStyle::Screw }, (20, 0), 0, "X1"));
        c.wires.push(w((20, 0), (8, 0))); // pin 1 (20,0) on the return wire
        let i = check(&c);
        let x1: Vec<_> = i.iter().filter(|x| x.component == Some(4)).collect();
        assert_eq!(x1.len(), 2, "{i:?}");
        assert!(x1.iter().all(|x| x.severity == Severity::Info && x.message_fr.contains("libre")));
        assert_eq!(i.last().map(|x| x.severity), Some(Severity::Info), "infos come last");
    }

    #[test]
    fn varistor_rating_against_the_source() {
        let mains = |vrms: f64| Kind::VoltageSource { wave: circuit::Waveform::Sine, vpp: 2.0 * 2f64.sqrt() * vrms, offset: 0.0, freq: 50.0, duty: 0.5, phase_deg: 0.0 };
        let base = |volts| {
            let mut c = divider(r(), r());
            c.components[0].kind = mains(230.0);
            // Varistor (−6,−2)/(−2,−2)... rot 1 at (-4,0): pins (-4,-2) and (-4,2), wired across V1.
            c.components.push(comp(Kind::Varistor { volts }, (-4, 0), 1, "RV1"));
            c.wires.extend([w((-4, -2), (0, -2)), w((-4, 2), (0, 2))]);
            c
        };
        assert!(msgs(&base(430.0)).is_empty(), "{:?}", msgs(&base(430.0)));
        assert!(msgs(&base(275.0)).iter().any(|m| m.contains("RV1") && m.contains("conduira")));
    }

    #[test]
    fn dpdt_and_center_tap_sides_are_isolated() {
        // DPDT: coil across V1, contact set 2 (COM2 (33,5), NO2 (33,1)) to a capacitor: no DC path to ground.
        let mut c = divider(r(), r());
        c.components.push(comp(Kind::RelayDpdt { coil_ohms: 400.0, pull_in: 3.5, latching: false }, (30, 0), 0, "K1"));
        c.components.push(comp(Kind::Capacitor { farads: 1e-6 }, (40, 3), 1, "C1"));
        c.wires.extend([w((27, -2), (27, -6)), w((27, -6), (0, -6)), w((0, -6), (0, -4)), w((27, 2), (27, 4)), w((27, 4), (0, 4)), w((0, 4), (0, 2))]);
        c.wires.extend([w((33, 1), (40, 1)), w((33, 5), (40, 5))]);
        assert!(msgs(&c).iter().any(|m| m.contains("C1") && m.contains("chemin continu")), "{:?}", msgs(&c));
    }
}
