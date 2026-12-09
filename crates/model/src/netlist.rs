//! Connectivity of a circuit: the boundary the simulator, the ERC and future PCB crates consume.

use crate::{Circuit, Kind, Pos, on_segment};

/// Connectivity of a circuit. Node 0 is ground (the net of any Ground pin, or an
/// isolated ground if the circuit has none). Wires join at their endpoints and at any
/// endpoint or pin lying on another wire's segment (T-junctions).
#[derive(Clone, Debug, PartialEq)]
pub struct Netlist {
    pub node_count: usize,
    /// Component → its pins' nets: `pin_nodes[component index][pin index]` = node.
    pub pin_nodes: Vec<Vec<usize>>,
    /// Net → its pins: `net_pins[node]` = every (component index, pin index) on it, in component order.
    pub net_pins: Vec<Vec<(usize, usize)>>,
    /// Net → its name, if any: "GND" for a grounded node 0, else the first net label on it, else
    /// the first DC rail on it ("+5V", "-12V"). Unnamed nets are None.
    pub names: Vec<Option<String>>,
    /// `wire_nodes[wire index]` = node of that wire.
    pub wire_nodes: Vec<usize>,
    /// True if a Ground symbol fixes node 0; otherwise node 0 is picked automatically.
    pub has_ground: bool,
}

/// Union-find root of `x`, with path halving.
pub fn uf_find(parent: &mut [usize], mut x: usize) -> usize {
    while parent[x] != x {
        parent[x] = parent[parent[x]];
        x = parent[x];
    }
    x
}

impl Circuit {
    pub fn netlist(&self) -> Netlist {
        use std::collections::HashMap;
        // Union-find over points: every pin and wire endpoint.
        let mut idx: HashMap<Pos, usize> = HashMap::new();
        let mut parent: Vec<usize> = Vec::new();
        let mut id = |p: Pos, parent: &mut Vec<usize>| {
            *idx.entry(p).or_insert_with(|| {
                parent.push(parent.len());
                parent.len() - 1
            })
        };
        fn union(parent: &mut [usize], a: usize, b: usize) {
            let (ra, rb) = (uf_find(parent, a), uf_find(parent, b));
            parent[ra] = rb;
        }
        let pins: Vec<Vec<Pos>> = self.components.iter().map(|c| c.pins()).collect();
        let pin_ids: Vec<Vec<usize>> = pins.iter().map(|ps| ps.iter().map(|&p| id(p, &mut parent)).collect()).collect();
        let wire_ids: Vec<(usize, usize)> = self.wires.iter().map(|w| (id(w.a, &mut parent), id(w.b, &mut parent))).collect();
        for &(a, b) in &wire_ids {
            union(&mut parent, a, b);
        }
        // T-junctions: any known point lying on a wire joins it.
        let points: Vec<(Pos, usize)> = idx.iter().map(|(&p, &i)| (p, i)).collect();
        for (w, &(a, _)) in self.wires.iter().zip(&wire_ids) {
            for &(p, i) in &points {
                if on_segment(w.a, w.b, p) {
                    union(&mut parent, a, i);
                }
            }
        }
        // Number nets, ground first.
        let mut node_of: HashMap<usize, usize> = HashMap::new();
        let mut has_ground = false;
        for (c, ids) in self.components.iter().zip(&pin_ids) {
            if c.kind == Kind::Ground {
                node_of.insert(uf_find(&mut parent, ids[0]), 0);
                has_ground = true;
            }
        }
        // Net labels: same name = same net; "GND"/"0" join the ground net.
        let mut by_name: HashMap<&str, usize> = HashMap::new();
        for (c, ids) in self.components.iter().zip(&pin_ids) {
            if let Kind::NetLabel { name, .. } = &c.kind {
                let key = name.trim();
                if key.is_empty() {
                    continue;
                }
                if matches!(key, "GND" | "0") {
                    node_of.entry(uf_find(&mut parent, ids[0])).or_insert(0);
                    has_ground = true;
                }
                match by_name.get(key) {
                    Some(&other) => {
                        let (a, b) = (uf_find(&mut parent, ids[0]), uf_find(&mut parent, other));
                        if a != b {
                            let zero = node_of.get(&a) == Some(&0) || node_of.get(&b) == Some(&0);
                            parent[a] = b;
                            if zero {
                                node_of.insert(b, 0);
                            }
                        }
                    }
                    None => {
                        by_name.insert(key, ids[0]);
                    }
                }
            }
        }
        // No ground symbol: the reference is implicit, like a floating bench supply.
        // Pick the − terminal of the first voltage source, else the first pin.
        if !has_ground {
            let src = self.components.iter().position(|c| matches!(c.kind, Kind::VoltageSource { .. }));
            let first = src.map(|i| pin_ids[i][1]).or_else(|| pin_ids.iter().flatten().next().copied());
            if let Some(i) = first {
                node_of.insert(uf_find(&mut parent, i), 0);
            }
        }
        let mut next = 1;
        let mut node = |i: usize, parent: &mut Vec<usize>| {
            let r = uf_find(parent, i);
            *node_of.entry(r).or_insert_with(|| {
                next += 1;
                next - 1
            })
        };
        let pin_nodes: Vec<Vec<usize>> = pin_ids.iter().map(|ids| ids.iter().map(|&i| node(i, &mut parent)).collect()).collect();
        let wire_nodes = wire_ids.iter().map(|&(a, _)| node(a, &mut parent)).collect();
        let mut net_pins = vec![vec![]; next];
        for (ci, ns) in pin_nodes.iter().enumerate() {
            for (pi, &n) in ns.iter().enumerate() {
                net_pins[n].push((ci, pi));
            }
        }
        let mut names: Vec<Option<String>> = vec![None; next];
        if has_ground {
            names[0] = Some("GND".into());
        }
        for (c, ns) in self.components.iter().zip(&pin_nodes) {
            if let Kind::NetLabel { name, .. } = &c.kind
                && !name.trim().is_empty()
            {
                names[ns[0]].get_or_insert_with(|| name.trim().to_string());
            }
        }
        for (c, ns) in self.components.iter().zip(&pin_nodes) {
            if let Kind::Rail { wave: crate::Waveform::Dc, offset, .. } = c.kind {
                names[ns[0]].get_or_insert_with(|| format!("{offset:+}V"));
            }
        }
        Netlist { node_count: next, pin_nodes, net_pins, names, wire_nodes, has_ground }
    }
}
