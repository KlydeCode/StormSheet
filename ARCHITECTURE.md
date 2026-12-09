# StormSheet architecture

Real-time circuit simulator with a schematic editor (Rust, egui 0.38). Crates:

| Crate | Path | Role |
|---|---|---|
| `stormsheet-model` (`circuit` in dependents) | `crates/model` | Document model. `geometry` (`Pos`, `rotate`, `on_segment`), `kind` (`Kind`: every part and its parameters, pins, names, keywords, catalogue), `circuit` (`Circuit { components, wires }`, serde JSON = file format, `examples/*.json`), `rating` (`Rating`), `netlist` (`Circuit::netlist()` → `Netlist`). |
| `stormsheet-library` (`library`) | `crates/library` | Built-in bank of real parts (`parts()`, `Part`) and SPICE `.model` import (`parse_spice_models`, `SpiceModel`). Depends on model. |
| `stormsheet-sim` (`sim`) | `crates/sim` | Transient simulator. Modified nodal analysis, companion models (trapezoidal, backward Euler on the first step after a change), Newton-Raphson with junction limiting, step cutting on failure, gain continuation for op-amps, event logic for gates/flip-flops/555/relays. Consumes `Netlist`. |
| `stormsheet` | `crates/app` | eframe/egui app: editor, live overlay, scopes, ERC (consumes `Netlist`). |

### Netlist (`model::netlist`), the boundary between schematic and everything downstream

`Circuit::netlist()` unions pins and wire ends (T-junctions, net labels by name, "GND"/"0" labels
join ground) and numbers nets, node 0 = ground. `Netlist` gives: `node_count`; `pin_nodes[comp][pin]`
(component → its pins' nets); `net_pins[net]` (net → its (component, pin) list); `names[net]`
(optional: "GND", first net label, else a DC rail such as "+5V"); `wire_nodes`; `has_ground`.
Union-find helper `uf_find` is shared (sim isolation islands, ERC cycles, overlay wire graph).

### Target layout (restructure in progress)

```
crates/
  model/        data + netlist (done)
  library/      part bank + SPICE import (done)
  sim/          engine/ (MNA, Newton, stepping) + devices/ (per-part stamps)
  schematic/    editor canvas, symbols, chooser (out of app)
  scope/        scope views and measures (out of app)
  app/          shell: windows, panels, files, ERC glue
  footprints/   (future) package footprints for library parts
  pcb/          (future) board model: placement + routing, built from model::Netlist
  pcb-editor/   (future) PCB UI, Proteus-style, consumes model::netlist + footprints
```

## Data flow

```
Editor (circuit + topology_rev / params_rev)
   │  App::sync(), only when a rev changes
   ├─ erc::check(circuit)            → issues (bottom panel; errors block the run)
   ├─ topology changed → Simulator::new(circuit)   (netlist, t=0+ operating point)
   └─ params changed   → Simulator::update_params(circuit)
App::advance(frame dt), every frame while running
   └─ sim.step(h) in chunks until the simulated budget (speed × dt) or 8 ms CPU are spent;
      after each chunk: scopes, probes and the selected part's history are fed
Overlay::paint, every frame
   └─ wire graph + Laplacian inverse cached per topology_rev; per frame one matrix-vector
      product turns pin currents into wire currents (dots), node voltages into colours
```

## Contracts

- `Simulator` (crates/sim/src/lib.rs, top doc): `new`, `update_params`, `step(dt)`, `time`,
  `node_voltage`, `pin_voltage`, `pin_current` (into the pin; sums to 0 except
  `implicit_ground` parts), `state` (fuse/relay/thyristor/motor). Component indices = `circuit.components`.
- `step(dt)` substeps to 50 points per period of the fastest source. Per Newton iteration the
  MNA matrix is rebuilt into preallocated buffers and LU-factored (`lu_factor`, partial pivoting,
  only the pivot row's nonzeros are eliminated). Linear circuits keep the last factors and reuse
  them while the matrix is unchanged (same h, parameters, switch states): one O(n²) solve per step.
- `Editor`: `circuit` is the document; `topology_rev` / `params_rev` say what changed; `show`
  returns the `CanvasView` (grid → screen) used by the overlay.
- `ScopeView::{set_traces, push_multi, push, clear, ui}`: ring buffers + decimation for drawing.
- SI text (`editor/si.rs`): `format_si` for editable values ("4.7kΩ", round-trips with
  `parse_si`); `fmt_si` for measurement readouts (fixed width, "4.70 kΩ").
- ERC (`erc.rs`): pure function of the circuit, messages in French.

## Tests, benchmarks, screenshots

```
cargo test --workspace                                       # unit + physics tests (all examples simulate, behave, pass ERC)
cargo test -p stormsheet shots -- --ignored --nocapture      # offscreen screenshots (egui_kittest + wgpu) → target/shots/*.png
cargo test --release -p stormsheet-sim bench -- --ignored --nocapture        # sim steps/s, every example + 200-part synthetics
cargo test --release -p stormsheet frame_time -- --ignored --nocapture       # App::ui ms/frame on running examples
cargo build --release -p stormsheet
```

Screenshots are produced by `crates/app/src/shots.rs` (`shoot(name, app, size, frames)`,
`with_example(i)`); add a case there for any new screen.
