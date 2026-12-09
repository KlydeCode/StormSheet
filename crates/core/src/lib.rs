//! StormSheet core: the circuit model shared by the simulator and the UI.
//! Positions are integer grid coordinates (1 unit = one grid step). Pin offsets are
//! given for rotation 0 and rotated by `Component::rot` quarter turns (clockwise, y down).

use serde::{Deserialize, Serialize};

mod parts;
pub mod rating;
mod spice;
pub use parts::{Part, parts};
pub use rating::Rating;
pub use spice::{SpiceModel, parse_spice_models};

pub type Pos = (i32, i32);

/// Thermal voltage kT/q at 300 K, used by every junction model.
pub const VT: f64 = 0.025852;

#[derive(Clone, Copy, Debug, PartialEq, Eq, Serialize, Deserialize)]
pub enum Waveform {
    Dc,
    Sine,
    Square,
    Triangle,
    Sawtooth,
    /// White noise, uniformly spread over offset ± vpp/2 (new sample every 1/freq).
    Noise,
}

/// Direction shape of a net label (KiCad global-label style). Purely visual: connectivity is by name.
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq, Serialize, Deserialize)]
pub enum LabelDir {
    #[default]
    Plain,
    Input,
    Output,
    Bidir,
}

/// Look of a `Kind::Connector`: pin header (SIL) or screw terminal block.
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq, Serialize, Deserialize)]
pub enum ConnStyle {
    #[default]
    Sil,
    Screw,
}

#[derive(Clone, Copy, Debug, PartialEq, Eq, Serialize, Deserialize)]
pub enum Gate {
    And,
    Or,
    Not,
    Nand,
    Nor,
    Xor,
    Xnor,
    Buffer,
}

/// Every component the app knows. SI units everywhere (ohm, farad, henry, volt, ampere, hertz, seconds).
#[derive(Clone, Debug, PartialEq, Serialize, Deserialize)]
pub enum Kind {
    Ground,
    Resistor { ohms: f64 },
    /// Pins: A, B, wiper. `pos` in 0..=1 is the wiper position from A.
    Potentiometer { ohms: f64, pos: f64 },
    Capacitor { farads: f64 },
    Inductor { henries: f64 },
    /// Pins: P1+, P1-, P2+, P2-. Ideal coupled inductors, `ratio` = N2/N1, `lp` primary inductance.
    Transformer { lp: f64, ratio: f64 },
    /// Pins: +, -. Like a bench function generator: value(t) = offset + vpp/2 * wave(t), every
    /// wave swings between -1 and +1 (Square: +1 for `duty` of the period). `Dc` uses only `offset`.
    VoltageSource { wave: Waveform, vpp: f64, offset: f64, freq: f64, duty: f64, phase_deg: f64 },
    /// Pins: +, -. Current flows out of + through the external circuit.
    CurrentSource { amps: f64 },
    /// Pins: anode, cathode. SPICE diode: saturation current `is`, emission coefficient `n`,
    /// series resistance `rs` (Ω, 0 = none), reverse breakdown at `bv` (V, 1 mA there, 0 = none).
    Diode {
        is: f64,
        n: f64,
        #[serde(default)]
        rs: f64,
        #[serde(default)]
        bv: f64,
    },
    /// Pins: anode, cathode. Forward drop ~ `vf`; `color` is an RGB hex for drawing.
    Led { vf: f64, color: u32 },
    /// Pins: anode, cathode. Breakdown at `vz` in reverse.
    Zener { vz: f64 },
    /// Pins: C, B, E. Ebers-Moll transport model with Early effect (SPICE Gummel-Poon without
    /// high injection): `beta` = BF, `is` = IS, `br` = BR, `vaf` = VAF (V, 0 = no Early effect).
    Npn {
        beta: f64,
        #[serde(default = "bjt_is")]
        is: f64,
        #[serde(default = "one")]
        br: f64,
        #[serde(default)]
        vaf: f64,
    },
    Pnp {
        beta: f64,
        #[serde(default = "bjt_is")]
        is: f64,
        #[serde(default = "one")]
        br: f64,
        #[serde(default)]
        vaf: f64,
    },
    /// Pins: D, G, S. SPICE level 1 (square law): `vth` = VTO, `k` = KP·W/L in A/V²,
    /// `lambda` = LAMBDA channel-length modulation (1/V). Negative `vth` for PMos.
    NMos {
        vth: f64,
        k: f64,
        #[serde(default)]
        lambda: f64,
    },
    PMos {
        vth: f64,
        k: f64,
        #[serde(default)]
        lambda: f64,
    },
    /// Pins: in+, in-, out. Output saturates at the rails `vpos`/`vneg` (implicit supply).
    OpAmp { gain: f64, vpos: f64, vneg: f64 },
    /// Pins: in1, (in2), out. Inputs are high-impedance, threshold `vhigh/2`, output drives 0 / `vhigh`.
    Logic { gate: Gate, vhigh: f64 },
    /// Pins: D, CLK, Q, /Q. Rising-edge D flip-flop.
    DFlipFlop { vhigh: f64 },
    /// Pins: A, B. Toggled by clicking in the UI.
    Switch { closed: bool },
    /// Pins: A, B. Closed only while held with the mouse.
    PushButton { pressed: bool },
    /// Pins: A, B. Resistive load whose brightness the UI shows from its power.
    Lamp { ohms: f64, watts: f64 },
    /// Pins: +, -. Ideal (infinite impedance).
    Voltmeter,
    /// Pins: +, -. Ideal (zero impedance).
    Ammeter,
    /// Pins: CH1, CH2, COM. Infinite impedance; the UI opens a scope window per instance.
    Oscilloscope,

    // --- Alimentations & puissance ---
    /// Pins: +, -. EMF `volts` behind internal resistance `r_int`.
    Battery { volts: f64, r_int: f64 },
    /// Pins: +V, 0 (common), -V. Two ideal sources: +V = +volts, -V = -volts relative to the common.
    SymSupply { volts: f64 },
    /// Pins: IN, GND, OUT. Linear regulator: OUT − GND = min(vout, IN − GND − dropout); `iq` flows
    /// from IN out of GND. LM317: GND is the ADJ pin, vout 1.25 V, iq = I_ADJ (50 µA). LDO (AMS1117…):
    /// dropout ≤ ~1 V. Negative regulator (79xx, LM337) when vout < 0: OUT − GND = max(vout,
    /// IN − GND + dropout), the load current returns out of IN and `iq` flows from GND out of IN.
    Regulator {
        vout: f64,
        dropout: f64,
        #[serde(default = "reg_iq")]
        iq: f64,
    },
    /// Pins: AC1, AC2, +, -. Four silicon diodes.
    Bridge,
    /// Pins: A, B. Rated current `amps`; melts on an I²t thermal model (never at 1×In, ~10 ms at
    /// 10×In fast "F", ~100 ms when `slow` "T"), then stays open until reset. `state` = 1 when blown.
    Fuse {
        amps: f64,
        #[serde(default)]
        slow: bool,
    },
    /// Pins: coil A, coil B, COM, NO. Contact COM-NO closes when coil voltage magnitude ≥ `pull_in`.
    /// `state` = 1 when energized.
    Relay { coil_ohms: f64, pull_in: f64 },
    /// Pins: +, -. Armature R + L + back-EMF k·ω, rotor inertia `inertia` (kg·m²), constant load
    /// torque `load` (N·m, opposes rotation, 0 = no load). `state` = speed in rad/s.
    DcMotor {
        ohms: f64,
        henries: f64,
        k: f64,
        inertia: f64,
        #[serde(default)]
        load: f64,
    },
    /// Pins: anode, cathode, gate. Latches on with gate current > `igt`, turns off below `ih`.
    /// `state` = 1 when conducting.
    Thyristor { igt: f64, ih: f64 },
    /// Pins: MT2, MT1, gate. Bidirectional thyristor. `state` = 1 when conducting.
    Triac { igt: f64, ih: f64 },
    /// Pins: anode, cathode. Low forward drop (~0.3 V): SPICE `is`, `n`, `rs` as for `Diode`.
    Schottky {
        is: f64,
        #[serde(default = "schottky_n")]
        n: f64,
        #[serde(default)]
        rs: f64,
    },
    /// Pins: D, G, S. Shichman-Hodges JFET, `vp` pinch-off (negative for N).
    NJfet { idss: f64, vp: f64 },
    PJfet { idss: f64, vp: f64 },

    // --- Analogique / circuits intégrés ---
    /// Pins: GND, TRIG, OUT, RESET, CTRL, THR, DIS, VCC (DIP-8 order). Behavioral NE555.
    Timer555,
    /// Pins: in+, in-, out. Output = `vhigh` if in+ > in- else `vlow` (push-pull, ~10 Ω).
    Comparator { vhigh: f64, vlow: f64 },
    /// Pins: in+, in-, out, V+, V-. Op-amp powered by its own supply pins (output clamps to them).
    OpAmp5 { gain: f64 },
    /// Pins: A, B. Butterworth-Van Dyke model resonating at `freq` with quality factor `q`.
    Crystal { freq: f64, q: f64 },
    /// Pins: A, B. Photoresistor: R = r_dark^(1-light) * r_light^light, `light` in 0..=1 (UI slider).
    Ldr { r_dark: f64, r_light: f64, light: f64 },
    /// Pins: A, B. NTC: R = r25 * exp(beta * (1/T - 1/298.15)), `temp_c` set in the UI.
    Thermistor { r25: f64, beta: f64, temp_c: f64 },
    /// Pins: +, -. Resistive load; the UI shows it is active.
    Buzzer { ohms: f64 },
    /// Pins: +, -. Resistive load (8 Ω typical); the UI shows cone excursion.
    Speaker { ohms: f64 },

    // --- Round 4 ---
    /// Pin: the net. Every NetLabel with the same `name` is the same node (no wire needed);
    /// the names "GND" and "0" are the ground net. No electrical stamp.
    NetLabel {
        name: String,
        #[serde(default)]
        dir: LabelDir,
    },
    /// Pins: +, -. Polarized capacitor (ERC warns when reverse-biased in the UI), `esr` (Ω) in series.
    Electrolytic {
        farads: f64,
        #[serde(default = "esr")]
        esr: f64,
    },
    /// Pins: coil A, coil B, COM, NO, NC. Changeover relay: COM-NC at rest, COM-NO when energized
    /// (|V coil| ≥ pull_in, release at 0.5·pull_in). `state` = 1 when energized.
    RelaySpdt { coil_ohms: f64, pull_in: f64 },
    /// Pins: COM, A, B. Changeover switch, COM-A when `to_b` is false; click toggles.
    SwitchSpdt { to_b: bool },
    /// Pins: anode, cathode (LED side), collector, emitter (phototransistor). I_C ≈ ctr · I_LED.
    Optocoupler { ctr: f64 },
    /// Pins: C, G, E. Square-law IGBT (MOS input, bipolar output with ~0.7 V knee).
    Igbt { vth: f64, k: f64 },
    /// Pin: output. Drives 0 / `vhigh` relative to ground through ~10 Ω; click toggles `high`.
    LogicInput { high: bool, vhigh: f64 },
    /// Pin: input. High-impedance logic indicator (UI shows 0 / 1 / Z).
    LogicProbe,
    /// Pin: output. Square 0 / `vhigh` at `freq` relative to ground through ~10 Ω.
    Clock { freq: f64, vhigh: f64 },

    // --- Round 5 ---
    /// Pin: the rail. Single-wire source (KiCad/Proteus power port): ideal voltage between its pin
    /// and ground (node 0), same waveform model as `VoltageSource` (Dc → "+5V" style rail).
    Rail { wave: Waveform, vpp: f64, offset: f64, freq: f64, duty: f64, phase_deg: f64 },

    // --- Round 7 ---
    /// Pins: coil A, coil B, COM1, NO1, NC1, COM2, NO2, NC2. Double changeover relay, both sets
    /// switch together: COMx-NCx at rest, COMx-NOx when energized (|V coil| ≥ pull_in, release at
    /// 0.5·pull_in). `latching`: bistable, set by V coil ≥ pull_in, reset by V coil ≤ −pull_in, holds
    /// unpowered. `state` = 1 when energized (set).
    RelayDpdt {
        coil_ohms: f64,
        pull_in: f64,
        #[serde(default)]
        latching: bool,
    },
    /// Pins: P1, P2, S1, CT, S2. Ideal transformer with a centre-tapped secondary:
    /// V(S1−CT) = V(CT−S2) = `ratio` · V(P1−P2) (turns of one half / primary turns), `lp` primary inductance.
    CenterTapTransformer { lp: f64, ratio: f64 },
    /// Pins: A, B. Metal-oxide varistor (MOV), symmetric: 1 mA at `volts` (the datasheet "varistor
    /// voltage" V1mA), I ∝ V^30 around it, so surges of tens of amps are clamped near 1.3·volts.
    Varistor { volts: f64 },
    /// Pins: A, B. Trigger diode (DB3), symmetric: blocks until |V| ≥ `vbo`, then breaks back to
    /// about vbo − 5 V and conducts until its current falls under 1 mA. `state` = 1 when conducting.
    Diac { vbo: f64 },
    /// Pins 1..=`pins` (1 to 12): pin header or screw terminal block. Each pin is its own net; no
    /// electrical part.
    Connector { pins: u8, style: ConnStyle },
    /// Pins: +, -. Universal (series-wound) motor, runs on AC or DC: field + armature `ohms` and
    /// `henries` in series, back-EMF k·i·ω, torque k·i² (always forward), rotor inertia `inertia`
    /// (kg·m²), constant load torque `load` (N·m). `state` = speed in rad/s.
    UniversalMotor { ohms: f64, henries: f64, k: f64, inertia: f64, load: f64 },

    // --- Round 8 ---
    /// Pins: K, A, REF. Adjustable shunt reference (TL431): sinks K→A whatever current holds
    /// REF − A at `vref`; needs ≥ ~1 mA of cathode current (0.5 mA bias) and V(K−A) above ~0.2 V.
    ShuntRef { vref: f64 },
    /// Pins: IN, GND, OUT. Step-down switching regulator (LM2596), averaged (no ripple):
    /// OUT − GND = min(vout, IN − GND − 1.5 V), input current = P_out / (eff · V_in).
    BuckRegulator { vout: f64, eff: f64 },
    /// Pins: +Vs, OUT, GND. Temperature sensor (LM35): OUT − GND = 10 mV/°C · `temp_c` (0 below
    /// 0 °C) through 0.1 Ω, ~56 µA supply current; fades out below Vs = 4 V.
    TempSensor { temp_c: f64 },
    /// Pins: LED A, LED K, MT1, MT2. Triac-output optocoupler (MOC3021): the triac fires while the
    /// LED current is ≥ `ift` and conducts until its current falls under 100 µA. `state` = 1 when on.
    OptoTriac { ift: f64 },
}

fn bjt_is() -> f64 {
    1e-14
}
fn one() -> f64 {
    1.0
}
fn esr() -> f64 {
    0.1
}
fn reg_iq() -> f64 {
    1e-3
}
fn schottky_n() -> f64 {
    1.05
}

/// Pins of a `Kind::Connector`, one column 2 grid steps apart.
const CONNECTOR_PINS: [Pos; 12] = [(0, 0), (0, 2), (0, 4), (0, 6), (0, 8), (0, 10), (0, 12), (0, 14), (0, 16), (0, 18), (0, 20), (0, 22)];

#[derive(Clone, Debug, PartialEq, Serialize, Deserialize)]
pub struct Component {
    pub kind: Kind,
    pub pos: Pos,
    /// Quarter turns clockwise, 0..4.
    pub rot: u8,
    /// Reference designator shown on the schematic (R1, C2, U3...).
    pub label: String,
    /// Real part reference (a `parts()` name or an imported SPICE model, e.g. "1N4148"); None = generic.
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub part: Option<String>,
    /// Limits checked by the stress evaluation (copied from the part when one is chosen).
    #[serde(default, skip_serializing_if = "Rating::is_empty")]
    pub rating: Rating,
}

#[derive(Clone, Copy, Debug, PartialEq, Eq, Serialize, Deserialize)]
pub struct Wire {
    pub a: Pos,
    pub b: Pos,
}

#[derive(Clone, Debug, Default, PartialEq, Serialize, Deserialize)]
pub struct Circuit {
    pub components: Vec<Component>,
    /// Axis-aligned segments (a.0 == b.0 or a.1 == b.1).
    pub wires: Vec<Wire>,
}

impl Kind {
    /// Pin offsets at rotation 0, in grid units, relative to the component position.
    pub fn pin_offsets(&self) -> &'static [Pos] {
        use Kind::*;
        match self {
            Ground => &[(0, 0)],
            Potentiometer { .. } => &[(-2, 0), (2, 0), (0, -2)],
            Transformer { .. } => &[(-2, -2), (-2, 2), (2, -2), (2, 2)],
            Npn { .. } | Pnp { .. } | NMos { .. } | PMos { .. } => &[(1, -2), (-2, 0), (1, 2)],
            OpAmp { .. } => &[(-3, -1), (-3, 1), (3, 0)],
            Logic { gate: Gate::Not | Gate::Buffer, .. } => &[(-3, 0), (3, 0)],
            Logic { .. } => &[(-3, -1), (-3, 1), (3, 0)],
            DFlipFlop { .. } => &[(-3, -1), (-3, 1), (3, -1), (3, 1)],
            Oscilloscope => &[(-2, -1), (-2, 1), (0, 2)],
            SymSupply { .. } => &[(0, -3), (2, 0), (0, 3)],
            Regulator { .. } => &[(-3, 0), (0, 2), (3, 0)],
            Bridge => &[(0, -3), (0, 3), (3, 0), (-3, 0)],
            Relay { .. } => &[(-3, -2), (-3, 2), (3, 2), (3, -2)],
            Thyristor { .. } | Triac { .. } => &[(-2, 0), (2, 0), (1, 2)],
            NJfet { .. } | PJfet { .. } => &[(1, -2), (-2, 0), (1, 2)],
            Timer555 => &[(-4, 3), (-4, -1), (4, 0), (-4, -3), (-4, 1), (4, 2), (4, -2), (4, -3)],
            Comparator { .. } => &[(-3, -1), (-3, 1), (3, 0)],
            OpAmp5 { .. } => &[(-3, -1), (-3, 1), (3, 0), (0, -2), (0, 2)],
            NetLabel { .. } | LogicProbe | Rail { .. } => &[(0, 0)],
            LogicInput { .. } | Clock { .. } => &[(2, 0)],
            RelaySpdt { .. } => &[(-3, -2), (-3, 2), (3, 2), (3, -2), (3, 0)],
            SwitchSpdt { .. } => &[(-2, 0), (2, -1), (2, 1)],
            Optocoupler { .. } => &[(-3, -1), (-3, 1), (3, -1), (3, 1)],
            Igbt { .. } => &[(1, -2), (-2, 0), (1, 2)],
            // Two RelaySpdt contact columns stacked: NO, NC, COM top to bottom for each set.
            RelayDpdt { .. } => &[(-3, -2), (-3, 2), (3, -1), (3, -5), (3, -3), (3, 5), (3, 1), (3, 3)],
            CenterTapTransformer { .. } => &[(-2, -2), (-2, 2), (2, -2), (2, 0), (2, 2)],
            Connector { pins, .. } => &CONNECTOR_PINS[..(*pins).clamp(1, 12) as usize],
            ShuntRef { .. } => &[(2, 0), (-2, 0), (0, 2)],
            BuckRegulator { .. } => &[(-3, 0), (0, 2), (3, 0)],
            TempSensor { .. } => &[(-3, 0), (3, 0), (0, 2)],
            OptoTriac { .. } => &[(-3, -1), (-3, 1), (3, 1), (3, -1)],
            _ => &[(-2, 0), (2, 0)],
        }
    }

    /// English component name (kept in English even though the UI is French).
    pub fn name(&self) -> &'static str {
        use Kind::*;
        match self {
            Ground => "Ground",
            Resistor { .. } => "Resistor",
            Potentiometer { .. } => "Potentiometer",
            Capacitor { .. } => "Capacitor",
            Inductor { .. } => "Inductor",
            Transformer { .. } => "Transformer",
            VoltageSource { wave: Waveform::Dc, .. } => "DC Voltage Source",
            VoltageSource { .. } if self.mains_rms().is_some_and(|v| v >= 100.0) => "AC Mains",
            VoltageSource { .. } => "Function Generator",
            CurrentSource { .. } => "Current Source",
            Diode { .. } => "Diode",
            Led { .. } => "LED",
            Zener { .. } => "Zener Diode",
            Npn { .. } => "NPN Transistor",
            Pnp { .. } => "PNP Transistor",
            NMos { .. } => "N-channel MOSFET",
            PMos { .. } => "P-channel MOSFET",
            OpAmp { .. } => "Op-Amp",
            Logic { gate, .. } => match gate {
                Gate::And => "AND Gate",
                Gate::Or => "OR Gate",
                Gate::Not => "NOT Gate",
                Gate::Nand => "NAND Gate",
                Gate::Nor => "NOR Gate",
                Gate::Xor => "XOR Gate",
                Gate::Xnor => "XNOR Gate",
                Gate::Buffer => "Buffer",
            },
            DFlipFlop { .. } => "D Flip-Flop",
            Switch { .. } => "Switch (SPST)",
            PushButton { .. } => "Push Button",
            Lamp { .. } => "Lamp",
            Voltmeter => "Voltmeter",
            Ammeter => "Ammeter",
            Oscilloscope => "Oscilloscope",
            Battery { .. } => "Battery",
            SymSupply { .. } => "Dual Supply (±V)",
            Regulator { vout, .. } if *vout < 0.0 => "Negative Voltage Regulator (79xx)",
            Regulator { .. } => "Voltage Regulator (78xx)",
            Bridge => "Bridge Rectifier",
            Fuse { slow: true, .. } => "Fuse (slow-blow T)",
            Fuse { .. } => "Fuse",
            Relay { .. } => "Relay (SPST-NO)",
            DcMotor { .. } => "DC Motor",
            Thyristor { .. } => "Thyristor",
            Triac { .. } => "Triac",
            Schottky { .. } => "Schottky Diode",
            NJfet { .. } => "N-channel JFET",
            PJfet { .. } => "P-channel JFET",
            Timer555 => "555 Timer",
            Comparator { .. } => "Comparator",
            OpAmp5 { .. } => "Op-Amp (powered)",
            Crystal { .. } => "Crystal",
            Ldr { .. } => "Photoresistor (LDR)",
            Thermistor { .. } => "NTC Thermistor",
            Buzzer { .. } => "Buzzer",
            Speaker { .. } => "Speaker",
            NetLabel { .. } => "Net Label",
            Electrolytic { .. } => "Electrolytic Capacitor",
            RelaySpdt { .. } => "Relay (SPDT)",
            SwitchSpdt { .. } => "Switch (SPDT)",
            Optocoupler { .. } => "Optocoupler",
            Igbt { .. } => "IGBT",
            LogicInput { .. } => "Logic Input",
            LogicProbe => "Logic Probe",
            Clock { .. } => "Clock",
            Rail { wave: Waveform::Dc, .. } => "Power Rail",
            Rail { .. } => "Signal Port",
            RelayDpdt { latching: false, .. } => "Relay (DPDT)",
            RelayDpdt { .. } => "Latching Relay (DPDT)",
            CenterTapTransformer { .. } => "Center-Tap Transformer",
            Varistor { .. } => "Varistor (MOV)",
            Diac { .. } => "Diac",
            Connector { style: ConnStyle::Sil, .. } => "Pin Header (SIL)",
            Connector { .. } => "Screw Terminal",
            UniversalMotor { .. } => "Universal Motor",
            ShuntRef { .. } => "Shunt Reference (TL431)",
            BuckRegulator { .. } => "Buck Regulator (LM2596)",
            TempSensor { .. } => "Temperature Sensor (LM35)",
            OptoTriac { .. } => "Triac Optocoupler (MOC3021)",
        }
    }

    /// French search keywords (the UI is French, component names stay English).
    pub fn keywords(&self) -> &'static str {
        use Kind::*;
        match self {
            Ground => "masse terre gnd",
            Resistor { .. } => "résistance resistance",
            Potentiometer { .. } => "potentiomètre résistance variable",
            Capacitor { .. } => "condensateur capacité",
            Electrolytic { .. } => "condensateur chimique électrolytique polarisé",
            Inductor { .. } => "bobine inductance self",
            Transformer { .. } => "transformateur transfo",
            VoltageSource { .. } => "source tension générateur signal gbf sinus carré triangle pwm bruit alimentation secteur 230v alternatif réseau",
            CurrentSource { .. } => "source courant",
            Diode { .. } | Schottky { .. } => "diode redressement",
            Led { .. } => "led diode électroluminescente lumière",
            Zener { .. } => "zener diode référence",
            Npn { .. } | Pnp { .. } => "transistor bipolaire bjt",
            NMos { .. } | PMos { .. } | Igbt { .. } => "transistor mosfet mos puissance",
            NJfet { .. } | PJfet { .. } => "transistor jfet",
            OpAmp { .. } | OpAmp5 { .. } => "aop amplificateur opérationnel ampli",
            Comparator { .. } => "comparateur",
            Logic { .. } => "porte logique et ou non",
            DFlipFlop { .. } => "bascule flip flop mémoire",
            Switch { .. } | SwitchSpdt { .. } => "interrupteur inverseur",
            PushButton { .. } => "bouton poussoir",
            Lamp { .. } => "lampe ampoule",
            Voltmeter => "voltmètre mesure tension",
            Ammeter => "ampèremètre mesure courant",
            Oscilloscope => "oscilloscope oscillo mesure",
            Battery { .. } => "pile batterie accu",
            SymSupply { .. } => "alimentation symétrique",
            Regulator { .. } => "régulateur linéaire 7805 78xx 7905 79xx négatif lm317 lm337 ajustable ldo ams1117 faible chute",
            Bridge => "pont diodes redresseur graetz",
            Fuse { .. } => "fusible protection rapide temporisé lent retardé",
            Relay { .. } | RelaySpdt { .. } => "relais",
            RelayDpdt { .. } => "relais double inverseur 2rt dpdt bistable",
            DcMotor { .. } => "moteur courant continu",
            Thyristor { .. } | Triac { .. } => "thyristor triac scr",
            Timer555 => "temporisateur ne555 timer astable monostable",
            Crystal { .. } => "quartz oscillateur",
            Ldr { .. } => "photorésistance lumière capteur",
            Thermistor { .. } => "thermistance ctn température capteur",
            Buzzer { .. } => "buzzer sonnerie",
            Speaker { .. } => "haut-parleur son",
            NetLabel { .. } => "étiquette label nom réseau liaison",
            Optocoupler { .. } => "optocoupleur isolation",
            LogicInput { .. } => "entrée logique interrupteur niveau",
            LogicProbe => "sonde logique indicateur",
            Clock { .. } => "horloge clock signal carré",
            Rail { .. } => "alimentation rail vcc vdd +5v port source un fil générateur masse référence",
            CenterTapTransformer { .. } => "transformateur point milieu transfo redressement double alternance",
            Varistor { .. } => "varistance mov protection surtension parasurtenseur",
            Diac { .. } => "diac db3 déclenchement gradateur",
            Connector { .. } => "connecteur barrette sécable bornier à vis borne header sil",
            UniversalMotor { .. } => "moteur universel alternatif série collecteur perceuse aspirateur",
            ShuntRef { .. } => "référence tension shunt tl431 zener ajustable régulateur",
            BuckRegulator { .. } => "convertisseur abaisseur buck dc-dc découpage alimentation lm2596 régulateur",
            TempSensor { .. } => "capteur température lm35 thermomètre sonde",
            OptoTriac { .. } => "optotriac optocoupleur triac moc3021 moc3041 isolation secteur commande",
        }
    }

    /// Reference designator prefix (IEC 81346 style).
    pub fn prefix(&self) -> &'static str {
        use Kind::*;
        match self {
            Ground => "GND",
            Resistor { .. } | Potentiometer { .. } => "R",
            Capacitor { .. } => "C",
            Inductor { .. } => "L",
            Transformer { .. } => "T",
            VoltageSource { .. } | CurrentSource { .. } => "V",
            Diode { .. } | Led { .. } | Zener { .. } => "D",
            Npn { .. } | Pnp { .. } | NMos { .. } | PMos { .. } => "Q",
            OpAmp { .. } | Logic { .. } | DFlipFlop { .. } => "U",
            Switch { .. } | PushButton { .. } => "S",
            Lamp { .. } => "LP",
            Voltmeter | Ammeter => "M",
            Oscilloscope => "OSC",
            Battery { .. } | SymSupply { .. } => "V",
            Regulator { .. } | Timer555 | Comparator { .. } | OpAmp5 { .. } => "U",
            Bridge | Schottky { .. } | Thyristor { .. } | Triac { .. } => "D",
            Fuse { .. } => "F",
            Relay { .. } => "K",
            DcMotor { .. } => "M",
            NJfet { .. } | PJfet { .. } => "Q",
            Crystal { .. } => "Y",
            Ldr { .. } | Thermistor { .. } => "R",
            Buzzer { .. } | Speaker { .. } => "LS",
            NetLabel { .. } => "NET",
            Electrolytic { .. } => "C",
            RelaySpdt { .. } => "K",
            SwitchSpdt { .. } => "S",
            Optocoupler { .. } => "U",
            Igbt { .. } => "Q",
            LogicInput { .. } | Clock { .. } => "V",
            LogicProbe => "P",
            Rail { .. } => "PWR",
            RelayDpdt { .. } => "K",
            CenterTapTransformer { .. } => "T",
            Varistor { .. } => "RV",
            Diac { .. } => "D",
            Connector { .. } => "X",
            UniversalMotor { .. } => "M",
            ShuntRef { .. } | BuckRegulator { .. } | TempSensor { .. } | OptoTriac { .. } => "U",
        }
    }

    /// One default-valued instance of every kind, in palette order.
    pub fn catalog() -> Vec<Kind> {
        use Kind::*;
        let src = |wave| VoltageSource { wave, vpp: 10.0, offset: 0.0, freq: 1000.0, duty: 0.5, phase_deg: 0.0 };
        let mut v = vec![
            Ground,
            VoltageSource { wave: Waveform::Dc, vpp: 0.0, offset: 5.0, freq: 0.0, duty: 0.5, phase_deg: 0.0 },
            src(Waveform::Sine),
            src(Waveform::Square),
            src(Waveform::Triangle),
            src(Waveform::Sawtooth),
            CurrentSource { amps: 0.001 },
            Resistor { ohms: 1000.0 },
            Potentiometer { ohms: 10_000.0, pos: 0.5 },
            Capacitor { farads: 1e-6 },
            Inductor { henries: 1e-3 },
            Transformer { lp: 0.1, ratio: 0.5 },
            Diode { is: 1e-14, n: 1.0, rs: 0.0, bv: 0.0 },
            Led { vf: 2.0, color: 0xff2020 },
            Zener { vz: 5.1 },
            Npn { beta: 100.0, is: 1e-14, br: 1.0, vaf: 0.0 },
            Pnp { beta: 100.0, is: 1e-14, br: 1.0, vaf: 0.0 },
            NMos { vth: 2.0, k: 0.02, lambda: 0.0 },
            PMos { vth: -2.0, k: 0.02, lambda: 0.0 },
            OpAmp { gain: 1e5, vpos: 15.0, vneg: -15.0 },
        ];
        for gate in [Gate::And, Gate::Or, Gate::Not, Gate::Nand, Gate::Nor, Gate::Xor, Gate::Xnor, Gate::Buffer] {
            v.push(Logic { gate, vhigh: 5.0 });
        }
        v.extend([
            DFlipFlop { vhigh: 5.0 },
            Switch { closed: false },
            PushButton { pressed: false },
            Lamp { ohms: 100.0, watts: 0.5 },
            Voltmeter,
            Ammeter,
            Oscilloscope,
            Battery { volts: 9.0, r_int: 0.5 },
            SymSupply { volts: 15.0 },
            Regulator { vout: 5.0, dropout: 2.0, iq: 1e-3 },
            Regulator { vout: -5.0, dropout: 2.0, iq: 1e-3 },
            Bridge,
            Fuse { amps: 1.0, slow: false },
            Fuse { amps: 1.0, slow: true },
            Relay { coil_ohms: 400.0, pull_in: 3.5 },
            DcMotor { ohms: 2.0, henries: 1e-3, k: 0.01, inertia: 1e-6, load: 0.0 },
            Thyristor { igt: 1e-3, ih: 5e-3 },
            Triac { igt: 5e-3, ih: 10e-3 },
            Schottky { is: 1e-8, n: 1.05, rs: 0.0 },
            NJfet { idss: 0.01, vp: -2.0 },
            PJfet { idss: 0.01, vp: 2.0 },
            Timer555,
            Comparator { vhigh: 5.0, vlow: 0.0 },
            OpAmp5 { gain: 1e5 },
            Crystal { freq: 32_768.0, q: 10_000.0 },
            Ldr { r_dark: 1e6, r_light: 100.0, light: 0.5 },
            Thermistor { r25: 10_000.0, beta: 3950.0, temp_c: 25.0 },
            Buzzer { ohms: 100.0 },
            Speaker { ohms: 8.0 },
            NetLabel { name: "N1".into(), dir: LabelDir::Plain },
            NetLabel { name: "IN".into(), dir: LabelDir::Input },
            NetLabel { name: "OUT".into(), dir: LabelDir::Output },
            Rail { wave: Waveform::Dc, vpp: 0.0, offset: 5.0, freq: 0.0, duty: 0.5, phase_deg: 0.0 },
            Rail { wave: Waveform::Dc, vpp: 0.0, offset: -12.0, freq: 0.0, duty: 0.5, phase_deg: 0.0 },
            Rail { wave: Waveform::Sine, vpp: 10.0, offset: 0.0, freq: 1000.0, duty: 0.5, phase_deg: 0.0 },
            Rail { wave: Waveform::Square, vpp: 5.0, offset: 2.5, freq: 1000.0, duty: 0.5, phase_deg: 0.0 },
            Electrolytic { farads: 100e-6, esr: 0.1 },
            RelaySpdt { coil_ohms: 400.0, pull_in: 3.5 },
            SwitchSpdt { to_b: false },
            Optocoupler { ctr: 1.0 },
            Igbt { vth: 5.0, k: 1.0 },
            LogicInput { high: false, vhigh: 5.0 },
            LogicProbe,
            Clock { freq: 1000.0, vhigh: 5.0 },
            // AC mains preset: 230 V rms, 50 Hz.
            VoltageSource { wave: Waveform::Sine, vpp: 2.0 * 230.0 * std::f64::consts::SQRT_2, offset: 0.0, freq: 50.0, duty: 0.5, phase_deg: 0.0 },
            RelayDpdt { coil_ohms: 400.0, pull_in: 3.5, latching: false },
            RelayDpdt { coil_ohms: 400.0, pull_in: 3.5, latching: true },
            CenterTapTransformer { lp: 10.0, ratio: 0.05 },
            Varistor { volts: 430.0 },
            Diac { vbo: 32.0 },
            Connector { pins: 2, style: ConnStyle::Sil },
            Connector { pins: 4, style: ConnStyle::Sil },
            Connector { pins: 2, style: ConnStyle::Screw },
            Connector { pins: 3, style: ConnStyle::Screw },
            UniversalMotor { ohms: 8.0, henries: 0.05, k: 0.02, inertia: 1e-4, load: 0.2 },
            ShuntRef { vref: 2.495 },
            BuckRegulator { vout: 5.0, eff: 0.85 },
            TempSensor { temp_c: 25.0 },
            OptoTriac { ift: 10e-3 },
        ]);
        v
    }

    /// RMS voltage of a sine source at mains frequency (offset 0, 50 or 60 Hz), shown as "230 V~ 50 Hz".
    pub fn mains_rms(&self) -> Option<f64> {
        match self {
            Kind::VoltageSource { wave: Waveform::Sine, vpp, offset, freq, .. } if *offset == 0.0 && (*freq == 50.0 || *freq == 60.0) => Some(vpp / (2.0 * std::f64::consts::SQRT_2)),
            _ => None,
        }
    }
}

/// Rotate a grid offset by `rot` quarter turns clockwise (screen coordinates, y down).
pub fn rotate(p: Pos, rot: u8) -> Pos {
    match rot % 4 {
        0 => p,
        1 => (-p.1, p.0),
        2 => (-p.0, -p.1),
        _ => (p.1, -p.0),
    }
}

impl Component {
    pub fn pins(&self) -> Vec<Pos> {
        self.kind
            .pin_offsets()
            .iter()
            .map(|&o| {
                let r = rotate(o, self.rot);
                (self.pos.0 + r.0, self.pos.1 + r.1)
            })
            .collect()
    }
}

/// Connectivity of a circuit. Node 0 is ground (the net of any Ground pin, or an
/// isolated ground if the circuit has none). Wires join at their endpoints and at any
/// endpoint or pin lying on another wire's segment (T-junctions).
#[derive(Clone, Debug, PartialEq)]
pub struct Netlist {
    pub node_count: usize,
    /// `pin_nodes[component index][pin index]` = node.
    pub pin_nodes: Vec<Vec<usize>>,
    /// `wire_nodes[wire index]` = node of that wire.
    pub wire_nodes: Vec<usize>,
    /// True if a Ground symbol fixes node 0; otherwise node 0 is picked automatically.
    pub has_ground: bool,
}

/// True if `p` lies on the axis-aligned segment `a`-`b`, ends included (never for a diagonal one).
pub fn on_segment(a: Pos, b: Pos, p: Pos) -> bool {
    (a.0 == b.0 || a.1 == b.1) && p.0 >= a.0.min(b.0) && p.0 <= a.0.max(b.0) && p.1 >= a.1.min(b.1) && p.1 <= a.1.max(b.1)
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
        let pin_nodes = pin_ids.iter().map(|ids| ids.iter().map(|&i| node(i, &mut parent)).collect()).collect();
        let wire_nodes = wire_ids.iter().map(|&(a, _)| node(a, &mut parent)).collect();
        Netlist { node_count: next, pin_nodes, wire_nodes, has_ground }
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    fn comp(kind: Kind, pos: Pos, rot: u8) -> Component {
        Component { kind, pos, rot, label: String::new(), part: None, rating: Rating::NONE }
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
        };
        let n = c.netlist();
        assert_eq!(n.pin_nodes[0][1], n.pin_nodes[1][0]); // VCC joins R1.2 and R2.1
        assert_eq!(n.pin_nodes[0][0], 0); // GND label is ground
        assert!(n.has_ground);
        assert_ne!(n.pin_nodes[1][1], n.pin_nodes[0][1]);
        assert_eq!(n.node_count, 3);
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
        let c = Circuit { components: vec![comp(k(3), (0, 0), 0)], wires: vec![] };
        let n = c.netlist();
        assert_eq!(n.node_count, 3);
        let mut p = n.pin_nodes[0].clone();
        p.dedup();
        assert_eq!(p.len(), 3);
    }

    #[test]
    fn serde_roundtrip() {
        let c = Circuit { components: Kind::catalog().into_iter().map(|k| comp(k, (0, 0), 0)).collect(), wires: vec![] };
        let s = serde_json::to_string(&c).unwrap();
        assert_eq!(serde_json::from_str::<Circuit>(&s).unwrap(), c);
    }
}
