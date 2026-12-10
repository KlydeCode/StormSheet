//! Oscilloscope view, one mode, bench-scope look: a 10 x 8 division screen with readouts on its
//! edges, a compact toolbar (Run/Stop, Single, Auto-set, Temporel/XY/FFT), one row per channel,
//! timebase + trigger in one row, advanced settings collapsed, then a measurement table.
//! Contract: `ScopeView::{set_traces, push_multi, push, clear, ui}`. Everything numeric is in pure fns (tested below).

use egui::{Align2, Color32, FontId, Pos2, Rect, RichText, Sense, Shape, Stroke, StrokeKind, pos2, vec2};
use rustfft::{FftPlanner, num_complex::Complex};
use std::collections::VecDeque;

use ui_common::icons::ph;
use ui_common::theme;
pub use ui_common::si::fmt_si;

const CAP: usize = 1 << 16;
const NPTS: usize = 2048; // uniform resampling size for measures
const FFT_N: usize = 8192; // FFT size; the spectrum covers 100 divisions (10 screens) of time
const TAIL: usize = 4096; // samples used by auto-set / auto-range
const POS_MAX: f64 = 20.0; // vertical position range, divisions

// ---------------------------------------------------------------- pure functions

/// Sequence `m * 10^e` for each mantissa `m`, decades `lo_exp..=hi_exp`, up to `last`.
fn steps(lo_exp: i32, hi_exp: i32, mantissas: &[f64], last: f64) -> Vec<f64> {
    let mut v = Vec::new();
    for e in lo_exp..=hi_exp {
        for m in mantissas {
            let x = m * 10f64.powi(e);
            if x <= last * 1.0000001 {
                v.push(x);
            }
        }
    }
    v
}

/// True when the signal crosses `level` between `a` (previous) and `b` in the given direction.
fn crosses(a: f64, b: f64, level: f64, rising: bool) -> bool {
    if rising { a < level && b >= level } else { a > level && b <= level }
}

/// Indices `i` where the signal crosses `level` between `v[i-1]` and `v[i]`.
#[cfg(test)]
pub fn trigger_indices(v: &[f64], level: f64, rising: bool) -> impl Iterator<Item = usize> + '_ {
    (1..v.len()).filter(move |&i| crosses(v[i - 1], v[i], level, rising))
}

/// Resample (t, v) linearly on `n` uniform points over [t0, t1]; clamps outside the data.
pub fn resample(t: &[f64], v: &[f64], t0: f64, t1: f64, n: usize) -> Vec<f64> {
    if t.is_empty() || n < 2 {
        return Vec::new();
    }
    let mut j = 0;
    (0..n)
        .map(|k| {
            let tk = t0 + (t1 - t0) * k as f64 / (n - 1) as f64;
            while j + 1 < t.len() && t[j + 1] < tk {
                j += 1;
            }
            if j + 1 >= t.len() || tk <= t[j] {
                return v[j];
            }
            v[j] + (v[j + 1] - v[j]) * (tk - t[j]) / (t[j + 1] - t[j])
        })
        .collect()
}

#[derive(Default, Clone, Debug)]
pub struct Measures {
    pub vpp: f64,
    pub vmax: f64,
    pub vmin: f64,
    pub vmean: f64,
    pub vrms: f64,
    pub freq: Option<f64>,
    pub period: Option<f64>,
    pub duty: Option<f64>,
    /// Number of whole periods the mean / RMS were computed over (0 = whole record).
    pub periods: usize,
}

/// Measures of uniformly sampled data (step `dt`). Frequency / duty use mid-level crossings with
/// a ±10 % hysteresis; mean and RMS are taken over the whole number of periods between the first
/// and last rising crossings, so a partial period does not bias them.
pub fn measures(v: &[f64], dt: f64) -> Measures {
    if v.is_empty() {
        return Measures::default();
    }
    let vmax = v.iter().cloned().fold(f64::NEG_INFINITY, f64::max);
    let vmin = v.iter().cloned().fold(f64::INFINITY, f64::min);
    let stats = |s: &[f64]| {
        let n = s.len() as f64;
        (s.iter().sum::<f64>() / n, (s.iter().map(|x| x * x).sum::<f64>() / n).sqrt())
    };
    let (vmean, vrms) = stats(v);
    let mut m = Measures { vpp: vmax - vmin, vmax, vmin, vmean, vrms, ..Default::default() };
    if m.vpp < 1e-12 {
        return m;
    }
    let (mid, h) = ((vmax + vmin) / 2.0, 0.1 * m.vpp);
    // Crossing positions in fractional sample indices.
    let (mut r, mut f) = (Vec::new(), Vec::new());
    let (mut high, mut up, mut dn) = (None::<bool>, None, None);
    for i in 1..v.len() {
        let (a, b) = (v[i - 1], v[i]);
        let x = (i - 1) as f64 + (mid - a) / (b - a);
        if a < mid && b >= mid {
            up = Some(x);
        } else if a >= mid && b < mid {
            dn = Some(x);
        }
        if b >= mid + h && high != Some(true) {
            if high == Some(false) {
                r.extend(up);
            }
            high = Some(true);
        } else if b <= mid - h && high != Some(false) {
            if high == Some(true) {
                f.extend(dn);
            }
            high = Some(false);
        }
    }
    if r.len() >= 2 {
        let p = (r[r.len() - 1] - r[0]) / (r.len() - 1) as f64;
        m.period = Some(p * dt);
        m.freq = Some(1.0 / (p * dt));
        let (i0, i1) = (r[0].round() as usize, (r[r.len() - 1].round() as usize).min(v.len()));
        if i1 > i0 {
            (m.vmean, m.vrms) = stats(&v[i0..i1]);
            m.periods = r.len() - 1;
        }
        let duties: Vec<f64> = r
            .windows(2)
            .filter_map(|w| f.iter().find(|&&x| x > w[0] && x < w[1]).map(|x| (x - w[0]) / (w[1] - w[0])))
            .collect();
        if !duties.is_empty() {
            m.duty = Some(duties.iter().sum::<f64>() / duties.len() as f64);
        }
    }
    m
}

/// Hann-windowed amplitude spectrum, bins 0..=n/2; a sine of amplitude A peaks near A.
pub fn fft_mag(v: &[f64]) -> Vec<f64> {
    let n = v.len();
    if n < 4 {
        return Vec::new();
    }
    let w: Vec<f64> = (0..n).map(|i| 0.5 - 0.5 * (std::f64::consts::TAU * i as f64 / n as f64).cos()).collect();
    let wsum: f64 = w.iter().sum();
    let mut buf: Vec<Complex<f64>> = v.iter().zip(&w).map(|(x, w)| Complex::new(x * w, 0.0)).collect();
    FftPlanner::<f64>::new().plan_fft_forward(n).process(&mut buf);
    buf[..=n / 2].iter().map(|c| 2.0 * c.norm() / wsum).collect()
}

/// Spectral peaks (local maxima above -40 dB of the largest, DC ignored), largest first, at most `max`.
pub fn fft_peaks(mag: &[f64], max: usize) -> Vec<usize> {
    let top = mag.iter().skip(1).cloned().fold(0.0, f64::max);
    let mut p: Vec<usize> = (1..mag.len().saturating_sub(1))
        .filter(|&i| mag[i] > mag[i - 1] && mag[i] >= mag[i + 1] && mag[i] > top * 0.01)
        .collect();
    p.sort_by(|&a, &b| mag[b].total_cmp(&mag[a]));
    p.truncate(max);
    p
}

/// Cursor placement: first click sets A, second sets B, then the nearest one moves.
pub fn place_cursor(c: [Option<f64>; 2], t: f64) -> [Option<f64>; 2] {
    match c {
        [Some(a), Some(b)] => if (t - a).abs() <= (t - b).abs() { [Some(t), Some(b)] } else { [Some(a), Some(t)] },
        [Some(a), None] => [Some(a), Some(t)],
        _ => [Some(t), None],
    }
}

/// "2m", "500 µV", "1.5" -> value (SI prefix honored, unit ignored).
fn parse_scaled(s: &str) -> Option<f64> {
    let s = s.trim();
    let end = s.find(|c: char| !(c.is_ascii_digit() || matches!(c, '.' | ',' | '-' | '+'))).unwrap_or(s.len());
    let x: f64 = s[..end].replace(',', ".").parse().ok()?;
    let mult = match s[end..].trim_start().chars().next() {
        Some('p') => 1e-12,
        Some('n') => 1e-9,
        Some('u' | 'µ') => 1e-6,
        Some('m') => 1e-3,
        Some('k') => 1e3,
        Some('M') => 1e6,
        _ => 1.0,
    };
    Some(x * mult)
}

/// Index of the value of `list` closest to `x` (log scale).
fn nearest(list: &[f64], x: f64) -> usize {
    let lx = x.abs().max(1e-18).ln();
    (0..list.len()).min_by(|&a, &b| (list[a].ln() - lx).abs().total_cmp(&(list[b].ln() - lx).abs())).unwrap_or(0)
}

/// Vertical setting (V/div index, position in div) showing values `lo..=hi`: a varying signal fills
/// 2.4-6 divisions around the center; a flat one stays at 1.2-3 divisions above the ground marker.
pub fn fit_channel(lo: f64, hi: f64, vdivs: &[f64]) -> (usize, f64) {
    let (mid, vpp) = ((lo + hi) / 2.0, hi - lo);
    let pick = |ok: &dyn Fn(f64) -> bool| vdivs.iter().position(|&v| ok(v)).unwrap_or(vdivs.len() - 1);
    if vpp <= 0.02 * mid.abs() || vpp < 1e-9 {
        if mid.abs() < 1e-6 {
            return (nearest(vdivs, 1.0), 0.0);
        }
        return (pick(&|v| mid.abs() / v <= 3.0), 0.0);
    }
    let i = pick(&|v| vpp / v <= 6.0 && mid.abs() / v <= POS_MAX);
    (i, (-mid / vdivs[i]).clamp(-POS_MAX, POS_MAX))
}

pub struct Auto {
    /// Per channel (None = channel off): V/div index and position.
    pub fit: Vec<Option<(usize, f64)>>,
    /// Per channel: displayed min / max (mean removed in AC coupling).
    pub range: Vec<Option<(f64, f64)>>,
    pub tdiv: Option<usize>,
    pub period: Option<f64>,
    pub level: f64,
    /// Raw min / max of the trigger source.
    pub trig_range: (f64, f64),
}

/// Autoset from recent samples `[t, v0, v1, ...]`: every channel fitted (see `fit_channel`),
/// timebase showing 2-4 periods of the trigger source (needs time/div steps at most 2x apart),
/// trigger at its mid-level. Without a period the screen spans the samples. None: no signal yet.
pub fn compute_autoset(w: &[&Row], on: &[bool], ac: &[bool], trig_src: usize, vdivs: &[f64], tdivs: &[f64]) -> Option<Auto> {
    let n = on.len();
    let trig_src = trig_src.min(n.saturating_sub(1));
    let npts = w.len().max(NPTS);
    let ms: Vec<Option<Measures>> = (0..n)
        .map(|k| on[k].then(|| ScopeView::uniform(w, k, f64::NEG_INFINITY, f64::INFINITY, npts)).flatten().map(|(d, dt)| measures(&d, dt)))
        .collect();
    if ms.iter().flatten().all(|m| m.vmax.abs().max(m.vmin.abs()) < 1e-9) {
        return None;
    }
    let range: Vec<Option<(f64, f64)>> =
        ms.iter().zip(ac).map(|(m, &ac)| m.as_ref().map(|m| if ac { (m.vmin - m.vmean, m.vmax - m.vmean) } else { (m.vmin, m.vmax) })).collect();
    let fit = range.iter().map(|r| r.map(|(lo, hi)| fit_channel(lo, hi, vdivs))).collect();
    let src = ms[trig_src].as_ref().or(ms.iter().flatten().next())?;
    let period = src.period.or_else(|| ms.iter().flatten().find_map(|m| m.period));
    let tdiv = match period {
        Some(p) => Some(tdivs.iter().rposition(|&t| 10.0 * t <= 4.0 * p).unwrap_or(0)),
        None => {
            let span = w.last()?[0] - w.first()?[0];
            (span > 0.0).then(|| tdivs.iter().position(|&t| 10.0 * t >= span).unwrap_or(tdivs.len() - 1))
        }
    };
    Some(Auto { fit, range, tdiv, period, level: (src.vmax + src.vmin) / 2.0, trig_range: (src.vmin, src.vmax) })
}

/// Min/max decimation: more than 2 points per pixel column collapse to the column's extremes
/// (kept in time order), so spikes survive.
fn decimate(pts: Vec<Pos2>, width: f32) -> Vec<Pos2> {
    if pts.len() as f32 <= 2.0 * width {
        return pts;
    }
    let mut out = Vec::with_capacity(2 * width as usize + 4);
    let mut i = 0;
    while i < pts.len() {
        let col = pts[i].x.floor();
        let j = i + pts[i..].iter().take_while(|q| q.x.floor() == col).count();
        let (mut lo, mut hi) = (i, i);
        for k in i..j {
            if pts[k].y < pts[lo].y { lo = k }
            if pts[k].y > pts[hi].y { hi = k }
        }
        out.push(pts[lo.min(hi)]);
        if lo != hi { out.push(pts[lo.max(hi)]); }
        i = j;
    }
    out
}

const HELP: &str = "Oscilloscope : chaque courbe est tracée sur un écran de 10 divisions (temps) sur 8 (tension ou courant).\n\
• Marche / Arrêt : fige ou relance l'affichage (la simulation continue).\n\
• Unique : attend le prochain déclenchement, le capture puis s'arrête.\n\
• Auto : règle V/div, position, base de temps et déclenchement sur le signal, puis garde les courbes \
dans l'écran tant que vous ne changez pas un réglage à la main.\n\
• Une ligne par voie : affichage, V/div (glisser ou taper « 2m »), position, couplage DC/AC.\n\
• Clic ou glisser sur l'écran : curseurs A et B (ΔT, 1/ΔT, ΔV dans le tableau des mesures).\n\
• Repères : à gauche le zéro de chaque voie, à droite le niveau de déclenchement (T), en haut l'instant de déclenchement.";

// ---------------------------------------------------------------- state

#[derive(Clone, Copy, PartialEq)]
enum Mode { Temps, Xy, Fft }

/// A named signal shown by a multi-trace scope ("V(R1)", unit "V"; "I(R1)", unit "A").
#[derive(Clone, Debug, PartialEq)]
pub struct Trace {
    pub name: String,
    pub unit: &'static str,
}

#[derive(Clone)]
struct Channel {
    on: bool,
    vdiv: usize, // index in vdivs()
    pos: f64,    // vertical position of the zero, divisions from the center
    ac: bool,
}

impl Channel {
    fn new() -> Self { Self { on: true, vdiv: 18, pos: 0.0, ac: false } } // 1 unit/div
}

type Row = Vec<f64>; // [t, v0, v1, ...]

pub const MAX_TRACES: usize = 8;

pub struct ScopeView {
    buf: VecDeque<Row>,
    traces: Vec<Trace>,
    ch: Vec<Channel>,
    mode: Mode,
    tdiv: usize,
    trig_src: usize,
    trig_level: f64,
    rising: bool,
    normal: bool,      // trigger mode Normal (hold when no trigger) instead of Auto (free run)
    single: bool,      // armed for one capture
    triggered: bool,   // last update found a trigger
    running: bool,
    arm_t: f64,        // Single: only triggers after this time
    left: Option<f64>, // left edge time of the displayed window
    fft_src: usize,
    fft_db: bool,
    xy: [usize; 2],
    auto_done: bool,
    auto_range: bool, // keep traces on screen (cleared by any manual scale change)
    cursors: [Option<f64>; 2],
}

fn rows_in(buf: &VecDeque<Row>, left: f64, right: f64) -> Vec<&Row> {
    let i0 = buf.partition_point(|s| s[0] < left).saturating_sub(1);
    let i1 = (buf.partition_point(|s| s[0] <= right) + 1).min(buf.len());
    buf.range(i0..i1).collect()
}

fn default_traces() -> Vec<Trace> {
    ["CH1", "CH2"].map(|n| Trace { name: n.into(), unit: "V" }).to_vec()
}

impl Default for ScopeView {
    fn default() -> Self {
        Self {
            buf: VecDeque::new(),
            traces: default_traces(),
            ch: vec![Channel::new(); 2],
            mode: Mode::Temps,
            tdiv: 16, // 1 ms/div
            trig_src: 0,
            trig_level: 0.0,
            rising: true,
            normal: false,
            single: false,
            triggered: false,
            running: true,
            arm_t: f64::NEG_INFINITY,
            left: None,
            fft_src: 0,
            fft_db: true,
            xy: [0, 1],
            auto_done: false,
            auto_range: true,
            cursors: [None; 2],
        }
    }
}

trait Named { fn named(self, name: &str) -> Self; }
impl Named for egui::Response {
    /// Accessible name for a label-less widget.
    fn named(self, name: &str) -> Self {
        self.widget_info(|| egui::WidgetInfo::labeled(egui::Role::ComboBox, true, name));
        self
    }
}

/// Classic bench-scope channel colors (yellow, cyan, magenta, green, ...); darker on a light screen.
fn trace_color(k: usize, dark: bool) -> Color32 {
    const D: [(u8, u8, u8); MAX_TRACES] = [(255, 214, 0), (0, 220, 255), (255, 110, 200), (120, 230, 100), (255, 140, 40), (130, 160, 255), (255, 90, 90), (210, 210, 210)];
    const L: [(u8, u8, u8); MAX_TRACES] = [(176, 120, 0), (0, 125, 175), (190, 30, 140), (30, 135, 50), (205, 90, 0), (50, 80, 210), (200, 30, 30), (90, 90, 90)];
    let (r, g, b) = if dark { D } else { L }[k % MAX_TRACES];
    Color32::from_rgb(r, g, b)
}

/// Colors of the scope screen (always a "screen", dark or light paper).
struct Scr { bezel: Color32, bg: Color32, grid: Color32, axis: Color32, text: Color32, dim: Color32, dark: bool }

fn scr(dark: bool) -> Scr {
    if dark {
        Scr { bezel: Color32::from_rgb(24, 27, 33), bg: Color32::from_rgb(7, 9, 12), grid: Color32::from_white_alpha(20), axis: Color32::from_white_alpha(70), text: Color32::from_rgb(220, 224, 230), dim: Color32::from_rgb(140, 148, 160), dark }
    } else {
        Scr { bezel: Color32::from_rgb(226, 228, 232), bg: Color32::WHITE, grid: Color32::from_black_alpha(26), axis: Color32::from_black_alpha(90), text: Color32::from_rgb(25, 28, 34), dim: Color32::from_rgb(95, 100, 110), dark }
    }
}

fn row_ok(w: &[&Row], k: usize) -> bool { w.first().is_some_and(|r| r.len() > 1 + k) }

/// FFT result for the panel and the screen.
struct Spectrum { k: usize, mag: Vec<f64>, df: f64, peaks: Vec<usize> }

impl ScopeView {
    /// Replace the channels by these named traces (max 8). Same list: nothing changes.
    /// The app calls it when the probed set changes; `push_multi` then gets one value per trace.
    pub fn set_traces(&mut self, mut traces: Vec<Trace>) {
        traces.truncate(MAX_TRACES);
        if traces == self.traces {
            return;
        }
        self.ch = vec![Channel::new(); traces.len()];
        self.traces = traces;
        self.trig_src = 0;
        self.fft_src = 0;
        self.xy = [0, 1];
        self.auto_done = false;
        self.auto_range = true;
        self.clear();
    }

    /// One sample for every trace given to `set_traces`, in the same order.
    pub fn push_multi(&mut self, t: f64, values: &[f64]) {
        if self.buf.back().is_some_and(|s| t < s[0]) {
            self.clear(); // simulation restarted
        }
        if self.buf.len() == CAP {
            self.buf.pop_front();
        }
        let mut row = Vec::with_capacity(1 + self.traces.len());
        row.push(t);
        row.extend((0..self.traces.len()).map(|k| values.get(k).copied().unwrap_or(0.0)));
        self.buf.push_back(row);
    }

    /// Legacy oscilloscope component: two traces CH1 / CH2.
    pub fn push(&mut self, t: f64, ch1: f64, ch2: f64) {
        self.push_multi(t, &[ch1, ch2]);
    }

    /// Measures of trace `k` over [t0, t1] of the recorded samples, computed as the measurement
    /// table does for its window (uniform resampling, then `measures`). None without data there.
    pub fn measures_between(&self, k: usize, t0: f64, t1: f64) -> Option<Measures> {
        Self::uniform(&rows_in(&self.buf, t0, t1), k, t0, t1, NPTS).map(|(d, dt)| measures(&d, dt))
    }

    /// Time of the newest sample.
    pub fn last_time(&self) -> Option<f64> {
        self.buf.back().map(|r| r[0])
    }

    pub fn clear(&mut self) {
        self.buf.clear();
        self.left = None;
        self.cursors = [None; 2];
        self.arm_t = f64::NEG_INFINITY;
        self.triggered = false;
    }

    fn vdivs() -> Vec<f64> { steps(-6, 1, &[1.0, 2.0, 5.0], 50.0) }
    /// 1-2-2.5-5: consecutive steps at most 2x apart, so auto-set can always show 2-4 periods.
    fn tdivs() -> Vec<f64> { steps(-7, 1, &[1.0, 2.0, 2.5, 5.0], 10.0) }

    fn unit(&self, k: usize) -> &'static str { self.traces.get(k).map_or("V", |t| t.unit) }
    fn n(&self) -> usize { self.traces.len() }

    /// Pick the displayed window (left edge) according to the trigger settings.
    fn update_window(&mut self, tdiv: f64) {
        let Some(last) = self.buf.back().map(|s| s[0]) else { return };
        if !self.running {
            return;
        }
        let half = 5.0 * tdiv;
        let end = self.buf.partition_point(|s| s[0] <= last - half);
        let start = if self.single { self.buf.partition_point(|s| s[0] <= self.arm_t).min(end) } else { 0 };
        let src = 1 + self.trig_src.min(self.n() - 1);
        let (level, rising, b) = (self.trig_level, self.rising, &self.buf);
        let hit = |i: &usize| crosses(b[i - 1][src], b[*i][src], level, rising);
        // Single: first crossing after arming; otherwise the newest one.
        let hit = if self.single { (start.max(1)..end).find(hit) } else { (start.max(1)..end).rev().find(hit) };
        self.triggered = hit.is_some();
        match hit {
            Some(i) => {
                let (a, c) = (&b[i - 1], &b[i]);
                let tt = a[0] + (level - a[src]) / (c[src] - a[src]) * (c[0] - a[0]);
                self.left = Some(tt - half);
                if self.single {
                    self.single = false;
                    self.running = false;
                }
            }
            None if !self.normal && !self.single => self.left = Some(last - 2.0 * half), // free run
            None => {} // Normal / Single: hold the previous display
        }
    }

    fn tail(&self) -> Vec<&Row> { self.buf.range(self.buf.len().saturating_sub(TAIL)..).collect() }

    fn auto(&self) -> Option<Auto> {
        let on: Vec<bool> = self.ch.iter().map(|c| c.on).collect();
        let ac: Vec<bool> = self.ch.iter().map(|c| c.ac).collect();
        compute_autoset(&self.tail(), &on, &ac, self.trig_src, &Self::vdivs(), &Self::tdivs())
    }

    /// Full autoset from the buffered signal; false when there is nothing meaningful yet.
    fn autoset(&mut self) -> bool {
        let Some(a) = self.auto() else { return false };
        for (c, f) in self.ch.iter_mut().zip(&a.fit) {
            if let Some((i, p)) = *f {
                (c.vdiv, c.pos) = (i, p);
            }
        }
        if let Some(t) = a.tdiv {
            self.tdiv = t;
        }
        self.trig_level = a.level;
        self.rising = true;
        self.left = None;
        self.running = true;
        self.auto_range = true;
        true
    }

    /// Auto-range: refit a channel that leaves the screen or is far too small/large, the timebase
    /// when it shows far too few/many periods, the trigger level when the signal no longer crosses it.
    fn auto_range_step(&mut self) {
        let Some(a) = self.auto() else { return };
        let vdivs = Self::vdivs();
        for (c, (f, r)) in self.ch.iter_mut().zip(a.fit.iter().zip(&a.range)) {
            let (Some((i, p)), Some((lo, hi))) = (*f, *r) else { continue };
            let vd = vdivs[c.vdiv.min(vdivs.len() - 1)];
            let clipped = c.pos + hi / vd > 4.05 || c.pos + lo / vd < -4.05;
            if clipped || c.vdiv.abs_diff(i) >= 2 {
                (c.vdiv, c.pos) = (i, p);
            }
        }
        if let (Some(t), Some(_)) = (a.tdiv, a.period) {
            if self.tdiv.abs_diff(t) >= 3 {
                self.tdiv = t;
            }
        }
        let (lo, hi) = a.trig_range;
        if !(lo < self.trig_level && self.trig_level < hi) {
            self.trig_level = a.level;
        }
    }

    pub fn ui(&mut self, ui: &mut egui::Ui) {
        if self.traces.is_empty() {
            ui.label("Aucune courbe à afficher : choisissez des sondes sur le schéma.");
            return;
        }
        ui.set_min_width(340.0);
        let tdivs = Self::tdivs();
        self.tdiv = self.tdiv.min(tdivs.len() - 1);
        // 100 samples ≈ 2 periods at the app's 50 samples per source period: the first autoset no
        // longer waits ~4 s at the default 1 ms/s.
        if !self.auto_done && self.buf.len() >= 100 {
            self.auto_done = self.autoset(); // once, at the first real signal
        } else if self.auto_range && self.running && self.buf.len() >= 200 {
            self.auto_range_step();
        }
        let tdiv = tdivs[self.tdiv];
        self.update_window(tdiv);
        let left = self.left.unwrap_or(0.0);
        let right = left + 10.0 * tdiv;
        // The window borrows the samples; take them out so the controls can borrow `self` mutably.
        let buf = std::mem::take(&mut self.buf);
        let w: Vec<&Row> = if self.left.is_some() { rows_in(&buf, left, right) } else { vec![] };
        let spec = if self.mode == Mode::Fft { self.spectrum(&buf, right, tdiv) } else { None };

        self.toolbar(ui, buf.back().map(|r| r[0]));
        let avail = ui.available_size();
        // Leave room under the screen for at least the channel rows when the height is bounded.
        let gh_max = if avail.y.is_finite() { (avail.y - 230.0).max(150.0) } else { f32::INFINITY };
        let gw = (avail.x - 10.0).min(gh_max * 1.25).max(240.0);
        if let Some(t) = self.screen(ui, avail.x, gw, &w, left, right, tdiv, spec.as_ref()) {
            self.cursors = place_cursor(self.cursors, t);
        }
        egui::ScrollArea::vertical().id_salt("scope_ctl").show(ui, |ui| {
            self.controls(ui);
            ui.add_space(6.0);
            if self.measures_panel(ui, &w, left, right, spec.as_ref(), &buf) {
                self.cursors = [None; 2];
            }
        });
        drop(w);
        self.buf = buf;
    }

    fn toolbar(&mut self, ui: &mut egui::Ui, last_t: Option<f64>) {
        let pal = theme::palette(ui.ctx());
        ui.horizontal_wrapped(|ui| {
            ui.spacing_mut().item_spacing.x = 4.0;
            ui.spacing_mut().button_padding.x = 5.0;
            let (txt, fill, tip) = if self.running {
                (format!("{} Arrêt", ph::STOP), pal.error.gamma_multiply(0.30), "En marche : cliquez pour figer l'affichage (la simulation continue).")
            } else {
                (format!("{} Marche", ph::PLAY), pal.ok.gamma_multiply(0.30), "À l'arrêt : cliquez pour relancer l'affichage en direct.")
            };
            if ui.add(egui::Button::new(txt).fill(fill)).on_hover_text(tip).clicked() {
                self.running = !self.running;
                self.single = false;
            }
            if ui.add(egui::Button::new(format!("{} Unique", ph::RECORD)).selected(self.single))
                .on_hover_text("Attend le prochain franchissement du niveau de déclenchement, capture cet instant puis s'arrête.").clicked()
            {
                self.single = true;
                self.running = true;
                self.arm_t = last_t.unwrap_or(f64::NEG_INFINITY);
            }
            if ui.add(egui::Button::new(format!("{} Auto", ph::MAGIC_WAND)).selected(self.auto_range))
                .on_hover_text("Réglage automatique : V/div, position, base de temps (2 à 4 périodes) et niveau de déclenchement. \
Reste actif (garde les courbes dans l'écran) jusqu'à ce que vous changiez un réglage à la main.").clicked()
            {
                self.single = false;
                if !self.autoset() {
                    self.auto_range = true; // no signal yet: applies as soon as one arrives
                }
            }
            ui.separator();
            for (m, t, tip) in [
                (Mode::Temps, "Temps", "Valeur en fonction du temps (affichage habituel)."),
                (Mode::Xy, "XY", "Une voie en abscisse, une autre en ordonnée : figures de Lissajous, caractéristiques."),
                (Mode::Fft, "FFT", "Spectre : quelles fréquences composent le signal et avec quelle amplitude."),
            ] {
                ui.selectable_value(&mut self.mode, m, t).on_hover_text(tip);
            }
            ui.label(RichText::new(ph::QUESTION).size(16.0)).on_hover_text(HELP);
        });
    }

    /// Uniformly resampled trace data over the (clipped) window; returns (data, dt).
    fn uniform(w: &[&Row], k: usize, left: f64, right: f64, n: usize) -> Option<(Vec<f64>, f64)> {
        let (t0, t1) = (left.max(w.first()?[0]), right.min(w.last()?[0]));
        if t1 <= t0 || w.len() < 4 || !row_ok(w, k) {
            return None;
        }
        let (ts, vs): (Vec<f64>, Vec<f64>) = w.iter().map(|s| (s[0], s[1 + k])).unzip();
        Some((resample(&ts, &vs, t0, t1, n), (t1 - t0) / (n - 1) as f64))
    }

    /// Spectrum of the FFT source over the 100 divisions ending at the screen's right edge.
    fn spectrum(&self, buf: &VecDeque<Row>, right: f64, tdiv: f64) -> Option<Spectrum> {
        let k = self.fft_src.min(self.n() - 1);
        let rows = rows_in(buf, right - 100.0 * tdiv, right);
        let (data, dt) = Self::uniform(&rows, k, right - 100.0 * tdiv, right, FFT_N)?;
        let mag = fft_mag(&data);
        let peaks = fft_peaks(&mag, 5);
        Some(Spectrum { k, df: 1.0 / (FFT_N as f64 * dt), mag, peaks })
    }

    // ------------------------------------------------------------ screen

    /// The screen: status bar, graticule, channel badges. Returns the time clicked (cursors).
    #[allow(clippy::too_many_arguments)]
    fn screen(&self, ui: &mut egui::Ui, width: f32, gw: f32, w: &[&Row], left: f64, right: f64, tdiv: f64, spec: Option<&Spectrum>) -> Option<f64> {
        let dark = ui.ctx().theme() == egui::Theme::Dark;
        let pal = theme::palette(ui.ctx());
        let c = scr(dark);
        let vdivs = Self::vdivs();
        let n = self.n();
        let font = FontId::monospace(11.5);
        let vd: Vec<f64> = (0..n).map(|k| vdivs[self.ch[k].vdiv.min(vdivs.len() - 1)]).collect();

        // Channel badges laid out first: their row count sets the bottom bar height.
        let badges: Vec<(usize, std::sync::Arc<egui::Galley>, std::sync::Arc<egui::Galley>)> = (0..n)
            .map(|k| {
                let col = if self.ch[k].on { trace_color(k, dark) } else { c.dim };
                let chip = ui.painter().layout_no_wrap(format!("{}", k + 1), font.clone(), if dark { Color32::BLACK } else { Color32::WHITE });
                let txt = format!("{}/div{}", fmt_si(vd[k], self.unit(k)), if self.ch[k].ac { " AC" } else { "" });
                (k, chip, ui.painter().layout_no_wrap(txt, font.clone(), col))
            })
            .collect();
        let (bar, pad) = (18.0, 5.0);
        let mut rows = 1;
        let mut x = 0.0;
        for (_, chip, g) in &badges {
            let bw = chip.size().x + 8.0 + g.size().x + 12.0;
            if x + bw > width - 2.0 * pad && x > 0.0 {
                rows += 1;
                x = 0.0;
            }
            x += bw;
        }
        let gh = gw * 0.8;
        let top_h = bar + 2.0;
        let bot_h = rows as f32 * bar + 4.0;
        let (resp, painter) = ui.allocate_painter(vec2(width, top_h + gh + bot_h + 2.0 * pad), Sense::click_and_drag());
        let frame = resp.rect;
        painter.rect_filled(frame, 6.0, c.bezel);
        let grat = Rect::from_center_size(pos2(frame.center().x, frame.top() + pad + top_h + gh / 2.0), vec2(gw, gh));
        painter.rect_filled(grat, 2.0, c.bg);

        // Top bar: status, timebase, trigger.
        let ty = frame.top() + pad + bar / 2.0;
        let (status, scol) = if !self.running {
            ("ARRÊT", pal.error)
        } else if self.single {
            ("ATTENTE", pal.warning)
        } else if w.is_empty() {
            ("ATTENTE", pal.warning)
        } else if self.triggered {
            ("DÉCL.", pal.ok)
        } else if self.normal {
            ("ATTENTE", pal.warning)
        } else {
            ("AUTO", pal.ok)
        };
        let g = painter.layout_no_wrap(status.into(), font.clone(), if dark { Color32::BLACK } else { Color32::WHITE });
        let sr = Rect::from_min_size(pos2(frame.left() + pad, ty - 8.0), vec2(g.size().x + 10.0, 16.0));
        painter.rect_filled(sr, 3.0, scol);
        painter.galley(pos2(sr.left() + 5.0, ty - g.size().y / 2.0), g, Color32::BLACK);
        let s = self.trig_src.min(n - 1);
        let tcol = trace_color(s, dark);
        let (mid_txt, right_txt) = match self.mode {
            Mode::Temps => (
                format!("H {}/div", fmt_si(tdiv, "s")),
                format!("T {} {} {}", s + 1, if self.rising { ph::TREND_UP } else { ph::TREND_DOWN }, fmt_si(self.trig_level, self.unit(s))),
            ),
            Mode::Xy => (format!("XY  X:{} Y:{}", self.xy[0] + 1, self.xy[1] + 1), String::new()),
            Mode::Fft => {
                let (k, u) = (self.fft_src.min(n - 1), self.unit(self.fft_src.min(n - 1)));
                (format!("FFT voie {}", k + 1), if self.fft_db { format!("10 dB/div  0 dB = 1 {u}") } else { "Linéaire".into() })
            }
        };
        painter.text(pos2(sr.right() + 8.0, ty), Align2::LEFT_CENTER, mid_txt, font.clone(), c.text);
        painter.text(pos2(frame.right() - pad, ty), Align2::RIGHT_CENTER, right_txt, font.clone(), if self.mode == Mode::Temps { tcol } else { c.dim });

        // Bottom bar: channel badges.
        let (mut x, mut y) = (frame.left() + pad, grat.bottom() + 3.0 + bar / 2.0);
        for (k, chip, g) in badges {
            let bw = chip.size().x + 8.0 + g.size().x + 12.0;
            if x + bw > frame.right() - pad && x > frame.left() + pad {
                x = frame.left() + pad;
                y += bar;
            }
            let col = if self.ch[k].on { trace_color(k, dark) } else { c.dim };
            let cr = Rect::from_min_size(pos2(x, y - 7.5), vec2(chip.size().x + 6.0, 15.0));
            painter.rect_filled(cr, 3.0, col);
            painter.galley(pos2(cr.left() + 3.0, y - chip.size().y / 2.0), chip, Color32::BLACK);
            painter.galley(pos2(cr.right() + 4.0, y - g.size().y / 2.0), g.clone(), col);
            x += bw;
        }

        let clip = painter.with_clip_rect(grat);
        let mut clicked = None;
        match self.mode {
            Mode::Temps => {
                paint_graticule(&painter, grat, 10, 8, &c);
                let p = |x: f64, y: f64| pos2(grat.left() + (x / 10.0) as f32 * grat.width(), grat.center().y - (y / 8.0) as f32 * grat.height());
                let mean = |k: usize| if w.is_empty() || !row_ok(w, k) { 0.0 } else { w.iter().map(|s| s[1 + k]).sum::<f64>() / w.len() as f64 };
                let dc: Vec<f64> = (0..n).map(|k| if self.ch[k].ac { mean(k) } else { 0.0 }).collect();
                for k in (0..n).rev() {
                    if !self.ch[k].on || !row_ok(w, k) {
                        continue;
                    }
                    let pts: Vec<Pos2> = w.iter().map(|r| p((r[0] - left) / tdiv, self.ch[k].pos + (r[1 + k] - dc[k]) / vd[k])).collect();
                    trace(&clip, decimate(pts, grat.width()), trace_color(k, dark), dark);
                }
                // Ground markers (left edge), stacked sideways when they coincide.
                let mut placed: Vec<f32> = Vec::new();
                for k in 0..n {
                    if !self.ch[k].on {
                        continue;
                    }
                    let y = p(0.0, self.ch[k].pos).y.clamp(grat.top() + 6.0, grat.bottom() - 6.0);
                    let dx = placed.iter().filter(|&&py| (py - y).abs() < 12.0).count() as f32 * 17.0;
                    placed.push(y);
                    marker(&painter, pos2(grat.left() + dx, y), true, &format!("{}", k + 1), trace_color(k, dark), dark);
                }
                // Trigger level (right edge) and trigger instant (top, centered).
                if self.ch[s].on {
                    let y = p(0.0, self.ch[s].pos + (self.trig_level - dc[s]) / vd[s]).y.clamp(grat.top() + 6.0, grat.bottom() - 6.0);
                    marker(&painter, pos2(grat.right(), y), false, "T", tcol, dark);
                }
                let tx = grat.center().x;
                painter.add(Shape::convex_polygon(vec![pos2(tx - 5.0, grat.top()), pos2(tx + 5.0, grat.top()), pos2(tx, grat.top() + 7.0)], pal.warning, Stroke::NONE));
                // Cursors.
                for (i, t) in self.cursors.iter().enumerate() {
                    if let Some(t) = t.filter(|t| (left..=right).contains(t)) {
                        let x = p((t - left) / tdiv, 0.0).x;
                        clip.extend(Shape::dashed_line(&[pos2(x, grat.top()), pos2(x, grat.bottom())], Stroke::new(1.0, pal.accent), 5.0, 3.0));
                        let r = Rect::from_min_size(pos2(x + 2.0, grat.top() + 10.0), vec2(14.0, 14.0));
                        clip.rect_filled(r, 2.0, pal.accent);
                        clip.text(r.center(), Align2::CENTER_CENTER, if i == 0 { "A" } else { "B" }, font.clone(), Color32::WHITE);
                    }
                }
                let pointer = resp.interact_pointer_pos().filter(|q| grat.contains(*q));
                if let Some(q) = pointer.filter(|_| resp.clicked() || resp.dragged()) {
                    clicked = Some(left + (q.x - grat.left()) as f64 / grat.width() as f64 * (right - left));
                }
                resp.on_hover_text("Clic ou glisser : curseurs A et B (mesures ΔT, 1/ΔT, ΔV sous l'écran).");
            }
            Mode::Xy => {
                let sq = Rect::from_center_size(grat.center(), vec2(grat.height(), grat.height()));
                paint_graticule(&painter, sq, 8, 8, &c);
                let [kx, ky] = self.xy.map(|k| k.min(n - 1));
                if n >= 2 && row_ok(w, kx.max(ky)) {
                    let mean = |k: usize| if self.ch[k].ac { w.iter().map(|s| s[1 + k]).sum::<f64>() / w.len() as f64 } else { 0.0 };
                    let (mx, my) = (mean(kx), mean(ky));
                    let p = |x: f64, y: f64| pos2(sq.center().x + (x / 8.0) as f32 * sq.width(), sq.center().y - (y / 8.0) as f32 * sq.height());
                    let pts: Vec<Pos2> = w.iter().map(|r| p(self.ch[kx].pos + (r[1 + kx] - mx) / vd[kx], self.ch[ky].pos + (r[1 + ky] - my) / vd[ky])).collect();
                    trace(&painter.with_clip_rect(sq), pts, trace_color(ky, dark), dark);
                } else {
                    painter.text(grat.center(), Align2::CENTER_CENTER, "XY demande au moins deux voies", FontId::proportional(13.0), c.dim);
                }
            }
            Mode::Fft => self.paint_fft(&painter, grat, spec, &c),
        }
        if w.is_empty() && self.mode != Mode::Fft {
            painter.text(grat.center() + vec2(0.0, 20.0), Align2::CENTER_CENTER, "En attente de données : lancez la simulation", FontId::proportional(13.0), c.dim);
        }
        clicked
    }

    fn paint_fft(&self, painter: &egui::Painter, grat: Rect, spec: Option<&Spectrum>, c: &Scr) {
        painter.rect_filled(grat, 2.0, c.bg);
        for j in 1..8 {
            let y = grat.top() + grat.height() * j as f32 / 8.0;
            painter.line_segment([pos2(grat.left(), y), pos2(grat.right(), y)], Stroke::new(1.0, c.grid));
        }
        painter.rect_stroke(grat, 2.0, Stroke::new(1.0, c.axis), StrokeKind::Inside);
        let Some(sp) = spec.filter(|s| s.mag.len() > 4) else {
            painter.text(grat.center(), Align2::CENTER_CENTER, "En attente de données : lancez la simulation", FontId::proportional(13.0), c.dim);
            return;
        };
        let (mag, df) = (&sp.mag, sp.df);
        let (lf0, lf1) = (df.log10(), (df * (mag.len() - 1) as f64).log10());
        let x_of = |f: f64| grat.left() + ((f.log10() - lf0) / (lf1 - lf0)) as f32 * grat.width();
        let pk = sp.peaks.first().map_or(1e-12, |&i| mag[i]).max(1e-12);
        let (top, step) = if self.fft_db { ((20.0 * pk.log10() / 10.0).ceil() * 10.0, 10.0) } else {
            let raw = pk / 8.0;
            let e = 10f64.powf(raw.log10().floor());
            (0.0, [1.0, 2.0, 5.0, 10.0].iter().map(|m| m * e).find(|s| *s >= raw * 0.999).unwrap_or(raw))
        };
        let y_of = |m: f64| {
            let d = if self.fft_db { 8.0 - (top - 20.0 * m.max(1e-12).log10()) / step } else { m / step };
            grat.bottom() - (d.max(-0.1) / 8.0) as f32 * grat.height()
        };
        // Log frequency grid: decades strong, 2 and 5 light, labels on the decades.
        let font = FontId::monospace(10.5);
        let mut dec = 10f64.powf(lf0.floor());
        while dec <= 10f64.powf(lf1) {
            for (m, strong) in [(1.0, true), (2.0, false), (5.0, false)] {
                let f = dec * m;
                if f < df || f > df * (mag.len() - 1) as f64 {
                    continue;
                }
                let x = x_of(f);
                painter.line_segment([pos2(x, grat.top()), pos2(x, grat.bottom())], Stroke::new(1.0, if strong { c.axis.gamma_multiply(0.6) } else { c.grid }));
                if strong && x < grat.right() - 52.0 {
                    painter.text(pos2(x + 2.0, grat.bottom() - 2.0), Align2::LEFT_BOTTOM, fmt_si(f, "Hz"), font.clone(), c.dim);
                }
            }
            dec *= 10.0;
        }
        let dark = c.dark;
        let col = trace_color(sp.k, dark);
        let pts: Vec<Pos2> = (1..mag.len()).map(|i| pos2(x_of(i as f64 * df), y_of(mag[i]))).collect();
        trace(&painter.with_clip_rect(grat), decimate(pts, grat.width()), col, dark);
        // Peak markers: a triangle on each, frequency on the three largest.
        let unit = self.unit(sp.k);
        for (r, &i) in sp.peaks.iter().enumerate() {
            let (x, y) = (x_of(i as f64 * df), y_of(mag[i]).max(grat.top() + 22.0));
            painter.add(Shape::convex_polygon(vec![pos2(x - 4.0, y - 9.0), pos2(x + 4.0, y - 9.0), pos2(x, y - 3.0)], c.text, Stroke::NONE));
            if r < 3 {
                painter.text(pos2(x, y - 11.0), Align2::CENTER_BOTTOM, fmt_si(i as f64 * df, "Hz"), font.clone(), c.text);
            }
        }
        let scale = if self.fft_db { "10 dB/div".to_string() } else { format!("{}/div", fmt_si(step, unit)) };
        painter.text(grat.left_top() + vec2(4.0, 3.0), Align2::LEFT_TOP, scale, font, c.dim);
    }

    // ------------------------------------------------------------ controls

    fn controls(&mut self, ui: &mut egui::Ui) {
        let dark = ui.ctx().theme() == egui::Theme::Dark;
        let (vdivs, tdivs) = (Self::vdivs(), Self::tdivs());
        let n = self.n();
        ui.spacing_mut().item_spacing = vec2(6.0, 4.0);
        let mut manual = false;
        let name_w = (ui.available_width() - 300.0).clamp(48.0, 120.0);
        egui::Grid::new("scope_ch").num_columns(4).spacing(vec2(6.0, 4.0)).show(ui, |ui| {
            for k in 0..n {
                let unit = self.traces[k].unit;
                let name = self.traces[k].name.clone();
                let c = &mut self.ch[k];
                ui.horizontal(|ui| {
                    ui.spacing_mut().item_spacing.x = 3.0;
                    ui.checkbox(&mut c.on, "").on_hover_text("Afficher ou masquer cette voie.");
                    chip(ui, k, dark);
                    ui.allocate_ui_with_layout(vec2(name_w, 18.0), egui::Layout::left_to_right(egui::Align::Center), |ui| {
                        ui.set_width(name_w);
                        ui.add(egui::Label::new(RichText::new(&name).color(trace_color(k, dark)).strong()).truncate()).on_hover_text(&name);
                    });
                });
                c.vdiv = c.vdiv.min(vdivs.len() - 1);
                let list = vdivs.clone();
                let r = ui.add(
                    egui::DragValue::new(&mut c.vdiv)
                        .range(0..=vdivs.len() - 1)
                        .speed(0.06)
                        .custom_formatter(|i, _| format!("{}/div", fmt_si(list[i as usize], unit)))
                        .custom_parser(|s| parse_scaled(s).map(|x| nearest(&vdivs, x) as f64)),
                ).named("Volts par division").on_hover_text("Sensibilité verticale : glisser pour changer de calibre, ou cliquer et taper (ex. « 200m »).");
                manual |= r.changed();
                manual |= ui.add(egui::DragValue::new(&mut c.pos).speed(0.05).range(-POS_MAX..=POS_MAX).fixed_decimals(1).suffix(" div"))
                    .on_hover_text("Position verticale du zéro de la voie, en divisions depuis le centre.").changed();
                ui.horizontal(|ui| {
                    ui.spacing_mut().item_spacing.x = 0.0;
                    ui.selectable_value(&mut c.ac, false, "DC").on_hover_text("Couplage continu : la valeur moyenne est affichée.");
                    ui.selectable_value(&mut c.ac, true, "AC").on_hover_text("Couplage alternatif : la valeur moyenne est retirée pour ne voir que les variations.");
                });
                ui.end_row();
            }
        });
        ui.separator();
        // Timebase and trigger on one row.
        ui.horizontal_wrapped(|ui| {
            ui.label(ph::TIMER).on_hover_text("Base de temps : durée d'une division horizontale (l'écran en compte 10).");
            let list = tdivs.clone();
            manual |= ui.add(
                egui::DragValue::new(&mut self.tdiv)
                    .range(0..=tdivs.len() - 1)
                    .speed(0.06)
                    .custom_formatter(|i, _| format!("{}/div", fmt_si(list[i as usize], "s")))
                    .custom_parser(|s| parse_scaled(s).map(|x| nearest(&tdivs, x) as f64)),
            ).named("Secondes par division").on_hover_text("Base de temps : glisser, ou cliquer et taper (ex. « 500u »).").changed();
            ui.separator();
            ui.label("Décl.").on_hover_text("Déclenchement : le balayage démarre quand la voie choisie franchit le niveau, ce qui stabilise un signal périodique.");
            let s = self.trig_src.min(n - 1);
            egui::ComboBox::new("trig_src", "").width(46.0).selected_text(RichText::new(format!("{}", s + 1)).color(trace_color(s, dark)).strong())
                .show_ui(ui, |ui| {
                    for k in 0..n {
                        ui.selectable_value(&mut self.trig_src, k, RichText::new(format!("{}  {}", k + 1, self.traces[k].name)).color(trace_color(k, dark)));
                    }
                }).response.named("Voie de déclenchement").on_hover_text("Voie qui sert de référence au déclenchement.");
            let icon = if self.rising { ph::TREND_UP } else { ph::TREND_DOWN };
            if ui.button(icon).on_hover_text("Pente : montante (le signal monte à travers le niveau) ou descendante. Cliquer pour changer.").clicked() {
                self.rising = !self.rising;
            }
            let s = self.trig_src.min(n - 1);
            let (vd, unit) = (vdivs[self.ch[s].vdiv.min(vdivs.len() - 1)], self.traces[s].unit);
            manual |= ui.add(egui::DragValue::new(&mut self.trig_level).speed(vd / 20.0).custom_formatter(|v, _| fmt_si(v, unit)).custom_parser(parse_scaled))
                .named("Niveau de déclenchement").on_hover_text("Niveau que la voie doit franchir (repère T à droite de l'écran).").changed();
        });
        match self.mode {
            Mode::Fft => {
                ui.horizontal_wrapped(|ui| {
                    ui.label("Spectre de");
                    let k = self.fft_src.min(n - 1);
                    egui::ComboBox::new("fft_src", "").width(46.0).selected_text(RichText::new(format!("{}", k + 1)).color(trace_color(k, dark)).strong()).show_ui(ui, |ui| {
                        for k in 0..n {
                            ui.selectable_value(&mut self.fft_src, k, RichText::new(format!("{}  {}", k + 1, self.traces[k].name)).color(trace_color(k, dark)));
                        }
                    }).response.named("Voie du spectre");
                    ui.spacing_mut().item_spacing.x = 0.0;
                    ui.selectable_value(&mut self.fft_db, true, "dB").on_hover_text("Échelle logarithmique (10 dB par division) : fait voir les petites composantes.");
                    ui.selectable_value(&mut self.fft_db, false, "Linéaire").on_hover_text("Amplitude directe.");
                });
            }
            Mode::Xy => {
                ui.horizontal_wrapped(|ui| {
                    for (a, lbl) in [(0, "X"), (1, "Y")] {
                        ui.label(lbl);
                        let k = self.xy[a].min(n - 1);
                        egui::ComboBox::new(("xy", a), "").width(46.0).selected_text(RichText::new(format!("{}", k + 1)).color(trace_color(k, dark)).strong()).show_ui(ui, |ui| {
                            for k in 0..n {
                                ui.selectable_value(&mut self.xy[a], k, RichText::new(format!("{}  {}", k + 1, self.traces[k].name)).color(trace_color(k, dark)));
                            }
                        }).response.named(if a == 0 { "Voie en abscisse" } else { "Voie en ordonnée" });
                    }
                });
            }
            Mode::Temps => {}
        }
        if manual {
            self.auto_range = false;
        }
        egui::CollapsingHeader::new(format!("{} Réglages avancés", ph::SLIDERS_HORIZONTAL)).id_salt("scope_adv").default_open(false).show(ui, |ui| {
            ui.horizontal_wrapped(|ui| {
                ui.label("Mode de déclenchement");
                ui.selectable_value(&mut self.normal, false, "Auto").on_hover_text("Affiche toujours le signal, même sans déclenchement (défilement libre).");
                ui.selectable_value(&mut self.normal, true, "Normal").on_hover_text("Ne rafraîchit l'image que si le niveau est franchi.");
            });
            ui.checkbox(&mut self.auto_range, "Calibre automatique").on_hover_text("Réajuste V/div et position quand une courbe sort de l'écran ou devient trop petite.");
            if ui.button(format!("{} Effacer les courbes", ph::TRASH)).on_hover_text("Efface les courbes enregistrées.").clicked() {
                self.clear();
            }
        });
    }

    // ------------------------------------------------------------ measures

    /// Measurement table, cursor readout, FFT peaks. Returns true when the cursors are to be removed.
    fn measures_panel(&self, ui: &mut egui::Ui, w: &[&Row], left: f64, right: f64, spec: Option<&Spectrum>, buf: &VecDeque<Row>) -> bool {
        let mut remove = false;
        let dark = ui.ctx().theme() == egui::Theme::Dark;
        let shown: Vec<usize> = (0..self.n()).filter(|&k| self.ch[k].on).collect();
        let ms: Vec<Option<Measures>> = shown.iter().map(|&k| Self::uniform(w, k, left, right, NPTS).map(|(d, dt)| measures(&d, dt))).collect();
        ui.label(RichText::new("Mesures").strong())
            .on_hover_text("Calculées sur la partie affichée ; moyenne et valeur efficace sur un nombre entier de périodes.");
        let cur = match self.cursors {
            [Some(a), Some(b)] => Some((a, b)),
            _ => None,
        };
        egui::ScrollArea::horizontal().id_salt("scope_meas").show(ui, |ui| {
            egui::Grid::new("scope_measures").striped(true).num_columns(1 + shown.len()).spacing(vec2(10.0, 4.0)).show(ui, |ui| {
                ui.label("");
                for &k in &shown {
                    ui.allocate_ui_with_layout(vec2(CELL_W, 18.0), egui::Layout::left_to_right(egui::Align::Center), |ui| {
                        ui.set_width(CELL_W);
                        ui.spacing_mut().item_spacing.x = 3.0;
                        chip(ui, k, dark);
                        ui.add(egui::Label::new(RichText::new(&self.traces[k].name).color(trace_color(k, dark)).strong()).truncate())
                            .on_hover_text(&self.traces[k].name);
                    });
                }
                ui.end_row();
                type Line = (&'static str, &'static str, fn(&Measures, &'static str) -> Option<String>);
                let lines: [Line; 8] = [
                    ("Vpp", "Crête à crête : maximum moins minimum.", |m, u| Some(fmt_si(m.vpp, u))),
                    ("Vmax", "Valeur la plus haute.", |m, u| Some(fmt_si(m.vmax, u))),
                    ("Vmin", "Valeur la plus basse.", |m, u| Some(fmt_si(m.vmin, u))),
                    ("Vmoy", "Valeur moyenne (composante continue), sur un nombre entier de périodes.", |m, u| Some(fmt_si(m.vmean, u))),
                    ("Veff", "Valeur efficace (RMS), sur un nombre entier de périodes.", |m, u| Some(fmt_si(m.vrms, u))),
                    ("Fréquence", "Nombre de périodes par seconde.", |m, _| m.freq.map(|f| fmt_si(f, "Hz"))),
                    ("Période", "Durée d'un motif complet.", |m, _| m.period.map(|p| fmt_si(p, "s"))),
                    ("Rapp. cycl.", "Part de la période passée au-dessus du niveau moyen.", |m, _| m.duty.map(|d| format!("{:.1} %", d * 100.0))),
                ];
                for (name, tip, f) in lines {
                    ui.label(name).on_hover_text(tip);
                    for (j, m) in ms.iter().enumerate() {
                        let txt = m.as_ref().and_then(|m| f(m, self.unit(shown[j]))).unwrap_or_else(|| "—".into());
                        cell(ui, txt);
                    }
                    ui.end_row();
                }
                if let Some((a, b)) = cur {
                    ui.label(RichText::new("ΔV (B − A)").color(theme::palette(ui.ctx()).accent)).on_hover_text("Écart de valeur de chaque voie entre les curseurs A et B.");
                    for &k in &shown {
                        let v = match (value_in(buf, k, a), value_in(buf, k, b)) {
                            (Some(va), Some(vb)) => fmt_si(vb - va, self.unit(k)),
                            _ => "—".into(),
                        };
                        cell(ui, v);
                    }
                    ui.end_row();
                }
            });
        });
        let accent = theme::palette(ui.ctx()).accent;
        match self.cursors {
            [Some(a), b] => {
                ui.horizontal_wrapped(|ui| {
                    ui.label(RichText::new(format!("{} Curseurs", ph::CROSSHAIR_SIMPLE)).color(accent));
                    ui.monospace(format!("A {}", fmt_si(a, "s")));
                    match b {
                        Some(b) => {
                            ui.monospace(format!("B {}", fmt_si(b, "s")));
                        }
                        None => {
                            ui.weak("cliquez pour placer B");
                        }
                    }
                    if ui.small_button(ph::X).on_hover_text("Retirer les curseurs.").clicked() {
                        remove = true;
                    }
                });
                if let Some(b) = b {
                    let dt = (b - a).abs();
                    ui.horizontal_wrapped(|ui| {
                        ui.monospace(format!("ΔT {}", fmt_si(dt, "s")));
                        ui.monospace(format!("1/ΔT {}", if dt > 0.0 { fmt_si(1.0 / dt, "Hz") } else { "—".into() }));
                    });
                }
            }
            _ => {
                ui.weak("Cliquez sur l'écran pour placer les curseurs A et B.");
            }
        }
        if let Some(sp) = spec.filter(|s| !s.peaks.is_empty()) {
            let unit = self.unit(sp.k);
            let txt: Vec<String> = sp.peaks.iter().map(|&i| {
                let a = sp.mag[i];
                format!("{} : {}", fmt_si(i as f64 * sp.df, "Hz"), if self.fft_db { format!("{:.1} dB{unit}", 20.0 * a.log10()) } else { fmt_si(a, unit) })
            }).collect();
            ui.label(RichText::new("Pics du spectre").strong()).on_hover_text("Fréquences des composantes les plus fortes et leur amplitude (crête).");
            for t in txt {
                ui.monospace(t);
            }
        }
        remove
    }
}

/// Trace `k` of `buf` interpolated at `t` (free fn: the buffer is moved out of `self` while drawing).
fn value_in(buf: &VecDeque<Row>, k: usize, t: f64) -> Option<f64> {
    let i = buf.partition_point(|s| s[0] <= t);
    let a = buf.get(i.checked_sub(1)?)?;
    let Some(b) = buf.get(i) else { return a.get(1 + k).copied() };
    let f = if b[0] > a[0] { (t - a[0]) / (b[0] - a[0]) } else { 0.0 };
    Some(a.get(1 + k)? + (b.get(1 + k)? - a.get(1 + k)?) * f)
}

const CELL_W: f32 = 74.0;

/// Measurement value, right-aligned in a fixed-width column.
fn cell(ui: &mut egui::Ui, txt: String) {
    ui.allocate_ui_with_layout(vec2(CELL_W, 18.0), egui::Layout::right_to_left(egui::Align::Center), |ui| {
        ui.set_width(CELL_W);
        ui.monospace(txt);
    });
}

/// Channel number chip, as on the screen badges.
fn chip(ui: &mut egui::Ui, k: usize, dark: bool) {
    let g = ui.painter().layout_no_wrap(format!("{}", k + 1), FontId::monospace(11.5), if dark { Color32::BLACK } else { Color32::WHITE });
    let (r, _) = ui.allocate_exact_size(vec2(g.size().x + 6.0, 15.0), Sense::hover());
    ui.painter().rect_filled(r, 3.0, trace_color(k, dark));
    ui.painter().galley(pos2(r.left() + 3.0, r.center().y - g.size().y / 2.0), g, Color32::BLACK);
}

/// Anti-aliased trace, with a soft glow on the dark screen.
fn trace(painter: &egui::Painter, pts: Vec<Pos2>, col: Color32, dark: bool) {
    if pts.len() < 2 {
        return;
    }
    if dark {
        painter.add(Shape::line(pts.clone(), Stroke::new(4.0, col.gamma_multiply(0.18))));
    }
    painter.add(Shape::line(pts, Stroke::new(1.6, col)));
}

/// Edge tag: on the left edge pointing right (ground of a channel) or the right edge pointing left (trigger).
fn marker(painter: &egui::Painter, at: Pos2, left: bool, txt: &str, col: Color32, dark: bool) {
    let (w, h, tip) = (12.0, 12.0, 5.0);
    let s = if left { 1.0 } else { -1.0 };
    let x0 = at.x;
    let pts = vec![pos2(x0, at.y - h / 2.0), pos2(x0 + s * w, at.y - h / 2.0), pos2(x0 + s * (w + tip), at.y), pos2(x0 + s * w, at.y + h / 2.0), pos2(x0, at.y + h / 2.0)];
    let pts = if left { pts } else { pts.into_iter().rev().collect() };
    painter.add(Shape::convex_polygon(pts, col, Stroke::NONE));
    painter.text(pos2(x0 + s * w / 2.0, at.y), Align2::CENTER_CENTER, txt, FontId::monospace(10.0), if dark { Color32::BLACK } else { Color32::WHITE });
}

/// Graticule of `nx` x `ny` divisions: subtle grid, stronger center cross with 1/5-division ticks.
fn paint_graticule(painter: &egui::Painter, rect: Rect, nx: usize, ny: usize, c: &Scr) {
    painter.rect_filled(rect, 2.0, c.bg);
    let (dx, dy) = (rect.width() / nx as f32, rect.height() / ny as f32);
    let grid = Stroke::new(1.0, c.grid);
    for i in 1..nx {
        let x = rect.left() + dx * i as f32;
        painter.line_segment([pos2(x, rect.top()), pos2(x, rect.bottom())], grid);
    }
    for j in 1..ny {
        let y = rect.top() + dy * j as f32;
        painter.line_segment([pos2(rect.left(), y), pos2(rect.right(), y)], grid);
    }
    let axis = Stroke::new(1.0, c.axis);
    let ctr = rect.center();
    painter.line_segment([pos2(rect.left(), ctr.y), pos2(rect.right(), ctr.y)], Stroke::new(1.0, c.axis.gamma_multiply(0.6)));
    painter.line_segment([pos2(ctr.x, rect.top()), pos2(ctr.x, rect.bottom())], Stroke::new(1.0, c.axis.gamma_multiply(0.6)));
    for i in 1..5 * nx {
        let x = rect.left() + dx * i as f32 / 5.0;
        let l = if i % 5 == 0 { 0.0 } else { 3.0 };
        painter.line_segment([pos2(x, ctr.y - l), pos2(x, ctr.y + l)], axis);
        painter.line_segment([pos2(x, rect.top()), pos2(x, rect.top() + l)], axis);
        painter.line_segment([pos2(x, rect.bottom() - l), pos2(x, rect.bottom())], axis);
    }
    for j in 1..5 * ny {
        let y = rect.top() + dy * j as f32 / 5.0;
        let l = if j % 5 == 0 { 0.0 } else { 3.0 };
        painter.line_segment([pos2(ctr.x - l, y), pos2(ctr.x + l, y)], axis);
        painter.line_segment([pos2(rect.left(), y), pos2(rect.left() + l, y)], axis);
        painter.line_segment([pos2(rect.right() - l, y), pos2(rect.right(), y)], axis);
    }
    painter.rect_stroke(rect, 2.0, Stroke::new(1.0, c.axis), StrokeKind::Inside);
}

#[cfg(test)]
mod tests {
    use super::*;
    use std::f64::consts::{PI, TAU};

    fn first_trigger(v: &[f64], level: f64, rising: bool) -> Option<usize> {
        trigger_indices(v, level, rising).next()
    }

    fn tr(n: &str, u: &'static str) -> Trace { Trace { name: n.into(), unit: u } }

    #[test]
    fn fft_peaks_at_1khz() {
        let (fs, n) = (100_000.0, 4096);
        let v: Vec<f64> = (0..n).map(|i| (TAU * 1000.0 * i as f64 / fs).sin() + 0.2 * (TAU * 3000.0 * i as f64 / fs).sin()).collect();
        let mag = fft_mag(&v);
        let p = fft_peaks(&mag, 5);
        let bin = p[0] as f64;
        assert!((bin - 1000.0 * n as f64 / fs).abs() <= 1.0, "bin {bin}");
        assert!(mag[p[0]] > 0.8 && mag[p[0]] < 1.05);
        assert!((p[1] as f64 - 3000.0 * n as f64 / fs).abs() <= 1.0, "{p:?}");
    }

    #[test]
    fn square_measures() {
        let dt = 1e-5; // 100 kHz
        let v: Vec<f64> = (0..1000).map(|i| if i % 100 < 30 { 5.0 } else { 0.0 }).collect();
        let m = measures(&v, dt);
        assert!((m.vpp - 5.0).abs() < 1e-9 && (m.vmean - 1.5).abs() < 1e-9);
        assert!((m.duty.unwrap() - 0.3).abs() < 1e-6, "{:?}", m.duty);
        assert!((m.freq.unwrap() - 1000.0).abs() < 1e-3);
        assert!((m.vrms - (0.3f64 * 25.0).sqrt()).abs() < 1e-9);
    }

    /// 2.7 periods on screen: whole-record stats would be biased; integer-period ones are not.
    #[test]
    fn mean_and_rms_over_whole_periods() {
        let n = 2048;
        let v: Vec<f64> = (0..n).map(|i| 1.0 + 4.0 * (TAU * 2.7 * i as f64 / n as f64 + 0.4).sin()).collect();
        let m = measures(&v, 1.0);
        assert!(m.periods >= 1);
        assert!((m.vmean - 1.0).abs() < 0.01, "mean {}", m.vmean);
        assert!((m.vrms - (1.0f64 + 8.0).sqrt()).abs() < 0.01, "rms {}", m.vrms);
        assert!((m.period.unwrap() - n as f64 / 2.7).abs() < 1.0);
    }

    #[test]
    fn trigger_rising_and_falling() {
        let v = [0.0, 0.2, 0.4, 0.6, 0.8, 0.4, 0.1];
        assert_eq!(first_trigger(&v, 0.5, true), Some(3));
        assert_eq!(first_trigger(&v, 0.5, false), Some(5));
        assert_eq!(first_trigger(&v, 2.0, true), None);
    }

    #[test]
    fn steps_lists() {
        let v = ScopeView::vdivs();
        assert_eq!((v[0], *v.last().unwrap(), v[18]), (1e-6, 50.0, 1.0));
        let t = ScopeView::tdivs();
        assert_eq!((t[0], *t.last().unwrap(), t[16]), (1e-7, 10.0, 1e-3));
        assert!(t.windows(2).all(|w| w[1] / w[0] <= 2.0 + 1e-9));
    }

    fn rows(dt: f64, n: usize, f: impl Fn(f64) -> f64) -> Vec<Row> {
        (0..n).map(|i| { let t = i as f64 * dt; vec![t, f(t)] }).collect()
    }

    /// Auto-set on the classic waveforms: 2-4 periods, trace fully on screen and 2-6 div tall,
    /// trigger level crossed by the signal (so it triggers).
    #[test]
    fn autoset_on_classic_waveforms() {
        let (vd, td) = (ScopeView::vdivs(), ScopeView::tdivs());
        let cases: [(&str, f64, Box<dyn Fn(f64) -> f64>); 6] = [
            ("sine 1 kHz 10 Vpp", 1e3, Box::new(|t| 5.0 * (TAU * 1e3 * t).sin())),
            ("sine 50 Hz + 2 V", 50.0, Box::new(|t| 2.0 + 0.3 * (TAU * 50.0 * t).sin())),
            ("square 0-5 V 3.3 kHz", 3.3e3, Box::new(|t| if (t * 3.3e3).fract() < 0.5 { 5.0 } else { 0.0 })),
            ("full-wave rectified 50 Hz", 100.0, Box::new(|t| 12.0 * (TAU * 50.0 * t).sin().abs())),
            ("half-wave rectified 1 kHz", 1e3, Box::new(|t| (9.0 * (TAU * 1e3 * t).sin()).max(0.0))),
            ("PWM 12 V 10 % 20 kHz", 20e3, Box::new(|t| if (t * 20e3).fract() < 0.1 { 12.0 } else { 0.0 })),
        ];
        for (name, f0, f) in cases {
            let dt = 1.0 / f0 / 200.0;
            let rs = rows(dt, 4096, &f);
            let w: Vec<&Row> = rs.iter().collect();
            let a = compute_autoset(&w, &[true], &[false], 0, &vd, &td).unwrap();
            let periods = 10.0 * td[a.tdiv.unwrap()] * f0;
            assert!((2.0..=4.0 + 1e-9).contains(&periods), "{name}: {periods} periods");
            let (i, pos) = a.fit[0].unwrap();
            let vs: Vec<f64> = rs.iter().map(|r| r[1]).collect();
            let (lo, hi) = (vs.iter().cloned().fold(f64::INFINITY, f64::min), vs.iter().cloned().fold(f64::NEG_INFINITY, f64::max));
            let (top, bot) = (pos + hi / vd[i], pos + lo / vd[i]);
            assert!(top <= 4.0 && bot >= -4.0, "{name}: {bot}..{top} div");
            assert!((2.0..=6.0 + 1e-9).contains(&(top - bot)), "{name}: {} div tall", top - bot);
            assert!(lo < a.level && a.level < hi && trigger_indices(&vs, a.level, true).count() >= 2, "{name}: level {}", a.level);
        }
    }

    #[test]
    fn fit_keeps_dc_visible() {
        let vd = ScopeView::vdivs();
        let (i, pos) = fit_channel(5.0, 5.0, &vd);
        let y = pos + 5.0 / vd[i];
        assert!((1.0..=4.0).contains(&y), "{y}");
        assert_eq!(fit_channel(0.0, 0.0, &vd), (18, 0.0)); // 1 V/div on an all-zero trace
        let (i, pos) = fit_channel(9.5, 10.5, &vd); // 10 V DC + 1 Vpp ripple, DC coupled
        assert!(pos.abs() <= POS_MAX && pos + 10.5 / vd[i] <= 4.0 && pos + 9.5 / vd[i] >= -4.0);
    }

    fn sine_scope(n: usize) -> ScopeView {
        let mut s = ScopeView::default();
        for i in 0..n {
            let t = i as f64 * 1e-5;
            s.push(t, 2.0 * (TAU * 1000.0 * t).sin(), 0.0);
        }
        s
    }

    #[test]
    fn auto_range_follows_a_growing_signal() {
        let mut s = sine_scope(400);
        assert!(s.autoset());
        let before = s.ch[0].vdiv;
        for i in 400..2000 {
            let t = i as f64 * 1e-5;
            s.push(t, 20.0 * (TAU * 1000.0 * t).sin(), 0.0); // 10x larger: clips
        }
        s.auto_range_step();
        assert!(ScopeView::vdivs()[s.ch[0].vdiv] >= 20.0 * 2.0 / 6.0 && s.ch[0].vdiv > before);
    }

    #[test]
    fn single_captures_then_stops() {
        let mut s = sine_scope(1000);
        s.autoset();
        s.single = true;
        s.arm_t = 0.0052;
        s.update_window(ScopeView::tdivs()[s.tdiv]);
        assert!(!s.running && !s.single && s.triggered);
        let t_trig = s.left.unwrap() + 5.0 * ScopeView::tdivs()[s.tdiv];
        assert!((t_trig - 0.006).abs() < 2e-5, "{t_trig}");
    }

    #[test]
    fn parse_and_nearest() {
        assert_eq!(parse_scaled("200m"), Some(0.2));
        assert_eq!(parse_scaled("2,5 V/div"), Some(2.5));
        assert_eq!(parse_scaled("500 µs"), Some(5e-4));
        assert_eq!(nearest(&ScopeView::vdivs(), 0.21), 16); // 200 mV/div
    }

    #[test]
    fn decimation_keeps_extremes() {
        let pts: Vec<Pos2> = (0..10_000).map(|i| pos2(i as f32 * 0.05, if i == 4321 { -99.0 } else { (i % 7) as f32 })).collect();
        let d = decimate(pts, 100.0);
        assert!(d.len() <= 2 * 501 && d.iter().any(|p| p.y == -99.0));
    }

    #[test]
    fn ring_buffer_is_bounded() {
        let mut s = ScopeView::default();
        for i in 0..CAP + 10 {
            s.push(i as f64, 0.0, 0.0);
        }
        assert_eq!(s.buf.len(), CAP);
    }

    #[test]
    fn set_traces_and_push_multi_store_per_trace_data() {
        let mut s = ScopeView::default();
        s.set_traces(vec![tr("V(R1)", "V"), tr("I(R1)", "A"), tr("V(C1)", "V")]);
        s.push_multi(0.0, &[1.0, 2.0, 3.0]);
        s.push_multi(1e-3, &[4.0, 5.0]); // missing value -> 0
        assert_eq!(s.buf[0], vec![0.0, 1.0, 2.0, 3.0]);
        assert_eq!(s.buf[1], vec![1e-3, 4.0, 5.0, 0.0]);
        assert_eq!(value_in(&s.buf, 1, 5e-4), Some(3.5));
        s.set_traces(vec![tr("V(R1)", "V"), tr("I(R1)", "A"), tr("V(C1)", "V")]); // unchanged: keeps data
        assert_eq!(s.buf.len(), 2);
        s.set_traces((0..12).map(|i| tr(&format!("t{i}"), "V")).collect());
        assert_eq!((s.traces.len(), s.ch.len(), s.buf.len()), (MAX_TRACES, MAX_TRACES, 0));
    }

    #[test]
    fn legacy_push_is_two_traces() {
        let mut s = ScopeView::default();
        s.push(0.0, 1.5, -2.0);
        assert_eq!(s.traces.iter().map(|t| t.name.as_str()).collect::<Vec<_>>(), ["CH1", "CH2"]);
        assert_eq!(s.buf[0], vec![0.0, 1.5, -2.0]);
    }

    #[test]
    fn cursors() {
        let c = place_cursor([None; 2], 1.0);
        let c = place_cursor(c, 5.0);
        assert_eq!(c, [Some(1.0), Some(5.0)]);
        assert_eq!(place_cursor(c, 4.0), [Some(1.0), Some(4.0)]);
    }

    /// A three-trace scope (sine V, current A, 30 % PWM) as the docked column shows it.
    fn demo() -> ScopeView {
        let mut sc = ScopeView::default();
        sc.set_traces(vec![tr("V(R1)", "V"), tr("I(R1)", "A"), tr("V(Q1) PWM", "V")]);
        for i in 0..4000 {
            let t = i as f64 * 1e-5;
            let ph = TAU * 1000.0 * t;
            let pwm = if (t * 1000.0).fract() < 0.3 { 12.0 } else { 0.0 };
            sc.push_multi(t, &[5.0 * ph.sin() + 0.6 * (3.0 * ph).sin(), 5e-3 * (ph - PI / 4.0).sin() + 1e-3, pwm]);
        }
        sc
    }

    /// Visual check: `cargo test -p stormsheet-scope scope_shots -- --ignored --nocapture`,
    /// then LOOK at target/shots/scope_*.png (columns 380 and 600 px, both themes, every view).
    #[test]
    #[ignore]
    fn scope_shots() {
        use egui_kittest::Harness;
        let dir = std::path::Path::new(env!("CARGO_MANIFEST_DIR")).join("../../target/shots");
        std::fs::create_dir_all(&dir).unwrap();
        let shot = |name: String, sc: &mut ScopeView, size: (f32, f32), window: bool, dark: bool| {
            let mut h = Harness::builder().with_size(egui::vec2(size.0, size.1)).build_ui(|ui| {
                theme::apply(ui.ctx(), dark);
                if window {
                    egui::Window::new("Oscilloscope OSC1").show(ui.ctx(), |ui| sc.ui(ui));
                } else {
                    sc.ui(ui);
                }
            });
            for _ in 0..4 {
                h.step();
            }
            h.render().expect("wgpu").save(dir.join(format!("scope_{name}.png"))).unwrap();
        };
        for (tag, dark) in [("dark", true), ("light", false)] {
            for wpx in [380.0, 600.0] {
                let mut sc = demo();
                sc.cursors = [Some(0.0362), Some(0.0372)];
                shot(format!("time_{tag}_{wpx}"), &mut sc, (wpx, 1000.0), false, dark);
                shot(format!("short_{tag}_{wpx}"), &mut sc, (wpx, 480.0), false, dark);
                sc.mode = Mode::Fft;
                shot(format!("fft_{tag}_{wpx}"), &mut sc, (wpx, 900.0), false, dark);
                sc.mode = Mode::Xy;
                sc.xy = [0, 1];
                shot(format!("xy_{tag}_{wpx}"), &mut sc, (wpx, 900.0), false, dark);
            }
            let mut sc = demo();
            shot(format!("window_{tag}"), &mut sc, (1000.0, 900.0), true, dark);
        }
    }
}
