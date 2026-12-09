//! Grid geometry: positions, quarter-turn rotation, segments.

pub type Pos = (i32, i32);

/// Rotate a grid offset by `rot` quarter turns clockwise (screen coordinates, y down).
pub fn rotate(p: Pos, rot: u8) -> Pos {
    match rot % 4 {
        0 => p,
        1 => (-p.1, p.0),
        2 => (-p.0, -p.1),
        _ => (p.1, -p.0),
    }
}

/// True if `p` lies on the axis-aligned segment `a`-`b`, ends included (never for a diagonal one).
pub fn on_segment(a: Pos, b: Pos, p: Pos) -> bool {
    (a.0 == b.0 || a.1 == b.1) && p.0 >= a.0.min(b.0) && p.0 <= a.0.max(b.0) && p.1 >= a.1.min(b.1) && p.1 <= a.1.max(b.1)
}
