//! The document: placed components and wires (serde JSON = the file format).

use crate::{Kind, Pos, Rating, rotate};
use serde::{Deserialize, Serialize};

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
