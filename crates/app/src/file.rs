//! The `.storm` document: versioned JSON { format, version, circuit, scopes, view, parts }.
//! Plain `Circuit` JSON (examples/*.json, files of earlier versions) opens as version 0.
use circuit::Circuit;
use serde::{Deserialize, Serialize};
pub use schematic::editor::{UsedPart, View};

pub const FORMAT: &str = "stormsheet";
pub const VERSION: u32 = 1;

/// One schematic oscilloscope (by its label) and where it is shown.
#[derive(Clone, Debug, PartialEq, Serialize, Deserialize)]
pub struct ScopeSettings {
    pub label: String,
    /// Shown as a floating window instead of a tab of the right dock.
    #[serde(default)]
    pub detached: bool,
}

#[derive(Clone, Debug, PartialEq, Serialize, Deserialize)]
pub struct StormFile {
    pub format: String,
    pub version: u32,
    pub circuit: Circuit,
    #[serde(default)]
    pub scopes: Vec<ScopeSettings>,
    /// Labels of the components shown in the "Sondes" scope tab.
    #[serde(default)]
    pub probes: Vec<String>,
    #[serde(default)]
    pub view: Option<View>,
    #[serde(default)]
    pub parts: Vec<UsedPart>,
}

impl StormFile {
    pub fn new(circuit: Circuit) -> Self {
        let mut parts: Vec<UsedPart> = vec![];
        for c in &circuit.components {
            if let Some(n) = &c.part {
                if !parts.iter().any(|p| &p.name == n) {
                    parts.push(UsedPart { name: n.clone(), kind: c.kind.clone() });
                }
            }
        }
        Self { format: FORMAT.into(), version: VERSION, circuit, scopes: vec![], probes: vec![], view: None, parts }
    }

    pub fn to_json(&self) -> String {
        serde_json::to_string_pretty(self).expect("a circuit always serializes")
    }

    /// Parses a `.storm` file or a plain circuit; French message on any problem (never panics).
    pub fn parse(text: &str) -> Result<Self, String> {
        let v: serde_json::Value = serde_json::from_str(text).map_err(|e| format!("le fichier n'est pas du JSON valide ({e})"))?;
        match v.get("format").and_then(|f| f.as_str()) {
            Some(FORMAT) => {
                let ver = v.get("version").and_then(|x| x.as_u64()).unwrap_or(0);
                if ver > VERSION as u64 {
                    return Err(format!("fichier de version {ver}, créé par une version plus récente de StormSheet (version gérée : {VERSION})"));
                }
                serde_json::from_value(v).map_err(|e| format!("contenu invalide ({e})"))
            }
            Some(other) => Err(format!("format « {other} » inconnu")),
            // Version 0: the bare circuit.
            None if v.get("components").is_some() => serde_json::from_value::<Circuit>(v).map(Self::new).map_err(|e| format!("circuit invalide ({e})")),
            None => Err("ce n'est pas un fichier StormSheet".into()),
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::app::EXAMPLES;

    #[test]
    fn roundtrip() {
        let mut c: Circuit = serde_json::from_str(EXAMPLES[9].1).unwrap();
        c.components[0].part = Some("1N4007".into());
        c.start = circuit::Start::PowerOn;
        let mut f = StormFile::new(c);
        f.scopes.push(ScopeSettings { label: "OSC1".into(), detached: true });
        f.probes.push("R1".into());
        f.view = Some(View { zoom: 24.0, pan: [10.0, -3.5] });
        assert_eq!(f.parts.len(), 1);
        let back = StormFile::parse(&f.to_json()).unwrap();
        assert_eq!(back, f);
        assert!(f.to_json().contains("\"format\": \"stormsheet\"") && f.to_json().contains("\"version\": 1"));
    }

    #[test]
    fn start_mode_defaults_to_the_operating_point() {
        let old = "{\"format\": \"stormsheet\", \"version\": 1, \"circuit\": {\"components\": [], \"wires\": []}}";
        assert_eq!(StormFile::parse(old).unwrap().circuit.start, circuit::Start::OperatingPoint);
        // The examples about a start from zero say so in their JSON.
        let start = |n: &str| serde_json::from_str::<Circuit>(EXAMPLES.iter().find(|e| e.0 == n).unwrap().1).unwrap().start;
        assert_eq!(start("Charge RC avec oscilloscope"), circuit::Start::PowerOn);
        assert_eq!(start("Ampli non-inverseur (AOP)"), circuit::Start::OperatingPoint);
    }

    #[test]
    fn migrates_plain_circuit_json() {
        for (name, json) in EXAMPLES {
            let f = StormFile::parse(json).unwrap_or_else(|e| panic!("{name}: {e}"));
            assert_eq!(f.version, VERSION);
            assert_eq!(f.circuit, serde_json::from_str::<Circuit>(json).unwrap(), "{name}");
            assert!(f.view.is_none() && f.scopes.is_empty());
        }
    }

    #[test]
    fn corrupted_files_are_errors() {
        let good = StormFile::new(serde_json::from_str(EXAMPLES[0].1).unwrap()).to_json();
        for bad in [
            "",
            "{",
            "null",
            "[1, 2]",
            "{\"hello\": 1}",
            "{\"format\": \"kicad\", \"version\": 1}",
            "{\"format\": \"stormsheet\", \"version\": 99, \"circuit\": {\"components\": [], \"wires\": []}}",
            "{\"format\": \"stormsheet\", \"version\": 1}",
            "{\"components\": [{\"kind\": \"Nope\"}], \"wires\": []}",
            &good[..good.len() / 2],
            &good.replace("\"wires\"", "\"wirez\""),
        ] {
            assert!(StormFile::parse(bad).is_err(), "accepted: {bad:.80}");
        }
        // Binary garbage.
        let bytes: Vec<u8> = (0..200u32).map(|i| (i * 7919 % 251) as u8).collect();
        assert!(StormFile::parse(&String::from_utf8_lossy(&bytes)).is_err());
    }
}
