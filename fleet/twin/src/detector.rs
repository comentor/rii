//! A stand-in for the boat detector: not a network, only how it behaves, as numbers.
//!
//! A model file (`payloads/models/*.toml`) gives, for each light, the chance to see a boat in one
//! pass of the camera footprint over it and the rate of false alarms per km of surveyed path.
//! The twin draws boats and alarms from these; the brain never sees the model.

use serde::{Deserialize, Serialize};
use std::path::Path;

/// The `schema` a model file must carry, so that a stray file is never taken for a model. One file and one schema for the
/// twin and for the drone: `rii_proto::model` defines it and the rest of the manifest (the network, its compatibility, where it came from).
pub const SCHEMA: &str = rii_proto::model::SCHEMA;

#[derive(Clone, Copy, Debug, PartialEq, Deserialize, Serialize)]
pub struct LightParams {
    /// Probability of seeing a boat in one pass of the footprint over it, 0..1.
    pub p_detect: f64,
    /// False alarms per km of path flown with the camera on the ground.
    pub false_per_km: f64,
}

impl LightParams {
    /// The chance of at least one false alarm over `metres` of surveyed path (Poisson).
    pub fn p_false(&self, metres: f64) -> f64 {
        1.0 - (-self.false_per_km * metres / 1000.0).exp()
    }
}

#[derive(Clone, Debug, PartialEq, Deserialize, Serialize)]
pub struct Detector {
    pub schema: String,
    pub name: String,
    pub day: LightParams,
    pub evening: LightParams,
}

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Light {
    Day,
    Evening,
}

impl Light {
    pub fn parse(s: &str) -> Option<Light> {
        match s {
            "" | "day" => Some(Light::Day),
            "evening" => Some(Light::Evening),
            _ => None,
        }
    }
    pub fn as_str(&self) -> &'static str {
        match self {
            Light::Day => "day",
            Light::Evening => "evening",
        }
    }
}

impl Detector {
    pub fn parse(text: &str) -> Result<Detector, String> {
        let d: Detector = toml::from_str(text).map_err(|e| format!("not a detector model: {e}"))?;
        if d.schema != SCHEMA {
            return Err(format!("schema is '{}', expected '{SCHEMA}'", d.schema));
        }
        for (light, p) in [("day", d.day), ("evening", d.evening)] {
            if !(0.0..=1.0).contains(&p.p_detect)
                || p.false_per_km < 0.0
                || !p.false_per_km.is_finite()
            {
                return Err(format!(
                    "[{light}]: p_detect must be 0..1 and false_per_km ≥ 0"
                ));
            }
        }
        Ok(d)
    }

    pub fn load(path: &Path) -> Result<Detector, String> {
        let text = std::fs::read_to_string(path).map_err(|e| format!("{}: {e}", path.display()))?;
        Detector::parse(&text).map_err(|e| format!("{}: {e}", path.display()))
    }

    pub fn under(&self, light: Light) -> LightParams {
        match light {
            Light::Day => self.day,
            Light::Evening => self.evening,
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn a_model_file_parses_and_a_stray_file_does_not() {
        let ok = "schema = \"robolab.detector.v2\"\nname = \"m\"\n[day]\np_detect = 0.9\nfalse_per_km = 0.1\n[evening]\np_detect = 0.5\nfalse_per_km = 2.0\n";
        let d = Detector::parse(ok).unwrap();
        assert_eq!(d.under(Light::Evening).false_per_km, 2.0);
        assert!(Detector::parse("stub-model model_latency_ms=12 false_alarms=0").is_err());
        assert!(Detector::parse(&ok.replace("v2", "v9")).is_err());
        assert!(Detector::parse(&ok.replace("0.9", "1.5")).is_err());
    }
}
