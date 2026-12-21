//! The boat detector seam. Today the only detector is the twin's emulation: the model file gives
//! a chance per pass and a false-alarm rate per km, boats come from the same seeded world as the
//! twin's. A real detector (an ONNX network on the camera frames) implements [`Detector`] too.

use patrol_core::{float_order, Site};
use std::path::PathBuf;
use std::time::Instant;
use twin::detector::LightParams;
use twin::world::{draw_boats, look, Boat, Look, Rng, BOAT_SALT};
use twin::{Detector as Model, Light};

/// One camera look per decision step.
pub trait Detector: Send {
    /// The model's name (`boat-good`, …), for telemetry.
    fn name(&self) -> &str;
    /// The drone stands at (x, y) after moving `step_m`; `looking`: the camera sees the ground from
    /// patrol height; `busy`: the drone circles over an earlier alarm and raises no new one.
    fn look(&mut self, now: f64, x: f64, y: f64, step_m: f64, looking: bool, busy: bool) -> Look;
    /// The 95th percentile of the time one look took, ms (None before the first look). For [`Emulated`] this is the time
    /// the emulation itself took, not an inference.
    fn latency_ms_p95(&self) -> Option<f64>;
    /// Forget the latencies (a new sortie).
    fn reset_latency(&mut self);
    /// The alarm threshold, 0..1 (registry `threshold`; 0.5 is the model as it came). A detector that has none ignores it.
    fn set_threshold(&mut self, _threshold: f64) {}
}

/// The stand-in operating curve of the emulated detector, from the alarm threshold to its two rates (docs/params.md): the
/// model file gives one operating point, at threshold 0.5. A higher threshold asks more of a look before it alarms: false
/// alarms fall with the square of the distance from it, detections fall more slowly. This is not measured on a real model.
pub fn operating_point(base: LightParams, threshold: f64) -> LightParams {
    let s = ((1.0 - threshold) / 0.5).clamp(0.05, 2.0);
    LightParams {
        p_detect: base.p_detect.clamp(0.0, 1.0).powf(1.0 / s),
        false_per_km: base.false_per_km * s * s,
    }
}

/// The twin's detector for one drone. Boats are drawn exactly as the twin draws them for the same
/// seed, one batch for every `window_s` of sim time (batch 0 = the twin's boats); the alarms are
/// drawn from this drone's own stream.
pub struct Emulated {
    name: String,
    lp: LightParams,
    /// The model's own operating point (threshold 0.5): `lp` is derived from it.
    base: LightParams,
    site: std::sync::Arc<Site>,
    seed: u64,
    boats_n: u32,
    dwell_s: f64,
    window_s: f64,
    window: Option<i64>,
    boats: Vec<Boat>,
    rng: Rng,
    r2: f64,
    lat_ms: Vec<f64>,
}

impl Emulated {
    pub fn new(
        model: &Model,
        light: Light,
        site: std::sync::Arc<Site>,
        seed: u64,
        id: u8,
        swath: f64,
        window_s: f64,
    ) -> Emulated {
        Emulated {
            name: model.name.clone(),
            lp: model.under(light),
            base: model.under(light),
            site,
            seed,
            // The twin's defaults (`twin::Config`: 8 boats, each staying 900 s), copied here so a brain run with the
            // emulated detector meets the traffic a twin run does. A change to one wants the same change in the other.
            boats_n: 8,
            dwell_s: 900.0,
            window_s: window_s.max(1.0),
            window: None,
            boats: vec![],
            rng: Rng(seed ^ BOAT_SALT ^ ((id as u64) << 40) ^ 0x5E_ED_0F_A1_A2),
            r2: (swath / 2.0).powi(2),
            lat_ms: vec![],
        }
    }

    fn boats_for(&mut self, now: f64) {
        let w = (now / self.window_s).floor() as i64;
        if self.window == Some(w) {
            return;
        }
        // Window 0 hashes to `seed ^ BOAT_SALT` (0 times the constant is 0): the seed the twin draws its boats from.
        let mut rng = Rng(self.seed ^ BOAT_SALT ^ (w as u64).wrapping_mul(0x9E37_79B9_7F4A_7C15));
        let mut b = draw_boats(
            &self.site,
            self.boats_n,
            self.dwell_s,
            self.window_s,
            1,
            &mut rng,
        );
        let off = w as f64 * self.window_s;
        for x in b.iter_mut() {
            x.from += off;
            x.until += off;
        }
        self.boats = b;
        self.window = Some(w);
    }

    pub fn boats(&self) -> &[Boat] {
        &self.boats
    }
}

impl Detector for Emulated {
    fn name(&self) -> &str {
        &self.name
    }
    fn look(&mut self, now: f64, x: f64, y: f64, step_m: f64, looking: bool, busy: bool) -> Look {
        let t0 = Instant::now();
        self.boats_for(now);
        let lp = self.lp;
        let out = look(
            &lp,
            &mut self.boats,
            0,
            x,
            y,
            step_m,
            looking,
            busy,
            self.r2,
            now,
            &mut self.rng,
        );
        if looking {
            self.lat_ms.push(t0.elapsed().as_secs_f64() * 1000.0);
        }
        out
    }
    fn latency_ms_p95(&self) -> Option<f64> {
        if self.lat_ms.is_empty() {
            return None;
        }
        let mut v = self.lat_ms.clone();
        v.sort_by(|a, b| float_order(*a, *b));
        Some(v[((v.len() as f64 * 0.95) as usize).min(v.len() - 1)])
    }
    fn reset_latency(&mut self) {
        self.lat_ms.clear();
    }
    fn set_threshold(&mut self, threshold: f64) {
        self.lp = operating_point(self.base, threshold);
    }
}

/// Where the current model comes from.
#[derive(Clone, Debug)]
pub enum ModelSource {
    None,
    /// One model file (a manual run).
    File(PathBuf),
    /// The rii agent's root: `model-history.json` names the current model, `models/<id>.d/model.toml` is its manifest
    /// (see [`rii_proto::model_config_path`]); the rates are read from there, the network is not loaded.
    RiiRoot(PathBuf),
}

impl ModelSource {
    /// The id and the parsed model that are current now. The id is what health.json reports.
    pub fn current(&self) -> Result<Option<(String, Model)>, String> {
        let (id, path) = match self {
            ModelSource::None => return Ok(None),
            ModelSource::File(p) => (
                p.file_name()
                    .map(|n| n.to_string_lossy().to_string())
                    .unwrap_or_default(),
                p.clone(),
            ),
            ModelSource::RiiRoot(root) => {
                let Ok(text) = std::fs::read_to_string(root.join("model-history.json")) else {
                    return Ok(None);
                };
                let h: Vec<String> =
                    serde_json::from_str(&text).map_err(|e| format!("model-history.json: {e}"))?;
                let Some(id) = h.last().cloned() else {
                    return Ok(None);
                };
                let p = rii_proto::model_config_path(root, &id);
                (id, p)
            }
        };
        Model::load(&path).map(|m| Some((id, m)))
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use std::path::Path;

    fn site() -> std::sync::Arc<Site> {
        twin::load_site(&Path::new(env!("CARGO_MANIFEST_DIR")).join("../../patrol/site-bc"))
            .unwrap()
    }

    fn model(day: (f64, f64)) -> Model {
        Model {
            schema: twin::detector::SCHEMA.into(),
            name: "m".into(),
            day: LightParams {
                p_detect: day.0,
                false_per_km: day.1,
            },
            evening: LightParams {
                p_detect: day.0,
                false_per_km: day.1,
            },
        }
    }

    #[test]
    fn the_first_window_has_the_twins_boats() {
        let s = site();
        let mut d = Emulated::new(
            &model((1.0, 0.0)),
            Light::Day,
            s.clone(),
            7,
            1,
            150.0,
            1800.0,
        );
        d.boats_for(10.0);
        let mine: Vec<(f64, f64, f64)> = d.boats().iter().map(|b| (b.x, b.y, b.from)).collect();
        let twins = draw_boats(&s, 8, 900.0, 1800.0, 4, &mut Rng(7 ^ BOAT_SALT));
        assert_eq!(
            mine,
            twins.iter().map(|b| (b.x, b.y, b.from)).collect::<Vec<_>>()
        );
        d.boats_for(1900.0);
        assert!(d.all_turn_up_after(1800.0));
    }

    const RATES: &str = "schema = \"robolab.detector.v2\"\nname = \"boat-good\"\n[day]\np_detect = 0.98\nfalse_per_km = 0.0\n[evening]\np_detect = 0.93\nfalse_per_km = 0.04\n";

    /// The rii agent's root with a model history and the model files as the agent leaves them.
    fn root_with(tag: &str, id: &str, files: &[(&str, &str)]) -> PathBuf {
        let root = std::env::temp_dir().join(format!("brain-model-{tag}-{}", std::process::id()));
        let _ = std::fs::remove_dir_all(&root);
        std::fs::create_dir_all(root.join("models")).unwrap();
        std::fs::write(root.join("model-history.json"), format!("[\"{id}\"]")).unwrap();
        for (path, text) in files {
            let p = root.join("models").join(path);
            std::fs::create_dir_all(p.parent().unwrap()).unwrap();
            std::fs::write(p, text).unwrap();
        }
        root
    }

    /// A model the agent has installed: `models/<id>.d/model.toml` is the manifest, and the brain reads its rates from there.
    /// A brain that cannot read them flies without a detector: a blind model then raises no false alarms and would pass the canary.
    #[test]
    fn a_model_is_read_from_the_manifest_in_its_folder() {
        let id = "0123456789abcdef-boat-good";
        let root = root_with(
            "manifest",
            id,
            &[
                (&format!("{id}.d/model.toml"), RATES),
                (&format!("{id}.d/boat-good.onnx"), "weights"),
            ],
        );
        let (got, m) = ModelSource::RiiRoot(root.clone())
            .current()
            .unwrap()
            .expect("the current model");
        assert_eq!(
            (got.as_str(), m.name.as_str()),
            (id, "boat-good"),
            "the id is what health.json reports, the rates are the manifest's"
        );
        assert_eq!(m.under(Light::Evening).false_per_km, 0.04);
        let _ = std::fs::remove_dir_all(root);
    }

    #[test]
    fn a_model_whose_manifest_is_missing_cannot_be_read() {
        let id = "0123456789abcdef-boat-good";
        let root = root_with(
            "bare",
            id,
            &[(&format!("{id}.d/boat-good.onnx"), "weights")],
        );
        let e = ModelSource::RiiRoot(root.clone()).current().unwrap_err();
        assert!(e.contains("model.toml"), "{e}");
        let _ = std::fs::remove_dir_all(root);
    }

    impl Emulated {
        fn all_turn_up_after(&self, t: f64) -> bool {
            self.boats.iter().all(|b| b.from >= t)
        }
    }

    #[test]
    fn a_perfect_camera_finds_a_boat_it_passes_and_a_blind_one_raises_false_alarms() {
        let s = site();
        let mut d = Emulated::new(
            &model((1.0, 0.0)),
            Light::Day,
            s.clone(),
            7,
            1,
            150.0,
            1800.0,
        );
        d.boats_for(0.0);
        let b = d.boats()[0].clone();
        let at = b.from + 1.0;
        let seen = d.look(at, b.x + 10.0, b.y, 10.0, true, false);
        assert_eq!(seen.alarm, Some(((b.x, b.y), true)));
        assert!(d.latency_ms_p95().unwrap() < 50.0);
        let mut blind = Emulated::new(&model((0.0, 1000.0)), Light::Day, s, 7, 1, 150.0, 1800.0);
        let seen = blind.look(1.0, 0.0, 0.0, 100.0, true, false);
        assert_eq!(
            seen.alarm,
            Some(((0.0, 0.0), false)),
            "100 m at 1000 per km is an alarm for sure"
        );
        assert_eq!(
            blind.look(2.0, 0.0, 0.0, 100.0, false, false).alarm,
            None,
            "a camera not looking raises nothing"
        );
    }

    #[test]
    fn the_threshold_moves_the_operating_point_and_half_is_the_model_as_it_came() {
        let b = LightParams {
            p_detect: 0.8,
            false_per_km: 1.0,
        };
        assert_eq!(operating_point(b, 0.5), b);
        let hi = operating_point(b, 0.8);
        assert!(
            hi.false_per_km < b.false_per_km && hi.p_detect < b.p_detect,
            "a higher threshold: fewer false alarms and fewer detections"
        );
        let lo = operating_point(b, 0.2);
        assert!(lo.false_per_km > b.false_per_km && lo.p_detect > b.p_detect);
    }
}
