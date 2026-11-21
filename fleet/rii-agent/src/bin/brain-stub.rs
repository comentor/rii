//! brain-stub — a STAND-IN for the drone's brain, until the real one (zenoh + ROS 2) exists.
//!
//! It does not fly anything. Each "sortie" it runs the fast twin with this drone on the logic its
//! release names (`brain.toml`) and writes the twin's numbers for this drone to `health.json`,
//! marked `"stub": true`. It also plays the pad: `docked` is 0 while the sortie lasts. The weather,
//! the light and the peers' logic come from `scenario.json` (the agent's PUT /scenario). When the
//! scenario names a light (a model rollout sets one), the current model flies as the twin's boat
//! detector; with no light there are no boats, as in the pre-flight.

use rii_proto::{Health, Scenario, HEALTH_NUMBERS};
use std::collections::BTreeMap;
use std::path::PathBuf;
use std::time::{Duration, SystemTime, UNIX_EPOCH};

#[derive(serde::Deserialize)]
struct BrainToml {
    logic: String,
    #[serde(default = "two")]
    sortie_seconds: f64,
    #[serde(default = "two")]
    charge_seconds: f64,
}
fn two() -> f64 {
    2.0
}

fn env(name: &str) -> String {
    std::env::var(name).unwrap_or_default()
}

fn main() {
    let brain: BrainToml = match std::fs::read_to_string("brain.toml").map_err(|e| e.to_string()).and_then(|t| toml::from_str(&t).map_err(|e| e.to_string())) {
        Ok(b) => b,
        Err(e) => {
            eprintln!("brain-stub: cannot read brain.toml in the release: {e}");
            std::process::exit(1);
        }
    };
    let (work, root) = (PathBuf::from(env("RII_WORK")), PathBuf::from(env("RII_ROOT")));
    let index: usize = env("RII_INDEX").parse().unwrap_or(1).clamp(1, 4);
    let twin = std::env::var("RII_TWIN").unwrap_or_else(|_| "twin".into());
    let site = std::env::var("RII_SITE").unwrap_or_else(|_| include_str!("../../../../patrol/DEFAULT_SITE").into());
    println!("brain-stub (a stand-in, not a brain): drone {index}, logic {}", brain.logic);
    // The pad is written whole or not at all: the agent reads it at any moment, and a file that is empty for
    // an instant must not look like a drone that is landed (or one that is flying).
    let pad = |on: bool| {
        let tmp = work.join("docked.tmp");
        let _ = std::fs::write(&tmp, if on { "1" } else { "0" }).and_then(|_| std::fs::rename(&tmp, work.join("docked")));
    };
    for sortie in 1u64.. {
        pad(true);
        std::thread::sleep(Duration::from_secs_f64(brain.charge_seconds));
        pad(false);
        let sc: Scenario = std::fs::read_to_string(work.join("scenario.json")).ok().and_then(|t| serde_json::from_str(&t).ok()).unwrap_or(Scenario { minutes: 30.0, seed: 1, ..Default::default() });
        let peers = if sc.peers.is_empty() { brain.logic.clone() } else { sc.peers.clone() };
        let fleet: Vec<String> = (1..=4).map(|i| if i == index { brain.logic.clone() } else { peers.clone() }).collect();
        // The model that is current at take-off flies this sortie; a new one waits for the next.
        let model: Option<String> = std::fs::read_to_string(root.join("model-history.json")).ok().and_then(|t| serde_json::from_str::<Vec<String>>(&t).ok()).and_then(|h| h.last().cloned());
        // No light = no boats: a code rollout flies the same world as its pre-flight did, so the code
        // is the only thing that changed. Only a model rollout sets the light and flies the model.
        let light = sc.light.clone();
        let out = work.join("twin");
        let mut cmd = std::process::Command::new(&twin);
        cmd.args(["--site", &site, "--fleet", &fleet.join(","), "--no-trace", "--out"])
            .arg(&out)
            .args(["--wind", &format!("{},{}", sc.wind[0], sc.wind[1]), "--gust", &sc.gust.to_string()])
            .args(["--seed", &sc.seed.to_string(), "--minutes", &sc.minutes.to_string()]);
        if let (Some(m), false) = (&model, light.is_empty()) {
            // The model file is the detector's parameters; the twin refuses a file that is not one.
            cmd.arg("--detector").arg(root.join("models").join(m)).args(["--light", &light]);
        }
        let run = cmd.output();
        std::thread::sleep(Duration::from_secs_f64(brain.sortie_seconds));
        let mut numbers: BTreeMap<String, Option<f64>> = HEALTH_NUMBERS.iter().map(|k| (k.to_string(), None)).collect();
        match run {
            Ok(o) if o.status.success() => {
                let s: serde_json::Value = std::fs::read_to_string(out.join("summary.json")).ok().and_then(|t| serde_json::from_str(&t).ok()).unwrap_or_default();
                numbers = rii_proto::twin_numbers(&s, index);
            }
            Ok(o) => eprintln!("brain-stub: the twin failed: {}", String::from_utf8_lossy(&o.stderr).trim()),
            Err(e) => eprintln!("brain-stub: cannot run the twin '{twin}': {e}"),
        }
        let h = Health {
            release: Some(env("RII_RELEASE")),
            model,
            sortie,
            at: SystemTime::now().duration_since(UNIX_EPOCH).map(|d| d.as_secs_f64()).unwrap_or(0.0),
            stub: true,
            numbers,
            ..Health::default()
        };
        let tmp = work.join("health.json.tmp");
        if std::fs::write(&tmp, serde_json::to_string_pretty(&h).unwrap()).and_then(|_| std::fs::rename(&tmp, work.join("health.json"))).is_err() {
            eprintln!("brain-stub: cannot write health.json");
        }
        println!(
            "sortie {sortie} done: fleet {} · landing charge {:?} · way home off by {:?} · false alarms per sortie {:?} · model {:?} {}",
            fleet.join(","),
            h.numbers["min_landing_charge"],
            h.numbers["return_cost_error"],
            h.numbers["false_alarms"],
            h.model,
            if light.is_empty() { "not flown (no boats in a code rollout)".to_string() } else { format!("flown in the {light}") }
        );
    }
}
