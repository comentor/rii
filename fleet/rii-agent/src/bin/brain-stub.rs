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

fn die(why: String) -> ! {
    eprintln!("brain-stub: {why}");
    std::process::exit(1)
}

/// A number the environment gives, `default` when it gives none; one that is not a number is an error.
fn number(name: &str, raw: &str, default: usize) -> Result<usize, String> {
    match raw.trim() {
        "" => Ok(default),
        s => s.parse().map_err(|_| format!("{name} is '{s}', not a number")),
    }
}

/// How many drones the twin flies in the fleet, and which one of them this is (`RII_FLEET_SIZE`, default 4;
/// `RII_INDEX`, default 1). A number outside the fleet is refused: it used to be clamped to 1..4, so a
/// drone 0 or 7 quietly flew as someone else. (Not `RII_FLEET`: that is the CLI's fleet file, and a payload
/// without a lock sees the agent's whole environment.)
fn fleet_and_index(fleet: &str, index: &str) -> Result<(usize, usize), String> {
    let (fleet, index) = (number("RII_FLEET_SIZE", fleet, 4)?, number("RII_INDEX", index, 1)?);
    if !(1..=fleet).contains(&index) {
        return Err(format!("RII_INDEX {index} is not a drone of a fleet of {fleet} (RII_FLEET_SIZE, default 4)"));
    }
    Ok((fleet, index))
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
    let (fleet_size, index) = fleet_and_index(&env("RII_FLEET_SIZE"), &env("RII_INDEX")).unwrap_or_else(|e| die(e));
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
        let fleet: Vec<String> = (1..=fleet_size).map(|i| if i == index { brain.logic.clone() } else { peers.clone() }).collect();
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
            // A model that is a conda package (the agent installed it with pixi) has its config in <id>.d/model.toml.
            let file = if m.ends_with(".conda") { root.join("models").join(format!("{m}.d")).join("model.toml") } else { root.join("models").join(m) };
            cmd.arg("--detector").arg(file).args(["--light", &light]);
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

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn the_drone_is_one_of_the_fleet_or_the_stub_refuses_to_fly() {
        assert_eq!(fleet_and_index("", ""), Ok((4, 1)), "by hand: drone 1 of 4");
        assert_eq!(fleet_and_index("", "4"), Ok((4, 4)));
        assert_eq!(fleet_and_index("6", " 6 "), Ok((6, 6)), "the fleet size comes from the environment when it is given");
        assert!(fleet_and_index("", "0").unwrap_err().contains("not a drone of a fleet of 4"), "0 is not clamped to 1");
        assert!(fleet_and_index("", "5").is_err(), "5 is not clamped to 4");
        assert!(fleet_and_index("3", "4").is_err());
        assert!(fleet_and_index("0", "1").is_err());
        assert!(fleet_and_index("", "two").unwrap_err().contains("not a number"));
    }
}
