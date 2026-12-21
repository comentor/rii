//! The rollouts as rii writes them: `rollouts/<n>.json`, rewritten after every step while the
//! rollout goes (verdict `running`). Every new step becomes a line of the logs (`rollout.*`), every
//! change of a record goes to the rollout panel. It does not matter who started the rollout: the
//! page's terminal, a shell or the demo script.

use crate::bus::{entry, Bus};
use serde_json::{json, Value};
use std::collections::BTreeMap;
use std::path::{Path, PathBuf};
use std::sync::Arc;
use std::time::{Duration, SystemTime};

/// The level of a rollout step, by its kind.
pub fn step_level(kind: &str) -> &'static str {
    match kind {
        "health.red"
        | "device.refused"
        | "rollback.failed"
        | "rollout.failed"
        | "preflight.red"
        | "rollback.unverified"
        | "rollout.held" => "error",
        "rollback.done"
        | "rollout.stopped"
        | "rollout.not_started"
        | "hub.failed"
        | "health.note"
        | "device.held" => "warn",
        "" => "debug",
        _ => "info",
    }
}

/// What the rollout panel and the logs say for the verdict.
pub fn verdict_word(v: &str) -> String {
    v.to_uppercase()
}

#[derive(Default)]
pub struct Watch {
    /// n → (modified, steps already logged, verdict)
    known: BTreeMap<u32, (SystemTime, usize, String)>,
    primed: bool,
}

impl Watch {
    /// One look at the folder: what changed goes to the bus. The first look only fills the history
    /// (old steps are not replayed into the logs).
    pub fn scan(&mut self, dir: &Path, bus: &Bus) {
        let mut files: Vec<(u32, PathBuf, SystemTime)> = std::fs::read_dir(dir)
            .map(|d| {
                d.filter_map(|e| e.ok())
                    .filter_map(|e| {
                        let p = e.path();
                        let n: u32 = p.file_stem()?.to_str()?.parse().ok()?;
                        (p.extension()? == "json").then_some(())?;
                        Some((n, p.clone(), e.metadata().ok()?.modified().ok()?))
                    })
                    .collect()
            })
            .unwrap_or_default();
        files.sort_by_key(|f| f.0);
        // A record that vanished (a wiped folder, a fresh local fleet, or one file deleted): the page forgets the rollouts
        // and the ones still there go out again. Only the vanished entries leave `known`, so the steps of the others,
        // which were logged already, are not logged a second time.
        if self.known.keys().any(|n| !files.iter().any(|f| f.0 == *n)) {
            self.known.retain(|n, _| files.iter().any(|f| f.0 == *n));
            for k in self.known.values_mut() {
                k.0 = SystemTime::UNIX_EPOCH; // "changed": read again and sent again
            }
            bus.rollouts_reset();
        }
        for (n, path, mtime) in files {
            if self.known.get(&n).is_some_and(|k| k.0 == mtime) {
                continue;
            }
            let rec = match std::fs::read_to_string(&path)
                .map_err(|e| e.to_string())
                .and_then(|t| serde_json::from_str::<Value>(&t).map_err(|e| e.to_string()))
            {
                Ok(rec) => rec,
                Err(why) => {
                    // A record that cannot be read is shown, not left out: the page has a row for it (verdict `unreadable`)
                    // and the logs say so, once for this version of the file. rii does not number a rollout over it.
                    let why = format!("the record rollouts/{n}.json cannot be read: {why}");
                    let mut e = entry(
                        0.0,
                        "fleet",
                        "error",
                        "rollout.unreadable",
                        format!("rollout {n}: {why}"),
                        "rollout",
                    );
                    e["rollout"] = n.into();
                    bus.log(e);
                    self.known.insert(n, (mtime, 0, "unreadable".into()));
                    bus.rollout(n, json!({"n": n, "kind": "", "artifact": "", "project": "", "started": 0.0, "finished": 0.0, "waves": [], "steps": [], "verdict": "unreadable", "reason": why}));
                    continue;
                }
            };
            let steps = rec["steps"].as_array().cloned().unwrap_or_default();
            let verdict = rec["verdict"].as_str().unwrap_or("").to_string();
            let (logged, was) = self.known.get(&n).map(|k| (k.1, k.2.clone())).unwrap_or((
                if self.primed { 0 } else { steps.len() },
                if self.primed {
                    String::new()
                } else {
                    verdict.clone()
                },
            ));
            for s in steps.iter().skip(logged) {
                let kind = s["kind"].as_str().unwrap_or("");
                let dev = s["device"]
                    .as_str()
                    .filter(|d| !d.is_empty())
                    .unwrap_or("fleet");
                let mut e = entry(
                    s["at"].as_f64().unwrap_or(0.0),
                    dev,
                    step_level(kind),
                    &format!("rollout.{}", if kind.is_empty() { "detail" } else { kind }),
                    s["what"].as_str().unwrap_or("").to_string(),
                    "rollout",
                );
                e["rollout"] = n.into();
                bus.log(e);
            }
            if verdict != was && verdict != "running" && !verdict.is_empty() {
                let reason = rec["reason"]
                    .as_str()
                    .map(|r| format!(" — {r}"))
                    .unwrap_or_default();
                let level = match verdict.as_str() {
                    "green" => "info",
                    "partial" => "warn",
                    _ => "error",
                };
                let mut e = entry(
                    rec["finished"].as_f64().unwrap_or(0.0),
                    "fleet",
                    level,
                    "rollout.verdict",
                    format!("rollout {n} → {}{reason}", verdict_word(&verdict)),
                    "rollout",
                );
                e["rollout"] = n.into();
                bus.log(e);
            }
            self.known.insert(n, (mtime, steps.len(), verdict));
            bus.rollout(n, rec);
        }
        self.primed = true;
    }
}

pub fn spawn(bus: Arc<Bus>, dir: PathBuf) {
    tokio::spawn(async move {
        let mut w = Watch::default();
        loop {
            w.scan(&dir, &bus);
            tokio::time::sleep(Duration::from_millis(400)).await;
        }
    });
}

#[cfg(test)]
mod tests {
    use super::*;

    fn write(dir: &Path, n: u32, verdict: &str, steps: &[(&str, &str, &str)]) {
        let steps: Vec<Value> = steps
            .iter()
            .enumerate()
            .map(|(i, (d, k, w))| json!({"at": i as f64, "device": d, "kind": k, "what": w}))
            .collect();
        let rec = json!({"n": n, "kind": "code", "verdict": verdict, "steps": steps, "reason": if verdict == "rolled-back" { json!("d1 (wave 1): return_cost_error = 0.05, must be ≤ 0.025") } else { Value::Null }, "finished": 9.0});
        std::fs::write(dir.join(format!("{n}.json")), rec.to_string()).unwrap();
        // The watcher tells a rewrite by its time: make every write a new one.
        std::thread::sleep(Duration::from_millis(15));
    }

    fn kinds(bus: &Bus) -> Vec<String> {
        bus.read(|s| {
            s.logs
                .iter()
                .map(|e| {
                    format!(
                        "{}:{}",
                        e["device"].as_str().unwrap(),
                        e["kind"].as_str().unwrap()
                    )
                })
                .collect()
        })
    }

    #[test]
    fn the_gate_steps_have_their_own_levels() {
        assert_eq!(step_level("device.held"), "warn");
        assert_eq!(step_level("rollout.held"), "error");
        assert_eq!(step_level("rollout.requires"), "info");
    }

    #[test]
    fn one_record_vanishing_does_not_log_the_history_of_the_others_again() {
        let dir = std::env::temp_dir().join(format!("rii-ui-rollouts-gone-{}", std::process::id()));
        let _ = std::fs::remove_dir_all(&dir);
        std::fs::create_dir_all(&dir).unwrap();
        let bus = Bus::new(json!({}));
        let mut w = Watch::default();
        write(
            &dir,
            1,
            "green",
            &[
                ("", "rollout.start", "rollout 1"),
                ("", "rollout.green", "green"),
            ],
        );
        write(
            &dir,
            2,
            "running",
            &[
                ("", "rollout.start", "rollout 2"),
                ("", "wave.start", "wave 1 of 2: d1"),
            ],
        );
        w.scan(&dir, &bus);
        write(
            &dir,
            2,
            "running",
            &[
                ("", "rollout.start", "rollout 2"),
                ("", "wave.start", "wave 1 of 2: d1"),
                ("d1", "device.updated", "d1 updated"),
            ],
        );
        w.scan(&dir, &bus);
        assert_eq!(
            kinds(&bus),
            ["d1:rollout.device.updated"],
            "only the new step is a log line"
        );

        std::fs::remove_file(dir.join("1.json")).unwrap();
        w.scan(&dir, &bus);
        w.scan(&dir, &bus);
        assert_eq!(
            kinds(&bus),
            ["d1:rollout.device.updated"],
            "nothing is logged a second time"
        );
        assert_eq!(
            bus.read(|s| s.rollouts.keys().copied().collect::<Vec<_>>()),
            [2],
            "the page has the one that is left"
        );

        // and it still follows that one: the next step is a new log line, once
        write(
            &dir,
            2,
            "running",
            &[
                ("", "rollout.start", "rollout 2"),
                ("", "wave.start", "wave 1 of 2: d1"),
                ("d1", "device.updated", "d1 updated"),
                ("d1", "health.green", "health green"),
            ],
        );
        w.scan(&dir, &bus);
        assert_eq!(
            kinds(&bus),
            ["d1:rollout.device.updated", "d1:rollout.health.green"]
        );
        let _ = std::fs::remove_dir_all(&dir);
    }

    #[test]
    fn a_record_that_cannot_be_read_gets_a_row_and_a_log_line_not_silence() {
        let dir =
            std::env::temp_dir().join(format!("rii-ui-rollouts-unreadable-{}", std::process::id()));
        let _ = std::fs::remove_dir_all(&dir);
        std::fs::create_dir_all(&dir).unwrap();
        let bus = Bus::new(json!({}));
        let mut w = Watch::default();
        write(&dir, 1, "green", &[("", "rollout.start", "rollout 1")]);
        std::fs::write(dir.join("2.json"), "{\"n\": 2, \"steps\": [").unwrap();
        std::thread::sleep(Duration::from_millis(15)); // the watcher tells a rewrite by its time
        w.scan(&dir, &bus);
        w.scan(&dir, &bus);
        let row = bus
            .read(|s| s.rollouts.get(&2).cloned())
            .expect("the page has a row for rollout 2");
        assert_eq!(row["verdict"], "unreadable", "{row}");
        assert!(
            row["reason"]
                .as_str()
                .unwrap()
                .contains("rollouts/2.json cannot be read"),
            "{row}"
        );
        assert_eq!(
            kinds(&bus),
            ["fleet:rollout.unreadable"],
            "said once, on the first look too"
        );
        assert_eq!(
            bus.read(|s| s.logs.back().unwrap()["level"].clone()),
            "error"
        );

        // Mended: the record takes the row's place and nothing more is said.
        write(&dir, 2, "green", &[("", "rollout.start", "rollout 2")]);
        w.scan(&dir, &bus);
        assert_eq!(bus.read(|s| s.rollouts[&2]["verdict"].clone()), "green");
        let _ = std::fs::remove_dir_all(&dir);
    }

    #[test]
    fn new_steps_of_a_live_rollout_become_log_lines_once_and_the_verdict_closes_it() {
        let dir = std::env::temp_dir().join(format!("rii-ui-rollouts-{}", std::process::id()));
        let _ = std::fs::remove_dir_all(&dir);
        std::fs::create_dir_all(&dir).unwrap();
        let bus = Bus::new(json!({}));
        let mut w = Watch::default();
        write(
            &dir,
            1,
            "green",
            &[
                ("", "rollout.start", "rollout 1"),
                ("", "rollout.green", "green"),
            ],
        );
        w.scan(&dir, &bus);
        assert!(
            kinds(&bus).is_empty(),
            "the history before the page started is not replayed into the logs"
        );
        assert_eq!(bus.read(|s| s.rollouts.len()), 1);

        write(
            &dir,
            2,
            "running",
            &[
                ("", "rollout.start", "rollout 2"),
                ("", "wave.start", "wave 1 of 2: d1"),
            ],
        );
        w.scan(&dir, &bus);
        write(
            &dir,
            2,
            "rolled-back",
            &[
                ("", "rollout.start", "rollout 2"),
                ("", "wave.start", "wave 1 of 2: d1"),
                ("d1", "health.red", "health RED"),
                ("d1", "rollback.done", "rolled back"),
            ],
        );
        w.scan(&dir, &bus);
        w.scan(&dir, &bus);
        assert_eq!(
            kinds(&bus),
            [
                "fleet:rollout.rollout.start",
                "fleet:rollout.wave.start",
                "d1:rollout.health.red",
                "d1:rollout.rollback.done",
                "fleet:rollout.verdict"
            ]
        );
        let last = bus.read(|s| s.logs.back().cloned().unwrap());
        assert_eq!(
            last["text"],
            "rollout 2 → ROLLED-BACK — d1 (wave 1): return_cost_error = 0.05, must be ≤ 0.025"
        );
        assert_eq!(last["level"], "error");

        // A fresh fleet wipes the folder: the history starts again.
        std::fs::remove_dir_all(&dir).unwrap();
        w.scan(&dir, &bus);
        assert_eq!(bus.read(|s| s.rollouts.len()), 0);
        let _ = std::fs::remove_dir_all(&dir);
    }
}
