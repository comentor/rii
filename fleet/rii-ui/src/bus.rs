//! The one state of the page and its live stream. Every source writes here; every browser tab reads
//! a snapshot first and then the messages as they come (SSE). The store and the stream change under
//! one lock, so a tab that connects never misses or doubles a message between the two.

use serde_json::{json, Value};
use std::collections::{BTreeMap, VecDeque};
use std::sync::{Arc, Mutex};
use std::time::{SystemTime, UNIX_EPOCH};
use tokio::sync::broadcast;

const LOGS_KEPT: usize = 5000;
const LOGS_IN_SNAPSHOT: usize = 2000;
const TERM_KEPT: usize = 4000;
const TRAIL_KEPT: usize = 300;
const MARKS_KEPT: usize = 40;
/// The jobs of the terminal the snapshot carries (the newest; one that still runs is never dropped).
const JOBS_KEPT: usize = 200;
/// The devices telemetry and trails are kept for. The name comes from the publisher (the Zenoh plane has no
/// authentication), so the maps are bounded: a device past the limit is ignored, one already known goes on.
pub const DEVICES_KEPT: usize = 64;
const DEVICE_NAME_MAX: usize = 64;

pub fn now() -> f64 {
    SystemTime::now().duration_since(UNIX_EPOCH).map(|d| d.as_secs_f64()).unwrap_or(0.0)
}

/// One line of the logs: who, how bad, what kind, what, and where it came from
/// (`agent` · `agent-log` · `rollout` · `telemetry` · `ui`).
pub fn entry(t: f64, device: &str, level: &str, kind: &str, text: impl Into<String>, src: &str) -> Value {
    json!({"t": t, "device": device, "level": level, "kind": kind, "text": text.into(), "src": src})
}

#[derive(Default)]
pub struct Store {
    /// What does not change while the server runs: devices, presets, the sources.
    pub info: Value,
    pub telemetry: BTreeMap<String, Value>,
    /// Per drone: [x, y, clock] of its latest positions.
    pub trails: BTreeMap<String, VecDeque<[f64; 3]>>,
    pub logs: VecDeque<Value>,
    pub fleet: BTreeMap<String, Value>,
    pub rollouts: BTreeMap<u32, Value>,
    pub term: VecDeque<Value>,
    pub jobs: BTreeMap<u64, Value>,
    pub hdr: Value,
    pub ages: Value,
    /// Recent detections, drawn as rings on the map.
    pub marks: VecDeque<Value>,
    /// Per device: its `GET /system` report without the package lists (or the error of asking).
    pub systems: BTreeMap<String, Value>,
    /// What the hubs hold about every drone (desired, reports, per-hub counts), see pull.rs.
    pub pull: Value,
}

pub struct Bus {
    tx: broadcast::Sender<Arc<str>>,
    store: Mutex<Store>,
}

impl Bus {
    pub fn new(info: Value) -> Bus {
        Bus { tx: broadcast::channel(16384).0, store: Mutex::new(Store { info, hdr: json!({}), ..Store::default() }) }
    }

    fn send(&self, ty: &str, d: &Value) {
        let _ = self.tx.send(Arc::from(json!({"t": ty, "d": d}).to_string()));
    }

    /// The snapshot every new tab starts from, and the stream after it.
    pub fn subscribe(&self) -> (String, broadcast::Receiver<Arc<str>>) {
        let s = self.store.lock().unwrap();
        let rx = self.tx.subscribe();
        (json!({"t": "snapshot", "d": snapshot(&s)}).to_string(), rx)
    }

    pub fn snapshot(&self) -> Value {
        snapshot(&self.store.lock().unwrap())
    }

    #[cfg(test)]
    pub fn read<R>(&self, f: impl FnOnce(&Store) -> R) -> R {
        f(&self.store.lock().unwrap())
    }

    /// The newest frame of a device. `rx` is added: when it arrived, by this machine's clock, so that the page can tell
    /// a drone that went quiet from one that is flying (the publisher's own `t` may be on another clock).
    pub fn telemetry(&self, mut v: Value) {
        let Some(dev) = v["device"].as_str().map(str::to_string) else { return };
        if dev.is_empty() || dev.len() > DEVICE_NAME_MAX {
            return;
        }
        let mut s = self.store.lock().unwrap();
        if !s.telemetry.contains_key(&dev) && s.telemetry.len() >= DEVICES_KEPT {
            return;
        }
        v["rx"] = json!(now());
        if let (Some(x), Some(y)) = (v["pos_m"][0].as_f64(), v["pos_m"][1].as_f64()) {
            if v["kind"] == "drone" {
                let clock = v["sim_t"].as_f64().or(v["t"].as_f64()).unwrap_or(0.0);
                let tr = s.trails.entry(dev.clone()).or_default();
                if tr.len() >= TRAIL_KEPT {
                    tr.pop_front();
                }
                tr.push_back([x, y, clock]);
            }
        }
        self.send("tel", &v);
        s.telemetry.insert(dev, v);
    }

    pub fn log(&self, e: Value) {
        let mut s = self.store.lock().unwrap();
        if s.logs.len() >= LOGS_KEPT {
            s.logs.pop_front();
        }
        self.send("log", &e);
        s.logs.push_back(e);
    }

    pub fn fleet(&self, device: &str, v: Value) {
        let mut s = self.store.lock().unwrap();
        if s.fleet.get(device) == Some(&v) {
            return;
        }
        self.send("fleet", &v);
        s.fleet.insert(device.to_string(), v);
    }

    pub fn rollout(&self, n: u32, v: Value) {
        let mut s = self.store.lock().unwrap();
        self.send("rollout", &v);
        s.rollouts.insert(n, v);
    }

    /// The rollouts folder was wiped (a fresh local fleet): the history starts again.
    pub fn rollouts_reset(&self) {
        let mut s = self.store.lock().unwrap();
        s.rollouts.clear();
        self.send("rollouts_reset", &json!({}));
    }

    pub fn term(&self, chunk: Value) {
        let mut s = self.store.lock().unwrap();
        if s.term.len() >= TERM_KEPT {
            s.term.pop_front();
        }
        self.send("term", &chunk);
        s.term.push_back(chunk);
    }

    pub fn job(&self, id: u64, v: Value) {
        let mut s = self.store.lock().unwrap();
        self.send("job", &v);
        s.jobs.insert(id, v);
        // Only the newest are kept; the oldest one that is no longer running goes first.
        while s.jobs.len() > JOBS_KEPT {
            let Some(old) = s.jobs.iter().find(|(_, j)| j["state"] != "running").map(|(k, _)| *k) else { break };
            s.jobs.remove(&old);
        }
    }

    /// Merges these fields into the header.
    pub fn hdr(&self, v: Value) {
        let mut s = self.store.lock().unwrap();
        if let (Some(h), Some(add)) = (s.hdr.as_object_mut(), v.as_object()) {
            for (k, x) in add {
                h.insert(k.clone(), x.clone());
            }
        }
        self.send("hdr", &v);
    }

    pub fn ages(&self, v: Value) {
        let mut s = self.store.lock().unwrap();
        self.send("ages", &v);
        s.ages = v;
    }

    pub fn mark(&self, v: Value) {
        let mut s = self.store.lock().unwrap();
        if s.marks.len() >= MARKS_KEPT {
            s.marks.pop_front();
        }
        self.send("mark", &v);
        s.marks.push_back(v);
    }

    pub fn system(&self, device: &str, v: Value) {
        let mut s = self.store.lock().unwrap();
        self.send("sys", &v);
        s.systems.insert(device.to_string(), v);
    }

    pub fn pull(&self, v: Value) {
        let mut s = self.store.lock().unwrap();
        self.send("pull", &v);
        s.pull = v;
    }

    /// A replay starts again from its beginning: trails and rings of the last pass go.
    pub fn restart_flight(&self) {
        let mut s = self.store.lock().unwrap();
        s.trails.clear();
        s.marks.clear();
        self.send("flight_reset", &json!({}));
    }
}

fn snapshot(s: &Store) -> Value {
    let logs: Vec<&Value> = s.logs.iter().skip(s.logs.len().saturating_sub(LOGS_IN_SNAPSHOT)).collect();
    json!({
        "info": s.info,
        "telemetry": s.telemetry.values().collect::<Vec<_>>(),
        "trails": s.trails,
        "logs": logs,
        "fleet": s.fleet.values().collect::<Vec<_>>(),
        "rollouts": s.rollouts.values().collect::<Vec<_>>(),
        "term": s.term,
        "jobs": s.jobs.values().collect::<Vec<_>>(),
        "hdr": s.hdr,
        "ages": s.ages,
        "marks": s.marks,
        "systems": s.systems.values().collect::<Vec<_>>(),
        "pull": s.pull,
    })
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn a_new_reader_gets_the_snapshot_and_then_only_what_came_after() {
        let bus = Bus::new(json!({"devices": []}));
        bus.log(entry(1.0, "d1", "info", "release.started", "before", "agent"));
        let (snap, mut rx) = bus.subscribe();
        bus.log(entry(2.0, "d1", "warn", "rollback.release", "after", "agent"));
        let snap: Value = serde_json::from_str(&snap).unwrap();
        assert_eq!(snap["d"]["logs"].as_array().unwrap().len(), 1);
        let next: Value = serde_json::from_str(&rx.try_recv().unwrap()).unwrap();
        assert_eq!((next["t"].as_str(), next["d"]["text"].as_str()), (Some("log"), Some("after")));
        assert!(rx.try_recv().is_err(), "nothing else");
    }

    #[test]
    fn telemetry_is_bounded_by_the_devices_and_stamped_with_its_arrival() {
        let bus = Bus::new(json!({}));
        let frame = |d: &str| json!({"device": d, "kind": "drone", "t": 1.0, "pos_m": [1.0, 2.0, 3.0]});
        for i in 0..DEVICES_KEPT + 20 {
            bus.telemetry(frame(&format!("x{i}")));
        }
        assert_eq!((bus.read(|s| s.telemetry.len()), bus.read(|s| s.trails.len())), (DEVICES_KEPT, DEVICES_KEPT), "a publisher cannot grow the maps without bound");
        bus.telemetry(frame("x0"));
        assert_eq!(bus.read(|s| s.trails["x0"].len()), 2, "a device already known goes on");
        bus.telemetry(frame(""));
        bus.telemetry(frame(&"n".repeat(DEVICE_NAME_MAX + 1)));
        bus.telemetry(json!([1, 2, 3]));
        assert_eq!(bus.read(|s| s.telemetry.len()), DEVICES_KEPT, "an empty, a huge or no name is ignored");
        let rx = bus.read(|s| s.telemetry["x0"]["rx"].as_f64()).unwrap();
        assert!((now() - rx).abs() < 5.0, "rx is the arrival time, by this machine's clock");
    }

    #[test]
    fn only_the_newest_jobs_are_kept_and_one_that_runs_is_never_dropped() {
        let bus = Bus::new(json!({}));
        bus.job(1, json!({"id": 1, "state": "running"}));
        for id in 2..=(JOBS_KEPT as u64 + 50) {
            bus.job(id, json!({"id": id, "state": "exited"}));
        }
        let ids: Vec<u64> = bus.read(|s| s.jobs.keys().copied().collect());
        assert_eq!(ids.len(), JOBS_KEPT);
        assert!(ids.contains(&1) && ids.contains(&(JOBS_KEPT as u64 + 50)), "the running one and the newest stay");
        assert!(!ids.contains(&2), "the oldest finished one went");
    }

    #[test]
    fn a_drone_leaves_a_trail_and_the_same_fleet_state_is_sent_once() {
        let bus = Bus::new(json!({}));
        for i in 0..3 {
            bus.telemetry(json!({"device": "d1", "kind": "drone", "t": 10.0 + i as f64, "pos_m": [i as f64, 2.0, 50.0]}));
        }
        assert_eq!(bus.read(|s| s.trails["d1"].len()), 3);
        let (_, mut rx) = bus.subscribe();
        bus.fleet("d1", json!({"presence": "Online"}));
        bus.fleet("d1", json!({"presence": "Online"}));
        assert!(rx.try_recv().is_ok() && rx.try_recv().is_err(), "an unchanged state is not sent again");
    }
}
