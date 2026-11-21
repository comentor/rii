//! The flight plane over Zenoh (docs/telemetry.md): `rii/telemetry/*` and `rii/event/*` as they
//! come from whoever publishes them (the brains, a bridge). Nothing here depends on the publisher's
//! code — only on the contract. The header's numbers (airborne, freshness) are derived from the
//! telemetry the same way the replay derives them.

use crate::agents::event_entry;
use crate::bus::{entry, now, Bus};
use crate::replay::Fresh;
use anyhow::{anyhow, Result};
use patrol_core::{Params, Site};
use rii_proto::FleetEvent;
use serde_json::{json, Value};
use std::collections::BTreeMap;
use std::sync::Arc;
use std::time::Duration;

/// What the header needs, kept from the telemetry.
pub struct Live {
    site: Arc<Site>,
    fresh: Fresh,
    last: BTreeMap<String, Value>,
    target: f64,
    p: Params,
    alarms: (u32, u32),
}

impl Live {
    /// `op`: the site's operating point (patrol height, swath), as the twin applies it; the brain's defaults without.
    pub fn new(site: Arc<Site>, target: Option<f64>, op: Option<(f64, f64)>) -> Live {
        let mut p = Params::default();
        if let Some((agl, swath)) = op {
            p.agl = agl;
            p.swath = swath;
        }
        Live { fresh: Fresh::new(site.n()), site, last: BTreeMap::new(), target: target.unwrap_or(p.fresh_t), p, alarms: (0, 0) }
    }

    pub fn telemetry(&mut self, v: &Value, t: f64) {
        self.fresh.advance(t);
        if v["kind"] == "drone" && v["airborne"] == true {
            if let (Some(x), Some(y), Some(z)) = (v["pos_m"][0].as_f64(), v["pos_m"][1].as_f64(), v["pos_m"][2].as_f64()) {
                if z - self.site.ground(x, y) >= 0.5 * self.p.agl {
                    self.fresh.see(&self.site, x, y, self.p.swath / 2.0);
                }
            }
        }
        if let Some(d) = v["device"].as_str() {
            self.last.insert(d.to_string(), v.clone());
        }
    }

    pub fn alarm(&mut self, boat: Option<bool>) {
        match boat {
            Some(true) => self.alarms.0 += 1,
            _ => self.alarms.1 += 1,
        }
    }

    pub fn hdr(&mut self, t: f64) -> Value {
        self.fresh.advance(t);
        let drones: Vec<&Value> = self.last.values().filter(|v| v["kind"] == "drone" && t - v["t"].as_f64().unwrap_or(0.0) < 10.0).collect();
        let sim_t = drones.iter().filter_map(|v| v["sim_t"].as_f64()).fold(None, |a: Option<f64>, b| Some(a.map_or(b, |a| a.max(b))));
        json!({
            "sim_t": sim_t, "clock": t, "airborne": drones.iter().filter(|v| v["airborne"] == true).count(), "drones": drones.len(),
            "fresh": self.fresh.stats(&self.site, self.target, self.target),
            "alarms": self.alarms.0 + self.alarms.1, "boats_found": self.alarms.0, "false_alarms": self.alarms.1,
            "flight": {"source": "zenoh", "state": if drones.is_empty() { "waiting" } else { "live" }},
        })
    }
}

/// One sample of `rii/telemetry/*` as the page keeps it: a JSON object with its `device` (the last word of the key
/// when the payload names none) and `src`. Whatever is not an object (an array, a number, a string) is not telemetry
/// of the contract: `None`, and the loop goes on: one bad sample must never end it.
fn telemetry_sample(key: &str, text: &str) -> Option<Value> {
    let mut v: Value = serde_json::from_str(text).ok()?;
    let o = v.as_object_mut()?;
    if !o.get("device").is_some_and(Value::is_string) {
        o.insert("device".into(), json!(key.rsplit('/').next().unwrap_or("")));
    }
    o.insert("src".into(), json!("zenoh"));
    Some(v)
}

fn zerr(what: &str) -> impl Fn(zenoh::Error) -> anyhow::Error + '_ {
    move |e| anyhow!("{what}: {e}")
}

/// `open`: Zenoh's own defaults (every interface, multicast scouting). Without it the session listens on
/// loopback only and never scouts: the Zenoh plane has no authentication.
pub async fn session(connect: &[String], listen: &[String], open: bool) -> Result<zenoh::Session> {
    let mut cfg = zenoh::Config::default();
    if !connect.is_empty() {
        cfg.insert_json5("connect/endpoints", &serde_json::to_string(connect)?).map_err(zerr("connect/endpoints"))?;
    }
    if !listen.is_empty() {
        cfg.insert_json5("listen/endpoints", &serde_json::to_string(listen)?).map_err(zerr("listen/endpoints"))?;
    } else if !open {
        cfg.insert_json5("listen/endpoints", "[\"tcp/127.0.0.1:0\"]").map_err(zerr("listen/endpoints"))?;
    }
    if !listen.is_empty() || !open {
        cfg.insert_json5("scouting/multicast/enabled", "false").map_err(zerr("scouting"))?;
    }
    zenoh::open(cfg).await.map_err(zerr("cannot open a Zenoh session"))
}

pub async fn run(bus: Arc<Bus>, site: Arc<Site>, connect: Vec<String>, open: bool, target: Option<f64>, op: Option<(f64, f64)>) -> Result<()> {
    let s = session(&connect, &[], open).await?;
    listen(bus, site, s, target, op).await
}

pub async fn listen(bus: Arc<Bus>, site: Arc<Site>, s: zenoh::Session, target: Option<f64>, op: Option<(f64, f64)>) -> Result<()> {
    let tel = s.declare_subscriber("rii/telemetry/*").await.map_err(zerr("rii/telemetry/*"))?;
    let ev = s.declare_subscriber("rii/event/*").await.map_err(zerr("rii/event/*"))?;
    bus.log(entry(now(), "fleet", "info", "ui.zenoh", "listening on rii/telemetry/* and rii/event/* over Zenoh", "ui"));
    let mut live = Live::new(site, target, op);
    let mut tick = tokio::time::interval(Duration::from_secs(1));
    let mut ages_due = 0u32;
    loop {
        tokio::select! {
            r = tel.recv_async() => {
                let Ok(sample) = r else { break };
                let Ok(text) = sample.payload().try_to_string() else { continue };
                let Some(v) = telemetry_sample(sample.key_expr().as_str(), &text) else { continue };
                live.telemetry(&v, now());
                bus.telemetry(v);
            }
            r = ev.recv_async() => {
                let Ok(sample) = r else { break };
                let Ok(text) = sample.payload().try_to_string() else { continue };
                match serde_json::from_str::<FleetEvent>(&text) {
                    Ok(e) => {
                        if e.kind.starts_with("detect.alarm") {
                            let boat = e.data["boat"].as_bool();
                            if e.data["photo_boat"].as_bool() != Some(true) {
                                live.alarm(boat);      // a boat painted in the photo is neither a found boat nor a false alarm (docs/detector.md, Live)
                            }
                            if let (Some(x), Some(y)) = (e.data["x"].as_f64(), e.data["y"].as_f64()) {
                                bus.mark(json!({"device": e.device, "x": x, "y": y, "boat": boat.unwrap_or(false), "t": e.t}));
                            }
                        }
                        let mut l = event_entry(&e);
                        l["src"] = json!("zenoh");
                        bus.log(l);
                    }
                    Err(_) => bus.log(entry(now(), "fleet", "warn", "ui.zenoh", format!("an event that is not of the contract on {}", sample.key_expr()), "ui")),
                }
            }
            _ = tick.tick() => {
                bus.hdr(live.hdr(now()));
                ages_due += 1;
                if ages_due >= 2 {
                    ages_due = 0;
                    bus.ages(json!({"age": live.fresh.grid(), "src": "zenoh"}));
                }
            }
        }
    }
    Ok(())
}

#[cfg(test)]
mod tests {
    use super::*;
    use std::path::Path;

    #[test]
    fn a_sample_that_is_not_an_object_is_dropped_and_never_panics() {
        for bad in ["[1,2,3]", "42", "\"d1\"", "true", "null", "{", ""] {
            assert!(telemetry_sample("rii/telemetry/d1", bad).is_none(), "{bad}");
        }
        let v = telemetry_sample("rii/telemetry/d1", r#"{"kind":"drone","t":1.0}"#).unwrap();
        assert_eq!((v["device"].as_str(), v["src"].as_str()), (Some("d1"), Some("zenoh")), "the key names the device");
        let v = telemetry_sample("rii/telemetry/d1", r#"{"device":"d7","t":1.0}"#).unwrap();
        assert_eq!(v["device"], "d7", "the payload's own name wins");
        let v = telemetry_sample("rii/telemetry/d2", r#"{"device":5}"#).unwrap();
        assert_eq!(v["device"], "d2", "a device that is not a string is replaced by the key's");
    }

    #[tokio::test(flavor = "multi_thread", worker_threads = 2)]
    async fn telemetry_and_events_of_the_contract_arrive_over_zenoh() {
        let site = twin::load_site(&Path::new(env!("CARGO_MANIFEST_DIR")).join("../..").join(twin::DEFAULT_SITE)).unwrap();
        let port = std::net::TcpListener::bind("127.0.0.1:0").unwrap().local_addr().unwrap().port();
        let ep = format!("tcp/127.0.0.1:{port}");
        let publisher = session(&[], &[ep.clone()], false).await.unwrap();
        let bus = Arc::new(Bus::new(json!({})));
        let sub = session(&[ep], &[], false).await.unwrap();
        tokio::spawn(listen(bus.clone(), site, sub, None, None));
        let tel = json!({"proto": 1, "device": "d1", "kind": "drone", "t": now(), "state": "PATROL", "airborne": true, "pos_m": [600.0, 700.0, 120.0], "battery": 0.6});
        let ev = FleetEvent::new("d1", now(), "info", "auction.won", "won sector 2 (bid 0.41 vs d3 0.47)", json!({}));
        for _ in 0..50 {
            publisher.put("rii/telemetry/d1", tel.to_string()).await.unwrap();
            publisher.put("rii/event/d1", serde_json::to_string(&ev).unwrap()).await.unwrap();
            tokio::time::sleep(Duration::from_millis(100)).await;
            if bus.read(|s| s.telemetry.contains_key("d1") && s.logs.iter().any(|l| l["kind"] == "auction.won")) {
                break;
            }
        }
        let (state, src) = bus.read(|s| (s.telemetry["d1"]["state"].clone(), s.telemetry["d1"]["src"].clone()));
        assert_eq!((state.as_str(), src.as_str()), (Some("PATROL"), Some("zenoh")));
        assert!(bus.read(|s| s.logs.iter().any(|l| l["kind"] == "auction.won" && l["src"] == "zenoh")));
    }
}
