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

/// A drone counts as live for this long after its newest sample arrived.
const LIVE_S: f64 = 10.0;

/// What the header needs, kept from the telemetry.
pub struct Live {
    site: Arc<Site>,
    fresh: Fresh,
    /// Per device: when its newest sample ARRIVED (this machine's clock, never the publisher's `t`) and the sample.
    last: BTreeMap<String, (f64, Value)>,
    /// The newest sim clock a live drone reported. The freshness grid ages on it, because the target (`fresh_t`) is in
    /// sim seconds and a sim may run faster than the wall; wall time only until a drone has told one.
    sim: Option<f64>,
    target: f64,
    p: Params,
    /// Alarms of a boat, of no boat, and of a publisher that does not say which.
    alarms: (u32, u32, u32),
}

impl Live {
    /// `op`: the site's operating point (patrol height, swath), as the twin applies it; the brain's defaults without.
    pub fn new(site: Arc<Site>, target: Option<f64>, op: Option<(f64, f64)>) -> Live {
        let mut p = Params::default();
        if let Some((agl, swath)) = op {
            p.agl = agl;
            p.swath = swath;
        }
        Live {
            fresh: Fresh::new(site.n()),
            site,
            last: BTreeMap::new(),
            sim: None,
            target: target.unwrap_or(p.fresh_t),
            p,
            alarms: (0, 0, 0),
        }
    }

    /// The drones that sent a sample within `LIVE_S` of `now` (this machine's clock).
    fn live(&self, now: f64) -> impl Iterator<Item = &Value> {
        self.last
            .values()
            .filter(move |(rx, v)| v["kind"] == "drone" && now - rx < LIVE_S)
            .map(|(_, v)| v)
    }

    /// The clock the freshness grid ages on: the newest sim time of the live drones. When none is live it stays where it
    /// was (the sim is not advancing); only a run that never told a sim time falls back to the wall clock.
    fn clock(&mut self, now: f64) -> f64 {
        if let Some(s) = self
            .live(now)
            .filter_map(|v| v["sim_t"].as_f64())
            .reduce(f64::max)
        {
            self.sim = Some(s);
        }
        self.sim.unwrap_or(now)
    }

    /// `recv`: when the sample arrived, by this machine's clock.
    pub fn telemetry(&mut self, v: &Value, recv: f64) {
        if let Some(d) = v["device"].as_str() {
            if self.last.contains_key(d) || self.last.len() < crate::bus::DEVICES_KEPT {
                self.last.insert(d.to_string(), (recv, v.clone()));
            }
        }
        let clk = self.clock(recv);
        self.fresh.advance(clk);
        if v["kind"] == "drone" && v["airborne"] == true {
            if let (Some(x), Some(y), Some(z)) = (
                v["pos_m"][0].as_f64(),
                v["pos_m"][1].as_f64(),
                v["pos_m"][2].as_f64(),
            ) {
                if z - self.site.ground(x, y) >= 0.5 * self.p.agl {
                    self.fresh.see(&self.site, x, y, self.p.swath / 2.0);
                }
            }
        }
    }

    /// An alarm is a found boat or a false alarm only when the publisher says which (`data.boat`, the twin knows it);
    /// one that does not say counts in the total and in neither of the two.
    pub fn alarm(&mut self, boat: Option<bool>) {
        match boat {
            Some(true) => self.alarms.0 += 1,
            Some(false) => self.alarms.1 += 1,
            None => self.alarms.2 += 1,
        }
    }

    pub fn hdr(&mut self, t: f64) -> Value {
        let clk = self.clock(t);
        self.fresh.advance(clk);
        let drones: Vec<&Value> = self.live(t).collect();
        let sim_t = drones
            .iter()
            .filter_map(|v| v["sim_t"].as_f64())
            .reduce(f64::max);
        json!({
            "sim_t": sim_t, "clock": t, "airborne": drones.iter().filter(|v| v["airborne"] == true).count(), "drones": drones.len(),
            "fresh": self.fresh.stats(&self.site, self.target, self.target),
            "alarms": self.alarms.0 + self.alarms.1 + self.alarms.2, "boats_found": self.alarms.0, "false_alarms": self.alarms.1,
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
/// loopback only and never scouts; with a certificate every link is mutual TLS.
pub async fn session(
    connect: &[String],
    listen: &[String],
    open: bool,
    tls: Option<(&rii_tls::Tls, &serde_json::Value)>,
) -> Result<zenoh::Session> {
    let mut cfg = zenoh::Config::default();
    let all: Vec<String> = connect.iter().chain(listen.iter()).cloned().collect();
    rii_tls::check_zenoh_endpoints(&all, tls.is_some(), open)?;
    if !connect.is_empty() {
        cfg.insert_json5("connect/endpoints", &serde_json::to_string(connect)?)
            .map_err(zerr("connect/endpoints"))?;
    }
    if let Some((t, acl)) = tls {
        // Mutual TLS with the certificate named `ui`. This session only subscribes and asks: the brains it connects to let a `ui`
        // put nothing (their access control), so the page cannot speak on the fleet's keys even if it tried. It holds the same access
        // control itself, so that a peer that speaks for a device it is not is not believed here either.
        for (k, v) in t.files().zenoh_keys() {
            cfg.insert_json5(&k, &v).map_err(zerr("tls"))?;
        }
        cfg.insert_json5("access_control", &acl.to_string())
            .map_err(zerr("access_control"))?;
    }
    let scheme = if tls.is_some() { "tls" } else { "tcp" };
    if !listen.is_empty() {
        cfg.insert_json5("listen/endpoints", &serde_json::to_string(listen)?)
            .map_err(zerr("listen/endpoints"))?;
    } else if !open {
        cfg.insert_json5("listen/endpoints", &format!("[\"{scheme}/127.0.0.1:0\"]"))
            .map_err(zerr("listen/endpoints"))?;
    }
    if !listen.is_empty() || !open {
        cfg.insert_json5("scouting/multicast/enabled", "false")
            .map_err(zerr("scouting"))?;
    }
    zenoh::open(cfg)
        .await
        .map_err(zerr("cannot open a Zenoh session"))
}

pub async fn run(
    bus: Arc<Bus>,
    site: Arc<Site>,
    connect: Vec<String>,
    open: bool,
    tls: Option<(rii_tls::Tls, serde_json::Value)>,
    target: Option<f64>,
    op: Option<(f64, f64)>,
) -> Result<()> {
    let s = session(&connect, &[], open, tls.as_ref().map(|(t, a)| (t, a))).await?;
    listen(bus, site, s, target, op).await
}

pub async fn listen(
    bus: Arc<Bus>,
    site: Arc<Site>,
    s: zenoh::Session,
    target: Option<f64>,
    op: Option<(f64, f64)>,
) -> Result<()> {
    let tel = s
        .declare_subscriber("rii/telemetry/*")
        .await
        .map_err(zerr("rii/telemetry/*"))?;
    let ev = s
        .declare_subscriber("rii/event/*")
        .await
        .map_err(zerr("rii/event/*"))?;
    bus.log(entry(
        now(),
        "fleet",
        "info",
        "ui.zenoh",
        "listening on rii/telemetry/* and rii/event/* over Zenoh",
        "ui",
    ));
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
                                // `boat` null: the publisher does not know the truth; the page draws a plain alarm.
                                bus.mark(json!({"device": e.device, "x": x, "y": y, "boat": boat, "t": e.t}));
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

    fn live() -> Live {
        let site = twin::load_site(
            &Path::new(env!("CARGO_MANIFEST_DIR"))
                .join("../..")
                .join(twin::DEFAULT_SITE),
        )
        .unwrap();
        Live::new(site, None, None)
    }

    /// `t`: the publisher's own wall clock (here far behind ours); `sim_t`: its sim clock, when it has one.
    fn drone(dev: &str, sim_t: Option<f64>) -> Value {
        json!({"device": dev, "kind": "drone", "t": 5.0, "sim_t": sim_t, "airborne": true, "pos_m": [600.0, 700.0, 120.0]})
    }

    fn oldest_cell(l: &Live) -> f32 {
        l.fresh.age.iter().cloned().fold(0.0, f32::max)
    }

    #[test]
    fn the_freshness_grid_ages_on_the_sim_clock_and_on_the_wall_only_without_one() {
        // a sim that runs 500 times faster than the wall: one wall second, 500 sim seconds
        let mut l = live();
        l.telemetry(&drone("d1", Some(0.0)), 1000.0);
        l.telemetry(&drone("d1", Some(500.0)), 1001.0);
        assert!((oldest_cell(&l) - 500.0).abs() < 1.0, "{}", oldest_cell(&l));
        l.hdr(1005.0);
        assert!(
            (oldest_cell(&l) - 500.0).abs() < 1.0,
            "a header tick does not age it by wall seconds: {}",
            oldest_cell(&l)
        );
        // silent drones: the sim is not advancing, the grid stays where it was
        l.hdr(2000.0);
        assert!((oldest_cell(&l) - 500.0).abs() < 1.0, "{}", oldest_cell(&l));
        // a publisher that tells no sim time: the wall clock
        let mut w = live();
        w.telemetry(&drone("d1", None), 1000.0);
        w.telemetry(&drone("d1", None), 1003.0);
        assert!((oldest_cell(&w) - 3.0).abs() < 0.5, "{}", oldest_cell(&w));
    }

    #[test]
    fn a_drone_is_live_by_the_arrival_of_its_sample_not_by_the_publishers_clock() {
        let mut l = live();
        l.telemetry(&drone("d1", Some(5.0)), 1000.0); // its own `t` is 5.0: a clock far behind ours
        let h = l.hdr(1002.0);
        assert_eq!(
            (
                h["drones"].as_u64(),
                h["airborne"].as_u64(),
                h["flight"]["state"].as_str()
            ),
            (Some(1), Some(1), Some("live")),
            "{h}"
        );
        let h = l.hdr(1011.0);
        assert_eq!(
            (h["drones"].as_u64(), h["flight"]["state"].as_str()),
            (Some(0), Some("waiting")),
            "silent for more than 10 s: {h}"
        );
    }

    #[test]
    fn an_alarm_is_a_boat_or_a_false_alarm_only_when_the_publisher_says_so() {
        let mut l = live();
        l.alarm(Some(true));
        l.alarm(Some(false));
        l.alarm(None);
        let h = l.hdr(1.0);
        assert_eq!(
            (
                h["alarms"].as_u64(),
                h["boats_found"].as_u64(),
                h["false_alarms"].as_u64()
            ),
            (Some(3), Some(1), Some(1)),
            "{h}"
        );
    }

    #[test]
    fn a_sample_that_is_not_an_object_is_dropped_and_never_panics() {
        for bad in ["[1,2,3]", "42", "\"d1\"", "true", "null", "{", ""] {
            assert!(telemetry_sample("rii/telemetry/d1", bad).is_none(), "{bad}");
        }
        let v = telemetry_sample("rii/telemetry/d1", r#"{"kind":"drone","t":1.0}"#).unwrap();
        assert_eq!(
            (v["device"].as_str(), v["src"].as_str()),
            (Some("d1"), Some("zenoh")),
            "the key names the device"
        );
        let v = telemetry_sample("rii/telemetry/d1", r#"{"device":"d7","t":1.0}"#).unwrap();
        assert_eq!(v["device"], "d7", "the payload's own name wins");
        let v = telemetry_sample("rii/telemetry/d2", r#"{"device":5}"#).unwrap();
        assert_eq!(
            v["device"], "d2",
            "a device that is not a string is replaced by the key's"
        );
    }

    #[tokio::test(flavor = "multi_thread", worker_threads = 2)]
    async fn telemetry_and_events_of_the_contract_arrive_over_zenoh() {
        let site = twin::load_site(
            &Path::new(env!("CARGO_MANIFEST_DIR"))
                .join("../..")
                .join(twin::DEFAULT_SITE),
        )
        .unwrap();
        let port = std::net::TcpListener::bind("127.0.0.1:0")
            .unwrap()
            .local_addr()
            .unwrap()
            .port();
        let ep = format!("tcp/127.0.0.1:{port}");
        let publisher = session(&[], &[ep.clone()], false, None).await.unwrap();
        let bus = Arc::new(Bus::new(json!({})));
        let sub = session(&[ep], &[], false, None).await.unwrap();
        tokio::spawn(listen(bus.clone(), site, sub, None, None));
        let tel = json!({"proto": 1, "device": "d1", "kind": "drone", "t": now(), "state": "PATROL", "airborne": true, "pos_m": [600.0, 700.0, 120.0], "battery": 0.6});
        let ev = FleetEvent::new(
            "d1",
            now(),
            "info",
            "auction.won",
            "won sector 2 (bid 0.41 vs d3 0.47)",
            json!({}),
        );
        for _ in 0..50 {
            publisher
                .put("rii/telemetry/d1", tel.to_string())
                .await
                .unwrap();
            publisher
                .put("rii/event/d1", serde_json::to_string(&ev).unwrap())
                .await
                .unwrap();
            tokio::time::sleep(Duration::from_millis(100)).await;
            if bus.read(|s| {
                s.telemetry.contains_key("d1") && s.logs.iter().any(|l| l["kind"] == "auction.won")
            }) {
                break;
            }
        }
        let (state, src) = bus.read(|s| {
            (
                s.telemetry["d1"]["state"].clone(),
                s.telemetry["d1"]["src"].clone(),
            )
        });
        assert_eq!(
            (state.as_str(), src.as_str()),
            (Some("PATROL"), Some("zenoh"))
        );
        assert!(bus.read(|s| s
            .logs
            .iter()
            .any(|l| l["kind"] == "auction.won" && l["src"] == "zenoh")));
    }
}
