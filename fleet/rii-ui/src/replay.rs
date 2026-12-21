//! The flight plane from a twin run: `trace.jsonl` played back at 1×, 10×, … as telemetry and
//! events of the contract (docs/telemetry.md).
//!
//! The trace holds what the twin knows (position, battery, phase, sector claim, and per frame `aux`:
//! pad hub, peers heard, circling, the frozen forecast of the way home). Everything else the contract
//! asks for is DERIVED here and named in each message's `derived` list: the state name, heading and
//! speed (from two frames), distances (geometry), the return cost when no forecast is frozen (the
//! brain's formula in the mean wind), the link (peers from the trace; there is no PX4 and no GCS in
//! the twin), the pads of the hubs (from who charges where), and the events (from changes between
//! frames plus the twin's own land / empty / alarm / kill records).

use crate::bus::{entry, now, Bus};
use crate::site::hub_device;
use anyhow::{bail, Context, Result};
use patrol_core::{fly_time, Site};
use rii_proto::{Bound, CONTRACT_PROTO};
use serde_json::{json, Value};
use std::collections::BTreeMap;
use std::path::Path;
use std::sync::{Arc, Mutex};
use std::time::{Duration, Instant};

pub enum Item {
    Frame(Value),
    Ages(f64, Vec<u16>),
    Event(Value),
}

impl Item {
    pub fn t(&self) -> f64 {
        match self {
            Item::Frame(v) | Item::Event(v) => v["t"].as_f64().unwrap_or(0.0),
            Item::Ages(t, _) => *t,
        }
    }
}

pub struct Run {
    pub header: Value,
    pub items: Vec<Item>,
    pub summary: Option<Value>,
}

impl Run {
    pub fn load(dir: &Path) -> Result<Run> {
        let text = std::fs::read_to_string(dir.join("trace.jsonl")).with_context(|| {
            format!(
                "no trace.jsonl in {} (write one with: pixi run twin --out {})",
                dir.display(),
                dir.display()
            )
        })?;
        let summary = std::fs::read_to_string(dir.join("summary.json"))
            .ok()
            .and_then(|t| serde_json::from_str(&t).ok());
        Run::parse(&text, summary)
    }

    pub fn parse(text: &str, summary: Option<Value>) -> Result<Run> {
        let mut lines = text.lines().filter(|l| !l.trim().is_empty());
        let first: Value = serde_json::from_str(lines.next().context("the trace is empty")?)
            .context("the trace's first line")?;
        let header = first["header"].clone();
        if !header.is_object() {
            bail!("the trace has no header line");
        }
        let mut items = Vec::new();
        for (i, l) in lines.enumerate() {
            let v: Value =
                serde_json::from_str(l).with_context(|| format!("line {} of the trace", i + 2))?;
            if v.get("d").is_some() {
                items.push(Item::Frame(v));
            } else if let Some(a) = v["age"].as_array() {
                items.push(Item::Ages(
                    v["t"].as_f64().unwrap_or(0.0),
                    a.iter()
                        .map(|x| x.as_u64().unwrap_or(0).min(65535) as u16)
                        .collect(),
                ));
            } else if v.get("ev").is_some() {
                items.push(Item::Event(v));
            }
        }
        Ok(Run {
            header,
            items,
            summary,
        })
    }
}

// ───────────────────────── freshness ─────────────────────────

/// Seconds since each cell was last seen. Grows with the clock; a surveying drone resets the cells
/// under its footprint, as the twin does; the trace's own snapshots (every 10 s) put it right again.
pub struct Fresh {
    pub age: Vec<f32>,
    pub t: Option<f64>,
}

impl Fresh {
    pub fn new(n: usize) -> Fresh {
        Fresh {
            age: vec![0.0; n],
            t: None,
        }
    }

    pub fn advance(&mut self, t: f64) {
        if let Some(t0) = self.t {
            let dt = (t - t0).max(0.0) as f32;
            if dt > 0.0 {
                self.age.iter_mut().for_each(|a| *a += dt);
            }
        }
        self.t = Some(t);
    }

    pub fn see(&mut self, site: &Site, x: f64, y: f64, radius: f64) {
        site.for_disc(x, y, radius, |i| self.age[i] = 0.0);
    }

    pub fn set(&mut self, t: f64, ages: &[u16]) {
        if ages.len() == self.age.len() {
            self.age = ages.iter().map(|a| *a as f32).collect();
            self.t = Some(t);
        }
    }

    /// The share of the priority seen within `target`; per sector the share seen within `fresh_t`
    /// (fresh = at least 95 %, as the twin counts it) and the age under which 95 % of it lies.
    pub fn stats(&self, site: &Site, target: f64, fresh_t: f64) -> Value {
        let (mut all, mut ok) = (0.0, 0.0);
        let mut sectors = Vec::new();
        let mut fresh_n = 0;
        for s in &site.sector_info {
            let mut cells: Vec<(f32, f64)> = s
                .cells
                .iter()
                .map(|&i| (self.age[i], site.weights[i] as f64))
                .collect();
            let w: f64 = cells.iter().map(|c| c.1).sum();
            let within_t: f64 = cells
                .iter()
                .filter(|c| c.0 as f64 <= fresh_t)
                .map(|c| c.1)
                .sum();
            all += w;
            ok += cells
                .iter()
                .filter(|c| c.0 as f64 <= target)
                .map(|c| c.1)
                .sum::<f64>();
            cells.sort_by(|a, b| a.0.total_cmp(&b.0));
            let (mut cum, mut p95) = (0.0, 0.0);
            for (a, cw) in &cells {
                cum += cw;
                if cum >= 0.95 * w {
                    p95 = *a as f64;
                    break;
                }
            }
            let share = if w > 0.0 { within_t / w } else { 0.0 };
            if share >= 0.95 {
                fresh_n += 1;
            }
            sectors.push(json!({"id": s.id, "fresh": round3(share), "p95_age_s": p95.round()}));
        }
        json!({"share": round3(if all > 0.0 { ok / all } else { 0.0 }), "target_s": target, "fresh_t": fresh_t, "sectors_fresh": fresh_n, "sectors": sectors})
    }

    pub fn grid(&self) -> Vec<u16> {
        self.age
            .iter()
            .map(|a| a.clamp(0.0, 65535.0).round() as u16)
            .collect()
    }
}

fn round3(v: f64) -> f64 {
    (v * 1000.0).round() / 1000.0
}

fn round1(v: f64) -> f64 {
    (v * 10.0).round() / 10.0
}

// ───────────────────────── the deriver ─────────────────────────

#[derive(Clone)]
struct HubInfo {
    device: String,
    x: f64,
    y: f64,
    z: f64,
    pads: usize,
}

struct P {
    speed: f64,
    batt_s: f64,
    reserve: f64,
    agl: f64,
    swath: f64,
    descend_ms: f64,
    climb_cost: f64,
    land_margin: f64,
    fresh_t: f64,
}

#[derive(Default)]
struct Mem {
    last: Option<(f64, f64, f64)>,
    heading: f64,
    state: String,
    sector: u64,
    owned: bool,
    peers: Option<u64>,
    detections: u32,
    false_alarms: u32,
}

/// The states of the contract, from the twin's phase (and whether it circles over an alarm).
pub fn state_of(phase: &str, circling: bool) -> &'static str {
    match phase {
        "charging" => "CHARGING",
        "takeoff" => "TAKEOFF",
        "transit" | "patrol" if circling => "INSPECT",
        "transit" => "TRANSIT",
        "patrol" => "PATROL",
        "handover" => "HANDOVER",
        "return" => "RETURN",
        "land" => "LAND",
        _ => "OFFLINE",
    }
}

pub struct Out {
    pub tel: Vec<Value>,
    pub logs: Vec<Value>,
    pub marks: Vec<Value>,
}

pub struct Deriver {
    site: Arc<Site>,
    hubs: Vec<HubInfo>,
    p: P,
    wind_mean: [f64; 2],
    logic: Vec<String>,
    detector: Option<String>,
    mem: BTreeMap<u64, Mem>,
    pub fresh: Fresh,
    target: f64,
    min_landing: f64,
    max_return_err: f64,
    pads: Vec<Vec<Option<String>>>,
    sim_t: f64,
    wind: [f64; 2],
    mean_age: Option<f64>,
    airborne: usize,
    drones: usize,
    boats: u32,
    false_alarms: u32,
}

const DERIVED: [&str; 7] = [
    "state",
    "heading_deg",
    "vel_mps",
    "home_hub",
    "dist_home_m",
    "dist_hubs_m",
    "link",
];

impl Deriver {
    pub fn new(
        site: Arc<Site>,
        header: &Value,
        bounds: &BTreeMap<String, Bound>,
        target: Option<f64>,
    ) -> Deriver {
        let pa = &header["params"];
        let f = |k: &str, d: f64| pa[k].as_f64().unwrap_or(d);
        let p = P {
            speed: f("speed", 10.0),
            batt_s: f("batt_s", 1080.0),
            reserve: f("reserve", 0.2),
            agl: f("agl", 60.0),
            swath: f("swath", 150.0),
            descend_ms: f("descend_ms", 2.0),
            climb_cost: f("climb_cost_s_per_m", 0.6),
            land_margin: f("land_margin_s", 10.0),
            fresh_t: header["fresh_t"].as_f64().unwrap_or(f("fresh_t", 600.0)),
        };
        let hubs: Vec<HubInfo> = header["hubs"]
            .as_array()
            .map(|a| {
                a.iter()
                    .map(|h| HubInfo {
                        device: hub_device(h["name"].as_str().unwrap_or("hub")),
                        x: h["x"].as_f64().unwrap_or(0.0),
                        y: h["y"].as_f64().unwrap_or(0.0),
                        z: h["z"].as_f64().unwrap_or(0.0),
                        pads: h["pads"].as_u64().unwrap_or(2) as usize,
                    })
                    .collect()
            })
            .unwrap_or_default();
        let w = &header["wind"];
        Deriver {
            fresh: Fresh::new(site.n()),
            site,
            pads: hubs.iter().map(|h| vec![None; h.pads]).collect(),
            hubs,
            target: target.unwrap_or(p.fresh_t),
            p,
            wind_mean: [w[0].as_f64().unwrap_or(0.0), w[1].as_f64().unwrap_or(0.0)],
            logic: header["fleet"]
                .as_array()
                .map(|a| {
                    a.iter()
                        .map(|l| l.as_str().unwrap_or("?").to_string())
                        .collect()
                })
                .unwrap_or_default(),
            detector: header["detector"].as_str().map(str::to_string),
            mem: BTreeMap::new(),
            min_landing: bounds
                .get("min_landing_charge")
                .and_then(|b| b.min)
                .unwrap_or(0.18),
            max_return_err: bounds
                .get("return_cost_error")
                .and_then(|b| b.max)
                .unwrap_or(0.025),
            sim_t: 0.0,
            wind: [0.0, 0.0],
            mean_age: None,
            airborne: 0,
            drones: 0,
            boats: 0,
            false_alarms: 0,
        }
    }

    fn log(
        &self,
        wall: f64,
        device: &str,
        level: &str,
        kind: &str,
        text: String,
        data: Value,
    ) -> Value {
        let mut e = entry(wall, device, level, kind, text, "replay");
        e["sim_t"] = json!(self.sim_t);
        if !data.is_null() {
            e["data"] = data;
        }
        e
    }

    fn nearest_hub(&self, x: f64, y: f64) -> usize {
        (0..self.hubs.len())
            .min_by(|a, b| self.dist(*a, x, y).total_cmp(&self.dist(*b, x, y)))
            .unwrap_or(0)
    }

    fn dist(&self, h: usize, x: f64, y: f64) -> f64 {
        ((self.hubs[h].x - x).powi(2) + (self.hubs[h].y - y).powi(2)).sqrt()
    }

    /// The brain's charge for the way home (patrol-core `return_cost`), in the mean wind.
    fn return_cost(&self, h: usize, x: f64, y: f64, z: f64) -> f64 {
        let hub = &self.hubs[h];
        let s = fly_time(self.p.speed, (x, y), (hub.x, hub.y), self.wind_mean)
            + (hub.z + self.p.agl - z).max(0.0) * self.p.climb_cost
            + self.p.agl / self.p.descend_ms
            + self.p.land_margin;
        s / self.p.batt_s
    }

    pub fn frame(&mut self, f: &Value, wall: f64) -> Out {
        let mut out = Out {
            tel: vec![],
            logs: vec![],
            marks: vec![],
        };
        let t = f["t"].as_f64().unwrap_or(0.0);
        self.sim_t = t;
        self.fresh.advance(t);
        self.wind = [
            f["wind"][0].as_f64().unwrap_or(0.0),
            f["wind"][1].as_f64().unwrap_or(0.0),
        ];
        self.mean_age = f["mean_age"].as_f64();
        let ds = f["d"].as_array().cloned().unwrap_or_default();
        self.drones = ds.len();
        self.airborne = 0;
        let mut charging_at: Vec<Vec<String>> = vec![vec![]; self.hubs.len()];
        for (k, d) in ds.iter().enumerate() {
            let id = d[0].as_u64().unwrap_or(k as u64 + 1);
            let dev = format!("d{id}");
            let (x, y, z, battery) = (
                d[1].as_f64().unwrap_or(0.0),
                d[2].as_f64().unwrap_or(0.0),
                d[3].as_f64().unwrap_or(0.0),
                d[4].as_f64().unwrap_or(0.0),
            );
            let phase = d[5].as_str().unwrap_or("lost");
            let (sector, owned) = (d[6].as_u64().unwrap_or(0), d[7].as_bool().unwrap_or(false));
            let aux = &f["aux"][k];
            let pad_hub = aux[0]
                .as_u64()
                .map(|h| h as usize)
                .filter(|h| *h < self.hubs.len());
            let peers = aux[1].as_u64();
            let circling = aux[2].as_bool().unwrap_or(false);
            let forecast = aux[3].as_f64();
            let state = state_of(phase, circling);
            let airborne = !matches!(phase, "charging" | "lost");
            if airborne {
                self.airborne += 1;
            }

            let m = self.mem.entry(id).or_default();
            let (mut vel, mut heading) = (0.0, m.heading);
            if let Some((t0, x0, y0)) = m.last {
                let dt = t - t0;
                let dist = ((x - x0).powi(2) + (y - y0).powi(2)).sqrt();
                if dt > 0.0 {
                    vel = dist / dt;
                }
                if dist > 0.5 {
                    heading = (x - x0).atan2(y - y0).to_degrees().rem_euclid(360.0);
                }
                // The cameras, as the twin counts them: at patrol height, the footprint is seen.
                if airborne && z - self.site.ground(x, y) >= 0.5 * self.p.agl {
                    let r = self.p.swath / 2.0;
                    let (mx, my) = ((x + x0) / 2.0, (y + y0) / 2.0);
                    site_see(&mut self.fresh, &self.site, mx, my, r);
                    site_see(&mut self.fresh, &self.site, x, y, r);
                }
            } else if airborne && z - self.site.ground(x, y) >= 0.5 * self.p.agl {
                site_see(&mut self.fresh, &self.site, x, y, self.p.swath / 2.0);
            }
            let m = self.mem.get_mut(&id).unwrap();
            m.last = Some((t, x, y));
            m.heading = heading;

            // What changed since the last frame: the events a brain would publish.
            let mut events: Vec<(&str, String, String, Value)> = vec![];
            if m.state != state {
                if !m.state.is_empty() {
                    let (level, text) = match state {
                        "OFFLINE" => ("error", format!("{} → OFFLINE: the drone is lost", m.state)),
                        "CHARGING" => ("debug", format!("{} → CHARGING on the pad", m.state)),
                        "TAKEOFF" => (
                            "info",
                            format!(
                                "{} → TAKEOFF with {:.0} % battery",
                                m.state,
                                battery * 100.0
                            ),
                        ),
                        "RETURN" | "HANDOVER" => (
                            "info",
                            format!(
                                "{} → {state} at {:.0} % battery{}",
                                m.state,
                                battery * 100.0,
                                forecast
                                    .map(|f| format!(", the way home will cost {:.0} %", f * 100.0))
                                    .unwrap_or_default()
                            ),
                        ),
                        "INSPECT" => (
                            "warn",
                            format!("{} → INSPECT: circling over an alarm", m.state),
                        ),
                        _ => ("info", format!("{} → {state}", m.state)),
                    };
                    events.push((
                        level,
                        format!("state.{}", state.to_lowercase()),
                        text,
                        json!({"from": m.state, "to": state}),
                    ));
                }
                m.state = state.to_string();
            }
            if (m.sector, m.owned) != (sector, owned) {
                if m.owned && m.sector != 0 && (sector != m.sector || !owned) {
                    events.push((
                        "info",
                        "sector.released".into(),
                        format!("released sector {}", m.sector),
                        json!({"sector": m.sector}),
                    ));
                }
                if !m.owned && m.sector != 0 && sector != m.sector {
                    events.push((
                        "info",
                        "auction.lost".into(),
                        format!("gave up the bid for sector {}", m.sector),
                        json!({"sector": m.sector}),
                    ));
                }
                if sector != 0 && sector != m.sector && !owned {
                    events.push((
                        "debug",
                        "auction.bid".into(),
                        format!("bids for sector {sector}"),
                        json!({"sector": sector}),
                    ));
                }
                if owned && sector != 0 && (!m.owned || sector != m.sector) {
                    events.push((
                        "info",
                        "auction.won".into(),
                        format!("won sector {sector}"),
                        json!({"sector": sector}),
                    ));
                }
                m.sector = sector;
                m.owned = owned;
            }
            if peers.is_some() && m.peers != peers && phase != "lost" {
                if let (Some(was), Some(now)) = (m.peers, peers) {
                    events.push((
                        "debug",
                        "link.peers".into(),
                        format!("hears {now} peers (was {was})"),
                        json!({"peers": now}),
                    ));
                }
                m.peers = peers;
            }
            let (detections, false_alarms) = (m.detections, m.false_alarms);
            for (level, kind, text, data) in events {
                out.logs
                    .push(self.log(wall, &dev, level, &kind, text, data));
            }

            let home = pad_hub.unwrap_or_else(|| self.nearest_hub(x, y));
            if phase == "charging" {
                let at = pad_hub
                    .filter(|h| self.dist(*h, x, y) < 30.0)
                    .unwrap_or_else(|| self.nearest_hub(x, y));
                charging_at[at].push(dev.clone());
            }
            let mut dist_hubs = serde_json::Map::new();
            for (h, hub) in self.hubs.iter().enumerate() {
                dist_hubs.insert(hub.device.clone(), json!(self.dist(h, x, y).round()));
            }
            let (return_cost, rc_src) = match (airborne, forecast) {
                (false, _) => (None, "none"),
                (true, Some(f)) => (Some(f), "trace"),
                (true, None) => (Some(round3(self.return_cost(home, x, y, z))), "derived"),
            };
            let mut derived: Vec<&str> = DERIVED.to_vec();
            if rc_src == "derived" {
                derived.push("return_cost");
            }
            out.tel.push(json!({
                "proto": CONTRACT_PROTO, "device": dev, "kind": "drone", "t": wall, "sim_t": t,
                "state": state, "airborne": airborne,
                "pos_m": [x, y, z], "vel_mps": round1(vel), "heading_deg": heading.round(),
                "battery": battery, "sector": if sector == 0 { Value::Null } else { json!(sector) }, "sector_owned": owned,
                "home_hub": self.hubs.get(home).map(|h| h.device.clone()),
                "dist_home_m": self.dist(home, x, y).round(), "dist_hubs_m": dist_hubs,
                "return_cost": return_cost,
                "link": {"peers": peers, "px4": "none (twin)", "gcs": "none"},
                "human": false, "release": Value::Null, "model": self.detector,
                "logic": self.logic.get(k), "detections": detections, "false_alarms": false_alarms,
                "src": "replay", "derived": derived,
            }));
        }

        // The pads: a drone keeps its pad while it charges there; a new one takes the first free pad.
        for (h, here) in charging_at.iter().enumerate() {
            let pads = &mut self.pads[h];
            for p in pads.iter_mut() {
                if p.as_ref().is_some_and(|d| !here.contains(d)) {
                    *p = None;
                }
            }
            for d in here {
                if !pads.iter().any(|p| p.as_ref() == Some(d)) {
                    if let Some(free) = pads.iter_mut().find(|p| p.is_none()) {
                        *free = Some(d.clone());
                    }
                }
            }
        }
        for (h, hub) in self.hubs.iter().enumerate() {
            let pads: Vec<Value> = self.pads[h]
                .iter()
                .enumerate()
                .map(|(i, p)| {
                    let charging = p.as_ref().is_some_and(|d| {
                        out.tel.iter().any(|t| {
                            t["device"] == *d && t["battery"].as_f64().unwrap_or(1.0) < 0.999
                        })
                    });
                    json!({"pad": i + 1, "occupied_by": p, "charging": charging})
                })
                .collect();
            out.tel.push(json!({
                "proto": CONTRACT_PROTO, "device": hub.device, "kind": "hub", "t": wall, "sim_t": t,
                "pos_m": [hub.x, hub.y, hub.z], "pads": pads, "src": "replay", "derived": ["pads"],
            }));
        }
        out
    }

    pub fn event(&mut self, e: &Value, wall: f64) -> Out {
        let mut out = Out {
            tel: vec![],
            logs: vec![],
            marks: vec![],
        };
        self.sim_t = e["t"].as_f64().unwrap_or(self.sim_t);
        let dev = format!("d{}", e["id"].as_u64().unwrap_or(0));
        match e["ev"].as_str().unwrap_or("") {
            "land" => {
                let hub = e["hub"]
                    .as_u64()
                    .and_then(|h| self.hubs.get(h as usize))
                    .map(|h| h.device.clone())
                    .unwrap_or_else(|| "a hub".into());
                let b = e["battery"].as_f64().unwrap_or(0.0);
                let err = e["return_cost_error"].as_f64();
                let level = if b < self.min_landing {
                    "error"
                } else if b < self.p.reserve || err.is_some_and(|x| x > self.max_return_err) {
                    "warn"
                } else {
                    "info"
                };
                let err_text = err
                    .map(|x| {
                        format!(
                            "; the way home cost {:+.1} % of the battery against its forecast",
                            x * 100.0
                        )
                    })
                    .unwrap_or_default();
                out.logs.push(self.log(
                    wall,
                    &dev,
                    level,
                    "energy.landed",
                    format!("landed at {hub} with {:.0} %{err_text}", b * 100.0),
                    json!({"hub": hub, "battery": b, "return_cost_error": err}),
                ));
            }
            "empty" => {
                let (x, y) = (
                    e["x"].as_f64().unwrap_or(0.0),
                    e["y"].as_f64().unwrap_or(0.0),
                );
                out.logs.push(self.log(
                    wall,
                    &dev,
                    "error",
                    "energy.empty",
                    format!("the battery ran out in the air at ({x:.0}, {y:.0}) m"),
                    json!({"x": x, "y": y}),
                ));
            }
            "alarm" => {
                let (x, y) = (
                    e["x"].as_f64().unwrap_or(0.0),
                    e["y"].as_f64().unwrap_or(0.0),
                );
                let boat = e["boat"].as_bool().unwrap_or(false);
                let circles = e["circles"].as_bool().unwrap_or(false);
                if let Some(m) = self.mem.get_mut(&e["id"].as_u64().unwrap_or(0)) {
                    if boat {
                        m.detections += 1;
                    } else {
                        m.false_alarms += 1;
                    }
                }
                if boat {
                    self.boats += 1;
                } else {
                    self.false_alarms += 1;
                }
                let truth = if boat {
                    "the twin knows: a boat"
                } else {
                    "the twin knows: no boat there, a false alarm"
                };
                let act = if circles {
                    "circling over it"
                } else {
                    "not circling (on its way home)"
                };
                out.logs.push(self.log(
                    wall,
                    &dev,
                    "warn",
                    "detect.alarm",
                    format!("alarm at ({x:.0}, {y:.0}) m, {act} — {truth}"),
                    json!({"x": x, "y": y, "boat": boat, "circles": circles}),
                ));
                out.marks.push(json!({"device": dev, "x": x, "y": y, "boat": boat, "sim_t": self.sim_t, "t": wall}));
            }
            "kill" => {
                let s = e["sector"]
                    .as_u64()
                    .map(|s| format!(" while it owned sector {s}"))
                    .unwrap_or_default();
                out.logs.push(self.log(
                    wall,
                    &dev,
                    "error",
                    "link.lost",
                    format!("went silent: the scenario killed its brain{s}"),
                    json!({"sector": e["sector"]}),
                ));
            }
            // A parameter record or a command of the operator, as `param.set` and `command.sent` / `command.done` of the live
            // plane (docs/params.md). The twin does not write these today; a trace that carries them (a recorded live run, or one
            // written by hand) plays them in the log and on the timeline.
            "param" => {
                let changes: Vec<String> = e["changes"]
                    .as_array()
                    .map(|c| {
                        c.iter()
                            .map(|c| {
                                format!(
                                    "{} {}→{}",
                                    c["name"].as_str().unwrap_or("?"),
                                    c["old"],
                                    c["new"]
                                )
                            })
                            .collect()
                    })
                    .unwrap_or_default();
                let by = e["by"]
                    .as_str()
                    .filter(|b| !b.is_empty())
                    .unwrap_or("the operator");
                out.logs.push(self.log(
                    wall,
                    &dev,
                    "info",
                    "param.set",
                    format!(
                        "parameters, generation {} by {by}: {}",
                        e["generation"],
                        changes.join(", ")
                    ),
                    json!({"generation": e["generation"], "by": by, "changes": e["changes"]}),
                ));
            }
            "command" => {
                let name = e["name"].as_str().unwrap_or("?");
                let state = e["state"].as_str().unwrap_or("sent");
                let level = if state == "refused" { "warn" } else { "info" };
                let by = e["by"]
                    .as_str()
                    .filter(|b| !b.is_empty())
                    .unwrap_or("the operator");
                let kind = match state {
                    "sent" => "command.sent",
                    "refused" => "command.refused",
                    _ => "command.done",
                };
                out.logs.push(self.log(
                    wall,
                    &dev,
                    level,
                    kind,
                    format!(
                            "{name} by {by}: {state}{}",
                            e["why"]
                                .as_str()
                                .map(|w| format!(" ({w})"))
                                .unwrap_or_default()
                        ),
                    json!({"name": name, "state": state, "by": by}),
                ));
            }
            _ => {}
        }
        out
    }

    pub fn ages(&mut self, t: f64, a: &[u16]) {
        self.fresh.set(t, a);
    }

    pub fn ages_json(&self) -> Value {
        json!({"sim_t": self.sim_t, "age": self.fresh.grid(), "src": "replay"})
    }

    pub fn hdr(&self) -> Value {
        let speed = (self.wind[0].powi(2) + self.wind[1].powi(2)).sqrt();
        // Wind "from": the opposite of where the air moves, 0 = from the north.
        let from = (-self.wind[0])
            .atan2(-self.wind[1])
            .to_degrees()
            .rem_euclid(360.0);
        json!({
            "sim_t": self.sim_t, "airborne": self.airborne, "drones": self.drones,
            "fresh": self.fresh.stats(&self.site, self.target, self.target),
            "mean_age_s": self.mean_age,
            "wind": {"x": self.wind[0], "y": self.wind[1], "speed": round1(speed), "from_deg": from.round(), "from": rii_proto::compass((from / 22.5).round() * 22.5), "mean": self.wind_mean},
            "alarms": self.boats + self.false_alarms, "boats_found": self.boats, "false_alarms": self.false_alarms,
        })
    }
}

fn site_see(fresh: &mut Fresh, site: &Site, x: f64, y: f64, r: f64) {
    fresh.see(site, x, y, r);
}

// ───────────────────────── playback ─────────────────────────

pub struct Ctl {
    inner: Mutex<(f64, bool, bool)>,
}

impl Ctl {
    pub fn new(speed: f64) -> Ctl {
        Ctl {
            inner: Mutex::new((speed.clamp(0.1, 600.0), false, false)),
        }
    }

    pub fn set(&self, speed: Option<f64>, paused: Option<bool>, restart: bool) {
        let mut c = self.inner.lock().unwrap();
        if let Some(s) = speed.filter(|s| s.is_finite()) {
            c.0 = s.clamp(0.1, 600.0);
        }
        if let Some(p) = paused {
            c.1 = p;
        }
        c.2 |= restart;
    }

    fn take(&self) -> (f64, bool, bool) {
        let mut c = self.inner.lock().unwrap();
        let r = *c;
        c.2 = false;
        r
    }

    pub fn view(&self) -> Value {
        let c = self.inner.lock().unwrap();
        json!({"speed": c.0, "paused": c.1})
    }
}

fn describe(h: &Value, label: &str) -> String {
    let fleet: Vec<String> = h["fleet"]
        .as_array()
        .map(|a| {
            a.iter()
                .map(|l| {
                    l.as_str()
                        .unwrap_or("?")
                        .split('-')
                        .next()
                        .unwrap_or("?")
                        .to_string()
                })
                .collect()
        })
        .unwrap_or_default();
    let det = h["detector"]
        .as_str()
        .map(|d| {
            format!(
                ", detector {d} ({} light)",
                h["light"].as_str().unwrap_or("day")
            )
        })
        .unwrap_or_else(|| ", no detector".into());
    format!(
        "replay of the twin run {label}: {} drones ({}), wind ({}, {}) m/s, gust {}, {} min, seed {}{det}",
        fleet.len(),
        fleet.join(", "),
        h["wind"][0],
        h["wind"][1],
        h["gust"],
        h["minutes"],
        h["seed"]
    )
}

pub async fn play(
    bus: Arc<Bus>,
    site: Arc<Site>,
    run: Run,
    bounds: BTreeMap<String, Bound>,
    ctl: Arc<Ctl>,
    label: String,
    target: Option<f64>,
) {
    let first_t = run.items.first().map(|i| i.t()).unwrap_or(0.0);
    let minutes = run.header["minutes"].as_f64();
    loop {
        bus.restart_flight();
        let mut der = Deriver::new(site.clone(), &run.header, &bounds, target);
        bus.log(entry(
            now(),
            "fleet",
            "info",
            "replay.start",
            describe(&run.header, &label),
            "replay",
        ));
        let flight = |c: &Ctl, state: &str| json!({"flight": {"source": "replay", "dir": label, "minutes": minutes, "state": state, "speed": c.view()["speed"], "paused": c.view()["paused"]}});
        bus.hdr(flight(&ctl, "playing"));
        let (mut sim, mut idx) = (first_t - 1e-6, 0usize);
        let mut tick = Instant::now();
        let mut ages_at = Instant::now() - Duration::from_secs(10);
        let mut was_paused = false;
        let mut ended = false;
        loop {
            tokio::time::sleep(Duration::from_millis(100)).await;
            let (speed, paused, restart) = ctl.take();
            if restart {
                break;
            }
            let dt = tick.elapsed().as_secs_f64();
            tick = Instant::now();
            if !paused {
                sim += dt * speed;
            }
            let mut latest: BTreeMap<String, Value> = BTreeMap::new();
            let mut frames = 0;
            while idx < run.items.len() && run.items[idx].t() <= sim {
                let wall = now();
                let out = match &run.items[idx] {
                    Item::Frame(f) => {
                        frames += 1;
                        der.frame(f, wall)
                    }
                    Item::Ages(t, a) => {
                        der.ages(*t, a);
                        Out {
                            tel: vec![],
                            logs: vec![],
                            marks: vec![],
                        }
                    }
                    Item::Event(e) => der.event(e, wall),
                };
                for t in out.tel {
                    latest.insert(t["device"].as_str().unwrap_or("").to_string(), t);
                }
                out.logs.into_iter().for_each(|l| bus.log(l));
                out.marks.into_iter().for_each(|m| bus.mark(m));
                idx += 1;
            }
            // At 60× many frames go by in one tick: only the newest one of each device is sent.
            latest.into_values().for_each(|t| bus.telemetry(t));
            if frames > 0 || paused != was_paused {
                let mut h = der.hdr();
                h["flight"] =
                    flight(&ctl, if paused { "paused" } else { "playing" })["flight"].clone();
                bus.hdr(h);
                was_paused = paused;
            }
            if frames > 0 && ages_at.elapsed() >= Duration::from_millis(500) {
                bus.ages(der.ages_json());
                ages_at = Instant::now();
            }
            if idx >= run.items.len() {
                ended = true;
                break;
            }
        }
        if ended {
            bus.ages(der.ages_json());
            if let Some(s) = &run.summary {
                let r = twin::report::health(s, &bounds, false);
                let mut e = entry(
                    now(),
                    "fleet",
                    if r.healthy { "info" } else { "warn" },
                    "replay.summary",
                    format!("the twin run ended: {}", r.verdict),
                    "replay",
                );
                e["data"] = json!({"lines": r.lines});
                bus.log(e);
            }
            bus.hdr(flight(&ctl, "ended"));
            // A pause before the next pass, unless someone asks for it sooner.
            for _ in 0..60 {
                tokio::time::sleep(Duration::from_millis(100)).await;
                if ctl.inner.lock().unwrap().2 {
                    break;
                }
            }
            ctl.take();
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    fn site() -> Arc<Site> {
        twin::load_site(
            &Path::new(env!("CARGO_MANIFEST_DIR"))
                .join("../..")
                .join(twin::DEFAULT_SITE),
        )
        .unwrap()
    }

    fn header() -> Value {
        json!({"rows": 50, "cols": 50, "cell_m": 30.0, "fleet": ["v2-stale-greedy"], "wind": [-4.0, -3.0], "gust": 0.0, "seed": 1, "minutes": 1,
               "fresh_t": 600.0, "params": {"speed": 10.0, "batt_s": 1080.0, "agl": 60.0, "swath": 150.0},
               "hubs": [{"id": 0, "name": "beach", "x": 495.0, "y": 465.0, "z": 14.5, "pads": 2}, {"id": 1, "name": "hill", "x": 1005.0, "y": 1215.0, "z": 42.5, "pads": 2}]})
    }

    #[test]
    fn two_frames_give_heading_speed_state_and_the_auction() {
        let mut d = Deriver::new(site(), &header(), &BTreeMap::new(), None);
        let f1 = json!({"t": 10.0, "d": [[1, 500.0, 600.0, 80.0, 0.9, "transit", 2, false]], "aux": [[0, 3, false, null]], "wind": [-4.0, -3.0], "mean_age": 50.0});
        let f2 = json!({"t": 11.0, "d": [[1, 500.0, 610.0, 80.0, 0.9, "patrol", 2, true]], "aux": [[0, 3, true, null]], "wind": [-4.0, -3.0], "mean_age": 49.0});
        let o1 = d.frame(&f1, 1.0);
        let kinds: Vec<&str> = o1
            .logs
            .iter()
            .map(|l| l["kind"].as_str().unwrap())
            .collect();
        assert_eq!(kinds, ["auction.bid"]);
        let o2 = d.frame(&f2, 2.0);
        let t = &o2.tel[0];
        assert_eq!(
            (
                t["state"].as_str(),
                t["heading_deg"].as_f64(),
                t["vel_mps"].as_f64()
            ),
            (Some("INSPECT"), Some(0.0), Some(10.0)),
            "north at 10 m/s, circling"
        );
        assert_eq!(t["home_hub"], "hub-beach");
        assert_eq!(
            t["dist_hubs_m"]["hub-beach"].as_f64(),
            Some(((5.0f64).powi(2) + 145.0f64.powi(2)).sqrt().round())
        );
        assert!(
            t["return_cost"].as_f64().unwrap() > 0.0
                && t["derived"]
                    .as_array()
                    .unwrap()
                    .iter()
                    .any(|x| x == "return_cost")
        );
        let kinds: Vec<&str> = o2
            .logs
            .iter()
            .map(|l| l["kind"].as_str().unwrap())
            .collect();
        assert_eq!(kinds, ["state.inspect", "auction.won"]);
        // The hubs come last, with their pads.
        assert_eq!(o2.tel.iter().filter(|t| t["kind"] == "hub").count(), 2);
    }

    #[test]
    fn a_landing_below_the_bound_is_an_error_and_an_alarm_leaves_a_ring() {
        let mut d = Deriver::new(site(), &header(), &BTreeMap::new(), None);
        let o = d.event(&json!({"t": 100.0, "ev": "land", "id": 2, "hub": 1, "battery": 0.15, "return_cost_error": 0.04}), 1.0);
        assert_eq!(
            (o.logs[0]["level"].as_str(), o.logs[0]["device"].as_str()),
            (Some("error"), Some("d2"))
        );
        assert!(o.logs[0]["text"]
            .as_str()
            .unwrap()
            .starts_with("landed at hub-hill with 15 %"));
        // The operator's records play too.
        let o = d.event(&json!({"t": 90.0, "ev": "param", "id": 3, "generation": 4, "by": "ab12", "changes": [{"name": "agl", "old": 60.0, "new": 75.0}]}), 1.5);
        assert_eq!(
            (o.logs[0]["kind"].as_str(), o.logs[0]["device"].as_str()),
            (Some("param.set"), Some("d3"))
        );
        assert!(
            o.logs[0]["text"]
                .as_str()
                .unwrap()
                .contains("agl 60.0→75.0"),
            "{}",
            o.logs[0]["text"]
        );
        let o = d.event(&json!({"t": 91.0, "ev": "command", "id": 3, "name": "land-here", "state": "refused", "why": "a person flies it"}), 1.6);
        assert_eq!(
            (o.logs[0]["kind"].as_str(), o.logs[0]["level"].as_str()),
            (Some("command.refused"), Some("warn"))
        );
        let o = d.event(&json!({"t": 120.0, "ev": "alarm", "id": 1, "x": 300.0, "y": 200.0, "boat": false, "circles": true}), 2.0);
        assert_eq!(o.marks.len(), 1);
        assert!(o.logs[0]["text"].as_str().unwrap().contains("false alarm"));
        assert_eq!(d.hdr()["alarms"], 1);
    }

    /// A real run of the twin on the real site, through the deriver: every message has the shape of
    /// the contract, and the trace keeps the shape the Rerun viewer reads (`d` of 8, `aux` beside it).
    #[test]
    fn a_twin_run_on_the_site_becomes_telemetry_of_the_contract() {
        let site = site();
        let det = twin::Detector::load(
            &Path::new(env!("CARGO_MANIFEST_DIR"))
                .join("../../payloads/models/boat-evening-blind.toml"),
        )
        .unwrap();
        let cfg = twin::Config {
            minutes: 12.0,
            wind: [-4.0, -3.0],
            gust: 1.0,
            detector: Some(det),
            light: twin::Light::parse("evening").unwrap(),
            ..twin::Config::default()
        };
        let mut buf: Vec<u8> = Vec::new();
        let outcome = twin::run(site.clone(), &cfg, Some(&mut buf));
        let run = Run::parse(std::str::from_utf8(&buf).unwrap(), Some(outcome.summary)).unwrap();
        assert_eq!(
            run.header["aux_fields"],
            json!(["pad_hub", "peers", "circling", "return_forecast"])
        );
        let mut der = Deriver::new(site.clone(), &run.header, &BTreeMap::new(), Some(1200.0));
        let (mut kinds, mut states, mut frames) = (
            std::collections::BTreeSet::new(),
            std::collections::BTreeSet::new(),
            0,
        );
        let mut max_airborne = 0;
        for it in &run.items {
            let out = match it {
                Item::Frame(f) => {
                    frames += 1;
                    assert!(
                        f["d"]
                            .as_array()
                            .unwrap()
                            .iter()
                            .all(|d| d.as_array().unwrap().len() == 8),
                        "view.py unpacks 8 fields"
                    );
                    assert_eq!(f["aux"].as_array().unwrap().len(), 4);
                    der.frame(f, 0.0)
                }
                Item::Ages(t, a) => {
                    der.ages(*t, a);
                    continue;
                }
                Item::Event(e) => der.event(e, 0.0),
            };
            for t in &out.tel {
                assert_eq!(t["proto"], 1);
                if t["kind"] == "drone" {
                    for k in [
                        "device",
                        "state",
                        "airborne",
                        "pos_m",
                        "vel_mps",
                        "heading_deg",
                        "battery",
                        "home_hub",
                        "dist_home_m",
                        "dist_hubs_m",
                        "link",
                        "human",
                    ] {
                        assert!(!t[k].is_null(), "{k} missing in {t}");
                    }
                    states.insert(t["state"].as_str().unwrap().to_string());
                    let h = t["heading_deg"].as_f64().unwrap();
                    assert!((0.0..360.0).contains(&h));
                } else {
                    let occupied = t["pads"]
                        .as_array()
                        .unwrap()
                        .iter()
                        .filter(|p| !p["occupied_by"].is_null())
                        .count();
                    assert!(occupied <= 2);
                }
            }
            kinds.extend(
                out.logs
                    .iter()
                    .map(|l| l["kind"].as_str().unwrap().to_string()),
            );
            max_airborne = max_airborne.max(der.airborne);
        }
        assert!(frames >= 12 * 60);
        for s in &states {
            assert!(
                [
                    "CHARGING", "TAKEOFF", "TRANSIT", "PATROL", "INSPECT", "HANDOVER", "RETURN",
                    "LAND", "MANUAL", "OFFLINE"
                ]
                .contains(&s.as_str()),
                "{s}"
            );
        }
        assert!(
            states.contains("PATROL") && states.contains("CHARGING"),
            "{states:?}"
        );
        assert!(
            kinds.contains("auction.won") && kinds.contains("state.takeoff"),
            "{kinds:?}"
        );
        assert!(max_airborne >= 2);
        let share = der.hdr()["fresh"]["share"].as_f64().unwrap();
        assert!((0.0..=1.0).contains(&share));
    }

    #[test]
    fn the_state_names_follow_the_contract() {
        assert_eq!(state_of("patrol", false), "PATROL");
        assert_eq!(state_of("transit", true), "INSPECT");
        assert_eq!(
            state_of("return", true),
            "RETURN",
            "only a surveying drone circles"
        );
        assert_eq!(state_of("lost", false), "OFFLINE");
    }
}
