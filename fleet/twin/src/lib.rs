//! The fast twin: a kinematic world with four drones and two hubs, on simulated time.
//!
//! It is not a flight simulator. Drones move in straight legs at a fixed airspeed, the wind only
//! changes their ground speed, the battery drains with time in the air. What is real here is the
//! brain ([`patrol_core::Brain`]) and the gossip between brains, with delay and loss.

use patrol_core::{
    circle_goto, float_order, Body, Brain, FleetMsg, Hub, Logic, OwnState, Params, Phase,
    ReturnForecast, Site,
};
use serde_json::{json, Value};
use std::io::Write;
use std::path::Path;
use std::sync::Arc;

pub mod detector;
pub mod npy;
pub mod report;
pub mod world;

pub use detector::{Detector, Light};
use world::{draw_boats, gust_step, look, Boat, Rng, BOAT_SALT};

// ───────────────────────────── loading the site ─────────────────────────────

/// The site every tool flies over unless told otherwise: the one line of `patrol/DEFAULT_SITE` (no trailing
/// newline), the single home of that path. Shell scripts read the same file.
pub const DEFAULT_SITE: &str = include_str!("../../../patrol/DEFAULT_SITE");

/// The operating point a site asks for (`site.json` → `patrol`: `agl_m`, `swath_m`): the height the drones patrol at and the
/// width of the camera footprint there. A site without the block keeps the brain's own defaults.
pub fn site_operating_point(dir: &Path) -> Option<(f64, f64)> {
    let v: Value =
        serde_json::from_str(&std::fs::read_to_string(dir.join("site.json")).ok()?).ok()?;
    Some((
        v["patrol"]["agl_m"].as_f64()?,
        v["patrol"]["swath_m"].as_f64()?,
    ))
}

/// Reads `site.json` and the three rasters next to it (written by `patrol/site-bc/pick.py`).
pub fn load_site(dir: &Path) -> Result<Arc<Site>, String> {
    let text =
        std::fs::read_to_string(dir.join("site.json")).map_err(|e| format!("site.json: {e}"))?;
    let v: Value = serde_json::from_str(&text).map_err(|e| format!("site.json: {e}"))?;
    let rows = v["bbox"]["rows"].as_u64().ok_or("bbox.rows")? as usize;
    let cols = v["bbox"]["cols"].as_u64().ok_or("bbox.cols")? as usize;
    let cell_m = v["grid"]["sp_m"].as_f64().ok_or("grid.sp_m")?;
    let mut hubs = vec![];
    let hubs_json = v["hubs"].as_array().ok_or("hubs")?;
    for (i, h) in hubs_json.iter().enumerate() {
        let id = u8::try_from(i).map_err(|_| {
            format!(
                "hubs: {} hubs, at most 256 (ids are a byte)",
                hubs_json.len()
            )
        })?;
        let pads = match h.get("pads").filter(|p| !p.is_null()) {
            None => 2,
            Some(p) => {
                let n = p
                    .as_u64()
                    .ok_or_else(|| format!("hubs[{i}].pads: {p} is not a whole number"))?;
                u8::try_from(n).map_err(|_| format!("hubs[{i}].pads: {n} pads, at most 255"))?
            }
        };
        hubs.push(Hub {
            id,
            name: h["name"].as_str().unwrap_or("hub").to_string(),
            x: h["local_m"][0].as_f64().ok_or("hub.local_m")?,
            y: h["local_m"][1].as_f64().ok_or("hub.local_m")?,
            z: h["z_m"].as_f64().ok_or("hub.z_m")?,
            pads,
        });
    }
    let sectors = npy::read_u8(&dir.join("sectors.npy"), rows, cols)?;
    let weights = npy::read_f32(&dir.join("weights.npy"), rows, cols)?;
    let heights = npy::read_f32(&dir.join("heights_m.npy"), rows, cols)?;
    Ok(Arc::new(Site::new(
        rows, cols, cell_m, sectors, weights, heights, hubs,
    )))
}

// ───────────────────────────── configuration ─────────────────────────────

#[derive(Clone, Debug)]
pub struct Config {
    /// Logic version of each drone; drone ids are 1..
    pub fleet: Vec<Logic>,
    pub minutes: f64,
    /// Mean wind: the vector the air moves along, m/s (x east, y north).
    pub wind: [f64; 2],
    /// Standard deviation of the gusts, m/s per axis.
    pub gust: f64,
    pub seed: u64,
    /// Message delay, uniform between the two, seconds.
    pub delay: (f64, f64),
    /// Probability that a message to one receiver is lost.
    pub loss: f64,
    /// Silence this drone's brain at this time (the drone itself drops out of the world).
    pub kill: Option<(u8, f64)>,
    /// Age of every cell at t = 0.
    pub initial_age: f64,
    pub charge_s: f64,
    pub params: Params,
    /// Freshness targets T, seconds: for each, the share of time every sector was fresh within T.
    /// Measured on one window, after the largest T. The brain's own promise stays `params.fresh_t`.
    pub targets: Vec<f64>,
    /// The boat detector; None = no detector, no boats, no alarms.
    pub detector: Option<Detector>,
    pub light: Light,
    /// Boats that turn up during the run, at random points of the coastal strip.
    pub boats: u32,
    /// How long a boat stays, seconds.
    pub boat_dwell_s: f64,
    /// How long a drone circles over an alarm, seconds.
    pub circle_s: f64,
}

impl Default for Config {
    fn default() -> Self {
        Config {
            fleet: vec![Logic::V2StaleGreedy; 4],
            minutes: 30.0,
            wind: [0.0, 0.0],
            gust: 0.0,
            seed: 1,
            delay: (0.02, 0.10),
            loss: 0.0,
            kill: None,
            initial_age: 0.0,
            charge_s: 90.0,
            params: Params::default(),
            targets: vec![600.0, 900.0, 1200.0],
            detector: None,
            light: Light::Day,
            boats: 8,
            boat_dwell_s: 900.0,
            circle_s: 60.0,
        }
    }
}

/// Cells where a boat can turn up: sea within 150 m of the land. The site marks them only by
/// their numbers — height 0 is sea, and `pick.py` gives the near sea the full weight 1.0.
pub fn coastal_strip(site: &Site) -> Vec<usize> {
    (0..site.n())
        .filter(|&i| site.heights[i] <= 0.0 && site.weights[i] >= 0.99)
        .collect()
}

// ───────────────────────────── the world ─────────────────────────────

struct Drone {
    id: u8,
    brain: Brain,
    alive: bool,
    x: f64,
    y: f64,
    z: f64,
    battery: f64,
    landed: Option<u8>,
    charge_t: f64,
    landings: Vec<f64>,
    charges: u32,
    empty: bool,
    /// Take-offs: every one starts a sortie.
    sorties: u32,
    /// The forecast of the way home now being flown, until touchdown.
    flying_home: Option<ReturnForecast>,
    /// Time of the latest forecast taken up.
    home_since: f64,
    /// Fact − forecast of every finished way home, fraction of the battery.
    return_errors: Vec<f64>,
    /// Horizontal metres moved in the last step.
    step_m: f64,
    /// Circling over an alarm: the centre and until when.
    circle: Option<((f64, f64), f64)>,
    circling_s: f64,
    surveyed_m: f64,
    false_alarms: u32,
    detections: u32,
}

fn median(v: &[f64]) -> Option<f64> {
    if v.is_empty() {
        return None;
    }
    let mut s = v.to_vec();
    s.sort_by(|a, b| float_order(*a, *b));
    let m = s.len() / 2;
    Some(if s.len() % 2 == 1 {
        s[m]
    } else {
        (s[m - 1] + s[m]) / 2.0
    })
}

struct Mail {
    at: f64,
    to: usize,
    msg: FleetMsg,
}

#[derive(Default, Clone)]
struct Acc {
    samples: u64,
    mean_age_sum: f64,
    worst_weighted: f64,
    worst_age: f64,
    worst_p95: f64,
    all_fresh: u64,
    sector_fresh: Vec<u64>,
}

pub struct Outcome {
    pub summary: Value,
    pub sim_seconds: f64,
    /// The first error the trace writer returned, if any. The run goes on without a trace after it and the summary is
    /// complete, but the trace file is cut off there.
    pub trace_error: Option<String>,
}

/// Whether a drone fleet can fly from this site: every drone needs a pad to start on, and drone ids are a byte (1..=255).
/// A caller that takes its numbers from a user (the binary does) asks first; [`run`] panics on a fleet that fails it.
pub fn check(site: &Site, cfg: &Config) -> Result<(), String> {
    let pads: usize = site.hubs.iter().map(|h| h.pads as usize).sum();
    if cfg.fleet.len() > pads {
        return Err(format!(
            "more drones than pads: {} drones, {pads} pads in the site",
            cfg.fleet.len()
        ));
    }
    if cfg.fleet.len() > u8::MAX as usize {
        return Err(format!(
            "{} drones, at most 255 (ids are a byte)",
            cfg.fleet.len()
        ));
    }
    Ok(())
}

/// A writer that keeps the first error and swallows every write after it, so a full disk cannot panic the run.
struct Sticky<'a> {
    inner: &'a mut dyn Write,
    error: Option<std::io::Error>,
}

impl Write for Sticky<'_> {
    fn write(&mut self, buf: &[u8]) -> std::io::Result<usize> {
        if self.error.is_none() {
            if let Err(e) = self.inner.write_all(buf) {
                self.error = Some(e);
            }
        }
        Ok(buf.len())
    }
    fn flush(&mut self) -> std::io::Result<()> {
        Ok(())
    }
}

/// Runs the patrol. The trace (one JSON object per line) goes to `trace` if given.
pub fn run(site: Arc<Site>, cfg: &Config, trace: Option<&mut dyn Write>) -> Outcome {
    if let Err(e) = check(&site, cfg) {
        panic!("{e}");
    }
    let mut sink = trace.map(|inner| Sticky { inner, error: None });
    let mut trace: Option<&mut dyn Write> = sink.as_mut().map(|s| s as &mut dyn Write);
    let p = cfg.params.clone();
    let dt = 0.1;
    let steps = (cfg.minutes * 60.0 / dt).round() as u64;
    let mut rng = Rng(cfg.seed);
    let n = site.n();
    // check() above holds the fleet to the pads and to 255 drones, so ids fit a byte.

    // Drones start charged, on the pads, filling the hubs in order.
    let mut drones: Vec<Drone> = vec![];
    let mut slot = 0usize;
    for h in &site.hubs {
        for _ in 0..h.pads {
            if slot < cfg.fleet.len() {
                let id = (slot + 1) as u8;
                drones.push(Drone {
                    id,
                    brain: Brain::new(
                        id,
                        cfg.fleet[slot],
                        site.clone(),
                        p.clone(),
                        cfg.initial_age,
                    ),
                    alive: true,
                    x: h.x,
                    y: h.y,
                    z: h.z,
                    battery: 1.0,
                    landed: Some(h.id),
                    charge_t: cfg.charge_s,
                    landings: vec![],
                    charges: 0,
                    empty: false,
                    sorties: 0,
                    flying_home: None,
                    home_since: f64::NEG_INFINITY,
                    return_errors: vec![],
                    step_m: 0.0,
                    circle: None,
                    circling_s: 0.0,
                    surveyed_m: 0.0,
                    false_alarms: 0,
                    detections: 0,
                });
                slot += 1;
            }
        }
    }

    let mut last_seen = vec![-(cfg.initial_age as f32); n];
    let mut gust = [0.0f64; 2];
    let mut bus: Vec<Mail> = vec![];
    let sector_ids: Vec<u8> = site.sector_info.iter().map(|s| s.id).collect();
    let cell_sector: Vec<usize> = (0..n)
        .map(|i| {
            sector_ids
                .iter()
                .position(|&s| s == site.sectors[i])
                .unwrap()
        })
        .collect();
    let mut all = Acc {
        sector_fresh: vec![0; sector_ids.len()],
        ..Default::default()
    };
    let mut warm = all.clone();
    let warmup = p.fresh_t;
    let mut conflict_s = 0.0;
    let mut pad_overbook = 0u32;
    let mut min_airborne = usize::MAX;
    let mut airborne_below_two_s = 0.0;
    let mut reassigned_at: Option<f64> = None;
    let mut killed_sector: Option<u8> = None;

    // Freshness against each target T, on one window after the largest T (and the brain's own promise).
    let targets: Vec<f64> = cfg.targets.clone();
    let target_warmup = targets.iter().cloned().fold(p.fresh_t, f64::max);
    let mut target_samples = 0u64;
    let mut target_all_fresh = vec![0u64; targets.len()];
    let mut target_sector_fresh = vec![vec![0u64; sector_ids.len()]; targets.len()];

    // The detector draws from its own stream: switching it on does not change the gusts or the mail.
    let mut drng = Rng(cfg.seed ^ BOAT_SALT);
    let end_s = steps as f64 * dt;
    let mut boats: Vec<Boat> = vec![];
    if cfg.detector.is_some() {
        boats = draw_boats(
            &site,
            cfg.boats,
            cfg.boat_dwell_s,
            end_s,
            drones.len(),
            &mut drng,
        );
    }
    let light = cfg.detector.as_ref().map(|d| d.under(cfg.light));

    if let Some(w) = trace.as_deref_mut() {
        let header = json!({"header": {
            "rows": site.rows, "cols": site.cols, "cell_m": site.cell_m,
            "hubs": site.hubs.iter().map(|h| json!({"id": h.id, "name": h.name, "x": h.x, "y": h.y, "z": h.z, "pads": h.pads})).collect::<Vec<_>>(),
            "fleet": cfg.fleet.iter().map(|l| l.as_str()).collect::<Vec<_>>(),
            "wind": cfg.wind, "gust": cfg.gust, "seed": cfg.seed, "minutes": cfg.minutes,
            "fresh_t": p.fresh_t, "params": p,
            "detector": cfg.detector.as_ref().map(|d| d.name.clone()), "light": cfg.light.as_str(),
            "boats": boats.iter().map(|b| json!({"x": round1(b.x), "y": round1(b.y), "from": round1(b.from), "until": round1(b.until)})).collect::<Vec<_>>(),
            // Every frame's `aux` holds, per drone and in this order, what a frame's `d` does not
            // (added after `d`, which stays as it was): the hub of its pad reservation, the peers its
            // brain hears, whether it circles over an alarm, and its frozen forecast of the way home
            // (share of the battery) while it flies home.
            "aux_fields": ["pad_hub", "peers", "circling", "return_forecast"],
        }});
        writeln!(w, "{header}").unwrap();
    }

    for step in 0..=steps {
        let now = step as f64 * dt;

        // The wind: a steady mean plus gusts (an Ornstein–Uhlenbeck process, the same over the whole bay).
        if cfg.gust > 0.0 {
            gust_step(&mut gust, cfg.gust, dt, &mut rng);
        }
        let wind = [cfg.wind[0] + gust[0], cfg.wind[1] + gust[1]];

        if let Some((id, at)) = cfg.kill {
            if (now - at).abs() < dt / 2.0 {
                if let Some(d) = drones.iter_mut().find(|d| d.id == id && d.alive) {
                    d.alive = false;
                    killed_sector = d.brain.claim().filter(|c| c.owned).map(|c| c.sector);
                    if let Some(w) = trace.as_deref_mut() {
                        writeln!(
                            w,
                            "{}",
                            json!({"t": now, "ev": "kill", "id": id, "sector": killed_sector})
                        )
                        .unwrap();
                    }
                }
            }
        }

        // Deliver the mail that is due, in the order it was sent.
        let mut inboxes: Vec<Vec<FleetMsg>> = vec![vec![]; drones.len()];
        let mut rest = Vec::with_capacity(bus.len());
        for m in bus.drain(..) {
            if m.at <= now {
                inboxes[m.to].push(m.msg);
            } else {
                rest.push(m);
            }
        }
        bus = rest;

        // Each brain decides, then the world moves its drone.
        for i in 0..drones.len() {
            if !drones[i].alive {
                continue;
            }
            let own = {
                let d = &drones[i];
                OwnState {
                    pos: [d.x, d.y, d.z],
                    battery: d.battery,
                    landed: d.landed,
                    wind: cfg.wind,
                }
            };
            let (cmd, out) = drones[i].brain.step(now, &own, &inboxes[i]);
            for msg in out {
                for (to, peer) in drones.iter().enumerate() {
                    if to != i && peer.alive && rng.unit() >= cfg.loss {
                        let delay = cfg.delay.0 + (cfg.delay.1 - cfg.delay.0) * rng.unit();
                        bus.push(Mail {
                            at: now + delay,
                            to,
                            msg: msg.clone(),
                        });
                    }
                }
            }

            let d = &mut drones[i];

            // The way home starts when the brain freezes a new forecast; it ends at touchdown.
            if let Some(f) = d.brain.return_forecast() {
                if f.t > d.home_since {
                    d.home_since = f.t;
                    d.flying_home = Some(f);
                }
            }

            // An alarm turns a drone on duty aside to circle; the energy rule still wins, because
            // the circle ends the moment the brain leaves its sector. The brain never hears of it.
            let on_duty = matches!(d.brain.phase(), Phase::Transit | Phase::Patrol);
            let cmd = match d.circle {
                Some((c, until)) if on_duty && now < until => {
                    d.circling_s += dt;
                    circle_goto(c, d.x, d.y, p.agl)
                }
                Some(_) => {
                    d.circle = None;
                    cmd
                }
                None => cmd,
            };

            // The one motion and energy model (patrol_core::Body), shared with the real brain's kinematic backend.
            let (x0, y0) = (d.x, d.y);
            let mut body = Body {
                x: d.x,
                y: d.y,
                z: d.z,
                battery: d.battery,
                landed: d.landed,
                charge_t: d.charge_t,
            };
            let moved = body.step(&site, &p, &cmd, wind, dt, cfg.charge_s);
            (d.x, d.y, d.z, d.battery, d.landed, d.charge_t) = (
                body.x,
                body.y,
                body.z,
                body.battery,
                body.landed,
                body.charge_t,
            );
            if moved.took_off {
                d.sorties += 1;
            }
            if moved.charged {
                d.charges += 1;
            }
            if let Some(hub) = moved.touched_down {
                d.landings.push(d.battery);
                let err = d
                    .flying_home
                    .take()
                    .map(|f| (f.battery - d.battery) - f.cost);
                if let Some(e) = err {
                    d.return_errors.push(e);
                }
                if let Some(w) = trace.as_deref_mut() {
                    writeln!(w, "{}", json!({"t": now, "ev": "land", "id": d.id, "hub": hub, "battery": round3(d.battery), "return_cost_error": err.map(round4)})).unwrap();
                }
            }
            d.step_m = ((d.x - x0).powi(2) + (d.y - y0).powi(2)).sqrt();
            if d.landed.is_none() && d.battery <= 0.0 {
                // The battery ran out in the air. The drone is lost for the rest of the run.
                // Its way home took all it had at the decision: a lower bound of the error.
                if let Some(f) = d.flying_home.take() {
                    d.return_errors.push(f.battery - f.cost);
                }
                d.battery = 0.0;
                d.empty = true;
                d.alive = false;
                if let Some(w) = trace.as_deref_mut() {
                    writeln!(w, "{}", json!({"t": now, "ev": "empty", "id": d.id, "x": round1(d.x), "y": round1(d.y)})).unwrap();
                }
            }
        }

        // The cameras: every drone at patrol height refreshes the cells under it.
        for d in drones.iter().filter(|d| d.alive && d.landed.is_none()) {
            if d.z - site.ground(d.x, d.y) >= 0.5 * p.agl {
                site.for_disc(d.x, d.y, p.swath / 2.0, |i| last_seen[i] = now as f32);
            }
        }

        // The detector: a pass of the footprint over a boat may find it; every km of path may raise
        // a false alarm. A circling drone raises no new alarm, and a found boat raises none again.
        if let Some(lp) = light {
            let r2 = (p.swath / 2.0).powi(2);
            for (k, d) in drones.iter_mut().enumerate() {
                let looking =
                    d.alive && d.landed.is_none() && d.z - site.ground(d.x, d.y) >= 0.5 * p.agl;
                let busy = d.circle.is_some();
                let seen = look(
                    &lp, &mut boats, k, d.x, d.y, d.step_m, looking, busy, r2, now, &mut drng,
                );
                d.surveyed_m += seen.surveyed_m;
                let alarm = seen.alarm;
                match alarm {
                    Some((_, true)) => d.detections += 1,
                    Some((_, false)) => d.false_alarms += 1,
                    None => {}
                }
                if let Some((c, boat)) = alarm {
                    let turn = matches!(d.brain.phase(), Phase::Transit | Phase::Patrol);
                    if turn {
                        d.circle = Some((c, now + cfg.circle_s));
                    }
                    if let Some(w) = trace.as_deref_mut() {
                        writeln!(w, "{}", json!({"t": now, "ev": "alarm", "id": d.id, "x": round1(c.0), "y": round1(c.1), "boat": boat, "circles": turn})).unwrap();
                    }
                }
            }
        }

        // Ground truth checks, every step.
        for &s in &sector_ids {
            let owners = drones
                .iter()
                .filter(|d| d.alive && d.brain.claim().is_some_and(|c| c.owned && c.sector == s))
                .count();
            if owners > 1 {
                conflict_s += dt;
            }
        }
        if let (Some(s), None) = (killed_sector, reassigned_at) {
            if drones
                .iter()
                .any(|d| d.alive && d.brain.claim().is_some_and(|c| c.owned && c.sector == s))
            {
                reassigned_at = Some(now);
            }
        }
        for h in &site.hubs {
            let on = drones
                .iter()
                .filter(|d| d.alive && d.landed == Some(h.id))
                .count();
            if on > h.pads as usize {
                pad_overbook += 1;
            }
        }
        let airborne = drones
            .iter()
            .filter(|d| d.alive && d.landed.is_none())
            .count();
        if now >= 60.0 {
            min_airborne = min_airborne.min(airborne);
            if airborne < 2 {
                airborne_below_two_s += dt;
            }
        }

        // Once a second: freshness numbers and a trace frame.
        if step % 10 == 0 {
            let (mut wsum, mut asum, mut worst_w, mut worst_a) = (0.0, 0.0, 0.0f64, 0.0f64);
            let mut fresh_w = vec![0.0; sector_ids.len()];
            let mut target_w = vec![vec![0.0; sector_ids.len()]; targets.len()];
            for i in 0..n {
                let age = now - last_seen[i] as f64;
                let w = site.weights[i] as f64;
                wsum += w;
                asum += w * age;
                worst_w = worst_w.max(w * age);
                worst_a = worst_a.max(age);
                if age <= p.fresh_t {
                    fresh_w[cell_sector[i]] += w;
                }
                for (j, t) in targets.iter().enumerate() {
                    if age <= *t {
                        target_w[j][cell_sector[i]] += w;
                    }
                }
            }
            let fresh: Vec<bool> = site
                .sector_info
                .iter()
                .zip(&fresh_w)
                .map(|(s, f)| *f >= 0.95 * s.weight)
                .collect();
            if now >= target_warmup {
                target_samples += 1;
                for (j, fw) in target_w.iter().enumerate() {
                    let ok: Vec<bool> = site
                        .sector_info
                        .iter()
                        .zip(fw)
                        .map(|(s, f)| *f >= 0.95 * s.weight)
                        .collect();
                    if ok.iter().all(|f| *f) {
                        target_all_fresh[j] += 1;
                    }
                    for (k, f) in ok.iter().enumerate() {
                        if *f {
                            target_sector_fresh[j][k] += 1;
                        }
                    }
                }
            }
            // The age below which 95 % of a sector's priority lies; the worst sector counts.
            let p95 = site.worst_sector_p95_age(now, &last_seen);
            for acc in [
                Some(&mut all),
                if now >= warmup { Some(&mut warm) } else { None },
            ]
            .into_iter()
            .flatten()
            {
                acc.samples += 1;
                acc.mean_age_sum += asum / wsum;
                acc.worst_weighted = acc.worst_weighted.max(worst_w);
                acc.worst_age = acc.worst_age.max(worst_a);
                acc.worst_p95 = acc.worst_p95.max(p95);
                if fresh.iter().all(|f| *f) {
                    acc.all_fresh += 1;
                }
                for (k, f) in fresh.iter().enumerate() {
                    if *f {
                        acc.sector_fresh[k] += 1;
                    }
                }
            }

            if let Some(w) = trace.as_deref_mut() {
                let ds: Vec<Value> = drones
                    .iter()
                    .map(|d| {
                        let c = d.brain.claim();
                        json!([
                            d.id,
                            round1(d.x),
                            round1(d.y),
                            round1(d.z),
                            round3(d.battery),
                            if d.alive {
                                d.brain.phase().as_str()
                            } else {
                                "lost"
                            },
                            c.map_or(0, |c| c.sector),
                            c.is_some_and(|c| c.owned)
                        ])
                    })
                    .collect();
                let aux: Vec<Value> = drones
                    .iter()
                    .map(|d| {
                        let home = matches!(
                            d.brain.phase(),
                            Phase::Handover | Phase::Return | Phase::Land
                        );
                        json!([
                            d.brain.pad().map(|c| c.hub),
                            d.brain.peers_known(),
                            d.circle.is_some(),
                            if home {
                                d.brain.return_forecast().map(|f| round4(f.cost))
                            } else {
                                None
                            }
                        ])
                    })
                    .collect();
                writeln!(w, "{}", json!({"t": now, "d": ds, "aux": aux, "wind": [round1(wind[0]), round1(wind[1])], "mean_age": round1(asum / wsum), "fresh": fresh})).unwrap();
                if step % 100 == 0 {
                    let ages: Vec<u16> = last_seen
                        .iter()
                        .map(|s| (now - *s as f64).clamp(0.0, 65535.0) as u16)
                        .collect();
                    writeln!(w, "{}", json!({"t": now, "age": ages})).unwrap();
                }
            }
        }
    }

    let acc_json = |a: &Acc| {
        let s = a.samples.max(1) as f64;
        json!({
            "mean_weighted_age_s": round1(a.mean_age_sum / s),
            "worst_weighted_age_s": round1(a.worst_weighted),
            "worst_cell_age_s": round1(a.worst_age),
            "worst_sector_p95_age_s": round1(a.worst_p95),
            "all_sectors_fresh_share": round3(a.all_fresh as f64 / s),
            "sector_fresh_share": a.sector_fresh.iter().map(|f| round3(*f as f64 / s)).collect::<Vec<_>>(),
        })
    };
    let per_drone: Vec<Value> = drones
        .iter()
        .map(|d| {
            json!({
                "id": d.id,
                "logic": d.brain.logic.as_str(),
                "sorties": d.sorties,
                "landings": d.landings.len(),
                "min_landing_battery": d.landings.iter().cloned().fold(None, |m: Option<f64>, b| Some(m.map_or(b, |m| m.min(b)))).map(round3),
                "mean_landing_battery": if d.landings.is_empty() { None } else { Some(round3(d.landings.iter().sum::<f64>() / d.landings.len() as f64)) },
                // Fact − forecast of the charge for the way home, fraction of the battery: > 0 = it cost more than the brain thought.
                "return_cost_error": {
                    "returns": d.return_errors.len(),
                    "median": median(&d.return_errors).map(round4),
                    "max": d.return_errors.iter().cloned().reduce(f64::max).map(round4),
                    "each": d.return_errors.iter().map(|e| round4(*e)).collect::<Vec<_>>(),
                },
                "detector": if cfg.detector.is_some() {
                    json!({
                        "false_alarms": d.false_alarms,
                        "false_alarms_per_sortie": round3(d.false_alarms as f64 / d.sorties.max(1) as f64),
                        "detections": d.detections,
                        "circling_s": round1(d.circling_s),
                        "surveyed_km": round1(d.surveyed_m / 1000.0),
                    })
                } else {
                    Value::Null
                },
                "charges": d.charges,
                "empty_battery": d.empty,
                "yields": d.brain.stats.yields,
                "pad_switches": d.brain.stats.pad_switches,
                "proto_mismatch": d.brain.stats.proto_mismatch,
            })
        })
        .collect();
    let min_landing = drones
        .iter()
        .flat_map(|d| d.landings.iter().cloned())
        .fold(f64::INFINITY, f64::min);
    let ts = target_samples.max(1) as f64;
    let fresh_targets = json!({
        "window_from_s": target_warmup,
        "targets": targets.iter().enumerate().map(|(j, t)| json!({
            "target_s": t,
            "all_sectors_fresh_share": round3(target_all_fresh[j] as f64 / ts),
            "sector_fresh_share": target_sector_fresh[j].iter().map(|f| round3(*f as f64 / ts)).collect::<Vec<_>>(),
        })).collect::<Vec<_>>(),
    });
    let detector = match &cfg.detector {
        None => Value::Null,
        Some(det) => {
            let found: Vec<f64> = boats
                .iter()
                .filter_map(|b| b.found_at.map(|t| t - b.from))
                .collect();
            let sorties: u32 = drones.iter().map(|d| d.sorties).sum();
            let false_alarms: u32 = drones.iter().map(|d| d.false_alarms).sum();
            json!({
                "model": det.name, "light": cfg.light.as_str(),
                "p_detect": light.map(|l| l.p_detect), "false_per_km": light.map(|l| l.false_per_km),
                "boats": boats.len(), "boat_dwell_s": cfg.boat_dwell_s, "circle_s": cfg.circle_s,
                "detected": found.len(),
                "missed": boats.len() - found.len(),
                "mean_time_to_detect_s": if found.is_empty() { None } else { Some(round1(found.iter().sum::<f64>() / found.len() as f64)) },
                "false_alarms": false_alarms,
                "sorties": sorties,
                "false_alarms_per_sortie": round3(false_alarms as f64 / sorties.max(1) as f64),
                "circling_s": round1(drones.iter().map(|d| d.circling_s).sum::<f64>()),
            })
        }
    };
    let summary = json!({
        "schema": "robolab.twin.summary.v1",
        "config": {
            "fleet": cfg.fleet.iter().map(|l| l.as_str()).collect::<Vec<_>>(),
            "minutes": cfg.minutes, "wind": cfg.wind, "gust": cfg.gust, "seed": cfg.seed,
            "delay_s": [cfg.delay.0, cfg.delay.1], "loss": cfg.loss, "fresh_t_s": p.fresh_t,
            "initial_age_s": cfg.initial_age, "charge_s": cfg.charge_s,
            "kill": cfg.kill.map(|(id, at)| json!({"id": id, "at": at})),
            "swath_m": p.swath, "pads": site.hubs.iter().map(|h| h.pads).collect::<Vec<_>>(),
        },
        "freshness_whole_run": acc_json(&all),
        "freshness_after_warmup": acc_json(&warm),
        "fresh_targets": fresh_targets,
        "detector": detector,
        "min_landing_battery": if min_landing.is_finite() { Some(round3(min_landing)) } else { None },
        "empty_battery_landings": drones.iter().filter(|d| d.empty).count(),
        "min_airborne_after_first_minute": if min_airborne == usize::MAX { 0 } else { min_airborne },
        "seconds_with_fewer_than_two_airborne": round1(airborne_below_two_s),
        "sector_double_owner_s": round1(conflict_s),
        "pad_overbooked_steps": pad_overbook,
        "killed_sector_retaken_after_s": match (cfg.kill, reassigned_at) { (Some((_, at)), Some(t)) => Some(round1(t - at)), _ => None },
        "drones": per_drone,
    });
    let trace_error = sink.and_then(|s| s.error).map(|e| e.to_string());
    Outcome {
        summary,
        sim_seconds: steps as f64 * dt,
        trace_error,
    }
}

fn round1(v: f64) -> f64 {
    (v * 10.0).round() / 10.0
}
fn round3(v: f64) -> f64 {
    (v * 1000.0).round() / 1000.0
}
fn round4(v: f64) -> f64 {
    (v * 10000.0).round() / 10000.0
}
