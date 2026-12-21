//! One drone: the unchanged patrol-core brain on a vehicle, stepped exactly as the twin steps its
//! drones (gossip in → brain → inspect circle → vehicle → camera), plus what the twin measures as
//! ground truth, measured here from this drone's own view, per sortie, for health.json.

use crate::detector::Detector;
use crate::vehicle::{Control, Vehicle, VehicleState};
use crate::wire::{drone_id, drone_name, hub_name, Envelope, HubMsg};
use crate::{round1, round3, round4, Event};
use patrol_core::{
    circle_goto, Brain, Command, FleetMsg, LandProfile, Logic, OwnState, Params, Phase,
    ReturnForecast, SectorClaim, Site,
};
use rii_proto::{Health, HEALTH_NUMBERS};
use serde_json::{json, Value};
use std::collections::BTreeMap;
use std::sync::Arc;

#[derive(Clone, Debug)]
pub struct DroneCfg {
    pub id: u8,
    pub logic: Logic,
    pub params: Params,
    /// The mean wind the brain plans with: the scenario's wind, as the twin gives its brains.
    pub wind: [f64; 2],
    /// How long the drone circles over an alarm, sim seconds (the twin's 60).
    pub circle_s: f64,
    /// Obey the hub's charge timer when the hub is heard; else the vehicle charges on its own.
    pub hub_charging: bool,
    /// Sim time this process started at: the health numbers wait a minute (airborne) and a
    /// freshness period (sector age) from here, as the twin waits from its t = 0.
    pub start_t: f64,
    pub release: Option<String>,
    /// `kinematic` or `px4`, for health.json and telemetry.
    pub backend: &'static str,
    /// The profile brain.toml declares (`demo`), None for the full-length one.
    pub profile: Option<String>,
}

/// A peer as this drone last heard it.
#[derive(Clone, Debug)]
pub struct Peer {
    pub msg: FleetMsg,
    pub human: bool,
    pub heard_at: f64,
}

impl Peer {
    /// Off its pad, as far as its gossip tells (a drone on a pad holds a landed pad claim).
    pub fn airborne(&self) -> bool {
        !self.msg.pad.is_some_and(|c| c.landed)
    }
}

/// What is measured between two health reports.
#[derive(Clone, Debug, Default)]
struct Window {
    airborne_min: Option<usize>,
    sector_age_p95: Option<f64>,
    conflict_s: f64,
}

/// One sortie flown by this process: take-off to touchdown.
#[derive(Clone, Debug, Default)]
struct Sortie {
    model: Option<String>,
    false_alarms: u32,
    manual: bool,
    /// Called home (stand-down) during this sortie: it was cut short, so the fleet-wide numbers are not its own.
    recalled: bool,
}

pub struct DroneCore {
    pub cfg: DroneCfg,
    site: Arc<Site>,
    pub brain: Brain,
    pub vehicle: Box<dyn Vehicle>,
    /// None: no detector (no model, or no light: a code rollout flies no boats, as in the stub).
    pub(crate) detector: Option<Box<dyn Detector>>,
    /// The model current at the latest take-off (health.json's `model`).
    pub model: Option<String>,
    pub peers: BTreeMap<u8, Peer>,
    pub hubs: BTreeMap<u8, (HubMsg, f64)>,
    pub(crate) circle: Option<((f64, f64), f64)>,
    flying_home: Option<ReturnForecast>,
    /// The landing profile the brain's forecast of the way home uses now (the vehicle's, when it has one).
    landing: Option<LandProfile>,
    home_since: f64,
    window: Window,
    sortie: Option<Sortie>,
    /// Sorties reported (health.json's `sortie`).
    pub sorties: u64,
    pub landings: Vec<f64>,
    pub detections: u32,
    pub false_alarms: u32,
    pub charges: u32,
    /// What changed since the caller last drained it.
    pub events: Vec<Event>,
    /// Finished sorties, for health.json (`at` is left to the caller, who knows the wall clock).
    pub reports: Vec<Health>,
    /// The vehicle left a pad in the last tick: the caller arms the detector for this sortie.
    pub took_off: bool,
    pub lost: bool,
    pub step_m: f64,
    pub cmd: Command,
    last_phase: Phase,
    last_claim: Option<SectorClaim>,
    last_yields: u32,
    last_second: i64,
    /// Why the vehicle was last said to be not ready (None: it is ready), so the cause is said once, not at every step.
    unready: Option<String>,
    /// The vehicle has been ready at least once: not being ready after that is a loss, not a start-up.
    was_ready: bool,
    st: VehicleState,
    /// What the operator changed and ordered (docs/params.md).
    pub live: crate::params::Live,
}

fn upper(p: Phase) -> &'static str {
    match p {
        Phase::Charging => "CHARGING",
        Phase::Takeoff => "TAKEOFF",
        Phase::Transit => "TRANSIT",
        Phase::Patrol => "PATROL",
        Phase::Handover => "HANDOVER",
        Phase::Return => "RETURN",
        Phase::Land => "LAND",
        Phase::Manual => "MANUAL",
    }
}

impl DroneCore {
    pub fn new(
        cfg: DroneCfg,
        site: Arc<Site>,
        vehicle: Box<dyn Vehicle>,
        initial_age: f64,
    ) -> DroneCore {
        // The twin's brains believe every cell was seen `initial_age` before t = 0; this one, before
        // its own start.
        let brain = Brain::new(
            cfg.id,
            cfg.logic,
            site.clone(),
            cfg.params.clone(),
            initial_age - cfg.start_t,
        );
        let st = vehicle.state();
        let in_air = !st.lost && st.landed.is_none();
        DroneCore {
            lost: st.lost,
            st,
            cfg,
            site,
            brain,
            vehicle,
            detector: None,
            model: None,
            peers: BTreeMap::new(),
            hubs: BTreeMap::new(),
            circle: None,
            flying_home: None,
            landing: None,
            home_since: f64::NEG_INFINITY,
            window: Window::default(),
            // A process that starts with its drone in the air (a restart mid-sortie) reports the
            // rest of that sortie.
            sortie: in_air.then(Sortie::default),
            sorties: 0,
            landings: vec![],
            detections: 0,
            false_alarms: 0,
            charges: 0,
            events: vec![],
            reports: vec![],
            took_off: false,
            step_m: 0.0,
            cmd: Command::Idle,
            last_phase: Phase::Charging,
            last_claim: None,
            last_yields: 0,
            last_second: i64::MIN,
            unready: None,
            was_ready: false,
            live: crate::params::Live::default(),
        }
    }

    pub(crate) fn site_ground(&self, x: f64, y: f64) -> f64 {
        self.site.ground(x, y)
    }

    pub fn name(&self) -> String {
        drone_name(self.cfg.id)
    }

    /// Stand down (true) or fly again (false): the brain goes home and stays on its pad (see `Brain::set_standby`).
    pub fn set_standby(&mut self, now: f64, on: bool) {
        if self.brain.standby() == on {
            return;
        }
        self.brain.set_standby(on);
        if on {
            if let Some(s) = self.sortie.as_mut() {
                s.recalled = true;
            }
            self.circle = None;
        }
        let (kind, text) = if on {
            ("standby.on", "called home: lands and stays on the pad")
        } else {
            ("standby.off", "released from stand-down: flies again")
        };
        self.ev(
            now,
            "info",
            kind,
            format!("{} {text}", self.name()),
            json!({}),
        );
    }

    /// The detector of the sortie that starts now and the model it runs (None: no detector).
    pub fn arm(&mut self, model: Option<String>, detector: Option<Box<dyn Detector>>) {
        if let Some(s) = self.sortie.as_mut() {
            s.model = model.clone();
        }
        self.model = model;
        self.detector = detector;
        let th = self.live.threshold;
        if let Some(d) = self.detector.as_mut() {
            d.set_threshold(th);
        }
    }

    pub fn detector_name(&self) -> Option<&str> {
        self.detector.as_ref().map(|d| d.name())
    }

    /// A person flies the drone (what the envelope's `human` says to the peers).
    pub fn human(&self) -> bool {
        self.brain.phase() == Phase::Manual
    }

    pub fn state(&self) -> &VehicleState {
        &self.st
    }

    pub fn circling(&self) -> bool {
        self.circle.is_some()
    }

    pub(crate) fn ev(
        &mut self,
        now: f64,
        level: &'static str,
        kind: &'static str,
        text: String,
        data: Value,
    ) {
        self.events.push(Event::new(now, level, kind, text, data));
    }

    fn own(&self, st: &VehicleState) -> OwnState {
        OwnState {
            pos: st.pos,
            battery: st.battery,
            landed: st.landed,
            wind: self.vehicle.measured_wind().unwrap_or(self.cfg.wind),
        }
    }

    /// One decision step at sim time `now` (the twin's step is `dt` = 0.1 s). `inbox`: the
    /// envelopes that arrived since the last step, already on this process's clock. Returns the
    /// brain's messages to gossip.
    pub fn tick(&mut self, now: f64, dt: f64, inbox: Vec<Envelope>) -> Vec<FleetMsg> {
        self.took_off = false;
        let p = self.cfg.params.clone();
        let landing = self.vehicle.landing_profile();
        if landing != self.landing {
            self.landing = landing;
            self.brain.set_landing(landing);
            if let Some(l) = landing {
                self.ev(now, "info", "energy.landing_profile", format!("the way-home forecast lands as the autopilot does: {:.0} s from {} m (fast {} m/s to {} m, slow {} m/s below {} m, settle {} s)", l.time(p.agl), p.agl, l.fast_ms, l.alt1, l.slow_ms, l.alt2, l.settle_s), json!({"profile": l, "land_s": l.time(p.agl)}));
            }
        }

        // ── gossip in ──
        let mut msgs = vec![];
        for e in inbox {
            if let (Some(m), Some(id)) = (e.msg, drone_id(&e.device)) {
                if !self.peers.contains_key(&id) {
                    self.ev(
                        now,
                        "info",
                        "link.peer_up",
                        format!("hears {}", e.device),
                        json!({"peer": e.device}),
                    );
                }
                let was_human = self.peers.get(&id).is_some_and(|p| p.human);
                if e.human != was_human {
                    let (kind, text) = if e.human {
                        ("human.peer_took_over", "a person flies")
                    } else {
                        ("human.peer_released", "the brain flies again:")
                    };
                    self.ev(
                        now,
                        "info",
                        kind,
                        format!("{text} {}", e.device),
                        json!({"peer": e.device}),
                    );
                }
                self.peers.insert(
                    id,
                    Peer {
                        msg: m.clone(),
                        human: e.human,
                        heard_at: now,
                    },
                );
                msgs.push(m);
            }
            if let Some(h) = e.hub {
                // Only the hub itself speaks for its pads: a hub part under any other device name is not taken.
                if self
                    .site
                    .hubs
                    .iter()
                    .any(|s| s.id == h.hub && hub_name(&s.name) == e.device)
                {
                    self.hubs.insert(h.hub, (h, now));
                }
            }
        }
        let timeout = p.peer_timeout;
        let gone: Vec<u8> = self
            .peers
            .iter()
            .filter(|(_, x)| now - x.heard_at > timeout)
            .map(|(id, _)| *id)
            .collect();
        for id in gone {
            let x = self.peers.remove(&id).unwrap();
            let sector = x.msg.sector.filter(|c| c.owned).map(|c| c.sector);
            self.ev(
                now,
                "warn",
                "link.peer_lost",
                format!(
                    "lost {} (silent for {timeout} s){}",
                    drone_name(id),
                    sector.map_or(String::new(), |s| format!("; sector {s} is free"))
                ),
                json!({"peer": drone_name(id), "sector": sector}),
            );
        }
        self.hubs.retain(|_, (_, at)| now - *at <= timeout);

        if self.lost || self.live.down {
            return vec![];
        }

        // ── the vehicle: what it reports, who flies it ──
        self.vehicle.poll(now);
        let st = self.vehicle.state();
        if !st.ready {
            // The body has not said where it is, or has not said so for too long (a PX4 still starting, its link down, its
            // position invalid): no decision on a guess, no gossip, and so no new sector (a bid is made in a decision).
            // The peers drop this drone after `peer_timeout` and its sector is free to them. The cause is said once.
            let why = st
                .why_not_ready
                .clone()
                .unwrap_or_else(|| "the vehicle is not ready".into());
            if self.unready.as_ref() != Some(&why) {
                let level = if self.was_ready { "warn" } else { "info" };
                self.ev(
                    now,
                    level,
                    "link.not_ready",
                    format!("{} decides nothing: {why}", self.name()),
                    json!({"why": why}),
                );
                self.unready = Some(why);
            }
            // What the telemetry says about the link (`waiting`, `lost`) is this state, not the last one of a decision step.
            self.st = st;
            return vec![];
        }
        self.was_ready = true;
        if self.unready.take().is_some() {
            self.ev(
                now,
                "info",
                "link.ready",
                format!("{} knows where it is again and decides again", self.name()),
                json!({}),
            );
        }
        let own = self.own(&st);
        match (st.control, self.brain.phase() == Phase::Manual) {
            (Control::Human, false) => {
                let freed = self.brain.claim().filter(|c| c.owned).map(|c| c.sector);
                self.brain.take_manual();
                self.circle = None;
                self.flying_home = None;
                if let Some(s) = self.sortie.as_mut() {
                    s.manual = true;
                }
                self.ev(
                    now,
                    "warn",
                    "human.took_over",
                    format!(
                        "a person flies {} ({}){}",
                        self.name(),
                        st.control_note,
                        freed.map_or(String::new(), |s| format!("; sector {s} given up"))
                    ),
                    json!({"note": st.control_note, "sector": freed}),
                );
            }
            (Control::Brain, true) => {
                self.brain.release_manual(&own);
                self.ev(
                    now,
                    "info",
                    "human.released",
                    format!("the brain flies {} again", self.name()),
                    json!({}),
                );
            }
            _ => {}
        }

        // ── the brain decides ──
        let (cmd, out) = self.brain.step(now, &own, &msgs);
        if let Some(f) = self.brain.return_forecast() {
            if f.t > self.home_since {
                self.home_since = f.t;
                self.flying_home = Some(f);
            }
        }
        let on_duty = matches!(self.brain.phase(), Phase::Transit | Phase::Patrol);
        let cmd = match self.circle {
            Some((c, until)) if on_duty && now < until => {
                circle_goto(c, st.pos[0], st.pos[1], p.agl)
            }
            Some(_) => {
                self.circle = None;
                cmd
            }
            None => cmd,
        };
        let cmd = self.live_override(now, st.landed.is_some(), cmd);
        self.cmd = cmd;

        // ── the hub's charge timer ──
        if let Some(hub) = st.landed {
            let heard = self.cfg.hub_charging.then(|| self.hubs.get(&hub)).flatten();
            self.vehicle.set_hub_charging(heard.is_some());
            let full = heard.is_some_and(|(h, _)| {
                h.pads
                    .iter()
                    .any(|x| x.drone == Some(self.cfg.id) && x.full)
            });
            if full && self.vehicle.hub_charged() {
                self.charges += 1;
            }
        }

        // ── the vehicle moves ──
        // `st.ready` holds here: a body that is not ready returned above.
        let a = self.vehicle.apply(now, dt, &cmd);
        let st2 = self.vehicle.state();
        self.step_m = a.moved_m;
        self.live_after(now, a.touched_down.is_some(), st2.landed.is_some(), st2.pos);
        if a.charged {
            self.charges += 1;
        }
        if a.took_off {
            self.took_off = true;
            self.sortie = Some(Sortie::default());
            if let Some(d) = self.detector.as_mut() {
                d.reset_latency();
            }
        }
        if let Some(hub) = a.touched_down {
            self.landings.push(st2.battery);
            let err = self
                .flying_home
                .take()
                .map(|f| (f.battery - st2.battery) - f.cost);
            let name = hub_name(&self.site.hub(hub).name);
            self.ev(now, "info", "energy.landed", format!("landed at {name} with {:.0}% (way home off by {})", st2.battery * 100.0, err.map_or("—".into(), |e| format!("{e:+.4}"))), json!({"hub": name, "battery": round3(st2.battery), "return_cost_error": err.map(round4)}));
            self.report(now, st2.battery, err, None);
        }
        if st2.lost && !self.lost {
            self.lost = true;
            let err = self.flying_home.take().map(|f| f.battery - f.cost);
            self.ev(
                now,
                "error",
                "energy.empty",
                format!(
                    "battery empty in the air at ({:.0}, {:.0}); the drone is lost",
                    st2.pos[0], st2.pos[1]
                ),
                json!({"x": round1(st2.pos[0]), "y": round1(st2.pos[1])}),
            );
            self.report(now, 0.0, err, Some("the battery ran out in the air".into()));
        }

        // ── the camera ──
        if let Some(det) = self.detector.as_mut() {
            let looking = !self.lost
                && st2.landed.is_none()
                && st2.pos[2] - self.site.ground(st2.pos[0], st2.pos[1]) >= 0.5 * p.agl;
            let seen = det.look(
                now,
                st2.pos[0],
                st2.pos[1],
                self.step_m,
                looking,
                self.circle.is_some(),
            );
            if let Some((c, boat)) = seen.alarm {
                if boat {
                    self.detections += 1;
                } else {
                    self.false_alarms += 1;
                    if let Some(s) = self.sortie.as_mut() {
                        s.false_alarms += 1;
                    }
                }
                let turn = matches!(self.brain.phase(), Phase::Transit | Phase::Patrol);
                if turn {
                    self.circle = Some((c, now + self.cfg.circle_s));
                }
                self.ev(
                    now,
                    if boat { "info" } else { "warn" },
                    "detect.alarm",
                    format!(
                        "alarm at ({:.0}, {:.0}){}",
                        c.0,
                        c.1,
                        if turn { ", circling" } else { "" }
                    ),
                    json!({"x": round1(c.0), "y": round1(c.1), "boat": boat, "circles": turn}),
                );
            }
        }

        // ── what the twin measures as ground truth, here from this drone's view ──
        if let Some(mine) = self.brain.claim().filter(|c| c.owned) {
            if self.peers.values().any(|x| {
                x.msg
                    .sector
                    .is_some_and(|c| c.owned && c.sector == mine.sector)
            }) {
                self.window.conflict_s += dt;
            }
        }
        if now - self.cfg.start_t >= 60.0 {
            let n = st2.landed.is_none() as usize
                + self.peers.values().filter(|x| x.airborne()).count();
            self.window.airborne_min = Some(self.window.airborne_min.map_or(n, |m| m.min(n)));
        }
        let second = (now + 1e-6).floor() as i64;
        if second != self.last_second {
            self.last_second = second;
            if now - self.cfg.start_t >= p.fresh_t {
                let a = self.site.worst_sector_p95_age(now, self.brain.belief());
                self.window.sector_age_p95 =
                    Some(self.window.sector_age_p95.map_or(a, |m| m.max(a)));
            }
        }

        self.changes(now);
        self.st = st2;
        out
    }

    /// Events for what changed in the brain's state.
    fn changes(&mut self, now: f64) {
        let (phase, claim, yields) = (
            self.brain.phase(),
            self.brain.claim(),
            self.brain.stats.yields,
        );
        if phase != self.last_phase {
            self.ev(
                now,
                "info",
                "state.changed",
                format!("{} → {}", upper(self.last_phase), upper(phase)),
                json!({"from": upper(self.last_phase), "to": upper(phase)}),
            );
            if phase == Phase::Handover {
                if let Some(f) = self.brain.return_forecast() {
                    let name = hub_name(&self.site.hub(f.hub).name);
                    self.ev(now, "info", "energy.leave", format!("leaving for {name}: battery {:.0}%, way home costs {:.0}% (+{:.0}% reserve)", f.battery * 100.0, f.cost * 100.0, self.cfg.params.reserve * 100.0), json!({"hub": name, "battery": round3(f.battery), "return_cost": round4(f.cost)}));
                }
            }
        }
        if claim != self.last_claim {
            let was = self.last_claim;
            match claim {
                Some(c) if !c.owned && was.map(|w| w.sector) != Some(c.sector) => {
                    self.ev(now, "info", "auction.bid", format!("bids for sector {} ({:.0} s away, battery {:.0}%)", c.sector, c.cost, c.battery * 100.0), json!({"sector": c.sector, "cost_s": round1(c.cost), "battery": round3(c.battery)}));
                }
                Some(c) if c.owned && !was.is_some_and(|w| w.owned && w.sector == c.sector) => {
                    self.ev(
                        now,
                        "info",
                        "auction.won",
                        format!("owns sector {} (bid {:.0} s)", c.sector, c.cost),
                        json!({"sector": c.sector, "cost_s": round1(c.cost)}),
                    );
                }
                _ => {}
            }
            if let Some(w) = was.filter(|w| claim.map(|c| c.sector) != Some(w.sector)) {
                if yields > self.last_yields {
                    self.ev(
                        now,
                        "info",
                        "auction.yield",
                        format!("gives sector {} up to a better claim", w.sector),
                        json!({"sector": w.sector}),
                    );
                } else if w.owned {
                    self.ev(
                        now,
                        "info",
                        "sector.released",
                        format!("releases sector {} ({})", w.sector, phase.as_str()),
                        json!({"sector": w.sector}),
                    );
                }
            }
        }
        self.last_phase = phase;
        self.last_claim = claim;
        self.last_yields = yields;
    }

    /// A finished sortie (touchdown, or the battery ran out) → health.json's numbers.
    fn report(&mut self, _now: f64, landing: f64, return_err: Option<f64>, note: Option<String>) {
        let Some(s) = self.sortie.take() else { return };
        let w = std::mem::take(&mut self.window);
        self.sorties += 1;
        let mut n: BTreeMap<String, Option<f64>> = HEALTH_NUMBERS
            .iter()
            .map(|k| (k.to_string(), None))
            .collect();
        n.insert("min_landing_charge".into(), Some(round3(landing)));
        // A way home a person flew is no forecast of the brain's.
        n.insert(
            "return_cost_error".into(),
            if s.manual {
                None
            } else {
                return_err.map(round4)
            },
        );
        n.insert("sector_age_p95".into(), w.sector_age_p95.map(round1));
        // A recalled sortie is cut short on purpose: the others may all be down, so the fleet number says nothing.
        n.insert(
            "airborne_min".into(),
            if s.recalled {
                None
            } else {
                w.airborne_min.map(|a| a as f64)
            },
        );
        n.insert("auction_conflicts".into(), Some(round1(w.conflict_s)));
        // 1 when this drone's battery ran out in the air (`lost` is set before the report is made), else 0; as the twin reports it
        // (`rii_proto::twin_numbers`). The fleet policy requires it, so a report without it is red.
        n.insert(
            "empty_battery_landings".into(),
            Some(if self.lost { 1.0 } else { 0.0 }),
        );
        if let Some(d) = self.detector.as_mut() {
            // Known limit: for the emulated detector this is the run time of the emulation call itself, not an
            // inference, so a bound on it passes trivially; it means something only for a detector that runs a real model.
            n.insert("model_latency_ms".into(), d.latency_ms_p95().map(round3));
            n.insert("false_alarms".into(), Some(s.false_alarms as f64));
        }
        let mut versions = BTreeMap::new();
        versions.insert("brain".to_string(), env!("CARGO_PKG_VERSION").to_string());
        versions.insert("backend".to_string(), self.cfg.backend.to_string());
        let note = note.or_else(|| {
            Some(format!(
                "the real brain ({}, {} body{}); numbers from this drone's view of the fleet{}",
                self.cfg.logic.as_str(),
                self.cfg.backend,
                self.cfg
                    .profile
                    .as_deref()
                    .map_or(String::new(), |p| format!(
                        ", {p} profile: short sortie, charge to {:.0}%",
                        self.cfg.params.charge_to * 100.0
                    )),
                if s.manual {
                    "; a person flew part of this sortie"
                } else if s.recalled {
                    "; called home before its energy was spent (stand-down)"
                } else {
                    ""
                }
            ))
        });
        self.reports.push(Health { release: self.cfg.release.clone(), model: s.model, sortie: self.sorties, at: 0.0 /* the core has no wall clock: the process stamps it before it writes the file (main.rs) */, stub: false, numbers: n, versions, env_prefix: None, note, params_generation: self.params_generation() });
    }

    /// The telemetry of docs/telemetry.md (without `t`, which the caller stamps).
    pub fn telemetry(&self) -> Value {
        let st = &self.st;
        let own = self.own(st);
        let home = self.brain.pad().map(|c| c.hub);
        let dist = |h: u8| {
            let h = self.site.hub(h);
            round1(((h.x - st.pos[0]).powi(2) + (h.y - st.pos[1]).powi(2)).sqrt())
        };
        let state = if self.lost {
            "OFFLINE"
        } else if self.live.down {
            "DOWN"
        } else if self.circle.is_some()
            && matches!(self.brain.phase(), Phase::Transit | Phase::Patrol)
        {
            "INSPECT"
        } else {
            upper(self.brain.phase())
        };
        let claim = self.brain.claim();
        json!({
            "proto": rii_proto::CONTRACT_PROTO, "device": self.name(), "kind": "drone",
            "state": state, "airborne": st.landed.is_none() && !self.lost,
            "pos_m": [round1(st.pos[0]), round1(st.pos[1]), round1(st.pos[2])],
            "vel_mps": round1(st.vel_mps), "heading_deg": st.heading_deg.round(),
            "battery": round3(st.battery),
            "sector": claim.map(|c| c.sector), "sector_owned": claim.is_some_and(|c| c.owned),
            "home_hub": home.map(|h| hub_name(&self.site.hub(h).name)),
            "dist_home_m": home.map(dist),
            "dist_hubs_m": self.site.hubs.iter().map(|h| (hub_name(&h.name), json!(dist(h.id)))).collect::<serde_json::Map<_, _>>(),
            "return_cost": home.filter(|_| !self.lost).map(|h| round4(self.brain.return_cost(&own, h))),
            "link": {"peers": self.peers.len(), "px4": st.link, "gcs": "none"},
            "human": self.human(), "release": self.cfg.release, "model": self.model,
            "detections": self.detections, "false_alarms": self.false_alarms,
            // Beyond the contract (unknown fields are ignored):
            "logic": self.cfg.logic.as_str(), "backend": self.cfg.backend, "lost": self.lost,
            "standby": self.brain.standby(), "profile": self.cfg.profile,
            "params": {"generation": self.live.generation, "values": self.live.values(&self.cfg.params)},
            "command": self.live.ack,
            "down": self.live.down,
            "sorties": self.sorties, "phase": self.brain.phase().as_str(), "detector": self.detector_name(),
        })
    }
}
