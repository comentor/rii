//! The patrol brain of one drone.
//!
//! Pure and deterministic: no clock, no threads, no network, no randomness. The caller owns time
//! and transport and calls [`Brain::step`] with the current time, the drone's own state and the
//! fleet messages that arrived since the last call. The twin runs four of these in one process on
//! simulated time; the real brain wraps the same type with Zenoh (fleet) and MAVLink (autopilot).

use serde::{Deserialize, Serialize};
use std::collections::BTreeMap;
use std::sync::Arc;

/// Version of the fleet wire protocol. A message with another `proto` is ignored and counted.
pub const PROTO: u16 = 1;
/// A reservation moves to another hub only if that saves at least this share of the battery.
const PAD_MOVE_GAIN: f64 = 0.03;
/// Time constant of the wind estimate, seconds.
const WIND_TAU_S: f64 = 30.0;

/// The order of two floats for a sort: exactly `partial_cmp` on numbers, and a fixed place for NaN (`total_cmp`'s)
/// instead of the panic of `partial_cmp().unwrap()`. A NaN that gets this far (a broken sensor) must not kill the brain.
pub fn float_order(a: f64, b: f64) -> std::cmp::Ordering {
    a.partial_cmp(&b).unwrap_or_else(|| a.total_cmp(&b))
}

// ───────────────────────────── the site ─────────────────────────────

#[derive(Clone, Debug)]
pub struct Hub {
    pub id: u8,
    pub name: String,
    /// Local metres: x east, y north, z above the sea.
    pub x: f64,
    pub y: f64,
    pub z: f64,
    pub pads: u8,
}

#[derive(Clone, Debug)]
pub struct SectorInfo {
    pub id: u8,
    pub cells: Vec<usize>,
    pub centroid: (f64, f64),
    pub weight: f64,
}

/// The patrol area as a grid of cells. Row 0 is the south edge, column 0 the west edge.
#[derive(Clone, Debug)]
pub struct Site {
    pub rows: usize,
    pub cols: usize,
    pub cell_m: f64,
    /// Sector id of each cell (1..).
    pub sectors: Vec<u8>,
    /// Survey priority of each cell, 0..1.
    pub weights: Vec<f32>,
    /// Ground height of each cell, metres above the sea.
    pub heights: Vec<f32>,
    pub hubs: Vec<Hub>,
    pub sector_info: Vec<SectorInfo>,
}

impl Site {
    pub fn new(
        rows: usize,
        cols: usize,
        cell_m: f64,
        sectors: Vec<u8>,
        weights: Vec<f32>,
        heights: Vec<f32>,
        hubs: Vec<Hub>,
    ) -> Site {
        assert_eq!(sectors.len(), rows * cols);
        assert_eq!(weights.len(), rows * cols);
        assert_eq!(heights.len(), rows * cols);
        let mut by: BTreeMap<u8, SectorInfo> = BTreeMap::new();
        for i in 0..rows * cols {
            let s = sectors[i];
            let e = by.entry(s).or_insert(SectorInfo {
                id: s,
                cells: vec![],
                centroid: (0.0, 0.0),
                weight: 0.0,
            });
            let w = weights[i] as f64;
            let (x, y) = (
                (i % cols) as f64 * cell_m + cell_m / 2.0,
                (i / cols) as f64 * cell_m + cell_m / 2.0,
            );
            e.cells.push(i);
            e.centroid.0 += x * w;
            e.centroid.1 += y * w;
            e.weight += w;
        }
        let sector_info = by
            .into_values()
            .map(|mut s| {
                let w = s.weight.max(1e-9);
                s.centroid = (s.centroid.0 / w, s.centroid.1 / w);
                s
            })
            .collect();
        Site {
            rows,
            cols,
            cell_m,
            sectors,
            weights,
            heights,
            hubs,
            sector_info,
        }
    }

    pub fn n(&self) -> usize {
        self.rows * self.cols
    }

    pub fn cell_of(&self, x: f64, y: f64) -> usize {
        let c = ((x / self.cell_m).floor() as isize).clamp(0, self.cols as isize - 1) as usize;
        let r = ((y / self.cell_m).floor() as isize).clamp(0, self.rows as isize - 1) as usize;
        r * self.cols + c
    }

    pub fn center(&self, i: usize) -> (f64, f64) {
        (
            (i % self.cols) as f64 * self.cell_m + self.cell_m / 2.0,
            (i / self.cols) as f64 * self.cell_m + self.cell_m / 2.0,
        )
    }

    pub fn ground(&self, x: f64, y: f64) -> f64 {
        self.heights[self.cell_of(x, y)] as f64
    }

    pub fn hub(&self, id: u8) -> &Hub {
        self.hubs.iter().find(|h| h.id == id).expect("hub id")
    }

    pub fn sector(&self, id: u8) -> &SectorInfo {
        self.sector_info
            .iter()
            .find(|s| s.id == id)
            .expect("sector id")
    }

    /// The age below which 95 % of a sector's priority lies, for the worst sector; `seen` holds when
    /// each cell was last seen. The twin measures it on the ground truth, a brain on its belief.
    /// Ages are measured over a rolling [`HEALTH_WINDOW_S`] window (see [`Site::worst_sector_p95_age_within`]).
    pub fn worst_sector_p95_age(&self, now: f64, seen: &[f32]) -> f64 {
        self.worst_sector_p95_age_within(now, seen, HEALTH_WINDOW_S)
    }

    /// [`Site::worst_sector_p95_age`] over a rolling window of `window_s` seconds: a cell not seen
    /// within the window counts as exactly `window_s` old, however long ago (or never) it was seen.
    /// Without the cap a brain that has been up for hours reports ages that grow with its uptime,
    /// where the twin, which flies a 30-minute run, cannot exceed 30 minutes: the same brain would go
    /// red on the real number for no reason of its own.
    pub fn worst_sector_p95_age_within(&self, now: f64, seen: &[f32], window_s: f64) -> f64 {
        let mut p95 = 0.0f64;
        for s in &self.sector_info {
            let mut v: Vec<(f64, f64)> = s
                .cells
                .iter()
                .map(|&i| ((now - seen[i] as f64).min(window_s), self.weights[i] as f64))
                .collect();
            v.sort_by(|a, b| float_order(a.0, b.0).then(float_order(a.1, b.1)));
            let mut cum = 0.0;
            for (age, w) in v {
                cum += w;
                if cum >= 0.95 * s.weight {
                    p95 = p95.max(age);
                    break;
                }
            }
        }
        p95
    }

    /// Calls `f` for every cell whose centre lies within `radius` of (x, y). A point that is not a finite
    /// number sees no cell; one far outside the site (or a huge radius) is handled without overflow.
    pub fn for_disc(&self, x: f64, y: f64, radius: f64, mut f: impl FnMut(usize)) {
        if !(x.is_finite() && y.is_finite()) {
            return;
        }
        // Float-to-int casts saturate, so a coordinate or radius far out of range turns into isize::MAX or MIN;
        // the sums saturate with it instead of overflowing (a panic in a debug build, a wrapped range in release).
        let k = ((radius / self.cell_m).ceil() as isize).saturating_add(1);
        let c0 = (x / self.cell_m).floor() as isize;
        let r0 = (y / self.cell_m).floor() as isize;
        for r in r0.saturating_sub(k).max(0)..=r0.saturating_add(k).min(self.rows as isize - 1) {
            for c in c0.saturating_sub(k).max(0)..=c0.saturating_add(k).min(self.cols as isize - 1)
            {
                let i = r as usize * self.cols + c as usize;
                let (cx, cy) = self.center(i);
                if (cx - x).powi(2) + (cy - y).powi(2) <= radius * radius {
                    f(i);
                }
            }
        }
    }
}

// ───────────────────────────── parameters ─────────────────────────────

/// How an autopilot lands from a height: fast down to `alt1`, slowing in a straight line of speed over height to
/// `slow` at `alt2`, then at `slow`, and a settle time before it calls itself landed. The PX4 backend reads these
/// from PX4 (`MPC_Z_VEL_MAX_DN`, `MPC_LAND_ALT1`, `MPC_LAND_ALT2`, `MPC_LAND_SPEED`, `LNDMC_TRIG_TIME`); the default
/// is PX4's documented default. The kinematic body lands at `Params::descend_ms` and has no profile.
#[derive(Clone, Copy, Debug, PartialEq, Serialize)]
pub struct LandProfile {
    pub fast_ms: f64,
    pub alt1: f64,
    pub alt2: f64,
    pub slow_ms: f64,
    pub settle_s: f64,
}

impl Default for LandProfile {
    fn default() -> Self {
        LandProfile {
            fast_ms: 1.5,
            alt1: 10.0,
            alt2: 5.0,
            slow_ms: 0.7,
            settle_s: 1.0,
        }
    }
}

impl LandProfile {
    /// Seconds from `h` metres above the pad to landed (speed is linear in height between `alt1` and `alt2`, so the
    /// time over that stretch is dh / (v1 - v0) * ln(v1 / v0)).
    pub fn time(&self, h: f64) -> f64 {
        let (fast, slow) = (
            self.fast_ms.max(0.05),
            self.slow_ms.clamp(0.05, self.fast_ms.max(0.05)),
        );
        let (a1, a2) = (self.alt1.max(self.alt2), self.alt2.max(0.0));
        let h = h.max(0.0);
        let top = (h - a1).max(0.0) / fast;
        let band = (h.min(a1) - a2).max(0.0);
        // speed at the top of the part of the band that is flown: linear between slow at a2 and fast at a1
        let v_top = if a1 > a2 {
            slow + (fast - slow) * (h.min(a1) - a2).max(0.0) / (a1 - a2)
        } else {
            slow
        };
        let mid = if band > 0.0 && (v_top - slow).abs() > 1e-9 {
            band / (v_top - slow) * (v_top / slow).ln()
        } else {
            band / slow
        };
        top + mid + h.min(a2) / slow + self.settle_s
    }
}

#[derive(Clone, Debug, Serialize)]
pub struct Params {
    /// Airspeed, m/s.
    pub speed: f64,
    /// Flight time of a full battery, s.
    pub batt_s: f64,
    /// Charge that must remain at touchdown, fraction.
    pub reserve: f64,
    /// Cruise height above the ground, m.
    pub agl: f64,
    /// Width of the camera footprint on the ground, m.
    pub swath: f64,
    pub climb_ms: f64,
    pub descend_ms: f64,
    /// Extra flight seconds charged per metre climbed.
    pub climb_cost_s_per_m: f64,
    /// A peer not heard for this long is forgotten; its sector and pad are free again.
    pub peer_timeout: f64,
    pub pub_period: f64,
    /// A bid becomes ownership after this long without a better bid.
    pub settle_s: f64,
    /// Wanted gap between two drones leaving for the hub.
    pub stagger_s: f64,
    /// Horizontal distance that counts as "arrived".
    pub arrive_m: f64,
    /// Seconds added to every return estimate (final approach, tag search).
    pub land_margin_s: f64,
    /// The patrol's promise: every sector is seen at least this often, seconds.
    pub fresh_t: f64,
    /// The charge a pad tops the battery up to (fraction). 1.0 = a full charge, the default. Below 1.0 is a declared
    /// DEMO profile (a quick top-up, so a sortie is short while every bound stays a share of the same battery).
    pub charge_to: f64,
    /// The landing of the autopilot the brain flies, when it has one (PX4: read at connect). None: the vehicle
    /// descends at `descend_ms`.
    pub landing: Option<LandProfile>,
}

impl Params {
    /// Seconds to land from `h` metres above the pad: the autopilot's profile when known, else `h / descend_ms`.
    pub fn land_time(&self, h: f64) -> f64 {
        match &self.landing {
            Some(l) => l.time(h),
            None => h / self.descend_ms,
        }
    }
}

impl Default for Params {
    fn default() -> Self {
        Params {
            speed: 10.0,
            batt_s: 1080.0,
            reserve: 0.20,
            agl: 60.0,
            swath: 150.0,
            climb_ms: 3.0,
            descend_ms: 2.0,
            climb_cost_s_per_m: 0.6,
            peer_timeout: 5.0,
            pub_period: 0.5,
            settle_s: 2.0,
            stagger_s: 120.0,
            arrive_m: 12.0,
            land_margin_s: 10.0,
            fresh_t: 600.0,
            charge_to: 1.0,
            landing: None,
        }
    }
}

/// Ground speed along `dir` (unit vector) for a drone that crabs into the wind to hold its track.
pub fn ground_speed(airspeed: f64, dir: [f64; 2], wind: [f64; 2]) -> f64 {
    let along = wind[0] * dir[0] + wind[1] * dir[1];
    let (px, py) = (wind[0] - along * dir[0], wind[1] - along * dir[1]);
    let perp2 = px * px + py * py;
    let a = if perp2 < airspeed * airspeed {
        (airspeed * airspeed - perp2).sqrt()
    } else {
        0.0
    };
    (along + a).max(0.5)
}

/// Seconds to fly a straight leg in the given wind.
pub fn fly_time(airspeed: f64, from: (f64, f64), to: (f64, f64), wind: [f64; 2]) -> f64 {
    let (dx, dy) = (to.0 - from.0, to.1 - from.1);
    let d = (dx * dx + dy * dy).sqrt();
    if d < 1e-6 {
        return 0.0;
    }
    d / ground_speed(airspeed, [dx / d, dy / d], wind)
}

// ───────────────────────────── the point-mass drone ─────────────────────────────

/// Share of the battery used by `dt` seconds of flight that climbed `climbed_m` metres.
pub fn energy_used(p: &Params, dt: f64, climbed_m: f64) -> f64 {
    dt / p.batt_s + climbed_m.max(0.0) * p.climb_cost_s_per_m / p.batt_s
}

/// Radius of the circle flown over an alarm, m.
pub const INSPECT_RADIUS_M: f64 = 40.0;

/// The next point while circling over an alarm at `centre`: a little ahead on the circle.
pub fn circle_goto(centre: (f64, f64), x: f64, y: f64, agl: f64) -> Command {
    let a = (y - centre.1).atan2(x - centre.0) + 0.6;
    Command::Goto {
        x: centre.0 + INSPECT_RADIUS_M * a.cos(),
        y: centre.1 + INSPECT_RADIUS_M * a.sin(),
        agl,
    }
}

/// The drone as a point mass: straight legs at a fixed airspeed, the wind only changes the ground
/// speed, the battery drains with time in the air and with climbing. This is the one motion and
/// energy model: the twin moves its drones with it, the brain's kinematic backend moves its own.
#[derive(Clone, Copy, Debug, PartialEq, Serialize, Deserialize)]
pub struct Body {
    pub x: f64,
    pub y: f64,
    pub z: f64,
    /// 0..1
    pub battery: f64,
    /// The hub whose pad the drone stands on.
    pub landed: Option<u8>,
    /// Seconds on the pad since touchdown.
    pub charge_t: f64,
}

/// What one step of a [`Body`] did besides moving it.
#[derive(Clone, Copy, Debug, Default, PartialEq)]
pub struct Moved {
    /// It left a pad (the start of a sortie).
    pub took_off: bool,
    /// It touched down on a pad of this hub.
    pub touched_down: Option<u8>,
    /// The charge on the pad finished.
    pub charged: bool,
}

impl Body {
    /// Standing on a pad of `hub` with a full battery, `charge_t` seconds after touchdown.
    pub fn on_pad(hub: &Hub, charge_t: f64) -> Body {
        Body {
            x: hub.x,
            y: hub.y,
            z: hub.z,
            battery: 1.0,
            landed: Some(hub.id),
            charge_t,
        }
    }

    /// One step of `dt` seconds under `cmd` in `wind` (the air's velocity, m/s). On a pad the
    /// battery is full again `charge_s` seconds after touchdown (f64::INFINITY: only [`Body::charge_full`]).
    pub fn step(
        &mut self,
        site: &Site,
        p: &Params,
        cmd: &Command,
        wind: [f64; 2],
        dt: f64,
        charge_s: f64,
    ) -> Moved {
        let mut m = Moved::default();
        let drain = energy_used(p, dt, 0.0);
        match *cmd {
            Command::Idle => {
                if self.landed.is_some() {
                    m.charged = self.charge_tick_to(dt, charge_s, p.charge_to);
                } else {
                    self.battery -= drain;
                }
            }
            Command::Takeoff { agl } => {
                if self.landed.is_some() {
                    m.took_off = true;
                }
                self.landed = None;
                let top = site.ground(self.x, self.y) + agl;
                self.z = (self.z + p.climb_ms * dt).min(top);
                // Known gap, kept on purpose (the energy rule is frozen): a take-off's climb costs its time only, while a
                // Goto and the way-home forecast (`return_cost`) charge `climb_cost_s_per_m` per metre climbed.
                // At 0.6 s/m and 60 m that is about 36 s of battery per sortie that this body does not use.
                self.battery -= drain;
            }
            Command::Goto { x, y, agl } => {
                self.landed = None;
                let (dx, dy) = (x - self.x, y - self.y);
                let dist = (dx * dx + dy * dy).sqrt();
                if dist > 1e-6 {
                    let dir = [dx / dist, dy / dist];
                    let v = ground_speed(p.speed, dir, wind);
                    let go = (v * dt).min(dist);
                    self.x += dir[0] * go;
                    self.y += dir[1] * go;
                }
                // Follow the terrain at the asked height; climbing costs extra.
                let want = site.ground(self.x, self.y) + agl;
                let dz = (want - self.z).clamp(-p.descend_ms * dt, p.climb_ms * dt);
                self.z += dz;
                self.battery -= energy_used(p, dt, dz);
            }
            Command::Land { hub } => {
                let h = site.hub(hub);
                let (dx, dy) = (h.x - self.x, h.y - self.y);
                let dist = (dx * dx + dy * dy).sqrt();
                if dist > 1e-6 {
                    let dir = [dx / dist, dy / dist];
                    let go = (ground_speed(p.speed, dir, wind) * dt).min(dist);
                    self.x += dir[0] * go;
                    self.y += dir[1] * go;
                }
                self.battery -= drain;
                self.z = (self.z - p.descend_ms * dt).max(h.z);
                if self.z <= h.z + 1e-9 && self.landed.is_none() {
                    self.landed = Some(hub);
                    self.charge_t = 0.0;
                    m.touched_down = Some(hub);
                }
            }
            Command::LandHere => {
                if self.landed.is_none() {
                    self.battery -= drain;
                    // A pad under the drone is a landing on it; anything else is the ground.
                    let pad = site
                        .hubs
                        .iter()
                        .find(|h| dist((h.x, h.y), (self.x, self.y)) <= p.arrive_m);
                    let floor = pad.map_or(site.ground(self.x, self.y), |h| h.z);
                    self.z = (self.z - p.descend_ms * dt).max(floor);
                    if let (Some(h), true) = (pad, self.z <= floor + 1e-9) {
                        self.landed = Some(h.id);
                        self.charge_t = 0.0;
                        m.touched_down = Some(h.id);
                    }
                }
            }
        }
        m
    }

    /// `dt` more seconds on the pad, ending the charge at `to` (a fraction; 1.0 is full); true when that finished the charge.
    pub fn charge_tick_to(&mut self, dt: f64, charge_s: f64, to: f64) -> bool {
        self.charge_t += dt;
        if self.charge_t >= charge_s && self.battery < to {
            self.battery = to;
            return true;
        }
        false
    }

    /// The hub says the charge is done (the hub, not the drone, runs the timer).
    pub fn charge_full(&mut self) -> bool {
        if self.landed.is_some() && self.battery < 1.0 {
            self.battery = 1.0;
            return true;
        }
        false
    }
}

// ───────────────────────────── versions of the logic ─────────────────────────────

#[derive(Clone, Copy, Debug, PartialEq, Eq, Serialize, Deserialize)]
pub enum Logic {
    /// Fly the sector in parallel strips, over and over.
    V1Lawnmower,
    /// Fly to wherever "age × priority" has piled up most, own sector first.
    V2StaleGreedy,
    /// V2 with a deliberate defect: the return estimate ignores the wind.
    V3Bad,
    /// V4's defect: the way-home forecast leaves the descent out (it counts the flight home and the margin, not the landing).
    V4BadLanding,
}

impl Logic {
    pub fn as_str(&self) -> &'static str {
        match self {
            Logic::V1Lawnmower => "v1-lawnmower",
            Logic::V2StaleGreedy => "v2-stale-greedy",
            Logic::V3Bad => "v3-bad",
            Logic::V4BadLanding => "v4-bad-landing",
        }
    }

    pub fn parse(s: &str) -> Option<Logic> {
        match s {
            "v1" | "v1-lawnmower" => Some(Logic::V1Lawnmower),
            "v2" | "v2-stale-greedy" => Some(Logic::V2StaleGreedy),
            "v3" | "v3-bad" => Some(Logic::V3Bad),
            "v4" | "v4-bad-landing" => Some(Logic::V4BadLanding),
            _ => None,
        }
    }

    fn greedy(&self) -> bool {
        !matches!(self, Logic::V1Lawnmower)
    }
}

// ───────────────────────────── wire protocol ─────────────────────────────

#[derive(Clone, Copy, Debug, PartialEq, Eq, Serialize, Deserialize)]
pub enum Phase {
    Charging,
    Takeoff,
    Transit,
    Patrol,
    Handover,
    Return,
    Land,
    /// A person flies the drone (the autopilot left the brain's mode). No sector, no plan; the pad
    /// stays reserved. Only the real brain enters it ([`Brain::take_manual`]); the twin never does.
    Manual,
}

impl Phase {
    pub fn as_str(&self) -> &'static str {
        match self {
            Phase::Charging => "charging",
            Phase::Takeoff => "takeoff",
            Phase::Transit => "transit",
            Phase::Patrol => "patrol",
            Phase::Handover => "handover",
            Phase::Return => "return",
            Phase::Land => "land",
            Phase::Manual => "manual",
        }
    }
}

/// A bid for a sector, or its ownership once the bid has settled. `cost` and `battery` are frozen
/// when the bid is made, so every drone ranks the same bids the same way.
#[derive(Clone, Copy, Debug, PartialEq, Serialize, Deserialize)]
pub struct SectorClaim {
    pub sector: u8,
    pub owned: bool,
    pub since: f64,
    /// Seconds of flight to the sector when the bid was made.
    pub cost: f64,
    pub battery: f64,
}

/// A reservation of a pad in a hub, held from take-off to the next take-off.
/// The older reservation stands; `battery` (frozen at reservation) breaks a tie, lower first.
#[derive(Clone, Copy, Debug, PartialEq, Serialize, Deserialize)]
pub struct PadClaim {
    pub hub: u8,
    pub landed: bool,
    pub since: f64,
    pub battery: f64,
}

/// The whole state a drone gossips, twice a second. State-based: losing one message loses nothing.
#[derive(Clone, Debug, PartialEq, Serialize, Deserialize)]
pub struct FleetMsg {
    pub proto: u16,
    /// Version of the patrol logic that produced this message.
    pub brain: String,
    pub from: u8,
    pub seq: u32,
    pub t: f64,
    pub phase: Phase,
    pub pos: [f64; 3],
    pub battery: f64,
    /// The camera is looking at the ground from patrol height.
    pub surveying: bool,
    pub sector: Option<SectorClaim>,
    pub pad: Option<PadClaim>,
    /// When this drone must leave for the hub to land with the reserve intact.
    pub leave_by: Option<f64>,
}

// ───────────────────────────── the brain's inputs and outputs ─────────────────────────────

#[derive(Clone, Copy, Debug)]
pub struct OwnState {
    pub pos: [f64; 3],
    /// 0..1
    pub battery: f64,
    /// The hub the drone stands in, if it is on a pad.
    pub landed: Option<u8>,
    /// Estimated mean wind: the vector the air moves along, m/s.
    pub wind: [f64; 2],
}

#[derive(Clone, Copy, Debug, PartialEq, Serialize)]
pub enum Command {
    /// On a pad: stay and charge. In the air: hold position.
    Idle,
    Takeoff {
        agl: f64,
    },
    Goto {
        x: f64,
        y: f64,
        agl: f64,
    },
    Land {
        hub: u8,
    },
    /// Descend where the drone is (an operator's `land-here`, never the patrol brain's own choice): on a pad if one is under it,
    /// else on the ground, where the body stays.
    LandHere,
}

/// The brain's forecast of the way home, frozen at the moment it decided to leave for the hub.
/// The twin holds it against the charge the way home really took (`return_cost_error`).
#[derive(Clone, Copy, Debug, PartialEq, Serialize)]
pub struct ReturnForecast {
    /// When the decision was made.
    pub t: f64,
    /// The charge at that moment.
    pub battery: f64,
    /// Predicted charge for the flight to the pad and the landing, fraction of the battery —
    /// the same number the energy rule leaves on (`return_cost`, margin included).
    pub cost: f64,
    /// The hub the forecast was made for.
    pub hub: u8,
}

#[derive(Clone, Debug, Default, Serialize)]
pub struct BrainStats {
    /// Messages dropped because their `proto` is not ours.
    pub proto_mismatch: u32,
    /// Times this drone gave a sector up to a better claim.
    pub yields: u32,
    /// Times it changed hub because a drone with less charge took the pad.
    pub pad_switches: u32,
    pub handovers: u32,
}

struct Peer {
    msg: FleetMsg,
    heard_at: f64,
}

pub struct Brain {
    pub id: u8,
    pub logic: Logic,
    site: Arc<Site>,
    p: Params,
    phase: Phase,
    peers: BTreeMap<u8, Peer>,
    /// What this drone believes: when each cell was last seen by anyone it heard of.
    belief: Vec<f32>,
    claim: Option<SectorClaim>,
    pad: Option<PadClaim>,
    target: Option<(f64, f64)>,
    route: Vec<(f64, f64)>,
    route_sector: u8,
    route_i: usize,
    handover_at: f64,
    now: f64,
    /// The wind smoothed over `WIND_TAU_S`: a return is planned on the mean wind, not on one gust.
    wind: Option<[f64; 2]>,
    last_pub: f64,
    seq: u32,
    dirty: bool,
    leave_by: Option<f64>,
    forecast: Option<ReturnForecast>,
    /// Stand-down: go home, land and stay on the pad until it is cleared ([`Brain::set_standby`]).
    standby: bool,
    pub stats: BrainStats,
}

impl Brain {
    /// `initial_age` is how old the brain assumes every cell is at t = 0.
    pub fn new(id: u8, logic: Logic, site: Arc<Site>, params: Params, initial_age: f64) -> Brain {
        let n = site.n();
        Brain {
            id,
            logic,
            site,
            p: params,
            phase: Phase::Charging,
            peers: BTreeMap::new(),
            belief: vec![-(initial_age as f32); n],
            claim: None,
            pad: None,
            target: None,
            route: vec![],
            route_sector: 0,
            route_i: 0,
            handover_at: 0.0,
            now: 0.0,
            wind: None,
            last_pub: f64::NEG_INFINITY,
            seq: 0,
            dirty: true,
            leave_by: None,
            forecast: None,
            standby: false,
            stats: BrainStats::default(),
        }
    }

    /// The parameters the brain plans with now.
    pub fn params(&self) -> &Params {
        &self.p
    }

    /// Replaces the parameters the brain plans with (an operator's live change). Everything that reads them
    /// (the height of the next command, the energy rule, the gap between take-offs) reads the new values from the next step.
    pub fn set_params(&mut self, p: Params) {
        self.p = p;
        self.dirty = true;
    }

    /// The forecast of the latest way home (kept after landing until the next decision to leave).
    pub fn return_forecast(&self) -> Option<ReturnForecast> {
        self.forecast
    }

    pub fn phase(&self) -> Phase {
        self.phase
    }
    pub fn claim(&self) -> Option<SectorClaim> {
        self.claim
    }
    pub fn pad(&self) -> Option<PadClaim> {
        self.pad
    }
    pub fn peers_known(&self) -> usize {
        self.peers.len()
    }
    /// When this brain believes each cell was last seen (sim seconds).
    pub fn belief(&self) -> &[f32] {
        &self.belief
    }

    /// A person took the drone over. The brain stops planning: it gives its sector up at once, so
    /// a peer can bid for it; it keeps its pad, since the drone still has to land somewhere; it
    /// drops the forecast of a way home it no longer flies. It keeps gossiping, as [`Phase::Manual`].
    pub fn take_manual(&mut self) {
        if self.phase == Phase::Manual {
            return;
        }
        self.phase = Phase::Manual;
        self.claim = None;
        self.leave_by = None;
        self.target = None;
        self.forecast = None;
        self.dirty = true;
    }

    /// Stand down (true): finish nothing new. On a pad the drone stays there and charges; in the air it leaves its
    /// sector at once and flies home the way it does when its energy is spent (so the way home is forecast and reported
    /// as for any sortie). False: the drone flies again as before. The flag is the caller's to keep across a restart.
    pub fn set_standby(&mut self, on: bool) {
        if self.standby != on {
            self.standby = on;
            self.dirty = true;
        }
    }

    pub fn standby(&self) -> bool {
        self.standby
    }

    /// The person gave the drone back: on a pad it charges; in the air it bids for a sector again,
    /// or leaves for the hub at once if the energy rule says so.
    pub fn release_manual(&mut self, own: &OwnState) {
        if self.phase != Phase::Manual {
            return;
        }
        self.phase = if own.landed.is_some() {
            Phase::Charging
        } else {
            Phase::Transit
        };
        self.dirty = true;
    }

    /// One decision step. Returns the command for the autopilot and the messages to gossip.
    pub fn step(
        &mut self,
        now: f64,
        own: &OwnState,
        inbox: &[FleetMsg],
    ) -> (Command, Vec<FleetMsg>) {
        let k = ((now - self.now) / WIND_TAU_S).clamp(0.0, 1.0);
        self.wind = Some(match self.wind {
            Some(w) => [
                w[0] + k * (own.wind[0] - w[0]),
                w[1] + k * (own.wind[1] - w[1]),
            ],
            None => own.wind,
        });
        self.now = now;
        self.ingest(now, inbox);
        self.stamp_belief(now, own);

        let before = (self.phase, self.claim, self.pad);
        let cmd = match self.phase {
            Phase::Charging => self.on_charging(own),
            Phase::Takeoff => self.on_takeoff(now, own),
            Phase::Transit => self.on_transit(now, own),
            Phase::Patrol => self.on_patrol(now, own),
            Phase::Handover => self.on_handover(now, own),
            Phase::Return => self.on_return(own),
            Phase::Land => self.on_land(own),
            // The autopilot does what the person says; the brain only keeps gossiping.
            Phase::Manual => Command::Idle,
        };
        if before != (self.phase, self.claim, self.pad) {
            self.dirty = true;
        }

        let mut out = vec![];
        if self.dirty || now - self.last_pub >= self.p.pub_period - 1e-9 {
            self.seq += 1;
            self.last_pub = now;
            self.dirty = false;
            out.push(FleetMsg {
                proto: PROTO,
                brain: self.logic.as_str().to_string(),
                from: self.id,
                seq: self.seq,
                t: now,
                phase: self.phase,
                pos: own.pos,
                battery: own.battery,
                surveying: self.surveying(own),
                sector: self.claim,
                pad: self.pad,
                leave_by: self.leave_by,
            });
        }
        (cmd, out)
    }

    // ── gossip in ──

    fn ingest(&mut self, now: f64, inbox: &[FleetMsg]) {
        for m in inbox {
            if m.proto != PROTO {
                self.stats.proto_mismatch += 1;
                continue;
            }
            if m.from == self.id {
                continue;
            }
            let newer = self.peers.get(&m.from).is_none_or(|p| m.seq > p.msg.seq);
            if newer {
                self.peers.insert(
                    m.from,
                    Peer {
                        msg: m.clone(),
                        heard_at: now,
                    },
                );
            }
        }
        let timeout = self.p.peer_timeout;
        self.peers.retain(|_, p| now - p.heard_at <= timeout);
    }

    fn surveying(&self, own: &OwnState) -> bool {
        own.landed.is_none()
            && own.pos[2] - self.site.ground(own.pos[0], own.pos[1]) >= 0.5 * self.p.agl
    }

    fn stamp_belief(&mut self, now: f64, own: &OwnState) {
        let r = self.p.swath / 2.0;
        let site = self.site.clone();
        if self.surveying(own) {
            let belief = &mut self.belief;
            site.for_disc(own.pos[0], own.pos[1], r, |i| {
                belief[i] = belief[i].max(now as f32)
            });
        }
        for p in self.peers.values() {
            if p.msg.surveying {
                let t = p.msg.t as f32;
                let belief = &mut self.belief;
                site.for_disc(p.msg.pos[0], p.msg.pos[1], r, |i| {
                    belief[i] = belief[i].max(t)
                });
            }
        }
    }

    // ── the state machine ──

    fn on_charging(&mut self, own: &OwnState) -> Command {
        self.claim = None;
        self.leave_by = None;
        match own.landed {
            Some(hub) => {
                // Standing on a pad is the oldest claim there is; keep its age across the charge.
                let since = self
                    .pad
                    .filter(|c| c.hub == hub)
                    .map_or(self.now, |c| c.since);
                self.pad = Some(PadClaim {
                    hub,
                    landed: true,
                    since,
                    battery: own.battery,
                });
                if own.battery >= self.p.charge_to - 0.001 && !self.standby {
                    self.phase = Phase::Takeoff;
                }
                Command::Idle
            }
            // Not on a pad after all (never happens in the twin): go and find one.
            None => {
                self.phase = Phase::Handover;
                Command::Idle
            }
        }
    }

    fn on_takeoff(&mut self, now: f64, own: &OwnState) -> Command {
        if self.standby {
            // Stand-down during take-off: still on the pad, stay; already off it, go home.
            if own.landed.is_some() {
                self.phase = Phase::Charging;
                return Command::Idle;
            }
            return self.begin_handover(now, own);
        }
        let agl_now = own.pos[2] - self.site.ground(own.pos[0], own.pos[1]);
        if own.landed.is_none() && agl_now > 5.0 {
            // Off the pad, but it stays reserved: the energy rule counts on a pad to come back to.
            self.pad = self.pad.map(|c| PadClaim { landed: false, ..c });
        }
        if own.landed.is_none() && agl_now >= self.p.agl - 2.0 {
            self.phase = Phase::Transit;
        }
        Command::Takeoff { agl: self.p.agl }
    }

    fn on_transit(&mut self, now: f64, own: &OwnState) -> Command {
        if self.standby || self.must_leave(now, own) {
            return self.begin_handover(now, own);
        }
        self.maintain_claim(now, own);
        let pos = (own.pos[0], own.pos[1]);
        match self.claim {
            Some(c) if c.owned => {
                let entry = self.entry_point(now, own, c.sector);
                if dist(pos, entry) <= self.p.arrive_m.max(self.p.swath / 4.0) {
                    self.phase = Phase::Patrol;
                }
                Command::Goto {
                    x: entry.0,
                    y: entry.1,
                    agl: self.p.agl,
                }
            }
            // Still bidding: start flying towards the sector, the bid settles on the way.
            Some(c) => {
                let cen = self.site.sector(c.sector).centroid;
                Command::Goto {
                    x: cen.0,
                    y: cen.1,
                    agl: self.p.agl,
                }
            }
            // Every sector is taken. The greedy logic helps wherever it is stalest; the lawnmower waits.
            None => {
                if self.logic.greedy() {
                    let t = self.greedy_target(now, own, None);
                    Command::Goto {
                        x: t.0,
                        y: t.1,
                        agl: self.p.agl,
                    }
                } else {
                    Command::Idle
                }
            }
        }
    }

    fn on_patrol(&mut self, now: f64, own: &OwnState) -> Command {
        if self.standby || self.must_leave(now, own) {
            return self.begin_handover(now, own);
        }
        self.maintain_claim(now, own);
        let Some(c) = self.claim.filter(|c| c.owned) else {
            self.phase = Phase::Transit;
            self.target = None;
            return Command::Idle;
        };
        let pos = (own.pos[0], own.pos[1]);
        let t = if self.logic.greedy() {
            let arrived = self.target.is_none_or(|t| dist(pos, t) <= self.p.arrive_m);
            if arrived {
                self.target = Some(self.greedy_target(now, own, Some(c.sector)));
            }
            self.target.unwrap()
        } else {
            self.ensure_route(c.sector);
            if dist(pos, self.route[self.route_i]) <= self.p.arrive_m {
                self.route_i = (self.route_i + 1) % self.route.len();
            }
            self.route[self.route_i]
        };
        Command::Goto {
            x: t.0,
            y: t.1,
            agl: self.p.agl,
        }
    }

    fn begin_handover(&mut self, now: f64, own: &OwnState) -> Command {
        self.claim = None; // the sector is free for whoever takes off next
        self.target = None;
        self.stats.handovers += 1;
        let hub = self.reserved_hub(own);
        self.forecast = Some(ReturnForecast {
            t: now,
            battery: own.battery,
            cost: self.return_cost(own, hub),
            hub,
        });
        self.handover_at = now;
        self.phase = Phase::Handover;
        self.go_to_hub(hub)
    }

    fn on_handover(&mut self, now: f64, own: &OwnState) -> Command {
        let hub = self.keep_or_switch_pad(own);
        if now - self.handover_at >= self.p.settle_s {
            self.phase = Phase::Return;
        }
        self.go_to_hub(hub)
    }

    fn on_return(&mut self, own: &OwnState) -> Command {
        let hub = self.keep_or_switch_pad(own);
        let h = self.site.hub(hub);
        if dist((own.pos[0], own.pos[1]), (h.x, h.y)) <= self.p.arrive_m {
            self.phase = Phase::Land;
            return Command::Land { hub };
        }
        self.go_to_hub(hub)
    }

    fn on_land(&mut self, own: &OwnState) -> Command {
        let hub = self.reserved_hub(own);
        if own.landed.is_some() {
            self.phase = Phase::Charging;
            return Command::Idle;
        }
        Command::Land { hub }
    }

    fn go_to_hub(&self, hub: u8) -> Command {
        let h = self.site.hub(hub);
        Command::Goto {
            x: h.x,
            y: h.y,
            agl: self.p.agl,
        }
    }

    // ── energy: when to leave ──

    /// The wind this version of the logic believes in. V3's defect lives here.
    fn wind_for_cost(&self, own: &OwnState) -> [f64; 2] {
        if self.logic == Logic::V3Bad {
            [0.0, 0.0]
        } else {
            self.wind.unwrap_or(own.wind)
        }
    }

    /// The landing profile of the autopilot (None: the vehicle's descent is `descend_ms`); the forecast of the way home reads it.
    pub fn set_landing(&mut self, l: Option<LandProfile>) {
        self.p.landing = l;
    }

    /// Fraction of the battery needed to reach the hub and land.
    pub fn return_cost(&self, own: &OwnState, hub: u8) -> f64 {
        let h = self.site.hub(hub);
        let fly = fly_time(
            self.p.speed,
            (own.pos[0], own.pos[1]),
            (h.x, h.y),
            self.wind_for_cost(own),
        );
        let climb = (h.z + self.p.agl - own.pos[2]).max(0.0) * self.p.climb_cost_s_per_m;
        let land = if self.logic == Logic::V4BadLanding {
            0.0
        } else {
            self.p.land_time(self.p.agl)
        };
        (fly + climb + land + self.p.land_margin_s) / self.p.batt_s
    }

    /// True when it is this drone's turn to leave for the hub.
    ///
    /// Every on-duty drone gossips the moment it *must* leave. Scheduling backwards from the last
    /// one keeps the departures at least `stagger_s` apart, so the drones never all charge at once.
    fn must_leave(&mut self, now: f64, own: &OwnState) -> bool {
        self.improve_pad(own);
        let hub = self.keep_or_switch_pad(own);
        let need = self.return_cost(own, hub) + self.p.reserve;
        let mine = now + (own.battery - need) * self.p.batt_s;
        self.leave_by = Some(mine);

        let mut order: Vec<(f64, u8)> = vec![(mine, self.id)];
        for p in self.peers.values() {
            if matches!(p.msg.phase, Phase::Transit | Phase::Patrol) {
                if let Some(t) = p.msg.leave_by {
                    order.push((t, p.msg.from));
                }
            }
        }
        order.sort_by(|a, b| float_order(a.0, b.0).then(a.1.cmp(&b.1)));
        let mut leave = f64::INFINITY;
        for &(t, id) in order.iter().rev() {
            leave = t.min(leave - self.p.stagger_s);
            if id == self.id {
                break;
            }
        }
        now >= leave
    }

    // ── the pad auction: a reservation held for the whole flight; the older one stands ──

    /// Older reservation first, then less charge, then lower id.
    fn pad_key(c: &PadClaim, id: u8) -> (i64, i64, u8) {
        (
            (c.since * 1000.0).round() as i64,
            (c.battery * 1000.0).round() as i64,
            id,
        )
    }

    /// Pads of `hub` held by peers: by all of them, or only by those whose claim beats `mine`.
    fn pad_load(&self, hub: u8, mine: Option<&PadClaim>) -> usize {
        self.peers
            .values()
            .filter(|p| match p.msg.pad {
                Some(c) => {
                    c.hub == hub
                        && (c.landed
                            || mine.is_none_or(|m| {
                                Self::pad_key(&c, p.msg.from) < Self::pad_key(m, self.id)
                            }))
                }
                None => false,
            })
            .count()
    }

    /// The cheapest hub with a pad nobody holds; the cheapest of all if every pad is held.
    fn pick_hub(&self, own: &OwnState) -> u8 {
        let mut free: Option<(f64, u8)> = None;
        let mut any: Option<(f64, u8)> = None;
        for h in &self.site.hubs {
            let cost = (self.return_cost(own, h.id), h.id);
            if any.is_none_or(|n| cost < n) {
                any = Some(cost);
            }
            if self.pad_load(h.id, None) < h.pads as usize && free.is_none_or(|b| cost < b) {
                free = Some(cost);
            }
        }
        free.or(any).expect("site has hubs").1
    }

    fn reserve(&mut self, own: &OwnState, hub: u8) {
        self.pad = Some(PadClaim {
            hub,
            landed: false,
            since: self.now,
            battery: own.battery,
        });
    }

    /// The hub this drone holds a pad at, reserving one if it holds none.
    fn reserved_hub(&mut self, own: &OwnState) -> u8 {
        if self.pad.is_none() {
            let hub = self.pick_hub(own);
            self.reserve(own, hub);
        }
        self.pad.unwrap().hub
    }

    /// On duty only: move the reservation to a clearly cheaper hub if a pad there is free.
    fn improve_pad(&mut self, own: &OwnState) {
        let mine = self.reserved_hub(own);
        let best = self.pick_hub(own);
        let free = self.pad_load(best, None) < self.site.hub(best).pads as usize;
        if best != mine
            && free
            && self.return_cost(own, best) + PAD_MOVE_GAIN < self.return_cost(own, mine)
        {
            self.reserve(own, best);
            self.stats.pad_switches += 1;
        }
    }

    /// Gives way if older reservations fill the hub (two drones reserved the last pad at once).
    fn keep_or_switch_pad(&mut self, own: &OwnState) -> u8 {
        let hub = self.reserved_hub(own);
        let mine = self.pad.unwrap();
        if self.pad_load(hub, Some(&mine)) >= self.site.hub(hub).pads as usize {
            let other = self.pick_hub(own);
            if other != hub {
                self.reserve(own, other);
                self.stats.pad_switches += 1;
                return other;
            }
        }
        hub
    }

    // ── the sector auction: nearer first, then more charge, then lower id ──

    fn bid_key(c: &SectorClaim, id: u8) -> (i64, i64, u8) {
        (
            (c.cost * 10.0).round() as i64,
            -((c.battery * 100.0).round() as i64),
            id,
        )
    }

    /// Does claim `a` (by drone `a_id`) beat claim `b`? Ownership beats a bid; the older ownership
    /// beats the newer; between bids the cheaper flight, then the fuller battery, then the lower id.
    pub fn beats(a: &SectorClaim, a_id: u8, b: &SectorClaim, b_id: u8) -> bool {
        if a.owned != b.owned {
            return a.owned;
        }
        if a.owned {
            (a.since, a_id) < (b.since, b_id)
        } else {
            Self::bid_key(a, a_id) < Self::bid_key(b, b_id)
        }
    }

    fn beaten(&self, mine: &SectorClaim) -> bool {
        self.peers.values().any(|p| match &p.msg.sector {
            Some(c) => c.sector == mine.sector && Self::beats(c, p.msg.from, mine, self.id),
            None => false,
        })
    }

    fn sector_claimed_by_peer(&self, sector: u8) -> bool {
        self.peers
            .values()
            .any(|p| p.msg.sector.is_some_and(|c| c.sector == sector))
    }

    fn mean_age(&self, now: f64, sector: u8) -> f64 {
        let s = self.site.sector(sector);
        let mut a = 0.0;
        for &i in &s.cells {
            a += (now - self.belief[i] as f64) * self.site.weights[i] as f64;
        }
        a / s.weight.max(1e-9)
    }

    fn maintain_claim(&mut self, now: f64, own: &OwnState) {
        if let Some(mine) = self.claim {
            if self.beaten(&mine) {
                self.claim = None;
                self.target = None;
                self.stats.yields += 1;
            } else if !mine.owned && now - mine.since >= self.p.settle_s {
                self.claim = Some(SectorClaim {
                    owned: true,
                    ..mine
                });
            }
        }
        if self.claim.is_some() {
            return;
        }
        // Bid for the sector I like most among the unclaimed ones.
        let pos = (own.pos[0], own.pos[1]);
        let wind = self.wind_for_cost(own);
        let mut best: Option<(f64, SectorClaim)> = None;
        for s in &self.site.sector_info {
            let cost = fly_time(self.p.speed, pos, s.centroid, wind);
            // The incumbent stands: a sector somebody already claims is not bid for. (Re-bidding with
            // a fresh, cheaper cost against a frozen older bid would make two drones flip-flop.)
            // Two bids made before either heard the other are settled by `beats`.
            if self.sector_claimed_by_peer(s.id) {
                continue;
            }
            let bid = SectorClaim {
                sector: s.id,
                owned: false,
                since: now,
                cost,
                battery: own.battery,
            };
            // Prefer a near sector, and a stale one: a minute of mean age is worth 30 s of flight.
            let pref = cost - 0.5 * self.mean_age(now, s.id);
            if best.as_ref().is_none_or(|b| pref < b.0) {
                best = Some((pref, bid));
            }
        }
        self.claim = best.map(|b| b.1);
    }

    // ── where to fly inside the sector ──

    fn entry_point(&mut self, now: f64, own: &OwnState, sector: u8) -> (f64, f64) {
        if self.logic.greedy() {
            if self.target.is_none() {
                self.target = Some(self.greedy_target(now, own, Some(sector)));
            }
            self.target.unwrap()
        } else {
            self.ensure_route(sector);
            self.route[self.route_i]
        }
    }

    /// V1: parallel east–west strips one footprint apart, entered from the nearer end.
    fn ensure_route(&mut self, sector: u8) {
        if self.route_sector == sector && !self.route.is_empty() {
            return;
        }
        let site = &self.site;
        let strip_cells = ((self.p.swath * 0.9 / site.cell_m).floor() as usize).max(1);
        let cells = &site.sector(sector).cells;
        let (rmin, rmax) = cells.iter().fold((usize::MAX, 0), |(a, b), &i| {
            (a.min(i / site.cols), b.max(i / site.cols))
        });
        let mut route = vec![];
        let mut r0 = rmin;
        let mut flip = false;
        while r0 <= rmax {
            let r1 = (r0 + strip_cells - 1).min(rmax);
            let (mut cmin, mut cmax) = (usize::MAX, 0usize);
            for &i in cells {
                let (r, c) = (i / site.cols, i % site.cols);
                if r >= r0 && r <= r1 {
                    cmin = cmin.min(c);
                    cmax = cmax.max(c);
                }
            }
            if cmin != usize::MAX {
                let y = ((r0 + r1) as f64 / 2.0 + 0.5) * site.cell_m;
                let half = self.p.swath / 2.0;
                let (xa, xb) = (
                    (cmin as f64) * site.cell_m,
                    (cmax as f64 + 1.0) * site.cell_m,
                );
                // Stop half a footprint short of the strip's ends: the camera reaches the rest.
                let (xa, xb) = if xb - xa > 2.0 * half {
                    (xa + half * 0.8, xb - half * 0.8)
                } else {
                    ((xa + xb) / 2.0, (xa + xb) / 2.0)
                };
                if flip {
                    route.push((xb, y));
                    route.push((xa, y));
                } else {
                    route.push((xa, y));
                    route.push((xb, y));
                }
                flip = !flip;
            }
            r0 += strip_cells;
        }
        self.route = route;
        self.route_sector = sector;
        self.route_i = 0;
    }

    /// V2: the point where one footprint collects the most "age × priority" per second of flight.
    /// Own sector counts in full; a sector nobody claims counts too, so a neighbour's absence is covered.
    fn greedy_target(&self, now: f64, own: &OwnState, own_sector: Option<u8>) -> (f64, f64) {
        let site = &self.site;
        let pos = (own.pos[0], own.pos[1]);
        let r = self.p.swath / 2.0;
        let mut factor = [0.0f64; 256];
        for s in &site.sector_info {
            factor[s.id as usize] = if Some(s.id) == own_sector {
                1.0
            } else if !self.sector_claimed_by_peer(s.id) {
                if own_sector.is_some() {
                    0.6
                } else {
                    1.0
                }
            } else {
                0.0
            };
        }
        let mut best = (f64::NEG_INFINITY, pos);
        let mut r_i = 0;
        while r_i < site.rows {
            let mut c_i = 0;
            while c_i < site.cols {
                let i = r_i * site.cols + c_i;
                if factor[site.sectors[i] as usize] > 0.0 {
                    let (cx, cy) = site.center(i);
                    let mut gain = 0.0;
                    site.for_disc(cx, cy, r, |j| {
                        let f = factor[site.sectors[j] as usize];
                        let age = (now - self.belief[j] as f64).max(0.0);
                        // A cell close to breaking the promise counts for more, quadratically:
                        // otherwise the edges, where half the footprint is wasted, are never worth a visit.
                        let urgency = 1.0 + (age / self.p.fresh_t).powi(2);
                        gain += f * age * urgency * site.weights[j] as f64;
                    });
                    // 20 s of "overhead" per hop keeps the drone from zig-zagging between far corners.
                    let score = gain / (dist(pos, (cx, cy)) / self.p.speed + 20.0);
                    if score > best.0 {
                        best = (score, (cx, cy));
                    }
                }
                c_i += 2;
            }
            r_i += 2;
        }
        best.1
    }
}

fn dist(a: (f64, f64), b: (f64, f64)) -> f64 {
    ((a.0 - b.0).powi(2) + (a.1 - b.1).powi(2)).sqrt()
}

// ───────────────────────────── tests ─────────────────────────────

/// The window the freshness number of the health report is measured over, seconds: the length of
/// the twin's run, so a brain's number and the twin's mean the same thing.
pub const HEALTH_WINDOW_S: f64 = 1800.0;

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn sector_age_is_measured_over_a_rolling_window_not_the_whole_uptime() {
        let site = tiny_site();
        let never = vec![0.0f32; 64];
        // Two hours up and nothing ever seen: the age is the window, not 7200 s.
        assert_eq!(site.worst_sector_p95_age(7200.0, &never), HEALTH_WINDOW_S);
        // Inside the window nothing changes: 15 minutes up, never seen = 900 s.
        assert_eq!(site.worst_sector_p95_age(900.0, &never), 900.0);
        // Everything seen a minute ago is 60 s old at any uptime.
        let fresh = vec![7140.0f32; 64];
        assert_eq!(site.worst_sector_p95_age(7200.0, &fresh), 60.0);
        // The window is a parameter, for anyone who wants another one.
        assert_eq!(
            site.worst_sector_p95_age_within(7200.0, &never, 600.0),
            600.0
        );
    }

    #[test]
    fn floats_sort_as_before_and_a_nan_neither_panics_nor_reorders_the_numbers() {
        use std::cmp::Ordering::{Equal, Less};
        assert_eq!(float_order(1.0, 2.0), Less);
        assert_eq!(float_order(2.0, 2.0), Equal);
        assert_eq!(
            float_order(-0.0, 0.0),
            Equal,
            "as partial_cmp: the zeros stay in their order"
        );
        let mut v = [3.0, f64::NAN, 1.0, 2.0];
        v.sort_by(|a, b| float_order(*a, *b));
        assert_eq!(
            v.iter()
                .filter(|x| x.is_finite())
                .copied()
                .collect::<Vec<_>>(),
            vec![1.0, 2.0, 3.0]
        );
    }

    /// A position far outside the site, or one that is not a number, or a huge radius, must not overflow the cell
    /// range (a panic in a debug build); and an ordinary disc still holds exactly the cells whose centre is inside it.
    #[test]
    fn a_disc_far_outside_the_site_or_not_a_number_touches_nothing_and_does_not_overflow() {
        let site = tiny_site();
        let count = |x: f64, y: f64, r: f64| {
            let mut n = 0;
            site.for_disc(x, y, r, |_| n += 1);
            n
        };
        for far in [
            1e300,
            -1e300,
            1e19,
            -1e19,
            f64::MAX,
            f64::MIN,
            f64::INFINITY,
            f64::NEG_INFINITY,
            f64::NAN,
        ] {
            assert_eq!(count(far, 100.0, 40.0), 0, "x = {far}");
            assert_eq!(count(100.0, far, 40.0), 0, "y = {far}");
        }
        assert_eq!(count(100.0, 100.0, f64::NAN), 0);
        assert_eq!(count(100.0, 100.0, -5.0), 0);
        assert_eq!(
            count(100.0, 100.0, 1e300),
            64,
            "a radius that covers the site holds every cell"
        );
        assert_eq!(count(100.0, 100.0, f64::INFINITY), 64);
        // The ordinary case, against a brute-force count over every cell.
        for (x, y, r) in [
            (100.0, 100.0, 40.0),
            (0.0, 0.0, 50.0),
            (239.0, 17.0, 95.0),
            (-20.0, 130.0, 60.0),
        ] {
            let brute = (0..64).filter(|&i| {
                let (cx, cy) = site.center(i);
                (cx - x).powi(2) + (cy - y).powi(2) <= r * r
            });
            assert_eq!(count(x, y, r), brute.count(), "({x}, {y}) r {r}");
        }
    }

    /// A drone whose own battery reads NaN (a broken sensor) flies on with others in the air: the departure order, which
    /// sorts every drone's leave-by time, must not panic on it.
    #[test]
    fn a_nan_battery_does_not_panic_the_departure_order() {
        let site = tiny_site();
        let mut brains = vec![
            Brain::new(
                1,
                Logic::V2StaleGreedy,
                site.clone(),
                Params::default(),
                0.0,
            ),
            Brain::new(2, Logic::V2StaleGreedy, site, Params::default(), 0.0),
        ];
        for b in &mut brains {
            b.phase = Phase::Transit;
        }
        let states = [own(100.0, 100.0, f64::NAN), own(100.0, 100.0, 0.9)];
        let mut mail: Vec<FleetMsg> = vec![];
        for k in 0..400 {
            let now = k as f64 * 0.1;
            let mut next = vec![];
            for (b, s) in brains.iter_mut().zip(&states) {
                next.extend(b.step(now, s, &mail).1);
            }
            mail = next;
        }
    }

    fn tiny_site() -> Arc<Site> {
        // 8 × 8 cells of 30 m, two sectors (west / east), one hub with two pads on each side.
        let (rows, cols) = (8, 8);
        let sectors = (0..rows * cols)
            .map(|i| if i % cols < 4 { 1 } else { 2 })
            .collect();
        let hubs = vec![
            Hub {
                id: 0,
                name: "west".into(),
                x: 15.0,
                y: 15.0,
                z: 0.0,
                pads: 2,
            },
            Hub {
                id: 1,
                name: "east".into(),
                x: 225.0,
                y: 225.0,
                z: 0.0,
                pads: 2,
            },
        ];
        Arc::new(Site::new(
            rows,
            cols,
            30.0,
            sectors,
            vec![1.0; rows * cols],
            vec![0.0; rows * cols],
            hubs,
        ))
    }

    fn own(x: f64, y: f64, battery: f64) -> OwnState {
        OwnState {
            pos: [x, y, 60.0],
            battery,
            landed: None,
            wind: [0.0, 0.0],
        }
    }

    #[test]
    fn headwind_slows_and_tailwind_speeds() {
        assert!((ground_speed(10.0, [1.0, 0.0], [-6.0, 0.0]) - 4.0).abs() < 1e-9);
        assert!((ground_speed(10.0, [1.0, 0.0], [6.0, 0.0]) - 16.0).abs() < 1e-9);
        assert!((ground_speed(10.0, [1.0, 0.0], [0.0, 6.0]) - 8.0).abs() < 1e-9);
    }

    #[test]
    fn ownership_beats_bid_and_older_ownership_beats_newer() {
        let bid = SectorClaim {
            sector: 1,
            owned: false,
            since: 0.0,
            cost: 1.0,
            battery: 1.0,
        };
        let old = SectorClaim {
            sector: 1,
            owned: true,
            since: 5.0,
            cost: 99.0,
            battery: 0.1,
        };
        let new = SectorClaim {
            sector: 1,
            owned: true,
            since: 9.0,
            cost: 1.0,
            battery: 1.0,
        };
        assert!(Brain::beats(&old, 4, &bid, 1));
        assert!(!Brain::beats(&bid, 1, &old, 4));
        assert!(Brain::beats(&old, 4, &new, 1));
        // Equal bids: the lower id wins, and exactly one of the two wins.
        assert!(Brain::beats(&bid, 1, &bid, 2) && !Brain::beats(&bid, 2, &bid, 1));
    }

    #[test]
    fn message_round_trips_through_json_with_proto_and_brain() {
        let site = tiny_site();
        let mut b = Brain::new(1, Logic::V2StaleGreedy, site, Params::default(), 0.0);
        let (_, out) = b.step(0.0, &own(10.0, 10.0, 0.9), &[]);
        let json = serde_json::to_string(&out[0]).unwrap();
        assert!(json.contains("\"proto\":1") && json.contains("\"brain\":\"v2-stale-greedy\""));
        let back: FleetMsg = serde_json::from_str(&json).unwrap();
        assert_eq!(back, out[0]);
    }

    #[test]
    fn a_message_of_another_protocol_is_ignored_and_counted() {
        let site = tiny_site();
        let mut a = Brain::new(1, Logic::V1Lawnmower, site.clone(), Params::default(), 0.0);
        let mut b = Brain::new(2, Logic::V1Lawnmower, site, Params::default(), 0.0);
        let (_, mut out) = b.step(0.0, &own(200.0, 200.0, 0.9), &[]);
        out[0].proto = PROTO + 1;
        a.step(0.1, &own(10.0, 10.0, 0.9), &out);
        assert_eq!(a.stats.proto_mismatch, 1);
        assert_eq!(a.peers_known(), 0);
    }

    /// Two brains in the air, perfect link: each ends up owning a different sector.
    #[test]
    fn two_drones_split_two_sectors() {
        let site = tiny_site();
        let mut brains = vec![
            Brain::new(1, Logic::V1Lawnmower, site.clone(), Params::default(), 0.0),
            Brain::new(2, Logic::V1Lawnmower, site, Params::default(), 0.0),
        ];
        for b in &mut brains {
            b.phase = Phase::Transit;
        }
        // Both start at the same spot, so both first bid for the same sector.
        let state = own(100.0, 100.0, 0.9);
        let mut mail: Vec<FleetMsg> = vec![];
        for k in 0..100 {
            let now = k as f64 * 0.1;
            let mut next = vec![];
            for b in &mut brains {
                let (_, out) = b.step(now, &state, &mail);
                next.extend(out);
            }
            mail = next;
        }
        let (a, b) = (brains[0].claim().unwrap(), brains[1].claim().unwrap());
        assert!(a.owned && b.owned);
        assert_ne!(a.sector, b.sector);
    }

    /// A drone that falls silent loses its sector to the one without a sector after `peer_timeout`.
    #[test]
    fn a_silent_peer_loses_its_sector() {
        let site = tiny_site();
        let p = Params::default();
        let mut a = Brain::new(1, Logic::V1Lawnmower, site.clone(), p.clone(), 0.0);
        let mut b = Brain::new(2, Logic::V1Lawnmower, site.clone(), p.clone(), 0.0);
        let mut c = Brain::new(3, Logic::V1Lawnmower, site, p.clone(), 0.0);
        for x in [&mut a, &mut b, &mut c] {
            x.phase = Phase::Transit;
        }
        let state = own(100.0, 100.0, 0.9);
        let mut mail: Vec<FleetMsg> = vec![];
        let mut now = 0.0;
        for _ in 0..100 {
            now += 0.1;
            let mut next = vec![];
            for x in [&mut a, &mut b, &mut c] {
                next.extend(x.step(now, &state, &mail).1);
            }
            mail = next;
        }
        // Two sectors, three drones: exactly one is left without.
        let owned: Vec<bool> = [&a, &b, &c]
            .iter()
            .map(|x| x.claim().is_some_and(|c| c.owned))
            .collect();
        assert_eq!(owned.iter().filter(|o| **o).count(), 2);
        let (loser, mut alive): (&mut Brain, Vec<&mut Brain>) = if !owned[0] {
            (&mut a, vec![&mut b, &mut c])
        } else if !owned[1] {
            (&mut b, vec![&mut a, &mut c])
        } else {
            (&mut c, vec![&mut a, &mut b])
        };
        // Silence the first owner; the loser must take its sector within timeout + settle.
        let silent = alive.remove(0);
        let lost_sector = silent.claim().unwrap().sector;
        let mut mail: Vec<FleetMsg> = vec![];
        for _ in 0..((p.peer_timeout + p.settle_s + 2.0) / 0.1) as usize {
            now += 0.1;
            let mut next = vec![];
            next.extend(loser.step(now, &state, &mail).1);
            next.extend(alive[0].step(now, &state, &mail).1);
            mail = next;
        }
        let c = loser.claim().expect("the free sector is taken");
        assert!(c.owned);
        assert_eq!(c.sector, lost_sector);
    }

    #[test]
    fn the_landing_profile_gives_the_time_of_px4s_descent_and_the_forecast_uses_it() {
        let l = LandProfile::default();
        // 75 m: 65 m at 1.5 m/s, 5 m slowing from 1.5 to 0.7 m/s, 5 m at 0.7 m/s, and the settle second.
        let want = 65.0 / 1.5 + 5.0 / 0.8 * (1.5f64 / 0.7).ln() + 5.0 / 0.7 + 1.0;
        assert!(
            (l.time(75.0) - want).abs() < 1e-9,
            "{} vs {want}",
            l.time(75.0)
        );
        assert!(l.time(75.0) > 55.0 && l.time(75.0) < 57.0);
        // below the slow band it is the slow speed; from the ground it is the settle time alone
        assert!((l.time(3.0) - (3.0 / 0.7 + 1.0)).abs() < 1e-9);
        assert_eq!(l.time(0.0), 1.0);
        // inside the band: more height never takes less time
        let mut last = 0.0;
        for h in 0..120 {
            let t = l.time(h as f64);
            assert!(t >= last, "h {h}: {t} < {last}");
            last = t;
        }
        // the way-home forecast: without a profile the descent is agl / descend_ms (37.5 s at 75 m), with PX4's it is longer
        let site = tiny_site();
        let p = Params {
            agl: 75.0,
            ..Params::default()
        };
        let mut b = Brain::new(1, Logic::V2StaleGreedy, site, p.clone(), 0.0);
        let state = OwnState {
            pos: [15.0, 15.0, 75.0],
            battery: 0.5,
            landed: None,
            wind: [0.0, 0.0],
        };
        let before = b.return_cost(&state, 0);
        b.set_landing(Some(l));
        let after = b.return_cost(&state, 0);
        let extra = (after - before) * p.batt_s;
        assert!(
            (extra - (l.time(75.0) - 75.0 / p.descend_ms)).abs() < 1e-9,
            "the forecast moved by {extra} s"
        );
        assert!(extra > 15.0, "{extra}");
    }

    #[test]
    fn v4_leaves_the_descent_out_of_the_forecast_and_v3_differs_from_v2_only_in_a_wind() {
        let site = tiny_site();
        let p = Params {
            agl: 75.0,
            landing: Some(LandProfile::default()),
            ..Params::default()
        };
        let mk = |l| Brain::new(1, l, site.clone(), p.clone(), 0.0);
        let calm = OwnState {
            pos: [215.0, 15.0, 75.0],
            battery: 0.5,
            landed: None,
            wind: [0.0, 0.0],
        };
        let (v2, v3, v4) = (
            mk(Logic::V2StaleGreedy).return_cost(&calm, 0),
            mk(Logic::V3Bad).return_cost(&calm, 0),
            mk(Logic::V4BadLanding).return_cost(&calm, 0),
        );
        assert_eq!(
            v2, v3,
            "with no wind v3 forecasts as v2 does: a windless flight cannot show its defect"
        );
        assert!(
            ((v2 - v4) * p.batt_s - LandProfile::default().time(75.0)).abs() < 1e-9,
            "v4 is short by the whole landing"
        );
    }

    #[test]
    fn v3_underestimates_a_headwind_return_and_v2_does_not() {
        let site = tiny_site();
        let p = Params::default();
        let v2 = Brain::new(1, Logic::V2StaleGreedy, site.clone(), p.clone(), 0.0);
        let v3 = Brain::new(2, Logic::V3Bad, site, p, 0.0);
        // East of the west hub, wind blowing east: the way back is a 6 m/s headwind.
        let state = OwnState {
            pos: [215.0, 15.0, 60.0],
            battery: 0.5,
            landed: None,
            wind: [6.0, 0.0],
        };
        let (c2, c3) = (v2.return_cost(&state, 0), v3.return_cost(&state, 0));
        assert!(c2 > c3 * 1.3, "v2 {c2} v3 {c3}");
    }

    #[test]
    fn the_return_forecast_is_frozen_at_the_decision_to_leave() {
        let mut b = Brain::new(1, Logic::V3Bad, tiny_site(), Params::default(), 0.0);
        b.phase = Phase::Patrol;
        assert_eq!(b.return_forecast(), None, "no way home decided yet");
        // Low on charge far from the west hub, a headwind on the way back: time to go home.
        let low = OwnState {
            pos: [215.0, 15.0, 60.0],
            battery: 0.25,
            landed: None,
            wind: [6.0, 0.0],
        };
        b.step(10.0, &low, &[]);
        assert_eq!(b.phase, Phase::Handover);
        let f = b
            .return_forecast()
            .expect("the forecast is taken when the brain decides to leave");
        assert_eq!((f.t, f.battery), (10.0, 0.25));
        assert!(
            (f.cost - b.return_cost(&low, f.hub)).abs() < 1e-12,
            "the forecast is the brain's own price of the way home"
        );
        // Flying on does not move it: the twin measures the fact against this one number.
        let later = OwnState {
            pos: [150.0, 15.0, 60.0],
            battery: 0.21,
            ..low
        };
        b.step(12.0, &later, &[]);
        assert_eq!(b.return_forecast(), Some(f));
    }

    // ── the point-mass body (the twin's motion, shared with the brain's kinematic backend) ──

    #[test]
    fn a_body_takes_off_flies_in_the_wind_lands_and_charges() {
        let site = tiny_site();
        let p = Params::default();
        let mut b = Body::on_pad(site.hub(0), 90.0);
        assert_eq!((b.landed, b.battery), (Some(0), 1.0));
        let m = b.step(
            &site,
            &p,
            &Command::Takeoff { agl: 60.0 },
            [0.0, 0.0],
            1.0,
            90.0,
        );
        assert!(m.took_off && b.landed.is_none());
        assert!((b.z - p.climb_ms).abs() < 1e-9, "climbs at climb_ms");
        // 1 s against a 4 m/s headwind covers 6 m instead of 10.
        let x0 = b.x;
        b.step(
            &site,
            &p,
            &Command::Goto {
                x: 200.0,
                y: b.y,
                agl: 3.0,
            },
            [-4.0, 0.0],
            1.0,
            90.0,
        );
        assert!((b.x - x0 - 6.0).abs() < 1e-9, "{}", b.x - x0);
        let used = 1.0 - b.battery;
        assert!(
            (used - 2.0 / p.batt_s).abs() < 1e-12,
            "two seconds in the air (a take-off's climb costs its time only): {used}"
        );
        // Back over the west hub and down: touchdown starts the charge timer.
        let mut t = 0;
        let touched = loop {
            let m = b.step(&site, &p, &Command::Land { hub: 0 }, [0.0, 0.0], 0.1, 90.0);
            t += 1;
            if let Some(h) = m.touched_down {
                break h;
            }
            assert!(t < 1000, "never touched down");
        };
        assert_eq!((touched, b.landed, b.charge_t), (0, Some(0), 0.0));
        let low = b.battery;
        assert!(
            !b.step(&site, &p, &Command::Idle, [0.0, 0.0], 89.0, 90.0)
                .charged
        );
        assert_eq!(b.battery, low, "no charge before charge_s");
        assert!(
            b.step(&site, &p, &Command::Idle, [0.0, 0.0], 1.0, 90.0)
                .charged
        );
        assert_eq!(b.battery, 1.0);
        // With the hub's timer (charge_s = ∞) only the hub's word fills it.
        b.battery = 0.5;
        b.charge_t = 0.0;
        assert!(
            !b.step(&site, &p, &Command::Idle, [0.0, 0.0], 1000.0, f64::INFINITY)
                .charged
        );
        assert!(b.charge_full() && b.battery == 1.0);
        assert!(!b.charge_full(), "already full");
    }

    #[test]
    fn energy_is_time_plus_climb_and_the_circle_point_stays_on_the_circle() {
        let p = Params::default();
        assert!((energy_used(&p, p.batt_s, 0.0) - 1.0).abs() < 1e-12);
        assert!(
            (energy_used(&p, 0.0, 10.0) - 10.0 * p.climb_cost_s_per_m / p.batt_s).abs() < 1e-12
        );
        assert_eq!(energy_used(&p, 0.0, -10.0), 0.0, "descending is free");
        let Command::Goto { x, y, agl } = circle_goto((100.0, 100.0), 140.0, 100.0, 60.0) else {
            panic!()
        };
        assert!(
            (((x - 100.0).powi(2) + (y - 100.0).powi(2)).sqrt() - INSPECT_RADIUS_M).abs() < 1e-9
                && y > 100.0
                && agl == 60.0
        );
    }

    // ── a person flies the drone ──

    #[test]
    fn a_person_taking_over_frees_the_sector_and_handing_back_rejoins() {
        let site = tiny_site();
        let mut a = Brain::new(
            1,
            Logic::V2StaleGreedy,
            site.clone(),
            Params::default(),
            0.0,
        );
        a.phase = Phase::Transit;
        let state = own(100.0, 100.0, 0.9);
        let mut now = 0.0;
        for _ in 0..50 {
            now += 0.1;
            a.step(now, &state, &[]);
        }
        assert!(
            a.claim().is_some_and(|c| c.owned),
            "owns a sector before the person comes"
        );
        a.take_manual();
        assert_eq!(a.phase(), Phase::Manual);
        assert!(a.claim().is_none() && a.return_forecast().is_none());
        // It keeps gossiping, with no claim, and only watches.
        now += 0.1;
        let (cmd, out) = a.step(now, &state, &[]);
        assert_eq!(cmd, Command::Idle);
        assert!(
            out.iter()
                .all(|m| m.phase == Phase::Manual && m.sector.is_none()),
            "{out:?}"
        );
        // A peer hears that and takes the sector.
        let mut b = Brain::new(
            2,
            Logic::V2StaleGreedy,
            site.clone(),
            Params::default(),
            0.0,
        );
        b.phase = Phase::Transit;
        let mut mail = out;
        for _ in 0..50 {
            now += 0.1;
            let mut next = a.step(now, &state, &mail).1;
            next.extend(b.step(now, &state, &mail).1);
            mail = next;
        }
        assert!(b.claim().is_some_and(|c| c.owned));
        assert!(a.claim().is_none(), "a person's drone claims nothing");
        // Handed back in the air: it bids again (for the sector left free).
        a.release_manual(&state);
        assert_eq!(a.phase(), Phase::Transit);
        for _ in 0..50 {
            now += 0.1;
            let mut next = a.step(now, &state, &mail).1;
            next.extend(b.step(now, &state, &mail).1);
            mail = next;
        }
        let (ca, cb) = (a.claim().unwrap(), b.claim().unwrap());
        assert!(ca.owned && cb.owned && ca.sector != cb.sector);
        // Handed back on a pad: it charges.
        let mut c = Brain::new(3, Logic::V2StaleGreedy, site, Params::default(), 0.0);
        c.take_manual();
        c.release_manual(&OwnState {
            landed: Some(0),
            ..state
        });
        assert_eq!(c.phase(), Phase::Charging);
    }

    #[test]
    fn standby_sends_a_drone_home_and_keeps_it_on_the_pad_until_cleared() {
        let site = tiny_site();
        let mut a = Brain::new(
            1,
            Logic::V2StaleGreedy,
            site.clone(),
            Params::default(),
            0.0,
        );
        a.phase = Phase::Transit;
        let air = own(100.0, 100.0, 0.9);
        let mut now = 0.0;
        for _ in 0..50 {
            now += 0.1;
            a.step(now, &air, &[]);
        }
        assert!(a.claim().is_some_and(|c| c.owned) && a.phase() != Phase::Handover);
        // Stand down in the air: the sector is given up and the way home is forecast like any other.
        a.set_standby(true);
        now += 0.1;
        a.step(now, &air, &[]);
        assert_eq!(a.phase(), Phase::Handover);
        assert!(a.claim().is_none() && a.return_forecast().is_some());
        // Down on a pad it charges and does NOT take off, however full the battery is.
        let pad = OwnState {
            pos: [15.0, 15.0, 0.0],
            battery: 1.0,
            landed: Some(0),
            wind: [0.0, 0.0],
        };
        a.phase = Phase::Land;
        for _ in 0..50 {
            now += 0.1;
            let (cmd, _) = a.step(now, &pad, &[]);
            assert_eq!(cmd, Command::Idle);
        }
        assert_eq!(a.phase(), Phase::Charging);
        // Cleared: it takes off.
        a.set_standby(false);
        now += 0.1;
        a.step(now, &pad, &[]);
        assert_eq!(a.phase(), Phase::Takeoff);
        // A stand-down in the take-off phase while still on the pad goes back to charging.
        a.set_standby(true);
        now += 0.1;
        a.step(now, &pad, &[]);
        assert_eq!(a.phase(), Phase::Charging);
    }

    #[test]
    fn a_stand_down_during_take_off_ends_on_the_pad_in_charging_whatever_the_height() {
        for z in [0.5_f64, 3.0, 20.0, 55.0] {
            let site = tiny_site();
            let mut a = Brain::new(
                1,
                Logic::V2StaleGreedy,
                site.clone(),
                Params::default(),
                0.0,
            );
            let pad = OwnState {
                pos: [15.0, 15.0, 0.0],
                battery: 1.0,
                landed: Some(0),
                wind: [0.0, 0.0],
            };
            let mut now = 0.0;
            for _ in 0..5 {
                now += 0.1;
                a.step(now, &pad, &[]);
            }
            assert_eq!(a.phase(), Phase::Takeoff, "z {z}");
            // Climbing, just off the pad: PX4 says it is in the air.
            let up = OwnState {
                pos: [15.0, 15.0, z],
                battery: 1.0,
                landed: None,
                wind: [0.0, 0.0],
            };
            a.step(now + 0.1, &up, &[]);
            a.set_standby(true);
            let mut cmds = vec![];
            for _ in 0..80 {
                now += 0.1;
                cmds.push(a.step(now, &up, &[]).0);
            }
            assert!(matches!(a.phase(), Phase::Land), "z {z}: {:?}", a.phase());
            assert!(
                matches!(cmds.last(), Some(Command::Land { .. })),
                "z {z}: {:?}",
                cmds.last()
            );
            // It touches down: Charging, no take-off while the stand-down lasts.
            for _ in 0..200 {
                now += 0.1;
                a.step(now, &pad, &[]);
            }
            assert_eq!(a.phase(), Phase::Charging, "z {z}");
            a.set_standby(false);
            now += 0.1;
            a.step(now, &pad, &[]);
            assert_eq!(a.phase(), Phase::Takeoff, "z {z}: resume flies again");
        }
    }

    #[test]
    fn a_pad_charges_up_to_charge_to_and_the_drone_leaves_then() {
        let site = tiny_site();
        let p = Params {
            charge_to: 0.5,
            ..Params::default()
        };
        let mut b = Body::on_pad(site.hub(0), 0.0);
        b.battery = 0.2;
        assert!(
            !b.step(&site, &p, &Command::Idle, [0.0, 0.0], 29.0, 30.0)
                .charged
        );
        assert!(
            b.step(&site, &p, &Command::Idle, [0.0, 0.0], 2.0, 30.0)
                .charged
        );
        assert_eq!(b.battery, 0.5, "topped up to charge_to, not to full");
        let mut brain = Brain::new(1, Logic::V2StaleGreedy, site, p, 0.0);
        let pad = OwnState {
            pos: [15.0, 15.0, 0.0],
            battery: 0.5,
            landed: Some(0),
            wind: [0.0, 0.0],
        };
        brain.step(1.0, &pad, &[]);
        assert_eq!(
            brain.phase(),
            Phase::Takeoff,
            "charge_to reached: off it goes"
        );
    }
}
