//! The `px4` backend: drives PX4 (SITL, or a flight controller) in offboard mode over MAVLink.
//!
//! Flown on PX4 SITL only (v1.17, x500 in Gazebo Harmonic over the bc world, 2026-11-20): three drones with a brain each,
//! one 15-minute run, and the first rollouts of real brains (docs/brain.md, «The px4 backend»; docs/rii.md, «On the box»).
//! Not flown: a flight controller, a person's real stick input, weather and wind (the SITL has none), more than three
//! drones, runs longer than 15 minutes. The unit tests (`tests.rs`) fly nothing: they use synthetic MAVLink frames, a
//! scripted PX4 and a fake PX4 on a UDP socket.
//!
//! The link: PX4's *onboard* MAVLink instance, one per PX4 instance N
//! (`mavlink start -x -u 14580+N -r 4000000 -f -m onboard -o 14540+N`): PX4 sends to UDP
//! 14540+N, the brain listens there (`udpin:127.0.0.1:14540+N`; every interface only with `--px4-open`), pins itself
//! to the first autopilot it hears and answers to that address only ([`udp_link`]). Why this link: it is the one PX4
//! opens for an offboard computer (MAVSDK and MAVROS
//! use it), at a high rate and with the onboard message set; the GCS link (18570+N) stays free
//! for the person with QGroundControl, so a takeover never competes with the brain for a link;
//! and it needs nothing else on the box (no XRCE-DDS agent, no ROS 2), where memory is tight.
//!
//! What the brain does with it:
//! - sends HEARTBEAT at 1 Hz (an onboard controller), asks for the streams it needs
//!   (SET_MESSAGE_INTERVAL) and for GPS_GLOBAL_ORIGIN (REQUEST_MESSAGE): PX4's local frame is
//!   relative to that origin, which is how its NED metres become site metres (baylib's projections, [`geo`]);
//! - streams SET_POSITION_TARGET_LOCAL_NED every decision step (position + velocity feed-forward
//!   for a leg, position for a hover), switches to OFFBOARD (DO_SET_MODE) after ten setpoints and
//!   arms; lands with NAV_LAND over the pad;
//! - keeps every setpoint at least `min_agl` (30 m) above the highest cell of the site's height
//!   raster under the leg (3×3 cells around every sample), whatever the brain asks for;
//! - reads LOCAL_POSITION_NED, GLOBAL_POSITION_INT, BATTERY_STATUS, EXTENDED_SYS_STATE, HEARTBEAT;
//! - a person takes over by switching the mode (POSCTL, ALTCTL, MANUAL… or anything the brain did
//!   not set while it flew): the brain stops sending setpoints, says so to its peers and gives its
//!   sector up. It flies again when the person hands back: Hold (AUTO_LOITER) after flying by hand,
//!   or landed and disarmed.

pub mod geo;

use crate::vehicle::{start_hub, Applied, Control, Vehicle, VehicleState};
use anyhow::{Context, Result};
use geo::Bay;
use mavlink::dialects::common::*;
use mavlink::{MavConnection, MavHeader};
use patrol_core::{energy_used, Body, Command, LandProfile, Params, Site};
use std::net::UdpSocket;
use std::sync::{Arc, Mutex};
use std::time::Instant;

// PX4 main modes (custom_mode bits 16..23) and AUTO sub-modes (bits 24..31).
pub const MAIN_MANUAL: u8 = 1;
pub const MAIN_ALTCTL: u8 = 2;
pub const MAIN_POSCTL: u8 = 3;
pub const MAIN_AUTO: u8 = 4;
pub const MAIN_ACRO: u8 = 5;
pub const MAIN_OFFBOARD: u8 = 6;
pub const MAIN_STABILIZED: u8 = 7;
pub const SUB_LOITER: u8 = 3;
pub const SUB_LAND: u8 = 6;

pub fn px4_mode(custom_mode: u32) -> (u8, u8) {
    (
        ((custom_mode >> 16) & 0xFF) as u8,
        ((custom_mode >> 24) & 0xFF) as u8,
    )
}

pub fn mode_name(custom_mode: u32) -> String {
    let (main, sub) = px4_mode(custom_mode);
    match main {
        MAIN_MANUAL => "MANUAL".into(),
        MAIN_ALTCTL => "ALTCTL".into(),
        MAIN_POSCTL => "POSCTL".into(),
        MAIN_AUTO => match sub {
            1 => "AUTO_READY".into(),
            2 => "AUTO_TAKEOFF".into(),
            3 => "AUTO_LOITER".into(),
            4 => "AUTO_MISSION".into(),
            5 => "AUTO_RTL".into(),
            6 => "AUTO_LAND".into(),
            s => format!("AUTO_{s}"),
        },
        MAIN_ACRO => "ACRO".into(),
        MAIN_OFFBOARD => "OFFBOARD".into(),
        MAIN_STABILIZED => "STABILIZED".into(),
        m => format!("MODE_{m}"),
    }
}

fn hand_flown(main: u8) -> bool {
    matches!(
        main,
        MAIN_MANUAL | MAIN_ALTCTL | MAIN_POSCTL | MAIN_ACRO | MAIN_STABILIZED
    )
}

/// What the autopilot told us.
#[derive(Clone, Debug, Default)]
pub struct Heard {
    pub sysid: Option<u8>,
    /// Wall seconds of the latest message from the autopilot.
    pub at: Option<f64>,
    pub custom_mode: u32,
    pub armed: bool,
    /// HEARTBEAT system_status is CRITICAL or worse: PX4 raises it while one of its failsafes acts.
    pub critical: bool,
    /// x, y, z (NED, m) and vx, vy, vz.
    pub local: Option<[f64; 6]>,
    /// Wall seconds of the latest LOCAL_POSITION_NED that held numbers: a sample with a NaN in it does not move it, so
    /// `at` (any message) and this tell a live link from a live position.
    pub local_at: Option<f64>,
    /// lat, lon (deg), alt (m above the sea), relative alt (m).
    pub global: Option<[f64; 4]>,
    /// PX4's local-frame reference: lat, lon (deg), alt (m).
    pub origin: Option<[f64; 3]>,
    pub landed_state: Option<MavLandedState>,
    pub battery_pct: Option<i8>,
    /// What PX4 last answered to each command, one entry per command (a newer answer replaces the older), so it cannot grow
    /// however many acks come. [`Px4::poll`] takes them every step.
    pub acks: Vec<(MavCmd, MavResult)>,
    /// Messages heard per kind since the last trace line: HEARTBEAT, LOCAL_POSITION_NED, GLOBAL_POSITION_INT, BATTERY_STATUS, EXTENDED_SYS_STATE.
    pub counts: [u32; 5],
    /// What PX4 answered to PARAM_REQUEST_READ for [`LAND_PARAMS`].
    pub params: std::collections::BTreeMap<String, f32>,
}

/// The PX4 parameters that make up how it lands (v1.17): the descent speed above `MPC_LAND_ALT1`, the two altitudes
/// between which it slows in a straight line, the speed below the second, and how long the land detector waits.
/// The second field is PX4's documented default, used for a parameter PX4 does not answer.
pub const LAND_PARAMS: [(&str, f32); 5] = [
    ("MPC_Z_VEL_MAX_DN", 1.5),
    ("MPC_LAND_ALT1", 10.0),
    ("MPC_LAND_ALT2", 5.0),
    ("MPC_LAND_SPEED", 0.7),
    ("LNDMC_TRIG_TIME", 1.0),
];
/// Seconds without all of [`LAND_PARAMS`] after which the defaults stand for the missing ones, and say so.
const PARAM_WAIT_S: f64 = 20.0;

/// The landing profile of `answered` (name -> value), a default for each parameter missing from it.
pub fn land_profile(answered: &std::collections::BTreeMap<String, f32>) -> LandProfile {
    // a f32 off the wire, as the decimal it was set as (0.7 arrives as 0.699999988…)
    let v = |i: usize| {
        (*answered.get(LAND_PARAMS[i].0).unwrap_or(&LAND_PARAMS[i].1) as f64 * 1e4).round() / 1e4
    };
    // PX4 itself never lands slower than it descends (mc_pos_control: MPC_LAND_SPEED = min(MPC_LAND_SPEED, MPC_Z_VEL_MAX_DN))
    LandProfile {
        fast_ms: v(0),
        alt1: v(1),
        alt2: v(2),
        slow_ms: v(3).min(v(0)),
        settle_s: v(4),
    }
}

/// A HEARTBEAT of an autopilot (component 1): what tells the first PX4 on the link from a companion or a GCS.
pub fn is_autopilot_heartbeat(h: &MavHeader, m: &MavMessage) -> bool {
    matches!(m, MavMessage::HEARTBEAT(hb) if hb.autopilot != MavAutopilot::MAV_AUTOPILOT_INVALID && h.component_id == 1)
}

impl Heard {
    /// Takes in one message; only the autopilot (component 1) of the first PX4 heard counts.
    pub fn feed(&mut self, h: &MavHeader, m: &MavMessage, wall: f64) {
        if self.sysid.is_none() && is_autopilot_heartbeat(h, m) {
            self.sysid = Some(h.system_id as u8);
        }
        if self.sysid != Some(h.system_id as u8) || h.component_id != 1 {
            return;
        }
        self.at = Some(wall);
        match m {
            MavMessage::HEARTBEAT(_) => self.counts[0] += 1,
            MavMessage::LOCAL_POSITION_NED(_) => self.counts[1] += 1,
            MavMessage::GLOBAL_POSITION_INT(_) => self.counts[2] += 1,
            MavMessage::BATTERY_STATUS(_) => self.counts[3] += 1,
            MavMessage::EXTENDED_SYS_STATE(_) => self.counts[4] += 1,
            _ => {}
        }
        match m {
            MavMessage::HEARTBEAT(hb) => {
                self.custom_mode = hb.custom_mode;
                self.armed = hb
                    .base_mode
                    .contains(MavModeFlag::MAV_MODE_FLAG_SAFETY_ARMED);
                self.critical = matches!(
                    hb.system_status,
                    MavState::MAV_STATE_CRITICAL | MavState::MAV_STATE_EMERGENCY
                );
            }
            MavMessage::LOCAL_POSITION_NED(p) => {
                // PX4 sends NaN while its estimate is invalid. Such a sample is dropped: a NaN position would reach the
                // brain's sorting and its auction. The last good one stays, and so does its age (`local_at`): the link is
                // alive, the position is not, and `Px4::state` stops calling the vehicle ready once that has lasted
                // `Px4Cfg::pos_timeout_s`.
                let v = [
                    p.x as f64,
                    p.y as f64,
                    p.z as f64,
                    p.vx as f64,
                    p.vy as f64,
                    p.vz as f64,
                ];
                if v.iter().all(|x| x.is_finite()) {
                    self.local = Some(v);
                    self.local_at = Some(wall);
                }
            }
            MavMessage::GLOBAL_POSITION_INT(g) => {
                self.global = Some([
                    g.lat as f64 * 1e-7,
                    g.lon as f64 * 1e-7,
                    g.alt as f64 * 1e-3,
                    g.relative_alt as f64 * 1e-3,
                ])
            }
            MavMessage::GPS_GLOBAL_ORIGIN(o) => {
                self.origin = Some([
                    o.latitude as f64 * 1e-7,
                    o.longitude as f64 * 1e-7,
                    o.altitude as f64 * 1e-3,
                ])
            }
            MavMessage::EXTENDED_SYS_STATE(s) => self.landed_state = Some(s.landed_state),
            MavMessage::BATTERY_STATUS(b) if b.battery_remaining >= 0 => {
                self.battery_pct = Some(b.battery_remaining)
            }
            MavMessage::SYS_STATUS(s) if s.battery_remaining >= 0 && self.battery_pct.is_none() => {
                self.battery_pct = Some(s.battery_remaining)
            }
            MavMessage::PARAM_VALUE(v) if v.param_value.is_finite() => {
                let name: String = v
                    .param_id
                    .iter()
                    .take_while(|c| **c != 0)
                    .map(|c| *c as char)
                    .collect();
                if LAND_PARAMS.iter().any(|(n, _)| *n == name) {
                    self.params.insert(name, v.param_value);
                }
            }
            MavMessage::COMMAND_ACK(a) => {
                self.acks.retain(|(c, _)| *c != a.command);
                self.acks.push((a.command, a.result));
            }
            _ => {}
        }
    }

    pub fn on_ground(&self) -> bool {
        match self.landed_state {
            Some(MavLandedState::MAV_LANDED_STATE_ON_GROUND) => true,
            Some(
                MavLandedState::MAV_LANDED_STATE_IN_AIR
                | MavLandedState::MAV_LANDED_STATE_TAKEOFF
                | MavLandedState::MAV_LANDED_STATE_LANDING,
            ) => false,
            _ => !self.armed,
        }
    }
}

/// Where outgoing messages go.
pub type Tx = Box<dyn FnMut(&MavMessage) + Send>;
/// Where incoming messages wait for the next decision step.
pub type Rx = Arc<Mutex<Vec<(MavHeader, MavMessage)>>>;

#[derive(Clone, Debug)]
pub struct Px4Cfg {
    pub params: Params,
    pub bay: Bay,
    pub charge_s: f64,
    /// The lowest height above the highest ground under a leg, m.
    pub min_agl: f64,
    /// Take the battery from PX4 (BATTERY_STATUS) instead of the patrol's energy model.
    pub battery_from_px4: bool,
    /// PX4's MAV_SYS_ID (instance N → N + 1).
    pub target_system: u8,
    /// Seconds without a message from PX4 before the link counts as lost.
    pub link_timeout_s: f64,
    /// Seconds without a valid LOCAL_POSITION_NED (one with no NaN in it) before the vehicle is not ready, however alive
    /// the link is: PX4 keeps sending HEARTBEATs and NaN positions while its estimate is invalid, and the last good
    /// position must not stand for ever.
    pub pos_timeout_s: f64,
}

pub struct Px4 {
    id: u8,
    cfg: Px4Cfg,
    site: Arc<Site>,
    pub heard: Heard,
    rx: Rx,
    tx: Tx,
    wall: Box<dyn Fn() -> f64 + Send>,
    t0: f64,
    /// The patrol's battery model, and the pad the drone stands on.
    body: Body,
    hub_charging: bool,
    /// The brain holds the drone in OFFBOARD.
    engaged: bool,
    human: bool,
    /// The operator handed the drone over by hand (`set_human(true)`): stays a person's until handed back, whatever
    /// mode PX4 is in (the automatic hand-back by a Hold in the air does not apply).
    human_forced: bool,
    human_note: String,
    human_flew: bool,
    /// Setpoints sent since the brain began asking for flight (PX4 wants a stream before OFFBOARD).
    streamed: u32,
    last_hb: f64,
    last_ask: f64,
    /// When the landing parameters were last asked for; when the wait for them began (the link's first message).
    last_param_ask: f64,
    param_wait_since: Option<f64>,
    /// Where the landing profile stands: None until said once, then `true` = read from PX4, `false` = defaults for some.
    landing_said: Option<bool>,
    /// How the two commands that engage OFFBOARD (the mode, then arming) are going: [`Ask`].
    ask_mode: Ask,
    ask_arm: Ask,
    /// The last thing PX4 refused or left unanswered, as it was said on stderr.
    pub last_problem: Option<String>,
    land_sent: bool,
    /// Wall time NAV_LAND went out: if PX4 is not landing 6 s later (the command was refused or lost, e.g. right after
    /// arming), it is sent again instead of waiting for a touch-down that never comes.
    land_at: f64,
    was_on_ground: Option<bool>,
    hold: Option<[f64; 3]>,
    last_pos: Option<[f64; 3]>,
    vel: f64,
    heading: f64,
    /// Setpoints and commands sent (for the status line and the tests).
    pub sent: u64,
    /// BRAIN_PX4_TRACE=1: one line per 2 s of what PX4 said and what the brain made of it.
    trace: bool,
    last_trace: f64,
}

/// Rates asked of PX4, Hz: LOCAL_POSITION_NED, GLOBAL_POSITION_INT, BATTERY_STATUS, EXTENDED_SYS_STATE, HEARTBEAT.
const STREAMS: [(u32, f32); 5] = [(32, 20.0), (33, 5.0), (147, 1.0), (245, 4.0), (0, 1.0)];

/// The two commands that put the drone in OFFBOARD and arm it (`DO_SET_MODE`, `COMPONENT_ARM_DISARM`) are sent, and sent
/// again every `ASK_RETRY_S`, until PX4 acknowledges them (`COMMAND_ACK` ACCEPTED or IN_PROGRESS) or its HEARTBEAT shows the
/// mode or the armed flag: at most `ASK_TRIES` sends in one burst. A burst that gets no answer, and a refusal (DENIED,
/// FAILED, UNSUPPORTED…), end in `ASK_QUIET_S` of quiet and one line on stderr; then the next burst begins, so a drone that
/// cannot arm yet (a pre-arm check fails) is asked again, slowly, for as long as the brain wants it to fly. A command that
/// was acknowledged but whose result does not show within `ASK_ACKED_WAIT_S` is asked again (an ack says "accepted", the
/// HEARTBEAT says "done"). The other commands are not repeated by this: the stream requests until their data arrives, NAV_LAND
/// by its own 6 s rule, the hand-over to POSCTL not at all (PX4's offboard-loss failsafe acts if it is lost).
const ASK_RETRY_S: f64 = 1.0;
const ASK_TRIES: u32 = 5;
const ASK_QUIET_S: f64 = 10.0;
const ASK_ACKED_WAIT_S: f64 = 3.0;

/// How one such command is going.
#[derive(Clone, Copy, Debug)]
struct Ask {
    /// Wall time of the latest send.
    sent_at: f64,
    /// Sends in the current burst.
    tries: u32,
    /// Nothing is sent before this wall time.
    quiet_until: f64,
    /// PX4 said ACCEPTED or IN_PROGRESS to a send of this burst.
    acked: bool,
}

impl Ask {
    const NEW: Ask = Ask {
        sent_at: f64::NEG_INFINITY,
        tries: 0,
        quiet_until: f64::NEG_INFINITY,
        acked: false,
    };

    /// Is a send due now? If it is, it is booked: the caller sends.
    fn due(&mut self, wall: f64) -> bool {
        if wall < self.quiet_until || (!self.acked && self.tries >= ASK_TRIES) {
            return false;
        }
        if wall - self.sent_at
            < if self.acked {
                ASK_ACKED_WAIT_S
            } else {
                ASK_RETRY_S
            }
        {
            return false;
        }
        if self.acked {
            // It was acknowledged and the result never showed: a new burst.
            (self.acked, self.tries) = (false, 0);
        }
        self.tries += 1;
        self.sent_at = wall;
        true
    }

    /// The burst is over (refused, or out of tries): quiet for `ASK_QUIET_S`, then a new burst.
    fn go_quiet(&mut self, wall: f64) {
        *self = Ask {
            quiet_until: wall + ASK_QUIET_S,
            ..Ask::NEW
        };
    }

    /// Every try of the burst went out and the last one has had its second: nobody answered.
    fn ran_out(&self, wall: f64) -> bool {
        !self.acked && self.tries >= ASK_TRIES && wall - self.sent_at >= ASK_RETRY_S
    }
}

/// Where on a hub's pad area drone `id` stands, as metres east and north of the pad centre. Every drone has its own
/// spot at every hub, so two drones never land on one spot whatever the order they come home in (the pad auction
/// keeps at most `pads` = 2 at a hub). Home spots are where the drones were put at the start (sim/box/scripts/
/// spawn_pose.py: drone 2 3 m west of the beach pad, drones 3 and 4 3 m west and east of the hill pad; drone 1,
/// a person's, stands on the beach pad itself); the visitor spots are the other free ones. `hub` = the hub's
/// index in the site (0 = beach, 1 = hill).
pub fn pad_slot(hub: usize, id: u8) -> (f64, f64) {
    const SLOTS: [[(f64, f64); 4]; 2] = [
        [(0.0, 0.0), (-3.0, 0.0), (3.0, 0.0), (0.0, 3.0)],
        [(0.0, 3.0), (0.0, 0.0), (-3.0, 0.0), (3.0, 0.0)],
    ];
    match SLOTS[hub % 2].get((id as usize).wrapping_sub(1)) {
        Some(s) => *s,
        None => (0.0, 3.0 * id as f64),
    }
}

/// The highest cell of the height raster under the leg from `a` to `b` (3×3 cells around a
/// sample every half cell).
pub fn corridor_max(site: &Site, a: (f64, f64), b: (f64, f64)) -> f64 {
    let d = ((b.0 - a.0).powi(2) + (b.1 - a.1).powi(2)).sqrt();
    let n = (d / (site.cell_m / 2.0)).ceil().max(1.0) as usize;
    let mut top = f64::NEG_INFINITY;
    for i in 0..=n {
        let f = i as f64 / n as f64;
        let (x, y) = (a.0 + (b.0 - a.0) * f, a.1 + (b.1 - a.1) * f);
        for dx in [-1.0, 0.0, 1.0] {
            for dy in [-1.0, 0.0, 1.0] {
                top = top.max(site.ground(x + dx * site.cell_m, y + dy * site.cell_m));
            }
        }
    }
    top
}

impl Px4 {
    /// `rx`/`tx`: the link ([`udp_link`] for a real one); `wall`: the wall clock in seconds.
    pub fn new(
        cfg: Px4Cfg,
        site: Arc<Site>,
        id: u8,
        rx: Rx,
        tx: Tx,
        wall: Box<dyn Fn() -> f64 + Send>,
    ) -> Px4 {
        let hub = start_hub(&site, id);
        let mut body = Body::on_pad(site.hub(hub), cfg.charge_s);
        body.battery = cfg.params.charge_to.min(1.0);
        let t0 = wall();
        Px4 {
            id,
            cfg,
            site,
            heard: Heard::default(),
            rx,
            tx,
            wall,
            t0,
            body,
            hub_charging: false,
            engaged: false,
            human: false,
            human_forced: false,
            human_note: String::new(),
            human_flew: false,
            streamed: 0,
            last_hb: f64::NEG_INFINITY,
            last_ask: f64::NEG_INFINITY,
            last_param_ask: f64::NEG_INFINITY,
            param_wait_since: None,
            landing_said: None,
            ask_mode: Ask::NEW,
            ask_arm: Ask::NEW,
            last_problem: None,
            land_sent: false,
            land_at: f64::NEG_INFINITY,
            was_on_ground: None,
            hold: None,
            last_pos: None,
            vel: 0.0,
            heading: 0.0,
            sent: 0,
            trace: std::env::var_os("BRAIN_PX4_TRACE").is_some(),
            last_trace: f64::NEG_INFINITY,
        }
    }

    fn target(&self) -> u8 {
        self.heard.sysid.unwrap_or(self.cfg.target_system)
    }

    fn send(&mut self, m: MavMessage) {
        (self.tx)(&m);
        self.sent += 1;
    }

    fn command(&mut self, command: MavCmd, p: [f32; 7]) {
        let m = MavMessage::COMMAND_LONG(COMMAND_LONG_DATA {
            param1: p[0],
            param2: p[1],
            param3: p[2],
            param4: p[3],
            param5: p[4],
            param6: p[5],
            param7: p[6],
            command,
            target_system: self.target(),
            target_component: 1,
            confirmation: 0,
        });
        self.send(m);
    }

    fn link_ok(&self, wall: f64) -> bool {
        self.heard
            .at
            .is_some_and(|a| wall - a <= self.cfg.link_timeout_s)
    }

    /// A valid position arrived within `pos_timeout_s`.
    fn pos_fresh(&self, wall: f64) -> bool {
        self.heard
            .local_at
            .is_some_and(|a| wall - a <= self.cfg.pos_timeout_s)
    }

    /// Why the vehicle is not ready (None: it is). The words hold no elapsed time, so they stay the same while the cause does.
    fn why_not_ready(&self, wall: f64) -> Option<String> {
        if self.heard.at.is_none() {
            Some("PX4 has not been heard yet".into())
        } else if !self.link_ok(wall) {
            Some(format!(
                "no message from PX4 for more than {} s (the link is lost)",
                self.cfg.link_timeout_s
            ))
        } else if self.heard.origin.is_none() {
            Some("PX4 has not sent its local origin (GPS_GLOBAL_ORIGIN) yet".into())
        } else if self.heard.local.is_none() {
            Some("PX4 has sent no valid position yet".into())
        } else if !self.pos_fresh(wall) {
            Some(format!("no valid position from PX4 for more than {} s (the link is alive; PX4 sends NaN while its estimate is invalid)", self.cfg.pos_timeout_s))
        } else {
            None
        }
    }

    /// Site position, if PX4 has told where it is and where its frame is.
    fn site_pos(&self) -> Option<[f64; 3]> {
        let (l, o) = (self.heard.local?, self.heard.origin?);
        Some(self.cfg.bay.to_world(l[0], l[1], l[2], o[0], o[1]))
    }

    /// The hub whose pad is under the drone, if it stands on the ground near one.
    ///
    /// Known limit: a drone that comes down anywhere else (a failsafe, wind, a hand landing off the pads) is on the
    /// ground but on no pad, so `landed` stays `None`: its telemetry says airborne and the patrol-core Land phase, which
    /// ends only on a landed drone, does not end. Nothing reports "landed off a pad" as a state.
    fn pad_under(&self, pos: [f64; 3]) -> Option<u8> {
        if !self.heard.on_ground() {
            return None;
        }
        self.site
            .hubs
            .iter()
            .find(|h| ((h.x - pos[0]).powi(2) + (h.y - pos[1]).powi(2)).sqrt() <= 10.0)
            .map(|h| h.id)
    }

    fn setpoint(&mut self, site_pos: [f64; 3], site_vel: [f64; 2]) {
        let Some(o) = self.heard.origin else { return };
        let l = self
            .cfg
            .bay
            .to_local(site_pos[0], site_pos[1], site_pos[2], o[0], o[1]);
        let mut mask = PositionTargetTypemask::POSITION_TARGET_TYPEMASK_AX_IGNORE
            | PositionTargetTypemask::POSITION_TARGET_TYPEMASK_AY_IGNORE
            | PositionTargetTypemask::POSITION_TARGET_TYPEMASK_AZ_IGNORE
            | PositionTargetTypemask::POSITION_TARGET_TYPEMASK_YAW_IGNORE
            | PositionTargetTypemask::POSITION_TARGET_TYPEMASK_YAW_RATE_IGNORE;
        if site_vel == [0.0, 0.0] {
            mask |= PositionTargetTypemask::POSITION_TARGET_TYPEMASK_VX_IGNORE
                | PositionTargetTypemask::POSITION_TARGET_TYPEMASK_VY_IGNORE
                | PositionTargetTypemask::POSITION_TARGET_TYPEMASK_VZ_IGNORE;
        }
        let wall = (self.wall)();
        let m = MavMessage::SET_POSITION_TARGET_LOCAL_NED(SET_POSITION_TARGET_LOCAL_NED_DATA {
            time_boot_ms: ((wall - self.t0) * 1000.0) as u32,
            x: l[0] as f32,
            y: l[1] as f32,
            z: l[2] as f32,
            // Site velocity (east, north) → NED (north, east).
            vx: site_vel[1] as f32,
            vy: site_vel[0] as f32,
            vz: 0.0,
            afx: 0.0,
            afy: 0.0,
            afz: 0.0,
            yaw: 0.0,
            yaw_rate: 0.0,
            type_mask: mask,
            target_system: self.target(),
            target_component: 1,
            coordinate_frame: MavFrame::MAV_FRAME_LOCAL_NED,
        });
        self.send(m);
        self.streamed += 1;
        self.engage(wall);
    }

    /// After ten setpoints: OFFBOARD, then arm. Each is asked again until PX4 acknowledges it or shows it (see [`Ask`]).
    fn engage(&mut self, wall: f64) {
        let (main, _) = px4_mode(self.heard.custom_mode);
        if self.streamed < 10 {
            return;
        }
        if self.streamed == 10 {
            // The first setpoint past the gate: a new engagement starts with new books, whatever the last one left.
            (self.ask_mode, self.ask_arm) = (Ask::NEW, Ask::NEW);
        }
        if main != MAIN_OFFBOARD {
            if self.ask_mode.due(wall) {
                self.command(
                    MavCmd::MAV_CMD_DO_SET_MODE,
                    [1.0, MAIN_OFFBOARD as f32, 0.0, 0.0, 0.0, 0.0, 0.0],
                );
            }
            return;
        }
        if !self.heard.armed {
            if self.ask_arm.due(wall) {
                self.command(
                    MavCmd::MAV_CMD_COMPONENT_ARM_DISARM,
                    [1.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0],
                );
            }
            return;
        }
        self.engaged = true;
    }

    /// What PX4 answered to the commands of [`Ask`] (the acks this step brought), and a burst that nobody answered.
    fn settle_asks(&mut self, wall: f64) {
        let mut said: Vec<String> = vec![];
        for (command, result) in std::mem::take(&mut self.heard.acks) {
            let ask = match command {
                MavCmd::MAV_CMD_DO_SET_MODE => &mut self.ask_mode,
                MavCmd::MAV_CMD_COMPONENT_ARM_DISARM => &mut self.ask_arm,
                _ => continue,
            };
            match result {
                MavResult::MAV_RESULT_ACCEPTED | MavResult::MAV_RESULT_IN_PROGRESS => {
                    ask.acked = true
                }
                // "Not now": the next try of the burst is the answer to it.
                MavResult::MAV_RESULT_TEMPORARILY_REJECTED => {}
                refused => {
                    ask.go_quiet(wall);
                    said.push(format!("PX4 answered {command:?} with {refused:?}; asking again in {ASK_QUIET_S} s"));
                }
            }
        }
        for (command, ask) in [
            (MavCmd::MAV_CMD_DO_SET_MODE, &mut self.ask_mode),
            (MavCmd::MAV_CMD_COMPONENT_ARM_DISARM, &mut self.ask_arm),
        ] {
            if ask.ran_out(wall) {
                ask.go_quiet(wall);
                said.push(format!("PX4 did not accept {command:?} in {ASK_TRIES} tries; asking again in {ASK_QUIET_S} s"));
            }
        }
        for line in said {
            eprintln!("px4 d{}: {line}", self.id);
            self.last_problem = Some(line);
        }
    }

    /// The setpoint height for a leg to (x, y) at `agl`: the asked height over the target, and
    /// never less than `min_agl` over the highest ground of the leg.
    pub fn leg_z(&self, from: (f64, f64), to: (f64, f64), agl: f64) -> f64 {
        (self.site.ground(to.0, to.1) + agl)
            .max(corridor_max(&self.site, from, to) + self.cfg.min_agl)
    }
}

impl Vehicle for Px4 {
    /// PX4's own landing, from its parameters (the defaults, until they are read): the kinematic descent speed is not PX4's.
    fn landing_profile(&self) -> Option<LandProfile> {
        Some(land_profile(&self.heard.params))
    }

    fn state(&self) -> VehicleState {
        let wall = (self.wall)();
        let pos = self.site_pos();
        let ok = self.link_ok(wall);
        let why_not_ready = self.why_not_ready(wall);
        let battery = match (self.cfg.battery_from_px4, self.heard.battery_pct) {
            (true, Some(b)) => b as f64 / 100.0,
            _ => self.body.battery,
        };
        VehicleState {
            pos: pos.unwrap_or([self.body.x, self.body.y, self.body.z]),
            battery,
            landed: pos.and_then(|p| self.pad_under(p)),
            vel_mps: self.vel,
            heading_deg: self.heading,
            control: if self.human {
                Control::Human
            } else {
                Control::Brain
            },
            control_note: if self.human {
                self.human_note.clone()
            } else {
                format!("mode {}", mode_name(self.heard.custom_mode))
            },
            link: if ok {
                "ok"
            } else if self.heard.at.is_some() {
                "lost"
            } else {
                "waiting"
            },
            // Ready = the link is alive, PX4 has said where its frame is, and a valid position came within `pos_timeout_s`.
            ready: why_not_ready.is_none(),
            why_not_ready,
            // Known limit: `lost` is the kinematic body's "battery ran out in the air" (`energy.empty`); PX4 never sets it. A
            // link that stays down shows as `link: "lost"` and `ready: false`: the brain stops deciding and gossiping (peers
            // drop it after `peer_timeout`), but the drone never marks itself lost and its telemetry keeps the last
            // `airborne` and `sector_owned`.
            lost: false,
        }
    }

    fn poll(&mut self, _now: f64) {
        let wall = (self.wall)();
        let msgs: Vec<(MavHeader, MavMessage)> = std::mem::take(&mut *self.rx.lock().unwrap());
        for (h, m) in &msgs {
            self.heard.feed(h, m, wall);
        }
        self.settle_asks(wall);
        if wall - self.last_hb >= 1.0 {
            self.last_hb = wall;
            let hb = MavMessage::HEARTBEAT(HEARTBEAT_DATA {
                custom_mode: 0,
                mavtype: MavType::MAV_TYPE_ONBOARD_CONTROLLER,
                autopilot: MavAutopilot::MAV_AUTOPILOT_INVALID,
                base_mode: MavModeFlag::empty(),
                system_status: MavState::MAV_STATE_ACTIVE,
                mavlink_version: 3,
            });
            self.send(hb);
        }
        // Ask for the streams and the origin until they come (and every 10 s after, cheaply).
        let missing = self.heard.origin.is_none()
            || self.heard.local.is_none()
            || self.heard.landed_state.is_none();
        if self.heard.sysid.is_some() && wall - self.last_ask >= if missing { 1.0 } else { 10.0 } {
            self.last_ask = wall;
            for (id, hz) in STREAMS {
                self.command(
                    MavCmd::MAV_CMD_SET_MESSAGE_INTERVAL,
                    [id as f32, 1e6 / hz, 0.0, 0.0, 0.0, 0.0, 0.0],
                );
            }
            if self.heard.origin.is_none() {
                self.command(
                    MavCmd::MAV_CMD_REQUEST_MESSAGE,
                    [49.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0],
                );
            }
        }

        // How PX4 lands: ask for the parameters until they are all answered (once a second), say what the forecast of the
        // way home will use, and after PARAM_WAIT_S say that PX4's documented defaults stand for what it did not answer.
        if self.heard.sysid.is_some() {
            let since = *self.param_wait_since.get_or_insert(wall);
            let missing: Vec<&str> = LAND_PARAMS
                .iter()
                .map(|(n, _)| *n)
                .filter(|n| !self.heard.params.contains_key(*n))
                .collect();
            if !missing.is_empty() && wall - self.last_param_ask >= 1.0 {
                self.last_param_ask = wall;
                for name in &missing {
                    let mut id = [0u8; 16];
                    id[..name.len()].copy_from_slice(name.as_bytes());
                    let (target_system, target_component) = (self.target(), 1);
                    self.send(MavMessage::PARAM_REQUEST_READ(PARAM_REQUEST_READ_DATA {
                        param_index: -1,
                        target_system,
                        target_component,
                        param_id: id.into(),
                    }));
                }
            }
            let state = if missing.is_empty() {
                Some(true)
            } else if wall - since >= PARAM_WAIT_S {
                Some(false)
            } else {
                None
            };
            if state.is_some() && state != self.landing_said {
                self.landing_said = state;
                let l = land_profile(&self.heard.params);
                let line = if missing.is_empty() {
                    format!("landing profile read from PX4: {l:?}")
                } else {
                    format!("PX4 did not answer {missing:?}; its documented defaults stand for them: {l:?}")
                };
                eprintln!("px4 d{}: {line}", self.id);
            }
        }

        // PX4's z is relative to its own height estimate, which is not the true height (in the SITL its barometer
        // sits ~1.8 m off the pad). On a pad the true height is known: pad top. Re-reference z there, at every
        // landing, so that the heights the patrol plans with are the world's.
        if self.heard.landed_state == Some(MavLandedState::MAV_LANDED_STATE_ON_GROUND) {
            if let (Some(l), Some(_)) = (self.heard.local, self.heard.origin) {
                if let Some(p) = self.site_pos() {
                    if let Some(top) = self
                        .cfg
                        .bay
                        .pads
                        .iter()
                        .find(|q| ((q.1 - p[0]).powi(2) + (q.2 - p[1]).powi(2)).sqrt() <= 10.0)
                        .map(|q| q.3)
                    {
                        self.cfg.bay.spawn_top = top + l[2];
                    }
                }
            }
        }
        if self.trace && wall - self.last_trace >= 2.0 {
            let dt = (wall - self.last_trace).min(1e6);
            self.last_trace = wall;
            let hz: Vec<f64> = std::mem::take(&mut self.heard.counts)
                .iter()
                .map(|c| (*c as f64 / dt * 10.0).round() / 10.0)
                .collect();
            eprintln!(
                "px4 trace hz[hb,local,global,batt,ext]={hz:?} t={:.1} sys={:?} mode={} armed={} crit={} landed={:?} local={:?} global={:?} origin={:?} site={:?} batt={:?} engaged={} human={} streamed={} sent={}",
                wall - self.t0, self.heard.sysid, mode_name(self.heard.custom_mode), self.heard.armed, self.heard.critical, self.heard.landed_state,
                self.heard.local.map(|l| l.map(|v| (v * 100.0).round() / 100.0)), self.heard.global, self.heard.origin, self.site_pos().map(|p| p.map(|v| (v * 100.0).round() / 100.0)),
                self.heard.battery_pct, self.engaged, self.human, self.streamed, self.sent
            );
        }

        // Who flies: a mode the brain did not set while it flew is a person (or PX4's failsafe).
        let (main, sub) = px4_mode(self.heard.custom_mode);
        let airborne = !self.heard.on_ground();
        let ours =
            main == MAIN_OFFBOARD || (self.land_sent && main == MAIN_AUTO && sub == SUB_LAND);
        if !self.human && self.engaged && airborne && !ours {
            self.human = true;
            self.human_flew = hand_flown(main);
            self.human_note = if self.heard.critical {
                format!("PX4 failsafe, mode {}", mode_name(self.heard.custom_mode))
            } else {
                format!("mode {}", mode_name(self.heard.custom_mode))
            };
            self.engaged = false;
            self.streamed = 0;
            self.land_sent = false;
        } else if self.human {
            if hand_flown(main) {
                self.human_flew = true;
                self.human_note = format!("mode {}", mode_name(self.heard.custom_mode));
            }
            // A drone the operator took stays a person's until the operator gives it back, in the air or on the ground;
            // the two ways back below are for a pilot who switched PX4's mode by hand.
            let handed_back = !self.human_forced
                && ((airborne && main == MAIN_AUTO && sub == SUB_LOITER && self.human_flew)
                    || (!airborne && !self.heard.armed));
            if handed_back {
                self.human = false;
                self.human_flew = false;
                self.streamed = 0;
                self.hold = None;
            }
        }
    }

    fn apply(&mut self, _now: f64, dt: f64, cmd: &Command) -> Applied {
        let mut a = Applied::default();
        let Some(pos) = self.site_pos() else { return a };
        let p = self.cfg.params.clone();
        let on_ground = self.heard.on_ground();
        let pad = self.pad_under(pos);

        // Take-off and touchdown, as PX4 reports them.
        if self.was_on_ground == Some(true) && !on_ground {
            a.took_off = true;
            self.land_sent = false;
        }
        if self.was_on_ground == Some(false) && on_ground {
            if let Some(h) = pad {
                a.touched_down = Some(h);
                self.body.charge_t = 0.0;
            }
            self.engaged = false;
            self.streamed = 0;
            self.land_sent = false;
        }
        self.was_on_ground = Some(on_ground);

        // The patrol's battery model: drained in the air, charged on a pad.
        let last = self.last_pos.unwrap_or(pos);
        let moved = ((pos[0] - last[0]).powi(2) + (pos[1] - last[1]).powi(2)).sqrt();
        a.moved_m = moved;
        self.vel = moved / dt.max(1e-6);
        if moved > 0.05 {
            self.heading =
                ((pos[0] - last[0]).atan2(pos[1] - last[1]).to_degrees() + 360.0) % 360.0;
        }
        if on_ground {
            self.body.landed = pad;
            if pad.is_some() {
                a.charged = self.body.charge_tick_to(
                    dt,
                    if self.hub_charging {
                        f64::INFINITY
                    } else {
                        self.cfg.charge_s
                    },
                    p.charge_to,
                );
            }
        } else {
            self.body.landed = None;
            self.body.battery -= energy_used(&p, dt, pos[2] - last[2]);
        }
        (self.body.x, self.body.y, self.body.z) = (pos[0], pos[1], pos[2]);
        self.last_pos = Some(pos);

        if self.human || !self.link_ok((self.wall)()) {
            return a;
        }
        let here = (pos[0], pos[1]);
        match *cmd {
            Command::Idle => {
                if !on_ground {
                    let h = *self.hold.get_or_insert(pos);
                    self.setpoint(h, [0.0, 0.0]);
                }
            }
            Command::Takeoff { agl } => {
                self.hold = None;
                let z = self.leg_z(here, here, agl);
                self.setpoint([pos[0], pos[1], z], [0.0, 0.0]);
            }
            Command::Goto { x, y, agl } => {
                self.hold = None;
                let z = self.leg_z(here, (x, y), agl);
                let (dx, dy) = (x - pos[0], y - pos[1]);
                let d = (dx * dx + dy * dy).sqrt();
                // A carrot a few seconds ahead on the leg, with the airspeed as feed-forward.
                let look = p.speed * 3.0;
                if d > 1e-3 {
                    let (ux, uy) = (dx / d, dy / d);
                    let ahead = d.min(look);
                    let v = p.speed * (d / look).min(1.0);
                    self.setpoint(
                        [pos[0] + ux * ahead, pos[1] + uy * ahead, z],
                        [ux * v, uy * v],
                    );
                } else {
                    self.setpoint([x, y, z], [0.0, 0.0]);
                }
            }
            Command::LandHere => {
                // An operator's land-here: NAV_LAND with NaN lat/lon, asked again if it did not take (as `Land` does).
                self.hold = None;
                if self.land_sent {
                    let (main, sub) = px4_mode(self.heard.custom_mode);
                    let landing = main == MAIN_AUTO && sub == SUB_LAND;
                    if landing || on_ground || (self.wall)() - self.land_at < 6.0 {
                        return a;
                    }
                    self.land_sent = false;
                }
                self.command(
                    MavCmd::MAV_CMD_NAV_LAND,
                    [0.0, 0.0, 0.0, f32::NAN, f32::NAN, f32::NAN, 0.0],
                );
                self.land_sent = true;
                self.land_at = (self.wall)();
            }
            Command::Land { hub } => {
                self.hold = None;
                if self.land_sent {
                    let (main, sub) = px4_mode(self.heard.custom_mode);
                    let landing = main == MAIN_AUTO && sub == SUB_LAND;
                    if landing || on_ground || (self.wall)() - self.land_at < 6.0 {
                        return a;
                    }
                    // Not landing, not down: NAV_LAND did not take. Ask again.
                    self.land_sent = false;
                }
                let mut h = self.site.hub(hub).clone();
                let idx = self.site.hubs.iter().position(|x| x.id == hub).unwrap_or(0);
                let (sx, sy) = pad_slot(idx, self.id);
                h.x += sx;
                h.y += sy;
                let d = ((h.x - pos[0]).powi(2) + (h.y - pos[1]).powi(2)).sqrt();
                let top = self
                    .cfg
                    .bay
                    .pads
                    .iter()
                    .find(|p| p.0 == h.name)
                    .map_or(h.z, |p| p.3);
                if d > 1.5 {
                    // Over the pad first, at the height it came at.
                    self.setpoint([h.x, h.y, pos[2].max(top + 4.0)], [0.0, 0.0]);
                } else if pos[2] > top + 5.0 {
                    self.setpoint([h.x, h.y, top + 4.0], [0.0, 0.0]);
                } else {
                    // NaN lat/lon: land where it is.
                    self.command(
                        MavCmd::MAV_CMD_NAV_LAND,
                        [0.0, 0.0, 0.0, f32::NAN, f32::NAN, f32::NAN, 0.0],
                    );
                    self.land_sent = true;
                    self.land_at = (self.wall)();
                }
            }
        }
        a
    }

    fn set_params(&mut self, p: &Params, charge_s: f64, min_agl: f64) {
        self.cfg.params = p.clone();
        self.cfg.charge_s = charge_s;
        self.cfg.min_agl = min_agl;
    }

    /// The operator's hand: true = the drone is a person's now (the brain stops commanding at once; in the air PX4 is put
    /// into Position mode so the pilot's stick works); false = the brain flies it again.
    fn set_human(&mut self, on: bool) {
        if on == self.human_forced {
            return;
        }
        self.human_forced = on;
        self.engaged = false;
        self.streamed = 0;
        // New books at both ends of a take-over: the answer to its own DO_SET_MODE (POSCTL) is not about OFFBOARD.
        (self.ask_mode, self.ask_arm) = (Ask::NEW, Ask::NEW);
        self.land_sent = false;
        self.hold = None;
        if on {
            self.human = true;
            self.human_flew = false;
            self.human_note = "handed to the operator".into();
            let (main, _) = px4_mode(self.heard.custom_mode);
            if !self.heard.on_ground() && (main == MAIN_OFFBOARD || main == MAIN_AUTO) {
                self.command(
                    MavCmd::MAV_CMD_DO_SET_MODE,
                    [1.0, MAIN_POSCTL as f32, 0.0, 0.0, 0.0, 0.0, 0.0],
                );
            }
        } else {
            self.human = false;
            self.human_flew = false;
        }
    }

    fn set_hub_charging(&mut self, on: bool) {
        self.hub_charging = on;
    }

    fn hub_charged(&mut self) -> bool {
        self.body.charge_full()
    }
}

/// The UDP link to one PX4 instance: a thread reads frames into the returned queue; the sender
/// answers to the autopilot the packets came from.
///
/// `url`: `udpin:127.0.0.1:14540` (the brain's default; `udpin:0.0.0.0:14540` is the opt-in `--px4-open`). A `udpin:` link
/// is *pinned*: the first datagram that carries a HEARTBEAT of an autopilot decides who PX4 is, the socket is connected to
/// that address, and from then on the kernel hands us datagrams from that address only and every reply goes there. (The
/// bare `udpin` of the MAVLink crate answers to whoever sent the latest datagram — a second sender on the port could
/// steer the drone's setpoints.) Any other url (`udpout:`, `tcpout:`, `serial:`) is connected as the operator wrote it.
pub fn udp_link(url: &str, own_sysid: u8) -> Result<(Rx, Tx)> {
    let rx: Rx = Arc::new(Mutex::new(vec![]));
    let slot: Arc<Mutex<Option<Arc<MavLink>>>> = Arc::new(Mutex::new(None));
    match url.strip_prefix("udpin:") {
        Some(addr) => {
            let socket = UdpSocket::bind(addr).with_context(|| format!("MAVLink {url}"))?;
            let (q, s, name) = (rx.clone(), slot.clone(), url.to_string());
            std::thread::Builder::new()
                .name("mavlink-rx".into())
                .spawn(move || {
                    let Some(conn) = pin_to_autopilot(socket, &name) else {
                        return;
                    };
                    let conn = Arc::new(conn);
                    *s.lock().unwrap() = Some(conn.clone());
                    read_into(&conn, &q);
                })?;
        }
        None => {
            let conn = Arc::new(
                mavlink::connect::<MavMessage>(url).with_context(|| format!("MAVLink {url}"))?,
            );
            *slot.lock().unwrap() = Some(conn.clone());
            let q = rx.clone();
            std::thread::Builder::new()
                .name("mavlink-rx".into())
                .spawn(move || read_into(&conn, &q))?;
        }
    }
    let mut seq: u8 = 0;
    let mut reported: Option<Instant> = None;
    let tx: Tx = Box::new(move |m: &MavMessage| {
        // Until the autopilot has been heard on a pinned link there is nobody to send to.
        let Some(conn) = slot.lock().unwrap().clone() else {
            return;
        };
        seq = seq.wrapping_add(1);
        let h = MavHeader {
            system_id: own_sysid as u32,
            component_id: MavComponent::MAV_COMP_ID_ONBOARD_COMPUTER as u8,
            sequence: seq,
        };
        if let Err(e) = conn.send(&h, m) {
            // A refused send (the autopilot's port is closed, no route) must not pass unseen — nor flood the log.
            if reported.is_none_or(|t| t.elapsed() >= SEND_ERROR_EVERY) {
                eprintln!("MAVLink: sending to the autopilot failed: {e}");
                reported = Some(Instant::now());
            }
        }
    });
    Ok((rx, tx))
}

type MavLink = mavlink::Connection<MavMessage>;

/// How often a failing send is reported.
const SEND_ERROR_EVERY: std::time::Duration = std::time::Duration::from_secs(10);

/// Waits on `socket` for the first datagram with an autopilot's HEARTBEAT in it (datagrams from anything else are
/// thrown away), connects the socket to its source and returns the MAVLink connection over it. None: the socket broke.
fn pin_to_autopilot(socket: UdpSocket, name: &str) -> Option<MavLink> {
    use mavlink::Connectable;
    let mut buf = vec![0u8; 65_536];
    let peer = loop {
        // Peek first: the datagram stays queued and is read again, as a message, by the connection.
        match socket.peek_from(&mut buf) {
            Ok((n, from)) => {
                let mut r = mavlink::MavlinkReader::new(&buf[..n]);
                let mut found = false;
                while let Ok((h, m)) = r.read_any_message::<MavMessage>() {
                    found |= is_autopilot_heartbeat(&h, &m);
                }
                if found {
                    break from;
                }
                let _ = socket.recv_from(&mut buf);
            }
            Err(_) => std::thread::sleep(std::time::Duration::from_millis(5)),
        }
    };
    let conn = socket
        .connect(peer)
        .and_then(|_| mavlink::UdpConfig::from_socket(socket, mavlink::UdpMode::Udpout))
        .and_then(|c| c.connect::<MavMessage>());
    match conn {
        Ok(c) => {
            eprintln!("MAVLink {name}: the autopilot is {peer}; nobody else is listened to");
            Some(c)
        }
        Err(e) => {
            eprintln!("MAVLink {name}: cannot pin to {peer}: {e}");
            None
        }
    }
}

/// Reads frames from `conn` into `q`, for ever.
fn read_into(conn: &MavLink, q: &Rx) {
    loop {
        match conn.recv() {
            Ok((h, m)) => {
                let mut q = q.lock().unwrap();
                // A brain that stalls must not grow the queue without bound.
                if q.len() > 10_000 {
                    q.drain(..5_000);
                }
                q.push((h, m));
            }
            Err(_) => std::thread::sleep(std::time::Duration::from_millis(5)),
        }
    }
}

/// The wall clock as seconds since the program started (monotonic).
pub fn monotonic() -> Box<dyn Fn() -> f64 + Send> {
    let t0 = Instant::now();
    Box::new(move || t0.elapsed().as_secs_f64())
}

#[cfg(test)]
mod tests;
