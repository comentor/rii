//! What goes over Zenoh: the gossip envelope between brains and hubs, and the key expressions.
//!
//! Gossip (`<prefix>/swarm/<device>`) carries the patrol-core [`FleetMsg`] of a drone, or the
//! [`HubMsg`] of a hub, inside an [`Envelope`] that says whose clock the times are on. Telemetry,
//! events and the site go out as the contract of docs/telemetry.md says.

use patrol_core::{FleetMsg, PROTO};
use serde::{Deserialize, Serialize};
use std::collections::BTreeMap;

pub fn swarm_key(prefix: &str, device: &str) -> String {
    format!("{prefix}/swarm/{device}")
}
pub fn telemetry_key(prefix: &str, device: &str) -> String {
    format!("{prefix}/telemetry/{device}")
}
pub fn event_key(prefix: &str, device: &str) -> String {
    format!("{prefix}/event/{device}")
}
pub fn site_key(prefix: &str) -> String {
    format!("{prefix}/site")
}
/// A person's hand on a drone of the kinematic backend: `{"human": true}` takes it over,
/// `{"human": false}` gives it back (a stand-in for the mode switch of a real autopilot).
pub fn control_key(prefix: &str, device: &str) -> String {
    format!("{prefix}/control/{device}")
}

/// The state of one pad, as its hub sees it.
#[derive(Clone, Debug, PartialEq, Serialize, Deserialize)]
pub struct PadState {
    /// 1..
    pub pad: u8,
    /// The drone that holds the pad (on it, or reserved for its landing).
    pub drone: Option<u8>,
    pub landed: bool,
    pub charging: bool,
    /// The charge is done; the drone may take off.
    pub full: bool,
    /// When the drone touched down (sim seconds, sender's clock).
    pub since: Option<f64>,
}

/// What a hub gossips, twice a second.
#[derive(Clone, Debug, PartialEq, Serialize, Deserialize)]
pub struct HubMsg {
    pub hub: u8,
    pub t: f64,
    pub charge_s: f64,
    pub pads: Vec<PadState>,
}

/// One gossip message. Times inside are sim seconds on the sender's clock:
/// `t_sim = (unix − epoch) × scale`. The receiver moves them onto its own clock.
#[derive(Clone, Debug, PartialEq, Serialize, Deserialize)]
pub struct Envelope {
    pub proto: u16,
    pub device: String,
    /// The process's start, unix microseconds: a restarted brain is a new boot and its `seq` starts again.
    pub boot: u64,
    /// Counts this sender's envelopes within one boot.
    pub seq: u64,
    pub epoch: f64,
    /// Sim seconds per wall second. Peers on another scale cannot share a clock and are ignored.
    pub scale: f64,
    /// A person flies this drone.
    #[serde(default)]
    pub human: bool,
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub msg: Option<FleetMsg>,
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub hub: Option<HubMsg>,
}

#[derive(Clone, Copy, Debug)]
struct Track {
    boot: u64,
    seq: u64,
    out_seq: u32,
    /// The epoch the sender's latest accepted message came with (a process's epoch never changes within a boot).
    epoch: Option<f64>,
}

/// Why messages were dropped on the way in.
#[derive(Clone, Debug, Default, PartialEq, Serialize)]
pub struct Dropped {
    pub proto: u32,
    pub scale: u32,
    /// Older than one already taken (duplicate, reordered, or from a previous boot).
    pub stale: u32,
    /// Another process with this device's own name (a configuration error).
    pub same_name: u32,
    /// A number that is not finite or lies outside what a drone can say ([`MAX_TIME_S`], [`MAX_POS_M`]…), a boot that
    /// lies in the future, or an epoch that moved within a boot.
    pub invalid: u32,
    /// A device that speaks for another one: a drone message whose `from` is not the drone `d<from>` that sent it, or a hub
    /// part from a device that is not named `hub-…`.
    pub foreign: u32,
}

/// How far ahead of this machine's clock a sender's `boot` (its start, unix µs) may be: the clocks of two machines of
/// one swarm differ by seconds, not by more than this. A `boot` beyond it would make the real sender of the name
/// "older" than the forgery for good.
const BOOT_AHEAD_US: u64 = 600_000_000;
/// The largest sim time (seconds, on a sender's clock) a message may carry: about thirty years, far beyond any run.
pub const MAX_TIME_S: f64 = 1e9;
/// The largest difference between two processes' epochs (unix seconds): the epoch itself is of the order of 1.7e9.
const MAX_EPOCH_SKEW_S: f64 = 1e10;
/// How many senders a gate keeps the order of; a device name beyond that is dropped (the names of hubs are free text).
const MAX_TRACKS: usize = 512;
/// The largest coordinate (metres) a message may carry: the site is a few kilometres wide.
pub const MAX_POS_M: f64 = 1e6;
/// The largest cost or charge time a message may carry, in the unit of the field.
const MAX_SPAN: f64 = 1e6;

fn within(v: f64, limit: f64) -> bool {
    v.is_finite() && v.abs() <= limit
}

/// Whether every number of the envelope is finite and in the range a drone or a hub can mean. (A peer's `NaN` cannot
/// come in JSON, but `1e308` can, and it turns into infinity the moment a time is moved onto another clock.)
fn sane(e: &Envelope) -> bool {
    let battery = |b: f64| b.is_finite() && (-1.0..=2.0).contains(&b);
    if let Some(m) = &e.msg {
        let sector = m.sector.as_ref().is_none_or(|c| {
            within(c.since, MAX_TIME_S) && within(c.cost, MAX_SPAN) && battery(c.battery)
        });
        let pad = m
            .pad
            .as_ref()
            .is_none_or(|c| within(c.since, MAX_TIME_S) && battery(c.battery));
        if !(within(m.t, MAX_TIME_S)
            && m.pos.iter().all(|v| within(*v, MAX_POS_M))
            && battery(m.battery)
            && sector
            && pad
            && m.leave_by.is_none_or(|l| within(l, MAX_TIME_S)))
        {
            return false;
        }
    }
    if let Some(h) = &e.hub {
        if !(within(h.t, MAX_TIME_S)
            && within(h.charge_s, MAX_SPAN)
            && h.pads
                .iter()
                .all(|p| p.since.is_none_or(|s| within(s, MAX_TIME_S))))
        {
            return false;
        }
    }
    true
}

/// The gate between the network and the brain: drops what it cannot use, keeps every sender's
/// messages in order across restarts, and moves their times onto this process's clock.
pub struct Inbound {
    me: String,
    my_boot: u64,
    epoch: f64,
    scale: f64,
    tracks: BTreeMap<String, Track>,
    pub dropped: Dropped,
}

impl Inbound {
    pub fn new(me: &str, my_boot: u64, epoch: f64, scale: f64) -> Inbound {
        Inbound {
            me: me.into(),
            my_boot,
            epoch,
            scale,
            tracks: BTreeMap::new(),
            dropped: Dropped::default(),
        }
    }

    /// The envelope on this process's clock, or None if it is to be dropped. A drone's
    /// `msg.seq` is renumbered per sender so that it only grows, also across the sender's restarts
    /// (the brain takes a message only if its seq is above the last one it took).
    pub fn accept(&mut self, e: Envelope) -> Option<Envelope> {
        let wall_us = std::time::SystemTime::now()
            .duration_since(std::time::UNIX_EPOCH)
            .map_or(0, |d| d.as_micros() as u64);
        self.accept_at(e, wall_us)
    }

    /// [`Inbound::accept`] at a given wall time (unix µs).
    ///
    /// The gate does not authenticate anyone (the Zenoh plane has none: docs/brain.md), but it holds a sender to what
    /// it can be: a drone speaks for itself only (`d<from>`), a hub part comes from a `hub-…` device, numbers are
    /// finite and in range, `boot` is not in the future and a process's `epoch` does not change while it runs.
    /// Nothing of the design sends one device's state through another (no relaying: every process gossips its own
    /// state, and a restarted hub or drone is heard again from the next message), so no honest message is lost by this.
    pub fn accept_at(&mut self, mut e: Envelope, wall_us: u64) -> Option<Envelope> {
        if e.proto != PROTO {
            self.dropped.proto += 1;
            return None;
        }
        if e.device == self.me {
            if e.boot != self.my_boot {
                self.dropped.same_name += 1;
            }
            return None;
        }
        // Written so that a NaN scale is dropped too.
        let off = (e.scale - self.scale).abs();
        if off.is_nan() || off > 1e-9 * self.scale.max(1.0) {
            self.dropped.scale += 1;
            return None;
        }
        let speaks_for_itself = match (&e.msg, &e.hub) {
            (Some(m), _) if drone_id(&e.device) != Some(m.from) => false,
            (_, Some(_)) => e.device.starts_with("hub-"),
            _ => true,
        };
        if !speaks_for_itself {
            self.dropped.foreign += 1;
            return None;
        }
        if e.boot > wall_us.saturating_add(BOOT_AHEAD_US)
            || !within(e.epoch - self.epoch, MAX_EPOCH_SKEW_S)
            || !sane(&e)
        {
            self.dropped.invalid += 1;
            return None;
        }
        if self.tracks.len() >= MAX_TRACKS && !self.tracks.contains_key(&e.device) {
            self.dropped.invalid += 1;
            return None;
        }
        let seq = e.seq;
        let tr = self.tracks.entry(e.device.clone()).or_insert(Track {
            boot: 0,
            seq: 0,
            out_seq: 0,
            epoch: None,
        });
        let newer = e.boot > tr.boot || (e.boot == tr.boot && seq > tr.seq);
        if !newer {
            self.dropped.stale += 1;
            return None;
        }
        if e.boot == tr.boot && tr.epoch.is_some_and(|p| (e.epoch - p).abs() > 1.0) {
            self.dropped.invalid += 1;
            return None;
        }
        tr.boot = e.boot;
        tr.seq = seq;
        tr.epoch = Some(e.epoch);
        tr.out_seq += 1;
        let shift = (e.epoch - self.epoch) * self.scale;
        if let Some(m) = e.msg.as_mut() {
            m.seq = tr.out_seq;
            m.t += shift;
            if let Some(c) = m.sector.as_mut() {
                c.since += shift;
            }
            if let Some(c) = m.pad.as_mut() {
                c.since += shift;
            }
            if let Some(l) = m.leave_by.as_mut() {
                *l += shift;
            }
        }
        if let Some(h) = e.hub.as_mut() {
            h.t += shift;
            for p in h.pads.iter_mut() {
                if let Some(s) = p.since.as_mut() {
                    *s += shift;
                }
            }
        }
        e.epoch = self.epoch;
        Some(e)
    }
}

/// The device name of drone `id`: d1, d2, …
pub fn drone_name(id: u8) -> String {
    format!("d{id}")
}

/// The drone id in a device name (`d3` → 3).
pub fn drone_id(name: &str) -> Option<u8> {
    name.strip_prefix('d')?.parse().ok().filter(|i| *i > 0)
}

/// The device name of a hub: `hub-<name in site.json>`.
pub fn hub_name(site_name: &str) -> String {
    format!("hub-{site_name}")
}

#[cfg(test)]
mod tests {
    use super::*;
    use patrol_core::{PadClaim, Phase, SectorClaim};

    fn env(device: &str, boot: u64, seq: u32, epoch: f64, t: f64) -> Envelope {
        Envelope {
            proto: PROTO,
            device: device.into(),
            boot,
            seq: seq as u64,
            epoch,
            scale: 10.0,
            human: false,
            msg: Some(FleetMsg {
                proto: PROTO,
                brain: "v2-stale-greedy".into(),
                from: drone_id(device).unwrap_or(9),
                seq,
                t,
                phase: Phase::Patrol,
                pos: [1.0, 2.0, 3.0],
                battery: 0.5,
                surveying: true,
                sector: Some(SectorClaim {
                    sector: 2,
                    owned: true,
                    since: t - 5.0,
                    cost: 1.0,
                    battery: 0.9,
                }),
                pad: Some(PadClaim {
                    hub: 0,
                    landed: false,
                    since: t - 50.0,
                    battery: 0.9,
                }),
                leave_by: Some(t + 100.0),
            }),
            hub: None,
        }
    }

    #[test]
    fn times_move_onto_the_receivers_clock() {
        let mut a = Inbound::new("d1", 1, 1000.0, 10.0);
        // The sender started 2 s of wall time later: its sim time 30 is our 50.
        let got = a.accept(env("d2", 5, 1, 1002.0, 30.0)).unwrap();
        let m = got.msg.unwrap();
        assert_eq!(m.t, 50.0);
        assert_eq!(m.sector.unwrap().since, 45.0);
        assert_eq!(m.pad.unwrap().since, 0.0);
        assert_eq!(m.leave_by, Some(150.0));
    }

    #[test]
    fn order_is_kept_per_sender_and_across_its_restarts() {
        let mut a = Inbound::new("d1", 1, 0.0, 10.0);
        assert_eq!(
            a.accept(env("d2", 5, 7, 0.0, 1.0))
                .unwrap()
                .msg
                .unwrap()
                .seq,
            1
        );
        assert!(a.accept(env("d2", 5, 7, 0.0, 1.0)).is_none(), "a duplicate");
        assert!(a.accept(env("d2", 5, 6, 0.0, 0.5)).is_none(), "reordered");
        assert_eq!(
            a.accept(env("d2", 5, 8, 0.0, 1.5))
                .unwrap()
                .msg
                .unwrap()
                .seq,
            2
        );
        // d2 restarts: its seq starts again at 1, the brain still sees a growing seq.
        assert_eq!(
            a.accept(env("d2", 6, 1, 0.0, 9.0))
                .unwrap()
                .msg
                .unwrap()
                .seq,
            3
        );
        assert!(
            a.accept(env("d2", 5, 9, 0.0, 2.0)).is_none(),
            "late mail of the old boot"
        );
        assert_eq!(a.dropped.stale, 3);
    }

    #[test]
    fn foreign_scale_protocol_and_own_name_are_dropped() {
        let mut a = Inbound::new("d1", 1, 0.0, 10.0);
        let mut e = env("d2", 5, 1, 0.0, 1.0);
        e.scale = 20.0;
        assert!(a.accept(e).is_none());
        let mut e = env("d2", 5, 1, 0.0, 1.0);
        e.proto = PROTO + 1;
        assert!(a.accept(e).is_none());
        assert!(
            a.accept(env("d1", 1, 1, 0.0, 1.0)).is_none(),
            "our own echo"
        );
        assert!(
            a.accept(env("d1", 2, 1, 0.0, 1.0)).is_none(),
            "another process with our name"
        );
        assert_eq!(
            a.dropped,
            Dropped {
                proto: 1,
                scale: 1,
                same_name: 1,
                ..Default::default()
            }
        );
    }

    #[test]
    fn the_envelope_is_json_with_proto() {
        let e = env("d2", 5, 1, 0.0, 1.0);
        let j = serde_json::to_string(&e).unwrap();
        assert!(j.starts_with("{\"proto\":1,\"device\":\"d2\""), "{j}");
        assert!(
            serde_json::from_str::<serde_json::Value>(&j)
                .unwrap()
                .get("hub")
                .is_none(),
            "no hub part in a drone's envelope"
        );
        assert_eq!(serde_json::from_str::<Envelope>(&j).unwrap(), e);
        // Unknown fields are ignored.
        let more = j.replacen("{\"proto\":1,", "{\"proto\":1,\"later\":42,", 1);
        assert_eq!(serde_json::from_str::<Envelope>(&more).unwrap(), e);
    }

    #[test]
    fn names_and_ids() {
        assert_eq!(drone_id("d3"), Some(3));
        assert_eq!(drone_id("hub-beach"), None);
        assert_eq!(drone_id("d0"), None);
        assert_eq!(drone_name(4), "d4");
        assert_eq!(hub_name("hill"), "hub-hill");
    }

    fn hub_env(device: &str, boot: u64, seq: u64) -> Envelope {
        Envelope {
            device: device.into(),
            boot,
            seq,
            msg: None,
            hub: Some(HubMsg {
                hub: 0,
                t: 1.0,
                charge_s: 90.0,
                pads: vec![],
            }),
            ..env("d2", 5, 1, 0.0, 1.0)
        }
    }

    #[test]
    fn a_device_speaks_for_itself_only() {
        let mut a = Inbound::new("d1", 1, 0.0, 10.0);
        // d2 says it is d3 (a message of another drone's state under its own name).
        let mut e = env("d2", 5, 1, 0.0, 1.0);
        e.msg.as_mut().unwrap().from = 3;
        assert!(a.accept(e).is_none());
        // A hub part from a drone's name, and a drone message from a hub's name.
        assert!(a
            .accept(Envelope {
                device: "d2".into(),
                ..hub_env("hub-beach", 5, 1)
            })
            .is_none());
        assert!(a
            .accept(Envelope {
                device: "hub-beach".into(),
                ..env("d2", 5, 1, 0.0, 1.0)
            })
            .is_none());
        assert_eq!(a.dropped.foreign, 3);
        // The honest ones go through, and the dropped ones did not use up a sequence number.
        assert!(a.accept(env("d2", 5, 1, 0.0, 1.0)).is_some());
        assert!(a.accept(hub_env("hub-beach", 5, 1)).is_some());
    }

    #[test]
    fn numbers_that_are_not_finite_or_far_out_of_range_are_dropped() {
        let mut a = Inbound::new("d1", 1, 0.0, 10.0);
        type Corrupt = Box<dyn Fn(&mut Envelope)>;
        let bad: Vec<Corrupt> = vec![
            Box::new(|e: &mut Envelope| e.msg.as_mut().unwrap().t = 1e300),
            Box::new(|e: &mut Envelope| e.msg.as_mut().unwrap().t = f64::NAN),
            Box::new(|e: &mut Envelope| e.msg.as_mut().unwrap().pos[1] = 1e308),
            Box::new(|e: &mut Envelope| e.msg.as_mut().unwrap().battery = 7.0),
            Box::new(|e: &mut Envelope| e.msg.as_mut().unwrap().leave_by = Some(f64::INFINITY)),
            Box::new(|e: &mut Envelope| {
                e.msg.as_mut().unwrap().sector.as_mut().unwrap().since = -1e300
            }),
            Box::new(|e: &mut Envelope| {
                e.msg.as_mut().unwrap().sector.as_mut().unwrap().cost = f64::NAN
            }),
            Box::new(|e: &mut Envelope| {
                e.msg.as_mut().unwrap().pad.as_mut().unwrap().battery = f64::NEG_INFINITY
            }),
            // An epoch of 1e300 would turn every time of the message into infinity.
            Box::new(|e: &mut Envelope| e.epoch = 1e300),
            Box::new(|e: &mut Envelope| e.epoch = f64::NAN),
        ];
        for (i, f) in bad.iter().enumerate() {
            let mut e = env("d2", 5, i as u32 + 1, 0.0, 1.0);
            f(&mut e);
            assert!(a.accept(e).is_none(), "case {i}");
        }
        assert_eq!(a.dropped.invalid, 10);
        // A NaN scale is a foreign scale, not a pass.
        let mut e = env("d2", 5, 20, 0.0, 1.0);
        e.scale = f64::NAN;
        assert!(a.accept(e).is_none());
        assert_eq!(a.dropped.scale, 1);
        // A hub part with a time of 1e300.
        let mut h = hub_env("hub-beach", 5, 1);
        h.hub.as_mut().unwrap().t = 1e300;
        assert!(a.accept(h).is_none());
        // None of them used up the sequence numbers of d2: the first honest message is taken whatever came before.
        assert_eq!(
            a.accept(env("d2", 5, 1, 0.0, 1.0)).unwrap().msg.unwrap().t,
            1.0
        );
        assert_eq!(a.dropped.stale, 0);
    }

    #[test]
    fn a_boot_from_the_future_cannot_lock_the_real_sender_out() {
        let mut a = Inbound::new("d1", 1, 0.0, 10.0);
        let now_us = 1_763_590_000_000_000u64;
        assert!(
            a.accept_at(env("d2", u64::MAX, 1, 0.0, 1.0), now_us)
                .is_none(),
            "a boot at the end of time"
        );
        assert!(
            a.accept_at(env("d2", now_us + 3_600_000_000, 1, 0.0, 1.0), now_us)
                .is_none(),
            "an hour ahead"
        );
        assert!(
            a.accept_at(env("d2", now_us - 5_000_000, 1, 0.0, 1.0), now_us)
                .is_some(),
            "the real one, started 5 s ago"
        );
        // A few seconds of difference between two machines' clocks is allowed.
        assert!(a
            .accept_at(env("d3", now_us + 5_000_000, 1, 0.0, 1.0), now_us)
            .is_some());
        assert_eq!(a.dropped.invalid, 2);
    }

    #[test]
    fn a_running_process_does_not_change_its_epoch() {
        let mut a = Inbound::new("d1", 1, 0.0, 10.0);
        assert!(a.accept(env("d2", 5, 1, 100.0, 1.0)).is_some());
        assert!(
            a.accept(env("d2", 5, 2, 100.4, 1.0)).is_some(),
            "rounding is allowed"
        );
        assert!(
            a.accept(env("d2", 5, 3, 5000.0, 1.0)).is_none(),
            "an epoch that moved within one boot"
        );
        assert_eq!(a.dropped.invalid, 1);
        // A restart is a new boot and may come with any epoch.
        assert!(a.accept(env("d2", 6, 1, 5000.0, 1.0)).is_some());
    }

    #[test]
    fn a_gate_keeps_the_order_of_a_limited_number_of_senders() {
        let mut a = Inbound::new("d1", 1, 0.0, 10.0);
        for i in 0..MAX_TRACKS {
            assert!(a.accept(hub_env(&format!("hub-{i}"), 5, 1)).is_some());
        }
        assert!(a.accept(hub_env("hub-one-too-many", 5, 1)).is_none());
        assert!(
            a.accept(hub_env("hub-0", 5, 2)).is_some(),
            "a known sender goes on"
        );
        assert_eq!(a.dropped.invalid, 1);
    }
}
