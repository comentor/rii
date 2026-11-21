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
        Inbound { me: me.into(), my_boot, epoch, scale, tracks: BTreeMap::new(), dropped: Dropped::default() }
    }

    /// The envelope on this process's clock, or None if it is to be dropped. A drone's
    /// `msg.seq` is renumbered per sender so that it only grows, also across the sender's restarts
    /// (the brain takes a message only if its seq is above the last one it took).
    pub fn accept(&mut self, mut e: Envelope) -> Option<Envelope> {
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
        if (e.scale - self.scale).abs() > 1e-9 * self.scale.max(1.0) {
            self.dropped.scale += 1;
            return None;
        }
        let seq = e.seq;
        let tr = self.tracks.entry(e.device.clone()).or_insert(Track { boot: 0, seq: 0, out_seq: 0 });
        let newer = e.boot > tr.boot || (e.boot == tr.boot && seq > tr.seq);
        if !newer {
            self.dropped.stale += 1;
            return None;
        }
        tr.boot = e.boot;
        tr.seq = seq;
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
                sector: Some(SectorClaim { sector: 2, owned: true, since: t - 5.0, cost: 1.0, battery: 0.9 }),
                pad: Some(PadClaim { hub: 0, landed: false, since: t - 50.0, battery: 0.9 }),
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
        assert_eq!(a.accept(env("d2", 5, 7, 0.0, 1.0)).unwrap().msg.unwrap().seq, 1);
        assert!(a.accept(env("d2", 5, 7, 0.0, 1.0)).is_none(), "a duplicate");
        assert!(a.accept(env("d2", 5, 6, 0.0, 0.5)).is_none(), "reordered");
        assert_eq!(a.accept(env("d2", 5, 8, 0.0, 1.5)).unwrap().msg.unwrap().seq, 2);
        // d2 restarts: its seq starts again at 1, the brain still sees a growing seq.
        assert_eq!(a.accept(env("d2", 6, 1, 0.0, 9.0)).unwrap().msg.unwrap().seq, 3);
        assert!(a.accept(env("d2", 5, 9, 0.0, 2.0)).is_none(), "late mail of the old boot");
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
        assert!(a.accept(env("d1", 1, 1, 0.0, 1.0)).is_none(), "our own echo");
        assert!(a.accept(env("d1", 2, 1, 0.0, 1.0)).is_none(), "another process with our name");
        assert_eq!(a.dropped, Dropped { proto: 1, scale: 1, stale: 0, same_name: 1 });
    }

    #[test]
    fn the_envelope_is_json_with_proto() {
        let e = env("d2", 5, 1, 0.0, 1.0);
        let j = serde_json::to_string(&e).unwrap();
        assert!(j.starts_with("{\"proto\":1,\"device\":\"d2\""), "{j}");
        assert!(serde_json::from_str::<serde_json::Value>(&j).unwrap().get("hub").is_none(), "no hub part in a drone's envelope");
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
}
