//! The drone's brain as a process: one per drone, no central server (docs/brain.md).
//!
//! - [`drone::DroneCore`] runs the unchanged [`patrol_core::Brain`] in the same order as the twin
//!   does, on a [`vehicle::Vehicle`] (the twin's point mass in-process, or PX4 over MAVLink).
//! - [`hub::HubCore`] is the hub: pads, the charge timer, pad reservations as the hub sees them.
//! - [`net`] carries the gossip, the telemetry and the events over Zenoh ([`wire`] is the schema).

pub mod detector;
pub mod drone;
pub mod hub;
pub mod net;
pub mod params;
pub mod px4;
pub mod vehicle;
pub mod wire;

use serde_json::Value;
use std::time::{SystemTime, UNIX_EPOCH};

/// The decision step, sim seconds: the twin's step.
pub const DT: f64 = 0.1;

/// The sim clock of a process: `sim = (unix − epoch) × scale`. Processes that share the epoch
/// share the step grid (and the gusts); others are moved onto it by [`wire::Inbound`].
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Clock {
    pub epoch: f64,
    pub scale: f64,
}

impl Clock {
    pub fn sim(&self, unix: f64) -> f64 {
        (unix - self.epoch) * self.scale
    }
    pub fn unix(&self, sim: f64) -> f64 {
        self.epoch + sim / self.scale
    }
}

pub fn unix_now() -> f64 {
    SystemTime::now()
        .duration_since(UNIX_EPOCH)
        .map(|d| d.as_secs_f64())
        .unwrap_or(0.0)
}

/// Something that changed on a device, for `rii/event/<device>` (docs/telemetry.md).
#[derive(Clone, Debug, PartialEq)]
pub struct Event {
    /// Sim seconds; the publisher turns it into unix time.
    pub sim_t: f64,
    pub level: &'static str,
    pub kind: &'static str,
    pub text: String,
    pub data: Value,
}

impl Event {
    pub fn new(
        sim_t: f64,
        level: &'static str,
        kind: &'static str,
        text: impl Into<String>,
        data: Value,
    ) -> Event {
        Event {
            sim_t,
            level,
            kind,
            text: text.into(),
            data,
        }
    }
}

pub fn round1(v: f64) -> f64 {
    (v * 10.0).round() / 10.0
}
pub fn round3(v: f64) -> f64 {
    (v * 1000.0).round() / 1000.0
}
pub fn round4(v: f64) -> f64 {
    (v * 10000.0).round() / 10000.0
}
