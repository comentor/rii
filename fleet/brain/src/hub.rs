//! The hub: its pads, who holds them, and the charge timer of every drone on them.
//!
//! The pad auction itself stays in the brains (a reservation is a claim in the drone's gossip,
//! the older one stands). The hub only listens, numbers the pads, times the charge from the
//! moment it sees a drone land, and says when a battery is full. A drone that hears no hub
//! charges on its own timer, so a dead hub process never strands a drone.

use crate::wire::{drone_name, hub_name, Envelope, HubMsg, PadState};
use crate::Event;
use patrol_core::{FleetMsg, PadClaim, Params, Site};
use serde_json::{json, Value};
use std::collections::{BTreeMap, BTreeSet};
use std::sync::Arc;

struct Seen {
    msg: FleetMsg,
    heard_at: f64,
}

pub struct HubCore {
    pub hub: u8,
    pub name: String,
    pads: u8,
    pub charge_s: f64,
    p: Params,
    drones: BTreeMap<u8, Seen>,
    /// When the hub first saw each drone on a pad.
    landed_at: BTreeMap<u8, f64>,
    /// Drones whose full battery the hub has announced.
    told: BTreeSet<u8>,
    /// The pad number each holder got (kept while it holds).
    pad_of: BTreeMap<u8, u8>,
    pub state: Vec<PadState>,
    last_pub: f64,
    overbooked: bool,
    pub events: Vec<Event>,
}

/// The older reservation first, then the one with less charge, then the lower id (patrol-core's order).
fn key(m: &FleetMsg, c: &PadClaim) -> (bool, i64, i64, u8) {
    (
        !c.landed,
        (c.since * 1000.0).round() as i64,
        (c.battery * 1000.0).round() as i64,
        m.from,
    )
}

impl HubCore {
    pub fn new(site: &Arc<Site>, hub: u8, charge_s: f64, p: Params) -> HubCore {
        let h = site.hub(hub);
        HubCore {
            hub,
            name: hub_name(&h.name),
            pads: h.pads,
            charge_s,
            p,
            drones: BTreeMap::new(),
            landed_at: BTreeMap::new(),
            told: BTreeSet::new(),
            pad_of: BTreeMap::new(),
            state: (1..=h.pads)
                .map(|pad| PadState {
                    pad,
                    drone: None,
                    landed: false,
                    charging: false,
                    full: false,
                    since: None,
                })
                .collect(),
            last_pub: f64::NEG_INFINITY,
            overbooked: false,
            events: vec![],
        }
    }

    /// One step at sim time `now`; returns the hub's gossip when it is due (every `pub_period`, or
    /// at once when a pad changed).
    pub fn tick(&mut self, now: f64, inbox: Vec<Envelope>) -> Option<HubMsg> {
        for e in inbox {
            if let Some(m) = e.msg {
                self.drones.insert(
                    m.from,
                    Seen {
                        msg: m,
                        heard_at: now,
                    },
                );
            }
        }
        let timeout = self.p.peer_timeout;
        self.drones.retain(|_, s| now - s.heard_at <= timeout);

        // Each holder with its claim, taken from the message by the filter itself: no `unwrap` on what a peer sent.
        let mut holders: Vec<(&FleetMsg, PadClaim)> = self
            .drones
            .values()
            .filter_map(|s| s.msg.pad.filter(|c| c.hub == self.hub).map(|c| (&s.msg, c)))
            .collect();
        holders.sort_by_key(|(m, c)| key(m, c));
        let landed: Vec<u8> = holders
            .iter()
            .filter(|(_, c)| c.landed)
            .map(|(m, _)| m.from)
            .collect();

        // The charge timer runs from the moment the hub sees the drone land.
        self.landed_at.retain(|id, _| landed.contains(id));
        self.told.retain(|id| landed.contains(id));
        for id in &landed {
            if !self.landed_at.contains_key(id) {
                // A drone already charged as far as a pad charges (`charge_to`, 1.0 unless the profile says less) when first heard
                // (the start, a restarted hub) needs no charge.
                let full = self.drones[id].msg.battery >= self.p.charge_to - 0.001;
                self.landed_at
                    .insert(*id, if full { now - self.charge_s } else { now });
                if full {
                    self.told.insert(*id);
                } else {
                    self.events.push(Event::new(
                        now,
                        "info",
                        "energy.charging",
                        format!(
                            "{} landed on {}: charging for {:.0} s",
                            drone_name(*id),
                            self.name,
                            self.charge_s
                        ),
                        json!({"drone": drone_name(*id)}),
                    ));
                }
            }
        }
        for (id, at) in &self.landed_at {
            if now - at >= self.charge_s && self.told.insert(*id) {
                self.events.push(Event::new(
                    now,
                    "info",
                    "energy.charged",
                    format!("{} is charged on {}", drone_name(*id), self.name),
                    json!({"drone": drone_name(*id)}),
                ));
            }
        }

        // Pad numbers: a holder keeps its number; the others get free ones in reservation order.
        let ids: Vec<u8> = holders.iter().map(|(m, _)| m.from).collect();
        self.pad_of.retain(|id, _| ids.contains(id));
        for id in &ids {
            if !self.pad_of.contains_key(id) {
                if let Some(free) = (1..=self.pads).find(|n| !self.pad_of.values().any(|x| x == n))
                {
                    self.pad_of.insert(*id, free);
                }
            }
        }
        let over = landed.len() > self.pads as usize;
        if over && !self.overbooked {
            self.events.push(Event::new(
                now,
                "warn",
                "auction.pad_overbooked",
                format!(
                    "{} drones stand on the {} pads of {}",
                    landed.len(),
                    self.pads,
                    self.name
                ),
                json!({"landed": landed.iter().map(|i| drone_name(*i)).collect::<Vec<_>>()}),
            ));
        }
        self.overbooked = over;

        let state: Vec<PadState> = (1..=self.pads)
            .map(|pad| {
                let id = self
                    .pad_of
                    .iter()
                    .find(|(_, n)| **n == pad)
                    .map(|(id, _)| *id);
                let landed = id.is_some_and(|i| landed.contains(&i));
                let at = id.and_then(|i| self.landed_at.get(&i)).copied();
                let full = at.is_some_and(|a| now - a >= self.charge_s);
                PadState {
                    pad,
                    drone: id,
                    landed,
                    charging: landed && !full,
                    full,
                    since: at,
                }
            })
            .collect();
        let changed = state != self.state;
        self.state = state;
        if changed || now - self.last_pub >= self.p.pub_period - 1e-9 {
            self.last_pub = now;
            return Some(HubMsg {
                hub: self.hub,
                t: now,
                charge_s: self.charge_s,
                pads: self.state.clone(),
            });
        }
        None
    }

    /// The hub's telemetry (docs/telemetry.md), without `t`.
    pub fn telemetry(&self, cache: &[String]) -> Value {
        json!({
            "proto": rii_proto::CONTRACT_PROTO, "device": self.name, "kind": "hub",
            "pads": self.state.iter().map(|p| json!({
                "pad": p.pad,
                "occupied_by": p.drone.filter(|_| p.landed).map(drone_name),
                "charging": p.charging,
                "reserved_by": p.drone.filter(|_| !p.landed).map(drone_name),
            })).collect::<Vec<_>>(),
            "cache": cache,
            "drones_heard": self.drones.len(), "charge_s": self.charge_s,
        })
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use patrol_core::{PadClaim, Phase, PROTO};

    fn site() -> Arc<Site> {
        twin::load_site(
            &std::path::Path::new(env!("CARGO_MANIFEST_DIR")).join("../../patrol/site-bc"),
        )
        .unwrap()
    }

    fn msg(id: u8, hub: u8, landed: bool, since: f64, battery: f64) -> Envelope {
        Envelope {
            proto: PROTO,
            device: drone_name(id),
            boot: 1,
            seq: 1,
            epoch: 0.0,
            scale: 1.0,
            human: false,
            msg: Some(FleetMsg {
                proto: PROTO,
                brain: "v2-stale-greedy".into(),
                from: id,
                seq: 1,
                t: 0.0,
                phase: if landed {
                    Phase::Charging
                } else {
                    Phase::Return
                },
                pos: [0.0; 3],
                battery,
                surveying: false,
                sector: None,
                pad: Some(PadClaim {
                    hub,
                    landed,
                    since,
                    battery,
                }),
                leave_by: None,
            }),
            hub: None,
        }
    }

    #[test]
    fn the_hub_numbers_pads_and_times_the_charge_from_touchdown() {
        let s = site();
        let mut h = HubCore::new(&s, 0, 90.0, Params::default());
        // d1 stands charged from the start; d2 is on its way (reserved); d3 holds a pad elsewhere.
        let m = h
            .tick(
                0.0,
                vec![
                    msg(1, 0, true, 0.0, 1.0),
                    msg(2, 0, false, 10.0, 0.4),
                    msg(3, 1, false, 5.0, 0.4),
                ],
            )
            .unwrap();
        assert_eq!(
            m.pads
                .iter()
                .map(|p| (p.drone, p.landed, p.full))
                .collect::<Vec<_>>(),
            vec![(Some(1), true, true), (Some(2), false, false)]
        );
        // d2 lands at 100: charging until 190.
        let m = h
            .tick(
                100.0,
                vec![msg(1, 0, true, 0.0, 1.0), msg(2, 0, true, 10.0, 0.25)],
            )
            .unwrap();
        assert_eq!(
            m.pads[1],
            PadState {
                pad: 2,
                drone: Some(2),
                landed: true,
                charging: true,
                full: false,
                since: Some(100.0)
            }
        );
        let m = h
            .tick(
                190.0,
                vec![msg(1, 0, true, 0.0, 1.0), msg(2, 0, true, 10.0, 0.25)],
            )
            .unwrap();
        assert!(m.pads[1].full && !m.pads[1].charging);
        assert!(h.events.iter().any(|e| e.kind == "energy.charged"));
        let t = h.telemetry(&["abc".into()]);
        assert_eq!(t["pads"][1]["occupied_by"], "d2");
        assert_eq!(t["kind"], "hub");
    }

    #[test]
    fn three_drones_on_two_pads_are_an_overbooking_and_a_silent_drone_is_forgotten() {
        let s = site();
        let mut h = HubCore::new(&s, 1, 90.0, Params::default());
        h.tick(
            0.0,
            vec![
                msg(1, 1, true, 0.0, 0.5),
                msg(2, 1, true, 1.0, 0.5),
                msg(3, 1, true, 2.0, 0.5),
            ],
        );
        assert!(h.events.iter().any(|e| e.kind == "auction.pad_overbooked"));
        // Nobody heard for longer than the liveness window: the pads are free.
        let m = h.tick(6.0, vec![]).unwrap();
        assert!(m.pads.iter().all(|p| p.drone.is_none()));
    }

    #[test]
    fn a_drone_charged_to_the_pads_limit_is_full_when_first_heard() {
        let s = site();
        // A pad that charges to 50 % (a short-sortie profile): a drone standing there at 50 % needs no charge.
        let mut h = HubCore::new(
            &s,
            0,
            90.0,
            Params {
                charge_to: 0.5,
                ..Params::default()
            },
        );
        let m = h.tick(0.0, vec![msg(1, 0, true, 0.0, 0.5)]).unwrap();
        assert!(m.pads[0].full && !m.pads[0].charging);
        // At full charge limit 1.0 the same drone, at 50 %, still has to charge.
        let mut h = HubCore::new(&s, 0, 90.0, Params::default());
        let m = h.tick(0.0, vec![msg(1, 0, true, 0.0, 0.5)]).unwrap();
        assert!(m.pads[0].charging && !m.pads[0].full);
    }
}
