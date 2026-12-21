//! The px4 backend against synthetic MAVLink: a scripted PX4 that answers the way PX4 SITL
//! answers on its onboard link (modes, arming, landed state, local position around its origin).
//! These tests fly nothing: the PX4 here is a stand-in. What was flown on a real PX4 (SITL, not a flight controller) is
//! in docs/brain.md, «The px4 backend».

use super::*;
use std::net::UdpSocket;
use std::time::Duration;

fn site() -> Arc<Site> {
    twin::load_site(&std::path::Path::new(env!("CARGO_MANIFEST_DIR")).join("../../patrol/site-bc"))
        .unwrap()
}

fn bay() -> Bay {
    let p = std::path::Path::new(env!("CARGO_MANIFEST_DIR")).join("../../sim/world/bc/bc.json");
    let mut b = Bay::load(&p, None).unwrap();
    // As main.rs does: the world's pads are shifted into the site's frame by the beach hub.
    let s = site();
    b.align_site("beach", s.hubs[0].x, s.hubs[0].y).unwrap();
    b
}

const OFFBOARD: u32 = (MAIN_OFFBOARD as u32) << 16;
const POSCTL: u32 = (MAIN_POSCTL as u32) << 16;
const LOITER: u32 = ((MAIN_AUTO as u32) << 16) | ((SUB_LOITER as u32) << 24);
const LAND: u32 = ((MAIN_AUTO as u32) << 16) | ((SUB_LAND as u32) << 24);
/// Where PX4 SITL booted: the beach pad (its local frame's origin).
const REF: (f64, f64) = (49.17644445862442, -123.94123875519287);

/// A scripted PX4: what the brain sent, what PX4 says next, and the wall clock.
struct Fake {
    rx: Rx,
    out: Arc<Mutex<Vec<MavMessage>>>,
    clock: Arc<Mutex<f64>>,
    mode: u32,
    armed: bool,
    landed: MavLandedState,
    ned: [f64; 3],
}

impl Fake {
    fn new() -> (Fake, Px4) {
        let rx: Rx = Arc::new(Mutex::new(vec![]));
        let out = Arc::new(Mutex::new(vec![]));
        let clock = Arc::new(Mutex::new(100.0));
        let (o, c) = (out.clone(), clock.clone());
        let tx: Tx = Box::new(move |m: &MavMessage| o.lock().unwrap().push(m.clone()));
        let wall = Box::new(move || *c.lock().unwrap());
        let cfg = Px4Cfg {
            params: Params::default(),
            bay: bay(),
            charge_s: 90.0,
            min_agl: 30.0,
            battery_from_px4: false,
            target_system: 1,
            link_timeout_s: 3.0,
            pos_timeout_s: 3.0,
        };
        let px4 = Px4::new(cfg, site(), 1, rx.clone(), tx, wall);
        (
            Fake {
                rx,
                out,
                clock,
                mode: POSCTL,
                armed: false,
                landed: MavLandedState::MAV_LANDED_STATE_ON_GROUND,
                ned: [0.0; 3],
            },
            px4,
        )
    }

    fn push(&self, m: MavMessage) {
        self.rx.lock().unwrap().push((
            MavHeader {
                system_id: 1,
                component_id: 1,
                sequence: 0,
            },
            m,
        ));
    }

    /// One telemetry burst, as PX4 streams it.
    fn say(&self) {
        let mut base = MavModeFlag::MAV_MODE_FLAG_CUSTOM_MODE_ENABLED;
        if self.armed {
            base |= MavModeFlag::MAV_MODE_FLAG_SAFETY_ARMED;
        }
        self.push(MavMessage::HEARTBEAT(HEARTBEAT_DATA {
            custom_mode: self.mode,
            mavtype: MavType::MAV_TYPE_QUADROTOR,
            autopilot: MavAutopilot::MAV_AUTOPILOT_PX4,
            base_mode: base,
            system_status: MavState::MAV_STATE_STANDBY,
            mavlink_version: 3,
        }));
        let [x, y, z] = self.ned;
        self.push(MavMessage::LOCAL_POSITION_NED(LOCAL_POSITION_NED_DATA {
            time_boot_ms: 0,
            x: x as f32,
            y: y as f32,
            z: z as f32,
            vx: 0.0,
            vy: 0.0,
            vz: 0.0,
        }));
        self.push(MavMessage::EXTENDED_SYS_STATE(EXTENDED_SYS_STATE_DATA {
            landed_state: self.landed,
            ..Default::default()
        }));
        self.push(MavMessage::BATTERY_STATUS(BATTERY_STATUS_DATA {
            battery_remaining: 77,
            ..Default::default()
        }));
    }

    fn origin(&self) {
        self.push(MavMessage::GPS_GLOBAL_ORIGIN(GPS_GLOBAL_ORIGIN_DATA {
            latitude: (REF.0 * 1e7).round() as i32,
            longitude: (REF.1 * 1e7).round() as i32,
            altitude: 3643,
        }));
    }

    fn tick(&self, s: f64) {
        *self.clock.lock().unwrap() += s;
    }

    fn sent(&self) -> Vec<MavMessage> {
        std::mem::take(&mut *self.out.lock().unwrap())
    }
}

fn commands(v: &[MavMessage]) -> Vec<(MavCmd, [f32; 2])> {
    v.iter()
        .filter_map(|m| match m {
            MavMessage::COMMAND_LONG(c) => Some((c.command, [c.param1, c.param2])),
            _ => None,
        })
        .collect()
}

fn setpoints(v: &[MavMessage]) -> Vec<SET_POSITION_TARGET_LOCAL_NED_DATA> {
    v.iter()
        .filter_map(|m| match m {
            MavMessage::SET_POSITION_TARGET_LOCAL_NED(s) => Some(s.clone()),
            _ => None,
        })
        .collect()
}

/// One decision step: PX4 talks, the brain polls and applies `cmd`, 0.1 s pass.
fn step(f: &Fake, v: &mut Px4, cmd: &Command) -> (Applied, Vec<MavMessage>) {
    f.say();
    v.poll(0.0);
    let a = v.apply(0.0, 0.1, cmd);
    f.tick(0.1);
    (a, f.sent())
}

#[test]
fn px4_modes_decode() {
    assert_eq!(px4_mode(OFFBOARD), (MAIN_OFFBOARD, 0));
    assert_eq!(px4_mode(LOITER), (MAIN_AUTO, SUB_LOITER));
    assert_eq!(mode_name(POSCTL), "POSCTL");
    assert_eq!(mode_name(LAND), "AUTO_LAND");
    assert_eq!(mode_name(1 << 16), "MANUAL");
}

#[test]
fn a_mavlink2_frame_reads_back_as_written() {
    let mut buf = vec![];
    let h = MavHeader {
        system_id: 1,
        component_id: 1,
        sequence: 7,
    };
    let m = MavMessage::GLOBAL_POSITION_INT(GLOBAL_POSITION_INT_DATA {
        lat: 474021533,
        lon: 85527214,
        alt: 74699,
        relative_alt: 60000,
        ..Default::default()
    });
    mavlink::write_v2_msg(&mut buf, h, &m).unwrap();
    let mut r = mavlink::MavlinkReader::new(&buf[..]);
    let (h2, m2) = r.read_any_message::<MavMessage>().unwrap();
    assert_eq!((h2.system_id, h2.component_id, h2.sequence), (1, 1, 7));
    let mut heard = Heard {
        sysid: Some(1),
        ..Heard::default()
    };
    heard.feed(&h2, &m2, 0.0);
    let g = heard.global.unwrap();
    assert!(
        (g[0] - 47.4021533).abs() < 1e-9
            && (g[2] - 74.699).abs() < 1e-9
            && (g[3] - 60.0).abs() < 1e-9
    );
}

#[test]
fn messages_from_anyone_but_the_autopilot_are_ignored() {
    let mut h = Heard::default();
    let gcs = MavHeader {
        system_id: 255,
        component_id: 190,
        sequence: 0,
    };
    let hb = MavMessage::HEARTBEAT(HEARTBEAT_DATA {
        custom_mode: POSCTL,
        autopilot: MavAutopilot::MAV_AUTOPILOT_INVALID,
        ..Default::default()
    });
    h.feed(&gcs, &hb, 1.0);
    assert!(h.sysid.is_none() && h.at.is_none());
    let ap = MavHeader {
        system_id: 3,
        component_id: 1,
        sequence: 0,
    };
    let hb = MavMessage::HEARTBEAT(HEARTBEAT_DATA {
        custom_mode: POSCTL,
        autopilot: MavAutopilot::MAV_AUTOPILOT_PX4,
        ..Default::default()
    });
    h.feed(&ap, &hb, 2.0);
    assert_eq!(h.sysid, Some(3));
    // A camera on the same system is not the autopilot.
    let cam = MavHeader {
        system_id: 3,
        component_id: 100,
        sequence: 0,
    };
    h.feed(
        &cam,
        &MavMessage::LOCAL_POSITION_NED(LOCAL_POSITION_NED_DATA {
            x: 9.0,
            ..Default::default()
        }),
        3.0,
    );
    assert!(h.local.is_none());
}

#[test]
fn a_position_with_a_nan_in_it_is_dropped_and_the_last_good_one_stays() {
    let mut h = Heard::default();
    let ap = MavHeader {
        system_id: 1,
        component_id: 1,
        sequence: 0,
    };
    h.feed(
        &ap,
        &MavMessage::HEARTBEAT(HEARTBEAT_DATA {
            autopilot: MavAutopilot::MAV_AUTOPILOT_PX4,
            ..Default::default()
        }),
        1.0,
    );
    let at = |x: f32, vz: f32| {
        MavMessage::LOCAL_POSITION_NED(LOCAL_POSITION_NED_DATA {
            x,
            y: 2.0,
            z: -3.0,
            vx: 0.0,
            vy: 0.0,
            vz,
            ..Default::default()
        })
    };
    h.feed(&ap, &at(5.0, 0.5), 2.0);
    assert_eq!(h.local, Some([5.0, 2.0, -3.0, 0.0, 0.0, 0.5]));
    // PX4 says NaN while its estimate is invalid (or infinity): the sample is not taken, the link is still alive.
    h.feed(&ap, &at(f32::NAN, 0.5), 3.0);
    h.feed(&ap, &at(6.0, f32::INFINITY), 4.0);
    assert_eq!(h.local, Some([5.0, 2.0, -3.0, 0.0, 0.0, 0.5]));
    assert_eq!(h.at, Some(4.0));
    // The next good sample is taken as before.
    h.feed(&ap, &at(7.0, 0.0), 5.0);
    assert_eq!(h.local.map(|l| l[0]), Some(7.0));
}

#[test]
fn the_corridor_floor_follows_the_highest_ground_under_the_leg() {
    let s = site();
    let hill = s.hubs[1].clone();
    let beach = s.hubs[0].clone();
    let top = corridor_max(&s, (beach.x, beach.y), (hill.x, hill.y));
    assert!(top >= s.ground(hill.x, hill.y) && top >= s.ground(beach.x, beach.y));
    // Every cell on the straight line is at most that high.
    for i in 0..=100 {
        let f = i as f64 / 100.0;
        assert!(
            s.ground(
                beach.x + (hill.x - beach.x) * f,
                beach.y + (hill.y - beach.y) * f
            ) <= top
        );
    }
}

/// Not a flight: the whole sortie against the scripted PX4.
#[test]
fn a_sortie_against_a_scripted_px4_with_a_person_taking_over_and_handing_back() {
    let (mut f, mut v) = Fake::new();
    let s = site();

    // Nothing heard yet: a heartbeat goes out, nothing else.
    v.poll(0.0);
    let st = v.state();
    assert!(!st.ready && st.link == "waiting");
    assert!(matches!(f.sent()[..], [MavMessage::HEARTBEAT(_)]));

    // PX4 talks: the brain asks for the streams and the origin, then knows where it stands.
    let (_, out) = step(&f, &mut v, &Command::Idle);
    let c = commands(&out);
    assert!(
        c.iter()
            .filter(|(k, _)| *k == MavCmd::MAV_CMD_SET_MESSAGE_INTERVAL)
            .count()
            == STREAMS.len()
    );
    assert!(c
        .iter()
        .any(|(k, p)| *k == MavCmd::MAV_CMD_REQUEST_MESSAGE && p[0] == 49.0));
    assert!(!v.state().ready, "no origin yet");
    f.origin();
    let (a, out) = step(&f, &mut v, &Command::Idle);
    assert_eq!(a, Applied::default());
    assert!(
        setpoints(&out).is_empty(),
        "no setpoints on the ground while idle"
    );
    let st = v.state();
    assert!(st.ready && st.link == "ok" && st.control == Control::Brain);
    assert_eq!(st.landed, Some(0), "standing on the beach pad");
    let beach = &site().hubs[0];
    assert!(
        (st.pos[0] - beach.x).abs() < 0.5
            && (st.pos[1] - beach.y).abs() < 0.5
            && (st.pos[2] - 3.643).abs() < 1e-3
    );
    assert_eq!(st.battery, 1.0, "the patrol's energy model, not PX4's 77 %");

    // Take-off: ten setpoints, then OFFBOARD is asked; armed once PX4 is in OFFBOARD.
    let mut asked_mode = false;
    for _ in 0..12 {
        let (_, out) = step(&f, &mut v, &Command::Takeoff { agl: 60.0 });
        let sp = setpoints(&out);
        assert_eq!(sp.len(), 1);
        let (w, here) = (f.bay_world(&sp[0]), v.state().pos);
        assert!(
            (w[2] - v.leg_z((here[0], here[1]), (here[0], here[1]), 60.0)).abs() < 1e-3
                && w[2] > here[2] + 30.0,
            "straight up: {w:?}"
        );
        assert!((w[0] - here[0]).abs() < 0.01 && (w[1] - here[1]).abs() < 0.01);
        asked_mode |= commands(&out)
            .iter()
            .any(|(k, p)| *k == MavCmd::MAV_CMD_DO_SET_MODE && p == &[1.0, 6.0]);
    }
    assert!(asked_mode);
    f.mode = OFFBOARD;
    let (_, out) = step(&f, &mut v, &Command::Takeoff { agl: 60.0 });
    assert!(commands(&out)
        .iter()
        .any(|(k, p)| *k == MavCmd::MAV_CMD_COMPONENT_ARM_DISARM && p[0] == 1.0));
    f.armed = true;
    step(&f, &mut v, &Command::Takeoff { agl: 60.0 });
    f.landed = MavLandedState::MAV_LANDED_STATE_IN_AIR;
    f.ned = [0.0, 0.0, -60.0];
    let (a, _) = step(&f, &mut v, &Command::Takeoff { agl: 60.0 });
    assert!(a.took_off);
    assert_eq!(v.state().landed, None);

    // A leg to the hill, asked 5 m low: the setpoint keeps 30 m over the highest ground of the leg.
    let hill = s.hubs[1].clone();
    let (_, out) = step(
        &f,
        &mut v,
        &Command::Goto {
            x: hill.x,
            y: hill.y,
            agl: 5.0,
        },
    );
    let sp = &setpoints(&out)[0];
    let w = f.bay_world(sp);
    let here = v.state().pos;
    let floor = corridor_max(&s, (here[0], here[1]), (hill.x, hill.y)) + 30.0;
    assert!(w[2] >= floor - 1e-3, "{} < {floor}", w[2]);
    // The carrot lies on the leg, ahead, and the feed-forward points along it (NED: x north, y east).
    let (dx, dy) = (hill.x - here[0], hill.y - here[1]);
    let d = (dx * dx + dy * dy).sqrt();
    assert!(((w[0] - here[0]) * dx + (w[1] - here[1]) * dy) / d > 25.0);
    assert!((sp.vy as f64 * dy - sp.vx as f64 * dx).abs() / d < 0.01 && sp.vx > 0.0 && sp.vy > 0.0);
    let b0 = v.state().battery;
    for _ in 0..50 {
        step(
            &f,
            &mut v,
            &Command::Goto {
                x: hill.x,
                y: hill.y,
                agl: 60.0,
            },
        );
    }
    assert!(v.state().battery < b0, "the energy model drains in the air");

    // A person switches to Position mode: the brain lets go and only watches.
    f.mode = POSCTL;
    let (_, out) = step(
        &f,
        &mut v,
        &Command::Goto {
            x: hill.x,
            y: hill.y,
            agl: 60.0,
        },
    );
    let st = v.state();
    assert_eq!(st.control, Control::Human);
    assert_eq!(st.control_note, "mode POSCTL");
    assert!(setpoints(&out).is_empty());
    for _ in 0..20 {
        let (_, out) = step(
            &f,
            &mut v,
            &Command::Goto {
                x: hill.x,
                y: hill.y,
                agl: 60.0,
            },
        );
        assert!(
            setpoints(&out).is_empty()
                && commands(&out)
                    .iter()
                    .all(|(k, _)| *k != MavCmd::MAV_CMD_DO_SET_MODE)
        );
    }
    // Hold (AUTO_LOITER) after flying by hand: handed back; the brain streams and asks OFFBOARD again.
    f.mode = LOITER;
    step(
        &f,
        &mut v,
        &Command::Goto {
            x: hill.x,
            y: hill.y,
            agl: 60.0,
        },
    );
    assert_eq!(v.state().control, Control::Brain);
    let mut asked = false;
    for _ in 0..11 {
        let (_, out) = step(
            &f,
            &mut v,
            &Command::Goto {
                x: hill.x,
                y: hill.y,
                agl: 60.0,
            },
        );
        assert_eq!(setpoints(&out).len(), 1);
        asked |= commands(&out)
            .iter()
            .any(|(k, p)| *k == MavCmd::MAV_CMD_DO_SET_MODE && p[1] == 6.0);
    }
    assert!(asked);
    f.mode = OFFBOARD;
    step(
        &f,
        &mut v,
        &Command::Goto {
            x: hill.x,
            y: hill.y,
            agl: 60.0,
        },
    );

    // Landing on the hill: over this drone's own spot on the pad, down to 4 m above it, then NAV_LAND once.
    let (sx, sy) = super::pad_slot(1, 1);
    let (lx, ly) = (hill.x + sx, hill.y + sy);
    let top = v_pad_top(&f, "hill");
    f.put_at(lx + 30.0, ly, top + 50.0);
    let (_, out) = step(&f, &mut v, &Command::Land { hub: 1 });
    let w = f.bay_world(&setpoints(&out)[0]);
    assert!(
        (w[0] - lx).abs() < 0.5 && (w[1] - ly).abs() < 0.5 && (w[2] - (top + 50.0)).abs() < 0.5,
        "over the pad first: {w:?}"
    );
    f.put_at(lx, ly, top + 50.0);
    let (_, out) = step(&f, &mut v, &Command::Land { hub: 1 });
    let w = f.bay_world(&setpoints(&out)[0]);
    assert!((w[2] - (top + 4.0)).abs() < 0.5, "down to 4 m: {w:?}");
    f.put_at(lx, ly, top + 4.2);
    let (_, out) = step(&f, &mut v, &Command::Land { hub: 1 });
    assert!(commands(&out)
        .iter()
        .any(|(k, _)| *k == MavCmd::MAV_CMD_NAV_LAND));
    f.mode = LAND;
    f.landed = MavLandedState::MAV_LANDED_STATE_LANDING;
    for _ in 0..5 {
        let (_, out) = step(&f, &mut v, &Command::Land { hub: 1 });
        assert!(
            commands(&out)
                .iter()
                .all(|(k, _)| *k != MavCmd::MAV_CMD_NAV_LAND),
            "NAV_LAND only once"
        );
    }
    assert_eq!(
        v.state().control,
        Control::Brain,
        "PX4 landing on our command is not a person"
    );
    f.put_at(lx, ly, top);
    f.landed = MavLandedState::MAV_LANDED_STATE_ON_GROUND;
    let (a, _) = step(&f, &mut v, &Command::Land { hub: 1 });
    assert_eq!(a.touched_down, Some(1));
    assert_eq!(v.state().landed, Some(1));
    // The hub's charge: full when the hub says so.
    v.set_hub_charging(true);
    assert!(v.hub_charged());
    assert_eq!(v.state().battery, 1.0);

    // PX4 goes quiet: the link is lost and the vehicle is not ready.
    f.tick(5.0);
    v.poll(0.0);
    assert_eq!(v.state().link, "lost");
    assert!(!v.state().ready);
}

fn v_pad_top(f: &Fake, name: &str) -> f64 {
    let _ = f;
    bay().pads.iter().find(|p| p.0 == name).unwrap().3
}

impl Fake {
    /// Site position of a setpoint.
    fn bay_world(&self, sp: &SET_POSITION_TARGET_LOCAL_NED_DATA) -> [f64; 3] {
        bay().to_world(sp.x as f64, sp.y as f64, sp.z as f64, REF.0, REF.1)
    }
    /// PX4 reports the vehicle at this site position.
    fn put_at(&mut self, x: f64, y: f64, z: f64) {
        let l = bay().to_local(x, y, z, REF.0, REF.1);
        self.ned = l;
    }
}

#[test]
fn a_person_landing_by_hand_hands_back_when_disarmed() {
    let (mut f, mut v) = Fake::new();
    // The origin before the first heartbeat is not taken (nothing is known about the sender yet).
    f.origin();
    step(&f, &mut v, &Command::Idle);
    assert!(!v.state().ready);
    f.origin();
    f.mode = OFFBOARD;
    f.armed = true;
    for _ in 0..12 {
        step(&f, &mut v, &Command::Takeoff { agl: 60.0 });
    }
    f.landed = MavLandedState::MAV_LANDED_STATE_IN_AIR;
    f.ned = [0.0, 0.0, -60.0];
    step(&f, &mut v, &Command::Takeoff { agl: 60.0 });
    // RTL by the person (not a hand-flown mode, still not ours): the brain lets go.
    f.mode = ((MAIN_AUTO as u32) << 16) | (5 << 24);
    step(&f, &mut v, &Command::Idle);
    assert_eq!(v.state().control, Control::Human);
    // RTL ends in Hold — not handed back: nobody flew by hand, PX4 is still on the person's errand.
    f.mode = LOITER;
    step(&f, &mut v, &Command::Idle);
    assert_eq!(v.state().control, Control::Human);
    // Landed and disarmed: back to the brain.
    f.ned = [0.0, 0.0, 0.0];
    f.landed = MavLandedState::MAV_LANDED_STATE_ON_GROUND;
    f.armed = false;
    let (a, _) = step(&f, &mut v, &Command::Idle);
    assert_eq!(a.touched_down, Some(0));
    assert_eq!(v.state().control, Control::Brain);
}

/// Not a flight: the real UDP link against a fake PX4 socket on localhost.
#[test]
fn the_udp_link_talks_to_a_fake_px4_on_localhost() {
    let port = UdpSocket::bind("127.0.0.1:0")
        .unwrap()
        .local_addr()
        .unwrap()
        .port();
    let (rx, mut tx) = udp_link(&format!("udpin:127.0.0.1:{port}"), 1).unwrap();
    let px4 = UdpSocket::bind("127.0.0.1:0").unwrap();
    px4.set_read_timeout(Some(Duration::from_secs(2))).unwrap();
    // PX4 sends first (that is how udpin learns where to answer).
    let mut buf = vec![];
    let hb = MavMessage::HEARTBEAT(HEARTBEAT_DATA {
        custom_mode: POSCTL,
        mavtype: MavType::MAV_TYPE_QUADROTOR,
        autopilot: MavAutopilot::MAV_AUTOPILOT_PX4,
        ..Default::default()
    });
    mavlink::write_v2_msg(
        &mut buf,
        MavHeader {
            system_id: 1,
            component_id: 1,
            sequence: 0,
        },
        &hb,
    )
    .unwrap();
    let mut got = vec![];
    for _ in 0..50 {
        px4.send_to(&buf, ("127.0.0.1", port)).unwrap();
        std::thread::sleep(Duration::from_millis(20));
        got = std::mem::take(&mut *rx.lock().unwrap());
        if !got.is_empty() {
            break;
        }
    }
    assert!(
        matches!(got.first(), Some((h, MavMessage::HEARTBEAT(d))) if h.system_id == 1 && d.custom_mode == POSCTL)
    );
    // The brain answers to that address, as the onboard computer of system 1.
    tx(&MavMessage::COMMAND_LONG(COMMAND_LONG_DATA {
        command: MavCmd::MAV_CMD_DO_SET_MODE,
        param1: 1.0,
        param2: 6.0,
        target_system: 1,
        target_component: 1,
        ..Default::default()
    }));
    let mut b = [0u8; 300];
    let n = px4.recv(&mut b).unwrap();
    let (h, m) = mavlink::MavlinkReader::new(&b[..n])
        .read_any_message::<MavMessage>()
        .unwrap();
    assert_eq!((h.system_id, h.component_id), (1, 191));
    assert!(
        matches!(m, MavMessage::COMMAND_LONG(c) if c.command == MavCmd::MAV_CMD_DO_SET_MODE && c.param2 == 6.0)
    );
}

fn heartbeat_frame(
    system_id: u32,
    component_id: u8,
    autopilot: MavAutopilot,
    custom_mode: u32,
) -> Vec<u8> {
    let mut buf = vec![];
    let hb = MavMessage::HEARTBEAT(HEARTBEAT_DATA {
        custom_mode,
        mavtype: MavType::MAV_TYPE_QUADROTOR,
        autopilot,
        ..Default::default()
    });
    mavlink::write_v2_msg(
        &mut buf,
        MavHeader {
            system_id,
            component_id,
            sequence: 0,
        },
        &hb,
    )
    .unwrap();
    buf
}

/// The onboard link answers to the first autopilot it hears and to nobody else: a companion computer's heartbeat does not
/// pin it, and once PX4 is pinned a second sender on the port is neither read nor sent to.
#[test]
fn a_udp_link_is_pinned_to_the_first_autopilot_and_hears_nobody_else() {
    let port = UdpSocket::bind("127.0.0.1:0")
        .unwrap()
        .local_addr()
        .unwrap()
        .port();
    let (rx, mut tx) = udp_link(&format!("udpin:127.0.0.1:{port}"), 1).unwrap();
    let cmd = || {
        MavMessage::COMMAND_LONG(COMMAND_LONG_DATA {
            command: MavCmd::MAV_CMD_DO_SET_MODE,
            param1: 1.0,
            param2: 6.0,
            target_system: 1,
            target_component: 1,
            ..Default::default()
        })
    };
    let quiet = |s: &UdpSocket| {
        s.set_read_timeout(Some(Duration::from_millis(300)))
            .unwrap();
        s.recv(&mut [0u8; 300]).is_err()
    };

    // Not an autopilot (a companion computer, component 191): nothing is pinned, nothing is read, nothing is sent back.
    let companion = UdpSocket::bind("127.0.0.1:0").unwrap();
    for _ in 0..5 {
        companion
            .send_to(
                &heartbeat_frame(9, 191, MavAutopilot::MAV_AUTOPILOT_INVALID, 0),
                ("127.0.0.1", port),
            )
            .unwrap();
        std::thread::sleep(Duration::from_millis(20));
    }
    tx(&cmd());
    assert!(
        quiet(&companion),
        "a companion computer is not the autopilot: no answer"
    );
    assert!(rx.lock().unwrap().is_empty());

    // PX4 speaks: the link is pinned to it.
    let px4 = UdpSocket::bind("127.0.0.1:0").unwrap();
    let px4_hb = heartbeat_frame(1, 1, MavAutopilot::MAV_AUTOPILOT_PX4, POSCTL);
    let mut heard = false;
    for _ in 0..100 {
        px4.send_to(&px4_hb, ("127.0.0.1", port)).unwrap();
        std::thread::sleep(Duration::from_millis(20));
        heard = rx.lock().unwrap().iter().any(|(h, _)| h.system_id == 1);
        if heard {
            break;
        }
    }
    assert!(heard, "the autopilot is heard");
    rx.lock().unwrap().clear();

    // A second sender on the port, posing as the autopilot of another system: not read, not answered.
    let intruder = UdpSocket::bind("127.0.0.1:0").unwrap();
    for _ in 0..5 {
        intruder
            .send_to(
                &heartbeat_frame(7, 1, MavAutopilot::MAV_AUTOPILOT_PX4, OFFBOARD),
                ("127.0.0.1", port),
            )
            .unwrap();
        px4.send_to(&px4_hb, ("127.0.0.1", port)).unwrap();
        std::thread::sleep(Duration::from_millis(20));
    }
    std::thread::sleep(Duration::from_millis(100));
    let got = std::mem::take(&mut *rx.lock().unwrap());
    assert!(
        got.iter().any(|(h, _)| h.system_id == 1),
        "PX4 is still heard"
    );
    assert!(
        got.iter().all(|(h, _)| h.system_id == 1),
        "the intruder is not: {got:?}"
    );
    tx(&cmd());
    px4.set_read_timeout(Some(Duration::from_secs(2))).unwrap();
    let mut b = [0u8; 300];
    let n = px4.recv(&mut b).unwrap();
    assert!(matches!(
        mavlink::MavlinkReader::new(&b[..n])
            .read_any_message::<MavMessage>()
            .unwrap()
            .1,
        MavMessage::COMMAND_LONG(_)
    ));
    assert!(quiet(&intruder), "the command goes to PX4 only");
}

/// A link on a port nobody opened yet binds and waits; a port that is taken is an error, not a panic.
#[test]
fn a_udp_link_on_a_taken_port_is_an_error() {
    let taken = UdpSocket::bind("127.0.0.1:0").unwrap();
    let port = taken.local_addr().unwrap().port();
    assert!(udp_link(&format!("udpin:127.0.0.1:{port}"), 1).is_err());
}

#[test]
fn the_operator_takes_a_flying_drone_and_gives_it_back() {
    let (mut f, mut v) = Fake::new();
    step(&f, &mut v, &Command::Idle);
    f.origin();
    step(&f, &mut v, &Command::Idle);
    // Up and flying under the brain (OFFBOARD, armed, in the air).
    for _ in 0..12 {
        step(&f, &mut v, &Command::Takeoff { agl: 60.0 });
    }
    f.mode = OFFBOARD;
    step(&f, &mut v, &Command::Takeoff { agl: 60.0 });
    f.armed = true;
    step(&f, &mut v, &Command::Takeoff { agl: 60.0 });
    f.landed = MavLandedState::MAV_LANDED_STATE_IN_AIR;
    f.ned = [0.0, 0.0, -60.0];
    step(&f, &mut v, &Command::Takeoff { agl: 60.0 });
    assert_eq!(v.state().control, Control::Brain);

    // Take: PX4 is asked for Position mode, the brain streams nothing more.
    v.set_human(true);
    assert_eq!(v.state().control, Control::Human);
    let (_, out) = step(
        &f,
        &mut v,
        &Command::Goto {
            x: 600.0,
            y: 600.0,
            agl: 60.0,
        },
    );
    assert!(commands(&out)
        .iter()
        .any(|(k, p)| *k == MavCmd::MAV_CMD_DO_SET_MODE && p == &[1.0, MAIN_POSCTL as f32]));
    assert!(
        setpoints(&out).is_empty(),
        "a person's drone gets no setpoints"
    );
    // PX4 obeys; later the pilot leaves it in a Hold: that is no hand-back.
    f.mode = POSCTL;
    step(&f, &mut v, &Command::Idle);
    f.mode = LOITER;
    for _ in 0..5 {
        let (_, out) = step(&f, &mut v, &Command::Idle);
        assert!(setpoints(&out).is_empty());
    }
    assert_eq!(
        v.state().control,
        Control::Human,
        "a Hold does not hand a taken drone back"
    );

    // Release: the brain flies again (setpoints resume).
    v.set_human(false);
    assert_eq!(v.state().control, Control::Brain);
    let (_, out) = step(
        &f,
        &mut v,
        &Command::Goto {
            x: 600.0,
            y: 600.0,
            agl: 60.0,
        },
    );
    assert_eq!(setpoints(&out).len(), 1, "{out:?} {:?}", v.state());
}

/// The operator takes a drone that stands on its pad, disarmed (or a `human` file exists when the brain starts):
/// it stays the operator's, however long it stands there, until the operator gives it back. Landed and disarmed is
/// the hand-back of a pilot who switched the mode by hand, not of an operator's take-over.
#[test]
fn a_drone_the_operator_took_on_the_ground_is_not_handed_back_by_standing_disarmed() {
    for before_first_message in [false, true] {
        let (f, mut v) = Fake::new();
        if before_first_message {
            // As with a `human` file at start-up: set before PX4 has said anything.
            v.set_human(true);
            step(&f, &mut v, &Command::Idle);
            f.origin();
        } else {
            step(&f, &mut v, &Command::Idle);
            f.origin();
            step(&f, &mut v, &Command::Idle);
            v.set_human(true);
        }
        // Landed, disarmed, the brain wants to fly: nothing goes out and the drone stays the operator's.
        for _ in 0..40 {
            let (_, out) = step(&f, &mut v, &Command::Takeoff { agl: 60.0 });
            assert_eq!(
                v.state().control,
                Control::Human,
                "before_first_message {before_first_message}"
            );
            assert!(
                setpoints(&out).is_empty(),
                "a person's drone gets no setpoints"
            );
            assert!(
                commands(&out)
                    .iter()
                    .all(|(k, _)| *k != MavCmd::MAV_CMD_COMPONENT_ARM_DISARM
                        && *k != MavCmd::MAV_CMD_DO_SET_MODE),
                "{out:?}"
            );
        }
        // The operator gives it back: the brain flies again.
        v.set_human(false);
        assert_eq!(v.state().control, Control::Brain);
        let (_, out) = step(&f, &mut v, &Command::Takeoff { agl: 60.0 });
        assert_eq!(setpoints(&out).len(), 1);
    }
}

/// A stand-down during take-off ends in Land a few metres up. If PX4 does not take NAV_LAND (the drone was just armed),
/// the brain asks again instead of waiting for a touch-down that never comes; once PX4 lands, nothing more is sent.
#[test]
fn a_refused_land_command_is_sent_again_and_a_landing_is_left_alone() {
    let (mut f, mut v) = Fake::new();
    step(&f, &mut v, &Command::Idle);
    step(&f, &mut v, &Command::Idle);
    f.origin();
    step(&f, &mut v, &Command::Idle);
    f.mode = OFFBOARD;
    f.armed = true;
    f.landed = MavLandedState::MAV_LANDED_STATE_IN_AIR;
    let top = v_pad_top(&f, "beach");
    let beach = site().hubs[0].clone();
    f.put_at(beach.x, beach.y, top + 3.0);
    let nav_lands = |out: &[MavMessage]| {
        commands(out)
            .iter()
            .filter(|(k, _)| *k == MavCmd::MAV_CMD_NAV_LAND)
            .count()
    };
    let (_, out) = step(&f, &mut v, &Command::Land { hub: 0 });
    assert_eq!(nav_lands(&out), 1, "{out:?}");
    // PX4 stays in OFFBOARD (refused): nothing for 5 s, then once more.
    let mut again = 0;
    for _ in 0..55 {
        let (_, out) = step(&f, &mut v, &Command::Land { hub: 0 });
        again += nav_lands(&out);
    }
    assert_eq!(again, 0, "not before 6 s");
    for _ in 0..30 {
        let (_, out) = step(&f, &mut v, &Command::Land { hub: 0 });
        again += nav_lands(&out);
    }
    assert!(again >= 1, "sent again");
    // Now PX4 lands: no more commands.
    f.mode = LAND;
    step(&f, &mut v, &Command::Land { hub: 0 });
    for _ in 0..100 {
        let (_, out) = step(&f, &mut v, &Command::Land { hub: 0 });
        assert_eq!(nav_lands(&out), 0);
    }
}

// ───────────────────────────── a position that is not a position ─────────────────────────────

/// PX4 keeps its link up and sends NaN positions while its estimate is invalid. The last good position must not stand for
/// ever: after `pos_timeout_s` (3 s) without a valid one the vehicle is not ready, with the link still `ok`, and it says why.
#[test]
fn a_position_that_stays_invalid_makes_the_vehicle_not_ready_though_the_link_is_alive() {
    let (mut f, mut v) = Fake::new();
    step(&f, &mut v, &Command::Idle);
    f.origin();
    step(&f, &mut v, &Command::Idle);
    assert!(v.state().ready && v.state().why_not_ready.is_none());

    // The estimate goes invalid; heartbeats and every other message go on.
    f.ned = [f64::NAN; 3];
    for _ in 0..25 {
        step(&f, &mut v, &Command::Idle);
    }
    let st = v.state();
    assert!(
        st.ready,
        "2.6 s without a valid position is within the 3 s: {st:?}"
    );
    for _ in 0..10 {
        step(&f, &mut v, &Command::Idle);
    }
    let st = v.state();
    assert_eq!(st.link, "ok", "the link is alive");
    assert!(!st.ready, "3.6 s without a valid position: {st:?}");
    let why = st.why_not_ready.clone().expect("a cause is named");
    assert!(
        why.contains("no valid position") && why.contains("3 s"),
        "{why}"
    );
    // The same words a second later: a drone can say them once.
    for _ in 0..10 {
        step(&f, &mut v, &Command::Idle);
    }
    assert_eq!(v.state().why_not_ready, Some(why));

    // A valid position is enough to be ready again.
    f.ned = [0.0; 3];
    step(&f, &mut v, &Command::Idle);
    let st = v.state();
    assert!(st.ready && st.why_not_ready.is_none(), "{st:?}");
}

/// What the drone does about it: no decision, no gossip (so its peers drop it after `peer_timeout` and its sector is free
/// to them), no new sector; the cause is said once, and said again as a different one; and when the position is back the
/// drone decides again.
#[test]
fn a_drone_whose_position_stays_invalid_stops_gossiping_and_says_why_once() {
    use crate::drone::{DroneCfg, DroneCore};
    use patrol_core::{FleetMsg, Logic};

    fn tick(f: &Fake, core: &mut DroneCore, now: &mut f64, say: bool) -> Vec<FleetMsg> {
        if say {
            f.say();
        }
        let out = core.tick(*now, 0.1, vec![]);
        f.tick(0.1);
        *now += 0.1;
        out
    }
    fn said(core: &DroneCore, kind: &str) -> usize {
        core.events.iter().filter(|e| e.kind == kind).count()
    }

    let (mut f, px4) = Fake::new();
    let cfg = DroneCfg {
        id: 1,
        logic: Logic::V2StaleGreedy,
        params: Params::default(),
        wind: [0.0; 2],
        circle_s: 60.0,
        hub_charging: false,
        start_t: 0.0,
        release: None,
        backend: "px4",
        profile: None,
    };
    let mut core = DroneCore::new(cfg, site(), Box::new(px4), 0.0);
    let mut now = 0.0;

    // PX4 not heard, then heard but without its origin: nothing is decided, each cause is said once (`info`: a start-up).
    for _ in 0..5 {
        assert!(tick(&f, &mut core, &mut now, false).is_empty());
    }
    for _ in 0..5 {
        assert!(tick(&f, &mut core, &mut now, true).is_empty());
    }
    assert_eq!(said(&core, "link.not_ready"), 2, "{:?}", core.events);
    assert!(
        core.events
            .iter()
            .filter(|e| e.kind == "link.not_ready")
            .all(|e| e.level == "info"),
        "{:?}",
        core.events
    );
    assert!(
        !core.state().ready && core.state().link == "ok",
        "the telemetry's link is this state: {:?}",
        core.state()
    );

    // On the pad, then up under OFFBOARD until the drone owns a sector.
    f.origin();
    for _ in 0..30 {
        tick(&f, &mut core, &mut now, true);
    }
    assert_eq!(said(&core, "link.ready"), 1);
    f.mode = OFFBOARD;
    f.armed = true;
    for _ in 0..5 {
        tick(&f, &mut core, &mut now, true);
    }
    f.landed = MavLandedState::MAV_LANDED_STATE_IN_AIR;
    f.ned = [0.0, 0.0, -60.0];
    let mut owned = None;
    for _ in 0..100 {
        tick(&f, &mut core, &mut now, true);
        owned = core.brain.claim().filter(|c| c.owned);
        if owned.is_some() {
            break;
        }
    }
    let owned = owned.unwrap_or_else(|| {
        panic!(
            "no sector after take-off: phase {:?}, {:?}",
            core.brain.phase(),
            core.events
        )
    });
    let gossip: Vec<FleetMsg> = (0..20)
        .flat_map(|_| tick(&f, &mut core, &mut now, true))
        .collect();
    assert!(
        gossip
            .iter()
            .any(|m| m.sector.map(|c| c.sector) == Some(owned.sector)),
        "it gossips its sector while it knows where it is"
    );

    // The position goes invalid; the link does not. Within the timeout the drone goes on.
    let last_valid = now - 0.1;
    f.ned = [f64::NAN; 3];
    let early: Vec<FleetMsg> = (0..25)
        .flat_map(|_| tick(&f, &mut core, &mut now, true))
        .collect();
    assert!(
        !early.is_empty() && said(&core, "link.not_ready") == 2,
        "2.5 s are within the timeout"
    );
    // Past it: nothing is decided and nothing is gossiped, and the cause is said once, as a warning (the drone was ready).
    let mut after = vec![];
    let mut stopped_at = None;
    for _ in 0..150 {
        let out = tick(&f, &mut core, &mut now, true);
        if stopped_at.is_none() && said(&core, "link.not_ready") == 3 {
            stopped_at = Some(now - 0.1 - last_valid);
        }
        if stopped_at.is_some() {
            after.extend(out);
        }
    }
    let stopped_at = stopped_at.expect("the drone never said it had lost its position");
    assert!(
        (3.0..=3.6).contains(&stopped_at),
        "said {stopped_at:.1} s after the last valid position"
    );
    assert!(after.is_empty(), "no gossip after the timeout: {after:?}");
    assert_eq!(
        said(&core, "link.not_ready"),
        3,
        "said once: {:?}",
        core.events
    );
    let e = core
        .events
        .iter()
        .rev()
        .find(|e| e.kind == "link.not_ready")
        .unwrap();
    assert!(
        e.level == "warn"
            && e.data["why"]
                .as_str()
                .is_some_and(|w| w.contains("no valid position")),
        "{e:?}"
    );
    assert_eq!(
        core.brain.claim(),
        Some(owned),
        "no new sector, no change of the old one: nothing was decided"
    );
    let st = core.state();
    assert!(
        !st.ready && st.link == "ok" && st.why_not_ready.is_some(),
        "{st:?}"
    );

    // The position is back: the drone decides and gossips again, and says so once.
    f.ned = [0.0, 0.0, -60.0];
    let back: Vec<FleetMsg> = (0..20)
        .flat_map(|_| tick(&f, &mut core, &mut now, true))
        .collect();
    assert!(!back.is_empty());
    assert_eq!(said(&core, "link.ready"), 2);
}

// ───────────────────────────── commands that must be done ─────────────────────────────

impl Fake {
    fn ack(&self, command: MavCmd, result: MavResult) {
        self.push(MavMessage::COMMAND_ACK(COMMAND_ACK_DATA {
            command,
            result,
        }));
    }
}

/// A scripted PX4 with its origin and the first nine setpoints of a take-off behind it: the next step is the tenth, and the
/// brain asks for OFFBOARD in it.
fn about_to_engage() -> (Fake, Px4) {
    let (f, mut v) = Fake::new();
    step(&f, &mut v, &Command::Idle);
    f.origin();
    step(&f, &mut v, &Command::Idle);
    for _ in 0..9 {
        let (_, out) = step(&f, &mut v, &Command::Takeoff { agl: 60.0 });
        assert!(
            commands(&out)
                .iter()
                .all(|(k, _)| *k != MavCmd::MAV_CMD_DO_SET_MODE),
            "not before ten setpoints"
        );
    }
    (f, v)
}

/// Runs `n` take-off steps and says in which of them `which` went out (the step's start, wall seconds).
fn sends_of(
    f: &Fake,
    v: &mut Px4,
    n: usize,
    which: impl Fn(&(MavCmd, [f32; 2])) -> bool,
) -> Vec<f64> {
    let mut at = vec![];
    for _ in 0..n {
        let t = *f.clock.lock().unwrap();
        let (_, out) = step(f, v, &Command::Takeoff { agl: 60.0 });
        at.extend(commands(&out).iter().filter(|c| which(c)).map(|_| t));
    }
    at
}

fn set_mode_offboard(c: &(MavCmd, [f32; 2])) -> bool {
    c.0 == MavCmd::MAV_CMD_DO_SET_MODE && c.1[1] == MAIN_OFFBOARD as f32
}

/// Nobody answers: the command is repeated, a burst of `ASK_TRIES` a second apart, not for ever; then quiet, one line on
/// stderr, and a new burst.
#[test]
fn a_command_nobody_answers_is_repeated_in_a_burst_and_not_for_ever() {
    let (f, mut v) = about_to_engage();
    let first = sends_of(&f, &mut v, 140, set_mode_offboard);
    assert_eq!(
        first.len(),
        ASK_TRIES as usize,
        "a burst, then quiet: {first:?}"
    );
    assert!(
        first
            .windows(2)
            .all(|w| (0.99..=1.2).contains(&(w[1] - w[0]))),
        "about a second apart: {first:?}"
    );
    assert!(
        v.last_problem
            .as_deref()
            .is_some_and(|p| p.contains("MAV_CMD_DO_SET_MODE") && p.contains("did not accept")),
        "{:?}",
        v.last_problem
    );
    // The quiet is over after ASK_QUIET_S: the next burst.
    let later = sends_of(&f, &mut v, 40, set_mode_offboard);
    assert!(!later.is_empty(), "asked again after the quiet");
}

/// The arming command goes by the same rule.
#[test]
fn the_arming_command_is_repeated_in_a_burst_too() {
    let (mut f, mut v) = about_to_engage();
    f.mode = OFFBOARD;
    let arms =
        |c: &(MavCmd, [f32; 2])| c.0 == MavCmd::MAV_CMD_COMPONENT_ARM_DISARM && c.1[0] == 1.0;
    let sent = sends_of(&f, &mut v, 140, arms);
    assert_eq!(sent.len(), ASK_TRIES as usize, "{sent:?}");
    // PX4 arms: nothing more is sent.
    f.armed = true;
    assert!(sends_of(&f, &mut v, 200, arms).is_empty());
}

/// An acknowledged command is not sent again at once (PX4 has it); if its result does not show, it is asked again later.
#[test]
fn an_acknowledged_command_waits_for_its_result_and_is_asked_again_if_it_does_not_show() {
    let (f, mut v) = about_to_engage();
    assert_eq!(sends_of(&f, &mut v, 1, set_mode_offboard).len(), 1);
    f.ack(MavCmd::MAV_CMD_DO_SET_MODE, MavResult::MAV_RESULT_ACCEPTED);
    assert!(
        sends_of(&f, &mut v, 25, set_mode_offboard).is_empty(),
        "accepted: nothing for the next 2.5 s"
    );
    assert!(
        !sends_of(&f, &mut v, 15, set_mode_offboard).is_empty(),
        "the mode never showed: asked again"
    );
}

/// A refusal is said, and the command is not sent again for ASK_QUIET_S.
#[test]
fn a_refused_command_is_said_and_left_alone_for_a_while() {
    let (f, mut v) = about_to_engage();
    assert_eq!(sends_of(&f, &mut v, 1, set_mode_offboard).len(), 1);
    f.ack(MavCmd::MAV_CMD_DO_SET_MODE, MavResult::MAV_RESULT_DENIED);
    assert!(
        sends_of(&f, &mut v, 90, set_mode_offboard).is_empty(),
        "9 s of quiet"
    );
    let said = v.last_problem.clone().unwrap_or_default();
    assert!(
        said.contains("MAV_CMD_DO_SET_MODE") && said.contains("MAV_RESULT_DENIED"),
        "{said}"
    );
    assert!(
        !sends_of(&f, &mut v, 30, set_mode_offboard).is_empty(),
        "asked again after the quiet"
    );
}

/// "Not now" is no refusal: the next try of the burst is the answer to it.
#[test]
fn a_command_that_is_temporarily_rejected_is_tried_again_at_the_usual_pace() {
    let (f, mut v) = about_to_engage();
    assert_eq!(sends_of(&f, &mut v, 1, set_mode_offboard).len(), 1);
    f.ack(
        MavCmd::MAV_CMD_DO_SET_MODE,
        MavResult::MAV_RESULT_TEMPORARILY_REJECTED,
    );
    assert_eq!(
        sends_of(&f, &mut v, 12, set_mode_offboard).len(),
        1,
        "asked again a second later"
    );
    assert!(v.last_problem.is_none());
}

/// Acks must not pile up: PX4 answers every command, and the brain asks for streams all the time.
#[test]
fn acks_are_kept_one_per_command_and_cannot_grow() {
    let mut h = Heard::default();
    let ap = MavHeader {
        system_id: 1,
        component_id: 1,
        sequence: 0,
    };
    h.feed(
        &ap,
        &MavMessage::HEARTBEAT(HEARTBEAT_DATA {
            autopilot: MavAutopilot::MAV_AUTOPILOT_PX4,
            ..Default::default()
        }),
        0.0,
    );
    for i in 0..10_000 {
        let command = [
            MavCmd::MAV_CMD_DO_SET_MODE,
            MavCmd::MAV_CMD_COMPONENT_ARM_DISARM,
            MavCmd::MAV_CMD_SET_MESSAGE_INTERVAL,
        ][i % 3];
        let result = if i < 9_990 {
            MavResult::MAV_RESULT_DENIED
        } else {
            MavResult::MAV_RESULT_ACCEPTED
        };
        h.feed(
            &ap,
            &MavMessage::COMMAND_ACK(COMMAND_ACK_DATA { command, result }),
            i as f64,
        );
    }
    assert_eq!(h.acks.len(), 3, "{:?}", h.acks);
    assert!(
        h.acks
            .iter()
            .all(|(_, r)| *r == MavResult::MAV_RESULT_ACCEPTED),
        "the latest answer stands: {:?}",
        h.acks
    );
}

/// A drone in the air over the beach pad, OFFBOARD, as the brain flies it.
fn in_the_air() -> (Fake, Px4) {
    let (mut f, mut v) = Fake::new();
    // The first burst pins the autopilot; the origin comes in the next one.
    step(&f, &mut v, &Command::Idle);
    f.origin();
    step(&f, &mut v, &Command::Idle);
    f.mode = OFFBOARD;
    f.armed = true;
    f.landed = MavLandedState::MAV_LANDED_STATE_IN_AIR;
    let b = site().hubs[0].clone();
    f.put_at(b.x, b.y, b.z + 60.0);
    step(&f, &mut v, &Command::Idle);
    assert!(v.state().ready, "{:?}", v.state().why_not_ready);
    (f, v)
}

#[test]
fn a_live_change_of_the_parameters_changes_the_setpoint() {
    let s = site();
    let hill = s.hubs[1].clone();
    let (f, mut v) = in_the_air();
    // A leg to the hill asked 5 m above the ground: the floor over the highest ground of the leg is min_agl above it.
    let (_, out) = step(
        &f,
        &mut v,
        &Command::Goto {
            x: hill.x,
            y: hill.y,
            agl: 5.0,
        },
    );
    let sp0 = setpoints(&out)[0].clone();
    let (z0, here) = (f.bay_world(&sp0)[2], v.state().pos);
    let floor = corridor_max(&s, (here[0], here[1]), (hill.x, hill.y));
    assert!(
        (z0 - (floor + 30.0)).abs() < 1e-3,
        "the default minimum is 30 m: {z0} vs {}",
        floor + 30.0
    );
    let p = Params {
        speed: 5.0,
        ..Params::default()
    };
    v.set_params(&p, 90.0, 55.0);
    let (_, out) = step(
        &f,
        &mut v,
        &Command::Goto {
            x: hill.x,
            y: hill.y,
            agl: 5.0,
        },
    );
    let sp1 = setpoints(&out)[0].clone();
    assert!(
        (f.bay_world(&sp1)[2] - (floor + 55.0)).abs() < 1e-3,
        "min_agl 55 raises the floor"
    );
    let (v0, v1) = (
        (sp0.vx.powi(2) + sp0.vy.powi(2)).sqrt(),
        (sp1.vx.powi(2) + sp1.vy.powi(2)).sqrt(),
    );
    assert!(
        v0 > 9.0 && (v1 - 5.0).abs() < 0.1,
        "the feed-forward speed follows the speed parameter: {v0} then {v1}"
    );
    // A higher cruise height is a higher setpoint (the brain asks for it in its own Goto).
    let (_, out) = step(
        &f,
        &mut v,
        &Command::Goto {
            x: hill.x,
            y: hill.y,
            agl: 90.0,
        },
    );
    assert!(f.bay_world(&setpoints(&out)[0])[2] > f.bay_world(&sp1)[2] + 20.0);
}

#[test]
fn land_here_sends_nav_land_where_the_drone_is_and_asks_again_if_it_did_not_take() {
    let (f, mut v) = in_the_air();
    let (_, out) = step(&f, &mut v, &Command::LandHere);
    let land = commands(&out)
        .into_iter()
        .filter(|(k, _)| *k == MavCmd::MAV_CMD_NAV_LAND)
        .count();
    assert_eq!(land, 1);
    assert!(setpoints(&out).is_empty());
    for _ in 0..30 {
        let (_, out) = step(&f, &mut v, &Command::LandHere);
        assert!(
            commands(&out)
                .iter()
                .all(|(k, _)| *k != MavCmd::MAV_CMD_NAV_LAND),
            "not repeated while it may be taking"
        );
    }
    f.tick(10.0);
    let (_, out) = step(&f, &mut v, &Command::LandHere);
    assert!(
        commands(&out)
            .iter()
            .any(|(k, _)| *k == MavCmd::MAV_CMD_NAV_LAND),
        "asked again after a while"
    );
}

/// PX4's answer to a PARAM_REQUEST_READ.
fn param_value(name: &str, v: f32) -> MavMessage {
    let mut id = [0u8; 16];
    id[..name.len()].copy_from_slice(name.as_bytes());
    MavMessage::PARAM_VALUE(PARAM_VALUE_DATA {
        param_value: v,
        param_count: 1000,
        param_index: 0,
        param_id: id.into(),
        param_type: MavParamType::MAV_PARAM_TYPE_REAL32,
    })
}

#[test]
fn the_landing_parameters_are_asked_for_read_from_px4_and_reach_the_way_home_forecast() {
    use crate::drone::{DroneCfg, DroneCore};
    use patrol_core::{Logic, OwnState};

    let (f, px4) = Fake::new();
    let params = Params {
        agl: 75.0,
        ..Params::default()
    };
    let cfg = DroneCfg {
        id: 1,
        logic: Logic::V2StaleGreedy,
        params: params.clone(),
        wind: [0.0; 2],
        circle_s: 60.0,
        hub_charging: false,
        start_t: 0.0,
        release: None,
        backend: "px4",
        profile: None,
    };
    let mut core = DroneCore::new(cfg, site(), Box::new(px4), 0.0);
    let own = OwnState {
        pos: [15.0, 15.0, 75.0],
        battery: 0.5,
        landed: None,
        wind: [0.0; 2],
    };
    let kinematic = core.brain.return_cost(&own, 0);

    // PX4 heard: the five parameters are asked for, by name, from its autopilot component.
    f.say();
    core.tick(0.0, 0.1, vec![]);
    f.tick(1.0);
    f.say();
    core.tick(1.0, 0.1, vec![]);
    let asked: Vec<String> = f
        .sent()
        .iter()
        .filter_map(|m| match m {
            MavMessage::PARAM_REQUEST_READ(r) if r.param_index == -1 && r.target_component == 1 => {
                Some(
                    r.param_id
                        .iter()
                        .take_while(|c| **c != 0)
                        .map(|c| *c as char)
                        .collect(),
                )
            }
            _ => None,
        })
        .collect();
    for (name, _) in LAND_PARAMS {
        assert!(
            asked.iter().any(|a| a == name),
            "{name} not asked for: {asked:?}"
        );
    }
    // Until PX4 answers, its documented defaults stand: already longer than the kinematic descent.
    let by_default = core.brain.return_cost(&own, 0);
    assert!(by_default > kinematic, "{by_default} vs {kinematic}");
    let default_land = patrol_core::LandProfile::default().time(75.0);
    assert!(
        ((by_default - kinematic) * params.batt_s - (default_land - 75.0 / params.descend_ms))
            .abs()
            < 1e-6
    );

    // It answers with another landing: a slow descent. That is what the forecast uses afterwards.
    for (name, v) in [
        ("MPC_Z_VEL_MAX_DN", 1.0),
        ("MPC_LAND_ALT1", 12.0),
        ("MPC_LAND_ALT2", 4.0),
        ("MPC_LAND_SPEED", 0.5),
        ("LNDMC_TRIG_TIME", 2.0),
    ] {
        f.push(param_value(name, v));
    }
    f.tick(0.1);
    core.tick(1.2, 0.1, vec![]);
    core.tick(1.3, 0.1, vec![]); // the profile is taken at the start of a step, after the step that read it
    let read = patrol_core::LandProfile {
        fast_ms: 1.0,
        alt1: 12.0,
        alt2: 4.0,
        slow_ms: 0.5,
        settle_s: 2.0,
    };
    assert_eq!(core.vehicle.landing_profile(), Some(read));
    let slow = core.brain.return_cost(&own, 0);
    assert!(
        ((slow - kinematic) * params.batt_s - (read.time(75.0) - 75.0 / params.descend_ms)).abs()
            < 1e-6,
        "{slow} {kinematic}"
    );
    assert!(
        slow > by_default,
        "a slower PX4 landing costs more charge than its defaults"
    );
    assert!(
        core.events
            .iter()
            .any(|e| e.kind == "energy.landing_profile"),
        "{:?}",
        core.events
    );
}

#[test]
fn a_px4_that_does_not_answer_the_parameter_read_lands_by_its_documented_defaults_and_says_so() {
    let (f, mut px4) = Fake::new();
    f.say();
    px4.poll(0.0);
    f.tick(25.0);
    f.say();
    px4.poll(25.0);
    assert_eq!(
        px4.landing_profile(),
        Some(patrol_core::LandProfile::default())
    );
    assert_eq!(px4.landing_said, Some(false));
}
