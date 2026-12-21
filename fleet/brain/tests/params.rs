//! Parameters and commands on the brain's side (docs/params.md): one `DroneCore` on a kinematic body, alone, stepped by hand.
//! The envelope and the ceiling are the brain's own, so a record the agent let through is checked again here.

use brain::drone::{DroneCfg, DroneCore};
use brain::params::{Files, Live};
use brain::vehicle::Kinematic;
use patrol_core::{Logic, Params, Phase};
use rii_proto::params::{CommandAck, CommandOrder, Envelope, ParamsFile};
use std::collections::BTreeMap;
use std::path::Path;

const ENV: &str = "[envelope]\nagl = [40, 100]\nspeed = [6, 12]\nreserve = [0.15, 0.4]\nthreshold = [0.3, 0.7]\nceiling = [60, 120]\ncharge_to = [0.5, 1.0]\n";

fn site() -> std::sync::Arc<patrol_core::Site> {
    twin::load_site(&Path::new(env!("CARGO_MANIFEST_DIR")).join("../../patrol/site-bc"))
        .expect("the site loads")
}

fn core(env: &str) -> DroneCore {
    let site = site();
    let p = Params::default();
    let v = Kinematic::new(site.clone(), p.clone(), 1, [0.0, 0.0], 0.0, 1, 90.0, None).unwrap();
    let c = DroneCfg {
        id: 1,
        logic: Logic::V2StaleGreedy,
        params: p.clone(),
        wind: [0.0, 0.0],
        circle_s: 60.0,
        hub_charging: false,
        start_t: 0.0,
        release: None,
        backend: "kinematic",
        profile: None,
    };
    let mut core = DroneCore::new(c, site, Box::new(v), 600.0);
    core.live = Live::new(Envelope::from_toml(env), &p, 30.0, 90.0);
    core
}

fn rec(generation: u64, v: &[(&str, f64)]) -> ParamsFile {
    ParamsFile {
        generation,
        set_at: 0.0,
        by: "operator".into(),
        values: v
            .iter()
            .map(|(k, x)| (k.to_string(), *x))
            .collect::<BTreeMap<_, _>>(),
    }
}

fn order(id: &str, name: &str) -> CommandOrder {
    CommandOrder {
        id: id.into(),
        name: name.into(),
        at: 0.0,
    }
}

/// Step until `done` or `max_s` sim seconds; returns the sim time reached.
fn run(
    c: &mut DroneCore,
    t: &mut f64,
    max_s: f64,
    mut done: impl FnMut(&DroneCore) -> bool,
) -> bool {
    let end = *t + max_s;
    while *t < end {
        c.tick(*t, 0.1, vec![]);
        *t += 0.1;
        if done(c) {
            return true;
        }
    }
    false
}

fn agl(c: &DroneCore) -> f64 {
    let p = c.state().pos;
    p[2] - site().ground(p[0], p[1])
}

fn patrolling() -> (DroneCore, f64) {
    let mut c = core(ENV);
    let mut t = 0.0;
    assert!(
        run(&mut c, &mut t, 900.0, |c| c.brain.phase() == Phase::Patrol
            && agl(c) > 55.0),
        "the drone reaches its patrol"
    );
    (c, t)
}

fn ack(c: &DroneCore) -> CommandAck {
    c.live.ack.clone().expect("an ack")
}

#[test]
fn a_height_inside_the_envelope_is_flown_within_a_bounded_time_and_acked() {
    let (mut c, mut t) = patrolling();
    assert!(
        (agl(&c) - 60.0).abs() < 3.0,
        "patrols at 60 m, is at {}",
        agl(&c)
    );
    assert!(c.apply_file(t, &rec(1, &[("agl", 85.0)]), false));
    let a = c.applied();
    assert_eq!(
        (a.generation, a.values["agl"]),
        (1, 85.0),
        "applied is echoed at once"
    );
    assert!(
        run(&mut c, &mut t, 60.0, |c| (agl(c) - 85.0).abs() < 2.0),
        "the drone climbs to 85 m within 60 sim seconds, is at {}",
        agl(&c)
    );
    assert!(
        c.events
            .iter()
            .any(|e| e.kind == "param.applied" && e.text.contains("agl 60→85")),
        "the event says old to new"
    );
    assert_eq!(c.telemetry()["params"]["generation"], 1);
}

#[test]
fn a_value_outside_the_envelope_or_above_the_ceiling_is_refused_by_the_brain() {
    let (mut c, t) = patrolling();
    // Outside this release's envelope (40..100).
    assert!(c.apply_file(t, &rec(1, &[("agl", 110.0)]), false));
    assert_eq!(c.applied().generation, 0);
    assert!(
        c.applied().refused.iter().any(|r| r.contains("envelope")),
        "{:?}",
        c.applied().refused
    );
    assert_eq!(c.cfg.params.agl, 60.0);
    // A crafted release whose envelope allows 150 m: the hard limit of 120 m still refuses.
    let mut c2 = core("[envelope]\nagl = [40, 150]\n");
    c2.apply_file(t, &rec(1, &[("agl", 130.0)]), false);
    assert_eq!(c2.cfg.params.agl, 60.0);
    assert!(
        c2.applied()
            .refused
            .iter()
            .any(|r| r.contains("hard limits")),
        "{:?}",
        c2.applied().refused
    );
    // An agl above a ceiling that is lowered in the same record.
    c.apply_file(t, &rec(2, &[("agl", 90.0), ("ceiling", 80.0)]), false);
    assert_eq!(c.applied().generation, 0, "the record is refused whole");
    assert_eq!(c.cfg.params.agl, 60.0);
}

#[test]
fn an_older_or_equal_generation_is_ignored_and_a_dropped_override_goes_back_to_the_release() {
    let (mut c, t) = patrolling();
    assert!(c.apply_file(t, &rec(5, &[("speed", 8.0)]), false));
    assert!(
        !c.apply_file(t, &rec(4, &[("speed", 11.0)]), false),
        "older: nothing happens"
    );
    assert!(
        !c.apply_file(t, &rec(5, &[("speed", 11.0)]), false),
        "equal: nothing happens"
    );
    assert_eq!(c.cfg.params.speed, 8.0);
    c.apply_file(t, &rec(6, &[]), false);
    assert_eq!(
        c.cfg.params.speed,
        Params::default().speed,
        "no override: the release's own speed"
    );
}

#[test]
fn a_pad_only_value_is_refused_in_the_air_and_taken_on_the_pad() {
    let (mut c, t) = patrolling();
    c.apply_file(t, &rec(1, &[("charge_to", 0.8)]), false);
    assert_eq!(c.applied().generation, 0);
    assert!(
        c.applied().refused.iter().any(|r| r.contains("pad")),
        "{:?}",
        c.applied().refused
    );
    let mut c = core(ENV);
    c.apply_file(0.0, &rec(1, &[("charge_to", 0.8)]), false);
    assert_eq!(c.cfg.params.charge_to, 0.8);
}

#[test]
fn hold_stops_the_patrol_in_place_and_resume_flies_it_on() {
    let (mut c, mut t) = patrolling();
    c.command(t, &order("h1", "hold"));
    assert_eq!(ack(&c).state, "done");
    let (p0, a0) = (c.state().pos, agl(&c));
    run(&mut c, &mut t, 30.0, |_| false);
    let p1 = c.state().pos;
    assert!(
        ((p1[0] - p0[0]).powi(2) + (p1[1] - p0[1]).powi(2)).sqrt() < 1.0,
        "holds the position"
    );
    assert!((agl(&c) - a0).abs() < 1.0, "holds the height");
    c.command(t, &order("r1", "resume"));
    assert!(
        run(&mut c, &mut t, 60.0, |c| {
            let p = c.state().pos;
            ((p[0] - p0[0]).powi(2) + (p[1] - p0[1]).powi(2)).sqrt() > 30.0
        }),
        "flies on after resume"
    );
}

#[test]
fn return_takes_the_drone_to_a_pad_and_resume_lets_it_fly_again() {
    let (mut c, mut t) = patrolling();
    c.command(t, &order("x1", "return"));
    assert_eq!(ack(&c).state, "accepted");
    assert!(
        run(&mut c, &mut t, 900.0, |c| c.state().landed.is_some()),
        "lands on a pad"
    );
    run(&mut c, &mut t, 1.0, |_| false);
    assert_eq!(ack(&c).state, "done");
    run(&mut c, &mut t, 300.0, |_| false);
    assert!(
        c.state().landed.is_some(),
        "stays on the pad while the order stands"
    );
    c.command(t, &order("x2", "resume"));
    assert!(
        run(&mut c, &mut t, 900.0, |c| c.state().landed.is_none()),
        "flies again after resume"
    );
}

#[test]
fn land_here_lands_where_it_is_and_the_drone_is_down() {
    let (mut c, mut t) = patrolling();
    // Not over water: find a spot of dry ground first.
    let s = site();
    assert!(
        run(&mut c, &mut t, 900.0, |c| {
            let p = c.state().pos;
            s.ground(p[0], p[1]) > 1.0
        }),
        "the patrol crosses dry ground"
    );
    c.command(t, &order("l1", "land-here"));
    assert_eq!(ack(&c).state, "accepted");
    assert!(
        run(&mut c, &mut t, 120.0, |c| c.live.down || c.lost),
        "comes down"
    );
    assert!(c.live.down && !c.lost, "on dry ground it is down, not lost");
    let p = c.state().pos;
    assert!(p[2] - s.ground(p[0], p[1]) < 0.5, "on the ground");
    assert!(c.state().landed.is_none(), "not on a pad");
    assert_eq!(ack(&c).state, "done");
    assert_eq!(c.telemetry()["state"], "DOWN");
    c.command(t, &order("l2", "resume"));
    assert_eq!(
        ack(&c).state,
        "refused",
        "a down drone is not resumed by a command"
    );
    assert!(c.events.iter().any(|e| e.kind == "command.down"));
}

#[test]
fn land_here_over_water_counts_the_drone_as_lost() {
    let (mut c, mut t) = patrolling();
    let s = site();
    assert!(
        run(&mut c, &mut t, 1500.0, |c| {
            let p = c.state().pos;
            s.ground(p[0], p[1]) <= 0.0
                && s.hubs
                    .iter()
                    .all(|h| ((h.x - p[0]).powi(2) + (h.y - p[1]).powi(2)).sqrt() > 150.0)
        }),
        "the patrol crosses water"
    );
    c.command(t, &order("w1", "land-here"));
    assert!(run(&mut c, &mut t, 120.0, |c| c.lost), "counted as lost");
    assert!(c.events.iter().any(|e| e.kind == "command.lost"));
}

#[test]
fn a_person_on_the_sticks_wins_over_a_command() {
    let (mut c, mut t) = patrolling();
    c.vehicle.set_human(true);
    run(&mut c, &mut t, 2.0, |_| false);
    c.command(t, &order("m1", "hold"));
    assert_eq!(ack(&c).state, "refused");
    assert!(ack(&c).why.contains("person"), "{}", ack(&c).why);
}

#[test]
fn the_files_are_read_applied_acked_and_a_replayed_order_runs_once() {
    let dir = std::env::temp_dir().join(format!("rii-brain-params-{}", std::process::id()));
    let _ = std::fs::remove_dir_all(&dir);
    std::fs::create_dir_all(&dir).unwrap();
    let (mut c, t) = patrolling();
    let mut f = Files::new(&dir);
    std::fs::write(
        dir.join("params.json"),
        serde_json::to_string(&rec(3, &[("agl", 75.0)])).unwrap(),
    )
    .unwrap();
    std::fs::write(
        dir.join("command.json"),
        serde_json::to_string(&order("c1", "hold")).unwrap(),
    )
    .unwrap();
    f.poll(&mut c, t, 1000.0);
    let applied: rii_proto::params::AppliedParams =
        serde_json::from_str(&std::fs::read_to_string(dir.join("params-applied.json")).unwrap())
            .unwrap();
    assert_eq!((applied.generation, applied.values["agl"]), (3, 75.0));
    let a: CommandAck =
        serde_json::from_str(&std::fs::read_to_string(dir.join("command-ack.json")).unwrap())
            .unwrap();
    assert_eq!((a.id.as_str(), a.state.as_str()), ("c1", "done"));
    // The same order again (a replay of the file): not carried out twice.
    let n = c.events.iter().filter(|e| e.kind == "command.done").count();
    f.poll(&mut c, t, 1001.0);
    assert_eq!(
        c.events.iter().filter(|e| e.kind == "command.done").count(),
        n
    );
    // A new process reads the ack and does not repeat the order either.
    let mut c2 = core(ENV);
    let mut f2 = Files::new(&dir);
    f2.start(&mut c2, 0.0);
    f2.poll(&mut c2, 0.0, 2000.0);
    assert!(
        c2.live.ack.is_none(),
        "the order of the process before is not carried out again"
    );
    assert_eq!(c2.cfg.params.agl, 75.0, "the record kept applies at start");
}
