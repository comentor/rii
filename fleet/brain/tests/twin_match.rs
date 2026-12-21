//! The brain process makes the twin's decisions: four `DroneCore`s on kinematic bodies, stepped in
//! lockstep with an in-memory bus that delivers every message one step later, against the twin
//! with a fixed 0.05 s delay (so it, too, delivers on the next step), no loss and no gusts.
//! Every once-a-second frame of the twin's trace (position, battery, phase, sector) must match.
//!
//! Where determinism does not allow a match (docs/brain.md, «Matching the twin»): gusts (the
//! twin draws them from the stream it also draws the mail's delay and loss from), random delay
//! and loss, and the detector (the twin's boats are shared by all drones and found once; each
//! brain process has its own copy of the boats and its own random stream).

use brain::drone::{DroneCfg, DroneCore};
use brain::vehicle::Kinematic;
use brain::wire::{drone_name, Envelope, Inbound};
use patrol_core::{Logic, Params, PROTO};
use serde_json::{json, Value};
use std::path::Path;
use twin::{load_site, run, Config};

fn site() -> std::sync::Arc<patrol_core::Site> {
    load_site(&Path::new(env!("CARGO_MANIFEST_DIR")).join("../../patrol/site-bc"))
        .expect("the site loads")
}

fn r1(v: f64) -> f64 {
    (v * 10.0).round() / 10.0
}
fn r3(v: f64) -> f64 {
    (v * 1000.0).round() / 1000.0
}

/// (t, frame) of every once-a-second frame of the twin.
fn twin_frames(cfg: &Config) -> Vec<(f64, Value)> {
    let mut buf = Vec::new();
    run(site(), cfg, Some(&mut buf));
    String::from_utf8(buf)
        .unwrap()
        .lines()
        .filter_map(|l| serde_json::from_str::<Value>(l).ok())
        .filter(|v| v.get("d").is_some())
        .map(|v| (v["t"].as_f64().unwrap(), v["d"].clone()))
        .collect()
}

fn brain_frames(cfg: &Config) -> Vec<(f64, Value)> {
    lockstep_run(cfg).0
}

/// The once-a-second frames of the brain processes' cores, and the health reports they wrote (`DroneCore::reports`).
fn lockstep_run(cfg: &Config) -> (Vec<(f64, Value)>, Vec<rii_proto::Health>) {
    let site = site();
    let p = Params::default();
    let mut cores: Vec<DroneCore> = cfg
        .fleet
        .iter()
        .enumerate()
        .map(|(i, logic)| {
            let id = i as u8 + 1;
            let v = Kinematic::new(
                site.clone(),
                p.clone(),
                id,
                cfg.wind,
                cfg.gust,
                cfg.seed,
                cfg.charge_s,
                None,
            )
            .unwrap();
            let c = DroneCfg {
                id,
                logic: *logic,
                params: p.clone(),
                wind: cfg.wind,
                circle_s: cfg.circle_s,
                hub_charging: true,
                start_t: 0.0,
                release: None,
                backend: "kinematic",
                profile: None,
            };
            DroneCore::new(c, site.clone(), Box::new(v), cfg.initial_age)
        })
        .collect();
    let mut gates: Vec<Inbound> = (0..cores.len())
        .map(|i| Inbound::new(&drone_name(i as u8 + 1), 1, 0.0, 1.0))
        .collect();
    let mut seq = vec![0u64; cores.len()];
    let mut mail: Vec<Envelope> = vec![];
    let steps = (cfg.minutes * 60.0 / 0.1).round() as u64;
    let mut frames = vec![];
    for step in 0..=steps {
        let now = step as f64 * 0.1;
        let mut sent = vec![];
        for (i, c) in cores.iter_mut().enumerate() {
            let inbox: Vec<Envelope> = mail
                .iter()
                .cloned()
                .filter_map(|e| gates[i].accept(e))
                .collect();
            for m in c.tick(now, 0.1, inbox) {
                seq[i] += 1;
                sent.push(Envelope {
                    proto: PROTO,
                    device: c.name(),
                    boot: 1,
                    seq: seq[i],
                    epoch: 0.0,
                    scale: 1.0,
                    human: c.human(),
                    msg: Some(m),
                    hub: None,
                });
            }
        }
        mail = sent;
        if step % 10 == 0 {
            let d: Vec<Value> = cores
                .iter()
                .map(|c| {
                    let s = c.state();
                    let cl = c.brain.claim();
                    json!([
                        c.cfg.id,
                        r1(s.pos[0]),
                        r1(s.pos[1]),
                        r1(s.pos[2]),
                        r3(s.battery),
                        if c.lost {
                            "lost"
                        } else {
                            c.brain.phase().as_str()
                        },
                        cl.map_or(0, |c| c.sector),
                        cl.is_some_and(|c| c.owned)
                    ])
                })
                .collect();
            frames.push((now, Value::Array(d)));
        }
    }
    let reports = cores
        .iter_mut()
        .flat_map(|c| std::mem::take(&mut c.reports))
        .collect();
    (frames, reports)
}

fn same(cfg: Config) {
    let (a, b) = (twin_frames(&cfg), brain_frames(&cfg));
    assert_eq!(a.len(), b.len());
    for ((t, x), (_, y)) in a.iter().zip(&b) {
        assert_eq!(
            x, y,
            "{:?} wind {:?}: the brain process and the twin part at t = {t}",
            cfg.fleet, cfg.wind
        );
    }
}

fn lockstep(fleet: Vec<Logic>, wind: [f64; 2], seed: u64) -> Config {
    Config {
        fleet,
        wind,
        gust: 0.0,
        seed,
        delay: (0.05, 0.05),
        loss: 0.0,
        minutes: 30.0,
        ..Config::default()
    }
}

#[test]
fn v2_in_a_headwind_decides_as_in_the_twin() {
    same(lockstep(vec![Logic::V2StaleGreedy; 4], [-4.0, -3.0], 1));
}

#[test]
fn v1_and_a_v3_canary_decide_as_in_the_twin() {
    same(lockstep(
        vec![
            Logic::V3Bad,
            Logic::V1Lawnmower,
            Logic::V1Lawnmower,
            Logic::V1Lawnmower,
        ],
        [4.0, 3.0],
        2,
    ));
}

#[test]
fn calm_air_v1_decides_as_in_the_twin() {
    same(lockstep(vec![Logic::V1Lawnmower; 4], [0.0, 0.0], 3));
}

/// The first sortie of a brain process can end before the freshness period (600 s) is over and then reports no
/// `sector_age_p95`. Its bound (`payloads/fleet-policy.toml`) cannot fail on 30-minute runs, so no brain release
/// requires the number: such a report is not red, and the number stays in the report wherever it is measured.
#[test]
fn a_report_without_sector_age_is_not_red_under_the_brain_releases() {
    for release in ["brain-v1", "brain-v2", "brain-v3"] {
        let m = rii_proto::read_project(
            &Path::new(env!("CARGO_MANIFEST_DIR"))
                .join("../../payloads")
                .join(release),
        )
        .expect("the release reads");
        assert!(
            m.health.contains_key("sector_age_p95"),
            "{release}: the number keeps its bound and so its line in the report"
        );
        // Every other bounded number sits on its bound, which is inside it.
        let mut numbers: std::collections::BTreeMap<String, Option<f64>> = m
            .health
            .iter()
            .map(|(k, b)| (k.clone(), Some(b.min.or(b.max).unwrap_or(0.0))))
            .collect();
        numbers.insert("sector_age_p95".into(), None);
        let e = rii_proto::evaluate(&numbers, &m.health, &m.require);
        assert!(
            e.red.is_none(),
            "{release}: a report without sector_age_p95 is red: {:?}",
            e.red
        );
    }
}

/// What a drone reports after a sortie must hold every number the brain releases ask for (`require` in
/// `payloads/brain-v2/pixi.toml`): a number that is required and missing is a red report. The real brain left out
/// `empty_battery_landings` (the twin has it), so under the rii agent `demo-three` rolled v2 and a good model back.
/// Nobody is lost in this flight (v2, headwind, 30 minutes), so the number is 0. The first sortie of a process may end
/// before the freshness period (600 s) is over and then has no `sector_age_p95` (docs/brain.md, "Under the rii agent"),
/// so the other numbers are held to the second sortie on.
#[test]
fn a_sortie_report_holds_every_number_the_brain_releases_require() {
    let manifest = rii_proto::read_project(
        &Path::new(env!("CARGO_MANIFEST_DIR")).join("../../payloads/brain-v2"),
    )
    .expect("the v2 release reads");
    assert!(
        !manifest.require.is_empty(),
        "the release names no required numbers"
    );
    let (_, reports) = lockstep_run(&lockstep(vec![Logic::V2StaleGreedy; 4], [-4.0, -3.0], 1));
    assert!(
        reports.len() >= 4,
        "every drone lands at least once in 30 minutes, {} reports",
        reports.len()
    );
    for r in &reports {
        assert_eq!(
            r.numbers["empty_battery_landings"],
            Some(0.0),
            "sortie {}: nobody is lost in this flight",
            r.sortie
        );
        for name in manifest.require.iter().filter(|_| r.sortie >= 2) {
            assert!(
                r.numbers.get(name).copied().flatten().is_some(),
                "sortie {} reports no '{name}': {:?}",
                r.sortie,
                r.numbers
            );
        }
    }
}
