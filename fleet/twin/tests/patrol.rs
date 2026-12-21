//! Whole-fleet checks on the real site: the same seed gives the same trace, and the auction
//! never leaves a sector with two owners, even over a slow and lossy link.

use patrol_core::Logic;
use std::path::Path;
use twin::{coastal_strip, load_site, run, Config, Detector, Light};

fn site_dir() -> std::path::PathBuf {
    Path::new(env!("CARGO_MANIFEST_DIR"))
        .join("../..")
        .join(twin::DEFAULT_SITE)
}

fn site() -> std::sync::Arc<patrol_core::Site> {
    load_site(&site_dir()).expect("the site loads")
}

/// The defaults of the twin binary on this site: the site's own operating point (height, swath).
fn base() -> Config {
    let mut c = Config::default();
    let (agl, swath) =
        twin::site_operating_point(&site_dir()).expect("the site names its operating point");
    c.params.agl = agl;
    c.params.swath = swath;
    c
}

fn trace(cfg: &Config) -> (Vec<u8>, serde_json::Value) {
    let mut buf = Vec::new();
    let o = run(site(), cfg, Some(&mut buf));
    (buf, o.summary)
}

fn rough(seed: u64) -> Config {
    Config {
        seed,
        minutes: 20.0,
        wind: [-3.0, -2.0],
        gust: 1.0,
        delay: (0.0, 0.5),
        loss: 0.05,
        ..base()
    }
}

#[test]
fn the_same_seed_gives_the_same_trace() {
    let (a, sa) = trace(&rough(7));
    let (b, sb) = trace(&rough(7));
    assert!(a.len() > 100_000, "the trace is not empty");
    assert!(a == b, "two runs with one seed differ");
    assert_eq!(sa, sb);
    let (c, _) = trace(&rough(8));
    assert!(a != c, "another seed must give another trace");
}

#[test]
fn no_sector_has_two_owners_over_a_slow_lossy_link() {
    for fleet in [
        [Logic::V1Lawnmower; 4],
        [Logic::V2StaleGreedy; 4],
        [
            Logic::V2StaleGreedy,
            Logic::V1Lawnmower,
            Logic::V1Lawnmower,
            Logic::V1Lawnmower,
        ],
    ] {
        for seed in 1..=8 {
            let cfg = Config {
                fleet: fleet.to_vec(),
                ..rough(seed)
            };
            let s = run(site(), &cfg, None).summary;
            assert_eq!(
                s["sector_double_owner_s"].as_f64(),
                Some(0.0),
                "seed {seed} {:?}: {}",
                fleet,
                s["sector_double_owner_s"]
            );
            assert_eq!(
                s["pad_overbooked_steps"].as_u64(),
                Some(0),
                "seed {seed} {:?}: a pad was double-booked",
                fleet
            );
            assert_eq!(
                s["empty_battery_landings"].as_u64(),
                Some(0),
                "seed {seed} {:?}: a battery ran empty",
                fleet
            );
            assert!(
                s["min_airborne_after_first_minute"].as_u64().unwrap() >= 2,
                "seed {seed} {:?}: fewer than two in the air",
                fleet
            );
        }
    }
}

#[test]
fn a_silenced_drone_loses_its_sector_to_a_peer() {
    // Tuned on Nanaimo (84 m, 200 m swath): a peer takes the sector only when it next lands and bids again, so the
    // handover is bound to the sortie cycle (a battery is 18 min of flight), not to the 5 s silence: 1543 s for
    // this kill, up to ~2400 s over other drones and kill times. An hour of flight and 2.5 cycles as the bound.
    let cfg = Config {
        kill: Some((2, 300.0)),
        minutes: 60.0,
        ..base()
    };
    let s = run(site(), &cfg, None).summary;
    let after = s["killed_sector_retaken_after_s"]
        .as_f64()
        .expect("the sector was taken over");
    assert!(
        after >= 5.0,
        "taken over before the 5 s silence ran out: {after}"
    );
    assert!(
        after <= 2700.0,
        "the sector stayed ownerless for {after} s (2.5 sortie cycles)"
    );
    assert_eq!(s["sector_double_owner_s"].as_f64(), Some(0.0));
}

// ───────────────────────────── the way home: forecast against fact ─────────────────────────────

/// Every per-return error (fact − forecast) of a whole fleet, over the seeds.
fn return_errors(
    logic: Logic,
    wind: [f64; 2],
    gust: f64,
    seeds: std::ops::RangeInclusive<u64>,
) -> Vec<f64> {
    let mut all = vec![];
    for seed in seeds {
        let s = run(
            site(),
            &Config {
                fleet: vec![logic; 4],
                wind,
                gust,
                seed,
                ..base()
            },
            None,
        )
        .summary;
        for d in s["drones"].as_array().unwrap() {
            let e = &d["return_cost_error"];
            assert_eq!(
                e["returns"], d["landings"],
                "seed {seed}: one forecast per landing"
            );
            all.extend(
                e["each"]
                    .as_array()
                    .unwrap()
                    .iter()
                    .map(|v| v.as_f64().unwrap()),
            );
        }
    }
    all
}

fn median(v: &[f64]) -> f64 {
    let mut s = v.to_vec();
    s.sort_by(f64::total_cmp);
    s[s.len() / 2]
}

#[test]
fn in_calm_air_v2_and_v3_forecast_the_way_home_alike() {
    let (v2, v3) = (
        return_errors(Logic::V2StaleGreedy, [0.0; 2], 0.0, 1..=2),
        return_errors(Logic::V3Bad, [0.0; 2], 0.0, 1..=2),
    );
    assert!(!v2.is_empty());
    assert_eq!(v2, v3, "without wind the flaw has nothing to get wrong");
    // The forecast holds the 10 s margin, so the fact comes in under it, give or take a few seconds of the 84 m
    // climb and descent: the worst return on Nanaimo is +0.003 of the battery (3 s; the bound is 0.025).
    assert!(v2.iter().all(|e| *e < 0.005), "{v2:?}");
}

#[test]
fn under_wind_v3_underestimates_the_way_home_and_v2_does_not() {
    // A steady 5 m/s from the west with the stress scenario's gust. On Nanaimo the old test wind (-4,-3) blows the
    // fleet towards the two hubs' common side, so the way home is mostly a tailwind and the flaw hides; here it is a
    // headwind for the far sectors (median v2 -0.009, v3 0.000; worst v2 0.001, v3 0.059).
    let wind = [5.0, 0.0];
    let (v2, v3) = (
        return_errors(Logic::V2StaleGreedy, wind, 0.5, 1..=4),
        return_errors(Logic::V3Bad, wind, 0.5, 1..=4),
    );
    let (m2, m3) = (median(&v2), median(&v3));
    let (x2, x3) = (
        v2.iter().cloned().fold(f64::MIN, f64::max),
        v3.iter().cloned().fold(f64::MIN, f64::max),
    );
    assert!(
        m3 > m2 + 0.003,
        "v3 errs to the short side more often: median v2 {m2} v3 {m3}"
    );
    assert!(
        x3 > x2 + 0.01,
        "and its worst return is worse: max v2 {x2} v3 {x3}"
    );
    // The bound of the fleet's policy (payloads/fleet-policy.toml, [health] return_cost_error).
    let bound = policy_project().health["return_cost_error"].max.unwrap();
    assert!(x2 < bound, "v2 stays inside the bound {bound}: {x2}");
}

/// A brain project as the pre-flight reads it: its pixi.toml with the fleet's policy resolved.
fn policy_project() -> rii_proto::Manifest {
    rii_proto::read_project(&Path::new(env!("CARGO_MANIFEST_DIR")).join("../../payloads/brain-v3"))
        .expect("brain-v3 and the policy file read")
}

/// The pre-flight's stress scenario (payloads/fleet-policy.toml, [preflight.stress]): the whole
/// fleet on one logic, a steady wind from every compass point, every drone held to the bounds.
/// Returns the red runs as "from NW 5 m/s: drone 2: …".
fn stress_reds(logic: Logic, seed: u64) -> Vec<String> {
    let m = policy_project();
    let pf = m.preflight.unwrap();
    let st = pf.stress.unwrap();
    let mut reds = vec![];
    for (label, wind) in st.winds() {
        let cfg = Config {
            fleet: vec![logic; 4],
            wind,
            gust: st.gust(),
            seed,
            minutes: pf.minutes.unwrap_or(30.0),
            ..base()
        };
        let s = run(site(), &cfg, None).summary;
        for d in 1..=4 {
            if let Some(r) = rii_proto::reds(&rii_proto::check_health(
                &rii_proto::twin_numbers(&s, d),
                &m.health,
            )) {
                reds.push(format!("{label}: drone {d}: {r}"));
            }
        }
    }
    reds
}

#[test]
fn the_stress_scenario_catches_v3_and_passes_v2_and_v1() {
    // The tuning seeds (1, 2, 3 and 16, the weakest for v3), then the seeds a rollout flies: the policy's `first_seed` and
    // after, which no bound was chosen on. `rii preflight payloads/brain-vN --seeds 1-20` and `--seeds 1001-1020` fly twenty of
    // each (docs/patrol-design.md, "Stress scenario"; v2 is red on one held-out seed, 1020, which is not flown here).
    let pf = policy_project().preflight.unwrap();
    let rollout_seeds =
        (pf.first_seed.unwrap()..pf.first_seed.unwrap() + pf.seeds.unwrap()).map(u64::from);
    assert!(
        rollout_seeds.clone().all(|s| s > 20),
        "the rollout's seeds are not tuning seeds"
    );
    for seed in [1, 2, 3, 16].into_iter().chain(rollout_seeds) {
        assert!(
            !stress_reds(Logic::V3Bad, seed).is_empty(),
            "seed {seed}: the stress scenario must catch v3"
        );
        assert_eq!(
            stress_reds(Logic::V2StaleGreedy, seed),
            Vec::<String>::new(),
            "seed {seed}: v2 must pass"
        );
        assert_eq!(
            stress_reds(Logic::V1Lawnmower, seed),
            Vec::<String>::new(),
            "seed {seed}: v1 must pass"
        );
    }
}

// ───────────────────────────── freshness targets ─────────────────────────────

#[test]
fn a_longer_freshness_target_is_held_at_least_as_often() {
    let cfg = Config {
        minutes: 60.0,
        targets: vec![600.0, 900.0, 1200.0, 1800.0],
        ..base()
    };
    let s = run(site(), &cfg, None).summary;
    let ft = &s["fresh_targets"];
    assert_eq!(
        ft["window_from_s"].as_f64(),
        Some(1800.0),
        "one window for all, after the largest T"
    );
    let shares: Vec<f64> = ft["targets"]
        .as_array()
        .unwrap()
        .iter()
        .map(|t| t["all_sectors_fresh_share"].as_f64().unwrap())
        .collect();
    assert_eq!(shares.len(), 4);
    assert!(shares.windows(2).all(|w| w[0] <= w[1]), "{shares:?}");
    assert!(shares[3] > 0.0, "{shares:?}");
}

// ───────────────────────────── the boat detector ─────────────────────────────

fn model(name: &str, day: (f64, f64), evening: (f64, f64)) -> Detector {
    Detector::parse(&format!(
        "schema = \"robolab.detector.v2\"\nname = \"{name}\"\n[day]\np_detect = {}\nfalse_per_km = {}\n[evening]\np_detect = {}\nfalse_per_km = {}\n",
        day.0, day.1, evening.0, evening.1
    ))
    .unwrap()
}

fn with(det: Detector, light: Light, seed: u64) -> Config {
    Config {
        detector: Some(det),
        light,
        seed,
        ..base()
    }
}

#[test]
fn the_coastal_strip_is_sea_on_the_real_site() {
    let site = site();
    let strip = coastal_strip(&site);
    assert!(strip.len() > 50, "{} cells", strip.len());
    assert!(strip.iter().all(|&i| site.heights[i] <= 0.0));
}

#[test]
fn without_a_detector_there_are_no_boats_and_no_numbers() {
    let s = run(site(), &base(), None).summary;
    assert!(s["detector"].is_null());
    assert!(s["drones"]
        .as_array()
        .unwrap()
        .iter()
        .all(|d| d["detector"].is_null()));
}

#[test]
fn the_same_seed_gives_the_same_boats_and_alarms() {
    let cfg = with(model("m", (0.9, 0.03), (0.6, 1.0)), Light::Evening, 3);
    let (a, sa) = trace(&cfg);
    let (b, sb) = trace(&cfg);
    assert!(a == b, "two runs with one seed differ");
    assert_eq!(sa["detector"], sb["detector"]);
    assert!(sa["detector"]["false_alarms"].as_u64().unwrap() > 0);
}

#[test]
fn a_perfect_detector_finds_boats_and_never_raises_false_alarms() {
    let s = run(
        site(),
        &with(model("perfect", (1.0, 0.0), (1.0, 0.0)), Light::Day, 1),
        None,
    )
    .summary;
    let d = &s["detector"];
    assert_eq!(d["false_alarms"].as_u64(), Some(0));
    assert!(d["detected"].as_u64().unwrap() >= 4, "{d}");
    assert_eq!(
        d["detected"].as_u64().unwrap() + d["missed"].as_u64().unwrap(),
        8
    );
    assert!(
        d["mean_time_to_detect_s"].as_f64().unwrap() < 900.0,
        "found while the boat was there: {d}"
    );
    // Each find is one circle of ~60 s, unless the drone was on its way home (then it does not circle).
    let circling = d["circling_s"].as_f64().unwrap();
    assert!(
        circling > 0.0 && circling <= d["detected"].as_f64().unwrap() * 60.0 + 1.0,
        "{d}"
    );
}

#[test]
fn the_evening_blind_model_raises_false_alarms_in_the_evening_only() {
    let good = || model("good", (0.9, 0.03), (0.8, 0.05));
    let blind = || model("blind", (0.9, 0.03), (0.55, 1.2));
    let fa = |det: Detector, light: Light| -> u64 {
        (1..=3)
            .map(|seed| {
                run(site(), &with(det.clone(), light, seed), None).summary["detector"]
                    ["false_alarms"]
                    .as_u64()
                    .unwrap()
            })
            .sum()
    };
    let (good_eve, blind_eve, blind_day, good_day) = (
        fa(good(), Light::Evening),
        fa(blind(), Light::Evening),
        fa(blind(), Light::Day),
        fa(good(), Light::Day),
    );
    assert_eq!(
        blind_day, good_day,
        "by day the two models are the same numbers"
    );
    assert!(
        blind_eve > 5 * good_eve.max(1),
        "evening: blind {blind_eve} good {good_eve}"
    );
    assert!(
        blind_eve > 5 * blind_day.max(1),
        "blind: evening {blind_eve} day {blind_day}"
    );
}

// ───────────────────────────── the default site ─────────────────────────────

#[test]
fn the_default_site_is_nanaimo_with_its_operating_point() {
    assert_eq!(
        twin::DEFAULT_SITE,
        twin::DEFAULT_SITE.trim(),
        "patrol/DEFAULT_SITE is one bare path"
    );
    assert!(site_dir().join("site.json").exists());
    assert_eq!(twin::site_operating_point(&site_dir()), Some((84.0, 200.0)));
}

// ───────────────────────────── input the run must not panic on ─────────────────────────────

#[test]
fn a_fleet_the_site_cannot_hold_is_an_error_to_ask_about() {
    let s = site();
    let v2 = Logic::parse("v2").unwrap();
    let pads: usize = s.hubs.iter().map(|h| h.pads as usize).sum();
    assert!(twin::check(
        &s,
        &Config {
            fleet: vec![v2; pads],
            ..base()
        }
    )
    .is_ok());
    let e = twin::check(
        &s,
        &Config {
            fleet: vec![v2; pads + 1],
            ..base()
        },
    )
    .unwrap_err();
    assert!(e.contains("more drones than pads"), "{e}");
    // Drone ids are a byte: 256 drones fail on that even where there are pads for them.
    let mut roomy = (*s).clone();
    roomy.hubs.iter_mut().for_each(|h| h.pads = 255);
    let e = twin::check(
        &roomy,
        &Config {
            fleet: vec![v2; 256],
            ..base()
        },
    )
    .unwrap_err();
    assert!(e.contains("at most 255"), "{e}");
    assert!(twin::check(
        &roomy,
        &Config {
            fleet: vec![v2; 255],
            ..base()
        }
    )
    .is_ok());
}

#[test]
fn a_site_whose_hubs_or_pads_do_not_fit_a_byte_is_refused() {
    let dir = std::env::temp_dir().join(format!("twin-site-{}", std::process::id()));
    std::fs::create_dir_all(&dir).unwrap();
    let hub = |pads: &str| {
        format!(r#"{{"name": "a", "local_m": [0.0, 0.0], "z_m": 0.0, "pads": {pads}}}"#)
    };
    let load = |hubs: Vec<String>| {
        std::fs::write(
            dir.join("site.json"),
            format!(
                r#"{{"bbox": {{"rows": 1, "cols": 1}}, "grid": {{"sp_m": 30.0}}, "hubs": [{}]}}"#,
                hubs.join(",")
            ),
        )
        .unwrap();
        load_site(&dir)
            .err()
            .unwrap_or_else(|| "loaded".to_string())
    };
    let e = load(vec![hub("300")]);
    assert!(e.contains("hubs[0].pads") && e.contains("300"), "{e}");
    let e = load(vec![hub("2.5")]);
    assert!(e.contains("not a whole number"), "{e}");
    let e = load((0..257).map(|_| hub("2")).collect());
    assert!(e.contains("at most 256"), "{e}");
    // In range, the error is the missing rasters, not the hubs.
    let e = load(vec![hub("255"), hub("2")]);
    assert!(e.contains("sectors.npy"), "{e}");
    let _ = std::fs::remove_dir_all(&dir);
}

/// A writer on a full disk.
struct Full;

impl std::io::Write for Full {
    fn write(&mut self, _: &[u8]) -> std::io::Result<usize> {
        Err(std::io::Error::other("disk full"))
    }
    fn flush(&mut self) -> std::io::Result<()> {
        Ok(())
    }
}

#[test]
fn a_trace_that_cannot_be_written_is_reported_and_the_run_still_ends() {
    let cfg = Config {
        minutes: 1.0,
        ..base()
    };
    let o = run(site(), &cfg, Some(&mut Full));
    assert!(
        o.trace_error
            .as_deref()
            .is_some_and(|e| e.contains("disk full")),
        "{:?}",
        o.trace_error
    );
    assert!(
        o.summary["freshness_whole_run"].is_object(),
        "the summary is whole"
    );
    let mut buf = Vec::new();
    let ok = run(site(), &cfg, Some(&mut buf));
    assert!(ok.trace_error.is_none() && !buf.is_empty());
    assert_eq!(
        ok.summary, o.summary,
        "the numbers do not depend on the trace"
    );
}
