//! The pre-flight's scenes: which seeds a rollout flies, what the scenes of lost mail, a silenced drone and boats are made of,
//! and how they are judged. The scenes that fly need the built `twin` (`pixi run test` builds the workspace first; a plain
//! `cargo test` builds it here).

use rii::{fly_scenes, preflight_scenes, preflight_seeds, read_release, Scene};
use std::path::{Path, PathBuf};
use std::process::Command;

fn repo() -> PathBuf {
    Path::new(env!("CARGO_MANIFEST_DIR"))
        .join("../..")
        .canonicalize()
        .unwrap()
}

/// The twin of the profile this test was built in, made current once per test process.
fn twin() -> PathBuf {
    static ONCE: std::sync::Once = std::sync::Once::new();
    let release = !cfg!(debug_assertions);
    ONCE.call_once(|| {
        let mut c = Command::new(env!("CARGO"));
        c.args([
            "build",
            "--locked",
            "--quiet",
            "-p",
            "twin",
            "--manifest-path",
        ])
        .arg(repo().join("fleet/Cargo.toml"));
        if release {
            c.arg("--release");
        }
        let out = c.output().expect("cannot run cargo");
        assert!(
            out.status.success(),
            "building the twin failed: {}",
            String::from_utf8_lossy(&out.stderr)
        );
    });
    let target = std::env::var_os("CARGO_TARGET_DIR")
        .map(PathBuf::from)
        .unwrap_or_else(|| repo().join("fleet/target"));
    target
        .join(if release { "release" } else { "debug" })
        .join("twin")
}

fn project(v: &str) -> rii_proto::Manifest {
    read_release(&repo().join("payloads").join(format!("brain-{v}"))).unwrap()
}

/// The scenes of `seeds` for a release, the pre-flight's own way (canary 1, four drones).
fn scenes(v: &str, seeds: &[u32]) -> (rii_proto::Manifest, Vec<Scene>) {
    let m = project(v);
    let pf = m.preflight.clone().unwrap();
    let s = preflight_scenes(&pf, pf.wind.unwrap(), pf.gust.unwrap(), seeds, 1, 4).unwrap();
    (m, s)
}

fn fly(m: &rii_proto::Manifest, s: &[Scene]) -> Vec<rii::SceneResult> {
    fly_scenes(
        &twin(),
        &repo().join("patrol/site-bc"),
        m.preflight.as_ref().unwrap().minutes.unwrap(),
        s,
        &m.health,
        &m.require,
    )
    .unwrap()
}

#[test]
fn a_rollout_flies_seeds_that_no_bound_was_chosen_on() {
    // The bounds and scenes were tuned on seeds 1-20 (docs/patrol-design.md); the policy names a range after them.
    let seeds = preflight_seeds(project("v3").preflight.as_ref().unwrap());
    assert!(
        !seeds.is_empty() && seeds.iter().all(|&s| s > 20),
        "{seeds:?}"
    );
    assert_eq!(
        rii::seed_range(&seeds),
        format!("{}-{}", seeds[0], seeds[seeds.len() - 1])
    );
}

#[test]
fn every_seed_gets_the_canary_layout_the_stress_winds_and_the_three_scenes() {
    let (_, s) = scenes("v3", &[1001, 1002]);
    let of = |seed: u32| s.iter().filter(move |x| x.seed == seed).collect::<Vec<_>>();
    assert_eq!(of(1001).len(), 1 + 8 + 3);
    assert_eq!(s.len(), 24);
    let by = |seed: u32, needle: &str| {
        of(seed)
            .into_iter()
            .find(|x| x.label.contains(needle))
            .unwrap_or_else(|| panic!("no scene '{needle}'"))
    };
    let mail = by(1002, "lost mail");
    assert_eq!(mail.world.mail, Some((0.3, [0.5, 3.0])));
    assert_eq!(mail.judged, vec![1, 2, 3, 4]);
    assert_eq!(
        mail.fleet, "v3,v3,v3,v3",
        "the whole fleet flies the candidate"
    );
    let kill = by(1002, "silenced");
    assert_eq!(kill.world.kill, Some((2, 700.0)));
    assert_eq!(
        kill.judged,
        vec![1, 3, 4],
        "the silenced drone is not judged"
    );
    let boats = by(1002, "boats");
    assert_eq!(
        boats.world.boats.as_ref().map(|b| (b.0, b.2.as_str())),
        Some((8, "evening"))
    );
    let model = &boats.world.boats.as_ref().unwrap().1;
    assert!(
        model.exists() && model.file_name().unwrap() == "boat-good.toml",
        "the model is found from the policy's folder: {}",
        model.display()
    );
    // The weather of the three is the policy's `weather`, not the strong wind of the canary layout.
    assert!(mail.wind != of(1002)[0].wind && mail.wind == kill.wind && kill.wind == boats.wind);
}

#[test]
fn a_good_fleet_is_green_in_the_mail_scene_only_because_the_scene_has_its_own_bound() {
    // Lost and late mail makes two drones own one sector for a few seconds, whatever the release; [health] allows none.
    let (m, s) = scenes("v2", &[1001, 1002, 1003, 1004, 1005]);
    let mail: Vec<Scene> = s
        .iter()
        .filter(|x| x.label.contains("lost mail"))
        .cloned()
        .collect();
    let with = fly(&m, &mail);
    assert!(
        with.iter().all(|r| r.red.is_none()),
        "{:?}",
        with.iter().map(|r| &r.red).collect::<Vec<_>>()
    );
    let seen = with
        .iter()
        .filter_map(|r| r.numbers["auction_conflicts"])
        .fold(0.0, f64::max);
    assert!(
        seen > 0.0,
        "the scene is meant to make the auction conflict: {seen}"
    );
    let without: Vec<Scene> = mail
        .iter()
        .cloned()
        .map(|mut x| {
            x.own.clear();
            x
        })
        .collect();
    let red = fly(&m, &without);
    assert!(
        red.iter().any(|r| r
            .red
            .as_deref()
            .is_some_and(|w| w.contains("auction_conflicts"))),
        "under [health] alone the same flights are red"
    );
}

#[test]
fn the_silenced_drone_is_flown_and_its_sector_time_is_a_number_of_the_scene() {
    let (m, s) = scenes("v1", &[1001]);
    let kill: Vec<Scene> = s
        .iter()
        .filter(|x| x.label.contains("silenced"))
        .cloned()
        .collect();
    let r = fly(&m, &kill);
    assert!(r[0].red.is_none(), "{:?}", r[0].red);
    let t = r[0].numbers["retake_s"].expect("the scene reports retake_s");
    assert!(
        t > 0.0 && t <= 30.0 * 60.0 - 700.0,
        "{t}: seconds from the silence to a new owner, or what was left of the run"
    );
}

#[test]
fn a_scenes_own_bound_on_a_number_of_the_scene_is_held() {
    let (m, s) = scenes("v1", &[1001]);
    let mut boats: Vec<Scene> = s
        .iter()
        .filter(|x| x.label.contains("boats"))
        .cloned()
        .collect();
    let ok = fly(&m, &boats);
    let found = ok[0].numbers["boats_found"].expect("the scene reports boats_found");
    assert!(
        (0.0..=1.0).contains(&found) && ok[0].red.is_none(),
        "{found} {:?}",
        ok[0].red
    );
    boats[0].own.insert(
        "boats_found".into(),
        rii_proto::Bound {
            min: Some(1.01),
            max: None,
        },
    );
    let red = fly(&m, &boats);
    assert!(
        red[0]
            .red
            .as_deref()
            .is_some_and(|w| w.starts_with("boats_found")),
        "{:?}",
        red[0].red
    );
}
