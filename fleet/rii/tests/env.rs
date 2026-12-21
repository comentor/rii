//! The environment of a release, end to end, on real agents and the real pixi: every release with a
//! pixi.lock gets its own environment in its own folder (`pixi install --locked`), a rollback
//! switches back to the previous folder without calling pixi, and `--locked` refuses a lock that
//! does not match the manifest, before the running payload is touched.
//!
//! The release's environment holds no packages (tests/fixtures/empty-env), so this runs in a blink
//! and with no network; the perception releases (payloads/perception-*) are the same path with
//! numpy and onnxruntime in it (`pixi run demo-three`, docs/rii.md).

mod common;
use rii::{rollout, Device, Fleet, RolloutOpts};
use rii_agent::{find_pixi, serve, AgentCfg};
use rii_proto::{pack, Kind};
use std::path::{Path, PathBuf};
use std::time::{Duration, Instant};
use tempfile::TempDir;

/// Reports the release, the landing charge of the release and the environment it found itself in.
const PAYLOAD: &str = r#"#!/bin/sh
while true; do
  printf '{"release":"%s","model":null,"sortie":1,"at":0,"numbers":{"min_landing_charge":%s},"env_prefix":"%s"}' \
    "$RII_RELEASE" "$(cat charge.txt)" "${CONDA_PREFIX:-}" > "$RII_WORK/health.json.tmp"
  mv "$RII_WORK/health.json.tmp" "$RII_WORK/health.json"
  sleep 0.2
done
"#;

fn fixture() -> PathBuf {
    Path::new(env!("CARGO_MANIFEST_DIR")).join("tests/fixtures/empty-env")
}

/// A release of the empty-env project that lands with `charge`; `extra` is appended to its pixi.toml
/// (and the lock stays as it is).
fn project(dir: &Path, name: &str, charge: &str, extra: &str) -> PathBuf {
    let p = dir.join(name);
    std::fs::create_dir_all(&p).unwrap();
    let toml = std::fs::read_to_string(fixture().join("pixi.toml")).unwrap();
    std::fs::write(p.join("pixi.toml"), format!("{toml}{extra}")).unwrap();
    std::fs::copy(fixture().join("pixi.lock"), p.join("pixi.lock")).unwrap();
    std::fs::write(p.join("run.sh"), PAYLOAD).unwrap();
    std::fs::write(p.join("charge.txt"), charge).unwrap();
    p
}

/// The real pixi behind a wrapper that writes down every call, so a test can say "no pixi call".
fn pixi_with_log(dir: &Path) -> (PathBuf, PathBuf) {
    let real = find_pixi(None);
    assert!(
        real.is_absolute() && real.exists(),
        "these tests need pixi (PIXI_EXE, pixi on PATH or ~/.pixi/bin/pixi); found none"
    );
    let log = dir.join("pixi-calls.log");
    let wrapper = dir.join("pixi-logged");
    std::fs::write(
        &wrapper,
        format!(
            "#!/bin/sh\necho \"$*\" >> '{}'\nexec '{}' \"$@\"\n",
            log.display(),
            real.display()
        ),
    )
    .unwrap();
    use std::os::unix::fs::PermissionsExt;
    std::fs::set_permissions(&wrapper, std::fs::Permissions::from_mode(0o755)).unwrap();
    (wrapper, log)
}

fn calls(log: &Path) -> Vec<String> {
    std::fs::read_to_string(log)
        .unwrap_or_default()
        .lines()
        .map(String::from)
        .collect()
}

async fn agent(dir: &Path, name: &str, kind: Kind, index: u32, pixi: &Path) -> Device {
    let listener = tokio::net::TcpListener::bind("127.0.0.1:0").await.unwrap();
    let url = format!("https://{}", listener.local_addr().unwrap());
    let cfg = AgentCfg {
        name: name.into(),
        kind,
        root: dir.join(name),
        tls: rii_tls::testing::tls(name),
        index,
        keep: 3,
        pixi: pixi.to_path_buf(),
        hubs: vec![],
        reconcile_ms: 0,
        operator_keys: common::operator_keys(),
        fleet: common::FLEET.into(),
        enrolled: common::enrolment_of(&dir.join(name)),
    };
    tokio::spawn(async move { serve(listener, cfg).await.unwrap() });
    Device {
        name: name.into(),
        url,
        kind,
        index,
        pubkey: common::enrol(name, &dir.join(name)),
    }
}

/// The payload's own word on where it runs, once it reports under `release`.
async fn reported_prefix(fleet: &Fleet, d: &Device, release: &str) -> String {
    let until = Instant::now() + Duration::from_secs(10);
    loop {
        if let Some(h) = fleet.health(d).await.unwrap() {
            if h.release.as_deref() == Some(release) {
                return h.env_prefix.unwrap_or_default();
            }
        }
        assert!(
            Instant::now() < until,
            "{}: no report under {release}",
            d.name
        );
        tokio::time::sleep(Duration::from_millis(100)).await;
    }
}

#[tokio::test(flavor = "multi_thread")]
async fn every_release_gets_its_own_environment_and_a_rollback_calls_no_pixi() {
    let tmp = TempDir::new().unwrap();
    let (pixi, log) = pixi_with_log(tmp.path());
    let d1 = agent(tmp.path(), "d1", Kind::Drone, 1, &pixi).await;
    let fleet = common::fleet(tmp.path().to_path_buf(), vec![d1.clone()]);
    let releases = tmp.path().join("d1/releases");

    let (a_bytes, a) = pack(&project(tmp.path(), "a", "0.25", "")).unwrap();
    let (b_bytes, b) = pack(&project(tmp.path(), "b", "0.30", "")).unwrap();
    let s = fleet.send_release(&d1, &a_bytes, &a, true).await.unwrap();
    assert!(
        s.env
            .as_deref()
            .unwrap_or("")
            .starts_with("locked: installed"),
        "{:?}",
        s.env
    );
    let a_prefix = s.env_prefix.clone().unwrap();
    assert!(
        Path::new(&a_prefix).starts_with(std::fs::canonicalize(releases.join(&a)).unwrap())
            || Path::new(&a_prefix).starts_with(releases.join(&a)),
        "A's environment lives in A's folder: {a_prefix}"
    );
    assert_eq!(reported_prefix(&fleet, &d1, &a).await, a_prefix, "the payload runs in it (its CONDA_PREFIX), not in the environment of the agent or of the tests");
    // GET /system names the same environment, and what its lock resolves for this machine (nothing).
    let sys = fleet.system(&d1, true).await.unwrap();
    let lock = std::fs::read(fixture().join("pixi.lock")).unwrap();
    assert_eq!(sys.runtime.env_prefix.as_deref(), Some(a_prefix.as_str()));
    assert_eq!(
        (sys.runtime.lock_sha256.clone(), sys.runtime.lock_version),
        (Some(rii_proto::sha256_hex(&lock)), Some(7))
    );
    assert_eq!(
        (
            sys.runtime.package_count,
            sys.runtime.packages.as_ref().map(Vec::len),
            sys.runtime.packages_installed
        ),
        (Some(0), Some(0), Some(0))
    );
    assert!(
        sys.runtime.pixi_version.is_some(),
        "the real pixi answers --version"
    );
    assert!(
        sys.runtime.env_bytes.is_some(),
        "the environment's folder is there and measured"
    );

    let s = fleet.send_release(&d1, &b_bytes, &b, true).await.unwrap();
    let b_prefix = s.env_prefix.clone().unwrap();
    assert!(
        b_prefix.contains(&b) && b_prefix != a_prefix,
        "B gets its own environment: {b_prefix}"
    );
    assert_eq!(reported_prefix(&fleet, &d1, &b).await, b_prefix);
    assert!(
        Path::new(&a_prefix).is_dir(),
        "A's environment stays for a rollback"
    );
    let sys = fleet.system(&d1, true).await.unwrap();
    assert_eq!(
        (
            sys.runtime.previous_release.as_deref(),
            sys.runtime.previous_packages.as_ref().map(Vec::len)
        ),
        (Some(a.as_str()), Some(0)),
        "the release before is there for a diff"
    );
    let installs = calls(&log);
    assert_eq!(
        installs
            .iter()
            .filter(|c| c.starts_with("install --locked"))
            .count(),
        2,
        "{installs:?}"
    );

    let s = fleet.post(&d1, "/rollback").await.unwrap();
    assert_eq!(s.release.as_deref(), Some(a.as_str()));
    assert!(
        s.env.as_deref().unwrap_or("").contains("no pixi call"),
        "{:?}",
        s.env
    );
    assert_eq!(
        reported_prefix(&fleet, &d1, &a).await,
        a_prefix,
        "back in A's own environment"
    );
    assert_eq!(calls(&log), installs, "the rollback called no pixi at all");
    assert!(
        !releases.join(&b).join(".pixi").exists(),
        "the rolled-back release's environment is gone"
    );
    assert!(
        releases.join(&b).join("pixi.lock").exists(),
        "its files stay"
    );

    // B sent again: its environment is installed again (from the cache), not assumed.
    let s = fleet.send_release(&d1, &b_bytes, &b, true).await.unwrap();
    assert!(
        s.env
            .as_deref()
            .unwrap_or("")
            .starts_with("locked: installed"),
        "{:?}",
        s.env
    );
}

#[tokio::test(flavor = "multi_thread")]
async fn locked_refuses_a_lock_that_does_not_match_the_manifest_and_the_old_payload_keeps_running()
{
    let tmp = TempDir::new().unwrap();
    let (pixi, log) = pixi_with_log(tmp.path());
    let d1 = agent(tmp.path(), "d1", Kind::Drone, 1, &pixi).await;
    let fleet = common::fleet(tmp.path().to_path_buf(), vec![d1.clone()]);
    let (a_bytes, a) = pack(&project(tmp.path(), "a", "0.25", "")).unwrap();
    fleet.send_release(&d1, &a_bytes, &a, true).await.unwrap();
    reported_prefix(&fleet, &d1, &a).await;

    // A dependency in the manifest that the lock does not have: pixi must not solve it on the device.
    let (c_bytes, c) = pack(&project(
        tmp.path(),
        "c",
        "0.25",
        "\n[dependencies]\npython = \"3.13.*\"\n",
    ))
    .unwrap();
    let e = fleet
        .send_release(&d1, &c_bytes, &c, true)
        .await
        .expect_err("the release must be refused")
        .to_string();
    assert!(
        e.contains("422") && e.contains("not up-to-date"),
        "the refusal carries pixi's reason: {e}"
    );
    assert!(
        calls(&log)
            .iter()
            .any(|l| l.starts_with("install --locked")),
        "it was pixi install --locked that refused"
    );

    let s = fleet.state(&d1).await.unwrap();
    assert_eq!(
        s.release.as_deref(),
        Some(a.as_str()),
        "the history did not move"
    );
    assert_eq!(s.previous_release, None);
    assert!(s.running, "the old payload was never stopped");
    assert!(
        !tmp.path()
            .join("d1/releases")
            .join(&c)
            .join(".pixi")
            .exists(),
        "nothing half-installed is left"
    );
}

#[tokio::test(flavor = "multi_thread")]
async fn a_canary_whose_environment_is_refused_stops_the_rollout_and_nobody_else_is_touched() {
    let tmp = TempDir::new().unwrap();
    let (pixi, _) = pixi_with_log(tmp.path());
    let mut devices = vec![agent(tmp.path(), "hub", Kind::Hub, 0, &pixi).await];
    for i in 1..=3 {
        devices.push(agent(tmp.path(), &format!("d{i}"), Kind::Drone, i, &pixi).await);
    }
    let fleet = common::fleet(tmp.path().to_path_buf(), devices);
    let (a_bytes, a) = pack(&project(tmp.path(), "a", "0.25", "")).unwrap();
    for d in fleet.drones() {
        fleet.send_release(d, &a_bytes, &a, true).await.unwrap();
    }
    let bad = project(
        tmp.path(),
        "c",
        "0.25",
        "\n[dependencies]\npython = \"3.13.*\"\n",
    );
    let c = pack(&bad).unwrap().1;
    let opts = RolloutOpts {
        payload: bad,
        waves: None,
        model: None,
        wind: None,
        gust: None,
        light: None,
        skip_preflight: true,
        twin: None,
        site: "unused".into(),
        quiet: true,
        direct: true,
    };
    let rec = rollout(&fleet, &opts).await.unwrap();
    assert_eq!(rec.verdict, "rolled-back", "{:?}", rec.reason);
    assert_eq!(rec.canary.as_deref(), Some("d1"));
    assert!(
        rec.reason.as_deref().unwrap_or("").contains("refused"),
        "{:?}",
        rec.reason
    );
    for d in fleet.drones() {
        let s = fleet.state(d).await.unwrap();
        assert_eq!(
            s.release.as_deref(),
            Some(a.as_str()),
            "{} is on the old release",
            d.name
        );
        assert!(s.running, "{} runs it", d.name);
        if d.name != "d1" {
            assert!(
                !s.releases.contains(&c),
                "{} never received the release",
                d.name
            );
        }
    }
}
