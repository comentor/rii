//! THE BUTTONS, IN ORDER, on the default site (Nanaimo), with the real binaries and the pull path.
//!
//! SLOW (see the measured time in docs/brain.md, "Under the rii agent"). It flies the BUILT binaries `rii-agent`, `brain` and `twin` from
//! fleet/target/release, which a plain `cargo test` does not rebuild (only packages with tests get their
//! bins built): `built()` builds the workspace first (once; nothing to do after `pixi run test`, whose
//! task has built it already), so a binary is never older than the source it is meant to test. It also
//! needs pixi and a warm pixi cache for the three perception releases (`pixi run demo-three` warms it).
//!
//! Six real `rii-agent` processes (2 hubs, 4 drones; the drones run the real `brain`, one process per drone, Zenoh peers
//! on localhost, time scale 30; the twin flies only the pre-flight), the CLI's own `rollout()` with no `--direct`: the same story as the buttons of mission
//! control (`fleet/rii-ui/src/term.rs`, `PRESETS`) and `scripts/demo-three.sh`. Every verdict is
//! asserted, so a change to the brain, the policy, the site or the rollout that breaks the story fails here.

mod common;
use rii::{rollout, Device, Fleet, RolloutOpts};
use rii_proto::Kind;
use std::path::{Path, PathBuf};
use std::process::{Child, Command, Stdio};
use std::time::Duration;
use tempfile::TempDir;

/// Lines of each drone's `work/run.log` a wrong verdict prints. After the seven rollouts of one demo-three run two drones
/// had 97 and 145 lines in it, so this is the last few rollouts of each drone.
const LOG_TAIL: usize = 60;

fn repo() -> PathBuf {
    Path::new(env!("CARGO_MANIFEST_DIR"))
        .join("../..")
        .canonicalize()
        .unwrap()
}

/// The model manifests of the story: `good` is boat-good, `blind` is boat-evening-blind (`payloads/models/`, each beside the
/// network and golden frames it names). The path is relative to the repository, as `press` takes it.
fn model_package(which: &str) -> String {
    let m = match which {
        "good" => "payloads/models/boat-good.toml",
        "blind" => "payloads/models/boat-evening-blind.toml",
        other => panic!("no model called {other}"),
    };
    assert!(repo().join(m).is_file(), "{m}");
    m.to_string()
}

/// `cargo build` for the manifest, as the `pixi run test` task does it (`--locked`, the profile the tests were built in).
/// `Err` has the end of cargo's own words.
fn build(manifest: &Path, release: bool, target_dir: Option<&Path>) -> Result<(), String> {
    let mut c = Command::new(env!("CARGO"));
    c.args(["build", "--locked", "--quiet", "--manifest-path"])
        .arg(manifest);
    if release {
        c.arg("--release");
    }
    if let Some(t) = target_dir {
        c.arg("--target-dir").arg(t);
    }
    let out = c
        .output()
        .map_err(|e| format!("cannot run {}: {e}", env!("CARGO")))?;
    if out.status.success() {
        return Ok(());
    }
    let said = String::from_utf8_lossy(&out.stderr);
    let lines: Vec<&str> = said.lines().collect();
    Err(format!(
        "cargo build failed:\n{}",
        lines[lines.len().saturating_sub(30)..].join("\n")
    ))
}

/// Makes the binaries the story flies current, once per test process (both tests ask). A plain `cargo test`
/// builds only the bins of the package whose tests it runs, so `rii-agent`, `brain` and `twin` would be
/// whatever an earlier build left; a stale one fails here in ways that do not say so ("another rollout is
/// writing to this fleet"). Under `pixi run test` the workspace is built already and this finds nothing to do.
fn built() {
    static ONCE: std::sync::Once = std::sync::Once::new();
    ONCE.call_once(|| {
        if let Err(e) = build(
            &Path::new(env!("CARGO_MANIFEST_DIR")).join("../Cargo.toml"),
            !cfg!(debug_assertions),
            None,
        ) {
            panic!("the binaries the story flies could not be built: {e}");
        }
    });
}

/// The workspace's target folder for the profile this test was built in.
fn bin(name: &str) -> PathBuf {
    built();
    let profile = if cfg!(debug_assertions) {
        "debug"
    } else {
        "release"
    };
    let target = std::env::var_os("CARGO_TARGET_DIR")
        .map(PathBuf::from)
        .unwrap_or_else(|| Path::new(env!("CARGO_MANIFEST_DIR")).join("../target"));
    let p = target.join(profile).join(name);
    assert!(p.exists(), "{} is not built: run `pixi run test` (it builds the workspace first), or cargo build --release --manifest-path fleet/Cargo.toml", p.display());
    p
}

#[test]
fn a_binary_that_is_out_of_date_is_rebuilt_before_the_story_flies_it_and_a_failed_build_says_so() {
    let tmp = TempDir::new().unwrap();
    let dir = tmp.path().join("probe");
    std::fs::create_dir_all(dir.join("src")).unwrap();
    std::fs::write(
        dir.join("Cargo.toml"),
        "[package]\nname = \"probe\"\nversion = \"0.0.0\"\nedition = \"2021\"\n",
    )
    .unwrap();
    std::fs::write(
        dir.join("Cargo.lock"),
        "version = 3\n\n[[package]]\nname = \"probe\"\nversion = \"0.0.0\"\n",
    )
    .unwrap();
    let (manifest, target) = (dir.join("Cargo.toml"), tmp.path().join("target"));
    let says = || {
        String::from_utf8(
            Command::new(target.join("debug/probe"))
                .output()
                .unwrap()
                .stdout,
        )
        .unwrap()
    };

    std::fs::write(dir.join("src/main.rs"), "fn main() { print!(\"one\"); }").unwrap();
    build(&manifest, false, Some(&target)).unwrap();
    assert_eq!(says(), "one");
    // The source changes. Without a build the binary on disk is still the old one: this is what a story that
    // only checks that the file exists flies.
    std::fs::write(dir.join("src/main.rs"), "fn main() { print!(\"two\"); }").unwrap();
    assert_eq!(says(), "one");
    build(&manifest, false, Some(&target)).unwrap();
    assert_eq!(says(), "two", "the build makes it current");

    // A source that does not build is an error with cargo's words, and not a story that flies the old binary.
    std::fs::write(dir.join("src/main.rs"), "fn main() { this_is_not_rust }").unwrap();
    let e = build(&manifest, false, Some(&target)).unwrap_err();
    assert!(
        e.starts_with("cargo build failed") && e.contains("this_is_not_rust"),
        "{e}"
    );
}

fn free_port() -> u16 {
    std::net::TcpListener::bind("127.0.0.1:0")
        .unwrap()
        .local_addr()
        .unwrap()
        .port()
}

/// A base for the local Zenoh mesh of one world: hubs at `base + 1`, `base + 2`, the four drones at `base + 11 ..= base + 14`
/// (`brain --mesh-base`, which a brain under the agent reads from `RII_MESH_BASE`: it has no command line of its own, and
/// without a base the four brains of a world would never meet). Every slot is free when this returns and none is one of
/// `avoid` (the agents' own ports) or lies within 20 of a base given out before in this process.
fn free_mesh_base(avoid: &[u16]) -> u16 {
    static GIVEN: std::sync::Mutex<Vec<u16>> = std::sync::Mutex::new(Vec::new());
    const SLOTS: [u16; 6] = [1, 2, 11, 12, 13, 14];
    let mut given = GIVEN.lock().unwrap();
    loop {
        let base = free_port();
        if base > 65535 - 20 || given.iter().any(|g| g.abs_diff(base) <= 20) {
            continue;
        }
        let ports: Vec<u16> = SLOTS.iter().map(|s| base + s).collect();
        if ports.iter().any(|p| avoid.contains(p))
            || ports
                .iter()
                .any(|p| std::net::TcpListener::bind(("127.0.0.1", *p)).is_err())
        {
            continue;
        }
        given.push(base);
        return base;
    }
}

/// One world at a time in this process. The brains fly at time scale 30 and a loaded machine makes a time-scaled run
/// fail for no fault of the code (docs/brain.md, "Under the rii agent"), so the two tests wait for each other.
static ONE_WORLD: tokio::sync::Mutex<()> = tokio::sync::Mutex::const_new(());

/// The agents; they die with the test. SIGTERM first: an agent that gets it stops its payload (the brain) in order before it
/// goes. A SIGKILL on the agent gives the brain no such chance; it ends only when its next line to the closed pipe fails
/// (`dropping_the_agents_stops_the_brains_they_started`). The kill stays as the last word for an agent that does not go in time.
struct Agents(Vec<Child>);
impl Drop for Agents {
    fn drop(&mut self) {
        for c in &self.0 {
            let _ = Command::new("kill")
                .args(["-TERM", &c.id().to_string()])
                .status();
        }
        let until = std::time::Instant::now() + Duration::from_secs(30);
        for c in &mut self.0 {
            while matches!(c.try_wait(), Ok(None)) && std::time::Instant::now() < until {
                std::thread::sleep(Duration::from_millis(50));
            }
            if matches!(c.try_wait(), Ok(None)) {
                let _ = c.kill();
                let _ = c.wait();
            }
        }
    }
}

struct World {
    _tmp: TempDir,
    agents: Agents,
    fleet: Fleet,
    site: PathBuf,
    /// Held for the life of the world (`ONE_WORLD`); the last field, so it is let go last.
    _one: tokio::sync::MutexGuard<'static, ()>,
}

/// 2 hubs + 4 drones, clean state, like `scripts/local-fleet.sh up` (d1, d2 home on the beach hub; d3, d4 on the hill hub).
async fn world() -> World {
    let one = ONE_WORLD.lock().await;
    let tmp = TempDir::new().unwrap();
    let site = repo().join(
        std::fs::read_to_string(repo().join("patrol/DEFAULT_SITE"))
            .unwrap()
            .trim(),
    );
    let mut ports = std::collections::BTreeMap::new();
    for n in ["hub-beach", "hub-hill", "d1", "d2", "d3", "d4"] {
        ports.insert(n, free_port());
    }
    let mesh_base = free_mesh_base(&ports.values().copied().collect::<Vec<_>>());
    let url = |n: &str| format!("https://127.0.0.1:{}", ports[n]);
    let mut agents = Agents(vec![]);
    let mut devices = vec![];
    // The agents are separate processes: they are given the operator's public key and a fleet file with the devices' keys.
    let op_pub = tmp.path().join("operator.pub");
    std::fs::write(&op_pub, format!("{}\n", common::operator_keys().join("\n"))).unwrap();
    let mut fleet_file = String::new();
    let mut keys = std::collections::BTreeMap::new();
    for n in ["hub-beach", "hub-hill", "d1", "d2", "d3", "d4"] {
        let k = common::enrol(n, &tmp.path().join(n)).unwrap();
        fleet_file.push_str(&format!("[[device]]\nname = \"{n}\"\npubkey = \"{k}\"\n"));
        keys.insert(n, k);
    }
    let fleet_path = tmp.path().join("fleet.toml");
    std::fs::write(&fleet_path, fleet_file).unwrap();
    for (name, kind, index) in [
        ("hub-beach", Kind::Hub, 0u32),
        ("hub-hill", Kind::Hub, 0),
        ("d1", Kind::Drone, 1),
        ("d2", Kind::Drone, 2),
        ("d3", Kind::Drone, 3),
        ("d4", Kind::Drone, 4),
    ] {
        let mut c = Command::new(bin("rii-agent"));
        c.args([
            "--name",
            name,
            "--kind",
            if kind == Kind::Hub { "hub" } else { "drone" },
            "--index",
            &index.to_string(),
        ])
        .args(["--listen", &format!("127.0.0.1:{}", ports[name]), "--root"])
        .arg(tmp.path().join(name))
        .arg("--operator-keys")
        .arg(&op_pub)
        .arg("--fleet-file")
        .arg(&fleet_path)
        .env(
            "RII_TLS_DIR",
            rii_tls::testing::dir_for(name, "ok", &Default::default()),
        )
        .env("RII_TWIN", bin("twin"))
        .env("RII_SITE", &site)
        .stdin(Stdio::null())
        .stdout(Stdio::null())
        .stderr(Stdio::null());
        if kind == Kind::Drone {
            c.env("RII_MESH_BASE", mesh_base.to_string());
            let (home, other) = if index <= 2 {
                ("hub-beach", "hub-hill")
            } else {
                ("hub-hill", "hub-beach")
            };
            c.args([
                "--hub",
                &format!("{home}={}", url(home)),
                "--hub",
                &format!("{other}={}", url(other)),
            ]);
        }
        agents.0.push(c.spawn().expect("cannot start rii-agent"));
        devices.push(Device {
            name: name.into(),
            url: url(name),
            kind,
            index,
            pubkey: Some(keys[name].clone()),
        });
    }
    tokio::time::sleep(Duration::from_secs(1)).await;
    World {
        _tmp: tmp,
        agents,
        fleet: common::fleet(PathBuf::from("."), devices),
        site,
        _one: one,
    }
}

impl World {
    /// The end of what a drone's agent and payload said (`work/run.log`, after the rotated `run.log.1` when there is
    /// one): a failed story shows it, because the agents themselves print nothing.
    fn log_tail(&self, name: &str) -> String {
        let work = self._tmp.path().join(name).join("work");
        let text: Vec<String> = ["run.log.1", "run.log"]
            .iter()
            .filter_map(|f| std::fs::read_to_string(work.join(f)).ok())
            .collect();
        let lines: Vec<&str> = text.iter().flat_map(|t| t.lines()).collect();
        if lines.is_empty() {
            return format!("--- {name}: work/run.log is missing or empty ---");
        }
        format!(
            "--- {name}: the last lines of work/run.log ---\n{}",
            lines[lines.len().saturating_sub(LOG_TAIL)..].join("\n")
        )
    }

    /// The same for every drone. A rollout can stop on any of the four, and the logs live in a folder that is gone when
    /// the test ends, so this is taken at the moment a verdict is wrong, not at the end of the story.
    fn log_tails(&self) -> String {
        ["d1", "d2", "d3", "d4"]
            .map(|n| self.log_tail(n))
            .join("\n")
    }

    /// `rii run <project> --node d1..d4` (the "brain v1 on every drone" button).
    async fn run_v1(&self) {
        let (bytes, id) = rii_proto::pack(&repo().join("payloads/brain-v1")).unwrap();
        for d in self.fleet.drones() {
            self.fleet.send_release(d, &bytes, &id, true).await.unwrap();
        }
    }

    /// `rii rollout <project> [--model m] --waves 1,3`: the verdict and why (`model`: a path, relative to the repository or absolute).
    async fn press(
        &self,
        project: &str,
        model: Option<&str>,
        skip_preflight: bool,
    ) -> (String, String) {
        let opts = RolloutOpts {
            payload: repo().join(project),
            waves: Some(vec![1, 3]),
            model: model.map(|m| repo().join(m)),
            wind: None,
            gust: None,
            light: None,
            skip_preflight,
            twin: Some(bin("twin")),
            site: self.site.clone(),
            quiet: true,
            direct: false,
        };
        let rec = rollout(&self.fleet, &opts)
            .await
            .unwrap_or_else(|e| panic!("{project} {model:?}: {e:#}"));
        (rec.verdict.clone(), rec.reason.clone().unwrap_or_default())
    }
}

#[tokio::test(flavor = "multi_thread")]
async fn the_buttons_in_order_on_the_default_site_give_their_verdicts() {
    let w = world().await;
    w.run_v1().await;
    let (good, blind) = (model_package("good"), model_package("blind"));
    let mut got: Vec<(&str, String, String)> = vec![];
    let mut mismatches: Vec<String> = vec![];
    for (label, project, model, want) in [
        ("brain v2", "payloads/brain-v2", None, "green"),
        (
            "brain v3 (no wind on the way home)",
            "payloads/brain-v3",
            None,
            "red-preflight",
        ),
        (
            "boat-good",
            "payloads/brain-v2",
            Some(good.as_str()),
            "green",
        ),
        (
            "boat-evening-blind",
            "payloads/brain-v2",
            Some(blind.as_str()),
            "rolled-back",
        ),
        (
            "onnxruntime 1.31",
            "payloads/perception-ort131",
            None,
            "green",
        ),
        (
            "onnxruntime 1.32",
            "payloads/perception-ort132",
            None,
            "green",
        ),
        (
            "onnxruntime 1.11 (bad lock)",
            "payloads/perception-ort111",
            None,
            "rolled-back",
        ),
    ] {
        let (verdict, why) = w.press(project, model, false).await;
        eprintln!("{label}: {verdict} {why}");
        if verdict != want {
            mismatches.push(format!(
                "{label}: expected {want}, got {verdict} ({why})\n{}",
                w.log_tails()
            ));
        }
        got.push((label, verdict, why));
    }
    assert!(
        mismatches.is_empty(),
        "the story broke:\n{}",
        mismatches.join("\n")
    );
    // v3 must be red for the reason it exists: the wind on the way home. That verdict is the pre-flight's, flown in the twin
    // (no brain is started for it), so the number is the twin's (the first red run on the rollout's own seeds, 1001 and after: docs/patrol-design.md, "Held-out seeds").
    assert!(
        got[1].2.contains("return_cost_error"),
        "v3 must be stopped for its way-home forecast, not for something else: {}",
        got[1].2
    );
    // The blind model is stopped by the canary's false alarms, and the code stays on v2. The canary flies the real brain, which
    // counts them over its own sortie; the number is not the twin's (13.3 with the stand-in) and it varies a little from run to
    // run (22, 28 and 31 were seen), so only the name of the number is asserted, not its value.
    assert!(
        got[3].2.contains("false_alarms"),
        "the blind model must go back for its false alarms: {}",
        got[3].2
    );
    drop(w.agents);
}

/// The first model a fleet ever gets is rolled back: "no model" is a valid previous state, so the
/// rollback is complete and every drone runs without a model again (it used to fail with
/// "it had no model before, so there is nothing to go back to").
#[tokio::test(flavor = "multi_thread")]
async fn a_first_model_that_is_rolled_back_goes_back_to_no_model() {
    let w = world().await;
    w.run_v1().await;
    let blind = model_package("blind");
    let (verdict, why) = w
        .press("payloads/brain-v2", Some(blind.as_str()), false)
        .await;
    assert_eq!(verdict, "rolled-back", "{why}");
    assert!(
        !why.contains("nothing to go back to") && !why.contains("INCOMPLETE"),
        "{why}"
    );
    for d in w.fleet.drones() {
        let r = w.fleet.report_of(&d.name).await.expect("a report");
        assert_eq!(r.model, None, "{} runs with no model again", d.name);
    }
    drop(w.agents);
}

/// Whether a process is still there (`ps`, as the agent itself asks, `proc_started`).
fn alive(pid: i64) -> bool {
    let o = Command::new("ps")
        .args(["-o", "lstart=", "-p", &pid.to_string()])
        .stdin(Stdio::null())
        .output()
        .unwrap();
    o.status.success() && !String::from_utf8_lossy(&o.stdout).trim().is_empty()
}

/// Stopping the story's agents stops the brains they started, in order. The drones fly the real `brain` at time scale 30. On
/// SIGTERM the agent stops its payload and the brain says it is stopped (into `work/run.log`, which the agent keeps); on SIGKILL
/// (what `Agents::drop` did before it sent SIGTERM first) nobody asks the brain to stop: with that drop the test fails, the
/// four brains of the world were still flying 5 s after their agents were killed (and gone a minute later, probably when a line to
/// the closed pipe failed). The test waits until the brain has said it is up: an earlier version dropped the agents at once,
/// while the brain was still starting, and passed with the SIGKILL drop too (probably the brain ended on its first line to the closed pipe).
#[tokio::test(flavor = "multi_thread")]
async fn dropping_the_agents_stops_the_brains_they_started() {
    let w = world().await;
    w.run_v1().await;
    let pidfile = w._tmp.path().join("d1/payload.pid.json");
    let pid = {
        let until = std::time::Instant::now() + Duration::from_secs(30);
        loop {
            let pid = std::fs::read_to_string(&pidfile)
                .ok()
                .and_then(|t| serde_json::from_str::<serde_json::Value>(&t).ok())
                .and_then(|v| v["pid"].as_i64());
            match pid {
                Some(p) if alive(p) => break p,
                _ if std::time::Instant::now() > until => panic!(
                    "no brain runs on d1 after 30 s ({} {:?})",
                    pidfile.display(),
                    std::fs::read_to_string(&pidfile)
                ),
                _ => tokio::time::sleep(Duration::from_millis(200)).await,
            }
        }
    };
    // The brain handles SIGTERM only once it is up (its first line says so); one that is still starting just dies of it.
    let logfile = w._tmp.path().join("d1/work/run.log");
    let until = std::time::Instant::now() + Duration::from_secs(60);
    while !std::fs::read_to_string(&logfile)
        .unwrap_or_default()
        .contains("brain d1: ")
    {
        assert!(
            std::time::Instant::now() < until,
            "the brain of d1 did not say it was up within 60 s"
        );
        tokio::time::sleep(Duration::from_millis(200)).await;
    }
    drop(w.agents);
    let until = std::time::Instant::now() + Duration::from_secs(5);
    while alive(pid) && std::time::Instant::now() < until {
        tokio::time::sleep(Duration::from_millis(100)).await;
    }
    assert!(
        !alive(pid),
        "the brain of d1 (pid {pid}) still flies after its agent was dropped"
    );
    let log = std::fs::read_to_string(&logfile).unwrap_or_default();
    let end: Vec<&str> = log.lines().rev().take(12).collect();
    let files = |d: &std::path::Path| {
        std::fs::read_dir(d)
            .map(|r| {
                r.filter_map(|e| e.ok())
                    .map(|e| e.file_name().to_string_lossy().to_string())
                    .collect::<Vec<_>>()
                    .join(" ")
            })
            .unwrap_or_default()
    };
    assert!(log.contains("brain d1: stopped"), "the brain of d1 was not asked to stop; in work/: [{}], the last lines of its run.log, newest first:\n{}", files(logfile.parent().unwrap()), end.join("\n"));
}
