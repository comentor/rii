//! THE BUTTONS, IN ORDER, on the default site (Nanaimo), with the real binaries and the pull path.
//!
//! SLOW (about 2 minutes). It flies the BUILT binaries `rii-agent`, `brain-stub` and `twin` from
//! fleet/target/release, which a plain `cargo test` does not rebuild (only packages with tests get their
//! bins built): `built()` builds the workspace first (once; nothing to do after `pixi run test`, whose
//! task has built it already), so a binary is never older than the source it is meant to test. It also
//! needs pixi and a warm pixi cache for the three perception releases (`pixi run demo-three` warms it).
//!
//! Six real `rii-agent` processes (2 hubs, 4 drones; the drones run `brain-stub`, which flies the real
//! twin), the CLI's own `rollout()` with no `--direct`: the same story as the buttons of mission
//! control (`fleet/rii-ui/src/term.rs`, `PRESETS`) and `scripts/demo-three.sh`. Every verdict is
//! asserted, so a change to the brain, the policy, the site or the rollout that breaks the story fails here.

use rii::{rollout, Device, Fleet, RolloutOpts};
use rii_proto::Kind;
use std::path::{Path, PathBuf};
use std::process::{Child, Command, Stdio};
use std::time::Duration;
use tempfile::TempDir;

const TOKEN: &str = "story-token-123";

fn repo() -> PathBuf {
    Path::new(env!("CARGO_MANIFEST_DIR")).join("../..").canonicalize().unwrap()
}

/// `cargo build` for the manifest, as the `pixi run test` task does it (`--locked`, the profile the tests were built in).
/// `Err` has the end of cargo's own words.
fn build(manifest: &Path, release: bool, target_dir: Option<&Path>) -> Result<(), String> {
    let mut c = Command::new(env!("CARGO"));
    c.args(["build", "--locked", "--quiet", "--manifest-path"]).arg(manifest);
    if release {
        c.arg("--release");
    }
    if let Some(t) = target_dir {
        c.arg("--target-dir").arg(t);
    }
    let out = c.output().map_err(|e| format!("cannot run {}: {e}", env!("CARGO")))?;
    if out.status.success() {
        return Ok(());
    }
    let said = String::from_utf8_lossy(&out.stderr);
    let lines: Vec<&str> = said.lines().collect();
    Err(format!("cargo build failed:\n{}", lines[lines.len().saturating_sub(30)..].join("\n")))
}

/// Makes the binaries the story flies current, once per test process (both tests ask). A plain `cargo test`
/// builds only the bins of the package whose tests it runs, so `rii-agent`, `brain-stub` and `twin` would be
/// whatever an earlier build left; a stale one fails here in ways that do not say so ("another rollout is
/// writing to this fleet"). Under `pixi run test` the workspace is built already and this finds nothing to do.
fn built() {
    static ONCE: std::sync::Once = std::sync::Once::new();
    ONCE.call_once(|| {
        if let Err(e) = build(&Path::new(env!("CARGO_MANIFEST_DIR")).join("../Cargo.toml"), !cfg!(debug_assertions), None) {
            panic!("the binaries the story flies could not be built: {e}");
        }
    });
}

/// The workspace's target folder for the profile this test was built in.
fn bin(name: &str) -> PathBuf {
    built();
    let profile = if cfg!(debug_assertions) { "debug" } else { "release" };
    let target = std::env::var_os("CARGO_TARGET_DIR").map(PathBuf::from).unwrap_or_else(|| Path::new(env!("CARGO_MANIFEST_DIR")).join("../target"));
    let p = target.join(profile).join(name);
    assert!(p.exists(), "{} is not built: run `pixi run test` (it builds the workspace first), or cargo build --release --manifest-path fleet/Cargo.toml", p.display());
    p
}

#[test]
fn a_binary_that_is_out_of_date_is_rebuilt_before_the_story_flies_it_and_a_failed_build_says_so() {
    let tmp = TempDir::new().unwrap();
    let dir = tmp.path().join("probe");
    std::fs::create_dir_all(dir.join("src")).unwrap();
    std::fs::write(dir.join("Cargo.toml"), "[package]\nname = \"probe\"\nversion = \"0.0.0\"\nedition = \"2021\"\n").unwrap();
    std::fs::write(dir.join("Cargo.lock"), "version = 3\n\n[[package]]\nname = \"probe\"\nversion = \"0.0.0\"\n").unwrap();
    let (manifest, target) = (dir.join("Cargo.toml"), tmp.path().join("target"));
    let says = || String::from_utf8(Command::new(target.join("debug/probe")).output().unwrap().stdout).unwrap();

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
    assert!(e.starts_with("cargo build failed") && e.contains("this_is_not_rust"), "{e}");
}

fn free_port() -> u16 {
    std::net::TcpListener::bind("127.0.0.1:0").unwrap().local_addr().unwrap().port()
}

/// The agents; they die with the test.
struct Agents(Vec<Child>);
impl Drop for Agents {
    fn drop(&mut self) {
        for c in &mut self.0 {
            let _ = c.kill();
            let _ = c.wait();
        }
    }
}

struct World {
    _tmp: TempDir,
    agents: Agents,
    fleet: Fleet,
    site: PathBuf,
}

/// 2 hubs + 4 drones, clean state, like `scripts/local-fleet.sh up` (d1, d2 home on the beach hub; d3, d4 on the hill hub).
async fn world() -> World {
    let tmp = TempDir::new().unwrap();
    let site = repo().join(std::fs::read_to_string(repo().join("patrol/DEFAULT_SITE")).unwrap().trim());
    let mut ports = std::collections::BTreeMap::new();
    for n in ["hub-beach", "hub-hill", "d1", "d2", "d3", "d4"] {
        ports.insert(n, free_port());
    }
    let url = |n: &str| format!("http://127.0.0.1:{}", ports[n]);
    let mut agents = Agents(vec![]);
    let mut devices = vec![];
    for (name, kind, index) in [("hub-beach", Kind::Hub, 0u32), ("hub-hill", Kind::Hub, 0), ("d1", Kind::Drone, 1), ("d2", Kind::Drone, 2), ("d3", Kind::Drone, 3), ("d4", Kind::Drone, 4)] {
        let mut c = Command::new(bin("rii-agent"));
        c.args(["--name", name, "--kind", if kind == Kind::Hub { "hub" } else { "drone" }, "--index", &index.to_string()])
            .args(["--listen", &format!("127.0.0.1:{}", ports[name]), "--root"])
            .arg(tmp.path().join(name))
            .env("RII_TOKEN", TOKEN)
            .env("RII_TWIN", bin("twin"))
            .env("RII_SITE", &site)
            .stdin(Stdio::null())
            .stdout(Stdio::null())
            .stderr(Stdio::null());
        if kind == Kind::Drone {
            let (home, other) = if index <= 2 { ("hub-beach", "hub-hill") } else { ("hub-hill", "hub-beach") };
            c.args(["--hub", &format!("{home}={}", url(home)), "--hub", &format!("{other}={}", url(other))]);
        }
        agents.0.push(c.spawn().expect("cannot start rii-agent"));
        devices.push(Device { name: name.into(), url: url(name), kind, index });
    }
    tokio::time::sleep(Duration::from_secs(1)).await;
    World { _tmp: tmp, agents, fleet: Fleet::new(PathBuf::from("."), devices, TOKEN.into()), site }
}

impl World {
    /// `rii run <project> --node d1..d4` (the "brain v1 on every drone" button).
    async fn run_v1(&self) {
        let (bytes, id) = rii_proto::pack(&repo().join("payloads/brain-v1")).unwrap();
        for d in self.fleet.drones() {
            self.fleet.send_release(d, &bytes, &id, true).await.unwrap();
        }
    }

    /// `rii rollout <project> [--model m] --waves 1,3`: the verdict and why.
    async fn press(&self, project: &str, model: Option<&str>, skip_preflight: bool) -> (String, String) {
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
        let rec = rollout(&self.fleet, &opts).await.unwrap_or_else(|e| panic!("{project} {model:?}: {e:#}"));
        (rec.verdict.clone(), rec.reason.clone().unwrap_or_default())
    }
}

#[tokio::test(flavor = "multi_thread")]
async fn the_buttons_in_order_on_the_default_site_give_their_verdicts() {
    let w = world().await;
    w.run_v1().await;
    let mut got: Vec<(&str, String, String)> = vec![];
    let mut mismatches: Vec<String> = vec![];
    for (label, project, model, want) in [
        ("brain v2", "payloads/brain-v2", None, "green"),
        ("brain v3 (no wind on the way home)", "payloads/brain-v3", None, "red-preflight"),
        ("boat-good", "payloads/brain-v2", Some("payloads/models/boat-good.toml"), "green"),
        ("boat-evening-blind", "payloads/brain-v2", Some("payloads/models/boat-evening-blind.toml"), "rolled-back"),
        ("onnxruntime 1.31", "payloads/perception-ort131", None, "green"),
        ("onnxruntime 1.32", "payloads/perception-ort132", None, "green"),
        ("onnxruntime 1.20 (bad lock)", "payloads/perception-ort120", None, "rolled-back"),
    ] {
        let (verdict, why) = w.press(project, model, false).await;
        eprintln!("{label}: {verdict} {why}");
        if verdict != want {
            mismatches.push(format!("{label}: expected {want}, got {verdict} ({why})"));
        }
        got.push((label, verdict, why));
    }
    assert!(mismatches.is_empty(), "the story broke:\n{}", mismatches.join("\n"));
    // v3 must be red for the reason it exists: the wind on the way home.
    assert!(got[1].2.contains("return_cost_error"), "v3 must be stopped for its way-home forecast, not for something else: {}", got[1].2);
    // The blind model is stopped by the canary's false alarms, and the code stays on v2.
    assert!(got[3].2.contains("false_alarms"), "the blind model must go back for its false alarms: {}", got[3].2);
    drop(w.agents);
}

/// The first model a fleet ever gets is rolled back: "no model" is a valid previous state, so the
/// rollback is complete and every drone runs without a model again (it used to fail with
/// "it had no model before, so there is nothing to go back to").
#[tokio::test(flavor = "multi_thread")]
async fn a_first_model_that_is_rolled_back_goes_back_to_no_model() {
    let w = world().await;
    w.run_v1().await;
    let (verdict, why) = w.press("payloads/brain-v2", Some("payloads/models/boat-evening-blind.toml"), false).await;
    assert_eq!(verdict, "rolled-back", "{why}");
    assert!(!why.contains("nothing to go back to") && !why.contains("INCOMPLETE"), "{why}");
    for d in w.fleet.drones() {
        let r = w.fleet.report_of(&d.name).await.expect("a report");
        assert_eq!(r.model, None, "{} runs with no model again", d.name);
    }
    drop(w.agents);
}
