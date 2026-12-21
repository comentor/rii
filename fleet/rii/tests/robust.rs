//! What happens when things go wrong around a rollout: an empty health report, a lost drone in the
//! middle of the waves, an agent that restarts, a state file that is corrupt, a payload that crashes.
//! Real agents on localhost, as in fleet.rs.

mod common;
use rii::{rollout, Device, Fleet, RolloutOpts};
use rii_agent::{find_pixi, serve, AgentCfg};
use rii_proto::{pack, Kind};
use std::path::{Path, PathBuf};
use std::time::Duration;
use tempfile::TempDir;
use tokio::task::JoinHandle;

/// Reports the landing charge from charge.txt, like fleet.rs; `charge.txt` may say `null`.
const PAYLOAD: &str = r#"#!/bin/sh
echo $$ >> "$RII_ROOT/pids.txt"
while true; do
  printf '{"release":"%s","model":null,"sortie":1,"at":0,"numbers":{"min_landing_charge":%s,"false_alarms":null}}' \
    "$RII_RELEASE" "$(cat charge.txt)" > "$RII_WORK/health.json.tmp"
  mv "$RII_WORK/health.json.tmp" "$RII_WORK/health.json"
  sleep 0.2
done
"#;

fn project_with(dir: &Path, name: &str, run_sh: &str, charge: &str, toml_extra: &str) -> PathBuf {
    let p = dir.join(name);
    std::fs::create_dir_all(&p).unwrap();
    std::fs::write(
        p.join("pixi.toml"),
        format!(
            r#"[tool.rii]
entrypoint = ["sh", "run.sh"]
stop-timeout-seconds = 2
waves = [1, 1]
sortie-timeout-seconds = 5
dock-timeout-seconds = 5
require = ["min_landing_charge"]
{toml_extra}
[tool.rii.files]
include = ["run.sh", "charge.txt"]
[tool.rii.health]
min_landing_charge = {{ min = 0.18 }}
"#
        ),
    )
    .unwrap();
    std::fs::write(p.join("run.sh"), run_sh).unwrap();
    std::fs::write(p.join("charge.txt"), charge).unwrap();
    p
}

fn project(dir: &Path, name: &str, charge: &str) -> PathBuf {
    project_with(dir, name, PAYLOAD, charge, "")
}

fn cfg(dir: &Path, name: &str, kind: Kind, index: u32) -> AgentCfg {
    AgentCfg {
        name: name.into(),
        kind,
        root: dir.join(name),
        tls: rii_tls::testing::tls(name),
        index,
        keep: 3,
        pixi: find_pixi(None),
        hubs: vec![],
        reconcile_ms: 0,
        operator_keys: common::operator_keys(),
        fleet: common::FLEET.into(),
        enrolled: common::enrolment_of(&dir.join(name)),
    }
}

/// An agent on a free port; the task handle lets a test take it away.
async fn agent_task(c: AgentCfg) -> (Device, JoinHandle<()>) {
    let listener = tokio::net::TcpListener::bind("127.0.0.1:0").await.unwrap();
    let url = format!("https://{}", listener.local_addr().unwrap());
    let d = Device {
        name: c.name.clone(),
        url,
        kind: c.kind,
        index: c.index,
        pubkey: common::enrol(&c.name, &c.root),
    };
    (
        d,
        tokio::spawn(async move { serve(listener, c).await.unwrap() }),
    )
}

async fn agent(dir: &Path, name: &str, kind: Kind, index: u32) -> Device {
    agent_task(cfg(dir, name, kind, index)).await.0
}

fn opts(payload: PathBuf) -> RolloutOpts {
    RolloutOpts {
        payload,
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
    }
}

/// A fleet of `n` drones, all flying the `good` project already.
async fn fleet_of(tmp: &TempDir, n: u32) -> (Fleet, String) {
    let mut devices = vec![];
    for i in 1..=n {
        devices.push(agent(tmp.path(), &format!("d{i}"), Kind::Drone, i).await);
    }
    let fleet = common::fleet(tmp.path().to_path_buf(), devices);
    let (bytes, id) = pack(&project(tmp.path(), "good", "0.25")).unwrap();
    for d in fleet.drones() {
        fleet.send_release(d, &bytes, &id, true).await.unwrap();
    }
    (fleet, id)
}

fn alive(pid: &str) -> bool {
    std::process::Command::new("kill")
        .args(["-0", pid])
        .stderr(std::process::Stdio::null())
        .status()
        .map(|s| s.success())
        .unwrap_or(false)
}

async fn until<F: FnMut() -> bool>(what: &str, mut f: F) {
    for _ in 0..100 {
        if f() {
            return;
        }
        tokio::time::sleep(Duration::from_millis(100)).await;
    }
    panic!("timed out waiting for: {what}");
}

// ───────────────────────── B1: an empty report is not green ─────────────────────────

#[tokio::test(flavor = "multi_thread")]
async fn a_report_with_no_numbers_at_all_is_red() {
    let tmp = TempDir::new().unwrap();
    let (fleet, good) = fleet_of(&tmp, 2).await;
    // The payload's measuring run "crashed": it reports, but every number is null.
    let broken = project(tmp.path(), "broken", "null");
    let rec = rollout(&fleet, &opts(broken)).await.unwrap();
    assert_eq!(rec.verdict, "rolled-back", "{:?}", rec.reason);
    assert!(
        rec.reason
            .as_deref()
            .unwrap_or("")
            .contains("no numbers at all"),
        "{:?}",
        rec.reason
    );
    assert_eq!(
        fleet
            .state(fleet.device("d1").unwrap())
            .await
            .unwrap()
            .release
            .as_deref(),
        Some(good.as_str()),
        "the canary is back on the old release"
    );
}

#[tokio::test(flavor = "multi_thread")]
async fn a_required_number_that_is_missing_is_red_even_when_others_are_there() {
    let tmp = TempDir::new().unwrap();
    let (fleet, _) = fleet_of(&tmp, 1).await;
    // false_alarms is reported (0), the required min_landing_charge is not.
    let run = PAYLOAD
        .replace(
            r#""numbers":{"min_landing_charge":%s,"false_alarms":null}"#,
            r#""numbers":{"min_landing_charge":null,"false_alarms":0%s}"#,
        )
        .replace(r#""$(cat charge.txt)""#, r#""""#);
    let p = project_with(tmp.path(), "partial", &run, "0.25", "");
    let rec = rollout(&fleet, &opts(p)).await.unwrap();
    assert_eq!(rec.verdict, "rolled-back", "{:?}", rec.reason);
    assert!(
        rec.reason
            .as_deref()
            .unwrap_or("")
            .contains("min_landing_charge")
            && rec.reason.as_deref().unwrap_or("").contains("required"),
        "{:?}",
        rec.reason
    );
}

// ───────────────────────── B2: a lost drone mid-waves rolls the others back ─────────────────────────

#[tokio::test(flavor = "multi_thread")]
async fn an_error_in_the_second_wave_rolls_the_canary_back() {
    let tmp = TempDir::new().unwrap();
    let mut devices = vec![];
    let mut tasks = vec![];
    for i in 1..=2u32 {
        let (d, t) = agent_task(cfg(tmp.path(), &format!("d{i}"), Kind::Drone, i)).await;
        devices.push(d);
        tasks.push(t);
    }
    let fleet = common::fleet(tmp.path().to_path_buf(), devices);
    let (bytes, good) = pack(&project(tmp.path(), "good", "0.25")).unwrap();
    for d in fleet.drones() {
        fleet.send_release(d, &bytes, &good, true).await.unwrap();
    }
    // d2 drops off the network: the canary wave goes fine, the second wave hits a dead connection.
    tasks[1].abort();
    tokio::time::sleep(Duration::from_millis(200)).await;

    let next = project(tmp.path(), "next", "0.30");
    let next_id = pack(&next).unwrap().1;
    let rec = rollout(&fleet, &opts(next)).await.unwrap();
    assert_eq!(rec.verdict, "rolled-back", "{:?}", rec.reason);
    assert!(
        rec.reason.as_deref().unwrap_or("").starts_with("error:")
            && rec.reason.as_deref().unwrap_or("").contains("d2"),
        "{:?}",
        rec.reason
    );
    let s = fleet.state(fleet.device("d1").unwrap()).await.unwrap();
    assert_eq!(
        s.release.as_deref(),
        Some(good.as_str()),
        "the canary must not stay on {next_id}"
    );
    assert!(s.running);
    assert!(
        rec.steps
            .iter()
            .any(|s| s.kind == "rollback.verified" && s.device == "d1"),
        "{:?}",
        rec.steps
    );
}

#[tokio::test(flavor = "multi_thread")]
async fn a_rollback_that_fails_says_which_drone_is_in_which_state() {
    let tmp = TempDir::new().unwrap();
    let (fleet, good) = fleet_of(&tmp, 2).await;
    // The old release is gone from d1's disk, so going back to it is impossible.
    std::fs::remove_dir_all(tmp.path().join("d1/releases").join(&good)).unwrap();
    let bad = project(tmp.path(), "bad", "0.05");
    let bad_id = pack(&bad).unwrap().1;
    let rec = rollout(&fleet, &opts(bad)).await.unwrap();
    assert_eq!(
        rec.verdict, "failed",
        "an unclean rollback is never reported as rolled-back: {:?}",
        rec.reason
    );
    let why = rec.reason.unwrap_or_default();
    assert!(
        why.contains("ROLLBACK INCOMPLETE")
            && why.contains("d1")
            && why.contains(&bad_id)
            && why.contains("running"),
        "{why}"
    );
}

#[tokio::test(flavor = "multi_thread")]
async fn rolling_back_to_a_release_is_repeatable() {
    let tmp = TempDir::new().unwrap();
    let (fleet, first) = fleet_of(&tmp, 1).await;
    let d1 = fleet.device("d1").unwrap();
    let (b, second) = pack(&project(tmp.path(), "second", "0.30")).unwrap();
    fleet.send_release(d1, &b, &second, true).await.unwrap();
    let (b, third) = pack(&project(tmp.path(), "third", "0.31")).unwrap();
    fleet.send_release(d1, &b, &third, true).await.unwrap();

    let s = fleet
        .post(d1, &format!("/rollback?to={second}"))
        .await
        .unwrap();
    assert_eq!(s.release.as_deref(), Some(second.as_str()));
    let again = fleet
        .post(d1, &format!("/rollback?to={second}"))
        .await
        .unwrap();
    assert_eq!(
        again.release.as_deref(),
        Some(second.as_str()),
        "the second call stays where the first went"
    );
    assert_eq!(
        again.previous_release.as_deref(),
        Some(first.as_str()),
        "and did not go one step further"
    );
    assert!(
        fleet
            .post(d1, "/rollback?to=ffffffffffffffff")
            .await
            .is_err(),
        "an unknown release is refused"
    );
}

// ───────────────────────── B3: a restarted agent does not start a second payload ─────────────────────────

#[tokio::test(flavor = "multi_thread")]
async fn a_restarted_agent_stops_the_payload_its_predecessor_left() {
    let tmp = TempDir::new().unwrap();
    let c = cfg(tmp.path(), "d1", Kind::Drone, 1);
    let (d1, task) = agent_task(c.clone()).await;
    let fleet = common::fleet(tmp.path().to_path_buf(), vec![d1.clone()]);
    let (b, id) = pack(&project(tmp.path(), "good", "0.25")).unwrap();
    fleet.send_release(&d1, &b, &id, true).await.unwrap();
    let pids = tmp.path().join("d1/pids.txt");
    until("the first payload", || {
        std::fs::read_to_string(&pids)
            .map(|t| t.lines().count() == 1)
            .unwrap_or(false)
    })
    .await;
    let first = std::fs::read_to_string(&pids).unwrap().trim().to_string();
    assert!(alive(&first));

    // The agent dies without stopping its payload (a kill -9 would do the same).
    task.abort();
    tokio::time::sleep(Duration::from_millis(200)).await;
    assert!(alive(&first), "the payload outlives its agent");

    // A new agent on the same root: it must not run a second copy beside the orphan.
    let (d1b, _task) = agent_task(c).await;
    until("the second payload", || {
        std::fs::read_to_string(&pids)
            .map(|t| t.lines().count() == 2)
            .unwrap_or(false)
    })
    .await;
    let second = std::fs::read_to_string(&pids)
        .unwrap()
        .lines()
        .nth(1)
        .unwrap()
        .to_string();
    until("the orphan to be gone", || !alive(&first)).await;
    assert!(alive(&second));
    let fleet2 = common::fleet(tmp.path().to_path_buf(), vec![d1b.clone()]);
    assert_eq!(
        fleet2.state(&d1b).await.unwrap().release.as_deref(),
        Some(id.as_str())
    );
}

// ───────────────────────── B4: broken state is loud; docked; a failed start ─────────────────────────

#[tokio::test(flavor = "multi_thread")]
async fn a_corrupt_or_empty_history_is_an_error_state_not_an_empty_device() {
    for bad in ["", "{\"oops\"", "[1, 2]"] {
        let tmp = TempDir::new().unwrap();
        let (fleet, id) = fleet_of(&tmp, 1).await;
        let _ = id;
        // Stop the first agent's payload so that the next agent really starts from the disk.
        let d1 = fleet.device("d1").unwrap().clone();
        fleet.post(&d1, "/stop").await.unwrap();
        std::fs::write(tmp.path().join("d1/history.json"), bad).unwrap();
        let d1b = agent(tmp.path(), "d1", Kind::Drone, 1).await;
        let fleet2 = common::fleet(tmp.path().to_path_buf(), vec![d1b.clone()]);
        tokio::time::sleep(Duration::from_millis(500)).await;
        let s = fleet2.state(&d1b).await.unwrap();
        assert!(
            s.error.as_deref().unwrap_or("").contains("history.json"),
            "history {bad:?}: {:?}",
            s.error
        );
        assert!(!s.running, "nothing is started on a state nobody can trust");
        assert!(!s.docked, "unknown is not docked");
        // And nothing can be changed on it until a person looks.
        let (b, new_id) = pack(&project(tmp.path(), "next", "0.3")).unwrap();
        let e = fleet2
            .send_release(&d1b, &b, &new_id, true)
            .await
            .expect_err("refused")
            .to_string();
        assert!(e.contains("409") && e.contains("broken"), "{e}");
    }
}

#[tokio::test(flavor = "multi_thread")]
async fn releases_on_disk_with_no_history_file_is_an_error_too() {
    let tmp = TempDir::new().unwrap();
    let (fleet, _) = fleet_of(&tmp, 1).await;
    let d1 = fleet.device("d1").unwrap().clone();
    fleet.post(&d1, "/stop").await.unwrap();
    std::fs::remove_file(tmp.path().join("d1/history.json")).unwrap();
    let d1b = agent(tmp.path(), "d1", Kind::Drone, 1).await;
    let s = common::fleet(tmp.path().to_path_buf(), vec![d1b.clone()])
        .state(&d1b)
        .await
        .unwrap();
    assert!(
        s.error.as_deref().unwrap_or("").contains("missing"),
        "{:?}",
        s.error
    );
    assert_eq!(s.release, None);
}

#[tokio::test(flavor = "multi_thread")]
async fn a_crashed_payload_is_not_docked_and_a_deliberate_stop_is() {
    let tmp = TempDir::new().unwrap();
    let d1 = agent(tmp.path(), "d1", Kind::Drone, 1).await;
    let fleet = common::fleet(tmp.path().to_path_buf(), vec![d1.clone()]);
    // A payload that says it is on the pad, then dies.
    let crash = "#!/bin/sh\necho 1 > \"$RII_WORK/docked\"\nsleep 0.3\nexit 1\n";
    let (b, id) = pack(&project_with(tmp.path(), "crash", crash, "0.25", "")).unwrap();
    fleet.send_release(&d1, &b, &id, true).await.unwrap();
    for _ in 0..100 {
        if !fleet.state(&d1).await.unwrap().running {
            break;
        }
        tokio::time::sleep(Duration::from_millis(100)).await;
    }
    let s = fleet.state(&d1).await.unwrap();
    assert!(
        !s.running && !s.docked,
        "a payload that crashed is unknown, not landed: running {} docked {}",
        s.running,
        s.docked
    );
    assert_eq!(s.release.as_deref(), Some(id.as_str()));
    // Stopped on purpose, nothing is meant to fly: docked.
    let s = fleet.post(&d1, "/stop").await.unwrap();
    assert!(!s.running && s.docked);
}

#[tokio::test(flavor = "multi_thread")]
async fn a_start_that_fails_brings_the_previous_release_back() {
    let tmp = TempDir::new().unwrap();
    let (fleet, good) = fleet_of(&tmp, 1).await;
    let d1 = fleet.device("d1").unwrap().clone();
    let broken = project_with(tmp.path(), "nostart", PAYLOAD, "0.25", "").join("pixi.toml");
    let toml = std::fs::read_to_string(&broken).unwrap().replace(
        r#"entrypoint = ["sh", "run.sh"]"#,
        r#"entrypoint = ["/no/such/binary"]"#,
    );
    std::fs::write(&broken, toml).unwrap();
    let (b, bad) = pack(broken.parent().unwrap()).unwrap();
    let e = fleet
        .send_release(&d1, &b, &bad, true)
        .await
        .expect_err("the start must fail")
        .to_string();
    assert!(
        e.contains("could not be started") && e.contains("started again and is running"),
        "the answer says what became of the device: {e}"
    );
    let s = fleet.state(&d1).await.unwrap();
    assert_eq!(
        s.release.as_deref(),
        Some(good.as_str()),
        "history is back on the old release"
    );
    assert!(s.running, "and its payload flies");
    assert_eq!(s.error, None);
}
