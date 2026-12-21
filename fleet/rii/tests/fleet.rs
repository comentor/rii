//! The fleet end to end, on real agents: each one listens on its own localhost port and keeps its
//! releases in a temporary folder. The payload is a shell script that reports health like a brain
//! would: the landing charge comes from the release, the false alarms from the current model.

mod common;
use rii::{rollout, Device, Fleet, RolloutOpts};
use rii_agent::{find_pixi, serve, AgentCfg};
use rii_proto::{pack, Kind};
use std::path::{Path, PathBuf};
use std::time::Duration;
use tempfile::TempDir;

const PAYLOAD: &str = r#"#!/bin/sh
while true; do
  MODEL=$(tr -d '[]"' < "$RII_ROOT/model-history.json" 2>/dev/null | awk -F, '{print $NF}')
  if [ -n "$MODEL" ]; then MJ="\"$MODEL\""; FA=$(sed -n 's/^stub_false_alarms = //p' "$RII_ROOT/models/$MODEL.d/model.toml"); else MJ=null; FA=null; fi
  printf '{"release":"%s","model":%s,"sortie":1,"at":0,"versions":{"brain":"test"},"numbers":{"min_landing_charge":%s,"false_alarms":%s}}' \
    "$RII_RELEASE" "$MJ" "$(cat charge.txt)" "$FA" > "$RII_WORK/health.json.tmp"
  mv "$RII_WORK/health.json.tmp" "$RII_WORK/health.json"
  sleep 0.2
done
"#;

/// A project whose payload lands with the given charge.
fn project(dir: &Path, name: &str, charge: &str) -> PathBuf {
    let p = dir.join(name);
    std::fs::create_dir_all(&p).unwrap();
    std::fs::write(
        p.join("pixi.toml"),
        r#"[tool.rii]
entrypoint = ["sh", "run.sh"]
stop-timeout-seconds = 2
waves = [1, 2]
sortie-timeout-seconds = 20
dock-timeout-seconds = 10
[tool.rii.files]
include = ["run.sh", "charge.txt"]
[tool.rii.health]
min_landing_charge = { min = 0.18 }
false_alarms = { max = 2 }
"#,
    )
    .unwrap();
    std::fs::write(p.join("run.sh"), PAYLOAD).unwrap();
    std::fs::write(p.join("charge.txt"), charge).unwrap();
    p
}

async fn agent(dir: &Path, name: &str, kind: Kind, index: u32) -> Device {
    let listener = tokio::net::TcpListener::bind("127.0.0.1:0").await.unwrap();
    let url = format!("https://{}", listener.local_addr().unwrap());
    let cfg = AgentCfg {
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

/// One hub and `drones` drones, every drone already flying the `good` project.
async fn fleet(tmp: &TempDir, drones: u32) -> (Fleet, PathBuf, String) {
    let mut devices = vec![agent(tmp.path(), "hub", Kind::Hub, 0).await];
    for i in 1..=drones {
        devices.push(agent(tmp.path(), &format!("d{i}"), Kind::Drone, i).await);
    }
    let fleet = common::fleet(tmp.path().to_path_buf(), devices);
    let good = project(tmp.path(), "good", "0.25");
    let (bytes, id) = pack(&good).unwrap();
    for d in fleet.drones() {
        fleet.send_release(d, &bytes, &id, true).await.unwrap();
    }
    // A model is installed only where the payload has said what it runs on (its first health report): wait for that.
    for d in fleet.drones() {
        let mut waited = 0;
        while fleet.state(d).await.unwrap().libs.is_empty() {
            assert!(waited < 100, "{} did not report its versions", d.name);
            waited += 1;
            tokio::time::sleep(Duration::from_millis(100)).await;
        }
    }
    (fleet, good, id)
}

fn opts(payload: PathBuf, model: Option<PathBuf>) -> RolloutOpts {
    RolloutOpts {
        payload,
        waves: None,
        model,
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

/// Every way to the agent that is not a certificate of the fleet, for the named caller, on the named route.
#[tokio::test(flavor = "multi_thread")]
async fn a_caller_without_the_certificate_of_the_fleet_does_not_get_in_and_one_with_it_may_do_only_what_its_name_allows(
) {
    let tmp = TempDir::new().unwrap();
    let d = agent(tmp.path(), "d1", Kind::Drone, 1).await;
    let state = format!("{}/state", d.url);
    let hub = |name: &str| {
        rii_tls::testing::tls(name)
            .http(std::time::Duration::from_secs(5))
            .unwrap()
    };
    // no certificate at all: the handshake fails, no route is reached
    assert!(
        rii_tls::testing::anonymous()
            .get(&state)
            .send()
            .await
            .is_err(),
        "a client with no certificate"
    );
    // a certificate of another CA
    assert!(
        rii_tls::testing::stranger("operator")
            .http(std::time::Duration::from_secs(5))
            .unwrap()
            .get(&state)
            .send()
            .await
            .is_err(),
        "a certificate of a stranger's CA"
    );
    // an expired certificate of this CA
    assert!(
        rii_tls::testing::expired("operator")
            .http(std::time::Duration::from_secs(5))
            .unwrap()
            .get(&state)
            .send()
            .await
            .is_err(),
        "an expired certificate"
    );
    // plain HTTP to the TLS port gets no answer either
    let plain = rii_tls::testing::tls("operator")
        .client_builder()
        .https_only(false)
        .build()
        .unwrap();
    assert!(
        plain
            .get(state.replace("https://", "http://"))
            .send()
            .await
            .is_err(),
        "plain HTTP"
    );
    // the operator reads and may be heard
    assert_eq!(
        common::http().get(&state).send().await.unwrap().status(),
        200
    );
    // the UI reads, and only reads
    let ui = hub("ui");
    assert_eq!(ui.get(&state).send().await.unwrap().status(), 200);
    assert_eq!(
        ui.post(format!("{}/runs", d.url))
            .body("x")
            .send()
            .await
            .unwrap()
            .status(),
        403
    );
    assert_eq!(
        ui.put(format!("{}/desired/d1", d.url))
            .body("x")
            .send()
            .await
            .unwrap()
            .status(),
        403
    );
    // another device is a caller of the fleet, but of its own reports and records only
    let d2 = hub("d2");
    for path in ["/state", "/logs", "/events", "/system", "/desired/d1"] {
        assert_eq!(
            d2.get(format!("{}{path}", d.url))
                .send()
                .await
                .unwrap()
                .status(),
            403,
            "GET {path} by another device"
        );
    }
    for path in ["/runs", "/install", "/stop", "/rollback"] {
        assert_eq!(
            d2.post(format!("{}{path}", d.url))
                .body("x")
                .send()
                .await
                .unwrap()
                .status(),
            403,
            "POST {path} by another device"
        );
    }
    assert_eq!(
        d2.put(format!("{}/reports/d1", d.url))
            .body("x")
            .send()
            .await
            .unwrap()
            .status(),
        403,
        "a report for another device"
    );
    assert_eq!(
        d2.put(format!("{}/desired/d1", d.url))
            .body("x")
            .send()
            .await
            .unwrap()
            .status(),
        403,
        "a record for another device"
    );
}

#[tokio::test(flavor = "multi_thread")]
async fn the_system_report_tells_the_host_the_release_and_the_payload_as_they_are() {
    let tmp = TempDir::new().unwrap();
    let (fleet, _, first) = fleet(&tmp, 1).await;
    let d1 = fleet.device("d1").unwrap();
    let r = fleet.system(d1, true).await.unwrap();
    assert_eq!(
        (
            r.device.as_str(),
            r.agent.kind.as_str(),
            r.agent.index,
            r.proto
        ),
        ("d1", "drone", 1, rii_proto::system::SYSTEM_PROTO)
    );
    // The host as the system names it (this test machine), never empty where it can be read.
    assert!(
        r.host.hostname.is_some()
            && r.host.kernel_name.is_some()
            && r.host.kernel_release.is_some()
            && r.host.arch.is_some()
    );
    assert!(r.host.os_name.is_some() && r.host.uptime_s.is_some());
    assert!(
        r.cpu.cores_logical.is_some_and(|n| n > 0)
            && r.memory.total_bytes.is_some_and(|m| m > 1 << 20)
    );
    assert!(r.disk.as_ref().is_some_and(|d| d.available_bytes > 0));
    assert!(
        !r.gpu_source.is_empty(),
        "how the GPUs were looked for is always said"
    );
    // The release and the payload: no pixi.lock, so no environment and no package list (null, not []).
    assert_eq!(r.runtime.release.as_deref(), Some(first.as_str()));
    assert!(r
        .runtime
        .env_note
        .as_deref()
        .is_some_and(|n| n.starts_with("skipped")));
    assert_eq!(
        (
            r.runtime.lock_sha256.as_ref(),
            r.runtime.packages.as_ref(),
            r.runtime.package_count
        ),
        (None, None, None)
    );
    assert!(r.runtime.releases_bytes.is_some_and(|b| b > 0) && r.runtime.releases_kept == 1);
    assert!(r.process.running && r.process.pid.is_some_and(|p| p > 0));
    assert_eq!(
        r.process.command.as_deref(),
        Some(&["sh".to_string(), "run.sh".to_string()][..])
    );
    assert!(
        r.process.rss_bytes.is_some_and(|b| b > 0),
        "the payload's memory, from ps"
    );
    assert_eq!(
        (
            r.process.starts,
            r.process.restarts,
            r.process.last_exit.as_ref()
        ),
        (1, 0, None)
    );
    assert!(r.ports.is_empty() && r.vehicle.is_none());

    // A new release: one more start, the old payload's end, the release before it named.
    let (bytes, second) = pack(&project(tmp.path(), "next", "0.30")).unwrap();
    fleet.send_release(d1, &bytes, &second, true).await.unwrap();
    // The payload's vehicle facts, when it writes them, come as a block of their own.
    std::fs::write(
        tmp.path().join("d1/work/vehicle.json"),
        r#"{"simulated": true, "source": "twin", "airframe": "x500", "gps": {"fix": null}}"#,
    )
    .unwrap();
    let r = fleet.system(d1, false).await.unwrap();
    assert_eq!(
        (
            r.runtime.release.as_deref(),
            r.runtime.previous_release.as_deref()
        ),
        (Some(second.as_str()), Some(first.as_str()))
    );
    assert_eq!((r.process.starts, r.process.restarts), (2, 1));
    assert!(
        r.process
            .last_exit
            .as_deref()
            .is_some_and(|e| e.contains("signal")),
        "{:?}",
        r.process.last_exit
    );
    let v = r.vehicle.unwrap();
    assert_eq!(
        (
            v.simulated,
            v.source.as_deref(),
            v.report["airframe"].as_str()
        ),
        (Some(true), Some("twin"), Some("x500"))
    );
    assert!(v.report["gps"]["fix"].is_null(), "an unknown stays null");
    // Stopped: no pid, no process numbers.
    fleet.post(d1, "/stop").await.unwrap();
    let r = fleet.system(d1, false).await.unwrap();
    assert_eq!(
        (
            r.process.running,
            r.process.pid,
            r.process.rss_bytes,
            r.process.uptime_s
        ),
        (false, None, None, None)
    );
}

#[tokio::test(flavor = "multi_thread")]
async fn rollback_returns_the_previous_release() {
    let tmp = TempDir::new().unwrap();
    let (fleet, _, first) = fleet(&tmp, 1).await;
    let d1 = fleet.device("d1").unwrap();
    let (bytes, second) = pack(&project(tmp.path(), "next", "0.30")).unwrap();
    let s = fleet.send_release(d1, &bytes, &second, true).await.unwrap();
    assert_eq!(s.release.as_deref(), Some(second.as_str()));
    assert_eq!(s.previous_release.as_deref(), Some(first.as_str()));

    let s = fleet.post(d1, "/rollback").await.unwrap();
    assert_eq!(
        s.release.as_deref(),
        Some(first.as_str()),
        "the previous hash is current again"
    );
    assert!(s.running, "and its payload is running");
    assert!(
        s.releases.contains(&second),
        "the rolled-back release stays on the disk"
    );
    // Nothing older is left: a second rollback is refused, not guessed.
    assert!(fleet.post(d1, "/rollback").await.is_err());
}

#[tokio::test(flavor = "multi_thread")]
async fn a_model_rolls_back_without_touching_the_code() {
    let tmp = TempDir::new().unwrap();
    let (fleet, _, code) = fleet(&tmp, 1).await;
    let d1 = fleet.device("d1").unwrap();
    let b1 = rii_proto::model::testing::bundle("boat", 1);
    let b2 = rii_proto::model::testing::bundle("boat", 2);
    let m1 = fleet.send_model(d1, &b1).await.unwrap().model.unwrap();
    let s = fleet.send_model(d1, &b2).await.unwrap();
    assert_ne!(s.model.as_deref(), Some(m1.as_str()));
    assert_eq!(
        s.release.as_deref(),
        Some(code.as_str()),
        "a new model is not a new code release"
    );

    let s = fleet.post(d1, "/models/rollback").await.unwrap();
    assert_eq!(s.model.as_deref(), Some(m1.as_str()));
    assert_eq!(s.release.as_deref(), Some(code.as_str()));
    assert_eq!(s.previous_release, None, "the code history did not move");
    assert!(s.running);
}

#[tokio::test(flavor = "multi_thread")]
async fn a_red_canary_is_rolled_back_and_the_second_wave_never_starts() {
    let tmp = TempDir::new().unwrap();
    let (fleet, _, good) = fleet(&tmp, 3).await;
    let bad_dir = project(tmp.path(), "bad", "0.10");
    let bad = pack(&bad_dir).unwrap().1;

    let rec = rollout(&fleet, &opts(bad_dir, None)).await.unwrap();
    assert_eq!(rec.verdict, "rolled-back");
    assert_eq!(rec.canary.as_deref(), Some("d1"));
    let why = rec.reason.unwrap();
    assert!(
        why.contains("min_landing_charge") && why.contains("0.1") && why.contains("0.18"),
        "the report names the check, the number and the bound: {why}"
    );

    let d1 = fleet.state(fleet.device("d1").unwrap()).await.unwrap();
    assert_eq!(
        d1.release.as_deref(),
        Some(good.as_str()),
        "the canary is back on the old release"
    );
    for name in ["d2", "d3"] {
        let s = fleet.state(fleet.device(name).unwrap()).await.unwrap();
        assert_eq!(s.release.as_deref(), Some(good.as_str()));
        assert!(
            !s.releases.contains(&bad),
            "{name} never received the bad release"
        );
    }
    assert!(
        tmp.path().join("rollouts/1.json").exists(),
        "the rollout is on record"
    );

    // The record says what every step was, for a program as well as for a person.
    let on_disk: rii::Record =
        serde_json::from_str(&std::fs::read_to_string(tmp.path().join("rollouts/1.json")).unwrap())
            .unwrap();
    assert_eq!(
        on_disk.verdict, "rolled-back",
        "the final record replaces the live one"
    );
    assert!(on_disk.project.ends_with("bad"), "{}", on_disk.project);
    let kinds: Vec<(&str, &str)> = on_disk
        .steps
        .iter()
        .filter(|s| !s.kind.is_empty())
        .map(|s| (s.device.as_str(), s.kind.as_str()))
        .collect();
    for want in [
        ("", "rollout.start"),
        ("", "wave.start"),
        ("d1", "device.updated"),
        ("d1", "health.red"),
        ("d1", "rollback.done"),
        ("d1", "rollback.verified"),
        ("", "rollout.stopped"),
    ] {
        assert!(kinds.contains(&want), "{want:?} in {kinds:?}");
    }

    // The canary's agent tells the same story in its own events (docs/telemetry.md).
    let d1 = fleet.device("d1").unwrap();
    // The agent's health watcher polls every 500 ms, so `health.report` can trail what the CLI saw: wait for it, do not race it.
    let (events, kinds) = {
        let mut got = (Vec::new(), Vec::new());
        for _ in 0..50 {
            let body = common::http()
                .get(format!("{}/events?follow=false&tail=256", d1.url))
                .send()
                .await
                .unwrap()
                .text()
                .await
                .unwrap();
            let events: Vec<rii_proto::FleetEvent> = body
                .lines()
                .filter_map(|l| l.strip_prefix("data:"))
                .map(|l| serde_json::from_str(l.trim()).unwrap())
                .collect();
            let kinds: Vec<String> = events.iter().map(|e| e.kind.clone()).collect();
            let done = ["release.started", "rollback.release", "health.report"]
                .iter()
                .all(|w| kinds.iter().any(|k| k == w));
            got = (events, kinds);
            if done {
                break;
            }
            tokio::time::sleep(std::time::Duration::from_millis(200)).await;
        }
        got
    };
    for want in ["release.started", "rollback.release", "health.report"] {
        assert!(kinds.iter().any(|k| k == want), "{want} in {kinds:?}");
    }
    assert!(events.iter().all(|e| e.device == "d1" && e.proto == 1));
    let back = events
        .iter()
        .find(|e| e.kind == "rollback.release")
        .unwrap();
    assert_eq!(
        (back.data["from"].as_str(), back.data["to"].as_str()),
        (Some(bad.as_str()), Some(good.as_str()))
    );
}

#[tokio::test(flavor = "multi_thread")]
async fn a_green_rollout_reaches_every_drone_and_the_hub_only_caches() {
    let tmp = TempDir::new().unwrap();
    let (fleet, _, _) = fleet(&tmp, 3).await;
    let next_dir = project(tmp.path(), "next", "0.30");
    let next = pack(&next_dir).unwrap().1;

    let rec = rollout(&fleet, &opts(next_dir, None)).await.unwrap();
    assert_eq!(rec.verdict, "green", "{:?}", rec.reason);
    assert_eq!(rec.waves, vec![1, 2]);
    for d in fleet.drones() {
        assert_eq!(
            fleet.state(d).await.unwrap().release.as_deref(),
            Some(next.as_str())
        );
    }
    let hub = fleet.state(fleet.device("hub").unwrap()).await.unwrap();
    assert!(
        hub.releases.contains(&next) && hub.release.is_none() && !hub.running,
        "the hub stores the release and runs nothing"
    );
}

#[tokio::test(flavor = "multi_thread")]
async fn a_bad_model_is_rolled_back_on_the_canary_only() {
    let tmp = TempDir::new().unwrap();
    let (fleet, good_dir, code) = fleet(&tmp, 3).await;
    let ok = common::write_model(&tmp.path().join("ok"), "boat-ok", 1, 0);
    let bad = common::write_model(&tmp.path().join("bad"), "boat-bad", 2, 7);

    let rec = rollout(&fleet, &opts(good_dir.clone(), Some(ok)))
        .await
        .unwrap();
    assert_eq!(rec.verdict, "green", "{:?}", rec.reason);
    let first = rec.artifact;

    let rec = rollout(&fleet, &opts(good_dir, Some(bad))).await.unwrap();
    assert_eq!(rec.verdict, "rolled-back");
    assert!(rec.reason.unwrap().contains("false_alarms"));
    for d in fleet.drones() {
        let s = fleet.state(d).await.unwrap();
        assert_eq!(
            s.model.as_deref(),
            Some(first.as_str()),
            "{} flies the good model",
            d.name
        );
        assert_eq!(
            s.release.as_deref(),
            Some(code.as_str()),
            "{} kept its code release",
            d.name
        );
    }
}

#[tokio::test(flavor = "multi_thread")]
async fn a_model_whose_canary_reports_no_false_alarms_is_not_green() {
    let tmp = TempDir::new().unwrap();
    let (fleet, _, _) = fleet(&tmp, 2).await;
    // The same project, but its payload has nothing to say about false alarms (a detector that did not run).
    let silent = project(tmp.path(), "silent", "0.25");
    std::fs::write(
        silent.join("run.sh"),
        PAYLOAD
            .replace(r#","false_alarms":%s"#, "")
            .replace(r#" "$(cat charge.txt)" "$FA""#, r#" "$(cat charge.txt)""#),
    )
    .unwrap();
    let model = common::write_model(&tmp.path().join("m"), "boat", 1, 0);
    // As a code rollout this project is fine: a code rollout flies no detector and `require` does not name the number.
    let rec = rollout(&fleet, &opts(silent.clone(), None)).await.unwrap();
    assert_eq!(rec.verdict, "green", "{:?}", rec.reason);
    // A model is judged on what it does to the detector: no number is not "nothing wrong".
    let rec = rollout(&fleet, &opts(silent, Some(model))).await.unwrap();
    assert_eq!(rec.verdict, "rolled-back", "{:?}", rec.reason);
    assert!(
        rec.reason.as_deref().unwrap_or("").contains("false_alarms"),
        "{:?}",
        rec.reason
    );
    for d in fleet.drones() {
        assert_eq!(
            fleet.state(d).await.unwrap().model,
            None,
            "{} was put back on no model",
            d.name
        );
    }
}

/// The light the last rollout put into a drone's scenario (what brain-stub reads).
fn light_of(tmp: &TempDir, drone: &str) -> String {
    let t = std::fs::read_to_string(tmp.path().join(drone).join("work/scenario.json")).unwrap();
    serde_json::from_str::<rii_proto::Scenario>(&t)
        .unwrap()
        .light
}

#[tokio::test(flavor = "multi_thread")]
async fn only_a_model_rollout_flies_boats_a_code_rollout_keeps_the_preflight_world() {
    let tmp = TempDir::new().unwrap();
    let (fleet, good_dir, _) = fleet(&tmp, 2).await;
    let model = common::write_model(&tmp.path().join("m"), "boat", 1, 0);

    let rec = rollout(
        &fleet,
        &RolloutOpts {
            light: Some("evening".into()),
            ..opts(good_dir, Some(model))
        },
    )
    .await
    .unwrap();
    assert_eq!(rec.verdict, "green", "{:?}", rec.reason);
    assert_eq!(
        light_of(&tmp, "d1"),
        "evening",
        "the model is judged in the light asked for"
    );

    let next_dir = project(tmp.path(), "next", "0.30");
    let rec = rollout(
        &fleet,
        &RolloutOpts {
            light: Some("evening".into()),
            ..opts(next_dir, None)
        },
    )
    .await
    .unwrap();
    assert_eq!(rec.verdict, "green", "{:?}", rec.reason);
    for d in ["d1", "d2"] {
        assert_eq!(
            light_of(&tmp, d),
            "",
            "{d}: a code rollout sends no light, so no boats fly"
        );
    }
}

#[tokio::test(flavor = "multi_thread")]
async fn a_flying_drone_is_not_updated_until_it_docks() {
    let tmp = TempDir::new().unwrap();
    let (fleet, _, good) = fleet(&tmp, 1).await;
    let d1 = fleet.device("d1").unwrap().clone();
    fleet.post(&d1, "/dock?docked=false").await.unwrap();
    let next_dir = project(tmp.path(), "next", "0.30");
    let next = pack(&next_dir).unwrap().1;

    let o = opts(next_dir, None);
    let task = async { rollout(&fleet, &o).await.unwrap() };
    let watch = async {
        tokio::time::sleep(Duration::from_millis(1500)).await;
        let s = fleet.state(&d1).await.unwrap();
        assert_eq!(
            s.release.as_deref(),
            Some(good.as_str()),
            "still on the old release while in the air"
        );
        // Meanwhile the record is on the disk already, live: a watcher sees the rollout as it goes.
        let live: rii::Record = serde_json::from_str(
            &std::fs::read_to_string(tmp.path().join("rollouts/1.json")).unwrap(),
        )
        .unwrap();
        assert_eq!(live.verdict, "running");
        assert!(
            live.steps.iter().any(|s| s.kind == "wave.start"),
            "{:?}",
            live.steps
        );
        fleet.post(&d1, "/dock?docked=true").await.unwrap();
    };
    let (rec, _) = tokio::join!(task, watch);
    assert_eq!(rec.verdict, "green", "{:?}", rec.reason);
    assert_eq!(
        fleet.state(&d1).await.unwrap().release.as_deref(),
        Some(next.as_str())
    );
}

/// A twin that takes its time: it flies for `secs` seconds, then writes a green summary.
fn slow_twin(dir: &Path, secs: u32) -> PathBuf {
    use std::os::unix::fs::PermissionsExt;
    let twin = dir.join("slow-twin");
    std::fs::write(
        &twin,
        format!(
            "#!/bin/sh\nwhile [ \"$1\" != \"--out\" ]; do shift; done\nmkdir -p \"$2\"\nsleep {secs}\nprintf '{{\"drones\":[{{\"min_landing_battery\":0.5}}]}}' > \"$2/summary.json\"\n"
        ),
    )
    .unwrap();
    std::fs::set_permissions(&twin, std::fs::Permissions::from_mode(0o755)).unwrap();
    twin
}

/// The pre-flight flies the twin on a thread of its own. On a runtime of ONE thread, whatever else runs
/// on it must keep going while the twin flies: here a ticker, which a pre-flight that blocks the runtime
/// would freeze for the whole flight.
#[tokio::test(flavor = "current_thread")]
async fn the_preflight_does_not_block_the_runtime_while_the_twin_flies() {
    let tmp = TempDir::new().unwrap();
    let (fleet, _, _) = fleet(&tmp, 1).await;
    let next = project(tmp.path(), "next", "0.30");
    let mut toml = std::fs::read_to_string(next.join("pixi.toml")).unwrap();
    toml.push_str("[tool.rii.preflight]\ncandidate = \"v1\"\nseeds = 1\nminutes = 1\n");
    std::fs::write(next.join("pixi.toml"), toml).unwrap();

    let ticks = std::sync::Arc::new(std::sync::Mutex::new(Vec::<f64>::new()));
    let ticker = {
        let ticks = ticks.clone();
        tokio::spawn(async move {
            loop {
                let t = std::time::SystemTime::now()
                    .duration_since(std::time::UNIX_EPOCH)
                    .unwrap()
                    .as_secs_f64();
                ticks.lock().unwrap().push(t);
                tokio::time::sleep(Duration::from_millis(50)).await;
            }
        })
    };
    let mut o = opts(next, None);
    o.skip_preflight = false;
    o.twin = Some(slow_twin(tmp.path(), 2));
    let rec = rollout(&fleet, &o).await.unwrap();
    ticker.abort();

    assert_eq!(rec.verdict, "green", "{:?} {:?}", rec.reason, rec.preflight);
    let at = |kind: &str| {
        rec.steps
            .iter()
            .find(|s| s.kind == kind)
            .unwrap_or_else(|| panic!("no step {kind}"))
            .at
    };
    let (start, end) = (at("preflight.start"), at("preflight.green"));
    assert!(
        end - start > 1.5,
        "the twin flew for 2 s, the pre-flight took {:.2} s",
        end - start
    );
    let during = ticks
        .lock()
        .unwrap()
        .iter()
        .filter(|t| **t > start && **t < end)
        .count();
    assert!(
        during >= 10,
        "the runtime stood still while the twin flew: {during} ticks in {:.2} s",
        end - start
    );
}

/// The records in `rollouts/`, by number: (n, verdict, reason, kind, kinds of the steps).
fn records_of(fleet: &Fleet) -> Vec<rii::Record> {
    let dir = fleet.dir.join("rollouts");
    let mut v: Vec<rii::Record> = std::fs::read_dir(&dir)
        .map(|d| {
            d.flatten()
                .filter(|e| e.path().extension().is_some_and(|x| x == "json"))
                .map(|e| serde_json::from_str(&std::fs::read_to_string(e.path()).unwrap()).unwrap())
                .collect()
        })
        .unwrap_or_default();
    v.sort_by_key(|r| r.n);
    v
}

/// Every rollout that gets a number leaves its record, also when it stops before the first wave: the record says
/// `failed` and why, and the error is still the error (the CLI exits `1` on it, not `7`).
#[tokio::test(flavor = "multi_thread")]
async fn a_rollout_that_stops_before_its_first_wave_leaves_a_failed_record_with_the_reason() {
    let tmp = TempDir::new().unwrap();
    let (fleet, good, _) = fleet(&tmp, 1).await;
    assert!(records_of(&fleet).is_empty());

    // 1: a project folder that is not there
    let e = rollout(&fleet, &opts(tmp.path().join("no-such-project"), None))
        .await
        .unwrap_err();
    // 2: a model file that is not there
    let e2 = rollout(
        &fleet,
        &opts(good.clone(), Some(tmp.path().join("no-such.toml"))),
    )
    .await
    .unwrap_err();
    // 3: a wave plan that is refused
    let mut o = opts(good.clone(), None);
    o.waves = Some(vec![0]);
    let e3 = rollout(&fleet, &o).await.unwrap_err();
    // 4: a project that has no entrypoint
    let broken = tmp.path().join("broken");
    std::fs::create_dir_all(&broken).unwrap();
    std::fs::write(broken.join("pixi.toml"), "[tool.rii]\n").unwrap();
    let e4 = rollout(&fleet, &opts(broken, None)).await.unwrap_err();

    let recs = records_of(&fleet);
    assert_eq!(
        recs.iter().map(|r| r.n).collect::<Vec<_>>(),
        vec![1, 2, 3, 4],
        "each took the next number"
    );
    for (r, (e, kind)) in
        recs.iter()
            .zip([(&e, "code"), (&e2, "model"), (&e3, "code"), (&e4, "code")])
    {
        assert_eq!(
            (r.verdict.as_str(), r.kind.as_str()),
            ("failed", kind),
            "rollout {}",
            r.n
        );
        assert_eq!(
            r.reason.as_deref(),
            Some(format!("{e:#}").as_str()),
            "the record says why, as the error does"
        );
        assert!(r.finished > 0.0, "{}: it is finished, not `running`", r.n);
        assert_eq!(
            r.steps.last().map(|s| s.kind.as_str()),
            Some("rollout.failed")
        );
    }
    assert!(format!("{e:#}").contains("no-such-project"), "{e:#}");
    assert!(format!("{e3:#}").contains("a wave of 0"), "{e3:#}");
}

/// A fleet without drones has nothing to roll out to; that is a failed rollout with a record, not a silent no-op.
#[tokio::test(flavor = "multi_thread")]
async fn a_rollout_on_a_fleet_without_drones_leaves_a_failed_record() {
    let tmp = TempDir::new().unwrap();
    let hub = agent(tmp.path(), "hub", Kind::Hub, 0).await;
    let fleet = common::fleet(tmp.path().to_path_buf(), vec![hub]);
    let good = project(tmp.path(), "good", "0.25");
    let e = rollout(&fleet, &opts(good, None)).await.unwrap_err();
    assert!(format!("{e:#}").contains("no drones"), "{e:#}");
    let recs = records_of(&fleet);
    assert_eq!(recs.len(), 1);
    assert_eq!((recs[0].n, recs[0].verdict.as_str()), (1, "failed"));
    assert!(
        recs[0]
            .reason
            .as_deref()
            .is_some_and(|r| r.contains("no drones")),
        "{:?}",
        recs[0].reason
    );
}

/// A pre-flight that cannot even start the twin ends the rollout as `failed`, with the reason, and says so once.
#[tokio::test(flavor = "multi_thread")]
async fn a_preflight_that_cannot_start_the_twin_fails_the_record_once() {
    let tmp = TempDir::new().unwrap();
    let (fleet, _, _) = fleet(&tmp, 1).await;
    let next = project(tmp.path(), "next", "0.30");
    let mut toml = std::fs::read_to_string(next.join("pixi.toml")).unwrap();
    toml.push_str("[tool.rii.preflight]\ncandidate = \"v1\"\nseeds = 1\nminutes = 1\n");
    std::fs::write(next.join("pixi.toml"), toml).unwrap();
    let mut o = opts(next, None);
    o.skip_preflight = false;
    o.twin = Some(tmp.path().join("no-such-twin"));
    let e = rollout(&fleet, &o).await.unwrap_err();
    assert!(format!("{e:#}").contains("cannot run the twin"), "{e:#}");
    let recs = records_of(&fleet);
    assert_eq!(recs.len(), 1);
    assert_eq!(
        (recs[0].verdict.as_str(), recs[0].reason.as_deref()),
        ("failed", Some(format!("{e:#}").as_str()))
    );
    assert_eq!(
        recs[0]
            .steps
            .iter()
            .filter(|s| s.kind == "rollout.failed")
            .count(),
        1,
        "{:?}",
        recs[0].steps
    );
    assert!(recs[0].steps.iter().any(|s| s.kind == "preflight.start"));
}

/// A twin that leaves a marker file when it is run, and reports a landing charge that is fine.
fn marker_twin(dir: &Path) -> (PathBuf, PathBuf) {
    use std::os::unix::fs::PermissionsExt;
    let (twin, marker) = (dir.join("marker-twin.sh"), dir.join("twin-was-run"));
    std::fs::write(
        &twin,
        format!(
            "#!/bin/sh\nwhile [ \"$1\" != \"--out\" ]; do shift; done\nmkdir -p \"$2\"\ntouch {}\nprintf '{{\"drones\":[{{\"min_landing_battery\":0.5}}]}}' > \"$2/summary.json\"\n",
            marker.display()
        ),
    )
    .unwrap();
    std::fs::set_permissions(&twin, std::fs::Permissions::from_mode(0o755)).unwrap();
    (twin, marker)
}

/// A brain release whose `[tool.rii.preflight] candidate` is `candidate` (when given) and whose `brain.toml` runs `logic`.
fn brain_project(dir: &Path, logic: &str, candidate: Option<&str>) -> PathBuf {
    let next = project(
        dir,
        &format!("brain-{logic}-{}", candidate.unwrap_or("none")),
        "0.30",
    );
    let mut toml = std::fs::read_to_string(next.join("pixi.toml")).unwrap();
    toml = toml.replace(
        "include = [\"run.sh\", \"charge.txt\"]",
        "include = [\"run.sh\", \"charge.txt\", \"brain.toml\"]",
    );
    toml.push_str("[tool.rii.preflight]\nseeds = 1\nminutes = 1\n");
    if let Some(c) = candidate {
        toml.push_str(&format!("candidate = \"{c}\"\n"));
    }
    std::fs::write(next.join("pixi.toml"), toml).unwrap();
    std::fs::write(next.join("brain.toml"), format!("logic = \"{logic}\"\n")).unwrap();
    next
}

/// The pre-flight judges the release the drones run: a `candidate` that differs from the `logic` of the release's
/// own `brain.toml` is refused before the twin is flown and before any drone is touched, and the message names both.
#[tokio::test(flavor = "multi_thread")]
async fn a_candidate_that_differs_from_the_logic_of_brain_toml_is_refused_before_anything_is_flown()
{
    let tmp = TempDir::new().unwrap();
    let (fleet, _, _) = fleet(&tmp, 1).await;
    let (twin, marker) = marker_twin(tmp.path());
    let mut o = opts(brain_project(tmp.path(), "v3", Some("v2")), None);
    o.skip_preflight = false;
    o.twin = Some(twin);
    let e = rollout(&fleet, &o).await.unwrap_err();
    let msg = format!("{e:#}");
    assert!(
        msg.contains("candidate = \"v2\"") && msg.contains("logic = \"v3\""),
        "{msg}"
    );
    assert!(
        !marker.exists(),
        "the twin was flown for a release that was refused"
    );
    let recs = records_of(&fleet);
    assert_eq!(recs.len(), 1);
    assert_eq!(recs[0].verdict, "failed");
    assert!(
        recs[0]
            .steps
            .iter()
            .all(|s| !s.kind.starts_with("preflight") && !s.kind.starts_with("wave")),
        "{:?}",
        recs[0].steps
    );
}

/// The matched release, and one that leaves `candidate` out, are flown as before: the twin runs, on the logic of
/// `brain.toml`.
#[test]
fn the_logic_of_brain_toml_is_the_candidate_when_the_key_is_equal_or_absent() {
    let tmp = TempDir::new().unwrap();
    for c in [Some("v3"), None] {
        let m = rii::read_release(&brain_project(tmp.path(), "v3", c)).unwrap();
        assert_eq!(
            m.preflight.unwrap().candidate.as_deref(),
            Some("v3"),
            "candidate {c:?}"
        );
    }
    assert!(rii::read_release(&brain_project(tmp.path(), "v3", Some("v1"))).is_err());
}

/// The same project, but its payload reports the onnxruntime its perception runs (what a perception payload does), not a brain.
fn project_on_ort(dir: &Path, version: &str) -> PathBuf {
    let p = project(dir, &format!("ort-{version}"), "0.25");
    std::fs::write(
        p.join("run.sh"),
        PAYLOAD.replace(
            r#""brain":"test""#,
            &format!(r#""onnxruntime":"{version}""#),
        ),
    )
    .unwrap();
    p
}

/// A model that is written in opset 17 and needs onnxruntime 1.13 meets a drone whose perception runs 1.11.1: the drone
/// says no before a file is read, the rollout stops there with that reason, nothing flies under the model. The same model
/// goes onto drones that run 1.31.0 and 1.32.0 (docs/detector.md, "Runtimes").
#[tokio::test(flavor = "multi_thread")]
async fn a_model_the_perception_cannot_run_is_refused_on_the_ground_and_one_it_can_run_is_installed(
) {
    let models = TempDir::new().unwrap();
    let model = common::write_model(models.path(), "boat", 1, 0);
    for (version, runs) in [("1.11.1", false), ("1.31.0", true), ("1.32.0", true)] {
        let tmp = TempDir::new().unwrap();
        let (fleet, _, _) = fleet(&tmp, 2).await;
        let ort = project_on_ort(tmp.path(), version);
        let rec = rollout(&fleet, &opts(ort.clone(), None)).await.unwrap();
        assert_eq!(rec.verdict, "green", "{version}: {:?}", rec.reason);
        let rec = rollout(&fleet, &opts(ort, Some(model.clone())))
            .await
            .unwrap();
        if runs {
            assert_eq!(rec.verdict, "green", "{version}: {:?}", rec.reason);
            for d in fleet.drones() {
                assert!(
                    fleet.state(d).await.unwrap().model.is_some(),
                    "{version}: {} runs the model",
                    d.name
                );
            }
        } else {
            assert_eq!(rec.verdict, "rolled-back", "{version}: {:?}", rec.reason);
            let why = rec.reason.unwrap_or_default();
            assert!(
                why.contains("refused on the ground, nothing flew")
                    && why.contains("onnxruntime 1.11.1")
                    && why.contains("onnxruntime >= 1.13")
                    && why.contains("opset 17"),
                "{why}"
            );
            for d in fleet.drones() {
                assert_eq!(fleet.state(d).await.unwrap().model, None, "{}", d.name);
                let placed = std::fs::read_dir(tmp.path().join(&d.name).join("models"))
                    .map(|r| r.count())
                    .unwrap_or(0);
                assert_eq!(placed, 0, "{}: nothing of the model was placed", d.name);
            }
        }
    }
}
