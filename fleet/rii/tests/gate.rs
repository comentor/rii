//! The compatibility gate: a drone whose reported facts do not satisfy the release is held (no desired
//! state, nothing fetched), the rest converge; a held canary stops the rollout before anything is written.
//! Same harness as hubs.rs: real agents on localhost behind recording proxies, fake devices through
//! `<root>/facts.json` (the operator-set facts).

#![allow(dead_code)]

use axum::body::Bytes;
use axum::extract::{Request, State};
use axum::http::StatusCode;
use axum::response::{IntoResponse, Response};
use axum::Router;
use rii::{rollout, Device, Fleet, RolloutOpts};
use rii_agent::{find_pixi, serve, AgentCfg, HubRef};
use rii_proto::{pack, Kind};
use std::path::{Path, PathBuf};
use std::sync::{Arc, Mutex};
use tempfile::TempDir;
use tokio::task::JoinHandle;

const TOKEN: &str = "test-token-123";

const PAYLOAD: &str = r#"#!/bin/sh
while true; do
  C=$(cat charge.txt); if [ -f "charge-$RII_NAME.txt" ]; then C=$(cat "charge-$RII_NAME.txt"); fi
  printf '{"release":"%s","model":null,"sortie":1,"at":0,"numbers":{"min_landing_charge":%s,"model_latency_ms":1}}' "$RII_RELEASE" "$C" > "$RII_WORK/health.json.tmp"
  mv "$RII_WORK/health.json.tmp" "$RII_WORK/health.json"
  sleep 0.2
done
"#;

/// A release that lands with `charge`, with `extra` appended to `pixi.toml` (the requirements under test).
fn project(dir: &Path, name: &str, charge: &str, extra: &str) -> PathBuf {
    let p = dir.join(name);
    std::fs::create_dir_all(&p).unwrap();
    std::fs::write(
        p.join("pixi.toml"),
        format!(
            r#"[tool.rii]
entrypoint = ["sh", "run.sh"]
stop-timeout-seconds = 2
waves = [1, 1]
sortie-timeout-seconds = 10
dock-timeout-seconds = 5
require = ["min_landing_charge"]
[tool.rii.files]
include = ["run.sh", "charge.txt"]
[tool.rii.health]
min_landing_charge = {{ min = 0.18 }}
{extra}"#
        ),
    )
    .unwrap();
    std::fs::write(p.join("run.sh"), PAYLOAD).unwrap();
    std::fs::write(p.join("charge.txt"), charge).unwrap();
    p
}

fn opts(payload: PathBuf, direct: bool) -> RolloutOpts {
    RolloutOpts { payload, waves: None, model: None, wind: None, gust: None, light: None, skip_preflight: true, twin: None, site: "unused".into(), quiet: true, direct }
}

type Log = Arc<Mutex<Vec<(String, usize)>>>;

/// Forwards everything to `target` and notes `METHOD path?query` and the size of each request's body.
async fn proxy(target: String, log: Log) -> String {
    #[derive(Clone)]
    struct P {
        target: String,
        log: Log,
        http: reqwest::Client,
    }
    async fn go(State(p): State<P>, req: Request) -> Response {
        let (parts, body) = req.into_parts();
        let body: Bytes = axum::body::to_bytes(body, usize::MAX).await.unwrap();
        let pq = parts.uri.path_and_query().map(|x| x.to_string()).unwrap_or_default();
        p.log.lock().unwrap().push((format!("{} {pq}", parts.method), body.len()));
        let mut r = p.http.request(parts.method, format!("{}{pq}", p.target)).body(body.to_vec());
        for name in ["authorization", "content-type"] {
            if let Some(v) = parts.headers.get(name) {
                r = r.header(name, v);
            }
        }
        match r.send().await {
            Ok(resp) => (StatusCode::from_u16(resp.status().as_u16()).unwrap(), resp.bytes().await.unwrap_or_default()).into_response(),
            Err(e) => (StatusCode::BAD_GATEWAY, e.to_string()).into_response(),
        }
    }
    let app = Router::new().fallback(go).with_state(P { target, log, http: reqwest::Client::new() });
    let l = tokio::net::TcpListener::bind("127.0.0.1:0").await.unwrap();
    let url = format!("http://{}", l.local_addr().unwrap());
    tokio::spawn(async move { axum::serve(l, app).await.unwrap() });
    url
}

struct Hub {
    dev: Device,
    root: PathBuf,
    task: JoinHandle<()>,
}

async fn hub(dir: &Path, name: &str) -> Hub {
    let l = tokio::net::TcpListener::bind("127.0.0.1:0").await.unwrap();
    let url = format!("http://{}", l.local_addr().unwrap());
    let root = dir.join(name);
    let cfg = AgentCfg { name: name.into(), kind: Kind::Hub, root: root.clone(), token: TOKEN.into(), index: 0, keep: 3, pixi: find_pixi(None), hubs: vec![], reconcile_ms: 0 };
    let task = tokio::spawn(async move { serve(l, cfg).await.unwrap() });
    Hub { dev: Device { name: name.into(), url, kind: Kind::Hub, index: 0 }, root, task }
}

struct Drone {
    dev: Device, // the CLI's view: the proxy
    root: PathBuf,
    log: Log,
}

async fn drone(dir: &Path, name: &str, index: u32, hubs: &[&Hub]) -> Drone {
    let l = tokio::net::TcpListener::bind("127.0.0.1:0").await.unwrap();
    let real = format!("http://{}", l.local_addr().unwrap());
    let root = dir.join(name);
    let hubs = hubs.iter().map(|h| HubRef { name: h.dev.name.clone(), url: h.dev.url.clone() }).collect();
    let cfg = AgentCfg { name: name.into(), kind: Kind::Drone, root: root.clone(), token: TOKEN.into(), index, keep: 3, pixi: find_pixi(None), hubs, reconcile_ms: 100 };
    tokio::spawn(async move { serve(l, cfg).await.unwrap() });
    let log: Log = Arc::default();
    let url = proxy(real, log.clone()).await;
    Drone { dev: Device { name: name.into(), url, kind: Kind::Drone, index }, root, log }
}

/// Two hubs and `n` drones (odd drones have hub-a as their home hub, even ones hub-b), all flying `good`
/// already, and all reporting to the hubs every 100 ms.
struct World {
    tmp: TempDir,
    fleet: Fleet,
    hubs: [Hub; 2],
    drones: Vec<Drone>,
    good: String,
}

async fn world_n(n: u32) -> World {
    let tmp = TempDir::new().unwrap();
    let (a, b) = (hub(tmp.path(), "hub-a").await, hub(tmp.path(), "hub-b").await);
    let mut drones = vec![];
    for i in 1..=n {
        let order = if i % 2 == 1 { [&a, &b] } else { [&b, &a] };
        drones.push(drone(tmp.path(), &format!("d{i}"), i, &order).await);
    }
    let mut devices = vec![a.dev.clone(), b.dev.clone()];
    devices.extend(drones.iter().map(|d| d.dev.clone()));
    let fleet = Fleet::new(tmp.path().to_path_buf(), devices, TOKEN.into());
    let (bytes, good) = pack(&project(tmp.path(), "good", "0.25", "")).unwrap();
    for d in &drones {
        fleet.send_release(&d.dev, &bytes, &good, true).await.unwrap();
        d.log.lock().unwrap().clear();
    }
    let w = World { tmp, fleet, hubs: [a, b], drones, good };
    // Wait until the hubs know every drone runs `good` (the agents report on their own).
    for d in &w.drones {
        let want = Some(w.good.clone());
        until(&format!("a report of {} on the good release", d.dev.name), || async { w.fleet.report_of(&d.dev.name).await.is_some_and(|r| r.release == want) }).await;
    }
    w
}

async fn until<F: FnMut() -> Fut, Fut: std::future::Future<Output = bool>>(what: &str, mut f: F) {
    for _ in 0..150 {
        if f().await {
            return;
        }
        tokio::time::sleep(std::time::Duration::from_millis(100)).await;
    }
    panic!("timed out waiting for: {what}");
}

/// What a drone's disk says it runs: the last release of its history (no agent asked).
fn on_disk(d: &Drone) -> Option<String> {
    serde_json::from_str::<Vec<String>>(&std::fs::read_to_string(d.root.join("history.json")).ok()?).ok()?.last().cloned()
}


// ───────────────────────── the gate ─────────────────────────

const NEEDS: &str = "[tool.rii.requires]\nplatform = [\"linux-aarch64\"]\ncuda = \">=12\"\nl4t = \">=36\"\n";

/// Makes drone `i` (0-based) a fake device and waits until a hub has its report with those facts.
async fn fake(w: &World, i: usize, facts: &str) {
    let d = &w.drones[i];
    std::fs::write(d.root.join("facts.json"), facts).unwrap();
    let want: std::collections::BTreeMap<String, String> = serde_json::from_str(facts).unwrap();
    until(&format!("{} to report its facts", d.dev.name), || async { w.fleet.report_of(&d.dev.name).await.and_then(|r| r.facts).is_some_and(|f| want.iter().all(|(k, v)| f.set.get(k) == Some(v))) }).await;
}

const JETSON_NEW: &str = r#"{"platform":"linux-aarch64","__cuda":"12.4","l4t":"36.4"}"#;
const JETSON_OLD: &str = r#"{"platform":"linux-aarch64","__cuda":"11","l4t":"35.5"}"#;

async fn cached_releases(w: &World) -> Vec<u32> {
    let mut v = vec![];
    for h in &w.hubs {
        v.push(w.fleet.state(&h.dev).await.unwrap().cache.map(|c| c.releases as u32).unwrap_or(0));
    }
    v
}

#[tokio::test(flavor = "multi_thread")]
async fn a_drone_with_an_older_cuda_and_l4t_is_held_and_the_others_converge_and_it_fetches_nothing() {
    let w = world_n(3).await;
    fake(&w, 0, JETSON_NEW).await;
    fake(&w, 1, JETSON_NEW).await;
    fake(&w, 2, JETSON_OLD).await;
    let next = project(w.tmp.path(), "next", "0.30", NEEDS);
    let id = pack(&next).unwrap().1;
    let rec = rollout(&w.fleet, &opts(next, false)).await.unwrap();
    assert_eq!(rec.verdict, "partial", "{:?}", rec.reason);
    let held = rec.steps.iter().find(|s| s.kind == "device.held" && s.device == "d3").unwrap_or_else(|| panic!("{:?}", rec.steps));
    assert!(held.what.contains("needs cuda >= 12, has cuda 11") && held.what.contains("needs l4t >= 36, has l4t 35.5"), "{}", held.what);
    assert!(rec.reason.as_deref().unwrap().contains("HELD") && rec.reason.as_deref().unwrap().contains("d3"), "{:?}", rec.reason);
    assert!(rec.steps.iter().any(|s| s.kind == "rollout.requires" && s.what.contains("cuda >= 12")), "the record says what the release needs");
    // The others converged.
    for i in [0, 1] {
        assert_eq!(on_disk(&w.drones[i]).as_deref(), Some(id.as_str()), "d{} runs the release", i + 1);
    }
    // The end-of-rollout scenario reset rewrites the records of the drones that rolled: the requirement stays in them,
    // so the device's own check still applies to what a deferred or later drone is told.
    for d in ["d1", "d2"] {
        let needs = w.fleet.desired_of(d).await.0.unwrap().requires.unwrap_or_else(|| panic!("{d}: the scenario reset dropped the requirements"));
        assert!(!needs.is_empty(), "{needs:?}");
    }
    // d3: no desired state anywhere, no fetch, no install, still on the old release; no request from the CLI.
    assert!(w.fleet.desired_of("d3").await.0.is_none(), "a held drone is not written a desired state");
    assert_eq!(on_disk(&w.drones[2]).as_deref(), Some(w.good.as_str()));
    assert!(!w.drones[2].root.join("releases").join(&id).exists(), "the held drone fetched nothing");
    assert!(w.drones[2].log.lock().unwrap().is_empty());
    let r = w.fleet.report_of("d3").await.unwrap();
    assert!(r.fetched.is_none() && r.release.as_deref() == Some(w.good.as_str()), "{r:?}");
    // The record's device table says why.
    let row = rec.devices.iter().find(|r| r.device == "d3").unwrap();
    assert!(row.held.as_deref().unwrap().contains("cuda >= 12"), "{row:?}");
    assert!(rec.devices.iter().filter(|r| r.device != "d3").all(|r| r.held.is_none() && r.state == "converged"));
}

#[tokio::test(flavor = "multi_thread")]
async fn a_held_canary_stops_the_rollout_before_anything_is_written() {
    let w = world_n(3).await;
    fake(&w, 0, JETSON_OLD).await; // d1 is the canary
    fake(&w, 1, JETSON_NEW).await;
    fake(&w, 2, JETSON_NEW).await;
    let next = project(w.tmp.path(), "next", "0.30", NEEDS);
    let rec = rollout(&w.fleet, &opts(next, false)).await.unwrap();
    assert_eq!(rec.verdict, "held", "{:?}", rec.reason);
    assert!(rec.reason.as_deref().unwrap().contains("canary d1"), "{:?}", rec.reason);
    assert!(rec.steps.iter().any(|s| s.kind == "device.held" && s.device == "d1" && s.what.contains("needs cuda >= 12, has cuda 11")));
    assert!(rec.steps.iter().any(|s| s.kind == "rollout.held"));
    assert!(!rec.steps.iter().any(|s| s.kind == "release.desired" || s.kind == "wave.start"), "nothing was written or started");
    // Not one record, not one artifact on any hub; every drone is where it was.
    for d in &w.drones {
        assert!(w.fleet.desired_of(&d.dev.name).await.0.is_none(), "{} was written a desired state", d.dev.name);
        assert_eq!(on_disk(d).as_deref(), Some(w.good.as_str()));
        assert!(d.log.lock().unwrap().is_empty());
    }
    assert_eq!(cached_releases(&w).await, vec![0, 0], "the artifact was not even uploaded to the hubs");
}

#[tokio::test(flavor = "multi_thread")]
async fn a_fact_that_is_unknown_counts_as_unmet_and_says_unknown() {
    let w = world_n(2).await;
    fake(&w, 0, JETSON_NEW).await;
    // d2 reports no l4t label at all: it was never set, and it cannot be detected.
    fake(&w, 1, r#"{"platform":"linux-aarch64","__cuda":"12.4"}"#).await;
    let next = project(w.tmp.path(), "next", "0.30", NEEDS);
    let rec = rollout(&w.fleet, &opts(next, false)).await.unwrap();
    assert_eq!(rec.verdict, "partial", "{:?}", rec.reason);
    let held = rec.steps.iter().find(|s| s.kind == "device.held" && s.device == "d2").unwrap();
    assert!(held.what.contains("needs l4t >= 36, has l4t unknown") && !held.what.contains("cuda"), "{}", held.what);
    // And once the operator sets it, the next rollout takes it.
    fake(&w, 1, r#"{"platform":"linux-aarch64","__cuda":"12.4","l4t":"36.0"}"#).await;
    let again = project(w.tmp.path(), "again", "0.31", NEEDS);
    let id = pack(&again).unwrap().1;
    let rec = rollout(&w.fleet, &opts(again, false)).await.unwrap();
    assert_eq!(rec.verdict, "green", "{:?}", rec.reason);
    assert_eq!(on_disk(&w.drones[1]).as_deref(), Some(id.as_str()));
}

#[tokio::test(flavor = "multi_thread")]
async fn needs_are_derived_from_the_manifests_system_requirements_when_the_release_does_not_say() {
    let w = world_n(2).await;
    fake(&w, 0, JETSON_NEW).await;
    fake(&w, 1, JETSON_OLD).await;
    let next = project(w.tmp.path(), "next", "0.30", "");
    // `[system-requirements]` must be top-level in pixi.toml: append it where TOML wants it.
    let t = std::fs::read_to_string(next.join("pixi.toml")).unwrap();
    std::fs::write(next.join("pixi.toml"), format!("[system-requirements]\ncuda = \"12\"\n\n{t}")).unwrap();
    let rec = rollout(&w.fleet, &opts(next, false)).await.unwrap();
    assert_eq!(rec.verdict, "partial", "{:?}", rec.reason);
    let req = rec.steps.iter().find(|s| s.kind == "rollout.requires").unwrap();
    assert!(req.what.contains("cuda >= 12 ([system-requirements])"), "{}", req.what);
    assert!(rec.steps.iter().any(|s| s.kind == "device.held" && s.device == "d2" && s.what.contains("needs cuda >= 12, has cuda 11")));
}

#[tokio::test(flavor = "multi_thread")]
async fn the_device_refuses_a_record_that_bypassed_the_cli_with_the_same_reason() {
    let w = world_n(2).await;
    fake(&w, 0, JETSON_OLD).await;
    let next = project(w.tmp.path(), "next", "0.30", NEEDS);
    let (bytes, id) = pack(&next).unwrap();
    for h in &w.hubs {
        w.fleet.send_release(&h.dev, &bytes, &id, false).await.unwrap();
    }
    // A record written by hand (or by an old CLI): the release plus what it needs.
    let (req, _) = rii_proto::facts::requirements(&next, &rii_proto::read_project(&next).unwrap().requires.unwrap(), None).unwrap();
    let (rec, _) = w.fleet.write_desired(rii_proto::Desired { device: "d1".into(), release: Some(id.clone()), requires: Some(req), ..Default::default() }).await.unwrap();
    until("d1 to hold", || async { w.fleet.report_of("d1").await.is_some_and(|r| r.state == "held" && r.generation == rec.generation) }).await;
    let r = w.fleet.report_of("d1").await.unwrap();
    assert!(r.reason.as_deref().unwrap().contains("needs cuda >= 12, has cuda 11"), "{:?}", r.reason);
    assert!(r.fetched.is_none() && r.release.as_deref() == Some(w.good.as_str()));
    assert!(!w.drones[0].root.join("releases").join(&id).exists(), "it fetched nothing");
    assert_eq!(on_disk(&w.drones[0]).as_deref(), Some(w.good.as_str()));
}

/// What the CLI sent a drone besides asking about it: everything but the reads (`GET /state`, `GET /system`).
fn writes_to(d: &Drone) -> Vec<String> {
    d.log.lock().unwrap().iter().map(|(r, _)| r.clone()).filter(|r| !r.starts_with("GET ")).collect()
}

#[tokio::test(flavor = "multi_thread")]
async fn with_direct_a_held_canary_stops_the_rollout_before_anything_is_sent() {
    let w = world_n(3).await;
    fake(&w, 0, JETSON_OLD).await; // d1 is the canary
    fake(&w, 1, JETSON_NEW).await;
    fake(&w, 2, JETSON_NEW).await;
    let next = project(w.tmp.path(), "next", "0.30", NEEDS);
    let rec = rollout(&w.fleet, &opts(next, true)).await.unwrap();
    assert_eq!(rec.verdict, "held", "the gate is the same with --direct: {:?}", rec.reason);
    assert!(rec.reason.as_deref().unwrap().contains("canary d1"), "{:?}", rec.reason);
    assert!(rec.steps.iter().any(|s| s.kind == "device.held" && s.device == "d1" && s.what.contains("needs cuda >= 12, has cuda 11")), "{:?}", rec.steps);
    for d in &w.drones {
        assert_eq!(writes_to(d), Vec::<String>::new(), "{} was sent something", d.dev.name);
        assert_eq!(on_disk(d).as_deref(), Some(w.good.as_str()));
    }
    assert_eq!(cached_releases(&w).await, vec![0, 0], "the artifact was not even stored on the hubs");
}

#[tokio::test(flavor = "multi_thread")]
async fn with_direct_a_held_drone_is_left_out_and_is_sent_nothing() {
    let w = world_n(3).await;
    fake(&w, 0, JETSON_NEW).await;
    fake(&w, 1, JETSON_NEW).await;
    fake(&w, 2, JETSON_OLD).await;
    let next = project(w.tmp.path(), "next", "0.30", NEEDS);
    let id = pack(&next).unwrap().1;
    let rec = rollout(&w.fleet, &opts(next, true)).await.unwrap();
    assert_eq!(rec.verdict, "partial", "{:?}", rec.reason);
    assert!(rec.reason.as_deref().unwrap().contains("HELD") && rec.reason.as_deref().unwrap().contains("d3"), "{:?}", rec.reason);
    for i in [0, 1] {
        assert_eq!(on_disk(&w.drones[i]).as_deref(), Some(id.as_str()), "d{} runs the release", i + 1);
    }
    assert_eq!(on_disk(&w.drones[2]).as_deref(), Some(w.good.as_str()));
    assert_eq!(writes_to(&w.drones[2]), Vec::<String>::new(), "the held drone was sent nothing, not even its scenario");
    assert!(!w.drones[2].root.join("releases").join(&id).exists());
}
