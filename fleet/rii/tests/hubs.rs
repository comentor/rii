//! Rollouts go through the hubs: the CLI uploads an artifact once to each hub and writes a desired state
//! per drone; the drone asks its hubs, fetches the bytes from its home hub (hash-checked, the other hub as
//! a fallback), switches on the pad, judges its own health and reports back. Real agents on localhost;
//! every drone sits behind a recording proxy, so a test can say what the CLI actually sent it (nothing).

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

mod common;

const PAYLOAD: &str = r#"#!/bin/sh
while true; do
  C=$(cat charge.txt); if [ -f "charge-$RII_NAME.txt" ]; then C=$(cat "charge-$RII_NAME.txt"); fi
  printf '{"release":"%s","model":null,"sortie":1,"at":0,"numbers":{"min_landing_charge":%s,"model_latency_ms":1}}' "$RII_RELEASE" "$C" > "$RII_WORK/health.json.tmp"
  mv "$RII_WORK/health.json.tmp" "$RII_WORK/health.json"
  sleep 0.2
done
"#;

fn project(dir: &Path, name: &str, charge: &str) -> PathBuf {
    project_with(dir, name, charge, &[], false)
}

/// A release whose payload lands with `charge` (a drone named in `picky` lands with its own charge
/// instead). `timed`: the project also requires `model_latency_ms`, like perception (checked one device at a time).
fn project_with(
    dir: &Path,
    name: &str,
    charge: &str,
    picky: &[(&str, &str)],
    timed: bool,
) -> PathBuf {
    let p = dir.join(name);
    std::fs::create_dir_all(&p).unwrap();
    let mut files = vec!["run.sh".to_string(), "charge.txt".to_string()];
    for (drone, c) in picky {
        std::fs::write(p.join(format!("charge-{drone}.txt")), c).unwrap();
        files.push(format!("charge-{drone}.txt"));
    }
    let (req, bound) = if timed {
        (
            r#", "model_latency_ms""#,
            "model_latency_ms = { max = 50 }\n",
        )
    } else {
        ("", "")
    };
    std::fs::write(
        p.join("pixi.toml"),
        format!(
            r#"[tool.rii]
entrypoint = ["sh", "run.sh"]
stop-timeout-seconds = 2
waves = [1, 1]
sortie-timeout-seconds = 10
dock-timeout-seconds = 5
require = ["min_landing_charge"{req}]
[tool.rii.files]
include = {files:?}
[tool.rii.health]
min_landing_charge = {{ min = 0.18 }}
{bound}"#
        ),
    )
    .unwrap();
    std::fs::write(p.join("run.sh"), PAYLOAD).unwrap();
    std::fs::write(p.join("charge.txt"), charge).unwrap();
    p
}

fn opts(payload: PathBuf, direct: bool) -> RolloutOpts {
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
        direct,
    }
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
        let pq = parts
            .uri
            .path_and_query()
            .map(|x| x.to_string())
            .unwrap_or_default();
        p.log
            .lock()
            .unwrap()
            .push((format!("{} {pq}", parts.method), body.len()));
        let mut r = p
            .http
            .request(parts.method, format!("{}{pq}", p.target))
            .body(body.to_vec());
        for name in ["authorization", "content-type", "x-rii-command"] {
            if let Some(v) = parts.headers.get(name) {
                r = r.header(name, v);
            }
        }
        match r.send().await {
            Ok(resp) => (
                StatusCode::from_u16(resp.status().as_u16()).unwrap(),
                resp.bytes().await.unwrap_or_default(),
            )
                .into_response(),
            Err(e) => (StatusCode::BAD_GATEWAY, e.to_string()).into_response(),
        }
    }
    let app = Router::new().fallback(go).with_state(P {
        target,
        log,
        http: common::http(),
    });
    let l = tokio::net::TcpListener::bind("127.0.0.1:0").await.unwrap();
    let url = format!("https://{}", l.local_addr().unwrap());
    tokio::spawn(async move { common::serve_https(l, app).await });
    url
}

struct Hub {
    dev: Device,
    root: PathBuf,
    task: JoinHandle<()>,
}

async fn hub(dir: &Path, name: &str) -> Hub {
    let l = tokio::net::TcpListener::bind("127.0.0.1:0").await.unwrap();
    let url = format!("https://{}", l.local_addr().unwrap());
    let root = dir.join(name);
    let cfg = AgentCfg {
        name: name.into(),
        kind: Kind::Hub,
        root: root.clone(),
        tls: rii_tls::testing::tls(name),
        index: 0,
        keep: 3,
        pixi: find_pixi(None),
        hubs: vec![],
        reconcile_ms: 0,
        operator_keys: common::operator_keys(),
        fleet: common::FLEET.into(),
        enrolled: common::enrolment_of(&root),
    };
    let task = tokio::spawn(async move { serve(l, cfg).await.unwrap() });
    Hub {
        dev: Device {
            name: name.into(),
            url,
            kind: Kind::Hub,
            index: 0,
            pubkey: common::enrol(name, &root),
        },
        root,
        task,
    }
}

struct Drone {
    dev: Device, // the CLI's view: the proxy
    root: PathBuf,
    log: Log,
}

async fn drone(dir: &Path, name: &str, index: u32, hubs: &[&Hub]) -> Drone {
    let l = tokio::net::TcpListener::bind("127.0.0.1:0").await.unwrap();
    let real = format!("https://{}", l.local_addr().unwrap());
    let root = dir.join(name);
    let hubs = hubs
        .iter()
        .map(|h| HubRef {
            name: h.dev.name.clone(),
            url: h.dev.url.clone(),
        })
        .collect();
    let cfg = AgentCfg {
        name: name.into(),
        kind: Kind::Drone,
        root: root.clone(),
        tls: rii_tls::testing::tls(name),
        index,
        keep: 3,
        pixi: find_pixi(None),
        hubs,
        reconcile_ms: 100,
        operator_keys: common::operator_keys(),
        fleet: common::FLEET.into(),
        enrolled: common::enrolment_of(&root),
    };
    tokio::spawn(async move { serve(l, cfg).await.unwrap() });
    let log: Log = Arc::default();
    let url = proxy(real, log.clone()).await;
    Drone {
        dev: Device {
            name: name.into(),
            url,
            kind: Kind::Drone,
            index,
            pubkey: common::enrol(name, &root),
        },
        root,
        log,
    }
}

/// Two hubs and `n` drones (odd drones have hub-a as their home hub, even ones hub-b), all flying `good`
/// already, and all reporting to the hubs every 100 ms.
struct World {
    tmp: TempDir,
    fleet: Fleet,
    hubs: [Hub; 2],
    drones: Vec<Drone>,
    good: String,
    _slot: tokio::sync::SemaphorePermit<'static>, // see common/mod.rs: only a few worlds run at once
}

async fn world() -> World {
    world_n(2).await
}

async fn world_n(n: u32) -> World {
    world_gen(n, "").await
}

/// `world_n`, with `before` run by every payload of the first release before it writes its first health (a shell line,
/// e.g. to make one drone report late).
async fn world_gen(n: u32, before: &str) -> World {
    let slot = common::a_slot_for_one_world().await;
    let tmp = TempDir::new().unwrap();
    let (a, b) = (
        hub(tmp.path(), "hub-a").await,
        hub(tmp.path(), "hub-b").await,
    );
    let mut drones = vec![];
    for i in 1..=n {
        let order = if i % 2 == 1 { [&a, &b] } else { [&b, &a] };
        drones.push(drone(tmp.path(), &format!("d{i}"), i, &order).await);
    }
    let mut devices = vec![a.dev.clone(), b.dev.clone()];
    devices.extend(drones.iter().map(|d| d.dev.clone()));
    let fleet = common::fleet(tmp.path().to_path_buf(), devices);
    let first = project(tmp.path(), "good", "0.25");
    if !before.is_empty() {
        let run = std::fs::read_to_string(first.join("run.sh"))
            .unwrap()
            .replacen('\n', &format!("\n{before}\n"), 1);
        std::fs::write(first.join("run.sh"), run).unwrap();
    }
    let (bytes, good) = pack(&first).unwrap();
    for d in &drones {
        fleet
            .send_release(&d.dev, &bytes, &good, true)
            .await
            .unwrap();
        d.log.lock().unwrap().clear();
    }
    let w = World {
        tmp,
        fleet,
        hubs: [a, b],
        drones,
        good,
        _slot: slot,
    };
    // Wait until the hubs know every drone runs `good` (the agents report on their own).
    for d in &w.drones {
        let want = Some(w.good.clone());
        until(
            &format!("a report of {} on the good release", d.dev.name),
            || async {
                w.fleet
                    .report_of(&d.dev.name)
                    .await
                    .is_some_and(|r| r.release == want)
            },
        )
        .await;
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
    serde_json::from_str::<Vec<String>>(&std::fs::read_to_string(d.root.join("history.json")).ok()?)
        .ok()?
        .last()
        .cloned()
}

#[tokio::test(flavor = "multi_thread")]
async fn a_pull_rollout_reaches_the_drones_through_the_hubs_and_the_cli_opens_no_connection_to_a_drone(
) {
    let w = world().await;
    let next = project(w.tmp.path(), "next", "0.30");
    let (bytes, id) = pack(&next).unwrap();
    let rec = rollout(&w.fleet, &opts(next, false)).await.unwrap();
    assert_eq!(rec.verdict, "green", "{:?}", rec.reason);
    // The recording proxies sit in front of the drones' agents: not one request came from the CLI.
    for d in &w.drones {
        let seen = d.log.lock().unwrap().clone();
        assert!(
            seen.is_empty(),
            "the CLI talked to {}: {seen:?}",
            d.dev.name
        );
        assert!(!d.root.join("cache").exists(), "only hubs keep a cache");
        assert_eq!(
            on_disk(d).as_deref(),
            Some(id.as_str()),
            "{} runs the new release",
            d.dev.name
        );
    }
    // Each drone fetched from its own home hub, and the record says so.
    let fetch = |dev: &str| {
        rec.steps
            .iter()
            .find(|s| s.kind == "release.fetch" && s.device == dev)
            .map(|s| s.what.clone())
            .unwrap_or_default()
    };
    assert!(
        fetch("d1").contains("from hub-a")
            && fetch("d1").contains(&format!("{} bytes", bytes.len())),
        "{}",
        fetch("d1")
    );
    assert!(fetch("d2").contains("from hub-b"), "{}", fetch("d2"));
    // The record ends with what the hubs say per drone: desired against actual, the generation, where it fetched from.
    assert_eq!(rec.devices.len(), 2);
    for row in &rec.devices {
        assert_eq!(
            (
                row.desired_release.as_deref(),
                row.actual_release.as_deref(),
                row.state.as_str()
            ),
            (Some(id.as_str()), Some(id.as_str()), "converged"),
            "{row:?}"
        );
        assert!(
            row.generation >= 2 && row.last_seen > 0.0 && row.fetched_from.is_some(),
            "{row:?}"
        );
    }
    // Both hubs hold the desired state of both drones (the CLI wrote to every hub), and the new release.
    for h in &w.hubs {
        let c = w
            .fleet
            .state(&h.dev)
            .await
            .unwrap()
            .cache
            .expect("a hub reports its cache");
        assert_eq!(
            (c.releases, c.models, c.bytes),
            (1, 0, bytes.len() as u64),
            "{}",
            h.dev.name
        );
        for d in &w.drones {
            let hub_only = common::fleet(w.tmp.path().to_path_buf(), vec![h.dev.clone()]);
            let held = hub_only.desired_of(&d.dev.name).await.0.unwrap_or_else(|| {
                panic!("{} has no desired state for {}", h.dev.name, d.dev.name)
            });
            assert_eq!(
                (held.release.as_deref(), held.rollout),
                (Some(id.as_str()), 1)
            );
        }
    }
    // Reads through the hubs only: `status_pull` never asks a drone either.
    let rows = w.fleet.status_pull().await;
    assert!(rows
        .iter()
        .filter(|r| r.device.kind == Kind::Drone)
        .all(|r| r.presence == "Online"
            && r.report
                .as_ref()
                .is_some_and(|x| x.release.as_deref() == Some(id.as_str()))));
    for d in &w.drones {
        assert!(d.log.lock().unwrap().is_empty());
    }
}

#[tokio::test(flavor = "multi_thread")]
async fn bytes_that_do_not_hash_to_the_release_id_are_refused_and_the_other_hub_serves() {
    let w = world().await;
    let (bytes, id) = pack(&project(w.tmp.path(), "next", "0.30")).unwrap();
    for h in &w.hubs {
        w.fleet
            .send_release(&h.dev, &bytes, &id, false)
            .await
            .unwrap();
    }
    // The home hub of d1 now serves something else under that id.
    std::fs::write(
        w.hubs[0].root.join("cache/releases").join(&id),
        b"not the archive",
    )
    .unwrap();
    let s = w.fleet.install(&w.drones[0].dev, false, &id).await.unwrap();
    let f = s.last_fetch.expect("it fetched");
    assert_eq!(f.hub, "hub-b");
    assert!(
        f.skipped
            .iter()
            .any(|x| x.starts_with("hub-a") && x.contains("REFUSED")),
        "{:?}",
        f.skipped
    );
    assert_eq!(s.release.as_deref(), Some(id.as_str()));
    // Both hubs bad: nothing is installed, the drone keeps flying what it flew.
    std::fs::write(w.hubs[1].root.join("cache/releases").join(&id), b"nor this").unwrap();
    let before = w.fleet.state(&w.drones[1].dev).await.unwrap().release;
    let e = format!(
        "{:#}",
        w.fleet
            .install(&w.drones[1].dev, false, &id)
            .await
            .unwrap_err()
    );
    assert!(
        e.contains("REFUSED") && e.contains("hub-b") && e.contains("hub-a"),
        "{e}"
    );
    assert_eq!(
        w.fleet.state(&w.drones[1].dev).await.unwrap().release,
        before
    );
    assert_eq!(before.as_deref(), Some(w.good.as_str()));
}

#[tokio::test(flavor = "multi_thread")]
async fn when_the_home_hub_is_down_the_other_hub_serves() {
    let w = world().await;
    let (bytes, id) = pack(&project(w.tmp.path(), "next", "0.30")).unwrap();
    for h in &w.hubs {
        w.fleet
            .send_release(&h.dev, &bytes, &id, false)
            .await
            .unwrap();
    }
    w.hubs[0].task.abort();
    tokio::time::sleep(std::time::Duration::from_millis(200)).await;
    let s = w.fleet.install(&w.drones[0].dev, false, &id).await.unwrap();
    let f = s.last_fetch.unwrap();
    assert_eq!(f.hub, "hub-b");
    assert!(
        f.skipped
            .iter()
            .any(|x| x.starts_with("hub-a") && x.contains("not reachable")),
        "{:?}",
        f.skipped
    );
    assert_eq!(s.release.as_deref(), Some(id.as_str()));
}

#[tokio::test(flavor = "multi_thread")]
async fn a_drone_in_flight_does_not_fetch() {
    let w = world().await;
    let (bytes, id) = pack(&project(w.tmp.path(), "next", "0.30")).unwrap();
    w.fleet
        .send_release(&w.hubs[0].dev, &bytes, &id, false)
        .await
        .unwrap();
    std::fs::write(w.drones[0].root.join("work/docked"), "0").unwrap(); // the payload says: in the air
    let e = format!(
        "{:#}",
        w.fleet
            .install(&w.drones[0].dev, false, &id)
            .await
            .unwrap_err()
    );
    assert!(e.contains("not docked"), "{e}");
    assert!(
        !w.drones[0].root.join("releases").join(&id).exists(),
        "nothing was downloaded or unpacked"
    );
    assert!(w.drones[0]
        .log
        .lock()
        .unwrap()
        .iter()
        .all(|(r, _)| r.starts_with("POST /install") || r.starts_with("GET /state")));
}

#[tokio::test(flavor = "multi_thread")]
async fn a_model_goes_through_the_hubs_too_and_a_hub_does_not_make_it_current() {
    let w = world().await;
    fly_boats(&w, 0).await; // a drone reports what its perception runs; a model is installed only where that is known
    let b = rii_proto::model::testing::bundle("m", 1);
    let id = b.id();
    for h in &w.hubs {
        let s = w.fleet.cache_model(&h.dev, &b).await.unwrap();
        assert_eq!(s.model, None, "a hub only keeps the files");
        assert_eq!(s.cache.unwrap().models, 2, "the manifest and the network");
    }
    let s = w.fleet.install(&w.drones[1].dev, true, &id).await.unwrap();
    assert_eq!(
        (s.model.as_deref(), s.last_fetch.map(|f| f.hub)),
        (Some(id.as_str()), Some("hub-b".into()))
    );
    assert_eq!(
        std::fs::read(
            w.drones[1]
                .root
                .join("models")
                .join(format!("{id}.d/model.toml"))
        )
        .unwrap(),
        b.manifest_bytes
    );
    assert_eq!(
        std::fs::read(
            w.drones[1]
                .root
                .join("models")
                .join(format!("{id}.d/m.onnx"))
        )
        .unwrap(),
        b.files[0].1
    );
}

#[tokio::test(flavor = "multi_thread")]
async fn a_fleet_without_hubs_needs_direct_and_says_so() {
    let tmp = TempDir::new().unwrap();
    let d = drone(tmp.path(), "d1", 1, &[]).await;
    let fleet = common::fleet(tmp.path().to_path_buf(), vec![d.dev.clone()]);
    let p = project(tmp.path(), "p", "0.25");
    let rec = rollout(&fleet, &opts(p.clone(), false)).await.unwrap();
    assert_eq!(rec.verdict, "failed");
    assert!(
        rec.reason.as_deref().unwrap_or("").contains("--direct"),
        "{:?}",
        rec.reason
    );
    assert!(
        d.log
            .lock()
            .unwrap()
            .iter()
            .all(|(r, _)| !r.starts_with("POST")),
        "nothing was changed"
    );
    let rec = rollout(&fleet, &opts(p, true)).await.unwrap();
    assert_eq!(rec.verdict, "green", "{:?}", rec.reason);
    // And a drone with no hub configured refuses an install command with a clear reason.
    fleet
        .pin(
            "0123456789abcdef",
            &format!("0123456789abcdef{}", "0".repeat(48)),
        )
        .unwrap();
    let e = format!(
        "{:#}",
        fleet
            .install(&d.dev, false, "0123456789abcdef")
            .await
            .unwrap_err()
    );
    assert!(e.contains("--hub"), "{e}");
}

// ───────────────────────── pull: the drone decides, the hubs remember ─────────────────────────

/// `release`'s archive on both hubs, as the CLI would put it there.
async fn stock(w: &World, dir: PathBuf) -> (String, Vec<u8>) {
    let (bytes, id) = pack(&dir).unwrap();
    for h in &w.hubs {
        w.fleet
            .send_release(&h.dev, &bytes, &id, false)
            .await
            .unwrap();
    }
    (id, bytes)
}

/// The new release does not start, the drone goes back to the old one, and the old one does not start either. The
/// drone then calls the rollback's generation converged (it is on that release), while the CLI waits for a health
/// report that cannot come. The reason must say that, not "did not converge … its last report says converged".
#[tokio::test(flavor = "multi_thread")]
async fn a_rollback_to_a_release_that_no_longer_starts_says_what_was_not_seen() {
    let w = world().await;
    // A release that runs until a file appears and from then on exits at once.
    let stop = w.tmp.path().join("stop-starting");
    let fragile = project(w.tmp.path(), "fragile", "0.25");
    let body = PAYLOAD.strip_prefix("#!/bin/sh\n").unwrap();
    std::fs::write(fragile.join("run.sh"), format!("#!/bin/sh\nif [ -f '{}' ]; then echo 'payload: told not to start' >&2; exit 1; fi\n{body}", stop.display())).unwrap();
    let fragile_id = pack(&fragile).unwrap().1;
    let rec = rollout(&w.fleet, &opts(fragile, false)).await.unwrap();
    assert_eq!(rec.verdict, "green", "{:?}", rec.reason);
    std::fs::write(&stop, "").unwrap();
    let next = project(w.tmp.path(), "next", "0.30");
    std::fs::write(
        next.join("run.sh"),
        "#!/bin/sh\necho 'payload: broken' >&2\nexit 1\n",
    )
    .unwrap();
    let rec = rollout(&w.fleet, &opts(next, false)).await.unwrap();
    assert_eq!(
        rec.verdict, "failed",
        "a rollback nobody saw working is not rolled-back: {:?}",
        rec.reason
    );
    let why = rec.reason.unwrap_or_default();
    assert!(
        why.contains("as converged, but a health report from release")
            && why.contains(&fragile_id)
            && why.contains("payload not running"),
        "{why}"
    );
    assert!(!why.contains("did not converge"), "{why}");
}

/// A fleet handle that knows only the hubs: all the CLI would still be able to do once the drones are away.
fn hubs_only(w: &World) -> Fleet {
    // The drones are in its registry for their public keys (a report counts only from the key enrolled for the device); it reads through the hubs.
    common::fleet(
        w.tmp.path().to_path_buf(),
        w.hubs
            .iter()
            .map(|h| h.dev.clone())
            .chain(w.drones.iter().map(|d| d.dev.clone()))
            .collect(),
    )
}

#[tokio::test(flavor = "multi_thread")]
async fn a_drone_that_was_away_converges_when_it_docks_and_the_cli_is_gone() {
    let w = world().await;
    let next = project(w.tmp.path(), "next", "0.30");
    let id = pack(&next).unwrap().1;
    // d2 is in the air (its payload says so) while the rollout runs.
    std::fs::write(w.drones[1].root.join("work/docked"), "0").unwrap();
    let rec = rollout(&w.fleet, &opts(next, false)).await.unwrap();
    assert_eq!(rec.verdict, "partial", "{:?}", rec.reason);
    assert!(
        rec.reason.as_deref().unwrap_or("").contains("d2"),
        "{:?}",
        rec.reason
    );
    assert!(
        rec.steps
            .iter()
            .any(|s| s.kind == "device.deferred" && s.device == "d2"),
        "{:?}",
        rec.steps
    );
    assert_eq!(
        on_disk(&w.drones[0]).as_deref(),
        Some(id.as_str()),
        "the canary was gated and went"
    );
    assert_eq!(
        on_disk(&w.drones[1]).as_deref(),
        Some(w.good.as_str()),
        "the drone in the air was not touched"
    );
    let held = w.fleet.desired_of("d2").await.0.unwrap();
    assert_eq!(
        held.release.as_deref(),
        Some(id.as_str()),
        "but the hubs hold what it is to run"
    );

    // The CLI is gone: from here only the drone and the hubs act.
    let reader = hubs_only(&w);
    std::fs::write(w.drones[1].root.join("work/docked"), "1").unwrap(); // it docks
    until("d2 to reconcile on its own", || async {
        reader.report_of("d2").await.is_some_and(|r| {
            r.state == "converged"
                && r.release.as_deref() == Some(id.as_str())
                && r.health.is_some()
        })
    })
    .await;
    assert_eq!(on_disk(&w.drones[1]).as_deref(), Some(id.as_str()));
    let r = reader.report_of("d2").await.unwrap();
    assert_eq!(
        (r.generation, r.fetched.map(|f| f.hub)),
        (held.generation, Some("hub-b".into())),
        "it fetched from its home hub"
    );
}

#[tokio::test(flavor = "multi_thread")]
async fn a_drone_that_shows_up_after_a_rollback_gets_the_rolled_back_state() {
    let w = world_n(3).await;
    // d3 lands with too little charge on the new release; d2 is away while the second wave runs.
    let bad = project_with(w.tmp.path(), "next", "0.30", &[("d3", "0.05")], false);
    let bad_id = pack(&bad).unwrap().1;
    std::fs::write(w.drones[1].root.join("work/docked"), "0").unwrap();
    let rec = rollout(
        &w.fleet,
        &RolloutOpts {
            waves: Some(vec![1, 2]),
            ..opts(bad, false)
        },
    )
    .await
    .unwrap();
    assert_eq!(rec.verdict, "rolled-back", "{:?}", rec.reason);
    assert!(
        rec.reason.as_deref().unwrap_or("").contains("d3")
            && rec
                .reason
                .as_deref()
                .unwrap_or("")
                .contains("min_landing_charge"),
        "{:?}",
        rec.reason
    );
    assert!(
        rec.steps
            .iter()
            .any(|s| s.kind == "rollback.self" && s.device == "d3"),
        "the drone judged itself first: {:?}",
        rec.steps
    );
    assert!(
        rec.steps
            .iter()
            .any(|s| s.kind == "rollback.pending" && s.device == "d2"),
        "{:?}",
        rec.steps
    );
    // The hubs now hold the rolled-back state for every touched drone, at a higher generation.
    for d in ["d1", "d2", "d3"] {
        let h = w.fleet.desired_of(d).await.0.unwrap();
        assert_eq!(h.release.as_deref(), Some(w.good.as_str()), "{d}");
        assert!(
            h.note.starts_with("rollback of rollout 1"),
            "{d}: {}",
            h.note
        );
    }
    assert_eq!(on_disk(&w.drones[0]).as_deref(), Some(w.good.as_str()));
    assert_eq!(on_disk(&w.drones[2]).as_deref(), Some(w.good.as_str()));
    // d2 lands now: it gets the rolled-back state, and never fetches the bad release at all.
    std::fs::write(w.drones[1].root.join("work/docked"), "1").unwrap();
    let reader = hubs_only(&w);
    let rb = w.fleet.desired_of("d2").await.0.unwrap().generation;
    until("d2 to take the rolled-back state", || async {
        reader
            .report_of("d2")
            .await
            .is_some_and(|r| r.generation >= rb && r.state == "converged")
    })
    .await;
    assert_eq!(on_disk(&w.drones[1]).as_deref(), Some(w.good.as_str()));
    assert!(
        !w.drones[1].root.join("releases").join(&bad_id).exists(),
        "d2 never fetched the release that was rolled back"
    );
}

#[tokio::test(flavor = "multi_thread")]
async fn a_hub_that_missed_a_write_catches_up_through_the_drones() {
    let w = world().await;
    let (id, _) = stock(&w, project(w.tmp.path(), "next", "0.30")).await;
    // The CLI could reach hub-a only.
    let only_a = common::fleet(w.tmp.path().to_path_buf(), vec![w.hubs[0].dev.clone()]);
    only_a.pin(&id, &w.fleet.pinned(&id).unwrap()).unwrap();
    let (rec, _) = only_a
        .write_desired(rii_proto::Desired {
            device: "d1".into(),
            release: Some(id.clone()),
            note: "by hand".into(),
            ..Default::default()
        })
        .await
        .unwrap();
    let on_b = common::fleet(w.tmp.path().to_path_buf(), vec![w.hubs[1].dev.clone()]);
    // hub-b has nothing for d1 yet — until a drone that asks both hubs carries it across.
    until("hub-b to hold the record", || async {
        on_b.desired_of("d1")
            .await
            .0
            .is_some_and(|d| d.generation == rec.generation)
    })
    .await;
    until("d1 to converge", || async {
        w.fleet
            .report_of("d1")
            .await
            .is_some_and(|r| r.state == "converged" && r.release.as_deref() == Some(id.as_str()))
    })
    .await;
    // And the order of writes does not matter: an older record never replaces a newer one on a hub.
    let older = rii_proto::trust::sign_desired(
        &rii_proto::Desired {
            generation: rec.generation - 1,
            ..rec.clone()
        },
        &common::operator(),
    );
    let r = common::http()
        .put(format!("{}/desired/d1", w.hubs[1].dev.url))
        .json(&older)
        .send()
        .await
        .unwrap();
    let kept: rii_proto::Desired =
        serde_json::from_str(&r.json::<rii_proto::trust::Signed>().await.unwrap().payload).unwrap();
    assert_eq!(kept.generation, rec.generation);
}

#[tokio::test(flavor = "multi_thread")]
async fn a_release_that_fails_its_health_check_is_rolled_back_by_the_drone_itself() {
    let w = world().await;
    let (bad, _) = stock(&w, project(w.tmp.path(), "bad", "0.05")).await;
    let gate = rii_proto::Gate {
        bounds: [(
            "min_landing_charge".to_string(),
            rii_proto::Bound {
                min: Some(0.18),
                max: None,
            },
        )]
        .into(),
        require: vec!["min_landing_charge".into()],
        ..Default::default()
    };
    // No rollout, no CLI loop: one desired state with a gate, written straight to the hubs.
    let (rec, _) = w
        .fleet
        .write_desired(rii_proto::Desired {
            device: "d1".into(),
            release: Some(bad.clone()),
            gate: Some(gate),
            note: "by hand".into(),
            ..Default::default()
        })
        .await
        .unwrap();
    until("d1 to switch, judge itself and go back", || async {
        w.fleet
            .report_of("d1")
            .await
            .is_some_and(|r| r.generation == rec.generation && r.state == "self-rollback")
    })
    .await;
    let r = w.fleet.report_of("d1").await.unwrap();
    assert_eq!(
        r.release.as_deref(),
        Some(w.good.as_str()),
        "the drone is back on what it ran"
    );
    assert!(
        r.reason
            .as_deref()
            .unwrap_or("")
            .contains("min_landing_charge")
            && r.reason.as_deref().unwrap_or("").contains("0.05"),
        "{:?}",
        r.reason
    );
    // The hub shows desired ≠ actual, with the reason; the drone does not try that generation again.
    let held = w.fleet.desired_of("d1").await.0.unwrap();
    assert_eq!(held.release.as_deref(), Some(bad.as_str()));
    tokio::time::sleep(std::time::Duration::from_millis(800)).await;
    let r = w.fleet.report_of("d1").await.unwrap();
    assert_eq!(
        (r.release.as_deref(), r.state.as_str()),
        (Some(w.good.as_str()), "self-rollback")
    );
    assert_eq!(w.fleet.pull_view().await.1["d1"].generation, rec.generation);
    // Its events say so.
    let body = common::http()
        .get(format!(
            "{}/events?follow=false&tail=256",
            w.drones[0].dev.url
        ))
        .send()
        .await
        .unwrap()
        .text()
        .await
        .unwrap();
    for want in [
        "release.desired",
        "release.reconcile",
        "release.fetch",
        "rollback.self",
    ] {
        assert!(
            body.contains(&format!("\"kind\":\"{want}\"")),
            "{want} in the events of d1:\n{body}"
        );
    }
    // A newer desired state is acted on as usual: the good release written back converges.
    let (back, _) = w
        .fleet
        .write_desired(rii_proto::Desired {
            device: "d1".into(),
            release: Some(w.good.clone()),
            ..Default::default()
        })
        .await
        .unwrap();
    until("d1 to take the newer record", || async {
        w.fleet
            .report_of("d1")
            .await
            .is_some_and(|r| r.generation == back.generation && r.state == "converged")
    })
    .await;
}

#[tokio::test(flavor = "multi_thread")]
async fn a_release_that_does_not_start_is_rolled_back_by_the_drone_itself() {
    let w = world().await;
    let broken = project(w.tmp.path(), "nostart", "0.25");
    let toml = std::fs::read_to_string(broken.join("pixi.toml"))
        .unwrap()
        .replace(
            r#"entrypoint = ["sh", "run.sh"]"#,
            r#"entrypoint = ["/no/such/binary"]"#,
        );
    std::fs::write(broken.join("pixi.toml"), toml).unwrap();
    let (id, _) = stock(&w, broken).await;
    let (rec, _) = w
        .fleet
        .write_desired(rii_proto::Desired {
            device: "d2".into(),
            release: Some(id),
            ..Default::default()
        })
        .await
        .unwrap();
    until("d2 to say it went back", || async {
        w.fleet
            .report_of("d2")
            .await
            .is_some_and(|r| r.generation == rec.generation && r.state == "self-rollback")
    })
    .await;
    let r = w.fleet.report_of("d2").await.unwrap();
    assert_eq!(r.release.as_deref(), Some(w.good.as_str()));
    assert!(
        r.running
            && r.reason
                .as_deref()
                .unwrap_or("")
                .contains("could not be started"),
        "{r:?}"
    );
}

#[tokio::test(flavor = "multi_thread")]
async fn a_drone_in_the_air_does_not_switch_to_a_desired_state() {
    let w = world().await;
    let (id, _) = stock(&w, project(w.tmp.path(), "next", "0.30")).await;
    std::fs::write(w.drones[0].root.join("work/docked"), "0").unwrap();
    let (rec, _) = w
        .fleet
        .write_desired(rii_proto::Desired {
            device: "d1".into(),
            release: Some(id.clone()),
            ..Default::default()
        })
        .await
        .unwrap();
    tokio::time::sleep(std::time::Duration::from_millis(1000)).await;
    assert_eq!(on_disk(&w.drones[0]).as_deref(), Some(w.good.as_str()));
    assert!(
        !w.drones[0].root.join("releases").join(&id).exists(),
        "nothing was fetched either"
    );
    let r = w.fleet.report_of("d1").await.unwrap();
    assert_eq!(
        (r.generation, r.docked),
        (0, false),
        "it reports, and has not acted on generation {}",
        rec.generation
    );
    std::fs::write(w.drones[0].root.join("work/docked"), "1").unwrap();
    until("d1 to switch on the pad", || async {
        w.fleet
            .report_of("d1")
            .await
            .is_some_and(|r| r.generation == rec.generation && r.state == "converged")
    })
    .await;
}

#[tokio::test(flavor = "multi_thread")]
async fn if_the_cli_dies_mid_rollout_the_fleet_stays_where_the_hubs_say() {
    let w = world_n(3).await;
    let next = project(w.tmp.path(), "next", "0.30");
    let id = pack(&next).unwrap().1;
    // The rollout runs as a task of its own; the "laptop" dies the moment the canary's record is on the hubs.
    let fleet = Arc::new(common::fleet(
        w.tmp.path().to_path_buf(),
        w.fleet.devices.clone(),
    ));
    let f = fleet.clone();
    let task = tokio::spawn(async move {
        rollout(
            &f,
            &RolloutOpts {
                waves: Some(vec![1, 2]),
                ..opts(next, false)
            },
        )
        .await
    });
    let reader = hubs_only(&w);
    until("the canary's desired state", || async {
        reader
            .desired_of("d1")
            .await
            .0
            .is_some_and(|d| d.release.as_deref() == Some(id.as_str()))
    })
    .await;
    task.abort();
    let _ = task.await;
    drop(fleet);
    // Whatever the hubs say is the truth the drones converge on; the unwritten drones stay as they were.
    until("the canary to converge", || async {
        reader
            .report_of("d1")
            .await
            .is_some_and(|r| r.state == "converged" && r.release.as_deref() == Some(id.as_str()))
    })
    .await;
    tokio::time::sleep(std::time::Duration::from_millis(1200)).await;
    let (desired, reports) = reader.pull_view().await;
    for d in ["d1", "d2", "d3"] {
        let want = desired
            .get(d)
            .and_then(|x| x.release.clone())
            .unwrap_or(w.good.clone());
        assert_eq!(
            reports[d].release.as_ref(),
            Some(&want),
            "{d} is where the hubs say it should be"
        );
    }
    assert_eq!(desired["d1"].release.as_deref(), Some(id.as_str()));
    assert!(
        !desired.contains_key("d2") && !desired.contains_key("d3"),
        "wave 2 was never written: {desired:?}"
    );
    let rec: rii::Record = serde_json::from_str(
        &std::fs::read_to_string(w.tmp.path().join("rollouts/1.json")).unwrap(),
    )
    .unwrap();
    assert_eq!(
        rec.verdict, "running",
        "the record stays as the dead CLI left it: a rollout that never finished"
    );
}

#[tokio::test(flavor = "multi_thread")]
async fn a_payload_that_is_timed_is_checked_one_device_at_a_time() {
    let w = world_n(3).await;
    let next = project_with(w.tmp.path(), "next", "0.30", &[], true);
    let rec = rollout(
        &w.fleet,
        &RolloutOpts {
            waves: Some(vec![1, 2]),
            ..opts(next, false)
        },
    )
    .await
    .unwrap();
    assert_eq!(rec.verdict, "green", "{:?}", rec.reason);
    // In the second wave d3 is not written before d2 is judged.
    let order: Vec<(&str, &str)> = rec
        .steps
        .iter()
        .filter(|s| (s.kind == "release.desired" || s.kind == "health.green") && s.device != "d1")
        .map(|s| (s.device.as_str(), s.kind.as_str()))
        .collect();
    assert_eq!(
        &order[..3],
        &[
            ("d2", "release.desired"),
            ("d2", "health.green"),
            ("d3", "release.desired")
        ],
        "{order:?}"
    );
}

#[tokio::test(flavor = "multi_thread")]
async fn a_model_name_with_characters_of_a_query_string_arrives_as_it_is() {
    let w = world().await;
    fly_boats(&w, 0).await;
    // `+` is a space in a query string, `&` and `#` end a value, `%41` is an `A`: none of that may happen to a name.
    let name = "yolo+v2 &x#1%41";
    let b1 = {
        // The name of the model is plain; it is the network's file that carries the awkward name.
        let onnx = rii_proto::model::testing::tiny_onnx(17, 1);
        let text = rii_proto::model::testing::manifest_text("yolo", &onnx, 17, "1.13", "")
            .replace("file = \"yolo.onnx\"", &format!("file = \"{name}.onnx\""));
        let f = rii_proto::model::Manifest::parse(text.as_bytes())
            .unwrap()
            .files()
            .remove(0);
        rii_proto::model::Bundle::from_parts(text.into_bytes(), vec![(f, onnx)]).unwrap()
    };
    let b2 = rii_proto::model::testing::bundle("plain", 2);
    let id1 = b1.id();
    // A hub keeps it (the drone fetches it from there) ...
    let s = w.fleet.cache_model(&w.hubs[0].dev, &b1).await.unwrap();
    assert_eq!(s.cache.unwrap().models, 2);
    for (id, _) in b1.artifacts() {
        assert!(
            w.hubs[0].root.join("cache/models").join(&id).exists(),
            "the hub stored {id} under the name it was given"
        );
    }
    let s = w.fleet.install(&w.drones[0].dev, true, &id1).await.unwrap();
    assert_eq!(
        s.model.as_deref(),
        Some(id1.as_str()),
        "the drone asked for, fetched and installed that very name"
    );
    assert_eq!(
        std::fs::read(
            w.drones[0]
                .root
                .join("models")
                .join(format!("{id1}.d/{name}.onnx"))
        )
        .unwrap(),
        b1.files[0].1
    );
    // ... a drone can be sent it directly ...
    let s = w.fleet.send_model(&w.drones[1].dev, &b1).await.unwrap();
    assert_eq!(s.model.as_deref(), Some(id1.as_str()));
    // ... and rolled back to it.
    w.fleet.send_model(&w.drones[1].dev, &b2).await.unwrap();
    let s = w
        .fleet
        .post_q(
            &w.drones[1].dev,
            "/models/rollback",
            &[("to", id1.as_str())],
        )
        .await
        .unwrap();
    assert_eq!(s.model.as_deref(), Some(id1.as_str()));
}

#[tokio::test(flavor = "multi_thread")]
async fn a_new_desired_state_is_above_what_the_drone_has_handled_even_when_the_hubs_forgot_everything(
) {
    let w = world().await;
    let (bytes, id) = pack(&project(w.tmp.path(), "next", "0.30")).unwrap();
    for h in &w.hubs {
        w.fleet
            .send_release(&h.dev, &bytes, &id, false)
            .await
            .unwrap();
    }
    let (first, _) = w
        .fleet
        .write_desired(rii_proto::Desired {
            device: "d1".into(),
            release: Some(id.clone()),
            note: "by hand".into(),
            ..Default::default()
        })
        .await
        .unwrap();
    until("d1 to handle it", || async {
        w.fleet
            .report_of("d1")
            .await
            .is_some_and(|r| r.generation == first.generation && r.state == "converged")
    })
    .await;
    // The hubs are replaced: their records are gone, the drone remembers what it handled.
    for h in &w.hubs {
        let _ = std::fs::remove_dir_all(h.root.join("desired"));
        let _ = std::fs::remove_dir_all(h.root.join("reports"));
    }
    until("d1 to report again", || async {
        w.fleet.report_of("d1").await.is_some()
    })
    .await;
    let (back, _) = w
        .fleet
        .write_desired(rii_proto::Desired {
            device: "d1".into(),
            release: Some(w.good.clone()),
            note: "by hand".into(),
            ..Default::default()
        })
        .await
        .unwrap();
    assert!(
        back.generation > first.generation,
        "generation {} would be ignored by a drone that handled {}",
        back.generation,
        first.generation
    );
    until("d1 to act on it", || async {
        w.fleet.report_of("d1").await.is_some_and(|r| {
            r.generation == back.generation && r.release.as_deref() == Some(w.good.as_str())
        })
    })
    .await;
}

#[tokio::test(flavor = "multi_thread")]
async fn a_reconcile_file_that_cannot_be_read_is_an_error_state_not_a_fresh_start() {
    let w = world().await;
    let (id, _) = stock(&w, project(w.tmp.path(), "next", "0.30")).await;
    // d1's progress file is cut (a full disk, a bad write): half a record.
    let file = w.drones[0].root.join("reconcile.json");
    std::fs::write(&file, "{\"seen\": {\"device\": \"d1\", \"gene").unwrap();
    until("d1 to say its state is broken", || async {
        w.fleet.report_of("d1").await.is_some_and(|r| {
            r.state == "broken" && r.reason.as_deref().unwrap_or("").contains("reconcile.json")
        })
    })
    .await;
    // A record written meanwhile is NOT acted on by a device that has forgotten what it handled: it changes nothing.
    let (rec, _) = w
        .fleet
        .write_desired(rii_proto::Desired {
            device: "d1".into(),
            release: Some(id.clone()),
            note: "by hand".into(),
            ..Default::default()
        })
        .await
        .unwrap();
    tokio::time::sleep(std::time::Duration::from_millis(1000)).await;
    assert_eq!(on_disk(&w.drones[0]).as_deref(), Some(w.good.as_str()));
    assert!(
        !w.drones[0].root.join("releases").join(&id).exists(),
        "nothing was fetched"
    );
    assert!(
        std::fs::read_to_string(&file)
            .unwrap()
            .starts_with("{\"seen\": {\"device\": \"d1\", \"gene"),
        "the broken file is left for the operator, not overwritten"
    );
    assert_eq!(w.fleet.report_of("d1").await.unwrap().state, "broken");
    // Removing the file is the repair: the next tick takes the record.
    std::fs::remove_file(&file).unwrap();
    until("d1 to act on the record after the repair", || async {
        w.fleet
            .report_of("d1")
            .await
            .is_some_and(|r| r.generation == rec.generation && r.state == "converged")
    })
    .await;
    assert_eq!(on_disk(&w.drones[0]).as_deref(), Some(id.as_str()));
}

/// The text of a hub's events (what `GET /events` keeps), for a test to look in.
async fn events_of(dev: &Device) -> String {
    common::http()
        .get(format!("{}/events?follow=false&tail=256", dev.url))
        .send()
        .await
        .unwrap()
        .text()
        .await
        .unwrap()
}

#[tokio::test(flavor = "multi_thread")]
async fn a_desired_record_on_a_hub_that_cannot_be_read_is_an_error_not_an_absent_record() {
    let w = world().await;
    for d in ["d1", "d2"] {
        w.fleet
            .write_desired(rii_proto::Desired {
                device: d.into(),
                release: Some(w.good.clone()),
                note: "by hand".into(),
                ..Default::default()
            })
            .await
            .unwrap();
    }
    // hub-a's file for d1 is cut (a full disk, a bad write): half a record.
    let file = w.hubs[0].root.join("desired/d1.json");
    let whole = std::fs::read_to_string(&file).unwrap();
    std::fs::write(&file, &whole[..whole.len() / 2]).unwrap();
    let cut = std::fs::read_to_string(&file).unwrap();
    let http = common::http();
    let hub_a = |path: &str| format!("{}{path}", w.hubs[0].dev.url);

    // Asked for it, the hub says it cannot read it: not "there is none".
    let get = http.get(hub_a("/desired/d1")).send().await.unwrap();
    assert_eq!(
        get.status(),
        500,
        "a record that cannot be read is not a 404"
    );
    let said = get.text().await.unwrap();
    assert!(
        said.contains("desired/d1.json") && said.contains("corrupt"),
        "{said}"
    );

    // A newer record is not written over it: the file is the operator's to repair or remove.
    let newer = rii_proto::Desired {
        proto: rii_proto::RECORD_PROTO,
        device: "d1".into(),
        fleet: common::FLEET.into(),
        release: Some(w.good.clone()),
        release_sha256: w.fleet.pinned(&w.good),
        generation: 99,
        set_at: 1.0e10 - 600.0,
        expires_at: 1.0e10,
        ..Default::default()
    };
    let newer = rii_proto::trust::sign_desired(&newer, &common::operator());
    let put = http
        .put(hub_a("/desired/d1"))
        .json(&newer)
        .send()
        .await
        .unwrap();
    assert_eq!(
        put.status(),
        409,
        "{}",
        put.text().await.unwrap_or_default()
    );
    assert_eq!(
        std::fs::read_to_string(&file).unwrap(),
        cut,
        "the broken file is left for the operator, not overwritten"
    );

    // The CLI writes to the hub that can: the other one takes it, and the one that refused says why.
    let (_, failed) = w
        .fleet
        .write_desired(rii_proto::Desired {
            device: "d1".into(),
            release: Some(w.good.clone()),
            note: "again".into(),
            ..Default::default()
        })
        .await
        .unwrap();
    assert!(
        failed
            .iter()
            .any(|f| f.starts_with("hub-a") && f.contains("desired/d1.json")),
        "{failed:?}"
    );

    // The list has what can be read, and the hub says what it left out.
    let list: Vec<rii_proto::trust::Signed> = http
        .get(hub_a("/desired"))
        .send()
        .await
        .unwrap()
        .json()
        .await
        .unwrap();
    let list: Vec<rii_proto::Desired> = list
        .iter()
        .map(|s| serde_json::from_str(&s.payload).unwrap())
        .collect();
    assert_eq!(
        list.iter().map(|d| d.device.as_str()).collect::<Vec<_>>(),
        ["d2"]
    );
    let events = events_of(&w.hubs[0].dev).await;
    assert!(
        events.contains("state.corrupt") && events.contains("desired/d1.json"),
        "the hub says it in its events: {events}"
    );

    // The drone (its home hub is hub-a) does not take the silence for "nothing desired": it says what the hub told it.
    until("d1 to say what hub-a holds", || async {
        w.fleet.report_of("d1").await.is_some_and(|r| {
            r.reason.as_deref().unwrap_or("").contains("hub-a")
                && r.reason
                    .as_deref()
                    .unwrap_or("")
                    .contains("desired/d1.json")
        })
    })
    .await;

    // Removing the file is the repair: the hub has no record for d1, and takes the next one.
    std::fs::remove_file(&file).unwrap();
    assert_eq!(
        http.get(hub_a("/desired/d1"))
            .send()
            .await
            .unwrap()
            .status(),
        404
    );
    let put = http
        .put(hub_a("/desired/d1"))
        .json(&newer)
        .send()
        .await
        .unwrap();
    assert!(put.status().is_success(), "{}", put.status());
}

#[tokio::test(flavor = "multi_thread")]
async fn a_report_on_a_hub_that_cannot_be_read_is_said_and_then_replaced_by_the_next_one() {
    let tmp = TempDir::new().unwrap();
    let hub = hub(tmp.path(), "hub-x").await;
    std::fs::create_dir_all(hub.root.join("reports")).unwrap();
    std::fs::write(
        hub.root.join("reports/d9.json"),
        "{\"device\": \"d9\", \"at\"",
    )
    .unwrap();
    let http = common::http();
    let get = http
        .get(format!("{}/reports/d9", hub.dev.url))
        .send()
        .await
        .unwrap();
    assert_eq!(
        get.status(),
        500,
        "a report that cannot be read is not a 404"
    );
    assert!(get.text().await.unwrap().contains("reports/d9.json"));
    // A report is what the device says now, and it says it again every few seconds: the next one replaces
    // the broken file, and the hub says that it did.
    let report = rii_proto::Report {
        proto: rii_proto::RECORD_PROTO,
        device: "d9".into(),
        at: 5.0,
        state: "idle".into(),
        ..Default::default()
    };
    let key = rii_proto::trust::KeyPair::generate();
    common::enrolment_of(&hub.root).enrol("d9", &key.public_hex());
    let put = http
        .put(format!("{}/reports/d9", hub.dev.url))
        .json(&rii_proto::trust::sign_report(&report, &key))
        .send()
        .await
        .unwrap();
    assert!(put.status().is_success(), "{}", put.status());
    let got: rii_proto::trust::Signed = http
        .get(format!("{}/reports/d9", hub.dev.url))
        .send()
        .await
        .unwrap()
        .json()
        .await
        .unwrap();
    assert_eq!(
        serde_json::from_str::<rii_proto::Report>(&got.payload).unwrap(),
        report
    );
    let events = events_of(&hub.dev).await;
    assert!(
        events.contains("state.corrupt") && events.contains("reports/d9.json"),
        "{events}"
    );
}

/// A hub that answers `GET /desired/<device>` with whatever text it is given (a hub of another build, a broken
/// proxy), and keeps the last report a drone put to it.
#[derive(Clone)]
struct Stub {
    desired: Arc<Mutex<String>>,
    report: Arc<Mutex<Option<serde_json::Value>>>,
}

async fn stub_hub(dir: &Path, desired: &str) -> (Hub, Stub) {
    async fn go(State(s): State<Stub>, req: Request) -> Response {
        let (parts, body) = req.into_parts();
        let bytes: Bytes = axum::body::to_bytes(body, usize::MAX).await.unwrap();
        if parts.method == axum::http::Method::PUT && parts.uri.path().starts_with("/reports/") {
            *s.report.lock().unwrap() = serde_json::from_slice(&bytes).ok();
            return StatusCode::OK.into_response();
        }
        if parts.method == axum::http::Method::GET && parts.uri.path().starts_with("/desired/") {
            return (
                StatusCode::OK,
                [("content-type", "application/json")],
                s.desired.lock().unwrap().clone(),
            )
                .into_response();
        }
        StatusCode::NOT_FOUND.into_response()
    }
    let stub = Stub {
        desired: Arc::new(Mutex::new(desired.to_string())),
        report: Arc::default(),
    };
    let l = tokio::net::TcpListener::bind("127.0.0.1:0").await.unwrap();
    let url = format!("https://{}", l.local_addr().unwrap());
    let app = Router::new().fallback(go).with_state(stub.clone());
    let task = tokio::spawn(async move { common::serve_https(l, app).await });
    (
        Hub {
            dev: Device {
                name: "hub-stub".into(),
                url,
                kind: Kind::Hub,
                index: 0,
                pubkey: None,
            },
            root: dir.join("hub-stub"),
            task,
        },
        stub,
    )
}

#[tokio::test(flavor = "multi_thread")]
async fn a_desired_record_a_drone_cannot_parse_is_reported_not_dropped() {
    let tmp = TempDir::new().unwrap();
    // JSON, and a record of this protocol as far as it says, but not a `Desired` this agent can read: a generation that is text.
    let signed = |text: &str| {
        serde_json::to_string(&common::operator().sign("desired", text.to_string())).unwrap()
    };
    let (hub, stub) = stub_hub(
        tmp.path(),
        &signed(r#"{"device": "d1", "generation": "seven", "set_at": 1.0}"#),
    )
    .await;
    let d = drone(tmp.path(), "d1", 1, &[&hub]).await;
    // What a drone puts is its signed envelope; the text inside is the report.
    let report_of = || {
        stub.report.lock().unwrap().clone().map(|e| {
            serde_json::from_str::<serde_json::Value>(e["payload"].as_str().unwrap_or("{}"))
                .unwrap_or_default()
        })
    };
    let reason = || {
        report_of()
            .and_then(|r| r["reason"].as_str().map(str::to_string))
            .unwrap_or_default()
    };
    until(
        "the drone to say that it cannot read what the hub holds",
        || async { reason().contains("hub-stub") && reason().contains("cannot read") },
    )
    .await;
    let report = report_of().unwrap();
    assert_eq!(
        report["state"], "pending",
        "the operator wrote something that the drone has not made so: {report}"
    );
    assert!(
        reason().contains("seven"),
        "it says what is wrong with the record: {}",
        reason()
    );
    let events = events_of(&d.dev).await;
    assert!(
        events.contains("release.desired_unreadable") && events.contains("hub-stub"),
        "{events}"
    );

    // The hub answering with something that is not JSON at all is the same, and the reason says it.
    *stub.desired.lock().unwrap() = "<html>502 Bad Gateway</html>".into();
    until(
        "the drone to say that the answer is not a record",
        || async { reason().contains("hub-stub") && reason().contains("not JSON") },
    )
    .await;
}

/// A hub that stores no record and answers every `PUT /desired/<device>` with what `answer` makes of the record it was sent.
async fn answering_hub(answer: fn(serde_json::Value) -> serde_json::Value) -> Device {
    async fn go(
        State(answer): State<fn(serde_json::Value) -> serde_json::Value>,
        req: Request,
    ) -> Response {
        let (parts, body) = req.into_parts();
        let bytes: Bytes = axum::body::to_bytes(body, usize::MAX).await.unwrap();
        if parts.method == axum::http::Method::PUT && parts.uri.path().starts_with("/desired/") {
            // What comes back is in the operator's own envelope (the test stands in for a writer with the operator's key
            // that knows other fields): a hub cannot change a record and keep its signature.
            let sent: rii_proto::trust::Signed = serde_json::from_slice(&bytes).unwrap();
            let record: serde_json::Value = serde_json::from_str(&sent.payload).unwrap();
            let back = common::operator().sign("desired", answer(record).to_string());
            return (
                StatusCode::OK,
                [("content-type", "application/json")],
                serde_json::to_string(&back).unwrap(),
            )
                .into_response();
        }
        StatusCode::NOT_FOUND.into_response()
    }
    let l = tokio::net::TcpListener::bind("127.0.0.1:0").await.unwrap();
    let url = format!("https://{}", l.local_addr().unwrap());
    let app = Router::new().fallback(go).with_state(answer);
    tokio::spawn(async move { common::serve_https(l, app).await });
    Device {
        name: "hub-old".into(),
        url,
        kind: Kind::Hub,
        index: 0,
        pubkey: None,
    }
}

#[tokio::test(flavor = "multi_thread")]
async fn a_hub_of_an_older_build_that_drops_fields_is_told_from_another_rollout() {
    let tmp = TempDir::new().unwrap();
    let requires = rii_proto::Requires {
        platform: vec!["linux-64".into()],
        ..Default::default()
    };
    let want = || rii_proto::Desired {
        device: "d1".into(),
        release: Some("aaaaaaaaaaaaaaaa".into()),
        release_sha256: Some("a".repeat(64)),
        requires: Some(requires.clone()),
        note: "by hand".into(),
        ..Default::default()
    };
    let write_to = |hub: Device| {
        let fleet = common::fleet(tmp.path().to_path_buf(), vec![hub]);
        async move { fleet.write_desired(want()).await.unwrap_err().to_string() }
    };

    // A hub from before `requires` parses the record into what it knows and answers with that: the same record, one field short.
    let said = write_to(
        answering_hub(|mut v| {
            v.as_object_mut().unwrap().remove("requires");
            v
        })
        .await,
    )
    .await;
    assert!(
        !said.contains("another rollout"),
        "nobody else is writing: {said}"
    );
    assert!(
        said.contains("requires")
            && said.contains("older")
            && said.contains("Upgrade the hubs first"),
        "{said}"
    );

    // One from before `proto` too.
    let said = write_to(
        answering_hub(|mut v| {
            v.as_object_mut().unwrap().remove("proto");
            v
        })
        .await,
    )
    .await;
    assert!(said.contains("proto") && said.contains("older"), "{said}");

    // A hub that holds a newer record than the one just written is a second writer, and is still said so.
    let said = write_to(
        answering_hub(|mut v| {
            v["generation"] = (v["generation"].as_u64().unwrap() + 1).into();
            v["set_at"] = (v["set_at"].as_f64().unwrap() + 1.0).into();
            v
        })
        .await,
    )
    .await;
    assert!(
        said.contains("another rollout is writing to this fleet"),
        "{said}"
    );
}

#[tokio::test(flavor = "multi_thread")]
async fn the_record_tells_the_drone_how_long_to_wait_for_its_first_report() {
    let w = world().await;
    let rec = rollout(
        &w.fleet,
        &opts(project(w.tmp.path(), "next", "0.30"), false),
    )
    .await
    .unwrap();
    assert_eq!(rec.verdict, "green", "{:?}", rec.reason);
    // The project's sortie-timeout-seconds is 10: the drone gives up at twice that, the CLI at once that.
    let gate =
        serde_json::to_value(w.fleet.desired_of("d1").await.0.unwrap().gate.unwrap()).unwrap();
    assert_eq!(gate["settle_seconds"], 20, "{gate}");
}

#[tokio::test(flavor = "multi_thread")]
async fn the_records_carry_their_protocol_version_and_a_later_one_is_refused_not_guessed_at() {
    let w = world().await;
    let (id, _) = stock(&w, project(w.tmp.path(), "next", "0.30")).await;
    // What is written says which protocol it is: a drone's report, and the CLI's record.
    let (rec, _) = w
        .fleet
        .write_desired(rii_proto::Desired {
            device: "d2".into(),
            release: Some(w.good.clone()),
            note: "by hand".into(),
            ..Default::default()
        })
        .await
        .unwrap();
    assert_eq!(
        serde_json::to_value(&rec).unwrap()["proto"],
        1,
        "the CLI stamps its records"
    );
    let report = serde_json::to_value(w.fleet.report_of("d1").await.unwrap()).unwrap();
    assert_eq!(
        report["proto"], 1,
        "a report says which protocol it is: {report}"
    );
    // A record of a later protocol is refused by the hub (it would store only the part it knows and send that on).
    let sign_value = |v: &serde_json::Value| common::operator().sign("desired", v.to_string());
    let mut later = serde_json::to_value(rii_proto::Desired {
        device: "d1".into(),
        fleet: common::FLEET.into(),
        release: Some(id.clone()),
        release_sha256: w.fleet.pinned(&id),
        generation: 7,
        set_at: 1.0e10 - 600.0,
        expires_at: 1.0e10,
        ..Default::default()
    })
    .unwrap();
    later["proto"] = 99.into();
    let later = sign_value(&later);
    let http = common::http();
    let put = http
        .put(format!("{}/desired/d1", w.hubs[0].dev.url))
        .json(&later)
        .send()
        .await
        .unwrap();
    assert_eq!(
        put.status(),
        400,
        "{}",
        put.text().await.unwrap_or_default()
    );
    assert!(
        w.fleet.desired_of("d1").await.0.is_none(),
        "nothing was stored"
    );
    // A record of an older writer has no version at all: it is read as protocol 1.
    let mut old = serde_json::to_value(rii_proto::Desired {
        device: "d3".into(),
        fleet: common::FLEET.into(),
        generation: 3,
        set_at: 1.0e10 - 600.0,
        expires_at: 1.0e10,
        ..Default::default()
    })
    .unwrap();
    old.as_object_mut().unwrap().remove("proto");
    let old = sign_value(&old);
    let put = http
        .put(format!("{}/desired/d3", w.hubs[0].dev.url))
        .json(&old)
        .send()
        .await
        .unwrap();
    assert!(put.status().is_success(), "{}", put.status());
    // A record that is on a hub's disk anyway (a newer rii wrote it there): the drone does not act on it and says why.
    std::fs::create_dir_all(w.hubs[0].root.join("desired")).unwrap();
    std::fs::write(
        w.hubs[0].root.join("desired/d1.json"),
        serde_json::to_string_pretty(&later).unwrap(),
    )
    .unwrap();
    until("d1 to say it cannot read the record", || async {
        w.fleet
            .report_of("d1")
            .await
            .is_some_and(|r| r.reason.as_deref().unwrap_or("").contains("protocol"))
    })
    .await;
    tokio::time::sleep(std::time::Duration::from_millis(500)).await;
    assert_eq!(
        on_disk(&w.drones[0]).as_deref(),
        Some(w.good.as_str()),
        "it did not switch on a record it cannot read"
    );
    assert!(
        !w.drones[0].root.join("releases").join(&id).exists(),
        "and fetched nothing"
    );
    let r = w.fleet.report_of("d1").await.unwrap();
    assert_eq!(
        r.state, "pending",
        "the operator wrote something newer that it has not made so: {r:?}"
    );
}

/// A payload that flies the way the stub does: a sortie reads the scenario and the model when it starts, takes
/// its time, and reports when it lands. It reports `false_alarms` only when the scenario it started under has a
/// light (boats for the detector to flag): a code rollout sends none, so under it the number is `null`.
const BOATS: &str = r#"#!/bin/sh
while true; do
  LIGHT=$(sed -n 's/.*"light": *"\([^"]*\)".*/\1/p' "$RII_WORK/scenario.json" 2>/dev/null)
  MODEL=$(tr -d '[]"' < "$RII_ROOT/model-history.json" 2>/dev/null | awk -F, '{print $NF}')
  sleep 1.5
  if [ -n "$MODEL" ]; then MJ="\"$MODEL\""; else MJ=null; fi
  if [ -n "$MODEL" ] && [ -n "$LIGHT" ]; then FA=1; else FA=null; fi
  printf '{"release":"%s","model":%s,"sortie":1,"at":0,"versions":{"brain":"test"},"numbers":{"min_landing_charge":0.25,"false_alarms":%s}}' "$RII_RELEASE" "$MJ" "$FA" > "$RII_WORK/health.json.tmp"
  mv "$RII_WORK/health.json.tmp" "$RII_WORK/health.json"
done
"#;

/// The boats project: what a model rollout is judged by (`false_alarms` is bounded, and a model rollout requires it).
fn boats_project(dir: &Path) -> PathBuf {
    let p = dir.join("boats");
    std::fs::create_dir_all(&p).unwrap();
    std::fs::write(
        p.join("pixi.toml"),
        r#"[tool.rii]
entrypoint = ["sh", "run.sh"]
stop-timeout-seconds = 2
waves = [1, 1]
sortie-timeout-seconds = 10
dock-timeout-seconds = 5
require = ["min_landing_charge"]
[tool.rii.files]
include = ["run.sh"]
[tool.rii.health]
min_landing_charge = { min = 0.18 }
false_alarms = { max = 2 }
"#,
    )
    .unwrap();
    std::fs::write(p.join("run.sh"), BOATS).unwrap();
    p
}

/// Puts the boats release on every drone and the model on the first `with_model` of them, and waits until each
/// has flown a sortie under it, with no boats (no scenario has sent a light yet): the state a fleet is in after a
/// code rollout. Returns the project, the model file and the model's id.
async fn fly_boats(w: &World, with_model: usize) -> (PathBuf, PathBuf, String) {
    let project = boats_project(w.tmp.path());
    let (bytes, release) = pack(&project).unwrap();
    let file = common::write_model(&w.tmp.path().join("model"), "boat-good", 1, 1);
    let model = rii_proto::model::Bundle::load(&file).unwrap();
    let model_id = model.id();
    for d in &w.drones {
        w.fleet
            .send_release(&d.dev, &bytes, &release, true)
            .await
            .unwrap();
    }
    // A model is installed only where the perception's versions are known, which a first report of the release tells.
    for d in &w.drones {
        until(
            &format!("{} to report under the boats release", d.dev.name),
            || async {
                w.fleet.report_of(&d.dev.name).await.is_some_and(|r| {
                    r.health
                        .is_some_and(|h| h.release.as_ref() == Some(&release))
                })
            },
        )
        .await;
    }
    for d in w.drones.iter().take(with_model) {
        w.fleet.send_model(&d.dev, &model).await.unwrap();
    }
    for (i, d) in w.drones.iter().enumerate() {
        let want_model = if i < with_model {
            Some(model_id.clone())
        } else {
            None
        };
        let want_release = Some(release.clone());
        until(
            &format!("{} to report a sortie under the boats release", d.dev.name),
            || async {
                w.fleet.report_of(&d.dev.name).await.is_some_and(|r| {
                    r.health
                        .is_some_and(|h| h.release == want_release && h.model == want_model)
                })
            },
        )
        .await;
        let h = w
            .fleet
            .report_of(&d.dev.name)
            .await
            .unwrap()
            .health
            .unwrap();
        assert_eq!(
            h.numbers.get("false_alarms"),
            Some(&None),
            "the sortie flew no boats, so it has no false alarms to report: {h:?}"
        );
    }
    (project, file, model_id)
}

#[tokio::test(flavor = "multi_thread")]
async fn a_rollout_of_the_model_every_drone_already_runs_writes_nothing_and_is_not_rolled_back() {
    let w = world().await;
    let (project, file, _) = fly_boats(&w, 2).await;
    let mut o = opts(project, false);
    o.model = Some(file);
    let rec = rollout(&w.fleet, &o).await.unwrap();
    assert_eq!(rec.verdict, "green", "a model the fleet already runs is not a rollback over a number its last sortie could not have: {:?}", rec.reason);
    assert!(
        rec.reason
            .as_deref()
            .unwrap_or("")
            .contains("nothing to roll out"),
        "the record says it was nothing: {:?}",
        rec.reason
    );
    let said = |kind: &str| {
        rec.steps
            .iter()
            .filter(|s| s.kind == kind)
            .map(|s| s.device.clone())
            .collect::<Vec<_>>()
    };
    assert_eq!(said("device.current"), ["d1", "d2"], "{:?}", rec.steps);
    for kind in [
        "release.desired",
        "wave.start",
        "health.red",
        "health.green",
        "rollback.done",
    ] {
        assert!(
            said(kind).is_empty(),
            "{kind} in a rollout that had nothing to do: {:?}",
            rec.steps
        );
    }
    assert_eq!(rec.canary, None, "no drone was the canary");
    for d in &w.drones {
        assert!(
            w.fleet.desired_of(&d.dev.name).await.0.is_none(),
            "nothing was written for {}",
            d.dev.name
        );
    }
}

#[tokio::test(flavor = "multi_thread")]
async fn a_drone_that_already_runs_the_model_is_left_out_of_the_waves_of_the_others() {
    let w = world_n(3).await;
    let (project, file, model_id) = fly_boats(&w, 1).await;
    let mut o = opts(project, false);
    o.model = Some(file);
    let rec = rollout(&w.fleet, &o).await.unwrap();
    assert_eq!(rec.verdict, "green", "{:?}", rec.reason);
    // d1 is left alone; the canary is the first drone that has something to change, and the waves are of the rest.
    assert_eq!(rec.canary.as_deref(), Some("d2"));
    let steps_of = |d: &str| {
        rec.steps
            .iter()
            .filter(|s| s.device == d)
            .map(|s| s.kind.as_str())
            .collect::<Vec<_>>()
    };
    assert_eq!(steps_of("d1"), ["device.current"], "{:?}", rec.steps);
    assert!(
        w.fleet.desired_of("d1").await.0.is_none(),
        "nothing was written for the drone that runs it"
    );
    for d in ["d2", "d3"] {
        assert!(
            steps_of(d).contains(&"health.green"),
            "{d} was judged: {:?}",
            steps_of(d)
        );
        assert_eq!(
            w.fleet.desired_of(d).await.0.unwrap().model.as_deref(),
            Some(model_id.as_str()),
            "{d} was written the model"
        );
    }
    let waves: Vec<String> = rec
        .steps
        .iter()
        .filter(|s| s.kind == "wave.start")
        .map(|s| s.what.clone())
        .collect();
    assert_eq!(waves.len(), 2, "{waves:?}");
    assert!(
        waves[0].ends_with("d2") && waves[1].ends_with("d3"),
        "{waves:?}"
    );
}

#[tokio::test(flavor = "multi_thread")]
async fn a_rollout_of_the_release_every_drone_already_runs_writes_nothing() {
    let w = world().await;
    let again = w.tmp.path().join("good");
    assert_eq!(
        pack(&again).unwrap().1,
        w.good,
        "the same files are the same release"
    );
    let rec = rollout(&w.fleet, &opts(again, false)).await.unwrap();
    assert_eq!(rec.verdict, "green", "{:?}", rec.reason);
    assert!(
        rec.reason
            .as_deref()
            .unwrap_or("")
            .contains("nothing to roll out"),
        "{:?}",
        rec.reason
    );
    assert_eq!(
        rec.steps
            .iter()
            .filter(|s| s.kind == "device.current")
            .count(),
        2,
        "{:?}",
        rec.steps
    );
    for d in &w.drones {
        assert!(
            w.fleet.desired_of(&d.dev.name).await.0.is_none(),
            "nothing, not even a scenario, was written for {}",
            d.dev.name
        );
    }
}

#[tokio::test(flavor = "multi_thread")]
async fn a_rollout_is_not_numbered_over_a_record_that_cannot_be_read() {
    let w = world().await;
    // Any rollout will do; the drones already run this one, so it is over at once.
    let again = w.tmp.path().join("good");
    let first = rollout(&w.fleet, &opts(again.clone(), false))
        .await
        .unwrap();
    assert_eq!(first.n, 1);
    // Its record is cut off (a crash, a full disk, an editor): it cannot be read any more.
    let file = w.tmp.path().join("rollouts/1.json");
    let broken = &std::fs::read_to_string(&file).unwrap()[..40];
    std::fs::write(&file, broken).unwrap();

    let second = rollout(&w.fleet, &opts(again, false)).await.unwrap();
    assert_eq!(
        second.n, 2,
        "the number of a record that cannot be read is not given out again"
    );
    assert_eq!(
        std::fs::read_to_string(&file).unwrap(),
        broken,
        "and the file is left as it was"
    );
    assert!(w.tmp.path().join("rollouts/2.json").exists());
}

/// Forwards everything to `target`; the first `times` answers to `PUT /desired/<device>` come back with the record's note
/// changed, as a hub of an older build gives back what it read into the fields it knows. The hub behind it has stored the
/// record as it was sent.
async fn changing_proxy(target: String, times: usize) -> String {
    #[derive(Clone)]
    struct P {
        target: String,
        left: Arc<Mutex<usize>>,
        http: reqwest::Client,
    }
    async fn go(State(p): State<P>, req: Request) -> Response {
        let (parts, body) = req.into_parts();
        let body: Bytes = axum::body::to_bytes(body, usize::MAX).await.unwrap();
        let pq = parts
            .uri
            .path_and_query()
            .map(|x| x.to_string())
            .unwrap_or_default();
        let mut r = p
            .http
            .request(parts.method.clone(), format!("{}{pq}", p.target))
            .body(body.to_vec());
        for name in ["authorization", "content-type", "x-rii-command"] {
            if let Some(v) = parts.headers.get(name) {
                r = r.header(name, v);
            }
        }
        let Ok(resp) = r.send().await else {
            return StatusCode::BAD_GATEWAY.into_response();
        };
        let status = StatusCode::from_u16(resp.status().as_u16()).unwrap();
        let bytes = resp.bytes().await.unwrap_or_default();
        if parts.method == axum::http::Method::PUT
            && parts.uri.path().starts_with("/desired/")
            && status.is_success()
        {
            let changed = {
                let mut left = p.left.lock().unwrap();
                let go = *left > 0;
                *left = left.saturating_sub(1);
                go
            };
            if let (true, Ok(env)) = (
                changed,
                serde_json::from_slice::<rii_proto::trust::Signed>(&bytes),
            ) {
                // Signed again by the operator's key: a writer that knows fewer fields (a hub cannot change a record and keep the signature).
                let mut v: serde_json::Value = serde_json::from_str(&env.payload).unwrap();
                v["note"] = format!("{}!", v["note"].as_str().unwrap_or("")).into();
                let back = common::operator().sign("desired", v.to_string());
                return (
                    status,
                    [("content-type", "application/json")],
                    serde_json::to_string(&back).unwrap(),
                )
                    .into_response();
            }
        }
        (status, bytes).into_response()
    }
    let app = Router::new().fallback(go).with_state(P {
        target,
        left: Arc::new(Mutex::new(times)),
        http: common::http(),
    });
    let l = tokio::net::TcpListener::bind("127.0.0.1:0").await.unwrap();
    let url = format!("https://{}", l.local_addr().unwrap());
    tokio::spawn(async move { common::serve_https(l, app).await });
    url
}

/// The hubs are written one after another. When the second one gives an answer that stops the write, the first one holds the
/// record already, and a drone that reads it acts on it: the rollout must put that drone back, not leave it on the new release
/// with the verdict `failed` and nothing rolled back.
#[tokio::test(flavor = "multi_thread")]
async fn a_write_that_fails_after_the_first_hub_took_the_record_rolls_the_drone_back() {
    let w = world().await;
    // The CLI sees hub-b through a proxy that answers the first write of a desired record with the record changed.
    let behind = changing_proxy(w.hubs[1].dev.url.clone(), 1).await;
    let mut devices = vec![
        w.hubs[0].dev.clone(),
        Device {
            url: behind,
            ..w.hubs[1].dev.clone()
        },
    ];
    devices.extend(w.drones.iter().map(|d| d.dev.clone()));
    let fleet = common::fleet(w.tmp.path().to_path_buf(), devices);

    let next = project(w.tmp.path(), "next", "0.30");
    let rec = rollout(&fleet, &opts(next, false)).await.unwrap();
    assert_eq!(rec.verdict, "rolled-back", "{:?}", rec.reason);
    assert!(
        rec.reason
            .as_deref()
            .is_some_and(|r| r.contains("changed in note") && r.contains("hub-a")),
        "{:?}",
        rec.reason
    );
    assert!(
        rec.steps
            .iter()
            .any(|s| s.kind == "release.desired_partial" && s.device == "d1"),
        "{:?}",
        rec.steps
    );
    assert!(
        rec.steps
            .iter()
            .any(|s| s.kind == "rollback.done" && s.device == "d1"),
        "{:?}",
        rec.steps
    );
    assert!(
        !rec.steps
            .iter()
            .any(|s| s.kind == "wave.start" && s.what.contains("d2")),
        "the second wave never started"
    );

    // Both hubs end on the way back: the previous release, written after the record that failed.
    for h in &w.hubs {
        let only = common::fleet(w.tmp.path().to_path_buf(), vec![h.dev.clone()]);
        let held = only
            .desired_of("d1")
            .await
            .0
            .unwrap_or_else(|| panic!("{} holds no record of d1", h.dev.name));
        assert_eq!(
            held.release.as_deref(),
            Some(w.good.as_str()),
            "{}: {held:?}",
            h.dev.name
        );
        assert!(
            held.generation >= 2,
            "written after the record that failed (generation 1): {held:?}"
        );
        assert!(
            held.note.starts_with("rollback of rollout"),
            "{}: {}",
            h.dev.name,
            held.note
        );
    }
    assert_eq!(
        fleet
            .state(&w.drones[0].dev)
            .await
            .unwrap()
            .release
            .as_deref(),
        Some(w.good.as_str()),
        "d1 runs what it ran"
    );
    assert_eq!(on_disk(&w.drones[0]).as_deref(), Some(w.good.as_str()));
    assert!(
        w.fleet.desired_of("d2").await.0.is_none(),
        "d2 was never written"
    );
}

/// A hub that does not answer in time may have stored the record and lost the answer: the error says so and is the
/// kind that makes a rollout count the drone as touched. A hub that refuses the connection has stored nothing.
#[tokio::test(flavor = "multi_thread")]
async fn a_hub_that_does_not_answer_in_time_may_hold_the_record_and_one_that_refuses_does_not() {
    let tmp = TempDir::new().unwrap();
    let want = || rii_proto::Desired {
        device: "d1".into(),
        release: Some("aaaaaaaaaaaaaaaa".into()),
        release_sha256: Some("a".repeat(64)),
        note: "by hand".into(),
        ..Default::default()
    };

    async fn slow(req: Request) -> Response {
        if req.method() == axum::http::Method::PUT {
            tokio::time::sleep(std::time::Duration::from_secs(8)).await;
        }
        StatusCode::NOT_FOUND.into_response()
    }
    let l = tokio::net::TcpListener::bind("127.0.0.1:0").await.unwrap();
    let url = format!("https://{}", l.local_addr().unwrap());
    let task =
        tokio::spawn(async move { common::serve_https(l, Router::new().fallback(slow)).await });
    let hub_slow = Device {
        name: "hub-slow".into(),
        url,
        kind: Kind::Hub,
        index: 0,
        pubkey: None,
    };
    let e = common::fleet(tmp.path().to_path_buf(), vec![hub_slow])
        .write_desired(want())
        .await
        .unwrap_err();
    let m = e
        .downcast_ref::<rii::MayBeWritten>()
        .unwrap_or_else(|| panic!("a plain error: {e:#}"));
    assert_eq!(m.hubs, vec!["hub-slow".to_string()]);
    assert!(e.to_string().contains("may still have stored it"), "{e}");
    task.abort();

    // Nobody listens there any more: refused at once, nothing can have been stored.
    let l = tokio::net::TcpListener::bind("127.0.0.1:0").await.unwrap();
    let gone = Device {
        name: "hub-gone".into(),
        url: format!("https://{}", l.local_addr().unwrap()),
        kind: Kind::Hub,
        index: 0,
        pubkey: None,
    };
    drop(l);
    let e = common::fleet(tmp.path().to_path_buf(), vec![gone])
        .write_desired(want())
        .await
        .unwrap_err();
    assert!(e.downcast_ref::<rii::MayBeWritten>().is_none(), "{e:#}");
    assert!(e.to_string().contains("nothing was changed"), "{e}");
}

/// A release whose payload reports `model_latency_ms` from its own `latency.txt`, held to the bound relative to the
/// old release (`ratio` times what the drones still on it report).
fn project_timed(dir: &Path, name: &str, latency: &str, ratio: f64) -> PathBuf {
    let p = project_with(dir, name, "0.30", &[], true);
    let run = PAYLOAD
        .replace("\"model_latency_ms\":1}", "\"model_latency_ms\":%s}")
        .replace(
            "\"$RII_RELEASE\" \"$C\"",
            "\"$RII_RELEASE\" \"$C\" \"$(cat latency.txt)\"",
        );
    std::fs::write(p.join("run.sh"), run).unwrap();
    std::fs::write(p.join("latency.txt"), latency).unwrap();
    let mut toml = std::fs::read_to_string(p.join("pixi.toml")).unwrap();
    toml = toml
        .replace("\"charge.txt\"]", "\"charge.txt\", \"latency.txt\"]")
        .replace(
            "model_latency_ms = { max = 50 }",
            "model_latency_ms = { max = 2000 }",
        );
    toml.push_str(&format!(
        "[tool.rii.relative]\nmodel_latency_ms = {{ max_ratio = {ratio} }}\n"
    ));
    std::fs::write(p.join("pixi.toml"), toml).unwrap();
    p
}

/// The absolute bound of a latency passes every reading a shared machine can give, so it gates nothing. The relative
/// one holds the canary to what the drones still on the old release read at the same time: a release made slow on
/// purpose (10x) is rolled back on the canary, and a release as fast (2x, ratio 3) goes through.
#[tokio::test(flavor = "multi_thread")]
async fn a_release_made_slow_on_purpose_is_rolled_back_by_the_bound_relative_to_the_old_release() {
    let w = world_n(2).await; // the old release reports model_latency_ms 1
    let slow = project_timed(w.tmp.path(), "slow", "10", 3.0);
    let rec = rollout(&w.fleet, &opts(slow, false)).await.unwrap();
    assert_eq!(
        rec.verdict, "rolled-back",
        "{:?} {:?}",
        rec.reason, rec.canary_checks
    );
    assert!(
        rec.reason
            .as_deref()
            .is_some_and(|r| r.contains("model_latency_ms")),
        "{:?}",
        rec.reason
    );
    let said = rec
        .steps
        .iter()
        .find(|s| s.kind == "health.relative")
        .map(|s| s.what.clone())
        .unwrap_or_default();
    assert!(said.contains("d1 1, d2 1") && said.contains("3x"), "{said}");
    for d in &w.drones {
        assert_eq!(
            on_disk(d).as_deref(),
            Some(w.good.as_str()),
            "{} is back on the old release",
            d.dev.name
        );
    }
    let fine = project_timed(w.tmp.path(), "fine", "2", 3.0);
    let rec = rollout(&w.fleet, &opts(fine, false)).await.unwrap();
    assert_eq!(rec.verdict, "green", "{:?}", rec.reason);
}

/// A drone whose payload is slow to write its first health is not left out of the baseline: the rollout waits for the
/// reading of every drone it is about to update (it did not: the median then rested on the drones that happened to be
/// early, or on none, and on a loaded machine that was a flaky "no baseline").
#[tokio::test(flavor = "multi_thread")]
async fn a_drone_that_reports_its_health_late_is_still_in_the_baseline_of_the_relative_bound() {
    let w = world_gen(2, r#"if [ "$RII_NAME" = d2 ]; then sleep 4; fi"#).await;
    let slow = project_timed(w.tmp.path(), "slow", "10", 3.0);
    let rec = rollout(&w.fleet, &opts(slow, false)).await.unwrap();
    let said = rec
        .steps
        .iter()
        .find(|s| s.kind == "health.relative")
        .map(|s| s.what.clone())
        .unwrap_or_default();
    assert!(
        said.contains("d1 1, d2 1"),
        "both drones are in the baseline: {said}"
    );
    assert_eq!(rec.verdict, "rolled-back", "{:?}", rec.reason);
}

/// The relative bound fails closed: the drones run an old release and none of them reports its health, so there is
/// nothing to be relative to, and the rollout stops before it touches a drone instead of going on with no bound.
#[tokio::test(flavor = "multi_thread")]
async fn a_rollout_with_a_relative_bound_and_no_reading_of_the_old_release_is_refused_before_the_first_wave(
) {
    let w = world_gen(2, "exec sleep 1000").await; // the old release never writes a health report
    let slow = project_timed(w.tmp.path(), "slow", "10", 3.0);
    let rec = rollout(&w.fleet, &opts(slow, false)).await;
    let (verdict, reason) = match &rec {
        Ok(r) => (
            r.verdict.clone(),
            format!(
                "{:?} {:?}",
                r.reason,
                r.steps.iter().map(|s| s.what.as_str()).collect::<Vec<_>>()
            ),
        ),
        Err(e) => ("error".to_string(), e.to_string()),
    };
    assert!(
        verdict != "green" && reason.contains("no baseline for the relative bound"),
        "{verdict}: {reason}"
    );
    if let Ok(r) = &rec {
        assert!(
            !r.steps.iter().any(|s| s.kind == "wave.start"),
            "nothing was started: {:?}",
            r.steps
        );
    }
    for d in &w.drones {
        assert_eq!(
            on_disk(d).as_deref(),
            Some(w.good.as_str()),
            "{} was not touched",
            d.dev.name
        );
    }
}

/// A reading below `min_baseline` (an emulated detector's own run time) is no baseline: the relative bound is not
/// applied, the record says so plainly, and only the absolute bound judges.
#[tokio::test(flavor = "multi_thread")]
async fn a_reading_below_min_baseline_is_no_baseline_and_the_relative_bound_is_not_applied() {
    let w = world_n(2).await; // the old release reports model_latency_ms 1
    let p = project_timed(w.tmp.path(), "slow", "10", 3.0);
    let toml = std::fs::read_to_string(p.join("pixi.toml"))
        .unwrap()
        .replace("max_ratio = 3 }", "max_ratio = 3, min_baseline = 5.0 }")
        .replace("max_ratio = 3.0 }", "max_ratio = 3.0, min_baseline = 5.0 }");
    std::fs::write(p.join("pixi.toml"), toml).unwrap();
    let rec = rollout(&w.fleet, &opts(p, false)).await.unwrap();
    assert_eq!(rec.verdict, "green", "{:?}", rec.reason);
    let said = rec
        .steps
        .iter()
        .find(|s| s.kind == "health.relative")
        .map(|s| s.what.clone())
        .unwrap_or_default();
    assert!(
        said.contains("no baseline: the relative bound was not applied"),
        "{said}"
    );
}
