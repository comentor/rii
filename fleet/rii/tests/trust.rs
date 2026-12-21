//! Signatures and identity: a drone obeys only what the operator's key signed for it, a hub is not trusted with
//! the content of a record, an archive is the one whose whole hash was signed, and a report is believed only
//! from the key enrolled for the device. Real agents on localhost; the hub's files are written by hand where a
//! hostile hub would write them.

use rii::{Device, Fleet};
use rii_agent::{find_pixi, serve, AgentCfg, HubRef};
use rii_proto::model::{testing, Bundle};
use rii_proto::trust::{self, KeyPair, Signed};
use rii_proto::{pack, sha256_hex, Desired, Kind, Report};
use std::path::{Path, PathBuf};
use tempfile::TempDir;

mod common;

const PAYLOAD: &str = r#"#!/bin/sh
while true; do
  printf '{"release":"%s","model":null,"sortie":1,"at":0,"versions":{"brain":"test"},"numbers":{"min_landing_charge":0.25}}' "$RII_RELEASE" > "$RII_WORK/health.json.tmp"
  mv "$RII_WORK/health.json.tmp" "$RII_WORK/health.json"
  sleep 0.2
done
"#;

fn project(dir: &Path, name: &str) -> PathBuf {
    let p = dir.join(name);
    std::fs::create_dir_all(&p).unwrap();
    std::fs::write(p.join("pixi.toml"), "[tool.rii]\nentrypoint = [\"sh\", \"run.sh\"]\nstop-timeout-seconds = 2\nrequire = [\"min_landing_charge\"]\n[tool.rii.files]\ninclude = [\"run.sh\", \"tag.txt\"]\n[tool.rii.health]\nmin_landing_charge = { min = 0.18 }\n").unwrap();
    std::fs::write(p.join("run.sh"), PAYLOAD).unwrap();
    std::fs::write(p.join("tag.txt"), name).unwrap();
    p
}

fn now() -> f64 {
    std::time::SystemTime::now()
        .duration_since(std::time::UNIX_EPOCH)
        .unwrap()
        .as_secs_f64()
}

struct World {
    tmp: TempDir,
    fleet: Fleet,
    hub: Device,
    hub_root: PathBuf,
    drone: Device,
    drone_root: PathBuf,
    good: (Vec<u8>, String),
    next: (Vec<u8>, String),
    _slot: tokio::sync::SemaphorePermit<'static>,
}

async fn serve_agent(cfg: AgentCfg) -> String {
    let l = tokio::net::TcpListener::bind("127.0.0.1:0").await.unwrap();
    let url = format!("https://{}", l.local_addr().unwrap());
    tokio::spawn(async move { serve(l, cfg).await.unwrap() });
    url
}

/// One hub, one drone `d1` that flies `good` already, and `next` held by the hub (not started anywhere).
async fn world() -> World {
    let slot = common::a_slot_for_one_world().await;
    let tmp = TempDir::new().unwrap();
    let hub_root = tmp.path().join("hub");
    let drone_root = tmp.path().join("d1");
    let cfg = |name: &str, kind: Kind, root: &Path, hubs: Vec<HubRef>, index| AgentCfg {
        name: name.into(),
        kind,
        root: root.to_path_buf(),
        tls: rii_tls::testing::tls(name),
        index,
        keep: 3,
        pixi: find_pixi(None),
        hubs,
        reconcile_ms: if kind == Kind::Hub { 0 } else { 100 },
        operator_keys: common::operator_keys(),
        fleet: common::FLEET.into(),
        enrolled: common::enrolment_of(root),
    };
    let hub_url = serve_agent(cfg("hub", Kind::Hub, &hub_root, vec![], 0)).await;
    let drone_url = serve_agent(cfg(
        "d1",
        Kind::Drone,
        &drone_root,
        vec![HubRef {
            name: "hub".into(),
            url: hub_url.clone(),
        }],
        1,
    ))
    .await;
    let hub = Device {
        name: "hub".into(),
        url: hub_url,
        kind: Kind::Hub,
        index: 0,
        pubkey: common::enrol("hub", &hub_root),
    };
    let drone = Device {
        name: "d1".into(),
        url: drone_url,
        kind: Kind::Drone,
        index: 1,
        pubkey: common::enrol("d1", &drone_root),
    };
    let fleet = common::fleet(tmp.path().to_path_buf(), vec![hub.clone(), drone.clone()]);
    let good = pack(&project(tmp.path(), "good")).unwrap();
    let next = pack(&project(tmp.path(), "next")).unwrap();
    fleet.pin(&good.1, &sha256_hex(&good.0)).unwrap();
    fleet.pin(&next.1, &sha256_hex(&next.0)).unwrap();
    fleet
        .send_release(&drone, &good.0, &good.1, true)
        .await
        .unwrap();
    fleet
        .send_release(&hub, &next.0, &next.1, false)
        .await
        .unwrap();
    World {
        tmp,
        fleet,
        hub,
        hub_root,
        drone,
        drone_root,
        good,
        next,
        _slot: slot,
    }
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

fn on_disk(w: &World) -> Option<String> {
    serde_json::from_str::<Vec<String>>(
        &std::fs::read_to_string(w.drone_root.join("history.json")).ok()?,
    )
    .ok()?
    .last()
    .cloned()
}

/// A record for `d1` as the operator would write it.
fn record(_w: &World, generation: u64, to: &(Vec<u8>, String), ttl: f64) -> Desired {
    Desired {
        proto: rii_proto::RECORD_PROTO,
        device: "d1".into(),
        fleet: common::FLEET.into(),
        release: Some(to.1.clone()),
        release_sha256: Some(sha256_hex(&to.0)),
        generation,
        set_at: now(),
        expires_at: now() + ttl,
        ..Default::default()
    }
}

/// What a hub that was told anything would keep: the file, as the hub's own store writes it.
fn store(w: &World, env: &Signed) {
    let dir = w.hub_root.join("desired");
    std::fs::create_dir_all(&dir).unwrap();
    std::fs::write(
        dir.join("d1.json"),
        serde_json::to_string_pretty(env).unwrap(),
    )
    .unwrap();
}

async fn reason(w: &World) -> String {
    w.fleet
        .report_of("d1")
        .await
        .and_then(|r| r.reason)
        .unwrap_or_default()
}

/// The drone has read the record and said no; and a moment later it still flies what it flew.
async fn refused_with(w: &World, word: &str) {
    until(&format!("the drone to say {word}"), || async {
        reason(w).await.contains(word)
    })
    .await;
    tokio::time::sleep(std::time::Duration::from_millis(600)).await;
    assert_eq!(
        on_disk(w).as_deref(),
        Some(w.good.1.as_str()),
        "the drone flies what it flew: {}",
        reason(w).await
    );
}

#[tokio::test(flavor = "multi_thread")]
async fn an_order_signed_by_the_operator_is_carried_out() {
    let w = world().await;
    let env = trust::sign_desired(&record(&w, 5, &w.next, 600.0), &common::operator());
    store(&w, &env);
    until("the drone to fly next", || async {
        on_disk(&w).as_deref() == Some(w.next.1.as_str())
    })
    .await;
    let want = sha256_hex(&w.next.0);
    until("the report to name the whole hash of next", || async {
        w.fleet
            .report_of("d1")
            .await
            .is_some_and(|r| r.release_sha256.as_deref() == Some(want.as_str()))
    })
    .await;
}

#[tokio::test(flavor = "multi_thread")]
async fn an_unsigned_order_is_not_carried_out() {
    let w = world().await;
    let mut env = trust::sign_desired(&record(&w, 5, &w.next, 600.0), &common::operator());
    env.sig = "00".repeat(64);
    store(&w, &env);
    refused_with(&w, "REFUSES").await;
    // The hub itself does not take it either.
    let put = common::http()
        .put(format!("{}/desired/d1", w.hub.url))
        .json(&env)
        .send()
        .await
        .unwrap();
    assert_eq!(put.status(), 403);
    // A bare record with no envelope is not a record.
    let bare = common::http()
        .put(format!("{}/desired/d1", w.hub.url))
        .json(&record(&w, 6, &w.next, 600.0))
        .send()
        .await
        .unwrap();
    assert!(bare.status().is_client_error(), "{}", bare.status());
}

#[tokio::test(flavor = "multi_thread")]
async fn an_order_signed_by_a_stranger_is_not_carried_out() {
    let w = world().await;
    let stranger = KeyPair::generate();
    store(
        &w,
        &trust::sign_desired(&record(&w, 5, &w.next, 600.0), &stranger),
    );
    refused_with(&w, "REFUSES").await;
    let put = common::http()
        .put(format!("{}/desired/d1", w.hub.url))
        .json(&trust::sign_desired(
            &record(&w, 6, &w.next, 600.0),
            &stranger,
        ))
        .send()
        .await
        .unwrap();
    assert_eq!(put.status(), 403, "a hub that the operator's certificate lets in still does not store what the operator did not sign");
}

#[tokio::test(flavor = "multi_thread")]
async fn an_order_for_another_device_is_not_carried_out() {
    let w = world().await;
    let mut d = record(&w, 5, &w.next, 600.0);
    d.device = "d2".into();
    store(&w, &trust::sign_desired(&d, &common::operator()));
    refused_with(&w, "REFUSES").await;
    // Nor one of another fleet.
    let mut d = record(&w, 6, &w.next, 600.0);
    d.fleet = "other-fleet".into();
    store(&w, &trust::sign_desired(&d, &common::operator()));
    until("the other fleet's record to be refused", || async {
        reason(&w).await.contains("fleet")
    })
    .await;
    assert_eq!(on_disk(&w).as_deref(), Some(w.good.1.as_str()));
}

#[tokio::test(flavor = "multi_thread")]
async fn an_order_that_has_expired_is_not_carried_out() {
    let w = world().await;
    store(
        &w,
        &trust::sign_desired(&record(&w, 5, &w.next, -30.0), &common::operator()),
    );
    refused_with(&w, "expired").await;
}

#[tokio::test(flavor = "multi_thread")]
async fn an_older_order_that_is_replayed_is_not_carried_out() {
    let w = world().await;
    let key = common::operator();
    store(
        &w,
        &trust::sign_desired(&record(&w, 5, &w.next, 600.0), &key),
    );
    until("the drone to fly next", || async {
        on_disk(&w).as_deref() == Some(w.next.1.as_str())
    })
    .await;
    // The operator signed this once, for `good`, and it is still within its time: a hub that kept it plays it again.
    store(
        &w,
        &trust::sign_desired(&record(&w, 3, &w.good, 600.0), &key),
    );
    tokio::time::sleep(std::time::Duration::from_millis(1500)).await;
    assert_eq!(
        on_disk(&w).as_deref(),
        Some(w.next.1.as_str()),
        "generation 3 is older than the 5 it has carried out"
    );
    let r = w.fleet.report_of("d1").await.unwrap();
    assert_eq!(r.seen_generation, 5);
}

#[tokio::test(flavor = "multi_thread")]
async fn a_hub_that_rewrites_a_stored_record_is_not_obeyed() {
    let w = world().await;
    let env = trust::sign_desired(&record(&w, 5, &w.next, 600.0), &common::operator());
    // The same signature over another text: the hub points the drone at what it likes.
    let mut d: Desired = serde_json::from_str(&env.payload).unwrap();
    d.release = Some(w.good.1.clone());
    d.release_sha256 = Some(sha256_hex(&w.good.0));
    d.rollout = 99;
    let forged = Signed {
        payload: serde_json::to_string(&d).unwrap(),
        ..env.clone()
    };
    store(&w, &forged);
    refused_with(&w, "REFUSES").await;
    // Also the CLI does not read it as the operator's.
    let (seen, _) = w.fleet.desired_of("d1").await;
    assert!(seen.is_none(), "{seen:?}");
}

#[tokio::test(flavor = "multi_thread")]
async fn an_archive_that_is_not_the_one_whose_hash_was_signed_is_not_installed() {
    let w = world().await;
    // The hub keeps another archive under the name of `next`.
    let evil = pack(&project(w.tmp.path(), "evil")).unwrap();
    std::fs::write(w.hub_root.join("cache/releases").join(&w.next.1), &evil.0).unwrap();
    store(
        &w,
        &trust::sign_desired(&record(&w, 5, &w.next, 600.0), &common::operator()),
    );
    until("the drone to say it did not get next", || async {
        w.fleet
            .report_of("d1")
            .await
            .is_some_and(|r| r.seen_generation == 5)
    })
    .await;
    tokio::time::sleep(std::time::Duration::from_millis(800)).await;
    assert_eq!(on_disk(&w).as_deref(), Some(w.good.1.as_str()));
    assert!(
        !w.drone_root.join("releases").join(&w.next.1).exists(),
        "nothing of it was unpacked"
    );
    assert!(!w.drone_root.join("releases").join(&evil.1).exists());
}

#[tokio::test(flavor = "multi_thread")]
async fn two_archives_with_the_same_short_id_are_never_taken_for_one() {
    let w = world().await;
    // The CLI: an id is pinned to one whole hash.
    let id = "0123456789abcdef";
    let (a, b) = (
        format!("{id}{}", "a".repeat(48)),
        format!("{id}{}", "b".repeat(48)),
    );
    w.fleet.pin(id, &a).unwrap();
    w.fleet.pin(id, &a).unwrap();
    let e = w.fleet.pin(id, &b).unwrap_err().to_string();
    assert!(e.contains("two different archives"), "{e}");
    // The drone: `good` is on its disk with the hash of what it was made from. A record that names its id with another
    // whole hash (the same first 16 characters) is not the release it flies.
    let mut d = record(&w, 5, &w.good, 600.0);
    d.release_sha256 = Some(format!("{}{}", w.good.1, "f".repeat(48)));
    store(&w, &trust::sign_desired(&d, &common::operator()));
    refused_with(&w, "another archive").await;
}

#[tokio::test(flavor = "multi_thread")]
async fn a_command_with_only_the_certificate_is_not_carried_out_and_a_signed_one_only_once() {
    let w = world().await;
    let http = common::http();
    let url = format!("{}/stop", w.drone.url);
    // The operator's certificate alone (no signature on the command).
    let bare = http.post(&url).send().await.unwrap();
    assert_eq!(bare.status(), 403);
    // Signed by a stranger.
    let c = trust::Command::new(common::FLEET, "d1", "POST", "/stop", &[], b"", now());
    let stranger = http
        .post(&url)
        .header(trust::COMMAND_HEADER, c.sign_header(&KeyPair::generate()))
        .send()
        .await
        .unwrap();
    assert_eq!(stranger.status(), 403);
    // Signed for another device.
    let c = trust::Command::new(common::FLEET, "d2", "POST", "/stop", &[], b"", now());
    let other = http
        .post(&url)
        .header(trust::COMMAND_HEADER, c.sign_header(&common::operator()))
        .send()
        .await
        .unwrap();
    assert_eq!(other.status(), 403);
    assert!(
        w.fleet.state(&w.drone).await.unwrap().running,
        "none of these stopped it"
    );
    // The operator's own, once.
    let c = trust::Command::new(common::FLEET, "d1", "POST", "/stop", &[], b"", now());
    let header = c.sign_header(&common::operator());
    let first = http
        .post(&url)
        .header(trust::COMMAND_HEADER, &header)
        .send()
        .await
        .unwrap();
    assert!(first.status().is_success(), "{}", first.status());
    let again = http
        .post(&url)
        .header(trust::COMMAND_HEADER, &header)
        .send()
        .await
        .unwrap();
    assert_eq!(
        again.status(),
        403,
        "a command that was heard is not obeyed a second time"
    );
}

#[tokio::test(flavor = "multi_thread")]
async fn a_report_signed_by_the_wrong_device_is_not_believed() {
    let w = world().await;
    // d2 is a device of the fleet with its own key; d1's name is not its to speak for.
    let k2 = KeyPair::generate();
    common::enrolment_of(&w.drone_root).enrol("d2", &k2.public_hex());
    let report = Report {
        device: "d1".into(),
        at: now(),
        generation: 77,
        seen_generation: 77,
        ..Default::default()
    };
    let by_d2 = trust::sign_report(&report, &k2);
    let put = common::http()
        .put(format!("{}/reports/d1", w.hub.url))
        .json(&by_d2)
        .send()
        .await
        .unwrap();
    assert_eq!(
        put.status(),
        403,
        "a hub keeps no report of d1 that d1's key did not sign"
    );
    // A hub that was handed it some other way (or is hostile) serves it: the CLI does not read it.
    let dir = w.hub_root.join("reports");
    std::fs::create_dir_all(&dir).unwrap();
    std::fs::write(
        dir.join("d9.json"),
        serde_json::to_string(&trust::sign_report(
            &Report {
                device: "d9".into(),
                at: now(),
                ..Default::default()
            },
            &KeyPair::generate(),
        ))
        .unwrap(),
    )
    .unwrap();
    let mut fleet2 = common::fleet(
        w.tmp.path().to_path_buf(),
        vec![
            w.hub.clone(),
            Device {
                name: "d9".into(),
                url: "https://127.0.0.1:1".into(),
                kind: Kind::Drone,
                index: 9,
                pubkey: Some(k2.public_hex()),
            },
        ],
    );
    assert!(
        fleet2.report_of("d9").await.is_none(),
        "signed by a key that is not d9's"
    );
    fleet2 = common::fleet(
        w.tmp.path().to_path_buf(),
        vec![
            w.hub.clone(),
            Device {
                name: "d9".into(),
                url: "https://127.0.0.1:1".into(),
                kind: Kind::Drone,
                index: 9,
                pubkey: None,
            },
        ],
    );
    assert!(
        fleet2.report_of("d9").await.is_none(),
        "a device that is not enrolled has no report that is believed"
    );
    // The drone's own report, signed with its own key, is.
    until("the drone's own report to be believed", || async {
        w.fleet.report_of("d1").await.is_some()
    })
    .await;
}

#[tokio::test(flavor = "multi_thread")]
async fn a_device_makes_its_own_key_once_and_says_whose_it_is() {
    let w = world().await;
    let id = w.fleet.identity(&w.drone).await.unwrap();
    assert_eq!(Some(id.clone()), w.drone.pubkey);
    let again = rii_agent::ensure_identity(&w.drone_root).unwrap();
    assert_eq!(again, id, "the key is read back, not made again");
    use std::os::unix::fs::PermissionsExt;
    let mode = std::fs::metadata(w.drone_root.join(rii_agent::DEVICE_KEY))
        .unwrap()
        .permissions()
        .mode()
        & 0o777;
    assert_eq!(mode, 0o600);
}

// ---- the model: the record signs the manifest's hash, the manifest names the network's hash (docs/security.md, "A model") ----

/// A record that makes `model` current on `d1`, with the release it flies already.
fn model_record(w: &World, generation: u64, id: &str, manifest_sha: &str) -> Desired {
    Desired {
        model: Some(id.into()),
        model_sha256: Some(manifest_sha.into()),
        ..record(w, generation, &w.good, 600.0)
    }
}

/// The hub keeps a model's artifacts as a hub does: each under its id in `cache/models`.
fn hub_keeps(w: &World, b: &Bundle) {
    let dir = w.hub_root.join("cache/models");
    std::fs::create_dir_all(&dir).unwrap();
    for (id, bytes) in b.artifacts() {
        std::fs::write(dir.join(id), bytes).unwrap();
    }
}

/// The drone has read the record of `generation` and, a moment later, still has no model and no folder of one.
async fn no_model_was_made_current(w: &World, generation: u64) {
    until("the drone to have handled the record", || async {
        w.fleet
            .report_of("d1")
            .await
            .is_some_and(|r| r.seen_generation == generation)
    })
    .await;
    tokio::time::sleep(std::time::Duration::from_millis(800)).await;
    assert!(
        !w.drone_root.join("model-history.json").exists(),
        "a model was made current: {}",
        reason(w).await
    );
    let folders: Vec<_> = std::fs::read_dir(w.drone_root.join("models"))
        .map(|d| d.flatten().map(|e| e.file_name()).collect())
        .unwrap_or_default();
    assert!(
        folders.is_empty(),
        "something of the model was placed: {folders:?}"
    );
    assert_eq!(
        on_disk(w).as_deref(),
        Some(w.good.1.as_str()),
        "the code was not touched either"
    );
}

/// The first health report of the release the drone flies: the drone knows what its perception runs only from it.
async fn drone_has_reported(w: &World) {
    until("the drone's first health report", || async {
        w.fleet
            .report_of("d1")
            .await
            .is_some_and(|r| r.health.is_some())
    })
    .await;
}

#[tokio::test(flavor = "multi_thread")]
async fn a_model_whose_record_the_operator_signed_is_installed_beside_nothing_else_and_made_current(
) {
    let w = world().await;
    drone_has_reported(&w).await;
    let b = testing::bundle("boat-good", 1);
    hub_keeps(&w, &b);
    store(
        &w,
        &trust::sign_desired(
            &model_record(&w, 5, &b.id(), &sha256_hex(&b.manifest_bytes)),
            &common::operator(),
        ),
    );
    until("the drone to run the model", || async {
        std::fs::read_to_string(w.drone_root.join("model-history.json"))
            .is_ok_and(|t| t.contains(&b.id()))
    })
    .await;
    let dir = w.drone_root.join("models").join(format!("{}.d", b.id()));
    assert_eq!(
        std::fs::read(dir.join("model.toml")).unwrap(),
        b.manifest_bytes
    );
    assert_eq!(
        std::fs::read(dir.join("boat-good.onnx")).unwrap(),
        b.files[0].1
    );
}

#[tokio::test(flavor = "multi_thread")]
async fn a_model_record_that_is_unsigned_or_signed_by_a_stranger_is_not_carried_out() {
    let w = world().await;
    drone_has_reported(&w).await;
    let b = testing::bundle("boat-good", 1);
    hub_keeps(&w, &b);
    let rec = model_record(&w, 5, &b.id(), &sha256_hex(&b.manifest_bytes));
    let mut unsigned = trust::sign_desired(&rec, &common::operator());
    unsigned.sig = "00".repeat(64);
    store(&w, &unsigned);
    refused_with(&w, "REFUSES").await;
    no_model_was_made_current(&w, 0).await;
    store(&w, &trust::sign_desired(&rec, &KeyPair::generate()));
    refused_with(&w, "REFUSES").await;
    no_model_was_made_current(&w, 0).await;
}

#[tokio::test(flavor = "multi_thread")]
async fn a_swapped_network_under_the_right_manifest_is_not_installed() {
    let w = world().await;
    drone_has_reported(&w).await;
    let b = testing::bundle("boat-good", 1);
    hub_keeps(&w, &b);
    // The hub keeps another network under the name and id of the one the manifest names (the manifest itself is untouched).
    let evil = testing::tiny_onnx(17, 99);
    std::fs::write(
        w.hub_root.join("cache/models").join(b.files[0].0.id()),
        &evil,
    )
    .unwrap();
    store(
        &w,
        &trust::sign_desired(
            &model_record(&w, 5, &b.id(), &sha256_hex(&b.manifest_bytes)),
            &common::operator(),
        ),
    );
    no_model_was_made_current(&w, 5).await;
}

#[tokio::test(flavor = "multi_thread")]
async fn an_edited_manifest_is_not_installed() {
    let w = world().await;
    drone_has_reported(&w).await;
    let b = testing::bundle("boat-good", 1);
    hub_keeps(&w, &b);
    // The hub keeps a manifest with one number changed (a threshold that lets everything through) under the id that was signed.
    let edited = String::from_utf8(b.manifest_bytes.clone())
        .unwrap()
        .replace("threshold = 0.5", "threshold = 0.01");
    assert_ne!(edited.as_bytes(), b.manifest_bytes.as_slice());
    std::fs::write(w.hub_root.join("cache/models").join(b.id()), edited).unwrap();
    store(
        &w,
        &trust::sign_desired(
            &model_record(&w, 5, &b.id(), &sha256_hex(&b.manifest_bytes)),
            &common::operator(),
        ),
    );
    no_model_was_made_current(&w, 5).await;
}

/// A manifest whose hash is the signed one, but that is kept under the id of another model: the hash matches, the model is not the one named.
#[tokio::test(flavor = "multi_thread")]
async fn a_manifest_whose_hash_matches_but_whose_model_is_another_one_is_not_installed() {
    let w = world().await;
    drone_has_reported(&w).await;
    let b = testing::bundle("boat-evil", 2);
    hub_keeps(&w, &b);
    // The signed record names the id `<hash of b>-boat-good.toml`: the right hash, the name of another model.
    let id = format!("{}-boat-good.toml", &sha256_hex(&b.manifest_bytes)[..16]);
    std::fs::write(w.hub_root.join("cache/models").join(&id), &b.manifest_bytes).unwrap();
    store(
        &w,
        &trust::sign_desired(
            &model_record(&w, 5, &id, &sha256_hex(&b.manifest_bytes)),
            &common::operator(),
        ),
    );
    no_model_was_made_current(&w, 5).await;
}
