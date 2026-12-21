//! Parameters and commands through real agents (docs/params.md): the CLI's `set` and `cmd`, the hub's store, the drone's agent
//! and its checks. The payload is a shell script that plays the brain's part of the file protocol (it copies the record the agent
//! kept to `params-applied.json` and acks a command); the brain itself is tested in `brain/tests/params.rs`.

use rii::{Device, Fleet};
use rii_agent::{find_pixi, serve, AgentCfg, HubRef};
use rii_proto::params::{sign_params, ParamRecord, ParamsView};
use rii_proto::trust::{self, KeyPair, Signed};
use rii_proto::{pack, sha256_hex, Kind};
use std::path::{Path, PathBuf};
use tempfile::TempDir;

mod common;

/// A payload that flies (`docked` 0), keeps a health file, applies the record it is given and acks the command it is given.
const PAYLOAD: &str = r#"#!/bin/sh
echo 0 > "$RII_WORK/docked"
while true; do
  printf '{"release":"%s","model":null,"sortie":1,"at":0,"numbers":{"min_landing_charge":0.25}}' "$RII_RELEASE" > "$RII_WORK/health.json.tmp"
  mv "$RII_WORK/health.json.tmp" "$RII_WORK/health.json"
  if [ -f "$RII_WORK/params.json" ]; then
    cp "$RII_WORK/params.json" "$RII_WORK/pa.tmp"; mv "$RII_WORK/pa.tmp" "$RII_WORK/params-applied.json"
  fi
  if [ -f "$RII_WORK/command.json" ]; then
    id=$(sed -n 's/.*"id": "\(.*\)",.*/\1/p' "$RII_WORK/command.json")
    name=$(sed -n 's/.*"name": "\(.*\)",.*/\1/p' "$RII_WORK/command.json")
    printf '{"id":"%s","name":"%s","state":"done","at":0}' "$id" "$name" > "$RII_WORK/ack.tmp"; mv "$RII_WORK/ack.tmp" "$RII_WORK/command-ack.json"
  fi
  sleep 0.2
done
"#;

const ENVELOPE: &str = "[envelope]\nagl = [50, 90]\nspeed = [6, 12]\ncharge_to = [0.5, 1.0]\n";

fn project(dir: &Path, name: &str, brain_toml: &str) -> PathBuf {
    let p = dir.join(name);
    std::fs::create_dir_all(&p).unwrap();
    std::fs::write(p.join("pixi.toml"), "[tool.rii]\nentrypoint = [\"sh\", \"run.sh\"]\nstop-timeout-seconds = 2\nrequire = [\"min_landing_charge\"]\n[tool.rii.files]\ninclude = [\"run.sh\", \"brain.toml\"]\n[tool.rii.health]\nmin_landing_charge = { min = 0.18 }\n").unwrap();
    std::fs::write(p.join("run.sh"), PAYLOAD).unwrap();
    std::fs::write(p.join("brain.toml"), brain_toml).unwrap();
    p
}

fn now() -> f64 {
    std::time::SystemTime::now()
        .duration_since(std::time::UNIX_EPOCH)
        .unwrap()
        .as_secs_f64()
}

struct World {
    _tmp: TempDir,
    fleet: Fleet,
    hub: Device,
    hub_root: PathBuf,
    drone: Device,
    drone_root: PathBuf,
    http: reqwest::Client,
    _slot: tokio::sync::SemaphorePermit<'static>,
}

async fn serve_agent(cfg: AgentCfg) -> String {
    let l = tokio::net::TcpListener::bind("127.0.0.1:0").await.unwrap();
    let url = format!("https://{}", l.local_addr().unwrap());
    tokio::spawn(async move { serve(l, cfg).await.unwrap() });
    url
}

/// One hub and one drone `d1` that flies a release whose `brain.toml` is `brain_toml`.
async fn world(brain_toml: &str) -> World {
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
    let rel = pack(&project(tmp.path(), "rel", brain_toml)).unwrap();
    fleet.pin(&rel.1, &sha256_hex(&rel.0)).unwrap();
    fleet
        .send_release(&drone, &rel.0, &rel.1, true)
        .await
        .unwrap();
    // The payload is up when it says it flies.
    for _ in 0..100 {
        if std::fs::read_to_string(drone_root.join("work/docked")).is_ok_and(|t| t.trim() == "0") {
            break;
        }
        tokio::time::sleep(std::time::Duration::from_millis(100)).await;
    }
    World {
        _tmp: tmp,
        fleet,
        hub,
        hub_root,
        drone,
        drone_root,
        http: common::http(),
        _slot: slot,
    }
}

fn record(generation: u64, values: &[(&str, f64)]) -> ParamRecord {
    ParamRecord {
        proto: 1,
        device: "d1".into(),
        fleet: common::FLEET.into(),
        generation,
        set_at: now(),
        expires_at: now() + 600.0,
        values: values.iter().map(|(k, v)| (k.to_string(), *v)).collect(),
        by: "test".into(),
        note: String::new(),
    }
}

/// `POST /params` straight to the drone, signed as the operator signs a command. Returns (status, text).
async fn post_direct(w: &World, env: &Signed) -> (u16, String) {
    let body = serde_json::to_vec(env).unwrap();
    let c = trust::Command::new(common::FLEET, "d1", "POST", "/params", &[], &body, now());
    let r = w
        .http
        .post(format!("{}/params", w.drone.url))
        .header(trust::COMMAND_HEADER, c.sign_header(&common::operator()))
        .header("content-type", "application/json")
        .body(body)
        .send()
        .await
        .unwrap();
    (r.status().as_u16(), r.text().await.unwrap_or_default())
}

async fn view(w: &World) -> ParamsView {
    w.fleet.params_view(&w.drone).await.unwrap()
}

async fn events(w: &World) -> String {
    w.http
        .get(format!("{}/events?follow=false&tail=200", w.drone.url))
        .send()
        .await
        .unwrap()
        .text()
        .await
        .unwrap()
}

fn words(w: &[&str]) -> Vec<String> {
    w.iter().map(|s| s.to_string()).collect()
}

#[tokio::test]
async fn a_value_inside_the_envelope_is_stored_on_the_hub_flown_and_logged_with_old_and_new() {
    let w = world(ENVELOPE).await;
    let out = w
        .fleet
        .set_params("d1", &words(&["agl=75"]), 15.0)
        .await
        .unwrap();
    assert!(out[0].applied, "{:?}", out[0]);
    assert_eq!(out[0].generation, 1);
    let v = view(&w).await;
    assert_eq!(v.applied.unwrap().values["agl"], 75.0);
    assert_eq!(v.accepted_generation, 1);
    assert_eq!(v.envelope.allowed("agl"), Some((50.0, 90.0)));
    // The hub keeps the signed record, as the operator wrote it.
    let kept: Signed =
        serde_json::from_str(&std::fs::read_to_string(w.hub_root.join("params/d1.json")).unwrap())
            .unwrap();
    assert_eq!(
        rii_proto::params::open_params(&kept, &common::operator_keys(), "d1", common::FLEET)
            .unwrap()
            .values["agl"],
        75.0
    );
    let log = events(&w).await;
    assert!(
        log.contains("param.set") && log.contains("agl 60→75")
            || log.contains("agl 60\\u219275")
            || log.contains("\"old\":60.0"),
        "{log}"
    );
    // The next one goes one generation higher.
    let out = w
        .fleet
        .set_params("d1", &words(&["speed=8"]), 15.0)
        .await
        .unwrap();
    assert_eq!(out[0].generation, 2);
    assert_eq!(
        view(&w).await.applied.unwrap().values["agl"],
        75.0,
        "the earlier override stays"
    );
}

#[tokio::test]
async fn a_value_outside_the_envelope_is_refused_by_the_cli_and_writes_nothing() {
    let w = world(ENVELOPE).await;
    let e = w
        .fleet
        .set_params("d1", &words(&["agl=75", "speed=14"]), 5.0)
        .await
        .unwrap_err()
        .to_string();
    assert!(e.contains("speed") && e.contains("config rollout"), "{e}");
    assert!(
        !w.hub_root.join("params/d1.json").exists(),
        "one refused value refuses all: nothing is stored"
    );
    assert!(view(&w).await.applied.is_none());
    let e = w
        .fleet
        .set_params("d1", &words(&["agl=110"]), 5.0)
        .await
        .unwrap_err()
        .to_string();
    assert!(
        e.contains("envelope") && e.contains("config rollout"),
        "{e}"
    );
    let e = w
        .fleet
        .set_params("d1", &words(&["reserve=0.3"]), 5.0)
        .await
        .unwrap_err()
        .to_string();
    assert!(
        e.contains("declares no envelope"),
        "a parameter the release has no range for is refused live: {e}"
    );
}

#[tokio::test]
async fn the_agent_refuses_a_value_outside_the_envelope_sent_straight_to_it() {
    let w = world(ENVELOPE).await;
    let env = sign_params(&record(1, &[("agl", 110.0)]), &common::operator());
    let (code, text) = post_direct(&w, &env).await;
    assert_eq!(code, 422, "{text}");
    assert!(text.contains("envelope"), "{text}");
    let v = view(&w).await;
    assert_eq!((v.accepted_generation, v.refused.len()), (0, 1));
    assert!(v.refused[0].1.contains("envelope"));
    assert!(events(&w).await.contains("param.refused"));
}

#[tokio::test]
async fn a_value_above_the_ceiling_is_refused_even_when_a_crafted_envelope_allows_it() {
    let w = world("[envelope]\nagl = [50, 200]\nceiling = [30, 200]\n").await;
    let e = w
        .fleet
        .set_params("d1", &words(&["agl=140"]), 5.0)
        .await
        .unwrap_err()
        .to_string();
    assert!(e.contains("hard limits"), "{e}");
    let (code, text) = post_direct(
        &w,
        &sign_params(&record(1, &[("agl", 140.0)]), &common::operator()),
    )
    .await;
    assert_eq!(code, 422, "{text}");
    assert!(text.contains("hard limits"), "{text}");
    assert!(view(&w).await.applied.is_none());
}

#[tokio::test]
async fn an_unsigned_a_strangers_and_an_older_record_are_refused() {
    let w = world(ENVELOPE).await;
    // A stranger's key.
    let (code, text) = post_direct(
        &w,
        &sign_params(&record(5, &[("agl", 70.0)]), &KeyPair::generate()),
    )
    .await;
    assert_eq!(code, 422, "{text}");
    // Not signed at all: a bare record where an envelope belongs.
    let (code, _) = {
        let body = serde_json::to_vec(&record(5, &[("agl", 70.0)])).unwrap();
        let c = trust::Command::new(common::FLEET, "d1", "POST", "/params", &[], &body, now());
        let r = w
            .http
            .post(format!("{}/params", w.drone.url))
            .header(trust::COMMAND_HEADER, c.sign_header(&common::operator()))
            .header("content-type", "application/json")
            .body(body)
            .send()
            .await
            .unwrap();
        (r.status().as_u16(), ())
    };
    assert!(code == 422 || code == 400, "{code}");
    // Signed for another purpose: a desired-state signature is no parameter record.
    let s = common::operator().sign(
        trust::PURPOSE_DESIRED,
        serde_json::to_string(&record(5, &[("agl", 70.0)])).unwrap(),
    );
    assert_eq!(post_direct(&w, &s).await.0, 422);
    // Signed for another drone.
    let mut other = record(5, &[("agl", 70.0)]);
    other.device = "d2".into();
    assert_eq!(
        post_direct(&w, &sign_params(&other, &common::operator()))
            .await
            .0,
        422
    );
    assert_eq!(
        view(&w).await.accepted_generation,
        0,
        "nothing of that was kept"
    );
    // A good one, then an older one and the same one again.
    assert_eq!(
        post_direct(
            &w,
            &sign_params(&record(7, &[("agl", 70.0)]), &common::operator())
        )
        .await
        .0,
        200
    );
    let (code, text) = post_direct(
        &w,
        &sign_params(&record(6, &[("agl", 80.0)]), &common::operator()),
    )
    .await;
    assert_eq!(code, 422, "{text}");
    assert!(text.contains("not above 7"), "{text}");
    assert_eq!(
        post_direct(
            &w,
            &sign_params(&record(7, &[("agl", 80.0)]), &common::operator())
        )
        .await
        .0,
        422
    );
    assert_eq!(view(&w).await.desired.unwrap().values["agl"], 70.0);
}

#[tokio::test]
async fn a_hub_stores_only_what_the_operator_signed_for_the_device() {
    let w = world(ENVELOPE).await;
    let put = |env: Signed| {
        let (http, url) = (w.http.clone(), format!("{}/params/d1", w.hub.url));
        async move {
            http.put(url)
                .json(&env)
                .send()
                .await
                .unwrap()
                .status()
                .as_u16()
        }
    };
    assert_eq!(
        put(sign_params(
            &record(1, &[("agl", 70.0)]),
            &KeyPair::generate()
        ))
        .await,
        403
    );
    assert_eq!(
        put(sign_params(
            &record(2, &[("agl", 70.0)]),
            &common::operator()
        ))
        .await,
        200
    );
    // An older record does not replace a newer one: the hub answers with the newer.
    let r = w
        .http
        .put(format!("{}/params/d1", w.hub.url))
        .json(&sign_params(
            &record(1, &[("agl", 55.0)]),
            &common::operator(),
        ))
        .send()
        .await
        .unwrap();
    let kept: Signed = r.json().await.unwrap();
    assert_eq!(rii_proto::params::peek_params(&kept).unwrap().generation, 2);
}

#[tokio::test]
async fn a_drone_takes_a_record_from_its_hub_while_it_flies() {
    let w = world(ENVELOPE).await;
    // Written by hand to the hub only (the operator could not reach the drone).
    let hub_put = w
        .http
        .put(format!("{}/params/d1", w.hub.url))
        .json(&sign_params(
            &record(3, &[("speed", 9.0)]),
            &common::operator(),
        ))
        .send()
        .await
        .unwrap();
    assert!(hub_put.status().is_success());
    for _ in 0..100 {
        if view(&w).await.applied.is_some_and(|a| a.generation == 3) {
            return;
        }
        tokio::time::sleep(std::time::Duration::from_millis(100)).await;
    }
    panic!(
        "the drone did not take the record from its hub: {:?}",
        view(&w).await
    );
}

#[tokio::test]
async fn a_value_for_the_pad_is_refused_in_the_air() {
    let w = world(ENVELOPE).await;
    let e = w
        .fleet
        .set_params("d1", &words(&["charge_to=0.8"]), 5.0)
        .await
        .unwrap_err()
        .to_string();
    assert!(e.contains("pad"), "{e}");
    std::fs::write(w.drone_root.join("work/docked"), "1").unwrap();
    // The payload writes docked only at its start: now the drone is on the pad.
    let out = w
        .fleet
        .set_params("d1", &words(&["charge_to=0.8"]), 15.0)
        .await
        .unwrap();
    assert!(out[0].applied);
}

#[tokio::test]
async fn commands_are_signed_acked_and_a_replayed_one_is_refused() {
    let w = world(ENVELOPE).await;
    for name in ["hold", "return", "land-here", "resume"] {
        let out = w.fleet.command_drones("d1", name, 15.0).await.unwrap();
        let a = out[0]
            .ack
            .clone()
            .unwrap_or_else(|| panic!("no ack for {name}"));
        assert_eq!(
            (a.id.as_str(), a.name.as_str(), a.state.as_str()),
            (out[0].id.as_str(), name, "done")
        );
    }
    assert!(w.fleet.command_drones("d1", "dance", 1.0).await.is_err());
    // The same signed request again (a replay of what was on the wire): refused, and the order is not carried out twice.
    let c = trust::Command::new(
        common::FLEET,
        "d1",
        "POST",
        "/cmd",
        &[("name", "hold"), ("id", "replay-1"), ("by", "t")],
        b"",
        now(),
    );
    let header = c.sign_header(&common::operator());
    let send = || {
        w.http
            .post(format!("{}/cmd?name=hold&id=replay-1&by=t", w.drone.url))
            .header(trust::COMMAND_HEADER, &header)
            .send()
    };
    assert_eq!(send().await.unwrap().status().as_u16(), 200);
    let again = send().await.unwrap();
    assert_eq!(again.status().as_u16(), 403);
    assert!(
        again.text().await.unwrap().contains("used"),
        "the refusal says it was used"
    );
    // A command that the operator did not sign is not taken.
    let r = w
        .http
        .post(format!("{}/cmd?name=hold&id=x1", w.drone.url))
        .send()
        .await
        .unwrap();
    assert_eq!(r.status().as_u16(), 403);
    // A name that is no command.
    let c = trust::Command::new(
        common::FLEET,
        "d1",
        "POST",
        "/cmd",
        &[("name", "explode"), ("id", "x2")],
        b"",
        now(),
    );
    let r = w
        .http
        .post(format!("{}/cmd?name=explode&id=x2", w.drone.url))
        .header(trust::COMMAND_HEADER, c.sign_header(&common::operator()))
        .send()
        .await
        .unwrap();
    assert_eq!(r.status().as_u16(), 400);
}

/// Only the operator's certificate may set or command: a UI or a device certificate gets 403 on the routes, even with a command
/// the operator signed (the rule in `may()` of the agent says so before the signature is looked at).
#[tokio::test]
async fn only_the_operators_certificate_may_set_or_command_and_the_ui_may_read() {
    let w = world(ENVELOPE).await;
    let env = sign_params(&record(1, &[("agl", 70.0)]), &common::operator());
    let body = serde_json::to_vec(&env).unwrap();
    for who in ["ui", "d1", "hub"] {
        let http = rii_tls::testing::tls(who)
            .http(std::time::Duration::from_secs(5))
            .unwrap();
        let c = trust::Command::new(common::FLEET, "d1", "POST", "/params", &[], &body, now());
        let r = http
            .post(format!("{}/params", w.drone.url))
            .header(trust::COMMAND_HEADER, c.sign_header(&common::operator()))
            .header("content-type", "application/json")
            .body(body.clone())
            .send()
            .await
            .unwrap();
        assert_eq!(r.status().as_u16(), 403, "{who} sets");
        let id = format!("by-{who}");
        let c = trust::Command::new(
            common::FLEET,
            "d1",
            "POST",
            "/cmd",
            &[("id", id.as_str()), ("name", "hold")],
            &[],
            now(),
        );
        let r = http
            .post(format!("{}/cmd?name=hold&id=by-{who}", w.drone.url))
            .header(trust::COMMAND_HEADER, c.sign_header(&common::operator()))
            .send()
            .await
            .unwrap();
        assert_eq!(r.status().as_u16(), 403, "{who} commands");
        let r = http
            .put(format!("{}/params/d1", w.hub.url))
            .json(&env)
            .send()
            .await
            .unwrap();
        assert_eq!(r.status().as_u16(), 403, "{who} stores a record");
    }
    assert!(view(&w).await.applied.is_none(), "nothing was applied");
    let ui = rii_tls::testing::tls("ui")
        .http(std::time::Duration::from_secs(5))
        .unwrap();
    let r = ui
        .get(format!("{}/params", w.drone.url))
        .send()
        .await
        .unwrap();
    assert_eq!(r.status().as_u16(), 200, "the UI reads the parameters");
}

/// The hub's copy and the operator's own POST can arrive in either order: the same record twice is taken once and refuses nothing,
/// while another record under the same generation is still refused.
#[tokio::test]
async fn the_same_record_twice_is_taken_once_and_another_under_the_same_generation_is_refused() {
    let w = world(ENVELOPE).await;
    let env = sign_params(&record(1, &[("agl", 70.0)]), &common::operator());
    assert_eq!(post_direct(&w, &env).await.0, 200);
    let again = post_direct(&w, &env).await;
    assert_eq!(again.0, 200, "{}", again.1);
    assert!(
        !events(&w).await.contains("param.refused"),
        "the repeat is no refusal"
    );
    let other = sign_params(&record(1, &[("agl", 80.0)]), &common::operator());
    let r = post_direct(&w, &other).await;
    assert_eq!(r.0, 422, "{}", r.1);
    assert!(r.1.contains("not above"), "{}", r.1);
}
