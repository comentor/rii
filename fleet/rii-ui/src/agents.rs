//! The fleet plane: every agent of fleet.toml, polled for its state and health once a second and
//! for what it is and runs (`/system`, without the package lists) every ten, and followed on its
//! two live streams — its events (`/events`, JSON) and its payload's output (`/logs`).

use crate::bus::{entry, now, Bus};
use anyhow::{Context, Result};
use futures_util::StreamExt;
use rii::{Device, Fleet};
use rii_proto::{check_health, Bound, FleetEvent};
use serde_json::json;
use std::collections::{BTreeMap, HashSet, VecDeque};
use std::path::Path;
use std::sync::Arc;
use std::time::Duration;

#[derive(serde::Deserialize)]
struct Registry {
    tls_dir_env: Option<String>,
    #[serde(default)]
    device: Vec<Device>,
}

/// The devices of fleet.toml and the name of the variable that holds the folder of the fleet's certificates.
pub fn read_registry(path: &Path) -> Result<(Vec<Device>, String)> {
    let text = std::fs::read_to_string(path)
        .with_context(|| format!("cannot read the fleet registry {}", path.display()))?;
    let r: Registry = toml::from_str(&text)
        .with_context(|| format!("{} is not a valid fleet registry", path.display()))?;
    Ok((r.device, r.tls_dir_env.unwrap_or_else(|| "RII_TLS".into())))
}

pub fn spawn(
    bus: Arc<Bus>,
    fleet: Arc<Fleet>,
    tls: rii_tls::Tls,
    bounds: BTreeMap<String, Bound>,
) -> Result<()> {
    // The two live streams never end by themselves: TCP keep-alive finds a dead peer, and `follow` gives up on a
    // stream that has been silent for `STREAM_IDLE` (the agent sends a keep-alive comment every 15 s).
    let http = tls
        .client_builder()
        .connect_timeout(Duration::from_secs(2))
        .tcp_keepalive(Duration::from_secs(15))
        .build()
        .context("cannot build the HTTPS client from this device's certificates")?;
    let bounds = Arc::new(bounds);
    for d in fleet.devices.clone() {
        tokio::spawn(poll(bus.clone(), fleet.clone(), d.clone(), bounds.clone()));
        tokio::spawn(system(bus.clone(), fleet.clone(), d.clone()));
        tokio::spawn(events(bus.clone(), http.clone(), d.clone()));
        tokio::spawn(payload_log(bus.clone(), http.clone(), d));
    }
    Ok(())
}

async fn poll(bus: Arc<Bus>, fleet: Arc<Fleet>, d: Device, bounds: Arc<BTreeMap<String, Bound>>) {
    let mut last_ok: Option<f64> = None;
    let mut was = "";
    loop {
        let (st, h) = tokio::join!(fleet.state(&d), fleet.health(&d));
        let t = now();
        let (presence, state, err) = match st {
            Ok(s) => {
                last_ok = Some(t);
                ("Online", Some(s), None)
            }
            Err(e) => {
                let fresh = last_ok.is_some_and(|l| t - l <= fleet.presence_window as f64);
                (
                    if fresh { "Stale" } else { "Offline" },
                    None,
                    Some(format!("{e:#}")),
                )
            }
        };
        let health = h.ok().flatten();
        let checks = health.as_ref().map(|h| check_health(&h.numbers, &bounds));
        if presence != was {
            let (level, text) = match presence {
                "Online" => ("info", format!("the agent answers at {}", d.url)),
                "Stale" => (
                    "warn",
                    "the agent is silent (seen within the presence window)".to_string(),
                ),
                _ => ("error", format!("the agent does not answer at {}", d.url)),
            };
            if !(was.is_empty() && presence == "Online") {
                bus.log(entry(
                    t,
                    &d.name,
                    level,
                    &format!("agent.{}", presence.to_lowercase()),
                    text,
                    "ui",
                ));
            }
            was = presence;
        }
        bus.fleet(
            &d.name,
            json!({
                "device": d.name, "kind": d.kind.to_string(), "index": d.index,
                "presence": presence, "seen": last_ok, "state": state, "health": health, "checks": checks, "error": err,
            }),
        );
        tokio::time::sleep(Duration::from_secs(1)).await;
    }
}

/// What the device is and runs, every ten seconds: the inspector's summary and the inventory table.
/// The package lists are fetched only when the inspector opens (`/api/system/{device}`).
async fn system(bus: Arc<Bus>, fleet: Arc<Fleet>, d: Device) {
    loop {
        let v = match fleet.system(&d, false).await {
            Ok(r) => json!({"device": d.name, "at": now(), "system": r, "error": null}),
            Err(e) => {
                json!({"device": d.name, "at": now(), "system": null, "error": format!("{e:#}")})
            }
        };
        bus.system(&d.name, v);
        tokio::time::sleep(Duration::from_secs(10)).await;
    }
}

/// How long a followed stream may stay silent (no data, no keep-alive) before it is taken for dead and opened again.
const STREAM_IDLE: Duration = Duration::from_secs(60);

/// Follows one SSE stream of an agent and hands every `data:` line over. Returns when it ends or goes silent.
async fn follow(http: &reqwest::Client, url: &str, on: impl FnMut(&str)) -> Result<()> {
    follow_idle(http, url, STREAM_IDLE, on).await
}

async fn follow_idle(
    http: &reqwest::Client,
    url: &str,
    idle: Duration,
    mut on: impl FnMut(&str),
) -> Result<()> {
    let r = http.get(url).send().await?.error_for_status()?;
    let mut stream = r.bytes_stream();
    let mut buf: Vec<u8> = Vec::new();
    while let Some(chunk) = tokio::time::timeout(idle, stream.next())
        .await
        .map_err(|_| anyhow::anyhow!("the stream was silent for {idle:?}"))?
    {
        buf.extend_from_slice(&chunk?);
        while let Some(i) = buf.iter().position(|b| *b == b'\n') {
            let line: Vec<u8> = buf.drain(..=i).collect();
            let line = String::from_utf8_lossy(&line);
            if let Some(data) = line.trim_end_matches(['\r', '\n']).strip_prefix("data:") {
                on(data.strip_prefix(' ').unwrap_or(data));
            }
        }
    }
    Ok(())
}

/// Seen events, so a reconnection (which asks for the tail again) shows none twice.
struct Seen {
    set: HashSet<(u64, String)>,
    order: VecDeque<(u64, String)>,
}

impl Seen {
    fn first_time(&mut self, t: f64, kind: &str) -> bool {
        let k = (t.to_bits(), kind.to_string());
        if !self.set.insert(k.clone()) {
            return false;
        }
        self.order.push_back(k);
        if self.order.len() > 2048 {
            if let Some(old) = self.order.pop_front() {
                self.set.remove(&old);
            }
        }
        true
    }
}

pub fn event_entry(e: &FleetEvent) -> serde_json::Value {
    let mut v = entry(e.t, &e.device, &e.level, &e.kind, e.text.clone(), "agent");
    v["data"] = e.data.clone();
    v
}

async fn events(bus: Arc<Bus>, http: reqwest::Client, d: Device) {
    let mut seen = Seen {
        set: HashSet::new(),
        order: VecDeque::new(),
    };
    let url = format!("{}/events?follow=true&tail=100", d.url);
    loop {
        let _ = follow(&http, &url, |line| {
            match serde_json::from_str::<FleetEvent>(line) {
                Ok(e) if seen.first_time(e.t, &e.kind) => bus.log(event_entry(&e)),
                Ok(_) => {}
                Err(_) => bus.log(entry(
                    now(),
                    &d.name,
                    "warn",
                    "agent.event",
                    format!("an event that is not of the contract: {line}"),
                    "ui",
                )),
            }
        })
        .await;
        tokio::time::sleep(Duration::from_secs(2)).await;
    }
}

/// The level of one line of a payload's output, by its words: the payload has no levels of its own.
pub fn guess_level(line: &str) -> &'static str {
    let l = line.to_lowercase();
    if ["traceback", "error", "panicked", "fatal"]
        .iter()
        .any(|w| l.contains(w))
    {
        "error"
    } else if ["cannot", "failed", "warning", "refused"]
        .iter()
        .any(|w| l.contains(w))
    {
        "warn"
    } else {
        "debug"
    }
}

async fn payload_log(bus: Arc<Bus>, http: reqwest::Client, d: Device) {
    let mut tail = 30;
    loop {
        let url = format!("{}/logs?follow=true&tail={tail}", d.url);
        let _ = follow(&http, &url, |line| {
            if !line.trim().is_empty() {
                bus.log(entry(
                    now(),
                    &d.name,
                    guess_level(line),
                    "payload.output",
                    line.to_string(),
                    "payload",
                ));
            }
        })
        .await;
        // After a drop only the new lines: the old ones are already on the page.
        tail = 0;
        tokio::time::sleep(Duration::from_secs(2)).await;
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[tokio::test]
    async fn a_stream_that_goes_silent_is_given_up_so_that_it_is_opened_again() {
        use tokio::io::{AsyncReadExt, AsyncWriteExt};
        let l = tokio::net::TcpListener::bind("127.0.0.1:0").await.unwrap();
        let url = format!("http://{}/events", l.local_addr().unwrap());
        tokio::spawn(async move {
            let (mut s, _) = l.accept().await.unwrap();
            let mut b = [0u8; 1024];
            let _ = s.read(&mut b).await;
            s.write_all(
                b"HTTP/1.1 200 OK
content-type: text/event-stream

data: one

",
            )
            .await
            .unwrap();
            tokio::time::sleep(Duration::from_secs(30)).await; // and then nothing, not even a keep-alive
        });
        let mut got = Vec::new();
        let started = std::time::Instant::now();
        let r = follow_idle(
            &rii_tls::testing::tls("ui")
                .client_builder()
                .https_only(false)
                .no_proxy()
                .build()
                .unwrap(),
            &url,
            Duration::from_millis(300),
            |l| got.push(l.to_string()),
        )
        .await;
        assert!(r.is_err(), "a silent stream ends with an error: {r:?}");
        assert_eq!(got, ["one"], "what came before is not lost");
        assert!(started.elapsed() < Duration::from_secs(10));
    }

    #[test]
    fn a_reconnection_shows_no_event_twice() {
        let mut s = Seen {
            set: HashSet::new(),
            order: VecDeque::new(),
        };
        assert!(s.first_time(10.5, "release.started"));
        assert!(!s.first_time(10.5, "release.started"));
        assert!(
            s.first_time(10.5, "health.report"),
            "another kind at the same moment is another event"
        );
    }

    #[test]
    fn a_payload_line_gets_a_level_from_its_words() {
        assert_eq!(
            guess_level("perception: cannot run the model in this environment"),
            "warn"
        );
        assert_eq!(guess_level("Traceback (most recent call last):"), "error");
        assert_eq!(
            guess_level("check 3: golden 100% (max err 1.1e-07), p95 0.03 ms"),
            "debug"
        );
    }

    #[test]
    fn the_registry_of_the_repo_has_two_hubs_and_four_drones() {
        let (d, var) =
            read_registry(&Path::new(env!("CARGO_MANIFEST_DIR")).join("../../fleet.toml")).unwrap();
        assert_eq!(var, "RII_TLS");
        assert_eq!(
            d.iter().filter(|d| d.kind == rii_proto::Kind::Hub).count(),
            2
        );
        assert_eq!(
            d.iter()
                .filter(|d| d.kind == rii_proto::Kind::Drone)
                .count(),
            4
        );
    }
}
