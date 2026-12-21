//! The pull plane: what the hubs hold about every drone. The page never asks a drone here: it reads
//! each hub's `/desired` and `/reports` (what `rii status` reads), keeps per hub how many records it
//! holds (and the generation of each, so a hub that is behind shows), and joins the newest desired
//! record and the newest report per drone. Presence follows `rii status`: Online <= window/3,
//! Stale <= window, Offline beyond (or no report).

use crate::bus::{now, Bus};
use rii::Fleet;
use rii_proto::{Desired, Report};
use serde_json::{json, Value};
use std::collections::BTreeMap;
use std::sync::Arc;
use std::time::Duration;

/// Presence of a drone from the age of its last report (the rule of `Fleet::status_pull`).
pub fn presence(age: Option<f64>, window: u64) -> &'static str {
    match age {
        Some(a) if a <= window as f64 / 3.0 => "Online",
        Some(a) if a <= window as f64 => "Stale",
        _ => "Offline",
    }
}

/// One look at every hub, joined. `drones`: the names of the drones of the registry. The hubs are read as `rii status` reads
/// them ([`Fleet::hub_holds`]): signed envelopes, kept only when the right key signed them. A drone no hub holds a report of
/// is `Offline` only when every hub answered; when a hub could not be read the page does not know, and says `Unknown`.
pub async fn view(fleet: &Fleet, drones: &[String], window: u64) -> Value {
    let t = now();
    let mut desired: BTreeMap<String, Desired> = BTreeMap::new();
    let mut reports: BTreeMap<String, (Report, String)> = BTreeMap::new();
    let mut per_hub = serde_json::Map::new();
    let mut unread = false;
    for hub in fleet.hubs() {
        let held = fleet.hub_holds(hub).await;
        unread |= held.error.is_some();
        let gens: BTreeMap<&str, u64> = held
            .desired
            .iter()
            .map(|x| (x.device.as_str(), x.generation))
            .collect();
        per_hub.insert(
            hub.name.clone(),
            json!({"ok": held.error.is_none(), "error": held.error, "desired": held.desired.len(), "reports": held.reports.len(), "rejected": held.rejected, "gens": gens}),
        );
        for x in held.desired {
            if desired.get(&x.device).is_none_or(|c| x.wins_over(c)) {
                desired.insert(x.device.clone(), x);
            }
        }
        for x in held.reports {
            if reports.get(&x.device).is_none_or(|c| x.at > c.0.at) {
                reports.insert(x.device.clone(), (x, hub.name.clone()));
            }
        }
    }
    let mut out = serde_json::Map::new();
    for name in drones {
        let rep = reports.get(name);
        let age = rep.map(|(r, _)| (t - r.at).max(0.0));
        let presence = if rep.is_none() && unread {
            "Unknown"
        } else {
            presence(age, window)
        };
        out.insert(
            name.clone(),
            json!({"desired": desired.get(name), "report": rep.map(|r| &r.0), "reported_to": rep.map(|r| &r.1), "age": age, "presence": presence}),
        );
    }
    json!({"at": t, "window": window, "drones": out, "hubs": per_hub})
}

pub fn spawn(bus: Arc<Bus>, fleet: Arc<Fleet>) {
    tokio::spawn(async move {
        let drones: Vec<String> = fleet.drones().into_iter().map(|d| d.name.clone()).collect();
        loop {
            bus.pull(view(&fleet, &drones, fleet.presence_window).await);
            tokio::time::sleep(Duration::from_millis(1500)).await;
        }
    });
}

#[cfg(test)]
mod tests {
    use super::*;
    use rii::{Device, Fleet};
    use rii_agent::{find_pixi, serve, AgentCfg};
    use rii_proto::trust::{self, Enrolment, KeyPair};
    use rii_proto::Kind;

    #[test]
    fn presence_follows_the_age_of_the_last_report_as_rii_status_does() {
        assert_eq!(presence(Some(5.0), 30), "Online");
        assert_eq!(presence(Some(10.0), 30), "Online");
        assert_eq!(presence(Some(10.1), 30), "Stale");
        assert_eq!(presence(Some(30.0), 30), "Stale");
        assert_eq!(presence(Some(30.1), 30), "Offline");
        assert_eq!(presence(None, 30), "Offline");
    }

    /// A real hub (the agent code, mutual TLS) and the page's own pull code. The hub lists signed envelopes; the page once
    /// decoded them as bare records and every hub read failed with "error decoding response body".
    struct World {
        _dir: tempfile::TempDir,
        hub: Device,
        fleet: Fleet,
        operator: KeyPair,
        drone_key: KeyPair,
    }

    async fn world() -> World {
        let dir = tempfile::tempdir().unwrap();
        let operator = KeyPair::generate();
        let drone_key = KeyPair::generate();
        let enrolled = Enrolment::fixed([("d1".to_string(), drone_key.public_hex())]);
        let l = tokio::net::TcpListener::bind("127.0.0.1:0").await.unwrap();
        let url = format!("https://{}", l.local_addr().unwrap());
        let cfg = AgentCfg {
            name: "hub-a".into(),
            kind: Kind::Hub,
            root: dir.path().join("hub-a"),
            tls: rii_tls::testing::tls("hub-a"),
            index: 0,
            keep: 3,
            pixi: find_pixi(None),
            hubs: vec![],
            reconcile_ms: 0,
            operator_keys: vec![operator.public_hex()],
            fleet: "fleet".into(),
            enrolled,
        };
        tokio::spawn(async move { serve(l, cfg).await.unwrap() });
        let hub = Device {
            name: "hub-a".into(),
            url,
            kind: Kind::Hub,
            index: 0,
            pubkey: None,
        };
        let d1 = Device {
            name: "d1".into(),
            url: "https://127.0.0.1:1".into(),
            kind: Kind::Drone,
            index: 1,
            pubkey: Some(drone_key.public_hex()),
        };
        let fleet = Fleet::new(
            dir.path().to_path_buf(),
            vec![hub.clone(), d1],
            rii_tls::testing::tls(rii_tls::OPERATOR),
        )
        .unwrap()
        .with_fleet_name("fleet")
        .with_operator_keys(vec![operator.public_hex()]);
        World {
            _dir: dir,
            hub,
            fleet,
            operator,
            drone_key,
        }
    }

    fn client() -> reqwest::Client {
        rii_tls::testing::tls(rii_tls::OPERATOR)
            .http(Duration::from_secs(5))
            .unwrap()
    }

    async fn put<T: serde::Serialize>(w: &World, path: &str, body: &T) {
        let r = client()
            .put(format!("{}{path}", w.hub.url))
            .json(body)
            .send()
            .await
            .unwrap();
        assert!(
            r.status().is_success(),
            "{path}: {} {}",
            r.status(),
            r.text().await.unwrap_or_default()
        );
    }

    async fn write_records(w: &World, at: f64) {
        let t = now();
        let d = Desired {
            proto: rii_proto::RECORD_PROTO,
            device: "d1".into(),
            fleet: "fleet".into(),
            generation: 3,
            set_at: t,
            expires_at: t + 600.0,
            note: "by hand".into(),
            ..Default::default()
        };
        put(w, "/desired/d1", &trust::sign_desired(&d, &w.operator)).await;
        let r = Report {
            proto: rii_proto::RECORD_PROTO,
            device: "d1".into(),
            at,
            generation: 3,
            seen_generation: 3,
            state: "converged".into(),
            docked: true,
            running: true,
            ..Default::default()
        };
        put(w, "/reports/d1", &trust::sign_report(&r, &w.drone_key)).await;
    }

    #[tokio::test(flavor = "multi_thread")]
    async fn the_page_reads_what_a_real_hub_lists_and_a_drone_that_reported_is_online() {
        let w = world().await;
        write_records(&w, now()).await;
        let v = view(&w.fleet, &["d1".to_string()], 30).await;
        let h = &v["hubs"]["hub-a"];
        assert_eq!(h["ok"], true, "{h}");
        assert_eq!(
            (
                h["desired"].as_u64(),
                h["reports"].as_u64(),
                h["rejected"].as_u64()
            ),
            (Some(1), Some(1), Some(0)),
            "{h}"
        );
        let d1 = &v["drones"]["d1"];
        assert_eq!(d1["presence"], "Online", "{d1}");
        assert_eq!(d1["desired"]["generation"], 3, "{d1}");
        assert_eq!(d1["report"]["state"], "converged", "{d1}");
        assert_eq!(d1["reported_to"], "hub-a");
    }

    #[tokio::test(flavor = "multi_thread")]
    async fn a_report_signed_by_a_key_that_is_not_the_drones_is_counted_and_not_believed() {
        let w = world().await;
        write_records(&w, now()).await;
        // A second record for d1 is not possible through the hub (it checks the signer), so ask the fleet that expects another key.
        let other = w.fleet_with_other_drone_key();
        let v = view(&other, &["d1".to_string()], 30).await;
        assert_eq!(v["hubs"]["hub-a"]["rejected"], 1, "{v}");
        assert_eq!(
            v["drones"]["d1"]["presence"], "Offline",
            "every hub answered and none holds a report that counts: {v}"
        );
    }

    #[tokio::test(flavor = "multi_thread")]
    async fn a_hub_that_cannot_be_read_makes_a_drone_unknown_not_offline() {
        let w = world().await;
        let dead = Device {
            name: "hub-x".into(),
            url: "https://127.0.0.1:1".into(),
            kind: Kind::Hub,
            index: 0,
            pubkey: None,
        };
        let d1 = Device {
            name: "d1".into(),
            url: "https://127.0.0.1:1".into(),
            kind: Kind::Drone,
            index: 1,
            pubkey: None,
        };
        let f = Fleet::new(
            w._dir.path().to_path_buf(),
            vec![dead, d1],
            rii_tls::testing::tls(rii_tls::OPERATOR),
        )
        .unwrap()
        .with_fleet_name("fleet");
        let v = view(&f, &["d1".to_string()], 30).await;
        assert_eq!(v["hubs"]["hub-x"]["ok"], false, "{v}");
        assert_eq!(v["drones"]["d1"]["presence"], "Unknown", "{v}");
    }

    #[tokio::test(flavor = "multi_thread")]
    async fn a_report_of_old_age_is_offline_when_every_hub_answered() {
        let w = world().await;
        write_records(&w, now() - 3600.0).await;
        let v = view(&w.fleet, &["d1".to_string()], 30).await;
        assert_eq!(v["drones"]["d1"]["presence"], "Offline", "{v}");
        assert_eq!(v["hubs"]["hub-a"]["ok"], true);
    }

    impl World {
        fn fleet_with_other_drone_key(&self) -> Fleet {
            let d1 = Device {
                name: "d1".into(),
                url: "https://127.0.0.1:1".into(),
                kind: Kind::Drone,
                index: 1,
                pubkey: Some(KeyPair::generate().public_hex()),
            };
            Fleet::new(
                self._dir.path().to_path_buf(),
                vec![self.hub.clone(), d1],
                rii_tls::testing::tls(rii_tls::OPERATOR),
            )
            .unwrap()
            .with_fleet_name("fleet")
            .with_operator_keys(vec![self.operator.public_hex()])
        }
    }
}
