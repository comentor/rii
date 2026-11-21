//! The pull plane: what the hubs hold about every drone. The page never asks a drone here: it reads
//! each hub's `/desired` and `/reports` (what `rii status` reads), keeps per hub how many records it
//! holds (and the generation of each, so a hub that is behind shows), and joins the newest desired
//! record and the newest report per drone. Presence follows `rii status`: Online <= window/3,
//! Stale <= window, Offline beyond (or no report).

use crate::bus::{now, Bus};
use rii::{Device, Fleet};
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

async fn get<T: serde::de::DeserializeOwned>(http: &reqwest::Client, token: &str, hub: &Device, path: &str) -> Result<Vec<T>, String> {
    let r = http.get(format!("{}{path}", hub.url)).bearer_auth(token).send().await.map_err(|e| e.without_url().to_string())?;
    if !r.status().is_success() {
        return Err(format!("{}", r.status()));
    }
    r.json().await.map_err(|e| e.to_string())
}

/// One look at every hub, joined. `drones`: the names of the drones of the registry.
pub async fn view(http: &reqwest::Client, token: &str, hubs: &[Device], drones: &[String], window: u64) -> Value {
    let t = now();
    let mut desired: BTreeMap<String, Desired> = BTreeMap::new();
    let mut reports: BTreeMap<String, (Report, String)> = BTreeMap::new();
    let mut per_hub = serde_json::Map::new();
    for hub in hubs {
        let (d, r) = (get::<Desired>(http, token, hub, "/desired").await, get::<Report>(http, token, hub, "/reports").await);
        let err = d.as_ref().err().or(r.as_ref().err()).cloned();
        let (d, r) = (d.unwrap_or_default(), r.unwrap_or_default());
        let gens: BTreeMap<&str, u64> = d.iter().map(|x| (x.device.as_str(), x.generation)).collect();
        per_hub.insert(hub.name.clone(), json!({"ok": err.is_none(), "error": err, "desired": d.len(), "reports": r.len(), "gens": gens}));
        for x in d {
            if desired.get(&x.device).is_none_or(|c| x.wins_over(c)) {
                desired.insert(x.device.clone(), x);
            }
        }
        for x in r {
            if reports.get(&x.device).is_none_or(|c| x.at > c.0.at) {
                reports.insert(x.device.clone(), (x, hub.name.clone()));
            }
        }
    }
    let mut out = serde_json::Map::new();
    for name in drones {
        let rep = reports.get(name);
        let age = rep.map(|(r, _)| (t - r.at).max(0.0));
        out.insert(
            name.clone(),
            json!({"desired": desired.get(name), "report": rep.map(|r| &r.0), "reported_to": rep.map(|r| &r.1), "age": age, "presence": presence(age, window)}),
        );
    }
    json!({"at": t, "window": window, "drones": out, "hubs": per_hub})
}

pub fn spawn(bus: Arc<Bus>, fleet: Arc<Fleet>, token: String) {
    tokio::spawn(async move {
        let http = reqwest::Client::builder().connect_timeout(Duration::from_secs(2)).timeout(Duration::from_secs(4)).build().expect("http client");
        let hubs: Vec<Device> = fleet.hubs().into_iter().cloned().collect();
        let drones: Vec<String> = fleet.drones().into_iter().map(|d| d.name.clone()).collect();
        loop {
            bus.pull(view(&http, &token, &hubs, &drones, fleet.presence_window).await);
            tokio::time::sleep(Duration::from_millis(1500)).await;
        }
    });
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn presence_follows_the_age_of_the_last_report_as_rii_status_does() {
        assert_eq!(presence(Some(5.0), 30), "Online");
        assert_eq!(presence(Some(10.0), 30), "Online");
        assert_eq!(presence(Some(10.1), 30), "Stale");
        assert_eq!(presence(Some(30.0), 30), "Stale");
        assert_eq!(presence(Some(30.1), 30), "Offline");
        assert_eq!(presence(None, 30), "Offline");
    }
}
