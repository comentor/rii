//! `rii set` and `rii cmd`: parameters and commands from mission control (docs/params.md).
//!
//! `set` checks the values against the registry and every target's envelope, refuses all of them if one is refused (nothing is
//! written), signs one parameter record per drone with a new generation, stores it through the hubs, and then tells the drone
//! directly. `cmd` signs a single-use command for the drone's agent and waits for the brain to say it carried it out.

use super::{now, Device, Fleet};
use anyhow::{anyhow, bail, Result};
use rii_proto::params::{
    check_values, default_of, lookup, parse_pairs, peek_params, show, sign_params, AppliedParams,
    CommandAck, ParamRecord, ParamsView, COMMANDS, PARAMS_PROTO,
};
use rii_proto::trust::{self, Signed};
use std::collections::BTreeMap;
use std::time::Duration;

/// How long `set` and `cmd` wait for the brain's answer (sim time does not matter: the brain polls its files every 0.25 s).
pub const WAIT_SECONDS: f64 = 20.0;

/// What one drone said to a `set`.
#[derive(Debug, Clone)]
pub struct SetOutcome {
    pub device: String,
    pub generation: u64,
    /// The agent took the record (it checked it) and the brain flies with it.
    pub applied: bool,
    /// Lines for the person: old to new, or why not yet.
    pub lines: Vec<String>,
}

#[derive(Debug, Clone)]
pub struct CmdOutcome {
    pub device: String,
    pub id: String,
    pub ack: Option<CommandAck>,
}

impl Fleet {
    /// `all` is every drone (a hub flies none); otherwise the named drones.
    pub fn targets(&self, who: &str) -> Result<Vec<&Device>> {
        if who == "all" {
            let d = self.drones();
            if d.is_empty() {
                bail!("the fleet has no drone");
            }
            return Ok(d);
        }
        let d = self.device(who)?;
        if d.kind != rii_proto::Kind::Drone {
            bail!("{who} is a hub: parameters and commands are for drones");
        }
        Ok(vec![d])
    }

    /// `GET /params` of a drone: what it flies with, what is asked, the envelope that applies.
    pub async fn params_view(&self, d: &Device) -> Result<ParamsView> {
        let r = self
            .http
            .get(format!("{}/params", d.url))
            .timeout(Duration::from_secs(5));
        Ok(self.done(d, r).await?.json().await?)
    }

    async fn hub_params_generation(&self, device: &str) -> u64 {
        let mut best = 0;
        for hub in self.hubs() {
            if let Ok(Some(s)) = self
                .hub_get::<Signed>(hub, &format!("/params/{device}"))
                .await
            {
                if let Ok(r) = peek_params(&s) {
                    best = best.max(r.generation);
                }
            }
        }
        best
    }

    /// The values to ask for on one drone: the overrides in force (the record it holds) with `pairs` on top.
    fn merged(view: &ParamsView, pairs: &[(String, Option<f64>)]) -> BTreeMap<String, f64> {
        let mut v = view
            .desired
            .as_ref()
            .map(|d| d.values.clone())
            .unwrap_or_default();
        for (k, x) in pairs {
            match x {
                Some(x) => {
                    v.insert(k.clone(), *x);
                }
                None => {
                    v.remove(k);
                }
            }
        }
        v
    }

    /// Why `pairs` cannot be set on a drone with this `view` (empty: they can).
    pub fn why_not(view: &ParamsView, pairs: &[(String, Option<f64>)]) -> Vec<String> {
        let asked: BTreeMap<String, f64> = pairs
            .iter()
            .filter_map(|(k, v)| v.map(|v| (k.clone(), v)))
            .collect();
        let mut why = check_values(&asked, &view.envelope, view.flying, None);
        // The values that stay, with what is asked, still have to fit together.
        let all = Self::merged(view, pairs);
        let eff = |k: &str| {
            all.get(k)
                .copied()
                .or_else(|| view.applied.as_ref().and_then(|a| a.values.get(k).copied()))
                .unwrap_or_else(|| default_of(k))
        };
        let touched = |a: &str, b: &str| asked.contains_key(a) || asked.contains_key(b);
        if touched("agl", "ceiling") && eff("agl") > eff("ceiling") {
            why.push(format!(
                "agl {} is above the ceiling {} that would be in force",
                eff("agl"),
                eff("ceiling")
            ));
        }
        if touched("agl", "min_agl") && eff("agl") < eff("min_agl") {
            why.push(format!(
                "agl {} is below min_agl {} that would be in force",
                eff("agl"),
                eff("min_agl")
            ));
        }
        why.sort();
        why.dedup();
        why
    }

    /// `rii set <who> name=value …`. Nothing is written unless every target accepts every value.
    pub async fn set_params(
        &self,
        who: &str,
        words: &[String],
        wait_s: f64,
    ) -> Result<Vec<SetOutcome>> {
        let pairs = parse_pairs(words).map_err(|e| anyhow!(e))?;
        if pairs.is_empty() {
            bail!("nothing to set: give name=value (e.g. agl=75), or name=default to drop an override");
        }
        let key = self.operator()?;
        let targets = self.targets(who)?;
        // Look at every target first: one that cannot be asked, or refuses, stops all of them (no half-applied fleet).
        let mut views = vec![];
        let mut refusals = vec![];
        for d in &targets {
            match self.params_view(d).await {
                Ok(v) => {
                    let why = Self::why_not(&v, &pairs);
                    refusals.extend(why.into_iter().map(|w| format!("{}: {w}", d.name)));
                    views.push(v);
                }
                Err(e) => refusals.push(format!(
                    "{}: cannot be asked for its parameters ({e:#})",
                    d.name
                )),
            }
        }
        if !refusals.is_empty() {
            bail!("not set, nothing was written:\n  {}", refusals.join("\n  "));
        }
        let mut out = vec![];
        for (d, view) in targets.iter().zip(&views) {
            let held = self.hub_params_generation(&d.name).await;
            let applied_gen = view.applied.as_ref().map_or(0, |a| a.generation);
            let generation = held.max(view.accepted_generation).max(applied_gen) + 1;
            let t = now();
            let record = ParamRecord {
                proto: PARAMS_PROTO,
                device: d.name.clone(),
                fleet: self.fleet_name.clone(),
                generation,
                set_at: t,
                expires_at: t + self.record_ttl,
                values: Self::merged(view, &pairs),
                by: trust::fingerprint(&key.public_hex()),
                note: words.join(" "),
            };
            out.push(self.send_params(d, view, record, key, wait_s).await?);
        }
        Ok(out)
    }

    async fn send_params(
        &self,
        d: &Device,
        before: &ParamsView,
        record: ParamRecord,
        key: &trust::KeyPair,
        wait_s: f64,
    ) -> Result<SetOutcome> {
        let env = sign_params(&record, key);
        let generation = record.generation;
        // The hubs first: they keep it for a drone that cannot be reached now, and for the log. One that takes it is enough.
        let hubs = self.hubs();
        let mut taken = 0;
        let mut failed = vec![];
        for hub in &hubs {
            let r = self
                .http
                .put(format!("{}/params/{}", hub.url, d.name))
                .json(&env)
                .timeout(Duration::from_secs(5))
                .send()
                .await;
            match r {
                Ok(r) if r.status().is_success() => match r.json::<Signed>().await.ok().and_then(|w| peek_params(&w).ok()) {
                    Some(w) if w.generation > generation => bail!("{}: hub {} holds a newer parameter record (generation {}): somebody else is setting parameters", d.name, hub.name, w.generation),
                    _ => taken += 1,
                },
                Ok(r) => failed.push(format!("{}: {} {}", hub.name, r.status(), r.text().await.unwrap_or_default().trim())),
                Err(e) => failed.push(format!("{}: {}", hub.name, e.without_url())),
            }
        }
        if !hubs.is_empty() && taken == 0 {
            bail!("{}: no hub took the record ({})", d.name, failed.join("; "));
        }
        // Then the drone itself, now.
        let body = serde_json::to_vec(&env)?;
        let req = self
            .http
            .post(format!("{}/params", d.url))
            .header("content-type", "application/json")
            .body(body.clone())
            .timeout(Duration::from_secs(5));
        let mut lines = vec![];
        match self.signed(d, req, &body)?.send().await {
            Ok(r) if r.status().is_success() => {}
            Ok(r) => {
                let said = r.text().await.unwrap_or_default();
                bail!(
                    "{}: the drone refused generation {generation}: {}",
                    d.name,
                    said.trim()
                );
            }
            Err(e) => lines.push(format!(
                "the drone did not answer ({}); it takes the record from a hub when it can",
                e.without_url()
            )),
        }
        // And the brain's answer: what it flies with now.
        let until = std::time::Instant::now() + Duration::from_secs_f64(wait_s);
        let mut view = None;
        loop {
            if let Ok(v) = self.params_view(d).await {
                let done = v
                    .applied
                    .as_ref()
                    .is_some_and(|a| a.generation >= generation);
                let refused = v
                    .applied
                    .as_ref()
                    .is_some_and(|a| !a.refused.is_empty() && a.generation < generation);
                view = Some(v);
                if done || refused {
                    break;
                }
            }
            if std::time::Instant::now() >= until {
                break;
            }
            tokio::time::sleep(Duration::from_millis(300)).await;
        }
        let mut applied = false;
        if let Some(v) = &view {
            if let Some(a) = v.applied.as_ref().filter(|a| a.generation >= generation) {
                applied = true;
                lines.extend(diff_lines(before.applied.as_ref(), a));
            } else if let Some(a) = v.applied.as_ref().filter(|a| !a.refused.is_empty()) {
                lines.extend(
                    a.refused
                        .iter()
                        .map(|r| format!("the brain refused it: {r}")),
                );
            } else {
                lines.push("accepted, not yet flown (the brain has not answered)".into());
            }
        }
        Ok(SetOutcome {
            device: d.name.clone(),
            generation,
            applied,
            lines,
        })
    }

    /// `rii cmd <who> hold|return|land-here|resume`.
    pub async fn command_drones(
        &self,
        who: &str,
        name: &str,
        wait_s: f64,
    ) -> Result<Vec<CmdOutcome>> {
        if !COMMANDS.contains(&name) {
            bail!("'{name}' is not a command ({})", COMMANDS.join(", "));
        }
        let key = self.operator()?;
        let by = trust::fingerprint(&key.public_hex());
        let mut out = vec![];
        for d in self.targets(who)? {
            let id = trust::random_hex(8);
            let req = self
                .http
                .post(format!("{}/cmd", d.url))
                .query(&[("name", name), ("id", id.as_str()), ("by", by.as_str())])
                .timeout(Duration::from_secs(5));
            self.done(d, self.signed(d, req, &[])?).await?;
            let until = std::time::Instant::now() + Duration::from_secs_f64(wait_s);
            let mut ack = None;
            loop {
                if let Ok(v) = self.params_view(d).await {
                    if let Some(a) = v.command.filter(|a| a.id == id) {
                        let over = a.state != "accepted";
                        ack = Some(a);
                        if over {
                            break;
                        }
                    }
                }
                if std::time::Instant::now() >= until {
                    break;
                }
                tokio::time::sleep(Duration::from_millis(300)).await;
            }
            out.push(CmdOutcome {
                device: d.name.clone(),
                id,
                ack,
            });
        }
        Ok(out)
    }
}

/// Old to new, for the values that changed.
fn diff_lines(before: Option<&AppliedParams>, after: &AppliedParams) -> Vec<String> {
    let mut v = vec![];
    for (k, new) in &after.values {
        let old = before.and_then(|b| b.values.get(k));
        if old != Some(new) {
            let d = lookup(k);
            let fmt = |x: f64| d.as_ref().map_or(x.to_string(), |d| show(d, x));
            v.push(format!(
                "{k} {} → {}",
                old.map_or("—".into(), |o| fmt(*o)),
                fmt(*new)
            ));
        }
    }
    if v.is_empty() {
        v.push("no value changed".into());
    }
    v
}
