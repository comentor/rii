//! Parameters and commands from mission control, on the agent's side (docs/params.md).
//!
//! A hub keeps the operator's signed parameter record for each drone (`params/<device>.json`, verbatim, highest generation wins),
//! the way it keeps the desired state. A drone takes a record from a hub's answer or from `POST /params` (the operator's own hand),
//! checks it (signature, fleet, device, expiry, generation, the registry, the running release's envelope, pad-only values) and
//! gives it to the brain in `work/params.json`. A command (`POST /cmd`) is signed and single-use like every command of stage 1;
//! the agent writes it to `work/command.json` and the brain's answer is in `work/command-ack.json`.
//! Every refusal is said: as the answer, as an event, and in `GET /params`.

use super::lock::Locked;
use super::{fail, now, oops, plain_name, write_atomic, App, Fail};
use axum::extract::{Path as AxPath, Query, State};
use axum::http::StatusCode;
use axum::routing::{get, post};
use axum::{Json, Router};
use rii_proto::params::{
    check_values, default_of, open_params, params_expired, peek_params, AppliedParams,
    CommandOrder, Envelope, ParamsFile, ParamsView, COMMANDS,
};
use rii_proto::trust::Signed;
use rii_proto::Kind;
use serde::{Deserialize, Serialize};
use std::collections::BTreeMap;
use std::time::Duration;

pub(super) fn routes() -> Router<App> {
    Router::new()
        .route("/params", get(get_params).post(post_params))
        .route("/params/{device}", get(get_params_of).put(put_params_of))
        .route("/cmd", post(post_cmd))
}

/// What the drone's agent remembers of the records (`params-state.json` in its root).
#[derive(Serialize, Deserialize, Default, Clone, Debug)]
struct Book {
    /// The highest generation accepted.
    accepted: u64,
    /// The highest generation seen, accepted or refused (a refused record is not looked at again every poll).
    seen: u64,
    /// The latest refusals: generation, reason, unix time.
    refused: Vec<(u64, String, f64)>,
}

const REFUSED_KEPT: usize = 10;

impl App {
    fn params_state(&self) -> Book {
        std::fs::read_to_string(self.cfg.root.join("params-state.json"))
            .ok()
            .and_then(|t| serde_json::from_str(&t).ok())
            .unwrap_or_default()
    }

    fn params_save(&self, s: &Book) {
        let _ = write_atomic(
            &self.cfg.root.join("params-state.json"),
            rii_proto::to_json_pretty(s).as_bytes(),
        );
    }

    fn work_json<T: serde::de::DeserializeOwned>(&self, name: &str) -> Option<T> {
        serde_json::from_str(&std::fs::read_to_string(self.work().join(name)).ok()?).ok()
    }

    /// The envelope of the release that runs (none when no release is current: nothing is allowed live then).
    fn running_envelope(&self, release: Option<&str>) -> Envelope {
        match release {
            Some(r) if plain_name(r) => Envelope::read(&self.cfg.root.join("releases").join(r)),
            _ => Envelope::default(),
        }
    }

    fn refuse_params(&self, generation: u64, why: &str) {
        let _one = self.store_lock.locked();
        let mut s = self.params_state();
        s.seen = s.seen.max(generation);
        s.refused.push((generation, why.to_string(), now()));
        let n = s.refused.len().saturating_sub(REFUSED_KEPT);
        s.refused.drain(..n);
        self.params_save(&s);
        self.event(
            "warn",
            "param.refused",
            format!(
                "{} refuses parameter record (generation {generation}): {why}",
                self.cfg.name
            ),
            serde_json::json!({"device": self.cfg.name, "generation": generation, "why": why}),
        );
    }

    /// Takes a signed record for this drone, or says why not. The one entry of both ways in (a hub's answer, the operator's POST).
    pub(super) async fn accept_params(&self, env: &Signed) -> Result<ParamsFile, String> {
        let r = match open_params(
            env,
            &self.cfg.operator_keys,
            &self.cfg.name,
            &self.cfg.fleet,
        ) {
            Ok(r) => r,
            Err(e) => {
                // What was not signed by the operator says nothing about order: its generation is not remembered.
                self.refuse_params(0, &e);
                return Err(e);
            }
        };
        if let Some(e) = params_expired(&r, now()) {
            self.refuse_params(r.generation, &e);
            return Err(e);
        }
        let state = self.state().await;
        let flying = state.running && !state.docked;
        let envelope = self.running_envelope(state.release.as_deref());
        let applied: Option<AppliedParams> = self.work_json("params-applied.json");
        // A value that is already in force (or is the registry's default, a dropped override) was judged when it was set.
        let in_force = |k: &str, v: f64| {
            applied
                .as_ref()
                .is_some_and(|a| a.values.get(k) == Some(&v))
                || default_of(k) == v
        };
        let to_check: BTreeMap<String, f64> = r
            .values
            .iter()
            .filter(|(k, v)| !in_force(k, **v))
            .map(|(k, v)| (k.clone(), *v))
            .collect();
        let mut why = check_values(&to_check, &envelope, flying, None);
        // An unknown name is refused even when it would be "in force".
        why.extend(
            r.values
                .keys()
                .filter(|k| rii_proto::params::lookup(k).is_none() && !to_check.contains_key(*k))
                .map(|k| format!("'{k}' is not a parameter")),
        );
        let _one = self.store_lock.locked();
        let mut st = self.params_state();
        // The same record twice (the hub's copy and the operator's own POST race each other) is taken once and is no refusal.
        if r.generation == st.accepted {
            let file = ParamsFile {
                generation: r.generation,
                set_at: r.set_at,
                by: r.by.clone(),
                values: r.values.clone(),
            };
            if self
                .work_json::<ParamsFile>("params.json")
                .is_some_and(|k| {
                    k.generation == file.generation
                        && k.set_at == file.set_at
                        && k.by == file.by
                        && k.values == file.values
                })
            {
                return Ok(file);
            }
        }
        if r.generation <= st.accepted {
            let e = format!(
                "generation {} is not above {} already accepted",
                r.generation, st.accepted
            );
            drop(_one);
            self.refuse_params(r.generation, &e);
            return Err(e);
        }
        if !why.is_empty() {
            let e = why.join("; ");
            drop(_one);
            self.refuse_params(r.generation, &e);
            return Err(e);
        }
        let file = ParamsFile {
            generation: r.generation,
            set_at: r.set_at,
            by: r.by.clone(),
            values: r.values.clone(),
        };
        write_atomic(
            &self.work().join("params.json"),
            rii_proto::to_json_pretty(&file).as_bytes(),
        )
        .map_err(|e| format!("cannot keep the record: {e}"))?;
        st.accepted = r.generation;
        st.seen = st.seen.max(r.generation);
        self.params_save(&st);
        drop(_one);
        let now_in_force = applied.map(|a| a.values).unwrap_or_default();
        let changes: Vec<serde_json::Value> = r
            .values
            .iter()
            .map(|(k, v)| {
                let old = now_in_force
                    .get(k)
                    .copied()
                    .unwrap_or_else(|| default_of(k));
                serde_json::json!({"name": k, "old": old, "new": v})
            })
            .collect();
        let line: Vec<String> = r
            .values
            .iter()
            .map(|(k, v)| {
                format!(
                    "{k} {}→{v}",
                    now_in_force
                        .get(k)
                        .copied()
                        .unwrap_or_else(|| default_of(k))
                )
            })
            .collect();
        self.event(
            "info",
            "param.set",
            format!("{} parameters, generation {} by {}: {}", self.cfg.name, r.generation, if r.by.is_empty() { "the operator" } else { &r.by }, if line.is_empty() { "back to the release's own values".into() } else { line.join(", ") }),
            serde_json::json!({"device": self.cfg.name, "generation": r.generation, "by": r.by, "changes": changes, "set_at": r.set_at}),
        );
        Ok(file)
    }

    /// The newest record any hub holds for this drone; taken if above what is accepted. Called every reconcile tick.
    pub(super) async fn poll_params(&self) {
        let seen = self.params_state().seen;
        let mut best: Option<(u64, Signed)> = None;
        for hub in &self.cfg.hubs {
            let r = self
                .http
                .get(format!("{}/params/{}", hub.url, self.cfg.name))
                .timeout(Duration::from_secs(3))
                .send()
                .await;
            let Ok(r) = r else { continue };
            if !r.status().is_success() {
                continue;
            }
            let Ok(env) = r.json::<Signed>().await else {
                continue;
            };
            let Ok(p) = peek_params(&env) else { continue };
            // A record no operator key signed is said once, not at every poll.
            if let Err(e) = open_params(
                &env,
                &self.cfg.operator_keys,
                &self.cfg.name,
                &self.cfg.fleet,
            ) {
                if self
                    .fetch_said
                    .locked()
                    .insert(format!("params|{}|{}", hub.name, p.generation))
                {
                    self.refuse_params(
                        0,
                        &format!("hub {} holds a record this device REFUSES: {e}", hub.name),
                    );
                }
                continue;
            }
            if p.generation > seen && best.as_ref().is_none_or(|(g, _)| p.generation > *g) {
                best = Some((p.generation, env));
            }
        }
        if let Some((_, env)) = best {
            // Said as an event inside; nothing more to do with the answer here.
            let _ = self.accept_params(&env).await;
        }
    }
}

// ───────────────────────── the hub ─────────────────────────

fn hub_params(app: &App, device: Option<&str>) -> Result<(), Fail> {
    if app.cfg.kind != Kind::Hub {
        return Err(fail(
            StatusCode::NOT_FOUND,
            "only a hub keeps parameter records",
        ));
    }
    if device.is_some_and(|d| !plain_name(d)) {
        return Err(fail(
            StatusCode::BAD_REQUEST,
            "the device must be a plain name",
        ));
    }
    Ok(())
}

async fn put_params_of(
    State(app): State<App>,
    AxPath(device): AxPath<String>,
    Json(env): Json<Signed>,
) -> Result<Json<Signed>, Fail> {
    hub_params(&app, Some(&device))?;
    // A hub keeps no record that the operator did not sign for this device: what it would serve could only be refused.
    let r = open_params(&env, &app.cfg.operator_keys, &device, &app.cfg.fleet).map_err(|e| {
        fail(
            StatusCode::FORBIDDEN,
            format!("this hub stores only what the operator signed for {device}: {e}"),
        )
    })?;
    let (winner, stored) = {
        let _one = app.store_lock.locked();
        match app.store_get::<Signed>("params", &device) {
            Err(e) => {
                return Err(fail(
                    StatusCode::CONFLICT,
                    format!("{e}; this hub stores nothing over it"),
                ))
            }
            Ok(Some(cur)) if peek_params(&cur).is_ok_and(|c| c.generation >= r.generation) => {
                (cur, false)
            }
            Ok(_) => {
                app.store_put("params", &device, &rii_proto::to_json_pretty(&env))
                    .map_err(oops)?;
                (env, true)
            }
        }
    };
    if stored {
        app.event(
            "info",
            "param.stored",
            format!(
                "parameters for {device}: generation {} kept by this hub",
                r.generation
            ),
            serde_json::json!({"device": device, "generation": r.generation}),
        );
    }
    Ok(Json(winner))
}

async fn get_params_of(
    State(app): State<App>,
    AxPath(device): AxPath<String>,
) -> Result<Json<Signed>, Fail> {
    hub_params(&app, Some(&device))?;
    match app.store_get::<Signed>("params", &device) {
        Ok(Some(d)) => Ok(Json(d)),
        Ok(None) => Err(fail(
            StatusCode::NOT_FOUND,
            format!("no parameter record for {device}"),
        )),
        Err(e) => Err(oops(e)),
    }
}

// ───────────────────────── the drone ─────────────────────────

/// A hub: every record it holds. A drone: what it flies with and what is asked of it.
async fn get_params(State(app): State<App>) -> Result<Json<serde_json::Value>, Fail> {
    if app.cfg.kind == Kind::Hub {
        let (records, _broken) = app.store_all::<Signed>("params");
        return Ok(Json(serde_json::to_value(records).unwrap()));
    }
    let state = app.state().await;
    let st = app.params_state();
    let view = ParamsView {
        device: app.cfg.name.clone(),
        envelope: app.running_envelope(state.release.as_deref()),
        release: state.release.clone(),
        accepted_generation: st.accepted,
        desired: app.work_json("params.json"),
        applied: app.work_json("params-applied.json"),
        refused: st.refused,
        command: app.work_json("command-ack.json"),
        flying: state.running && !state.docked,
    };
    Ok(Json(serde_json::to_value(view).unwrap()))
}

/// The operator's own hand: the signed record, straight to the drone (the hubs have it too; this is the fast way).
async fn post_params(
    State(app): State<App>,
    Json(env): Json<Signed>,
) -> Result<Json<ParamsFile>, Fail> {
    if app.cfg.kind != Kind::Drone {
        return Err(fail(
            StatusCode::NOT_FOUND,
            "a hub keeps parameter records; it flies none",
        ));
    }
    app.accept_params(&env)
        .await
        .map(Json)
        .map_err(|e| fail(StatusCode::UNPROCESSABLE_ENTITY, format!("refused: {e}")))
}

#[derive(Deserialize)]
struct CmdQ {
    name: String,
    id: String,
    #[serde(default)]
    by: String,
}

/// A command in flight. The signature (which covers the query, so the name and the id) and the single use are the middleware's.
async fn post_cmd(
    State(app): State<App>,
    Query(q): Query<CmdQ>,
) -> Result<Json<CommandOrder>, Fail> {
    if app.cfg.kind != Kind::Drone {
        return Err(fail(
            StatusCode::NOT_FOUND,
            "only a drone takes a command in flight",
        ));
    }
    if !COMMANDS.contains(&q.name.as_str()) {
        return Err(fail(
            StatusCode::BAD_REQUEST,
            format!("'{}' is not a command ({})", q.name, COMMANDS.join(", ")),
        ));
    }
    if q.id.is_empty()
        || q.id.len() > 64
        || !q.id.chars().all(|c| c.is_ascii_alphanumeric() || c == '-')
    {
        return Err(fail(
            StatusCode::BAD_REQUEST,
            "the command id is 1 to 64 letters, digits or dashes",
        ));
    }
    let state = app.state().await;
    if !state.running {
        let why = "no payload runs, so nothing can carry the command out";
        app.event(
            "warn",
            "command.refused",
            format!("{} refuses '{}': {why}", app.cfg.name, q.name),
            serde_json::json!({"device": app.cfg.name, "name": q.name, "id": q.id, "why": why}),
        );
        return Err(fail(StatusCode::CONFLICT, why));
    }
    let last: Option<CommandOrder> = app.work_json("command.json");
    if last.is_some_and(|l| l.id == q.id) {
        return Err(fail(StatusCode::CONFLICT, "this command id was used"));
    }
    let order = CommandOrder {
        id: q.id.clone(),
        name: q.name.clone(),
        at: now(),
    };
    write_atomic(
        &app.work().join("command.json"),
        rii_proto::to_json_pretty(&order).as_bytes(),
    )
    .map_err(oops)?;
    app.event(
        "info",
        "command.sent",
        format!(
            "{} told to {} by {}",
            app.cfg.name,
            q.name,
            if q.by.is_empty() {
                "the operator"
            } else {
                &q.by
            }
        ),
        serde_json::json!({"device": app.cfg.name, "name": q.name, "id": q.id, "by": q.by}),
    );
    Ok(Json(order))
}
