//! Pull: desired state on the hubs, a drone that reconciles to it.
//!
//! A hub stores two kinds of small records, one file per device, and nothing else. Each is a signed envelope
//! (`rii_proto::trust::Signed`) that the hub keeps and serves as it got it:
//!   `desired/<device>.json`  what the operator wants the device to run (`rii_proto::Desired`), signed by the operator
//!   `reports/<device>.json`  what the device says it runs and how its health is (`rii_proto::Report`), signed by the device
//! A hub is not trusted: it checks what it is given (so garbage is not stored), but a drone checks the operator's
//! signature itself, after every read and after read repair, and acts on nothing else.
//! `PUT /desired/<device>` keeps the record only if it beats the stored one (`Desired::wins_over`: higher
//! generation, ties broken the same way on every hub) and answers with the winner. `PUT /reports/<device>`
//! keeps the newest by `at`. `GET /desired`, `GET /reports` list every record, `GET .../<device>` one.
//!
//! A drone runs two loops (every `reconcile_ms`):
//!   * reconcile: while it may switch (on the pad, or its payload is dead: nothing airborne to interrupt)
//!     it asks every hub, home first, takes the newest desired record and, for any hub that answered with
//!     an older one or none, writes the winner back (read repair: this is how a hub that missed a write
//!     catches up, no hub talks to another). If the record is newer than the last one acted on it
//!     applies it: scenario first, then fetch + install + switch (the existing paths), then it *settles*:
//!     waits for the first health report under the new release and holds it to the record's gate. Red,
//!     or a payload that died, or a start that failed → it goes back to the release it had on its own
//!     (`rollback.self`) and does not retry that generation; a newer generation is acted on as usual.
//!   * report: pushes its actual state, the phase and its latest health to every hub. It does not wait
//!     for the reconcile step, which may spend a minute in `pixi install`.
//!
//! The step's progress is kept in `reconcile.json` so a restart does not forget what was handled.

use super::*;
use rii_proto::trust::{self, Signed};

const RSTATE: &str = "reconcile.json";

/// How long a device waits for the first health report of a new payload when the record does not say
/// (`Gate.settle_seconds`): longer than any sortie a release of this repo flies, short enough that a payload that
/// never reports does not sit in `settling` for good.
const SETTLE_SECONDS: u64 = 1800;

/// Where a drone is with the desired record it has seen. Persisted.
#[derive(Serialize, Deserialize, Clone, Debug, Default)]
struct RState {
    /// The newest desired record seen on any hub.
    seen: Option<Desired>,
    /// The generation acted on (switched to, found already true, refused or rolled back).
    handled: u64,
    /// `idle` · `fetch-failed` · `settling` · `converged` · `refused` · `self-rollback`
    phase: String,
    reason: Option<String>,
    /// What the device ran before it switched for `attempt` (the way back).
    attempt: u64,
    prev_release: Option<String>,
    prev_model: Option<String>,
    fetched: Option<FetchInfo>,
    /// A switch for `attempt` has been started and is not yet written down as done. It is saved BEFORE the
    /// first `activate` of the attempt (which puts the new release in history.json), together with the way
    /// back: an agent that dies right after wakes up on a release nobody judged, and this is how it knows.
    #[serde(default)]
    switching: bool,
    /// Unix time the switch for `attempt` was made: a health report written before it is not its answer, and
    /// the wait for the first report counts from here. 0 = not recorded (a file of an older agent).
    #[serde(default)]
    switched_at: f64,
}

pub(super) fn routes() -> Router<App> {
    Router::new()
        .route("/desired", get(list_desired))
        .route("/desired/{device}", get(get_desired).put(put_desired))
        .route("/reports", get(list_reports))
        .route("/reports/{device}", get(get_report).put(put_report))
}

pub(super) fn spawn(rt: &tokio::runtime::Handle, app: &App) {
    if app.cfg.kind != Kind::Drone || app.cfg.hubs.is_empty() || app.cfg.reconcile_ms == 0 {
        return;
    }
    let every = Duration::from_millis(app.cfg.reconcile_ms);
    let (a, b) = (app.clone(), app.clone());
    rt.spawn(async move {
        loop {
            reconcile_tick(&a).await;
            tokio::time::sleep(every).await;
        }
    });
    rt.spawn(async move {
        loop {
            push_report(&b).await;
            tokio::time::sleep(every).await;
        }
    });
    // Parameters apply in flight too: this loop does not wait for the pad, as the one above does.
    let c = app.clone();
    rt.spawn(async move {
        loop {
            c.poll_params().await;
            tokio::time::sleep(every).await;
        }
    });
}

// ───────────────────────── the hub's store ─────────────────────────

impl App {
    fn store_dir(&self, what: &str) -> PathBuf {
        self.cfg.root.join(what)
    }
    /// The record of a device. `Ok(None)` only when there is no file. A file that cannot be read or parsed is an
    /// error that names it, never "none": a hub that took a broken record for an absent one would answer its
    /// drones "nothing desired" and let the next PUT write over what the operator wrote.
    pub(super) fn store_get<T: serde::de::DeserializeOwned>(
        &self,
        what: &str,
        device: &str,
    ) -> Result<Option<T>, String> {
        read_record(&self.store_dir(what).join(format!("{device}.json")), what)
    }
    /// Every record that can be read, by file name, and one line for each file that cannot.
    pub(super) fn store_all<T: serde::de::DeserializeOwned>(
        &self,
        what: &str,
    ) -> (Vec<T>, Vec<String>) {
        let dir = self.store_dir(what);
        let mut names: Vec<std::path::PathBuf> = match std::fs::read_dir(&dir) {
            Ok(d) => d
                .filter_map(|e| e.ok())
                .map(|e| e.path())
                .filter(|p| p.extension().is_some_and(|x| x == "json"))
                .collect(),
            Err(e) if e.kind() == std::io::ErrorKind::NotFound => vec![],
            Err(e) => return (vec![], vec![format!("{what}/ cannot be listed: {e}")]),
        };
        names.sort();
        let (mut records, mut broken) = (vec![], vec![]);
        for p in names {
            match read_record(&p, what) {
                Ok(Some(t)) => records.push(t),
                Ok(None) => {}
                Err(e) => broken.push(e),
            }
        }
        (records, broken)
    }
    /// Says that a record of the store cannot be read: in the log and as an event, once per problem (the
    /// callers are asked again every few seconds by every drone). The file is not touched.
    async fn store_broken(&self, problem: &str) {
        if self.fetch_said.locked().insert(format!("store|{problem}")) {
            self.say(format!("[agent] STORE BROKEN: {problem}")).await;
            self.event(
                "error",
                "state.corrupt",
                format!("the hub's store is broken: {problem}"),
                serde_json::json!({"error": problem}),
            );
        }
    }
    pub(super) fn store_put(&self, what: &str, device: &str, json: &str) -> std::io::Result<()> {
        let dir = self.store_dir(what);
        std::fs::create_dir_all(&dir)?;
        write_atomic(&dir.join(format!("{device}.json")), json.as_bytes())
    }
}

/// One record file. `what` is the store's directory (`desired`, `reports`), the name in the message is
/// relative to the hub's root: where the file is on the hub is the operator's business, not the caller's.
fn read_record<T: serde::de::DeserializeOwned>(
    path: &std::path::Path,
    what: &str,
) -> Result<Option<T>, String> {
    let name = format!(
        "{what}/{}",
        path.file_name()
            .map(|n| n.to_string_lossy().into_owned())
            .unwrap_or_default()
    );
    match std::fs::read_to_string(path) {
        Ok(t) => serde_json::from_str(&t)
            .map(Some)
            .map_err(|e| format!("{name} is corrupt ({e})")),
        Err(e) if e.kind() == std::io::ErrorKind::NotFound => Ok(None),
        Err(e) => Err(format!("{name} cannot be read: {e}")),
    }
}

fn hub_only(app: &App, device: Option<&str>) -> Result<(), Fail> {
    if app.cfg.kind != Kind::Hub {
        return Err(fail(
            StatusCode::NOT_FOUND,
            "only a hub keeps desired states and reports",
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

/// The record inside an envelope that this hub holds, read only for its order (the hub does not trust it; drones check).
fn desired_inside(s: &Signed) -> Result<Desired, String> {
    serde_json::from_str(&s.payload).map_err(|e| format!("not a desired record ({e})"))
}

async fn put_desired(
    State(app): State<App>,
    axum::extract::Path(device): axum::extract::Path<String>,
    Json(env): Json<Signed>,
) -> Result<Json<Signed>, Fail> {
    hub_only(&app, Some(&device))?;
    // A record of a later protocol is not stored: a hub would keep only the part it knows and send that on.
    if let Some(proto) = serde_json::from_str::<serde_json::Value>(&env.payload)
        .ok()
        .and_then(|v| v.get("proto").and_then(|p| p.as_u64()))
    {
        rii_proto::check_record_proto("desired record", proto)
            .map_err(|e| fail(StatusCode::BAD_REQUEST, e))?;
    }
    // A hub keeps no record that the operator did not sign for this device: what it would serve could only be refused.
    let d = trust::open_desired(&env, &app.cfg.operator_keys, &device, &app.cfg.fleet).map_err(
        |e| {
            fail(
                StatusCode::FORBIDDEN,
                format!("this hub stores only what the operator signed for {device}: {e}"),
            )
        },
    )?;
    let kept = {
        let _one = app.store_lock.locked();
        match app
            .store_get::<Signed>("desired", &device)
            .and_then(|c| c.map(|c| desired_inside(&c).map(|d| (c, d))).transpose())
        {
            Err(e) => Err(e),
            Ok(Some((c, cd))) if !d.wins_over(&cd) => Ok((c, cd, false)),
            Ok(_) => {
                app.store_put("desired", &device, &rii_proto::to_json_pretty(&env))
                    .map_err(oops)?;
                Ok((env, d, true))
            }
        }
    };
    // What is stored but cannot be read is something the operator wrote: it is not written over.
    let (winner_env, winner, stored) = match kept {
        Ok(k) => k,
        Err(e) => {
            app.store_broken(&e).await;
            return Err(fail(
                StatusCode::CONFLICT,
                format!(
                    "{e}; this hub stores nothing over it (repair or remove the file on the hub)"
                ),
            ));
        }
    };
    if stored {
        app.event(
            "info",
            "release.desired",
            format!("desired state for {device}: generation {} — release {}, model {} (rollout {}, wave {})", winner.generation, winner.release.as_deref().unwrap_or("—"), winner.model.as_deref().unwrap_or("—"), winner.rollout, winner.wave),
            serde_json::json!({"device": device, "generation": winner.generation, "release": winner.release, "model": winner.model, "rollout": winner.rollout, "wave": winner.wave}),
        );
    }
    Ok(Json(winner_env))
}

async fn get_desired(
    State(app): State<App>,
    axum::extract::Path(device): axum::extract::Path<String>,
) -> Result<Json<Signed>, Fail> {
    hub_only(&app, Some(&device))?;
    match app.store_get::<Signed>("desired", &device) {
        Ok(Some(d)) => Ok(Json(d)),
        Ok(None) => Err(fail(
            StatusCode::NOT_FOUND,
            format!("no desired state for {device}"),
        )),
        Err(e) => {
            app.store_broken(&e).await;
            Err(oops(e))
        }
    }
}

/// Every record that can be read. One file that cannot be must not hide the others from the operator, so it is
/// left out of the list, and said (log, event) every time it is a new problem.
async fn list_desired(State(app): State<App>) -> Result<Json<Vec<Signed>>, Fail> {
    hub_only(&app, None)?;
    let (records, broken) = app.store_all::<Signed>("desired");
    for e in &broken {
        app.store_broken(&format!("{e}; left out of the list"))
            .await;
    }
    Ok(Json(records))
}

async fn put_report(
    State(app): State<App>,
    axum::extract::Path(device): axum::extract::Path<String>,
    Json(env): Json<Signed>,
) -> Result<Json<Signed>, Fail> {
    hub_only(&app, Some(&device))?;
    // Only the key enrolled for this device name speaks for it: not another device, not a hub, not the token alone.
    let r = trust::open_report(&env, &device, app.cfg.enrolled.get(&device).as_deref()).map_err(
        |e| {
            fail(
                StatusCode::FORBIDDEN,
                format!("this hub keeps only reports signed by the device itself: {e}"),
            )
        },
    )?;
    // A report is what the device says now, and it says it again every few seconds: unlike a desired record
    // nobody wrote it by hand, so a broken one is replaced by the next (and said, so it is not silent).
    let (winner, was_broken) = {
        let _one = app.store_lock.locked();
        let (cur, was_broken) = match app.store_get::<Signed>("reports", &device) {
            Ok(c) => (c, None),
            Err(e) => (None, Some(e)),
        };
        // The stored one is judged by its own text; a stored report that is not a good one (a hub's disk was written to) never wins.
        match cur.filter(|c| {
            trust::open_report(c, &device, app.cfg.enrolled.get(&device).as_deref())
                .is_ok_and(|cr| cr.at > r.at)
        }) {
            Some(c) => (c, was_broken),
            None => {
                app.store_put("reports", &device, &rii_proto::to_json_pretty(&env))
                    .map_err(oops)?;
                (env, was_broken)
            }
        }
    };
    if let Some(e) = was_broken {
        app.store_broken(&format!("{e}; replaced by the report just received"))
            .await;
    }
    Ok(Json(winner))
}

async fn get_report(
    State(app): State<App>,
    axum::extract::Path(device): axum::extract::Path<String>,
) -> Result<Json<Signed>, Fail> {
    hub_only(&app, Some(&device))?;
    match app.store_get::<Signed>("reports", &device) {
        Ok(Some(r)) => Ok(Json(r)),
        Ok(None) => Err(fail(
            StatusCode::NOT_FOUND,
            format!("no report from {device}"),
        )),
        Err(e) => {
            app.store_broken(&e).await;
            Err(oops(e))
        }
    }
}

async fn list_reports(State(app): State<App>) -> Result<Json<Vec<Signed>>, Fail> {
    hub_only(&app, None)?;
    let (records, broken) = app.store_all::<Signed>("reports");
    for e in &broken {
        app.store_broken(&format!("{e}; left out of the list"))
            .await;
    }
    Ok(Json(records))
}

// ───────────────────────── the drone's side ─────────────────────────

impl App {
    /// The reconcile progress from the disk. No file is a new device (the default); one that cannot be read or
    /// parsed is an error, never "start from nothing": a device that forgot what it handled would act on an
    /// old generation again, and would not know the way back from a switch that was under way.
    fn rstate(&self) -> Result<RState, String> {
        let p = self.cfg.root.join(RSTATE);
        match std::fs::read_to_string(&p) {
            Ok(t) => serde_json::from_str(&t).map_err(|e| format!("{} is corrupt ({e}); the drone reconciles nothing until the file is repaired or removed", p.display())),
            Err(e) if e.kind() == std::io::ErrorKind::NotFound => Ok(RState::default()),
            Err(e) => Err(format!("cannot read {}: {e}", p.display())),
        }
    }
    fn save_rstate(&self, rs: &RState) -> std::io::Result<()> {
        write_atomic(
            &self.cfg.root.join(RSTATE),
            rii_proto::to_json_pretty(rs).as_bytes(),
        )
        .inspect_err(|e| eprintln!("[agent] cannot write {RSTATE}: {e}"))
    }

    /// The newest desired record any hub holds for this device, asked home hub first. A hub that
    /// answered with an older record, or with none, is sent the winner (read repair). A record counts only when an operator
    /// key signed it for this device and fleet: what a hub (or the network) made up is said once and left out, whatever
    /// generation it carries. The envelope of the winner goes back to the hubs as it came.
    async fn poll_desired(&self) -> Option<Desired> {
        let mut answers: Vec<(&HubRef, Option<(Signed, Desired)>)> = Vec::new();
        let mut unreadable: Option<String> = None;
        for hub in &self.cfg.hubs {
            let r = self
                .http
                .get(format!("{}/desired/{}", hub.url, self.cfg.name))
                .timeout(Duration::from_secs(3))
                .send()
                .await;
            match r {
                Ok(r) if r.status().is_success() => {
                    // A record that is not read is never dropped without a word: the operator wrote it, and the drone
                    // would sit on its old release looking as if nothing was asked of it.
                    let text = r.text().await.unwrap_or_default();
                    let env = match serde_json::from_str::<Signed>(&text) {
                        Ok(v) => v,
                        Err(e) => {
                            let what = if serde_json::from_str::<serde_json::Value>(&text).is_err()
                            {
                                "the answer is not JSON"
                            } else {
                                "the answer is not a signed record"
                            };
                            unreadable = Some(format!(
                                "hub {} holds a record this agent cannot read: {what} ({e})",
                                hub.name
                            ));
                            continue;
                        }
                    };
                    // The signature first: nothing of a record is read as the operator's before it is checked. The version
                    // after it: a record of a later protocol may not have the shape this agent knows, and is not acted on
                    // even where it happens to parse.
                    let proto = serde_json::from_str::<serde_json::Value>(&env.payload)
                        .ok()
                        .and_then(|v| v.get("proto").and_then(|p| p.as_u64()))
                        .unwrap_or(0);
                    if let Err(e) = env.verify(trust::PURPOSE_DESIRED, &self.cfg.operator_keys) {
                        unreadable = Some(format!(
                            "hub {} holds a record this device REFUSES: {e}",
                            hub.name
                        ));
                        continue;
                    }
                    if let Err(e) = rii_proto::check_record_proto("desired record", proto) {
                        unreadable = Some(format!(
                            "hub {} holds a record this agent cannot read: {e}",
                            hub.name
                        ));
                        continue;
                    }
                    // A signed text that is not a record of this agent's shape is the operator's, and unreadable (not refused).
                    if let Err(e) = serde_json::from_str::<Desired>(&env.payload) {
                        unreadable = Some(format!(
                            "hub {} holds a record this agent cannot read: {e}",
                            hub.name
                        ));
                        continue;
                    }
                    match trust::open_desired(
                        &env,
                        &self.cfg.operator_keys,
                        &self.cfg.name,
                        &self.cfg.fleet,
                    ) {
                        Ok(d) => answers.push((hub, Some((env, d)))),
                        Err(e) => {
                            unreadable = Some(format!(
                                "hub {} holds a record this device REFUSES: {e}",
                                hub.name
                            ))
                        }
                    }
                }
                Ok(r) if r.status() == StatusCode::NOT_FOUND => answers.push((hub, None)),
                // A hub that is up and says it cannot serve the record (its file is broken) is not a hub with no
                // record: it is not sent the winner (read repair would be refused), and the drone says why.
                Ok(r) if r.status().is_server_error() => {
                    let status = r.status();
                    let said = r.text().await.unwrap_or_default();
                    unreadable = Some(format!(
                        "hub {} cannot serve the desired record ({status}): {}",
                        hub.name,
                        said.trim()
                    ));
                }
                _ => {}
            }
        }
        if let Some(why) = &unreadable {
            if self.fetch_said.locked().insert(format!("proto|{why}")) {
                self.say(format!("[agent] {why}")).await;
                let (kind, level) = if why.contains("REFUSES") {
                    ("release.desired_refused", "error")
                } else {
                    ("release.desired_unreadable", "warn")
                };
                self.event(level, kind, why.clone(), serde_json::json!({"why": why}));
            }
        }
        *self.unreadable.locked() = unreadable;
        let (_, winner) = answers
            .iter()
            .filter_map(|(_, d)| d.clone())
            .reduce(|a, b| if b.1.wins_over(&a.1) { b } else { a })?;
        let winner_env = answers
            .iter()
            .filter_map(|(_, d)| d.as_ref())
            .find(|(_, d)| *d == winner)
            .map(|(e, _)| e.clone())?;
        for (hub, d) in &answers {
            if d.as_ref().is_none_or(|(_, d)| winner.wins_over(d)) {
                let put = self
                    .http
                    .put(format!("{}/desired/{}", hub.url, self.cfg.name))
                    .json(&winner_env)
                    .timeout(Duration::from_secs(3))
                    .send()
                    .await;
                if put.is_ok_and(|r| r.status().is_success()) {
                    self.say(format!(
                        "[agent] desired generation {} carried to {} (it had {})",
                        winner.generation,
                        hub.name,
                        d.as_ref()
                            .map(|(_, d)| d.generation.to_string())
                            .unwrap_or_else(|| "none".into())
                    ))
                    .await;
                    self.event(
                        "info",
                        "release.desired_carried",
                        format!(
                            "desired generation {} carried to hub {}",
                            winner.generation, hub.name
                        ),
                        serde_json::json!({"hub": hub.name, "generation": winner.generation}),
                    );
                }
            }
        }
        Some(winner)
    }

    /// The payload's latest health report, when it was written under what runs now. With `since` (unix time of a
    /// switch; 0 = any): only a report written at or after the switch, by the file's time, so one that was left
    /// from before it cannot pass for the answer to it. (A switch also removes health.json, but a payload that is
    /// still running may write its last report after that.)
    fn current_health(&self, release: Option<&String>, since: f64) -> Option<Health> {
        let path = self.work().join("health.json");
        let h: Health = serde_json::from_str(&std::fs::read_to_string(&path).ok()?).ok()?;
        if !(h.release.is_some() && h.release.as_ref() == release) {
            return None;
        }
        if since > 0.0 {
            let written = std::fs::metadata(&path)
                .and_then(|m| m.modified())
                .ok()?
                .duration_since(UNIX_EPOCH)
                .map(|d| d.as_secs_f64())
                .unwrap_or(0.0);
            // File times are coarse (a clock tick): a second of slack, no more.
            if written + 1.0 < since {
                return None;
            }
        }
        Some(h)
    }
}

/// How the reconcile loop reads a refusal of the switch it asked for.
///
/// A `409` is retried on the next tick, and that is right for every `409` this loop can get: the drone is not on the
/// pad (`AIRBORNE`, "not docked"), the release history changed while the way back was being prepared, or the agent's
/// own state files cannot be read (the operator repairs them and the drone goes on by itself; the reason is in the
/// report meanwhile). The `409`s that stay for good ("no release to roll back from", "never current", "no previous
/// release", "no longer on the disk", "no hub to fetch from") come only from a command somebody gave by hand: this
/// loop rolls back only to a release that is in the history and whose folder is on the disk, and it runs only on an
/// agent that has hubs. If a new `409` is added to what the loop calls, and it can last, give it another status.
fn goto_failure(f: &Fail) -> &'static str {
    match f.0 {
        StatusCode::BAD_GATEWAY | StatusCode::CONFLICT => "transient",
        StatusCode::UNPROCESSABLE_ENTITY | StatusCode::BAD_REQUEST => "refused",
        _ => "start-failed",
    }
}

/// What this device is (detected once, plus what the operator set).
async fn my_facts(app: &App) -> rii_proto::Facts {
    let (pixi, root) = (app.cfg.pixi.clone(), app.cfg.root.clone());
    tokio::task::spawn_blocking(move || crate::facts::current(&pixi, &root))
        .await
        .unwrap_or_default()
}

/// The report of this device now, from the state and the persisted reconcile progress.
async fn make_report(app: &App) -> Report {
    let st = app.state().await;
    let (rs, rs_error) = match app.rstate() {
        Ok(rs) => (rs, None),
        Err(e) => (RState::default(), Some(e)),
    };
    let seen_gen = rs.seen.as_ref().map(|d| d.generation).unwrap_or(0);
    // A record this agent cannot read is something the operator wrote that it has not made so.
    let unreadable = app.unreadable.locked().clone();
    let state = if st.error.is_some() || rs_error.is_some() {
        "broken".to_string()
    } else if app.installing.load(Ordering::SeqCst) {
        "installing".to_string()
    } else if unreadable.is_some()
        && (rs.seen.is_none()
            || rs.phase.is_empty()
            || rs.phase == "converged"
            || rs.phase == "idle")
    {
        "pending".to_string()
    } else if rs.seen.is_none() {
        "idle".to_string()
    } else if seen_gen > rs.handled && rs.phase != "fetch-failed" {
        "pending".to_string()
    } else if rs.phase.is_empty() {
        "idle".to_string()
    } else {
        rs.phase.clone()
    };
    Report {
        proto: rii_proto::RECORD_PROTO,
        device: app.cfg.name.clone(),
        at: now(),
        generation: rs.handled,
        seen_generation: seen_gen,
        health: app.current_health(st.release.as_ref(), 0.0),
        release_sha256: st
            .release
            .as_ref()
            .and_then(|r| app.recorded_sha("releases", r)),
        model_sha256: st
            .model
            .as_ref()
            .and_then(|m| app.recorded_sha("models", m)),
        release: st.release,
        model: st.model,
        state,
        reason: rs_error.or(unreadable).or(rs.reason.clone()).or(st.error),
        docked: st.docked,
        running: st.running,
        fetched: rs.fetched,
        facts: Some(my_facts(app).await),
    }
}

async fn push_report(app: &App) {
    let r = trust::sign_report(&make_report(app).await, &app.identity);
    for hub in &app.cfg.hubs {
        let _ = app
            .http
            .put(format!("{}/reports/{}", hub.url, app.cfg.name))
            .json(&r)
            .timeout(Duration::from_secs(3))
            .send()
            .await;
    }
}

/// One step of reconciling: judge what a switch just did, look for a newer desired state, act on it.
pub(super) async fn reconcile_tick(app: &App) {
    let Ok(_one) = app.reconcile_lock.try_lock() else {
        return;
    };
    let mut st = app.state().await;
    if st.error.is_some() {
        return;
    }
    let mut rs = match app.rstate() {
        Ok(rs) => rs,
        Err(e) => {
            // Said once, not every tick; the report says it to the hubs all the time (`broken`).
            if app.fetch_said.locked().insert(format!("{RSTATE}|{e}")) {
                app.say(format!("[agent] STATE BROKEN, nothing is reconciled: {e}"))
                    .await;
                app.event(
                    "error",
                    "state.corrupt",
                    format!("the reconcile progress is broken, nothing is reconciled: {e}"),
                    serde_json::json!({"error": e}),
                );
            }
            return;
        }
    };
    if rs.phase == "settling" {
        settle(app, &mut rs, &st).await;
        let _ = app.save_rstate(&rs);
        st = app.state().await;
    }

    if !may_switch(&st) {
        // Airborne: nothing is asked, nothing is fetched, nothing is switched.
        return;
    }
    if let Some(d) = app.poll_desired().await {
        if rs.seen.as_ref().is_none_or(|s| d.wins_over(s)) {
            app.say(format!(
                "[agent] desired state, generation {}: release {}, model {} (rollout {}, wave {})",
                d.generation,
                d.release.as_deref().unwrap_or("—"),
                d.model.as_deref().unwrap_or("—"),
                d.rollout,
                d.wave
            ))
            .await;
            app.event(
                "info",
                "release.desired",
                format!("desired generation {}: release {}, model {} (rollout {}, wave {})", d.generation, d.release.as_deref().unwrap_or("—"), d.model.as_deref().unwrap_or("—"), d.rollout, d.wave),
                serde_json::json!({"generation": d.generation, "release": d.release, "model": d.model, "rollout": d.rollout, "wave": d.wave}),
            );
            rs.seen = Some(d);
            let _ = app.save_rstate(&rs);
        }
    }
    let Some(d) = rs.seen.clone() else { return };
    if d.generation <= rs.handled {
        return;
    }
    // An order that is no longer good in time is not carried out late (a switch already under way is finished).
    if !rs.switching {
        if let Some(why) = trust::expired(&d, now()) {
            rs.handled = d.generation;
            rs.phase = "refused".into();
            rs.reason = Some(why.clone());
            app.say(format!(
                "[agent] generation {}: refused, {why}",
                d.generation
            ))
            .await;
            app.event(
                "warn",
                "release.expired",
                format!("generation {}: refused, {why}", d.generation),
                serde_json::json!({"generation": d.generation, "why": why}),
            );
            let _ = app.save_rstate(&rs);
            return;
        }
    }
    apply(app, &mut rs, &d, &st).await;
    let _ = app.save_rstate(&rs);
}

/// Makes desired record `d` so.
async fn apply(app: &App, rs: &mut RState, d: &Desired, st: &DeviceState) {
    // The release that runs is the one the record means only when the whole hash agrees: two archives can share the 16
    // characters of an id, and the folder on the disk is named by those.
    let want_release = d.release.clone().filter(|r| {
        st.release.as_ref() != Some(r) || app.recorded_sha("releases", r) != d.release_sha256
    });
    let mut collision: Option<String> = None;
    if let (Some(r), Some(sha)) = (&want_release, &d.release_sha256) {
        if app.cfg.root.join("releases").join(r).exists() {
            if let Err(f) = app.check_release_sha(r, sha) {
                collision = Some(f.1);
            }
        }
    }
    if let (Some(m), Some(sha)) = (&d.model, &d.model_sha256) {
        if app.recorded_sha("models", m).is_some_and(|h| h != *sha) {
            collision = Some(format!("REFUSED: model {m} on this device is another file than the one the record names (they share the 16 characters of the id)"));
        }
    }
    if let Some(why) = collision {
        rs.handled = d.generation;
        rs.phase = "refused".into();
        rs.reason = Some(why.clone());
        app.say(format!("[agent] generation {}: {why}", d.generation))
            .await;
        app.event(
            "error",
            "release.reconcile",
            format!("generation {}: refused — {why}", d.generation),
            serde_json::json!({"generation": d.generation, "result": "refused", "why": why}),
        );
        return;
    }
    // The compatibility gate, on the device: a record that asks for a release this device cannot run is
    // refused before anything is fetched or written, whatever the CLI checked (docs/rii.md).
    if let (Some(req), Some(_)) = (&d.requires, &want_release) {
        let facts = my_facts(app).await;
        let unmet = req.unmet(Some(&facts));
        if !unmet.is_empty() {
            let why = format!("held: {}", unmet.join("; "));
            rs.handled = d.generation;
            rs.phase = "held".into();
            rs.reason = Some(why.clone());
            app.say(format!(
                "[agent] generation {}: {why}; nothing was fetched",
                d.generation
            ))
            .await;
            app.event("warn", "device.held", format!("generation {}: {why}", d.generation), serde_json::json!({"generation": d.generation, "release": d.release, "unmet": unmet}));
            return;
        }
    }
    if let Some(sc) = &d.scenario {
        // The scenario is part of the record: a drone that could not write it must not call the record done, or it
        // would fly on the old scenario while the hub counts it converged. Not handled, retried on the next tick.
        if let Err(e) = write_atomic(
            &app.work().join("scenario.json"),
            rii_proto::to_json_pretty(sc).as_bytes(),
        ) {
            let why = format!("cannot write scenario.json: {e}");
            if rs.reason.as_deref() != Some(why.as_str()) {
                app.say(format!(
                    "[agent] generation {}: {why}; will retry",
                    d.generation
                ))
                .await;
                app.event(
                    "warn",
                    "release.reconcile",
                    format!(
                        "generation {}: not done yet, will retry — {why}",
                        d.generation
                    ),
                    serde_json::json!({"generation": d.generation, "result": "retry", "why": why}),
                );
            }
            rs.phase = "fetch-failed".into();
            rs.reason = Some(why);
            return;
        }
    }
    // NO_MODEL asks for "no model at all"; it is already so when the device has none.
    let want_model = d.model.clone().filter(|m| {
        if m == rii_proto::NO_MODEL {
            st.model.is_some()
        } else {
            st.model.as_ref() != Some(m)
        }
    });
    if want_release.is_none() && want_model.is_none() {
        rs.handled = d.generation;
        rs.reason = None;
        if rs.switching && rs.attempt == d.generation {
            // An earlier run of this agent started the switch and died before it wrote down that it was done:
            // the device is already on the desired release, but nobody has judged it. Judge it now, with the way
            // back the switch had written down; this is not "already on the desired state".
            rs.switching = false;
            rs.phase = "settling".into();
            app.say(format!("[agent] generation {}: the switch was under way when the agent stopped; judging the release it runs now", d.generation)).await;
            app.event("warn", "release.reconcile", format!("generation {}: the switch was under way when the agent stopped; judging the release it runs now", d.generation), serde_json::json!({"generation": d.generation, "result": "resumed"}));
            return;
        }
        rs.phase = "converged".into();
        // `fetched` stays: it says where the release that is running came from, and nothing was fetched now.
        app.say(format!(
            "[agent] generation {}: already on the desired release and model",
            d.generation
        ))
        .await;
        app.event(
            "info",
            "release.reconcile",
            format!(
                "generation {}: already on the desired state, nothing to do",
                d.generation
            ),
            serde_json::json!({"generation": d.generation, "result": "unchanged"}),
        );
        return;
    }
    let first_try = rs.attempt != d.generation;
    if first_try {
        // First try for this generation: remember the way back (a retry after a failed fetch keeps it), and say so.
        // A retry (every tick while a hub cannot serve) is quiet; it says "not done yet" once.
        rs.attempt = d.generation;
        rs.prev_release = st.release.clone();
        rs.prev_model = st.model.clone();
        rs.fetched = None;
        app.say(format!(
            "[agent] reconciling to generation {}: release {} → {}, model {} → {}",
            d.generation,
            st.release.as_deref().unwrap_or("—"),
            d.release.as_deref().unwrap_or("—"),
            st.model.as_deref().unwrap_or("—"),
            d.model.as_deref().unwrap_or("—")
        ))
        .await;
        app.event(
            "info",
            "release.reconcile",
            format!("generation {}: switching to release {}, model {}", d.generation, d.release.as_deref().unwrap_or("(same)"), d.model.as_deref().unwrap_or("(same)")),
            serde_json::json!({"generation": d.generation, "from_release": st.release, "from_model": st.model, "release": d.release, "model": d.model}),
        );
    }
    // The way back goes to the disk before anything is switched. Saved once per attempt: a retry (a hub that
    // cannot serve) writes nothing.
    if first_try || !rs.switching {
        rs.switching = true;
        rs.switched_at = now();
        if let Err(e) = app.save_rstate(rs) {
            // Without the way back on the disk nothing is switched; the next tick tries again.
            let why = format!("cannot write {RSTATE}: {e}");
            rs.switching = false;
            rs.phase = "fetch-failed".into();
            rs.reason = Some(why.clone());
            app.event(
                "warn",
                "release.reconcile",
                format!(
                    "generation {}: not done yet, will retry — {why}",
                    d.generation
                ),
                serde_json::json!({"generation": d.generation, "result": "retry", "why": why}),
            );
            return;
        }
    }
    // Taken before the switch: a report the new payload writes at once must not look older than it.
    let switched_at = now();
    *app.last_fetch.locked() = None;
    let mut result: Result<(), Fail> = Ok(());
    if let Some(r) = want_release {
        let h = app.history("history.json").unwrap_or_default();
        result = if h.contains(&r)
            && app
                .cfg
                .root
                .join("releases")
                .join(&r)
                .join("pixi.toml")
                .exists()
        {
            do_rollback(app, Some(r), true).await
        } else {
            do_install(
                app,
                "releases",
                r,
                d.release_sha256.as_deref().unwrap_or_default(),
            )
            .await
        };
    }
    if let (Ok(()), Some(m)) = (&result, want_model) {
        let h = app.history("model-history.json").unwrap_or_default();
        result = if m == rii_proto::NO_MODEL {
            do_models_clear(app).await
        } else if h.contains(&m) {
            do_models_rollback(app, Some(m)).await
        } else {
            do_install(
                app,
                "models",
                m,
                d.model_sha256.as_deref().unwrap_or_default(),
            )
            .await
        };
    }
    match result {
        Ok(()) => {
            rs.switching = false;
            // The wait for the first report counts from the switch itself, not from before the install.
            rs.switched_at = switched_at.max(*app.activated_at.locked());
            rs.handled = d.generation;
            rs.phase = "settling".into();
            rs.reason = None;
            if let Some(f) = app.last_fetch.locked().clone() {
                rs.fetched = Some(f);
            }
        }
        Err(f) => {
            let kind = goto_failure(&f);
            let first = f.1.lines().next().unwrap_or("").to_string();
            match kind {
                "transient" => {
                    // A hub that could not serve, a state that is busy: try again on the next tick.
                    if rs.reason.as_deref() != Some(first.as_str()) {
                        app.event("warn", "release.reconcile", format!("generation {}: not done yet, will retry — {first}", d.generation), serde_json::json!({"generation": d.generation, "result": "retry", "why": first}));
                    }
                    rs.phase = "fetch-failed".into();
                    rs.reason = Some(first);
                }
                "refused" => {
                    rs.switching = false;
                    rs.handled = d.generation;
                    rs.phase = "refused".into();
                    rs.reason = Some(f.1.clone());
                    app.event(
                        "error",
                        "release.reconcile",
                        format!("generation {}: refused — {first}", d.generation),
                        serde_json::json!({"generation": d.generation, "result": "refused"}),
                    );
                }
                _ => {
                    // activate() has put the previous release back already.
                    rs.switching = false;
                    rs.handled = d.generation;
                    rs.phase = "self-rollback".into();
                    rs.reason = Some(f.1.clone());
                    app.event("warn", "rollback.self", format!("generation {}: the new release did not start; the device went back on its own — {first}", d.generation), serde_json::json!({"generation": d.generation, "why": first}));
                }
            }
        }
    }
}

/// After a switch: waits for the first health report under the new release and holds it to the gate. A report
/// must be newer than the switch; one that does not come within the gate's time (`settle_seconds`) is a failure
/// too, so a payload that never reports cannot keep a device in `settling` for good. A record without a gate is
/// settled all the same (the way back of a rollout is such a record) but the report says it was not judged.
async fn settle(app: &App, rs: &mut RState, st: &DeviceState) {
    let Some(d) = rs.seen.clone().filter(|d| d.generation == rs.handled) else {
        rs.phase = "converged".into();
        return;
    };
    if rs.switched_at <= 0.0 {
        rs.switched_at = now(); // a file of an older agent: the wait counts from now
    }
    let limit = d
        .gate
        .as_ref()
        .and_then(|g| g.settle_seconds)
        .unwrap_or(SETTLE_SECONDS);
    let late = now() - rs.switched_at > limit as f64;
    let mut judged = true;
    let why = if !st.running && st.docked {
        return; // stopped on purpose: nothing to judge
    } else if !st.running {
        Some(format!(
            "the new payload is not running ({})",
            app.starts
                .locked()
                .last_exit
                .clone()
                .unwrap_or_else(|| "it never came up".into())
        ))
    } else {
        // A model switch restarts nothing: its report must name the new model.
        let report = app
            .current_health(st.release.as_ref(), rs.switched_at)
            .filter(|h| {
                d.model
                    .as_ref()
                    .is_none_or(|m| h.model == (m != rii_proto::NO_MODEL).then(|| m.clone()))
            });
        match (report, &d.gate) {
            (None, _) if !late => return,
            (None, Some(_)) => Some(format!(
                "no health report from the new payload within {limit} s of the switch"
            )),
            (None, None) => {
                judged = false;
                None
            }
            (Some(h), Some(g)) => evaluate(&h.numbers, &g.bounds, &g.require)
                .red
                .map(|r| format!("its health is red under the new release: {r}")),
            (Some(_), None) => {
                judged = false;
                None
            }
        }
    };
    let Some(why) = why else {
        rs.phase = "converged".into();
        if judged {
            rs.reason = None;
            app.event(
                "info",
                "release.reconcile",
                format!("generation {}: converged, health is green", d.generation),
                serde_json::json!({"generation": d.generation, "result": "converged"}),
            );
        } else {
            let note = "no gate in the record: the health was not held to any bound";
            rs.reason = Some(note.into());
            app.say(format!(
                "[agent] generation {}: converged, but {note}",
                d.generation
            ))
            .await;
            app.event("warn", "release.reconcile", format!("generation {}: converged, but {note}", d.generation), serde_json::json!({"generation": d.generation, "result": "converged", "judged": false}));
        }
        return;
    };
    if st.running && !st.docked {
        return; // red, but in the air: it goes back when it lands
    }
    self_rollback(app, rs, &d, &why).await;
}

/// The device protects itself: back to what it ran before this generation.
async fn self_rollback(app: &App, rs: &mut RState, d: &Desired, why: &str) {
    let mut notes: Vec<String> = Vec::new();
    let st = app.state().await;
    if let Some(prev) = rs
        .prev_release
        .clone()
        .filter(|p| st.release.as_ref() != Some(p))
    {
        if let Err(e) = do_rollback(app, Some(prev.clone()), true).await {
            if e.1.starts_with(crate::AIRBORNE) {
                // It took off again before the way back could be taken: the way back waits for the next landing.
                app.say(format!("[agent] generation {}: {why}; the way back to release {prev} waits for the next landing", d.generation)).await;
                rs.phase = "settling".into();
                return;
            }
            notes.push(format!("could not go back to release {prev}: {}", e.1));
        }
    }
    if let Some(prev) = rs
        .prev_model
        .clone()
        .filter(|p| st.model.as_ref() != Some(p))
    {
        if let Err(e) = do_models_rollback(app, Some(prev.clone())).await {
            notes.push(format!("could not go back to model {prev}: {}", e.1));
        }
    } else if rs.prev_model.is_none() && st.model.is_some() && d.model.is_some() {
        // No model before: going back means running without one.
        if let Err(e) = do_models_clear(app).await {
            notes.push(format!("could not go back to no model: {}", e.1));
        }
    }
    rs.phase = "self-rollback".into();
    let reason = format!(
        "{why}; back on release {}{}",
        rs.prev_release.as_deref().unwrap_or("—"),
        if notes.is_empty() {
            String::new()
        } else {
            format!(" ({})", notes.join("; "))
        }
    );
    app.say(format!("[agent] generation {}: {reason}", d.generation))
        .await;
    app.event("warn", "rollback.self", format!("generation {}: {reason}", d.generation), serde_json::json!({"generation": d.generation, "why": why, "to_release": rs.prev_release, "to_model": rs.prev_model}));
    rs.reason = Some(reason);
}
