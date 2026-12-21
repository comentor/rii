//! rii-ui — mission control of the mini fleet manager: ONE local page (map, devices, rollouts,
//! logs, the rii CLI) served on 127.0.0.1, with live updates over SSE. No network at run time: the
//! page, its script and its styles are inside this binary.
//!
//! Two planes, shown apart on the page:
//! - the fleet plane: the rii agents over HTTP (`/state`, `/health`, `/events`, `/logs`) and the
//!   rollout records rii writes to `rollouts/`;
//! - the flight plane: where the drones are and what they do (docs/telemetry.md) — a replay of a
//!   twin run (`--replay DIR`), or Zenoh (`--zenoh`, a build with the `zenoh` feature).

mod agents;
mod bus;
mod pull;
mod replay;
mod rollouts;
mod site;
mod term;
#[cfg(feature = "zenoh")]
mod zsrc;

use anyhow::{bail, Context, Result};
use axum::extract::{Path as UrlPath, Request, State};
use axum::http::{header, HeaderMap, Method, StatusCode};
use axum::middleware::Next;
use axum::response::sse::{Event, KeepAlive, Sse};
use axum::response::{IntoResponse, Response};
use axum::routing::{get, post};
use axum::{Json, Router};
use bus::Bus;
use clap::Parser;
use rii_proto::Bound;
use serde_json::{json, Value};
use std::collections::BTreeMap;
use std::convert::Infallible;
use std::net::SocketAddr;
use std::path::{Path, PathBuf};
use std::sync::Arc;
use tokio::sync::broadcast::error::RecvError;

/// Mission control for the rii fleet: one local web page.
#[derive(Parser, Debug)]
#[command(version)]
struct Args {
    /// Where to listen; a loopback address only
    #[arg(long, default_value = "127.0.0.1:7800")]
    listen: SocketAddr,
    /// The folder the fleet file, the site and the rollout records are taken relative to (the fleet's own folder)
    #[arg(long, default_value = ".")]
    root: PathBuf,
    /// The repository root: the terminal runs rii there, and project paths (payloads/brain-px4) are taken relative
    /// to it. Default: --root. The box's mission control has a --root of its own (out/box-fleet).
    #[arg(long)]
    repo: Option<PathBuf>,
    /// Which mission control this is: `local` (six local agents, the real brain on kinematic bodies, a twin replay) or `box` (the box's agents,
    /// the real brain flying PX4 in Gazebo): the action buttons, the header and the rollout timeouts follow it
    #[arg(long, value_enum, default_value = "local")]
    profile: term::Profile,
    /// The fleet registry
    #[arg(long, env = "RII_FLEET", default_value = "fleet.toml")]
    fleet: PathBuf,
    /// The patrol site folder (site.json and its rasters)
    #[arg(long, env = "RII_SITE", default_value = twin::DEFAULT_SITE)]
    site: PathBuf,
    /// The fleet's health bounds, shown next to every number
    #[arg(long, default_value = "payloads/fleet-policy.toml")]
    policy: PathBuf,
    /// The rii binary the terminal runs (default: next to this one)
    #[arg(long)]
    rii: Option<PathBuf>,
    /// Flight plane: replay this twin run (a folder with trace.jsonl, as `twin --out` writes it)
    #[arg(long)]
    replay: Option<PathBuf>,
    /// Replay speed: 1 = real time
    #[arg(long, default_value_t = 1.0)]
    speed: f64,
    /// Flight plane: subscribe to rii/telemetry/* and rii/event/* over Zenoh
    #[arg(long)]
    zenoh: bool,
    /// Zenoh endpoints to connect to (e.g. tcp/127.0.0.1:7447)
    #[arg(long = "zenoh-connect")]
    zenoh_connect: Vec<String>,
    /// Zenoh's own defaults: listen on every interface and scout the LAN by multicast. Only with the fleet's certificate
    /// (RII_TLS, the certificate named `ui`): then every link is mutual TLS. Without this the page listens on 127.0.0.1 only.
    #[arg(long, env = "RII_ZENOH_OPEN")]
    zenoh_open: bool,
    /// The freshness target T, seconds: the header shows the share of the area seen within T
    /// (default: the brain's own promise, fresh_t of the run)
    #[arg(long)]
    fresh_target: Option<f64>,
    /// Do not talk to the fleet's agents (a replay alone)
    #[arg(long)]
    no_fleet: bool,
    /// Serve the page from this folder instead of the copy inside the binary (to work on the page)
    #[arg(long)]
    web_dir: Option<PathBuf>,
    /// Open the page in the browser
    #[arg(long)]
    open: bool,
}

#[derive(Clone)]
struct AppState {
    bus: Arc<Bus>,
    term: Arc<term::Term>,
    replay: Option<Arc<replay::Ctl>>,
    site: Arc<String>,
    /// The orthophoto of the site (site.json `ortho.file` next to it), when there is one.
    ortho: Option<Arc<Vec<u8>>>,
    web_dir: Option<PathBuf>,
    /// Host header values this server answers to (DNS rebinding guard).
    hosts: Arc<Vec<String>>,
    /// The agents, when the fleet plane is on (for `/api/system/{device}`).
    fleet: Option<Arc<rii::Fleet>>,
}

#[derive(serde::Deserialize, Default)]
struct PolicyFile {
    #[serde(default)]
    health: BTreeMap<String, Bound>,
}

fn load_bounds(path: &Path) -> BTreeMap<String, Bound> {
    match std::fs::read_to_string(path)
        .map_err(anyhow::Error::from)
        .and_then(|t| toml::from_str::<PolicyFile>(&t).map_err(anyhow::Error::from))
    {
        Ok(p) => p.health,
        Err(e) => {
            eprintln!(
                "rii-ui: no health bounds from {} ({e}); numbers are shown without bounds",
                path.display()
            );
            BTreeMap::new()
        }
    }
}

fn rel(root: &Path, p: &Path) -> PathBuf {
    if p.is_absolute() {
        p.to_path_buf()
    } else {
        root.join(p)
    }
}

/// A path for the page: relative to the root when it lies inside it.
fn shown(root: &Path, p: &Path) -> String {
    p.strip_prefix(root)
        .map(|r| r.display().to_string())
        .unwrap_or_else(|_| p.display().to_string())
}

#[tokio::main]
async fn main() {
    if let Err(e) = run(Args::parse()).await {
        eprintln!("rii-ui: {e:#}");
        std::process::exit(1);
    }
}

async fn run(a: Args) -> Result<()> {
    if !a.listen.ip().is_loopback() {
        bail!("--listen {} is not a loopback address: this page runs commands on the fleet, it stays on this machine", a.listen);
    }
    let root = std::fs::canonicalize(&a.root)
        .with_context(|| format!("no root folder {}", a.root.display()))?;
    let repo = match &a.repo {
        Some(r) => std::fs::canonicalize(r)
            .with_context(|| format!("no repository folder {}", r.display()))?,
        None => root.clone(),
    };
    let fleet_path = rel(&root, &a.fleet);
    let site_dir = rel(&root, &a.site);
    // Folders of this machine never reach the page: the repository and the root become relative, the home folder `~`.
    let (repo_s, root_s) = (
        repo.to_string_lossy().into_owned(),
        root.to_string_lossy().into_owned(),
    );
    let state_s = fleet_path
        .parent()
        .map(|p| p.to_string_lossy().into_owned());
    bus::set_tidy(bus::Tidy::new(
        std::env::var("HOME").ok().as_deref(),
        &[&repo_s, &root_s],
        state_s.as_deref(),
    ));
    let bounds = load_bounds(&rel(&repo, &a.policy));
    let site = twin::load_site(&site_dir)
        .map_err(|e| anyhow::anyhow!("the site {}: {e}", site_dir.display()))?;
    let site_json = site::describe(&site, &site_dir)?;
    let ortho = site::ortho(&site_dir).map(Arc::new);
    // The page's freshness target: the one on the command line, else the site's own (Nanaimo: every sector within 20 min).
    let fresh_target = a.fresh_target.or_else(|| site::fresh_target(&site_dir));

    // The registry: the devices the page shows, and the nodes the terminal accepts.
    let (devices, tls_env) = agents::read_registry(&fleet_path)?;
    // The page is a client of the fleet with the certificate named `ui`, which the agents let only read.
    let tls = match rii_tls::Tls::from_env(&tls_env, rii_tls::UI) {
        Ok(t) => Some(t),
        Err(e) => {
            if !a.no_fleet {
                eprintln!("rii-ui: {e:#} — the fleet plane is off (or run through `pixi run ui`)");
            }
            None
        }
    };
    let fleet_on = !a.no_fleet && tls.is_some();

    let rii_bin = a.rii.clone().unwrap_or_else(|| {
        let me = std::env::current_exe()
            .ok()
            .and_then(|p| p.parent().map(|d| d.join("rii")));
        me.filter(|p| p.exists())
            .unwrap_or_else(|| repo.join("fleet/target/release/rii"))
    });

    let flight = if a.replay.is_some() {
        "replay"
    } else if a.zenoh {
        "zenoh"
    } else {
        "none"
    };
    let presets: Vec<Value> = a.profile.presets().iter().map(|p| json!({"id": p.id, "group": p.group, "label": p.label, "line": p.line, "expect": p.expect, "kind": p.kind, "tip": p.tip, "action": p.action})).collect();
    let a_profile = a.profile;
    let info = json!({
        "title": "rii mission control",
        "version": env!("CARGO_PKG_VERSION"),
        "devices": devices.iter().map(|d| json!({"name": d.name, "kind": d.kind.to_string(), "index": d.index, "url": d.url})).collect::<Vec<_>>(),
        "bounds": bounds,
        "profile": a.profile.name(),
        // A running rollout whose record has not changed for this long (and whose rii the page did not start, or which is gone)
        // is shown as interrupted, unless the release's own timeouts say it may take longer.
        "stale_after_s": match a.profile { term::Profile::Local => 240, term::Profile::Box => 3000 },
        "presets": presets,
        "live": {"group": term::LIVE_GROUP, "host": term::box_host().unwrap_or_default(), "actions": term::LIVE.iter().filter(|a| a.available(a_profile)).map(|a| json!({"id": a.id, "label": a.label, "tip": a.tip, "confirm": a.confirm, "needs_box": a.what.needs_box()})).collect::<Vec<_>>()},
        "sources": {
            "fleet": if fleet_on { "agents" } else { "off" },
            "fleet_registry": shown(&root, &fleet_path),
            "flight": flight,
            "replay": a.replay.as_ref().map(|p| shown(&root, &rel(&root, p))),
        },
        "fresh_target": fresh_target,
        "rii": shown(&root, &rii_bin),
        // The folder the site was loaded from (--site / RII_SITE), for the tooltip of the site name.
        "site_dir": shown(&root, &site_dir),
        // Said in the intro of the terminal when the command-line tool is not built (checked once, here).
        "rii_missing": term::rii_missing(&rii_bin),
    });
    if let Some(why) = term::rii_missing(&rii_bin) {
        eprintln!("rii-ui: {why} (the terminal's commands need it; the page itself works)");
    }
    let bus = Arc::new(Bus::new(info));

    let mut env: Vec<(String, String)> = vec![
        ("RII_FLEET".into(), fleet_path.display().to_string()),
        ("RII_SITE".into(), site_dir.display().to_string()),
    ];
    if let Ok(t) = std::env::var("RII_TWIN") {
        env.push(("RII_TWIN".into(), t));
    }
    let term = Arc::new(term::Term::new(
        term::TermCfg {
            rii: rii_bin,
            root: repo.clone(),
            profile: a.profile,
            env,
            nodes: devices.iter().map(|d| d.name.clone()).collect(),
            box_script: repo.join("scripts/fleet-box.sh"),
            ssh: "ssh".into(),
            host: term::box_host().unwrap_or_default(),
        },
        bus.clone(),
    ));

    let mut fleet_ref = None;
    if let Some(fleet_tls) = tls.clone().filter(|_| fleet_on) {
        // The page only reads: it needs the operator's PUBLIC keys (RII_OPERATOR_KEYS) to tell the records the operator signed from
        // what a hub made up, and the device keys of the fleet file to tell a device's own report from another's.
        let fleet_name = rii_proto::trust::fleet_name_in(
            &std::fs::read_to_string(&fleet_path).unwrap_or_default(),
        );
        let fleet = Arc::new(
            rii::Fleet::new(
                fleet_path.parent().unwrap_or(&root).to_path_buf(),
                devices.clone(),
                fleet_tls.clone(),
            )?
            .with_fleet_name(&fleet_name)
            .with_trust_from_env("RII_OPERATOR_KEY")?,
        );
        agents::spawn(bus.clone(), fleet.clone(), fleet_tls, bounds.clone())?;
        pull::spawn(bus.clone(), fleet.clone());
        rollouts::spawn(
            bus.clone(),
            fleet_path.parent().unwrap_or(&root).join("rollouts"),
        );
        fleet_ref = Some(fleet);
    }

    let mut replay_ctl = None;
    if let Some(dir) = &a.replay {
        let dir = rel(&root, dir);
        let run =
            replay::Run::load(&dir).with_context(|| format!("cannot replay {}", dir.display()))?;
        let ctl = Arc::new(replay::Ctl::new(a.speed));
        let label = shown(&root, &dir);
        tokio::spawn(replay::play(
            bus.clone(),
            site.clone(),
            run,
            bounds.clone(),
            ctl.clone(),
            label,
            fresh_target,
        ));
        replay_ctl = Some(ctl);
    } else if a.zenoh {
        #[cfg(feature = "zenoh")]
        {
            let (bus, site, ep, open, target, op) = (
                bus.clone(),
                site.clone(),
                a.zenoh_connect.clone(),
                a.zenoh_open,
                fresh_target,
                twin::site_operating_point(&site_dir),
            );
            let names: Vec<String> = devices.iter().map(|d| d.name.clone()).collect();
            let hubs: Vec<String> = devices
                .iter()
                .filter(|d| d.kind == rii_proto::Kind::Hub)
                .map(|d| d.name.clone())
                .collect();
            let zt = tls
                .clone()
                .map(|t| (t, rii_tls::zenoh::access_control("rii", &names, &hubs)));
            tokio::spawn(async move {
                if let Err(e) = zsrc::run(bus.clone(), site, ep, open, zt, target, op).await {
                    eprintln!("rii-ui: zenoh: {e:#}");
                    bus.log(bus::entry(
                        bus::now(),
                        "fleet",
                        "error",
                        "ui.zenoh",
                        format!("the Zenoh source stopped: {e:#}"),
                        "ui",
                    ));
                }
            });
        }
        #[cfg(not(feature = "zenoh"))]
        bail!("--zenoh needs a build with the zenoh feature: cargo build --release -p rii-ui --features zenoh");
    }

    let listener = tokio::net::TcpListener::bind(a.listen)
        .await
        .with_context(|| format!("cannot listen on {}", a.listen))?;
    // The Host names come from the address actually bound (a port of 0 is whatever the system gave).
    let bound = listener
        .local_addr()
        .context("the address of the listener")?;
    let jobs = term.clone();
    let state = AppState {
        bus: bus.clone(),
        term,
        replay: replay_ctl,
        site: Arc::new(site_json),
        ortho,
        web_dir: a.web_dir.clone(),
        hosts: Arc::new(allowed_hosts(bound)),
        fleet: fleet_ref,
    };
    let app = router(state);
    let url = format!("http://{bound}");
    println!(
        "rii-ui: {url}  (fleet: {}, flight: {flight})",
        if fleet_on { "agents" } else { "off" }
    );
    if a.open {
        let opener = if cfg!(target_os = "macos") {
            "open"
        } else {
            "xdg-open"
        };
        let _ = std::process::Command::new(opener).arg(&url).spawn();
    }
    // The commands of the terminal run in process groups of their own (so that Stop reaches what they started), which
    // Ctrl-C in this terminal no longer reaches: on an interrupt or a SIGTERM they are stopped here before the exit.
    tokio::select! {
        r = axum::serve(listener, app) => r?,
        _ = interrupted() => jobs.stop(None).iter().for_each(|id| eprintln!("rii-ui: stopped job {id}")),
    }
    Ok(())
}

/// Ctrl-C or SIGTERM.
async fn interrupted() {
    use tokio::signal::unix::{signal, SignalKind};
    let mut term = signal(SignalKind::terminate()).ok();
    tokio::select! {
        _ = tokio::signal::ctrl_c() => {}
        _ = async {
            match term.as_mut() {
                Some(s) => {
                    s.recv().await;
                }
                None => std::future::pending::<()>().await,
            }
        } => {}
    }
}

/// The `Host` values this server answers to (DNS-rebinding guard): the loopback names on the bound port, and the bound
/// address itself (`--listen 127.0.0.2:7800` is a loopback address too, and the page is then opened at that one).
fn allowed_hosts(bound: SocketAddr) -> Vec<String> {
    let port = bound.port();
    let mut hosts = vec![
        format!("127.0.0.1:{port}"),
        format!("localhost:{port}"),
        format!("[::1]:{port}"),
    ];
    let own = bound.to_string();
    if !hosts.contains(&own) {
        hosts.push(own);
    }
    hosts
}

fn router(state: AppState) -> Router {
    Router::new()
        .route("/", get(page))
        .route("/app.js", get(script))
        .route("/app.css", get(styles))
        .route("/icons.js", get(icons))
        .route("/api/stream", get(stream))
        .route("/api/state", get(state_json))
        .route("/api/pull", get(pull_route))
        .route("/api/site", get(site_route))
        .route("/api/site/ortho.jpg", get(ortho_route))
        .route("/api/system/{device}", get(system_route))
        .route("/api/params", get(params_route))
        .route("/api/term", post(term_run))
        .route("/api/term/stop", post(term_stop))
        .route("/api/live", post(live_run))
        .route("/api/replay", post(replay_set))
        .layer(axum::middleware::from_fn_with_state(state.clone(), guard))
        .with_state(state)
}

/// Only this machine's own page: the Host must be ours (a DNS-rebinding page has another), and a
/// change comes as JSON with our own origin named in an `Origin` header (a form on another site can send
/// neither; a request with no `Origin` is refused: a command-line client has to say it, see docs/limits.md).
async fn guard(State(s): State<AppState>, req: Request, next: Next) -> Response {
    let host = req
        .headers()
        .get(header::HOST)
        .and_then(|h| h.to_str().ok())
        .unwrap_or("");
    if !s.hosts.iter().any(|h| h == host) {
        return (StatusCode::FORBIDDEN, "this page answers on 127.0.0.1 only").into_response();
    }
    if req.method() == Method::POST {
        let h = req.headers();
        let json = h
            .get(header::CONTENT_TYPE)
            .and_then(|v| v.to_str().ok())
            .is_some_and(|v| v.starts_with("application/json"));
        let origin_ok = h
            .get(header::ORIGIN)
            .and_then(|v| v.to_str().ok())
            .map(|o| s.hosts.iter().any(|h| o == format!("http://{h}")))
            .unwrap_or(false);
        if !json || !origin_ok {
            return (StatusCode::FORBIDDEN, "a change must come from this page").into_response();
        }
    }
    next.run(req).await
}

const INDEX: &str = include_str!("../web/index.html");
const APP_JS: &str = include_str!("../web/app.js");
const APP_CSS: &str = include_str!("../web/app.css");
const ICONS_JS: &str = include_str!("../web/icons.js");

fn asset(s: &AppState, name: &str, built_in: &'static str, mime: &'static str) -> Response {
    let body = s
        .web_dir
        .as_ref()
        .and_then(|d| std::fs::read_to_string(d.join(name)).ok())
        .unwrap_or_else(|| built_in.to_string());
    let mut headers = HeaderMap::new();
    headers.insert(header::CONTENT_TYPE, mime.parse().unwrap());
    headers.insert(header::CACHE_CONTROL, "no-store".parse().unwrap());
    // frame-ancestors / X-Frame-Options: no other page may put this one in a frame (clickjacking of the buttons that run things).
    headers.insert("content-security-policy", "default-src 'self'; img-src 'self' data:; style-src 'self'; script-src 'self'; connect-src 'self'; frame-ancestors 'none'".parse().unwrap());
    headers.insert("x-frame-options", "DENY".parse().unwrap());
    headers.insert("x-content-type-options", "nosniff".parse().unwrap());
    (headers, body).into_response()
}

async fn page(State(s): State<AppState>) -> Response {
    asset(&s, "index.html", INDEX, "text/html; charset=utf-8")
}

async fn script(State(s): State<AppState>) -> Response {
    asset(&s, "app.js", APP_JS, "text/javascript; charset=utf-8")
}

async fn styles(State(s): State<AppState>) -> Response {
    asset(&s, "app.css", APP_CSS, "text/css; charset=utf-8")
}

async fn icons(State(s): State<AppState>) -> Response {
    asset(&s, "icons.js", ICONS_JS, "text/javascript; charset=utf-8")
}

/// The snapshot, then every change as it comes. A tab that falls behind gets a fresh snapshot.
async fn stream(State(s): State<AppState>) -> impl IntoResponse {
    let (snap, rx) = s.bus.subscribe();
    let first =
        futures_util::stream::once(
            async move { Ok::<Event, Infallible>(Event::default().data(snap)) },
        );
    let bus = s.bus.clone();
    let rest = futures_util::stream::unfold(rx, move |mut rx| {
        let bus = bus.clone();
        async move {
            match rx.recv().await {
                Ok(m) => Some((Ok(Event::default().data(&*m)), rx)),
                Err(RecvError::Lagged(_)) => {
                    let (snap, rx) = bus.subscribe();
                    Some((Ok(Event::default().data(snap)), rx))
                }
                Err(RecvError::Closed) => None,
            }
        }
    });
    use futures_util::StreamExt;
    Sse::new(first.chain(rest)).keep_alive(KeepAlive::default())
}

async fn state_json(State(s): State<AppState>) -> Json<Value> {
    Json(s.bus.snapshot())
}

async fn pull_route(State(s): State<AppState>) -> Json<Value> {
    Json(s.bus.snapshot()["pull"].clone())
}

async fn site_route(State(s): State<AppState>) -> Response {
    (
        [
            (header::CONTENT_TYPE, "application/json"),
            (header::CACHE_CONTROL, "no-store"),
        ],
        (*s.site).clone(),
    )
        .into_response()
}

async fn ortho_route(State(s): State<AppState>) -> Response {
    match &s.ortho {
        Some(b) => (
            [
                (header::CONTENT_TYPE, "image/jpeg"),
                (header::CACHE_CONTROL, "max-age=3600"),
            ],
            (**b).clone(),
        )
            .into_response(),
        None => StatusCode::NOT_FOUND.into_response(),
    }
}

/// The whole `GET /system` report of one device of the registry, package lists included (the
/// inspector). Only a device of fleet.toml is asked; the certificate stays in this process.
async fn system_route(State(s): State<AppState>, UrlPath(device): UrlPath<String>) -> Response {
    let Some(fleet) = &s.fleet else {
        return (
            StatusCode::SERVICE_UNAVAILABLE,
            Json(json!({"error": "the fleet plane is off (no certificate)"})),
        )
            .into_response();
    };
    let Ok(d) = fleet.device(&device) else {
        return (
            StatusCode::NOT_FOUND,
            Json(json!({"error": format!("no device '{device}' in the registry")})),
        )
            .into_response();
    };
    match fleet.system(d, true).await {
        Ok(r) => (
            [(header::CACHE_CONTROL, "no-store")],
            Json(bus::tidy(serde_json::to_value(r).unwrap_or_default())),
        )
            .into_response(),
        Err(e) => (
            StatusCode::BAD_GATEWAY,
            Json(bus::tidy(json!({"error": format!("{e:#}")}))),
        )
            .into_response(),
    }
}

/// The parameter panel's data (docs/params.md): the registry (one source for the form), the commands, and for every drone what it
/// flies with, what is asked of it, the envelope of its release and whether it is in the air. Read from the drones' agents; a drone
/// that does not answer is listed with its error, never left out.
async fn params_route(State(s): State<AppState>) -> Response {
    let Some(fleet) = &s.fleet else {
        return (
            StatusCode::SERVICE_UNAVAILABLE,
            Json(json!({"error": "the fleet plane is off (no token)"})),
        )
            .into_response();
    };
    let mut drones = vec![];
    for d in fleet.drones() {
        drones.push(match fleet.params_view(d).await {
            Ok(v) => json!({"device": d.name, "view": v}),
            Err(e) => json!({"device": d.name, "error": format!("{e:#}")}),
        });
    }
    ([(header::CACHE_CONTROL, "no-store")], Json(json!({"registry": rii_proto::params::registry(), "commands": rii_proto::params::COMMANDS, "drones": drones}))).into_response()
}

#[derive(serde::Deserialize)]
struct TermReq {
    line: String,
}

async fn term_run(State(s): State<AppState>, Json(r): Json<TermReq>) -> Response {
    match s.term.start(&r.line) {
        Ok((job, _)) => Json(json!({"ok": true, "job": job})).into_response(),
        Err(e) => (
            StatusCode::BAD_REQUEST,
            Json(json!({"ok": false, "error": e})),
        )
            .into_response(),
    }
}

#[derive(serde::Deserialize)]
struct LiveReq {
    id: String,
    /// The second click of the page, for the actions that need it.
    #[serde(default)]
    confirm: bool,
}

async fn live_run(State(s): State<AppState>, Json(r): Json<LiveReq>) -> Response {
    match s.term.start_live(&r.id, r.confirm) {
        Ok((job, _)) => Json(json!({"ok": true, "job": job})).into_response(),
        Err(e) => (
            StatusCode::BAD_REQUEST,
            Json(json!({"ok": false, "error": e})),
        )
            .into_response(),
    }
}

#[derive(serde::Deserialize)]
struct StopReq {
    job: Option<u64>,
}

async fn term_stop(State(s): State<AppState>, Json(r): Json<StopReq>) -> Json<Value> {
    Json(json!({"stopped": s.term.stop(r.job)}))
}

#[derive(serde::Deserialize)]
struct ReplayReq {
    speed: Option<f64>,
    paused: Option<bool>,
    restart: Option<bool>,
}

async fn replay_set(State(s): State<AppState>, Json(r): Json<ReplayReq>) -> Response {
    let Some(ctl) = &s.replay else {
        return (
            StatusCode::NOT_FOUND,
            Json(json!({"error": "no replay is running"})),
        )
            .into_response();
    };
    ctl.set(r.speed, r.paused, r.restart.unwrap_or(false));
    Json(ctl.view()).into_response()
}

#[cfg(test)]
mod tests {
    use super::*;
    use axum::body::Body;
    use tower::ServiceExt;

    fn app() -> Router {
        app_for(vec!["127.0.0.1:7800".into()])
    }

    fn app_for(hosts: Vec<String>) -> Router {
        let bus = Arc::new(Bus::new(json!({})));
        let term = Arc::new(term::Term::new(
            term::TermCfg {
                rii: PathBuf::from("/nonexistent/rii"),
                root: PathBuf::from("/"),
                profile: term::Profile::Local,
                env: vec![],
                nodes: vec!["d1".into()],
                box_script: PathBuf::from("/nonexistent/fleet-box.sh"),
                ssh: PathBuf::from("/nonexistent/ssh"),
                host: String::new(),
            },
            bus.clone(),
        ));
        router(AppState {
            bus,
            term,
            replay: None,
            site: Arc::new("{}".into()),
            ortho: None,
            web_dir: None,
            hosts: Arc::new(hosts),
            fleet: None,
        })
    }

    async fn status(req: axum::http::Request<Body>) -> StatusCode {
        app().oneshot(req).await.unwrap().status()
    }

    #[tokio::test]
    async fn the_page_answers_only_to_its_own_host_and_changes_only_from_its_own_origin() {
        let get = |host: &str| {
            axum::http::Request::get("/api/state")
                .header("host", host)
                .body(Body::empty())
                .unwrap()
        };
        assert_eq!(status(get("127.0.0.1:7800")).await, StatusCode::OK);
        assert_eq!(
            status(get("evil.example:7800")).await,
            StatusCode::FORBIDDEN,
            "a rebinding host is refused"
        );
        let sys = axum::http::Request::get("/api/system/d1")
            .header("host", "127.0.0.1:7800")
            .body(Body::empty())
            .unwrap();
        assert_eq!(
            status(sys).await,
            StatusCode::SERVICE_UNAVAILABLE,
            "no fleet plane, no system report"
        );

        let post = |ct: &str, origin: Option<&str>| {
            let mut b = axum::http::Request::post("/api/term")
                .header("host", "127.0.0.1:7800")
                .header("content-type", ct);
            if let Some(o) = origin {
                b = b.header("origin", o);
            }
            b.body(Body::from(
                r#"{"line":"forward payloads/hello-port --node d1"}"#,
            ))
            .unwrap()
        };
        assert_eq!(
            status(post("text/plain", None)).await,
            StatusCode::FORBIDDEN,
            "a cross-site form cannot post"
        );
        assert_eq!(
            status(post("application/json", Some("http://evil.example"))).await,
            StatusCode::FORBIDDEN
        );
        assert_eq!(
            status(post("application/json", None)).await,
            StatusCode::FORBIDDEN,
            "no Origin, no proof of the page"
        );
        // Our own origin gets through the guard; the command itself is refused by the allow-list.
        assert_eq!(
            status(post("application/json", Some("http://127.0.0.1:7800"))).await,
            StatusCode::BAD_REQUEST
        );
    }

    #[tokio::test]
    async fn the_page_loads_only_files_of_this_server_under_one_strict_policy() {
        // Every file the page names is a route here; nothing comes from elsewhere, nothing is inline.
        let refs: Vec<&str> = INDEX.split('"').filter(|s| s.starts_with('/')).collect();
        assert_eq!(refs, ["/app.css", "/icons.js", "/app.js"]);
        assert!(
            !INDEX.contains("http") && !INDEX.contains("<script>") && !INDEX.contains("style=")
        );
        for (path, mime) in [
            ("/", "text/html"),
            ("/app.css", "text/css"),
            ("/icons.js", "text/javascript"),
            ("/app.js", "text/javascript"),
        ] {
            let req = axum::http::Request::get(path)
                .header("host", "127.0.0.1:7800")
                .body(Body::empty())
                .unwrap();
            let r = app().oneshot(req).await.unwrap();
            assert_eq!(r.status(), StatusCode::OK, "{path}");
            let h = |k: &str| {
                r.headers()
                    .get(k)
                    .and_then(|v| v.to_str().ok())
                    .unwrap_or("")
                    .to_string()
            };
            assert!(
                h("content-type").starts_with(mime),
                "{path}: {}",
                h("content-type")
            );
            assert!(
                h("content-security-policy").contains("script-src 'self'")
                    && h("content-security-policy").starts_with("default-src 'self'"),
                "{path}"
            );
            assert!(
                h("content-security-policy").contains("frame-ancestors 'none'")
                    && h("x-frame-options") == "DENY",
                "{path}: no other page may frame this one"
            );
        }
    }

    #[tokio::test]
    async fn the_host_names_follow_the_address_that_is_bound() {
        // any loopback address, and a port of 0 (the system picks one): the page still answers on what is bound
        let l = tokio::net::TcpListener::bind("127.0.0.1:0").await.unwrap();
        let bound = l.local_addr().unwrap();
        assert_ne!(bound.port(), 0);
        let hosts = allowed_hosts(bound);
        assert_eq!(
            hosts,
            [
                format!("127.0.0.1:{}", bound.port()),
                format!("localhost:{}", bound.port()),
                format!("[::1]:{}", bound.port())
            ]
        );
        let other: SocketAddr = "127.0.0.2:7801".parse().unwrap();
        let hosts = allowed_hosts(other);
        assert!(
            hosts.contains(&"127.0.0.2:7801".to_string())
                && hosts.contains(&"localhost:7801".to_string()),
            "{hosts:?}"
        );
        let get = |host: &str| {
            axum::http::Request::get("/api/state")
                .header("host", host)
                .body(Body::empty())
                .unwrap()
        };
        assert_eq!(
            app_for(hosts.clone())
                .oneshot(get("127.0.0.2:7801"))
                .await
                .unwrap()
                .status(),
            StatusCode::OK
        );
        assert_eq!(
            app_for(hosts)
                .oneshot(get("127.0.0.2:7800"))
                .await
                .unwrap()
                .status(),
            StatusCode::FORBIDDEN,
            "another port is another site"
        );
        let v6 = allowed_hosts("[::1]:7802".parse().unwrap());
        assert_eq!(
            v6.iter().filter(|h| *h == "[::1]:7802").count(),
            1,
            "no duplicate: {v6:?}"
        );
    }
}
