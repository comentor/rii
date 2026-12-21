//! The device agent: one per device of the fleet (a drone's computer or a hub).
//!
//! Disk layout under `--root`:
//!   releases/<id>/        an unpacked code release (the previous ones stay for a rollback)
//!   releases/<id>/.pixi/  its own pixi environment, when the release carries a pixi.lock
//!   releases/<id>/.rii-env.json  how that environment is activated (a rollback reads only this)
//!   history.json          release ids in the order they became current; the last one is current
//!   models/<id>-<name>    model files; model-history.json works the same way
//!   work/                 the payload's folder: health.json, docked, scenario.json, run.log
//!   cache/releases/<id>   a hub only: the release archives as uploaded, served to the drones
//!   cache/models/<id>     a hub only: the model files as uploaded, served to the drones
//!
//! How an artifact reaches a drone: the CLI uploads it once to each hub (`POST /runs?start=false`,
//! `POST /models?start=false`), then sends each drone only the command `POST /install?release=<id>`
//! (or `?model=<id>`). The drone fetches the bytes from its home hub (`GET /cache/...` on the hubs
//! given with `--hub`, the first is home, the rest are tried in order), refuses anything whose hash is
//! not the id, and only does so while docked. `POST /runs` with the bytes still works (rii --direct).
//!
//! Besides its log (`GET /logs`, the lines as they come) the agent serves its events
//! (`GET /events`, docs/telemetry.md): one JSON object per change — release.*, env.*, health.*,
//! rollback.* — kept in memory, the latest 256.
//!
//! `GET /system` (system.rs, docs/interfaces.md) says what the device is and runs: OS, hardware,
//! GPUs and drivers, network, the active release's packages, the payload's process.

use anyhow::Context;
use axum::body::Bytes;
use axum::extract::{Query, Request, State};
use axum::http::StatusCode;
use axum::middleware::{self, Next};
use axum::response::sse::{Event, Sse};
use axum::response::{IntoResponse, Response};
use axum::routing::{get, post, put};
use axum::{Json, Router};
use rii_proto::model::Manifest as ModelManifest;
use rii_proto::{
    evaluate, hash_id, read_manifest, sha256_hex, unpack, CacheInfo, Desired, DeviceState,
    FetchInfo, FleetEvent, Health, Kind, Report, Scenario, AGENT_VERSION, INSTALL_TIMEOUT_SECONDS,
    MODEL_DIR_SUFFIX,
};
use serde::{Deserialize, Serialize};
use std::collections::{BTreeMap, VecDeque};
use std::path::{Path, PathBuf};
use std::process::Stdio;
use std::sync::atomic::{AtomicBool, Ordering};
use std::sync::Arc;
use std::time::{Duration, Instant, SystemTime, UNIX_EPOCH};
use tokio::io::{AsyncBufReadExt, AsyncWriteExt, BufReader};
use tokio::sync::{broadcast, Mutex};
use tokio_stream::wrappers::BroadcastStream;
use tokio_stream::StreamExt;

mod facts;
mod lock;
use lock::Locked;
mod params;
mod reconcile;
mod tls_listener;
pub use facts::set_from_flags;
pub use tls_listener::{Peer, TlsListener};
mod system;

#[derive(Clone, Debug)]
pub struct AgentCfg {
    pub name: String,
    pub kind: Kind,
    pub root: PathBuf,
    /// This device's certificate and the fleet CA (mutual TLS): who may call it, and who it is when it calls a hub.
    pub tls: rii_tls::Tls,
    /// The drone's number in the fleet (1…); the payload gets it as RII_INDEX.
    pub index: u32,
    /// How many releases to keep on the disk.
    pub keep: usize,
    /// The pixi executable that installs a release's environment from its pixi.lock.
    pub pixi: PathBuf,
    /// The hubs a drone fetches releases and models from, home hub first. Empty: the drone can only be
    /// sent the bytes directly.
    pub hubs: Vec<HubRef>,
    /// How often a drone asks its hubs what it should run, and reports to them (milliseconds). 0 = it
    /// does not (a drone that is only ever sent commands, `rii --direct`). Ignored by a hub.
    pub reconcile_ms: u64,
    /// The operator's public keys (hex, ed25519): the keys whose signature a desired record or a command must carry. A list,
    /// so that a key can be replaced without a moment in which nothing is accepted. Empty: the device obeys nobody.
    pub operator_keys: Vec<String>,
    /// The name of the fleet this device belongs to; a record or a command signed for another fleet is refused.
    pub fleet: String,
    /// Which public key is enrolled for which device: a hub accepts a report only from that key.
    pub enrolled: rii_proto::trust::Enrolment,
}

/// A hub as a drone knows it.
#[derive(Clone, Debug, PartialEq)]
pub struct HubRef {
    pub name: String,
    /// `http://host:port`, no trailing slash.
    pub url: String,
}

impl std::str::FromStr for HubRef {
    type Err = String;
    /// `name=http://host:port`
    fn from_str(s: &str) -> Result<Self, String> {
        let (name, url) = s
            .split_once('=')
            .ok_or_else(|| format!("'{s}': expected name=http://host:port"))?;
        if name.is_empty() || !url.starts_with("http") {
            return Err(format!("'{s}': expected name=http://host:port"));
        }
        Ok(HubRef {
            name: name.into(),
            url: url.trim_end_matches('/').into(),
        })
    }
}

/// The pixi to use: the one given, else `$PIXI_EXE` (set inside `pixi run`), else `pixi` on PATH,
/// else `~/.pixi/bin/pixi`. Returned as given when none of them exists (the install then says so).
pub fn find_pixi(given: Option<PathBuf>) -> PathBuf {
    let path = std::env::var("PATH").unwrap_or_default();
    let candidates = given
        .clone()
        .into_iter()
        .chain(std::env::var_os("PIXI_EXE").map(PathBuf::from))
        .chain(which("pixi", &path))
        .chain(std::env::var_os("HOME").map(|h| Path::new(&h).join(".pixi/bin/pixi")));
    for c in candidates {
        let c = if c.components().count() == 1 {
            which(&c.to_string_lossy(), &path).unwrap_or(c)
        } else {
            c
        };
        if is_exec(&c) {
            return std::fs::canonicalize(&c).unwrap_or(c);
        }
    }
    given.unwrap_or_else(|| "pixi".into())
}

fn is_exec(p: &Path) -> bool {
    use std::os::unix::fs::PermissionsExt;
    std::fs::metadata(p).is_ok_and(|m| m.is_file() && m.permissions().mode() & 0o111 != 0)
}

/// The first executable `prog` along `path` (a PATH string); None for a path with a slash.
fn which(prog: &str, path: &str) -> Option<PathBuf> {
    if prog.contains('/') {
        return None;
    }
    path.split(':')
        .filter(|d| !d.is_empty())
        .map(|d| Path::new(d).join(prog))
        .find(|p| is_exec(p))
}

/// What the agent keeps beside a release once its environment is installed: everything a start
/// needs, so that a rollback or a reboot starts the release without calling pixi at all.
#[derive(Serialize, Deserialize, Clone, Debug)]
struct EnvRecord {
    /// The pixi.lock this environment was installed from.
    lock_sha256: String,
    environment: String,
    /// The environment's folder (CONDA_PREFIX), inside the release folder.
    prefix: String,
    /// The activation: what `pixi shell-hook --json` gave (PATH, CONDA_PREFIX, PIXI_*, …).
    vars: BTreeMap<String, String>,
    install_seconds: f64,
    at: f64,
}

/// Sets a flag until it is dropped.
struct Flag<'a>(&'a AtomicBool);

impl<'a> Flag<'a> {
    fn raise(flag: &'a AtomicBool) -> Self {
        flag.store(true, Ordering::SeqCst);
        Flag(flag)
    }
}

impl Drop for Flag<'_> {
    fn drop(&mut self) {
        self.0.store(false, Ordering::SeqCst);
    }
}

const ENV_RECORD: &str = ".rii-env.json";

/// The environment a release starts in.
#[derive(Clone, Debug, Default)]
struct Env {
    note: String,
    prefix: Option<String>,
    /// The activation variables; None = no pixi environment, the agent's own one is inherited.
    vars: Option<BTreeMap<String, String>>,
}

/// The agent's variables a payload in a pixi environment still gets (besides the activation and
/// RII_*): who and where, not what software. The agent adds RII_TLS_DIR (the folder of its own certificate), so that a brain speaks Zenoh as this device.
const PASS_TO_PAYLOAD: [&str; 9] = [
    "HOME", "USER", "LOGNAME", "LANG", "TMPDIR", "TZ", "TERM", "RII_TWIN", "RII_SITE",
];

/// The agent's variables `pixi` itself gets: where its cache and config are, how to reach the
/// channels. The rest is dropped, so an agent started inside `pixi run` (PIXI_*, CONDA_*) does not
/// leak its own project into the release's install.
const PASS_TO_PIXI: [&str; 19] = [
    "HOME",
    "USER",
    "LOGNAME",
    "LANG",
    "TMPDIR",
    "PIXI_CACHE_DIR",
    "PIXI_HOME",
    "RATTLER_CACHE_DIR",
    "RATTLER_AUTH_FILE",
    "XDG_CACHE_HOME",
    "XDG_CONFIG_HOME",
    "XDG_DATA_HOME",
    "SSL_CERT_FILE",
    "HTTPS_PROXY",
    "HTTP_PROXY",
    "NO_PROXY",
    "https_proxy",
    "http_proxy",
    "no_proxy",
];
const BASE_PATH: &str = "/usr/bin:/bin:/usr/sbin:/sbin";
/// The longest grace between SIGTERM and SIGKILL, whatever the manifest says. A stop runs under the agent's lock,
/// so a payload that ignores SIGTERM with a huge timeout would keep every other change (install, stop, rollback)
/// waiting (an absurd one does not even fit the clock). Reading the state does not wait: see [`App::view`].
/// Documented in docs/interfaces.md.
const MAX_STOP_TIMEOUT: u64 = 60;

#[derive(Clone)]
struct Running {
    pid: i32,
    stop_timeout: u64,
    done: Arc<AtomicBool>,
    command: Vec<String>,
    started_at: f64,
}

/// The payload's starts since the agent started, and how the last one ended (for `GET /system`).
#[derive(Default)]
struct Starts {
    count: u32,
    last_exit: Option<String>,
}

/// What the agent knows of its payload. Changed only under the lock of `App::inner`, and every change is
/// followed by [`App::publish`], so that readers find the same facts in `App::view` without waiting.
#[derive(Clone, Default)]
struct Inner {
    running: Option<Running>,
    /// A payload is supposed to be running: set when a start is attempted, cleared by a deliberate
    /// stop. `want_running` without a live payload means it crashed or never came up.
    want_running: bool,
    env_note: Option<String>,
    env_prefix: Option<String>,
}

/// The release the payload last reported its libraries for, and those libraries (name → version).
type KnownLibs = (String, std::collections::BTreeMap<String, String>);

#[derive(Clone)]
struct App {
    cfg: Arc<AgentCfg>,
    started: Instant,
    inner: Arc<Mutex<Inner>>,
    /// A copy of `inner` for readers (`GET /state`, `GET /system`): a stop or a start holds `inner` for as long
    /// as the payload needs to leave or to come up (up to a minute), and a question about the state must not
    /// wait that long. Written by [`App::publish`] after each change made under `inner`; read for a moment,
    /// never held across an await.
    view: Arc<std::sync::Mutex<Inner>>,
    /// One environment install at a time; held apart from `inner`, so the state answers meanwhile.
    prep: Arc<Mutex<()>>,
    log: broadcast::Sender<String>,
    /// One writer of run.log at a time (the payload's two pipes and the agent all write to it).
    log_lock: Arc<Mutex<()>>,
    /// Structured events (docs/telemetry.md, `rii/event/<device>`): the latest ones for a late
    /// reader, and the live stream. Pushed and subscribed under the one lock: no event is lost or
    /// doubled between the two.
    events: Arc<std::sync::Mutex<(VecDeque<String>, broadcast::Sender<String>)>>,
    starts: Arc<std::sync::Mutex<Starts>>,
    /// What `GET /system` keeps between requests.
    sys: Arc<system::Cache>,
    http: reqwest::Client,
    last_fetch: Arc<std::sync::Mutex<Option<FetchInfo>>>,
    /// The versions the payload of a release last reported: (release, libs). A model switch removes health.json so that the
    /// gate waits for a fresh report, but the perception under it is the same, so a second model is judged on these.
    known_libs: Arc<std::sync::Mutex<Option<KnownLibs>>>,
    /// The failed fetches already said in the log and the events since the last good one: a drone that
    /// cannot reach its hub retries every tick, and says each way it failed once, not every 2 s.
    fetch_said: Arc<std::sync::Mutex<std::collections::HashSet<String>>>,
    /// Why the last poll skipped a desired record (one of a later protocol version), for the report; None when none was.
    unreadable: Arc<std::sync::Mutex<Option<String>>>,
    /// `pixi` is making a release ready now (the report says `installing`).
    installing: Arc<AtomicBool>,
    /// Unix time the payload was last switched by [`App::activate`].
    activated_at: Arc<std::sync::Mutex<f64>>,
    /// A hub: one writer of the desired-state and report files at a time (read, compare, write).
    store_lock: Arc<std::sync::Mutex<()>>,
    /// A drone: one reconcile step at a time (a step may fetch, install, switch: it takes long).
    reconcile_lock: Arc<Mutex<()>>,
    /// This device's own key (`<root>/device.key`): it signs the reports.
    identity: Arc<rii_proto::trust::KeyPair>,
    /// The nonces of the commands taken so far, with the time each stops being good: a command is used once.
    nonces: Arc<std::sync::Mutex<BTreeMap<String, f64>>>,
}

/// The file of a device's own key under its root.
pub const DEVICE_KEY: &str = "device.key";

/// The public key (hex) of the device whose root is `root`; the key is made when there is none.
pub fn ensure_identity(root: &Path) -> anyhow::Result<String> {
    Ok(rii_proto::trust::KeyPair::load_or_create(&root.join(DEVICE_KEY))?.public_hex())
}

/// How many events the agent keeps for a reader that comes late.
const EVENTS_KEPT: usize = 256;

fn now() -> f64 {
    SystemTime::now()
        .duration_since(UNIX_EPOCH)
        .map(|d| d.as_secs_f64())
        .unwrap_or(0.0)
}

/// Writes a file so that a crash leaves either the old content or the new one, never half of it:
/// temp file in the same folder, fsync, rename, fsync of the folder. The temp file's name is its own
/// (`<name>.<pid>-<n>.tmp`), so two writers of one file never write into the same temp file: the later
/// rename wins, and a reader sees one whole version.
fn write_atomic(path: &Path, bytes: &[u8]) -> std::io::Result<()> {
    use std::io::Write;
    static SERIAL: std::sync::atomic::AtomicU64 = std::sync::atomic::AtomicU64::new(0);
    let name = path
        .file_name()
        .map(|n| n.to_string_lossy().into_owned())
        .unwrap_or_default();
    let tmp = path.with_file_name(format!(
        "{name}.{}-{}.tmp",
        std::process::id(),
        SERIAL.fetch_add(1, Ordering::Relaxed)
    ));
    let mut f = std::fs::File::create(&tmp)?;
    f.write_all(bytes)?;
    f.sync_all()?;
    drop(f);
    std::fs::rename(&tmp, path)?;
    if let Some(dir) = path.parent() {
        std::fs::File::open(dir)?.sync_all()?;
    }
    Ok(())
}

/// Is this the name `write_atomic` gives a temp file (`<name>.<pid>-<n>.tmp`)? One of this process's own is a
/// write that may be under way, so it is not a leftover. A payload's temp files (`health.json.tmp`) have no pid.
fn is_leftover_tmp(name: &str) -> bool {
    let Some((_, tail)) = name
        .strip_suffix(".tmp")
        .and_then(|stem| stem.rsplit_once('.'))
    else {
        return false;
    };
    let Some((pid, n)) = tail.split_once('-') else {
        return false;
    };
    let digits = |s: &str| !s.is_empty() && s.bytes().all(|b| b.is_ascii_digit());
    digits(pid) && digits(n) && pid != std::process::id().to_string()
}

/// A crash between the temp file and the rename of `write_atomic` leaves the temp file behind (in a hub's
/// cache that is a whole release), and nothing else would ever remove it: the agent does, when it starts.
fn sweep_tmp(root: &Path) {
    for dir in [
        "",
        "work",
        "models",
        "desired",
        "reports",
        "params",
        "cache/releases",
        "cache/models",
    ] {
        let Ok(entries) = std::fs::read_dir(root.join(dir)) else {
            continue;
        };
        for e in entries
            .filter_map(|e| e.ok())
            .filter(|e| is_leftover_tmp(&e.file_name().to_string_lossy()))
        {
            let _ = std::fs::remove_file(e.path());
        }
    }
}

/// A drone may be switched while it is on the pad, or when its payload is dead (nothing airborne to
/// interrupt: the way back from a release that died must not wait for a pad it will never report).
fn may_switch(st: &DeviceState) -> bool {
    st.docked || !st.running
}

/// How the 409 starts that says a drone took off while a release was being made ready.
const AIRBORNE: &str = "not on the pad any more";

/// What `work/docked` says. Only a file that says `1` is docked: one that is empty, half written or
/// garbled is unknown, and unknown is not landed. No file at all means the payload reports no pad (a
/// perception payload), which counts as docked; a file that cannot be read is unknown.
fn pad_says(file: std::io::Result<String>) -> bool {
    match file {
        Ok(s) => s.trim() == "1",
        Err(e) => e.kind() == std::io::ErrorKind::NotFound,
    }
}

/// The address of one artifact in a hub's cache. The name goes in as ONE path segment: a model named
/// `a b` or `x?y` is encoded, never read as part of the address.
fn cache_url(base: &str, kind: &str, id: &str) -> Option<reqwest::Url> {
    let mut url = reqwest::Url::parse(base).ok()?;
    url.path_segments_mut()
        .ok()?
        .pop_if_empty()
        .extend(["cache", kind, id]);
    Some(url)
}

/// `work/run.log` is rotated to `run.log.1` when it grows past this, so a chatty payload cannot fill
/// the device's disk; the log keeps the latest 4-8 MiB.
const RUN_LOG_MAX: u64 = 4 * 1024 * 1024;

/// The payload's process group, kept on the disk so that a restarted agent can find a payload its
/// predecessor left behind. The start time guards against a reused pid.
#[derive(Serialize, Deserialize, Clone, Debug)]
struct PayloadPid {
    pid: i32,
    pgid: i32,
    /// `ps -o lstart=` of the process when it was started.
    started: String,
    release: String,
    stop_timeout: u64,
}

const PAYLOAD_PID: &str = "payload.pid.json";

/// A process's start time as `ps` prints it (the same on macOS and Linux); None when it is gone.
fn proc_started(pid: i32) -> Option<String> {
    let o = std::process::Command::new("ps")
        .args(["-o", "lstart=", "-p", &pid.to_string()])
        .stdin(Stdio::null())
        .output()
        .ok()?;
    let t = String::from_utf8_lossy(&o.stdout).trim().to_string();
    (o.status.success() && !t.is_empty()).then_some(t)
}

/// SIGnal a whole process group. Refuses what could hit the wrong target: a group id of 1 or less
/// (0 would be our own group, -1 every process) and the agent's own group.
fn signal_group(pgid: i32, sig: i32) -> bool {
    // SAFETY: getpgrp takes no arguments, cannot fail and reads only this process's own group id.
    if pgid <= 1 || pgid == unsafe { libc::getpgrp() } {
        return false;
    }
    // SAFETY: kill takes two integers and touches no memory; `pgid > 1` was checked above, so `-pgid` is a real
    // process group that is not the agent's own, never "every process" (-1) or "our own group" (0).
    unsafe { libc::kill(-pgid, sig) == 0 }
}

/// Is `rec` still the very process it was written for?
fn is_same_process(rec: &PayloadPid) -> bool {
    // SAFETY: getpgid takes one integer and touches no memory; an unknown pid just returns -1, which never equals a recorded group.
    rec.pid > 1
        && unsafe { libc::getpgid(rec.pid) } == rec.pgid
        && proc_started(rec.pid).as_deref() == Some(rec.started.as_str())
}

/// The last `n` lines of a tool's output, colour codes removed.
fn tail(bytes: &[u8], n: usize) -> String {
    let text = String::from_utf8_lossy(bytes);
    let mut clean = String::with_capacity(text.len());
    let mut chars = text.chars().peekable();
    while let Some(c) = chars.next() {
        if c == '\u{1b}' {
            if chars.peek() == Some(&'[') {
                chars.next();
                for c in chars.by_ref() {
                    if c.is_ascii_alphabetic() {
                        break;
                    }
                }
            }
            continue;
        }
        clean.push(c);
    }
    let lines: Vec<&str> = clean
        .lines()
        .map(str::trim_end)
        .filter(|l| !l.trim().is_empty())
        .collect();
    lines[lines.len().saturating_sub(n)..].join("\n")
}

type Fail = (StatusCode, String);
fn fail(code: StatusCode, e: impl std::fmt::Display) -> Fail {
    (code, format!("{e:#}"))
}
fn oops(e: impl std::fmt::Display) -> Fail {
    fail(StatusCode::INTERNAL_SERVER_ERROR, e)
}

impl App {
    fn work(&self) -> PathBuf {
        self.cfg.root.join("work")
    }
    /// A history file as a list of ids. A missing file is an empty history (a new device); one that
    /// exists but cannot be read or parsed (empty, truncated, not a list) is an error, never "empty".
    fn history(&self, file: &str) -> anyhow::Result<Vec<String>> {
        let p = self.cfg.root.join(file);
        match std::fs::read_to_string(&p) {
            Ok(t) => serde_json::from_str(&t).with_context(|| {
                format!("{} is corrupt (it must be a JSON list of ids)", p.display())
            }),
            Err(e) if e.kind() == std::io::ErrorKind::NotFound => Ok(vec![]),
            Err(e) => Err(anyhow::anyhow!("cannot read {}: {e}", p.display())),
        }
    }
    /// Both histories, or what is wrong with them. A drone with releases on its disk but no
    /// `history.json` is wrong too: it would forget what it runs.
    fn histories(&self) -> Result<(Vec<String>, Vec<String>), String> {
        let rel = self.history("history.json").map_err(|e| format!("{e:#}"))?;
        let mods = self
            .history("model-history.json")
            .map_err(|e| format!("{e:#}"))?;
        if self.cfg.kind == Kind::Drone
            && !self.cfg.root.join("history.json").exists()
            && !self.releases_on_disk().is_empty()
        {
            return Err(format!("{} is missing although releases are on the disk: the device cannot tell which one is current", self.cfg.root.join("history.json").display()));
        }
        Ok((rel, mods))
    }
    /// 409 when the agent's state cannot be trusted: nothing is started, stopped or switched on it.
    fn guard(&self) -> Result<(Vec<String>, Vec<String>), Fail> {
        self.histories().map_err(|e| {
            fail(
                StatusCode::CONFLICT,
                format!("the agent's state is broken, refusing to change anything: {e}"),
            )
        })
    }
    fn save_history(&self, file: &str, h: &[String]) -> std::io::Result<()> {
        write_atomic(&self.cfg.root.join(file), rii_proto::to_json(h).as_bytes())
    }
    fn releases_on_disk(&self) -> Vec<String> {
        let mut v: Vec<String> = std::fs::read_dir(self.cfg.root.join("releases"))
            .map(|d| {
                d.filter_map(|e| e.ok())
                    .filter(|e| e.path().is_dir())
                    .map(|e| e.file_name().to_string_lossy().into_owned())
                    .filter(|n| !n.ends_with(".part"))
                    .collect()
            })
            .unwrap_or_default();
        v.sort();
        v
    }

    /// The full SHA-256 of the archive (`kind` = releases) or the file (`models`) that this device took under `id`, written
    /// down when it was taken. The id is only the first 16 characters of that hash, and it names the folder or the file: two
    /// different archives of one id must never be taken for each other.
    fn recorded_sha(&self, kind: &str, id: &str) -> Option<String> {
        std::fs::read_to_string(self.cfg.root.join("trust").join(kind).join(id))
            .ok()
            .map(|t| t.trim().to_string())
    }
    fn record_sha(&self, kind: &str, id: &str, sha: &str) -> std::io::Result<()> {
        let dir = self.cfg.root.join("trust").join(kind);
        std::fs::create_dir_all(&dir)?;
        write_atomic(&dir.join(id), sha.as_bytes())
    }
    /// `Ok(())` when what is on the disk under `id` is the archive with this full hash. A folder with no recorded hash is not
    /// vouched for either (an older agent made it): it is not taken for the release.
    fn check_release_sha(&self, id: &str, sha: &str) -> Result<(), Fail> {
        match self.recorded_sha("releases", id) {
            Some(h) if h == sha => Ok(()),
            Some(h) => Err(fail(
                StatusCode::UNPROCESSABLE_ENTITY,
                format!("REFUSED: release {id} on this device is another archive (SHA-256 {h}) than the one asked for (SHA-256 {sha}); the id is only the first 16 characters of the hash, and these two share it"),
            )),
            None => Err(fail(
                StatusCode::UNPROCESSABLE_ENTITY,
                format!("REFUSED: release {id} is on this device's disk but the hash of what it was made from was not written down (an older agent installed it); remove releases/{id} to take the release again"),
            )),
        }
    }

    fn cache_dir(&self, kind: &str) -> PathBuf {
        self.cfg.root.join("cache").join(kind)
    }
    /// A hub keeps every archive it is given, byte for byte, so that drones can fetch it. A drone keeps only the files of a model
    /// that were sent to it ahead of the model's manifest (a fleet with no hub); the install takes them from there and removes them.
    fn cache_put(&self, kind: &str, id: &str, bytes: &[u8]) -> std::io::Result<()> {
        if self.cfg.kind != Kind::Hub && kind != "models" {
            return Ok(());
        }
        let dir = self.cache_dir(kind);
        std::fs::create_dir_all(&dir)?;
        write_atomic(&dir.join(id), bytes)?;
        // Bounded like the releases: the newest ones stay.
        let mut all: Vec<(std::time::SystemTime, PathBuf)> = std::fs::read_dir(&dir)?
            .filter_map(|e| e.ok())
            .filter(|e| e.path().extension().is_none_or(|x| x != "tmp"))
            .filter_map(|e| Some((e.metadata().ok()?.modified().ok()?, e.path())))
            .collect();
        all.sort_by_key(|a| std::cmp::Reverse(a.0));
        for (_, p) in all.into_iter().skip(self.cfg.keep * 2) {
            let _ = std::fs::remove_file(p);
        }
        Ok(())
    }
    /// What the hub's cache holds, counted from the disk. None for a drone.
    fn cache_info(&self) -> Option<CacheInfo> {
        if self.cfg.kind != Kind::Hub {
            return None;
        }
        let count = |kind: &str| -> (usize, u64) {
            std::fs::read_dir(self.cache_dir(kind))
                .map(|d| {
                    d.filter_map(|e| e.ok())
                        .filter(|e| e.path().extension().is_none_or(|x| x != "tmp"))
                        .fold((0, 0), |(n, b), e| {
                            (n + 1, b + e.metadata().map(|m| m.len()).unwrap_or(0))
                        })
                })
                .unwrap_or((0, 0))
        };
        let (r, rb) = count("releases");
        let (m, mb) = count("models");
        Some(CacheInfo {
            releases: r,
            models: m,
            bytes: rb + mb,
        })
    }

    /// Fetches an artifact from the hubs, the home hub first. A hub that does not have it, cannot be
    /// reached, or sends bytes that do not hash to the id is skipped (and said so); the first good one wins.
    async fn fetch(
        &self,
        kind: &str,
        id: &str,
        sha256: &str,
    ) -> Result<(Vec<u8>, FetchInfo), String> {
        let mut skipped: Vec<String> = Vec::new();
        for hub in &self.cfg.hubs {
            let t0 = Instant::now();
            let got = async {
                let url = cache_url(&hub.url, kind, id)
                    .ok_or_else(|| format!("its address '{}' is not a URL", hub.url))?;
                let r = self
                    .http
                    .get(url)
                    .timeout(Duration::from_secs(900))
                    .send()
                    .await
                    .map_err(|e| format!("not reachable ({e})"))?;
                if !r.status().is_success() {
                    return Err(format!("answered {}", r.status()));
                }
                r.bytes()
                    .await
                    .map_err(|e| format!("the download broke ({e})"))
            }
            .await;
            let why = match got {
                Ok(b) if sha256_hex(&b) == sha256 => {
                    let info = FetchInfo {
                        artifact: id.into(),
                        hub: hub.name.clone(),
                        bytes: b.len() as u64,
                        ms: t0.elapsed().as_millis() as u64,
                        skipped: skipped.clone(),
                    };
                    self.fetch_said.locked().clear();
                    self.say(format!(
                        "[agent] fetched {id} from {} ({} bytes, {} ms)",
                        hub.name, info.bytes, info.ms
                    ))
                    .await;
                    self.event(
                        "info",
                        "release.fetch",
                        format!("{id} fetched from {} ({} bytes, {} ms){}", hub.name, info.bytes, info.ms, if skipped.is_empty() { String::new() } else { format!("; skipped: {}", skipped.join("; ")) }),
                        serde_json::json!({"artifact": id, "kind": kind, "hub": hub.name, "bytes": info.bytes, "ms": info.ms, "skipped": skipped}),
                    );
                    return Ok((b.to_vec(), info));
                }
                Ok(b) => format!(
                    "sent bytes that hash to {}, not {sha256}: REFUSED",
                    sha256_hex(&b)
                ),
                Err(e) => e,
            };
            // The reconcile loop asks again every tick: each way of failing is said once until a fetch works.
            let new = {
                let mut said = self.fetch_said.locked();
                if said.len() >= 64 {
                    said.clear();
                }
                said.insert(format!("{kind}/{id}|{}|{why}", hub.name))
            };
            if new {
                self.say(format!(
                    "[agent] {id}: {} did not serve it: {why}",
                    hub.name
                ))
                .await;
                self.event(
                    "warn",
                    "release.fetch_failed",
                    format!("{id}: hub {} did not serve it: {why}", hub.name),
                    serde_json::json!({"artifact": id, "kind": kind, "hub": hub.name, "why": why}),
                );
            }
            skipped.push(format!("{}: {why}", hub.name));
        }
        Err(format!(
            "no hub could serve {id}: {}",
            if skipped.is_empty() {
                "no hub is configured".to_string()
            } else {
                skipped.join("; ")
            }
        ))
    }

    async fn say(&self, line: impl Into<String>) {
        let line = line.into();
        let path = self.work().join("run.log");
        let _one = self.log_lock.lock().await;
        if tokio::fs::metadata(&path)
            .await
            .is_ok_and(|m| m.len() >= RUN_LOG_MAX)
        {
            let _ = tokio::fs::rename(&path, self.work().join("run.log.1")).await;
        }
        if let Ok(mut f) = tokio::fs::OpenOptions::new()
            .create(true)
            .append(true)
            .open(&path)
            .await
        {
            let _ = f.write_all(format!("{line}\n").as_bytes()).await;
            // A tokio file hands its bytes to a helper thread: without this the line may still be on its
            // way when the file is dropped, and a reader (the log follower, a test) would not see it yet.
            let _ = f.flush().await;
        }
        drop(_one);
        let _ = self.log.send(line);
    }

    /// One event of the contract: `level` debug · info · warn · error, `kind` release.* env.*
    /// health.* rollback.*.
    fn event(&self, level: &str, kind: &str, text: impl Into<String>, data: serde_json::Value) {
        let e = FleetEvent::new(&self.cfg.name, now(), level, kind, text, data);
        let Ok(json) = serde_json::to_string(&e) else {
            return;
        };
        let mut ev = self.events.locked();
        if ev.0.len() >= EVENTS_KEPT {
            ev.0.pop_front();
        }
        ev.0.push_back(json.clone());
        let _ = ev.1.send(json);
    }

    /// The state as the last change left it. Does not take the lock of `inner`: a stop or a start in
    /// progress does not hold it up (the payload that is being stopped shows as running until it has gone).
    async fn state(&self) -> DeviceState {
        let seen = self.view.locked().clone();
        self.state_with(&seen)
    }

    /// Makes what `inner` holds visible to the readers of [`App::view`]. Called by whoever changed `inner`,
    /// while still holding it.
    fn publish(&self, inner: &Inner) {
        *self.view.locked() = inner.clone();
    }

    /// The state, read while the caller holds `inner`, so that a check made right before a switch
    /// and the switch itself see the same payload.
    fn state_with(&self, inner: &Inner) -> DeviceState {
        let running = inner
            .running
            .as_ref()
            .is_some_and(|r| !r.done.load(Ordering::SeqCst));
        let (rel, mods, error) = match self.histories() {
            Ok((r, m)) => (r, m, None),
            Err(e) => (vec![], vec![], Some(e)),
        };
        let docked = if error.is_some() {
            false
        } else if running {
            // The payload says whether it is on the pad. One that reports no pad at all (perception)
            // leaves no file: it counts as docked.
            pad_says(std::fs::read_to_string(self.work().join("docked")))
        } else {
            // Nothing runs: docked only when nothing was meant to run. A crashed payload, or one that
            // never came up, is unknown, and unknown is not landed.
            !inner.want_running
        };
        // What the payload of the current release says it runs on (a report of an earlier release
        // does not count).
        let libs = std::fs::read_to_string(self.work().join("health.json"))
            .ok()
            .and_then(|t| serde_json::from_str::<Health>(&t).ok())
            .filter(|h| h.release.is_some() && h.release.as_ref() == rel.last())
            .map(|h| h.versions)
            .unwrap_or_default();
        if let (Some(r), false) = (rel.last(), libs.is_empty()) {
            *self.known_libs.locked() = Some((r.clone(), libs.clone()));
        }
        DeviceState {
            name: self.cfg.name.clone(),
            kind: self.cfg.kind,
            agent: AGENT_VERSION.into(),
            release: rel.last().cloned(),
            previous_release: rel.len().checked_sub(2).map(|i| rel[i].clone()),
            releases: self.releases_on_disk(),
            model: mods.last().cloned(),
            previous_model: mods.len().checked_sub(2).map(|i| mods[i].clone()),
            running,
            docked,
            env: inner.env_note.clone(),
            env_prefix: inner.env_prefix.clone(),
            libs,
            uptime_s: self.started.elapsed().as_secs(),
            error,
            cache: self.cache_info(),
            last_fetch: self.last_fetch.locked().clone(),
        }
    }

    /// `pixi` with only the variables it needs (see [`PASS_TO_PIXI`]).
    fn pixi(&self) -> tokio::process::Command {
        let mut c = tokio::process::Command::new(&self.cfg.pixi);
        c.env_clear()
            .env("PATH", BASE_PATH)
            .env("NO_COLOR", "1")
            .stdin(Stdio::null());
        for k in PASS_TO_PIXI {
            if let Some(v) = std::env::var_os(k) {
                c.env(k, v);
            }
        }
        c
    }

    /// Runs `pixi` to its end, or kills it at `deadline`.
    async fn pixi_output(
        &self,
        mut c: tokio::process::Command,
        deadline: tokio::time::Instant,
        limit: u64,
    ) -> anyhow::Result<std::process::Output> {
        c.kill_on_drop(true);
        tokio::time::timeout_at(deadline, c.output())
            .await
            .map_err(|_| {
                anyhow::anyhow!(
                    "pixi did not finish within install-timeout-seconds = {limit} and was stopped"
                )
            })?
            .with_context(|| format!("cannot run pixi ({})", self.cfg.pixi.display()))
    }

    /// The environment of a release that was installed before, from its record alone: no pixi
    /// call, no network. None when there is no record, or the lock or the folder changed since.
    fn recorded_env(&self, id: &str) -> Option<Env> {
        let dir = self.cfg.root.join("releases").join(id);
        let lock = std::fs::read(dir.join("pixi.lock")).ok()?;
        let rec: EnvRecord =
            serde_json::from_str(&std::fs::read_to_string(dir.join(ENV_RECORD)).ok()?).ok()?;
        if rec.lock_sha256 != sha256_hex(&lock) || !Path::new(&rec.prefix).is_dir() {
            return None;
        }
        Some(Env {
            note: format!(
                "locked: ready, installed {:.0} s ago (no pixi call)",
                now() - rec.at
            ),
            prefix: Some(rec.prefix),
            vars: Some(rec.vars),
        })
    }

    /// Makes the release's environment ready to start in. A release with a pixi.lock gets its own
    /// environment in its own folder: `pixi install --locked` (the packages come from pixi's shared
    /// cache, the network only for the ones it lacks), then the activation is recorded. `--locked`
    /// refuses a lock that does not match the manifest; nothing is solved on the device.
    async fn prepare(&self, id: &str) -> anyhow::Result<Env> {
        let dir = self.cfg.root.join("releases").join(id);
        if !dir.join("pixi.lock").exists() {
            self.say(format!(
                "[agent] release {id}: no pixi.lock, the environment step is skipped"
            ))
            .await;
            self.event(
                "debug",
                "env.skipped",
                format!("release {id}: no pixi.lock, the environment step is skipped"),
                serde_json::json!({"release": id}),
            );
            return Ok(Env {
                note: "skipped: no pixi.lock".into(),
                ..Env::default()
            });
        }
        let _one = self.prep.lock().await;
        if let Some(e) = self.recorded_env(id) {
            self.say(format!(
                "[agent] release {id}: environment ready from before ({})",
                e.prefix.as_deref().unwrap_or("?")
            ))
            .await;
            self.event(
                "info",
                "env.ready",
                format!("release {id}: environment ready from before, no pixi call"),
                serde_json::json!({"release": id, "prefix": e.prefix}),
            );
            return Ok(e);
        }
        let lock = std::fs::read(dir.join("pixi.lock"))?;
        let m = read_manifest(&dir)?;
        let environment = m.environment.unwrap_or_else(|| "default".into());
        // One deadline for both pixi calls: a pixi that hangs must not hold the reconcile loop for good,
        // or the device would never read the record that rolls it back.
        let limit = m.install_timeout_seconds.unwrap_or(INSTALL_TIMEOUT_SECONDS);
        let deadline = tokio::time::Instant::now() + Duration::from_secs(limit);
        let manifest = dir.join("pixi.toml");
        let mut sel = vec![
            "--manifest-path".to_string(),
            manifest.display().to_string(),
        ];
        if environment != "default" {
            sel.extend(["-e".to_string(), environment.clone()]);
        }
        self.say(format!("[agent] release {id}: pixi install --locked (environment '{environment}', into the release's own folder)")).await;
        self.event(
            "info",
            "env.install",
            format!("release {id}: pixi install --locked into the release's own folder"),
            serde_json::json!({"release": id, "environment": environment}),
        );
        // The report says `installing` for as long as this takes, however it ends.
        let _installing = Flag::raise(&self.installing);
        let t0 = Instant::now();
        // Hardlinks into pixi's cache instead of APFS clones: several releases' environments then
        // share the bytes of the packages they share (and `du` sees that). The price: a payload
        // that writes into its own environment would write into the cache.
        let mut install = self.pixi();
        install
            .args(["install", "--locked", "--no-ref-links"])
            .args(&sel);
        let out = match self.pixi_output(install, deadline, limit).await {
            Ok(out) => out,
            Err(e) => {
                let _ = std::fs::remove_dir_all(dir.join(".pixi"));
                return Err(e);
            }
        };
        if !out.status.success() {
            let _ = std::fs::remove_dir_all(dir.join(".pixi"));
            anyhow::bail!("pixi install --locked refused:\n{}", tail(&out.stderr, 12));
        }
        let secs = t0.elapsed().as_secs_f64();
        // From here on a failure leaves an installed environment that no record describes, and that is
        // not in any history either (so nothing would ever prune it): it is deleted right away.
        let made: anyhow::Result<Env> = async {
            let mut hook = self.pixi();
            hook.args(["shell-hook", "--json", "--locked"]).args(&sel);
            let hook = self.pixi_output(hook, deadline, limit).await?;
            if !hook.status.success() {
                anyhow::bail!("pixi shell-hook failed:\n{}", tail(&hook.stderr, 12));
            }
            #[derive(Deserialize)]
            struct Hook {
                environment_variables: BTreeMap<String, String>,
            }
            let vars = serde_json::from_slice::<Hook>(&hook.stdout)
                .context("pixi shell-hook --json gave no environment_variables")?
                .environment_variables;
            let prefix = vars
                .get("CONDA_PREFIX")
                .cloned()
                .context("the activation has no CONDA_PREFIX")?;
            let rec = EnvRecord {
                lock_sha256: sha256_hex(&lock),
                environment,
                prefix: prefix.clone(),
                vars: vars.clone(),
                install_seconds: secs,
                at: now(),
            };
            write_atomic(
                &dir.join(ENV_RECORD),
                serde_json::to_string_pretty(&rec)?.as_bytes(),
            )?;
            self.say(format!(
                "[agent] release {id}: environment installed in {secs:.1} s → {prefix}"
            ))
            .await;
            self.event(
                "info",
                "env.installed",
                format!("release {id}: environment installed in {secs:.1} s"),
                serde_json::json!({"release": id, "prefix": prefix, "seconds": secs}),
            );
            Ok(Env {
                note: format!("locked: installed in {secs:.1} s"),
                prefix: Some(prefix),
                vars: Some(vars),
            })
        }
        .await;
        if made.is_err() {
            self.drop_env(id).await;
        }
        made
    }

    /// For a rollback and a reboot: the recorded environment, or (when the record is gone) a new
    /// install, said out loud since it is the one case that may need pixi there.
    async fn env_for_restart(&self, id: &str) -> anyhow::Result<Env> {
        if let Some(e) = self.recorded_env(id) {
            return Ok(e);
        }
        if self
            .cfg
            .root
            .join("releases")
            .join(id)
            .join("pixi.lock")
            .exists()
        {
            self.say(format!(
                "[agent] release {id}: no record of its environment, installing it again"
            ))
            .await;
        }
        self.prepare(id).await
    }

    /// The restart after a reboot. `id` was the current release when the agent came up, and its environment may have
    /// taken minutes to make ready (the record was gone: pixi installs it again), long enough for an update to come in
    /// and start another release. So it is asked again, under the lock the start is made under, what is current now:
    /// a release that is not current any more is not started, and nothing is started over a payload that runs.
    async fn restart_if_still_current(&self, id: &str, env: &Env) -> anyhow::Result<()> {
        let mut inner = self.inner.lock().await;
        let current = self
            .histories()
            .map_err(|e| anyhow::anyhow!("{e}"))?
            .0
            .last()
            .cloned();
        let running = inner
            .running
            .as_ref()
            .filter(|r| !r.done.load(Ordering::SeqCst))
            .map(|r| r.pid);
        let why = match (&current, running) {
            (Some(c), _) if c != id => format!("release {c} is current now"),
            (None, _) => "no release is current now".to_string(),
            (_, Some(pid)) => format!("a payload (pid {pid}) is running already"),
            _ => return self.start(&mut inner, id, env).await,
        };
        self.say(format!("[agent] release {id} was current when the agent started, but {why}: it is not started again")).await;
        self.event(
            "info",
            "release.restart_skipped",
            format!("the restart of release {id} after a reboot was skipped: {why}"),
            serde_json::json!({"release": id, "current": current}),
        );
        Ok(())
    }

    /// SIGTERM to the payload's process group, SIGKILL after its stop timeout.
    async fn stop(&self, inner: &mut Inner) {
        inner.want_running = false;
        let Some(r) = inner
            .running
            .take()
            .filter(|r| !r.done.load(Ordering::SeqCst))
        else {
            self.publish(inner);
            return;
        };
        // Until it has gone, the payload is still there for anyone who asks.
        self.publish(&Inner {
            running: Some(r.clone()),
            ..inner.clone()
        });
        self.say(format!(
            "[agent] stopping the payload (SIGTERM, {} s to finish)",
            r.stop_timeout
        ))
        .await;
        signal_group(r.pid, libc::SIGTERM);
        let until = Instant::now() + Duration::from_secs(r.stop_timeout);
        while Instant::now() < until && !r.done.load(Ordering::SeqCst) {
            tokio::time::sleep(Duration::from_millis(50)).await;
        }
        if !r.done.load(Ordering::SeqCst) {
            self.say("[agent] the payload ignored SIGTERM → SIGKILL")
                .await;
            signal_group(r.pid, libc::SIGKILL);
            tokio::time::sleep(Duration::from_millis(100)).await;
        }
        let _ = std::fs::remove_file(self.work().join("docked"));
        self.publish(inner);
    }

    /// A payload left behind by an earlier agent (it was killed, or crashed) must not run beside a
    /// new copy. The pidfile names its process group; it is stopped (SIGTERM, then SIGKILL after the
    /// stop timeout it was started with) only when the pid is still that very process. Adopting it
    /// would mean a payload whose output and exit nobody reads, so it is replaced instead.
    async fn reap_orphan(&self) {
        let path = self.cfg.root.join(PAYLOAD_PID);
        let Ok(text) = std::fs::read_to_string(&path) else {
            return;
        };
        let Ok(rec) = serde_json::from_str::<PayloadPid>(&text) else {
            self.say(format!(
                "[agent] {} is unreadable; ignoring it",
                path.display()
            ))
            .await;
            let _ = std::fs::remove_file(&path);
            return;
        };
        if is_same_process(&rec) {
            self.say(format!("[agent] found the payload of release {} (pid {}) left by an earlier agent; stopping it before starting a new one", rec.release, rec.pid)).await;
            self.event(
                "warn",
                "release.orphan",
                format!(
                    "an earlier agent left the payload of release {} running (pid {}); stopping it",
                    rec.release, rec.pid
                ),
                serde_json::json!({"release": rec.release, "pid": rec.pid}),
            );
            signal_group(rec.pgid, libc::SIGTERM);
            // A pidfile of an older agent may hold a longer grace than this one allows.
            let until =
                Instant::now() + Duration::from_secs(rec.stop_timeout.min(MAX_STOP_TIMEOUT));
            while Instant::now() < until && is_same_process(&rec) {
                tokio::time::sleep(Duration::from_millis(50)).await;
            }
            if is_same_process(&rec) {
                self.say("[agent] the orphan ignored SIGTERM → SIGKILL")
                    .await;
                signal_group(rec.pgid, libc::SIGKILL);
                tokio::time::sleep(Duration::from_millis(200)).await;
            }
        }
        let _ = std::fs::remove_file(&path);
    }

    /// Starts the release's entrypoint in the environment `prepare` made ready.
    ///
    /// Only one payload runs: a caller that has not stopped the one that does gets an error, not a second start that
    /// would stop it through the pidfile and put itself in its place. (`inner` is held by the caller, so that
    /// "nothing runs" is still true when the payload starts.)
    async fn start(&self, inner: &mut Inner, id: &str, env: &Env) -> anyhow::Result<()> {
        if let Some(r) = inner
            .running
            .as_ref()
            .filter(|r| !r.done.load(Ordering::SeqCst))
        {
            anyhow::bail!("a payload is already running (pid {}); it must be stopped before release {id} is started", r.pid);
        }
        inner.want_running = true;
        self.publish(inner);
        let dir = self.cfg.root.join("releases").join(id);
        let m = read_manifest(&dir)?;
        self.reap_orphan().await;
        let mut argv = m.entrypoint.clone();
        // A report of an earlier payload must not pass for this one's.
        let _ = std::fs::remove_file(self.work().join("health.json"));
        // The agent's own folder goes on PATH too: a payload with no environment may run a tool
        // that ships with the agent (brain-stub).
        let here = std::env::current_exe()
            .ok()
            .and_then(|p| p.parent().map(Path::to_path_buf))
            .unwrap_or_default();
        let mut cmd;
        match &env.vars {
            Some(vars) => {
                // Only the release's environment: its activation, a few facts about the device, RII_*.
                let path = format!(
                    "{}:{}",
                    vars.get("PATH").map(String::as_str).unwrap_or(BASE_PATH),
                    here.display()
                );
                if let Some(exe) = which(&argv[0], &path) {
                    argv[0] = exe.display().to_string();
                }
                cmd = tokio::process::Command::new(&argv[0]);
                cmd.env_clear().envs(vars);
                for k in PASS_TO_PAYLOAD {
                    if let Some(v) = std::env::var_os(k) {
                        cmd.env(k, v);
                    }
                }
                for (k, v) in
                    std::env::vars_os().filter(|(k, _)| k.to_string_lossy().starts_with("LC_"))
                {
                    cmd.env(k, v);
                }
                cmd.env("PATH", path);
            }
            None => {
                // No pixi.lock, no environment of its own: the payload runs in the AGENT's environment
                // (what a lock-less payload sees is documented in docs/interfaces.md §4).
                cmd = tokio::process::Command::new(&argv[0]);
                cmd.env(
                    "PATH",
                    format!(
                        "{}:{}",
                        here.display(),
                        std::env::var("PATH").unwrap_or_default()
                    ),
                );
            }
        }
        inner.env_note = Some(env.note.clone());
        inner.env_prefix = env.prefix.clone();
        self.publish(inner);
        let model = self
            .history("model-history.json")?
            .last()
            .cloned()
            .unwrap_or_default();
        cmd.args(&argv[1..])
            .current_dir(&dir)
            .env("RII_NAME", &self.cfg.name)
            // The folder of this device's certificate: the payload's brain speaks Zenoh over mutual TLS with it (as this device).
            .env("RII_TLS_DIR", &self.cfg.tls.dir)
            .env("RII_KIND", self.cfg.kind.to_string())
            .env("RII_INDEX", self.cfg.index.to_string())
            .env("RII_RELEASE", id)
            .env("RII_MODEL", &model)
            .env(
                "RII_MODEL_DIR",
                self.cfg
                    .root
                    .join("models")
                    .join(format!("{model}{MODEL_DIR_SUFFIX}")),
            )
            .env("RII_ROOT", &self.cfg.root)
            .env("RII_WORK", self.work())
            .stdin(Stdio::null())
            .stdout(Stdio::piped())
            .stderr(Stdio::piped())
            .process_group(0)
            .kill_on_drop(true);
        let mut child = cmd.spawn().map_err(|e| {
            anyhow::anyhow!("cannot start the entrypoint '{}': {e}", argv.join(" "))
        })?;
        // The child is its own process group leader (process_group(0)), so its pid is the group id.
        // A missing or tiny pid must never reach kill(-pid): 0 would signal the agent's own group.
        let pid = match child.id().map(|p| p as i32) {
            Some(p) if p > 1 => p,
            other => {
                let _ = child.start_kill();
                anyhow::bail!(
                    "the entrypoint '{}' started but has no usable pid ({other:?})",
                    argv.join(" ")
                );
            }
        };
        let stop_timeout = m.stop_timeout_seconds.unwrap_or(10).min(MAX_STOP_TIMEOUT);
        let pidrec = PayloadPid {
            pid,
            pgid: pid,
            started: proc_started(pid).unwrap_or_default(),
            release: id.to_string(),
            stop_timeout,
        };
        if let Err(e) = write_atomic(
            &self.cfg.root.join(PAYLOAD_PID),
            serde_json::to_string(&pidrec)?.as_bytes(),
        ) {
            self.say(format!("[agent] cannot write {PAYLOAD_PID}: {e}; a restart of the agent could not find this payload")).await;
        }
        self.say(format!(
            "[agent] release {id}: started '{}' (pid {pid}; environment: {})",
            argv.join(" "),
            env.note
        ))
        .await;
        for (tag, pipe) in [
            (
                "out",
                child
                    .stdout
                    .take()
                    .map(|p| Box::new(p) as Box<dyn tokio::io::AsyncRead + Unpin + Send>),
            ),
            ("err", child.stderr.take().map(|p| Box::new(p) as _)),
        ] {
            if let Some(p) = pipe {
                tokio::spawn(self.clone().pump_output(tag, p));
            }
        }
        let done = Arc::new(AtomicBool::new(false));
        let (d, app, rid) = (done.clone(), self.clone(), id.to_string());
        tokio::spawn(async move {
            let status = child.wait().await;
            d.store(true, Ordering::SeqCst);
            // The pidfile is this payload's: another one may have been written since.
            let pf = app.cfg.root.join(PAYLOAD_PID);
            if std::fs::read_to_string(&pf)
                .ok()
                .and_then(|t| serde_json::from_str::<PayloadPid>(&t).ok())
                .is_some_and(|r| r.pid == pid)
            {
                let _ = std::fs::remove_file(pf);
            }
            // A signal is the agent stopping it (an update, a rollback, a stop); a code of its own
            // other than 0 is the payload failing.
            let level = match &status {
                Ok(s) if s.success() => "info",
                Ok(s) if s.code().is_none() => "debug",
                _ => "error",
            };
            let said = status
                .map(|s| s.to_string())
                .unwrap_or_else(|e| e.to_string());
            app.starts.locked().last_exit = Some(said.clone());
            app.event(
                level,
                "release.exited",
                format!("the payload exited: {said}"),
                serde_json::json!({"release": rid}),
            );
            app.say(format!("[agent] the payload exited: {said}")).await;
        });
        self.starts.locked().count += 1;
        inner.running = Some(Running {
            pid,
            stop_timeout,
            done,
            command: argv,
            started_at: now(),
        });
        self.publish(inner);
        Ok(())
    }

    /// A drone is switched only on the pad (or with a dead payload: nothing airborne to interrupt), and
    /// the caller has checked so when it started. Making a release ready can take minutes, so this asks
    /// again under `inner`, right before the old payload would be stopped. Refused: 409, which the
    /// reconcile loop treats as transient (the environment is recorded, so the retry costs nothing).
    async fn refuse_if_airborne(&self, inner: &Inner, what: &str) -> Result<(), Fail> {
        if self.cfg.kind == Kind::Drone && !may_switch(&self.state_with(inner)) {
            let why = format!("{AIRBORNE}: {what} is ready but the drone is flying, nothing was switched; it is tried again on the pad");
            self.say(format!("[agent] {why}")).await;
            return Err(fail(StatusCode::CONFLICT, why));
        }
        Ok(())
    }

    /// Deletes the pixi environment of a release that is not going to run (its files stay). Said out loud.
    async fn drop_env(&self, id: &str) {
        let dir = self.cfg.root.join("releases").join(id);
        if dir.join(".pixi").exists() {
            let _ = std::fs::remove_dir_all(dir.join(".pixi"));
            let _ = std::fs::remove_file(dir.join(ENV_RECORD));
            self.say(format!(
                "[agent] the environment of {id} is removed (its files stay)"
            ))
            .await;
            self.event(
                "info",
                "env.removed",
                format!("the environment of {id} is removed (its files stay)"),
                serde_json::json!({"release": id}),
            );
        }
    }

    /// Copies one of the payload's output pipes to the log, line by line. A line that is not UTF-8
    /// is logged with the bad bytes replaced; the pipe is read until the payload closes it, whatever
    /// it holds, because a reader that stops makes the payload's next write fail with EPIPE.
    async fn pump_output(self, tag: &str, pipe: impl tokio::io::AsyncRead + Unpin) {
        let mut r = BufReader::new(pipe);
        let mut buf = Vec::new();
        loop {
            buf.clear();
            match r.read_until(b'\n', &mut buf).await {
                Ok(0) => return,
                Ok(_) => {
                    let line = String::from_utf8_lossy(&buf);
                    let line = line.trim_end_matches(['\n', '\r']);
                    self.say(if tag == "err" {
                        format!("[stderr] {line}")
                    } else {
                        line.to_string()
                    })
                    .await;
                }
                Err(e) => {
                    self.say(format!("[agent] reading the payload's output failed ({e}); the rest of it is dropped")).await;
                    let _ = tokio::io::copy(&mut r, &mut tokio::io::sink()).await;
                    return;
                }
            }
        }
    }

    /// A hub only stores releases, so they are in no history and [`App::prune`] never sees them: the
    /// unpacked folders are bounded like the cache, `keep * 2` newest, `just_stored` among them.
    fn prune_stored(&self, just_stored: &str) {
        let Ok(history) = self.history("history.json") else {
            return;
        };
        let dir = self.cfg.root.join("releases");
        let mut stored: Vec<(SystemTime, String)> = self
            .releases_on_disk()
            .into_iter()
            .filter(|id| id != just_stored && !history.contains(id))
            .filter_map(|id| Some((std::fs::metadata(dir.join(&id)).ok()?.modified().ok()?, id)))
            .collect();
        stored.sort_by(|a, b| b.cmp(a));
        for (_, id) in stored
            .into_iter()
            .skip((self.cfg.keep * 2).saturating_sub(1))
        {
            let _ = std::fs::remove_dir_all(dir.join(id));
        }
    }

    /// Drops the oldest releases beyond `keep`; never the current one or the one before it.
    fn prune(&self) {
        // A history that cannot be read must never make a release look unused: prune nothing.
        let Ok(h) = self.history("history.json") else {
            return;
        };
        let pinned: Vec<&String> = h.iter().rev().take(2).collect();
        let mut by_age: Vec<String> = Vec::new();
        for id in h.iter().rev() {
            if !by_age.contains(id) {
                by_age.push(id.clone());
            }
        }
        for id in self.releases_on_disk() {
            let rank = by_age.iter().position(|x| *x == id).unwrap_or(usize::MAX);
            if rank >= self.cfg.keep && !pinned.contains(&&id) && rank != usize::MAX {
                let _ = std::fs::remove_dir_all(self.cfg.root.join("releases").join(&id));
            }
        }
    }
}

#[derive(Deserialize)]
struct RunQ {
    hash: Option<String>,
    start: Option<bool>,
}

impl App {
    /// Makes `id` the current release. The history is written first (a failure there touches
    /// nothing), then the payload is stopped and `id` started. If it does not start, the old history
    /// is written back and the previous release is started again; the error says what became of the
    /// device, so that nobody has to guess whether it still flies.
    async fn activate(
        &self,
        inner: &mut Inner,
        id: &str,
        env: &Env,
        old_h: &[String],
        new_h: &[String],
    ) -> Result<(), String> {
        self.save_history("history.json", new_h)
            .map_err(|e| format!("cannot write history.json ({e}); nothing was stopped"))?;
        *self.activated_at.locked() = now();
        self.stop(inner).await;
        let Err(e) = self.start(inner, id, env).await else {
            return Ok(());
        };
        let mut msg = format!("release {id} could not be started: {e:#}");
        let restore = self.save_history("history.json", old_h);
        match (old_h.last(), restore) {
            (Some(prev), Ok(())) => {
                self.say(format!("[agent] release {id} did not start ({e:#}); bringing {prev} back")).await;
                let back = match self.env_for_restart(prev).await {
                    Ok(penv) => self.start(inner, prev, &penv).await,
                    Err(pe) => Err(pe),
                };
                match back {
                    Ok(()) => {
                        msg.push_str(&format!("; the previous release {prev} was started again and is running"));
                        self.event("error", "release.start_failed", format!("release {id} did not start; the previous release {prev} was started again"), serde_json::json!({"release": id, "restored": prev}));
                    }
                    Err(be) => {
                        msg.push_str(&format!("; the previous release {prev} could NOT be started again either ({be:#}): nothing is running on this device"));
                        self.event("error", "release.start_failed", format!("release {id} did not start and the previous release {prev} could not be restarted: nothing is running"), serde_json::json!({"release": id, "previous": prev}));
                    }
                }
            }
            (Some(prev), Err(we)) => msg.push_str(&format!("; and history.json could not be restored ({we}): it names {id} but nothing is running; the previous release was {prev}")),
            (None, _) => msg.push_str("; there was no previous release: nothing is running on this device"),
        }
        Err(msg)
    }
}

async fn post_runs(
    State(app): State<App>,
    Query(q): Query<RunQ>,
    body: Bytes,
) -> Result<Json<DeviceState>, Fail> {
    app.guard()?;
    let id = hash_id(&body);
    if let Some(said) = q.hash.as_ref().filter(|h| **h != id) {
        return Err(fail(
            StatusCode::BAD_REQUEST,
            format!("the archive hashes to {id}, the request says {said}"),
        ));
    }
    *app.last_fetch.locked() = None;
    let sha = sha256_hex(&body);
    install_release(&app, &body, id, &sha, q.start.unwrap_or(true), false).await
}

/// Unpacks a release (when it is not on the disk yet) and, with `start`, makes it current.
/// `bytes` may be empty when the release is already unpacked. `on_pad_only`: the caller is the pull
/// path (`/install`, the reconcile loop), which switches a drone only on the pad; the environment may
/// take minutes to make ready, so this is checked once more right before the old payload is stopped.
/// (`POST /runs` is the operator's own command and is not held to the pad.)
async fn install_release(
    app: &App,
    bytes: &[u8],
    id: String,
    sha256: &str,
    start: bool,
    on_pad_only: bool,
) -> Result<Json<DeviceState>, Fail> {
    let dir = app.cfg.root.join("releases").join(&id);
    if dir.exists() {
        app.check_release_sha(&id, sha256)?;
    } else {
        unpack(bytes, &dir).map_err(|e| fail(StatusCode::BAD_REQUEST, e))?;
        // The hash goes down at once after it: a folder with no hash beside it (a crash in between) is refused
        // later, not taken for a release nobody can vouch for.
        if let Err(e) = app.record_sha("releases", &id, sha256) {
            let _ = std::fs::remove_dir_all(&dir);
            return Err(oops(e));
        }
    }
    // A hub keeps every archive it is given, also when the release was unpacked before (the cache
    // evicts older entries, a crash may have come between the unpack and the cache): what a hub says
    // it holds is what a drone can fetch.
    if !bytes.is_empty() {
        app.cache_put("releases", &id, bytes).map_err(oops)?;
    }
    read_manifest(&dir).map_err(|e| fail(StatusCode::BAD_REQUEST, e))?;
    if start {
        // The new environment is made ready while the old payload still runs: a refused install
        // leaves the device exactly as it was (same payload, same history).
        let env = match app.prepare(&id).await {
            Ok(e) => e,
            Err(e) => {
                let running = app
                    .history("history.json")
                    .ok()
                    .and_then(|h| h.last().cloned())
                    .unwrap_or_else(|| "nothing".into());
                app.say(format!("[agent] release {id}: NOT started, its environment could not be prepared; {running} keeps running — {e:#}")).await;
                let first = format!("{e:#}")
                    .lines()
                    .find(|l| !l.trim().is_empty())
                    .unwrap_or("")
                    .to_string();
                app.event("error", "env.refused", format!("release {id} NOT started: its environment could not be prepared ({first}); {running} keeps running"), serde_json::json!({"release": id, "keeps": running, "error": format!("{e:#}")}));
                return Err(fail(StatusCode::UNPROCESSABLE_ENTITY, format!("release {id}: the environment could not be prepared, the device keeps {running}: {e:#}")));
            }
        };
        let mut inner = app.inner.lock().await;
        if on_pad_only {
            app.refuse_if_airborne(&inner, &format!("release {id}"))
                .await?;
        }
        let old = app.history("history.json").map_err(oops)?;
        let previous = old.last().cloned();
        let mut new = old.clone();
        if new.last() != Some(&id) {
            new.push(id.clone());
        }
        if let Err(e) = app.activate(&mut inner, &id, &env, &old, &new).await {
            // The release did not start: its packages would only sit on the disk (the files stay, as
            // after a rollback). Not when history.json still names it (the old one could not be
            // written back): it is what the device will try to start next.
            if app
                .history("history.json")
                .ok()
                .and_then(|h| h.last().cloned())
                .as_deref()
                != Some(id.as_str())
            {
                app.drop_env(&id).await;
            }
            return Err(oops(e));
        }
        drop(inner);
        app.prune();
        app.event(
            "info",
            "release.started",
            format!("release {id} started (before: {}; environment: {})", previous.as_deref().unwrap_or("nothing"), env.note),
            serde_json::json!({"release": id, "previous": previous, "env": env.note, "prefix": env.prefix}),
        );
    } else {
        if app.cfg.kind == Kind::Hub {
            app.prune_stored(&id);
        }
        app.say(format!("[agent] release {id}: stored, not started"))
            .await;
        app.event(
            "info",
            "release.stored",
            format!("release {id} stored in the cache, not started"),
            serde_json::json!({"release": id}),
        );
    }
    Ok(Json(app.state().await))
}

#[derive(Deserialize)]
struct InstallQ {
    release: Option<String>,
    model: Option<String>,
    /// The whole SHA-256 of the artifact: the command is signed with it, and what is fetched must hash to it.
    sha256: Option<String>,
}

/// `sha256` is the whole hash and `id` starts with its first 16 characters (a model's id is `<16 hex>-<name>`).
fn check_sha_of_id(kind: &str, id: &str, sha: &str) -> Result<(), Fail> {
    let short = if kind == "models" {
        id.split_once('-').map(|(h, _)| h).unwrap_or("")
    } else {
        id
    };
    if sha.len() != 64
        || !sha.bytes().all(|b| b.is_ascii_hexdigit())
        || !sha.starts_with(short)
        || short.len() != 16
    {
        return Err(fail(
            StatusCode::BAD_REQUEST,
            format!("the SHA-256 '{sha}' is not the whole hash that {id} is the start of"),
        ));
    }
    Ok(())
}

/// The small command: install this artifact, getting its bytes from the hubs. Only a drone that is on
/// the pad does it: a drone in flight is not asked to download anything.
async fn post_install(
    State(app): State<App>,
    Query(q): Query<InstallQ>,
) -> Result<Json<DeviceState>, Fail> {
    app.guard()?;
    let (kind, id) = match (&q.release, &q.model) {
        (Some(r), None) => ("releases", r.clone()),
        (None, Some(m)) => ("models", m.clone()),
        _ => {
            return Err(fail(
                StatusCode::BAD_REQUEST,
                "give exactly one of ?release=<id> and ?model=<id>",
            ))
        }
    };
    if app.cfg.kind == Kind::Drone && !app.state().await.docked {
        return Err(fail(
            StatusCode::CONFLICT,
            "not docked: a drone fetches and installs only on the pad",
        ));
    }
    let Some(sha) = q.sha256 else {
        return Err(fail(StatusCode::BAD_REQUEST, "give the artifact's whole SHA-256 as ?sha256=… (the id is only its first 16 characters)"));
    };
    check_sha_of_id(kind, &id, &sha)?;
    do_install(&app, kind, id, &sha).await?;
    Ok(Json(app.state().await))
}

/// Fetches `id` from the hubs (unless the release is on the disk already) and makes it current. The
/// caller has checked that the drone may switch (on the pad); the reconcile loop does so itself.
async fn do_install(app: &App, kind: &str, id: String, sha256: &str) -> Result<(), Fail> {
    check_sha_of_id(kind, &id, sha256)?;
    if !plain_name(&id) {
        return Err(fail(StatusCode::BAD_REQUEST, "the id must be a plain name"));
    }
    if app.cfg.hubs.is_empty() {
        return Err(fail(StatusCode::CONFLICT, "this agent has no hub to fetch from (start it with --hub name=url), send it the bytes directly instead"));
    }
    *app.last_fetch.locked() = None;
    if kind == "releases"
        && app
            .cfg
            .root
            .join("releases")
            .join(&id)
            .join("pixi.toml")
            .exists()
    {
        app.say(format!(
            "[agent] release {id} is already on the disk, nothing to fetch"
        ))
        .await;
        return install_release(app, &[], id, sha256, true, true)
            .await
            .map(|_| ());
    }
    let (bytes, info) = app
        .fetch(kind, &id, sha256)
        .await
        .map_err(|e| fail(StatusCode::BAD_GATEWAY, e))?;
    *app.last_fetch.locked() = Some(info);
    if kind == "releases" {
        install_release(app, &bytes, id, sha256, true, true)
            .await
            .map(|_| ())
    } else {
        let name = id
            .split_once('-')
            .map(|(_, n)| n.to_string())
            .unwrap_or_default();
        install_model(app, &bytes, &name).await.map(|_| ())
    }
}

/// A file name that is one path component, safe to put under a folder of ours.
fn plain_name(n: &str) -> bool {
    !n.is_empty() && !n.contains(['/', '\\']) && !n.starts_with('.')
}

/// A hub serves what it was given, byte for byte; the drone checks the hash.
async fn get_cache(
    State(app): State<App>,
    axum::extract::Path((kind, id)): axum::extract::Path<(String, String)>,
) -> Result<Vec<u8>, Fail> {
    if app.cfg.kind != Kind::Hub || !(kind == "releases" || kind == "models") || !plain_name(&id) {
        return Err(fail(StatusCode::NOT_FOUND, "no such artifact here"));
    }
    tokio::fs::read(app.cache_dir(&kind).join(&id))
        .await
        .map_err(|_| {
            fail(
                StatusCode::NOT_FOUND,
                format!("{id} is not in this hub's cache"),
            )
        })
}

async fn post_stop(State(app): State<App>) -> Json<DeviceState> {
    let mut inner = app.inner.lock().await;
    app.stop(&mut inner).await;
    drop(inner);
    Json(app.state().await)
}

#[derive(Deserialize)]
struct RollbackQ {
    /// The release (or model) to go back to. Asking for the one that is already current is a no-op,
    /// so the same call twice never goes two steps back. Without it: one step back from the
    /// current one (relative, so not repeatable).
    to: Option<String>,
}

async fn post_rollback(
    State(app): State<App>,
    Query(q): Query<RollbackQ>,
) -> Result<Json<DeviceState>, Fail> {
    do_rollback(&app, q.to, false).await?;
    Ok(Json(app.state().await))
}

/// What a rollback does to the release history `h`: `(the release left, the release gone back to, the
/// history afterwards)`; None when `to` is the current release already.
fn rollback_plan(
    h: &[String],
    to: &Option<String>,
) -> Result<Option<(String, String, Vec<String>)>, Fail> {
    let mut new = h.to_vec();
    let Some(bad) = h.last().cloned() else {
        return Err(fail(
            StatusCode::CONFLICT,
            "there is no release to roll back from",
        ));
    };
    let prev = match to {
        Some(to) if *to == bad => return Ok(None),
        Some(to) => {
            let Some(pos) = h.iter().rposition(|x| x == to) else {
                return Err(fail(
                    StatusCode::CONFLICT,
                    format!(
                        "release {to} was never current on this device (history: {})",
                        h.join(", ")
                    ),
                ));
            };
            new.truncate(pos + 1);
            to.clone()
        }
        None => {
            new.pop();
            let Some(prev) = new.last() else {
                return Err(fail(
                    StatusCode::CONFLICT,
                    "there is no previous release to roll back to",
                ));
            };
            prev.clone()
        }
    };
    Ok(Some((bad, prev, new)))
}

/// Goes back to release `to` (the one before the current one when None). `on_pad_only`: see
/// [`install_release`].
async fn do_rollback(app: &App, to: Option<String>, on_pad_only: bool) -> Result<(), Fail> {
    let (cur, _) = app.guard()?;
    let Some((_, prev, _)) = rollback_plan(&cur, &to)? else {
        app.say(format!(
            "[agent] rollback to {}: it is already current, nothing to do",
            to.as_deref().unwrap_or_default()
        ))
        .await;
        return Ok(());
    };
    if !app.cfg.root.join("releases").join(&prev).exists() {
        return Err(fail(
            StatusCode::CONFLICT,
            format!("release {prev} is no longer on the disk"),
        ));
    }
    // The target's folder still holds its environment: switching back is a restart from the
    // record, with no pixi call and no network.
    let env = app.env_for_restart(&prev).await.map_err(oops)?;
    let mut inner = app.inner.lock().await;
    if on_pad_only {
        app.refuse_if_airborne(&inner, &format!("release {prev}"))
            .await?;
    }
    // The history is read again under the lock: another change may have come in while the environment
    // was made ready, and the history that is written back must be the one this rollback is made from.
    let (old, _) = app.guard()?;
    let Some((bad, prev_now, new_h)) = rollback_plan(&old, &to)? else {
        app.say(format!(
            "[agent] rollback to {prev}: it is already current, nothing to do"
        ))
        .await;
        return Ok(());
    };
    if prev_now != prev {
        return Err(fail(StatusCode::CONFLICT, format!("the release history changed while the rollback to {prev} was being prepared; ask again")));
    }
    app.say(format!("[agent] rollback: {bad} → {prev}")).await;
    app.activate(&mut inner, &prev, &env, &old, &new_h)
        .await
        .map_err(oops)?;
    drop(inner);
    app.event(
        "warn",
        "rollback.release",
        format!(
            "rolled back: release {bad} → {prev} (environment: {})",
            env.note
        ),
        serde_json::json!({"from": bad, "to": prev, "env": env.note}),
    );
    // The rolled-back release stays (files only, a few KB); its environment goes, so a bad update
    // does not keep its packages on the device. Sent again, it is installed again from the cache.
    let bad_env = app.cfg.root.join("releases").join(&bad).join(".pixi");
    if bad_env.exists() {
        let _ = std::fs::remove_dir_all(&bad_env);
        let _ = std::fs::remove_file(app.cfg.root.join("releases").join(&bad).join(ENV_RECORD));
        app.say(format!(
            "[agent] rollback: the environment of {bad} is removed"
        ))
        .await;
        app.event(
            "info",
            "rollback.env_removed",
            format!("the environment of {bad} is removed (its files stay)"),
            serde_json::json!({"release": bad}),
        );
    }
    // So do the ones a `--to` skipped over: they left the history, nothing would ever prune them.
    let skipped: Vec<&String> = old
        .iter()
        .filter(|x| !new_h.contains(x) && **x != bad)
        .collect();
    for id in skipped {
        app.drop_env(id).await;
    }
    Ok(())
}

#[derive(Deserialize)]
struct ModelQ {
    name: String,
    /// false: a hub only keeps the file for the drones to fetch; it does not make it current.
    start: Option<bool>,
}

async fn post_models(
    State(app): State<App>,
    Query(q): Query<ModelQ>,
    body: Bytes,
) -> Result<Json<DeviceState>, Fail> {
    app.guard()?;
    *app.last_fetch.locked() = None;
    if !plain_name(&q.name) {
        return Err(fail(
            StatusCode::BAD_REQUEST,
            "the model name must be a plain file name",
        ));
    }
    if q.start == Some(false) {
        let id = format!("{}-{}", hash_id(&body), q.name);
        app.cache_put("models", &id, &body).map_err(oops)?;
        app.say(format!("[agent] model {id}: stored, not made current"))
            .await;
        app.event(
            "info",
            "release.stored",
            format!("model {id} stored in the cache, not made current"),
            serde_json::json!({"model": id}),
        );
        return Ok(Json(app.state().await));
    }
    install_model(&app, &body, &q.name).await
}

/// Refuses a model: says so in the log and the events and gives the 422 that the reconcile loop turns into the phase `refused`.
async fn refuse_model(app: &App, id: &str, why: String) -> Fail {
    app.say(format!("[agent] model {id}: refused: {why}")).await;
    app.event(
        "error",
        "model.refused",
        format!("model {id}: refused: {why}"),
        serde_json::json!({"model": id, "why": why}),
    );
    fail(StatusCode::UNPROCESSABLE_ENTITY, why)
}

/// Adds one fetch of a model's file to what the drone tells of this install (`last_fetch`: one line for the whole model).
fn note_model_fetch(app: &App, id: &str, info: FetchInfo) {
    let mut g = app.last_fetch.locked();
    match g.as_mut() {
        Some(f) => {
            f.bytes += info.bytes;
            f.ms += info.ms;
            f.skipped.extend(info.skipped);
        }
        None => {
            *g = Some(FetchInfo {
                artifact: id.to_string(),
                ..info
            })
        }
    }
}

/// Installs the model whose manifest is `body` (a file `<name>.toml`) and makes it the current one. A model is a manifest and the files
/// it names (docs/detector.md); nothing here runs a package manager. In this order, and the first thing wrong refuses the model:
/// 1. the manifest is one of this build's schema, and the id's name is the manifest's own;
/// 2. the drone's payload can fly it (`Manifest::fits`, from the versions the payload reports): checked before a single file is fetched;
/// 3. each file the manifest names is taken from the drone's own stash (sent ahead of the manifest) or from a hub, and hashes to
///    the manifest's hash; the network's opset is the one the manifest names;
/// 4. the model is published whole, in `models/<id>.d/`, by one rename, beside the models that were there: nothing of an older
///    model is touched;
/// 5. the history, which names the current model, is written atomically. Going back is the same step to the previous name.
///
/// The manifest's own hash is checked by the caller: `fetch` against the record's whole SHA-256, or the id of a direct send.
async fn install_model(app: &App, body: &[u8], name: &str) -> Result<Json<DeviceState>, Fail> {
    let sha = sha256_hex(body);
    let id = format!("{}-{}", &sha[..16], name);
    let dir = app.cfg.root.join("models");
    std::fs::create_dir_all(&dir).map_err(oops)?;
    let m = match ModelManifest::parse(body) {
        Ok(m) => m,
        Err(e) => {
            return Err(refuse_model(
                app,
                &id,
                format!("REFUSED: {id} is not a model manifest: {e:#}"),
            )
            .await)
        }
    };
    if name != m.wire_name() {
        return Err(refuse_model(app, &id, format!("REFUSED: the id {id} names the model '{name}', but the manifest with that hash is the model '{}'", m.name)).await);
    }
    // The same id for another file (the id is 16 characters of the hash): what is in the folder is not written over.
    let out = dir.join(format!("{id}{MODEL_DIR_SUFFIX}"));
    if let Some(h) = app
        .recorded_sha("models", &id)
        .filter(|h| *h != sha && out.exists())
    {
        return Err(fail(StatusCode::UNPROCESSABLE_ENTITY, format!("REFUSED: model {id} on this device is another file (SHA-256 {h}) than this one (SHA-256 {sha}); they share the 16 characters of the id")));
    }
    // The ground check: what the drone's payload says it runs, against what the model needs. Before any file is fetched.
    if app.cfg.kind == Kind::Drone {
        let st = app.state().await;
        let libs = match (st.libs.is_empty(), app.known_libs.locked().clone()) {
            (true, Some((rel, known))) if st.release.as_ref() == Some(&rel) => known,
            _ => st.libs,
        };
        match m.fits(&libs) {
            Ok(rii_proto::model::Fit::Runs { runtime, found }) => app.say(format!("[agent] model {id}: the payload runs {runtime} {found}, which the model needs ({} >= {})", m.compat.runtime, m.compat.min_version)).await,
            Ok(rii_proto::model::Fit::Emulated) => app.say(format!("[agent] model {id}: the payload is a brain: it flies the model's rates and does not load the network, so no runtime is checked")).await,
            Err(why) => return Err(refuse_model(app, &id, why).await),
        }
    }
    let _one = app.prep.lock().await;
    let complete = out.join("model.toml").is_file()
        && app.recorded_sha("models", &id).as_deref() == Some(sha.as_str());
    let mut staged: Vec<String> = vec![id.clone()];
    if !complete {
        let mut files: Vec<(rii_proto::model::ModelFile, Vec<u8>)> = vec![];
        for f in m.files() {
            let fid = f.id();
            staged.push(fid.clone());
            let stash = app.cache_dir("models").join(&fid);
            let bytes = match std::fs::read(&stash) {
                Ok(b) if sha256_hex(&b) == f.sha256 => b,
                Ok(b) => return Err(refuse_model(app, &id, format!("REFUSED: {} was sent with SHA-256 {}, the manifest names {}", f.name, sha256_hex(&b), f.sha256)).await),
                Err(_) if app.cfg.hubs.is_empty() => return Err(fail(StatusCode::CONFLICT, format!("{} (id {fid}) was not sent to this device ahead of the manifest, and it has no hub to fetch it from", f.name))),
                Err(_) => {
                    let (b, info) = app.fetch("models", &fid, &f.sha256).await.map_err(|e| fail(StatusCode::BAD_GATEWAY, e))?;
                    note_model_fetch(app, &id, info);
                    b
                }
            };
            files.push((f, bytes));
        }
        if let Err(e) = m.check_network(&files[0].1) {
            return Err(refuse_model(app, &id, format!("{e:#}")).await);
        }
        // Published whole or not at all: the folder appears by one rename.
        let tmp = dir.join(format!("{id}{MODEL_DIR_SUFFIX}.tmp"));
        let _ = std::fs::remove_dir_all(&tmp);
        std::fs::create_dir_all(&tmp).map_err(oops)?;
        let written = (|| -> std::io::Result<()> {
            write_atomic(&tmp.join("model.toml"), body)?;
            for (f, bytes) in &files {
                write_atomic(&tmp.join(&f.name), bytes)?;
            }
            Ok(())
        })();
        if let Err(e) = written {
            let _ = std::fs::remove_dir_all(&tmp);
            return Err(oops(e));
        }
        let _ = std::fs::remove_dir_all(&out); // an unfinished folder of an earlier try, never a complete one (`complete` above)
        std::fs::rename(&tmp, &out).map_err(oops)?;
        app.record_sha("models", &id, &sha).map_err(oops)?;
    }
    if app.cfg.kind == Kind::Hub {
        app.cache_put("models", &id, body).map_err(oops)?;
    }
    let inner = app.inner.lock().await;
    let (_, mut h) = app.guard()?;
    if h.last() != Some(&id) {
        h.push(id.clone());
    }
    app.save_history("model-history.json", &h).map_err(oops)?;
    let _ = std::fs::remove_file(app.work().join("health.json"));
    drop(inner);
    if app.cfg.kind == Kind::Drone {
        for s in staged {
            let _ = std::fs::remove_file(app.cache_dir("models").join(s));
        }
    }
    app.say(format!(
        "[agent] model {id}: current (the code release is untouched)"
    ))
    .await;
    app.event(
        "info",
        "release.model",
        format!("model {id} is current (the code release is untouched)"),
        serde_json::json!({"model": id}),
    );
    Ok(Json(app.state().await))
}

async fn post_models_rollback(
    State(app): State<App>,
    Query(q): Query<RollbackQ>,
) -> Result<Json<DeviceState>, Fail> {
    do_models_rollback(&app, q.to).await?;
    Ok(Json(app.state().await))
}

/// Back to "no model": the way back from the first model this device ever had. The model files stay
/// in `models/` and in the cache; only the history, which names the current model, is emptied.
pub(crate) async fn do_models_clear(app: &App) -> Result<(), Fail> {
    let inner = app.inner.lock().await;
    let (_, h) = app.guard()?;
    let Some(bad) = h.last().cloned() else {
        app.say("[agent] model rollback to none: there is no model, nothing to do".to_string())
            .await;
        return Ok(());
    };
    app.save_history("model-history.json", &[]).map_err(oops)?;
    let _ = std::fs::remove_file(app.work().join("health.json"));
    drop(inner);
    app.say(format!("[agent] model rollback: {bad} → no model"))
        .await;
    app.event(
        "warn",
        "rollback.model",
        format!("rolled back: model {bad} → no model"),
        serde_json::json!({"from": bad, "to": rii_proto::NO_MODEL}),
    );
    Ok(())
}

async fn do_models_rollback(app: &App, to: Option<String>) -> Result<(), Fail> {
    if to.as_deref() == Some(rii_proto::NO_MODEL) {
        return do_models_clear(app).await;
    }
    let inner = app.inner.lock().await;
    let (_, mut h) = app.guard()?;
    let Some(bad) = h.last().cloned() else {
        return Err(fail(
            StatusCode::CONFLICT,
            "there is no model to roll back from",
        ));
    };
    match &to {
        Some(to) if *to == bad => {
            app.say(format!(
                "[agent] model rollback to {to}: it is already current, nothing to do"
            ))
            .await;
            return Ok(());
        }
        Some(to) => {
            let Some(pos) = h.iter().rposition(|x| x == to) else {
                return Err(fail(
                    StatusCode::CONFLICT,
                    format!(
                        "model {to} was never current on this device (history: {})",
                        h.join(", ")
                    ),
                ));
            };
            h.truncate(pos + 1);
        }
        None => {
            if h.len() < 2 {
                return Err(fail(
                    StatusCode::CONFLICT,
                    "there is no previous model to roll back to",
                ));
            }
            h.pop();
        }
    }
    app.save_history("model-history.json", &h).map_err(oops)?;
    drop(inner);
    let now_on = h.last().cloned().unwrap_or_default();
    app.say(format!("[agent] model rollback: {bad} → {now_on}"))
        .await;
    app.event(
        "warn",
        "rollback.model",
        format!("rolled back: model {bad} → {now_on}"),
        serde_json::json!({"from": bad, "to": now_on}),
    );
    Ok(())
}

async fn get_state(State(app): State<App>) -> Json<DeviceState> {
    Json(app.state().await)
}

async fn get_health(State(app): State<App>) -> Result<Json<Health>, Fail> {
    let text = std::fs::read_to_string(app.work().join("health.json")).map_err(|_| {
        fail(
            StatusCode::NOT_FOUND,
            "the payload has not reported health yet",
        )
    })?;
    serde_json::from_str(&text)
        .map(Json)
        .map_err(|e| oops(format!("health.json is not a health report: {e}")))
}

#[derive(Deserialize)]
struct DockQ {
    docked: bool,
}

async fn post_dock(
    State(app): State<App>,
    Query(q): Query<DockQ>,
) -> Result<Json<DeviceState>, Fail> {
    write_atomic(
        &app.work().join("docked"),
        if q.docked { b"1" } else { b"0" },
    )
    .map_err(oops)?;
    Ok(Json(app.state().await))
}

async fn put_scenario(State(app): State<App>, Json(s): Json<Scenario>) -> Result<StatusCode, Fail> {
    write_atomic(
        &app.work().join("scenario.json"),
        rii_proto::to_json_pretty(&s).as_bytes(),
    )
    .map_err(oops)?;
    Ok(StatusCode::NO_CONTENT)
}

#[derive(Deserialize)]
struct LogQ {
    tail: Option<usize>,
    follow: Option<bool>,
}

async fn get_logs(State(app): State<App>, Query(q): Query<LogQ>) -> impl IntoResponse {
    let live = app.log.subscribe();
    let text = std::fs::read_to_string(app.work().join("run.log")).unwrap_or_default();
    let all: Vec<&str> = text.lines().collect();
    let past: Vec<String> = all[all.len().saturating_sub(q.tail.unwrap_or(40))..]
        .iter()
        .map(|s| s.to_string())
        .collect();
    let past = tokio_stream::iter(past)
        .map(|l| Ok::<_, std::convert::Infallible>(Event::default().data(l)));
    if q.follow.unwrap_or(true) {
        let live = BroadcastStream::new(live)
            .filter_map(|l| l.ok())
            .map(|l| Ok(Event::default().data(l)));
        Sse::new(past.chain(live))
            .keep_alive(axum::response::sse::KeepAlive::default())
            .into_response()
    } else {
        Sse::new(past).into_response()
    }
}

/// The agent's events (docs/telemetry.md): the latest `tail` (default 100), then live unless
/// `follow=false`. Every `data:` line is one JSON event.
async fn get_events(State(app): State<App>, Query(q): Query<LogQ>) -> impl IntoResponse {
    let (past, live) = {
        let ev = app.events.locked();
        let n = q.tail.unwrap_or(100);
        (
            ev.0.iter()
                .skip(ev.0.len().saturating_sub(n))
                .cloned()
                .collect::<Vec<String>>(),
            ev.1.subscribe(),
        )
    };
    let past = tokio_stream::iter(past)
        .map(|l| Ok::<_, std::convert::Infallible>(Event::default().data(l)));
    if q.follow.unwrap_or(true) {
        let live = BroadcastStream::new(live)
            .filter_map(|l| l.ok())
            .map(|l| Ok(Event::default().data(l)));
        Sse::new(past.chain(live))
            .keep_alive(axum::response::sse::KeepAlive::default())
            .into_response()
    } else {
        Sse::new(past).into_response()
    }
}

#[derive(Deserialize)]
struct SystemQ {
    packages: Option<bool>,
}

/// What the device is and runs (rii_proto::system). `?packages=false` leaves the package lists out.
/// The slow facts are cached (system.rs); the rest is read now, off the async threads.
async fn get_system(
    State(app): State<App>,
    Query(q): Query<SystemQ>,
) -> Result<Json<rii_proto::system::SystemReport>, Fail> {
    let inputs = {
        // The copy, not the lock: a stop in progress must not hold up the report.
        let inner = app.view.locked().clone();
        let run = inner.running.as_ref();
        let (starts, last_exit) = {
            let s = app.starts.locked();
            (s.count, s.last_exit.clone())
        };
        system::Inputs {
            name: app.cfg.name.clone(),
            kind: app.cfg.kind.to_string(),
            index: app.cfg.index,
            root: app.cfg.root.clone(),
            pixi: app.cfg.pixi.clone(),
            uptime_s: app.started.elapsed().as_secs(),
            releases: app.history("history.json").unwrap_or_default(),
            models: app.history("model-history.json").unwrap_or_default(),
            releases_kept: app.releases_on_disk().len(),
            cache: app.cache_info(),
            env_note: inner.env_note.clone(),
            env_prefix: inner.env_prefix.clone(),
            running: run.is_some_and(|r| !r.done.load(Ordering::SeqCst)),
            pid: run.map(|r| r.pid),
            command: run.map(|r| r.command.clone()),
            started_at: run.map(|r| r.started_at),
            starts,
            last_exit,
            packages: q.packages.unwrap_or(true),
        }
    };
    let sys = app.sys.clone();
    tokio::task::spawn_blocking(move || system::report(&sys, inputs))
        .await
        .map(Json)
        .map_err(oops)
}

/// One line of a health report for a person: its sortie and the numbers it carries.
fn health_line(h: &Health) -> String {
    let nums: Vec<String> = h
        .numbers
        .iter()
        .filter_map(|(k, v)| v.map(|v| format!("{k} {v}")))
        .collect();
    let on = h
        .release
        .as_deref()
        .map(|r| format!(" under release {r}"))
        .unwrap_or_default();
    let model = h
        .model
        .as_deref()
        .map(|m| format!(", model {m}"))
        .unwrap_or_default();
    let mut s = format!(
        "sortie {}{on}{model}: {}",
        h.sortie,
        if nums.is_empty() {
            "no numbers".to_string()
        } else {
            nums.join(" · ")
        }
    );
    if h.stub {
        s.push_str(" (numbers from the stub)");
    }
    if let Some(n) = h.note_brief() {
        s.push_str(&format!(" — the payload says: {n}"));
    }
    s
}

/// Watches the payload's health.json: every new report (another sortie, release or model) is a
/// `health.report` event; one with a note from the payload is a warning.
async fn watch_health(app: App) {
    let mut last: Option<(Option<String>, Option<String>, u64, u64)> = None;
    let mut tick = tokio::time::interval(Duration::from_millis(500));
    loop {
        tick.tick().await;
        let Ok(text) = tokio::fs::read_to_string(app.work().join("health.json")).await else {
            continue;
        };
        let Ok(h) = serde_json::from_str::<Health>(&text) else {
            continue;
        };
        let key = (h.release.clone(), h.model.clone(), h.sortie, h.at.to_bits());
        if last.as_ref() == Some(&key) {
            continue;
        }
        last = Some(key);
        let level = if h.note.is_some() { "warn" } else { "debug" };
        app.event(
            level,
            "health.report",
            health_line(&h),
            serde_json::to_value(&h).unwrap_or_default(),
        );
    }
}

/// Does this request change the device? Everything but a read does, and then it must carry the operator's signature.
/// The two records a hub keeps are signed in their own body (the operator's desired record, the device's report), so
/// they are the one exception.
fn is_command(method: &axum::http::Method, path: &str) -> bool {
    if method == axum::http::Method::GET || method == axum::http::Method::HEAD {
        return false;
    }
    !(method == axum::http::Method::PUT
        && (path.starts_with("/desired/")
            || path.starts_with("/reports/")
            || path.starts_with("/params/")))
}

fn refused(app: &App, why: &str, method: &str, path: &str) -> Response {
    app.event(
        "error",
        "command.refused",
        format!("{method} {path} refused: {why}"),
        serde_json::json!({"method": method, "path": path, "why": why}),
    );
    (StatusCode::FORBIDDEN, format!("refused: {why}")).into_response()
}

/// What a caller, known by the common name of its certificate, may do. The CA signs a certificate only for a name the
/// operator gave it, so the name IS the claim: `operator` may do everything, `ui` may only read, and a device may only
/// fetch releases and models, and read, write and report for ITSELF (never for another device).
fn may(peer: &str, method: &axum::http::Method, path: &str) -> Result<(), String> {
    use axum::http::Method;
    if peer == rii_tls::OPERATOR {
        return Ok(());
    }
    let read = method == Method::GET || method == Method::HEAD;
    if peer == rii_tls::UI {
        return if read {
            Ok(())
        } else {
            Err("the UI only reads".into())
        };
    }
    let segs: Vec<&str> = path.trim_start_matches('/').split('/').collect();
    let ok = match (segs.as_slice(), read, method == Method::PUT) {
        (["cache", _, _], true, _) => true,
        (["desired", d], true, _) | (["desired", d], _, true) => *d == peer,
        (["reports", d], _, true) => *d == peer,
        // A drone reads the parameter record kept for itself on a hub (`docs/params.md`); setting one or a command is the operator's.
        (["params", d], true, _) => *d == peer,
        _ => false,
    };
    if ok {
        Ok(())
    } else {
        Err(format!(
            "the certificate of {peer} does not allow {method} {path}"
        ))
    }
}

async fn auth(State(app): State<App>, req: Request, next: Next) -> Response {
    let Some(peer) = req
        .extensions()
        .get::<axum::extract::ConnectInfo<Peer>>()
        .map(|c| c.0 .0.clone())
    else {
        return (
            StatusCode::UNAUTHORIZED,
            "a certificate of the fleet is required",
        )
            .into_response();
    };
    if let Err(why) = may(&peer, req.method(), req.uri().path()) {
        return refused(&app, &why, req.method().as_str(), req.uri().path());
    }
    if !is_command(req.method(), req.uri().path()) {
        return next.run(req).await;
    }
    // A command: the certificate is not enough. It has to be signed by the operator, for this device, this request and this body.
    let (parts, body) = req.into_parts();
    let (method, path) = (parts.method.to_string(), parts.uri.path().to_string());
    let Some(header) = parts
        .headers
        .get(rii_proto::trust::COMMAND_HEADER)
        .and_then(|v| v.to_str().ok())
        .map(str::to_string)
    else {
        return refused(
            &app,
            "the request is not signed by the operator (no x-rii-command header)",
            &method,
            &path,
        );
    };
    let Ok(bytes) = axum::body::to_bytes(body, 512 * 1024 * 1024).await else {
        return (StatusCode::BAD_REQUEST, "the body could not be read").into_response();
    };
    let query: Vec<(String, String)> = parts
        .uri
        .query()
        .map(|q| {
            reqwest::Url::parse(&format!("http://x/?{q}"))
                .map(|u| {
                    u.query_pairs()
                        .map(|(k, v)| (k.into_owned(), v.into_owned()))
                        .collect()
                })
                .unwrap_or_default()
        })
        .unwrap_or_default();
    let seen = rii_proto::trust::Seen {
        method: &method,
        path: &path,
        query,
        body: &bytes,
    };
    let t = now();
    let c = match rii_proto::trust::open_command(
        &header,
        &app.cfg.operator_keys,
        &app.cfg.name,
        &app.cfg.fleet,
        &seen,
        t,
    ) {
        Ok(c) => c,
        Err(why) => return refused(&app, &why, &method, &path),
    };
    {
        let mut seen = app.nonces.locked();
        seen.retain(|_, until| *until >= t);
        if seen.insert(c.nonce.clone(), c.expires_at).is_some() {
            drop(seen);
            return refused(
                &app,
                "this command was used before (a command is good once)",
                &method,
                &path,
            );
        }
    }
    next.run(Request::from_parts(parts, axum::body::Body::from(bytes)))
        .await
}

#[derive(Serialize)]
struct Identity {
    name: String,
    kind: Kind,
    fleet: String,
    /// The device's public key (hex ed25519): what `rii enroll` writes into `fleet.toml`.
    pubkey: String,
    fingerprint: String,
}

/// Who this device is, by its own key. A person enrolling the device compares the fingerprint with the one the agent
/// printed on its own console; the answer is no proof by itself (a man in the middle can make one).
async fn get_identity(State(app): State<App>) -> Json<Identity> {
    let pubkey = app.identity.public_hex();
    Json(Identity {
        name: app.cfg.name.clone(),
        kind: app.cfg.kind,
        fleet: app.cfg.fleet.clone(),
        fingerprint: rii_proto::trust::fingerprint(&pubkey),
        pubkey,
    })
}

pub fn router(cfg: AgentCfg) -> std::io::Result<Router> {
    build(cfg).map(|(r, _)| r)
}

fn build(cfg: AgentCfg) -> std::io::Result<(Router, App)> {
    std::fs::create_dir_all(cfg.root.join("releases"))?;
    std::fs::create_dir_all(cfg.root.join("work"))?;
    sweep_tmp(&cfg.root);
    let identity = Arc::new(
        rii_proto::trust::KeyPair::load_or_create(&cfg.root.join(DEVICE_KEY))
            .map_err(|e| std::io::Error::other(format!("{e:#}")))?,
    );
    let http = cfg
        .tls
        .http(Duration::from_secs(5))
        .map_err(|e| std::io::Error::other(format!("{e:#}")))?;
    let app = App {
        cfg: Arc::new(cfg),
        started: Instant::now(),
        inner: Arc::new(Mutex::new(Inner::default())),
        view: Arc::new(std::sync::Mutex::new(Inner::default())),
        prep: Arc::new(Mutex::new(())),
        log: broadcast::channel(1024).0,
        log_lock: Arc::new(Mutex::new(())),
        events: Arc::new(std::sync::Mutex::new((
            VecDeque::new(),
            broadcast::channel(1024).0,
        ))),
        starts: Arc::new(std::sync::Mutex::new(Starts::default())),
        sys: Arc::new(system::Cache::default()),
        // A hub that swallows connection attempts must not hold a fetch for the OS timeout (minutes):
        // the next hub is tried after 5 s, well inside a rollout's sortie timeout.
        http,
        last_fetch: Arc::new(std::sync::Mutex::new(None)),
        known_libs: Arc::new(std::sync::Mutex::new(None)),
        fetch_said: Arc::new(std::sync::Mutex::new(Default::default())),
        unreadable: Arc::new(std::sync::Mutex::new(None)),
        installing: Arc::new(AtomicBool::new(false)),
        activated_at: Arc::new(std::sync::Mutex::new(0.0)),
        store_lock: Arc::new(std::sync::Mutex::new(())),
        reconcile_lock: Arc::new(Mutex::new(())),
        identity,
        nonces: Arc::new(std::sync::Mutex::new(BTreeMap::new())),
    };
    if let Ok(rt) = tokio::runtime::Handle::try_current() {
        rt.spawn(watch_health(app.clone()));
        reconcile::spawn(&rt, &app);
    }
    // After a reboot of the device the current release comes back up on its own, in its recorded
    // environment. A history that cannot be read is NOT treated as "nothing installed": the agent
    // starts nothing and says so (GET /state carries the error, every change is refused with 409).
    {
        let a = app.clone();
        tokio::spawn(async move {
            let current = match a.histories() {
                Ok((rel, _)) => rel.last().cloned(),
                Err(e) => {
                    a.say(format!("[agent] STATE BROKEN, no payload started: {e}"))
                        .await;
                    a.event(
                        "error",
                        "state.corrupt",
                        format!("the agent's state is broken, no payload started: {e}"),
                        serde_json::json!({"error": e}),
                    );
                    return;
                }
            };
            let Some(id) = current else {
                // No release to run, but an orphan of an earlier agent may still be flying.
                a.reap_orphan().await;
                return;
            };
            {
                let mut inner = a.inner.lock().await;
                inner.want_running = true;
                a.publish(&inner);
            }
            let r = match a.env_for_restart(&id).await {
                Ok(env) => a.restart_if_still_current(&id, &env).await,
                Err(e) => Err(e),
            };
            if let Err(e) = r {
                a.say(format!(
                    "[agent] could not bring release {id} back up: {e:#}"
                ))
                .await;
                a.event(
                    "error",
                    "release.restart_failed",
                    format!("could not bring release {id} back up after a restart: {e:#}"),
                    serde_json::json!({"release": id}),
                );
            }
        });
    }
    let router = Router::new()
        .route("/state", get(get_state))
        .route("/runs", post(post_runs))
        .route("/install", post(post_install))
        .route("/cache/{kind}/{id}", get(get_cache))
        .route("/stop", post(post_stop))
        .route("/rollback", post(post_rollback))
        .route("/models", post(post_models))
        .route("/models/rollback", post(post_models_rollback))
        .route("/health", get(get_health))
        .route("/dock", post(post_dock))
        .route("/scenario", put(put_scenario))
        .route("/logs", get(get_logs))
        .route("/events", get(get_events))
        .route("/system", get(get_system))
        .route("/identity", get(get_identity))
        .merge(reconcile::routes())
        .merge(params::routes())
        .layer(axum::extract::DefaultBodyLimit::max(512 * 1024 * 1024))
        .layer(middleware::from_fn_with_state(app.clone(), auth))
        .with_state(app.clone());
    Ok((router, app))
}

/// Serves until SIGTERM or Ctrl-C, then stops the payload: an agent never leaves it orphaned.
pub async fn serve(listener: tokio::net::TcpListener, cfg: AgentCfg) -> std::io::Result<()> {
    let listener = tls_listener::TlsListener::new(listener, &cfg.tls)?;
    let (router, app) = build(cfg)?;
    let mut term = tokio::signal::unix::signal(tokio::signal::unix::SignalKind::terminate())?;
    tokio::select! {
        r = axum::serve(listener, router.into_make_service_with_connect_info::<Peer>()) => r?,
        _ = term.recv() => {}
        _ = tokio::signal::ctrl_c() => {}
    }
    let mut inner = app.inner.lock().await;
    app.stop(&mut inner).await;
    Ok(())
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn a_signal_never_goes_to_a_group_it_must_not_hit() {
        // Signal 0 only checks; the point is that the guard says no before any kill call.
        assert!(!signal_group(0, 0), "group 0 would be the agent's own");
        assert!(!signal_group(-1, 0), "-1 would be every process");
        assert!(!signal_group(1, 0), "1 is init");
        // SAFETY: getpgrp takes no arguments and cannot fail.
        let own = unsafe { libc::getpgrp() };
        assert!(!signal_group(own, 0), "the agent's own group");
    }

    #[test]
    fn a_file_is_replaced_whole_and_no_temp_file_is_left() {
        let d = std::env::temp_dir().join(format!("rii-agent-atomic-{}", std::process::id()));
        let _ = std::fs::remove_dir_all(&d);
        std::fs::create_dir_all(&d).unwrap();
        let p = d.join("history.json");
        write_atomic(&p, b"[\"a\"]").unwrap();
        write_atomic(&p, b"[\"a\",\"b\"]").unwrap();
        assert_eq!(std::fs::read_to_string(&p).unwrap(), "[\"a\",\"b\"]");
        assert_eq!(
            std::fs::read_dir(&d).unwrap().count(),
            1,
            "only the file itself"
        );
        let _ = std::fs::remove_dir_all(&d);
    }

    #[test]
    fn a_certificate_name_decides_what_a_caller_may_do() {
        use axum::http::Method as M;
        // the operator: everything
        assert!(may("operator", &M::POST, "/runs").is_ok());
        // the UI: reads only
        assert!(may("ui", &M::GET, "/state").is_ok());
        assert!(may("ui", &M::PUT, "/desired/d1").is_err());
        assert!(may("ui", &M::POST, "/runs").is_err());
        // a device: releases and models, its own record, its own report
        assert!(may("d1", &M::GET, "/cache/release/abc").is_ok());
        assert!(may("d1", &M::GET, "/desired/d1").is_ok());
        assert!(may("d1", &M::PUT, "/desired/d1").is_ok());
        assert!(may("d1", &M::PUT, "/reports/d1").is_ok());
        assert!(may("d1", &M::GET, "/params/d1").is_ok());
        assert!(may("ui", &M::GET, "/params").is_ok());
        for (m, path) in [
            (M::GET, "/params/d2"),
            (M::GET, "/params"),
            (M::PUT, "/params/d1"),
            (M::POST, "/params"),
            (M::POST, "/cmd"),
        ] {
            assert!(
                may("d1", &m, path).is_err(),
                "{m} {path} is not for a device"
            );
            assert!(
                m == M::GET && may("ui", &m, path).is_ok() || may("ui", &m, path).is_err(),
                "{m} {path}: the UI only reads"
            );
        }
        for (m, path) in [
            (M::PUT, "/reports/d2"),
            (M::PUT, "/desired/d2"),
            (M::GET, "/desired/d2"),
            (M::POST, "/runs"),
            (M::POST, "/install"),
            (M::POST, "/stop"),
            (M::POST, "/rollback"),
            (M::PUT, "/scenario"),
            (M::GET, "/logs"),
            (M::GET, "/events"),
            (M::GET, "/state"),
            (M::GET, "/desired"),
            (M::GET, "/reports/d2"),
            (M::DELETE, "/desired/d1"),
        ] {
            assert!(
                may("d1", &m, path).is_err(),
                "{m} {path} is not for a device"
            );
        }
    }

    /// Panics in a thread that holds `m`, and joins it: `m` is poisoned afterwards.
    fn poison<T: Send + 'static>(m: &Arc<std::sync::Mutex<T>>) {
        let m = m.clone();
        let _ = std::thread::spawn(move || {
            let _held = m.lock().unwrap();
            panic!("a thread dies holding the lock (expected in this test)");
        })
        .join();
    }

    #[tokio::test]
    async fn an_agent_whose_mutexes_were_poisoned_by_a_panic_still_answers() {
        let (d, app) = test_app("poisoned", Kind::Drone, vec![]);
        poison(&app.events);
        poison(&app.view);
        poison(&app.starts);
        poison(&app.last_fetch);
        poison(&app.fetch_said);
        assert!(
            app.events.lock().is_err() && app.view.lock().is_err(),
            "the mutexes are poisoned"
        );
        app.event(
            "info",
            "release.test",
            "after the panic",
            serde_json::json!({}),
        );
        assert_eq!(app.events.locked().0.len(), 1, "an event is still logged");
        let state = get_state(State(app.clone())).await;
        assert_eq!(state.0.name, "d", "the state is still served");
        let report = get_system(
            State(app.clone()),
            Query(SystemQ {
                packages: Some(false),
            }),
        )
        .await
        .map_err(|e| e.1);
        assert!(
            report.is_ok(),
            "the system report is still served: {report:?}"
        );
        let _ = std::fs::remove_dir_all(&d);
    }

    /// The drone's payload says what it runs on: a current release and a health report of it that names `libs`.
    fn payload_reports(root: &Path, libs: &[(&str, &str)]) {
        std::fs::write(root.join("history.json"), "[\"rel1\"]").unwrap();
        let versions: serde_json::Map<String, serde_json::Value> = libs
            .iter()
            .map(|(k, v)| (k.to_string(), serde_json::Value::String(v.to_string())))
            .collect();
        std::fs::create_dir_all(root.join("work")).unwrap();
        std::fs::write(root.join("work/health.json"), serde_json::json!({"release": "rel1", "model": null, "sortie": 1, "at": 0, "numbers": {}, "versions": versions}).to_string()).unwrap();
    }

    /// Sends the model's files to the drone ahead of its manifest, as the CLI does when there is no hub.
    fn stage_files(app: &App, b: &rii_proto::model::Bundle) {
        for (f, bytes) in &b.files {
            app.cache_put("models", &f.id(), bytes).unwrap();
        }
    }

    async fn install(app: &App, b: &rii_proto::model::Bundle) -> Result<(), Fail> {
        install_model(app, &b.manifest_bytes, &b.manifest.wire_name())
            .await
            .map(|_| ())
    }

    #[test]
    fn a_rollback_names_the_release_before_or_says_there_is_none() {
        let h = |v: &[&str]| v.iter().map(|x| x.to_string()).collect::<Vec<_>>();
        let (bad, prev, new) = rollback_plan(&h(&["a", "b"]), &None)
            .map_err(|e| e.1)
            .unwrap()
            .expect("a plan");
        assert_eq!((bad.as_str(), prev.as_str(), new), ("b", "a", h(&["a"])));
        let e = rollback_plan(&h(&["a"]), &None).map(|_| ()).unwrap_err();
        assert_eq!(
            e.0,
            StatusCode::CONFLICT,
            "one release has nothing before it: {}",
            e.1
        );
        assert!(e.1.contains("no previous release"), "{}", e.1);
    }

    #[tokio::test]
    async fn an_archive_that_hashes_to_something_else_than_the_request_says_is_refused() {
        let (d, app) = test_app("hash-says", Kind::Drone, vec![]);
        let r = post_runs(
            State(app),
            Query(RunQ {
                hash: Some("not-the-hash".into()),
                start: Some(false),
            }),
            Bytes::from_static(b"an archive"),
        )
        .await;
        let e = r.map(|_| ()).unwrap_err();
        assert_eq!(e.0, StatusCode::BAD_REQUEST);
        assert!(e.1.contains("the request says not-the-hash"), "{}", e.1);
        let _ = std::fs::remove_dir_all(&d);
    }

    /// What is in `models/` and the stash, so that a refusal can be shown to have left nothing behind.
    fn models_tree(root: &Path) -> Vec<String> {
        let mut v = vec![];
        for dir in ["models", "cache/models", "trust/models"] {
            if let Ok(rd) = std::fs::read_dir(root.join(dir)) {
                v.extend(
                    rd.flatten()
                        .map(|e| format!("{dir}/{}", e.file_name().to_string_lossy())),
                );
            }
        }
        v.sort();
        v
    }

    #[tokio::test]
    async fn a_model_is_installed_from_its_manifest_and_files_checked_and_made_current() {
        use rii_proto::model::testing::bundle;
        let (d, app) = test_app("model-ok", Kind::Drone, vec![]);
        payload_reports(&d, &[("onnxruntime", "1.32.0"), ("python", "3.13.1")]);
        let b = bundle("boat-good", 1);
        stage_files(&app, &b);
        install(&app, &b)
            .await
            .map_err(|e| e.1)
            .expect("a good model is installed");
        let id = b.id();
        assert_eq!(app.history("model-history.json").unwrap(), vec![id.clone()]);
        let out = d.join("models").join(format!("{id}.d"));
        assert_eq!(
            std::fs::read(out.join("boat-good.onnx")).unwrap(),
            b.files[0].1
        );
        assert_eq!(
            std::fs::read(out.join("model.toml")).unwrap(),
            b.manifest_bytes
        );
        assert_eq!(
            rii_proto::model_config_path(&d, &id),
            out.join("model.toml")
        );
        assert_eq!(
            app.recorded_sha("models", &id).unwrap(),
            sha256_hex(&b.manifest_bytes)
        );
        assert_eq!(models_tree(&d), vec![format!("models/{id}.d"), format!("trust/models/{id}")], "the staged files are gone, nothing else is left: no package manager, no environment, no temporary folder");
        assert_eq!(
            std::fs::read_to_string(d.join("model-history.json")).unwrap(),
            format!("[\"{id}\"]")
        );
        stop_and_clean(&app, &d).await;
    }

    /// The real `boat-good` (7.45 MB of ONNX and 1.16 MB of golden frames) through the install, with the time and the bytes
    /// on the disk printed: `cargo test --release -p rii-agent a_real_model_installs -- --nocapture` (docs/detector.md).
    #[tokio::test]
    async fn a_real_model_installs_and_its_time_and_bytes_are_measured() {
        let b = rii_proto::model::Bundle::load(
            &Path::new(env!("CARGO_MANIFEST_DIR")).join("../../payloads/models/boat-good.toml"),
        )
        .unwrap();
        let (d, app) = test_app("model-real", Kind::Drone, vec![]);
        payload_reports(&d, &[("onnxruntime", "1.32.0")]);
        stage_files(&app, &b);
        let t = std::time::Instant::now();
        install(&app, &b)
            .await
            .map_err(|e| e.1)
            .expect("the real model is installed");
        let ms = t.elapsed().as_secs_f64() * 1000.0;
        let out = d.join("models").join(format!("{}.d", b.id()));
        let on_disk: u64 = std::fs::read_dir(&out)
            .unwrap()
            .flatten()
            .map(|e| e.metadata().unwrap().len())
            .sum();
        println!("INSTALL boat-good: {ms:.1} ms, {on_disk} bytes in {}, {} bytes sent (manifest {} + files {})", out.display(), b.manifest_bytes.len() + b.files.iter().map(|f| f.1.len()).sum::<usize>(), b.manifest_bytes.len(), b.files.iter().map(|f| f.1.len()).sum::<usize>());
        assert_eq!(app.history("model-history.json").unwrap(), vec![b.id()]);
        stop_and_clean(&app, &d).await;
    }

    /// Two models side by side: the new one is put beside the old, and the way back is the history, with no file written.
    #[tokio::test]
    async fn a_new_model_goes_beside_the_old_one_and_the_way_back_writes_no_file() {
        use rii_proto::model::testing::bundle;
        let (d, app) = test_app("model-beside", Kind::Drone, vec![]);
        payload_reports(&d, &[("onnxruntime", "1.32.0")]);
        let (old, new) = (bundle("boat-evening-blind", 1), bundle("boat-good", 2));
        stage_files(&app, &old);
        install(&app, &old).await.map_err(|e| e.1).unwrap();
        let old_dir = d.join("models").join(format!("{}.d", old.id()));
        let before = (
            std::fs::read(old_dir.join("boat-evening-blind.onnx")).unwrap(),
            std::fs::metadata(old_dir.join("boat-evening-blind.onnx"))
                .unwrap()
                .modified()
                .unwrap(),
        );
        stage_files(&app, &new);
        install(&app, &new).await.map_err(|e| e.1).unwrap();
        assert_eq!(
            app.history("model-history.json").unwrap(),
            vec![old.id(), new.id()]
        );
        assert!(
            d.join("models")
                .join(format!("{}.d", new.id()))
                .join("boat-good.onnx")
                .is_file(),
            "the new model is a folder of its own"
        );
        let after = (
            std::fs::read(old_dir.join("boat-evening-blind.onnx")).unwrap(),
            std::fs::metadata(old_dir.join("boat-evening-blind.onnx"))
                .unwrap()
                .modified()
                .unwrap(),
        );
        assert_eq!(
            before, after,
            "installing the new model does not touch a byte of the old one"
        );
        let listing = |d: &Path| -> Vec<String> { tree(d) };
        let files_before = listing(&d);
        do_models_rollback(&app, None)
            .await
            .map_err(|e| e.1)
            .unwrap();
        assert_eq!(
            app.history("model-history.json").unwrap(),
            vec![old.id()],
            "back to the old model"
        );
        assert_eq!(
            listing(&d),
            files_before,
            "the rollback is a switch of the history: no model file was written, moved or removed"
        );
        stop_and_clean(&app, &d).await;
    }

    /// A half-written file is never in the live path: the folder of the new model appears by one rename, so a stop in the middle
    /// of the install leaves no `models/<id>.d` and the history still names the old model.
    #[tokio::test]
    async fn an_install_that_fails_halfway_leaves_no_model_folder_and_the_old_model_current() {
        use rii_proto::model::testing::bundle;
        let (d, app) = test_app("model-halfway", Kind::Drone, vec![]);
        payload_reports(&d, &[("onnxruntime", "1.32.0")]);
        let (old, new) = (bundle("boat-evening-blind", 1), bundle("boat-good", 2));
        stage_files(&app, &old);
        install(&app, &old).await.map_err(|e| e.1).unwrap();
        // the second file is the one that fails: the golden frames are named in the manifest and were never sent
        let text = String::from_utf8(new.manifest_bytes.clone())
            .unwrap()
            .replace(
                "threshold = 0.5\n",
                &format!(
                    "threshold = 0.5\ngolden = \"g.npz\"\ngolden_sha256 = \"{}\"\n",
                    sha256_hex(b"frames")
                ),
            );
        stage_files(&app, &new);
        let err = install_model(&app, text.as_bytes(), "boat-good.toml")
            .await
            .map(|_| ())
            .expect_err("a file that is not there");
        assert_eq!(err.0, StatusCode::CONFLICT, "{}", err.1);
        assert_eq!(app.history("model-history.json").unwrap(), vec![old.id()]);
        let left = models_tree(&d);
        assert!(
            !left
                .iter()
                .any(|p| p.ends_with(".tmp") || p.contains(&sha256_hex(text.as_bytes())[..16])),
            "nothing of the new model is in the live path: {left:?}"
        );
        stop_and_clean(&app, &d).await;
    }

    /// The attacks. Each one is refused with nothing published and the history untouched.
    #[tokio::test]
    async fn a_swapped_network_a_wrong_id_and_a_manifest_that_lies_are_refused() {
        use rii_proto::model::testing::{bundle, manifest_text, tiny_onnx};
        let (d, app) = test_app("model-attacks", Kind::Drone, vec![]);
        payload_reports(&d, &[("onnxruntime", "1.32.0")]);
        let good = bundle("boat-good", 1);
        let nothing = models_tree(&d);
        let (f, _) = good.files[0].clone();
        // 1. a swapped network file under a good manifest: the stash holds other bytes under the id the manifest names
        app.cache_put("models", &f.id(), &tiny_onnx(17, 99))
            .unwrap();
        let e = install(&app, &good).await.expect_err("a swapped network");
        assert!(
            e.1.contains("REFUSED") && e.1.contains("the manifest names"),
            "{}",
            e.1
        );
        assert_eq!(e.0, StatusCode::UNPROCESSABLE_ENTITY);
        let _ = std::fs::remove_file(app.cache_dir("models").join(f.id()));
        assert_eq!(
            models_tree(&d),
            nothing,
            "a swapped network leaves nothing behind"
        );
        // 2. a hash that is right but belongs to another model: the id says boat-evil, the manifest is boat-good's
        stage_files(&app, &good);
        let e = install_model(&app, &good.manifest_bytes, "boat-evil.toml")
            .await
            .map(|_| ())
            .expect_err("an id of another model");
        assert!(
            e.1.contains("names the model 'boat-evil.toml'") && e.1.contains("'boat-good'"),
            "{}",
            e.1
        );
        assert_eq!(e.0, StatusCode::UNPROCESSABLE_ENTITY);
        // 3. a manifest that is not one, and one of another schema
        for (what, bytes) in [
            ("not a manifest", b"stub-model false_alarms=0".to_vec()),
            (
                "another schema",
                String::from_utf8(good.manifest_bytes.clone())
                    .unwrap()
                    .replace("detector.v2", "detector.v1")
                    .into_bytes(),
            ),
        ] {
            let e = install_model(&app, &bytes, "boat-good.toml")
                .await
                .map(|_| ())
                .expect_err(what);
            assert!(e.1.contains("not a model manifest"), "{what}: {}", e.1);
        }
        // 4. a manifest that says opset 16 about a file that is opset 17
        let lie = manifest_text("boat-lie", &good.files[0].1, 16, "1.13", "").into_bytes();
        let lie_file = rii_proto::model::Manifest::parse(&lie).unwrap().files()[0].clone();
        app.cache_put("models", &lie_file.id(), &good.files[0].1)
            .unwrap();
        let e = install_model(&app, &lie, "boat-lie.toml")
            .await
            .map(|_| ())
            .expect_err("an opset the file does not have");
        assert!(
            e.1.contains("opset 16") && e.1.contains("opset 17"),
            "{}",
            e.1
        );
        assert!(
            app.history("model-history.json").unwrap().is_empty(),
            "no refused model became current"
        );
        assert!(
            !models_tree(&d).iter().any(|p| p.starts_with("models/")),
            "no refused model has a folder: {:?}",
            models_tree(&d)
        );
        stop_and_clean(&app, &d).await;
    }

    /// E1: the ground check. The same model onto a drone whose perception is onnxruntime 1.11 is refused with the reason;
    /// onto 1.31 and 1.32 it installs; a drone that reports nothing is refused too (the baseline gate's rule).
    #[tokio::test]
    async fn a_model_the_perception_cannot_run_is_refused_on_the_ground_before_any_file_is_read() {
        use rii_proto::model::testing::bundle;
        let b = bundle("boat-good", 1);
        // what perception-ort111 reports in its health.json (versions of infer.py: python, numpy, onnxruntime)
        let refused: [(&str, &[(&str, &str)]); 3] = [
            (
                "ort111",
                &[
                    ("python", "3.10.14"),
                    ("numpy", "1.26.4"),
                    ("onnxruntime", "1.11.1"),
                ],
            ),
            ("nolibs", &[]),
            ("noort", &[("python", "3.13.1"), ("numpy", "2.1.0")]),
        ];
        for (tag, libs) in refused {
            let (d, app) = test_app(&format!("model-fit-{tag}"), Kind::Drone, vec![]);
            payload_reports(&d, libs);
            // no file is staged: a refusal on compatibility comes before any file is looked for (a missing file would be a 409)
            let e = install(&app, &b).await.expect_err(tag);
            assert_eq!(e.0, StatusCode::UNPROCESSABLE_ENTITY, "{tag}: {}", e.1);
            assert!(
                e.1.starts_with("REFUSED (compatibility): model boat-good"),
                "{tag}: {}",
                e.1
            );
            if tag == "ort111" {
                for part in ["onnxruntime >= 1.13", "opset 17", "onnxruntime 1.11.1"] {
                    assert!(e.1.contains(part), "{part}: {}", e.1);
                }
            }
            assert!(
                app.history("model-history.json").unwrap().is_empty(),
                "{tag}"
            );
            assert!(
                !models_tree(&d).iter().any(|p| p.starts_with("models/")),
                "{tag}"
            );
            stop_and_clean(&app, &d).await;
        }
        for (tag, libs) in [
            ("ort131", &[("onnxruntime", "1.31.1")][..]),
            ("ort132", &[("onnxruntime", "1.32.0")]),
            ("brain", &[("brain", "0.1.0"), ("backend", "kinematic")]),
        ] {
            let (d, app) = test_app(&format!("model-fit-{tag}"), Kind::Drone, vec![]);
            payload_reports(&d, libs);
            stage_files(&app, &b);
            install(&app, &b)
                .await
                .map_err(|e| e.1)
                .unwrap_or_else(|e| panic!("{tag} installs: {e}"));
            assert_eq!(
                app.history("model-history.json").unwrap(),
                vec![b.id()],
                "{tag}"
            );
            stop_and_clean(&app, &d).await;
        }
    }

    #[tokio::test]
    async fn a_pixi_that_hangs_is_stopped_at_the_install_timeout() {
        use std::os::unix::fs::PermissionsExt;
        let (d, app) = test_app("hangpixi", Kind::Drone, vec![]);
        std::fs::write(d.join("fake-pixi"), "#!/bin/sh\nexec sleep 60\n").unwrap();
        std::fs::set_permissions(d.join("fake-pixi"), std::fs::Permissions::from_mode(0o755))
            .unwrap();
        let rel = d.join("releases/r");
        std::fs::create_dir_all(&rel).unwrap();
        std::fs::write(
            rel.join("pixi.toml"),
            "[tool.rii]\nentrypoint = [\"true\"]\ninstall-timeout-seconds = 1\n",
        )
        .unwrap();
        std::fs::write(rel.join("pixi.lock"), "").unwrap();
        let t0 = Instant::now();
        let err = app.prepare("r").await.expect_err("the install never ends");
        assert!(
            format!("{err:#}").contains("install-timeout-seconds = 1"),
            "{err:#}"
        );
        assert!(t0.elapsed() < Duration::from_secs(20), "{:?}", t0.elapsed());
        stop_and_clean(&app, &d).await;
    }

    #[tokio::test]
    async fn a_hub_keeps_a_bounded_number_of_unpacked_releases() {
        let (d, app) = test_app("hubprune", Kind::Hub, vec![]);
        for i in 0..10 {
            std::fs::create_dir_all(d.join(format!("releases/r{i}"))).unwrap();
        }
        app.prune_stored("r0");
        let left = app.releases_on_disk();
        assert_eq!(left.len(), app.cfg.keep * 2, "{left:?}");
        assert!(
            left.contains(&"r0".to_string()),
            "the release just stored stays: {left:?}"
        );
        stop_and_clean(&app, &d).await;
    }

    #[tokio::test]
    async fn run_log_is_rotated_instead_of_growing_forever() {
        let d = std::env::temp_dir().join(format!("rii-agent-log-{}", std::process::id()));
        let _ = std::fs::remove_dir_all(&d);
        let cfg = AgentCfg {
            name: "d".into(),
            kind: Kind::Drone,
            root: d.clone(),
            tls: rii_tls::testing::tls("d"),
            index: 1,
            keep: 3,
            hubs: vec![],
            pixi: "pixi".into(),
            reconcile_ms: 0,
            operator_keys: vec![],
            fleet: "fleet".into(),
            enrolled: Default::default(),
        };
        let (_, app) = build(cfg).unwrap();
        let line = "x".repeat(1023);
        for _ in 0..(RUN_LOG_MAX / 1024 + 10) {
            app.say(line.clone()).await;
        }
        let size = |f: &str| {
            std::fs::metadata(d.join("work").join(f))
                .map(|m| m.len())
                .unwrap_or(0)
        };
        assert!(size("run.log.1") >= RUN_LOG_MAX, "the full log moved aside");
        assert!(size("run.log") < RUN_LOG_MAX / 2, "and a fresh one started");
        let _ = std::fs::remove_dir_all(&d);
    }

    #[test]
    fn a_reused_pid_is_not_the_payload() {
        let me = std::process::id() as i32;
        let started = proc_started(me).expect("ps knows this process");
        // SAFETY: getpgid takes one integer and touches no memory.
        let pgid = unsafe { libc::getpgid(me) };
        let real = PayloadPid {
            pid: me,
            pgid,
            started: started.clone(),
            release: "r".into(),
            stop_timeout: 1,
        };
        assert!(is_same_process(&real));
        assert!(
            !is_same_process(&PayloadPid {
                started: "Thu Jan  1 00:00:00 1970".into(),
                ..real.clone()
            }),
            "same pid, other start time"
        );
        assert!(
            !is_same_process(&PayloadPid { pid: 0, ..real }),
            "pid 0 is never a payload"
        );
    }

    #[test]
    fn only_a_file_that_says_one_is_the_pad() {
        let ok = |s: &str| pad_says(Ok(s.to_string()));
        assert!(ok("1") && ok("1\n"), "the payload says it is docked");
        assert!(!ok("0") && !ok("0\n"), "the payload says it flies");
        assert!(
            !ok(""),
            "an empty file (a write that was cut) is unknown, and unknown is not landed"
        );
        assert!(
            !ok("garbage") && !ok("10") && !ok("01"),
            "so is anything else"
        );
        assert!(
            pad_says(Err(std::io::ErrorKind::NotFound.into())),
            "no file: a payload with no pad counts as docked"
        );
        assert!(
            !pad_says(Err(std::io::ErrorKind::PermissionDenied.into())),
            "a file that cannot be read is unknown too"
        );
    }

    #[test]
    fn a_hub_address_takes_the_name_as_one_path_segment() {
        let u = |base: &str, id: &str| cache_url(base, "models", id).map(|u| u.to_string());
        assert_eq!(
            u("http://h:1", "ab-yolo+v2.onnx").as_deref(),
            Some("http://h:1/cache/models/ab-yolo+v2.onnx")
        );
        assert_eq!(
            u("http://h:1/", "a b?x#y%z").as_deref(),
            Some("http://h:1/cache/models/a%20b%3Fx%23y%25z"),
            "what is not a name is encoded, never read as address"
        );
        assert_eq!(
            u("http://h:1/base", "a/b").as_deref(),
            Some("http://h:1/base/cache/models/a%2Fb")
        );
        assert_eq!(u("not a url", "a"), None);
    }

    /// An app in a folder of its own; `pixi` is the `fake-pixi` script of that folder (see `fake_pixi`).
    /// The one operator key of the unit tests.
    fn test_operator() -> &'static rii_proto::trust::KeyPair {
        static K: std::sync::OnceLock<rii_proto::trust::KeyPair> = std::sync::OnceLock::new();
        K.get_or_init(rii_proto::trust::KeyPair::generate)
    }

    /// A record that a drone of fleet `fleet` accepts as its own and still counts as alive.
    fn live() -> Desired {
        Desired {
            fleet: "fleet".into(),
            set_at: now(),
            expires_at: now() + 3600.0,
            ..Default::default()
        }
    }

    /// What the operator would have signed, as a hub stores it.
    fn signed_text(d: &Desired) -> String {
        serde_json::to_string(&rii_proto::trust::sign_desired(d, test_operator())).unwrap()
    }

    fn test_app(tag: &str, kind: Kind, hubs: Vec<HubRef>) -> (PathBuf, App) {
        let d = std::env::temp_dir().join(format!("rii-agent-{tag}-{}", std::process::id()));
        let _ = std::fs::remove_dir_all(&d);
        std::fs::create_dir_all(&d).unwrap();
        let cfg = AgentCfg {
            name: "d".into(),
            kind,
            root: d.clone(),
            tls: rii_tls::testing::tls("d"),
            index: 1,
            keep: 3,
            hubs,
            pixi: d.join("fake-pixi"),
            reconcile_ms: 0,
            operator_keys: vec![test_operator().public_hex()],
            fleet: "fleet".into(),
            enrolled: Default::default(),
        };
        let (_, app) = build(cfg).unwrap();
        (d, app)
    }

    /// A pixi that does what the agent asks of it without a network: `install` waits until the test
    /// creates `<root>/go` (so the test decides what happens meanwhile), `shell-hook` says the
    /// activation, or fails when `<root>/hook-fails` exists.
    fn fake_pixi(root: &Path) {
        use std::os::unix::fs::PermissionsExt;
        let script = r#"#!/bin/sh
m=""; p=""
for a in "$@"; do if [ "$p" = "--manifest-path" ]; then m="$a"; fi; p="$a"; done
rel=$(dirname "$m"); root=$(dirname "$(dirname "$rel")")
case "$1" in
install)
  touch "$root/install-started"
  while [ ! -f "$root/go" ]; do sleep 0.05; done
  mkdir -p "$rel/.pixi/envs/default" ;;
shell-hook)
  if [ -f "$root/hook-fails" ]; then echo "boom" >&2; exit 1; fi
  printf '{"environment_variables":{"CONDA_PREFIX":"%s/.pixi/envs/default","PATH":"/usr/bin:/bin"}}' "$rel" ;;
esac
"#;
        let p = root.join("fake-pixi");
        std::fs::write(&p, script).unwrap();
        std::fs::set_permissions(&p, std::fs::Permissions::from_mode(0o755)).unwrap();
    }

    /// A project whose payload just sleeps; `lock` gives it a pixi.lock (so: an environment step).
    fn sleeper(root: &Path, name: &str, lock: bool) -> (Vec<u8>, String) {
        let p = root.join(format!("proj-{name}"));
        std::fs::create_dir_all(&p).unwrap();
        std::fs::write(p.join("pixi.toml"), format!("[tool.rii]\nentrypoint = [\"sh\", \"-c\", \"sleep 60 # {name}\"]\nstop-timeout-seconds = 2\n")).unwrap();
        if lock {
            std::fs::write(p.join("pixi.lock"), format!("version: 6 # {name}\n")).unwrap();
        }
        rii_proto::pack(&p).unwrap()
    }

    async fn wait_for(path: &Path) {
        for _ in 0..200 {
            if path.exists() {
                return;
            }
            tokio::time::sleep(Duration::from_millis(50)).await;
        }
        let root = path.parent().unwrap();
        let log = std::fs::read_to_string(root.join("work/run.log"))
            .or_else(|_| std::fs::read_to_string(root.join("run.log")))
            .unwrap_or_default();
        let rs = std::fs::read_to_string(root.join("reconcile.json")).unwrap_or_default();
        panic!(
            "{} never appeared; log: {log}; reconcile: {rs}",
            path.display()
        );
    }

    #[tokio::test]
    async fn a_drone_that_took_off_while_a_release_was_made_ready_is_not_switched() {
        let (d, app) = test_app("airborne", Kind::Drone, vec![]);
        fake_pixi(&d);
        let (a_bytes, a) = sleeper(&d, "a", false);
        let (b_bytes, b) = sleeper(&d, "b", true);
        let _ = install_release(
            &app,
            &a_bytes,
            a.clone(),
            &rii_proto::sha256_hex(&a_bytes),
            true,
            false,
        )
        .await
        .map_err(|e| e.1)
        .unwrap();
        std::fs::write(app.work().join("docked"), "1").unwrap();
        let st = app.state().await;
        assert!(
            st.running && st.docked,
            "release a runs, and sits on the pad"
        );
        // The new release's environment takes its time; meanwhile the drone takes off.
        let job = tokio::spawn({
            let (app, bytes, id) = (app.clone(), b_bytes.clone(), b.clone());
            async move {
                install_release(&app, &bytes, id, &rii_proto::sha256_hex(&bytes), true, true)
                    .await
                    .map(|_| ())
            }
        });
        wait_for(&d.join("install-started")).await;
        std::fs::write(app.work().join("docked"), "0").unwrap();
        std::fs::write(d.join("go"), "").unwrap();
        let err = job
            .await
            .unwrap()
            .expect_err("the switch is refused: it is flying");
        assert_eq!(
            err.0,
            StatusCode::CONFLICT,
            "a 409 is what the reconcile loop retries"
        );
        assert!(err.1.starts_with(AIRBORNE), "{}", err.1);
        let st = app.state().await;
        assert_eq!(
            st.release.as_deref(),
            Some(a.as_str()),
            "the flying payload was not touched"
        );
        assert!(st.running);
        assert!(
            d.join("releases").join(&b).join(ENV_RECORD).exists(),
            "its environment stays recorded: the retry costs no pixi call"
        );
        // Back on the pad: the same call goes through, from the record.
        std::fs::write(app.work().join("docked"), "1").unwrap();
        let _ = install_release(
            &app,
            &b_bytes,
            b.clone(),
            &rii_proto::sha256_hex(&b_bytes),
            true,
            true,
        )
        .await
        .map_err(|e| e.1)
        .unwrap();
        assert_eq!(app.state().await.release.as_deref(), Some(b.as_str()));
        // The way back is held to the pad in the same way, unless the operator asks for it himself.
        std::fs::write(app.work().join("docked"), "0").unwrap();
        let err = do_rollback(&app, Some(a.clone()), true)
            .await
            .expect_err("airborne");
        assert!(
            err.0 == StatusCode::CONFLICT && err.1.starts_with(AIRBORNE),
            "{err:?}"
        );
        assert_eq!(app.state().await.release.as_deref(), Some(b.as_str()));
        do_rollback(&app, Some(a.clone()), false)
            .await
            .map_err(|e| e.1)
            .unwrap();
        assert_eq!(
            app.state().await.release.as_deref(),
            Some(a.as_str()),
            "the operator's own rollback is not held to the pad"
        );
        let mut inner = app.inner.lock().await;
        app.stop(&mut inner).await;
        drop(inner);
        let _ = std::fs::remove_dir_all(&d);
    }

    #[tokio::test]
    async fn an_environment_whose_activation_failed_is_deleted_at_once() {
        let (d, app) = test_app("hookfail", Kind::Drone, vec![]);
        fake_pixi(&d);
        std::fs::write(d.join("go"), "").unwrap();
        std::fs::write(d.join("hook-fails"), "").unwrap();
        let (bytes, id) = sleeper(&d, "c", true);
        let dir = d.join("releases").join(&id);
        unpack(&bytes, &dir).unwrap();
        let err = app.prepare(&id).await.expect_err("shell-hook fails");
        assert!(err.to_string().contains("shell-hook failed"), "{err}");
        assert!(
            !dir.join(".pixi").exists(),
            "the installed environment is not left behind"
        );
        assert!(!dir.join(ENV_RECORD).exists());
        let _ = std::fs::remove_dir_all(&d);
    }

    #[tokio::test]
    async fn a_hub_caches_a_release_again_when_it_is_given_one_it_has_already_unpacked() {
        let (d, app) = test_app("hubcache", Kind::Hub, vec![]);
        let (bytes, id) = sleeper(&d, "h", false);
        let _ = install_release(
            &app,
            &bytes,
            id.clone(),
            &rii_proto::sha256_hex(&bytes),
            false,
            false,
        )
        .await
        .map_err(|e| e.1)
        .unwrap();
        let cached = app.cache_dir("releases").join(&id);
        assert_eq!(std::fs::read(&cached).unwrap(), bytes);
        // The cache evicted it while the unpacked folder stayed (or a crash came between the two).
        std::fs::remove_file(&cached).unwrap();
        let _ = install_release(
            &app,
            &bytes,
            id.clone(),
            &rii_proto::sha256_hex(&bytes),
            false,
            false,
        )
        .await
        .map_err(|e| e.1)
        .unwrap();
        assert_eq!(
            std::fs::read(&cached).unwrap(),
            bytes,
            "what a hub says it holds is what a drone can fetch"
        );
        let _ = std::fs::remove_dir_all(&d);
    }

    /// A tar archive of one entry, written by hand (this crate does not link a tar writer): a name, a link
    /// target and a kind that `tar::Builder` would not write, as an attacker's archive has them.
    fn tar_of_one(name: &str, kind: u8, link: &str, data: &[u8]) -> Vec<u8> {
        let mut h = [0u8; 512];
        h[..name.len()].copy_from_slice(name.as_bytes());
        h[100..108].copy_from_slice(b"0000644\0");
        h[108..116].copy_from_slice(b"0000000\0");
        h[116..124].copy_from_slice(b"0000000\0");
        h[124..136].copy_from_slice(format!("{:011o}\0", data.len()).as_bytes());
        h[136..148].copy_from_slice(b"00000000000\0");
        h[148..156].copy_from_slice(b"        ");
        h[156] = kind;
        h[157..157 + link.len()].copy_from_slice(link.as_bytes());
        h[257..265].copy_from_slice(b"ustar\x0000");
        let sum: u32 = h.iter().map(|&b| u32::from(b)).sum();
        h[148..156].copy_from_slice(format!("{sum:06o}\0 ").as_bytes());
        let mut out = h.to_vec();
        out.extend_from_slice(data);
        out.resize(512 + data.len().div_ceil(512) * 512, 0);
        out.extend_from_slice(&[0u8; 1024]);
        out
    }

    /// Every file and folder under `p`, as paths relative to it.
    fn tree(p: &Path) -> Vec<String> {
        fn walk(base: &Path, p: &Path, out: &mut Vec<String>) {
            for e in std::fs::read_dir(p).into_iter().flatten().flatten() {
                out.push(e.path().strip_prefix(base).unwrap().display().to_string());
                if e.file_type().is_ok_and(|t| t.is_dir()) {
                    walk(base, &e.path(), out);
                }
            }
        }
        let mut v = vec![];
        walk(p, p, &mut v);
        v.sort();
        v
    }

    #[tokio::test]
    async fn a_release_archive_that_leaves_its_folder_is_refused_with_400_and_leaves_nothing_on_the_device(
    ) {
        let (d, app) = test_app("hostilerel", Kind::Drone, vec![]);
        let before = tree(&d);
        // The name goes one folder up; the name is an absolute path; a symlink points out of the folder.
        for (what, bytes) in [
            ("a name with ..", tar_of_one("../x", b'0', "", b"x")),
            (
                "an absolute name",
                tar_of_one("/rii-hostile/x", b'0', "", b"x"),
            ),
            (
                "a symlink to outside",
                tar_of_one("link", b'2', "../../elsewhere", b""),
            ),
        ] {
            let id = hash_id(&bytes);
            let err = install_release(
                &app,
                &bytes,
                id.clone(),
                &rii_proto::sha256_hex(&bytes),
                false,
                false,
            )
            .await
            .map(|_| ())
            .expect_err(what);
            assert_eq!(err.0, StatusCode::BAD_REQUEST, "{what}: {}", err.1);
            assert!(err.1.contains("refused"), "{what}: {}", err.1);
            assert!(
                !d.join("releases").join(&id).exists(),
                "{what}: no release folder"
            );
            assert_eq!(
                tree(&d)
                    .into_iter()
                    .filter(|p| !before.contains(p) && p != "releases")
                    .collect::<Vec<_>>(),
                Vec::<String>::new(),
                "{what}: nothing else was written, in or next to the releases folder"
            );
            assert!(
                !app.cache_dir("releases").join(&id).exists(),
                "{what}: not kept in the cache either"
            );
        }
        stop_and_clean(&app, &d).await;
    }

    #[tokio::test(flavor = "multi_thread", worker_threads = 4)]
    async fn models_installed_at_the_same_time_all_reach_the_history() {
        let (d, app) = test_app("models", Kind::Drone, vec![]);
        payload_reports(&d, &[("onnxruntime", "1.32.0")]);
        let jobs: Vec<_> = (0..5u8)
            .map(|i| {
                let b = rii_proto::model::testing::bundle(&format!("m{i}"), i);
                stage_files(&app, &b);
                let app = app.clone();
                tokio::spawn(async move { install(&app, &b).await.map_err(|e| e.1) })
            })
            .collect();
        for j in jobs {
            j.await.unwrap().unwrap();
        }
        let h = app.history("model-history.json").unwrap();
        assert_eq!(h.len(), 5, "no entry written over another: {h:?}");
        let _ = std::fs::remove_dir_all(&d);
    }

    #[tokio::test]
    async fn a_line_that_is_not_utf8_does_not_stop_the_reading_of_the_payloads_output() {
        let (d, app) = test_app("pump", Kind::Drone, vec![]);
        app.clone()
            .pump_output("out", &b"a\xffb\nnext\r\nlast without a newline"[..])
            .await;
        app.clone().pump_output("err", &b"oops\xc3\n"[..]).await;
        let log = std::fs::read_to_string(app.work().join("run.log")).unwrap();
        let lines: Vec<&str> = log.lines().collect();
        assert_eq!(
            lines,
            vec![
                "a\u{fffd}b",
                "next",
                "last without a newline",
                "[stderr] oops\u{fffd}"
            ],
            "{log:?}"
        );
        let _ = std::fs::remove_dir_all(&d);
    }

    #[tokio::test]
    async fn a_hub_that_stays_down_is_said_once_not_on_every_tick() {
        let dead = HubRef {
            name: "home".into(),
            url: "http://127.0.0.1:1".into(),
        };
        let (d, app) = test_app("down", Kind::Drone, vec![dead]);
        for _ in 0..4 {
            assert!(app
                .fetch("releases", "0123456789abcdef", &"0".repeat(64))
                .await
                .is_err());
        }
        let log = std::fs::read_to_string(app.work().join("run.log")).unwrap();
        assert_eq!(log.matches("did not serve it").count(), 1, "{log}");
        assert_eq!(
            app.events
                .locked()
                .0
                .iter()
                .filter(|e| e.contains("release.fetch_failed"))
                .count(),
            1
        );
        // Another reason is news again.
        app.fetch("releases", "fedcba9876543210", &"0".repeat(64))
            .await
            .unwrap_err();
        assert_eq!(
            std::fs::read_to_string(app.work().join("run.log"))
                .unwrap()
                .matches("did not serve it")
                .count(),
            2
        );
        let _ = std::fs::remove_dir_all(&d);
    }

    #[test]
    fn two_writers_of_one_file_do_not_share_a_temp_file() {
        let d = std::env::temp_dir().join(format!("rii-agent-atomic2-{}", std::process::id()));
        let _ = std::fs::remove_dir_all(&d);
        std::fs::create_dir_all(&d).unwrap();
        let p = d.join("history.json");
        let pr = &p;
        std::thread::scope(|s| {
            let hs: Vec<_> = (0..8)
                .map(|i| {
                    s.spawn(move || {
                        (0..50).try_for_each(|_| {
                            write_atomic(pr, format!("[\"writer {i}\"]").as_bytes())
                        })
                    })
                })
                .collect();
            for h in hs {
                h.join()
                    .unwrap()
                    .expect("no writer fails because another one took its temp file");
            }
        });
        assert!(
            std::fs::read_to_string(&p)
                .unwrap()
                .starts_with("[\"writer "),
            "one whole version"
        );
        assert_eq!(
            std::fs::read_dir(&d).unwrap().count(),
            1,
            "no temp file is left"
        );
        let _ = std::fs::remove_dir_all(&d);
    }

    #[tokio::test]
    async fn a_stop_timeout_in_the_manifest_is_capped_so_a_stop_cannot_hang_the_agent() {
        let (d, app) = test_app("stopcap", Kind::Drone, vec![]);
        // The biggest integer TOML has: as seconds it does not even fit the clock (Instant + Duration panics).
        let p = d.join("proj-huge");
        std::fs::create_dir_all(&p).unwrap();
        std::fs::write(p.join("pixi.toml"), "[tool.rii]\nentrypoint = [\"sh\", \"-c\", \"sleep 60 # huge\"]\nstop-timeout-seconds = 9223372036854775807\n").unwrap();
        let (bytes, id) = rii_proto::pack(&p).unwrap();
        let _ = install_release(
            &app,
            &bytes,
            id,
            &rii_proto::sha256_hex(&bytes),
            true,
            false,
        )
        .await
        .map_err(|e| e.1)
        .unwrap();
        let waited = app
            .inner
            .lock()
            .await
            .running
            .as_ref()
            .map(|r| r.stop_timeout);
        assert_eq!(waited, Some(60), "the grace is capped (docs/interfaces.md)");
        let pidrec: PayloadPid =
            serde_json::from_str(&std::fs::read_to_string(d.join(PAYLOAD_PID)).unwrap()).unwrap();
        assert_eq!(
            pidrec.stop_timeout, 60,
            "an agent that finds the payload after a restart reads the capped value"
        );
        let mut inner = app.inner.lock().await;
        app.stop(&mut inner).await;
        drop(inner);
        let _ = std::fs::remove_dir_all(&d);
    }

    /// A stop holds the lock of `inner` for as long as the payload needs to leave (its grace is up to 60 s).
    /// A question about the state, and the system report, must not wait for it.
    #[tokio::test]
    async fn the_state_and_the_system_report_are_answered_while_a_payload_is_being_stopped() {
        let (d, app) = test_app("stopview", Kind::Drone, vec![]);
        let p = d.join("proj-stubborn");
        std::fs::create_dir_all(&p).unwrap();
        // A payload that ignores SIGTERM: only SIGKILL after the grace ends it.
        std::fs::write(p.join("pixi.toml"), "[tool.rii]\nentrypoint = [\"sh\", \"-c\", \"trap '' TERM; while true; do sleep 1; done\"]\nstop-timeout-seconds = 3\n").unwrap();
        let (bytes, id) = rii_proto::pack(&p).unwrap();
        let _ = install_release(
            &app,
            &bytes,
            id,
            &rii_proto::sha256_hex(&bytes),
            true,
            false,
        )
        .await
        .map_err(|e| e.1)
        .unwrap();
        assert!(app.state().await.running);

        let stopper = tokio::spawn({
            let app = app.clone();
            async move {
                let mut inner = app.inner.lock().await;
                app.stop(&mut inner).await;
            }
        });
        // Let the stop take the lock and send SIGTERM; the payload ignores it for the next 3 s.
        tokio::time::sleep(Duration::from_millis(400)).await;
        assert!(
            !stopper.is_finished(),
            "the stop is still waiting for the payload"
        );
        let began = Instant::now();
        let st = tokio::time::timeout(Duration::from_secs(1), app.state())
            .await
            .expect("GET /state waited for the stop to end");
        assert!(
            st.running,
            "the payload that has not left yet is still shown as running"
        );
        let report = tokio::time::timeout(
            Duration::from_secs(1),
            get_system(
                State(app.clone()),
                Query(SystemQ {
                    packages: Some(false),
                }),
            ),
        )
        .await
        .expect("GET /system waited for the stop to end")
        .map_err(|e| e.1)
        .unwrap();
        assert!(report.0.process.running, "and so does the system report");
        assert!(
            began.elapsed() < Duration::from_secs(2),
            "both answered in {:?}",
            began.elapsed()
        );

        stopper.await.unwrap();
        let st = app.state().await;
        assert!(
            !st.running && st.docked,
            "once the payload is gone the state says so: {st:?}"
        );
        let _ = std::fs::remove_dir_all(&d);
    }

    #[tokio::test]
    async fn temp_files_a_crash_left_behind_are_removed_when_the_agent_starts() {
        let d = std::env::temp_dir().join(format!("rii-agent-sweep-{}", std::process::id()));
        let _ = std::fs::remove_dir_all(&d);
        for sub in ["work", "cache/releases", "desired"] {
            std::fs::create_dir_all(d.join(sub)).unwrap();
        }
        // What write_atomic leaves when the agent dies between the temp file and the rename ...
        let left = [
            "history.json.4242-0.tmp",
            "work/scenario.json.4242-7.tmp",
            "cache/releases/0123456789abcdef.31-2.tmp",
            "desired/d1.json.4242-1.tmp",
        ];
        // ... and what is not its: the payload's own temp file, other names that end in .tmp, a real file.
        let keep = [
            "work/health.json.tmp",
            "work/docked.tmp",
            "notes.tmp",
            "history.json",
            "x.1-2.json",
        ];
        for f in left.iter().chain(&keep) {
            std::fs::write(d.join(f), "x").unwrap();
        }
        let cfg = AgentCfg {
            name: "d".into(),
            kind: Kind::Drone,
            root: d.clone(),
            tls: rii_tls::testing::tls("d"),
            index: 1,
            keep: 3,
            hubs: vec![],
            pixi: "pixi".into(),
            reconcile_ms: 0,
            operator_keys: vec![],
            fleet: "fleet".into(),
            enrolled: Default::default(),
        };
        let (_, _app) = build(cfg).unwrap();
        for f in left {
            assert!(
                !d.join(f).exists(),
                "{f} is a leftover of a crash and is removed"
            );
        }
        for f in keep {
            assert!(
                d.join(f).exists(),
                "{f} is not the agent's temp file and stays"
            );
        }
        let _ = std::fs::remove_dir_all(&d);
    }

    /// A project whose payload writes `health.json` once (landing with `charge`) and then sleeps.
    fn reporter(root: &Path, name: &str, charge: &str) -> (Vec<u8>, String) {
        let p = root.join(format!("proj-{name}"));
        std::fs::create_dir_all(&p).unwrap();
        std::fs::write(p.join("pixi.toml"), "[tool.rii]\nentrypoint = [\"sh\", \"run.sh\"]\nstop-timeout-seconds = 2\n[tool.rii.files]\ninclude = [\"run.sh\"]\n").unwrap();
        let script = format!("printf '{{\"release\":\"%s\",\"model\":null,\"sortie\":1,\"at\":0,\"numbers\":{{\"min_landing_charge\":{charge}}}}}' \"$RII_RELEASE\" > \"$RII_WORK/health.json\"\nsleep 60 # {name}\n");
        std::fs::write(p.join("run.sh"), script).unwrap();
        rii_proto::pack(&p).unwrap()
    }

    /// The gate of a record: the landing charge must be at least 0.18.
    fn charge_gate() -> rii_proto::Gate {
        rii_proto::Gate {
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
        }
    }

    #[tokio::test]
    async fn the_way_back_is_written_down_before_the_switch_not_after_it() {
        // A real hub holds the new release and the record; the drone's reconcile step is run by hand.
        let hub_root =
            std::env::temp_dir().join(format!("rii-agent-wayback-hub-{}", std::process::id()));
        let _ = std::fs::remove_dir_all(&hub_root);
        let l = tokio::net::TcpListener::bind("127.0.0.1:0").await.unwrap();
        let url = format!("https://{}", l.local_addr().unwrap());
        let hub_cfg = AgentCfg {
            name: "hub".into(),
            kind: Kind::Hub,
            root: hub_root.clone(),
            tls: rii_tls::testing::tls("hub"),
            index: 0,
            keep: 3,
            hubs: vec![],
            pixi: "pixi".into(),
            reconcile_ms: 0,
            operator_keys: vec![],
            fleet: "fleet".into(),
            enrolled: Default::default(),
        };
        tokio::spawn(async move { serve(l, hub_cfg).await.unwrap() });
        let (d, app) = test_app(
            "wayback",
            Kind::Drone,
            vec![HubRef {
                name: "hub".into(),
                url,
            }],
        );
        // The agent's start-up task looks at the disk when it first gets to run: let it, before releases are put there.
        tokio::task::yield_now().await;
        fake_pixi(&d);
        let (a_bytes, a) = sleeper(&d, "a", false);
        let (b_bytes, b) = sleeper(&d, "b", true); // a lock: its environment is made by `fake-pixi install`, which waits for <root>/go
        let _ = install_release(
            &app,
            &a_bytes,
            a.clone(),
            &rii_proto::sha256_hex(&a_bytes),
            true,
            false,
        )
        .await
        .map_err(|e| e.1)
        .unwrap();
        std::fs::write(app.work().join("docked"), "1").unwrap();
        std::fs::create_dir_all(hub_root.join("cache/releases")).unwrap();
        std::fs::create_dir_all(hub_root.join("desired")).unwrap();
        std::fs::write(hub_root.join("cache/releases").join(&b), &b_bytes).unwrap();
        let want = Desired {
            device: "d".into(),
            generation: 2,
            release: Some(b.clone()),
            release_sha256: Some(rii_proto::sha256_hex(&b_bytes)),
            ..live()
        };
        std::fs::write(hub_root.join("desired/d.json"), signed_text(&want)).unwrap();

        let tick = tokio::spawn({
            let app = app.clone();
            async move { reconcile::reconcile_tick(&app).await }
        });
        // The environment of the new release is being made: nothing is switched yet, and the way back is on the disk already.
        wait_for(&d.join("install-started")).await;
        let on_disk: serde_json::Value =
            serde_json::from_str(&std::fs::read_to_string(d.join("reconcile.json")).unwrap())
                .unwrap();
        assert_eq!(on_disk["attempt"], 2, "{on_disk}");
        assert_eq!(on_disk["prev_release"], a.as_str(), "{on_disk}");
        assert_eq!(
            on_disk["switching"], true,
            "a restart can tell that this switch was under way: {on_disk}"
        );
        std::fs::write(d.join("go"), "").unwrap();
        tick.await.unwrap();
        let on_disk: serde_json::Value =
            serde_json::from_str(&std::fs::read_to_string(d.join("reconcile.json")).unwrap())
                .unwrap();
        assert_eq!(
            (
                on_disk["phase"].as_str(),
                on_disk["handled"].as_u64(),
                on_disk["switching"].as_bool()
            ),
            (Some("settling"), Some(2), Some(false)),
            "{on_disk}"
        );
        assert_eq!(app.state().await.release.as_deref(), Some(b.as_str()));
        let mut inner = app.inner.lock().await;
        app.stop(&mut inner).await;
        drop(inner);
        let _ = std::fs::remove_dir_all(&d);
        let _ = std::fs::remove_dir_all(&hub_root);
    }

    #[tokio::test]
    async fn a_switch_that_was_under_way_when_the_agent_died_is_judged_after_the_restart() {
        let (d, app) = test_app("resume", Kind::Drone, vec![]);
        fake_pixi(&d);
        let (a_bytes, a) = sleeper(&d, "a", false);
        let (b_bytes, b) = reporter(&d, "b", "0.05"); // lands with too little charge
        let _ = install_release(
            &app,
            &a_bytes,
            a.clone(),
            &rii_proto::sha256_hex(&a_bytes),
            true,
            false,
        )
        .await
        .map_err(|e| e.1)
        .unwrap();
        let _ = install_release(
            &app,
            &b_bytes,
            b.clone(),
            &rii_proto::sha256_hex(&b_bytes),
            true,
            false,
        )
        .await
        .map_err(|e| e.1)
        .unwrap();
        std::fs::write(app.work().join("docked"), "1").unwrap();
        wait_for(&app.work().join("health.json")).await;
        // What the agent left on the disk when it died right after it wrote history.json (b is current, a is the way back)
        // and before it could write down that the switch was done.
        let want = Desired {
            device: "d".into(),
            generation: 2,
            release: Some(b.clone()),
            gate: Some(charge_gate()),
            ..live()
        };
        let left = serde_json::json!({"seen": want, "handled": 1, "phase": "converged", "attempt": 2, "prev_release": a, "switching": true});
        std::fs::write(d.join("reconcile.json"), left.to_string()).unwrap();
        for _ in 0..40 {
            reconcile::reconcile_tick(&app).await;
            if app.state().await.release.as_deref() == Some(a.as_str()) {
                break;
            }
            tokio::time::sleep(Duration::from_millis(50)).await;
        }
        assert_eq!(
            app.state().await.release.as_deref(),
            Some(a.as_str()),
            "the release nobody judged was judged, found red, and left"
        );
        let rs: serde_json::Value =
            serde_json::from_str(&std::fs::read_to_string(d.join("reconcile.json")).unwrap())
                .unwrap();
        assert_eq!(rs["phase"], "self-rollback", "{rs}");
        assert!(
            rs["reason"]
                .as_str()
                .unwrap()
                .contains("min_landing_charge"),
            "{rs}"
        );
        let mut inner = app.inner.lock().await;
        app.stop(&mut inner).await;
        drop(inner);
        let _ = std::fs::remove_dir_all(&d);
    }

    /// A drone on release `b` (a `reporter` of `charge`) with the way back `a`, and the progress file of an agent
    /// that switched to `b` for generation 2 and is settling it. `gate` is the record's gate as JSON.
    async fn settling_on_b(
        tag: &str,
        charge: &str,
        gate: serde_json::Value,
        switched_ago: f64,
    ) -> (PathBuf, App, String, String) {
        let (d, app) = test_app(tag, Kind::Drone, vec![]);
        fake_pixi(&d);
        let (a_bytes, a) = sleeper(&d, "a", false);
        let (b_bytes, b) = reporter(&d, "b", charge);
        let _ = install_release(
            &app,
            &a_bytes,
            a.clone(),
            &rii_proto::sha256_hex(&a_bytes),
            true,
            false,
        )
        .await
        .map_err(|e| e.1)
        .unwrap();
        let _ = install_release(
            &app,
            &b_bytes,
            b.clone(),
            &rii_proto::sha256_hex(&b_bytes),
            true,
            false,
        )
        .await
        .map_err(|e| e.1)
        .unwrap();
        std::fs::write(app.work().join("docked"), "1").unwrap();
        wait_for(&app.work().join("health.json")).await;
        let mut want = serde_json::to_value(Desired {
            device: "d".into(),
            generation: 2,
            release: Some(b.clone()),
            ..live()
        })
        .unwrap();
        want["gate"] = gate;
        let left = serde_json::json!({"seen": want, "handled": 2, "phase": "settling", "attempt": 2, "prev_release": a, "switched_at": now() - switched_ago});
        std::fs::write(d.join("reconcile.json"), left.to_string()).unwrap();
        (d, app, a, b)
    }

    fn rstate_of(d: &Path) -> serde_json::Value {
        serde_json::from_str(&std::fs::read_to_string(d.join("reconcile.json")).unwrap()).unwrap()
    }

    async fn stop_and_clean(app: &App, d: &Path) {
        let mut inner = app.inner.lock().await;
        app.stop(&mut inner).await;
        drop(inner);
        let _ = std::fs::remove_dir_all(d);
    }

    #[tokio::test]
    async fn a_payload_that_never_reports_is_given_up_on_after_the_gates_time() {
        // The record allows 1 s for the first report; the switch was 5 s ago and the payload has said nothing.
        let gate = serde_json::json!({"bounds": {"min_landing_charge": {"min": 0.18}}, "require": ["min_landing_charge"], "settle_seconds": 1});
        let (d, app, a, b) = settling_on_b("silent", "0.30", gate, 5.0).await;
        std::fs::remove_file(app.work().join("health.json")).unwrap(); // it never wrote one
        assert_eq!(app.state().await.release.as_deref(), Some(b.as_str()));
        reconcile::reconcile_tick(&app).await;
        assert_eq!(
            app.state().await.release.as_deref(),
            Some(a.as_str()),
            "the device went back by itself: nobody has to be watching"
        );
        let rs = rstate_of(&d);
        assert_eq!(rs["phase"], "self-rollback", "{rs}");
        assert!(
            rs["reason"].as_str().unwrap().contains("no health report"),
            "{rs}"
        );
        stop_and_clean(&app, &d).await;
    }

    #[tokio::test]
    async fn a_payload_that_has_time_left_to_report_is_waited_for() {
        let gate = serde_json::json!({"bounds": {"min_landing_charge": {"min": 0.18}}, "require": ["min_landing_charge"], "settle_seconds": 60});
        let (d, app, _a, b) = settling_on_b("patient", "0.30", gate, 5.0).await;
        std::fs::remove_file(app.work().join("health.json")).unwrap();
        reconcile::reconcile_tick(&app).await;
        assert_eq!(
            app.state().await.release.as_deref(),
            Some(b.as_str()),
            "still inside its time"
        );
        assert_eq!(rstate_of(&d)["phase"], "settling");
        stop_and_clean(&app, &d).await;
    }

    #[tokio::test]
    async fn a_report_from_before_the_switch_does_not_settle_it() {
        // The switch is just now; the only report on the disk is half a minute old (the payload that wrote it did
        // not write another since). It names the right release and is green, and still is not the answer to this switch.
        let gate = serde_json::json!({"bounds": {"min_landing_charge": {"min": 0.18}}, "require": ["min_landing_charge"]});
        let (d, app, _a, b) = settling_on_b("stale", "0.30", gate, 0.0).await;
        let health = app.work().join("health.json");
        let old = std::fs::File::options().write(true).open(&health).unwrap();
        old.set_modified(SystemTime::now() - Duration::from_secs(30))
            .unwrap();
        drop(old);
        reconcile::reconcile_tick(&app).await;
        assert_eq!(
            rstate_of(&d)["phase"],
            "settling",
            "an old report is not the new state's"
        );
        // The payload reports again (a fresh file): now it is settled.
        let text = std::fs::read_to_string(&health).unwrap();
        write_atomic(&health, text.as_bytes()).unwrap();
        reconcile::reconcile_tick(&app).await;
        assert_eq!(rstate_of(&d)["phase"], "converged");
        assert_eq!(app.state().await.release.as_deref(), Some(b.as_str()));
        stop_and_clean(&app, &d).await;
    }

    #[tokio::test]
    async fn a_record_without_a_gate_is_settled_but_says_that_it_was_not_judged() {
        let (d, app, _a, b) = settling_on_b("nogate", "0.05", serde_json::Value::Null, 5.0).await;
        // `gate: null` is "no gate"; the payload's charge would fail any bound, and none is held against it.
        reconcile::reconcile_tick(&app).await;
        let rs = rstate_of(&d);
        assert_eq!(rs["phase"], "converged", "{rs}");
        assert!(
            rs["reason"].as_str().unwrap_or("").contains("no gate"),
            "a converged state that was not judged does not look like a green one: {rs}"
        );
        assert_eq!(
            app.state().await.release.as_deref(),
            Some(b.as_str()),
            "and nothing is rolled back for lack of a gate"
        );
        stop_and_clean(&app, &d).await;
    }

    #[tokio::test]
    async fn a_record_whose_scenario_cannot_be_written_is_not_done_and_is_tried_again() {
        let (d, app) = test_app("noscenario", Kind::Drone, vec![]);
        // A directory where the file goes: the write fails the way a full or read-only disk does.
        std::fs::create_dir_all(app.work().join("scenario.json")).unwrap();
        let sc = rii_proto::Scenario {
            wind: [3.0, 0.0],
            gust: 1.0,
            seed: 7,
            minutes: 5.0,
            peers: String::new(),
            light: "day".into(),
        };
        let want = serde_json::to_value(Desired {
            device: "d".into(),
            generation: 2,
            scenario: Some(sc.clone()),
            ..live()
        })
        .unwrap();
        std::fs::write(
            d.join("reconcile.json"),
            serde_json::json!({"seen": want, "handled": 1, "phase": "converged", "attempt": 1})
                .to_string(),
        )
        .unwrap();
        reconcile::reconcile_tick(&app).await;
        let rs = rstate_of(&d);
        assert_eq!(
            rs["handled"], 1,
            "a record whose scenario is not on the disk is not done: {rs}"
        );
        assert_eq!(rs["phase"], "fetch-failed", "{rs}");
        assert!(
            rs["reason"]
                .as_str()
                .unwrap_or("")
                .contains("scenario.json"),
            "the reason says what failed: {rs}"
        );
        // The disk is fine again: the next tick writes it and the record is done.
        std::fs::remove_dir_all(app.work().join("scenario.json")).unwrap();
        reconcile::reconcile_tick(&app).await;
        let rs = rstate_of(&d);
        assert_eq!(rs["handled"], 2, "{rs}");
        assert_eq!(rs["phase"], "converged", "{rs}");
        let written: rii_proto::Scenario = serde_json::from_str(
            &std::fs::read_to_string(app.work().join("scenario.json")).unwrap(),
        )
        .unwrap();
        assert_eq!(written, sc);
        stop_and_clean(&app, &d).await;
    }

    /// The payload the pidfile names, if that process is still the one it was written for.
    fn pidfile_payload(d: &Path) -> Option<PayloadPid> {
        let rec: PayloadPid =
            serde_json::from_str(&std::fs::read_to_string(d.join(PAYLOAD_PID)).ok()?).ok()?;
        is_same_process(&rec).then_some(rec)
    }

    #[tokio::test]
    async fn a_start_does_not_replace_a_payload_that_is_running() {
        let (d, app) = test_app("twice", Kind::Drone, vec![]);
        fake_pixi(&d);
        let (a_bytes, a) = sleeper(&d, "a", false);
        let (b_bytes, b) = sleeper(&d, "b", false);
        let _ = install_release(
            &app,
            &a_bytes,
            a.clone(),
            &rii_proto::sha256_hex(&a_bytes),
            true,
            false,
        )
        .await
        .map_err(|e| e.1)
        .unwrap();
        unpack(&b_bytes, &d.join("releases").join(&b)).unwrap();
        let pid_a = pidfile_payload(&d).expect("a runs").pid;
        // Whoever calls start without stopping first (the callers all stop first: this is the one that forgot).
        let mut inner = app.inner.lock().await;
        let err = app
            .start(&mut inner, &b, &Env::default())
            .await
            .expect_err("a payload runs: nothing is started over it");
        assert!(
            err.to_string().contains("already running")
                && err.to_string().contains(&pid_a.to_string()),
            "{err:#}"
        );
        assert_eq!(
            inner.running.as_ref().map(|r| r.pid),
            Some(pid_a),
            "the record of the running payload is not replaced"
        );
        drop(inner);
        let still =
            pidfile_payload(&d).expect("the payload of a still runs, and its pidfile is its own");
        assert_eq!((still.pid, still.release.as_str()), (pid_a, a.as_str()));
        assert_eq!(app.state().await.release.as_deref(), Some(a.as_str()));
        stop_and_clean(&app, &d).await;
    }

    #[tokio::test]
    async fn a_restart_after_a_reboot_that_waited_for_its_environment_does_not_start_what_is_no_longer_current(
    ) {
        // What the disk of a rebooted device holds: `a` is current, its folder is unpacked, and nothing records its
        // environment, so the agent installs it again (pixi, which the fake holds until `go`).
        let d = std::env::temp_dir().join(format!("rii-agent-bootrace-{}", std::process::id()));
        let _ = std::fs::remove_dir_all(&d);
        std::fs::create_dir_all(&d).unwrap();
        fake_pixi(&d);
        let (a_bytes, a) = sleeper(&d, "a", true);
        let (b_bytes, b) = sleeper(&d, "b", false);
        unpack(&a_bytes, &d.join("releases").join(&a)).unwrap();
        std::fs::write(
            d.join("history.json"),
            serde_json::to_string(&[&a]).unwrap(),
        )
        .unwrap();
        let cfg = AgentCfg {
            name: "d".into(),
            kind: Kind::Drone,
            root: d.clone(),
            tls: rii_tls::testing::tls("d"),
            index: 1,
            keep: 3,
            hubs: vec![],
            pixi: d.join("fake-pixi"),
            reconcile_ms: 0,
            operator_keys: vec![],
            fleet: "fleet".into(),
            enrolled: Default::default(),
        };
        let (_, app) = build(cfg).unwrap();
        wait_for(&d.join("install-started")).await;
        // Meanwhile the update comes in: `b` (no lock, no environment to wait for) is made current and started.
        let _ = install_release(
            &app,
            &b_bytes,
            b.clone(),
            &rii_proto::sha256_hex(&b_bytes),
            true,
            false,
        )
        .await
        .map_err(|e| e.1)
        .unwrap();
        assert_eq!(
            pidfile_payload(&d).map(|r| r.release),
            Some(b.clone()),
            "b runs"
        );
        // `a`'s environment is ready now, and the restart decides.
        std::fs::write(d.join("go"), "").unwrap();
        let log = app.work().join("run.log");
        let said = |needle: String| {
            std::fs::read_to_string(&log)
                .unwrap_or_default()
                .contains(&needle)
        };
        for _ in 0..100 {
            if said(format!("release {a} was current when the agent started"))
                || said(format!("release {a}: started"))
            {
                break;
            }
            tokio::time::sleep(Duration::from_millis(50)).await;
        }
        assert!(
            !said(format!("release {a}: started")),
            "the stale restart started a:\n{}",
            std::fs::read_to_string(&log).unwrap_or_default()
        );
        assert!(said(format!(
            "release {a} was current when the agent started, but release {b} is current now"
        )));
        assert_eq!(app.histories().unwrap().0, vec![a.clone(), b.clone()]);
        let st = app.state().await;
        assert_eq!(
            (st.release.as_deref(), st.running),
            (Some(b.as_str()), true)
        );
        let live = pidfile_payload(&d).expect("a payload runs");
        assert_eq!(live.release, b, "and it is b's, with b's pidfile");
        assert_eq!(
            app.inner.lock().await.running.as_ref().map(|r| r.pid),
            Some(live.pid)
        );
        stop_and_clean(&app, &d).await;
    }
}
