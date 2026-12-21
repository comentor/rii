//! `brain` — one process per drone (or per hub, or a watcher), no central server. docs/brain.md.
//!
//!   brain --role drone --id 1 [--backend kinematic|px4] …   the drone's brain
//!   brain --role hub --hub beach …                          a hub: pads and charge timers
//!   brain --role watch [--minutes M]                        a status line a second, from the telemetry
//!   brain --role control --id 2 --human true|false          a person takes a kinematic drone / gives it back
//!
//! Under the rii agent (payloads/brain-*), the role, the drone and the folders come from the
//! agent's environment (RII_KIND, RII_INDEX, RII_NAME, RII_WORK, RII_ROOT, RII_RELEASE) and the logic
//! from the release's brain.toml. It has no command line of its own there, so RII_MESH_BASE (--mesh-base) is what lets the brains of one machine meet.

use anyhow::{anyhow, bail, Context, Result};
use brain::detector::{Emulated, ModelSource};
use brain::drone::{DroneCfg, DroneCore};
use brain::hub::HubCore;
use brain::net::{local_mesh_over, site_json, Net, NetCfg, NetTls};
use brain::px4::{geo::Bay, monotonic, udp_link, Px4, Px4Cfg};
use brain::vehicle::{Kinematic, Vehicle};
use brain::wire::{control_key, drone_id, drone_name, hub_name, Envelope, Inbound};
use brain::{round1, unix_now, Clock, Event, DT};
use clap::{Parser, ValueEnum};
use patrol_core::{Logic, Params, PROTO};
use rii_proto::{FleetEvent, Health, Scenario, CONTRACT_PROTO};
use serde_json::{json, Value};
use std::collections::BTreeMap;
use std::io::Write;
use std::path::{Path, PathBuf};
use std::sync::atomic::{AtomicBool, Ordering};
use std::sync::{Arc, Mutex};
use std::time::Duration;
use zenoh::Wait;

#[derive(Clone, Copy, Debug, PartialEq, Eq, ValueEnum)]
enum Role {
    Drone,
    Hub,
    Watch,
    /// A person's hand on a kinematic drone: `--id N --human true|false`, then exit.
    Control,
}

#[derive(Clone, Copy, Debug, PartialEq, Eq, ValueEnum)]
enum Backend {
    Kinematic,
    Px4,
}

#[derive(Clone, Copy, Debug, PartialEq, Eq, ValueEnum)]
enum Charge {
    /// Obey the hub's charge timer when the hub is heard; the vehicle's own timer otherwise.
    Auto,
    /// Always the vehicle's own timer.
    #[value(name = "self")]
    Own,
}

#[derive(Parser, Debug)]
#[command(
    name = "brain",
    about = "The drone's brain as one process per drone (also: a hub, a watcher). docs/brain.md"
)]
struct Cli {
    #[arg(long, value_enum, env = "RII_KIND", default_value = "drone")]
    role: Role,
    /// The patrol site folder.
    #[arg(long, env = "RII_SITE", default_value = twin::DEFAULT_SITE)]
    site: PathBuf,
    /// The first part of every Zenoh key.
    #[arg(long, default_value = "rii")]
    prefix: String,
    /// Sim seconds per wall second (default: brain.toml's time_scale, else 1).
    #[arg(long)]
    time_scale: Option<f64>,
    /// Unix time of sim t = 0; processes that share it share the step grid (default: now).
    #[arg(long)]
    epoch: Option<f64>,

    // ── Zenoh ──
    /// Endpoints to listen on, e.g. tcp/0.0.0.0:7751 (comma-separated or repeated); default: loopback only.
    #[arg(long, value_delimiter = ',')]
    listen: Vec<String>,
    /// Endpoints of the peers, e.g. tcp/10.0.0.12:7751.
    #[arg(long, value_delimiter = ',')]
    connect: Vec<String>,
    /// A Zenoh config file (json5); --listen/--connect are added to it.
    #[arg(long)]
    zenoh_config: Option<PathBuf>,
    /// Zenoh's own defaults (every interface, multicast scouting of the LAN), but only with --tls-dir: an open link is mutual TLS.
    /// Without this flag a brain listens on 127.0.0.1 only and never scouts.
    #[arg(long, env = "RII_ZENOH_OPEN")]
    zenoh_open: bool,
    /// The folder with the fleet's certificates (`ca.crt`, and this device's `<name>.crt` / `<name>.key`; the operator's `control`
    /// and the `watch` role use `operator` and `ui`). Every Zenoh link is then mutual TLS (endpoints `tls/HOST:PORT`) and a device
    /// may put only under its own keys. Without it Zenoh stays on this machine, plain.
    #[arg(long, env = "RII_TLS_DIR")]
    tls_dir: Option<PathBuf>,
    /// The local mesh on one machine: hub h on BASE+1+h, drone i on BASE+10+i, everyone connects to everyone.
    /// Under the rii agent (no command line of its own) the scripts and the story test give it as RII_MESH_BASE.
    #[arg(long, env = "RII_MESH_BASE")]
    mesh_base: Option<u16>,
    /// Drones in the local mesh.
    #[arg(long, default_value_t = 4)]
    drones: usize,
    /// Drop this share of the incoming gossip (a test of the protocol).
    #[arg(long, default_value_t = 0.0)]
    net_loss: f64,
    /// Hold incoming gossip back by a uniform delay, sim seconds: MIN,MAX.
    #[arg(long, default_value = "0,0")]
    net_delay: String,

    // ── the drone ──
    /// The drone's number, 1.. (default: RII_INDEX, or the number in RII_NAME).
    #[arg(long)]
    id: Option<u8>,
    /// v1 · v2 · v3 · v4 (default: brain.toml's logic, else v2).
    #[arg(long)]
    logic: Option<String>,
    /// Cruise height above the ground, m (default: brain.toml's agl, else the patrol's 60).
    #[arg(long)]
    agl: Option<f64>,
    #[arg(long, value_enum, default_value = "kinematic")]
    backend: Backend,
    /// Mean wind, m/s east,north (default: scenario.json in the work folder, else calm).
    #[arg(long)]
    wind: Option<String>,
    /// Gusts, m/s per axis (default: scenario.json, else 0).
    #[arg(long)]
    gust: Option<f64>,
    /// The seed of the gusts and the boats (default: scenario.json, else 1).
    #[arg(long)]
    seed: Option<u64>,
    #[arg(long, value_enum, default_value = "auto")]
    charge: Charge,
    /// Seconds on the pad for a full battery.
    #[arg(long, default_value_t = rii_proto::params::CHARGE_S_DEFAULT)]
    charge_s: f64,
    /// The detector's model file (default: the current model under RII_ROOT).
    #[arg(long)]
    model: Option<PathBuf>,
    /// The light the detector looks in: day · evening (default: scenario.json's light; none = no detector).
    #[arg(long)]
    light: Option<String>,
    /// The work folder: health.json, docked, vehicle.json, state.jsonl, health.jsonl, events.jsonl.
    #[arg(long, env = "RII_WORK")]
    work: Option<PathBuf>,
    /// The rii agent's root (model-history.json, models/).
    #[arg(long, env = "RII_ROOT")]
    rii_root: Option<PathBuf>,
    #[arg(long, env = "RII_RELEASE")]
    release: Option<String>,
    /// Start on the pad, ignoring a saved vehicle.json.
    #[arg(long)]
    fresh: bool,
    /// How old every cell is believed at the start, s (the twin's 0).
    #[arg(long, default_value_t = 0.0)]
    initial_age: f64,

    // ── the px4 backend ──
    /// MAVLink address of the PX4 instance (default: udpin:127.0.0.1:<14540 + id − 1>, its onboard link; with --px4-open
    /// udpin:0.0.0.0:…). A `udpin:` link answers only to the first autopilot it hears.
    #[arg(long)]
    px4: Option<String>,
    /// Listen for PX4 on every interface of this machine instead of loopback (a PX4 or flight controller on another
    /// machine). The MAVLink link has no authentication: use it on a network you trust.
    #[arg(long, env = "RII_PX4_OPEN")]
    px4_open: bool,
    /// The simulated bay (lat/lon of the site's origin, pad tops).
    #[arg(long, default_value = "sim/world/bc/bc.json")]
    bay: PathBuf,
    /// The pad PX4 booted on (its local frame's z = 0); default: bay.json's spawn pad.
    #[arg(long)]
    px4_spawn_pad: Option<String>,
    /// The lowest height over the highest ground under a leg, m.
    #[arg(long, default_value_t = rii_proto::params::MIN_AGL_DEFAULT_M)]
    min_agl: f64,
    /// Take the battery from PX4 instead of the patrol's energy model.
    #[arg(long)]
    px4_battery: bool,

    // ── the hub ──
    /// beach · hill (default: the name in RII_NAME, hub-<name>).
    #[arg(long)]
    hub: Option<String>,

    // ── the watcher ──
    /// Stop after this many sim minutes and print a summary.
    #[arg(long)]
    minutes: Option<f64>,

    // ── control (kinematic drones; a PX4 drone is taken over with the pilot's mode switch) ──
    /// true: a person takes drone --id over · false: gives it back to the brain.
    #[arg(long)]
    human: Option<bool>,

    /// Print every event of this process (default: warnings and errors, and the sorties).
    #[arg(long)]
    verbose: bool,
}

#[derive(serde::Deserialize, Default)]
struct BrainToml {
    logic: Option<String>,
    time_scale: Option<f64>,
    /// Cruise height above the ground, m (default: the patrol's `Params`).
    agl: Option<f64>,
    /// `demo`: a declared short-sortie profile for showing a rollout (see `charge_to`). Absent: the full-length one.
    profile: Option<String>,
    /// The pad tops the battery up to this share (default 1.0 = full). The demo profile's one real knob: a short
    /// sortie from the same battery, so every bound of the health policy stays a share of the same pack.
    charge_to: Option<f64>,
    /// Seconds on the pad for the top-up; when set, this drone times its own charge (the hub's timer is not obeyed).
    charge_s: Option<f64>,
    /// Wanted gap between two drones leaving for the hub, s (default: the patrol's `Params`, 120).
    stagger_s: Option<f64>,
}

static STOP: AtomicBool = AtomicBool::new(false);

extern "C" fn on_signal(_: libc::c_int) {
    STOP.store(true, Ordering::SeqCst);
}

fn stopped() -> bool {
    STOP.load(Ordering::SeqCst)
}

fn pair(s: &str, what: &str) -> Result<(f64, f64)> {
    let (a, b) = s
        .split_once(',')
        .ok_or_else(|| anyhow!("{what} expects A,B"))?;
    Ok((
        a.trim().parse().with_context(|| what.to_string())?,
        b.trim().parse().with_context(|| what.to_string())?,
    ))
}

fn write_atomic(path: &Path, bytes: &[u8]) -> std::io::Result<()> {
    let tmp = path.with_extension("tmp");
    std::fs::write(&tmp, bytes)?;
    std::fs::rename(&tmp, path)
}

fn append_line(path: &Path, v: &Value) {
    if let Ok(mut f) = std::fs::OpenOptions::new()
        .create(true)
        .append(true)
        .open(path)
    {
        let _ = writeln!(f, "{v}");
    }
}

fn read_scenario(work: Option<&Path>) -> Option<Scenario> {
    let t = std::fs::read_to_string(work?.join("scenario.json")).ok()?;
    serde_json::from_str(&t).ok()
}

fn mmss(t: f64) -> String {
    let s = t.max(0.0) as u64;
    format!("{:02}:{:02}:{:02}", s / 3600, s / 60 % 60, s % 60)
}

/// The event as it goes out (docs/telemetry.md), with the sim time beside the unix time.
fn publish_event(net: &Net, clock: &Clock, device: &str, e: &Event) -> Value {
    let fe = FleetEvent {
        proto: CONTRACT_PROTO,
        device: device.into(),
        t: clock.unix(e.sim_t),
        level: e.level.into(),
        kind: e.kind.into(),
        text: e.text.clone(),
        data: e.data.clone(),
    };
    let mut v = serde_json::to_value(&fe).unwrap();
    v["sim_t"] = json!(round1(e.sim_t));
    net.event_value(&v);
    v
}

fn print_event(device: &str, e: &Event, verbose: bool) {
    let loud = e.level == "warn"
        || e.level == "error"
        || e.kind.starts_with("energy.landed")
        || e.kind.starts_with("human.")
        || e.kind.starts_with("standby.");
    if verbose || loud {
        println!(
            "[{}] {device} {} {}: {}",
            mmss(e.sim_t),
            e.level,
            e.kind,
            e.text
        );
    }
}

/// The step loop shared by the drone and the hub: fixed 0.1 s sim steps on the global grid of the
/// epoch, caught up in batches when the process was late.
struct Stepper {
    clock: Clock,
    k: i64,
}

const MAX_BATCH: i64 = 20;
const MAX_BEHIND: i64 = 50;

impl Stepper {
    fn new(clock: Clock) -> Stepper {
        let k = (clock.sim(unix_now()) / DT).ceil() as i64;
        Stepper { clock, k }
    }
    fn start_t(&self) -> f64 {
        self.k as f64 * DT
    }
    /// The steps due now (their sim times), after sleeping until the next one if none is; and
    /// how many sim seconds were skipped because the process fell far behind.
    fn due(&mut self) -> (Vec<f64>, f64) {
        let now = self.clock.sim(unix_now());
        let due = (now / DT).floor() as i64;
        if due < self.k {
            let wait = self.clock.unix(self.k as f64 * DT) - unix_now();
            std::thread::sleep(Duration::from_secs_f64(wait.clamp(0.0005, 0.05)));
            return (vec![], 0.0);
        }
        let mut skipped = 0.0;
        if due - self.k + 1 > MAX_BEHIND {
            let to = due - MAX_BATCH + 1;
            skipped = (to - self.k) as f64 * DT;
            self.k = to;
        }
        let n = (due - self.k + 1).min(MAX_BATCH);
        let steps = (0..n).map(|i| (self.k + i) as f64 * DT).collect();
        self.k += n;
        (steps, skipped)
    }
}

struct Gossip {
    device: String,
    boot: u64,
    seq: u64,
    clock: Clock,
}

impl Gossip {
    fn envelope(
        &mut self,
        human: bool,
        msg: Option<patrol_core::FleetMsg>,
        hub: Option<brain::wire::HubMsg>,
    ) -> Envelope {
        self.seq += 1;
        Envelope {
            proto: PROTO,
            device: self.device.clone(),
            boot: self.boot,
            seq: self.seq,
            epoch: self.clock.epoch,
            scale: self.clock.scale,
            human,
            msg,
            hub,
        }
    }
}

/// Says on stderr, at most once in ten seconds, that gossip no honest process sends has been dropped: numbers that cannot
/// be a drone's, a device speaking for another one, or more than the queue takes (`Net::shed`). (The other drops — a
/// message twice, the late mail of an old boot — are normal and stay silent; they are counted in `Inbound::dropped`.)
#[derive(Default)]
struct RejectedLog {
    seen: (u32, u32, u32),
    at: f64,
}

impl RejectedLog {
    fn report(&mut self, device: &str, d: &brain::wire::Dropped, shed: u32) {
        let (now, wall) = ((d.invalid, d.foreign, shed), unix_now());
        if now != self.seen && wall - self.at >= 10.0 {
            eprintln!(
                "{device}: dropped {} gossip message(s) with impossible numbers, {} that spoke for another device and {} that did not fit the queue",
                now.0 - self.seen.0,
                now.1 - self.seen.1,
                now.2 - self.seen.2
            );
            self.seen = now;
            self.at = wall;
        }
    }
}

fn main() {
    if let Err(e) = run() {
        eprintln!("brain: {e:#}");
        std::process::exit(1);
    }
}

fn run() -> Result<()> {
    let cli = Cli::parse();
    // SAFETY: `signal` takes a signal number and a handler address and touches no memory of ours. `on_signal` is an
    // `extern "C" fn(c_int)` that only stores to an atomic (async-signal-safe), which is what `sighandler_t` stands for
    // here. This runs once, first in `run`, before any thread of the brain exists, so no other thread is racing the
    // handler table.
    unsafe {
        libc::signal(libc::SIGTERM, on_signal as *const () as libc::sighandler_t);
        // A process started in the background of a script inherits SIGINT ignored: Ctrl-C on the
        // script's terminal then stops the watcher, not the swarm.
        if libc::signal(libc::SIGINT, libc::SIG_IGN) != libc::SIG_IGN {
            libc::signal(libc::SIGINT, on_signal as *const () as libc::sighandler_t);
        }
    }
    let toml = read_brain_toml(Path::new("brain.toml"))?;
    let scale = cli.time_scale.or(toml.time_scale).unwrap_or(1.0);
    if !(scale > 0.0 && scale.is_finite()) {
        bail!("--time-scale must be > 0");
    }
    let clock = Clock {
        epoch: cli.epoch.unwrap_or_else(unix_now),
        scale,
    };
    let site =
        twin::load_site(&cli.site).map_err(|e| anyhow!("site {}: {e}", cli.site.display()))?;
    let (d0, d1) = pair(&cli.net_delay, "--net-delay")?;
    let rii_name = std::env::var("RII_NAME").ok();

    match cli.role {
        Role::Drone => {
            let id = cli
                .id
                .or_else(|| {
                    std::env::var("RII_INDEX")
                        .ok()
                        .and_then(|s| s.parse().ok())
                        .filter(|i| *i > 0)
                })
                .or_else(|| rii_name.as_deref().and_then(drone_id))
                .context("which drone? --id N (or RII_INDEX)")?;
            let id = drone_number(id)?;
            let port = cli
                .mesh_base
                .map(|b| mesh_port(b, 10 + id as usize))
                .transpose()?;
            let net = net_cfg(&cli, &site, port, (d0, d1), id as u64, &drone_name(id))?;
            run_drone(&cli, toml, clock, site, id, net)
        }
        Role::Hub => {
            let name = cli
                .hub
                .clone()
                .or_else(|| {
                    rii_name
                        .as_deref()
                        .and_then(|n| n.strip_prefix("hub-"))
                        .map(str::to_string)
                })
                .context("which hub? --hub NAME (or RII_NAME=hub-NAME)")?;
            let h = site.hubs.iter().find(|h| h.name == name).with_context(|| {
                format!(
                    "no hub '{name}' in the site (there are: {})",
                    site.hubs
                        .iter()
                        .map(|h| h.name.as_str())
                        .collect::<Vec<_>>()
                        .join(", ")
                )
            })?;
            let port = cli
                .mesh_base
                .map(|b| mesh_port(b, 1 + h.id as usize))
                .transpose()?;
            let net = net_cfg(
                &cli,
                &site,
                port,
                (d0, d1),
                100 + h.id as u64,
                &hub_name(&h.name),
            )?;
            run_hub(&cli, clock, site.clone(), h.id, net)
        }
        Role::Watch => {
            let net = net_cfg(&cli, &site, None, (0.0, 0.0), 0, rii_tls::UI)?;
            run_watch(&cli, site, net)
        }
        Role::Control => {
            let id = drone_number(cli.id.context("which drone? --id N")?)?;
            let human = cli.human.context(
                "--human true (a person takes the drone) or --human false (gives it back)",
            )?;
            let net = net_cfg(&cli, &site, None, (0.0, 0.0), 0, rii_tls::OPERATOR)?;
            let session = brain::net::session(&net)?;
            // Peers are connected in the background: give them a moment before the one put.
            std::thread::sleep(Duration::from_millis(800));
            let key = control_key(&cli.prefix, &drone_name(id));
            session
                .put(&key, json!({ "human": human }).to_string())
                .wait()
                .map_err(|e| anyhow!("put {key}: {e}"))?;
            session.close().wait().map_err(|e| anyhow!("close: {e}"))?;
            println!(
                "{key}: {}",
                if human {
                    "a person flies it"
                } else {
                    "given back to the brain"
                }
            );
            Ok(())
        }
    }
}

/// `brain.toml` in the working directory: no file means the defaults, but a file that cannot be read (no permission,
/// not UTF-8, a directory) or parsed is an error: silently falling back would change the logic and the time scale.
fn read_brain_toml(path: &Path) -> Result<BrainToml> {
    match std::fs::read_to_string(path) {
        Ok(t) => toml::from_str(&t).with_context(|| path.display().to_string()),
        Err(e) if e.kind() == std::io::ErrorKind::NotFound => Ok(BrainToml::default()),
        Err(e) => Err(e).with_context(|| path.display().to_string()),
    }
}

/// A drone's number: drones are d1, d2, … (PX4's onboard port is 14540 + id − 1, so 0 would be a port that is not one of theirs).
fn drone_number(id: u8) -> Result<u8> {
    if id == 0 {
        bail!("--id must be 1 or more: the drones are d1, d2, …");
    }
    Ok(id)
}

/// The port of slot `slot` of the local mesh above `base` (hubs at +1.., drones at +11..).
fn mesh_port(base: u16, slot: usize) -> Result<u16> {
    u16::try_from(base as usize + slot)
        .map_err(|_| anyhow!("--mesh-base {base} is too high: its slot +{slot} is past port 65535"))
}

/// `me`: the name in this process's certificate (the device's name; `operator` for `control`, `ui` for `watch`).
fn net_cfg(
    cli: &Cli,
    site: &patrol_core::Site,
    port: Option<u16>,
    delay: (f64, f64),
    salt: u64,
    me: &str,
) -> Result<NetCfg> {
    if let Some(b) = cli.mesh_base {
        // The mesh takes hubs at BASE+1.., drones at BASE+11..: the last of them must still be a port number.
        mesh_port(b, site.hubs.len())?;
        mesh_port(b, 10 + cli.drones)?;
    }
    let (mut listen, mut connect) = match cli.mesh_base {
        Some(b) => local_mesh_over(
            brain::net::scheme(cli.tls_dir.is_some()),
            b,
            site.hubs.len(),
            cli.drones,
            port,
        ),
        None => (vec![], vec![]),
    };
    listen.extend(cli.listen.iter().cloned());
    connect.extend(cli.connect.iter().cloned());
    let tls = match &cli.tls_dir {
        None => None,
        Some(dir) => {
            let t =
                rii_tls::Tls::load(dir, me).with_context(|| format!("the certificate of {me}"))?;
            let hubs: Vec<String> = site.hubs.iter().map(|h| hub_name(&h.name)).collect();
            // Who the other devices are: only the brains of the fleet publish (the `watch` and `control` roles hold no access control of their own).
            let devices = if rii_tls::is_role(me) {
                vec![]
            } else {
                hubs.iter()
                    .cloned()
                    .chain((1..=cli.drones).map(|i| drone_name(i as u8)))
                    .collect()
            };
            Some(NetTls {
                files: t.files(),
                devices,
                hubs,
                prefix: cli.prefix.clone(),
            })
        }
    };
    Ok(NetCfg {
        listen,
        connect,
        config: cli.zenoh_config.clone(),
        open: cli.zenoh_open,
        loss: cli.net_loss,
        delay,
        seed: cli.seed.unwrap_or(1) ^ (salt << 32),
        tls,
    })
}

fn run_drone(
    cli: &Cli,
    toml: BrainToml,
    clock: Clock,
    site: Arc<patrol_core::Site>,
    id: u8,
    netcfg: NetCfg,
) -> Result<()> {
    let device = drone_name(id);
    let logic_s = cli
        .logic
        .clone()
        .or(toml.logic)
        .unwrap_or_else(|| "v2".into());
    let logic = Logic::parse(&logic_s)
        .with_context(|| format!("unknown logic '{logic_s}' (v1, v2, v3, v4)"))?;
    let work = cli.work.clone();
    if let Some(w) = &work {
        std::fs::create_dir_all(w).with_context(|| format!("{}", w.display()))?;
        let _ = std::fs::remove_file(w.join("health.json"));
    }
    let scenario = read_scenario(work.as_deref());
    let weather = |sc: Option<&Scenario>| -> Result<([f64; 2], f64)> {
        let wind = match &cli.wind {
            Some(w) => {
                let (x, y) = pair(w, "--wind")?;
                [x, y]
            }
            None => sc.map_or([0.0, 0.0], |s| s.wind),
        };
        Ok((wind, cli.gust.or(sc.map(|s| s.gust)).unwrap_or(0.0)))
    };
    let (wind, gust) = weather(scenario.as_ref())?;
    let seed = cli.seed.or(scenario.as_ref().map(|s| s.seed)).unwrap_or(1);
    let mut params = Params::default();
    if let Some(a) = cli.agl.or(toml.agl) {
        if !(20.0..=300.0).contains(&a) {
            bail!("agl {a} m is outside 20..300");
        }
        params.agl = a;
    }
    if let Some(c) = toml.charge_to {
        if !(0.3..=1.0).contains(&c) {
            bail!("charge_to {c} is outside 0.3..1.0");
        }
        params.charge_to = c;
    }
    if let Some(s) = toml.stagger_s {
        if !(0.0..=600.0).contains(&s) {
            bail!("stagger_s {s} is outside 0..600");
        }
        params.stagger_s = s;
    }
    // A toml charge time is this drone's own timer (the hub's would charge to full by its own, longer clock).
    let own_charge = toml.charge_s.is_some();
    let charge_s = toml.charge_s.unwrap_or(cli.charge_s);
    let min_agl = cli.min_agl;
    let profile = toml.profile.clone();
    let backend: &'static str = match cli.backend {
        Backend::Kinematic => "kinematic",
        Backend::Px4 => "px4",
    };
    let vehicle_path = work.as_ref().map(|w| w.join("vehicle.json"));
    if cli.fresh {
        if let Some(p) = &vehicle_path {
            let _ = std::fs::remove_file(p);
        }
    }
    let vehicle: Box<dyn Vehicle> = match cli.backend {
        Backend::Kinematic => Box::new(Kinematic::new(
            site.clone(),
            params.clone(),
            id,
            wind,
            gust,
            seed,
            charge_s,
            vehicle_path.clone(),
        )?),
        Backend::Px4 => {
            if (clock.scale - 1.0).abs() > 1e-9 {
                bail!("the px4 backend flies in real time: use --time-scale 1");
            }
            // PX4 on this machine sends from 127.0.0.1; the MAVLink link has no authentication, so it listens on loopback
            // unless --px4-open says PX4 is somewhere else.
            let host = if cli.px4_open { "0.0.0.0" } else { "127.0.0.1" };
            let url = cli
                .px4
                .clone()
                .unwrap_or_else(|| format!("udpin:{host}:{}", 14540 + id as u32 - 1));
            let mut bay = Bay::load(&cli.bay, cli.px4_spawn_pad.as_deref())?;
            // The site's frame (the patrol square) and the world's frame (the whole world) differ in bc: the hub
            // named in both files fixes the offset.
            let h = site.hubs.first().context("the site has no hub")?;
            bay.align_site(&h.name, h.x, h.y)?;
            let (rx, tx) = udp_link(&url, id)?;
            println!(
                "{device}: px4 backend on {url}, PX4 system {id}, spawn pad top {:.2} m",
                bay.spawn_top
            );
            let cfg = Px4Cfg {
                params: params.clone(),
                bay,
                charge_s,
                min_agl,
                battery_from_px4: cli.px4_battery,
                target_system: id,
                link_timeout_s: 3.0,
                pos_timeout_s: 3.0,
            };
            Box::new(Px4::new(cfg, site.clone(), id, rx, tx, monotonic()))
        }
    };

    let mut net = Net::open(&netcfg, &cli.prefix, &device, clock.scale)?;
    net.serve_site(site_json(&cli.site, &site)?)?;
    let mut stepper = Stepper::new(clock);
    let start_t = stepper.start_t();
    let cfg = DroneCfg {
        id,
        logic,
        params: params.clone(),
        wind,
        circle_s: 60.0,
        hub_charging: cli.charge == Charge::Auto && !own_charge,
        start_t,
        release: cli.release.clone().filter(|r| !r.is_empty()),
        backend,
        profile: profile.clone(),
    };
    let mut core = DroneCore::new(cfg, site.clone(), vehicle, cli.initial_age);
    core.live = brain::params::Live::new(
        rii_proto::params::Envelope::read(&std::env::current_dir().unwrap_or_default()),
        &params,
        min_agl,
        charge_s,
    );
    let mut live_files = work.as_ref().map(|w| brain::params::Files::new(w));
    let boot = (unix_now() * 1e6) as u64;
    let mut gate = Inbound::new(&device, boot, clock.epoch, clock.scale);
    let mut gossip = Gossip {
        device: device.clone(),
        boot,
        seq: 0,
        clock,
    };
    let models = match (&cli.model, &cli.rii_root) {
        (Some(p), _) => ModelSource::File(p.clone()),
        (None, Some(r)) => ModelSource::RiiRoot(r.clone()),
        _ => ModelSource::None,
    };
    println!(
        "brain {device}: logic {}, backend {backend}{}, time x{}, wind ({:.1}, {:.1}) gust {gust}, zenoh listen [{}] connect [{}]{}",
        logic.as_str(),
        profile.as_deref().map_or(String::new(), |p| format!(", {p} PROFILE (agl {} m, charge to {:.0}% in {charge_s} s, stagger {} s)", params.agl, params.charge_to * 100.0, params.stagger_s)),
        clock.scale,
        wind[0],
        wind[1],
        netcfg.listen.join(" "),
        netcfg.connect.join(" "),
        if netcfg.loss > 0.0 || netcfg.delay.1 > 0.0 { format!(", injected loss {} delay {:?} s", netcfg.loss, netcfg.delay) } else { String::new() }
    );

    let mut last_tel = 0.0f64;
    let mut last_t = start_t;
    // Stand-down is a file in the work folder (`standby`): it survives a restart of the brain, so a drone that was
    // called home stays on its pad when rii switches its release. Polled once a second.
    let standby_file = work.as_ref().map(|w| w.join("standby"));
    let mut last_standby_poll = f64::NEG_INFINITY;
    if standby_file.as_ref().is_some_and(|f| f.exists()) {
        core.live.file_standby = true;
        core.refresh_standby(start_t);
    }
    if let Some(f) = live_files.as_mut() {
        f.start(&mut core, start_t);
    }
    // The same for a drone handed to a person by hand (`human`): a file, polled once a second, read before the first step.
    let human_file = work.as_ref().map(|w| w.join("human"));
    let mut last_human: Option<bool> = None;
    if let Some(f) = &human_file {
        if f.exists() {
            core.vehicle.set_human(true);
            last_human = Some(true);
        }
    }
    let mut docked: Option<bool> = None;
    let mut last_rec = Value::Null;
    let mut garbage_seen = 0u32;
    let mut rejected = RejectedLog::default();
    while !stopped() {
        let (steps, skipped) = stepper.due();
        if skipped > 0.0 {
            eprintln!("{device}: fell {skipped:.1} sim s behind; skipped them (the machine is too slow for x{})", clock.scale);
        }
        if !steps.is_empty() {
            let mut inbox: Vec<Envelope> = net
                .take_due()
                .into_iter()
                .filter_map(|e| gate.accept(e))
                .collect();
            if let Some(h) = net.take_control() {
                core.vehicle.set_human(h);
            }
            if let Some(f) = &standby_file {
                let wall = unix_now();
                if wall - last_standby_poll >= 1.0 {
                    last_standby_poll = wall;
                    core.live.file_standby = f.exists();
                    core.refresh_standby(last_t);
                }
            }
            if let Some(f) = &human_file {
                let want = f.exists();
                if last_human != Some(want) && (last_human.is_some() || want) {
                    core.vehicle.set_human(want);
                }
                last_human = Some(want);
            }
            if let Some(f) = live_files.as_mut() {
                f.poll(&mut core, last_t, unix_now());
            }
            let mut latest = None;
            for t in steps {
                last_t = t;
                let out = core.tick(t, DT, std::mem::take(&mut inbox));
                if core.took_off {
                    // The model and the light current at take-off fly this sortie.
                    let sc = read_scenario(work.as_deref());
                    if cli.wind.is_none() && sc.is_some() {
                        let (w, g) = weather(sc.as_ref())?;
                        core.cfg.wind = w;
                        core.vehicle.set_weather(w, g);
                    }
                    let light = cli
                        .light
                        .clone()
                        .or(sc.as_ref().map(|s| s.light.clone()))
                        .unwrap_or_default();
                    match models.current() {
                        Ok(Some((mid, model))) => {
                            // Known limit: a new Emulated for each take-off, from the same seed (the scenario's, or --seed) and
                            // drone number: every sortie of a process meets the same boats and the same random draws, and a
                            // sortie does not continue the stream of the one before.
                            let det = twin::Light::parse(&light).map(|l| {
                                let minutes = sc.as_ref().map_or(30.0, |s| s.minutes);
                                Box::new(Emulated::new(
                                    &model,
                                    l,
                                    site.clone(),
                                    sc.as_ref().map_or(seed, |s| s.seed),
                                    id,
                                    params.swath,
                                    minutes * 60.0,
                                ))
                                    as Box<dyn brain::detector::Detector>
                            });
                            core.arm(Some(mid), det);
                        }
                        Ok(None) => core.arm(None, None),
                        Err(e) => {
                            eprintln!("{device}: the model cannot be read ({e}); flying without a detector");
                            core.arm(None, None);
                        }
                    }
                }
                if let Some(m) = out.into_iter().last() {
                    latest = Some(m);
                }
                // The state log, exact to the step (the tests read it).
                if let Some(w) = &work {
                    let claim = core.brain.claim();
                    let rec = json!({"phase": core.brain.phase().as_str(), "sector": claim.map(|c| c.sector), "owned": claim.is_some_and(|c| c.owned), "landed": core.state().landed.is_some(), "lost": core.lost, "human": core.human()});
                    if rec != last_rec {
                        last_rec = rec.clone();
                        let mut r = rec;
                        r["t"] = json!(unix_now());
                        r["sim_t"] = json!(brain::round3(t));
                        r["battery"] = json!(brain::round3(core.state().battery));
                        append_line(&w.join("state.jsonl"), &r);
                    }
                }
            }
            if let Some(m) = latest {
                let e = gossip.envelope(core.human(), Some(m), None);
                net.gossip(&e);
            }
            let g = *net.garbage.lock().unwrap();
            if g > garbage_seen {
                eprintln!(
                    "{device}: {} gossip message(s) were not of the schema",
                    g - garbage_seen
                );
                garbage_seen = g;
            }
            rejected.report(&device, &gate.dropped, net.shed.load(Ordering::Relaxed));

            // Events, sorties, the pad, the state log.
            for e in std::mem::take(&mut core.events) {
                let v = publish_event(&net, &clock, &device, &e);
                if let Some(w) = &work {
                    append_line(&w.join("events.jsonl"), &v);
                }
                print_event(&device, &e, cli.verbose);
            }
            for mut h in std::mem::take(&mut core.reports) {
                h.at = unix_now();
                write_health(work.as_deref(), &h);
                println!(
                    "{device}: sortie {} reported: landing charge {:?} · way home off by {:?} · airborne min {:?} · conflicts {:?} s · sector age p95 {:?} · model {:?}",
                    h.sortie, h.numbers["min_landing_charge"], h.numbers["return_cost_error"], h.numbers["airborne_min"], h.numbers["auction_conflicts"], h.numbers["sector_age_p95"], h.model
                );
            }
            let st = core.state().clone();
            // Docked = standing on a pad AND the brain holds it there (Charging): a drone that has begun to take off is still
            // "on the ground" for PX4 (armed on the pad), but rii must not switch its release under it (a false red).
            let on_pad = st.landed.is_some()
                && !core.lost
                && core.brain.phase() == patrol_core::Phase::Charging;
            if docked != Some(on_pad) {
                docked = Some(on_pad);
                if let Some(w) = &work {
                    let _ = write_atomic(&w.join("docked"), if on_pad { b"1" } else { b"0" });
                }
            }
        }
        let wall = unix_now();
        if wall - last_tel >= 0.5 {
            last_tel = wall;
            let mut v = core.telemetry();
            v["t"] = json!(wall);
            v["sim_t"] = json!(round1(last_t));
            net.telemetry(&v);
        }
    }

    // SIGTERM: keep the vehicle for the next start, say OFFLINE, go.
    if let Err(e) = core.vehicle.save() {
        eprintln!("{device}: cannot save the vehicle: {e:#}");
    }
    let mut v = core.telemetry();
    v["state"] = json!("OFFLINE");
    v["t"] = json!(unix_now());
    v["sim_t"] = json!(round1(last_t));
    net.telemetry(&v);
    println!(
        "brain {device}: stopped (phase {}, battery {:.0}%)",
        core.brain.phase().as_str(),
        core.state().battery * 100.0
    );
    std::thread::sleep(Duration::from_millis(50));
    std::process::exit(0);
}

fn write_health(work: Option<&Path>, h: &Health) {
    let Some(w) = work else { return };
    if write_atomic(
        &w.join("health.json"),
        rii_proto::to_json_pretty(h).as_bytes(),
    )
    .is_err()
    {
        eprintln!("brain: cannot write health.json");
    }
    // A Health is plain data and always has a JSON value; `if let` keeps this a log line, never a panic.
    if let Ok(v) = serde_json::to_value(h) {
        append_line(&w.join("health.jsonl"), &v);
    }
}

fn run_hub(
    cli: &Cli,
    clock: Clock,
    site: Arc<patrol_core::Site>,
    hub: u8,
    netcfg: NetCfg,
) -> Result<()> {
    let device = hub_name(&site.hub(hub).name);
    let mut net = Net::open(&netcfg, &cli.prefix, &device, clock.scale)?;
    net.serve_site(site_json(&cli.site, &site)?)?;
    let mut core = HubCore::new(&site, hub, cli.charge_s, Params::default());
    let mut stepper = Stepper::new(clock);
    let boot = (unix_now() * 1e6) as u64;
    let mut gate = Inbound::new(&device, boot, clock.epoch, clock.scale);
    let mut gossip = Gossip {
        device: device.clone(),
        boot,
        seq: 0,
        clock,
    };
    println!(
        "brain {device}: {} pads, charge {} s, time x{}, zenoh listen [{}] connect [{}]",
        site.hub(hub).pads,
        cli.charge_s,
        clock.scale,
        netcfg.listen.join(" "),
        netcfg.connect.join(" ")
    );
    let cache_dir = cli.rii_root.as_ref().map(|r| r.join("releases"));
    let mut last_tel = 0.0f64;
    let mut rejected = RejectedLog::default();
    while !stopped() {
        let (steps, _) = stepper.due();
        if !steps.is_empty() {
            let mut inbox: Vec<Envelope> = net
                .take_due()
                .into_iter()
                .filter_map(|e| gate.accept(e))
                .collect();
            rejected.report(&device, &gate.dropped, net.shed.load(Ordering::Relaxed));
            let mut latest = None;
            for t in steps {
                if let Some(m) = core.tick(t, std::mem::take(&mut inbox)) {
                    latest = Some(m);
                }
            }
            if let Some(m) = latest {
                let e = gossip.envelope(false, None, Some(m));
                net.gossip(&e);
            }
            for e in std::mem::take(&mut core.events) {
                publish_event(&net, &clock, &device, &e);
                print_event(&device, &e, cli.verbose);
            }
        }
        let wall = unix_now();
        if wall - last_tel >= 0.5 {
            last_tel = wall;
            let cache: Vec<String> = cache_dir
                .as_ref()
                .and_then(|d| std::fs::read_dir(d).ok())
                .map(|r| {
                    r.filter_map(|e| e.ok())
                        .map(|e| e.file_name().to_string_lossy().to_string())
                        .collect()
                })
                .unwrap_or_default();
            let mut v = core.telemetry(&cache);
            v["t"] = json!(wall);
            v["sim_t"] = json!(round1(stepper.k as f64 * DT - DT));
            net.telemetry(&v);
        }
    }
    println!("brain {device}: stopped");
    std::process::exit(0);
}

/// What the watcher keeps of every device.
#[derive(Default)]
struct Watched {
    tel: BTreeMap<String, Value>,
    min_landing: BTreeMap<String, f64>,
    landings: BTreeMap<String, u32>,
    empty: Vec<String>,
    events: BTreeMap<String, u32>,
    lines: Vec<String>,
    took_over: u32,
}

/// Telemetry goes out twice a second: a drone silent for this many wall seconds counts as gone.
const SILENT_AFTER_S: f64 = 5.0;

/// Whether a telemetry record is recent enough to be believed at wall time `now_s` (its `t` is the sender's unix time).
fn is_live(v: &Value, now_s: f64) -> bool {
    v["t"].as_f64().is_some_and(|t| now_s - t < SILENT_AFTER_S)
}

fn run_watch(cli: &Cli, site: Arc<patrol_core::Site>, netcfg: NetCfg) -> Result<()> {
    let session = brain::net::session(&netcfg)?;
    let w = Arc::new(Mutex::new(Watched::default()));
    let w1 = w.clone();
    let _tel = session
        .declare_subscriber(format!("{}/telemetry/*", cli.prefix))
        .callback(move |s| {
            if let Some(v) = s
                .payload()
                .try_to_string()
                .ok()
                .and_then(|t| serde_json::from_str::<Value>(&t).ok())
            {
                if let Some(d) = v["device"].as_str() {
                    w1.lock().unwrap().tel.insert(d.to_string(), v);
                }
            }
        })
        .wait()
        .map_err(|e| anyhow!("zenoh: {e}"))?;
    let w2 = w.clone();
    let _ev = session
        .declare_subscriber(format!("{}/event/*", cli.prefix))
        .callback(move |s| {
            let Some(v) = s
                .payload()
                .try_to_string()
                .ok()
                .and_then(|t| serde_json::from_str::<Value>(&t).ok())
            else {
                return;
            };
            let (dev, kind, level) = (
                v["device"].as_str().unwrap_or("?").to_string(),
                v["kind"].as_str().unwrap_or("").to_string(),
                v["level"].as_str().unwrap_or(""),
            );
            let mut w = w2.lock().unwrap();
            *w.events.entry(kind.clone()).or_default() += 1;
            match kind.as_str() {
                "energy.landed" => {
                    let b = v["data"]["battery"].as_f64().unwrap_or(0.0);
                    let m = w.min_landing.entry(dev.clone()).or_insert(1.0);
                    *m = m.min(b);
                    *w.landings.entry(dev.clone()).or_default() += 1;
                }
                "energy.empty" => w.empty.push(dev.clone()),
                "human.took_over" => w.took_over += 1,
                _ => {}
            }
            if (level == "warn" || level == "error" || kind.starts_with("human."))
                && kind != "detect.alarm"
            {
                let t = v["sim_t"].as_f64().map(mmss).unwrap_or_default();
                w.lines.push(format!(
                    "  [{t}] {dev} {level} {kind}: {}",
                    v["text"].as_str().unwrap_or("")
                ));
            }
        })
        .wait()
        .map_err(|e| anyhow!("zenoh: {e}"))?;

    let hubs: Vec<String> = site.hubs.iter().map(|h| hub_name(&h.name)).collect();
    let mut airborne_min: Option<usize> = None;
    let mut conflicts = 0u32;
    let mut samples = 0u32;
    let mut first_sim: Option<f64> = None;
    println!(
        "watching {}/telemetry/* and {}/event/* (Ctrl-C stops the watcher, not the swarm)",
        cli.prefix, cli.prefix
    );
    while !stopped() {
        std::thread::sleep(Duration::from_secs(1));
        let mut w = w.lock().unwrap();
        for l in std::mem::take(&mut w.lines) {
            println!("{l}");
        }
        let drones: Vec<&Value> = w.tel.values().filter(|v| v["kind"] == "drone").collect();
        if drones.is_empty() {
            println!("waiting for telemetry…");
            continue;
        }
        let sim = drones
            .iter()
            .filter_map(|v| v["sim_t"].as_f64())
            .fold(0.0, f64::max);
        let first = *first_sim.get_or_insert(sim);
        let now_s = unix_now();
        // A drone that has stopped talking (dead, or its process gone) is not in the air and owns nothing any more, whatever
        // its last telemetry said.
        let air = drones
            .iter()
            .filter(|v| is_live(v, now_s) && v["airborne"] == true)
            .count();
        let mut owners: BTreeMap<u64, u32> = BTreeMap::new();
        for v in &drones {
            if is_live(v, now_s) && v["sector_owned"] == true && v["state"] != "OFFLINE" {
                if let Some(s) = v["sector"].as_u64() {
                    *owners.entry(s).or_default() += 1;
                }
            }
        }
        let clash = owners.values().any(|n| *n > 1);
        samples += 1;
        conflicts += clash as u32;
        if sim - first >= 60.0 {
            airborne_min = Some(airborne_min.map_or(air, |m| m.min(air)));
        }
        let mut line = format!("T+{}", mmss(sim));
        for v in &drones {
            let state = v["state"].as_str().unwrap_or("?");
            let short = match state {
                "CHARGING" => "CHG",
                "TAKEOFF" => "TKO",
                "TRANSIT" => "TRN",
                "PATROL" => "PAT",
                "HANDOVER" => "HND",
                "RETURN" => "RTN",
                "INSPECT" => "INS",
                "MANUAL" => "MAN",
                "OFFLINE" => "OFF",
                s => s,
            };
            let sec = match (v["sector"].as_u64(), v["sector_owned"] == true) {
                (Some(s), true) => format!(" s{s}"),
                (Some(s), false) => format!(" s{s}?"),
                _ => String::new(),
            };
            let fresh = is_live(v, now_s);
            line += &format!(
                " | {} {short}{sec} {:.0}%{}",
                v["device"].as_str().unwrap_or("?"),
                v["battery"].as_f64().unwrap_or(0.0) * 100.0,
                if fresh { "" } else { " (silent)" }
            );
        }
        line += &format!(" | air {air}");
        for h in &hubs {
            if let Some(v) = w.tel.get(h) {
                let pads = v["pads"].as_array().cloned().unwrap_or_default();
                let used = pads.iter().filter(|p| !p["occupied_by"].is_null()).count();
                line += &format!(" | {} {used}/{}", h.trim_start_matches("hub-"), pads.len());
            }
        }
        if clash {
            line += " | TWO OWNERS";
        }
        println!("{line}");
        if let Some(m) = cli.minutes {
            if sim >= m * 60.0 {
                println!("── after {} sim minutes ──", m);
                for v in &drones {
                    let d = v["device"].as_str().unwrap_or("?");
                    println!(
                        "{d}: {} sorties, landings {}, lowest landing charge {}, detections {}, false alarms {}{}",
                        v["sorties"].as_u64().unwrap_or(0),
                        w.landings.get(d).copied().unwrap_or(0),
                        w.min_landing.get(d).map_or("—".into(), |b| format!("{:.0}%", b * 100.0)),
                        v["detections"].as_u64().unwrap_or(0),
                        v["false_alarms"].as_u64().unwrap_or(0),
                        if v["lost"] == true { ", LOST (battery empty)" } else { "" }
                    );
                }
                println!(
                    "airborne min after the first minute: {} · samples with two owners of one sector: {conflicts} of {samples} · empty batteries: {} · people took over: {}",
                    airborne_min.map_or("—".into(), |a| a.to_string()),
                    w.empty.len(),
                    w.took_over
                );
                let kinds: Vec<String> = w.events.iter().map(|(k, n)| format!("{k} {n}")).collect();
                println!("events: {}", kinds.join(" · "));
                break;
            }
        }
    }
    std::process::exit(0);
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn a_silent_drone_is_not_believed_whatever_its_last_telemetry_said() {
        let rec = |t: f64| json!({"kind": "drone", "t": t, "airborne": true, "sector_owned": true});
        assert!(is_live(&rec(100.0), 102.0));
        assert!(
            !is_live(&rec(100.0), 106.0),
            "silent for more than SILENT_AFTER_S"
        );
        assert!(
            !is_live(&json!({"kind": "drone", "airborne": true}), 100.0),
            "no time stamp, no belief"
        );
    }

    #[test]
    fn a_brain_toml_that_is_missing_means_defaults_but_one_that_cannot_be_read_is_an_error() {
        let dir = std::env::temp_dir().join(format!("brain-toml-{}", std::process::id()));
        std::fs::create_dir_all(&dir).unwrap();
        assert!(
            read_brain_toml(&dir.join("absent.toml"))
                .unwrap()
                .logic
                .is_none(),
            "no file: the defaults"
        );
        std::fs::write(dir.join("ok.toml"), "logic = \"v3\"\ntime_scale = 2.0\n").unwrap();
        let t = read_brain_toml(&dir.join("ok.toml")).unwrap();
        assert_eq!((t.logic.as_deref(), t.time_scale), (Some("v3"), Some(2.0)));
        std::fs::write(dir.join("bad.toml"), "logic = [").unwrap();
        assert!(
            read_brain_toml(&dir.join("bad.toml")).is_err(),
            "a file that does not parse"
        );
        std::fs::write(dir.join("latin1.toml"), [b'l', b'o', 0xFF, 0xFE]).unwrap();
        assert!(
            read_brain_toml(&dir.join("latin1.toml")).is_err(),
            "a file that is not UTF-8"
        );
        std::fs::create_dir_all(dir.join("dir.toml")).unwrap();
        assert!(
            read_brain_toml(&dir.join("dir.toml")).is_err(),
            "something that is not a file"
        );
        let _ = std::fs::remove_dir_all(&dir);
    }

    #[test]
    fn drone_zero_and_a_mesh_past_the_last_port_are_refused() {
        assert!(drone_number(0).is_err());
        assert_eq!(drone_number(1).unwrap(), 1);
        assert_eq!(drone_number(255).unwrap(), 255);
        assert_eq!(mesh_port(7740, 11).unwrap(), 7751);
        assert_eq!(mesh_port(65_000, 535).unwrap(), 65_535);
        assert!(mesh_port(65_000, 536).is_err());
        assert!(
            mesh_port(65_535, 10 + 255).is_err(),
            "base + 10 + id must not wrap"
        );
    }
}
