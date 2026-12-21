//! The page's terminal: `rii …` and nothing else. No shell — the line is split into words here and
//! handed to the rii binary as its arguments, after an allow-list of subcommands, flags and values:
//! project and model paths must lie inside the repository, devices must be in fleet.toml, and the
//! flags that would run another program or point rii elsewhere (`--twin`, `--fleet`, `--site`,
//! `forward`) are refused. One change to the fleet at a time; its output streams to every open page.

use crate::bus::{entry, now, Bus};
use serde_json::json;
use std::collections::BTreeMap;
use std::path::{Component, Path, PathBuf};
use std::process::Stdio;
use std::sync::atomic::{AtomicU64, Ordering};
use std::sync::{Arc, Mutex};
use tokio::io::{AsyncRead, AsyncReadExt};

pub struct Preset {
    pub id: &'static str,
    pub group: &'static str,
    pub label: &'static str,
    /// The rii arguments, word for word as scripts/demo-three.sh runs them.
    pub line: &'static str,
    /// The verdict demo-three expects.
    pub expect: Option<&'static str>,
    /// `direct` (`rii run`: straight onto the drones, no hubs, no waves) or `rollout` (through the hubs, canary first, rollback).
    pub kind: &'static str,
    /// One sentence for the tooltip, beyond the command itself.
    pub tip: &'static str,
    /// A fixed server-side action (an id of LIVE) the button runs instead of the one rii line (the set-up's safe sequence).
    pub action: Option<&'static str>,
}

/// Which mission control this is. The local one drives six local agents with the real brain on kinematic bodies; the box one drives the
/// agents of the box, whose payload is the real brain flying PX4 in Gazebo. Each offers only its own presets.
#[derive(Clone, Copy, Debug, PartialEq, Eq, clap::ValueEnum)]
pub enum Profile {
    Local,
    Box,
}

impl Profile {
    pub fn name(self) -> &'static str {
        match self {
            Profile::Local => "local",
            Profile::Box => "box",
        }
    }

    pub fn presets(self) -> &'static [Preset] {
        match self {
            Profile::Local => PRESETS,
            Profile::Box => BOX_PRESETS,
        }
    }
}

const D: &str = "direct";
const R: &str = "rollout";

/// The demo's steps (scripts/demo-three.sh), in its order.
pub const PRESETS: &[Preset] = &[
    Preset { id: "setup", group: "Set-up", label: "brain v1 on every drone", line: "run payloads/brain-v1 --node d1 --node d2 --node d3 --node d4", expect: None, kind: D, tip: "Brain v1 straight onto all four drones, no hubs and no waves; takes about a second.", action: None },
    Preset { id: "code-v2", group: "Brain code", label: "brain v2", line: "rollout payloads/brain-v2 --waves 1,3", expect: Some("GREEN"), kind: R, tip: "Brain v2 through the hubs, canary d1 first then d2-d4, pre-flight in the twin; expect GREEN; measured 1-2 min on a laptop (longer when it is busy).", action: None },
    Preset { id: "code-v3", group: "Brain code", label: "brain v3 (no wind on the way home)", line: "rollout payloads/brain-v3 --waves 1,3", expect: Some("RED-PREFLIGHT"), kind: R, tip: "Brain v3 through the hubs; its pre-flight in the twin fails (no wind on the way home), so nothing is rolled out; measured about 3 s.", action: None },
    Preset { id: "model-good", group: "Model weights (on v2)", label: "boat-good", line: "rollout payloads/brain-v2 --model payloads/models/boat-good.toml --waves 1,3", expect: Some("GREEN"), kind: R, tip: "The good detector model (the manifest payloads/models/boat-good.toml and the network it names), onto v2 through the hubs, canary first; each drone checks the signature and hashes, then installs it beside the old one. Expect GREEN; measured 1-2 min on a laptop (longer when it is busy).", action: None },
    Preset { id: "model-blind", group: "Model weights (on v2)", label: "boat-evening-blind", line: "rollout payloads/brain-v2 --model payloads/models/boat-evening-blind.toml --waves 1,3", expect: Some("ROLLED-BACK"), kind: R, tip: "A detector model that fails in the evening (the manifest payloads/models/boat-evening-blind.toml), through the hubs: the canary goes red and is rolled back; measured 1-2 min on a laptop (longer when it is busy).", action: None },
    Preset { id: "env-131", group: "Environment", label: "onnxruntime 1.31", line: "rollout payloads/perception-ort131 --waves 1,3", expect: Some("GREEN"), kind: R, tip: "A new onnxruntime environment (1.31) through the hubs, canary first; expect GREEN; measured 1-3 min on a laptop (longer when it is busy).", action: None },
    Preset { id: "env-132", group: "Environment", label: "onnxruntime 1.32 (pixi.lock only)", line: "rollout payloads/perception-ort132 --waves 1,3", expect: Some("GREEN"), kind: R, tip: "onnxruntime 1.32 whose environment comes from pixi.lock only, through the hubs; expect GREEN; measured about 1 min on a laptop.", action: None },
    Preset { id: "env-111", group: "Environment", label: "onnxruntime 1.11 (bad lock)", line: "rollout payloads/perception-ort111 --waves 1,3", expect: Some("ROLLED-BACK"), kind: R, tip: "onnxruntime 1.11 (2022) with a bad lock, through the hubs: it cannot load the network (ONNX opset 17), the canary goes red on golden_match and is rolled back; measured 15-60 s on a laptop.", action: None },
];

/// The box's steps, in show order: the DEMO releases (docs/rii.md, "The demo profile: a rollout in ten minutes") on d2, d3, d4
/// (PX4 vehicles 2-4 in Gazebo). Payload paths are relative to the repository root. The releases declare their own waves
/// (`[1, 2]` in their pixi.toml), so no `--waves` here. Durations are the ones measured on the box.
pub const BOX_PRESETS: &[Preset] = &[
    Preset {
        id: "box-setup",
        group: "Set-up",
        label: "A · demo (60 m) on d2 d3 d4",
        line: "run payloads/brain-px4-demo --node d2 --node d3 --node d4",
        expect: None,
        kind: D,
        tip: "Release A straight onto the three drones, no hubs and no waves. `rii run` switches a flying drone at once, so this one button does the safe sequence: `fleet-box.sh home` (waits until every drone is on its pad, 85-100 s), then the rii run, then `fleet-box.sh resume`. About 2 min in all; stops at the first failing step (the drones then stay standing down: use resume patrol).",
        action: Some(SETUP_ID),
    },
    Preset {
        id: "box-high",
        group: "Rollout",
        label: "B · demo-high (75 m)",
        line: "rollout payloads/brain-px4-demo-high --skip-preflight --wind=0,0 --gust 0",
        expect: Some("GREEN"),
        kind: R,
        tip: "Cruise height 75 m instead of 60 m, through the hubs: d2 first, then d3 and d4. Measured 8-11 min (one run 9, another 11): a real sortie per wave. Expected GREEN.",
        action: None,
    },
    Preset {
        id: "box-bad",
        group: "Rollout",
        label: "C · demo-bad (brain exits at start)",
        line: "rollout payloads/brain-px4-demo-bad --skip-preflight --wind=0,0 --gust 0",
        expect: Some("ROLLED-BACK"),
        kind: R,
        tip: "A release whose brain exits at start. The canary d2 goes red after about 2 min and rolls itself back, rolled back and proven in about 5 min; d3 and d4 are never touched. Expected ROLLED-BACK.",
        action: None,
    },
    Preset {
        id: "box-sky",
        group: "Rollout",
        label: "E · demo-sky (150 m, probable red)",
        line: "rollout payloads/brain-px4-demo-sky --skip-preflight --wind=0,0 --gust 0",
        expect: Some("ROLLED-BACK"),
        kind: R,
        tip: "Cruise height 150 m: the drone lands with too little charge (0.171, the gate wants 0.18) and the canary is rolled back. Measured about 7-8.5 min. A PROBABLE red, not a certain one: the margin is thin (130 m passed by 2 points); the exits-at-start release C is the certain one.",
        action: None,
    },
];

/// Id of the set-up sequence among the LIVE actions.
pub const SETUP_ID: &str = "setup-demo";
/// The release the set-up installs, and the drones it goes to.
const SETUP_RUN: [&str; 8] = [
    "run",
    "payloads/brain-px4-demo",
    "--node",
    "d2",
    "--node",
    "d3",
    "--node",
    "d4",
];

/// The LIVE (box) row: fixed actions for the live detector node and the pilot's apps. The page sends only an id;
/// the program and its arguments are built here, from constants (and the one host from RII_BOX), never from the request.
pub struct LiveAction {
    pub id: &'static str,
    pub label: &'static str,
    /// What the button does, in words (tooltip).
    pub tip: &'static str,
    pub what: Kind,
    /// The page must say so (`confirm: true` in the request) before this runs: a second click in the page.
    pub confirm: bool,
}

#[derive(Clone, Copy, Debug)]
pub enum Kind {
    /// `ssh <box> <remote dir>/live/run.sh <args>`: the output comes back to the terminal.
    Box(&'static str),
    /// `open -a QGroundControl`.
    Qgc,
    /// The Rerun viewer on the Mac, connected to the box: a window that outlives the request.
    Rerun,
    /// `scripts/fleet-box.sh <args>` from the repository root (box profile only): the fleet's stand-down and drone 1.
    Fleet(&'static str),
    /// The safe set-up: `fleet-box.sh home`, `rii run <demo release>` on d2 d3 d4, `fleet-box.sh resume` (box profile only).
    Setup,
}

impl Kind {
    /// Whether it can do nothing without the box (`RII_BOX`): only QGroundControl opens on this Mac by itself.
    pub fn needs_box(self) -> bool {
        !matches!(self, Kind::Qgc)
    }

    /// Only the box's own mission control commands the box's drones.
    fn box_only(self) -> bool {
        matches!(self, Kind::Fleet(_) | Kind::Setup)
    }
}

impl LiveAction {
    /// Whether this mission control offers it: the flight commands only on the box's.
    pub fn available(&self, p: Profile) -> bool {
        p == Profile::Box || !self.what.box_only()
    }
}

pub const LIVE: &[LiveAction] = &[
    LiveAction { id: "qgc", label: "QGroundControl", tip: "Opens QGroundControl on this Mac, the ground station. d2, d3, d4 are its vehicles 2, 3, 4; vehicle 1 is a person's. Opens in a few seconds.", what: Kind::Qgc, confirm: false },
    LiveAction { id: "rerun", label: "Live camera (Rerun)", tip: "Opens the Rerun viewer on this Mac, connected to the box: the down camera of drone 1 (the person's) with the live detector's boxes on it. Opens in a few seconds.", what: Kind::Rerun, confirm: false },
    LiveAction { id: "model-none", label: "model none", tip: "Live detector on the box (reads drone 1's camera): no model, so it detects nothing. Takes about 1-2 s.", what: Kind::Box("model none"), confirm: false },
    LiveAction { id: "model-good", label: "model good", tip: "Live detector on the box: the good model (boat-good). Takes about 1-2 s.", what: Kind::Box("model good"), confirm: false },
    LiveAction { id: "model-blind", label: "model blind", tip: "Live detector on the box: the model that is blind in the evening (boat-evening-blind). Takes about 1-2 s.", what: Kind::Box("model blind"), confirm: false },
    LiveAction { id: "light-day", label: "light day", tip: "Sets the light of the simulated world on the box to day. Takes about 1-2 s.", what: Kind::Box("light day"), confirm: false },
    LiveAction { id: "light-evening", label: "light evening", tip: "Sets the light of the simulated world on the box to evening (dusk). Takes about 1-2 s.", what: Kind::Box("light evening"), confirm: false },
    LiveAction { id: "status", label: "live status", tip: "Only looks: asks the box which model and light are on now. The reply corrects the highlighted buttons. Takes about 2 s.", what: Kind::Box("status"), confirm: false },
    LiveAction { id: SETUP_ID, label: "set-up A", tip: "Home, rii run of the demo release on d2 d3 d4, resume.", what: Kind::Setup, confirm: false },
    LiveAction { id: "fleet-home", label: "everyone home", tip: "Calls every drone home: each leaves its sector, lands on its pad and STAYS there until resume patrol. Waits until all are down: 85-100 s (8 min at most). Runs scripts/fleet-box.sh home.", what: Kind::Fleet("home"), confirm: false },
    LiveAction { id: "fleet-resume", label: "resume patrol", tip: "Clears the stand-down: the drones charge and fly again. A second or two. Runs scripts/fleet-box.sh resume.", what: Kind::Fleet("resume"), confirm: false },
    LiveAction { id: "fleet-status", label: "fleet status", tip: "Only looks: the processes on the box and, per drone, release, docked, STANDBY if a stand-down is in force, last state line. Corrects the stand-down chip in the header. Takes about 2 s. Runs scripts/fleet-box.sh status.", what: Kind::Fleet("status"), confirm: false },
    LiveAction { id: "fleet-release-1", label: "give drone 1 to the swarm", tip: "ONLY when drone 1 has landed and is disarmed. The brain of drone 1 then flies it with the others (own pad slot, sector by auction). Never flown on the real box yet. Needs a second click within 5 s. Runs scripts/fleet-box.sh release 1.", what: Kind::Fleet("release 1"), confirm: true },
    LiveAction { id: "fleet-take-1", label: "take drone 1 back", tip: "ONLY when drone 1 has landed and is disarmed: the brain stops commanding it and PX4 goes to Position mode for the pilot. Never flown on the real box yet. Needs a second click within 5 s. Runs scripts/fleet-box.sh take 1.", what: Kind::Fleet("take 1"), confirm: true },
];

pub const LIVE_GROUP: &str = "LIVE (box)";
/// The detector checkout on the Linux machine: a name under its home, or an absolute path. RII_DETECTOR_DIR, as in the
/// detector scripts.
const DEFAULT_DETECTOR_DIR: &str = "rii-detector";

/// The remote path of the live script (the one place the directory is turned into a path).
fn box_run() -> String {
    let d = std::env::var("RII_DETECTOR_DIR")
        .ok()
        .filter(|d| {
            !d.is_empty()
                && d.chars()
                    .all(|c| c.is_ascii_alphanumeric() || "/._-".contains(c))
                && !d.contains("..")
        })
        .unwrap_or_else(|| DEFAULT_DETECTOR_DIR.into());
    format!("{d}/live/run.sh")
}
pub const RERUN_PORT: u16 = 9877;

/// The login of the Linux machine that runs the simulator: RII_BOX (`user@host` or an ssh alias). There is no default: the
/// box actions refuse to run until it is set. Only a plain `[user@]host` is accepted (never an option for ssh).
/// Must be the same as BOX in scripts/fleet-box.sh.
pub fn box_host() -> Option<String> {
    std::env::var("RII_BOX")
        .ok()
        .filter(|h| !h.is_empty() && valid_host(h))
}

const NO_BOX: &str = "no box is set: export RII_BOX=user@host (the Linux machine that runs the simulator) and restart mission control";

fn valid_host(h: &str) -> bool {
    !h.starts_with('-')
        && h.matches('@').count() <= 1
        && h.chars()
            .all(|c| c.is_ascii_alphanumeric() || "@._-".contains(c))
}

/// Program and arguments of one live action, with the box host given.
pub fn live_argv(k: Kind, host: &str) -> (String, Vec<String>) {
    match k {
        Kind::Box(args) => {
            let mut v: Vec<String> = SSH_OPTS
                .iter()
                .chain(["--", host].iter())
                .map(|s| s.to_string())
                .collect();
            v.push(format!("{} {args}", box_run()));
            ("ssh".into(), v)
        }
        Kind::Fleet(_) | Kind::Setup => unreachable!("fleet actions are built by fleet_steps"),
        Kind::Qgc => ("open".into(), vec!["-a".into(), "QGroundControl".into()]),
        Kind::Rerun => {
            let bare = host.rsplit('@').next().unwrap_or(host);
            (
                "rerun".into(),
                vec![
                    "--connect".into(),
                    format!("rerun+http://{bare}:{RERUN_PORT}/proxy"),
                ],
            )
        }
    }
}

/// pid of a running `rerun ... --connect <same url>` (a viewer already connected to the box), from `ps`; None if there is none.
fn viewer_open(args: &[String]) -> Option<u32> {
    let url = args.last()?;
    let out = std::process::Command::new("ps")
        .args(["-axo", "pid=,args="])
        .output()
        .ok()?;
    String::from_utf8_lossy(&out.stdout).lines().find_map(|l| {
        let (pid, cmd) = l.trim().split_once(' ')?;
        let mut w = cmd.split_whitespace();
        let exe = w.next()?;
        let name = exe.rsplit('/').next().unwrap_or(exe);
        (name == "rerun" && w.clone().any(|x| x == "--connect") && w.any(|x| x == url))
            .then(|| pid.parse().ok())
            .flatten()
    })
}

fn in_path(name: &str, root: &Path) -> Option<PathBuf> {
    let mut dirs: Vec<PathBuf> = std::env::var_os("PATH")
        .map(|p| std::env::split_paths(&p).collect())
        .unwrap_or_default();
    dirs.push(root.join(".pixi/envs/default/bin"));
    dirs.into_iter().map(|d| d.join(name)).find(|p| p.is_file())
}

/// What a value of a flag or a positional must be.
#[derive(Clone, Copy, Debug)]
enum V {
    /// A project folder inside the repository, with a pixi.toml.
    Project,
    /// A model file inside the repository: a model manifest (`.toml`).
    Model,
    Node,
    NodeOrAll,
    Waves,
    Wind,
    Gust,
    Light,
    Seeds,
    Drones,
    Tail,
    Number,
    OnOff,
    Subcommand,
    /// `name=value` of a parameter (docs/params.md): a name of the registry and a number, or `default`.
    Param,
    /// A command in flight: hold, return, land-here, resume.
    Order,
}

struct Spec {
    name: &'static str,
    /// Positionals: their kind and whether they are required.
    pos: &'static [(V, bool)],
    /// `--flag` → its value (None = a switch). Short forms are listed as their own entries.
    flags: &'static [(&'static str, Option<V>)],
    required: &'static [&'static str],
    /// Changes the fleet (or keeps a machine busy): one at a time.
    exclusive: bool,
}

const SPECS: &[Spec] = &[
    Spec {
        name: "status",
        pos: &[],
        flags: &[],
        required: &[],
        exclusive: false,
    },
    Spec {
        name: "rollouts",
        pos: &[(V::Number, false)],
        flags: &[],
        required: &[],
        exclusive: false,
    },
    Spec {
        name: "rollout",
        pos: &[(V::Project, true)],
        flags: &[
            ("--waves", Some(V::Waves)),
            ("--model", Some(V::Model)),
            ("--wind", Some(V::Wind)),
            ("--gust", Some(V::Gust)),
            ("--light", Some(V::Light)),
            ("--skip-preflight", None),
            ("--direct", None),
        ],
        required: &[],
        exclusive: true,
    },
    Spec {
        name: "preflight",
        pos: &[(V::Project, true)],
        flags: &[("--seeds", Some(V::Seeds)), ("--drones", Some(V::Drones))],
        required: &[],
        exclusive: true,
    },
    Spec {
        name: "health",
        pos: &[(V::Project, false)],
        flags: &[("--node", Some(V::Node))],
        required: &["--node"],
        exclusive: false,
    },
    Spec {
        name: "system",
        pos: &[],
        flags: &[
            ("--node", Some(V::Node)),
            ("--packages", None),
            ("--diff", None),
            ("--json", None),
        ],
        required: &["--node"],
        exclusive: false,
    },
    Spec {
        name: "logs",
        pos: &[],
        flags: &[
            ("--node", Some(V::Node)),
            ("--follow", None),
            ("-f", None),
            ("--tail", Some(V::Tail)),
        ],
        required: &["--node"],
        exclusive: false,
    },
    Spec {
        name: "rollback",
        pos: &[],
        flags: &[("--node", Some(V::Node)), ("--model", None)],
        required: &["--node"],
        exclusive: true,
    },
    Spec {
        name: "dock",
        pos: &[(V::OnOff, true)],
        flags: &[("--node", Some(V::Node))],
        required: &["--node"],
        exclusive: true,
    },
    Spec {
        name: "stop",
        pos: &[],
        flags: &[("--node", Some(V::Node))],
        required: &["--node"],
        exclusive: true,
    },
    Spec {
        name: "run",
        pos: &[(V::Project, true)],
        flags: &[("--node", Some(V::NodeOrAll))],
        required: &["--node"],
        exclusive: true,
    },
    Spec {
        name: "set",
        pos: &[(V::NodeOrAll, true), (V::Param, true)],
        flags: &[],
        required: &[],
        exclusive: true,
    },
    Spec {
        name: "cmd",
        pos: &[(V::NodeOrAll, true), (V::Order, true)],
        flags: &[("--yes", None)],
        required: &[],
        exclusive: true,
    },
    Spec {
        name: "help",
        pos: &[(V::Subcommand, false)],
        flags: &[],
        required: &[],
        exclusive: false,
    },
];

const READ_ONLY_AT_ONCE: usize = 4;

#[derive(Debug, PartialEq)]
pub struct Parsed {
    /// The arguments for the rii binary.
    pub args: Vec<String>,
    pub exclusive: bool,
}

/// Words of the line, with "…" and '…' for a word with spaces. No other shell syntax exists here.
pub fn words(line: &str) -> Result<Vec<String>, String> {
    let (mut out, mut cur, mut quote, mut any) = (Vec::new(), String::new(), None::<char>, false);
    for c in line.chars() {
        match (quote, c) {
            (Some(q), c) if c == q => quote = None,
            (Some(_), c) => cur.push(c),
            (None, '"' | '\'') => {
                quote = Some(c);
                any = true;
            }
            (None, c) if c.is_whitespace() => {
                if any || !cur.is_empty() {
                    out.push(std::mem::take(&mut cur));
                }
                any = false;
            }
            (None, c) => cur.push(c),
        }
    }
    if quote.is_some() {
        return Err("a quote is not closed".into());
    }
    if any || !cur.is_empty() {
        out.push(cur);
    }
    Ok(out)
}

pub(crate) fn inside(root: &Path, given: &str) -> Result<PathBuf, String> {
    let p = Path::new(given);
    if given.starts_with('~')
        || p.is_absolute()
        || p.components()
            .any(|c| !matches!(c, Component::Normal(_) | Component::CurDir))
    {
        return Err(format!("'{given}': give a path inside the repository, relative to its root (like payloads/brain-v2)"));
    }
    let full = root.join(p);
    let real = std::fs::canonicalize(&full)
        .map_err(|_| format!("'{given}': no such path in the repository"))?;
    let root = std::fs::canonicalize(root).unwrap_or_else(|_| root.to_path_buf());
    if !real.starts_with(&root) {
        return Err(format!("'{given}' leads out of the repository"));
    }
    Ok(real)
}

fn check(v: V, s: &str, root: &Path, nodes: &[String]) -> Result<(), String> {
    let num = |s: &str| s.parse::<f64>().ok().filter(|x| x.is_finite());
    let ok = match v {
        V::Project => {
            let p = inside(root, s)?;
            if !p.join("pixi.toml").is_file() {
                return Err(format!("'{s}' is not a project: it has no pixi.toml"));
            }
            true
        }
        V::Model => {
            let p = inside(root, s)?;
            if !p.is_file() || p.extension().is_none_or(|x| x != "toml") {
                return Err(format!("'{s}' is not a model file (a manifest, a .toml)"));
            }
            true
        }
        V::Node | V::NodeOrAll => {
            if nodes.iter().any(|n| n == s) || (matches!(v, V::NodeOrAll) && s == "all") {
                true
            } else {
                return Err(format!(
                    "no device '{s}' in the fleet (have: {})",
                    nodes.join(", ")
                ));
            }
        }
        V::Waves => s
            .split(',')
            .all(|w| w.parse::<usize>().is_ok_and(|n| (1..=16).contains(&n))),
        V::Wind => {
            let p: Vec<&str> = s.split(',').collect();
            p.len() == 2 && p.iter().all(|x| num(x).is_some_and(|x| x.abs() <= 30.0))
        }
        V::Gust => num(s).is_some_and(|x| (0.0..=20.0).contains(&x)),
        V::Light => s == "day" || s == "evening",
        V::Seeds => {
            s.len() <= 24
                && s.chars()
                    .all(|c| c.is_ascii_digit() || c == ',' || c == '-')
                && s.split([',', '-'])
                    .all(|n| n.parse::<u32>().is_ok_and(|n| (1..=60).contains(&n)))
        }
        V::Drones => s.parse::<usize>().is_ok_and(|n| (1..=8).contains(&n)),
        V::Tail => s.parse::<usize>().is_ok_and(|n| n <= 5000),
        V::Number => s.parse::<u32>().is_ok(),
        V::OnOff => s == "on" || s == "off",
        V::Subcommand => SPECS.iter().any(|sp| sp.name == s),
        V::Param => match rii_proto::params::parse_pairs(&[s.to_string()]) {
            Ok(_) => true,
            Err(e) => return Err(e),
        },
        V::Order => rii_proto::params::COMMANDS.contains(&s),
    };
    if ok {
        Ok(())
    } else {
        Err(format!("'{s}' is not a valid {}", describe(v)))
    }
}

fn describe(v: V) -> &'static str {
    match v {
        V::Project => "project",
        V::Model => "model file",
        V::Node | V::NodeOrAll => "device",
        V::Waves => "list of wave sizes (like 1,3)",
        V::Wind => "wind east,north in m/s (like -4,-3)",
        V::Gust => "gust in m/s (0..20)",
        V::Light => "light (day or evening)",
        V::Seeds => "list of seeds (like 1-20 or 1,4,7; at most 60)",
        V::Drones => "number of drones (1..8)",
        V::Tail => "number of lines (0..5000)",
        V::Number => "rollout number",
        V::OnOff => "dock state (on or off)",
        V::Subcommand => "subcommand",
        V::Param => "parameter (name=value, like agl=75)",
        V::Order => "command (hold, return, land-here or resume)",
    }
}

/// Checks one line of the terminal against the allow-list and gives the arguments for rii.
pub fn parse(line: &str, root: &Path, nodes: &[String]) -> Result<Parsed, String> {
    if line.chars().any(|c| {
        matches!(
            c,
            ';' | '|'
                | '&'
                | '$'
                | '`'
                | '>'
                | '<'
                | '\\'
                | '*'
                | '?'
                | '('
                | ')'
                | '{'
                | '}'
                | '\n'
                | '\r'
        )
    }) {
        return Err("only rii subcommands run here — there is no shell (no pipes, redirections, variables or globs)".into());
    }
    let mut w = words(line)?;
    // "rii status", "pixi run rii status" and "status" are the same command.
    if w.len() >= 3 && w[0] == "pixi" && w[1] == "run" && w[2] == "rii" {
        w.drain(..3);
    } else if w.first().is_some_and(|f| f == "rii" || f == "./rii") {
        w.remove(0);
    }
    let Some(sub) = w.first().cloned() else {
        return Err("type a rii subcommand, e.g. status".into());
    };
    for word in &w {
        let flag = word.split('=').next().unwrap_or("");
        if ["--twin", "--fleet", "--site"].contains(&flag) {
            return Err(format!("{flag} is not allowed here: the page runs rii with the fleet, site and twin it was started with"));
        }
    }
    if ["--help", "-h", "--version", "-V"].contains(&sub.as_str()) {
        if w.len() > 1 {
            return Err(format!("{sub} takes nothing after it"));
        }
        return Ok(Parsed {
            args: w,
            exclusive: false,
        });
    }
    if sub == "forward" {
        return Err(
            "forward opens a device's ports on this machine; it is not run from the page".into(),
        );
    }
    let Some(spec) = SPECS.iter().find(|s| s.name == sub) else {
        let names: Vec<&str> = SPECS.iter().map(|s| s.name).collect();
        return Err(format!(
            "unknown subcommand '{sub}' (have: {})",
            names.join(", ")
        ));
    };
    // `--help` after a subcommand only prints its help.
    if w.iter().skip(1).any(|a| a == "--help" || a == "-h") {
        return Ok(Parsed {
            args: w,
            exclusive: false,
        });
    }
    let mut pos: Vec<&str> = Vec::new();
    let mut seen: BTreeMap<&str, usize> = BTreeMap::new();
    let mut i = 1;
    while i < w.len() {
        let a = w[i].as_str();
        if a.starts_with('-') && a.len() > 1 && a.parse::<f64>().is_err() {
            let (name, inline) = match a.split_once('=') {
                Some((n, v)) => (n, Some(v)),
                None => (a, None),
            };
            let Some((flag, kind)) = spec.flags.iter().find(|(f, _)| *f == name) else {
                let have: Vec<&str> = spec.flags.iter().map(|f| f.0).collect();
                return Err(format!(
                    "'{name}' is not a flag of '{sub}'{}",
                    if have.is_empty() {
                        String::new()
                    } else {
                        format!(" (have: {})", have.join(", "))
                    }
                ));
            };
            *seen.entry(flag).or_default() += 1;
            if seen[flag] > 1 && !(sub == "run" && *flag == "--node") {
                return Err(format!("{flag} is given twice"));
            }
            match (kind, inline) {
                (None, Some(_)) => return Err(format!("{flag} takes no value")),
                (None, None) => {}
                (Some(k), Some(v)) => check(*k, v, root, nodes)?,
                (Some(k), None) => {
                    i += 1;
                    let Some(v) = w.get(i) else {
                        return Err(format!("{flag} needs a value: a {}", describe(*k)));
                    };
                    check(*k, v, root, nodes)?;
                }
            }
        } else {
            pos.push(a);
        }
        i += 1;
    }
    // `set` takes as many name=value words as there are parameters (and no more: one name twice is refused by rii).
    let more = if sub == "set" {
        rii_proto::params::registry().len()
    } else {
        0
    };
    if pos.len() > spec.pos.len() + more {
        return Err(format!(
            "too many words for '{sub}': {}",
            pos[spec.pos.len() + more..].join(" ")
        ));
    }
    for (k, v) in pos.iter().enumerate().skip(spec.pos.len()) {
        let _ = k;
        check(V::Param, v, root, nodes)?;
    }
    if sub == "cmd" && pos.get(1) == Some(&"land-here") && !seen.contains_key("--yes") {
        return Err("land-here puts the drone down where it is, and over water the twin counts it as lost: add --yes to say you mean it".into());
    }
    for (k, (kind, required)) in spec.pos.iter().enumerate() {
        match pos.get(k) {
            Some(v) => check(*kind, v, root, nodes)?,
            None if *required => return Err(format!("'{sub}' needs a {}", describe(*kind))),
            None => {}
        }
    }
    for r in spec.required {
        if !seen.contains_key(r) {
            return Err(format!("'{sub}' needs {r}"));
        }
    }
    Ok(Parsed {
        args: w,
        exclusive: spec.exclusive,
    })
}

/// On the box only the box's own releases may be sent to the drones: a stub release onto real PX4 vehicles would be
/// wrong. Every project (the positional word of run, rollout and preflight), every model path and every other word
/// that looks like a path must be under payloads/brain-px4* — `.` and `payloads` are not.
fn box_guard(profile: Profile, args: &[String]) -> Result<(), String> {
    let Some(spec) = args
        .first()
        .filter(|_| profile == Profile::Box)
        .and_then(|sub| {
            SPECS
                .iter()
                .find(|s| s.name == sub && ["run", "rollout", "preflight"].contains(&s.name))
        })
    else {
        return Ok(());
    };
    let mut words = args[1..].iter();
    while let Some(a) = words.next() {
        // The words that name a place: the positionals, and the values of the flags that take a project or a model.
        let mut places: Vec<&str> = Vec::new();
        if a.starts_with('-') && a.len() > 1 && a.parse::<f64>().is_err() {
            let (name, inline) = a
                .split_once('=')
                .map_or((a.as_str(), None), |(n, v)| (n, Some(v)));
            if let Some(kind) = spec.flags.iter().find(|f| f.0 == name).and_then(|f| f.1) {
                let value = inline.or_else(|| words.next().map(String::as_str));
                if matches!(kind, V::Project | V::Model) {
                    places.extend(value);
                }
            } else {
                places.extend(inline);
            }
        } else {
            places.push(a);
        }
        for v in places {
            if !is_box_release(v) {
                return Err(format!("'{v}': mission control of the box sends only the box's releases (payloads/brain-px4*) to its drones"));
            }
        }
    }
    Ok(())
}

/// `payloads/brain-px4*` (and what is inside it), however it is spelled (`./`, a double slash, a trailing slash).
fn is_box_release(v: &str) -> bool {
    let mut c = Path::new(v)
        .components()
        .filter(|c| !matches!(c, Component::CurDir));
    matches!((c.next(), c.next()), (Some(Component::Normal(a)), Some(Component::Normal(b))) if a == "payloads" && b.to_string_lossy().starts_with("brain-px4"))
}

/// One command of a job.
struct Step {
    /// Shown as "step n of m: <title>" when the job has several steps.
    title: String,
    program: PathBuf,
    args: Vec<String>,
    /// Said when this step fails and the job stops there.
    if_failed: String,
}

impl Step {
    fn shown(&self) -> String {
        let p = self
            .program
            .file_name()
            .map(|f| f.to_string_lossy().into_owned())
            .unwrap_or_default();
        let p = if p == "fleet-box.sh" {
            "scripts/fleet-box.sh".to_string()
        } else {
            p
        };
        std::iter::once(p)
            .chain(self.args.iter().cloned())
            .collect::<Vec<_>>()
            .join(" ")
    }
}

/// Said (instead of the system's "No such file or directory") when the rii command-line tool has not been built.
pub const RII_NOT_BUILT: &str = "the rii command-line tool is not built — run: pixi run cargo build --release --manifest-path fleet/Cargo.toml -p rii";

/// The same words, if the tool is not where mission control looks for it (checked once at startup, for the intro of the
/// terminal, and before every command).
pub fn rii_missing(rii: &Path) -> Option<&'static str> {
    (!rii.exists()).then_some(RII_NOT_BUILT)
}

fn start_step(
    step: &Step,
    root: &Path,
    env: &[(String, String)],
) -> Result<tokio::process::Child, String> {
    tokio::process::Command::new(&step.program)
        .args(&step.args)
        .current_dir(root)
        .envs(env.iter().map(|(k, v)| (k.as_str(), v.as_str())))
        .stdin(Stdio::null())
        .stdout(Stdio::piped())
        .stderr(Stdio::piped())
        // Its own process group: Stop ends the whole tree (a script and what it started), not only the first process.
        .process_group(0)
        .spawn()
        .map_err(|e| {
            if e.kind() == std::io::ErrorKind::NotFound
                && step.program.file_name().is_some_and(|f| f == "rii")
            {
                RII_NOT_BUILT.to_string()
            } else {
                format!("cannot start {}: {e}", step.program.display())
            }
        })
}

/// The commands of a fleet action: what is shown, the steps, whether it changes the fleet (one at a time). Built from
/// constants only. `script` is scripts/fleet-box.sh, `rii` the rii binary.
fn fleet_steps(k: Kind, script: &Path, rii: &Path) -> (String, Vec<Step>, bool) {
    match k {
        Kind::Fleet(args) => {
            let a: Vec<String> = args.split_whitespace().map(String::from).collect();
            // status only looks
            let exclusive = a.first().map(String::as_str) != Some("status");
            (
                format!("scripts/fleet-box.sh {args}"),
                vec![Step {
                    title: args.into(),
                    program: script.into(),
                    args: a,
                    if_failed: String::new(),
                }],
                exclusive,
            )
        }
        Kind::Setup => {
            let still = "The drones are still standing down: press \"resume patrol\" to get out.";
            let steps = vec![
                Step { title: "home".into(), program: script.into(), args: vec!["home".into()], if_failed: "Nothing was installed. If the drones are standing down (home sets that before it waits), press \"resume patrol\" to get out; \"fleet status\" shows STANDBY.".into() },
                Step { title: "rii run of the demo release".into(), program: rii.into(), args: SETUP_RUN.iter().map(|s| s.to_string()).collect(), if_failed: format!("Not every drone has the release. {still}") },
                Step { title: "resume".into(), program: script.into(), args: vec!["resume".into()], if_failed: format!("The release is installed, but the drones may not have been released. {still}") },
            ];
            (
                "set-up A: home, rii run payloads/brain-px4-demo on d2 d3 d4, resume".into(),
                steps,
                true,
            )
        }
        _ => unreachable!("not a fleet action"),
    }
}

pub struct TermCfg {
    pub rii: PathBuf,
    /// The repository root: rii runs here and project paths are taken relative to it (the page's own `--root` can be
    /// elsewhere, like out/box-fleet, where the fleet file and the rollout records are).
    pub root: PathBuf,
    pub profile: Profile,
    /// RII_FLEET, RII_SITE, RII_TWIN for the child; the certificates folder (RII_TLS) and the operator key come from this process's environment.
    pub env: Vec<(String, String)>,
    pub nodes: Vec<String>,
    /// scripts/fleet-box.sh, which the flight commands run (from `root`; it needs RII_TLS and the fleet env of this process).
    /// A field, not a constant, so that the tests can point it at a stand-in: nothing in a test may reach the box.
    pub box_script: PathBuf,
    /// The ssh program of the live row and of the reachability probe (a field so that a test can put a stand-in here).
    pub ssh: PathBuf,
    /// The login of the box (RII_BOX); empty when none is set. A field so that a test can name a stand-in.
    pub host: String,
}

/// Options of every ssh a box action starts: never ask for a password, give up connecting after 5 s.
pub const SSH_OPTS: [&str; 4] = ["-o", "BatchMode=yes", "-o", "ConnectTimeout=5"];
/// The same, for scripts/fleet-box.sh, which starts its own ssh (it reads this variable).
const SSH_OPTS_ENV: &str = "-o BatchMode=yes -o ConnectTimeout=5";
/// How long the probe may take: the VPN login check makes ssh hang even in BatchMode, so it is killed.
const PROBE_LIMIT: std::time::Duration = std::time::Duration::from_secs(8);

/// Whether `ssh <host> true` succeeds within the limit; the process is killed when the limit is over.
async fn box_answers(ssh: &Path, host: &str, limit: std::time::Duration) -> bool {
    let mut c = tokio::process::Command::new(ssh);
    c.args(SSH_OPTS)
        .arg("--")
        .arg(host)
        .arg("true")
        .stdin(Stdio::null())
        .stdout(Stdio::null())
        .stderr(Stdio::null())
        .kill_on_drop(true);
    let Ok(mut child) = c.spawn() else {
        return false;
    };
    matches!(tokio::time::timeout(limit, child.wait()).await, Ok(Ok(s)) if s.success())
}

/// SIGTERM to the process group that `start_step` made for a step (its leader's pid is the group's id); to the process
/// alone if there is no such group.
fn signal_group(pid: u32) {
    // SAFETY: plain killpg(2) / kill(2) calls on the pid of our own child.
    unsafe {
        if libc::killpg(pid as i32, libc::SIGTERM) != 0 {
            libc::kill(pid as i32, libc::SIGTERM);
        }
    }
}

struct Running {
    /// The step that runs now, and the leader of its process group (0: none runs at this moment: the box is being
    /// asked, or the job is between two steps).
    pid: u32,
    /// Stop was asked. A job with no process at that moment (pid 0) ends before its next step starts.
    stop: bool,
    exclusive: bool,
    line: String,
}

pub struct Term {
    cfg: TermCfg,
    bus: Arc<Bus>,
    next: AtomicU64,
    running: Mutex<BTreeMap<u64, Running>>,
}

/// The text of the bytes so far; an incomplete UTF-8 character at the end waits for the next read.
fn take_text(carry: &mut Vec<u8>) -> String {
    match std::str::from_utf8(carry) {
        Ok(s) => {
            let s = s.to_string();
            carry.clear();
            s
        }
        Err(e) if e.error_len().is_none() => {
            let rest = carry.split_off(e.valid_up_to());
            let s = String::from_utf8_lossy(carry).into_owned();
            *carry = rest;
            s
        }
        Err(_) => {
            let s = String::from_utf8_lossy(carry).into_owned();
            carry.clear();
            s
        }
    }
}

async fn pump(mut r: impl AsyncRead + Unpin, bus: Arc<Bus>, job: u64, stream: &'static str) {
    let mut buf = [0u8; 4096];
    let mut carry = Vec::new();
    loop {
        match r.read(&mut buf).await {
            Ok(0) | Err(_) => break,
            Ok(n) => {
                carry.extend_from_slice(&buf[..n]);
                let text = take_text(&mut carry);
                if !text.is_empty() {
                    bus.term(json!({"job": job, "s": stream, "x": text}));
                }
            }
        }
    }
    if !carry.is_empty() {
        bus.term(json!({"job": job, "s": stream, "x": String::from_utf8_lossy(&carry)}));
    }
}

impl Term {
    pub fn new(cfg: TermCfg, bus: Arc<Bus>) -> Term {
        Term {
            cfg,
            bus,
            next: AtomicU64::new(1),
            running: Mutex::new(BTreeMap::new()),
        }
    }

    /// Starts the command and returns at once; the output and the end come over the bus.
    pub fn start(
        self: &Arc<Self>,
        line: &str,
    ) -> Result<(u64, tokio::task::JoinHandle<()>), String> {
        let line = line.trim();
        let p = parse(line, &self.cfg.root, &self.cfg.nodes)?;
        box_guard(self.cfg.profile, &p.args)?;
        if let Some(why) = rii_missing(&self.cfg.rii) {
            return Err(why.into());
        }
        let shown = format!("rii {}", p.args.join(" "));
        self.spawn(
            shown,
            self.cfg.rii.clone(),
            p.args,
            p.exclusive,
            self.cfg.env.clone(),
            None,
        )
    }

    /// One of the LIVE (box) actions by id. A viewer is started detached and not waited for. `confirmed` is the page's
    /// second click, which the actions that say `confirm` need.
    pub fn start_live(
        self: &Arc<Self>,
        id: &str,
        confirmed: bool,
    ) -> Result<(u64, tokio::task::JoinHandle<()>), String> {
        let a = LIVE
            .iter()
            .find(|a| a.id == id)
            .ok_or_else(|| format!("no live action '{id}'"))?;
        if a.what.box_only() && self.cfg.profile != Profile::Box {
            return Err(format!(
                "'{id}' is only offered by mission control of the box (--profile box)"
            ));
        }
        if a.confirm && !confirmed {
            return Err(format!(
                "'{}' needs a second click (confirm) before it runs",
                a.label
            ));
        }
        if matches!(a.what, Kind::Setup) {
            // its second step is rii: do not send the drones home first and find out then
            if let Some(why) = rii_missing(&self.cfg.rii) {
                return Err(why.into());
            }
        }
        if matches!(a.what, Kind::Fleet(_) | Kind::Setup) {
            let (shown, steps, exclusive) =
                fleet_steps(a.what, &self.cfg.box_script, &self.cfg.rii);
            // the script asks the box for the same host and with the same fail-fast ssh options as the probe
            let mut env = self.cfg.env.clone();
            if self.cfg.host.is_empty() {
                return Err(NO_BOX.into());
            }
            env.push(("BOX".into(), self.cfg.host.clone()));
            env.push(("FLEET_BOX_SSH_OPTS".into(), SSH_OPTS_ENV.into()));
            return self.spawn_steps(
                shown,
                steps,
                exclusive,
                env,
                Some(a.id),
                Some(self.cfg.host.clone()),
            );
        }
        if self.cfg.host.is_empty() && !matches!(a.what, Kind::Qgc) {
            return Err(NO_BOX.into());
        }
        let (program, args) = live_argv(a.what, &self.cfg.host);
        let shown = format!("{program} {}", args.join(" "));
        if let Kind::Rerun = a.what {
            if let Some(pid) = viewer_open(&args) {
                return Ok(self.say_done(shown, format!("already open (a viewer connected to {}, pid {pid}); not opening a second one\n", args.last().map(String::as_str).unwrap_or(""))));
            }
            return self.detach(shown, &program, args);
        }
        let host = self.cfg.host.clone();
        let probe = matches!(a.what, Kind::Box(_)).then(|| host.clone());
        let program = if matches!(a.what, Kind::Box(_)) {
            self.cfg.ssh.clone()
        } else {
            PathBuf::from(program)
        };
        self.spawn(shown, program, args, false, vec![], probe)
    }

    /// A finished one-line job that ran nothing (the answer is the line).
    fn say_done(
        self: &Arc<Self>,
        shown: String,
        msg: String,
    ) -> (u64, tokio::task::JoinHandle<()>) {
        let id = self.next.fetch_add(1, Ordering::Relaxed);
        let t = now();
        self.bus.job(id, json!({"id": id, "line": shown, "args": [], "state": "exited", "code": 0, "started": t, "finished": t, "exclusive": false}));
        self.bus
            .term(json!({"job": id, "s": "cmd", "x": format!("$ {shown}\n")}));
        self.bus.term(json!({"job": id, "s": "sys", "x": msg}));
        (id, tokio::spawn(async {}))
    }

    /// A long-lived local app: own process group, no pipes, nobody waits for it in the request. Its end is not tracked.
    fn detach(
        self: &Arc<Self>,
        shown: String,
        program: &str,
        args: Vec<String>,
    ) -> Result<(u64, tokio::task::JoinHandle<()>), String> {
        use std::os::unix::process::CommandExt;
        let exe = in_path(program, &self.cfg.root).ok_or_else(|| format!("{program} is not installed here (it comes with the pixi env: `pixi run live-view`)"))?;
        let id = self.next.fetch_add(1, Ordering::Relaxed);
        let child = std::process::Command::new(&exe)
            .args(&args)
            .current_dir(&self.cfg.root)
            .stdin(Stdio::null())
            .stdout(Stdio::null())
            .stderr(Stdio::null())
            .process_group(0)
            .spawn()
            .map_err(|e| format!("cannot start {}: {e}", exe.display()))?;
        let (started, pid) = (now(), child.id());
        self.bus.job(id, json!({"id": id, "line": shown, "args": args, "state": "exited", "code": 0, "started": started, "finished": started, "exclusive": false}));
        self.bus
            .term(json!({"job": id, "s": "cmd", "x": format!("$ {shown}\n")}));
        self.bus.term(json!({"job": id, "s": "sys", "x": format!("(started, pid {pid}; it runs on its own, close its window to end it)\n")}));
        self.bus.log(entry(
            started,
            "fleet",
            "info",
            "ui.command",
            format!("terminal: started `{shown}` (pid {pid})"),
            "ui",
        ));
        let task = tokio::task::spawn_blocking(move || {
            let mut child = child;
            let _ = child.wait(); // reaps it when the user closes the window
        });
        Ok((id, task))
    }

    fn spawn(
        self: &Arc<Self>,
        shown: String,
        program: PathBuf,
        args: Vec<String>,
        exclusive: bool,
        env: Vec<(String, String)>,
        probe: Option<String>,
    ) -> Result<(u64, tokio::task::JoinHandle<()>), String> {
        self.spawn_steps(
            shown,
            vec![Step {
                title: String::new(),
                program,
                args,
                if_failed: String::new(),
            }],
            exclusive,
            env,
            None,
            probe,
        )
    }

    /// One job made of one or more commands run one after the other; the first one that fails ends the job (its exit
    /// code), and the steps after it never start. A single step prints exactly what a plain command prints. `tag` is the
    /// LIVE id, which the page reads off the job.
    fn spawn_steps(
        self: &Arc<Self>,
        shown: String,
        steps: Vec<Step>,
        exclusive: bool,
        env: Vec<(String, String)>,
        tag: Option<&'static str>,
        probe: Option<String>,
    ) -> Result<(u64, tokio::task::JoinHandle<()>), String> {
        let id = self.next.fetch_add(1, Ordering::Relaxed);
        let mut steps = steps.into_iter().enumerate();
        let total = steps.len();
        let (n0, first) = steps.next().expect("a job has a step");
        let child = {
            let mut running = self.running.lock().unwrap_or_else(|e| e.into_inner());
            if exclusive {
                if let Some(r) = running.values().find(|r| r.exclusive) {
                    return Err(format!("busy: `{}` is still running — one change to the fleet at a time (wait, or stop it)", r.line));
                }
            } else if running.values().filter(|r| !r.exclusive).count() >= READ_ONLY_AT_ONCE {
                return Err(format!(
                    "{READ_ONLY_AT_ONCE} commands are already running; stop one first"
                ));
            }
            // a box action first asks the box (in the task, below): nothing is started before it answers
            let child = if probe.is_some() {
                None
            } else {
                Some(start_step(&first, &self.cfg.root, &env)?)
            };
            running.insert(
                id,
                Running {
                    pid: child.as_ref().and_then(|c| c.id()).unwrap_or(0),
                    stop: false,
                    exclusive,
                    line: shown.clone(),
                },
            );
            child
        };
        let started = now();
        let job = {
            let (shown, args) = (shown.clone(), first.args.clone());
            move |state: &str, code: Option<i32>, finished: Option<f64>| {
                let mut j = json!({"id": id, "line": shown, "args": args, "state": state, "code": code, "started": started, "finished": finished, "exclusive": exclusive});
                if let Some(t) = tag {
                    j["live"] = json!(t);
                }
                j
            }
        };
        self.bus.job(id, job("running", None, None));
        self.bus
            .term(json!({"job": id, "s": "cmd", "x": format!("$ {shown}\n")}));
        self.bus.log(entry(
            started,
            "fleet",
            "info",
            "ui.command",
            format!("terminal: $ {shown}"),
            "ui",
        ));

        let me = self.clone();
        let task = tokio::spawn(async move {
            let bus = me.bus.clone();
            let mut next = Some((n0, first, child));
            let mut rest = steps;
            let (mut state, mut code, mut note) = ("exited", Some(0), "exit 0".to_string());
            if let Some(host) = &probe {
                if !box_answers(&me.cfg.ssh, host, PROBE_LIMIT).await {
                    bus.term(json!({"job": id, "s": "err", "x": format!("the box does not answer over ssh: run \"ssh {host} true\" in a terminal and pass the login check\n")}));
                    next = None;
                    (code, note) = (Some(255), "exit 255".to_string());
                }
            }
            while let Some((n, step, child)) = next.take() {
                if total > 1 {
                    bus.term(json!({"job": id, "s": "sys", "x": format!("── step {} of {total}: {} ──\n", n + 1, step.title)}));
                    bus.term(json!({"job": id, "s": "cmd", "x": format!("$ {}\n", step.shown())}));
                }
                let child = match child {
                    Some(c) => Some(Ok(c)),
                    None => me.start_unless_stopped(id, &step, &env),
                };
                let Some(child) = child else {
                    // Stop came while no process ran (the box was being asked, or between two steps).
                    bus.term(
                        json!({"job": id, "s": "sys", "x": "(stopped before this step started)
"}),
                    );
                    (state, code, note) = (
                        "stopped",
                        None,
                        "stopped before it ran to its end".to_string(),
                    );
                    break;
                };
                let status = match child {
                    Ok(mut c) => {
                        let (out, err) = (c.stdout.take(), c.stderr.take());
                        let o = out.map(|o| tokio::spawn(pump(o, bus.clone(), id, "out")));
                        let e = err.map(|e| tokio::spawn(pump(e, bus.clone(), id, "err")));
                        let status = c.wait().await;
                        // The leader is gone: its pid may be given to another process, so nobody signals it any more.
                        if let Some(r) = me
                            .running
                            .lock()
                            .unwrap_or_else(|e| e.into_inner())
                            .get_mut(&id)
                        {
                            r.pid = 0;
                        }
                        for h in [o, e].into_iter().flatten() {
                            let _ = h.await;
                        }
                        status
                    }
                    Err(e) => Err(std::io::Error::other(e)),
                };
                let ok = matches!(&status, Ok(s) if s.success());
                (state, code, note) = match status {
                    Ok(s) if s.success() => ("exited", Some(0), "exit 0".to_string()),
                    Ok(s) => match s.code() {
                        Some(c) => ("exited", Some(c), format!("exit {c}")),
                        None => ("stopped", None, "stopped by a signal".to_string()),
                    },
                    Err(e) => ("failed", None, format!("lost the process: {e}")),
                };
                if ok {
                    if let Some((n2, s2)) = rest.next() {
                        bus.term(json!({"job": id, "s": "sys", "x": format!("({note})\n")}));
                        next = Some((n2, s2, None));
                    }
                } else if total > 1 {
                    bus.term(json!({"job": id, "s": "sys", "x": format!("({note})\n")}));
                    bus.term(json!({"job": id, "s": "err", "x": format!("STEP {} OF {total} FAILED ({}): {note}. {}\n", n + 1, step.title, step.if_failed)}));
                }
            }
            me.running
                .lock()
                .unwrap_or_else(|e| e.into_inner())
                .remove(&id);
            let fin = now();
            bus.term(
                json!({"job": id, "s": "sys", "x": format!("({note} · {:.1} s)\n", fin - started)}),
            );
            bus.job(id, job(state, code, Some(fin)));
            let level = if code == Some(0) { "info" } else { "warn" };
            bus.log(entry(
                fin,
                "fleet",
                level,
                "ui.command",
                format!("terminal: `{shown}` ended, {note}"),
                "ui",
            ));
        });
        Ok((id, task))
    }

    /// Starts a step of a job and records its pid, unless Stop was asked meanwhile (then `None`). The check and the
    /// start are one step under the lock, so a Stop is never lost between them.
    fn start_unless_stopped(
        &self,
        id: u64,
        step: &Step,
        env: &[(String, String)],
    ) -> Option<Result<tokio::process::Child, String>> {
        let mut running = self.running.lock().unwrap_or_else(|e| e.into_inner());
        let r = running.get_mut(&id)?;
        if r.stop {
            return None;
        }
        let started = start_step(step, &self.cfg.root, env);
        if let Ok(c) = &started {
            r.pid = c.id().unwrap_or(0);
        }
        Some(started)
    }

    /// Stop one job (or every running one): SIGTERM to the whole process group of its step. A job that has no process
    /// at this moment (it is asking the box, or is between two steps) is marked and ends before its next step.
    /// What a remote command already started on a drone or the box is not reached from here (the ssh session ends,
    /// the remote side goes on unless it handles the hang-up).
    pub fn stop(&self, job: Option<u64>) -> Vec<u64> {
        let mut running = self.running.lock().unwrap_or_else(|e| e.into_inner());
        let mut stopped = Vec::new();
        for (id, r) in running
            .iter_mut()
            .filter(|(id, _)| job.is_none_or(|j| j == **id))
        {
            r.stop = true;
            if r.pid > 0 {
                signal_group(r.pid);
            }
            stopped.push(*id);
        }
        stopped
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    fn root() -> PathBuf {
        std::fs::canonicalize(Path::new(env!("CARGO_MANIFEST_DIR")).join("../..")).unwrap()
    }

    fn nodes() -> Vec<String> {
        ["hub-beach", "hub-hill", "d1", "d2", "d3", "d4"]
            .iter()
            .map(|s| s.to_string())
            .collect()
    }

    fn ok(line: &str) -> Parsed {
        parse(line, &root(), &nodes()).unwrap_or_else(|e| panic!("{line}: {e}"))
    }

    fn refused(line: &str) -> String {
        parse(line, &root(), &nodes())
            .err()
            .unwrap_or_else(|| panic!("{line} must be refused"))
    }

    #[test]
    fn the_demo_commands_pass_as_they_are() {
        for p in PRESETS {
            let got = ok(p.line);
            assert_eq!(got.args.join(" "), p.line);
            assert!(got.exclusive, "{} changes the fleet", p.id);
        }
        assert_eq!(
            ok("rii status"),
            Parsed {
                args: vec!["status".into()],
                exclusive: false
            }
        );
        assert_eq!(ok("pixi run rii rollouts 3").args, ["rollouts", "3"]);
        assert_eq!(
            ok("rollout payloads/brain-v2 --wind=-4,-3 --gust 1.5 --waves 1,3").args[2],
            "--wind=-4,-3"
        );
        assert_eq!(
            ok("rollout payloads/brain-v2 --wind -4,-3").args,
            ["rollout", "payloads/brain-v2", "--wind", "-4,-3"]
        );
        assert!(!ok("logs --node d1 -f").exclusive);
        assert!(ok("dock --node d2 off").exclusive);
        assert!(ok("run payloads/brain-v1 --node all").exclusive);
        assert!(!ok("rollout --help").exclusive);
        assert_eq!(ok("--version").args, ["--version"]);
        assert!(!ok("system --node hub-hill --diff").exclusive);
    }

    #[test]
    fn set_and_cmd_take_valid_lines_and_refuse_bad_ones() {
        let got = ok("set d1 agl=75 speed=9");
        assert_eq!(got.args, ["set", "d1", "agl=75", "speed=9"]);
        assert!(got.exclusive, "a change to the fleet: one at a time");
        assert!(ok("rii set all reserve=0.25 threshold=0.6 stagger_s=default").exclusive);
        assert_eq!(ok("cmd d2 hold").args, ["cmd", "d2", "hold"]);
        assert!(ok("cmd all return").exclusive);
        assert_eq!(
            ok("cmd d1 land-here --yes").args,
            ["cmd", "d1", "land-here", "--yes"]
        );
        // Bad lines, each with its reason.
        assert!(refused("set d9 agl=75").contains("no device"));
        assert!(
            refused("set hub-beach").contains("needs a parameter")
                || refused("set hub-beach").contains("parameter")
        );
        assert!(refused("set d1").contains("parameter"));
        assert!(refused("set d1 altitude=75").contains("not a parameter"));
        assert!(
            refused("set d1 agl=high").to_lowercase().contains("number")
                || refused("set d1 agl=high").contains("agl")
        );
        assert!(
            refused("set d1 agl").contains("name=value") || refused("set d1 agl").contains("agl")
        );
        assert!(refused("set d1 agl=75;speed=9").contains("no shell"));
        assert!(refused("cmd d1 explode").contains("command"));
        assert!(refused("cmd d1").contains("command"));
        assert!(refused("cmd d1 hold --force").contains("not a flag"));
        assert!(
            refused("cmd d1 land-here").contains("--yes"),
            "land-here needs the second click in the terminal too"
        );
        assert!(refused("cmd d1 hold extra").contains("too many"));
        let many = format!("set d1 {}", ["agl=60"; 12].join(" "));
        assert!(refused(&many).contains("too many"));
    }

    #[test]
    fn the_box_offers_only_its_own_steps_and_they_pass_as_they_are() {
        let box_nodes: Vec<String> = ["hub-beach", "hub-hill", "d2", "d3", "d4"]
            .iter()
            .map(|s| s.to_string())
            .collect();
        assert_eq!(BOX_PRESETS.len(), 4);
        for p in BOX_PRESETS {
            let got =
                parse(p.line, &root(), &box_nodes).unwrap_or_else(|e| panic!("{}: {e}", p.line));
            assert_eq!(got.args.join(" "), p.line);
            assert!(
                got.exclusive && ["direct", "rollout"].contains(&p.kind),
                "{}",
                p.id
            );
            assert_eq!(p.line.starts_with("run "), p.kind == "direct", "{}", p.id);
            assert!(
                p.line.contains("payloads/brain-px4-demo")
                    && !p.line.contains("brain-v")
                    && !p.line.contains("--model"),
                "{}",
                p.id
            );
            // the demo releases declare their own waves (`waves = [1, 2]` in their pixi.toml): none is passed here
            assert!(!p.line.contains("--waves"), "{}", p.id);
            box_guard(Profile::Box, &got.args).unwrap();
            // the local set never goes onto the box's drones, and the box's never onto a local fleet by this guard's absence
            assert!(PRESETS.iter().all(|l| l.id != p.id && l.line != p.line));
        }
        for l in PRESETS {
            let got = parse(l.line, &root(), &nodes()).unwrap();
            assert!(
                box_guard(Profile::Box, &got.args).is_err(),
                "{} must be refused on the box",
                l.id
            );
            assert!(box_guard(Profile::Local, &got.args).is_ok());
        }
        assert!(box_guard(
            Profile::Box,
            &["rollout".into(), "./payloads/brain-v2".into()]
        )
        .is_err());
        assert!(box_guard(Profile::Box, &["status".into()]).is_ok());
        assert_eq!(Profile::Box.presets().len(), 4);
        assert_eq!(Profile::Local.presets().len(), PRESETS.len());
    }

    #[test]
    fn the_box_buttons_are_the_demo_show_in_order() {
        let ids: Vec<&str> = BOX_PRESETS.iter().map(|p| p.id).collect();
        assert_eq!(ids, ["box-setup", "box-high", "box-bad", "box-sky"]);
        let flags = "--skip-preflight --wind=0,0 --gust 0";
        let want = [
            (
                "Set-up",
                "direct",
                None,
                "run payloads/brain-px4-demo --node d2 --node d3 --node d4".to_string(),
            ),
            (
                "Rollout",
                "rollout",
                Some("GREEN"),
                format!("rollout payloads/brain-px4-demo-high {flags}"),
            ),
            (
                "Rollout",
                "rollout",
                Some("ROLLED-BACK"),
                format!("rollout payloads/brain-px4-demo-bad {flags}"),
            ),
            (
                "Rollout",
                "rollout",
                Some("ROLLED-BACK"),
                format!("rollout payloads/brain-px4-demo-sky {flags}"),
            ),
        ];
        for (p, (group, kind, expect, line)) in BOX_PRESETS.iter().zip(want) {
            assert_eq!(
                (p.group, p.kind, p.expect, p.line),
                (group, kind, expect, line.as_str()),
                "{}",
                p.id
            );
        }
        // only the set-up is a sequence; its rii step is the preset line
        assert_eq!(
            BOX_PRESETS
                .iter()
                .filter_map(|p| p.action)
                .collect::<Vec<_>>(),
            [SETUP_ID]
        );
        assert_eq!(
            format!("run {}", SETUP_RUN[1..].join(" ")),
            BOX_PRESETS[0].line
        );
        assert_eq!(SETUP_RUN.join(" "), BOX_PRESETS[0].line);
        // the tooltips carry the measured durations and the honest word for E
        assert!(
            BOX_PRESETS[0].tip.contains("2 min")
                && BOX_PRESETS[0].tip.contains("home")
                && BOX_PRESETS[0].tip.contains("resume")
        );
        assert!(BOX_PRESETS[1].tip.contains("8-11 min"));
        assert!(
            BOX_PRESETS[2].tip.contains("2 min")
                && BOX_PRESETS[2].tip.contains("5 min")
                && BOX_PRESETS[2].tip.contains("d3 and d4")
        );
        assert!(
            BOX_PRESETS[3].tip.contains("PROBABLE red") && BOX_PRESETS[3].tip.contains("8.5 min")
        );
        // the guard still holds: the box takes only brain-px4*
        let a = |l: &str| ok(l).args;
        assert!(box_guard(
            Profile::Box,
            &a("rollout payloads/brain-px4-demo-sky --skip-preflight")
        )
        .is_ok());
        assert!(box_guard(Profile::Box, &a("run payloads/brain-v1 --node d2")).is_err());
        assert!(box_guard(Profile::Box, &a("rollout payloads/brain-v2 --waves 1,3")).is_err());
    }

    #[test]
    fn the_box_takes_only_a_brain_px4_project_whatever_the_word_looks_like() {
        let guard = |l: &str| {
            box_guard(
                Profile::Box,
                &l.split_whitespace().map(String::from).collect::<Vec<_>>(),
            )
        };
        // a word without a slash is a project too: the repository root and the folder of all payloads are not releases
        for bad in [
            "rollout .",
            "rollout payloads",
            "run payloads --node d2",
            "preflight .",
            "preflight payloads/brain-v2 --seeds 1-3",
            "rollout payloads/brain-px4-demo --model payloads/models/x.toml",
            "rollout --model=payloads/models/x.toml payloads/brain-px4-demo",
            "rollout payloads/brain-px4-demo-sky ../x",
        ] {
            assert!(guard(bad).is_err(), "{bad}");
        }
        for good in [
            "rollout payloads/brain-px4-demo --skip-preflight --wind=0,0 --gust 0",
            "rollout ./payloads/brain-px4-demo-high/ --waves 1,3",
            "run payloads/brain-px4-demo --node d2 --node d3 --node d4",
            "preflight payloads/brain-px4 --seeds 1-3 --drones 2",
            "rollout payloads/brain-px4-demo --model payloads/brain-px4-demo/model.toml",
            "status",
            "rollouts 3",
            "health --node d2",
        ] {
            assert!(guard(good).is_ok(), "{good}");
        }
        assert!(
            box_guard(Profile::Local, &["rollout".into(), ".".into()]).is_ok(),
            "only the box is guarded"
        );
    }

    #[test]
    fn the_flight_commands_are_fixed_actions() {
        let by = |id: &str| {
            LIVE.iter()
                .find(|a| a.id == id)
                .unwrap_or_else(|| panic!("no {id}"))
        };
        let fleet: Vec<(&str, &str)> = LIVE
            .iter()
            .filter_map(|a| {
                if let Kind::Fleet(c) = a.what {
                    Some((a.id, c))
                } else {
                    None
                }
            })
            .collect();
        assert_eq!(
            fleet,
            [
                ("fleet-home", "home"),
                ("fleet-resume", "resume"),
                ("fleet-status", "status"),
                ("fleet-release-1", "release 1"),
                ("fleet-take-1", "take 1")
            ]
        );
        for a in LIVE {
            assert_eq!(
                a.confirm,
                ["fleet-release-1", "fleet-take-1"].contains(&a.id),
                "{}",
                a.id
            );
            assert_eq!(a.available(Profile::Local), !a.what.box_only(), "{}", a.id);
            assert!(a.available(Profile::Box));
        }
        for id in ["fleet-release-1", "fleet-take-1"] {
            let t = by(id).tip;
            assert!(
                t.contains("landed and is disarmed")
                    && t.contains("Never flown on the real box yet")
                    && t.contains("second click"),
                "{id}"
            );
        }
        // the argument words are plain constants, no shell syntax
        for (_, c) in fleet {
            assert!(c
                .chars()
                .all(|ch| ch.is_ascii_lowercase() || ch.is_ascii_digit() || ch == ' '));
        }
        let (shown, steps, excl) =
            fleet_steps(Kind::Setup, Path::new("S/fleet-box.sh"), Path::new("R/rii"));
        assert!(excl && shown.starts_with("set-up A:"));
        let lines: Vec<String> = steps.iter().map(Step::shown).collect();
        assert_eq!(
            lines,
            [
                "scripts/fleet-box.sh home",
                "rii run payloads/brain-px4-demo --node d2 --node d3 --node d4",
                "scripts/fleet-box.sh resume"
            ]
        );
        assert!(
            !fleet_steps(
                Kind::Fleet("status"),
                Path::new("S/fleet-box.sh"),
                Path::new("R/rii")
            )
            .2,
            "status only looks"
        );
        assert!(
            fleet_steps(
                Kind::Fleet("take 1"),
                Path::new("S/fleet-box.sh"),
                Path::new("R/rii")
            )
            .2
        );
    }

    #[test]
    fn there_is_no_default_box_host() {
        // an unset or unusable RII_BOX gives no host (the box actions then refuse), never a built-in one
        assert!(box_host().is_none() || valid_host(&box_host().unwrap()));
        assert!(NO_BOX.contains("RII_BOX"));
    }

    /// Write an executable stand-in script and wait until it can be started. A file written a moment ago can still be open
    /// for writing in a child that another test's thread forked at that very moment (it holds a copy of the descriptor until
    /// it execs): starting the script then fails with "Text file busy". So the script is run once with `--ready` (it is made
    /// to answer that and exit) until that works: nothing holds it open after that, and nothing new can, the writer is closed.
    fn script(path: &Path, body: &str) {
        use std::os::unix::fs::PermissionsExt;
        let body = body.replacen(
            "#!/bin/sh\n",
            "#!/bin/sh\n[ \"$1\" = --ready ] && exit 0\n",
            1,
        );
        std::fs::write(path, body).unwrap();
        std::fs::set_permissions(path, std::fs::Permissions::from_mode(0o755)).unwrap();
        for _ in 0..2000 {
            match std::process::Command::new(path).arg("--ready").output() {
                Err(e) if e.raw_os_error() == Some(26) => {
                    std::thread::sleep(std::time::Duration::from_millis(5))
                }
                r => {
                    r.unwrap();
                    return;
                }
            }
        }
        panic!("{} stays busy", path.display());
    }

    /// A stand-in for scripts/fleet-box.sh and for rii: each appends its first word to `calls` and exits with the code
    /// given for it. Nothing here touches the box.
    fn stub(tag: &str, home: i32, run: i32, resume: i32) -> (PathBuf, Arc<Term>, Arc<Bus>) {
        let dir = std::env::temp_dir().join(format!("rii-ui-flight-{}-{tag}", std::process::id()));
        std::fs::create_dir_all(&dir).unwrap();
        let box_script = dir.join("fleet-box.sh");
        let body = format!("#!/bin/sh\necho \"$*\" >> '{d}/calls'\necho \"box says $*\"\ncase \"$1\" in home) exit {home};; resume) exit {resume};; esac\nexit 0\n", d = dir.display());
        script(&box_script, &body);
        let rii = dir.join("rii");
        script(
            &rii,
            &format!(
                "#!/bin/sh\necho \"rii $*\" >> '{d}/calls'\necho \"rii got $*\"\nexit {run}\n",
                d = dir.display()
            ),
        );
        let ssh = dir.join("ssh");
        script(&ssh, "#!/bin/sh\nexit 0\n"); // the box answers
        let bus = Arc::new(Bus::new(json!({})));
        let cfg = TermCfg {
            rii,
            root: root(),
            profile: Profile::Box,
            env: vec![],
            nodes: nodes(),
            box_script,
            ssh,
            host: "test-box".into(),
        };
        (dir, Arc::new(Term::new(cfg, bus.clone())), bus)
    }

    fn calls(dir: &Path) -> Vec<String> {
        std::fs::read_to_string(dir.join("calls"))
            .unwrap_or_default()
            .lines()
            .map(String::from)
            .collect()
    }

    fn transcript(bus: &Bus) -> String {
        bus.read(|s| {
            s.term
                .iter()
                .map(|c| c["x"].as_str().unwrap().to_string())
                .collect()
        })
    }

    #[tokio::test]
    async fn a_missing_rii_binary_is_one_line_that_names_the_fix() {
        let (dir, term, _) = stub("norii", 0, 0, 0);
        std::fs::remove_file(dir.join("rii")).unwrap();
        let e = term.start("status").unwrap_err();
        assert_eq!(e, RII_NOT_BUILT);
        assert!(
            e.contains("pixi run cargo build --release --manifest-path fleet/Cargo.toml -p rii")
                && !e.contains("os error"),
            "{e}"
        );
        assert!(
            term.start("ls").unwrap_err().contains("unknown subcommand"),
            "a bad line says what is wrong with it first"
        );
        // the set-up runs rii in its second step: it must not send the drones home and fail afterwards
        assert_eq!(term.start_live(SETUP_ID, false).unwrap_err(), RII_NOT_BUILT);
        assert!(calls(&dir).is_empty(), "nothing ran: {:?}", calls(&dir));
        // the steps that need no rii still run
        let (_, t) = term.start_live("fleet-status", false).unwrap();
        t.await.unwrap();
        assert_eq!(calls(&dir), ["status"]);
        // if it vanishes after the check, the start says the same
        let step = Step {
            title: String::new(),
            program: dir.join("rii"),
            args: vec![],
            if_failed: String::new(),
        };
        assert_eq!(start_step(&step, &dir, &[]).unwrap_err(), RII_NOT_BUILT);
        assert!(rii_missing(&dir.join("rii")).is_some() && rii_missing(&dir.join("ssh")).is_none());
        let _ = std::fs::remove_dir_all(&dir);
    }

    #[tokio::test]
    async fn the_set_up_is_home_then_run_then_resume() {
        let (dir, term, bus) = stub("ok", 0, 0, 0);
        let (id, task) = term.start_live(SETUP_ID, false).unwrap();
        task.await.unwrap();
        assert_eq!(
            calls(&dir),
            [
                "home",
                "rii run payloads/brain-px4-demo --node d2 --node d3 --node d4",
                "resume"
            ]
        );
        let t = transcript(&bus);
        assert!(
            t.contains("step 1 of 3: home")
                && t.contains("step 2 of 3")
                && t.contains("step 3 of 3: resume"),
            "{t}"
        );
        assert!(
            t.contains("box says home")
                && t.contains("rii got run payloads/brain-px4-demo")
                && t.contains("box says resume"),
            "{t}"
        );
        assert!(!t.contains("FAILED"), "{t}");
        let j = bus.read(|s| s.jobs[&id].clone());
        assert_eq!(
            (j["state"].as_str(), j["code"].as_i64(), j["live"].as_str()),
            (Some("exited"), Some(0), Some(SETUP_ID))
        );
        let _ = std::fs::remove_dir_all(&dir);
    }

    #[tokio::test]
    async fn the_set_up_stops_at_the_first_failing_step() {
        // home fails (e.g. a drone still in the air after 8 min: exit 3): nothing is installed, nothing resumed
        let (dir, term, bus) = stub("home", 3, 0, 0);
        let (id, task) = term.start_live(SETUP_ID, false).unwrap();
        task.await.unwrap();
        assert_eq!(calls(&dir), ["home"]);
        let t = transcript(&bus);
        assert!(
            t.contains("STEP 1 OF 3 FAILED (home)")
                && t.contains("Nothing was installed")
                && t.contains("resume patrol"),
            "{t}"
        );
        assert_eq!(bus.read(|s| s.jobs[&id]["code"].as_i64()), Some(3));
        let _ = std::fs::remove_dir_all(&dir);
        // rii run fails: no resume, and the page is told the drones are still standing down
        let (dir, term, bus) = stub("run", 0, 7, 0);
        let (id, task) = term.start_live(SETUP_ID, false).unwrap();
        task.await.unwrap();
        assert_eq!(
            calls(&dir),
            [
                "home",
                "rii run payloads/brain-px4-demo --node d2 --node d3 --node d4"
            ]
        );
        let t = transcript(&bus);
        assert!(
            t.contains("STEP 2 OF 3 FAILED")
                && t.contains("still standing down")
                && t.contains("resume patrol"),
            "{t}"
        );
        assert!(!t.contains("step 3 of 3"), "{t}");
        assert_eq!(
            (
                bus.read(|s| s.jobs[&id]["code"].as_i64()),
                bus.read(|s| s.jobs[&id]["state"].as_str().map(String::from))
            ),
            (Some(7), Some("exited".into()))
        );
        let _ = std::fs::remove_dir_all(&dir);
        // resume fails
        let (dir, term, bus) = stub("resume", 0, 0, 5);
        let (_, task) = term.start_live(SETUP_ID, false).unwrap();
        task.await.unwrap();
        assert_eq!(calls(&dir).len(), 3);
        assert!(
            transcript(&bus).contains("STEP 3 OF 3 FAILED")
                && transcript(&bus).contains("still standing down")
        );
        let _ = std::fs::remove_dir_all(&dir);
    }

    #[tokio::test]
    async fn the_flight_commands_run_fixed_words_and_the_drone_1_ones_need_the_second_click() {
        let (dir, term, bus) = stub("cmds", 0, 0, 0);
        for (id, word) in [
            ("fleet-home", "home"),
            ("fleet-resume", "resume"),
            ("fleet-status", "status"),
        ] {
            let (_, t) = term.start_live(id, false).unwrap();
            t.await.unwrap();
            assert_eq!(calls(&dir).last().unwrap(), word);
        }
        for id in ["fleet-release-1", "fleet-take-1"] {
            let e = term.start_live(id, false).unwrap_err();
            assert!(e.contains("second click"), "{e}");
        }
        assert_eq!(calls(&dir).len(), 3, "an unconfirmed click runs nothing");
        let (_, t) = term.start_live("fleet-release-1", true).unwrap();
        t.await.unwrap();
        let (_, t) = term.start_live("fleet-take-1", true).unwrap();
        t.await.unwrap();
        assert_eq!(&calls(&dir)[3..], ["release 1", "take 1"]);
        assert!(term
            .start_live("fleet-nope", true)
            .unwrap_err()
            .contains("no live action"));
        assert!(transcript(&bus).contains("$ scripts/fleet-box.sh release 1"));
        let _ = std::fs::remove_dir_all(&dir);
        // the local mission control never offers them
        let bus = Arc::new(Bus::new(json!({})));
        let local = Arc::new(Term::new(
            TermCfg {
                rii: PathBuf::from("/nonexistent/rii"),
                root: root(),
                profile: Profile::Local,
                env: vec![],
                nodes: nodes(),
                box_script: PathBuf::from("/nonexistent/fleet-box.sh"),
                ssh: PathBuf::from("/nonexistent/ssh"),
                host: String::new(),
            },
            bus,
        ));
        assert!(local
            .start_live("fleet-home", true)
            .unwrap_err()
            .contains("only offered by mission control of the box"));
        assert!(local.start_live(SETUP_ID, true).is_err());
    }

    #[tokio::test]
    async fn a_box_that_does_not_answer_over_ssh_ends_the_action_at_once() {
        // ssh that hangs (the VPN login check): every box action ends within the 8 s limit, with the reason, and runs nothing
        let (dir, term, bus) = stub("nossh", 0, 0, 0);
        script(&dir.join("ssh"), "#!/bin/sh\nexec sleep 60\n");
        for id in ["fleet-home", "model-good", SETUP_ID] {
            let t0 = std::time::Instant::now();
            let (job, task) = term.start_live(id, false).unwrap();
            task.await.unwrap();
            assert!(
                t0.elapsed() < std::time::Duration::from_secs(10),
                "{id}: {:?}",
                t0.elapsed()
            );
            let j = bus.read(|s| s.jobs[&job].clone());
            assert_eq!(
                (j["state"].as_str(), j["code"].as_i64()),
                (Some("exited"), Some(255)),
                "{id}"
            );
        }
        let t = transcript(&bus);
        let want = "the box does not answer over ssh: run \"ssh test-box true\" in a terminal and pass the login check";
        assert!(t.contains(want), "{t}");
        assert!(calls(&dir).is_empty(), "nothing ran: {:?}", calls(&dir));
        let _ = std::fs::remove_dir_all(&dir);
    }

    /// Is this process alive (a zombie is not)?
    fn alive(pid: u32) -> bool {
        // `ps`, not /proc: macOS has no /proc.
        let out = std::process::Command::new("ps")
            .args(["-o", "stat=", "-p", &pid.to_string()])
            .output()
            .expect("ps runs");
        out.status.success() && !String::from_utf8_lossy(&out.stdout).trim().starts_with('Z')
    }

    #[tokio::test]
    async fn stop_ends_the_whole_process_group_and_a_job_that_asks_the_box_is_stopped_before_it_runs(
    ) {
        use std::time::{Duration, Instant};
        // A script that starts a long child of its own and waits for it: Stop must reach the child too.
        let (dir, term, bus) = stub("stop", 0, 0, 0);
        script(
            &dir.join("fleet-box.sh"),
            &format!(
                "#!/bin/sh
sleep 300 &
echo $! > '{d}/gc'
wait
",
                d = dir.display()
            ),
        );
        let (id, task) = term.start_live("fleet-home", false).unwrap();
        let t0 = Instant::now();
        let gc = loop {
            if let Some(p) = std::fs::read_to_string(dir.join("gc"))
                .ok()
                .and_then(|s| s.trim().parse::<u32>().ok())
            {
                break p;
            }
            assert!(
                t0.elapsed() < Duration::from_secs(10),
                "the script did not start"
            );
            tokio::time::sleep(Duration::from_millis(50)).await;
        };
        assert!(alive(gc));
        assert_eq!(term.stop(Some(id)), [id]);
        tokio::time::timeout(Duration::from_secs(10), task)
            .await
            .expect("the job ends")
            .unwrap();
        let t1 = Instant::now();
        while alive(gc) && t1.elapsed() < Duration::from_secs(5) {
            tokio::time::sleep(Duration::from_millis(50)).await;
        }
        assert!(!alive(gc), "what the script started is stopped with it");
        assert_eq!(
            bus.read(|s| s.jobs[&id]["state"].as_str().map(String::from)),
            Some("stopped".into())
        );
        let _ = std::fs::remove_dir_all(&dir);

        // A box action is asking the box (no process of the job to signal yet, pid 0): the stop is not lost.
        let (dir, term, bus) = stub("stopprobe", 0, 0, 0);
        script(
            &dir.join("ssh"),
            "#!/bin/sh
exec sleep 1
",
        );
        let (id, task) = term.start_live("fleet-home", false).unwrap();
        assert_eq!(
            term.stop(Some(id)),
            [id],
            "a job whose process has not started is stopped too"
        );
        task.await.unwrap();
        assert!(calls(&dir).is_empty(), "nothing ran: {:?}", calls(&dir));
        assert_eq!(
            bus.read(|s| s.jobs[&id]["state"].as_str().map(String::from)),
            Some("stopped".into())
        );
        assert!(
            term.stop(None).is_empty(),
            "a finished job is not there to stop"
        );
        let _ = std::fs::remove_dir_all(&dir);
    }

    #[tokio::test]
    async fn a_flight_command_is_one_change_at_a_time() {
        let (dir, term, _) = stub("busy", 0, 0, 0);
        // a slow home holds the lock
        script(&dir.join("fleet-box.sh"), "#!/bin/sh\nsleep 1\n");
        let (_, first) = term.start_live("fleet-home", false).unwrap();
        tokio::time::sleep(std::time::Duration::from_millis(200)).await;
        assert!(term
            .start_live("fleet-resume", false)
            .unwrap_err()
            .starts_with("busy:"));
        assert!(term
            .start("rollout payloads/brain-px4-demo-high --skip-preflight --wind=0,0 --gust 0")
            .unwrap_err()
            .starts_with("busy:"));
        let (_, look) = term.start_live("fleet-status", false).unwrap();
        look.await.unwrap();
        first.await.unwrap();
        let _ = std::fs::remove_dir_all(&dir);
    }

    #[test]
    fn anything_but_rii_with_its_own_settings_is_refused() {
        assert!(refused("status; rm -rf /").contains("no shell"));
        assert!(refused("status | cat").contains("no shell"));
        assert!(refused("rollout $HOME").contains("no shell"));
        assert!(
            refused("rollout payloads/brain-v2 --twin /bin/sh").contains("--twin is not allowed")
        );
        assert!(refused("status --fleet=/tmp/x.toml").contains("--fleet is not allowed"));
        assert!(refused("forward payloads/hello-port --node d1").contains("not run from the page"));
        assert!(refused("ls").contains("unknown subcommand"));
        assert!(refused("rollout /etc").contains("inside the repository"));
        assert!(refused("rollout payloads/../../x").contains("inside the repository"));
        assert!(refused("rollout ~/x").contains("inside the repository"));
        assert!(refused("rollout payloads/nope").contains("no such path"));
        assert!(refused("rollout payloads/models").contains("no pixi.toml"));
        // A model is a manifest (.toml), nothing else (the network alone is not a model the agent takes).
        assert!(
            refused("rollout payloads/brain-v2 --model payloads/models/boat-good.onnx")
                .contains("not a model file")
        );
        assert!(
            refused("rollout payloads/brain-v1 --model payloads/brain-v1").contains("model file")
        );
        assert!(refused("stop --node d9").contains("no device 'd9'"));
        assert!(refused("stop").contains("needs --node"));
        assert!(refused("system").contains("needs --node"));
        assert!(refused("rollout payloads/brain-v2 --waves 1,x").contains("wave sizes"));
        assert!(refused("preflight payloads/brain-v3 --seeds 1-1000").contains("seeds"));
        assert!(refused("rollout payloads/brain-v2 --waves 1,3 --waves 2").contains("twice"));
        assert!(refused("status now").contains("too many words"));
        assert!(refused("rollout payloads/brain-v2 --force").contains("not a flag"));
        assert!(refused("rollout \"payloads/brain-v2").contains("quote"));
    }

    #[test]
    fn every_preset_is_word_for_word_a_step_of_demo_three() {
        let script = std::fs::read_to_string(root().join("scripts/demo-three.sh")).unwrap();
        for p in PRESETS {
            let want = match (p.expect, p.line.strip_prefix("rollout ")) {
                (Some(v), Some(rest)) => format!("{v} {rest}"),
                _ => format!("\"$BIN/rii\" {}", p.line),
            };
            assert!(
                script.contains(&want),
                "scripts/demo-three.sh has no step `{want}` (preset {})",
                p.id
            );
        }
        let in_script = script.matches("\nrollout \"").count();
        assert_eq!(
            PRESETS.iter().filter(|p| p.expect.is_some()).count(),
            in_script,
            "a rollout of the demo has no preset"
        );
    }

    #[test]
    fn the_live_row_is_fixed_argv_and_the_host_is_plain() {
        let (prog, args) = live_argv(Kind::Box("model none"), "user@box");
        assert_eq!(prog, "ssh");
        assert_eq!(args.last().unwrap(), &format!("{} model none", box_run()));
        assert!(box_run().ends_with("/live/run.sh"));
        assert_eq!(&args[args.len() - 3..args.len() - 1], ["--", "user@box"]);
        assert_eq!(live_argv(Kind::Qgc, "x").1, ["-a", "QGroundControl"]);
        assert_eq!(
            live_argv(Kind::Rerun, "user@box").1,
            ["--connect", "rerun+http://box:9877/proxy"]
        );
        // no viewer is connected to a host nobody uses
        assert!(viewer_open(&[
            "--connect".into(),
            "rerun+http://no-such-box.invalid:9877/proxy".into()
        ])
        .is_none());
        for bad in ["-oProxyCommand=x", "a b", "a;b", "a@b@c", "$(x)"] {
            assert!(!valid_host(bad), "{bad}");
        }
        assert!(valid_host("user@10.0.0.5") && valid_host("box"));
        let ids: Vec<&str> = LIVE.iter().map(|a| a.id).collect();
        assert_eq!(
            ids.len(),
            8 + 1 + 5,
            "the 8 of the live row, the set-up, the five flight commands"
        );
        assert!(start_unknown_is_refused());
    }

    fn start_unknown_is_refused() -> bool {
        LIVE.iter().all(|a| a.id != "shell")
    }

    #[test]
    fn a_character_split_between_two_reads_comes_out_whole() {
        let bytes = "wave → d1".as_bytes();
        let mut carry = bytes[..7].to_vec();
        let a = take_text(&mut carry);
        carry.extend_from_slice(&bytes[7..]);
        let b = take_text(&mut carry);
        assert_eq!(format!("{a}{b}"), "wave → d1");
    }

    #[tokio::test]
    async fn a_command_streams_its_output_and_a_second_change_waits_for_the_first() {
        let bus = Arc::new(Bus::new(json!({})));
        // A stand-in for rii that prints its arguments, slowly.
        let dir = std::env::temp_dir().join(format!("rii-ui-term-{}", std::process::id()));
        std::fs::create_dir_all(&dir).unwrap();
        let fake = dir.join("rii");
        script(
            &fake,
            "#!/bin/sh\necho \"args: $*\"\necho oops >&2\nsleep 1\nexit 3\n",
        );
        let term = Arc::new(Term::new(
            TermCfg {
                rii: fake,
                root: root(),
                profile: Profile::Local,
                env: vec![],
                nodes: nodes(),
                box_script: PathBuf::from("/nonexistent/fleet-box.sh"),
                ssh: PathBuf::from("/nonexistent/ssh"),
                host: String::new(),
            },
            bus.clone(),
        ));
        let (id, first) = term
            .start("rii rollout payloads/brain-v2 --waves 1,3")
            .unwrap();
        tokio::time::sleep(std::time::Duration::from_millis(300)).await;
        let busy = term.start("dock --node d1 on").unwrap_err();
        assert!(
            busy.starts_with("busy: `rii rollout payloads/brain-v2 --waves 1,3`"),
            "{busy}"
        );
        let (_, read_only) = term.start("status").unwrap();
        first.await.unwrap();
        read_only.await.unwrap();
        assert_eq!(id, 1);
        let text: String = bus.read(|s| {
            s.term
                .iter()
                .map(|c| c["x"].as_str().unwrap().to_string())
                .collect()
        });
        assert!(
            text.starts_with("$ rii rollout payloads/brain-v2 --waves 1,3\n"),
            "{text}"
        );
        assert!(
            text.contains("args: rollout payloads/brain-v2 --waves 1,3\n")
                && text.contains("oops\n")
                && text.contains("(exit 3 · "),
            "{text}"
        );
        assert_eq!(bus.read(|s| s.jobs[&1]["code"].as_i64()), Some(3));
        let _ = std::fs::remove_dir_all(&dir);
    }
}
