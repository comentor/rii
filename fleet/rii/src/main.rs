use anyhow::{anyhow, bail, Result};
use clap::{Parser, Subcommand};
use rii::{
    find_twin, fly_scenes, forward, list_rollouts, parse_seeds, preflight_scenes, rollout, Fleet,
    RolloutOpts, Rollouts,
};
use rii_proto::{evaluate, pack, read_manifest, read_project, DeviceState, Health};
use std::path::PathBuf;

/// rii — a mini fleet manager: releases and models to devices, in waves, with a rollback.
#[derive(Parser)]
#[command(version)]
struct Cli {
    /// The fleet registry
    #[arg(long, env = "RII_FLEET", default_value = "fleet.toml", global = true)]
    fleet: PathBuf,
    #[command(subcommand)]
    cmd: Cmd,
}

#[derive(Subcommand)]
enum PkiCmd {
    /// Make a new CA in CA_DIR (`ca.crt` and `ca.key`, mode 0600; the key never leaves the operator's machine). Refuses to replace one.
    Init {
        ca_dir: PathBuf,
        /// How long the CA is good for, days
        #[arg(long, default_value_t = 3650)]
        days: u32,
    },
    /// Make `NAME.crt` and `NAME.key` (and a copy of `ca.crt`) in OUT for each NAME, signed by the CA of CA_DIR.
    Issue {
        ca_dir: PathBuf,
        #[arg(long)]
        out: PathBuf,
        /// A host name or address the device answers to (repeat it); `localhost`, `127.0.0.1` and the name itself are always in
        #[arg(long = "host")]
        hosts: Vec<String>,
        /// How long the certificate is good for, days
        #[arg(long, default_value_t = 365)]
        days: u32,
        #[arg(required = true)]
        names: Vec<String>,
    },
}

#[derive(Subcommand)]
enum Cmd {
    /// Make the operator's key pair: OUT (mode 0600, never in git) signs releases and orders, OUT.pub is what the agents are
    /// started with (`--operator-keys`). Refuses to write over a key.
    Keygen {
        /// Where the private key goes, e.g. out/rii/operator.key
        out: PathBuf,
    },
    /// The fleet's certificates (mutual TLS): `rii pki init CA` makes the CA, `rii pki issue CA --out DIR NAME…` a certificate per
    /// name (a device's name, or `operator` / `ui`). Run on the machine that holds the CA, which is the operator's.
    Pki {
        #[command(subcommand)]
        cmd: PkiCmd,
    },
    /// Write a device's public key into the fleet file, so that its reports are accepted (only from that key). With no
    /// `--pubkey` the device is asked for its key over the network: compare the fingerprint with the one its agent printed
    /// when it started; the answer of a network you do not trust proves nothing.
    Enroll {
        /// The device name in the fleet file
        device: String,
        /// The device's public key (hex), as `rii-agent identity <root>` prints it
        #[arg(long)]
        pubkey: Option<String>,
    },
    /// The fleet at a glance: desired against actual per drone, read through the hubs (a drone is
    /// not asked); `--direct` asks every device itself
    Status {
        /// Ask every device on its own port (a fleet without hubs, or to see the device's own view)
        #[arg(long)]
        direct: bool,
    },
    /// Send a project to devices and start it (no waves, no checks)
    Run {
        /// The project folder with pixi.toml
        project: PathBuf,
        /// A device name; repeat for several, or `all` (every drone)
        #[arg(long, required = true)]
        node: Vec<String>,
    },
    /// The payload's log from a device
    Logs {
        #[arg(long)]
        node: String,
        /// Stay on the live stream
        #[arg(long, short)]
        follow: bool,
        #[arg(long, default_value_t = 40)]
        tail: usize,
    },
    /// Stop the payload on a device (SIGTERM, then SIGKILL after the stop timeout)
    Stop {
        #[arg(long)]
        node: String,
    },
    /// Go back to a code release (or, with --model, a model). `--to <id>` goes to that one and does
    /// nothing when the device is already there, so it is safe to repeat; without it, one step back
    /// from what is current now (relative: a second call goes one step further)
    Rollback {
        #[arg(long)]
        node: String,
        #[arg(long)]
        model: bool,
        /// The release (or model) id to go back to
        #[arg(long)]
        to: Option<String>,
    },
    /// The last health report of a device, held against the bounds of a project
    Health {
        #[arg(long)]
        node: String,
        /// The project whose health bounds to apply (its [tool.rii] policy)
        project: Option<PathBuf>,
    },
    /// Set parameters live: `rii set d1 agl=75 speed=9`, or `rii set all reserve=0.25`. The values are checked against the registry
    /// and the release's envelope first; one refused value refuses all of them and nothing is written. `name=default` drops an
    /// override. A value outside the envelope needs a config rollout (not built yet).
    Set {
        /// A drone, or `all`
        target: String,
        /// name=value words
        #[arg(required = true)]
        values: Vec<String>,
    },
    /// Order a drone in flight: hold (position and height) · return (to its hub) · land-here (down where it is: over water the
    /// drone is counted as lost, so it needs --yes) · resume (back to the patrol).
    #[command(name = "cmd")]
    Order {
        /// A drone, or `all`
        target: String,
        /// hold, return, land-here or resume
        name: String,
        /// Confirm land-here
        #[arg(long)]
        yes: bool,
    },
    /// Say by hand whether a device is on the pad
    Dock {
        #[arg(long)]
        node: String,
        /// on or off
        state: String,
    },
    /// Open the project's [tool.rii.ports] of a device on this machine
    Forward {
        project: PathBuf,
        #[arg(long)]
        node: String,
        /// Added to every port number on this machine
        #[arg(long, default_value_t = 0)]
        offset: u16,
    },
    /// Roll a release (or a model) out to the drones in waves, the canary first
    Rollout {
        /// The project folder with pixi.toml
        project: PathBuf,
        /// Sizes of the waves, e.g. 1,3 (default: [tool.rii] waves)
        #[arg(long, value_delimiter = ',')]
        waves: Option<Vec<usize>>,
        /// Roll out this model file; the code release stays as it is
        #[arg(long)]
        model: Option<PathBuf>,
        /// Wind for the pre-flight and for the stub's sorties, m/s east,north — e.g. --wind=-4,-3
        #[arg(long, value_delimiter = ',', allow_hyphen_values = true)]
        wind: Option<Vec<f64>>,
        #[arg(long)]
        gust: Option<f64>,
        /// A model rollout: the light its canary flies the model in, day or evening (default: [tool.rii.preflight] light, else day). A code rollout flies no boats and ignores it
        #[arg(long, value_parser = ["day", "evening"])]
        light: Option<String>,
        /// Go straight to the canary
        #[arg(long)]
        skip_preflight: bool,
        /// The twin binary (default: next to rii, or RII_TWIN)
        #[arg(long)]
        twin: Option<PathBuf>,
        /// The patrol site folder the twin flies over
        #[arg(long, env = "RII_SITE", default_value = include_str!("../../../patrol/DEFAULT_SITE"))]
        site: PathBuf,
        /// Send every drone the bytes itself, for a fleet without hubs (default: the hubs get the artifact once and the drones fetch it)
        #[arg(long)]
        direct: bool,
    },
    /// What a device is and runs: OS, hardware, GPU and drivers, the release's environment, the payload
    System {
        #[arg(long)]
        node: String,
        /// Every package the active release's pixi.lock resolves for the device
        #[arg(long)]
        packages: bool,
        /// The packages that differ from the previous release's
        #[arg(long)]
        diff: bool,
        /// The whole report as JSON
        #[arg(long)]
        json: bool,
    },
    /// The history of rollouts; with a number, every step of that one
    Rollouts { n: Option<u32> },
    /// The pre-flight of a project alone, seed by seed, with no fleet: what a rollout would decide
    Preflight {
        /// The project folder with pixi.toml
        project: PathBuf,
        /// Seeds: 1-20, 1,4,7 or 5 (default: 1..=[preflight] seeds)
        #[arg(long)]
        seeds: Option<String>,
        /// Drones in the fleet; the candidate flies as drone 1 in the canary layout
        #[arg(long, default_value_t = 4)]
        drones: usize,
        #[arg(long)]
        twin: Option<PathBuf>,
        #[arg(long, env = "RII_SITE", default_value = include_str!("../../../patrol/DEFAULT_SITE"))]
        site: PathBuf,
    },
}

/// The first 12 characters of a lock hash, for a table. The hash comes from a device, so it is cut on a
/// character boundary: a device that sends something else than hex must not make the CLI panic.
fn lock_prefix(s: &str) -> &str {
    s.char_indices().nth(12).map_or(s, |(i, _)| &s[..i])
}

fn short(s: &Option<String>) -> String {
    s.clone().unwrap_or_else(|| "—".into())
}

/// What the payload runs on: the libraries it reports, else how its environment was made.
fn env_column(s: &DeviceState) -> String {
    if let Some(l) = Health::libs_line(&s.libs) {
        return l;
    }
    match (&s.env_prefix, &s.env) {
        (Some(_), _) => "pixi env (no report from the payload yet)".into(),
        (None, Some(n)) if n.starts_with("skipped") => {
            "— (no pixi.lock: the agent's own tools)".into()
        }
        (None, Some(n)) => n.clone(),
        (None, None) => "—".into(),
    }
}

/// What `rii rollout` exits with for a verdict (docs/interfaces.md). Every non-green verdict used to be 3, so a script
/// could not tell a red pre-flight (nothing was touched) from a rolled-back rollout from a fleet that may be mixed.
/// 1 is an error (rii could not do it) and 2 is the argument parser's: neither is a verdict.
fn verdict_exit_code(verdict: &str) -> i32 {
    match verdict {
        "green" => 0,
        "red-preflight" => 3,
        "rolled-back" => 4,
        "held" => 5,
        "partial" => 6,
        // `failed`, and anything a newer rii may add: not success, and the fleet may be mixed.
        _ => 7,
    }
}

#[tokio::main]
async fn main() {
    if let Err(e) = real_main().await {
        eprintln!("rii: {e:#}");
        std::process::exit(1);
    }
}

/// The pre-flight of a project, seed by seed: what a rollout of it would decide, and why.
fn preflight_table(
    project: &std::path::Path,
    seeds: Option<String>,
    drones: usize,
    twin: Option<PathBuf>,
    site: PathBuf,
) -> Result<()> {
    let m = rii::read_release(project)?;
    let pf = m
        .preflight
        .clone()
        .ok_or_else(|| anyhow!("{} has no [preflight]", project.display()))?;
    let seeds = match seeds {
        Some(s) => parse_seeds(&s)?,
        None => rii::preflight_seeds(&pf),
    };
    let (wind, gust) = (pf.wind.unwrap_or([0.0, 0.0]), pf.gust.unwrap_or(0.0));
    let scenes = preflight_scenes(&pf, wind, gust, &seeds, 1, drones).ok_or_else(|| {
        anyhow!(
            "{}: [tool.rii.preflight] names no candidate logic",
            project.display()
        )
    })?;
    let twin = find_twin(twin.as_deref());
    let t0 = std::time::Instant::now();
    let results = fly_scenes(
        &twin,
        &site,
        pf.minutes.unwrap_or(30.0),
        &scenes,
        &m.health,
        &m.require,
    )?;
    let n = |r: &rii::SceneResult, k: &str| r.numbers.get(k).copied().flatten();
    let f = |v: Option<f64>| v.map(|v| format!("{v:.4}")).unwrap_or_else(|| "—".into());
    println!(
        "pre-flight of {}: candidate {}, {} drones",
        project.display(),
        pf.candidate.as_deref().unwrap_or("?"),
        drones
    );
    println!(
        "  canary layout: fleet {}, wind {wind:?} gust {gust}; the candidate (drone 1) is judged",
        scenes[0].fleet
    );
    if let Some(st) = &pf.stress {
        println!("  stress: the whole fleet on the candidate, {} m/s from {} compass points, gust {}; every drone judged", st.speed.unwrap_or(5.0), st.winds().len(), st.gust());
    }
    let bound = |k: &str| {
        m.health
            .get(k)
            .map(|b| {
                rii_proto::Check {
                    name: k.into(),
                    value: None,
                    min: b.min,
                    max: b.max,
                    verdict: rii_proto::Verdict::Skipped,
                    required: false,
                }
                .bound()
            })
            .unwrap_or_else(|| "none".into())
    };
    println!("  rce = worst way home, fact − forecast, share of the battery (bound {}); landing = lowest landing charge (bound {})", bound("return_cost_error"), bound("min_landing_charge"));
    println!();
    println!(
        "{:<5} {:<24} {:<44} VERDICT",
        "SEED", "CANARY LAYOUT", "STRESS (worst of every wind and drone)"
    );
    println!(
        "{:<5} {:<8} {:<7} {:<7} {:<6} {:<8} {:<7} {:<21} ",
        "", "rce", "landing", "", "red", "rce", "landing", "worst wind"
    );
    let mut red_seeds = 0;
    for seed in &seeds {
        let base = results
            .iter()
            .find(|r| r.scene.seed == *seed && !r.scene.stress);
        let st: Vec<&rii::SceneResult> = results
            .iter()
            .filter(|r| r.scene.seed == *seed && r.scene.stress)
            .collect();
        let worst = st.iter().max_by(|a, b| {
            n(a, "return_cost_error")
                .unwrap_or(f64::MIN)
                .total_cmp(&n(b, "return_cost_error").unwrap_or(f64::MIN))
        });
        let st_land = st
            .iter()
            .filter_map(|r| n(r, "min_landing_charge"))
            .fold(None, |a: Option<f64>, x| Some(a.map_or(x, |a| a.min(x))));
        let red = base.is_some_and(|r| r.red.is_some())
            || st.iter().any(|r| r.red.is_some())
            || results.iter().any(|r| {
                r.scene.seed == *seed
                    && !r.scene.stress
                    && r.scene.label != "canary layout"
                    && r.red.is_some()
            });
        red_seeds += red as usize;
        println!(
            "{:<5} {:<8} {:<7} {:<7} {:<6} {:<8} {:<7} {:<21} {}",
            seed,
            f(base.and_then(|r| n(r, "return_cost_error"))),
            f(base.and_then(|r| n(r, "min_landing_charge"))),
            if base.is_some_and(|r| r.red.is_some()) {
                "RED"
            } else {
                "green"
            },
            format!(
                "{}/{}",
                st.iter().filter(|r| r.red.is_some()).count(),
                st.len()
            ),
            f(worst.and_then(|r| n(r, "return_cost_error"))),
            f(st_land),
            worst.map(|r| r.scene.label.clone()).unwrap_or_default(),
            if red { "RED" } else { "green" }
        );
    }
    // The other scenes: one line each, over every seed.
    let mut labels: Vec<&str> = Vec::new();
    for r in results
        .iter()
        .filter(|r| !r.scene.stress && r.scene.label != "canary layout")
    {
        if !labels.contains(&r.scene.label.as_str()) {
            labels.push(&r.scene.label);
        }
    }
    if !labels.is_empty() {
        println!();
        println!("Other scenes (every drone but a silenced one judged): seeds red / worst of the health numbers and of the scene's own");
    }
    for l in labels {
        let rs: Vec<&rii::SceneResult> = results.iter().filter(|r| r.scene.label == l).collect();
        let mut keys: Vec<&str> = vec![
            "min_landing_charge",
            "return_cost_error",
            "auction_conflicts",
        ];
        keys.extend(
            ["retake_s", "boats_found"]
                .into_iter()
                .filter(|k| rs[0].numbers.contains_key(*k)),
        );
        let worst: Vec<String> = keys
            .iter()
            .map(|k| {
                let vals: Vec<f64> = rs.iter().filter_map(|r| n(r, k)).collect();
                let low = matches!(*k, "min_landing_charge" | "boats_found");
                let w = if low {
                    vals.iter().copied().reduce(f64::min)
                } else {
                    vals.iter().copied().reduce(f64::max)
                };
                format!("{k} {}", f(w))
            })
            .collect();
        println!(
            "  {l}: red on {} of {} seeds; {}",
            rs.iter().filter(|r| r.red.is_some()).count(),
            rs.len(),
            worst.join(" · ")
        );
    }
    let first = results.iter().find(|r| r.red.is_some());
    println!();
    println!(
        "red on {red_seeds} of {} seeds ({} runs of the twin in {:.1} s)",
        seeds.len(),
        results.len(),
        t0.elapsed().as_secs_f64()
    );
    if let Some(r) = first {
        println!(
            "first red: seed {}, {}, {}",
            r.scene.seed,
            r.scene.label,
            r.red.as_deref().unwrap_or("")
        );
    }
    Ok(())
}

fn bytes(b: Option<u64>) -> String {
    match b {
        None => "—".into(),
        Some(b) if b >= 1 << 30 => format!("{:.1} GiB", b as f64 / (1u64 << 30) as f64),
        Some(b) if b >= 1 << 20 => format!("{:.0} MiB", b as f64 / (1u64 << 20) as f64),
        Some(b) => format!("{:.0} KiB", b as f64 / 1024.0),
    }
}

/// `rii system`: the report for a person, one fact a line; unknown facts are a dash.
fn print_system(r: &rii_proto::system::SystemReport, packages: bool, diff: bool) {
    let o = |s: &Option<String>| s.clone().unwrap_or_else(|| "—".into());
    let h = &r.host;
    println!(
        "{} ({} #{}) · agent {} · contract proto {} · up {} s",
        r.device,
        r.agent.kind,
        r.agent.index,
        r.agent.version,
        r.agent.contract_proto,
        r.agent.uptime_s
    );
    println!(
        "  host      {} · {} {} ({}) · {} {} · {} · {}",
        o(&h.hostname),
        o(&h.os_name),
        o(&h.os_version),
        o(&h.os_build),
        o(&h.kernel_name),
        o(&h.kernel_release),
        o(&h.arch),
        o(&h.model)
    );
    println!(
        "  cpu       {} · {} cores ({} physical) · load {}",
        o(&r.cpu.model),
        r.cpu
            .cores_logical
            .map(|n| n.to_string())
            .unwrap_or("—".into()),
        r.cpu
            .cores_physical
            .map(|n| n.to_string())
            .unwrap_or("—".into()),
        r.cpu
            .load
            .map(|l| format!("{} {} {}", l[0], l[1], l[2]))
            .unwrap_or("—".into())
    );
    println!(
        "  memory    {} total · {} available",
        bytes(r.memory.total_bytes),
        bytes(r.memory.available_bytes)
    );
    if let Some(d) = &r.disk {
        println!(
            "  disk      {} free of {} ({})",
            bytes(Some(d.available_bytes)),
            bytes(Some(d.total_bytes)),
            d.path
        );
    }
    if r.gpus.is_empty() {
        println!("  gpu       none ({})", r.gpu_source);
    }
    for g in &r.gpus {
        let vram = if g.unified_memory {
            "unified memory".to_string()
        } else {
            format!(
                "{} / {} VRAM",
                bytes(g.vram_used_bytes),
                bytes(g.vram_total_bytes)
            )
        };
        println!(
            "  gpu       {} · driver {} · CUDA {} · {} · {} · {} ({})",
            g.name,
            o(&g.driver),
            o(&g.cuda),
            o(&g.api),
            vram,
            g.temperature_c
                .map(|t| format!("{t} °C"))
                .unwrap_or("—".into()),
            g.source
        );
    }
    for i in r.network.interfaces.iter().filter(|i| !i.loopback) {
        println!(
            "  net       {:<10} {} {}",
            i.name,
            if i.up { "up  " } else { "down" },
            i.addresses.join(" ")
        );
    }
    println!(
        "  tailnet   {}",
        r.network
            .tailnet
            .as_ref()
            .map(|t| format!("{} on {}", t.address, t.interface))
            .unwrap_or("—".into())
    );
    let rt = &r.runtime;
    println!("  pixi      {} ({})", o(&rt.pixi_version), rt.pixi_path);
    println!(
        "  release   {} (before: {}) · model {}",
        o(&rt.release),
        o(&rt.previous_release),
        o(&rt.model)
    );
    println!(
        "  env       {} · {} · lock {} v{} · {} packages locked, {} installed · {}",
        o(&rt.environment),
        o(&rt.env_note),
        rt.lock_sha256.as_deref().map(lock_prefix).unwrap_or("—"),
        rt.lock_version.map(|v| v.to_string()).unwrap_or("—".into()),
        rt.package_count
            .map(|n| n.to_string())
            .unwrap_or("—".into()),
        rt.packages_installed
            .map(|n| n.to_string())
            .unwrap_or("—".into()),
        bytes(rt.env_bytes)
    );
    println!(
        "  disk use  releases {} ({} kept) · models {}",
        bytes(rt.releases_bytes),
        rt.releases_kept,
        bytes(rt.models_bytes)
    );
    let p = &r.process;
    println!(
        "  payload   {} · pid {} · up {} · RSS {} · CPU {} · {} starts · last exit {}",
        if p.running { "running" } else { "not running" },
        p.pid.map(|n| n.to_string()).unwrap_or("—".into()),
        p.uptime_s.map(|s| format!("{s} s")).unwrap_or("—".into()),
        bytes(p.rss_bytes),
        p.cpu_percent.map(|c| format!("{c}%")).unwrap_or("—".into()),
        p.starts,
        o(&p.last_exit)
    );
    if let Some(cmd) = &p.command {
        println!("  command   {}", cmd.join(" "));
    }
    for (name, port) in &r.ports {
        println!(
            "  port      {name}: {}/{}",
            port.port,
            port.protocol.clone().unwrap_or_else(|| "tcp".into())
        );
    }
    match &r.vehicle {
        Some(v) => println!(
            "  vehicle   {} · from {} · {}",
            match v.simulated {
                Some(true) => "SIMULATED",
                Some(false) => "real",
                None => "simulated or real: not said",
            },
            o(&v.source),
            v.report
        ),
        None => println!("  vehicle   no report from the payload"),
    }
    if packages {
        println!();
        println!(
            "{:<34} {:<18} {:<28} {:<12} KIND",
            "PACKAGE", "VERSION", "BUILD", "CHANNEL"
        );
        for k in rt.packages.iter().flatten() {
            println!(
                "{:<34} {:<18} {:<28} {:<12} {}",
                k.name,
                k.version,
                o(&k.build),
                o(&k.channel),
                k.kind
            );
        }
    }
    if diff {
        println!();
        match (&rt.packages, &rt.previous_packages) {
            (Some(cur), Some(prev)) => {
                let lines = rii_proto::system::package_diff(prev, cur);
                println!("packages: {} → {} ({} changed)", o(&rt.previous_release), o(&rt.release), lines.len());
                for (name, was, now) in lines {
                    println!("  {:<34} {:<30} → {}", name, was.unwrap_or_else(|| "—".into()), now.unwrap_or_else(|| "—".into()));
                }
            }
            _ => println!("no diff: the current or the previous release has no packages for this device (no pixi.lock, or the previous release is gone)"),
        }
    }
}

async fn real_main() -> Result<()> {
    let cli = Cli::parse();
    // The pre-flight alone needs no fleet and no certificate.
    if let Cmd::Preflight {
        project,
        seeds,
        drones,
        twin,
        site,
    } = cli.cmd
    {
        return preflight_table(&project, seeds, drones, twin, site);
    }
    if let Cmd::Pki { cmd } = &cli.cmd {
        match cmd {
            PkiCmd::Init { ca_dir, days } => {
                rii_tls::Ca::create(ca_dir, *days)?;
                println!(
                    "CA made in {} (ca.crt is public; ca.key stays here)",
                    ca_dir.display()
                );
            }
            PkiCmd::Issue {
                ca_dir,
                out,
                hosts,
                days,
                names,
            } => {
                let ca = rii_tls::Ca::load(ca_dir)?;
                for n in names {
                    ca.issue(
                        out,
                        n,
                        &rii_tls::Issue {
                            hosts: hosts.clone(),
                            window: None,
                            days: *days,
                        },
                    )?;
                    println!("{n}: {}/{n}.crt, {n}.key", out.display());
                }
            }
        }
        return Ok(());
    }
    if let Cmd::Keygen { out } = &cli.cmd {
        let key = rii_proto::trust::KeyPair::create(out)?;
        let public = key.public_hex();
        let pub_path = PathBuf::from(format!("{}.pub", out.display()));
        std::fs::write(&pub_path, format!("ed25519:{public}\n"))?;
        println!(
            "operator key {} (fingerprint {}); public half in {}",
            out.display(),
            rii_proto::trust::fingerprint(&public),
            pub_path.display()
        );
        println!(
            "agents: --operator-keys {} · this shell: export RII_OPERATOR_KEY={}",
            pub_path.display(),
            out.display()
        );
        return Ok(());
    }
    if let Cmd::Enroll { device, pubkey } = &cli.cmd {
        let pubkey = match pubkey {
            Some(k) => k.to_ascii_lowercase(),
            None => {
                let fleet = Fleet::load(&cli.fleet)?;
                let d = fleet.device(device)?;
                let id = fleet.identity(d).await?;
                println!("{device} says its key is {} (fingerprint {}); compare with the line its agent printed at start", id, rii_proto::trust::fingerprint(&id));
                id
            }
        };
        let text = std::fs::read_to_string(&cli.fleet)?;
        let new = rii::enroll_text(&text, device, &pubkey)?;
        std::fs::write(&cli.fleet, new)?;
        println!(
            "{device}: enrolled in {} (fingerprint {})",
            cli.fleet.display(),
            rii_proto::trust::fingerprint(&pubkey)
        );
        return Ok(());
    }
    let fleet = Fleet::load(&cli.fleet)?;
    match cli.cmd {
        Cmd::Preflight { .. } | Cmd::Keygen { .. } | Cmd::Enroll { .. } | Cmd::Pki { .. } => {
            unreachable!()
        }
        Cmd::Status { direct } if !direct && !fleet.hubs().is_empty() => {
            print_pull_status(&fleet).await
        }
        Cmd::Status { .. } => {
            println!("{:<12} {:<6} {:<8} {:<17} {:<34} {:<7} {:<17} ENVIRONMENT · LIBRARIES (as the payload reports them)", "DEVICE", "KIND", "STATE", "RELEASE", "MODEL", "PAD", "PAYLOAD");
            for (d, presence, s) in fleet.status().await {
                match s {
                    Some(s) => println!(
                        "{:<12} {:<6} {:<8} {:<17} {:<34} {:<7} {:<17} {}",
                        d.name,
                        d.kind,
                        presence,
                        short(&s.release),
                        short(&s.model),
                        if s.docked { "docked" } else { "flying" },
                        match (&s.cache, s.running) {
                            (Some(c), _) => format!(
                                "cache {} rel · {} mod · {}",
                                c.releases,
                                c.models,
                                human_bytes(c.bytes)
                            ),
                            (None, true) => "running".to_string(),
                            (None, false) if s.releases.is_empty() => "—".into(),
                            (None, false) => format!("stopped, {} on disk", s.releases.len()),
                        },
                        env_column(&s)
                    ),
                    None => println!("{:<12} {:<6} {:<8}", d.name, d.kind, presence),
                }
            }
        }
        Cmd::Run { project, node } => {
            let (bytes, id) = pack(&project)?;
            // `all` is every DRONE: a hub keeps releases for the drones to fetch, it does not fly one.
            let names: Vec<String> = if node.iter().any(|n| n == "all") {
                fleet.drones().iter().map(|d| d.name.clone()).collect()
            } else {
                node
            };
            println!("release {id} ({} bytes)", bytes.len());
            for n in names {
                let d = fleet.device(&n)?;
                let s = fleet.send_release(d, &bytes, &id, true).await?;
                println!(
                    "{:<10} running {id} (environment: {})",
                    d.name,
                    s.env.unwrap_or_default()
                );
            }
        }
        Cmd::Logs { node, follow, tail } => fleet.logs(fleet.device(&node)?, follow, tail).await?,
        Cmd::Stop { node } => {
            let s = fleet.post(fleet.device(&node)?, "/stop").await?;
            println!(
                "{node}: stopped; release {} stays current",
                short(&s.release)
            );
        }
        Cmd::Rollback { node, model, to } => {
            let d = fleet.device(&node)?;
            let q: Vec<(&str, &str)> = to.as_deref().map(|t| vec![("to", t)]).unwrap_or_default();
            if model {
                let s = fleet.post_q(d, "/models/rollback", &q).await?;
                println!(
                    "{node}: model → {} (code release {} untouched)",
                    short(&s.model),
                    short(&s.release)
                );
            } else {
                let s = fleet.post_q(d, "/rollback", &q).await?;
                println!(
                    "{node}: release → {} (model {} untouched)",
                    short(&s.release),
                    short(&s.model)
                );
            }
        }
        Cmd::Health { node, project } => {
            let h = fleet
                .health(fleet.device(&node)?)
                .await?
                .ok_or_else(|| anyhow!("{node}: the payload has not reported health yet"))?;
            println!(
                "{node}: sortie {} · release {} · model {}{}",
                h.sortie,
                short(&h.release),
                short(&h.model),
                if h.stub {
                    " · numbers from the stub"
                } else {
                    ""
                }
            );
            if let Some(l) = Health::libs_line(&h.versions) {
                println!(
                    "  runs on {l}{}",
                    h.env_prefix
                        .as_deref()
                        .map(|p| format!(" ({p})"))
                        .unwrap_or_default()
                );
            }
            if let Some(n) = h.note_brief() {
                println!("  the payload says: {n}");
            }
            match project {
                Some(p) => {
                    let m = read_project(&p)?;
                    let e = evaluate(&h.numbers, &m.health, &m.require);
                    for c in &e.checks {
                        println!("  {}", c.line());
                    }
                    match e.red {
                        Some(why) => println!("  verdict: RED — {why}"),
                        None => println!("  verdict: green"),
                    }
                }
                None => {
                    for (k, v) in &h.numbers {
                        println!(
                            "  {k:<20} {}",
                            v.map(|v| v.to_string())
                                .unwrap_or_else(|| "no number".into())
                        );
                    }
                }
            }
        }
        Cmd::Set { target, values } => {
            let mut bad = false;
            for o in fleet
                .set_params(&target, &values, rii::params::WAIT_SECONDS)
                .await?
            {
                println!(
                    "{}: generation {}{}",
                    o.device,
                    o.generation,
                    if o.applied { " flown" } else { " sent" }
                );
                bad |= !o.applied;
                for l in o.lines {
                    println!("  {l}");
                }
            }
            if bad {
                bail!("not every drone has flown the new values yet (they are stored; a drone takes them when it can)");
            }
        }
        Cmd::Order { target, name, yes } => {
            if name == "land-here" && !yes {
                bail!("land-here puts the drone down where it is; over water the twin counts it as lost. Say --yes to do it");
            }
            let mut bad = false;
            for o in fleet
                .command_drones(&target, &name, rii::params::WAIT_SECONDS)
                .await?
            {
                match &o.ack {
                    Some(a) => {
                        println!(
                            "{}: {name} {}{}",
                            o.device,
                            a.state,
                            if a.why.is_empty() {
                                String::new()
                            } else {
                                format!(" — {}", a.why)
                            }
                        );
                        bad |= a.state == "refused";
                    }
                    None => {
                        println!(
                            "{}: {name} sent (id {}), the brain has not answered",
                            o.device, o.id
                        );
                        bad = true;
                    }
                }
            }
            if bad {
                bail!("not every drone carried the command out");
            }
        }
        Cmd::Dock { node, state } => {
            let on = match state.as_str() {
                "on" => true,
                "off" => false,
                _ => bail!("say `on` or `off`"),
            };
            let s = fleet
                .post(fleet.device(&node)?, &format!("/dock?docked={on}"))
                .await?;
            println!("{node}: {}", if s.docked { "docked" } else { "flying" });
        }
        Cmd::Forward {
            project,
            node,
            offset,
        } => {
            let d = fleet.device(&node)?;
            let ports = read_manifest(&project)?.ports.unwrap_or_default();
            if ports.is_empty() {
                bail!("the project declares no [tool.rii.ports]");
            }
            let host = d
                .url
                .split("://")
                .last()
                .unwrap_or(&d.url)
                .split('/')
                .next()
                .unwrap_or("")
                .rsplit_once(':')
                .map(|(h, _)| h.to_string())
                .unwrap_or_default();
            let mut tasks = Vec::new();
            for (name, p) in ports {
                let local = p.port.checked_add(offset).ok_or_else(|| anyhow!("{name}: port {} + offset {offset} is more than 65535; use a smaller --offset", p.port))?;
                println!(
                    "{name}: {}://127.0.0.1:{local} → {node} ({host}:{})",
                    p.protocol.clone().unwrap_or_else(|| "tcp".into()),
                    p.port
                );
                tasks.push(tokio::spawn(forward(local, format!("{host}:{}", p.port))));
            }
            println!("forwarding; Ctrl-C to stop");
            for t in tasks {
                t.await??;
            }
        }
        Cmd::Rollout {
            project,
            waves,
            model,
            wind,
            gust,
            light,
            skip_preflight,
            twin,
            site,
            direct,
        } => {
            let wind = match wind {
                Some(w) if w.len() == 2 => Some([w[0], w[1]]),
                Some(_) => bail!("--wind takes two numbers: east,north"),
                None => None,
            };
            let rec = rollout(
                &fleet,
                &RolloutOpts {
                    payload: project,
                    waves,
                    model,
                    wind,
                    gust,
                    light,
                    skip_preflight,
                    twin,
                    site,
                    quiet: false,
                    direct,
                },
            )
            .await?;
            println!(
                "rollout {} → {}{}",
                rec.n,
                rec.verdict.to_uppercase(),
                rec.reason
                    .as_ref()
                    .map(|r| format!(" — {r}"))
                    .unwrap_or_default()
            );
            println!(
                "saved to {}",
                fleet
                    .dir
                    .join("rollouts")
                    .join(format!("{}.json", rec.n))
                    .display()
            );
            let code = verdict_exit_code(&rec.verdict);
            if code != 0 {
                std::process::exit(code);
            }
        }
        Cmd::System {
            node,
            packages,
            diff,
            json,
        } => {
            let r = fleet
                .system(fleet.device(&node)?, packages || diff || json)
                .await?;
            if json {
                println!("{}", serde_json::to_string_pretty(&r)?);
            } else {
                print_system(&r, packages, diff);
            }
        }
        Cmd::Rollouts { n } => {
            let all = list_rollouts(&fleet)?;
            match n {
                None => print!("{}", rollouts_table(&all)),
                Some(n) => {
                    if let Some(u) = all.unreadable.iter().find(|u| u.n == n) {
                        bail!(
                            "rollout {n}: its record {} cannot be read: {}",
                            u.file.display(),
                            u.why
                        );
                    }
                    let r = all
                        .records
                        .into_iter()
                        .find(|r| r.n == n)
                        .ok_or_else(|| anyhow!("no rollout {n}"))?;
                    println!(
                        "rollout {n}: {} {} · pre-flight {} · verdict {}",
                        r.kind, r.artifact, r.preflight, r.verdict
                    );
                    if !r.preflight_seeds.is_empty() {
                        println!("  pre-flight seeds {}", r.preflight_seeds);
                    }
                    for s in r.steps {
                        println!("  +{:>5.1}s {:<10} {}", s.at - r.started, s.device, s.what);
                    }
                    for c in r.preflight_checks.iter().chain(&r.canary_checks) {
                        println!("  {}", c.line());
                    }
                }
            }
        }
    }
    Ok(())
}

/// `rii rollouts`: one row per rollout, and one per record that cannot be read (it is not left out: a rollout that
/// is missing from the history is a rollout nobody knows about).
fn rollouts_table(all: &Rollouts) -> String {
    let mut rows: Vec<(u32, String)> = Vec::new();
    for r in &all.records {
        rows.push((
            r.n,
            format!(
                "{:<4} {:<6} {:<34} {:<8} {:<14} {}",
                r.n,
                r.kind,
                r.artifact,
                r.waves
                    .iter()
                    .map(|w| w.to_string())
                    .collect::<Vec<_>>()
                    .join(","),
                r.verdict,
                r.reason.clone().unwrap_or_default()
            ),
        ));
    }
    for u in &all.unreadable {
        let name = u
            .file
            .file_name()
            .map(|f| f.to_string_lossy().into_owned())
            .unwrap_or_default();
        rows.push((
            u.n,
            format!(
                "{:<4} {:<6} {:<34} {:<8} {:<14} {name} cannot be read: {}",
                u.n, "?", "?", "", "unreadable", u.why
            ),
        ));
    }
    rows.sort_by_key(|r| r.0);
    let mut out = format!(
        "{:<4} {:<6} {:<34} {:<8} {:<14} {}\n",
        "N", "KIND", "ARTIFACT", "WAVES", "VERDICT", "WHY"
    );
    for (_, row) in rows {
        out.push_str(&row);
        out.push('\n');
    }
    if all.records.is_empty() && all.unreadable.is_empty() {
        out.push_str("no rollouts yet\n");
    }
    if !all.unreadable.is_empty() {
        out.push_str(&format!("{} record(s) cannot be read. They are left as they are and their numbers are not used again.\n", all.unreadable.len()));
    }
    out
}

/// `rii status` through the hubs: per drone the desired state against what it reports, its phase, when it
/// was last seen, where it fetched from. Nothing here reaches a drone.
async fn print_pull_status(fleet: &Fleet) {
    println!("{:<10} {:<6} {:<8} {:>3}  {:<17} {:<17} {:<14} {:<7} {:<7} {:<10} MODEL (actual; desired when it differs) · LIBRARIES", "DEVICE", "KIND", "STATE", "GEN", "DESIRED RELEASE", "ACTUAL RELEASE", "PHASE", "PAD", "SEEN", "FETCHED");
    for row in fleet.status_pull().await {
        let d = &row.device;
        if let Some(s) = &row.hub_state {
            println!("{:<10} {:<6} {:<8} {:>3}  {:<17} {:<17} {:<14} {:<7} {:<7} {:<10} cache {} rel · {} mod · {}", d.name, d.kind, row.presence, "", "", "", "", "", "", "", s.cache.as_ref().map(|c| c.releases).unwrap_or(0), s.cache.as_ref().map(|c| c.models).unwrap_or(0), human_bytes(s.cache.as_ref().map(|c| c.bytes).unwrap_or(0)));
            continue;
        }
        let Some(r) = &row.report else {
            println!(
                "{:<10} {:<6} {:<8} {:>3}  {:<17} (no hub has heard from it)",
                d.name,
                d.kind,
                row.presence,
                row.desired
                    .as_ref()
                    .map(|x| x.generation.to_string())
                    .unwrap_or_default(),
                short(&row.desired.as_ref().and_then(|x| x.release.clone()))
            );
            continue;
        };
        let want_rel = row.desired.as_ref().and_then(|x| x.release.clone());
        let differs = want_rel
            .as_ref()
            .is_some_and(|w| r.release.as_ref() != Some(w));
        let model = match (&r.model, row.desired.as_ref().and_then(|x| x.model.clone())) {
            (a, Some(w))
                if (w == rii_proto::NO_MODEL && a.is_some())
                    || (w != rii_proto::NO_MODEL && a.as_ref() != Some(&w)) =>
            {
                format!("{} (want {w})", short(a))
            }
            (a, _) => short(a),
        };
        let libs = r
            .health
            .as_ref()
            .and_then(|h| Health::libs_line(&h.versions))
            .map(|l| format!(" · {l}"))
            .unwrap_or_default();
        println!(
            "{:<10} {:<6} {:<8} {:>3}  {:<17} {:<17} {:<14} {:<7} {:<7} {:<10} {model}{libs}",
            d.name,
            d.kind,
            row.presence,
            row.desired
                .as_ref()
                .map(|x| x.generation.to_string())
                .unwrap_or_default(),
            short(&want_rel),
            format!("{}{}", short(&r.release), if differs { " ≠" } else { "" }),
            r.state,
            if r.docked { "docked" } else { "flying" },
            row.age.map(|a| format!("{a:.0}s ago")).unwrap_or_default(),
            r.fetched
                .as_ref()
                .map(|f| f.hub.clone())
                .unwrap_or_else(|| "—".into()),
        );
        if let Some(why) = &r.reason {
            println!("{:<10}        ↳ {}", "", why.lines().next().unwrap_or(""));
        }
        match &r.facts {
            Some(f) => println!("{:<10}        ↳ facts: {}  [{}]", "", f.line(), f.source),
            None => println!(
                "{:<10}        ↳ facts: unknown (this agent reports none)",
                ""
            ),
        }
    }
}

fn human_bytes(b: u64) -> String {
    if b >= 1 << 20 {
        format!("{:.1} MiB", b as f64 / (1u64 << 20) as f64)
    } else {
        format!("{:.1} KiB", b as f64 / 1024.0)
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn each_way_a_rollout_can_end_has_its_own_exit_code() {
        let codes: Vec<(&str, i32)> = [
            "green",
            "red-preflight",
            "held",
            "rolled-back",
            "partial",
            "failed",
        ]
        .iter()
        .map(|v| (*v, verdict_exit_code(v)))
        .collect();
        assert_eq!(codes[0], ("green", 0));
        let mut seen = std::collections::BTreeSet::new();
        for (v, c) in &codes {
            assert!(
                seen.insert(*c),
                "{v} shares its exit code {c} with another verdict: {codes:?}"
            );
        }
        // 1 is an error (rii could not do it), 2 is the argument parser's: neither is a verdict.
        assert!(codes.iter().all(|(_, c)| *c == 0 || *c >= 3), "{codes:?}");
        assert!(
            verdict_exit_code("a verdict from a newer rii") >= 3,
            "an unknown verdict is never success"
        );
    }

    /// The README tells a script what to expect; it said "3 on anything but green" long after the codes were split.
    #[test]
    fn the_readme_gives_the_exit_code_of_every_verdict() {
        let readme = include_str!("../../../README.md");
        for v in [
            "green",
            "red-preflight",
            "rolled-back",
            "held",
            "partial",
            "failed",
        ] {
            let claim = format!("`{}` {v}", verdict_exit_code(v));
            assert!(readme.contains(&claim), "the README does not say {claim}");
        }
        assert!(
            !readme.contains("exits with 3 on anything"),
            "the README still claims every non-green verdict is 3"
        );
    }

    #[test]
    fn the_rollout_table_has_a_row_for_a_record_that_cannot_be_read() {
        let mut all = Rollouts::default();
        all.unreadable.push(rii::Unreadable {
            n: 7,
            file: PathBuf::from("rollouts/7.json"),
            why: "EOF while parsing a list at line 1 column 22".into(),
        });
        let table = rollouts_table(&all);
        let row = table
            .lines()
            .find(|l| l.starts_with("7 "))
            .unwrap_or_else(|| panic!("no row for 7: {table}"));
        assert!(
            row.contains("unreadable") && row.contains("7.json cannot be read: EOF while parsing"),
            "{row}"
        );
        assert!(table.contains("1 record(s) cannot be read"), "{table}");
        assert!(
            !rollouts_table(&Rollouts::default()).contains("cannot be read"),
            "a clean folder says nothing about it"
        );
        assert!(
            rollouts_table(&Rollouts::default()).ends_with("WHY\nno rollouts yet\n"),
            "an empty folder is said, not shown as a bare header"
        );
        assert!(!table.contains("no rollouts yet"), "{table}");
    }

    #[test]
    fn a_lock_hash_that_is_not_ascii_does_not_panic_the_table() {
        assert_eq!(lock_prefix("0123456789abcdef"), "0123456789ab");
        assert_eq!(lock_prefix("abc"), "abc");
        // 11 ASCII bytes then a two-byte character: byte 12 is inside it.
        assert_eq!(lock_prefix("0123456789aéz"), "0123456789aé");
        assert_eq!(lock_prefix("ééééééééééééé"), "éééééééééééé");
    }
}
