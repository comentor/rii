use clap::Parser;
use rii_agent::{find_pixi, serve, AgentCfg, HubRef};
use rii_proto::Kind;
use std::net::SocketAddr;
use std::path::PathBuf;

/// The device agent of the mini fleet manager. One per device: a drone's computer or a hub.
#[derive(Parser)]
#[command(version)]
struct Args {
    /// The device's name in the fleet, e.g. d1 or hub-beach
    #[arg(long)]
    name: String,
    /// drone or hub
    #[arg(long, default_value = "drone")]
    kind: Kind,
    /// Address to listen on. Only this one: give the tailnet address on a real device
    #[arg(long, default_value = "127.0.0.1:7701")]
    listen: SocketAddr,
    /// Folder for releases, models and the payload's work files
    #[arg(long)]
    root: PathBuf,
    /// The folder with this device's certificate: `ca.crt`, `<name>.crt`, `<name>.key` (`rii pki issue` makes them). Every
    /// connection to and from this agent is mutual TLS with certificates of that CA; there is no password and no plain HTTP.
    #[arg(long, env = "RII_TLS_DIR")]
    tls_dir: PathBuf,
    /// The drone's number in the fleet, 1…; the payload gets it as RII_INDEX
    #[arg(long, default_value_t = 0)]
    index: u32,
    /// How many releases to keep on the disk
    #[arg(long, default_value_t = 3)]
    keep: usize,
    /// The pixi that installs a release's environment from its pixi.lock (default: $PIXI_EXE,
    /// then pixi on PATH, then ~/.pixi/bin/pixi)
    #[arg(long, env = "RII_PIXI")]
    pixi: Option<PathBuf>,
    /// A hub this device fetches releases and models from, as name=http://host:port. Repeat it: the
    /// first is the home hub, the others are tried in order when the home hub cannot serve
    #[arg(long = "hub")]
    hubs: Vec<HubRef>,
    /// How often a drone asks its hubs what it should run and reports to them, in milliseconds
    /// (0: it only does what it is sent, `rii rollout --direct`)
    #[arg(long, env = "RII_RECONCILE_MS", default_value_t = 2000)]
    reconcile_ms: u64,
    /// A fact about this device that overrides what is detected, or a label such as the OS image / BSP
    /// version: `--fact l4t=36.4 --fact __cuda=11` (also `RII_FACTS=l4t=36.4,__cuda=11`; or the file
    /// `<root>/facts.json`). A release's `[tool.rii.requires]` is checked against these.
    #[arg(long = "fact", env = "RII_FACTS", value_delimiter = ',')]
    facts: Vec<String>,
    /// A file with the operator's public key or keys, one per line (hex ed25519, `#` comments). The device acts only on
    /// what one of them signed; to replace the key, list both, restart the agents, then drop the old one.
    #[arg(long, env = "RII_OPERATOR_KEYS")]
    operator_keys: PathBuf,
    /// The fleet file (`fleet.toml`): the name of the fleet and the public key enrolled for each device. A hub keeps a
    /// device's report only when the device's own key signed it. Read again when the file changes.
    #[arg(long, env = "RII_FLEET")]
    fleet_file: PathBuf,
}

#[tokio::main]
async fn main() {
    // `rii-agent identity <root>`: makes the device's key under <root> when there is none and prints its public key
    // (what `rii enroll --pubkey` and the fleet file take). The scripts use it to enrol a device before it starts.
    let argv: Vec<String> = std::env::args().collect();
    if argv.get(1).map(String::as_str) == Some("identity") {
        let Some(root) = argv.get(2) else {
            eprintln!("usage: rii-agent identity <root>");
            std::process::exit(2);
        };
        match rii_agent::ensure_identity(std::path::Path::new(root)) {
            Ok(k) => println!("{k}"),
            Err(e) => {
                eprintln!("rii-agent: {e:#}");
                std::process::exit(1);
            }
        }
        return;
    }
    let a = Args::parse();
    let tls = match rii_tls::Tls::load(&a.tls_dir, &a.name) {
        Ok(t) => t,
        Err(e) => {
            eprintln!("rii-agent: {e:#}");
            std::process::exit(2);
        }
    };
    if rii_tls::is_role(&a.name) {
        eprintln!(
            "rii-agent: '{}' is the name of a role, not of a device",
            a.name
        );
        std::process::exit(2);
    }
    if let Err(e) = rii_agent::set_from_flags(&a.facts) {
        eprintln!("rii-agent: {e}");
        std::process::exit(2);
    }
    let listener = match tokio::net::TcpListener::bind(a.listen).await {
        Ok(l) => l,
        Err(e) => {
            eprintln!("rii-agent: cannot listen on {}: {e}", a.listen);
            std::process::exit(1);
        }
    };
    let operator_keys = match rii_proto::trust::read_public_keys(&a.operator_keys) {
        Ok(k) => k,
        Err(e) => {
            eprintln!("rii-agent: {e:#}");
            std::process::exit(2);
        }
    };
    let fleet = match std::fs::read_to_string(&a.fleet_file) {
        Ok(t) => rii_proto::trust::fleet_name_in(&t),
        Err(e) => {
            eprintln!(
                "rii-agent: cannot read the fleet file {}: {e}",
                a.fleet_file.display()
            );
            std::process::exit(2);
        }
    };
    let pubkey = match rii_agent::ensure_identity(&a.root) {
        Ok(k) => k,
        Err(e) => {
            eprintln!("rii-agent: {e:#}");
            std::process::exit(1);
        }
    };
    eprintln!(
        "rii-agent {}: {} '{}' on https://{} (mutual TLS) (root {})",
        rii_proto::AGENT_VERSION,
        a.kind,
        a.name,
        a.listen,
        a.root.display()
    );
    eprintln!("rii-agent: fleet '{fleet}'; obeys {} operator key(s) ({}); this device's key {} (enrol it: rii enroll {} --pubkey {pubkey})", operator_keys.len(), operator_keys.iter().map(|k| rii_proto::trust::fingerprint(k)).collect::<Vec<_>>().join(", "), rii_proto::trust::fingerprint(&pubkey), a.name);
    let cfg = AgentCfg {
        name: a.name,
        kind: a.kind,
        root: a.root,
        tls,
        index: a.index,
        keep: a.keep.max(2),
        pixi: find_pixi(a.pixi),
        hubs: a.hubs,
        reconcile_ms: a.reconcile_ms,
        operator_keys,
        fleet,
        enrolled: rii_proto::trust::Enrolment::file(a.fleet_file),
    };
    if let Err(e) = serve(listener, cfg).await {
        eprintln!("rii-agent: {e}");
        std::process::exit(1);
    }
}
