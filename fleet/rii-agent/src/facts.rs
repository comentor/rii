//! What this device IS, for the compatibility gate (docs/rii.md). Detected once per process with
//! `pixi info --json` (the same virtual packages pixi judges a lock against), then overlaid with what
//! the operator set: agent flag `--fact` / env `RII_FACTS` and the file `<root>/facts.json`, read at
//! every report so a test can change a fake device while it runs.

use crate::lock::Locked;
use rii_proto::facts::{parse_set, Facts};
use std::collections::BTreeMap;
use std::path::Path;
use std::sync::{Mutex, OnceLock};

static DETECTED: OnceLock<Facts> = OnceLock::new();
static FLAGS: Mutex<BTreeMap<String, String>> = Mutex::new(BTreeMap::new());

/// Facts given on the command line (`--fact l4t=36.4`) or in `RII_FACTS`; call before serving.
pub fn set_from_flags(items: &[String]) -> Result<(), String> {
    let m = parse_set(items).map_err(|e| e.to_string())?;
    *FLAGS.locked() = m;
    Ok(())
}

/// What pixi says about this machine. If pixi cannot be run, the platform is still known from how this
/// binary was built and every virtual package is unknown (not guessed).
fn detect(pixi: &Path) -> Facts {
    let run = |args: &[&str]| {
        std::process::Command::new(pixi)
            .args(args)
            .current_dir(std::env::temp_dir())
            .output()
            .ok()
            .filter(|o| o.status.success())
            .map(|o| String::from_utf8_lossy(&o.stdout).into_owned())
    };
    let version = run(&["--version"])
        .map(|v| v.trim().trim_start_matches("pixi ").to_string())
        .unwrap_or_default();
    match run(&["info", "--json"]).map(|j| Facts::from_pixi_info(&j, &version)) {
        Some(Ok(f)) => f,
        other => {
            let why = match other {
                Some(Err(e)) => e.to_string(),
                _ => format!("{} could not be run", pixi.display()),
            };
            let platform = match (std::env::consts::OS, std::env::consts::ARCH) {
                ("linux", "x86_64") => Some("linux-64"),
                ("linux", "aarch64") => Some("linux-aarch64"),
                ("macos", "aarch64") => Some("osx-arm64"),
                ("macos", "x86_64") => Some("osx-64"),
                _ => None,
            };
            Facts {
                platform: platform.map(str::to_string),
                packages: None,
                set: BTreeMap::new(),
                source: format!("detection failed: {why}"),
            }
        }
    }
}

/// The device's facts now. Blocking (the first call runs pixi): call from `spawn_blocking`.
pub fn current(pixi: &Path, root: &Path) -> Facts {
    let mut f = DETECTED.get_or_init(|| detect(pixi)).clone();
    f.set.extend(FLAGS.locked().clone());
    let detected = f.platform.clone();
    if let Ok(text) = std::fs::read_to_string(root.join("facts.json")) {
        match serde_json::from_str::<BTreeMap<String, String>>(&text) {
            Ok(m) => f.set.extend(m),
            Err(e) => {
                f.source = format!(
                    "{}; {} is not a JSON object of strings: {e}",
                    f.source,
                    root.join("facts.json").display()
                )
            }
        }
    }
    // A faked platform makes the detected virtual packages (this machine's) a lie about the fake device:
    // they are dropped, and what the operator did not set is unknown.
    if f.set
        .get("platform")
        .is_some_and(|p| Some(p) != detected.as_ref())
    {
        f.packages = None;
    }
    if !f.set.is_empty() {
        f.source = format!("{} + operator-set", f.source);
    }
    f
}
