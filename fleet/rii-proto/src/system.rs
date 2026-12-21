//! `GET /system` of the agent (docs/interfaces.md): what the device is and runs — the host, its
//! hardware and drivers, the active release's environment and packages, the payload's process.
//!
//! Every value is read from the device; one that cannot be read is `None` (JSON `null`), never a
//! guess. A vehicle block exists only when the payload reports one, and says whether it is simulated.

use serde::{Deserialize, Serialize};
use std::collections::BTreeMap;

use crate::Port;

/// The version of this report's shape; bumped on a change that is not an addition.
pub const SYSTEM_PROTO: u16 = 1;

#[derive(Serialize, Deserialize, Clone, Debug, Default)]
pub struct SystemReport {
    pub proto: u16,
    pub device: String,
    /// When the report was made (unix seconds).
    pub at: f64,
    pub agent: AgentInfo,
    pub host: HostInfo,
    pub cpu: CpuInfo,
    pub memory: MemoryInfo,
    /// The file system that holds the agent's root (its releases and models).
    pub disk: Option<DiskInfo>,
    pub gpus: Vec<GpuInfo>,
    /// How the GPUs were looked for, and why the list may be empty.
    pub gpu_source: String,
    pub network: NetworkInfo,
    pub runtime: RuntimeInfo,
    pub process: ProcessInfo,
    /// `[tool.rii] ports` of the active release.
    pub ports: BTreeMap<String, Port>,
    /// What the payload says about the vehicle (`$RII_WORK/vehicle.json`), passed on as it is;
    /// None when there is no such report.
    pub vehicle: Option<VehicleReport>,
    /// A hub only: the artifacts it holds for the drones to fetch, counted from its disk.
    #[serde(default)]
    pub cache: Option<crate::CacheInfo>,
    /// What the compatibility gate compares a release against (the same as `Report.facts`): `rii rollout --direct`
    /// has no hub report to read it from, so it asks the device.
    #[serde(default)]
    pub facts: Option<crate::Facts>,
}

#[derive(Serialize, Deserialize, Clone, Debug, Default, PartialEq)]
pub struct AgentInfo {
    pub name: String,
    pub kind: String,
    pub index: u32,
    pub version: String,
    /// The version of the telemetry and event contract (docs/telemetry.md).
    pub contract_proto: u16,
    pub pid: u32,
    pub uptime_s: u64,
    pub root: String,
}

#[derive(Serialize, Deserialize, Clone, Debug, Default, PartialEq)]
pub struct HostInfo {
    pub hostname: Option<String>,
    /// e.g. "macOS", "Ubuntu".
    pub os_name: Option<String>,
    pub os_version: Option<String>,
    pub os_build: Option<String>,
    /// uname: sysname, release, version.
    pub kernel_name: Option<String>,
    pub kernel_release: Option<String>,
    pub kernel_version: Option<String>,
    /// uname machine, e.g. "arm64", "x86_64", "aarch64".
    pub arch: Option<String>,
    /// The conda platform the packages are for, e.g. "osx-arm64", "linux-64".
    pub platform: Option<String>,
    /// e.g. "Mac15,6", "NVIDIA Jetson Orin Nano" (device tree), when the system names it.
    pub model: Option<String>,
    pub boot_at: Option<f64>,
    pub uptime_s: Option<u64>,
}

#[derive(Serialize, Deserialize, Clone, Debug, Default, PartialEq)]
pub struct CpuInfo {
    pub model: Option<String>,
    pub cores_physical: Option<u32>,
    pub cores_logical: Option<u32>,
    /// The 1, 5 and 15 minute load averages.
    pub load: Option<[f64; 3]>,
}

#[derive(Serialize, Deserialize, Clone, Debug, Default, PartialEq)]
pub struct MemoryInfo {
    pub total_bytes: Option<u64>,
    pub available_bytes: Option<u64>,
    /// How "available" was counted on this system.
    pub available_how: Option<String>,
}

#[derive(Serialize, Deserialize, Clone, Debug, Default, PartialEq)]
pub struct DiskInfo {
    pub path: String,
    pub total_bytes: u64,
    pub available_bytes: u64,
}

#[derive(Serialize, Deserialize, Clone, Debug, Default, PartialEq)]
pub struct GpuInfo {
    pub name: String,
    pub vendor: Option<String>,
    pub driver: Option<String>,
    /// The CUDA version the driver supports (nvidia-smi), or None.
    pub cuda: Option<String>,
    /// The graphics API family it supports, e.g. "Metal 3" (Apple).
    pub api: Option<String>,
    pub cores: Option<u32>,
    pub vram_total_bytes: Option<u64>,
    pub vram_used_bytes: Option<u64>,
    /// True when the GPU shares the system's memory (Apple silicon): no VRAM of its own.
    pub unified_memory: bool,
    pub temperature_c: Option<f64>,
    pub utilization_pct: Option<f64>,
    /// Where these facts came from, e.g. "nvidia-smi", "system_profiler".
    pub source: String,
}

#[derive(Serialize, Deserialize, Clone, Debug, Default, PartialEq)]
pub struct NetworkInfo {
    pub interfaces: Vec<Interface>,
    /// An address in a tailnet's range on this host, if any.
    pub tailnet: Option<Tailnet>,
}

#[derive(Serialize, Deserialize, Clone, Debug, Default, PartialEq)]
pub struct Interface {
    pub name: String,
    pub up: bool,
    pub loopback: bool,
    /// IPv4 and IPv6 addresses, without a prefix length.
    pub addresses: Vec<String>,
}

#[derive(Serialize, Deserialize, Clone, Debug, Default, PartialEq)]
pub struct Tailnet {
    pub address: String,
    pub interface: String,
    /// How it was recognised: by the address range, not by asking a tailnet daemon.
    pub how: String,
}

#[derive(Serialize, Deserialize, Clone, Debug, Default, PartialEq)]
pub struct RuntimeInfo {
    pub pixi_path: String,
    /// `pixi --version`, None when pixi does not run here.
    pub pixi_version: Option<String>,
    pub release: Option<String>,
    pub previous_release: Option<String>,
    pub model: Option<String>,
    /// `[tool.rii] environment` of the release ("default" when not set).
    pub environment: Option<String>,
    /// The environment's folder (CONDA_PREFIX), None without a pixi environment.
    pub env_prefix: Option<String>,
    /// How the environment came to be (the agent's note: "locked: installed in 9.1 s", "skipped: no pixi.lock").
    pub env_note: Option<String>,
    /// sha256 of the release's pixi.lock; None when it has none.
    pub lock_sha256: Option<String>,
    /// The `version:` of that pixi.lock.
    pub lock_version: Option<u32>,
    /// What the lock resolves for this device's platform and the release's environment.
    pub package_count: Option<usize>,
    /// The packages themselves (left out with `?packages=false`).
    pub packages: Option<Vec<Package>>,
    /// The same for the release before this one, when it is still on the disk (for a diff).
    pub previous_lock_sha256: Option<String>,
    pub previous_packages: Option<Vec<Package>>,
    /// Packages the environment really holds (files in conda-meta/), to compare with the lock.
    pub packages_installed: Option<usize>,
    /// Bytes of the environment's files (hard links into pixi's cache are counted: shared, not extra).
    pub env_bytes: Option<u64>,
    /// Bytes under releases/ and models/, every file once (hard links counted once).
    pub releases_bytes: Option<u64>,
    pub models_bytes: Option<u64>,
    /// Releases kept on the disk (the release cache).
    pub releases_kept: usize,
}

#[derive(Serialize, Deserialize, Clone, Debug, Default, PartialEq, Eq, PartialOrd, Ord)]
pub struct Package {
    pub name: String,
    pub version: String,
    /// The conda build string; None for a PyPI package.
    pub build: Option<String>,
    /// e.g. "conda-forge", "pypi".
    pub channel: Option<String>,
    /// "conda" or "pypi".
    pub kind: String,
    /// The conda subdir: "noarch", "osx-arm64", …
    pub subdir: Option<String>,
    pub size_bytes: Option<u64>,
    pub license: Option<String>,
}

#[derive(Serialize, Deserialize, Clone, Debug, Default, PartialEq)]
pub struct ProcessInfo {
    pub running: bool,
    pub pid: Option<i32>,
    pub command: Option<Vec<String>>,
    pub started_at: Option<f64>,
    pub uptime_s: Option<u64>,
    pub rss_bytes: Option<u64>,
    pub cpu_percent: Option<f64>,
    /// Payload starts since the agent started (an update, a rollback, a reboot each start one).
    pub starts: u32,
    /// Starts after the first one.
    pub restarts: u32,
    /// How the last payload ended ("exit status: 0", "signal: 15 (SIGTERM)"), None while none has.
    pub last_exit: Option<String>,
}

/// `$RII_WORK/vehicle.json` as the payload wrote it, plus when. The agent adds nothing to the
/// payload's fields: `simulated` is the payload's own word (None when it says nothing).
#[derive(Serialize, Deserialize, Clone, Debug, Default, PartialEq)]
pub struct VehicleReport {
    pub reported_at: Option<f64>,
    pub simulated: Option<bool>,
    pub source: Option<String>,
    /// Every field of the file (autopilot, airframe, sensors, ekf, gps, link …), as written.
    pub report: serde_json::Value,
}

/// The conda platform of the machine this runs on, as pixi names it.
pub fn this_platform() -> Option<&'static str> {
    match (std::env::consts::OS, std::env::consts::ARCH) {
        ("macos", "aarch64") => Some("osx-arm64"),
        ("macos", "x86_64") => Some("osx-64"),
        ("linux", "x86_64") => Some("linux-64"),
        ("linux", "aarch64") => Some("linux-aarch64"),
        ("linux", "powerpc64") => Some("linux-ppc64le"),
        ("windows", "x86_64") => Some("win-64"),
        _ => None,
    }
}

/// What a pixi.lock resolves for one environment and platform: (lock version, packages sorted by
/// name). Reads the lock's own lines (formats 5 to 7), no YAML library: the environment's list of
/// package URLs, and each package's entry for its size, license and (PyPI) name and version.
/// None when the environment or the platform is not in the lock (an environment with
/// `packages: {}` has none on any platform: an empty list).
pub fn lock_packages(lock: &str, environment: &str, platform: &str) -> Option<(u32, Vec<Package>)> {
    let version = lock
        .lines()
        .find_map(|l| l.strip_prefix("version:"))
        .and_then(|v| v.trim().parse().ok())
        .unwrap_or(0);
    // 1. environments.<env>.packages.<platform>: "- conda: URL" / "- pypi: URL".
    let mut urls: Vec<(String, String)> = Vec::new();
    let (mut in_envs, mut in_env, mut in_pkgs, mut in_plat, mut found) =
        (false, false, false, false, false);
    for l in lock.lines() {
        let indent = l.len() - l.trim_start().len();
        let t = l.trim();
        if indent == 0 {
            in_envs = t == "environments:";
            in_env = false;
            continue;
        }
        if !in_envs {
            continue;
        }
        if indent == 2 {
            in_env = t == format!("{environment}:");
            in_pkgs = false;
            in_plat = false;
        } else if in_env && indent == 4 {
            in_pkgs = t == "packages:";
            in_plat = false;
            // An environment with no packages at all, on any platform.
            found |= t == "packages: {}";
        } else if in_env && in_pkgs && indent == 6 && !t.starts_with('-') {
            in_plat = t == format!("{platform}:");
            found |= in_plat;
        } else if in_plat && t.starts_with("- ") {
            if let Some((kind, url)) = t[2..].split_once(": ") {
                urls.push((kind.trim().to_string(), url.trim().to_string()));
            }
        }
    }
    if !found {
        return None;
    }
    // 2. The top-level packages: entry of each URL.
    let mut info: BTreeMap<String, BTreeMap<String, String>> = BTreeMap::new();
    let mut in_top = false;
    let mut cur: Option<String> = None;
    for l in lock.lines() {
        let indent = l.len() - l.trim_start().len();
        let t = l.trim();
        if indent == 0 && !t.starts_with('-') {
            in_top = t == "packages:";
            cur = None;
            continue;
        }
        if !in_top {
            continue;
        }
        if indent == 0 && t.starts_with("- ") {
            cur = t[2..].split_once(": ").map(|(_, u)| u.trim().to_string());
        } else if indent == 2 {
            if let (Some(u), Some((k, v))) = (&cur, t.split_once(": ")) {
                info.entry(u.clone()).or_default().insert(
                    k.to_string(),
                    v.trim().trim_matches(['\'', '"']).to_string(),
                );
            }
        }
    }
    let mut out: Vec<Package> = urls
        .into_iter()
        .map(|(kind, url)| {
            let fields = info.get(&url);
            let field = |k: &str| fields.and_then(|f| f.get(k)).cloned();
            let size_bytes = field("size").and_then(|s| s.parse().ok());
            let license = field("license");
            if kind == "conda" {
                let (channel, subdir, name, version, build) = conda_url(&url);
                Package {
                    name: field("name").unwrap_or(name),
                    version: field("version").unwrap_or(version),
                    build: field("build").or(Some(build)),
                    channel,
                    kind,
                    subdir,
                    size_bytes,
                    license,
                }
            } else {
                let (name, version) = wheel_name(&url);
                Package {
                    name: field("name").unwrap_or(name),
                    version: field("version").unwrap_or(version),
                    build: None,
                    channel: Some("pypi".into()),
                    kind,
                    subdir: None,
                    size_bytes,
                    license,
                }
            }
        })
        .collect();
    out.sort();
    Some((version, out))
}

/// What changed from `before` to `after`, by package name: (name, version+build before, after);
/// None on a side = the package is not there. Sorted by name; unchanged packages left out.
pub fn package_diff(
    before: &[Package],
    after: &[Package],
) -> Vec<(String, Option<String>, Option<String>)> {
    let label = |p: &Package| match &p.build {
        Some(b) => format!("{} {b}", p.version),
        None => p.version.clone(),
    };
    let a: BTreeMap<&str, String> = before.iter().map(|p| (p.name.as_str(), label(p))).collect();
    let b: BTreeMap<&str, String> = after.iter().map(|p| (p.name.as_str(), label(p))).collect();
    let mut names: Vec<&str> = a.keys().chain(b.keys()).copied().collect();
    names.sort();
    names.dedup();
    names
        .into_iter()
        .filter(|n| a.get(n) != b.get(n))
        .map(|n| (n.to_string(), a.get(n).cloned(), b.get(n).cloned()))
        .collect()
}

/// https://conda.anaconda.org/conda-forge/osx-arm64/numpy-2.1.0-py312h1_0.conda →
/// (channel, subdir, name, version, build).
fn conda_url(url: &str) -> (Option<String>, Option<String>, String, String, String) {
    let parts: Vec<&str> = url.trim_end_matches('/').rsplitn(3, '/').collect();
    let file = parts.first().copied().unwrap_or(url);
    let subdir = parts.get(1).map(|s| s.to_string());
    let channel = parts
        .get(2)
        .and_then(|c| c.rsplit('/').next())
        .map(str::to_string);
    let stem = file
        .strip_suffix(".conda")
        .or_else(|| file.strip_suffix(".tar.bz2"))
        .unwrap_or(file);
    let mut it = stem.rsplitn(3, '-');
    let build = it.next().unwrap_or("").to_string();
    let version = it.next().unwrap_or("").to_string();
    let name = it.next().unwrap_or(stem).to_string();
    (channel, subdir, name, version, build)
}

/// A PyPI file name → (name, version): `name-version-…whl` or `name-version.tar.gz`.
fn wheel_name(url: &str) -> (String, String) {
    let file = url.rsplit('/').next().unwrap_or(url);
    let file = file.split(['#', '?']).next().unwrap_or(file);
    let stem = file
        .strip_suffix(".whl")
        .or_else(|| file.strip_suffix(".tar.gz"))
        .or_else(|| file.strip_suffix(".zip"))
        .unwrap_or(file);
    let mut it = stem.splitn(3, '-');
    let name = it.next().unwrap_or(stem).replace('_', "-").to_lowercase();
    let version = it.next().unwrap_or("").to_string();
    (name, version)
}

#[cfg(test)]
mod tests {
    use super::*;

    const LOCK: &str = "version: 6
environments:
  default:
    channels:
    - url: https://conda.anaconda.org/conda-forge/
    packages:
      osx-arm64:
      - conda: https://conda.anaconda.org/conda-forge/osx-arm64/numpy-2.1.0-py312h1_0.conda
      - conda: https://conda.anaconda.org/conda-forge/noarch/tzdata-2024a-h0c530f3_0.conda
      - pypi: https://files.pythonhosted.org/packages/aa/bb/onnx_graphsurgeon-0.5.2-py2.py3-none-any.whl
      linux-64:
      - conda: https://conda.anaconda.org/conda-forge/linux-64/numpy-2.1.0-py312h2_0.conda
  gpu:
    packages:
      osx-arm64:
      - conda: https://conda.anaconda.org/conda-forge/osx-arm64/numpy-2.0.0-py312h9_0.conda
packages:
- conda: https://conda.anaconda.org/conda-forge/osx-arm64/numpy-2.1.0-py312h1_0.conda
  sha256: abc
  depends:
  - python >=3.12
  license: BSD-3-Clause
  size: 5000
- conda: https://conda.anaconda.org/conda-forge/noarch/tzdata-2024a-h0c530f3_0.conda
  size: 120
- pypi: https://files.pythonhosted.org/packages/aa/bb/onnx_graphsurgeon-0.5.2-py2.py3-none-any.whl
  name: onnx-graphsurgeon
  version: 0.5.2
";

    #[test]
    fn a_lock_gives_the_packages_of_one_environment_and_platform() {
        let (v, p) = lock_packages(LOCK, "default", "osx-arm64").unwrap();
        assert_eq!(v, 6);
        assert_eq!(p.len(), 3);
        let numpy = p.iter().find(|x| x.name == "numpy").unwrap();
        assert_eq!(
            (
                numpy.version.as_str(),
                numpy.build.as_deref(),
                numpy.channel.as_deref(),
                numpy.subdir.as_deref()
            ),
            (
                "2.1.0",
                Some("py312h1_0"),
                Some("conda-forge"),
                Some("osx-arm64")
            )
        );
        assert_eq!(
            (numpy.size_bytes, numpy.license.as_deref()),
            (Some(5000), Some("BSD-3-Clause"))
        );
        let tz = p.iter().find(|x| x.name == "tzdata").unwrap();
        assert_eq!(
            (
                tz.version.as_str(),
                tz.subdir.as_deref(),
                tz.license.as_deref()
            ),
            ("2024a", Some("noarch"), None)
        );
        let og = p.iter().find(|x| x.kind == "pypi").unwrap();
        assert_eq!(
            (
                og.name.as_str(),
                og.version.as_str(),
                og.channel.as_deref(),
                og.build.as_ref()
            ),
            ("onnx-graphsurgeon", "0.5.2", Some("pypi"), None)
        );
        // Another environment, another platform; and one the lock does not have.
        assert_eq!(
            lock_packages(LOCK, "gpu", "osx-arm64").unwrap().1[0].version,
            "2.0.0"
        );
        assert_eq!(
            lock_packages(LOCK, "default", "linux-64").unwrap().1[0]
                .build
                .as_deref(),
            Some("py312h2_0")
        );
        assert!(lock_packages(LOCK, "default", "win-64").is_none());
        assert!(lock_packages(LOCK, "cuda", "osx-arm64").is_none());
        let empty = "version: 7\nenvironments:\n  default:\n    channels:\n    - url: https://conda.anaconda.org/conda-forge/\n    packages: {}\npackages: []\n";
        assert_eq!(
            lock_packages(empty, "default", "osx-arm64"),
            Some((7, vec![]))
        );
    }

    #[test]
    fn the_real_locks_of_the_perception_releases_differ_in_onnxruntime() {
        let root = std::path::Path::new(env!("CARGO_MANIFEST_DIR")).join("../../payloads");
        let ort = |dir: &str| {
            let lock = std::fs::read_to_string(root.join(dir).join("pixi.lock")).unwrap();
            let (v, p) = lock_packages(&lock, "default", "osx-arm64").unwrap();
            assert!(v >= 5 && p.len() > 10, "{dir}: {} packages", p.len());
            assert!(p
                .iter()
                .all(|x| !x.name.is_empty() && !x.version.is_empty()));
            p.into_iter()
                .find(|x| x.name == "onnxruntime")
                .unwrap()
                .version
        };
        assert!(ort("perception-ort131").starts_with("1.31"));
        assert!(ort("perception-ort111").starts_with("1.11"));
        // The diff between the two names onnxruntime, and only what differs.
        let pk = |dir: &str| {
            lock_packages(
                &std::fs::read_to_string(root.join(dir).join("pixi.lock")).unwrap(),
                "default",
                "osx-arm64",
            )
            .unwrap()
            .1
        };
        let d = package_diff(&pk("perception-ort131"), &pk("perception-ort111"));
        assert!(d.iter().any(|(n, a, b)| n == "onnxruntime"
            && a.as_deref().is_some_and(|v| v.starts_with("1.31"))
            && b.as_deref().is_some_and(|v| v.starts_with("1.11"))));
        assert!(package_diff(&pk("perception-ort131"), &pk("perception-ort131")).is_empty());
    }
}
