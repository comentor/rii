//! The facts behind `GET /system` (rii_proto::system, docs/interfaces.md), read from the host the
//! agent runs on. What cannot be read is None — never a guess.
//!
//! Cheap on purpose: the slow facts (OS, CPU model, GPUs, pixi's version) are read on the first
//! request and kept ten minutes, the network thirty seconds, the sizes on the disk thirty seconds (an environment's
//! size for as long as it exists), a lock's package list for as long as the lock is the same. Load,
//! memory and the payload's process are read on every request.

use crate::lock::Locked;
use rii_proto::system::*;
use rii_proto::{read_manifest, sha256_hex, CONTRACT_PROTO};
use std::collections::{BTreeMap, HashSet};
use std::ffi::CStr;
use std::path::{Path, PathBuf};
use std::process::{Command, Stdio};
use std::sync::Mutex;
use std::time::{Duration, Instant};

const STATIC_FOR: Duration = Duration::from_secs(600);
const NET_FOR: Duration = Duration::from_secs(30);
const SIZES_FOR: Duration = Duration::from_secs(30);

/// What a report needs from the agent besides the host.
pub(crate) struct Inputs {
    pub name: String,
    pub kind: String,
    pub index: u32,
    pub root: PathBuf,
    pub pixi: PathBuf,
    pub uptime_s: u64,
    pub releases: Vec<String>,
    pub models: Vec<String>,
    pub releases_kept: usize,
    pub cache: Option<rii_proto::CacheInfo>,
    pub env_note: Option<String>,
    pub env_prefix: Option<String>,
    pub running: bool,
    pub pid: Option<i32>,
    pub command: Option<Vec<String>>,
    pub started_at: Option<f64>,
    pub starts: u32,
    pub last_exit: Option<String>,
    pub packages: bool,
}

#[derive(Clone, Default)]
struct Statics {
    host: HostInfo,
    cpu: CpuInfo,
    memory_total: Option<u64>,
    gpus: Vec<GpuInfo>,
    gpu_source: String,
    pixi_version: Option<String>,
}

/// When the sizes were taken, and the bytes the releases and the models take on the disk (`None`: not known).
type StoreSizes = (Instant, Option<u64>, Option<u64>);
/// The version of a `pixi.lock` and its packages for this platform.
type LockPackages = (u32, Vec<Package>);

#[derive(Default)]
pub(crate) struct Cache {
    statics: Mutex<Option<(Instant, Statics)>>,
    net: Mutex<Option<(Instant, NetworkInfo)>>,
    store: Mutex<Option<StoreSizes>>,
    envs: Mutex<BTreeMap<String, u64>>,
    locks: Mutex<BTreeMap<String, Option<LockPackages>>>,
}

impl Cache {
    fn statics(&self, pixi: &Path) -> Statics {
        if let Some((at, s)) = self.statics.locked().as_ref() {
            if at.elapsed() < STATIC_FOR {
                return s.clone();
            }
        }
        let (gpus, gpu_source) = gpus();
        let s = Statics {
            host: host(),
            cpu: cpu(),
            memory_total: memory_total(),
            gpus,
            gpu_source,
            pixi_version: pixi_version(pixi),
        };
        *self.statics.locked() = Some((Instant::now(), s.clone()));
        s
    }

    fn network(&self) -> NetworkInfo {
        if let Some((at, n)) = self.net.locked().as_ref() {
            if at.elapsed() < NET_FOR {
                return n.clone();
            }
        }
        let n = network();
        *self.net.locked() = Some((Instant::now(), n.clone()));
        n
    }

    fn store(&self, root: &Path) -> (Option<u64>, Option<u64>) {
        if let Some((at, r, m)) = self.store.locked().as_ref() {
            if at.elapsed() < SIZES_FOR {
                return (*r, *m);
            }
        }
        let (r, m) = (
            dir_bytes(&root.join("releases")),
            dir_bytes(&root.join("models")),
        );
        *self.store.locked() = Some((Instant::now(), r, m));
        (r, m)
    }

    fn env_bytes(&self, prefix: &str) -> Option<u64> {
        if !Path::new(prefix).is_dir() {
            self.envs.locked().remove(prefix);
            return None;
        }
        if let Some(b) = self.envs.locked().get(prefix) {
            return Some(*b);
        }
        let b = dir_bytes(Path::new(prefix))?;
        self.envs.locked().insert(prefix.to_string(), b);
        Some(b)
    }

    /// (lock sha256, lock version, packages) of a release folder, for `environment` on this platform.
    fn lock(
        &self,
        dir: &Path,
        environment: &str,
    ) -> Option<(String, Option<u32>, Option<Vec<Package>>)> {
        let text = std::fs::read_to_string(dir.join("pixi.lock")).ok()?;
        let sha = sha256_hex(text.as_bytes());
        let key = format!("{sha}/{environment}");
        let parsed = {
            let mut locks = self.locks.locked();
            locks
                .entry(key)
                .or_insert_with(|| {
                    this_platform().and_then(|p| lock_packages(&text, environment, p))
                })
                .clone()
        };
        Some(match parsed {
            Some((v, p)) => (sha, Some(v), Some(p)),
            None => (sha, None, None),
        })
    }
}

fn now() -> f64 {
    std::time::SystemTime::now()
        .duration_since(std::time::UNIX_EPOCH)
        .map(|d| d.as_secs_f64())
        .unwrap_or(0.0)
}

/// The whole report. Blocking (files, a few short commands): run it off the async threads.
pub(crate) fn report(cache: &Cache, i: Inputs) -> SystemReport {
    let st = cache.statics(&i.pixi);
    let mut host = st.host.clone();
    host.uptime_s = host.boot_at.map(|b| (now() - b).max(0.0) as u64);
    let mut cpu = st.cpu.clone();
    cpu.load = load();
    let (available_bytes, available_how) = memory_available();
    let release = i.releases.last().cloned();
    let previous_release = i
        .releases
        .len()
        .checked_sub(2)
        .map(|k| i.releases[k].clone());
    let rel_dir = |id: &str| i.root.join("releases").join(id);
    let manifest = release
        .as_deref()
        .and_then(|id| read_manifest(&rel_dir(id)).ok());
    let environment = manifest
        .as_ref()
        .map(|m| m.environment.clone().unwrap_or_else(|| "default".into()));
    let env_name = environment.clone().unwrap_or_else(|| "default".into());
    let cur = release
        .as_deref()
        .and_then(|id| cache.lock(&rel_dir(id), &env_name));
    let prev = previous_release
        .as_deref()
        .filter(|id| rel_dir(id).is_dir())
        .and_then(|id| {
            let env = read_manifest(&rel_dir(id))
                .ok()
                .and_then(|m| m.environment)
                .unwrap_or_else(|| "default".into());
            cache.lock(&rel_dir(id), &env)
        });
    let package_count = cur.as_ref().and_then(|c| c.2.as_ref().map(Vec::len));
    let (releases_bytes, models_bytes) = cache.store(&i.root);
    let runtime = RuntimeInfo {
        pixi_path: i.pixi.display().to_string(),
        pixi_version: st.pixi_version.clone(),
        release,
        previous_release,
        model: i.models.last().cloned(),
        environment,
        env_prefix: i.env_prefix.clone(),
        env_note: i.env_note.clone(),
        lock_sha256: cur.as_ref().map(|c| c.0.clone()),
        lock_version: cur.as_ref().and_then(|c| c.1),
        package_count,
        packages: if i.packages {
            cur.as_ref().and_then(|c| c.2.clone())
        } else {
            None
        },
        previous_lock_sha256: prev.as_ref().map(|p| p.0.clone()),
        previous_packages: if i.packages {
            prev.as_ref().and_then(|p| p.2.clone())
        } else {
            None
        },
        packages_installed: i
            .env_prefix
            .as_deref()
            .and_then(|p| conda_meta_count(Path::new(p))),
        env_bytes: i.env_prefix.as_deref().and_then(|p| cache.env_bytes(p)),
        releases_bytes,
        models_bytes,
        releases_kept: i.releases_kept,
    };
    let (rss_bytes, cpu_percent) = i.pid.filter(|_| i.running).map(ps).unwrap_or((None, None));
    let process = ProcessInfo {
        running: i.running,
        pid: i.pid.filter(|_| i.running),
        command: i.command.clone(),
        started_at: i.started_at,
        uptime_s: i
            .started_at
            .filter(|_| i.running)
            .map(|t| (now() - t).max(0.0) as u64),
        rss_bytes,
        cpu_percent,
        starts: i.starts,
        restarts: i.starts.saturating_sub(1),
        last_exit: i.last_exit.clone(),
    };
    SystemReport {
        proto: SYSTEM_PROTO,
        device: i.name.clone(),
        at: now(),
        agent: AgentInfo {
            name: i.name.clone(),
            kind: i.kind.clone(),
            index: i.index,
            version: rii_proto::AGENT_VERSION.into(),
            contract_proto: CONTRACT_PROTO,
            pid: std::process::id(),
            uptime_s: i.uptime_s,
            root: i.root.display().to_string(),
        },
        host,
        cpu,
        memory: MemoryInfo {
            total_bytes: st.memory_total,
            available_bytes,
            available_how,
        },
        disk: disk(&i.root),
        gpus: st.gpus.clone(),
        gpu_source: st.gpu_source.clone(),
        network: cache.network(),
        runtime,
        process,
        ports: manifest.and_then(|m| m.ports).unwrap_or_default(),
        vehicle: vehicle(&i.root.join("work").join("vehicle.json")),
        cache: i.cache.clone(),
        facts: Some(crate::facts::current(&i.pixi, &i.root)),
    }
}

// ───────────────────────── commands and files ─────────────────────────

/// stdout of a short command, None when it is not there, fails or takes longer than `secs`. The output
/// is read WHILE the command runs: a pipe holds 64 KiB, and a command that writes more would wait for a
/// reader that only comes after it has ended.
fn run(prog: &str, args: &[&str], secs: u64) -> Option<String> {
    let mut child = Command::new(prog)
        .args(args)
        .stdin(Stdio::null())
        .stdout(Stdio::piped())
        .stderr(Stdio::null())
        .env("LC_ALL", "C")
        .spawn()
        .ok()?;
    let mut pipe = child.stdout.take()?;
    let (tx, rx) = std::sync::mpsc::channel();
    std::thread::spawn(move || {
        let mut out = Vec::new();
        let _ = std::io::Read::read_to_end(&mut pipe, &mut out);
        let _ = tx.send(out);
    });
    let until = Instant::now() + Duration::from_secs(secs);
    loop {
        match child.try_wait() {
            Ok(Some(s)) if s.success() => break,
            Ok(Some(_)) | Err(_) => return None,
            Ok(None) if Instant::now() > until => {
                let _ = child.kill();
                let _ = child.wait();
                return None;
            }
            Ok(None) => std::thread::sleep(Duration::from_millis(10)),
        }
    }
    // The command has ended; a child of it that kept the pipe open must not hold this up either.
    String::from_utf8(rx.recv_timeout(Duration::from_secs(2)).ok()?).ok()
}

fn first_line(s: Option<String>) -> Option<String> {
    s.and_then(|s| s.lines().next().map(|l| l.trim().to_string()))
        .filter(|s| !s.is_empty())
}

fn find_tool(name: &str) -> Option<PathBuf> {
    let path = format!(
        "{}:/usr/bin:/usr/local/bin:/usr/sbin",
        std::env::var("PATH").unwrap_or_default()
    );
    path.split(':')
        .filter(|d| !d.is_empty())
        .map(|d| Path::new(d).join(name))
        .find(|p| p.is_file())
}

/// The text of a C string in a fixed buffer, up to the first NUL or the end of the buffer. Not `CStr::from_ptr`: a
/// buffer a libc call filled to the brim without a terminating NUL (gethostname does so for a name that is too long)
/// would be read past its end.
fn cstr(b: &[libc::c_char]) -> Option<String> {
    let bytes: Vec<u8> = b
        .iter()
        .take_while(|c| **c != 0)
        .map(|c| *c as u8)
        .collect();
    let s = String::from_utf8_lossy(&bytes).trim().to_string();
    (!s.is_empty()).then_some(s)
}

fn hostname() -> Option<String> {
    let mut buf = [0 as libc::c_char; 256];
    // SAFETY: `buf` is a live, writable array and the length passed is its own, so libc writes at most 256 bytes into it.
    // The name may fill it without a NUL, which `cstr` copes with.
    (unsafe { libc::gethostname(buf.as_mut_ptr(), buf.len()) } == 0)
        .then(|| cstr(&buf))
        .flatten()
}

#[cfg(target_os = "macos")]
fn sysctl_raw(name: &str) -> Option<Vec<u8>> {
    let c = std::ffi::CString::new(name).ok()?;
    let mut len: libc::size_t = 0;
    // SAFETY: `c` is a NUL-terminated string that outlives the call; a null `oldp` only asks for the size, which libc
    // writes into `len`, a live `size_t`; no new value is set (`newp` null, length 0).
    if unsafe {
        libc::sysctlbyname(
            c.as_ptr(),
            std::ptr::null_mut(),
            &mut len,
            std::ptr::null_mut(),
            0,
        )
    } != 0
        || len == 0
    {
        return None;
    }
    let mut buf = vec![0u8; len];
    // SAFETY: as above, and `buf` is `len` writable bytes: libc writes at most `len` bytes into it and stores the
    // number it wrote back into `len`, which is then used to truncate.
    if unsafe {
        libc::sysctlbyname(
            c.as_ptr(),
            buf.as_mut_ptr().cast(),
            &mut len,
            std::ptr::null_mut(),
            0,
        )
    } != 0
    {
        return None;
    }
    buf.truncate(len);
    Some(buf)
}

#[cfg(target_os = "macos")]
fn sysctl_str(name: &str) -> Option<String> {
    let b = sysctl_raw(name)?;
    let s = String::from_utf8_lossy(b.split(|c| *c == 0).next()?)
        .trim()
        .to_string();
    (!s.is_empty()).then_some(s)
}

#[cfg(target_os = "macos")]
fn sysctl_u64(name: &str) -> Option<u64> {
    let b = sysctl_raw(name)?;
    match b.len() {
        4 => Some(u32::from_ne_bytes(b[..4].try_into().ok()?) as u64),
        8 => Some(u64::from_ne_bytes(b[..8].try_into().ok()?)),
        _ => None,
    }
}

/// `KEY=value` lines of /etc/os-release.
#[cfg(any(test, not(target_os = "macos")))] // read on Linux; compiled for the tests everywhere
fn os_release(text: &str) -> BTreeMap<String, String> {
    text.lines()
        .filter_map(|l| l.split_once('='))
        .map(|(k, v)| (k.trim().to_string(), v.trim().trim_matches('"').to_string()))
        .collect()
}

fn host() -> HostInfo {
    // SAFETY: `utsname` is plain C data (arrays of c_char) for which all-zero bytes are a valid value.
    let mut u: libc::utsname = unsafe { std::mem::zeroed() };
    // SAFETY: `u` is a live, writable `utsname`, which is all uname writes to.
    let ok = unsafe { libc::uname(&mut u) } == 0;
    let mut h = HostInfo {
        hostname: hostname(),
        kernel_name: ok.then(|| cstr(&u.sysname)).flatten(),
        kernel_release: ok.then(|| cstr(&u.release)).flatten(),
        kernel_version: ok.then(|| cstr(&u.version)).flatten(),
        arch: ok.then(|| cstr(&u.machine)).flatten(),
        platform: this_platform().map(str::to_string),
        ..HostInfo::default()
    };
    #[cfg(target_os = "macos")]
    {
        h.os_name = first_line(run("sw_vers", &["-productName"], 3));
        h.os_version = first_line(run("sw_vers", &["-productVersion"], 3));
        h.os_build = first_line(run("sw_vers", &["-buildVersion"], 3));
        h.model = sysctl_str("hw.model");
        h.boot_at = sysctl_raw("kern.boottime")
            .filter(|b| b.len() >= 8)
            .and_then(|b| b[..8].try_into().ok())
            .map(|s| i64::from_ne_bytes(s) as f64);
    }
    #[cfg(target_os = "linux")]
    {
        let os = os_release(&std::fs::read_to_string("/etc/os-release").unwrap_or_default());
        h.os_name = os.get("NAME").cloned();
        h.os_version = os.get("VERSION_ID").or(os.get("VERSION")).cloned();
        h.os_build = os.get("BUILD_ID").cloned();
        h.model = std::fs::read_to_string("/proc/device-tree/model")
            .ok()
            .map(|s| s.trim_matches(['\0', ' ', '\n']).to_string())
            .filter(|s| !s.is_empty());
        let up = std::fs::read_to_string("/proc/uptime").ok().and_then(|s| {
            s.split_whitespace()
                .next()
                .and_then(|x| x.parse::<f64>().ok())
        });
        h.boot_at = up.map(|u| now() - u);
    }
    h
}

/// "model name" (x86) or "Model"/"Hardware" (ARM boards) of /proc/cpuinfo, and the physical cores.
#[cfg(any(test, not(target_os = "macos")))] // read on Linux; compiled for the tests everywhere
fn cpuinfo(text: &str) -> (Option<String>, Option<u32>) {
    let field = |k: &str| {
        text.lines()
            .find_map(|l| {
                l.split_once(':')
                    .filter(|(a, _)| a.trim() == k)
                    .map(|(_, v)| v.trim().to_string())
            })
            .filter(|s| !s.is_empty())
    };
    let model = field("model name")
        .or_else(|| field("Model"))
        .or_else(|| field("Hardware"));
    let mut cores = HashSet::new();
    let mut phys = String::new();
    for l in text.lines() {
        if let Some((k, v)) = l.split_once(':') {
            match k.trim() {
                "physical id" => phys = v.trim().to_string(),
                "core id" => {
                    cores.insert((phys.clone(), v.trim().to_string()));
                }
                _ => {}
            }
        }
    }
    (model, (!cores.is_empty()).then_some(cores.len() as u32))
}

fn cpu() -> CpuInfo {
    let logical = std::thread::available_parallelism()
        .ok()
        .map(|n| n.get() as u32);
    #[cfg(target_os = "macos")]
    return CpuInfo {
        model: sysctl_str("machdep.cpu.brand_string"),
        cores_physical: sysctl_u64("hw.physicalcpu").map(|n| n as u32),
        cores_logical: logical,
        load: None,
    };
    #[cfg(not(target_os = "macos"))]
    {
        let (model, physical) =
            cpuinfo(&std::fs::read_to_string("/proc/cpuinfo").unwrap_or_default());
        CpuInfo {
            model,
            cores_physical: physical,
            cores_logical: logical,
            load: None,
        }
    }
}

fn load() -> Option<[f64; 3]> {
    let mut l = [0f64; 3];
    // SAFETY: `l` has room for the 3 doubles that are asked for.
    (unsafe { libc::getloadavg(l.as_mut_ptr(), 3) } == 3)
        .then(|| l.map(|x| (x * 100.0).round() / 100.0))
}

/// MemTotal and MemAvailable of /proc/meminfo, in bytes.
#[cfg(any(test, not(target_os = "macos")))] // read on Linux; compiled for the tests everywhere
fn meminfo(text: &str) -> (Option<u64>, Option<u64>) {
    let kb = |k: &str| {
        text.lines()
            .find_map(|l| l.strip_prefix(k))
            .and_then(|v| v.trim().trim_end_matches("kB").trim().parse::<u64>().ok())
            .map(|v| v * 1024)
    };
    (kb("MemTotal:"), kb("MemAvailable:"))
}

/// vm_stat (macOS): free + inactive + speculative pages, in bytes.
#[cfg(any(test, target_os = "macos"))] // read on macOS; compiled for the tests everywhere
fn vm_stat(text: &str) -> Option<u64> {
    let page: u64 = text
        .lines()
        .next()?
        .split("page size of ")
        .nth(1)?
        .split_whitespace()
        .next()?
        .parse()
        .ok()?;
    let pages = |k: &str| {
        text.lines()
            .find_map(|l| l.strip_prefix(k))
            .and_then(|v| v.trim().trim_end_matches('.').parse::<u64>().ok())
    };
    Some(
        (pages("Pages free:")?
            + pages("Pages inactive:")?
            + pages("Pages speculative:").unwrap_or(0))
            * page,
    )
}

fn memory_total() -> Option<u64> {
    #[cfg(target_os = "macos")]
    return sysctl_u64("hw.memsize");
    #[cfg(not(target_os = "macos"))]
    meminfo(&std::fs::read_to_string("/proc/meminfo").unwrap_or_default()).0
}

fn memory_available() -> (Option<u64>, Option<String>) {
    #[cfg(target_os = "macos")]
    {
        let a = run("vm_stat", &[], 3).and_then(|t| vm_stat(&t));
        (
            a,
            a.map(|_| "vm_stat: free + inactive + speculative pages".into()),
        )
    }
    #[cfg(not(target_os = "macos"))]
    {
        let a = meminfo(&std::fs::read_to_string("/proc/meminfo").unwrap_or_default()).1;
        (a, a.map(|_| "/proc/meminfo MemAvailable".into()))
    }
}

fn disk(root: &Path) -> Option<DiskInfo> {
    let c = std::ffi::CString::new(root.as_os_str().as_encoded_bytes()).ok()?;
    // SAFETY: `statvfs` is plain C data for which all-zero bytes are a valid value.
    let mut s: libc::statvfs = unsafe { std::mem::zeroed() };
    // SAFETY: `c` is a NUL-terminated path that outlives the call and `s` is a live, writable `statvfs`.
    if unsafe { libc::statvfs(c.as_ptr(), &mut s) } != 0 {
        return None;
    }
    let f = s.f_frsize as u64;
    Some(DiskInfo {
        path: root.display().to_string(),
        total_bytes: s.f_blocks as u64 * f,
        available_bytes: s.f_bavail as u64 * f,
    })
}

/// `nvidia-smi --query-gpu=name,driver_version,memory.used,memory.total,temperature.gpu,utilization.gpu
/// --format=csv,noheader,nounits` lines (MiB, °C, %).
fn nvidia_csv(text: &str, cuda: Option<String>) -> Vec<GpuInfo> {
    text.lines()
        .filter(|l| !l.trim().is_empty())
        .map(|l| {
            let f: Vec<&str> = l.split(',').map(str::trim).collect();
            let n = |i: usize| f.get(i).and_then(|v| v.parse::<f64>().ok());
            GpuInfo {
                name: f.first().unwrap_or(&"").to_string(),
                vendor: Some("NVIDIA".into()),
                driver: f
                    .get(1)
                    .map(|s| s.to_string())
                    .filter(|s| !s.is_empty() && !s.contains("N/A")),
                cuda: cuda.clone(),
                vram_used_bytes: n(2).map(|m| (m * 1048576.0) as u64),
                vram_total_bytes: n(3).map(|m| (m * 1048576.0) as u64),
                temperature_c: n(4),
                utilization_pct: n(5),
                source: "nvidia-smi".into(),
                ..GpuInfo::default()
            }
        })
        .collect()
}

/// `system_profiler SPDisplaysDataType -json` (macOS).
fn apple_gpus(json: &str) -> Vec<GpuInfo> {
    let v: serde_json::Value = serde_json::from_str(json).unwrap_or_default();
    v["SPDisplaysDataType"]
        .as_array()
        .map(|a| {
            a.iter()
                .map(|g| {
                    let s = |k: &str| g[k].as_str().map(str::to_string);
                    let vendor = s("spdisplays_vendor")
                        .map(|x| x.trim_start_matches("sppci_vendor_").to_string());
                    let api = s("spdisplays_mtlgpufamilysupport").map(|x| {
                        x.trim_start_matches("spdisplays_")
                            .replace("metal", "Metal ")
                    });
                    GpuInfo {
                        name: s("sppci_model").or(s("_name")).unwrap_or_default(),
                        unified_memory: vendor.as_deref() == Some("Apple"),
                        vendor,
                        api,
                        cores: s("sppci_cores").and_then(|c| c.parse().ok()),
                        vram_total_bytes: s("spdisplays_vram")
                            .and_then(|x| x.split_whitespace().next()?.parse::<u64>().ok())
                            .map(|mb| mb * 1048576),
                        source: "system_profiler".into(),
                        ..GpuInfo::default()
                    }
                })
                .filter(|g| !g.name.is_empty())
                .collect()
        })
        .unwrap_or_default()
}

fn gpus() -> (Vec<GpuInfo>, String) {
    if let Some(smi) = find_tool("nvidia-smi") {
        let smi = smi.display().to_string();
        let cuda = run(&smi, &[], 5).and_then(|t| {
            t.split("CUDA Version:")
                .nth(1)
                .and_then(|x| x.split_whitespace().next())
                .map(str::to_string)
        });
        let q = run(&smi, &["--query-gpu=name,driver_version,memory.used,memory.total,temperature.gpu,utilization.gpu", "--format=csv,noheader,nounits"], 5);
        return match q {
            Some(t) => (nvidia_csv(&t, cuda), smi),
            None => (
                Vec::new(),
                format!("{smi} is there but did not answer (no driver loaded?)"),
            ),
        };
    }
    #[cfg(target_os = "macos")]
    {
        let g = run("system_profiler", &["SPDisplaysDataType", "-json"], 15)
            .map(|t| apple_gpus(&t))
            .unwrap_or_default();
        let how = if g.is_empty() {
            "no nvidia-smi; system_profiler named no GPU"
        } else {
            "system_profiler SPDisplaysDataType (no nvidia-smi)"
        };
        (g, how.into())
    }
    #[cfg(not(target_os = "macos"))]
    {
        let _ = apple_gpus;
        (Vec::new(), "none found: no nvidia-smi on this host".into())
    }
}

fn pixi_version(pixi: &Path) -> Option<String> {
    first_line(run(&pixi.display().to_string(), &["--version"], 5))
        .map(|v| v.trim_start_matches("pixi ").to_string())
}

/// Whether an address is in a tailnet's range: Tailscale's 100.64.0.0/10 and fd7a:115c:a1e0::/48.
fn tailnet_address(a: &std::net::IpAddr) -> bool {
    match a {
        std::net::IpAddr::V4(v) => v.octets()[0] == 100 && (v.octets()[1] & 0xC0) == 64,
        std::net::IpAddr::V6(v) => v.segments()[..3] == [0xfd7a, 0x115c, 0xa1e0],
    }
}

fn network() -> NetworkInfo {
    let mut list: Vec<Interface> = Vec::new();
    let mut tail = None;
    let mut ifa: *mut libc::ifaddrs = std::ptr::null_mut();
    // SAFETY: `ifa` is a live pointer slot that getifaddrs fills with the head of a list it allocates; on failure
    // nothing was allocated and the list is not touched. The list is walked below and freed once, at the end,
    // by the only owner (this function): no reference taken from it outlives `freeifaddrs`.
    if unsafe { libc::getifaddrs(&mut ifa) } != 0 {
        return NetworkInfo::default();
    }
    let mut p = ifa;
    while !p.is_null() {
        // SAFETY: `p` is not null (loop condition) and is either the head returned by getifaddrs or an `ifa_next`
        // of a node of that list, which stays allocated and unchanged until freeifaddrs below.
        let a = unsafe { &*p };
        p = a.ifa_next;
        if a.ifa_name.is_null() {
            continue;
        }
        // SAFETY: `ifa_name` is not null (checked) and is a NUL-terminated string that getifaddrs allocated with the node.
        let name = unsafe { CStr::from_ptr(a.ifa_name) }
            .to_string_lossy()
            .into_owned();
        let flags = a.ifa_flags as libc::c_int;
        let addr = if a.ifa_addr.is_null() {
            None
        } else {
            // SAFETY: `ifa_addr` is not null (checked above) and points to a sockaddr that getifaddrs allocated; its
            // `sa_family` says which struct it is, which is what the two casts below rely on.
            match unsafe { (*a.ifa_addr).sa_family } as libc::c_int {
                libc::AF_INET => {
                    // SAFETY: the family is AF_INET, so the sockaddr is a `sockaddr_in` (same allocation, suitably aligned).
                    let sin = unsafe { &*(a.ifa_addr as *const libc::sockaddr_in) };
                    Some(std::net::IpAddr::V4(std::net::Ipv4Addr::from(
                        u32::from_be(sin.sin_addr.s_addr),
                    )))
                }
                libc::AF_INET6 => {
                    // SAFETY: the family is AF_INET6, so the sockaddr is a `sockaddr_in6` (same allocation, suitably aligned).
                    let sin6 = unsafe { &*(a.ifa_addr as *const libc::sockaddr_in6) };
                    Some(std::net::IpAddr::V6(std::net::Ipv6Addr::from(
                        sin6.sin6_addr.s6_addr,
                    )))
                }
                _ => None,
            }
        };
        let k = match list.iter().position(|i| i.name == name) {
            Some(k) => k,
            None => {
                list.push(Interface {
                    name: name.clone(),
                    up: flags & libc::IFF_UP != 0,
                    loopback: flags & libc::IFF_LOOPBACK != 0,
                    addresses: Vec::new(),
                });
                list.len() - 1
            }
        };
        if let Some(ad) = addr {
            if tail.is_none() && tailnet_address(&ad) {
                tail = Some(Tailnet {
                    address: ad.to_string(),
                    interface: name.clone(),
                    how: "an address in Tailscale's range (100.64.0.0/10 or fd7a:115c:a1e0::/48)"
                        .into(),
                });
            }
            list[k].addresses.push(ad.to_string());
        }
    }
    // SAFETY: `ifa` is the head that getifaddrs returned, not freed before, and nothing points into the list any more
    // (`name` and the addresses were copied out into owned values).
    unsafe { libc::freeifaddrs(ifa) };
    // Interfaces with no address (and no use to a reader) are left out.
    list.retain(|i| !i.addresses.is_empty());
    NetworkInfo {
        interfaces: list,
        tailnet: tail,
    }
}

/// Bytes of the files under `dir`, every file once (a hard link is counted once), symlinks not
/// followed. None when `dir` does not exist.
pub(crate) fn dir_bytes(dir: &Path) -> Option<u64> {
    use std::os::unix::fs::MetadataExt;
    if !dir.is_dir() {
        return None;
    }
    let mut seen = HashSet::new();
    let mut total = 0u64;
    let mut stack = vec![dir.to_path_buf()];
    while let Some(d) = stack.pop() {
        let Ok(rd) = std::fs::read_dir(&d) else {
            continue;
        };
        for e in rd.flatten() {
            let Ok(m) = e.metadata() else { continue };
            if m.is_dir() {
                stack.push(e.path());
            } else if m.is_file() && seen.insert((m.dev(), m.ino())) {
                total += m.len();
            }
        }
    }
    Some(total)
}

fn conda_meta_count(prefix: &Path) -> Option<usize> {
    Some(
        std::fs::read_dir(prefix.join("conda-meta"))
            .ok()?
            .flatten()
            .filter(|e| e.path().extension().is_some_and(|x| x == "json"))
            .count(),
    )
}

/// RSS (bytes) and CPU % of a process, from `ps` (macOS and Linux alike).
fn ps(pid: i32) -> (Option<u64>, Option<f64>) {
    let Some(out) = run("ps", &["-o", "rss=,%cpu=", "-p", &pid.to_string()], 3) else {
        return (None, None);
    };
    let f: Vec<&str> = out.split_whitespace().collect();
    (
        f.first()
            .and_then(|v| v.parse::<u64>().ok())
            .map(|kb| kb * 1024),
        f.get(1).and_then(|v| v.parse().ok()),
    )
}

fn vehicle(path: &Path) -> Option<VehicleReport> {
    let text = std::fs::read_to_string(path).ok()?;
    let report: serde_json::Value = serde_json::from_str(&text)
        .ok()
        .filter(serde_json::Value::is_object)?;
    let reported_at = std::fs::metadata(path)
        .ok()?
        .modified()
        .ok()
        .and_then(|m| m.duration_since(std::time::UNIX_EPOCH).ok())
        .map(|d| d.as_secs_f64());
    Some(VehicleReport {
        reported_at,
        simulated: report["simulated"].as_bool(),
        source: report["source"].as_str().map(str::to_string),
        report,
    })
}

#[cfg(test)]
mod tests {
    use super::*;

    fn tmp(name: &str) -> PathBuf {
        let d = std::env::temp_dir().join(format!("rii-agent-sys-{name}-{}", std::process::id()));
        let _ = std::fs::remove_dir_all(&d);
        std::fs::create_dir_all(&d).unwrap();
        d
    }

    #[test]
    fn a_c_string_buffer_without_a_nul_is_read_only_as_far_as_it_goes() {
        // gethostname fills the buffer to the brim, with no terminator, for a name that is too long.
        let full = [b'h' as libc::c_char; 8];
        assert_eq!(cstr(&full).as_deref(), Some("hhhhhhhh"));
        let short = [
            b'a' as libc::c_char,
            b'b' as libc::c_char,
            0,
            b'z' as libc::c_char,
        ];
        assert_eq!(
            cstr(&short).as_deref(),
            Some("ab"),
            "it stops at the first NUL"
        );
        assert_eq!(cstr(&[0; 4]), None);
    }

    #[test]
    fn the_numbers_of_the_systems_tools_are_read_as_they_print_them() {
        let vm = "Mach Virtual Memory Statistics: (page size of 16384 bytes)\nPages free:                               1000.\nPages active:                            5.\nPages inactive:                           200.\nPages speculative:                         10.\n";
        assert_eq!(vm_stat(vm), Some(1210 * 16384));
        assert_eq!(
            meminfo("MemTotal:       16000000 kB\nMemFree:  1 kB\nMemAvailable:    8000000 kB\n"),
            (Some(16_000_000 * 1024), Some(8_000_000 * 1024))
        );
        let os = os_release(
            "NAME=\"Ubuntu\"\nVERSION_ID=\"22.04\"\nPRETTY_NAME=\"Ubuntu 22.04.4 LTS\"\n",
        );
        assert_eq!(
            (os["NAME"].as_str(), os["VERSION_ID"].as_str()),
            ("Ubuntu", "22.04")
        );
        let (model, phys) = cpuinfo("processor\t: 0\nmodel name\t: AMD EPYC 7B13\nphysical id\t: 0\ncore id\t: 0\nprocessor\t: 1\nmodel name\t: AMD EPYC 7B13\nphysical id\t: 0\ncore id\t: 0\nprocessor\t: 2\nphysical id\t: 0\ncore id\t: 1\n");
        assert_eq!((model.as_deref(), phys), (Some("AMD EPYC 7B13"), Some(2)));
        let g = nvidia_csv("NVIDIA GeForce RTX 4090, 550.54.14, 1024, 24564, 41, 3\nOrin (nvgpu), [N/A], [N/A], [N/A], [N/A], [N/A]\n", Some("12.4".into()));
        assert_eq!(
            (
                g[0].driver.as_deref(),
                g[0].cuda.as_deref(),
                g[0].vram_total_bytes,
                g[0].temperature_c
            ),
            (
                Some("550.54.14"),
                Some("12.4"),
                Some(24564 * 1048576),
                Some(41.0)
            )
        );
        assert_eq!(
            (
                g[1].driver.as_ref(),
                g[1].vram_used_bytes,
                g[1].temperature_c
            ),
            (None, None, None),
            "N/A stays unknown"
        );
        let a = apple_gpus(
            r#"{"SPDisplaysDataType":[{"_name":"kHW_AppleM3MaxItem","sppci_model":"Apple M3 Max","sppci_cores":"40","spdisplays_vendor":"sppci_vendor_Apple","spdisplays_mtlgpufamilysupport":"spdisplays_metal3"}]}"#,
        );
        assert_eq!(
            (
                a[0].name.as_str(),
                a[0].cores,
                a[0].api.as_deref(),
                a[0].unified_memory,
                a[0].driver.as_ref()
            ),
            ("Apple M3 Max", Some(40), Some("Metal 3"), true, None)
        );
    }

    #[test]
    fn a_tailnet_address_is_known_by_its_range() {
        for (a, yes) in [
            ("100.101.7.3", true),
            ("100.63.0.1", false),
            ("100.128.0.1", false),
            ("192.168.1.4", false),
            ("fd7a:115c:a1e0::1", true),
            ("fe80::1", false),
        ] {
            assert_eq!(tailnet_address(&a.parse().unwrap()), yes, "{a}");
        }
    }

    #[test]
    fn a_hard_linked_file_is_counted_once_and_a_missing_folder_is_unknown() {
        let d = tmp("bytes");
        std::fs::create_dir_all(d.join("a/b")).unwrap();
        std::fs::write(d.join("a/one"), vec![0u8; 1000]).unwrap();
        std::fs::write(d.join("a/b/two"), vec![0u8; 24]).unwrap();
        std::fs::hard_link(d.join("a/one"), d.join("a/b/one-again")).unwrap();
        std::os::unix::fs::symlink(d.join("a/one"), d.join("a/link")).unwrap();
        assert_eq!(dir_bytes(&d), Some(1024));
        assert_eq!(dir_bytes(&d.join("nothing")), None);
        let _ = std::fs::remove_dir_all(&d);
    }

    #[test]
    fn a_report_of_this_host_carries_what_it_can_read_and_null_for_the_rest() {
        let root = tmp("report");
        std::fs::create_dir_all(root.join("work")).unwrap();
        let cache = Cache::default();
        let inputs = || Inputs {
            name: "d1".into(),
            kind: "drone".into(),
            index: 1,
            root: root.clone(),
            pixi: "/nonexistent/pixi".into(),
            uptime_s: 3,
            releases: vec![],
            models: vec![],
            releases_kept: 0,
            cache: None,
            env_note: None,
            env_prefix: None,
            running: true,
            pid: Some(std::process::id() as i32),
            command: Some(vec!["sh".into(), "run.sh".into()]),
            started_at: Some(now() - 5.0),
            starts: 2,
            last_exit: Some("signal: 15 (SIGTERM)".into()),
            packages: true,
        };
        let r = report(&cache, inputs());
        assert_eq!(
            (r.proto, r.device.as_str(), r.agent.kind.as_str()),
            (SYSTEM_PROTO, "d1", "drone")
        );
        assert!(
            r.host.hostname.is_some() && r.host.kernel_release.is_some() && r.host.arch.is_some()
        );
        assert!(r.host.uptime_s.is_some_and(|u| u > 0));
        assert!(r.cpu.cores_logical.is_some_and(|n| n > 0) && r.cpu.load.is_some());
        assert!(r.memory.total_bytes.is_some_and(|m| m > 0) && r.memory.available_bytes.is_some());
        assert!(r.disk.as_ref().is_some_and(|d| d.total_bytes > 0));
        assert!(r.network.interfaces.iter().any(|i| i.loopback));
        // No pixi there: its version is unknown, not made up. No release: no packages.
        assert_eq!(
            (
                r.runtime.pixi_version.as_ref(),
                r.runtime.release.as_ref(),
                r.runtime.packages.as_ref()
            ),
            (None, None, None)
        );
        // The "payload" here is this test process: its RSS comes from ps.
        assert!(r.process.rss_bytes.is_some_and(|b| b > 0));
        assert_eq!(
            (r.process.starts, r.process.restarts, r.process.uptime_s),
            (2, 1, Some(5))
        );
        assert!(r.vehicle.is_none(), "no vehicle report, no vehicle block");
        std::fs::write(root.join("work/vehicle.json"), r#"{"simulated": true, "source": "twin", "autopilot": {"name": "none"}, "gps": {"fix": null}}"#).unwrap();
        let v = report(&cache, inputs()).vehicle.unwrap();
        assert_eq!(
            (
                v.simulated,
                v.source.as_deref(),
                v.report["gps"]["fix"].is_null()
            ),
            (Some(true), Some("twin"), true)
        );
        let _ = std::fs::remove_dir_all(&root);
    }

    #[test]
    fn a_command_that_writes_more_than_a_pipe_holds_is_still_read() {
        // 300 KB is more than the 64 KiB a pipe holds: it used to wait for a reader until the timeout.
        let t0 = Instant::now();
        let out = run("sh", &["-c", "yes x | head -c 300000"], 10).expect("the output arrives");
        assert_eq!(out.len(), 300_000);
        assert!(
            t0.elapsed() < Duration::from_secs(5),
            "and without waiting for the timeout"
        );
        assert_eq!(
            run("sh", &["-c", "echo hi; exit 3"], 5),
            None,
            "a failing command gives nothing"
        );
        assert_eq!(
            run("sh", &["-c", "sleep 5"], 0),
            None,
            "a command that is too slow gives nothing"
        );
        assert_eq!(
            first_line(run("sh", &["-c", "echo hi"], 5)).as_deref(),
            Some("hi")
        );
    }
}
