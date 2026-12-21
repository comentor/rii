//! What the fleet CLI and the device agent share.
//!
//! A release is a pixi project: `pixi.toml` + `pixi.lock` + an entrypoint. The schema is ours, one table
//! `[tool.rii]` (entrypoint, files, ports, waves, ...).

use anyhow::{bail, Context, Result};
use serde::{Deserialize, Serialize};
use sha2::{Digest, Sha256};
use std::collections::BTreeMap;
use std::path::{Path, PathBuf};

pub mod facts;
pub mod model;
pub mod params;
pub mod system;
pub mod trust;
pub use facts::{Fact, Facts, Requires};

pub const AGENT_VERSION: &str = env!("CARGO_PKG_VERSION");

// ───────────────────────── manifest ─────────────────────────

#[derive(Deserialize, Serialize, Clone, Debug, Default)]
pub struct Files {
    /// Files and folders (paths, no globs) that go into the release besides pixi.toml and pixi.lock.
    /// (Left out, it is empty: a `[tool.rii.files]` table with only `shared` is valid.)
    #[serde(default)]
    pub include: Vec<String>,
    /// Folders OUTSIDE the project that a symlink inside it may point into (e.g. `../perception-boat`
    /// for `app -> ../perception-boat/app`). Each must be a relative path that stays inside the project's
    /// parent folder (the payloads root). Everything else a symlink points to is refused.
    #[serde(default)]
    pub shared: Vec<String>,
}

#[derive(Deserialize, Serialize, Clone, Debug)]
pub struct Port {
    pub port: u16,
    pub protocol: Option<String>,
}

/// `install-timeout-seconds` of a release that does not set it.
pub const INSTALL_TIMEOUT_SECONDS: u64 = 900;

/// The release manifest: the `[tool.rii]` table of a pixi.toml. What the device needs (entrypoint,
/// environment, files, ports, stop timeout) and what the operator's side needs (waves, health
/// bounds, the pre-flight in the twin) live side by side in this one table.
#[derive(Deserialize, Serialize, Clone, Debug, Default)]
#[serde(deny_unknown_fields)]
pub struct Manifest {
    /// The pixi environment the payload runs in (default `default`).
    pub environment: Option<String>,
    /// The command to run, relative to the release folder; the first word is looked up in the
    /// environment. Required.
    #[serde(default)]
    pub entrypoint: Vec<String>,
    /// How long a payload gets between SIGTERM and SIGKILL.
    #[serde(rename = "stop-timeout-seconds")]
    pub stop_timeout_seconds: Option<u64>,
    /// `[tool.rii.files] include`: what goes into the release besides pixi.toml and pixi.lock.
    pub files: Option<Files>,
    /// `[tool.rii.ports]`: what `rii forward` opens on the operator's machine.
    pub ports: Option<BTreeMap<String, Port>>,
    /// Sizes of the waves, e.g. `[1, 3]`: one canary, then the other three.
    pub waves: Option<Vec<usize>>,
    /// How long to wait for the canary's health report after its update.
    #[serde(rename = "sortie-timeout-seconds")]
    pub sortie_timeout_seconds: Option<u64>,
    /// How long a device may take to make a release's environment ready. It bounds `pixi` on the device
    /// and is not counted in `sortie-timeout-seconds` (default [`INSTALL_TIMEOUT_SECONDS`]).
    #[serde(rename = "install-timeout-seconds")]
    pub install_timeout_seconds: Option<u64>,
    /// How long to wait for a drone to dock before giving up on it.
    #[serde(rename = "dock-timeout-seconds")]
    pub dock_timeout_seconds: Option<u64>,
    /// The fleet's policy file, relative to the project: `[health]` and `[preflight]` shared by
    /// every project (see [`read_project`]). The device never reads it.
    pub policy: Option<String>,
    /// The numbers this payload must report. One that is missing from a report is RED, not
    /// "skipped": a payload whose measuring run crashed must not pass for healthy. Every name here
    /// needs a bound (in the policy or in `health`). Numbers the payload does not own (a brain has
    /// no `golden_match`) stay out of this list and are skipped when absent.
    #[serde(default)]
    pub require: Vec<String>,
    /// A number of the health report → the bound it must hold.
    #[serde(default)]
    pub health: BTreeMap<String, Bound>,
    /// A number of the health report → how many times the reading of the old release it may be ([`Relative`]).
    #[serde(default)]
    pub relative: BTreeMap<String, Relative>,
    pub preflight: Option<Preflight>,
    /// `[tool.rii.requires]`: what a device must be for this release to run on it (docs/rii.md, the
    /// compatibility gate). The operator's side adds what it can derive; the device checks the result.
    pub requires: Option<Requires>,
}

#[derive(Deserialize, Serialize, Clone, Debug, Default, PartialEq)]
#[serde(deny_unknown_fields)]
pub struct Bound {
    pub min: Option<f64>,
    pub max: Option<f64>,
}

/// A bound relative to the fleet itself: the number this release reports may be at most `max_ratio` times the same
/// number as the drones still on the old release report it, in the same rollout, on the same machine. The operator's
/// side turns it into an absolute `max` for the rollout (and writes that to the drones), so a drone never needs to
/// know the baseline. `[relative]` in the policy (or `[tool.rii.relative]`, only when the policy does not set it).
#[derive(Deserialize, Serialize, Clone, Debug, PartialEq)]
#[serde(deny_unknown_fields)]
pub struct Relative {
    pub max_ratio: f64,
    /// A reading below this is not a baseline: the emulated detector reports its own run time (0.001 ms), which is
    /// not the timing of a network, and a ratio to it would fail every real release. Readings under it are ignored.
    #[serde(default)]
    pub min_baseline: Option<f64>,
}

#[derive(Deserialize, Serialize, Clone, Debug, Default)]
#[serde(deny_unknown_fields)]
pub struct Preflight {
    /// The logic this release carries, as the twin names it (v1, v2, v3).
    pub candidate: Option<String>,
    /// The logic the rest of the fleet flies during the canary wave.
    pub baseline: Option<String>,
    pub wind: Option<[f64; 2]>,
    pub gust: Option<f64>,
    /// How many seeds of the twin to fly; one red seed stops the rollout.
    pub seeds: Option<u32>,
    pub minutes: Option<f64>,
    /// The light a model rollout judges the model in: `day` or `evening` (default `day`). A code
    /// rollout and its pre-flight fly no boats, so they do not use it.
    pub light: Option<String>,
    /// On every seed, besides the canary layout: the whole fleet on the candidate under a steady
    /// wind from several compass points; every drone judged, the worst counts.
    pub stress: Option<Stress>,
    /// The first of the `seeds` seeds a rollout flies (default 1). The policy sets it to a range no bound was chosen
    /// on; `rii preflight --seeds` still flies any other range (the tuning seeds, 1-20).
    pub first_seed: Option<u32>,
    /// Besides the canary layout: the whole fleet on the candidate, in the pre-flight's wind, with lost and late mail.
    pub mail: Option<Mail>,
    /// Besides the canary layout: the whole fleet on the candidate, in the pre-flight's wind, one drone silenced.
    pub kill: Option<Kill>,
    /// Besides the canary layout: the whole fleet on the candidate, in the pre-flight's wind, with boats and a
    /// detector; the number judged is the share of the boats found.
    pub boats: Option<Boats>,
    /// The air of those three scenes (default: the pre-flight's `wind` and `gust`).
    pub weather: Option<Weather>,
}

/// A steady wind, m/s (east, north: where the air moves) and a gust.
#[derive(Deserialize, Serialize, Clone, Debug, PartialEq)]
#[serde(deny_unknown_fields)]
pub struct Weather {
    pub wind: [f64; 2],
    pub gust: f64,
}

/// Messages between the drones: the share lost and the delay range, seconds.
#[derive(Deserialize, Serialize, Clone, Debug, PartialEq)]
#[serde(deny_unknown_fields)]
pub struct Mail {
    pub loss: f64,
    pub delay: [f64; 2],
    /// Bounds that hold in this scene instead of the `[health]` ones of the same name, and numbers of the scene alone.
    #[serde(default)]
    pub bounds: BTreeMap<String, Bound>,
}

/// One drone silenced (its radio and flight stop) at a second of the run.
#[derive(Deserialize, Serialize, Clone, Debug, PartialEq)]
#[serde(deny_unknown_fields)]
pub struct Kill {
    pub drone: u8,
    pub at_s: f64,
    /// As in [`Mail`]. `retake_s` is the scene's own number: seconds from the silence to a new owner of the sector,
    /// or the whole rest of the run if nobody took it.
    #[serde(default)]
    pub bounds: BTreeMap<String, Bound>,
}

/// Boats that turn up during the run and a detector model (a path from the repository root) that finds them.
#[derive(Deserialize, Serialize, Clone, Debug, PartialEq)]
#[serde(deny_unknown_fields)]
pub struct Boats {
    pub count: u32,
    pub model: String,
    pub light: Option<String>,
    /// As in [`Mail`]. `boats_found` is the scene's own number: the share of the boats a drone found.
    #[serde(default)]
    pub bounds: BTreeMap<String, Bound>,
}

#[derive(Deserialize, Serialize, Clone, Debug, Default)]
#[serde(deny_unknown_fields)]
pub struct Stress {
    /// Wind speed, m/s (default 5).
    pub speed: Option<f64>,
    /// How many compass points, evenly spaced from north (default 8: every 45°).
    pub headings: Option<u32>,
    /// Gust strength, m/s (default 0: a steady wind).
    pub gust: Option<f64>,
}

impl Stress {
    pub fn gust(&self) -> f64 {
        self.gust.unwrap_or(0.0)
    }

    /// The stress winds: a label ("from NW 5 m/s") and the vector the air moves along, m/s
    /// (east, north) — as the twin takes `--wind`. The points start at north and go clockwise.
    pub fn winds(&self) -> Vec<(String, [f64; 2])> {
        let (speed, n) = (self.speed.unwrap_or(5.0), self.headings.unwrap_or(8).max(1));
        (0..n)
            .map(|k| {
                let from = 360.0 * k as f64 / n as f64;
                let r = from.to_radians();
                // Wind "from NW" moves the air toward the south-east.
                let v = [round4(-speed * r.sin()), round4(-speed * r.cos())];
                (format!("from {} {speed} m/s", compass(from)), v)
            })
            .collect()
    }
}

fn round4(v: f64) -> f64 {
    let r = (v * 1e4).round() / 1e4;
    if r == 0.0 {
        0.0
    } else {
        r
    }
}

/// N, NE, … for a multiple of 45°, NNE, … for 22.5°, else the degrees.
pub fn compass(deg: f64) -> String {
    const P: [&str; 16] = [
        "N", "NNE", "NE", "ENE", "E", "ESE", "SE", "SSE", "S", "SSW", "SW", "WSW", "W", "WNW",
        "NW", "NNW",
    ];
    let d = deg.rem_euclid(360.0);
    let k = d / 22.5;
    if (k - k.round()).abs() < 1e-9 {
        P[k.round() as usize % 16].to_string()
    } else {
        format!("{d:.0}°")
    }
}

#[derive(Deserialize, Default)]
struct PixiToml {
    tool: Option<Tool>,
}
#[derive(Deserialize, Default)]
struct Tool {
    rii: Option<Manifest>,
}

/// Reads `[tool.rii]` from `<dir>/pixi.toml`.
pub fn read_manifest(dir: &Path) -> Result<Manifest> {
    let path = dir.join("pixi.toml");
    let text = std::fs::read_to_string(&path)
        .with_context(|| format!("cannot read {}", path.display()))?;
    let doc: PixiToml = toml::from_str(&text).with_context(|| format!("{} cannot be read as a deployment manifest (TOML syntax, or a [tool.rii] field of the wrong type)", path.display()))?;
    let tool = doc.tool.unwrap_or_default();
    let m = tool
        .rii
        .with_context(|| format!("{} has no [tool.rii] table", path.display()))?;
    if m.entrypoint.is_empty() {
        bail!(
            "{}: [tool.rii] entrypoint is missing or empty",
            path.display()
        );
    }
    Ok(m)
}

/// The fleet's policy file: what counts as healthy, and the pre-flight weather, for every project.
#[derive(Deserialize, Default)]
#[serde(deny_unknown_fields)]
struct PolicyFile {
    #[serde(default)]
    health: BTreeMap<String, Bound>,
    #[serde(default)]
    relative: BTreeMap<String, Relative>,
    preflight: Option<Preflight>,
}

/// The manifest as the operator's side needs it: [`read_manifest`] with `[tool.rii] policy`
/// resolved. The policy's `[health]` and `[preflight]` fill the project's; a key set in both places
/// is an error, so every bound and every pre-flight setting has exactly one home.
pub fn read_project(dir: &Path) -> Result<Manifest> {
    let mut m = read_manifest(dir)?;
    let Some(rel) = m.policy.clone() else {
        return validate_required(m, dir);
    };
    let path = dir.join(&rel);
    let text = std::fs::read_to_string(&path).with_context(|| {
        format!(
            "{}: [tool.rii] policy = '{rel}', but {} cannot be read",
            dir.join("pixi.toml").display(),
            path.display()
        )
    })?;
    let p: PolicyFile = toml::from_str(&text)
        .with_context(|| format!("{} is not a valid policy file", path.display()))?;
    if !p.health.is_empty() {
        if !m.health.is_empty() {
            bail!(
                "health bounds are set both in {} [tool.rii.health] and in {}: keep one",
                dir.join("pixi.toml").display(),
                path.display()
            );
        }
        m.health = p.health;
    }
    if !p.relative.is_empty() {
        if !m.relative.is_empty() {
            bail!(
                "relative bounds are set both in {} [tool.rii.relative] and in {}: keep one",
                dir.join("pixi.toml").display(),
                path.display()
            );
        }
        m.relative = p.relative;
    }
    m.preflight = match (m.preflight.take(), p.preflight) {
        (Some(a), Some(b)) => Some(merge_preflight(a, b).map_err(|keys| {
            anyhow::anyhow!(
                "[preflight] {keys} set both in {} and in {}: keep one",
                dir.join("pixi.toml").display(),
                path.display()
            )
        })?),
        (a, b) => a.or(b),
    };
    validate_required(m, dir)
}

/// Every required number has a bound: a requirement nothing can hold a number against is a typo.
fn validate_required(m: Manifest, dir: &Path) -> Result<Manifest> {
    if let Some((n, r)) = m
        .relative
        .iter()
        .find(|(_, r)| !(r.max_ratio.is_finite() && r.max_ratio > 0.0))
    {
        bail!(
            "{}: relative bound '{n}' has max_ratio {}, which must be a number above 0",
            dir.join("pixi.toml").display(),
            r.max_ratio
        );
    }
    if let Some(n) = m.require.iter().find(|n| !m.health.contains_key(*n)) {
        bail!("{}: [tool.rii] require names '{n}', which has no bound in [health] (policy or project)", dir.join("pixi.toml").display());
    }
    if let Some(r) = &m.requires {
        r.validate()
            .with_context(|| dir.join("pixi.toml").display().to_string())?;
    }
    Ok(m)
}

/// Every field from whichever side has it; the names set on both sides as the error.
fn merge_preflight(a: Preflight, b: Preflight) -> std::result::Result<Preflight, String> {
    let mut twice: Vec<&str> = vec![];
    macro_rules! one {
        ($f:ident) => {{
            if a.$f.is_some() && b.$f.is_some() {
                twice.push(stringify!($f));
            }
            a.$f.or(b.$f)
        }};
    }
    let m = Preflight {
        candidate: one!(candidate),
        baseline: one!(baseline),
        wind: one!(wind),
        gust: one!(gust),
        seeds: one!(seeds),
        minutes: one!(minutes),
        light: one!(light),
        stress: one!(stress),
        first_seed: one!(first_seed),
        mail: one!(mail),
        kill: one!(kill),
        boats: one!(boats),
        weather: one!(weather),
    };
    if twice.is_empty() {
        Ok(m)
    } else {
        Err(twice.join(", "))
    }
}

// ───────────────────────── release archive ─────────────────────────

/// The folders a release's files may really live in: the project itself and its declared `shared`
/// folders (each inside the project's parent, so a manifest cannot reach `/etc` or `~/.ssh`).
fn allowed_roots(dir: &Path, shared: &[String]) -> Result<Vec<PathBuf>> {
    let project =
        std::fs::canonicalize(dir).with_context(|| format!("cannot resolve {}", dir.display()))?;
    let mut roots = vec![project.clone()];
    let parent = project
        .parent()
        .map(Path::to_path_buf)
        .unwrap_or_else(|| project.clone());
    for s in shared {
        let p = Path::new(s);
        if p.is_absolute() {
            bail!("[tool.rii.files] shared must be relative: '{s}'");
        }
        let real = std::fs::canonicalize(dir.join(p))
            .with_context(|| format!("[tool.rii.files] shared '{s}' does not exist"))?;
        if !real.starts_with(&parent) || real == parent {
            bail!(
                "[tool.rii.files] shared '{s}' must be a folder inside {} (the project's parent)",
                parent.display()
            );
        }
        roots.push(real);
    }
    Ok(roots)
}

fn walk(root: &Path, rel: &Path, out: &mut Vec<PathBuf>) -> Result<()> {
    let abs = root.join(rel);
    let meta = std::fs::metadata(&abs)
        .with_context(|| format!("listed in files.include but missing: {}", rel.display()))?;
    if meta.is_dir() {
        let mut names: Vec<_> = std::fs::read_dir(&abs)?
            .filter_map(|e| e.ok())
            .map(|e| e.file_name())
            .collect();
        names.sort();
        for n in names {
            walk(root, &rel.join(n), out)?;
        }
    } else {
        out.push(rel.to_path_buf());
    }
    Ok(())
}

/// Packs a project into a deterministic tar: `pixi.toml`, `pixi.lock` if present, and
/// `[tool.rii.files] include`. Returns the bytes and the release id (hash of the content).
pub fn pack(dir: &Path) -> Result<(Vec<u8>, String)> {
    let m = read_manifest(dir)?;
    let roots = allowed_roots(
        dir,
        m.files.as_ref().map(|f| f.shared.as_slice()).unwrap_or(&[]),
    )?;
    let mut files = vec![PathBuf::from("pixi.toml")];
    if dir.join("pixi.lock").exists() {
        files.push(PathBuf::from("pixi.lock"));
    }
    for inc in m.files.map(|f| f.include).unwrap_or_default() {
        let rel = PathBuf::from(&inc);
        if rel.is_absolute() || inc.split('/').any(|p| p == "..") {
            bail!("files.include must stay inside the project: '{inc}'");
        }
        walk(dir, &rel, &mut files)?;
    }
    files.sort();
    files.dedup();
    // A symlink must not carry a file in from somewhere the project did not name: the real path of
    // every file has to be inside the project or inside a declared `shared` folder.
    for rel in &files {
        let real = std::fs::canonicalize(dir.join(rel))
            .with_context(|| format!("cannot resolve {}", rel.display()))?;
        if !roots.iter().any(|r| real.starts_with(r)) {
            bail!("{} resolves to {}, outside the project; a symlink may only point into a folder declared in [tool.rii.files] shared", rel.display(), real.display());
        }
    }
    let mut tar = tar::Builder::new(Vec::new());
    for rel in &files {
        let abs = dir.join(rel);
        let data = std::fs::read(&abs)?;
        let mut h = tar::Header::new_gnu();
        h.set_size(data.len() as u64);
        h.set_mode(if is_executable(&abs) { 0o755 } else { 0o644 });
        h.set_mtime(0);
        h.set_uid(0);
        h.set_gid(0);
        h.set_cksum();
        tar.append_data(&mut h, rel, data.as_slice())?;
    }
    let bytes = tar.into_inner()?;
    let id = hash_id(&bytes);
    Ok((bytes, id))
}

#[cfg(unix)]
fn is_executable(p: &Path) -> bool {
    use std::os::unix::fs::PermissionsExt;
    std::fs::metadata(p)
        .map(|m| m.permissions().mode() & 0o111 != 0)
        .unwrap_or(false)
}
#[cfg(not(unix))]
fn is_executable(_: &Path) -> bool {
    false
}

/// The first 16 hex characters of the SHA-256 of the bytes: a name for display and for file names, never the identity of an
/// archive (two archives can share it). What is signed, pinned and checked is the whole hash, `sha256_hex`.
pub fn hash_id(bytes: &[u8]) -> String {
    sha256_hex(bytes)[..16].to_string()
}

/// The one place where a serialisation that cannot fail is unwrapped.
///
/// The values this workspace serialises are its own plain structs and maps with string keys, whose `Serialize`
/// impls are derived and return no error, and `serde_json` writes to memory: the only failures (a map with a
/// non-string key, a `Serialize` impl that errors, a write error) cannot happen for them. A value that could fail
/// (one from outside, or a new kind of key) must not go through [`to_json`]: use `serde_json` and handle the `Result`.
fn serialised(r: serde_json::Result<String>) -> String {
    r.expect("a plain struct of this workspace always serialises to JSON")
}

/// `value` as compact JSON; see [`serialised`] for why this cannot fail.
pub fn to_json<T: serde::Serialize + ?Sized>(value: &T) -> String {
    serialised(serde_json::to_string(value))
}

/// `value` as indented JSON, for the files a person may read; see [`serialised`].
pub fn to_json_pretty<T: serde::Serialize + ?Sized>(value: &T) -> String {
    serialised(serde_json::to_string_pretty(value))
}

/// The whole SHA-256 of the bytes, in hex.
pub fn sha256_hex(bytes: &[u8]) -> String {
    Sha256::digest(bytes)
        .iter()
        .map(|b| format!("{b:02x}"))
        .collect()
}

/// Unpacks a release archive into `dest`. The work is done in a folder of its own (`<dest>.<pid>-<n>.part`)
/// and renamed into place at the end, so two unpacks of the same release at once never touch each other's
/// files: the one that is second finds `dest` there and is done too.
pub fn unpack(bytes: &[u8], dest: &Path) -> Result<()> {
    static SERIAL: std::sync::atomic::AtomicU64 = std::sync::atomic::AtomicU64::new(0);
    let name = dest
        .file_name()
        .map(|n| n.to_string_lossy().into_owned())
        .unwrap_or_default();
    // A crash can leave a work folder behind; one that has not been touched for an hour is nobody's.
    if let Some(dir) = dest.parent() {
        for e in std::fs::read_dir(dir).into_iter().flatten().flatten() {
            let n = e.file_name().to_string_lossy().into_owned();
            let stale = e
                .metadata()
                .and_then(|m| m.modified())
                .ok()
                .and_then(|t| t.elapsed().ok())
                .is_some_and(|age| age > std::time::Duration::from_secs(3600));
            if n.ends_with(".part") && stale {
                let _ = std::fs::remove_dir_all(e.path());
            }
        }
    }
    let tmp = dest.with_file_name(format!(
        "{name}.{}-{}.part",
        std::process::id(),
        SERIAL.fetch_add(1, std::sync::atomic::Ordering::Relaxed)
    ));
    let _ = std::fs::remove_dir_all(&tmp);
    std::fs::create_dir_all(&tmp)?;
    if let Err(e) = unpack_checked(bytes, &tmp) {
        let _ = std::fs::remove_dir_all(&tmp);
        return Err(e);
    }
    if let Err(e) = std::fs::rename(&tmp, dest) {
        let _ = std::fs::remove_dir_all(&tmp);
        if !dest.exists() {
            return Err(e.into());
        }
    }
    Ok(())
}

/// Writes the entries of a release archive into `into`, one by one, after each of them has been looked at.
/// `pack` writes regular files only, each under a plain relative path; an archive that holds anything else
/// did not come from `pack`, and the device refuses all of it rather than write part of it.
fn unpack_checked(bytes: &[u8], into: &Path) -> Result<()> {
    // The folder is named by its real path: `unpack_in` compares every parent folder with it, and on macOS
    // the temporary folders sit behind a link (`/var` is `/private/var`).
    let into = into.canonicalize().unwrap_or_else(|_| into.to_path_buf());
    let mut archive = tar::Archive::new(bytes);
    let mut folders = Vec::new();
    for entry in archive
        .entries()
        .context("the release archive is not a readable tar")?
    {
        let mut entry = entry.context("the release archive is not a readable tar")?;
        check_entry(&mut entry)?;
        if entry.header().entry_type() == tar::EntryType::Directory {
            folders.push(entry); // as `tar` itself does: after the files, so that a folder's mode cannot hinder them
        } else {
            place(&mut entry, &into)?;
        }
    }
    folders.sort_by(|a, b| b.path_bytes().cmp(&a.path_bytes()));
    for mut folder in folders {
        place(&mut folder, &into)?;
    }
    Ok(())
}

fn place<R: std::io::Read>(entry: &mut tar::Entry<'_, R>, into: &Path) -> Result<()> {
    let name = entry
        .path()
        .map(|p| p.display().to_string())
        .unwrap_or_default();
    let written = entry
        .unpack_in(into)
        .with_context(|| format!("the release archive is not a readable tar (entry '{name}')"))?;
    if !written {
        bail!("the release archive is refused: the entry '{name}' could not be placed inside the release's folder");
    }
    Ok(())
}

/// The rules for one entry of a release archive: a name that stays inside the folder (no `..`, no root, no
/// drive), and a regular file or a folder. A link is refused whatever it points to: one that points outside
/// would let the next entry, or the payload, reach a file the release does not own, and a chain of links that
/// each look harmless cannot be judged one at a time.
fn check_entry<R: std::io::Read>(entry: &mut tar::Entry<'_, R>) -> Result<()> {
    let path = entry
        .path()
        .context("the release archive is not a readable tar (a name that cannot be read)")?
        .into_owned();
    let name = path.display().to_string();
    if path.components().any(|c| {
        !matches!(
            c,
            std::path::Component::Normal(_) | std::path::Component::CurDir
        )
    }) {
        bail!("the release archive is refused: the entry '{name}' is not a path inside the release's own folder (no '..', no absolute path)");
    }
    match entry.header().entry_type() {
        tar::EntryType::Regular | tar::EntryType::Continuous | tar::EntryType::Directory => Ok(()),
        tar::EntryType::Symlink | tar::EntryType::Link => {
            let to = entry.link_name().ok().flatten().map(|t| t.display().to_string()).unwrap_or_default();
            bail!("the release archive is refused: the entry '{name}' is a link to '{to}'; a release holds files and folders only")
        }
        other => bail!("the release archive is refused: the entry '{name}' is of kind {other:?}; a release holds files and folders only"),
    }
}

// ───────────────────────── device state ─────────────────────────

#[derive(Serialize, Deserialize, Clone, Copy, Debug, PartialEq, Eq)]
#[serde(rename_all = "lowercase")]
pub enum Kind {
    Drone,
    Hub,
}

impl std::str::FromStr for Kind {
    type Err = String;
    fn from_str(s: &str) -> Result<Self, String> {
        match s {
            "drone" => Ok(Kind::Drone),
            "hub" => Ok(Kind::Hub),
            _ => Err(format!("unknown kind '{s}' (use drone or hub)")),
        }
    }
}

impl std::fmt::Display for Kind {
    fn fmt(&self, f: &mut std::fmt::Formatter<'_>) -> std::fmt::Result {
        f.pad(match self {
            Kind::Drone => "drone",
            Kind::Hub => "hub",
        })
    }
}

/// What a hub holds for the drones to fetch (`<root>/cache/`): counted from the disk, not remembered.
#[derive(Serialize, Deserialize, Clone, Debug, Default, PartialEq)]
pub struct CacheInfo {
    pub releases: usize,
    pub models: usize,
    pub bytes: u64,
}

/// Where a device got the artifact it installed last, when it fetched it from a hub.
#[derive(Serialize, Deserialize, Clone, Debug, PartialEq)]
pub struct FetchInfo {
    /// The release id, or the model id.
    pub artifact: String,
    pub hub: String,
    pub bytes: u64,
    pub ms: u64,
    /// The hubs tried before this one, each with why it did not serve.
    #[serde(default)]
    pub skipped: Vec<String>,
}

#[derive(Serialize, Deserialize, Clone, Debug)]
pub struct DeviceState {
    pub name: String,
    pub kind: Kind,
    pub agent: String,
    /// The code release that is current on the device.
    pub release: Option<String>,
    pub previous_release: Option<String>,
    /// Every release unpacked on the disk, current or not (a hub keeps them as a cache).
    pub releases: Vec<String>,
    pub model: Option<String>,
    pub previous_model: Option<String>,
    pub running: bool,
    /// On the pad. The payload says so (`work/docked`). With no payload expected to run (never
    /// started, or stopped on purpose) the device counts as docked; a payload that was meant to run
    /// but crashed, or whose start failed, is NOT docked: unknown is never "landed".
    pub docked: bool,
    /// Set when the agent cannot trust its own state (a corrupt `history.json`, ...): the release
    /// fields above are then empty because they are unknown, not because nothing is installed.
    #[serde(default)]
    pub error: Option<String>,
    /// A hub only: what its cache holds (the bytes drones fetch from it).
    #[serde(default)]
    pub cache: Option<CacheInfo>,
    /// The artifact this device last fetched from a hub (the answer to an install command).
    #[serde(default)]
    pub last_fetch: Option<FetchInfo>,
    /// How the environment of the current release was prepared, e.g. "locked: installed in 2.1 s",
    /// "locked: ready (installed before)" or "skipped: no pixi.lock".
    pub env: Option<String>,
    /// The pixi environment the current release runs in (inside its own release folder).
    #[serde(default)]
    pub env_prefix: Option<String>,
    /// Library versions the running payload reported about itself (its latest health report
    /// under the current release); empty when it reports none.
    #[serde(default)]
    pub libs: BTreeMap<String, String>,
    pub uptime_s: u64,
}

/// The payload writes this to `health.json` in its work folder after every sortie.
#[derive(Serialize, Deserialize, Clone, Debug, Default, PartialEq)]
pub struct Health {
    pub release: Option<String>,
    pub model: Option<String>,
    pub sortie: u64,
    /// Unix time of the report.
    pub at: f64,
    /// True when a stand-in wrote the report from a run of the twin, not a real brain (the real brain writes false).
    #[serde(default)]
    pub stub: bool,
    /// min_landing_charge, return_cost_error, sector_age_p95, airborne_min, auction_conflicts,
    /// empty_battery_landings, model_latency_ms, false_alarms, golden_match, … `null` = the payload has no such number.
    pub numbers: BTreeMap<String, Option<f64>>,
    /// Versions of the libraries the payload imported, as it saw them (python, numpy, onnxruntime).
    #[serde(default)]
    pub versions: BTreeMap<String, String>,
    /// The environment the payload found itself in (Python's `sys.prefix`).
    #[serde(default)]
    pub env_prefix: Option<String>,
    /// What went wrong, in the payload's words, when it could not do its job.
    #[serde(default)]
    pub note: Option<String>,
    /// The generation of the parameter record the payload flew this sortie under (docs/params.md); None: no record was applied.
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub params_generation: Option<u64>,
}

impl Health {
    /// The payload's note for one line of a report: a long one keeps its head and its tail (where
    /// a library's error usually says what it wants). health.json keeps every word.
    pub fn note_brief(&self) -> Option<String> {
        let n = self
            .note
            .as_deref()?
            .split_whitespace()
            .collect::<Vec<_>>()
            .join(" ");
        let c: Vec<char> = n.chars().collect();
        if c.len() <= 260 {
            return Some(n);
        }
        Some(format!(
            "{} … {}",
            c[..70].iter().collect::<String>().trim_end(),
            c[c.len() - 170..].iter().collect::<String>().trim_start()
        ))
    }

    /// "onnxruntime 1.32.0 · numpy 2.5.5 · python 3.13.18", or None when it reports no versions.
    pub fn libs_line(libs: &BTreeMap<String, String>) -> Option<String> {
        if libs.is_empty() {
            return None;
        }
        // The libraries first, the interpreter last.
        let mut v: Vec<(&String, &String)> = libs
            .iter()
            .filter(|(k, _)| k.as_str() != "python")
            .collect();
        v.sort_by_key(|(k, _)| std::cmp::Reverse(k.as_str() == "onnxruntime"));
        let mut parts: Vec<String> = v.iter().map(|(k, x)| format!("{k} {x}")).collect();
        if let Some(p) = libs.get("python") {
            parts.push(format!("python {p}"));
        }
        Some(parts.join(" · "))
    }
}

/// In a desired record, `model: None` means "leave the model as it is". To ask a device to run with
/// NO model (the way back from a first model rollout) the record names this id instead.
pub const NO_MODEL: &str = "none";

pub use model::MODEL_DIR_SUFFIX;

/// The file that holds the manifest of model `id` (its detector rates, its threshold, its compatibility) on a device whose
/// agent keeps its state in `root`: the `model.toml` that the agent has published, with the model's files, as `models/<id>.d/`.
/// Whoever reads a model's rates (the brain's detector) asks here, so the layout is known in one place.
pub fn model_config_path(root: &Path, id: &str) -> PathBuf {
    root.join("models")
        .join(format!("{id}{MODEL_DIR_SUFFIX}"))
        .join("model.toml")
}

/// The numbers the twin gives a brain (a real brain reports the same names from its own sortie). A perception payload reports its own:
/// golden_match, golden_max_err, model_latency_ms.
pub const HEALTH_NUMBERS: [&str; 8] = [
    "min_landing_charge",
    "return_cost_error",
    "sector_age_p95",
    "airborne_min",
    "auction_conflicts",
    "model_latency_ms",
    "false_alarms",
    "empty_battery_landings",
];

#[derive(Serialize, Deserialize, Clone, Copy, Debug, PartialEq, Eq)]
#[serde(rename_all = "lowercase")]
pub enum Verdict {
    Green,
    Red,
    /// The bound exists but the report carries no such number.
    Skipped,
}

#[derive(Serialize, Deserialize, Clone, Debug)]
pub struct Check {
    pub name: String,
    pub value: Option<f64>,
    pub min: Option<f64>,
    pub max: Option<f64>,
    pub verdict: Verdict,
    /// The payload must report this number: a missing one is red, not skipped.
    #[serde(default)]
    pub required: bool,
}

impl Check {
    /// The bound alone: `≥ 0.18`, `≤ 0.03`, `0.1..0.2`.
    pub fn bound(&self) -> String {
        match (self.min, self.max) {
            (Some(a), Some(b)) => format!("{a}..{b}"),
            (Some(a), None) => format!("≥ {a}"),
            (None, Some(b)) => format!("≤ {b}"),
            (None, None) => "—".into(),
        }
    }

    fn must(&self) -> String {
        if self.min.is_none() && self.max.is_none() {
            "no bound".into()
        } else {
            format!("must be {}", self.bound())
        }
    }

    /// One sentence for a report: the check, its number, its bound.
    pub fn short(&self) -> String {
        format!(
            "{} = {}, {}{}",
            self.name,
            self.value
                .map(|v| v.to_string())
                .unwrap_or_else(|| "no number".into()),
            self.must(),
            if self.required && self.value.is_none() {
                " (required, not reported)"
            } else {
                ""
            }
        )
    }

    pub fn line(&self) -> String {
        let bound = self.must();
        let v = self
            .value
            .map(|v| format!("{v}"))
            .unwrap_or_else(|| "no number".into());
        let mark = match self.verdict {
            Verdict::Green => "green  ",
            Verdict::Red => "RED    ",
            Verdict::Skipped => "skipped",
        };
        format!("{mark} {:<20} {v:<10} {bound}", self.name)
    }
}

/// Holds every number of the report against its bound. A number that is absent is `Skipped`.
pub fn check_health(
    numbers: &BTreeMap<String, Option<f64>>,
    bounds: &BTreeMap<String, Bound>,
) -> Vec<Check> {
    check_required(numbers, bounds, &[])
}

/// Like [`check_health`], but a number named in `required` that is absent is `Red`.
pub fn check_required(
    numbers: &BTreeMap<String, Option<f64>>,
    bounds: &BTreeMap<String, Bound>,
    required: &[String],
) -> Vec<Check> {
    bounds
        .iter()
        .map(|(name, b)| {
            let value = numbers.get(name).copied().flatten();
            let req = required.iter().any(|r| r == name);
            let verdict = match value {
                None if req => Verdict::Red,
                None => Verdict::Skipped,
                Some(v) if b.min.is_some_and(|m| v < m) || b.max.is_some_and(|m| v > m) => {
                    Verdict::Red
                }
                Some(_) => Verdict::Green,
            };
            Check {
                name: name.clone(),
                value,
                min: b.min,
                max: b.max,
                verdict,
                required: req,
            }
        })
        .collect()
}

/// A health report held to the bounds: every check, and the reason it is red (None = healthy).
pub struct Evaluation {
    pub checks: Vec<Check>,
    pub red: Option<String>,
}

/// The verdict on a report. Red when a number is out of its bound, when a required number is
/// missing, and when the report carries no number at all (the payload's measuring run most likely
/// crashed; "nothing reported" is never "nothing wrong").
pub fn evaluate(
    numbers: &BTreeMap<String, Option<f64>>,
    bounds: &BTreeMap<String, Bound>,
    required: &[String],
) -> Evaluation {
    let checks = check_required(numbers, bounds, required);
    let mut reasons: Vec<String> = vec![];
    if numbers.values().all(|v| v.is_none()) {
        reasons.push(
            "the report carries no numbers at all (the payload's measuring run probably failed)"
                .into(),
        );
    }
    reasons.extend(reds(&checks));
    Evaluation {
        checks,
        red: (!reasons.is_empty()).then(|| reasons.join("; ")),
    }
}

/// Every red check in one line ("a = 1, must be ≤ 0; b = …"), or None when nothing is red.
pub fn reds(checks: &[Check]) -> Option<String> {
    let r: Vec<String> = checks
        .iter()
        .filter(|c| c.verdict == Verdict::Red)
        .map(|c| c.short())
        .collect();
    (!r.is_empty()).then(|| r.join("; "))
}

/// The health numbers that describe the whole fleet, not one drone.
pub const FLEET_WIDE: [&str; 3] = ["sector_age_p95", "airborne_min", "auction_conflicts"];

/// The health numbers of one drone (1-based) out of the twin's `summary.json`.
/// `return_cost_error` is the worst way home of this drone (fact − forecast, fraction of the
/// battery); `false_alarms` is per sortie and only there when the twin ran with a detector model;
/// `empty_battery_landings` is 1 when this drone's battery ran out in the air (the drone is lost, and a lost
/// drone makes no landing, so `min_landing_charge` alone does not see it), else 0.
/// `model_latency_ms` stays empty: the twin cannot time a model.
pub fn twin_numbers(summary: &serde_json::Value, drone: usize) -> BTreeMap<String, Option<f64>> {
    let mut n: BTreeMap<String, Option<f64>> = HEALTH_NUMBERS
        .iter()
        .map(|k| (k.to_string(), None))
        .collect();
    let d = &summary["drones"][drone.saturating_sub(1)];
    n.insert(
        "min_landing_charge".into(),
        d["min_landing_battery"].as_f64(),
    );
    n.insert(
        "return_cost_error".into(),
        d["return_cost_error"]["max"].as_f64(),
    );
    n.insert(
        "false_alarms".into(),
        d["detector"]["false_alarms_per_sortie"].as_f64(),
    );
    n.insert(
        "sector_age_p95".into(),
        summary["freshness_after_warmup"]["worst_sector_p95_age_s"].as_f64(),
    );
    n.insert(
        "airborne_min".into(),
        summary["min_airborne_after_first_minute"].as_f64(),
    );
    n.insert(
        "auction_conflicts".into(),
        summary["sector_double_owner_s"].as_f64(),
    );
    n.insert(
        "empty_battery_landings".into(),
        d["empty_battery"]
            .as_bool()
            .map(|b| if b { 1.0 } else { 0.0 }),
    );
    n
}

// ───────────────────────── events (docs/telemetry.md) ─────────────────────────

/// The version of the telemetry and event contract (docs/telemetry.md).
pub const CONTRACT_PROTO: u16 = 1;

/// One event of the fleet contract (`rii/event/<device>`, docs/telemetry.md): what changed on a
/// device, one English sentence for a person and `data` for a program. The agent serves its own at
/// `GET /events`; the mission-control UI shows them in its logs.
#[derive(Serialize, Deserialize, Clone, Debug, PartialEq)]
pub struct FleetEvent {
    pub proto: u16,
    pub device: String,
    /// Unix time.
    pub t: f64,
    /// `debug` · `info` · `warn` · `error`
    pub level: String,
    /// `release.*` `env.*` `health.*` `rollback.*` (agents), `rollout.*` (device `fleet`), …
    pub kind: String,
    pub text: String,
    #[serde(default = "empty_object")]
    pub data: serde_json::Value,
}

fn empty_object() -> serde_json::Value {
    serde_json::Value::Object(Default::default())
}

impl FleetEvent {
    pub fn new(
        device: &str,
        t: f64,
        level: &str,
        kind: &str,
        text: impl Into<String>,
        data: serde_json::Value,
    ) -> FleetEvent {
        let data = if data.is_null() { empty_object() } else { data };
        FleetEvent {
            proto: CONTRACT_PROTO,
            device: device.into(),
            t,
            level: level.into(),
            kind: kind.into(),
            text: text.into(),
            data,
        }
    }
}

// ───────────────────────── desired state and reports (pull) ─────────────────────────

/// The version of the desired-state and report records the hubs hold. An addition (a field with a default) keeps it:
/// an old reader skips what it does not know. A change that is not an addition raises it, and a reader refuses a
/// record of a higher version instead of acting on the part of it that it happens to understand. A record with
/// no `proto` was written before the field existed and is version 1.
pub const RECORD_PROTO: u16 = 1;

/// `Err(why)` when a record is of a version this build does not read.
pub fn check_record_proto(what: &str, proto: u64) -> Result<(), String> {
    if proto > u64::from(RECORD_PROTO) {
        return Err(format!("the {what} is of protocol version {proto}; this build reads up to version {RECORD_PROTO}, so it is not read (upgrade rii and its agents together)"));
    }
    Ok(())
}

/// What the operator wants a drone to run: one record per drone, held by the hubs. Written by the CLI,
/// read by the drone's agent, which makes it so when it is docked (`rii-agent`, `reconcile`).
///
/// Records are ordered by [`Desired::wins_over`]: a higher `generation` wins; on a tie the later
/// `set_at`, then the text of the record, so that every hub and every drone picks the same one whatever
/// the order in which the copies reached it. `None` for `release` or `model` means "no opinion": the
/// device keeps what it has.
#[derive(Serialize, Deserialize, Clone, Debug, PartialEq, Default)]
pub struct Desired {
    /// [`RECORD_PROTO`] of the writer; 0 = written before the field existed (read as 1).
    #[serde(default)]
    pub proto: u16,
    pub device: String,
    /// The fleet this record is for (`fleet` in `fleet.toml`): a record signed for another fleet is not acted on.
    #[serde(default)]
    pub fleet: String,
    pub release: Option<String>,
    pub model: Option<String>,
    /// The whole SHA-256 of the release archive (the `release` id is its first 16 characters, for display). The drone
    /// compares it with the hash of what it fetched before it unpacks anything.
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub release_sha256: Option<String>,
    /// The whole SHA-256 of the model file (the id of a model starts with the first 16 characters of it).
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub model_sha256: Option<String>,
    /// Unix time after which a drone does not act on this record (a signed record without one is refused).
    #[serde(default)]
    pub expires_at: f64,
    /// Monotonic per device: the CLI writes 1 + the highest it can read from any hub.
    pub generation: u64,
    /// The rollout (its number in `rollouts/`) that wrote this record; 0 = by hand.
    #[serde(default)]
    pub rollout: u32,
    /// The wave of that rollout (1 = the canary's).
    #[serde(default)]
    pub wave: u32,
    pub set_at: f64,
    /// What the payload flies (wind, gust, light, seed; `peers` only for the twin); the agent puts it into `work/scenario.json` first.
    #[serde(default)]
    pub scenario: Option<Scenario>,
    /// The health numbers that must hold after the switch; red → the agent goes back on its own.
    #[serde(default)]
    pub gate: Option<Gate>,
    /// What the device must be to take this release (the compatibility gate). The agent refuses with
    /// state `held` when its own facts do not satisfy it, whatever the CLI checked.
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub requires: Option<Requires>,
    /// Why this record was written, for a person ("rollback: …").
    #[serde(default)]
    pub note: String,
}

impl Desired {
    /// Refuses a record of a later protocol version.
    pub fn check_proto(&self) -> Result<(), String> {
        check_record_proto("desired record", self.proto.into())
    }
    fn order_key(&self) -> (u64, u64, String) {
        (
            self.generation,
            (self.set_at * 1000.0) as u64,
            serde_json::to_string(self).unwrap_or_default(),
        )
    }
    /// A total order: of two copies of a device's record the winner is the same everywhere.
    pub fn wins_over(&self, other: &Desired) -> bool {
        self.order_key() > other.order_key()
    }
    /// The winner of a set of copies.
    pub fn newest(copies: impl IntoIterator<Item = Desired>) -> Option<Desired> {
        copies
            .into_iter()
            .reduce(|a, b| if b.wins_over(&a) { b } else { a })
    }
    /// Whether `back`, an answer of a hub, is THIS record (the same device, generation and write time) in another
    /// shape, and the fields in which it differs. A hub or an agent of an older build reads a record into the
    /// fields it knows and writes those: what a newer rii added is gone when the record comes back. `None`: it is
    /// another record (a newer generation, another writer), or the same one.
    pub fn came_back_changed(&self, back: &Desired) -> Option<Vec<String>> {
        if self.device != back.device
            || self.generation != back.generation
            || self.set_at != back.set_at
        {
            return None;
        }
        let (a, b) = (
            serde_json::to_value(self).ok()?,
            serde_json::to_value(back).ok()?,
        );
        let (a, b) = (a.as_object()?, b.as_object()?);
        let names: std::collections::BTreeSet<&String> = a.keys().chain(b.keys()).collect();
        let changed: Vec<String> = names
            .into_iter()
            .filter(|k| a.get(*k) != b.get(*k))
            .cloned()
            .collect();
        (!changed.is_empty()).then_some(changed)
    }
}

/// The part of the manifest an agent needs to judge its own health after a switch: the bounds and the
/// numbers that must be reported (the same ones the operator's gate uses).
#[derive(Serialize, Deserialize, Clone, Debug, PartialEq, Default)]
pub struct Gate {
    #[serde(default)]
    pub bounds: BTreeMap<String, Bound>,
    #[serde(default)]
    pub require: Vec<String>,
    /// How long, in seconds after a switch, the device waits for the first health report of the new payload
    /// before it goes back by itself. The CLI sends twice the sortie timeout. `None`: the device's own limit.
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub settle_seconds: Option<u64>,
}

/// What a drone tells its hubs: where it is against the desired state, and its latest health. The hub
/// keeps the newest by `at`.
#[derive(Serialize, Deserialize, Clone, Debug, PartialEq, Default)]
pub struct Report {
    /// [`RECORD_PROTO`] of the writer; 0 = written before the field existed (read as 1).
    #[serde(default)]
    pub proto: u16,
    pub device: String,
    /// Unix time on the drone when the report was made: "last seen".
    pub at: f64,
    /// The generation of the desired state the drone has acted on (0 = none yet).
    pub generation: u64,
    /// The generation of the highest desired state it has seen, handled or not.
    #[serde(default)]
    pub seen_generation: u64,
    /// What it actually runs.
    pub release: Option<String>,
    pub model: Option<String>,
    /// The whole SHA-256 of the archive the running release was made from (the id is its first 16 characters), as the
    /// device wrote it down when it took the release; `None` for a release taken before it was written down.
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub release_sha256: Option<String>,
    /// The same for the current model file.
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub model_sha256: Option<String>,
    /// `idle` (nothing desired) · `pending` (a newer desired state, not yet made so) · `fetch-failed` ·
    /// `settling` (switched, waiting for its first report under the new release) · `converged` ·
    /// `refused` (the new environment was refused) · `held` (the device does not satisfy the release's requirements; nothing was fetched) · `self-rollback` (it went back on its own) ·
    /// `broken` (the agent's own state is corrupt, see `DeviceState.error`: it changes nothing until that is fixed).
    pub state: String,
    #[serde(default)]
    pub reason: Option<String>,
    pub docked: bool,
    pub running: bool,
    #[serde(default)]
    pub health: Option<Health>,
    /// Where it fetched the artifact it installed for this generation.
    #[serde(default)]
    pub fetched: Option<FetchInfo>,
    /// What the device is (platform, virtual packages, operator labels); `None` from an agent that
    /// does not report it.
    #[serde(default)]
    pub facts: Option<Facts>,
}

impl Report {
    /// Refuses a report of a later protocol version.
    pub fn check_proto(&self) -> Result<(), String> {
        check_record_proto("report", self.proto.into())
    }
}

/// What a payload flies: the weather and the light (the real brain reads them at every take-off) and the logic of the other drones (`peers`, for the twin only).
#[derive(Serialize, Deserialize, Clone, Debug, Default, PartialEq)]
pub struct Scenario {
    pub wind: [f64; 2],
    pub gust: f64,
    pub seed: u64,
    pub minutes: f64,
    /// Logic of the other drones; empty = the same as this drone's.
    pub peers: String,
    /// The light the boat detector looks in: `day` or `evening`. Empty: no boats and no detector in
    /// the twin — what a code rollout sends, so its canary flies the world its pre-flight flew.
    #[serde(default)]
    pub light: String,
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn to_json_writes_what_serde_json_writes() {
        let v = serde_json::json!({"a": [1, 2], "b": "x"});
        assert_eq!(to_json(&v), serde_json::to_string(&v).unwrap());
        assert_eq!(
            to_json_pretty(&v),
            serde_json::to_string_pretty(&v).unwrap()
        );
        assert_eq!(to_json(&["r1"]), "[\"r1\"]");
    }

    #[test]
    fn a_record_that_comes_back_in_another_shape_is_told_from_one_somebody_else_wrote() {
        let written = Desired {
            proto: 1,
            device: "d1".into(),
            release: Some("r1".into()),
            generation: 4,
            set_at: 10.5,
            requires: Some(Requires {
                platform: vec!["linux-64".into()],
                ..Default::default()
            }),
            note: "n".into(),
            ..Default::default()
        };
        // The same record without the field a hub of an older build does not know.
        let stripped = Desired {
            requires: None,
            ..written.clone()
        };
        assert_eq!(
            written.came_back_changed(&stripped),
            Some(vec!["requires".to_string()])
        );
        // Without the protocol number as well (a hub from before the field).
        let older = Desired {
            proto: 0,
            requires: None,
            ..written.clone()
        };
        assert_eq!(
            written.came_back_changed(&older),
            Some(vec!["proto".to_string(), "requires".to_string()])
        );
        // The same record is not a changed one, and neither is a record of another generation or write time.
        assert_eq!(written.came_back_changed(&written.clone()), None);
        assert_eq!(
            written.came_back_changed(&Desired {
                generation: 5,
                ..written.clone()
            }),
            None
        );
        assert_eq!(
            written.came_back_changed(&Desired {
                set_at: 11.0,
                release: Some("r2".into()),
                ..written.clone()
            }),
            None
        );
    }

    #[test]
    fn bounds_give_green_red_and_skipped() {
        let mut n = BTreeMap::new();
        n.insert("min_landing_charge".to_string(), Some(0.17));
        n.insert("airborne_min".to_string(), Some(2.0));
        n.insert("return_cost_error".to_string(), None);
        let mut b = BTreeMap::new();
        b.insert(
            "min_landing_charge".to_string(),
            Bound {
                min: Some(0.18),
                max: None,
            },
        );
        b.insert(
            "airborne_min".to_string(),
            Bound {
                min: Some(2.0),
                max: None,
            },
        );
        b.insert(
            "return_cost_error".to_string(),
            Bound {
                min: None,
                max: Some(0.1),
            },
        );
        n.insert("auction_conflicts".to_string(), Some(3.0));
        b.insert(
            "auction_conflicts".to_string(),
            Bound {
                min: None,
                max: Some(0.0),
            },
        );
        let c = check_health(&n, &b);
        let why = reds(&c).unwrap();
        assert!(
            why.contains("min_landing_charge = 0.17")
                && why.contains("auction_conflicts = 3")
                && why.contains("; "),
            "every red check is named: {why}"
        );
        assert_eq!(reds(&c[..0]), None);
        assert_eq!(
            c.iter().find(|c| c.name == "airborne_min").unwrap().verdict,
            Verdict::Green
        );
        assert_eq!(
            c.iter()
                .find(|c| c.name == "return_cost_error")
                .unwrap()
                .verdict,
            Verdict::Skipped
        );
    }

    #[test]
    fn an_empty_report_and_a_missing_required_number_are_red() {
        let b: BTreeMap<String, Bound> = [
            (
                "a".to_string(),
                Bound {
                    min: Some(1.0),
                    max: None,
                },
            ),
            (
                "b".to_string(),
                Bound {
                    min: None,
                    max: Some(2.0),
                },
            ),
        ]
        .into();
        let req = vec!["a".to_string()];
        // Nothing reported at all: red, with the reason said, whatever is required.
        let none: BTreeMap<String, Option<f64>> =
            [("a".to_string(), None), ("b".to_string(), None)].into();
        let e = evaluate(&none, &b, &[]);
        assert!(
            e.red.as_deref().unwrap().contains("no numbers at all"),
            "{:?}",
            e.red
        );
        assert!(
            evaluate(&BTreeMap::new(), &b, &[]).red.is_some(),
            "an empty map is the same"
        );
        // A required number missing is red; an optional one missing is skipped.
        let partial: BTreeMap<String, Option<f64>> =
            [("a".to_string(), None), ("b".to_string(), Some(1.0))].into();
        let e = evaluate(&partial, &b, &req);
        assert!(
            e.red.as_deref().unwrap().contains("a = no number")
                && e.red.as_deref().unwrap().contains("required"),
            "{:?}",
            e.red
        );
        assert!(
            evaluate(&partial, &b, &[]).red.is_none(),
            "not required: skipped"
        );
        assert_eq!(
            evaluate(&partial, &b, &[]).checks[0].verdict,
            Verdict::Skipped
        );
        // A complete, in-bounds report is green.
        let ok: BTreeMap<String, Option<f64>> =
            [("a".to_string(), Some(1.5)), ("b".to_string(), Some(1.0))].into();
        assert!(evaluate(&ok, &b, &req).red.is_none());
    }

    #[test]
    fn a_required_number_needs_a_bound() {
        let d = tmp("require");
        std::fs::write(
            d.join("proj/pixi.toml"),
            "[tool.rii]\nentrypoint = [\"x\"]\nrequire = [\"nope\"]\n",
        )
        .unwrap();
        let e = read_project(&d.join("proj")).err().unwrap().to_string();
        assert!(e.contains("nope") && e.contains("no bound"), "{e}");
        let _ = std::fs::remove_dir_all(&d);
    }

    #[test]
    fn the_twin_summary_gives_the_drone_its_numbers() {
        let s = serde_json::json!({
            "drones": [
                { "min_landing_battery": 0.30, "return_cost_error": { "returns": 2, "median": -0.01, "max": 0.004 }, "detector": null },
                { "min_landing_battery": 0.17, "return_cost_error": { "returns": 1, "median": 0.03, "max": 0.032 },
                  "detector": { "false_alarms_per_sortie": 3.5 } }
            ],
            "freshness_after_warmup": { "worst_sector_p95_age_s": 900.0 },
            "min_airborne_after_first_minute": 2.0,
            "sector_double_owner_s": 0.0
        });
        let d2 = twin_numbers(&s, 2);
        assert_eq!(d2["min_landing_charge"], Some(0.17));
        assert_eq!(
            d2["return_cost_error"],
            Some(0.032),
            "the worst return of the sortie is held against the bound"
        );
        assert_eq!(d2["false_alarms"], Some(3.5));
        assert_eq!(d2["sector_age_p95"], Some(900.0));
        assert_eq!(d2["model_latency_ms"], None, "nothing reports it");
        let d1 = twin_numbers(&s, 1);
        assert_eq!(
            d1["false_alarms"], None,
            "no detector flew: skipped, not zero"
        );
        assert_eq!(d1["return_cost_error"], Some(0.004));
    }

    #[test]
    fn a_drone_whose_battery_ran_out_is_red_even_when_every_landing_it_made_was_fine() {
        // The twin records a landing only when there is one: a drone that landed well and later flew its battery
        // empty has a good `min_landing_battery`, and is lost.
        let s = serde_json::json!({
            "drones": [
                { "min_landing_battery": 0.30, "empty_battery": false, "detector": null },
                { "min_landing_battery": 0.31, "empty_battery": true, "detector": null }
            ],
            "empty_battery_landings": 1
        });
        let bounds: BTreeMap<String, Bound> = [
            (
                "min_landing_charge".to_string(),
                Bound {
                    min: Some(0.18),
                    max: None,
                },
            ),
            (
                "empty_battery_landings".to_string(),
                Bound {
                    min: None,
                    max: Some(0.0),
                },
            ),
        ]
        .into();
        let require = vec!["empty_battery_landings".to_string()];
        let ok = twin_numbers(&s, 1);
        assert_eq!(ok["empty_battery_landings"], Some(0.0));
        assert!(reds(&check_required(&ok, &bounds, &require)).is_none());
        let lost = twin_numbers(&s, 2);
        assert_eq!(
            lost["empty_battery_landings"],
            Some(1.0),
            "the number is the drone's own"
        );
        let why = reds(&check_required(&lost, &bounds, &require))
            .expect("a drone that ran out of battery is not green");
        assert!(why.contains("empty_battery_landings"), "{why}");
        assert_eq!(
            lost["min_landing_charge"],
            Some(0.31),
            "and its landings alone would have passed"
        );
        assert!(HEALTH_NUMBERS.contains(&"empty_battery_landings"));
    }

    fn tmp(name: &str) -> PathBuf {
        let d = std::env::temp_dir().join(format!("rii-proto-{name}-{}", std::process::id()));
        let _ = std::fs::remove_dir_all(&d);
        std::fs::create_dir_all(d.join("proj")).unwrap();
        d
    }

    const POLICY: &str = "[health]\nmin_landing_charge = { min = 0.18 }\n[preflight]\nwind = [-4.0, -3.0]\nseeds = 3\n[preflight.stress]\nspeed = 5.0\nheadings = 8\ngust = 0.5\n";

    #[test]
    fn the_policy_file_is_the_one_home_of_the_bounds() {
        let d = tmp("policy");
        std::fs::write(d.join("policy.toml"), POLICY).unwrap();
        let head = "[tool.rii]\nentrypoint = [\"x\"]\npolicy = \"../policy.toml\"\n";
        std::fs::write(
            d.join("proj/pixi.toml"),
            format!("{head}[tool.rii.preflight]\ncandidate = \"v3\"\nbaseline = \"v2\"\n"),
        )
        .unwrap();
        let m = read_project(&d.join("proj")).unwrap();
        assert_eq!(m.health["min_landing_charge"].min, Some(0.18));
        let pf = m.preflight.unwrap();
        assert_eq!(
            (
                pf.candidate.as_deref(),
                pf.baseline.as_deref(),
                pf.seeds,
                pf.wind
            ),
            (Some("v3"), Some("v2"), Some(3), Some([-4.0, -3.0]))
        );
        assert_eq!(pf.stress.unwrap().winds().len(), 8);
        // The device's view does not touch the policy file at all.
        assert!(read_manifest(&d.join("proj")).unwrap().health.is_empty());

        // A bound in both places is refused, and so is a pre-flight key in both places.
        std::fs::write(
            d.join("proj/pixi.toml"),
            format!("{head}[tool.rii.health]\nfalse_alarms = {{ max = 2 }}\n"),
        )
        .unwrap();
        let e = read_project(&d.join("proj")).err().unwrap().to_string();
        assert!(e.contains("both") && e.contains("keep one"), "{e}");
        std::fs::write(
            d.join("proj/pixi.toml"),
            format!("{head}[tool.rii.preflight]\ncandidate = \"v3\"\nseeds = 5\n"),
        )
        .unwrap();
        let e = read_project(&d.join("proj")).err().unwrap().to_string();
        assert!(e.contains("seeds") && e.contains("keep one"), "{e}");
        // A missing policy file is an error, not an empty policy.
        std::fs::remove_file(d.join("policy.toml")).unwrap();
        std::fs::write(d.join("proj/pixi.toml"), head).unwrap();
        assert!(read_project(&d.join("proj")).is_err());
        let _ = std::fs::remove_dir_all(&d);
    }

    #[test]
    fn a_missing_table_and_an_empty_entrypoint_are_errors() {
        let d = tmp("retired");
        std::fs::write(
            d.join("proj/pixi.toml"),
            "[tool.other]\nentrypoint = [\"x\"]\n",
        )
        .unwrap();
        let e = read_manifest(&d.join("proj")).err().unwrap().to_string();
        assert!(e.contains("no [tool.rii] table"), "{e}");
        std::fs::write(d.join("proj/pixi.toml"), "[tool.rii]\nwaves = [1]\n").unwrap();
        assert!(read_manifest(&d.join("proj"))
            .unwrap_err()
            .to_string()
            .contains("entrypoint"));
        // A typo in a key is an error, not a silently ignored setting.
        std::fs::write(
            d.join("proj/pixi.toml"),
            "[tool.rii]\nentrypoint = [\"x\"]\nwavez = [1]\n",
        )
        .unwrap();
        assert!(read_manifest(&d.join("proj")).is_err());
        let _ = std::fs::remove_dir_all(&d);
    }

    #[test]
    fn the_stress_winds_go_round_the_compass() {
        let w = Stress {
            speed: Some(5.0),
            headings: Some(8),
            gust: None,
        }
        .winds();
        let labels: Vec<&str> = w.iter().map(|(l, _)| l.as_str()).collect();
        assert_eq!(labels[0], "from N 5 m/s");
        assert_eq!(labels[7], "from NW 5 m/s");
        assert_eq!(
            w[0].1,
            [0.0, -5.0],
            "a wind from the north moves the air south"
        );
        // From NW: the air moves to the south-east, the way home from both hubs' farthest sector.
        assert!(w[7].1[0] > 3.5 && w[7].1[1] < -3.5, "{:?}", w[7].1);
        for (_, v) in &w {
            assert!(((v[0] * v[0] + v[1] * v[1]).sqrt() - 5.0).abs() < 1e-3);
        }
        assert_eq!(compass(292.5), "WNW");
        assert_eq!(compass(10.0), "10°");
    }

    #[test]
    fn an_event_has_the_shape_of_the_contract() {
        let e = FleetEvent::new(
            "d1",
            1763590003.0,
            "info",
            "release.started",
            "release abc started",
            serde_json::Value::Null,
        );
        let v = serde_json::to_value(&e).unwrap();
        for k in ["proto", "device", "t", "level", "kind", "text", "data"] {
            assert!(v.get(k).is_some(), "missing {k}: {v}");
        }
        assert_eq!(v["proto"], 1);
        assert!(
            v["data"].is_object(),
            "no data is an empty object, as in docs/telemetry.md"
        );
        // Unknown fields are ignored and a missing data is an empty object.
        let back: FleetEvent = serde_json::from_str(r#"{"proto":1,"device":"d2","t":1.0,"level":"warn","kind":"auction.won","text":"won sector 2","extra":3}"#).unwrap();
        assert_eq!(
            (back.kind.as_str(), back.data.is_object()),
            ("auction.won", true)
        );
    }

    #[test]
    fn libraries_read_as_one_line() {
        let mut l = BTreeMap::new();
        assert_eq!(Health::libs_line(&l), None);
        l.insert("python".to_string(), "3.13.18".to_string());
        l.insert("numpy".to_string(), "2.5.5".to_string());
        l.insert("onnxruntime".to_string(), "1.32.0".to_string());
        assert_eq!(
            Health::libs_line(&l).unwrap(),
            "onnxruntime 1.32.0 · numpy 2.5.5 · python 3.13.18"
        );
    }

    #[test]
    fn a_symlink_may_not_carry_a_file_out_of_the_project() {
        let d = std::env::temp_dir().join(format!("rii-proto-links-{}", std::process::id()));
        let _ = std::fs::remove_dir_all(&d);
        let (proj, shared, secret) = (
            d.join("payloads/proj"),
            d.join("payloads/shared"),
            d.join("secret"),
        );
        for p in [&proj, &shared, &secret] {
            std::fs::create_dir_all(p).unwrap();
        }
        std::fs::write(shared.join("lib.py"), "ok\n").unwrap();
        std::fs::write(secret.join("key"), "s3cret\n").unwrap();
        let toml = |inc: &str, extra: &str| {
            format!("[tool.rii]\nentrypoint = [\"x\"]\n[tool.rii.files]\ninclude = [\"{inc}\"]\n{extra}")
        };
        // 1. A file symlink and a folder symlink out of the project: refused.
        std::os::unix::fs::symlink(secret.join("key"), proj.join("key")).unwrap();
        std::fs::write(proj.join("pixi.toml"), toml("key", "")).unwrap();
        assert!(pack(&proj)
            .unwrap_err()
            .to_string()
            .contains("outside the project"));
        std::fs::remove_file(proj.join("key")).unwrap();
        std::os::unix::fs::symlink("../../secret", proj.join("app")).unwrap();
        std::fs::write(proj.join("pixi.toml"), toml("app", "")).unwrap();
        assert!(
            pack(&proj).is_err(),
            "a folder symlink to an undeclared place is refused too"
        );
        // 2. A sibling folder is fine only when declared.
        std::fs::remove_file(proj.join("app")).unwrap();
        std::os::unix::fs::symlink("../shared", proj.join("app")).unwrap();
        std::fs::write(proj.join("pixi.toml"), toml("app", "")).unwrap();
        assert!(pack(&proj).is_err(), "undeclared sibling");
        std::fs::write(
            proj.join("pixi.toml"),
            toml("app", "shared = [\"../shared\"]\n"),
        )
        .unwrap();
        let (bytes, _) = pack(&proj).unwrap();
        let out = d.join("out");
        unpack(&bytes, &out).unwrap();
        assert_eq!(
            std::fs::read_to_string(out.join("app/lib.py")).unwrap(),
            "ok\n"
        );
        // 3. A declared folder must itself stay inside the payloads root.
        std::fs::write(
            proj.join("pixi.toml"),
            toml("app", "shared = [\"../../secret\"]\n"),
        )
        .unwrap();
        assert!(pack(&proj)
            .unwrap_err()
            .to_string()
            .contains("must be a folder inside"));
        std::fs::write(
            proj.join("pixi.toml"),
            toml("app", &format!("shared = [\"{}\"]\n", shared.display())),
        )
        .unwrap();
        assert!(pack(&proj).unwrap_err().to_string().contains("relative"));
        let _ = std::fs::remove_dir_all(&d);
    }

    #[test]
    fn the_same_files_pack_to_the_same_id() {
        let d = std::env::temp_dir().join(format!("rii-proto-{}", std::process::id()));
        let _ = std::fs::remove_dir_all(&d);
        std::fs::create_dir_all(&d).unwrap();
        std::fs::write(
            d.join("pixi.toml"),
            "[tool.rii]\nentrypoint = [\"sh\", \"a.sh\"]\n[tool.rii.files]\ninclude = [\"a.sh\"]\n",
        )
        .unwrap();
        std::fs::write(d.join("a.sh"), "echo hi\n").unwrap();
        let (b1, id1) = pack(&d).unwrap();
        let (_, id2) = pack(&d).unwrap();
        assert_eq!(id1, id2);
        std::fs::write(d.join("a.sh"), "echo ho\n").unwrap();
        assert_ne!(pack(&d).unwrap().1, id1);
        let out = d.join("out");
        unpack(&b1, &out).unwrap();
        assert_eq!(
            std::fs::read_to_string(out.join("a.sh")).unwrap(),
            "echo hi\n"
        );
        let _ = std::fs::remove_dir_all(&d);
    }

    #[test]
    fn two_unpacks_of_one_release_at_once_both_succeed_and_leave_nothing_behind() {
        let d = std::env::temp_dir().join(format!("rii-proto-race-{}", std::process::id()));
        let _ = std::fs::remove_dir_all(&d);
        std::fs::create_dir_all(&d).unwrap();
        std::fs::write(
            d.join("pixi.toml"),
            "[tool.rii]\nentrypoint = [\"sh\", \"a.sh\"]\n[tool.rii.files]\ninclude = [\"a.sh\"]\n",
        )
        .unwrap();
        std::fs::write(d.join("a.sh"), "echo hi\n").unwrap();
        let (bytes, _) = pack(&d).unwrap();
        let out = d.join("releases");
        std::fs::create_dir_all(&out).unwrap();
        let dest = out.join("abc");
        std::thread::scope(|s| {
            let hs: Vec<_> = (0..8).map(|_| s.spawn(|| unpack(&bytes, &dest))).collect();
            for h in hs {
                h.join()
                    .unwrap()
                    .expect("each of them ends well: the later ones find the release there");
            }
        });
        assert_eq!(
            std::fs::read_to_string(dest.join("a.sh")).unwrap(),
            "echo hi\n"
        );
        let left = |p: &Path| -> Vec<String> {
            std::fs::read_dir(p)
                .unwrap()
                .map(|e| e.unwrap().file_name().to_string_lossy().into_owned())
                .collect()
        };
        assert_eq!(
            left(&out),
            vec!["abc".to_string()],
            "no work folder is left behind"
        );
        assert!(
            unpack(&[b'x'; 1024], &out.join("bad")).is_err(),
            "a file that is no archive is refused"
        );
        assert!(!out.join("bad").exists());
        assert_eq!(
            left(&out),
            vec!["abc".to_string()],
            "a refused archive leaves no work folder either"
        );
        let _ = std::fs::remove_dir_all(&d);
    }

    /// A tar archive with its entries written as given, also with names and links that `tar::Builder`
    /// would not take, as an archive from some other tool (or from an attacker) can have them.
    fn hostile(entries: &[(&str, tar::EntryType, &str, &[u8])]) -> Vec<u8> {
        let mut b = tar::Builder::new(Vec::new());
        for (name, kind, link, data) in entries {
            let mut h = tar::Header::new_gnu();
            h.set_entry_type(*kind);
            h.set_size(data.len() as u64);
            h.set_mode(if *kind == tar::EntryType::Directory {
                0o755
            } else {
                0o644
            });
            let old = h.as_old_mut();
            old.name[..name.len()].copy_from_slice(name.as_bytes());
            old.linkname[..link.len()].copy_from_slice(link.as_bytes());
            h.set_cksum();
            b.append(&h, *data).unwrap();
        }
        b.into_inner().unwrap()
    }

    fn names_in(p: &Path) -> Vec<String> {
        let mut v: Vec<String> = std::fs::read_dir(p)
            .unwrap()
            .map(|e| e.unwrap().file_name().to_string_lossy().into_owned())
            .collect();
        v.sort();
        v
    }

    #[test]
    fn a_release_archive_with_an_entry_that_leaves_its_folder_is_refused_and_leaves_nothing_behind()
    {
        use tar::EntryType::{Fifo, Link, Regular, Symlink};
        type Entry<'a> = (&'a str, tar::EntryType, &'a str, &'a [u8]);
        let cases: &[(&str, &[Entry])] = &[
            ("a name with '..'", &[("../x", Regular, "", b"x")]),
            (
                "a '..' in the middle of a name",
                &[("a/../../x", Regular, "", b"x")],
            ),
            ("an absolute path", &[("/rii-hostile/x", Regular, "", b"x")]),
            (
                "a symlink to a folder outside",
                &[("link", Symlink, "../../elsewhere", b"")],
            ),
            (
                "a symlink to an absolute path",
                &[("link", Symlink, "/etc", b"")],
            ),
            (
                "a symlink that stays inside",
                &[
                    ("a.txt", Regular, "", b"x"),
                    ("link", Symlink, "a.txt", b""),
                ],
            ),
            (
                "a hard link to a file outside",
                &[("link", Link, "../x", b"")],
            ),
            (
                "a file written through a symlink",
                &[("link", Symlink, "..", b""), ("link/x", Regular, "", b"x")],
            ),
            ("a named pipe", &[("pipe", Fifo, "", b"")]),
            (
                "a bad entry after good ones",
                &[
                    ("pixi.toml", Regular, "", b"x"),
                    ("sub/a.txt", Regular, "", b"x"),
                    ("../x", Regular, "", b"x"),
                ],
            ),
        ];
        for (i, (what, entries)) in cases.iter().enumerate() {
            let d = tmp(&format!("hostile-{i}"));
            let releases = d.join("releases");
            std::fs::create_dir_all(&releases).unwrap();
            let err = unpack(&hostile(entries), &releases.join("r")).expect_err(what);
            assert!(format!("{err:#}").contains("refused"), "{what}: {err:#}");
            assert_eq!(
                names_in(&releases),
                Vec::<String>::new(),
                "{what}: neither the release, nor a work folder, nor a file outside it is left"
            );
            assert_eq!(
                names_in(&d),
                vec!["proj".to_string(), "releases".to_string()],
                "{what}: nothing next to the releases folder either"
            );
            let _ = std::fs::remove_dir_all(&d);
        }
    }

    #[test]
    fn a_release_archive_of_another_tool_with_folders_and_dot_names_is_still_unpacked() {
        use tar::EntryType::{Directory, Regular};
        let d = tmp("foreign");
        let bytes = hostile(&[
            ("./pixi.toml", Regular, "", b"a"),
            ("src/", Directory, "", b""),
            ("src/run.sh", Regular, "", b"b"),
        ]);
        unpack(&bytes, &d.join("r")).unwrap();
        assert_eq!(std::fs::read_to_string(d.join("r/pixi.toml")).unwrap(), "a");
        assert_eq!(
            std::fs::read_to_string(d.join("r/src/run.sh")).unwrap(),
            "b"
        );
        let _ = std::fs::remove_dir_all(&d);
    }

    #[test]
    fn a_files_table_with_only_shared_is_a_valid_manifest() {
        let d = tmp("files-default");
        let proj = d.join("proj");
        std::fs::write(
            proj.join("pixi.toml"),
            "[tool.rii]\nentrypoint = [\"x\"]\n[tool.rii.files]\nshared = []\n",
        )
        .unwrap();
        let m = read_manifest(&proj).expect("include may be left out");
        assert!(m
            .files
            .is_some_and(|f| f.include.is_empty() && f.shared.is_empty()));
        let _ = std::fs::remove_dir_all(&d);
    }
}
