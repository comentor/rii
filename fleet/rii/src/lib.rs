//! The fleet side of the mini fleet manager: the registry of devices, calls to their agents,
//! and the rollout in waves with a pre-flight in the twin, a canary and an automatic rollback.

mod gate;
pub mod params;
use anyhow::{anyhow, bail, Context, Result};
use rii_proto::trust::{self, KeyPair, Signed};
use rii_proto::{
    evaluate, pack, read_project, twin_numbers, Bound, Check, Desired, DeviceState, Gate, Health,
    Kind, Preflight, Report, Scenario, Verdict,
};
use serde::{Deserialize, Serialize};
use std::collections::BTreeMap;
use std::path::{Path, PathBuf};
use std::sync::Arc;
use std::time::{Duration, Instant, SystemTime, UNIX_EPOCH};

#[derive(Deserialize, Clone, Debug)]
pub struct Device {
    pub name: String,
    pub url: String,
    pub kind: Kind,
    #[serde(default)]
    pub index: u32,
    /// The device's public key (hex ed25519), written by `rii enroll`: a report counts only when this key signed it.
    #[serde(default)]
    pub pubkey: Option<String>,
}

#[derive(Deserialize, Default)]
struct FleetFile {
    /// The name of the fleet: what the operator's signatures say they are for.
    fleet: Option<String>,
    /// Name of the environment variable that holds the PATH of the folder with the fleet's certificates (default `RII_TLS`):
    /// `ca.crt`, and the certificate and key of the caller (`operator.crt`, `operator.key`).
    tls_dir_env: Option<String>,
    /// Name of the environment variable that holds the PATH of the operator's key file (default `RII_OPERATOR_KEY`).
    operator_key_env: Option<String>,
    /// How long a desired record is good for, in seconds (default one hour): a drone does not act on a late one.
    record_ttl_seconds: Option<u64>,
    presence_window_seconds: Option<u64>,
    #[serde(default)]
    device: Vec<Device>,
}

/// The error of a write of a desired record that came AFTER a hub may have kept it: a hub took the record and a later one
/// refused or answered with something else, or a hub did not answer in time. The record is then live for every drone that reads
/// one of `hubs`, so a caller that watches drones counts the device as touched and puts it back. The message is the same
/// sentence the error would be without this wrapper, followed by the hubs.
#[derive(Debug)]
pub struct MayBeWritten {
    /// The hubs that took the record, or may have.
    pub hubs: Vec<String>,
    message: String,
}

impl std::fmt::Display for MayBeWritten {
    fn fmt(&self, f: &mut std::fmt::Formatter<'_>) -> std::fmt::Result {
        write!(
            f,
            "{} (the record may be on: {})",
            self.message,
            self.hubs.join(", ")
        )
    }
}

impl std::error::Error for MayBeWritten {}

/// `MayBeWritten` when some hub may hold the record, else a plain error with the message.
fn maybe_written(hubs: Vec<String>, message: String) -> anyhow::Error {
    if hubs.is_empty() {
        anyhow!(message)
    } else {
        anyhow::Error::new(MayBeWritten { hubs, message })
    }
}

/// The hubs that took the record, or may have: the ones that said yes, the ones that did not answer in time, and `also`.
fn may_hold(taken: &[String], unsure: &[String], also: Option<&str>) -> Vec<String> {
    taken
        .iter()
        .chain(unsure)
        .cloned()
        .chain(also.map(String::from))
        .collect()
}

/// The devices of a registry as the CLI uses them: a trailing `/` of an address is dropped (it would make
/// every call go to `//state`, which is a 404), and a name that two devices share is refused (the second
/// would silently take the first one's desired state and reports).
fn clean_devices(mut devices: Vec<Device>) -> Result<Vec<Device>> {
    for d in &mut devices {
        d.url = d.url.trim().trim_end_matches('/').to_string();
        if d.url.is_empty() {
            bail!("device '{}' has no url", d.name);
        }
    }
    let mut seen = std::collections::BTreeSet::new();
    for d in &devices {
        if !seen.insert(d.name.as_str()) {
            bail!(
                "device name '{}' is used twice: every device needs a name of its own",
                d.name
            );
        }
    }
    Ok(devices)
}

/// The text of a fleet file with `pubkey` set for `device` (a line after its `name`; the rest of the file, comments
/// included, stays as it is).
pub fn enroll_text(text: &str, device: &str, pubkey: &str) -> Result<String> {
    if pubkey.len() != 64 || rii_proto::trust::from_hex(pubkey).is_err() {
        bail!("a public key is 64 hexadecimal characters");
    }
    let mut lines: Vec<String> = text.lines().map(String::from).collect();
    let name_line = format!("name = \"{device}\"");
    let Some(at) = lines.iter().position(|l| l.trim() == name_line) else {
        bail!("no device '{device}' in the fleet file")
    };
    // The device's block ends at the next table header.
    let end = lines
        .iter()
        .enumerate()
        .skip(at + 1)
        .find(|(_, l)| l.trim_start().starts_with('['))
        .map(|(i, _)| i)
        .unwrap_or(lines.len());
    match (at + 1..end).find(|&i| lines[i].trim_start().starts_with("pubkey")) {
        Some(i) => lines[i] = format!("pubkey = \"{pubkey}\""),
        None => lines.insert(at + 1, format!("pubkey = \"{pubkey}\"")),
    }
    Ok(lines.join("\n") + "\n")
}

pub struct Fleet {
    /// Where fleet.toml lives; rollouts/ and the last-seen file are kept beside it.
    pub dir: PathBuf,
    pub devices: Vec<Device>,
    pub presence_window: u64,
    http: reqwest::Client,
    /// The name of the fleet that every record and command is signed for.
    pub fleet_name: String,
    /// The operator's key: it signs what changes a device. `None`: this rii can only look.
    operator: Option<Arc<KeyPair>>,
    /// The public keys a desired record is accepted under when read (the operator's own, and the others of a rotation).
    operator_keys: Vec<String>,
    /// How long a record that is written is good for, in seconds.
    pub record_ttl: f64,
    /// Which full SHA-256 an artifact id stands for, for the artifacts this CLI knows: the one being rolled out and what the
    /// drones run now (the way back). An id that is asked for with another hash is refused.
    pins: std::sync::Mutex<BTreeMap<String, String>>,
}

fn now() -> f64 {
    SystemTime::now()
        .duration_since(UNIX_EPOCH)
        .map(|d| d.as_secs_f64())
        .unwrap_or(0.0)
}

impl Fleet {
    /// `tls`: this caller's certificate (`operator` for the CLI). Every request this fleet makes goes through the one client it builds.
    pub fn new(dir: PathBuf, devices: Vec<Device>, tls: rii_tls::Tls) -> Result<Fleet> {
        let http = tls.http(Duration::from_secs(3))?;
        Ok(Fleet {
            dir,
            devices,
            presence_window: 30,
            http,
            fleet_name: trust::DEFAULT_FLEET.into(),
            operator: None,
            operator_keys: vec![],
            record_ttl: 3600.0,
            pins: Default::default(),
        })
    }

    /// With the operator's key: this rii may sign. Its public key is trusted for reading records too.
    pub fn with_operator(mut self, key: KeyPair) -> Fleet {
        let public = key.public_hex();
        if !self.operator_keys.contains(&public) {
            self.operator_keys.push(public);
        }
        self.operator = Some(Arc::new(key));
        self
    }
    /// With these public keys trusted for reading records (a rii that only looks, mission control).
    pub fn with_operator_keys(mut self, keys: Vec<String>) -> Fleet {
        for k in keys {
            if !self.operator_keys.contains(&k) {
                self.operator_keys.push(k);
            }
        }
        self
    }
    pub fn with_fleet_name(mut self, name: &str) -> Fleet {
        self.fleet_name = name.into();
        self
    }

    /// The trust a CLI or a page takes from its environment: `RII_OPERATOR_KEY` (the path of the operator's key file; the
    /// name of the variable is `operator_key_env` of the fleet file) signs, `RII_OPERATOR_KEYS` (a file of public keys) is
    /// what records are read under. A path that is set and cannot be read is an error, not a rii that silently only looks.
    pub fn with_trust_from_env(mut self, key_env: &str) -> Result<Fleet> {
        if let Ok(path) = std::env::var(key_env) {
            let key = KeyPair::load(Path::new(&path))
                .with_context(|| format!("the operator key named by {key_env}"))?;
            self = self.with_operator(key);
        }
        if let Ok(path) = std::env::var("RII_OPERATOR_KEYS") {
            self = self.with_operator_keys(trust::read_public_keys(Path::new(&path))?);
        }
        Ok(self)
    }

    /// Says that artifact `id` is the one with this full hash. `Err` when the id is already pinned to another hash: two
    /// archives of one id (the id is 16 characters of the hash) are never mixed up.
    pub fn pin(&self, id: &str, sha256: &str) -> Result<()> {
        let mut pins = self.pins.lock().unwrap();
        match pins.get(id) {
            Some(have) if have != sha256 => bail!("two different archives have the id {id} (SHA-256 {have} and {sha256}): the id is only the first 16 characters of the hash, and this rii will not mix them up"),
            _ => {
                pins.insert(id.to_string(), sha256.to_string());
                Ok(())
            }
        }
    }
    /// Every artifact of a model (its manifest and its files) is pinned to its whole SHA-256 under its id: the first 16 characters of the
    /// hash, a dash and the file name. What a record names is the manifest's; the drone asks the hubs for the files by the others.
    pub fn pin_model(&self, b: &rii_proto::model::Bundle) -> Result<()> {
        for (id, bytes) in b.artifacts() {
            self.pin(&id, &rii_proto::sha256_hex(bytes))?;
        }
        Ok(())
    }
    pub fn pinned(&self, id: &str) -> Option<String> {
        self.pins.lock().unwrap().get(id).cloned()
    }
    fn operator(&self) -> Result<&KeyPair> {
        self.operator.as_deref().ok_or_else(|| anyhow!("this needs the operator's key: make one with `rii keygen` and set RII_OPERATOR_KEY to its path"))
    }
    /// The request, signed by the operator for this device: a hub or the network cannot send it, whatever certificate it holds.
    fn signed(
        &self,
        d: &Device,
        r: reqwest::RequestBuilder,
        body: &[u8],
    ) -> Result<reqwest::RequestBuilder> {
        let req = r
            .try_clone()
            .ok_or_else(|| anyhow!("a request with a body that cannot be repeated"))?
            .build()?;
        let query: Vec<(String, String)> = req
            .url()
            .query_pairs()
            .map(|(k, v)| (k.into_owned(), v.into_owned()))
            .collect();
        let q: Vec<(&str, &str)> = query
            .iter()
            .map(|(k, v)| (k.as_str(), v.as_str()))
            .collect();
        let c = trust::Command::new(
            &self.fleet_name,
            &d.name,
            req.method().as_str(),
            req.url().path(),
            &q,
            body,
            now(),
        );
        Ok(r.header(trust::COMMAND_HEADER, c.sign_header(self.operator()?)))
    }

    pub fn load(path: &Path) -> Result<Fleet> {
        let text = std::fs::read_to_string(path)
            .with_context(|| format!("cannot read the fleet registry {}", path.display()))?;
        let f: FleetFile = toml::from_str(&text)
            .with_context(|| format!("{} is not a valid fleet registry", path.display()))?;
        let devices = clean_devices(f.device).with_context(|| format!("{}", path.display()))?;
        let tls = rii_tls::Tls::from_env(
            f.tls_dir_env.as_deref().unwrap_or("RII_TLS"),
            rii_tls::OPERATOR,
        )?;
        let dir = path
            .parent()
            .filter(|p| !p.as_os_str().is_empty())
            .unwrap_or(Path::new("."))
            .to_path_buf();
        let mut fleet = Fleet::new(dir, devices, tls)?
            .with_fleet_name(f.fleet.as_deref().unwrap_or(trust::DEFAULT_FLEET))
            .with_trust_from_env(f.operator_key_env.as_deref().unwrap_or("RII_OPERATOR_KEY"))?;
        fleet.presence_window = f.presence_window_seconds.unwrap_or(30);
        fleet.record_ttl = f.record_ttl_seconds.map(|t| t as f64).unwrap_or(3600.0);
        Ok(fleet)
    }

    pub fn device(&self, name: &str) -> Result<&Device> {
        self.devices.iter().find(|d| d.name == name).ok_or_else(|| {
            anyhow!(
                "no device '{name}' in the fleet (have: {})",
                self.devices
                    .iter()
                    .map(|d| d.name.as_str())
                    .collect::<Vec<_>>()
                    .join(", ")
            )
        })
    }

    pub fn drones(&self) -> Vec<&Device> {
        let mut v: Vec<&Device> = self
            .devices
            .iter()
            .filter(|d| d.kind == Kind::Drone)
            .collect();
        v.sort_by_key(|d| d.index);
        v
    }

    async fn done(&self, d: &Device, r: reqwest::RequestBuilder) -> Result<reqwest::Response> {
        let resp = r
            .send()
            .await
            .with_context(|| format!("{}: no answer from {}", d.name, d.url))?;
        if !resp.status().is_success() {
            let code = resp.status();
            bail!(
                "{}: {} — {}",
                d.name,
                code,
                resp.text().await.unwrap_or_default()
            );
        }
        Ok(resp)
    }

    pub async fn state(&self, d: &Device) -> Result<DeviceState> {
        let r = self
            .http
            .get(format!("{}/state", d.url))
            .timeout(Duration::from_secs(5));
        Ok(self.done(d, r).await?.json().await?)
    }

    /// What the device is and runs (`GET /system`): host, hardware, drivers, packages, process.
    /// `packages: false` leaves the package lists out (a smaller answer).
    pub async fn system(
        &self,
        d: &Device,
        packages: bool,
    ) -> Result<rii_proto::system::SystemReport> {
        let r = self
            .http
            .get(format!("{}/system?packages={packages}", d.url))
            .timeout(Duration::from_secs(20));
        Ok(self.done(d, r).await?.json().await?)
    }

    /// The last health report, or None when the payload has not written one.
    pub async fn health(&self, d: &Device) -> Result<Option<Health>> {
        let r = self
            .http
            .get(format!("{}/health", d.url))
            .timeout(Duration::from_secs(5))
            .send()
            .await?;
        if r.status() == reqwest::StatusCode::NOT_FOUND {
            return Ok(None);
        }
        if !r.status().is_success() {
            bail!("{}: {}", d.name, r.status());
        }
        Ok(Some(r.json().await?))
    }

    pub async fn post(&self, d: &Device, path: &str) -> Result<DeviceState> {
        self.post_q(d, path, &[]).await
    }

    /// `post` with a query string. The values are encoded for the address, whatever is in them: a model
    /// called `yolo+v2.onnx` or `a&b` reaches the agent as the name it has, never as a different one.
    pub async fn post_q(
        &self,
        d: &Device,
        path: &str,
        query: &[(&str, &str)],
    ) -> Result<DeviceState> {
        let r = self
            .http
            .post(format!("{}{path}", d.url))
            .query(query)
            .timeout(Duration::from_secs(120));
        Ok(self.done(d, self.signed(d, r, &[])?).await?.json().await?)
    }

    /// Sends a code release. `start = false` only stores it on the device (a hub's cache).
    pub async fn send_release(
        &self,
        d: &Device,
        bytes: &[u8],
        id: &str,
        start: bool,
    ) -> Result<DeviceState> {
        // What is sent is what the id is pinned to from now on: this rii will not name another archive by it.
        self.pin(id, &rii_proto::sha256_hex(bytes))?;
        let r = self
            .http
            .post(format!("{}/runs", d.url))
            .query(&[
                ("hash", id),
                ("start", if start { "true" } else { "false" }),
            ])
            .body(bytes.to_vec())
            .timeout(Duration::from_secs(900));
        Ok(self
            .done(d, self.signed(d, r, bytes)?)
            .await?
            .json()
            .await?)
    }

    /// One file of a model to one device: stored there (`start` false) or, for the manifest, made current.
    async fn post_model_file(
        &self,
        d: &Device,
        bytes: &[u8],
        name: &str,
        start: bool,
    ) -> Result<DeviceState> {
        let mut r = self
            .http
            .post(format!("{}/models", d.url))
            .query(&[("name", name)])
            .body(bytes.to_vec())
            .timeout(Duration::from_secs(900));
        if !start {
            r = r.query(&[("start", "false")]);
        }
        Ok(self
            .done(d, self.signed(d, r, bytes)?)
            .await?
            .json()
            .await?)
    }

    /// A model to one device itself (no hub): its files first, stored; then its manifest, which the device checks against the files
    /// and, when its payload can run the network, makes current.
    pub async fn send_model(
        &self,
        d: &Device,
        b: &rii_proto::model::Bundle,
    ) -> Result<DeviceState> {
        self.pin_model(b)?;
        for (f, bytes) in &b.files {
            self.post_model_file(d, bytes, &f.name, false).await?;
        }
        self.post_model_file(d, &b.manifest_bytes, &b.manifest.wire_name(), true)
            .await
    }

    /// A hub only keeps a model for the drones (it does not make it current): the manifest and each file, byte for byte.
    pub async fn cache_model(
        &self,
        d: &Device,
        b: &rii_proto::model::Bundle,
    ) -> Result<DeviceState> {
        self.pin_model(b)?;
        for (f, bytes) in &b.files {
            self.post_model_file(d, bytes, &f.name, false).await?;
        }
        self.post_model_file(d, &b.manifest_bytes, &b.manifest.wire_name(), false)
            .await
    }

    /// The small command: install this artifact, fetching its bytes from the hubs. No bytes go to `d`.
    pub async fn install(&self, d: &Device, is_model: bool, id: &str) -> Result<DeviceState> {
        let what = if is_model { "model" } else { "release" };
        let sha = self.pinned(id).ok_or_else(|| anyhow!("{} {id}: this rii does not know its whole SHA-256, so it will not ask a device to install it", what))?;
        let r = self
            .http
            .post(format!("{}/install", d.url))
            .query(&[(what, id), ("sha256", sha.as_str())])
            .timeout(Duration::from_secs(900));
        Ok(self.done(d, self.signed(d, r, &[])?).await?.json().await?)
    }

    pub async fn put_scenario(&self, d: &Device, s: &Scenario) -> Result<()> {
        let body = serde_json::to_vec(s)?;
        let r = self
            .http
            .put(format!("{}/scenario", d.url))
            .header("content-type", "application/json")
            .body(body.clone())
            .timeout(Duration::from_secs(5));
        self.done(d, self.signed(d, r, &body)?).await.map(|_| ())
    }

    /// Prints the device's log; with `follow` it stays on the live stream.
    pub async fn logs(&self, d: &Device, follow: bool, tail: usize) -> Result<()> {
        use futures_util::StreamExt;
        let r = self
            .done(
                d,
                self.http
                    .get(format!("{}/logs?follow={follow}&tail={tail}", d.url)),
            )
            .await?;
        let mut stream = r.bytes_stream();
        let mut buf = String::new();
        while let Some(chunk) = stream.next().await {
            buf.push_str(&String::from_utf8_lossy(&chunk?));
            while let Some(i) = buf.find('\n') {
                let line: String = buf.drain(..=i).collect();
                if let Some(data) = line.trim_end().strip_prefix("data:") {
                    println!("{}", data.strip_prefix(' ').unwrap_or(data));
                }
            }
        }
        Ok(())
    }

    /// The public key a device says is its own (`GET /identity`). Proof of nothing on a network that is not trusted.
    pub async fn identity(&self, d: &Device) -> Result<String> {
        let r = self
            .http
            .get(format!("{}/identity", d.url))
            .timeout(Duration::from_secs(5));
        let v: serde_json::Value = self.done(d, r).await?.json().await?;
        v.get("pubkey")
            .and_then(|k| k.as_str())
            .map(String::from)
            .ok_or_else(|| anyhow!("{}: no key in its answer", d.name))
    }

    pub fn hubs(&self) -> Vec<&Device> {
        self.devices
            .iter()
            .filter(|d| d.kind == Kind::Hub)
            .collect()
    }

    /// `GET path` on a hub: None for a 404 (the hub has no such record).
    async fn hub_get<T: serde::de::DeserializeOwned>(
        &self,
        hub: &Device,
        path: &str,
    ) -> Result<Option<T>> {
        let r = self
            .http
            .get(format!("{}{path}", hub.url))
            .timeout(Duration::from_secs(5))
            .send()
            .await
            .with_context(|| format!("{}: no answer from {}", hub.name, hub.url))?;
        if r.status() == reqwest::StatusCode::NOT_FOUND {
            return Ok(None);
        }
        if !r.status().is_success() {
            bail!(
                "{}: {} — {}",
                hub.name,
                r.status(),
                r.text().await.unwrap_or_default()
            );
        }
        Ok(Some(r.json().await?))
    }

    /// The desired record in an envelope, when an operator key this rii trusts signed it for the device it names.
    fn read_desired(&self, env: &Signed) -> Result<Desired, String> {
        let device = serde_json::from_str::<serde_json::Value>(&env.payload)
            .ok()
            .and_then(|v| v.get("device").and_then(|d| d.as_str().map(String::from)))
            .ok_or("not a desired record")?;
        trust::open_desired(env, &self.operator_keys, &device, &self.fleet_name)
    }

    /// The newest desired record for a device over every hub that answers. A record counts only when the operator signed
    /// it: what a hub made up is left out. A hub that is behind gets the winner (read repair); the second value says which
    /// hubs did not answer.
    pub async fn desired_of(&self, device: &str) -> (Option<Desired>, Vec<String>) {
        let (winner, silent) = self.signed_desired_of(device).await;
        (winner.map(|(_, d)| d), silent)
    }

    async fn signed_desired_of(&self, device: &str) -> (Option<(Signed, Desired)>, Vec<String>) {
        let mut answers: Vec<(&Device, Option<(Signed, Desired)>)> = Vec::new();
        let mut silent = Vec::new();
        for hub in self.hubs() {
            match self
                .hub_get::<Signed>(hub, &format!("/desired/{device}"))
                .await
            {
                Ok(Some(env)) => match self.read_desired(&env) {
                    Ok(d) if d.device == device => answers.push((hub, Some((env, d)))),
                    // A record this rii cannot trust is not a record: the hub counts as having none.
                    _ => answers.push((hub, None)),
                },
                Ok(None) => answers.push((hub, None)),
                Err(_) => silent.push(hub.name.clone()),
            }
        }
        let winner = answers
            .iter()
            .filter_map(|(_, d)| d.clone())
            .reduce(|a, b| if b.1.wins_over(&a.1) { b } else { a });
        if let Some((env, w)) = &winner {
            for (hub, d) in &answers {
                if d.as_ref().is_none_or(|(_, d)| w.wins_over(d)) {
                    let _ = self
                        .http
                        .put(format!("{}/desired/{device}", hub.url))
                        .json(env)
                        .timeout(Duration::from_secs(5))
                        .send()
                        .await;
                }
            }
        }
        (winner, silent)
    }

    /// Writes a desired record for `d` to every hub that answers, signed by the operator: generation = 1 + the highest any
    /// hub shows, or the drone itself reports (its report names the highest generation it has seen: hubs
    /// that were replaced or wiped have forgotten the records, the drone has not, and it ignores any
    /// generation that is not above what it handled). Fails when no hub took it, or when a hub holds a
    /// newer record than the one just written (somebody else is writing: two rollouts at once). The
    /// second value: hubs that did not take it.
    ///
    /// The record carries the fleet, an expiry (`record_ttl`) and the whole SHA-256 of the release and of the model: from
    /// `d` when it names them, else from what this rii knows ([`Fleet::pin`]); an id whose hash is not known is not written.
    ///
    /// The hubs are written one after another, so an error that comes after the first one took the record
    /// leaves the hubs with different records: the drones that read the hub that took it act on it, whatever
    /// the error says (the others read the older record, until read repair carries the winner across). Such
    /// an error is a [`MayBeWritten`], and a caller that watches drones must count the device as touched. A hub that did not answer in
    /// time is counted among those that may hold the record: it may have stored it and lost the answer.
    pub async fn write_desired(&self, mut d: Desired) -> Result<(Desired, Vec<String>)> {
        let key = self.operator()?;
        let (cur, _) = self.desired_of(&d.device).await;
        // A record of a later protocol is not written over by a CLI that cannot read it.
        if let Some(c) = &cur {
            c.check_proto().map_err(|e| {
                anyhow!(
                    "{}: a hub holds a record that this rii cannot read: {e}",
                    d.device
                )
            })?;
        }
        let reported = self
            .report_of(&d.device)
            .await
            .map(|r| r.seen_generation.max(r.generation))
            .unwrap_or(0);
        d.generation = cur.map(|c| c.generation).unwrap_or(0).max(reported) + 1;
        d.set_at = now();
        d.expires_at = d.set_at + self.record_ttl;
        d.fleet = self.fleet_name.clone();
        d.proto = rii_proto::RECORD_PROTO;
        if d.release_sha256.is_none() {
            d.release_sha256 = d.release.as_ref().map(|r| self.pinned(r).ok_or_else(|| anyhow!("{}: release {r}: its whole SHA-256 is not known to this rii, so it is not written into a record", d.device))).transpose()?;
        }
        if d.model_sha256.is_none() {
            d.model_sha256 = d.model.as_ref().filter(|m| m.as_str() != rii_proto::NO_MODEL).map(|m| self.pinned(m).ok_or_else(|| anyhow!("{}: model {m}: its whole SHA-256 is not known to this rii, so it is not written into a record", d.device))).transpose()?;
        }
        let env = trust::sign_desired(&d, key);
        let mut failed = Vec::new();
        let mut taken: Vec<String> = Vec::new();
        // Hubs that did not answer in time: they may have stored the record and lost the answer.
        let mut unsure: Vec<String> = Vec::new();
        for hub in self.hubs() {
            let r = self
                .http
                .put(format!("{}/desired/{}", hub.url, d.device))
                .json(&env)
                .timeout(Duration::from_secs(5))
                .send()
                .await;
            match r {
                Ok(r) if r.status().is_success() => {
                    let won: Desired = match r.json::<Signed>().await.map_err(|e| e.without_url().to_string()).and_then(|e| self.read_desired(&e)) {
                        Ok(w) => w,
                        // The hub said yes, and what it said cannot be read, or is not the operator's: it has the record.
                        Err(e) => return Err(maybe_written(may_hold(&taken, &unsure, Some(&hub.name)), format!("{}: hub {} answered, but not with a desired record signed by the operator ({e})", d.device, hub.name))),
                    };
                    if won != d {
                        // The same record, in another shape: not a second writer. A hub (or a drone that carried the record
                        // by read repair) of an older build read it into the fields it knows and stored those.
                        if let Some(fields) = d.came_back_changed(&won) {
                            return Err(maybe_written(
                                may_hold(&taken, &unsure, Some(&hub.name)),
                                format!(
                                    "{}: hub {} answered with the record just written (generation {}) changed in {}: that hub, or a drone that carried the record between hubs, is older than this rii and does not know those fields. Upgrade the hubs first, then the drones",
                                    d.device,
                                    hub.name,
                                    d.generation,
                                    fields.join(", ")
                                ),
                            ));
                        }
                        // That hub kept the newer record, not ours; the hubs before it may hold ours.
                        return Err(maybe_written(
                            may_hold(&taken, &unsure, None),
                            format!("{}: hub {} holds a newer desired state (generation {}) than the one just written ({}): another rollout is writing to this fleet", d.device, hub.name, won.generation, d.generation),
                        ));
                    }
                    taken.push(hub.name.clone());
                }
                Ok(r) => {
                    let status = r.status();
                    let said = r.text().await.unwrap_or_default();
                    failed.push(if said.trim().is_empty() {
                        format!("{}: {status}", hub.name)
                    } else {
                        format!("{}: {status} — {}", hub.name, said.trim())
                    });
                }
                Err(e) => {
                    // A refused connection reached nobody; anything else (a timeout, a cut answer) may have reached the hub.
                    if !e.is_connect() {
                        unsure.push(hub.name.clone());
                    }
                    failed.push(format!("{}: not reachable ({})", hub.name, e.without_url()));
                }
            }
        }
        if taken.is_empty() {
            let said = format!(
                "{}: no hub took the desired state ({})",
                d.device,
                failed.join("; ")
            );
            if unsure.is_empty() {
                bail!("{said}; nothing was changed");
            }
            return Err(maybe_written(unsure.clone(), format!("{said}; nothing is known to have been changed, but a hub that did not answer in time may still have stored it")));
        }
        Ok((d, failed))
    }

    /// The report in an envelope, when the key enrolled for the device signed it.
    fn read_report(&self, env: &Signed) -> Result<Report, String> {
        let device = serde_json::from_str::<serde_json::Value>(&env.payload)
            .ok()
            .and_then(|v| v.get("device").and_then(|d| d.as_str().map(String::from)))
            .ok_or("not a report")?;
        let enrolled = self
            .devices
            .iter()
            .find(|x| x.name == device)
            .and_then(|x| x.pubkey.clone());
        trust::open_report(env, &device, enrolled.as_deref())
    }

    /// The newest report of a device over every hub that answers. A report counts only when the device's own key, the one
    /// enrolled in the fleet file, signed it.
    pub async fn report_of(&self, device: &str) -> Option<Report> {
        let mut best: Option<Report> = None;
        for hub in self.hubs() {
            if let Ok(Some(env)) = self
                .hub_get::<Signed>(hub, &format!("/reports/{device}"))
                .await
            {
                if let Ok(r) = self.read_report(&env).and_then(|r| {
                    if r.device == device {
                        Ok(r)
                    } else {
                        Err("another device's".into())
                    }
                }) {
                    if best.as_ref().is_none_or(|b| r.at > b.at) {
                        best = Some(r);
                    }
                }
            }
        }
        best
    }

    /// What one hub holds, read the way the CLI reads it: the hub lists signed envelopes, and a record counts only when the
    /// right key signed it (an operator key for a desired record, the device's enrolled key for a report). What does not
    /// count is only counted in `rejected`. A hub that does not answer, or answers with something else, is in `error`.
    pub async fn hub_holds(&self, hub: &Device) -> HubHolds {
        let mut out = HubHolds::default();
        match self.hub_get::<Vec<Signed>>(hub, "/desired").await {
            Ok(list) => {
                for env in list.unwrap_or_default() {
                    match self.read_desired(&env) {
                        Ok(d) => out.desired.push(d),
                        Err(_) => out.rejected += 1,
                    }
                }
            }
            Err(e) => out.error = Some(format!("/desired: {e:#}")),
        }
        match self.hub_get::<Vec<Signed>>(hub, "/reports").await {
            Ok(list) => {
                for env in list.unwrap_or_default() {
                    match self.read_report(&env) {
                        Ok(r) => out.reports.push(r),
                        Err(_) => out.rejected += 1,
                    }
                }
            }
            Err(e) => {
                out.error.get_or_insert(format!("/reports: {e:#}"));
            }
        }
        out
    }

    /// Every device's newest desired record and report, read from the hubs only; what is not signed by the right key is left out.
    pub async fn pull_view(&self) -> (BTreeMap<String, Desired>, BTreeMap<String, Report>) {
        let (mut desired, mut reports): (BTreeMap<String, Desired>, BTreeMap<String, Report>) =
            Default::default();
        for hub in self.hubs() {
            let held = self.hub_holds(hub).await;
            for d in held.desired {
                if desired.get(&d.device).is_none_or(|c| d.wins_over(c)) {
                    desired.insert(d.device.clone(), d);
                }
            }
            for r in held.reports {
                if reports.get(&r.device).is_none_or(|c| r.at > c.at) {
                    reports.insert(r.device.clone(), r);
                }
            }
        }
        (desired, reports)
    }

    /// `rii status` through the hubs: a drone is never asked, only what its hubs know about it. Online =
    /// reported within a third of the presence window, Stale = within the window, Offline = longer ago.
    /// A hub is asked directly (the operator can reach it).
    pub async fn status_pull(&self) -> Vec<PullRow> {
        let (desired, reports) = self.pull_view().await;
        let mut rows = Vec::new();
        for d in &self.devices {
            if d.kind == Kind::Hub {
                let s = self.state(d).await.ok();
                rows.push(PullRow {
                    device: d.clone(),
                    presence: if s.is_some() { "Online" } else { "Offline" },
                    hub_state: s,
                    desired: None,
                    report: None,
                    age: None,
                });
                continue;
            }
            let report = reports.get(&d.name).cloned();
            let age = report.as_ref().map(|r| (now() - r.at).max(0.0));
            let presence = match age {
                Some(a) if a <= self.presence_window as f64 / 3.0 => "Online",
                Some(a) if a <= self.presence_window as f64 => "Stale",
                _ => "Offline",
            };
            rows.push(PullRow {
                device: d.clone(),
                presence,
                hub_state: None,
                desired: desired.get(&d.name).cloned(),
                report,
                age,
            });
        }
        rows
    }

    /// Online = answers now · Stale = silent, but seen within the presence window · Offline.
    pub async fn status(&self) -> Vec<(Device, &'static str, Option<DeviceState>)> {
        let seen_path = self.dir.join(".rii-seen.json");
        let mut seen: BTreeMap<String, f64> = std::fs::read_to_string(&seen_path)
            .ok()
            .and_then(|t| serde_json::from_str(&t).ok())
            .unwrap_or_default();
        let mut rows = Vec::new();
        for d in &self.devices {
            match self.state(d).await {
                Ok(s) => {
                    seen.insert(d.name.clone(), now());
                    rows.push((d.clone(), "Online", Some(s)));
                }
                Err(_) => {
                    let fresh = seen
                        .get(&d.name)
                        .is_some_and(|t| now() - t <= self.presence_window as f64);
                    rows.push((d.clone(), if fresh { "Stale" } else { "Offline" }, None));
                }
            }
        }
        let _ = std::fs::write(seen_path, rii_proto::to_json(&seen));
        rows
    }
}

/// What one hub holds (see [`Fleet::hub_holds`]).
#[derive(Default)]
pub struct HubHolds {
    pub desired: Vec<Desired>,
    pub reports: Vec<Report>,
    /// Records the hub listed that did not count: wrong signer, wrong device or fleet, a later protocol.
    pub rejected: usize,
    /// Why the hub could not be read (no answer, an error status, a reply that is not a list of envelopes).
    pub error: Option<String>,
}

/// One line of `rii status` read through the hubs.
pub struct PullRow {
    pub device: Device,
    pub presence: &'static str,
    /// A hub's own state (a hub is asked directly).
    pub hub_state: Option<DeviceState>,
    pub desired: Option<Desired>,
    pub report: Option<Report>,
    /// Seconds since the drone's last report.
    pub age: Option<f64>,
}

// ───────────────────────── rollout ─────────────────────────

pub struct RolloutOpts {
    /// The project folder with pixi.toml (`[tool.rii]`).
    pub payload: PathBuf,
    pub waves: Option<Vec<usize>>,
    /// Roll out this model file instead of the code.
    pub model: Option<PathBuf>,
    pub wind: Option<[f64; 2]>,
    pub gust: Option<f64>,
    /// A model rollout only: the light the canary flies the model in, `day` or `evening`
    /// (default: `[tool.rii.preflight] light`, else `day`). A code rollout flies no boats.
    pub light: Option<String>,
    pub skip_preflight: bool,
    pub twin: Option<PathBuf>,
    pub site: PathBuf,
    pub quiet: bool,
    /// Send every drone the bytes itself, for a fleet without hubs. Default: the hubs get the artifact
    /// once and each drone fetches it from its home hub.
    pub direct: bool,
}

#[derive(Serialize, Deserialize, Clone, Debug)]
pub struct Step {
    pub at: f64,
    pub device: String,
    pub what: String,
    /// What the step is, for a program: `wave.start`, `device.updated`, `health.green`,
    /// `health.red`, `rollback.done`, … Empty for a line that only explains.
    #[serde(default, skip_serializing_if = "String::is_empty")]
    pub kind: String,
}

#[derive(Serialize, Deserialize, Clone, Debug)]
pub struct Record {
    pub n: u32,
    /// "code" or "model"
    pub kind: String,
    pub artifact: String,
    /// The project folder as it was given, e.g. `payloads/brain-v2`.
    #[serde(default)]
    pub project: String,
    pub started: f64,
    pub finished: f64,
    pub waves: Vec<usize>,
    /// "green", "red", or why it did not run.
    pub preflight: String,
    pub preflight_checks: Vec<Check>,
    /// The seeds the pre-flight flew, e.g. "1001-1003".
    #[serde(default)]
    pub preflight_seeds: String,
    /// The worst value of each number that belongs to one scene alone (`retake_s`, `boats_found`).
    #[serde(default)]
    pub preflight_scene_numbers: BTreeMap<String, f64>,
    pub steps: Vec<Step>,
    /// green · partial (every drone that could be reached is green; some are deferred or held) · held (the
    /// canary cannot run the release: nothing was written) · red-preflight · rolled-back · failed;
    /// `running` while the rollout goes (the record is written after every step, so a watcher sees it live).
    pub verdict: String,
    pub reason: Option<String>,
    pub canary: Option<String>,
    pub canary_checks: Vec<Check>,
    /// A rollout through the hubs ends with what the hubs say about each drone: desired against
    /// actual, generation, last seen, where it fetched from (empty for `--direct`).
    #[serde(default)]
    pub devices: Vec<DeviceRow>,
    /// The release's own `sortie-timeout-seconds` / `dock-timeout-seconds` (None: it names none). A watcher uses them to
    /// tell a rollout that is still waiting from one that was abandoned.
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub sortie_timeout_seconds: Option<u64>,
    #[serde(default)]
    pub install_timeout_seconds: Option<u64>,
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub dock_timeout_seconds: Option<u64>,
}

/// One drone as the hubs show it at the end of a rollout.
#[derive(Serialize, Deserialize, Clone, Debug)]
pub struct DeviceRow {
    pub device: String,
    /// The generation of the desired state.
    pub generation: u64,
    pub desired_release: Option<String>,
    pub desired_model: Option<String>,
    pub actual_release: Option<String>,
    pub actual_model: Option<String>,
    /// The drone's own phase: converged · pending · settling · self-rollback · refused · fetch-failed …
    pub state: String,
    pub reason: Option<String>,
    /// Unix time of its last report.
    pub last_seen: f64,
    pub fetched_from: Option<String>,
    /// Held by the compatibility gate: the unmet requirements. Such a drone was not written a desired state.
    #[serde(default)]
    pub held: Option<String>,
}

/// A file of the rollouts folder that is named like a record (`<N>.json`) and cannot be read as one. It stays where
/// it is: rii neither deletes nor repairs it, and its number is taken.
#[derive(Clone, Debug, PartialEq)]
pub struct Unreadable {
    pub n: u32,
    pub file: PathBuf,
    /// Why, in the words of the read or of the JSON parser.
    pub why: String,
}

/// The rollouts folder as it is: the records that read, in order, and the files that did not.
#[derive(Debug, Default)]
pub struct Rollouts {
    pub records: Vec<Record>,
    pub unreadable: Vec<Unreadable>,
    /// The highest number in any file name of the folder.
    top: u32,
}

impl Rollouts {
    /// The number of the next rollout: one above the highest in any file name (a record that cannot be read has
    /// its number there too) or record. Counting only the records that read would hand an unreadable `7.json` to
    /// the next rollout, which would write over it.
    pub fn next_n(&self) -> u32 {
        self.records.iter().map(|r| r.n).fold(self.top, u32::max) + 1
    }
}

/// Reads `rollouts/`. A folder that is not there is a fleet with no rollouts yet; a folder that cannot be read is an
/// error, because the next number would be a guess.
pub fn list_rollouts(fleet: &Fleet) -> Result<Rollouts> {
    let dir = fleet.dir.join("rollouts");
    let entries = match std::fs::read_dir(&dir) {
        Ok(d) => d,
        Err(e) if e.kind() == std::io::ErrorKind::NotFound => return Ok(Rollouts::default()),
        Err(e) => bail!("cannot read the rollouts folder {}: {e}; no rollout is numbered while it cannot be listed", dir.display()),
    };
    let mut out = Rollouts::default();
    for e in entries {
        let path = e
            .with_context(|| format!("cannot list the rollouts folder {}", dir.display()))?
            .path();
        let Some(n) = path
            .file_stem()
            .and_then(|s| s.to_str())
            .and_then(|s| s.parse::<u32>().ok())
            .filter(|_| path.extension().is_some_and(|x| x == "json"))
        else {
            continue;
        };
        out.top = out.top.max(n);
        match std::fs::read_to_string(&path)
            .map_err(|e| e.to_string())
            .and_then(|t| serde_json::from_str::<Record>(&t).map_err(|e| e.to_string()))
        {
            Ok(r) => out.records.push(r),
            Err(why) => out.unreadable.push(Unreadable { n, file: path, why }),
        }
    }
    out.records.sort_by_key(|r| r.n);
    out.unreadable.sort_by_key(|u| u.n);
    Ok(out)
}

pub fn find_twin(given: Option<&Path>) -> PathBuf {
    if let Some(t) = given {
        return t.to_path_buf();
    }
    if let Ok(t) = std::env::var("RII_TWIN") {
        return t.into();
    }
    std::env::current_exe()
        .ok()
        .and_then(|p| p.parent().map(|d| d.join("twin")))
        .filter(|p| p.exists())
        .unwrap_or_else(|| "twin".into())
}

struct Run<'a> {
    fleet: &'a Fleet,
    rec: Record,
    quiet: bool,
    /// Send every drone the bytes itself (the old path), instead of the install command.
    direct: bool,
    /// The compatibility gate: what the release needs of a device, resolved (code rollouts only).
    requires: Option<(rii_proto::Requires, BTreeMap<String, &'static str>)>,
    /// Devices the gate held back, with the exact unmet requirements.
    held: Vec<(String, String)>,
    /// The facts the gate compared the release with (what each drone reported to the hubs, or told about itself with
    /// `--direct`); a drone's record carries the lock's needs of that drone's platform, so it is written from these.
    facts: BTreeMap<String, rii_proto::Facts>,
    /// A model rollout: the model (its manifest and files), which is what `bytes` of the rollout are the manifest of.
    model: Option<rii_proto::model::Bundle>,
}

impl Run<'_> {
    fn say(&mut self, device: &str, what: impl Into<String>) {
        self.step(device, "", what);
    }

    /// A step with its kind; the record so far goes to the disk at once, marked `running`.
    fn step(&mut self, device: &str, kind: &str, what: impl Into<String>) {
        let what = what.into();
        if !self.quiet {
            println!(
                "{:<10} {what}",
                if device.is_empty() { "·" } else { device }
            );
        }
        self.rec.steps.push(Step {
            at: now(),
            device: device.into(),
            what,
            kind: kind.into(),
        });
        let mut live = self.rec.clone();
        live.verdict = "running".into();
        let _ = self.write(&live);
    }

    fn write(&self, rec: &Record) -> Result<()> {
        let dir = self.fleet.dir.join("rollouts");
        std::fs::create_dir_all(&dir)?;
        let path = dir.join(format!("{}.json", rec.n));
        let tmp = path.with_extension("json.part");
        std::fs::write(&tmp, serde_json::to_string_pretty(rec)?)?;
        std::fs::rename(tmp, path)?;
        Ok(())
    }

    fn save(&mut self) -> Result<()> {
        self.rec.finished = now();
        self.write(&self.rec)
    }
}

/// One run of the twin in the pre-flight.
#[derive(Clone, Debug)]
pub struct Scene {
    pub seed: u32,
    /// "canary layout" or the stress wind, e.g. "from NW 5 m/s".
    pub label: String,
    pub stress: bool,
    /// The logic of every drone, e.g. "v3,v2,v2,v2".
    pub fleet: String,
    pub wind: [f64; 2],
    pub gust: f64,
    /// The drones (1-based) whose numbers are held against the bounds.
    pub judged: Vec<usize>,
    /// What the world does besides the wind: lost and late mail, a drone silenced, boats. None of this says how the
    /// candidate is flown (a logic name today, a built binary later): `fleet` is the only place that does.
    pub world: World,
    /// Bounds on numbers that belong to this scene alone (`retake_s`, `boats_found`), not to the `[health]` table.
    pub own: BTreeMap<String, Bound>,
}

/// The world of one scene, besides wind and gusts.
#[derive(Clone, Debug, Default, PartialEq)]
pub struct World {
    /// Share of the messages lost and the delay range, seconds.
    pub mail: Option<(f64, [f64; 2])>,
    /// A drone (1-based) silenced at a second.
    pub kill: Option<(u8, f64)>,
    /// Boats, a detector model file and the light.
    pub boats: Option<(u32, PathBuf, String)>,
}

#[derive(Clone, Debug)]
pub struct SceneResult {
    pub scene: Scene,
    /// The worst value of every bounded number over the judged drones.
    pub numbers: BTreeMap<String, Option<f64>>,
    /// The first judged drone that is red, with its red checks: "drone 3: return_cost_error = …".
    pub red: Option<String>,
}

/// The project as `rii_proto::read_project` reads it, plus ONE source for the twin logic the pre-flight flies: the
/// `logic` of the release's own `brain.toml`, which is what the drones run. A `candidate` in `[tool.rii.preflight]`
/// is redundant; if it is there and differs from `logic`, the release is refused, naming both, before anything is
/// flown or installed. A project without a `brain.toml` keeps the `candidate` it names (a twin run of a logic that
/// is not shipped as a brain is the pre-flight's own business).
pub fn read_release(dir: &std::path::Path) -> Result<rii_proto::Manifest> {
    let mut m = read_project(dir)?;
    if let (Some(pf), Some(rel)) = (m.preflight.as_mut(), m.policy.as_deref()) {
        // A detector model named in the policy is a path from the policy file's folder.
        if let Some(b) = pf
            .boats
            .as_mut()
            .filter(|b| Path::new(&b.model).is_relative())
        {
            b.model = dir
                .join(rel)
                .parent()
                .unwrap_or(dir)
                .join(&b.model)
                .display()
                .to_string();
        }
    }
    let path = dir.join("brain.toml");
    let Ok(text) = std::fs::read_to_string(&path) else {
        return Ok(m);
    };
    let brain: toml::Value =
        toml::from_str(&text).with_context(|| format!("{} is not valid TOML", path.display()))?;
    let Some(logic) = brain.get("logic").and_then(|v| v.as_str()) else {
        return Ok(m);
    };
    if let Some(pf) = m.preflight.as_mut() {
        if let Some(c) = pf.candidate.as_deref().filter(|c| *c != logic) {
            bail!("{}: [tool.rii.preflight] candidate = \"{c}\", but {} says logic = \"{logic}\": the pre-flight must fly the logic the drones run; remove `candidate` (it is taken from brain.toml) or make them equal", dir.join("pixi.toml").display(), path.display());
        }
        pf.candidate = Some(logic.to_string());
    }
    Ok(m)
}

/// The seeds a rollout flies: `seeds` of them from `first_seed` (the policy's held-out range).
pub fn preflight_seeds(pf: &Preflight) -> Vec<u32> {
    let first = pf.first_seed.unwrap_or(1);
    (first..first + pf.seeds.unwrap_or(3).max(1)).collect()
}

/// "1001-1003" or "7".
pub fn seed_range(seeds: &[u32]) -> String {
    match (seeds.first(), seeds.last()) {
        (Some(a), Some(b)) if a != b => format!("{a}-{b}"),
        (Some(a), _) => a.to_string(),
        _ => String::new(),
    }
}

/// The pre-flight's runs for these seeds: on each, the canary layout (the candidate as drone
/// `canary`, the baseline on the rest, in the pre-flight's wind), and — with `[preflight.stress]` —
/// the whole fleet on the candidate under a steady wind from every stress compass point, every drone
/// judged. None when the project names no candidate logic (a model's or a perception project).
pub fn preflight_scenes(
    pf: &Preflight,
    wind: [f64; 2],
    gust: f64,
    seeds: &[u32],
    canary: usize,
    fleet_size: usize,
) -> Option<Vec<Scene>> {
    let (swind, sgust) = pf
        .weather
        .as_ref()
        .map(|w| (w.wind, w.gust))
        .unwrap_or((wind, gust));
    let candidate = pf.candidate.clone()?;
    let baseline = pf.baseline.clone().unwrap_or_else(|| candidate.clone());
    let layout: Vec<&str> = (1..=fleet_size)
        .map(|i| {
            if i == canary {
                candidate.as_str()
            } else {
                baseline.as_str()
            }
        })
        .collect();
    let all = vec![candidate.as_str(); fleet_size].join(",");
    let mut v = Vec::new();
    for &seed in seeds {
        v.push(Scene {
            seed,
            label: "canary layout".into(),
            stress: false,
            fleet: layout.join(","),
            wind,
            gust,
            judged: vec![canary],
            world: World::default(),
            own: BTreeMap::new(),
        });
        if let Some(st) = &pf.stress {
            for (label, w) in st.winds() {
                v.push(Scene {
                    seed,
                    label,
                    stress: true,
                    fleet: all.clone(),
                    wind: w,
                    gust: st.gust(),
                    judged: (1..=fleet_size).collect(),
                    world: World::default(),
                    own: BTreeMap::new(),
                });
            }
        }
        let every =
            |label: &str, world: World, judged: Vec<usize>, own: &BTreeMap<String, Bound>| Scene {
                seed,
                label: label.into(),
                stress: false,
                fleet: all.clone(),
                wind: swind,
                gust: sgust,
                judged,
                world,
                own: own.clone(),
            };
        if let Some(m) = &pf.mail {
            v.push(every(
                &format!(
                    "lost mail {} %, delay {}-{} s",
                    m.loss * 100.0,
                    m.delay[0],
                    m.delay[1]
                ),
                World {
                    mail: Some((m.loss, m.delay)),
                    ..World::default()
                },
                (1..=fleet_size).collect(),
                &m.bounds,
            ));
        }
        if let Some(k) = &pf.kill {
            let judged = (1..=fleet_size)
                .filter(|&d| d != k.drone as usize)
                .collect();
            v.push(every(
                &format!("drone {} silenced at {} s", k.drone, k.at_s),
                World {
                    kill: Some((k.drone, k.at_s)),
                    ..World::default()
                },
                judged,
                &k.bounds,
            ));
        }
        if let Some(b) = &pf.boats {
            let light = b.light.clone().unwrap_or_else(|| "evening".into());
            v.push(every(
                &format!("{} boats, {light} light", b.count),
                World {
                    boats: Some((b.count, PathBuf::from(&b.model), light)),
                    ..World::default()
                },
                (1..=fleet_size).collect(),
                &b.bounds,
            ));
        }
    }
    Some(v)
}

/// The worst value of every bounded number: the highest under a `max`, the lowest under a `min`. A
/// number bounded on both sides gives the value that is the closest to its bound (the one that broke
/// it, when one did).
fn worst_of<'a>(
    maps: impl Iterator<Item = &'a BTreeMap<String, Option<f64>>> + Clone,
    bounds: &BTreeMap<String, Bound>,
) -> BTreeMap<String, Option<f64>> {
    bounds
        .iter()
        .map(|(k, b)| {
            let vals: Vec<f64> = maps
                .clone()
                .filter_map(|m| m.get(k).copied().flatten())
                .collect();
            let (hi, lo) = (
                vals.iter().copied().reduce(f64::max),
                vals.iter().copied().reduce(f64::min),
            );
            let w = match (b.min, b.max) {
                (Some(min), Some(max)) => match (lo, hi) {
                    (Some(lo), Some(hi)) => Some(if max - hi <= lo - min { hi } else { lo }),
                    _ => None,
                },
                (None, Some(_)) => hi,
                _ => lo,
            };
            (k.clone(), w)
        })
        .collect()
}

/// Flies every scene in the twin, several at a time, and holds the judged drones to the bounds.
pub fn fly_scenes(
    twin: &Path,
    site: &Path,
    minutes: f64,
    scenes: &[Scene],
    bounds: &BTreeMap<String, Bound>,
    required: &[String],
) -> Result<Vec<SceneResult>> {
    use std::sync::atomic::{AtomicUsize, Ordering};
    use std::sync::Mutex;
    // One folder per call and worker: two calls in one process (tests, or a UI that starts two) must not remove each other's.
    static CALLS: AtomicUsize = AtomicUsize::new(0);
    let call = CALLS.fetch_add(1, Ordering::SeqCst);
    let next = AtomicUsize::new(0);
    let results: Mutex<Vec<Option<Result<SceneResult>>>> =
        Mutex::new((0..scenes.len()).map(|_| None).collect());
    let workers = std::thread::available_parallelism()
        .map(|n| n.get())
        .unwrap_or(4)
        .clamp(1, 8);
    std::thread::scope(|s| {
        for w in 0..workers {
            let (next, results) = (&next, &results);
            s.spawn(move || {
                let out = std::env::temp_dir()
                    .join(format!("rii-preflight-{}-{call}-{w}", std::process::id()));
                loop {
                    let i = next.fetch_add(1, Ordering::SeqCst);
                    let Some(sc) = scenes.get(i) else { break };
                    let r = fly_one(twin, site, minutes, sc, bounds, required, &out);
                    results.lock().unwrap()[i] = Some(r);
                }
                let _ = std::fs::remove_dir_all(&out);
            });
        }
    });
    results
        .into_inner()
        .unwrap()
        .into_iter()
        .map(|r| r.unwrap_or_else(|| Err(anyhow!("a pre-flight run did not finish"))))
        .collect()
}

fn fly_one(
    twin: &Path,
    site: &Path,
    minutes: f64,
    sc: &Scene,
    bounds: &BTreeMap<String, Bound>,
    required: &[String],
    out: &Path,
) -> Result<SceneResult> {
    let mut o = std::process::Command::new(twin);
    o.arg("--site")
        .arg(site)
        .args(["--fleet", &sc.fleet, "--no-trace", "--out"])
        .arg(out)
        .args([
            "--wind",
            &format!("{},{}", sc.wind[0], sc.wind[1]),
            "--gust",
            &sc.gust.to_string(),
        ])
        .args([
            "--seed",
            &sc.seed.to_string(),
            "--minutes",
            &minutes.to_string(),
        ]);
    let mut cmd = o;
    if let Some((loss, d)) = sc.world.mail {
        cmd.args([
            "--loss",
            &loss.to_string(),
            "--delay",
            &format!("{},{}", d[0], d[1]),
        ]);
    }
    if let Some((id, at)) = sc.world.kill {
        cmd.args(["--kill", &format!("{id}@{at}")]);
    }
    if let Some((n, model, light)) = &sc.world.boats {
        cmd.arg("--detector")
            .arg(model)
            .args(["--light", light, "--boats", &n.to_string()]);
    }
    let o = cmd
        .output()
        .with_context(|| format!("cannot run the twin '{}' (set RII_TWIN)", twin.display()))?;
    if !o.status.success() {
        bail!(
            "the twin failed ({}, seed {}): {}",
            sc.label,
            sc.seed,
            String::from_utf8_lossy(&o.stderr).trim()
        );
    }
    let summary: serde_json::Value =
        serde_json::from_str(&std::fs::read_to_string(out.join("summary.json"))?)?;
    // The scene's own bounds replace the `[health]` ones of the same name.
    let merged: BTreeMap<String, Bound>;
    let bounds = if sc.own.keys().any(|k| bounds.contains_key(k)) {
        merged = bounds
            .iter()
            .map(|(k, b)| (k.clone(), sc.own.get(k).unwrap_or(b).clone()))
            .collect();
        &merged
    } else {
        bounds
    };
    let per_drone: Vec<(usize, BTreeMap<String, Option<f64>>)> = sc
        .judged
        .iter()
        .map(|&d| (d, twin_numbers(&summary, d)))
        .collect();
    let mut red = per_drone.iter().find_map(|(d, n)| {
        evaluate(n, bounds, required)
            .red
            .map(|r| format!("drone {d}: {r}"))
    });
    let mut numbers = worst_of(per_drone.iter().map(|(_, n)| n), bounds);
    // The numbers of the scene as a whole.
    if let Some((_, at)) = sc.world.kill {
        let left = minutes * 60.0 - at;
        numbers.insert(
            "retake_s".into(),
            Some(
                summary["killed_sector_retaken_after_s"]
                    .as_f64()
                    .unwrap_or(left),
            ),
        );
    }
    if sc.world.boats.is_some() {
        let d = &summary["detector"];
        numbers.insert(
            "boats_found".into(),
            d["detected"]
                .as_f64()
                .zip(d["boats"].as_f64())
                .map(|(f, n)| if n > 0.0 { f / n } else { 1.0 }),
        );
    }
    if red.is_none() {
        for (k, b) in sc.own.iter().filter(|(k, _)| !bounds.contains_key(*k)) {
            let v = numbers.get(k).copied().flatten();
            if v.is_none()
                || v.is_some_and(|v| b.max.is_some_and(|m| v > m) || b.min.is_some_and(|m| v < m))
            {
                red = Some(format!(
                    "{k} = {}, bound {}",
                    v.map(|v| format!("{v:.3}"))
                        .unwrap_or_else(|| "missing".into()),
                    match (b.min, b.max) {
                        (Some(m), _) => format!("min {m}"),
                        (_, Some(m)) => format!("max {m}"),
                        _ => "none".into(),
                    }
                ));
            }
        }
    }
    Ok(SceneResult {
        scene: sc.clone(),
        numbers,
        red,
    })
}

/// "1-20", "1,4,7" or "5" → the seeds.
pub fn parse_seeds(s: &str) -> Result<Vec<u32>> {
    let mut v = Vec::new();
    for part in s.split(',').map(str::trim).filter(|p| !p.is_empty()) {
        match part.split_once('-') {
            Some((a, b)) => v.extend(a.trim().parse::<u32>()?..=b.trim().parse::<u32>()?),
            None => v.push(part.parse()?),
        }
    }
    if v.is_empty() {
        bail!("no seeds in '{s}'");
    }
    Ok(v)
}

/// The pre-flight of a code rollout: every scene on seeds 1..=N; one red run stops the rollout.
/// The twin runs are blocking work (child processes, and threads that wait for them), so they go to a
/// thread of their own: whatever else runs on the same runtime keeps going while the twin flies.
async fn preflight(
    run: &mut Run<'_>,
    opts: &RolloutOpts,
    m: &rii_proto::Manifest,
    scenario: &Scenario,
    canary: usize,
    fleet_size: usize,
) -> Result<bool> {
    let Some(pf) = &m.preflight else {
        run.rec.preflight = "not run: the project has no [tool.rii.preflight]".into();
        run.step(
            "",
            "preflight.skipped",
            "pre-flight: skipped, the project has no [tool.rii.preflight]",
        );
        return Ok(true);
    };
    let seeds = preflight_seeds(pf);
    let Some(scenes) =
        preflight_scenes(pf, scenario.wind, scenario.gust, &seeds, canary, fleet_size)
    else {
        run.rec.preflight = "not run: [tool.rii.preflight] names no candidate logic".into();
        run.step(
            "",
            "preflight.skipped",
            "pre-flight: not run, the project names no candidate logic for the twin (not a brain)",
        );
        return Ok(true);
    };
    let stress = scenes
        .iter()
        .filter(|s| s.stress && s.seed == seeds[0])
        .count();
    run.rec.preflight_seeds = seed_range(&seeds);
    let held = if pf.first_seed.is_some() {
        "held out: no bound was chosen on them"
    } else {
        "the default range: not held out"
    };
    run.step(
        "",
        "preflight.start",
        format!(
            "pre-flight in the twin, seeds {} ({held}), {} runs:",
            run.rec.preflight_seeds,
            scenes.len()
        ),
    );
    run.say(
        "",
        format!(
            "  canary layout  fleet {} (the candidate flies as drone {canary}), wind {:?} gust {}",
            scenes[0].fleet, scenario.wind, scenario.gust
        ),
    );
    if let Some(st) = &pf.stress {
        run.say("", format!("  stress         the whole fleet on {} under a steady {} m/s from {stress} compass points, gust {}, every drone judged", pf.candidate.as_deref().unwrap_or("?"), st.speed.unwrap_or(5.0), st.gust()));
    }
    let scenes_own: BTreeMap<String, Bound> = scenes
        .iter()
        .flat_map(|s| s.own.clone())
        .filter(|(k, _)| !m.health.contains_key(k))
        .collect();
    let (twin, site, minutes) = (
        find_twin(opts.twin.as_deref()),
        opts.site.clone(),
        scenario.minutes,
    );
    for sc in scenes
        .iter()
        .filter(|s| s.seed == seeds[0] && !s.stress && s.label != "canary layout")
    {
        run.say("", format!("  scene          {}", sc.label));
    }
    let (bounds, required) = (m.health.clone(), m.require.clone());
    let results = tokio::task::spawn_blocking(move || {
        fly_scenes(&twin, &site, minutes, &scenes, &bounds, &required)
    })
    .await
    .context("the pre-flight task did not finish")??;
    // A number a scene bounds on its own is judged there; the health table's worst is over the other scenes.
    let judged_by_health: Vec<BTreeMap<String, Option<f64>>> = results
        .iter()
        .map(|r| {
            r.numbers
                .iter()
                .filter(|(k, _)| !r.scene.own.contains_key(*k))
                .map(|(k, v)| (k.clone(), *v))
                .collect()
        })
        .collect();
    let worst = worst_of(judged_by_health.iter(), &m.health);
    run.rec.preflight_checks = rii_proto::check_required(&worst, &m.health, &m.require);
    for (k, b) in scenes_own.iter() {
        let vals = results
            .iter()
            .filter_map(|r| r.numbers.get(k).copied().flatten());
        let w = if b.max.is_some() {
            vals.reduce(f64::max)
        } else {
            vals.reduce(f64::min)
        };
        if let Some(w) = w {
            run.rec.preflight_scene_numbers.insert(k.clone(), w);
        }
    }
    let red: Vec<&SceneResult> = results.iter().filter(|r| r.red.is_some()).collect();
    if let Some(first) = red.first() {
        let line = format!(
            "seed {}, {}, {}",
            first.scene.seed,
            first.scene.label,
            first.red.as_deref().unwrap_or("")
        );
        run.rec.preflight = "red".into();
        run.rec.reason = Some(format!("pre-flight in the twin, {line}"));
        run.step(
            "",
            "preflight.red",
            format!(
                "pre-flight RED on {} of {} runs — first: {line}",
                red.len(),
                results.len()
            ),
        );
        for seed in &seeds {
            let labels: Vec<&str> = red
                .iter()
                .filter(|r| r.scene.seed == *seed)
                .map(|r| r.scene.label.as_str())
                .collect();
            if !labels.is_empty() {
                run.say("", format!("  seed {seed}, red: {}", labels.join(" · ")));
            }
        }
        return Ok(false);
    }
    run.rec.preflight = "green".into();
    let mut shown: Vec<String> = run
        .rec
        .preflight_checks
        .iter()
        .filter(|c| c.value.is_some())
        .map(|c| format!("{} {}", c.name, c.value.unwrap()))
        .collect();
    shown.extend(
        run.rec
            .preflight_scene_numbers
            .iter()
            .map(|(k, v)| format!("{k} {v:.3}")),
    );
    run.step(
        "",
        "preflight.green",
        format!(
            "pre-flight green on all {} runs; worst: {}",
            results.len(),
            shown.join(" · ")
        ),
    );
    Ok(true)
}

/// Holds a drone's health report to the project's bounds and says what it found in the record: the red
/// checks, the libraries, the payload's note, and a `health.green` or `health.red` step. Some(why) = red.
fn judge(
    run: &mut Run<'_>,
    d: &Device,
    wi: usize,
    report: Result<Health, String>,
    cfg: &rii_proto::Manifest,
) -> Option<String> {
    let (checks, red) = match &report {
        Ok(h) => {
            let e = evaluate(&h.numbers, &cfg.health, &cfg.require);
            (e.checks, e.red)
        }
        Err(e) => (vec![], Some(e.clone())),
    };
    if wi == 0 && run.rec.canary.as_deref() == Some(d.name.as_str()) {
        run.rec.canary_checks = checks.clone();
    }
    if let Ok(h) = &report {
        if let Some(libs) = Health::libs_line(&h.versions) {
            run.step(
                &d.name,
                "health.libs",
                format!(
                    "the payload runs on {libs}{}",
                    h.env_prefix
                        .as_deref()
                        .map(|p| format!(" ({p})"))
                        .unwrap_or_default()
                ),
            );
        }
        if let Some(note) = h.note_brief() {
            run.step(&d.name, "health.note", format!("the payload says: {note}"));
        }
    }
    for c in checks.iter().filter(|c| c.verdict == Verdict::Red) {
        run.say(&d.name, c.line());
    }
    let skipped: Vec<&str> = checks
        .iter()
        .filter(|c| c.verdict == Verdict::Skipped)
        .map(|c| c.name.as_str())
        .collect();
    if !skipped.is_empty() {
        run.say(
            &d.name,
            format!(
                "skipped (the report has no such number): {}",
                skipped.join(", ")
            ),
        );
    }
    if let Some(why) = red {
        run.step(&d.name, "health.red", format!("health RED — {why}"));
        return Some(why);
    }
    let greens: Vec<String> = checks
        .iter()
        .filter(|c| c.verdict == Verdict::Green)
        .map(|c| {
            format!(
                "{} {}",
                c.name,
                c.value.map(|v| v.to_string()).unwrap_or_default()
            )
        })
        .collect();
    run.step(
        &d.name,
        "health.green",
        format!(
            "health green after sortie {}{}: {}",
            report.as_ref().map(|h| h.sortie).unwrap_or(0),
            if report.as_ref().is_ok_and(|h| h.stub) {
                " (numbers from the stub)"
            } else {
                ""
            },
            greens.join(" · ")
        ),
    );
    None
}

/// Waits until the device is on the pad; returns its state at that moment.
async fn wait_docked(fleet: &Fleet, d: &Device, timeout: u64) -> Result<DeviceState> {
    let until = Instant::now() + Duration::from_secs(timeout);
    loop {
        let s = fleet.state(d).await?;
        if let Some(e) = &s.error {
            bail!("{} reports a broken state: {e}", d.name);
        }
        if s.docked {
            return Ok(s);
        }
        if Instant::now() > until {
            bail!("{} did not dock within {timeout} s", d.name);
        }
        tokio::time::sleep(Duration::from_millis(250)).await;
    }
}

/// Waits for a health report written under the new artifact.
async fn wait_health(
    fleet: &Fleet,
    d: &Device,
    is_model: bool,
    id: &str,
    timeout: u64,
) -> Result<Health> {
    let until = Instant::now() + Duration::from_secs(timeout);
    loop {
        if let Some(h) = fleet.health(d).await? {
            let on = if is_model {
                h.model.as_deref()
            } else {
                h.release.as_deref()
            };
            if on == Some(id) {
                return Ok(h);
            }
        }
        if Instant::now() > until {
            bail!(
                "{} sent no health report under {id} within {timeout} s",
                d.name
            );
        }
        tokio::time::sleep(Duration::from_millis(300)).await;
    }
}

/// The sizes of the waves: what the operator asked for (`--waves`), else the manifest's, else a canary
/// of one. Drones that the sizes do not cover form a last wave. A size of 0 is refused: dropping it
/// quietly turned `--waves 0` into ONE wave over the whole fleet, the canary gone without a word.
pub fn plan_waves(
    asked: Option<&[usize]>,
    manifest: Option<&[usize]>,
    drones: usize,
) -> Result<Vec<usize>> {
    let mut waves = asked
        .or(manifest)
        .map(<[usize]>::to_vec)
        .unwrap_or_else(|| vec![1]);
    if waves.is_empty() {
        bail!("no waves: name the size of at least the first one, e.g. --waves 1,3 (the canary, then the rest)");
    }
    if waves.contains(&0) {
        bail!("a wave of 0 drones is not a wave ({waves:?}): every size must be at least 1, e.g. --waves 1,3 (the canary, then the rest)");
    }
    let planned: usize = waves.iter().sum();
    if planned < drones {
        waves.push(drones - planned);
    }
    Ok(waves)
}

pub async fn rollout(fleet: &Fleet, opts: &RolloutOpts) -> Result<Record> {
    // The number comes first: from here on the rollout leaves a record whichever way it ends. An error before the
    // first wave (a project that cannot be read, a fleet with no drones, a wave plan that is refused) is written into
    // the record as `failed`, with its reason, and is still returned as the error it is. Only a rollouts folder that
    // cannot be read stops it earlier: without it there is no telling which number is free.
    let n = list_rollouts(fleet)?.next_n();
    let rec = Record {
        n,
        kind: if opts.model.is_some() {
            "model"
        } else {
            "code"
        }
        .into(),
        artifact: String::new(),
        project: opts.payload.display().to_string(),
        started: now(),
        finished: 0.0,
        waves: vec![],
        preflight: String::new(),
        preflight_checks: vec![],
        preflight_seeds: String::new(),
        preflight_scene_numbers: BTreeMap::new(),
        steps: vec![],
        verdict: "failed".into(),
        reason: None,
        canary: None,
        canary_checks: vec![],
        devices: vec![],
        sortie_timeout_seconds: None,
        install_timeout_seconds: None,
        dock_timeout_seconds: None,
    };
    let mut run = Run {
        fleet,
        rec,
        quiet: opts.quiet,
        direct: opts.direct,
        requires: None,
        held: vec![],
        facts: BTreeMap::new(),
        model: None,
    };
    let ended = rollout_run(&mut run, opts).await;
    match ended {
        Ok(()) => Ok(run.rec),
        Err(e) => {
            // A rollout that did not get to say how it ended (`finished` is set by the save that says it).
            if run.rec.finished == 0.0 {
                run.rec.verdict = "failed".into();
                run.rec.reason = Some(format!("{e:#}"));
                run.step("", "rollout.failed", format!("FAILED — {e:#}"));
                if let Err(w) = run.save() {
                    return Err(anyhow!(
                        "{e:#} (and the record rollouts/{n}.json could not be written: {w:#})"
                    ));
                }
            }
            Err(e)
        }
    }
}

/// The rollout itself, on the record that `rollout` has opened: what becomes known (the artifact, the waves, the
/// timeouts) is put into it as it does. An error that is returned has not been recorded yet.
async fn rollout_run(run: &mut Run<'_>, opts: &RolloutOpts) -> Result<()> {
    let fleet = run.fleet;
    let n = run.rec.n;
    let mut cfg = read_release(&opts.payload)?;
    let drones = fleet.drones();
    if drones.is_empty() {
        bail!("the fleet has no drones");
    }
    let is_model = opts.model.is_some();
    // A model is judged on what it does to the detector. The project's `require` lists what a code rollout must
    // report, and a code rollout flies no detector, so it does not name false_alarms: for a model rollout the number
    // is required too wherever the project bounds it. A canary that says nothing about false alarms is not green.
    if is_model
        && cfg.health.contains_key("false_alarms")
        && !cfg.require.iter().any(|n| n == "false_alarms")
    {
        cfg.require.push("false_alarms".into());
    }
    let (bytes, id) = match &opts.model {
        Some(path) => {
            // The path is the model's manifest; the network and the golden frames are the files it names, next to it, and each
            // must hash to what the manifest says before anything is sent.
            let b = rii_proto::model::Bundle::load(path)?;
            let out = (b.manifest_bytes.clone(), b.id());
            fleet.pin_model(&b)?;
            run.model = Some(b);
            out
        }
        None => {
            let (b, id) = pack(&opts.payload)?;
            // The id is the first 16 characters of the hash; what is signed and fetched is the whole hash.
            fleet.pin(&id, &rii_proto::sha256_hex(&b))?;
            (b, id)
        }
    };
    let waves = plan_waves(opts.waves.as_deref(), cfg.waves.as_deref(), drones.len())?;
    run.rec.artifact = id.clone();
    run.rec.waves = waves.clone();
    run.rec.sortie_timeout_seconds = cfg.sortie_timeout_seconds;
    run.rec.install_timeout_seconds = cfg.install_timeout_seconds;
    run.rec.dock_timeout_seconds = cfg.dock_timeout_seconds;
    // What the release needs of a device (code only: a model does not change the environment). A
    // project that cannot be read for it is an error before anything happens.
    run.requires = if is_model {
        None
    } else {
        Some(rii_proto::facts::requirements(
            &opts.payload,
            &cfg.requires.clone().unwrap_or_default(),
            cfg.environment.as_deref(),
        )?)
    }
    .filter(|(r, _)| !r.is_empty());
    run.step(
        "",
        "rollout.start",
        format!(
            "rollout {n}: {} {id}, waves {waves:?}",
            if is_model { "model" } else { "code" }
        ),
    );

    let pf = cfg.preflight.clone().unwrap_or_default();
    let mut scenario = Scenario {
        wind: opts.wind.or(pf.wind).unwrap_or([0.0, 0.0]),
        gust: opts.gust.or(pf.gust).unwrap_or(0.0),
        seed: 1,
        minutes: pf.minutes.unwrap_or(30.0),
        peers: String::new(),
        // Only a model rollout flies boats. A code rollout keeps the world of its pre-flight (no
        // boats), so the canary judges the code alone: one thing changes per rollout.
        light: if is_model {
            opts.light
                .clone()
                .or(pf.light)
                .unwrap_or_else(|| "day".into())
        } else {
            String::new()
        },
    };

    if is_model {
        run.rec.preflight =
            "not run: a model goes straight to the canary, which flies it in the twin".into();
        run.step(
            "",
            "preflight.skipped",
            format!(
                "pre-flight: none for a model; the canary flies it in the twin ({} light)",
                scenario.light
            ),
        );
    } else if opts.skip_preflight {
        run.rec.preflight = "not run: --skip-preflight".into();
        run.step("", "preflight.skipped", "pre-flight: skipped on request");
    } else {
        // The candidate flies in the place of the drone that will be the canary.
        let canary = if opts.direct {
            drones[0]
        } else {
            expected_canary(fleet, &drones, &id).await
        };
        // An error here is returned and recorded as `failed` by `rollout`: the record does not stay `running`.
        if !preflight(
            run,
            opts,
            &cfg,
            &scenario,
            canary.index.max(1) as usize,
            drones.len(),
        )
        .await?
        {
            run.rec.verdict = "red-preflight".into();
            run.step(
                "",
                "rollout.not_started",
                "the rollout did not start; no device was touched",
            );
            run.save()?;
            return Ok(());
        }
    }

    let plan = Plan {
        drones: &drones,
        cfg: &cfg,
        waves: &waves,
        is_model,
        bytes: &bytes,
        id: &id,
    };
    let outcome = waves_loop(run, &plan, &mut scenario).await;
    if let Err(e) = outcome {
        run.rec.verdict = "failed".into();
        run.rec.reason = Some(format!("{e:#}"));
        run.step("", "rollout.failed", format!("FAILED — {e:#}"));
    }
    if !opts.direct {
        snapshot(run, &drones).await;
    }
    run.save()
}

/// The artifact to one drone: the install command (it fetches from its hub), or with --direct the bytes.
async fn deliver(
    run: &Run<'_>,
    d: &Device,
    is_model: bool,
    bytes: &[u8],
    id: &str,
) -> Result<DeviceState> {
    if run.direct {
        if is_model {
            run.fleet
                .send_model(
                    d,
                    run.model.as_ref().expect("a model rollout has its model"),
                )
                .await
        } else {
            run.fleet.send_release(d, bytes, id, true).await
        }
    } else {
        run.fleet.install(d, is_model, id).await
    }
}

/// Where the drone got the artifact from, when it fetched it: a step of the record.
fn note_fetch(run: &mut Run<'_>, d: &Device, s: &DeviceState) {
    if let Some(f) = &s.last_fetch {
        let skipped = if f.skipped.is_empty() {
            String::new()
        } else {
            format!(" — skipped: {}", f.skipped.join("; "))
        };
        run.step(
            &d.name,
            "release.fetch",
            format!(
                "fetched {} from {} ({} bytes, {} ms){skipped}",
                f.artifact, f.hub, f.bytes, f.ms
            ),
        );
    }
}

/// A drone the rollout may have changed, and what it ran before: the way back for `roll_back`.
struct Touched<'a> {
    d: &'a Device,
    release: Option<String>,
    model: Option<String>,
}

/// What a rollout sends and to whom, which `waves_loop` and the two functions it calls on need alike.
#[derive(Clone, Copy)]
struct Plan<'p, 'a> {
    drones: &'p [&'a Device],
    cfg: &'p rii_proto::Manifest,
    waves: &'p [usize],
    is_model: bool,
    bytes: &'p [u8],
    id: &'p str,
}

async fn waves_loop(run: &mut Run<'_>, plan: &Plan<'_, '_>, scenario: &mut Scenario) -> Result<()> {
    let Plan { cfg, is_model, .. } = *plan;
    let sortie_timeout = cfg.sortie_timeout_seconds.unwrap_or(90);
    let mut touched: Vec<Touched> = Vec::new();
    let done = if run.direct {
        waves_inner(run, plan, scenario, &mut touched).await
    } else {
        waves_pull(run, plan, scenario, &mut touched).await
    };
    let Err(e) = done else { return Ok(()) };
    // An error (a lost connection, a timeout, a refusal) in the middle of the waves must not leave a
    // mixed fleet behind: every drone the rollout may have changed goes back to what it ran before.
    if touched.is_empty() {
        return Err(e);
    }
    let why = format!("{e:#}");
    run.step(
        "",
        "rollout.error",
        format!(
            "error in the middle of the rollout — {}; rolling back the {} drone(s) already touched",
            why.lines().next().unwrap_or(""),
            touched.len()
        ),
    );
    let problems = if run.direct {
        roll_back(run, &touched, is_model, sortie_timeout).await
    } else {
        roll_back_pull(run, &touched, is_model, cfg, scenario).await
    };
    finish_rolled_back(
        run,
        &format!("error: {}", why.lines().next().unwrap_or("")),
        &problems,
    );
    Ok(())
}

/// The verdict after a rollback: `rolled-back` only when every touched drone was seen back on what it
/// ran before; otherwise `failed`, with the reason naming each drone that is not, and where it is.
fn finish_rolled_back(run: &mut Run<'_>, reason: &str, problems: &[String]) {
    if problems.is_empty() {
        run.rec.verdict = "rolled-back".into();
        run.rec.reason = Some(reason.to_string());
        run.step("", "rollout.stopped", "stopped; the rest was not touched");
    } else {
        run.rec.verdict = "failed".into();
        run.rec.reason = Some(format!(
            "{reason} — ROLLBACK INCOMPLETE: {}",
            problems.join("; ")
        ));
        run.step(
            "",
            "rollout.failed",
            format!(
                "FAILED — the rollback is incomplete, the fleet may be mixed: {}",
                problems.join("; ")
            ),
        );
    }
}

/// The artifact goes to each hub once; the drones fetch it from there. With --direct the hubs only keep
/// a copy, and every drone is sent the bytes itself.
async fn store_artifact(run: &mut Run<'_>, is_model: bool, bytes: &[u8], id: &str) -> Result<()> {
    let fleet = run.fleet;
    let hubs: Vec<&Device> = fleet
        .devices
        .iter()
        .filter(|d| d.kind == Kind::Hub)
        .collect();
    if hubs.is_empty() && !run.direct {
        bail!("the fleet has no hubs for the drones to fetch from; add a hub to the fleet file or roll out with --direct");
    }
    let mut stored = 0;
    for hub in hubs {
        let r = if is_model {
            fleet
                .cache_model(
                    hub,
                    run.model.as_ref().expect("a model rollout has its model"),
                )
                .await
        } else {
            fleet.send_release(hub, bytes, id, false).await
        };
        match r {
            Ok(s) => {
                stored += 1;
                let held = s
                    .cache
                    .map(|c| {
                        format!(
                            " (it holds {} release(s), {} model(s), {} bytes)",
                            c.releases, c.models, c.bytes
                        )
                    })
                    .unwrap_or_default();
                run.step(
                    &hub.name,
                    "hub.cached",
                    format!(
                        "{} stored in the hub's cache{held}",
                        if is_model { "model" } else { "release" }
                    ),
                );
            }
            Err(e) => run.step(
                &hub.name,
                "hub.failed",
                format!(
                    "could not store the {} ({e:#}); going on without this hub",
                    if is_model { "model" } else { "release" }
                ),
            ),
        }
    }
    if stored == 0 && !run.direct {
        bail!("no hub took the artifact, so no drone could fetch it; nothing was touched (or use --direct)");
    }
    Ok(())
}

async fn waves_inner<'a>(
    run: &mut Run<'_>,
    plan: &Plan<'_, 'a>,
    scenario: &mut Scenario,
    updated: &mut Vec<Touched<'a>>,
) -> Result<()> {
    let Plan {
        drones,
        cfg,
        waves,
        is_model,
        bytes,
        id,
    } = *plan;
    let fleet = run.fleet;
    let dock_timeout = cfg.dock_timeout_seconds.unwrap_or(60);
    let sortie_timeout = cfg.sortie_timeout_seconds.unwrap_or(90);
    let baseline = cfg
        .preflight
        .as_ref()
        .and_then(|p| p.baseline.clone())
        .unwrap_or_default();

    // The compatibility gate, as on the pull path: before the artifact is stored or any drone is touched.
    let eligible = match gate::apply(run, drones).await {
        gate::Outcome::Abort => return Ok(()),
        gate::Outcome::Go(e) => e,
    };
    let drones: &[&'a Device] = &eligible;
    let mut has_old = false;
    for d in drones {
        if let Ok(st) = run.fleet.state(d).await {
            has_old |= if is_model {
                st.model.is_some()
            } else {
                st.release.is_some()
            };
        }
    }
    let resolved = resolve_relative(run, cfg, drones, is_model, id, has_old).await?;
    let cfg = &resolved;

    store_artifact(run, is_model, bytes, id).await?;

    // The canary is the first drone of the fleet; the pre-flight flew the candidate in its place.
    let mut queue = drones.iter().copied();

    for (wi, size) in waves.iter().enumerate() {
        let wave: Vec<&Device> = queue.by_ref().take(*size).collect();
        if wave.is_empty() {
            break;
        }
        run.step(
            "",
            "wave.start",
            format!(
                "wave {} of {}: {}",
                wi + 1,
                waves.len(),
                wave.iter()
                    .map(|d| d.name.as_str())
                    .collect::<Vec<_>>()
                    .join(", ")
            ),
        );
        if wi == 0 {
            run.rec.canary = wave.first().map(|d| d.name.clone());
        }
        for d in &wave {
            let before = wait_docked(fleet, d, dock_timeout).await?;
            let t = Touched {
                d,
                release: before.release.clone(),
                model: before.model.clone(),
            };
            if is_model {
                // The weather and the light the model is judged in; the peers fly what they fly.
                scenario.peers = String::new();
                fleet.put_scenario(d, scenario).await?;
                // From here on the drone may have changed, even if the answer never arrives.
                updated.push(t);
                match deliver(run, d, true, bytes, id).await {
                    Ok(s) => {
                        note_fetch(run, d, &s);
                        run.step(
                            &d.name,
                            "device.updated",
                            format!("on the pad → model {id}"),
                        );
                    }
                    Err(e) => {
                        // The drone's ground checks (the model's manifest, its files, its compatibility with the payload) said no.
                        let why = format!("the update was refused: {e:#}");
                        run.step(
                            &d.name,
                            "device.refused",
                            format!("update RED — {}", why.lines().next().unwrap_or("")),
                        );
                        let problems = roll_back(run, updated, is_model, sortie_timeout).await;
                        finish_rolled_back(
                            run,
                            &format!("{} (wave {}): {}", d.name, wi + 1, refusal_reason(&why)),
                            &problems,
                        );
                        return Ok(());
                    }
                }
            } else {
                // The stub needs to know what its peers fly: the baseline while it is the canary.
                scenario.peers = if wi == 0 {
                    baseline.clone()
                } else {
                    String::new()
                };
                fleet.put_scenario(d, scenario).await?;
                updated.push(t);
                match deliver(run, d, false, bytes, id).await {
                    Ok(s) => {
                        note_fetch(run, d, &s);
                        run.step(
                            &d.name,
                            "device.updated",
                            format!(
                                "on the pad → release {id} started (environment: {})",
                                s.env.unwrap_or_default()
                            ),
                        );
                    }
                    Err(e) => {
                        // A refused update is as red as a bad sortie. The agent keeps the old payload
                        // running when the environment is refused; if it switched anyway, it goes back
                        // too (rolling back a drone that never left is a no-op).
                        let why = format!("the update was refused: {e:#}");
                        run.step(
                            &d.name,
                            "device.refused",
                            format!("update RED — {}", why.lines().next().unwrap_or("")),
                        );
                        for l in why.lines().skip(1) {
                            run.say(&d.name, format!("  {l}"));
                        }
                        let problems = roll_back(run, updated, is_model, sortie_timeout).await;
                        finish_rolled_back(
                            run,
                            &format!("{} (wave {}): {}", d.name, wi + 1, refusal_reason(&why)),
                            &problems,
                        );
                        return Ok(());
                    }
                }
            }
        }
        // One sortie of every drone of the wave under the new artifact, then its numbers.
        for d in &wave {
            let report = wait_health(fleet, d, is_model, id, sortie_timeout)
                .await
                .map_err(|e| format!("{e:#}"));
            if let Some(why) = judge(run, d, wi, report, cfg) {
                let problems = roll_back(run, updated, is_model, sortie_timeout).await;
                finish_rolled_back(
                    run,
                    &format!("{} (wave {}): {why}", d.name, wi + 1),
                    &problems,
                );
                return Ok(());
            }
        }
    }
    if !is_model {
        scenario.peers = String::new();
        for d in drones {
            fleet.put_scenario(d, scenario).await?;
        }
    }
    if run.held.is_empty() {
        run.rec.verdict = "green".into();
        run.step(
            "",
            "rollout.green",
            "rollout green: the whole fleet is on the new artifact",
        );
    } else {
        let held = run
            .held
            .iter()
            .map(|(d, w)| format!("{d}: {w}"))
            .collect::<Vec<_>>()
            .join(" | ");
        run.rec.verdict = "partial".into();
        run.rec.reason = Some(format!("every drone that may run it is green; HELD, will not be updated until the device or the release changes: {held}"));
        run.step(
            "",
            "rollout.partial",
            format!("rollout PARTIAL: HELD: {held}"),
        );
    }
    Ok(())
}

// ───────────────────────── the pull path: waves through the hubs ─────────────────────────

/// The longest a drone may report `installing`: its own limit on `pixi`, and a margin for the fetch.
fn install_limit(cfg: &rii_proto::Manifest) -> u64 {
    cfg.install_timeout_seconds
        .unwrap_or(rii_proto::INSTALL_TIMEOUT_SECONDS)
        .saturating_add(60)
}

/// The first line of a drone's refusal, for the verdict's reason. A refusal on compatibility says so in the words that tell it from a red
/// health check: the drone refused before it switched, so nothing flew.
fn refusal_reason(why: &str) -> String {
    let first = why.lines().next().unwrap_or("");
    match first.find("REFUSED (compatibility)") {
        Some(i) => format!("refused on the ground, nothing flew: {}", &first[i..]),
        None => first.to_string(),
    }
}

/// How a wait for a drone's report ended.
enum Reached {
    /// The drone has acted on the generation and its report is what was waited for.
    Done(Box<Report>),
    /// The drone refused the update (its environment could not be prepared).
    Refused(String),
    /// The drone switched, judged its own health, and went back by itself.
    SelfRolledBack(String),
    /// The drone's own compatibility check refused the record.
    Held(String),
    /// Not on the pad (airborne or away) for the whole docking wait: it will do it when it docks.
    Deferred(String),
    TimedOut(String),
}

/// The three limits of [`wait_reached`], in seconds.
#[derive(Clone, Copy)]
struct Waits {
    /// How long the report may take once the drone has acted on the generation.
    timeout: u64,
    /// How long a drone may stay airborne or silent before it is `Deferred`.
    dock_wait: u64,
    /// How long a pixi install may take.
    install_limit: u64,
}

/// Waits (through the hubs only) until the newest report of `d` says it has acted on `generation` and
/// `ok` holds for it. A drone that is airborne or silent for `dock_wait` seconds is `Deferred`, not
/// failed: the desired state stays on the hubs and it makes it so when it docks. `awaited` names what `ok`
/// looks for. A device can call the generation converged while `ok` still fails (it is on the release, but
/// its payload does not run, so there is no health report): the timeout then says that `awaited` was not
/// seen, not that the device "did not converge".
async fn wait_reached(
    fleet: &Fleet,
    d: &Device,
    generation: u64,
    waits: Waits,
    awaited: &str,
    ok: impl Fn(&Report) -> bool,
) -> Reached {
    let Waits {
        timeout,
        dock_wait,
        install_limit,
    } = waits;
    let t0 = Instant::now();
    let mut docked_and_fresh = false;
    // The device said "converged" for this generation, and `ok` did not hold for that report.
    let mut converged_without = false;
    // Time the drone said it was installing: it has its own limit and is not part of `timeout`.
    let (mut installing, mut looked) = (Duration::ZERO, t0);
    let mut last = String::from("no report from it yet");
    loop {
        let mut busy = false;
        if let Some(r) = fleet.report_of(&d.name).await {
            let fresh = now() - r.at <= fleet.presence_window as f64;
            docked_and_fresh |= fresh && (r.docked || !r.running);
            busy = fresh && r.state == "installing";
            let health = match &r.health {
                Some(h) => format!(
                    "health report from release {}, model {}",
                    h.release.as_deref().unwrap_or("—"),
                    h.model.as_deref().unwrap_or("none")
                ),
                None => "no health report from what it runs".to_string(),
            };
            last = format!(
                "its last report says {} (generation {} of {} seen, release {}, {}, payload {}, {health})",
                r.state,
                r.generation,
                r.seen_generation,
                r.release.as_deref().unwrap_or("—"),
                // A payload that is not running is not known to have landed: "airborne" would be a guess.
                if r.docked { "docked" } else if r.running { "airborne" } else { "not docked" },
                if r.running { "running" } else { "not running" }
            );
            converged_without = r.generation >= generation && r.state == "converged" && !ok(&r);
            if r.generation >= generation {
                match r.state.as_str() {
                    "refused" => return Reached::Refused(r.reason.unwrap_or_default()),
                    "self-rollback" => {
                        return Reached::SelfRolledBack(r.reason.unwrap_or_default())
                    }
                    "held" => return Reached::Held(r.reason.unwrap_or_default()),
                    "converged" if ok(&r) => return Reached::Done(Box::new(r)),
                    _ => {}
                }
            }
        }
        let since = looked.elapsed();
        looked = Instant::now();
        if busy {
            installing += since;
        }
        let waited = t0.elapsed().saturating_sub(installing);
        if installing >= Duration::from_secs(install_limit) {
            return Reached::TimedOut(format!(
                "{} was still installing after {install_limit} s — {last}",
                d.name
            ));
        }
        if !docked_and_fresh && waited >= Duration::from_secs(dock_wait) {
            return Reached::Deferred(format!("it did not dock within {dock_wait} s ({last})"));
        }
        if waited >= Duration::from_secs(timeout) {
            return Reached::TimedOut(if converged_without {
                format!("{} reports generation {generation} as converged, but {awaited} was not seen within {timeout} s — {last}", d.name)
            } else {
                format!(
                    "{} did not converge on generation {generation} within {timeout} s — {last}",
                    d.name
                )
            });
        }
        tokio::time::sleep(Duration::from_millis(250)).await;
    }
}

/// What a drone runs now, for the way back: its desired state if the hubs hold one (a rollout may not
/// have reached it yet), else what it reports. Waits a few seconds for the first report; a drone no hub
/// has heard from cannot be rolled back, so it must not be rolled out to.
async fn baseline_of(fleet: &Fleet, d: &Device) -> Result<(Option<String>, Option<String>)> {
    let until = Instant::now() + Duration::from_secs(10);
    loop {
        let (des, _) = fleet.desired_of(&d.name).await;
        let rep = fleet.report_of(&d.name).await;
        let release = des
            .as_ref()
            .and_then(|x| x.release.clone())
            .or_else(|| rep.as_ref().and_then(|r| r.release.clone()));
        if release.is_some() {
            let model = des
                .as_ref()
                .and_then(|x| x.model.clone())
                .or_else(|| rep.as_ref().and_then(|r| r.model.clone()));
            // The way back is written with the whole hash of what the drone runs: from the operator's record or the
            // device's own report. An id that the rollout's own artifact shares with another archive stops it here.
            let sha_of = |id: &Option<String>,
                          d_id: Option<&String>,
                          d_sha: Option<&String>,
                          r_id: Option<&String>,
                          r_sha: Option<&String>|
             -> Option<String> {
                let id = id.as_ref()?;
                if d_id == Some(id) {
                    d_sha.cloned()
                } else if r_id == Some(id) {
                    r_sha.cloned()
                } else {
                    None
                }
            };
            let rs = sha_of(
                &release,
                des.as_ref().and_then(|x| x.release.as_ref()),
                des.as_ref().and_then(|x| x.release_sha256.as_ref()),
                rep.as_ref().and_then(|r| r.release.as_ref()),
                rep.as_ref().and_then(|r| r.release_sha256.as_ref()),
            );
            if let (Some(id), Some(sha)) = (&release, rs) {
                fleet
                    .pin(id, &sha)
                    .with_context(|| format!("{}: the release it runs", d.name))?;
            }
            let ms = sha_of(
                &model,
                des.as_ref().and_then(|x| x.model.as_ref()),
                des.as_ref().and_then(|x| x.model_sha256.as_ref()),
                rep.as_ref().and_then(|r| r.model.as_ref()),
                rep.as_ref().and_then(|r| r.model_sha256.as_ref()),
            );
            if let (Some(id), Some(sha)) = (&model, ms) {
                fleet
                    .pin(id, &sha)
                    .with_context(|| format!("{}: the model it runs", d.name))?;
            }
            return Ok((release, model));
        }
        if Instant::now() > until {
            if rep.is_some() {
                bail!("{}: it runs no release yet, so there is nothing to roll back to. Put a first release on the fleet (the set-up step: brain v1 on every drone), then roll out. Nothing was touched", d.name);
            }
            bail!("{}: no hub knows what it runs (no report, no desired state); is its agent up with --hub, and has it a release? Nothing was touched (or use --direct)", d.name);
        }
        tokio::time::sleep(Duration::from_millis(250)).await;
    }
}

/// Whether a drone already runs what the rollout would put on it: its newest report is fresh and says it is settled
/// (`converged`, or `idle` when no hub holds a record for it) on exactly the release and model the hubs mean it to
/// run (`before`), and the artifact is one of the two. A record written for such a drone changes nothing on it: the
/// agent says "already on the desired release and model" and keeps the payload running, so the health it reports is
/// from a sortie flown before this rollout's scenario. A model rollout reads that health as the new model's, and a
/// number the old scenario did not fly (false alarms, in a code rollout's world with no boats) is missing from it.
async fn already_runs(
    fleet: &Fleet,
    d: &Device,
    is_model: bool,
    id: &str,
    before: &(Option<String>, Option<String>),
) -> bool {
    let Some(r) = fleet.report_of(&d.name).await else {
        return false;
    };
    let fresh = now() - r.at <= fleet.presence_window as f64;
    let artifact = if is_model { &before.1 } else { &before.0 };
    // The whole hash too: another archive with the same 16 characters is not the same release.
    let sha = if is_model {
        &r.model_sha256
    } else {
        &r.release_sha256
    };
    let same = fleet.pinned(id).is_none_or(|p| sha.as_ref() == Some(&p));
    fresh
        && matches!(r.state.as_str(), "converged" | "idle")
        && r.release == before.0
        && r.model == before.1
        && artifact.as_deref() == Some(id)
        && same
}

/// The canary of a code rollout through the hubs, before anything is written: the first drone that does not
/// already run the release (the waves skip the others), else the first drone. Reads the hubs, writes nothing.
async fn expected_canary<'a>(fleet: &Fleet, drones: &[&'a Device], id: &str) -> &'a Device {
    let (desired, reports) = fleet.pull_view().await;
    for d in drones {
        let (des, rep) = (desired.get(&d.name), reports.get(&d.name));
        let release = des
            .and_then(|x| x.release.clone())
            .or_else(|| rep.and_then(|r| r.release.clone()));
        let model = des
            .and_then(|x| x.model.clone())
            .or_else(|| rep.and_then(|r| r.model.clone()));
        if !already_runs(fleet, d, false, id, &(release, model)).await {
            return d;
        }
    }
    drones[0]
}

/// A payload whose health is measured by timing (perception) is checked one device at a time: the
/// pixi install and the start-up of the next device would otherwise run in the same minutes as the
/// measurement of the one before, and `model_latency_ms` would go red for a reason that is not the release's.
fn measures_latency(cfg: &rii_proto::Manifest) -> bool {
    cfg.require.iter().any(|r| r == "model_latency_ms")
}

/// The relative bounds (`[relative]` in the policy) made absolute for this rollout, before anything is written: the
/// number of each is read from the drones that are about to be updated, which still run the old release and report
/// it on the same machine in the same minutes; the median of those readings times `max_ratio` is the limit, and the
/// stricter of it and the bound's own `max` is what the canary and the drones' own gate are held to. With no reading
/// (the old release does not report the number, as when the fleet ran a brain before the first perception release)
/// there is nothing to be relative to: only the bound's own `max` applies, and the record says so.
async fn resolve_relative(
    run: &mut Run<'_>,
    cfg: &rii_proto::Manifest,
    old: &[&Device],
    is_model: bool,
    id: &str,
    has_old: bool,
) -> Result<rii_proto::Manifest> {
    let mut out = cfg.clone();
    if cfg.relative.iter().all(|(n, _)| !cfg.require.contains(n)) {
        return Ok(out);
    }
    // A first install has no old release to be relative to: the bound does not apply, and the record says so.
    if !has_old {
        for (name, _) in cfg.relative.iter().filter(|(n, _)| cfg.require.contains(n)) {
            run.step("", "health.relative", format!("{name}: no old release on the drones (a first install): the relative bound does not apply; only the bound's own max applies"));
        }
        return Ok(out);
    }
    // A drone's health reaches the hubs (or answers a direct GET) a moment after it is up, and on a loaded machine that moment
    // is long: a reading taken once would miss a drone that is simply late, and the median would silently rest on fewer
    // drones (or on none, "no baseline"). So the readings are collected until every drone that is about to be updated has
    // reported its health, for at most WAIT; a drone that has not by then is left out, as before.
    const WAIT: Duration = Duration::from_secs(15);
    let until = Instant::now() + WAIT;
    let mut seen: Vec<(String, Health)>;
    loop {
        seen = vec![];
        if run.direct {
            for d in old {
                if let Ok(Some(h)) = run.fleet.health(d).await {
                    seen.push((d.name.clone(), h));
                }
            }
        } else {
            let (_, reports) = run.fleet.pull_view().await;
            for d in old {
                if let Some(h) = reports.get(&d.name).and_then(|r| r.health.clone()) {
                    seen.push((d.name.clone(), h));
                }
            }
        }
        if seen.len() >= old.len() || Instant::now() >= until {
            break;
        }
        tokio::time::sleep(Duration::from_millis(200)).await;
    }
    // Fail closed: the old release is there, and not one drone gave a reading of it within the wait. The relative bound
    // cannot be made, and a gate that is silently not applied is not a gate: the rollout stops before the first wave.
    if seen.is_empty() && !old.is_empty() {
        bail!("no baseline for the relative bound: the drones run an old release, but none of {} reported its health within {} s, so the relative limit could not be made; nothing was changed", old.iter().map(|d| d.name.as_str()).collect::<Vec<_>>().join(", "), WAIT.as_secs());
    }
    let left_out: Vec<&str> = old
        .iter()
        .filter(|d| !seen.iter().any(|(n, _)| *n == d.name))
        .map(|d| d.name.as_str())
        .collect();
    if !left_out.is_empty() {
        run.step(
            "",
            "health.relative",
            format!(
                "left out of the baseline (no health within {} s): {}",
                WAIT.as_secs(),
                left_out.join(", ")
            ),
        );
    }
    for (name, rel) in cfg.relative.iter().filter(|(n, _)| cfg.require.contains(n)) {
        let mut v: Vec<(String, f64)> = seen
            .iter()
            .filter(|(_, h)| {
                if is_model {
                    h.model.as_deref() != Some(id)
                } else {
                    h.release.as_deref() != Some(id)
                }
            })
            .filter_map(|(d, h)| {
                h.numbers
                    .get(name)
                    .copied()
                    .flatten()
                    .filter(|x| x.is_finite() && *x > 0.0 && *x >= rel.min_baseline.unwrap_or(0.0))
                    .map(|x| (d.clone(), x))
            })
            .collect();
        if v.is_empty() {
            run.step("", "health.relative", format!("{name}: no baseline: the relative bound was not applied (no drone on the old release reports it{}); only the bound's own max applies", rel.min_baseline.map(|m| format!(" at {m} or more")).unwrap_or_default()));
            continue;
        }
        v.sort_by(|a, b| a.1.total_cmp(&b.1));
        let median = if v.len() % 2 == 1 {
            v[v.len() / 2].1
        } else {
            (v[v.len() / 2 - 1].1 + v[v.len() / 2].1) / 2.0
        };
        let limit = rel.max_ratio * median;
        let b = out.health.entry(name.clone()).or_default();
        b.max = Some(b.max.map_or(limit, |m| m.min(limit)));
        let who: Vec<String> = v.iter().map(|(d, x)| format!("{d} {x}")).collect();
        run.step("", "health.relative", format!("{name}: the old release reads {} (median {median}); at most {}x that = {limit:.4} is allowed{}", who.join(", "), rel.max_ratio, if b.max != Some(limit) { format!(", the bound's own max {} is stricter", b.max.unwrap_or(limit)) } else { String::new() }));
    }
    Ok(out)
}

/// The record of what the hubs say about each drone, at the end of a rollout.
async fn snapshot(run: &mut Run<'_>, drones: &[&Device]) {
    // The last write of a rollout (the scenario reset) is not waited for, so a drone can still be between seeing
    // that generation and reporting on it. The record should hold where the drones ended: give every docked drone
    // a few seconds to report on the generation its hubs hold. A drone that is away stays as it is (pending).
    let until = Instant::now() + Duration::from_secs(10);
    let (desired, reports) = loop {
        let view = run.fleet.pull_view().await;
        let behind = drones
            .iter()
            .any(|d| match (view.0.get(&d.name), view.1.get(&d.name)) {
                (Some(des), Some(rep)) => {
                    rep.docked
                        && (rep.generation < des.generation
                            || rep.state == "pending"
                            || rep.state == "installing"
                            || rep.state == "settling")
                }
                _ => false,
            });
        if !behind || Instant::now() > until {
            break view;
        }
        tokio::time::sleep(Duration::from_millis(200)).await;
    };
    run.rec.devices = drones
        .iter()
        .map(|d| {
            let (des, rep) = (desired.get(&d.name), reports.get(&d.name));
            DeviceRow {
                device: d.name.clone(),
                generation: des.map(|x| x.generation).unwrap_or(0),
                desired_release: des.and_then(|x| x.release.clone()),
                desired_model: des.and_then(|x| x.model.clone()),
                actual_release: rep.and_then(|r| r.release.clone()),
                actual_model: rep.and_then(|r| r.model.clone()),
                state: rep
                    .map(|r| r.state.clone())
                    .unwrap_or_else(|| "no report".into()),
                reason: rep.and_then(|r| r.reason.clone()),
                last_seen: rep.map(|r| r.at).unwrap_or(0.0),
                fetched_from: rep.and_then(|r| r.fetched.as_ref().map(|f| f.hub.clone())),
                held: run
                    .held
                    .iter()
                    .find(|(n, _)| *n == d.name)
                    .map(|(_, why)| why.clone()),
            }
        })
        .collect();
}

/// Writes one drone's desired state to the hubs and notes it in the record.
#[allow(clippy::too_many_arguments)] // one field of a `Desired` per argument; every call site names them all, a struct would only repeat `Desired`
async fn write_one(
    run: &mut Run<'_>,
    d: &Device,
    release: Option<String>,
    model: Option<String>,
    wave: usize,
    scenario: Option<Scenario>,
    gate: Option<Gate>,
    requires: Option<rii_proto::Requires>,
    note: String,
) -> Result<Desired> {
    let want = Desired {
        device: d.name.clone(),
        release,
        model,
        rollout: run.rec.n,
        wave: wave as u32,
        scenario,
        gate,
        requires,
        note,
        ..Default::default()
    };
    let (rec, failed) = run.fleet.write_desired(want).await?;
    let hubs = run.fleet.hubs().len() - failed.len();
    let lag = if failed.is_empty() {
        String::new()
    } else {
        format!(" — NOT written to: {}", failed.join("; "))
    };
    run.step(
        &d.name,
        "release.desired",
        format!(
            "desired generation {} written to {hubs} hub(s): release {}, model {}{lag}",
            rec.generation,
            rec.release.as_deref().unwrap_or("—"),
            rec.model.as_deref().unwrap_or("—")
        ),
    );
    Ok(rec)
}

/// The waves, with the desired state on the hubs instead of commands to the drones: for each drone of
/// a wave write its desired record, then watch its report on the hubs and hold it to the gate. The CLI
/// opens no connection to a drone. A drone that is away is deferred, not failed (see `wait_reached`).
async fn waves_pull<'a>(
    run: &mut Run<'_>,
    plan: &Plan<'_, 'a>,
    scenario: &mut Scenario,
    touched: &mut Vec<Touched<'a>>,
) -> Result<()> {
    let Plan {
        drones: all_drones,
        cfg,
        waves,
        is_model,
        bytes,
        id,
    } = *plan;
    let fleet = run.fleet;
    let dock_wait = cfg.dock_timeout_seconds.unwrap_or(60);
    let sortie_timeout = cfg.sortie_timeout_seconds.unwrap_or(90);
    let baseline = cfg
        .preflight
        .as_ref()
        .and_then(|p| p.baseline.clone())
        .unwrap_or_default();
    // The drone judges itself too: if no report of the new payload comes within twice the sortie timeout
    // (the CLI gives up at one), it goes back by itself, even if nobody is watching any more.
    let serial = measures_latency(cfg);
    let install_limit = install_limit(cfg);

    // The compatibility gate, before anything is written (not even the artifact to the hubs): a drone
    // whose reported facts do not satisfy the release is held and gets no desired state.
    let eligible = match gate::apply(run, all_drones).await {
        gate::Outcome::Abort => return Ok(()),
        gate::Outcome::Go(e) => e,
    };
    let drones: &[&'a Device] = &eligible;

    store_artifact(run, is_model, bytes, id).await?;
    // Before anything is written: what each drone runs (the way back). A drone nobody knows stops the rollout here.
    let mut before: BTreeMap<String, (Option<String>, Option<String>)> = BTreeMap::new();
    for d in drones {
        before.insert(d.name.clone(), baseline_of(fleet, d).await?);
    }
    let kind = if is_model { "model" } else { "code" };
    // A drone that already runs the artifact is left alone: no record is written (so it is not `touched`, and a
    // rollback never goes near it), it is not in a wave, and nothing is judged for it. The waves are of the others.
    let mut todo: Vec<&'a Device> = Vec::new();
    for d in drones {
        if already_runs(fleet, d, is_model, id, &before[&d.name]).await {
            run.step(&d.name, "device.current", format!("already runs {kind} {id}: no record written for it, no sortie flown, nothing judged"));
        } else {
            todo.push(*d);
        }
    }
    let nothing_to_do = todo.is_empty() && !drones.is_empty();
    let drones: &[&'a Device] = &todo;
    let has_old = drones.iter().any(|d| {
        if is_model {
            before[&d.name].1.is_some()
        } else {
            before[&d.name].0.is_some()
        }
    });
    let resolved = resolve_relative(run, cfg, drones, is_model, id, has_old).await?;
    let cfg = &resolved;
    let gate = Gate {
        bounds: cfg.health.clone(),
        require: cfg.require.clone(),
        settle_seconds: Some(sortie_timeout.saturating_mul(2)),
    };
    let mut deferred: Vec<String> = Vec::new();
    let mut queue = drones.iter().copied();
    for (wi, size) in waves.iter().enumerate() {
        let wave: Vec<&Device> = queue.by_ref().take(*size).collect();
        if wave.is_empty() {
            break;
        }
        run.step(
            "",
            "wave.start",
            format!(
                "wave {} of {}: {}{}",
                wi + 1,
                waves.len(),
                wave.iter()
                    .map(|d| d.name.as_str())
                    .collect::<Vec<_>>()
                    .join(", "),
                if serial {
                    " (one device at a time: its health is a timing)"
                } else {
                    ""
                }
            ),
        );
        if wi == 0 {
            run.rec.canary = wave.first().map(|d| d.name.clone());
        }
        // Without `serial`, the whole wave is written first and then watched; with it, each device is
        // written and judged before the next one is written.
        let mut pending: Vec<(&Device, Desired)> = Vec::new();
        for (k, d) in wave.iter().enumerate() {
            let (rel0, mod0) = before[&d.name].clone();
            // The stub needs to know what its peers fly (the baseline, while it is the canary) and the light.
            scenario.peers = if is_model || wi != 0 {
                String::new()
            } else {
                baseline.clone()
            };
            // From the moment the record is written the drone may change; it is in `touched` from then on. That
            // includes a write that failed after one hub kept the record: the drones that read that hub act on it.
            let written = write_one(
                run,
                d,
                if is_model {
                    rel0.clone()
                } else {
                    Some(id.to_string())
                },
                if is_model {
                    Some(id.to_string())
                } else {
                    mod0.clone()
                },
                wi + 1,
                Some(scenario.clone()),
                Some(gate.clone()),
                run.requires
                    .as_ref()
                    .map(|r| r.0.for_facts(run.facts.get(&d.name))),
                format!("rollout {}: {kind} {id}", run.rec.n),
            )
            .await;
            let rec = match written {
                Ok(rec) => rec,
                Err(e) => {
                    if let Some(m) = e.downcast_ref::<MayBeWritten>() {
                        run.step(&d.name, "release.desired_partial", format!("the desired state may be on {} although the write failed; the drone is counted as touched and goes back", m.hubs.join(", ")));
                        touched.push(Touched {
                            d,
                            release: rel0,
                            model: mod0,
                        });
                    }
                    return Err(e);
                }
            };
            touched.push(Touched {
                d,
                release: rel0,
                model: mod0,
            });
            pending.push((d, rec));
            if serial || k + 1 == wave.len() {
                for (d, rec) in std::mem::take(&mut pending) {
                    let want = id.to_string();
                    let awaited = if is_model {
                        format!("a health report under model {want}")
                    } else {
                        format!("a health report from release {want}")
                    };
                    let reached = wait_reached(
                        fleet,
                        d,
                        rec.generation,
                        Waits {
                            timeout: sortie_timeout,
                            dock_wait,
                            install_limit,
                        },
                        &awaited,
                        |r| {
                            r.health.as_ref().is_some_and(|h| {
                                if is_model {
                                    h.model.as_deref() == Some(want.as_str())
                                } else {
                                    h.release.as_deref() == Some(want.as_str())
                                }
                            })
                        },
                    )
                    .await;
                    let report = match reached {
                        Reached::Done(r) => {
                            if let Some(f) = &r.fetched {
                                let skipped = if f.skipped.is_empty() {
                                    String::new()
                                } else {
                                    format!(" — skipped: {}", f.skipped.join("; "))
                                };
                                run.step(
                                    &d.name,
                                    "release.fetch",
                                    format!(
                                        "fetched {} from {} ({} bytes, {} ms){skipped}",
                                        f.artifact, f.hub, f.bytes, f.ms
                                    ),
                                );
                            }
                            run.step(
                                &d.name,
                                "device.updated",
                                format!(
                                    "reconciled on the pad → {kind} {id} (generation {})",
                                    rec.generation
                                ),
                            );
                            Ok(r.health.clone().unwrap_or_default())
                        }
                        Reached::Refused(why) => {
                            run.step(
                                &d.name,
                                "device.refused",
                                format!(
                                    "update RED — the drone refused it: {}",
                                    why.lines().next().unwrap_or("")
                                ),
                            );
                            for l in why.lines().skip(1) {
                                run.say(&d.name, format!("  {l}"));
                            }
                            let problems =
                                roll_back_pull(run, touched, is_model, cfg, scenario).await;
                            finish_rolled_back(
                                run,
                                &format!(
                                    "{} (wave {}): the update was refused: {}",
                                    d.name,
                                    wi + 1,
                                    refusal_reason(&why)
                                ),
                                &problems,
                            );
                            return Ok(());
                        }
                        Reached::SelfRolledBack(why) => {
                            run.step(
                                &d.name,
                                "rollback.self",
                                format!("the drone judged itself and went back on its own: {why}"),
                            );
                            Err(why)
                        }
                        Reached::TimedOut(why) => Err(why),
                        Reached::Held(why) => {
                            // The drone's own check said no although the CLI let it through (its facts changed).
                            if run.rec.canary.as_deref() == Some(d.name.as_str()) {
                                bail!("the canary {} is held by its own check: {why}", d.name);
                            }
                            run.step(&d.name, "device.held", format!("held: {why}"));
                            run.held.push((d.name.clone(), why));
                            continue;
                        }
                        Reached::Deferred(why) => {
                            if wi == 0 && run.rec.canary.as_deref() == Some(d.name.as_str()) {
                                // The canary is the gate: with no report from it there is nothing to judge.
                                bail!(
                                    "the canary {} is not on the pad and gave no report: {why}",
                                    d.name
                                );
                            }
                            run.step(&d.name, "device.deferred", format!("not gated: {why}; the desired state (generation {}) waits for it on the hubs", rec.generation));
                            deferred.push(d.name.clone());
                            continue;
                        }
                    };
                    if let Some(why) = judge(run, d, wi, report, cfg) {
                        let problems = roll_back_pull(run, touched, is_model, cfg, scenario).await;
                        finish_rolled_back(
                            run,
                            &format!("{} (wave {}): {why}", d.name, wi + 1),
                            &problems,
                        );
                        return Ok(());
                    }
                }
            }
        }
    }
    if !is_model {
        // The canary's peers go back to "the same as me": a record with the scenario alone, nothing else changes.
        scenario.peers = String::new();
        for d in drones {
            let (cur, _) = fleet.desired_of(&d.name).await;
            let cur =
                cur.ok_or_else(|| anyhow!("{}: its desired state is gone from the hubs", d.name))?;
            // `requires` goes along: a drone that was deferred or held still gets the on-device compatibility check.
            write_one(
                run,
                d,
                cur.release,
                cur.model,
                cur.wave as usize,
                Some(scenario.clone()),
                cur.gate,
                cur.requires,
                format!("rollout {}: scenario reset", run.rec.n),
            )
            .await?;
        }
    }
    if deferred.is_empty() && run.held.is_empty() {
        run.rec.verdict = "green".into();
        if nothing_to_do {
            let why = format!("nothing to roll out: every drone already runs this {kind}; no record was written, no sortie flown, nothing judged");
            run.step("", "rollout.green", format!("rollout green: {why}"));
            run.rec.reason = Some(why);
        } else {
            run.step(
                "",
                "rollout.green",
                "rollout green: the whole fleet is on the new artifact",
            );
        }
    } else {
        run.rec.verdict = "partial".into();
        let mut parts = vec![];
        if !deferred.is_empty() {
            parts.push(format!(
                "not gated, converging when they dock: {}",
                deferred.join(", ")
            ));
        }
        if !run.held.is_empty() {
            parts.push(format!(
                "HELD, will not converge until the device or the release changes: {}",
                run.held
                    .iter()
                    .map(|(d, w)| format!("{d}: {w}"))
                    .collect::<Vec<_>>()
                    .join(" | ")
            ));
        }
        run.rec.reason = Some(format!(
            "every drone that could be reached and may run it is green; {}",
            parts.join("; ")
        ));
        run.step(
            "",
            "rollout.partial",
            format!("rollout PARTIAL: {}", parts.join("; ")),
        );
    }
    Ok(())
}

/// The way back through the hubs: every touched drone's previous release and model written as a new
/// desired state (a higher generation), then each drone watched until it reports it. Returns what is
/// NOT clean; a drone that is away is not a problem, its hubs hold the rollback and it gets it on docking.
async fn roll_back_pull(
    run: &mut Run<'_>,
    touched: &[Touched<'_>],
    is_model: bool,
    cfg: &rii_proto::Manifest,
    scenario: &Scenario,
) -> Vec<String> {
    let fleet = run.fleet;
    let timeout = cfg.sortie_timeout_seconds.unwrap_or(90);
    let dock_wait = cfg.dock_timeout_seconds.unwrap_or(60).min(timeout);
    let install_limit = install_limit(cfg);
    let mut problems: Vec<String> = Vec::new();
    let mut written: Vec<(&Device, Desired, String)> = Vec::new();
    // Write them all first, so that the drones go back side by side, then verify one by one.
    for t in touched {
        let want = if is_model { &t.model } else { &t.release };
        // "No model" is a valid previous state of a device: it is asked for by name (NO_MODEL).
        let model_back = if is_model && t.model.is_none() {
            Some(rii_proto::NO_MODEL.to_string())
        } else {
            t.model.clone()
        };
        let Some(want) = want
            .clone()
            .or_else(|| model_back.clone().filter(|_| is_model))
        else {
            let m = format!(
                "{}: it had no release before, so there is nothing to go back to",
                t.d.name
            );
            run.step(
                &t.d.name,
                "rollback.failed",
                format!("ROLLBACK FAILED — {m}"),
            );
            problems.push(m);
            continue;
        };
        let sc = (!is_model).then(|| Scenario {
            peers: String::new(),
            ..scenario.clone()
        });
        match write_one(
            run,
            t.d,
            t.release.clone(),
            model_back,
            0,
            sc,
            None,
            None,
            format!("rollback of rollout {}", run.rec.n),
        )
        .await
        {
            Ok(rec) => written.push((t.d, rec, want)),
            Err(e) => {
                run.step(
                    &t.d.name,
                    "rollback.failed",
                    format!("ROLLBACK FAILED — {e:#}"),
                );
                let first = e.to_string();
                let first = first.lines().next().unwrap_or("");
                problems.push(match e.downcast_ref::<MayBeWritten>() {
                    // Some hub has the way back: the drones that read it go back, the others when a hub carries it across.
                    Some(m) => format!(
                        "{}: the rollback may be on {} only ({first})",
                        t.d.name,
                        m.hubs.join(", ")
                    ),
                    None => format!(
                        "{}: the rollback could not be written to any hub ({first})",
                        t.d.name
                    ),
                });
            }
        }
    }
    for (d, rec, want) in written {
        let w = want.clone();
        let awaited = if !is_model {
            format!("a health report from release {w}")
        } else if w == rii_proto::NO_MODEL {
            "a report with no model".to_string()
        } else {
            format!("a report with model {w}")
        };
        let reached = wait_reached(
            fleet,
            d,
            rec.generation,
            Waits {
                timeout,
                dock_wait,
                install_limit,
            },
            &awaited,
            |r| {
                if is_model {
                    if w == rii_proto::NO_MODEL {
                        r.model.is_none()
                    } else {
                        r.model.as_deref() == Some(w.as_str())
                    }
                } else {
                    r.release.as_deref() == Some(w.as_str())
                        && r.health
                            .as_ref()
                            .is_some_and(|h| h.release.as_deref() == Some(w.as_str()))
                }
            },
        )
        .await;
        match reached {
            Reached::Done(r) => {
                run.step(&d.name, "rollback.done", format!("rolled back → {want} (generation {})", rec.generation));
                if !is_model {
                    let h = r.health.unwrap_or_default();
                    let libs = Health::libs_line(&h.versions).map(|l| format!(", on {l}")).unwrap_or_default();
                    run.step(&d.name, "rollback.verified", format!("{want} runs again and reports (sortie {}){libs}", h.sortie));
                }
            }
            Reached::Deferred(why) => run.step(&d.name, "rollback.pending", format!("{why}; the rollback (generation {}) waits for it on the hubs and it goes back when it docks", rec.generation)),
            Reached::Refused(why) | Reached::SelfRolledBack(why) | Reached::TimedOut(why) | Reached::Held(why) => {
                let seen = match fleet.report_of(&d.name).await {
                    Some(r) => format!("last seen on release {}, model {}, {}", r.release.as_deref().unwrap_or("none"), r.model.as_deref().unwrap_or("none"), if r.running { "running" } else { "not running" }),
                    None => "state unknown, no hub has a report".to_string(),
                };
                run.step(&d.name, "rollback.failed", format!("ROLLBACK FAILED — {why}"));
                problems.push(format!("{}: rollback failed ({}); {seen}", d.name, why.lines().next().unwrap_or("")));
            }
        }
    }
    problems
}

/// Every touched drone back to what it ran before: "go to release X", which does nothing on a drone
/// that is already there, so it is safe for a drone the update never reached. A code rollback
/// restarts the old release, so its first report afterwards is awaited. Returns what is NOT clean,
/// one sentence per drone with the state it was last seen in; empty means every drone was verified.
async fn roll_back(
    run: &mut Run<'_>,
    touched: &[Touched<'_>],
    is_model: bool,
    timeout: u64,
) -> Vec<String> {
    let fleet = run.fleet;
    let mut problems: Vec<String> = Vec::new();
    let mut back: Vec<(&Device, String)> = Vec::new();
    for t in touched {
        let u = t.d;
        let before = if is_model { &t.model } else { &t.release };
        let r = match before {
            Some(to) if is_model => fleet
                .post_q(u, "/models/rollback", &[("to", to.as_str())])
                .await
                .map(|s| (s.model, Some(to.clone()))),
            Some(to) => fleet
                .post_q(u, "/rollback", &[("to", to.as_str())])
                .await
                .map(|s| (s.release, Some(to.clone()))),
            // No model before: going back is running without one.
            None if is_model => fleet
                .post_q(u, "/models/rollback", &[("to", rii_proto::NO_MODEL)])
                .await
                .map(|s| {
                    (
                        s.model.or_else(|| Some(rii_proto::NO_MODEL.to_string())),
                        Some(rii_proto::NO_MODEL.to_string()),
                    )
                }),
            None => fleet.post(u, "/stop").await.map(|s| (s.release, None)),
        };
        match r {
            Ok((now_on, Some(want))) if now_on.as_deref() == Some(want.as_str()) => {
                run.step(&u.name, "rollback.done", format!("rolled back → {want}"));
                back.push((u, want));
            }
            Ok((now_on, Some(want))) => {
                let m = format!(
                    "{}: asked to go back to {want} but it reports {}",
                    u.name,
                    now_on.as_deref().unwrap_or("no release")
                );
                run.step(&u.name, "rollback.failed", format!("ROLLBACK FAILED — {m}"));
                problems.push(m);
            }
            Ok((_, None)) => run.step(
                &u.name,
                "rollback.done",
                "it had no release before: stopped",
            ),
            Err(e) => {
                // Say where the drone is now, if it can be asked.
                let seen = match fleet.state(u).await {
                    Ok(s) => format!(
                        "last seen on release {}, model {}, {}",
                        s.release.as_deref().unwrap_or("none"),
                        s.model.as_deref().unwrap_or("none"),
                        if s.running { "running" } else { "not running" }
                    ),
                    Err(_) => "state unknown, the device does not answer".to_string(),
                };
                run.step(
                    &u.name,
                    "rollback.failed",
                    format!("ROLLBACK FAILED — {e:#}"),
                );
                problems.push(format!(
                    "{}: rollback failed ({}); {seen}",
                    u.name,
                    e.to_string().lines().next().unwrap_or("")
                ));
            }
        }
    }
    if is_model {
        return problems;
    }
    for (u, prev) in back {
        match wait_health(fleet, u, false, &prev, timeout).await {
            Ok(h) => {
                let libs = Health::libs_line(&h.versions)
                    .map(|l| format!(", on {l}"))
                    .unwrap_or_default();
                run.step(
                    &u.name,
                    "rollback.verified",
                    format!("{prev} runs again and reports (sortie {}){libs}", h.sortie),
                );
            }
            Err(e) => {
                run.step(
                    &u.name,
                    "rollback.unverified",
                    format!("no report from {prev} after the rollback: {e:#}"),
                );
                problems.push(format!(
                    "{}: is on {prev} but sent no report after the rollback, so it is NOT verified",
                    u.name
                ));
            }
        }
    }
    problems
}

// ───────────────────────── port forwarding ─────────────────────────

/// Listens on 127.0.0.1:`local` and pipes every connection to `remote` (host:port).
pub async fn forward(local: u16, remote: String) -> Result<()> {
    let listener = tokio::net::TcpListener::bind(("127.0.0.1", local))
        .await
        .with_context(|| format!("cannot listen on 127.0.0.1:{local}"))?;
    loop {
        let (mut inbound, _) = listener.accept().await?;
        let remote = remote.clone();
        tokio::spawn(async move {
            if let Ok(mut out) = tokio::net::TcpStream::connect(&remote).await {
                let _ = tokio::io::copy_bidirectional(&mut inbound, &mut out).await;
            }
        });
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    fn nums(pairs: &[(&str, Option<f64>)]) -> BTreeMap<String, Option<f64>> {
        pairs.iter().map(|(k, v)| (k.to_string(), *v)).collect()
    }

    fn record(n: u32) -> Record {
        Record {
            n,
            kind: "code".into(),
            artifact: "a".into(),
            project: String::new(),
            started: 1.0,
            finished: 2.0,
            waves: vec![1],
            preflight: String::new(),
            preflight_checks: vec![],
            preflight_seeds: String::new(),
            preflight_scene_numbers: BTreeMap::new(),
            steps: vec![],
            verdict: "green".into(),
            reason: None,
            canary: None,
            canary_checks: vec![],
            devices: vec![],
            sortie_timeout_seconds: None,
            install_timeout_seconds: None,
            dock_timeout_seconds: None,
        }
    }

    #[test]
    fn a_rollout_record_that_cannot_be_read_is_listed_as_such_and_keeps_its_number() {
        let tmp = tempfile::TempDir::new().unwrap();
        let fleet = Fleet::new(
            tmp.path().to_path_buf(),
            vec![],
            rii_tls::testing::tls("operator"),
        )
        .unwrap();
        assert_eq!(
            list_rollouts(&fleet).unwrap().next_n(),
            1,
            "no folder, no rollouts yet"
        );
        let dir = tmp.path().join("rollouts");
        std::fs::create_dir_all(&dir).unwrap();
        std::fs::write(
            dir.join("1.json"),
            serde_json::to_string(&record(1)).unwrap(),
        )
        .unwrap();
        std::fs::write(dir.join("7.json"), "{\"n\": 7, \"steps\": [").unwrap(); // cut off in the middle
        std::fs::write(dir.join("8.json.part"), "half written").unwrap();
        std::fs::write(dir.join("notes.json"), "not a rollout").unwrap();
        let all = list_rollouts(&fleet).unwrap();
        assert_eq!(all.records.iter().map(|r| r.n).collect::<Vec<_>>(), [1]);
        assert_eq!(all.unreadable.len(), 1, "{:?}", all.unreadable);
        assert_eq!(
            (
                all.unreadable[0].n,
                all.unreadable[0].file.file_name().unwrap().to_str()
            ),
            (7, Some("7.json"))
        );
        assert!(!all.unreadable[0].why.is_empty());
        assert_eq!(
            all.next_n(),
            8,
            "the number of the unreadable record is taken, not given out again"
        );
        assert_eq!(
            std::fs::read_to_string(dir.join("7.json")).unwrap(),
            "{\"n\": 7, \"steps\": [",
            "the file is left as it is"
        );
    }

    #[test]
    fn a_rollouts_folder_that_cannot_be_listed_is_an_error_not_an_empty_history() {
        let tmp = tempfile::TempDir::new().unwrap();
        let fleet = Fleet::new(
            tmp.path().to_path_buf(),
            vec![],
            rii_tls::testing::tls("operator"),
        )
        .unwrap();
        std::fs::write(
            tmp.path().join("rollouts"),
            "a file where the folder should be",
        )
        .unwrap();
        let e = list_rollouts(&fleet).unwrap_err().to_string();
        assert!(e.contains("cannot read the rollouts folder"), "{e}");
    }

    #[test]
    fn the_worst_value_of_a_number_bounded_on_both_sides_is_the_one_that_broke_a_bound() {
        let both: BTreeMap<String, Bound> = [(
            "x".to_string(),
            Bound {
                min: Some(0.18),
                max: Some(0.9),
            },
        )]
        .into();
        let only_max: BTreeMap<String, Bound> = [(
            "x".to_string(),
            Bound {
                min: None,
                max: Some(0.9),
            },
        )]
        .into();
        let only_min: BTreeMap<String, Bound> = [(
            "x".to_string(),
            Bound {
                min: Some(0.18),
                max: None,
            },
        )]
        .into();
        let drones = [
            nums(&[("x", Some(0.5))]),
            nums(&[("x", Some(0.1))]),
            nums(&[("x", None)]),
            nums(&[("x", Some(0.6))]),
        ];
        // 0.1 is below the min: it is the number that makes the check red, and the one the record must show.
        assert_eq!(worst_of(drones.iter(), &both)["x"], Some(0.1));
        let high = [nums(&[("x", Some(0.5))]), nums(&[("x", Some(0.95))])];
        assert_eq!(
            worst_of(high.iter(), &both)["x"],
            Some(0.95),
            "above the max"
        );
        assert_eq!(
            worst_of(drones.iter(), &only_max)["x"],
            Some(0.6),
            "under a max the highest is the worst"
        );
        assert_eq!(
            worst_of(drones.iter(), &only_min)["x"],
            Some(0.1),
            "under a min the lowest is"
        );
        // Nothing broken: the one nearest to its bound.
        let fine = [nums(&[("x", Some(0.2))]), nums(&[("x", Some(0.5))])];
        assert_eq!(worst_of(fine.iter(), &both)["x"], Some(0.2));
        let none = [nums(&[("x", None)])];
        assert_eq!(
            worst_of(none.iter(), &both)["x"],
            None,
            "no number, no worst"
        );
    }

    #[test]
    fn a_wave_of_zero_drones_is_refused_not_dropped() {
        assert_eq!(
            plan_waves(None, None, 4).unwrap(),
            vec![1, 3],
            "no sizes: a canary, then the rest"
        );
        assert_eq!(
            plan_waves(Some(&[1, 2]), Some(&[2, 2]), 4).unwrap(),
            vec![1, 2, 1],
            "the operator's sizes win; the rest form a last wave"
        );
        assert_eq!(plan_waves(None, Some(&[1, 3]), 4).unwrap(), vec![1, 3]);
        assert_eq!(
            plan_waves(Some(&[5]), None, 4).unwrap(),
            vec![5],
            "more than the fleet is fine"
        );
        for bad in [&[0usize][..], &[1, 0, 3], &[0, 4]] {
            let e = plan_waves(Some(bad), None, 4).unwrap_err().to_string();
            assert!(e.contains("0 drones is not a wave"), "{e}");
        }
        assert!(
            plan_waves(None, Some(&[0]), 4).is_err(),
            "a manifest with a zero is refused the same way"
        );
        assert!(plan_waves(Some(&[]), None, 4)
            .unwrap_err()
            .to_string()
            .contains("no waves"));
    }

    fn dev(name: &str, url: &str) -> Device {
        Device {
            name: name.into(),
            url: url.into(),
            kind: Kind::Drone,
            index: 1,
            pubkey: None,
        }
    }

    #[test]
    fn a_registry_address_loses_its_trailing_slash_and_a_name_cannot_be_used_twice() {
        let v = clean_devices(vec![
            dev("d1", "http://10.0.0.1:7000/"),
            dev("d2", " http://10.0.0.2:7000// "),
            dev("d3", "http://10.0.0.3:7000"),
        ])
        .unwrap();
        assert_eq!(
            v.iter().map(|d| d.url.as_str()).collect::<Vec<_>>(),
            [
                "http://10.0.0.1:7000",
                "http://10.0.0.2:7000",
                "http://10.0.0.3:7000"
            ]
        );
        let e = clean_devices(vec![
            dev("d1", "http://a:1"),
            dev("d2", "http://b:1"),
            dev("d1", "http://c:1"),
        ])
        .unwrap_err()
        .to_string();
        assert!(e.contains("'d1' is used twice"), "{e}");
        assert!(clean_devices(vec![dev("d1", "  /")])
            .unwrap_err()
            .to_string()
            .contains("has no url"));
    }
}
