//! Who may say what: ed25519 signatures on the records and commands of the fleet.
//!
//! * The **operator key** signs every desired record (`purpose` "desired") and every command that changes a device
//!   through its HTTP API ("command"). An agent is started with the operator's PUBLIC key or keys and acts on nothing else.
//! * A **device key** (made by the agent on its first start) signs the device's reports ("report"). Hubs and the CLI
//!   accept a report only from the key enrolled for that device name (`pubkey` in `fleet.toml`).
//!
//! What is signed is a text, kept as it is: a [`Signed`] holds the exact JSON text that was signed, so no
//! re-serialisation can change what the signature covers, and a hub stores and serves the envelope untouched.
//! Every signature starts with a purpose line (`rii.v1.<purpose>`), so a signature made for one use is no signature
//! for another (a report is not a command).
//!
//! The curve is done by `ring` (already in the dependency tree through rustls).

use anyhow::{anyhow, bail, Context, Result};
use ring::rand::SecureRandom;
use ring::signature::{Ed25519KeyPair, KeyPair as _, UnparsedPublicKey, ED25519};
use serde::{Deserialize, Serialize};
use sha2::{Digest, Sha256};
use std::collections::BTreeMap;
use std::path::{Path, PathBuf};

pub const PURPOSE_DESIRED: &str = "desired";
pub const PURPOSE_REPORT: &str = "report";
pub const PURPOSE_COMMAND: &str = "command";

/// How long a signed command is good for, from the moment it is made.
pub const COMMAND_TTL_SECONDS: f64 = 120.0;
/// The longest life an agent accepts for a command or a record (a command with a longer one is refused).
pub const MAX_RECORD_LIFE_SECONDS: f64 = 7.0 * 24.0 * 3600.0;

pub fn to_hex(bytes: &[u8]) -> String {
    bytes.iter().map(|b| format!("{b:02x}")).collect()
}

pub fn from_hex(s: &str) -> Result<Vec<u8>> {
    if !s.len().is_multiple_of(2) || !s.is_ascii() {
        bail!("not hexadecimal");
    }
    (0..s.len() / 2)
        .map(|i| {
            u8::from_str_radix(&s[2 * i..2 * i + 2], 16).map_err(|_| anyhow!("not hexadecimal"))
        })
        .collect()
}

/// `n` random bytes in hex, from the system's generator.
pub fn random_hex(n: usize) -> String {
    let mut b = vec![0u8; n];
    ring::rand::SystemRandom::new()
        .fill(&mut b)
        .expect("the system's random generator");
    to_hex(&b)
}

/// The text a person compares to see that two public keys are the same: 16 hex characters of the key's SHA-256.
/// For display only; every check uses the whole key.
pub fn fingerprint(public_hex: &str) -> String {
    match from_hex(public_hex) {
        Ok(b) => to_hex(&Sha256::digest(&b))[..16].to_string(),
        Err(_) => "(not a key)".into(),
    }
}

fn message(purpose: &str, payload: &str) -> Vec<u8> {
    let mut m = format!("rii.v1.{purpose}\n").into_bytes();
    m.extend_from_slice(payload.as_bytes());
    m
}

/// A signed text: the JSON that was signed, the public key (hex) that signed it, the signature (hex).
#[derive(Serialize, Deserialize, Clone, Debug, PartialEq, Eq)]
pub struct Signed {
    pub payload: String,
    pub key: String,
    pub sig: String,
}

impl Signed {
    /// `Ok(payload)` when the signature is valid for `purpose` and made by `self.key`.
    pub fn check(&self, purpose: &str) -> Result<&str, String> {
        let public =
            from_hex(&self.key).map_err(|_| "the signing key is not hexadecimal".to_string())?;
        let sig =
            from_hex(&self.sig).map_err(|_| "the signature is not hexadecimal".to_string())?;
        UnparsedPublicKey::new(&ED25519, &public)
            .verify(&message(purpose, &self.payload), &sig)
            .map_err(|_| "the signature does not match the text".to_string())?;
        Ok(&self.payload)
    }
    /// `Ok(payload)` when it is signed for `purpose` by one of the `allowed` keys (hex).
    pub fn verify(&self, purpose: &str, allowed: &[String]) -> Result<&str, String> {
        if !allowed.iter().any(|k| k.eq_ignore_ascii_case(&self.key)) {
            return Err(format!(
                "signed by key {}, which is not one this device trusts",
                fingerprint(&self.key)
            ));
        }
        self.check(purpose)
    }
}

/// An ed25519 key pair. The private half lives in a file (mode 0600), as lower-case hex of the PKCS#8 document.
pub struct KeyPair {
    pair: Ed25519KeyPair,
}

impl std::fmt::Debug for KeyPair {
    fn fmt(&self, f: &mut std::fmt::Formatter<'_>) -> std::fmt::Result {
        write!(f, "KeyPair({})", fingerprint(&self.public_hex()))
    }
}

impl KeyPair {
    pub fn generate() -> KeyPair {
        let rng = ring::rand::SystemRandom::new();
        let doc = Ed25519KeyPair::generate_pkcs8(&rng).expect("the system's random generator");
        KeyPair {
            pair: Ed25519KeyPair::from_pkcs8(doc.as_ref()).expect("a key just made"),
        }
    }
    fn from_pkcs8_hex(text: &str) -> Result<KeyPair> {
        let bytes = from_hex(text.trim())?;
        Ok(KeyPair {
            pair: Ed25519KeyPair::from_pkcs8(&bytes)
                .map_err(|e| anyhow!("not an ed25519 key ({e})"))?,
        })
    }
    /// Reads a key file. A file that others can read is refused: a private key is only for its owner.
    pub fn load(path: &Path) -> Result<KeyPair> {
        #[cfg(unix)]
        {
            use std::os::unix::fs::PermissionsExt;
            let mode = std::fs::metadata(path)
                .with_context(|| format!("cannot read the key {}", path.display()))?
                .permissions()
                .mode();
            if mode & 0o077 != 0 {
                bail!(
                    "the key {} can be read by others (mode {:o}); run chmod 600 on it",
                    path.display(),
                    mode & 0o777
                );
            }
        }
        let text = std::fs::read_to_string(path)
            .with_context(|| format!("cannot read the key {}", path.display()))?;
        KeyPair::from_pkcs8_hex(&text)
            .with_context(|| format!("{} is not a key file of rii", path.display()))
    }
    /// Makes a new key file (mode 0600) and refuses to write over one that exists.
    pub fn create(path: &Path) -> Result<KeyPair> {
        use std::io::Write;
        let rng = ring::rand::SystemRandom::new();
        let doc = Ed25519KeyPair::generate_pkcs8(&rng).map_err(|_| anyhow!("no random numbers"))?;
        if let Some(dir) = path.parent().filter(|d| !d.as_os_str().is_empty()) {
            std::fs::create_dir_all(dir)?;
        }
        // Written whole under another name and linked into place: a reader never sees half a key, and of two makers one wins.
        let tmp = PathBuf::from(format!("{}.{}.tmp", path.display(), random_hex(6)));
        let mut o = std::fs::OpenOptions::new();
        o.write(true).create_new(true);
        #[cfg(unix)]
        {
            use std::os::unix::fs::OpenOptionsExt;
            o.mode(0o600);
        }
        let mut f = o
            .open(&tmp)
            .with_context(|| format!("cannot create the key {}", path.display()))?;
        f.write_all(to_hex(doc.as_ref()).as_bytes())?;
        f.write_all(b"\n")?;
        f.sync_all()?;
        let linked = std::fs::hard_link(&tmp, path);
        let _ = std::fs::remove_file(&tmp);
        linked.with_context(|| {
            format!(
                "cannot create the key {} (it may exist already)",
                path.display()
            )
        })?;
        KeyPair::load(path)
    }
    /// The key of the file, made when there is none.
    pub fn load_or_create(path: &Path) -> Result<KeyPair> {
        if path.exists() {
            return KeyPair::load(path);
        }
        match KeyPair::create(path) {
            Ok(k) => Ok(k),
            // Two starts at once: the other one made it.
            Err(_) if path.exists() => KeyPair::load(path),
            Err(e) => Err(e),
        }
    }
    pub fn public_hex(&self) -> String {
        to_hex(self.pair.public_key().as_ref())
    }
    pub fn sign(&self, purpose: &str, payload: String) -> Signed {
        let sig = self.pair.sign(&message(purpose, &payload));
        Signed {
            payload,
            key: self.public_hex(),
            sig: to_hex(sig.as_ref()),
        }
    }
}

/// The public keys of a text: one per line, hex (64 characters), an optional `ed25519:` in front, `#` starts a comment.
pub fn parse_public_keys(text: &str) -> Result<Vec<String>> {
    let mut keys = Vec::new();
    for (n, line) in text.lines().enumerate() {
        let line = line.split('#').next().unwrap_or("").trim();
        if line.is_empty() {
            continue;
        }
        let hex = line
            .strip_prefix("ed25519:")
            .unwrap_or(line)
            .to_ascii_lowercase();
        if hex.len() != 64 || from_hex(&hex).is_err() {
            bail!(
                "line {}: '{line}' is not an ed25519 public key (64 hexadecimal characters)",
                n + 1
            );
        }
        if !keys.contains(&hex) {
            keys.push(hex);
        }
    }
    Ok(keys)
}

pub fn read_public_keys(path: &Path) -> Result<Vec<String>> {
    let keys = parse_public_keys(
        &std::fs::read_to_string(path)
            .with_context(|| format!("cannot read the public keys {}", path.display()))?,
    )
    .with_context(|| path.display().to_string())?;
    if keys.is_empty() {
        bail!("{} holds no public key", path.display());
    }
    Ok(keys)
}

/// Which public key is enrolled for which device name: from a fleet file (`[[device]] name, pubkey`), read again when the
/// file changes, or fixed.
#[derive(Clone, Debug, Default)]
pub struct Enrolment {
    fixed: BTreeMap<String, String>,
    file: Option<PathBuf>,
    live: Option<std::sync::Arc<std::sync::Mutex<BTreeMap<String, String>>>>,
    cache: std::sync::Arc<std::sync::Mutex<Option<FileRead>>>,
}

/// What was read from the enrolment file, and the file's modification time at that moment.
type FileRead = (std::time::SystemTime, BTreeMap<String, String>);

impl Enrolment {
    pub fn fixed(pairs: impl IntoIterator<Item = (String, String)>) -> Enrolment {
        Enrolment {
            fixed: pairs
                .into_iter()
                .map(|(n, k)| (n, k.to_ascii_lowercase()))
                .collect(),
            ..Default::default()
        }
    }
    /// An enrolment that can grow while devices run (tests, which start devices and learn their keys one by one); every clone sees the same keys.
    pub fn shared() -> Enrolment {
        Enrolment {
            live: Some(Default::default()),
            ..Default::default()
        }
    }
    pub fn enrol(&self, device: &str, pubkey: &str) {
        if let Some(l) = &self.live {
            l.lock()
                .unwrap()
                .insert(device.to_string(), pubkey.to_ascii_lowercase());
        }
    }
    pub fn file(path: PathBuf) -> Enrolment {
        Enrolment {
            file: Some(path),
            ..Default::default()
        }
    }
    /// The public key enrolled for `device`, if any. A fleet file that cannot be read enrols nobody.
    pub fn get(&self, device: &str) -> Option<String> {
        if let Some(k) = self.fixed.get(device) {
            return Some(k.clone());
        }
        if let Some(k) = self
            .live
            .as_ref()
            .and_then(|l| l.lock().unwrap().get(device).cloned())
        {
            return Some(k);
        }
        let path = self.file.as_ref()?;
        let mtime = std::fs::metadata(path).and_then(|m| m.modified()).ok()?;
        let mut cache = self.cache.lock().unwrap();
        if cache.as_ref().is_none_or(|(t, _)| *t != mtime) {
            *cache = Some((
                mtime,
                enrolled_in(&std::fs::read_to_string(path).ok()?).unwrap_or_default(),
            ));
        }
        cache.as_ref().and_then(|(_, m)| m.get(device).cloned())
    }
}

/// `name -> pubkey` of the devices of a fleet file's text that have one.
pub fn enrolled_in(text: &str) -> Result<BTreeMap<String, String>> {
    #[derive(Deserialize, Default)]
    struct D {
        name: String,
        #[serde(default)]
        pubkey: Option<String>,
    }
    #[derive(Deserialize, Default)]
    struct F {
        #[serde(default)]
        device: Vec<D>,
    }
    let f: F = toml::from_str(text)?;
    Ok(f.device
        .into_iter()
        .filter_map(|d| d.pubkey.map(|k| (d.name, k.to_ascii_lowercase())))
        .collect())
}

/// The name of the fleet in a fleet file's text (`fleet = "…"`), or the default.
pub fn fleet_name_in(text: &str) -> String {
    #[derive(Deserialize, Default)]
    struct F {
        fleet: Option<String>,
    }
    toml::from_str::<F>(text)
        .ok()
        .and_then(|f| f.fleet)
        .unwrap_or_else(|| DEFAULT_FLEET.into())
}

pub const DEFAULT_FLEET: &str = "fleet";

// ───────────────────────── records ─────────────────────────

pub fn sign_desired(d: &crate::Desired, key: &KeyPair) -> Signed {
    key.sign(
        PURPOSE_DESIRED,
        serde_json::to_string(d).expect("a record serialises"),
    )
}

/// The record in `s`, when an operator key signed it and it is for this device and fleet and well formed. Whether it is still
/// good in time is [`live`]: a record that is no longer good still counts for ORDER (a generation is never used twice).
pub fn open_desired(
    s: &Signed,
    operator_keys: &[String],
    device: &str,
    fleet: &str,
) -> Result<crate::Desired, String> {
    let text = s.verify(PURPOSE_DESIRED, operator_keys)?;
    let d: crate::Desired = serde_json::from_str(text)
        .map_err(|e| format!("the signed text is not a desired record ({e})"))?;
    d.check_proto()?;
    if d.device != device {
        return Err(format!(
            "the record is signed for {}, not for {device}",
            d.device
        ));
    }
    if d.fleet != fleet {
        return Err(format!(
            "the record is signed for fleet '{}', not for '{fleet}'",
            d.fleet
        ));
    }
    if d.expires_at <= 0.0 {
        return Err("the record has no expiry".into());
    }
    if d.expires_at - d.set_at > MAX_RECORD_LIFE_SECONDS {
        return Err("the record lives longer than the longest life an agent accepts".into());
    }
    for (what, id, sha) in [
        ("release", &d.release, &d.release_sha256),
        ("model", &d.model, &d.model_sha256),
    ] {
        let Some(id) = id else { continue };
        if what == "model" && id == crate::NO_MODEL {
            continue;
        }
        let Some(sha) = sha else {
            return Err(format!(
                "the record names a {what} ({id}) without its full SHA-256"
            ));
        };
        if sha.len() != 64 || from_hex(sha).is_err() {
            return Err(format!(
                "the {what}'s SHA-256 in the record is not 64 hexadecimal characters"
            ));
        }
        let short = if what == "model" {
            id.split_once('-').map(|(h, _)| h).unwrap_or("")
        } else {
            id.as_str()
        };
        if !sha.starts_with(short) {
            return Err(format!(
                "the {what} id {id} is not the start of its SHA-256 {sha}"
            ));
        }
    }
    Ok(d)
}

/// Why a record that is signed and well formed is not to be acted on at `now` (Unix time), if so.
pub fn expired(d: &crate::Desired, now: f64) -> Option<String> {
    (d.expires_at < now).then(|| {
        format!(
            "the record (generation {}) expired {:.0} s ago",
            d.generation,
            now - d.expires_at
        )
    })
}

pub fn sign_report(r: &crate::Report, key: &KeyPair) -> Signed {
    key.sign(
        PURPOSE_REPORT,
        serde_json::to_string(r).expect("a report serialises"),
    )
}

/// The report, when it is signed by `enrolled` (the key enrolled for the device) and says it is from `device`.
pub fn open_report(
    s: &Signed,
    device: &str,
    enrolled: Option<&str>,
) -> Result<crate::Report, String> {
    let Some(enrolled) = enrolled else {
        return Err(format!(
            "{device} has no key enrolled (rii enroll {device})"
        ));
    };
    let text = s
        .verify(PURPOSE_REPORT, &[enrolled.to_string()])
        .map_err(|e| format!("a report for {device}: {e}"))?;
    let r: crate::Report =
        serde_json::from_str(text).map_err(|e| format!("the signed text is not a report ({e})"))?;
    r.check_proto()?;
    if r.device != device {
        return Err(format!(
            "the report says it is from {}, and was read as {device}'s",
            r.device
        ));
    }
    Ok(r)
}

// ───────────────────────── commands ─────────────────────────

/// What the operator signs for a request that changes a device: the request itself, bound to one device and a short time.
#[derive(Serialize, Deserialize, Clone, Debug, PartialEq)]
pub struct Command {
    pub fleet: String,
    pub device: String,
    pub method: String,
    pub path: String,
    /// The query as sorted `(name, value)` pairs (decoded).
    pub query: Vec<(String, String)>,
    /// SHA-256 of the request body (of the empty body when there is none).
    pub body_sha256: String,
    pub issued_at: f64,
    pub expires_at: f64,
    pub nonce: String,
}

impl Command {
    pub fn new(
        fleet: &str,
        device: &str,
        method: &str,
        path: &str,
        query: &[(&str, &str)],
        body: &[u8],
        now: f64,
    ) -> Command {
        let mut q: Vec<(String, String)> = query
            .iter()
            .map(|(k, v)| (k.to_string(), v.to_string()))
            .collect();
        q.sort();
        Command {
            fleet: fleet.into(),
            device: device.into(),
            method: method.to_ascii_uppercase(),
            path: path.into(),
            query: q,
            body_sha256: crate::sha256_hex(body),
            issued_at: now,
            expires_at: now + COMMAND_TTL_SECONDS,
            nonce: random_hex(16),
        }
    }
    /// The header value that carries the signed command: the envelope as JSON, in hex (a header holds no quotes or newlines).
    pub fn sign_header(&self, key: &KeyPair) -> String {
        let s = key.sign(
            PURPOSE_COMMAND,
            serde_json::to_string(self).expect("a command serialises"),
        );
        to_hex(
            serde_json::to_string(&s)
                .expect("an envelope serialises")
                .as_bytes(),
        )
    }
}

pub const COMMAND_HEADER: &str = "x-rii-command";

/// A request as an agent saw it, to be matched against what the operator signed.
pub struct Seen<'a> {
    pub method: &'a str,
    pub path: &'a str,
    pub query: Vec<(String, String)>,
    pub body: &'a [u8],
}

/// The command in `header`, when an operator key signed it for this request on this device now. The nonce is returned for the
/// caller to remember: a command is used once.
pub fn open_command(
    header: &str,
    operator_keys: &[String],
    device: &str,
    fleet: &str,
    seen: &Seen,
    now: f64,
) -> Result<Command, String> {
    let env: Signed = from_hex(header)
        .ok()
        .and_then(|b| serde_json::from_slice(&b).ok())
        .ok_or("the command header is not a signed command")?;
    let text = env.verify(PURPOSE_COMMAND, operator_keys)?;
    let c: Command = serde_json::from_str(text)
        .map_err(|e| format!("the signed text is not a command ({e})"))?;
    if c.device != device {
        return Err(format!(
            "the command is signed for {}, not for {device}",
            c.device
        ));
    }
    if c.fleet != fleet {
        return Err(format!(
            "the command is signed for fleet '{}', not for '{fleet}'",
            c.fleet
        ));
    }
    if c.expires_at < now {
        return Err(format!(
            "the command expired {:.0} s ago",
            now - c.expires_at
        ));
    }
    if c.issued_at > now + 60.0 {
        return Err(
            "the command is dated in the future (the clocks differ by more than a minute)".into(),
        );
    }
    if c.expires_at - c.issued_at > 3600.0 {
        return Err("the command lives longer than an hour".into());
    }
    let mut q = seen.query.clone();
    q.sort();
    if c.method != seen.method.to_ascii_uppercase() || c.path != seen.path || c.query != q {
        return Err(format!(
            "the command was signed for {} {} {:?}, not for this request ({} {} {:?})",
            c.method, c.path, c.query, seen.method, seen.path, q
        ));
    }
    if c.body_sha256 != crate::sha256_hex(seen.body) {
        return Err("the body is not the one the command was signed for".into());
    }
    if c.nonce.len() < 16 {
        return Err("the command has no nonce".into());
    }
    Ok(c)
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::Desired;

    fn desired(device: &str, expires_in: f64) -> Desired {
        let sha = crate::sha256_hex(b"archive");
        Desired {
            proto: 1,
            device: device.into(),
            fleet: "f".into(),
            release: Some(sha[..16].into()),
            release_sha256: Some(sha),
            generation: 3,
            set_at: 1000.0,
            expires_at: 1000.0 + expires_in,
            ..Default::default()
        }
    }

    #[test]
    fn a_signature_covers_the_text_and_its_purpose() {
        let k = KeyPair::generate();
        let s = k.sign("desired", "{\"a\":1}".into());
        assert!(s.check("desired").is_ok());
        assert!(
            s.check("report").is_err(),
            "a signature made for one purpose is none for another"
        );
        let mut t = s.clone();
        t.payload = "{\"a\":2}".into();
        assert!(t.check("desired").is_err());
        let other = KeyPair::generate();
        assert!(s.verify("desired", &[other.public_hex()]).is_err());
        assert!(
            s.verify("desired", &[other.public_hex(), k.public_hex()])
                .is_ok(),
            "a list of keys: any of them"
        );
    }

    #[test]
    fn a_record_is_opened_only_for_its_device_fleet_and_time() {
        let k = KeyPair::generate();
        let keys = vec![k.public_hex()];
        let s = sign_desired(&desired("d1", 100.0), &k);
        let d = open_desired(&s, &keys, "d1", "f").unwrap();
        assert!(expired(&d, 1050.0).is_none());
        assert!(open_desired(&s, &keys, "d2", "f")
            .unwrap_err()
            .contains("not for d2"));
        assert!(open_desired(&s, &keys, "d1", "g")
            .unwrap_err()
            .contains("fleet"));
        assert!(expired(&d, 1200.0).unwrap().contains("expired"));
        let mut no_expiry = desired("d1", 0.0);
        no_expiry.expires_at = 0.0;
        assert!(
            open_desired(&sign_desired(&no_expiry, &k), &keys, "d1", "f")
                .unwrap_err()
                .contains("no expiry")
        );
        let mut short = desired("d1", 100.0);
        short.release_sha256 = Some(crate::sha256_hex(b"other"));
        assert!(open_desired(&sign_desired(&short, &k), &keys, "d1", "f")
            .unwrap_err()
            .contains("not the start"));
    }

    #[test]
    fn a_command_is_good_for_one_request_of_one_device() {
        let k = KeyPair::generate();
        let keys = vec![k.public_hex()];
        let c = Command::new(
            "f",
            "d1",
            "post",
            "/runs",
            &[("start", "true"), ("hash", "ab")],
            b"bytes",
            1000.0,
        );
        let h = c.sign_header(&k);
        let seen = |m: &'static str, p: &'static str, q: &[(&str, &str)], b: &'static [u8]| Seen {
            method: m,
            path: p,
            query: q
                .iter()
                .map(|(a, b)| (a.to_string(), b.to_string()))
                .collect(),
            body: b,
        };
        assert!(open_command(
            &h,
            &keys,
            "d1",
            "f",
            &seen(
                "POST",
                "/runs",
                &[("hash", "ab"), ("start", "true")],
                b"bytes"
            ),
            1010.0
        )
        .is_ok());
        assert!(open_command(
            &h,
            &keys,
            "d2",
            "f",
            &seen(
                "POST",
                "/runs",
                &[("hash", "ab"), ("start", "true")],
                b"bytes"
            ),
            1010.0
        )
        .is_err());
        assert!(open_command(
            &h,
            &keys,
            "d1",
            "f",
            &seen(
                "POST",
                "/runs",
                &[("hash", "ab"), ("start", "true")],
                b"other"
            ),
            1010.0
        )
        .is_err());
        assert!(open_command(
            &h,
            &keys,
            "d1",
            "f",
            &seen(
                "POST",
                "/stop",
                &[("hash", "ab"), ("start", "true")],
                b"bytes"
            ),
            1010.0
        )
        .is_err());
        assert!(open_command(
            &h,
            &keys,
            "d1",
            "f",
            &seen(
                "POST",
                "/runs",
                &[("hash", "cd"), ("start", "true")],
                b"bytes"
            ),
            1010.0
        )
        .is_err());
        assert!(open_command(
            &h,
            &keys,
            "d1",
            "f",
            &seen(
                "POST",
                "/runs",
                &[("hash", "ab"), ("start", "true")],
                b"bytes"
            ),
            1500.0
        )
        .unwrap_err()
        .contains("expired"));
    }

    #[test]
    fn keys_are_files_that_only_their_owner_reads() {
        let dir = std::env::temp_dir().join(format!("rii-trust-{}", random_hex(4)));
        let path = dir.join("k.key");
        let k = KeyPair::create(&path).unwrap();
        assert!(KeyPair::create(&path).is_err(), "never written over");
        assert_eq!(KeyPair::load(&path).unwrap().public_hex(), k.public_hex());
        #[cfg(unix)]
        {
            use std::os::unix::fs::PermissionsExt;
            assert_eq!(
                std::fs::metadata(&path).unwrap().permissions().mode() & 0o777,
                0o600
            );
            std::fs::set_permissions(&path, std::fs::Permissions::from_mode(0o644)).unwrap();
            assert!(KeyPair::load(&path)
                .unwrap_err()
                .to_string()
                .contains("can be read by others"));
        }
        let _ = std::fs::remove_dir_all(dir);
    }

    #[test]
    fn public_keys_are_read_from_lines() {
        let k = KeyPair::generate().public_hex();
        assert_eq!(
            parse_public_keys(&format!("# the operator\ned25519:{k}  # laptop\n\n{k}\n")).unwrap(),
            vec![k.clone()]
        );
        assert!(parse_public_keys("abc").is_err());
        let m = enrolled_in(&format!(
            "[[device]]\nname = \"d1\"\npubkey = \"{k}\"\n[[device]]\nname = \"d2\"\n"
        ))
        .unwrap();
        assert_eq!(m.len(), 1);
        assert_eq!(m["d1"], k);
    }
}
