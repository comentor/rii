//! Mutual TLS for the fleet: one small CA per fleet, one certificate per device whose common name IS the device name.
//!
//! Every connection between the CLI, the hubs, the drones and `rii-ui` is TLS with a certificate on BOTH sides, both
//! signed by the fleet's CA. A server learns who calls from the certificate's common name ([`peer_name`]) and decides
//! what that name may do; nothing the caller writes in a header counts. This is the one place that builds a client or a
//! server configuration: every HTTP client of the fleet comes from [`Tls::http`], so a route added later is inside it.
//!
//! A directory of a fleet's certificates holds `ca.crt`, and for each name `<name>.crt` and `<name>.key` (PEM, the key
//! mode 0600). Only the directory of whoever issues certificates holds `ca.key`; a device's own directory never does.

use anyhow::{anyhow, bail, Context, Result};
use rcgen::{
    BasicConstraints, CertificateParams, DnType, ExtendedKeyUsagePurpose, IsCa, Issuer, KeyPair,
    KeyUsagePurpose,
};
use rustls::crypto::ring::default_provider;
use rustls::pki_types::pem::PemObject;
use rustls::pki_types::{CertificateDer, PrivateKeyDer};
use rustls::server::WebPkiClientVerifier;
use rustls::{ClientConfig, RootCertStore, ServerConfig};
use std::path::{Path, PathBuf};
use std::sync::Arc;
use std::time::Duration;

/// The name of the certificate the operator's `rii` holds. It may do everything a device may not.
pub const OPERATOR: &str = "operator";
/// The name of the certificate `rii-ui` holds: it only reads.
pub const UI: &str = "ui";
/// The file of the CA's certificate in a directory, and of its key (only where certificates are issued).
pub const CA_CERT: &str = "ca.crt";
pub const CA_KEY: &str = "ca.key";

/// A name that is a role, not a device: no device may be called so.
pub fn is_role(name: &str) -> bool {
    name == OPERATOR || name == UI
}

/// A device or role name that goes into a certificate and a file name: letters, digits, `-`, `_`, `.`; not empty, not `ca`.
pub fn check_name(name: &str) -> Result<()> {
    let ok = !name.is_empty()
        && name.len() <= 64
        && name != "ca"
        && !name.starts_with('.')
        && name
            .chars()
            .all(|c| c.is_ascii_alphanumeric() || matches!(c, '-' | '_' | '.'));
    if !ok {
        bail!("{name:?} is not a name for a certificate (letters, digits, - _ . only; not 'ca')");
    }
    Ok(())
}

fn write_private(path: &Path, pem: &str) -> Result<()> {
    use std::io::Write;
    use std::os::unix::fs::OpenOptionsExt;
    let _ = std::fs::remove_file(path);
    let mut f = std::fs::OpenOptions::new()
        .write(true)
        .create_new(true)
        .mode(0o600)
        .open(path)
        .with_context(|| format!("{}", path.display()))?;
    f.write_all(pem.as_bytes())?;
    Ok(())
}

fn utc(unix: i64) -> Result<time::OffsetDateTime> {
    time::OffsetDateTime::from_unix_timestamp(unix).map_err(|e| anyhow!("{e}"))
}

fn now_unix() -> i64 {
    std::time::SystemTime::now()
        .duration_since(std::time::UNIX_EPOCH)
        .map(|d| d.as_secs() as i64)
        .unwrap_or(0)
}

/// What a certificate is issued with.
#[derive(Clone, Debug)]
pub struct Issue {
    /// The addresses and host names the device answers to (`127.0.0.1`, `box.tail1234.ts.net`): a client checks the
    /// name it dialled against these. `localhost`, `127.0.0.1` and the device's own name are always added.
    pub hosts: Vec<String>,
    /// Valid from / until, unix seconds. `None`: from a minute ago, for `days`.
    pub window: Option<(i64, i64)>,
    pub days: u32,
}

impl Default for Issue {
    fn default() -> Issue {
        Issue {
            hosts: vec![],
            window: None,
            days: 365,
        }
    }
}

/// The fleet's certificate authority: where certificates are made. Whoever holds `ca.key` can make a device.
pub struct Ca {
    cert_pem: String,
    key: KeyPair,
}

impl Ca {
    /// A new CA under `dir` (made if needed): `ca.crt` and `ca.key`. Refuses to replace one.
    pub fn create(dir: &Path, days: u32) -> Result<Ca> {
        std::fs::create_dir_all(dir)?;
        if dir.join(CA_KEY).exists() || dir.join(CA_CERT).exists() {
            bail!(
                "{} already holds a CA; remove it first to start a new fleet",
                dir.display()
            );
        }
        let key = KeyPair::generate().map_err(|e| anyhow!("{e}"))?;
        let mut p = CertificateParams::new(Vec::<String>::new()).map_err(|e| anyhow!("{e}"))?;
        p.distinguished_name
            .push(DnType::CommonName, "rii fleet CA");
        p.is_ca = IsCa::Ca(BasicConstraints::Constrained(0));
        p.key_usages = vec![KeyUsagePurpose::KeyCertSign, KeyUsagePurpose::CrlSign];
        p.not_before = utc(now_unix() - 60)?;
        p.not_after = utc(now_unix() + days as i64 * 86400)?;
        let cert = p.self_signed(&key).map_err(|e| anyhow!("{e}"))?;
        let cert_pem = cert.pem();
        std::fs::write(dir.join(CA_CERT), &cert_pem)?;
        write_private(&dir.join(CA_KEY), &key.serialize_pem())?;
        Ok(Ca { cert_pem, key })
    }

    pub fn load(dir: &Path) -> Result<Ca> {
        let cert_pem = std::fs::read_to_string(dir.join(CA_CERT))
            .with_context(|| format!("{}", dir.join(CA_CERT).display()))?;
        let key_pem = std::fs::read_to_string(dir.join(CA_KEY)).with_context(|| {
            format!(
                "{}: this directory holds no CA key, only its owner can issue",
                dir.join(CA_KEY).display()
            )
        })?;
        Ok(Ca {
            cert_pem,
            key: KeyPair::from_pem(&key_pem).map_err(|e| anyhow!("{e}"))?,
        })
    }

    /// Makes `<name>.crt` and `<name>.key` in `out` (and a copy of `ca.crt` there, so the directory is all a device needs).
    pub fn issue(&self, out: &Path, name: &str, what: &Issue) -> Result<()> {
        check_name(name)?;
        std::fs::create_dir_all(out)?;
        let key = KeyPair::generate().map_err(|e| anyhow!("{e}"))?;
        let mut names: Vec<String> = vec![name.to_string(), "localhost".into(), "127.0.0.1".into()];
        for h in &what.hosts {
            if !names.contains(h) {
                names.push(h.clone());
            }
        }
        let mut p = CertificateParams::new(names).map_err(|e| anyhow!("{e}"))?;
        p.distinguished_name.push(DnType::CommonName, name);
        p.is_ca = IsCa::ExplicitNoCa;
        p.key_usages = vec![KeyUsagePurpose::DigitalSignature];
        p.extended_key_usages = vec![
            ExtendedKeyUsagePurpose::ServerAuth,
            ExtendedKeyUsagePurpose::ClientAuth,
        ];
        let (from, to) = what
            .window
            .unwrap_or((now_unix() - 60, now_unix() + what.days as i64 * 86400));
        p.not_before = utc(from)?;
        p.not_after = utc(to)?;
        let issuer =
            Issuer::from_ca_cert_pem(&self.cert_pem, &self.key).map_err(|e| anyhow!("{e}"))?;
        let cert = p.signed_by(&key, &issuer).map_err(|e| anyhow!("{e}"))?;
        std::fs::write(out.join(format!("{name}.crt")), cert.pem())?;
        write_private(&out.join(format!("{name}.key")), &key.serialize_pem())?;
        let ca = out.join(CA_CERT);
        if !ca.exists() {
            std::fs::write(ca, &self.cert_pem)?;
        }
        Ok(())
    }
}

/// One device's (or role's) side of the mutual TLS: its certificate and the CA it trusts.
#[derive(Clone)]
pub struct Tls {
    /// The name in the certificate.
    pub name: String,
    pub dir: PathBuf,
    client: Arc<ClientConfig>,
    server: Arc<ServerConfig>,
}

impl std::fmt::Debug for Tls {
    fn fmt(&self, f: &mut std::fmt::Formatter<'_>) -> std::fmt::Result {
        write!(f, "Tls({} from {})", self.name, self.dir.display())
    }
}

impl Tls {
    /// Reads `ca.crt`, `<name>.crt`, `<name>.key` from `dir`. A missing or unreadable file is an error that names it.
    pub fn load(dir: &Path, name: &str) -> Result<Tls> {
        check_name(name)?;
        let ca_path = dir.join(CA_CERT);
        let cert_path = dir.join(format!("{name}.crt"));
        let key_path = dir.join(format!("{name}.key"));
        let mut roots = RootCertStore::empty();
        for c in CertificateDer::pem_file_iter(&ca_path)
            .with_context(|| format!("{}", ca_path.display()))?
        {
            roots
                .add(c.map_err(|e| anyhow!("{}: {e}", ca_path.display()))?)
                .map_err(|e| anyhow!("{}: {e}", ca_path.display()))?;
        }
        let chain: Vec<CertificateDer<'static>> = CertificateDer::pem_file_iter(&cert_path)
            .with_context(|| format!("{}", cert_path.display()))?
            .collect::<std::result::Result<_, _>>()
            .map_err(|e| anyhow!("{}: {e}", cert_path.display()))?;
        if chain.is_empty() {
            bail!("{}: no certificate in it", cert_path.display());
        }
        let own = peer_name(&chain[0]).unwrap_or_default();
        if own != name {
            bail!(
                "{}: the certificate is for {own:?}, not for {name:?}",
                cert_path.display()
            );
        }
        let key = || {
            PrivateKeyDer::from_pem_file(&key_path)
                .map_err(|e| anyhow!("{}: {e}", key_path.display()))
        };
        let provider = Arc::new(default_provider());
        let roots = Arc::new(roots);
        let mut client = ClientConfig::builder_with_provider(provider.clone())
            .with_safe_default_protocol_versions()?
            .with_root_certificates(roots.clone())
            .with_client_auth_cert(chain.clone(), key()?)
            .map_err(|e| anyhow!("{}: {e}", key_path.display()))?;
        client.alpn_protocols = vec![b"http/1.1".to_vec()];
        let verifier = WebPkiClientVerifier::builder_with_provider(roots, provider.clone())
            .build()
            .map_err(|e| anyhow!("{e}"))?;
        let mut server = ServerConfig::builder_with_provider(provider)
            .with_safe_default_protocol_versions()?
            .with_client_cert_verifier(verifier)
            .with_single_cert(chain, key()?)
            .map_err(|e| anyhow!("{}: {e}", key_path.display()))?;
        server.alpn_protocols = vec![b"http/1.1".to_vec()];
        Ok(Tls {
            name: name.to_string(),
            dir: dir.to_path_buf(),
            client: Arc::new(client),
            server: Arc::new(server),
        })
    }

    /// The directory named by the environment variable `var`, with the certificate `name` in it.
    pub fn from_env(var: &str, name: &str) -> Result<Tls> {
        let dir = std::env::var(var).map_err(|_| anyhow!("{var} is not set: export {var}=<the directory with ca.crt, {name}.crt and {name}.key> (`rii pki` makes them)"))?;
        Tls::load(Path::new(&dir), name)
    }

    /// THE HTTP client of the fleet: HTTPS only, the server's certificate must be the CA's and valid for the host dialled,
    /// and it presents this device's certificate. Every request of the CLI, the agents and the UI goes through one of these.
    pub fn http(&self, connect_timeout: Duration) -> Result<reqwest::Client> {
        self.client_builder()
            .connect_timeout(connect_timeout)
            .build()
            .context("cannot build the HTTPS client from this device's certificates")
    }

    /// The same client, still open to more settings (keep-alive, a total timeout). Nothing else builds a client of the fleet.
    pub fn client_builder(&self) -> reqwest::ClientBuilder {
        reqwest::Client::builder()
            .use_preconfigured_tls((*self.client).clone())
            .https_only(true)
    }

    pub fn server_config(&self) -> Arc<ServerConfig> {
        self.server.clone()
    }

    /// The three files Zenoh is configured with (its TLS wants file paths).
    pub fn files(&self) -> TlsFiles {
        TlsFiles {
            ca: self.dir.join(CA_CERT),
            cert: self.dir.join(format!("{}.crt", self.name)),
            key: self.dir.join(format!("{}.key", self.name)),
        }
    }
}

#[derive(Clone, Debug)]
pub struct TlsFiles {
    pub ca: PathBuf,
    pub cert: PathBuf,
    pub key: PathBuf,
}

impl TlsFiles {
    /// The Zenoh configuration keys (path, JSON value) that make every link mutual TLS with these files: the one place both the
    /// brains and `rii-ui` take them from.
    pub fn zenoh_keys(&self) -> Vec<(String, String)> {
        let p = |x: &Path| serde_json::to_string(&x.to_string_lossy()).expect("a path is a string");
        let k = |n: &str| format!("transport/link/tls/{n}");
        vec![
            (k("root_ca_certificate"), p(&self.ca)),
            (k("listen_private_key"), p(&self.key)),
            (k("listen_certificate"), p(&self.cert)),
            (k("connect_private_key"), p(&self.key)),
            (k("connect_certificate"), p(&self.cert)),
            (k("enable_mtls"), "true".into()),
            (k("verify_name_on_connect"), "true".into()),
            (k("close_link_on_expiration"), "true".into()),
        ]
    }
}

/// Is a Zenoh endpoint (`tcp/127.0.0.1:7751`, `tls/[::1]:0`, `tcp/localhost:7751`) on this machine?
pub fn endpoint_is_loopback(endpoint: &str) -> bool {
    let rest = endpoint.split_once('/').map(|x| x.1).unwrap_or(endpoint);
    let host = rest
        .rsplit_once(':')
        .map(|x| x.0)
        .unwrap_or(rest)
        .trim_matches(|c| c == '[' || c == ']');
    host == "localhost" || host == "::1" || host.starts_with("127.")
}

/// The rule of every Zenoh endpoint of the fleet: with a certificate (`tls`) all of them are `tls/…`; without one all stay on this
/// machine, and "open" (Zenoh's every-interface, multicast-scouting defaults) is not allowed.
pub fn check_zenoh_endpoints(endpoints: &[String], tls: bool, open: bool) -> Result<()> {
    if open && !tls {
        bail!("--zenoh-open (every interface, multicast scouting) needs --tls-dir: an open Zenoh link is mutual TLS or it is not made");
    }
    for e in endpoints {
        let is_tls = e.starts_with("tls/");
        if tls && !is_tls {
            bail!(
                "the Zenoh endpoint {e} is not TLS: with --tls-dir every endpoint is tls/HOST:PORT"
            );
        }
        if !tls && !endpoint_is_loopback(e) {
            bail!("the Zenoh endpoint {e} is not on this machine and there is no certificate: give --tls-dir (mutual TLS, endpoints tls/HOST:PORT) or keep to loopback");
        }
    }
    Ok(())
}

/// The common name of a certificate: who the CA says its holder is.
pub fn peer_name(cert: &CertificateDer<'_>) -> Option<String> {
    let (_, x) = x509_parser::parse_x509_certificate(cert.as_ref()).ok()?;
    let cn = x.subject().iter_common_name().next()?;
    cn.as_str().ok().map(str::to_string)
}

/// What Zenoh lets whom put: the fleet's `access_control`.
pub mod zenoh {
    fn swarm_key(prefix: &str, d: &str) -> String {
        format!("{prefix}/swarm/{d}")
    }
    fn telemetry_key(prefix: &str, d: &str) -> String {
        format!("{prefix}/telemetry/{d}")
    }
    fn event_key(prefix: &str, d: &str) -> String {
        format!("{prefix}/event/{d}")
    }
    fn site_key(prefix: &str) -> String {
        format!("{prefix}/site")
    }

    /// The keys one device may put on: its gossip, telemetry and events (hubs: the site as well).
    pub fn own_keys(prefix: &str, device: &str, hub: bool) -> Vec<String> {
        let mut v = vec![
            swarm_key(prefix, device),
            telemetry_key(prefix, device),
            event_key(prefix, device),
        ];
        if hub {
            v.push(site_key(prefix));
        }
        v
    }

    /// Zenoh's `access_control` for the fleet, as a JSON value. Everything is denied except: plumbing between members (subscribing,
    /// querying, answering, and delivering what is put), a device's `put` on ITS OWN keys (the name is the common name of the certificate
    /// of the link the message came in on, not anything in the message), and the operator's `put` on a drone's control key. So a
    /// drone cannot speak for another, the UI that only reads cannot speak at all, and a peer with no certificate is not on a link.
    pub fn access_control(prefix: &str, devices: &[String], hubs: &[String]) -> serde_json::Value {
        let mut members: Vec<String> = devices.to_vec();
        members.push(crate::OPERATOR.into());
        members.push(crate::UI.into());
        let mut rules = vec![
            serde_json::json!({"id": "plumbing", "permission": "allow", "flows": ["ingress", "egress"], "messages": ["declare_subscriber", "declare_queryable", "query", "reply"], "key_exprs": [format!("{prefix}/**")]}),
            serde_json::json!({"id": "deliver", "permission": "allow", "flows": ["egress"], "messages": ["put"], "key_exprs": [format!("{prefix}/**")]}),
            serde_json::json!({"id": "control", "permission": "allow", "flows": ["ingress"], "messages": ["put"], "key_exprs": [format!("{prefix}/control/**")]}),
        ];
        let mut subjects = vec![
            serde_json::json!({"id": "members", "cert_common_names": members}),
            serde_json::json!({"id": "operator", "cert_common_names": [crate::OPERATOR]}),
        ];
        let mut policies = vec![
            serde_json::json!({"rules": ["plumbing", "deliver"], "subjects": ["members"]}),
            serde_json::json!({"rules": ["control"], "subjects": ["operator"]}),
        ];
        for d in devices {
            rules.push(serde_json::json!({"id": format!("own-{d}"), "permission": "allow", "flows": ["ingress"], "messages": ["put"], "key_exprs": own_keys(prefix, d, hubs.contains(d))}));
            subjects.push(serde_json::json!({"id": format!("is-{d}"), "cert_common_names": [d]}));
            policies.push(
                serde_json::json!({"rules": [format!("own-{d}")], "subjects": [format!("is-{d}")]}),
            );
        }
        serde_json::json!({"enabled": true, "default_permission": "deny", "rules": rules, "subjects": subjects, "policies": policies})
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    fn dir(tag: &str) -> PathBuf {
        let d = std::env::temp_dir().join(format!("rii-tls-{tag}-{}", std::process::id()));
        let _ = std::fs::remove_dir_all(&d);
        d
    }

    #[test]
    fn a_certificate_carries_the_device_name_and_its_key_is_private() {
        use std::os::unix::fs::PermissionsExt;
        let d = dir("name");
        let ca = Ca::create(&d.join("ca"), 30).unwrap();
        ca.issue(&d.join("d1"), "d1", &Issue::default()).unwrap();
        let c = CertificateDer::pem_file_iter(d.join("d1/d1.crt"))
            .unwrap()
            .next()
            .unwrap()
            .unwrap();
        assert_eq!(peer_name(&c).as_deref(), Some("d1"));
        assert_eq!(
            std::fs::metadata(d.join("d1/d1.key"))
                .unwrap()
                .permissions()
                .mode()
                & 0o777,
            0o600
        );
        assert_eq!(
            std::fs::metadata(d.join("ca/ca.key"))
                .unwrap()
                .permissions()
                .mode()
                & 0o777,
            0o600
        );
        assert!(
            !d.join("d1/ca.key").exists(),
            "a device's directory never holds the CA key"
        );
        Tls::load(&d.join("d1"), "d1").unwrap();
        assert!(
            Tls::load(&d.join("d1"), "d2").is_err(),
            "no certificate for another name"
        );
        assert!(
            Ca::create(&d.join("ca"), 30).is_err(),
            "a CA is never replaced silently"
        );
        let _ = std::fs::remove_dir_all(&d);
    }

    #[test]
    fn names_that_would_escape_a_directory_or_a_certificate_are_refused() {
        for bad in ["", "../x", "a/b", "ca", ".hidden", "a b", "d\u{e9}"] {
            assert!(check_name(bad).is_err(), "{bad:?}");
        }
        for good in ["d1", "hub-beach", "operator", "ui", "a_b.c"] {
            assert!(check_name(good).is_ok(), "{good:?}");
        }
    }
}

/// Certificates for tests: one CA per test process under the temp directory, a certificate per name on demand.
/// Not for a real fleet (the CA key is next to the certificates).
pub mod testing {
    use super::*;
    use std::sync::{Mutex, OnceLock};

    fn root() -> &'static (PathBuf, Mutex<Ca>) {
        static R: OnceLock<(PathBuf, Mutex<Ca>)> = OnceLock::new();
        R.get_or_init(|| {
            let d = std::env::temp_dir().join(format!("rii-test-pki-{}", std::process::id()));
            let _ = std::fs::remove_dir_all(&d);
            let ca = Ca::create(&d.join("ca"), 7).expect("a CA for the tests");
            (d, Mutex::new(ca))
        })
    }

    /// The directory a certificate `name` lives in, made with `what`; one directory per (name, variant).
    pub fn dir_for(name: &str, variant: &str, what: &Issue) -> PathBuf {
        let (d, ca) = root();
        let out = d.join(variant).join(name);
        let _guard = ca.lock().unwrap();
        if !out.join(format!("{name}.crt")).exists() {
            _guard
                .issue(&out, name, what)
                .expect("a certificate for the tests");
        }
        out
    }

    /// The test fleet's certificate for `name` (valid, signed by the test CA).
    pub fn tls(name: &str) -> Tls {
        Tls::load(&dir_for(name, "ok", &Issue::default()), name).expect("the test certificate")
    }

    /// A certificate for `name` signed by ANOTHER CA (a stranger's), for the refusal tests.
    pub fn stranger(name: &str) -> Tls {
        static OTHER: OnceLock<(PathBuf, Mutex<Ca>)> = OnceLock::new();
        let (d, ca) = OTHER.get_or_init(|| {
            let d =
                std::env::temp_dir().join(format!("rii-test-pki-stranger-{}", std::process::id()));
            let _ = std::fs::remove_dir_all(&d);
            let ca = Ca::create(&d.join("ca"), 7).expect("a CA for the tests");
            (d, Mutex::new(ca))
        });
        let out = d.join(name);
        let g = ca.lock().unwrap();
        if !out.join(format!("{name}.crt")).exists() {
            g.issue(&out, name, &Issue::default()).unwrap();
        }
        // It trusts the real fleet's CA (to check the server it calls) but its own certificate is from another CA.
        std::fs::copy(root().0.join("ca").join(CA_CERT), out.join(CA_CERT)).unwrap();
        Tls::load(&out, name).expect("the stranger's certificate")
    }

    /// A certificate of `name` signed by the test CA that has already expired.
    pub fn expired(name: &str) -> Tls {
        let t = now_unix();
        let dir = dir_for(
            name,
            "expired",
            &Issue {
                window: Some((t - 7200, t - 3600)),
                ..Issue::default()
            },
        );
        Tls::load(&dir, name).expect("the expired certificate")
    }

    /// A client that trusts the fleet CA but presents NO certificate, and one that dials in plain HTTP is a bare `reqwest::Client`.
    pub fn anonymous() -> reqwest::Client {
        let mut roots = RootCertStore::empty();
        let ca = ca_dir().join(CA_CERT);
        for c in CertificateDer::pem_file_iter(&ca).unwrap() {
            roots.add(c.unwrap()).unwrap();
        }
        let mut cfg = ClientConfig::builder_with_provider(Arc::new(default_provider()))
            .with_safe_default_protocol_versions()
            .unwrap()
            .with_root_certificates(roots)
            .with_no_client_auth();
        cfg.alpn_protocols = vec![b"http/1.1".to_vec()];
        reqwest::Client::builder()
            .use_preconfigured_tls(cfg)
            .connect_timeout(Duration::from_secs(5))
            .build()
            .unwrap()
    }

    /// The test CA's certificate directory entry for a name (the PEM files), e.g. for Zenoh.
    pub fn ca_dir() -> PathBuf {
        root().0.join("ca")
    }
}
