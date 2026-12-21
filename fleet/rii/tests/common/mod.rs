//! Shared by the test files that start whole worlds (two hubs, some drones, proxies) in one process.

use tokio::sync::{Semaphore, SemaphorePermit};

/// How many worlds one test binary runs at the same time.
///
/// Every agent, every proxy and every keep-alive connection between them keeps a descriptor open, and both
/// ends of each localhost connection live in the test process. Measured with the number of entries in
/// `/dev/fd`: a test process starts with 10, a world of two hubs and two drones holds about 45 at its peak,
/// one with three drones about 60, and the count is back at 10 for the next test (nothing leaks). The nine
/// tests of gate.rs at once come to about 450, which is more than the 256 descriptors a macOS shell gives a
/// process by default. Two worlds at a time stay far below that and cost only a little time.
#[allow(dead_code)] // each test file is a crate of its own and uses some of these helpers
static WORLDS: Semaphore = Semaphore::const_new(2);

/// The right to run one world; keep it for as long as the world lives.
#[allow(dead_code)] // each test file is a crate of its own and uses some of these helpers
pub async fn a_slot_for_one_world() -> SemaphorePermit<'static> {
    WORLDS
        .acquire()
        .await
        .expect("the semaphore of the worlds is never closed")
}

// ───────────────────────── trust: the operator's key and the devices' keys, for the test worlds ─────────────────────────

use rii_proto::trust::{Enrolment, KeyPair};
use std::sync::OnceLock;

/// The fleet's name in the test worlds.
pub const FLEET: &str = "fleet";

fn operator_file() -> &'static std::path::PathBuf {
    static F: OnceLock<std::path::PathBuf> = OnceLock::new();
    F.get_or_init(|| {
        let p = std::env::temp_dir().join(format!("rii-test-operator-{}.key", std::process::id()));
        let _ = std::fs::remove_file(&p);
        KeyPair::create(&p).expect("a key for the tests");
        p
    })
}

/// One operator key for the whole test process.
pub fn operator() -> KeyPair {
    KeyPair::load(operator_file()).unwrap()
}
pub fn operator_keys() -> Vec<String> {
    vec![operator().public_hex()]
}
/// The devices' keys of one world, as they are enrolled: the agents of the folder `root`'s parent share one set (a name like
/// `d1` is in every world, with another key in each).
pub fn enrolment_of(root: &std::path::Path) -> Enrolment {
    static E: OnceLock<std::sync::Mutex<std::collections::HashMap<std::path::PathBuf, Enrolment>>> =
        OnceLock::new();
    let key = root.parent().unwrap_or(root).to_path_buf();
    E.get_or_init(Default::default)
        .lock()
        .unwrap()
        .entry(key)
        .or_insert_with(Enrolment::shared)
        .clone()
}
/// The device's key (made under its root when there is none), enrolled; the value goes into the CLI's `Device`.
pub fn enrol(name: &str, root: &std::path::Path) -> Option<String> {
    let k = rii_agent::ensure_identity(root).unwrap();
    enrolment_of(root).enrol(name, &k);
    Some(k)
}
/// A fleet as the operator's rii sees it: it calls with the certificate named `operator`.
pub fn fleet(dir: std::path::PathBuf, devices: Vec<rii::Device>) -> rii::Fleet {
    rii::Fleet::new(dir, devices, rii_tls::testing::tls(rii_tls::OPERATOR))
        .unwrap()
        .with_fleet_name(FLEET)
        .with_operator(operator())
}

/// A client with the operator's certificate, for tests that talk to an agent by hand.
#[allow(dead_code)] // each test file is a crate of its own and uses some of these helpers
pub fn http() -> reqwest::Client {
    rii_tls::testing::tls(rii_tls::OPERATOR)
        .http(std::time::Duration::from_secs(5))
        .unwrap()
}

/// Serves `app` over mutual TLS (a certificate of the test fleet is demanded) as a stand-in for an agent: a recording proxy, a
/// hub that lies, a hub that is slow.
#[allow(dead_code)] // each test file is a crate of its own and uses some of these helpers
pub async fn serve_https(l: tokio::net::TcpListener, app: axum::Router) {
    let l = rii_agent::TlsListener::new(l, &rii_tls::testing::tls("fixture")).unwrap();
    axum::serve(l, app).await.unwrap()
}

/// A model on disk for the tests: the manifest `<dir>/<name>.toml` and the network it names beside it. The stub payloads
/// read their false alarms from the manifest's `stub_false_alarms` key (`false_alarms`), and `tag` makes the network differ.
#[allow(dead_code)] // each test file is a crate of its own and uses some of these helpers
pub fn write_model(
    dir: &std::path::Path,
    name: &str,
    tag: u8,
    false_alarms: u32,
) -> std::path::PathBuf {
    let b = rii_proto::model::testing::bundle_with(
        name,
        tag,
        &format!("stub_false_alarms = {false_alarms}\n"),
    );
    std::fs::create_dir_all(dir).unwrap();
    for (f, bytes) in &b.files {
        std::fs::write(dir.join(&f.name), bytes).unwrap();
    }
    let p = dir.join(format!("{name}.toml"));
    std::fs::write(&p, &b.manifest_bytes).unwrap();
    p
}
