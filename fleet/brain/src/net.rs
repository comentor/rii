//! Zenoh for one process: gossip in and out, telemetry, events, the retained site, the control
//! topic. Peer mode, no router: every process listens on its own endpoint and connects to the
//! others (a peer that is not up yet is retried in the background, Zenoh's default for peers).
//!
//! Fault injection for tests and demos: `loss` drops an incoming gossip message, `delay` holds it
//! back a uniform time (sim seconds) before the brain sees it.

use crate::wire::{control_key, event_key, site_key, swarm_key, telemetry_key, Envelope};
use anyhow::{anyhow, Context, Result};
use serde_json::Value;
use std::collections::VecDeque;
use std::path::PathBuf;
use std::sync::atomic::{AtomicU32, Ordering};
use std::sync::{Arc, Mutex};
use std::time::{Duration, Instant};
use twin::world::Rng;
use zenoh::pubsub::{Publisher, Subscriber};
use zenoh::query::Queryable;
use zenoh::{Config, Session, Wait};

#[derive(Clone, Debug, Default)]
pub struct NetCfg {
    /// Zenoh endpoints to listen on (`tcp/127.0.0.1:7751`).
    pub listen: Vec<String>,
    /// Endpoints of the peers.
    pub connect: Vec<String>,
    /// A Zenoh config file (json5); `listen`/`connect` are added to it.
    pub config: Option<PathBuf>,
    /// Probability that an incoming gossip message is lost.
    pub loss: f64,
    /// Extra delay of an incoming gossip message, uniform between the two, sim seconds.
    pub delay: (f64, f64),
    pub seed: u64,
    /// Zenoh's own defaults: listen on every interface and scout the LAN by multicast. Off unless asked for
    /// (`--zenoh-open`), and only with `tls`: a Zenoh link that leaves this machine is mutual TLS or it is not made.
    pub open: bool,
    /// Mutual TLS on every link, and the key expressions each peer may publish on. With it the endpoints are `tls/…`.
    pub tls: Option<NetTls>,
}

/// This process's side of the mutual TLS of the Zenoh links, and who may publish what.
#[derive(Clone, Debug)]
pub struct NetTls {
    /// The CA's certificate and this device's certificate and key (the name in the certificate is the device name).
    pub files: rii_tls::TlsFiles,
    /// The names of the devices of the fleet: each may put only under its own keys (`access_control`). Empty: no access control
    /// is configured here (a reader such as `rii-ui`, which only subscribes; the brains it connects to enforce).
    pub devices: Vec<String>,
    /// The names of the hubs among them (the ones that answer for `rii/site`).
    pub hubs: Vec<String>,
    /// The first part of every key (`rii`).
    pub prefix: String,
}

/// The endpoint scheme of the local mesh: `tcp` on loopback without TLS, `tls` with it.
pub fn scheme(tls: bool) -> &'static str {
    if tls {
        "tls"
    } else {
        "tcp"
    }
}

/// The keys one device may put on, and Zenoh's `access_control` for the fleet: `rii_tls::zenoh` (the key layout there is the one of
/// `wire.rs`; a test below holds the two together).
pub use rii_tls::zenoh::{access_control, own_keys};

/// The local mesh on one machine: hub `h` (0-based, site order) on `base + 1 + h`, drone `i` on
/// `base + 10 + i`. Every process connects to all the others.
pub fn local_mesh(
    base: u16,
    hubs: usize,
    drones: usize,
    me: Option<u16>,
) -> (Vec<String>, Vec<String>) {
    local_mesh_over("tcp", base, hubs, drones, me)
}

/// [`local_mesh`] with the endpoints of the scheme `proto` (`tcp`, or `tls` for mutual TLS).
pub fn local_mesh_over(
    proto: &str,
    base: u16,
    hubs: usize,
    drones: usize,
    me: Option<u16>,
) -> (Vec<String>, Vec<String>) {
    // A slot past port 65535 is left out (the brain refuses such a --mesh-base before it gets here).
    let slot = |n: usize| u16::try_from(base as usize + n).ok();
    let ports: Vec<u16> = (0..hubs)
        .filter_map(|h| slot(1 + h))
        .chain((1..=drones).filter_map(|i| slot(10 + i)))
        .collect();
    let ep = |p: u16| format!("{proto}/127.0.0.1:{p}");
    let listen = me.map(|p| vec![ep(p)]).unwrap_or_default();
    let connect = ports
        .iter()
        .filter(|p| Some(**p) != me)
        .map(|p| ep(*p))
        .collect();
    (listen, connect)
}

struct Gate {
    loss: f64,
    delay: (f64, f64),
    scale: f64,
    rng: Rng,
}

/// The largest gossip message taken in, bytes. A real one (a drone's state, a hub's pads) is a few kilobytes at most.
pub const MAX_GOSSIP_BYTES: usize = 64 * 1024;
/// The most messages waiting for their delay at once. A brain empties the queue every tick, so this is only reached by a
/// flood (or a process that has stopped reading); then the oldest are dropped.
pub const MAX_QUEUED: usize = 4096;

type Queue = Arc<Mutex<VecDeque<(Instant, Vec<u8>)>>>;

/// Puts one incoming payload on the queue, due at `due`. A payload over [`MAX_GOSSIP_BYTES`] is not taken; with
/// [`MAX_QUEUED`] messages waiting, the oldest is dropped to make room. Returns how many messages were shed (0 or 1).
fn enqueue(q: &mut VecDeque<(Instant, Vec<u8>)>, due: Instant, payload: &[u8]) -> u32 {
    if payload.len() > MAX_GOSSIP_BYTES {
        return 1;
    }
    let shed = (q.len() >= MAX_QUEUED) as u32;
    if shed == 1 {
        q.pop_front();
    }
    q.push_back((due, payload.to_vec()));
    shed
}

pub struct Net {
    pub session: Session,
    prefix: String,
    device: String,
    queue: Queue,
    control: Arc<Mutex<Option<bool>>>,
    swarm: Publisher<'static>,
    telemetry: Publisher<'static>,
    event: Publisher<'static>,
    _subs: Vec<Subscriber<()>>,
    _site: Option<Queryable<()>>,
    /// Gossip that was not taken in: over the size limit, or pushed out of a full queue.
    pub shed: Arc<AtomicU32>,
    /// Gossip that was not JSON of the schema.
    pub garbage: Arc<Mutex<u32>>,
}

fn zerr(what: &'static str) -> impl Fn(zenoh::Error) -> anyhow::Error {
    move |e| anyhow!("{what}: {e}")
}

pub fn session(cfg: &NetCfg) -> Result<Session> {
    let mut z = match &cfg.config {
        Some(p) => Config::from_file(p).map_err(zerr("zenoh config file"))?,
        None => Config::default(),
    };
    z.insert_json5("mode", "\"peer\"").map_err(zerr("mode"))?;
    // A link that leaves this machine is mutual TLS, or there is none: no plain endpoint but loopback, and Zenoh's open defaults
    // (every interface, multicast scouting) only with a certificate.
    let all: Vec<String> = cfg
        .listen
        .iter()
        .chain(cfg.connect.iter())
        .cloned()
        .collect();
    rii_tls::check_zenoh_endpoints(&all, cfg.tls.is_some(), cfg.open)?;
    if !cfg.listen.is_empty() {
        z.insert_json5("listen/endpoints", &serde_json::to_string(&cfg.listen)?)
            .map_err(zerr("listen/endpoints"))?;
    }
    if !cfg.connect.is_empty() {
        z.insert_json5("connect/endpoints", &serde_json::to_string(&cfg.connect)?)
            .map_err(zerr("connect/endpoints"))?;
    }
    if let Some(t) = &cfg.tls {
        for (k, v) in t.files.zenoh_keys() {
            z.insert_json5(&k, &v).map_err(zerr("tls"))?;
        }
        if !t.devices.is_empty() {
            z.insert_json5(
                "access_control",
                &access_control(&t.prefix, &t.devices, &t.hubs).to_string(),
            )
            .map_err(zerr("access_control"))?;
        }
        if cfg.listen.is_empty() && !cfg.open {
            z.insert_json5("listen/endpoints", "[\"tls/127.0.0.1:0\"]")
                .map_err(zerr("listen/endpoints"))?;
        }
        if cfg.listen.is_empty() && cfg.open {
            z.insert_json5("listen/endpoints", "[\"tls/0.0.0.0:0\"]")
                .map_err(zerr("listen/endpoints"))?;
        }
        if !cfg.open {
            z.insert_json5("scouting/multicast/enabled", "false")
                .map_err(zerr("scouting"))?;
        }
    } else if cfg.config.is_none() {
        // No certificate: this machine only. With no endpoint given it listens on loopback, and it never scouts the LAN.
        if cfg.listen.is_empty() {
            z.insert_json5("listen/endpoints", "[\"tcp/127.0.0.1:0\"]")
                .map_err(zerr("listen/endpoints"))?;
        }
        z.insert_json5("scouting/multicast/enabled", "false")
            .map_err(zerr("scouting"))?;
    }
    zenoh::open(z)
        .wait()
        .map_err(zerr("cannot open a Zenoh session"))
}

impl Net {
    /// Opens the session and declares this device's keys. `scale`: sim seconds per wall second,
    /// to turn the injected delay into wall time.
    pub fn open(cfg: &NetCfg, prefix: &str, device: &str, scale: f64) -> Result<Net> {
        let session = session(cfg)?;
        let queue: Queue = Arc::new(Mutex::new(VecDeque::new()));
        let shed = Arc::new(AtomicU32::new(0));
        let shed_in = shed.clone();
        let garbage = Arc::new(Mutex::new(0u32));
        let gate = Arc::new(Mutex::new(Gate {
            loss: cfg.loss,
            delay: cfg.delay,
            scale,
            rng: Rng(cfg.seed
                ^ 0x4E37_0000
                ^ device
                    .bytes()
                    .fold(0u64, |a, b| a.wrapping_mul(31).wrapping_add(b as u64))),
        }));
        let q = queue.clone();
        let me = swarm_key(prefix, device);
        let swarm_sub = session
            .declare_subscriber(swarm_key(prefix, "*"))
            .callback(move |s| {
                if s.key_expr().as_str() == me {
                    return;
                }
                let mut g = gate.lock().unwrap();
                if g.loss > 0.0 && g.rng.unit() < g.loss {
                    return;
                }
                let d = g.delay.0 + (g.delay.1 - g.delay.0) * g.rng.unit();
                let due = Instant::now() + Duration::from_secs_f64((d / g.scale).max(0.0));
                let n = enqueue(&mut q.lock().unwrap(), due, &s.payload().to_bytes());
                if n > 0 {
                    shed_in.fetch_add(n, Ordering::Relaxed);
                }
            })
            .wait()
            .map_err(zerr("swarm subscriber"))?;
        let control = Arc::new(Mutex::new(None));
        let c = control.clone();
        let control_sub = session
            .declare_subscriber(control_key(prefix, device))
            .callback(move |s| {
                let v: Option<Value> = s
                    .payload()
                    .try_to_string()
                    .ok()
                    .and_then(|t| serde_json::from_str(&t).ok());
                if let Some(h) = v.and_then(|v| v["human"].as_bool()) {
                    *c.lock().unwrap() = Some(h);
                }
            })
            .wait()
            .map_err(zerr("control subscriber"))?;
        let pubr = |k: String| {
            session
                .declare_publisher(k)
                .wait()
                .map_err(zerr("publisher"))
        };
        Ok(Net {
            swarm: pubr(swarm_key(prefix, device))?,
            telemetry: pubr(telemetry_key(prefix, device))?,
            event: pubr(event_key(prefix, device))?,
            session,
            prefix: prefix.into(),
            device: device.into(),
            queue,
            control,
            _subs: vec![swarm_sub, control_sub],
            _site: None,
            garbage,
            shed,
        })
    }

    /// The gossip that is due now, in arrival order.
    pub fn take_due(&self) -> Vec<Envelope> {
        let now = Instant::now();
        let mut q = self.queue.lock().unwrap();
        let mut due = vec![];
        q.retain(|(at, b)| {
            if *at <= now {
                due.push(b.clone());
                false
            } else {
                true
            }
        });
        drop(q);
        let mut out = vec![];
        for b in due {
            match serde_json::from_slice::<Envelope>(&b) {
                Ok(e) => out.push(e),
                Err(_) => *self.garbage.lock().unwrap() += 1,
            }
        }
        out
    }

    pub fn gossip(&self, e: &Envelope) {
        let _ = self.swarm.put(rii_proto::to_json(e).into_bytes()).wait();
    }
    pub fn telemetry(&self, v: &Value) {
        let _ = self.telemetry.put(v.to_string()).wait();
    }
    pub fn event(&self, e: &rii_proto::FleetEvent) {
        let _ = self.event.put(rii_proto::to_json(e).into_bytes()).wait();
    }
    /// An event with fields beyond [`rii_proto::FleetEvent`] (`sim_t`).
    pub fn event_value(&self, v: &Value) {
        let _ = self.event.put(v.to_string()).wait();
    }

    /// What a person on the control topic asked last (`{"human": true|false}`), once.
    pub fn take_control(&self) -> Option<bool> {
        self.control.lock().unwrap().take()
    }

    /// `rii/site`: put once, and answer every query for it after (the retained copy).
    pub fn serve_site(&mut self, json: String) -> Result<()> {
        let key = site_key(&self.prefix);
        let body = json.clone();
        let k = key.clone();
        let q = self
            .session
            .declare_queryable(key.clone())
            .callback(move |q| {
                let _ = q.reply(k.clone(), body.clone()).wait();
            })
            .wait()
            .map_err(zerr("site queryable"))?;
        self._site = Some(q);
        self.session
            .put(key, json)
            .wait()
            .map_err(zerr("site put"))?;
        Ok(())
    }

    pub fn device(&self) -> &str {
        &self.device
    }
}

/// The site for `rii/site`: site.json as it is, plus `rasters` with the `sectors` and `land`
/// rasters (and the heights) as arrays, row-major, row 0 = south. (site.json's own `sectors` is
/// the list of sectors and its `*_raster` keys name the .npy files, so the arrays get a key of
/// their own.)
pub fn site_json(dir: &std::path::Path, site: &patrol_core::Site) -> Result<String> {
    let mut v: Value =
        serde_json::from_str(&std::fs::read_to_string(dir.join("site.json")).context("site.json")?)
            .context("site.json")?;
    v["rasters"] = serde_json::json!({
        "rows": site.rows, "cols": site.cols, "cell_m": site.cell_m,
        "sectors": site.sectors,
        "land": site.heights.iter().map(|h| (*h > 0.0) as u8).collect::<Vec<_>>(),
        "heights_m": site.heights.iter().map(|h| crate::round1(*h as f64)).collect::<Vec<_>>(),
    });
    Ok(v.to_string())
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn the_local_mesh_connects_everyone_to_everyone_else() {
        let (l, c) = local_mesh(7740, 2, 4, Some(7752));
        assert_eq!(l, vec!["tcp/127.0.0.1:7752"]);
        assert_eq!(
            c,
            vec![
                "tcp/127.0.0.1:7741",
                "tcp/127.0.0.1:7742",
                "tcp/127.0.0.1:7751",
                "tcp/127.0.0.1:7753",
                "tcp/127.0.0.1:7754"
            ]
        );
        let (l, c) = local_mesh(7740, 2, 4, None);
        assert!(l.is_empty() && c.len() == 6);
        let (_, c) = local_mesh(65_530, 1, 3, None);
        assert_eq!(
            c,
            vec!["tcp/127.0.0.1:65531"],
            "slots past the last port are left out, not wrapped"
        );
    }

    #[test]
    fn the_gossip_queue_is_bounded_and_an_oversized_payload_is_not_taken() {
        let now = Instant::now();
        let mut q = VecDeque::new();
        assert_eq!(enqueue(&mut q, now, &vec![b'x'; MAX_GOSSIP_BYTES + 1]), 1);
        assert!(q.is_empty(), "an oversized payload is not queued");
        assert_eq!(
            enqueue(&mut q, now, &vec![b'x'; MAX_GOSSIP_BYTES]),
            0,
            "exactly the limit is taken"
        );
        q.clear();
        for i in 0..MAX_QUEUED {
            assert_eq!(enqueue(&mut q, now, &(i as u32).to_le_bytes()), 0);
        }
        assert_eq!(q.len(), MAX_QUEUED);
        // One more pushes the oldest out; the queue stays at its limit and keeps arrival order.
        assert_eq!(enqueue(&mut q, now, &(MAX_QUEUED as u32).to_le_bytes()), 1);
        assert_eq!(q.len(), MAX_QUEUED);
        assert_eq!(
            q.front().unwrap().1,
            1u32.to_le_bytes().to_vec(),
            "message 0 was the oldest and is gone"
        );
        assert_eq!(
            q.back().unwrap().1,
            (MAX_QUEUED as u32).to_le_bytes().to_vec()
        );
    }

    // ───────────── mutual TLS and access control on the Zenoh links (real sessions on loopback) ─────────────

    fn free_port() -> u16 {
        std::net::TcpListener::bind("127.0.0.1:0")
            .unwrap()
            .local_addr()
            .unwrap()
            .port()
    }

    fn secure(name: &str, tls: &rii_tls::Tls, listen: Option<u16>, connect: &[u16]) -> NetCfg {
        let devices = vec!["d1".to_string(), "d2".to_string()];
        NetCfg {
            listen: listen
                .map(|p| vec![format!("tls/127.0.0.1:{p}")])
                .unwrap_or_default(),
            connect: connect
                .iter()
                .map(|p| format!("tls/127.0.0.1:{p}"))
                .collect(),
            tls: Some(NetTls {
                files: tls.files(),
                devices,
                hubs: vec![],
                prefix: "rii".into(),
            }),
            seed: name.len() as u64,
            ..NetCfg::default()
        }
    }

    type Heard = Arc<Mutex<Vec<String>>>;

    fn listen_on(s: &Session) -> (Heard, Subscriber<()>) {
        let heard: Heard = Arc::default();
        let h = heard.clone();
        let sub = s
            .declare_subscriber("rii/**")
            .callback(move |sample| {
                h.lock().unwrap().push(format!(
                    "{}={}",
                    sample.key_expr(),
                    sample.payload().try_to_string().unwrap_or_default()
                ))
            })
            .wait()
            .unwrap();
        (heard, sub)
    }

    fn heard_within(h: &Heard, what: &str, secs: u64) -> bool {
        let end = Instant::now() + Duration::from_secs(secs);
        while Instant::now() < end {
            if h.lock().unwrap().iter().any(|x| x == what) {
                return true;
            }
            std::thread::sleep(Duration::from_millis(50));
        }
        false
    }

    #[test]
    fn on_tls_links_a_device_can_put_only_under_its_own_keys_and_the_ui_and_a_stranger_cannot_put_at_all(
    ) {
        let p1 = free_port();
        let d1 = session(&secure("d1", &rii_tls::testing::tls("d1"), Some(p1), &[])).unwrap();
        let d2 = session(&secure("d2", &rii_tls::testing::tls("d2"), None, &[p1])).unwrap();
        let ui = session(&secure("ui", &rii_tls::testing::tls("ui"), None, &[p1])).unwrap();
        // a peer with a certificate of another CA, and one that has none (plain TCP to the TLS port): neither is on a link
        let stranger = session(&secure(
            "op",
            &rii_tls::testing::stranger("d2"),
            None,
            &[p1],
        ))
        .unwrap();
        let plain = session(&NetCfg {
            connect: vec![format!("tcp/127.0.0.1:{p1}")],
            ..NetCfg::default()
        })
        .unwrap();
        let (h1, _s1) = listen_on(&d1);
        let (h2, _s2) = listen_on(&d2);
        let (h3, _s3) = listen_on(&ui);
        let (h4, _s4) = listen_on(&stranger);
        let (h5, _s5) = listen_on(&plain);
        std::thread::sleep(Duration::from_secs(2)); // the links come up in the background

        // what the owner of a key says is heard by the others, the UI included
        d1.put("rii/swarm/d1", "from-d1").wait().unwrap();
        assert!(
            heard_within(&h2, "rii/swarm/d1=from-d1", 5),
            "d2 hears d1 (the links are up)"
        );
        assert!(
            heard_within(&h3, "rii/swarm/d1=from-d1", 5),
            "the UI hears d1"
        );
        d2.put("rii/swarm/d2", "from-d2").wait().unwrap();
        assert!(
            heard_within(&h1, "rii/swarm/d2=from-d2", 5),
            "d1 hears d2 on d2's own key"
        );

        // and neither of them hears the fleet either
        assert!(
            h4.lock().unwrap().is_empty() && h5.lock().unwrap().is_empty(),
            "a peer with no right certificate heard the fleet: {:?} {:?}",
            h4.lock().unwrap(),
            h5.lock().unwrap()
        );
        // d2 speaks for d1, the UI speaks, a stranger speaks, a plain peer speaks: nobody hears any of it
        d2.put("rii/swarm/d1", "forged-by-d2").wait().unwrap();
        d2.put("rii/telemetry/d1", "forged-telemetry")
            .wait()
            .unwrap();
        ui.put("rii/swarm/d1", "forged-by-ui").wait().unwrap();
        stranger
            .put("rii/swarm/d1", "forged-by-stranger")
            .wait()
            .unwrap();
        plain.put("rii/swarm/d1", "forged-by-plain").wait().unwrap();
        // a marker that does get through, sent after them: when it is heard the forgeries have had their time
        d2.put("rii/swarm/d2", "marker").wait().unwrap();
        assert!(heard_within(&h1, "rii/swarm/d2=marker", 5));
        std::thread::sleep(Duration::from_millis(500));
        // (a session hears its own put locally, before any link: that is not a forgery that got through, so it is not counted)
        for (who, h, own) in [
            ("d1", &h1, &[][..]),
            ("d2", &h2, &["forged-by-d2", "forged-telemetry"][..]),
            ("the UI", &h3, &["forged-by-ui"][..]),
        ] {
            let all = h.lock().unwrap().clone();
            assert!(
                !all.iter()
                    .any(|x| x.contains("forged") && !own.iter().any(|o| x.contains(o))),
                "{who} heard a forgery: {all:?}"
            );
        }
        // and the operator's `control` may put on a drone's control key, which a device may not
        let op = session(&secure(
            "op",
            &rii_tls::testing::tls("operator"),
            None,
            &[p1],
        ))
        .unwrap();
        std::thread::sleep(Duration::from_secs(2));
        op.put("rii/control/d1", "take").wait().unwrap();
        assert!(
            heard_within(&h1, "rii/control/d1=take", 5),
            "the operator's control reaches the drone"
        );
        d2.put("rii/control/d1", "forged-control").wait().unwrap();
        std::thread::sleep(Duration::from_millis(800));
        assert!(
            !h1.lock()
                .unwrap()
                .iter()
                .any(|x| x.contains("forged-control")),
            "a device may not take another drone over"
        );
    }

    /// A TLS link whose peer stops while both ends are talking must not take the process down. With the unpatched
    /// zenoh-link-tls (one TLS stream used by the reading and the writing task at once) a brain of the demo died of
    /// SIGSEGV that way; see fleet/vendor/zenoh-link-tls/README.rii.md. A crash here kills the whole test binary. This is a
    /// smoke test only: it was run 9 times with the patch removed (3 at 12 rounds, 6 in release at 60 rounds) and did NOT crash, so it does not prove the fix; the
    /// evidence for the fix is the crash report and the reading of the upstream code.
    #[test]
    fn a_tls_link_that_breaks_while_both_ends_talk_does_not_crash_the_process() {
        for round in 0..12 {
            let p = free_port();
            let d1 = session(&secure("d1", &rii_tls::testing::tls("d1"), Some(p), &[])).unwrap();
            let d2 =
                Arc::new(session(&secure("d2", &rii_tls::testing::tls("d2"), None, &[p])).unwrap());
            let (h, _s) = listen_on(&d1);
            assert!(
                wait_for_link(&d2, &h, &d1),
                "round {round}: the link comes up"
            );
            let talk = std::thread::spawn({
                let d2 = d2.clone();
                move || {
                    for i in 0..400 {
                        let _ = d2.put("rii/swarm/d2", vec![b'x'; 2000 + i]).wait();
                    }
                }
            });
            for i in 0..200 {
                let _ = d1.put("rii/swarm/d1", vec![b'y'; 1500 + i]).wait();
                if i == 60 {
                    d1.close().wait().ok();
                    break;
                }
            }
            talk.join().unwrap();
        }
    }

    fn wait_for_link(d2: &Session, h: &Heard, d1: &Session) -> bool {
        let end = Instant::now() + Duration::from_secs(10);
        while Instant::now() < end {
            d2.put("rii/swarm/d2", "ping").wait().ok();
            if h.lock().unwrap().iter().any(|x| x.ends_with("=ping")) {
                return true;
            }
            let _ = d1;
            std::thread::sleep(Duration::from_millis(50));
        }
        false
    }

    #[test]
    fn a_zenoh_link_that_leaves_this_machine_is_tls_or_it_is_not_made() {
        let plain_wide = NetCfg {
            listen: vec!["tcp/0.0.0.0:7751".into()],
            ..NetCfg::default()
        };
        assert!(
            session(&plain_wide).is_err(),
            "a plain endpoint on every interface"
        );
        let plain_other = NetCfg {
            connect: vec!["tcp/10.0.0.12:7751".into()],
            ..NetCfg::default()
        };
        assert!(
            session(&plain_other).is_err(),
            "a plain endpoint on another machine"
        );
        let open = NetCfg {
            open: true,
            ..NetCfg::default()
        };
        assert!(
            session(&open).is_err(),
            "--zenoh-open without a certificate"
        );
        let t = rii_tls::testing::tls("d1");
        let mixed = NetCfg {
            connect: vec!["tcp/127.0.0.1:7751".into()],
            ..secure("d1", &t, None, &[])
        };
        assert!(
            session(&mixed).is_err(),
            "a plain endpoint next to a certificate"
        );
    }

    #[test]
    fn the_keys_of_the_access_control_are_the_keys_the_brain_publishes_on() {
        let own = own_keys("rii", "d1", true);
        for k in [
            swarm_key("rii", "d1"),
            telemetry_key("rii", "d1"),
            event_key("rii", "d1"),
            site_key("rii"),
        ] {
            assert!(own.contains(&k), "{k}");
        }
        assert_eq!(
            control_key("rii", "d1"),
            "rii/control/d1",
            "the access control lets the operator put on rii/control/**"
        );
    }
}
