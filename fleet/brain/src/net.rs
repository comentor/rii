//! Zenoh for one process: gossip in and out, telemetry, events, the retained site, the control
//! topic. Peer mode, no router: every process listens on its own endpoint and connects to the
//! others (a peer that is not up yet is retried in the background, Zenoh's default for peers).
//!
//! Fault injection for tests and demos: `loss` drops an incoming gossip message, `delay` holds it
//! back a uniform time (sim seconds) before the brain sees it.

use crate::wire::{control_key, event_key, site_key, swarm_key, telemetry_key, Envelope};
use anyhow::{anyhow, Context, Result};
use serde_json::Value;
use std::path::PathBuf;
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
    /// (`--zenoh-open`): the Zenoh plane has no authentication.
    pub open: bool,
}

/// The local mesh on one machine: hub `h` (0-based, site order) on `base + 1 + h`, drone `i` on
/// `base + 10 + i`. Every process connects to all the others.
pub fn local_mesh(base: u16, hubs: usize, drones: usize, me: Option<u16>) -> (Vec<String>, Vec<String>) {
    let ports: Vec<u16> = (0..hubs as u16).map(|h| base + 1 + h).chain((1..=drones as u16).map(|i| base + 10 + i)).collect();
    let ep = |p: u16| format!("tcp/127.0.0.1:{p}");
    let listen = me.map(|p| vec![ep(p)]).unwrap_or_default();
    let connect = ports.iter().filter(|p| Some(**p) != me).map(|p| ep(*p)).collect();
    (listen, connect)
}

struct Gate {
    loss: f64,
    delay: (f64, f64),
    scale: f64,
    rng: Rng,
}

type Queue = Arc<Mutex<Vec<(Instant, Vec<u8>)>>>;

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
    if !cfg.listen.is_empty() {
        z.insert_json5("listen/endpoints", &serde_json::to_string(&cfg.listen)?).map_err(zerr("listen/endpoints"))?;
    }
    if !cfg.connect.is_empty() {
        z.insert_json5("connect/endpoints", &serde_json::to_string(&cfg.connect)?).map_err(zerr("connect/endpoints"))?;
    }
    if cfg.config.is_none() && !cfg.open {
        // No authentication on this plane: with no endpoint given it listens on loopback only, and it never
        // scouts the LAN by multicast. Wider exposure is a choice: explicit --listen endpoints, or --zenoh-open.
        if cfg.listen.is_empty() {
            z.insert_json5("listen/endpoints", "[\"tcp/127.0.0.1:0\"]").map_err(zerr("listen/endpoints"))?;
        }
        z.insert_json5("scouting/multicast/enabled", "false").map_err(zerr("scouting"))?;
    } else if cfg.config.is_none() && (!cfg.listen.is_empty() || !cfg.connect.is_empty()) {
        // --zenoh-open with explicit endpoints: still no multicast scouting.
        z.insert_json5("scouting/multicast/enabled", "false").map_err(zerr("scouting"))?;
    }
    zenoh::open(z).wait().map_err(zerr("cannot open a Zenoh session"))
}

impl Net {
    /// Opens the session and declares this device's keys. `scale`: sim seconds per wall second,
    /// to turn the injected delay into wall time.
    pub fn open(cfg: &NetCfg, prefix: &str, device: &str, scale: f64) -> Result<Net> {
        let session = session(cfg)?;
        let queue: Queue = Arc::new(Mutex::new(vec![]));
        let garbage = Arc::new(Mutex::new(0u32));
        let gate = Arc::new(Mutex::new(Gate { loss: cfg.loss, delay: cfg.delay, scale, rng: Rng(cfg.seed ^ 0x4E37_0000 ^ device.bytes().fold(0u64, |a, b| a.wrapping_mul(31).wrapping_add(b as u64))) }));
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
                q.lock().unwrap().push((due, s.payload().to_bytes().to_vec()));
            })
            .wait()
            .map_err(zerr("swarm subscriber"))?;
        let control = Arc::new(Mutex::new(None));
        let c = control.clone();
        let control_sub = session
            .declare_subscriber(control_key(prefix, device))
            .callback(move |s| {
                let v: Option<Value> = s.payload().try_to_string().ok().and_then(|t| serde_json::from_str(&t).ok());
                if let Some(h) = v.and_then(|v| v["human"].as_bool()) {
                    *c.lock().unwrap() = Some(h);
                }
            })
            .wait()
            .map_err(zerr("control subscriber"))?;
        let pubr = |k: String| session.declare_publisher(k).wait().map_err(zerr("publisher"));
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
        let _ = self.swarm.put(serde_json::to_vec(e).unwrap()).wait();
    }
    pub fn telemetry(&self, v: &Value) {
        let _ = self.telemetry.put(v.to_string()).wait();
    }
    pub fn event(&self, e: &rii_proto::FleetEvent) {
        let _ = self.event.put(serde_json::to_vec(e).unwrap()).wait();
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
        self.session.put(key, json).wait().map_err(zerr("site put"))?;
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
    let mut v: Value = serde_json::from_str(&std::fs::read_to_string(dir.join("site.json")).context("site.json")?).context("site.json")?;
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
        assert_eq!(c, vec!["tcp/127.0.0.1:7741", "tcp/127.0.0.1:7742", "tcp/127.0.0.1:7751", "tcp/127.0.0.1:7753", "tcp/127.0.0.1:7754"]);
        let (l, c) = local_mesh(7740, 2, 4, None);
        assert!(l.is_empty() && c.len() == 6);
    }
}
