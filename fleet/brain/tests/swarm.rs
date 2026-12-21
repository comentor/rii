//! The swarm as real processes: 2 hubs + 4 drones of the `brain` binary on localhost, a Zenoh
//! peer mesh, kinematic bodies, accelerated time. What is judged comes from each drone's own
//! state log (state.jsonl, one line per change, exact to the 0.1 s step on the shared clock) and
//! its events (events.jsonl).

use patrol_core::Params;
use serde_json::Value;
use std::collections::BTreeMap;
use std::path::{Path, PathBuf};
use std::process::{Child, Command, Stdio};
use std::sync::Mutex;
use std::time::{Duration, SystemTime, UNIX_EPOCH};

/// One swarm at a time: two at once would share the CPU and the clock's slack.
static ONE_AT_A_TIME: Mutex<()> = Mutex::new(());

fn unix() -> f64 {
    SystemTime::now()
        .duration_since(UNIX_EPOCH)
        .unwrap()
        .as_secs_f64()
}

struct Swarm {
    dir: PathBuf,
    site: PathBuf,
    base: u16,
    epoch: f64,
    scale: f64,
    kids: Vec<(String, Child)>,
}

impl Swarm {
    fn start(name: &str, base: u16, scale: f64, extra: &[&str]) -> Swarm {
        let dir = std::env::temp_dir().join(format!("brain-swarm-{name}-{}", std::process::id()));
        let _ = std::fs::remove_dir_all(&dir);
        std::fs::create_dir_all(&dir).unwrap();
        let site = Path::new(env!("CARGO_MANIFEST_DIR")).join("../../patrol/site-bc");
        let epoch = (unix() * 1000.0).round() / 1000.0;
        let common: Vec<String> = [
            "--site",
            site.to_str().unwrap(),
            "--mesh-base",
            &base.to_string(),
            "--epoch",
            &epoch.to_string(),
            "--time-scale",
            &scale.to_string(),
        ]
        .iter()
        .map(|s| s.to_string())
        .chain(extra.iter().map(|s| s.to_string()))
        .collect();
        let mut kids = vec![];
        let mut spawn = |dev: String, args: Vec<String>| {
            let log = std::fs::File::create(dir.join(format!("{dev}.log"))).unwrap();
            let mut c = Command::new(env!("CARGO_BIN_EXE_brain"));
            for k in [
                "RII_KIND",
                "RII_INDEX",
                "RII_NAME",
                "RII_WORK",
                "RII_ROOT",
                "RII_RELEASE",
                "RII_SITE",
            ] {
                c.env_remove(k);
            }
            let child = c
                .args(&args)
                .args(&common)
                .stdin(Stdio::null())
                .stdout(log.try_clone().unwrap())
                .stderr(log)
                .spawn()
                .unwrap();
            kids.push((dev, child));
        };
        for hub in ["beach", "hill"] {
            spawn(
                format!("hub-{hub}"),
                vec!["--role".into(), "hub".into(), "--hub".into(), hub.into()],
            );
        }
        for i in 1..=4 {
            let work = dir.join(format!("d{i}"));
            spawn(
                format!("d{i}"),
                vec![
                    "--role".into(),
                    "drone".into(),
                    "--id".into(),
                    i.to_string(),
                    "--logic".into(),
                    "v2".into(),
                    "--work".into(),
                    work.to_str().unwrap().into(),
                    "--fresh".into(),
                ],
            );
        }
        Swarm {
            dir,
            site,
            base,
            epoch,
            scale,
            kids,
        }
    }

    fn sim_now(&self) -> f64 {
        (unix() - self.epoch) * self.scale
    }

    /// How far apart two processes' sim clocks may be. They share one epoch, but each stamps its events from its own
    /// read of the wall clock, multiplied by the time scale: two processes 10 ms of wall time apart (a loaded runner) are
    /// 0.3 sim s apart at 30x. The stated tolerance is 50 ms of wall time, so 1.5 sim s at 30x.
    fn skew(&self) -> f64 {
        0.05 * self.scale
    }

    fn log_tail(&self, dev: &str) -> String {
        let t = std::fs::read_to_string(self.dir.join(format!("{dev}.log"))).unwrap_or_default();
        t.lines()
            .rev()
            .take(15)
            .collect::<Vec<_>>()
            .into_iter()
            .rev()
            .collect::<Vec<_>>()
            .join("\n")
    }

    /// Waits until sim time `t`; panics if a process died that was not killed on purpose.
    fn wait_sim(&mut self, t: f64) {
        while self.sim_now() < t {
            let mut dead = None;
            for (dev, c) in self.kids.iter_mut() {
                if let Ok(Some(st)) = c.try_wait() {
                    if !dev.ends_with("(killed)") {
                        dead = Some((dev.clone(), st));
                    }
                }
            }
            if let Some((dev, st)) = dead {
                panic!("{dev} exited ({st}):\n{}", self.log_tail(&dev));
            }
            std::thread::sleep(Duration::from_millis(50));
        }
    }

    /// `brain --role control`: a person takes `dev` over (true) or gives it back (false). Returns the
    /// sim times before and after (the control process waits for its peers, then puts once).
    fn control(&self, dev: &str, human: bool) -> (f64, f64) {
        let before = self.sim_now();
        let id = &dev[1..];
        let out = Command::new(env!("CARGO_BIN_EXE_brain"))
            .args([
                "--role",
                "control",
                "--id",
                id,
                "--human",
                &human.to_string(),
                "--site",
                self.site.to_str().unwrap(),
                "--mesh-base",
                &self.base.to_string(),
            ])
            .env_remove("RII_KIND")
            .output()
            .unwrap();
        assert!(
            out.status.success(),
            "control: {}",
            String::from_utf8_lossy(&out.stderr)
        );
        (before, self.sim_now())
    }

    /// SIGKILL: the process gets no chance to say goodbye. Returns the sim time of the kill.
    fn kill(&mut self, dev: &str) -> f64 {
        let (name, c) = self.kids.iter_mut().find(|(d, _)| d == dev).unwrap();
        c.kill().unwrap();
        let t = (unix() - self.epoch) * self.scale;
        c.wait().unwrap();
        *name = format!("{dev}(killed)");
        t
    }

    fn stop(&mut self) {
        for (_, c) in self.kids.iter_mut() {
            // SAFETY: kill takes two integers and touches no memory; the pid is of a child this test started and has
            // not yet waited for, so it cannot have been reused, and a child that already exited just gives ESRCH.
            unsafe {
                libc::kill(c.id() as i32, libc::SIGTERM);
            }
        }
        for (_, c) in self.kids.iter_mut() {
            for _ in 0..60 {
                if matches!(c.try_wait(), Ok(Some(_))) {
                    break;
                }
                std::thread::sleep(Duration::from_millis(50));
            }
            let _ = c.kill();
            let _ = c.wait();
        }
    }

    fn lines(&self, dev: &str, file: &str) -> Vec<Value> {
        std::fs::read_to_string(self.dir.join(dev).join(file))
            .unwrap_or_default()
            .lines()
            .filter_map(|l| serde_json::from_str(l).ok())
            .collect()
    }
}

impl Drop for Swarm {
    fn drop(&mut self) {
        for (_, c) in self.kids.iter_mut() {
            let _ = c.kill();
            let _ = c.wait();
        }
    }
}

const DRONES: [&str; 4] = ["d1", "d2", "d3", "d4"];

/// (drone, sector, from, to): every stretch a drone owned a sector, from its own log.
fn ownership(s: &Swarm, end: &BTreeMap<String, f64>) -> Vec<(String, u64, f64, f64)> {
    let mut out = vec![];
    for d in DRONES {
        let recs = s.lines(d, "state.jsonl");
        for (i, r) in recs.iter().enumerate() {
            if r["owned"] == true {
                let from = r["sim_t"].as_f64().unwrap();
                let to = recs
                    .get(i + 1)
                    .and_then(|n| n["sim_t"].as_f64())
                    .unwrap_or(end[d]);
                out.push((d.to_string(), r["sector"].as_u64().unwrap(), from, to));
            }
        }
    }
    out
}

/// Every pair of stretches where two drones owned one sector at the same time.
fn double_owners(own: &[(String, u64, f64, f64)]) -> Vec<String> {
    let mut bad = vec![];
    for (i, a) in own.iter().enumerate() {
        for b in &own[i + 1..] {
            if a.0 != b.0 && a.1 == b.1 {
                let overlap = a.3.min(b.3) - a.2.max(b.2);
                if overlap > 1e-6 {
                    bad.push(format!(
                        "sector {}: {} [{:.1}, {:.1}) and {} [{:.1}, {:.1})",
                        a.1, a.0, a.2, a.3, b.0, b.2, b.3
                    ));
                }
            }
        }
    }
    bad
}

/// The fewest drones in the air at any moment in [from, to], from the drones' own logs.
fn airborne_min(s: &Swarm, from: f64, to: f64) -> (usize, f64) {
    let mut changes: Vec<(f64, usize, bool)> = vec![];
    for (i, d) in DRONES.iter().enumerate() {
        for r in s.lines(d, "state.jsonl") {
            changes.push((
                r["sim_t"].as_f64().unwrap(),
                i,
                r["landed"] == false && r["lost"] == false,
            ));
        }
    }
    changes.sort_by(|a, b| a.0.partial_cmp(&b.0).unwrap());
    let mut air = [false; 4];
    let mut k = 0;
    while k < changes.len() && changes[k].0 <= from {
        air[changes[k].1] = changes[k].2;
        k += 1;
    }
    let (mut min, mut at) = (air.iter().filter(|a| **a).count(), from);
    while k < changes.len() && changes[k].0 <= to {
        let t = changes[k].0;
        while k < changes.len() && changes[k].0 == t {
            air[changes[k].1] = changes[k].2;
            k += 1;
        }
        let n = air.iter().filter(|a| **a).count();
        if n < min {
            (min, at) = (n, t);
        }
    }
    (min, at)
}

#[test]
fn thirty_sim_minutes_under_loss_and_delay_one_owner_per_sector_two_in_the_air_nobody_empty() {
    let _one = ONE_AT_A_TIME.lock().unwrap_or_else(|e| e.into_inner());
    // 5 % of the gossip lost and 0..0.5 s of delay on every receiver; 30 sim minutes at x30.
    let mut s = Swarm::start(
        "loss",
        17740,
        30.0,
        &["--net-loss", "0.05", "--net-delay", "0,0.5", "--seed", "4"],
    );
    let minutes = 30.0;
    s.wait_sim(minutes * 60.0 + 1.0);
    let end = s.sim_now();
    s.stop();

    let ends: BTreeMap<String, f64> = DRONES.iter().map(|d| (d.to_string(), end)).collect();
    let own = ownership(&s, &ends);
    let bad = double_owners(&own);
    assert!(bad.is_empty(), "two owners of a sector: {bad:?}");
    let sectors: std::collections::BTreeSet<u64> = own.iter().map(|o| o.1).collect();
    assert_eq!(
        sectors.len(),
        4,
        "every sector had an owner at some point: {sectors:?}"
    );

    let (air, at) = airborne_min(&s, 60.0, minutes * 60.0);
    assert!(air >= 2, "only {air} in the air at {at:.1} s");

    let mut landings = vec![];
    for d in DRONES {
        let recs = s.lines(d, "state.jsonl");
        assert!(
            recs.iter().all(|r| r["lost"] == false),
            "{d} ran its battery empty"
        );
        for e in s
            .lines(d, "events.jsonl")
            .iter()
            .filter(|e| e["kind"] == "energy.landed")
        {
            landings.push((d, e["data"]["battery"].as_f64().unwrap()));
        }
    }
    assert!(
        landings.len() >= 4,
        "the drones landed and charged: {landings:?}"
    );
    let lowest = landings.iter().map(|l| l.1).fold(1.0, f64::min);
    assert!(
        lowest >= 0.18,
        "a landing below the 0.18 bound: {landings:?}"
    );
    // health.json: the last sortie's numbers, as the rii agent reads them.
    for d in DRONES {
        let h: Value = serde_json::from_str(
            &std::fs::read_to_string(s.dir.join(d).join("health.json")).unwrap(),
        )
        .unwrap();
        assert_eq!(h["stub"], false);
        assert_eq!(h["numbers"]["auction_conflicts"], 0.0, "{d}: {h}");
        // `at` is the wall time the report was written: the core only has the sim clock (it leaves 0.0 in its own
        // report), and the process stamps the time before it writes the file. A report at 0.0 would look like 1970.
        let at = h["at"].as_f64().unwrap();
        assert!(at >= s.epoch && at <= unix(), "{d}: health.json says it was written at {at}; the swarm started at {} and it is {} now", s.epoch, unix());
    }
    println!("loss/delay run: {} ownership stretches, airborne min {air}, {} landings, lowest {lowest:.3}", own.len(), landings.len());
}

/// What it checks: every survivor drops the killed drone after the liveness window and names its sector free, and no sector
/// ever has two owners. What it does not check: that any peer takes the orphaned sector. Nothing in the swarm guarantees
/// that (see the comment below and docs/limits.md), so a takeover is watched for, printed and not required.
#[test]
fn a_killed_drone_is_dropped_after_the_liveness_window_and_its_sector_is_named_free() {
    let _one = ONE_AT_A_TIME.lock().unwrap_or_else(|e| e.into_inner());
    let mut s = Swarm::start("kill", 17840, 30.0, &[]);
    // As the twin's test: drone 2 silenced at 300 s (every drone owns a sector by then).
    s.wait_sim(300.0);
    let victim = "d2";
    let before = s.lines(victim, "state.jsonl");
    let sector = before
        .last()
        .filter(|r| r["owned"] == true)
        .and_then(|r| r["sector"].as_u64())
        .expect("d2 owns a sector at 300 s");
    let killed_at = s.kill(victim);

    // What the brain guarantees is that the sector is FREE after the liveness window (checked below). Whether a
    // peer then takes it is not guaranteed: patrol-core re-auctions it only when a drone is free to bid, and a
    // bidder prefers cost minus half the mean age, so a drone that lands usually bids for its own home sector
    // again (the mean age of a patrolled sector is as high as that of an orphaned one: a sweep stamps only the
    // strip it flies, and transits stamp the orphan). On the bc site it was retaken 490 to 670 s after the kill in most
    // runs, 1544 s in one, and not within 2700 s in three; the twin (deterministic) says 1543 s. So the test watches for the takeover for
    // a while, checks it is sane when it happens, and does not fail when it does not (docs/brain.md, README).
    const RETAKE_WATCH_S: f64 = 1200.0;
    let mut taken: Option<(String, f64)> = None;
    while s.sim_now() < killed_at + RETAKE_WATCH_S && taken.is_none() {
        s.wait_sim(s.sim_now() + 10.0);
        for d in DRONES.iter().filter(|d| **d != victim) {
            if let Some(r) = s.lines(d, "state.jsonl").iter().find(|r| {
                r["owned"] == true
                    && r["sector"].as_u64() == Some(sector)
                    && r["sim_t"].as_f64().unwrap() > killed_at
            }) {
                taken = Some((d.to_string(), r["sim_t"].as_f64().unwrap()));
            }
        }
    }
    s.wait_sim(s.sim_now() + 5.0);
    let end = s.sim_now();
    s.stop();

    // Every survivor dropped d2 once it had been silent for the liveness window (5 s) and freed its sector. The window runs
    // from the last message heard, not from the kill: that message is up to one publish period older than the kill, more
    // on a loaded machine where the victim was not scheduled (a Linux runner: 4.28 s after the kill, a macOS runner: 3.55 s),
    // and each survivor stamps its event on its own clock (`Swarm::skew`). So the lower bound is the window less one
    // period and the skew.
    let p = Params::default();
    let (low, high) = (
        p.peer_timeout - p.pub_period - s.skew(),
        p.peer_timeout + 1.0,
    );
    for d in DRONES.iter().filter(|d| **d != victim) {
        let lost = s
            .lines(d, "events.jsonl")
            .into_iter()
            .find(|e| e["kind"] == "link.peer_lost" && e["data"]["peer"] == victim)
            .unwrap_or_else(|| panic!("{d} never dropped {victim}"));
        let after = lost["sim_t"].as_f64().unwrap() - killed_at;
        assert!(
            (low..=high).contains(&after),
            "{d} dropped {victim} {after:.2} s after the kill (window {} s, allowed {low:.2} to {high:.2})",
            p.peer_timeout
        );
        assert_eq!(
            lost["data"]["sector"].as_u64(),
            Some(sector),
            "{d}: the sector named free"
        );
        println!("{d} dropped {victim} {after:.2} s after the kill");
    }
    match taken {
        Some((by, at)) => {
            assert!(at - killed_at >= low, "taken over before the liveness window ran out: {:.1} s", at - killed_at);
            println!("sector {sector} taken over by {by} {:.1} s after the kill", at - killed_at);
        }
        None => println!("sector {sector} still ownerless {RETAKE_WATCH_S} s after the kill (free to bid, nobody bid for it: documented limit)"),
    }

    let mut ends: BTreeMap<String, f64> = DRONES.iter().map(|d| (d.to_string(), end)).collect();
    ends.insert(victim.into(), killed_at);
    let bad = double_owners(&ownership(&s, &ends));
    assert!(bad.is_empty(), "two owners of a sector: {bad:?}");
}

#[test]
fn a_person_takes_a_drone_over_its_peers_hear_it_and_the_brain_rejoins_when_given_back() {
    let _one = ONE_AT_A_TIME.lock().unwrap_or_else(|e| e.into_inner());
    let mut s = Swarm::start("hand", 17940, 30.0, &[]);
    let pilot = "d3";
    s.wait_sim(300.0);
    let sector = s
        .lines(pilot, "state.jsonl")
        .last()
        .filter(|r| r["owned"] == true)
        .and_then(|r| r["sector"].as_u64())
        .expect("d3 owns a sector at 300 s");
    let (take0, take1) = s.control(pilot, true);
    s.wait_sim(take1 + 120.0);
    let (give0, give1) = s.control(pilot, false);
    s.wait_sim(give1 + 300.0);
    let end = s.sim_now();
    s.stop();

    // The pilot's own log: a manual stretch from the takeover to the hand-back, owning nothing, in the air.
    let recs = s.lines(pilot, "state.jsonl");
    let first = recs
        .iter()
        .position(|r| r["human"] == true)
        .expect("d3 never went manual");
    let took = recs[first]["sim_t"].as_f64().unwrap();
    assert!(
        (take0..=take1 + 1.0).contains(&took),
        "manual at {took:.1}, the put was in [{take0:.1}, {take1:.1}]"
    );
    let back = recs
        .iter()
        .position(|r| r["human"] == false && r["sim_t"].as_f64().unwrap() > took)
        .expect("d3 never came back to the brain");
    let gave = recs[back]["sim_t"].as_f64().unwrap();
    assert!(
        (give0..=give1 + 1.0).contains(&gave),
        "back at {gave:.1}, the put was in [{give0:.1}, {give1:.1}]"
    );
    for r in &recs[first..back] {
        assert_eq!(r["phase"], "manual", "{r}");
        assert!(
            r["owned"] == false && r["landed"] == false,
            "a manual drone owns no sector and stays in the air: {r}"
        );
    }
    assert_ne!(recs[back]["phase"], "manual", "{}", recs[back]);
    let events = s.lines(pilot, "events.jsonl");
    let took_over = events
        .iter()
        .find(|e| e["kind"] == "human.took_over")
        .expect("d3 said a person flies it");
    assert_eq!(
        took_over["data"]["sector"].as_u64(),
        Some(sector),
        "the sector given up: {took_over}"
    );

    // Every peer heard it within a couple of seconds, both ways. The lag runs from the pilot's own events, logged at the
    // moment it happened: state.jsonl is sampled periodically, so its first `human` change can come after a peer's event.
    let released = events
        .iter()
        .find(|e| e["kind"] == "human.released")
        .expect("d3 said the brain flies it again");
    let (took_at, gave_at) = (
        took_over["sim_t"].as_f64().unwrap(),
        released["sim_t"].as_f64().unwrap(),
    );
    // A peer stamps its event on its own clock, so it can carry an earlier sim time than the pilot's event that caused it:
    // the lower bound is not 0 but minus the stated skew (`Swarm::skew`).
    let skew = s.skew();
    for d in DRONES.iter().filter(|d| **d != pilot) {
        let ev = s.lines(d, "events.jsonl");
        for (kind, at) in [
            ("human.peer_took_over", took_at),
            ("human.peer_released", gave_at),
        ] {
            let e = ev
                .iter()
                .find(|e| e["kind"] == kind && e["data"]["peer"] == pilot)
                .unwrap_or_else(|| panic!("{d}: no {kind}"));
            let lag = e["sim_t"].as_f64().unwrap() - at;
            assert!(
                (-skew..=3.0).contains(&lag),
                "{d}: {kind} {lag:.2} s after it happened (allowed {:.2} to 3.0)",
                -skew
            );
        }
    }

    // The brain flies it again: d3 owns a sector or goes home to charge after the hand-back.
    let rejoined = recs[back..].iter().find(|r| r["owned"] == true).map(|r| {
        (
            format!("owns sector {}", r["sector"]),
            r["sim_t"].as_f64().unwrap(),
        )
    });
    let home = events
        .iter()
        .find(|e| e["kind"] == "energy.landed" && e["sim_t"].as_f64().unwrap() > gave)
        .map(|e| ("landed to charge".to_string(), e["sim_t"].as_f64().unwrap()));
    let (what, at) = rejoined
        .or(home)
        .expect("d3 neither patrolled nor landed after the hand-back");
    println!(
        "d3 manual {took:.1} → {gave:.1}; then {what} {:.1} s after the hand-back",
        at - gave
    );

    let ends: BTreeMap<String, f64> = DRONES.iter().map(|d| (d.to_string(), end)).collect();
    let bad = double_owners(&ownership(&s, &ends));
    assert!(bad.is_empty(), "two owners of a sector: {bad:?}");
}
