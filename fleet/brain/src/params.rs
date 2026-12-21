//! Parameters and commands from mission control, on the brain's side (docs/params.md).
//!
//! The agent checks the signature and keeps what it accepted in `work/params.json` (a record) and `work/command.json` (a command);
//! this module reads them, checks the values once more with the brain's own envelope and ceiling, applies them from the next
//! decision step and writes back what is in force (`work/params-applied.json`) and which command it carried out
//! (`work/command-ack.json`). A command or a value is never dropped without a word: it is applied, or it is refused with a reason.

use crate::drone::DroneCore;
use crate::{round3, unix_now};
use patrol_core::{Command, Params, Phase};
use rii_proto::params::{
    check_values, lookup, AppliedParams, CommandAck, CommandOrder, Envelope, ParamsFile,
    CEILING_DEFAULT_M, CHARGE_S_DEFAULT, MIN_AGL_DEFAULT_M, THRESHOLD_DEFAULT,
};
use serde_json::{json, Value};
use std::collections::BTreeMap;
use std::path::{Path, PathBuf};

/// What the operator can change on this drone, and what it has been told to do.
#[derive(Clone, Debug)]
pub struct Live {
    /// The envelope of the release that runs (read from its `brain.toml`).
    pub env: Envelope,
    /// The highest height above ground this drone flies at. The registry's 120 m, unless the release itself declares a higher
    /// start-up height (a release that is built to fail on height, see docs/params.md); a live value never goes above 120.
    pub ceiling: f64,
    pub min_agl: f64,
    pub charge_s: f64,
    pub threshold: f64,
    /// The release's own values (start-up), to which a dropped override goes back.
    pub base: BTreeMap<String, f64>,
    /// The generation applied (0: none) and the highest seen, applied or refused.
    pub generation: u64,
    pub seen: u64,
    pub overridden: Vec<String>,
    pub applied_at: f64,
    pub refused: Vec<String>,
    /// `params-applied.json` is to be written.
    pub dirty: bool,
    // commands
    pub hold: bool,
    pub ret: bool,
    pub land: bool,
    pub down: bool,
    /// The `standby` file is there (a stand-down by hand or by the agent): kept apart from the `return` command.
    pub file_standby: bool,
    pub ack: Option<CommandAck>,
    pub ack_dirty: bool,
}

impl Live {
    pub fn new(env: Envelope, params: &Params, min_agl: f64, charge_s: f64) -> Live {
        let mut l = Live {
            env,
            ceiling: CEILING_DEFAULT_M.max(params.agl),
            min_agl,
            charge_s,
            threshold: THRESHOLD_DEFAULT,
            base: BTreeMap::new(),
            generation: 0,
            seen: 0,
            overridden: vec![],
            applied_at: 0.0,
            refused: vec![],
            dirty: true,
            hold: false,
            ret: false,
            land: false,
            down: false,
            file_standby: false,
            ack: None,
            ack_dirty: false,
        };
        l.base = l.values(params);
        l
    }

    /// Every parameter's value in force.
    pub fn values(&self, p: &Params) -> BTreeMap<String, f64> {
        [
            ("agl", p.agl),
            ("min_agl", self.min_agl),
            ("ceiling", self.ceiling),
            ("speed", p.speed),
            ("reserve", p.reserve),
            ("charge_to", p.charge_to),
            ("charge_s", self.charge_s),
            ("stagger_s", p.stagger_s),
            ("threshold", self.threshold),
        ]
        .into_iter()
        .map(|(k, v)| (k.to_string(), round3(v)))
        .collect()
    }
}

impl Default for Live {
    fn default() -> Live {
        Live::new(
            Envelope::default(),
            &Params::default(),
            MIN_AGL_DEFAULT_M,
            CHARGE_S_DEFAULT,
        )
    }
}

fn set_in(p: &mut Params, live: &mut Live, name: &str, v: f64) {
    match name {
        "agl" => p.agl = v,
        "speed" => p.speed = v,
        "reserve" => p.reserve = v,
        "charge_to" => p.charge_to = v,
        "stagger_s" => p.stagger_s = v,
        "min_agl" => live.min_agl = v,
        "ceiling" => live.ceiling = v,
        "charge_s" => live.charge_s = v,
        "threshold" => live.threshold = v,
        _ => {}
    }
}

impl DroneCore {
    /// The generation of the parameter record in force (None: the release's own values).
    pub fn params_generation(&self) -> Option<u64> {
        (self.live.generation > 0).then_some(self.live.generation)
    }

    /// The effective stand-down: the `standby` file, or a `return` command.
    pub fn refresh_standby(&mut self, now: f64) {
        let on = self.live.file_standby || self.live.ret;
        self.set_standby(now, on);
    }

    fn flying(&self) -> bool {
        self.state().landed.is_none() && !self.lost
    }

    /// Apply a record the agent kept. Nothing is applied unless every changed value passes (`lenient`: a value that does not pass is
    /// left out, as at a start after a release changed under a record). Returns whether `params-applied.json` changed.
    pub fn apply_file(&mut self, now: f64, f: &ParamsFile, lenient: bool) -> bool {
        if f.generation <= self.live.seen {
            return false;
        }
        self.live.seen = f.generation;
        let current = self.live.values(&self.cfg.params);
        // What the record would leave in force: the release's values with the record's on top.
        let mut want = self.live.base.clone();
        want.extend(f.values.iter().map(|(k, v)| (k.clone(), *v)));
        let flying = self.flying();
        let changed: BTreeMap<String, f64> = want
            .iter()
            .filter(|(k, v)| current.get(*k) != Some(*v))
            .map(|(k, v)| (k.clone(), *v))
            .collect();
        let mut refusals = vec![];
        let mut drop = vec![];
        for (k, v) in &changed {
            let one: BTreeMap<String, f64> = [(k.clone(), *v)].into();
            // A value is checked against the highest ceiling there is; two values of one record that disagree are checked below.
            let ceiling = self.live.ceiling.max(CEILING_DEFAULT_M);
            let why = if self.live.base.get(k) == Some(v) {
                // Going back to the release's own value is always allowed (it is what the release flies by itself).
                vec![]
            } else {
                check_values(&one, &self.live.env, flying, Some(ceiling))
            };
            if !why.is_empty() {
                refusals.extend(why);
                drop.push(k.clone());
            }
        }
        // Two values that cannot both be flown, with what is in force.
        let eff = |k: &str| want.get(k).copied().unwrap_or(0.0);
        let mut pair = vec![];
        if !drop.iter().any(|d| d == "agl" || d == "ceiling") && eff("agl") > eff("ceiling") {
            pair.push(format!(
                "agl {} is above the ceiling {} that would be in force",
                eff("agl"),
                eff("ceiling")
            ));
        }
        if !drop.iter().any(|d| d == "agl" || d == "min_agl") && eff("agl") < eff("min_agl") {
            pair.push(format!(
                "agl {} is below min_agl {} that would be in force",
                eff("agl"),
                eff("min_agl")
            ));
        }
        if !pair.is_empty() {
            refusals.extend(pair);
            if !lenient {
                drop = changed.keys().cloned().collect();
            }
        }
        if !refusals.is_empty() {
            for why in &refusals {
                self.ev(
                    now,
                    "warn",
                    "param.rejected",
                    format!("{} refuses generation {}: {why}", self.name(), f.generation),
                    json!({"generation": f.generation, "why": why, "by": f.by}),
                );
            }
            self.live.refused = refusals.clone();
            self.live.dirty = true;
            if !lenient {
                return true;
            }
            for k in &drop {
                want.insert(k.clone(), *self.live.base.get(k).unwrap_or(&0.0));
            }
        }
        // Apply.
        let mut p = self.cfg.params.clone();
        let mut live = self.live.clone();
        let mut line = vec![];
        let old = current;
        for (k, v) in &want {
            if old.get(k) != Some(v) {
                let unit = lookup(k).map_or("", |d| d.unit);
                line.push(format!(
                    "{k} {}→{v} {unit}",
                    old.get(k).copied().unwrap_or(0.0)
                ));
                set_in(&mut p, &mut live, k, *v);
            }
        }
        live.generation = f.generation;
        live.overridden = f
            .values
            .keys()
            .filter(|k| !drop.contains(k))
            .cloned()
            .collect();
        live.applied_at = unix_now();
        if refusals.is_empty() {
            live.refused.clear();
        }
        live.dirty = true;
        self.cfg.params = p.clone();
        self.brain.set_params(p.clone());
        self.vehicle.set_params(&p, live.charge_s, live.min_agl);
        if let Some(d) = self.detector.as_mut() {
            d.set_threshold(live.threshold);
        }
        self.live = live;
        self.ev(
            now,
            "info",
            "param.applied",
            format!("{} flies generation {}: {}", self.name(), f.generation, if line.is_empty() { "no value changed".into() } else { line.join(", ") }),
            json!({"generation": f.generation, "by": f.by, "changed": line, "values": self.live.values(&self.cfg.params)}),
        );
        true
    }

    /// What `params-applied.json` says.
    pub fn applied(&self) -> AppliedParams {
        AppliedParams {
            generation: self.live.generation,
            values: self.live.values(&self.cfg.params),
            overridden: self.live.overridden.clone(),
            at: self.live.applied_at,
            refused: self.live.refused.clone(),
        }
    }

    fn ack(&mut self, id: &str, name: &str, state: &str, why: &str) {
        self.live.ack = Some(CommandAck {
            id: id.into(),
            name: name.into(),
            state: state.into(),
            why: why.into(),
            at: unix_now(),
        });
        self.live.ack_dirty = true;
    }

    /// Carry out an operator's command, or refuse it with the reason.
    pub fn command(&mut self, now: f64, order: &CommandOrder) {
        let (id, name) = (order.id.as_str(), order.name.as_str());
        let refuse = |me: &mut DroneCore, why: String| {
            me.ev(
                now,
                "warn",
                "command.rejected",
                format!("{} refuses '{name}': {why}", me.name()),
                json!({"id": id, "name": name, "why": why}),
            );
            me.ack(id, name, "refused", &why);
        };
        if self.live.down {
            return refuse(self, "the drone has landed where it was and is down; it flies again after a person puts it back on a pad".into());
        }
        if self.lost {
            return refuse(self, "the drone is lost".into());
        }
        if self.human() {
            return refuse(
                self,
                "a person flies the drone; the mode switch wins".into(),
            );
        }
        let phase = self.brain.phase();
        let on_pad = self.state().landed.is_some();
        match name {
            "hold" => {
                if on_pad || !matches!(phase, Phase::Takeoff | Phase::Transit | Phase::Patrol) {
                    return refuse(
                        self,
                        format!(
                            "hold is for a drone on patrol; this one is {}",
                            if on_pad {
                                "on its pad".to_string()
                            } else {
                                phase.as_str().to_string()
                            }
                        ),
                    );
                }
                self.live.hold = true;
                self.ev(
                    now,
                    "info",
                    "command.done",
                    format!("{} holds its position and height", self.name()),
                    json!({"id": id, "name": name}),
                );
                self.ack(id, name, "done", "");
            }
            "return" => {
                self.live.ret = true;
                self.live.hold = false;
                self.refresh_standby(now);
                if on_pad {
                    self.ev(
                        now,
                        "info",
                        "command.done",
                        format!("{} stays on its pad", self.name()),
                        json!({"id": id, "name": name}),
                    );
                    self.ack(id, name, "done", "");
                } else {
                    self.ev(
                        now,
                        "info",
                        "command.accepted",
                        format!("{} returns to its hub", self.name()),
                        json!({"id": id, "name": name}),
                    );
                    self.ack(id, name, "accepted", "");
                }
            }
            "land-here" => {
                self.live.hold = false;
                if on_pad {
                    self.live.ret = true;
                    self.refresh_standby(now);
                    self.ev(
                        now,
                        "info",
                        "command.done",
                        format!("{} stays on its pad", self.name()),
                        json!({"id": id, "name": name}),
                    );
                    self.ack(id, name, "done", "");
                } else {
                    self.live.land = true;
                    // The brain goes home on its own side of it, so that when the body touches a pad it is in the right phase.
                    self.live.ret = true;
                    self.refresh_standby(now);
                    self.circle = None;
                    self.ev(
                        now,
                        "warn",
                        "command.accepted",
                        format!("{} lands where it is", self.name()),
                        json!({"id": id, "name": name}),
                    );
                    self.ack(id, name, "accepted", "");
                }
            }
            "resume" => {
                self.live.hold = false;
                self.live.ret = false;
                if self.live.land {
                    self.live.land = false;
                }
                self.refresh_standby(now);
                self.ev(
                    now,
                    "info",
                    "command.done",
                    format!("{} goes back to its patrol", self.name()),
                    json!({"id": id, "name": name}),
                );
                self.ack(id, name, "done", "");
            }
            other => refuse(
                self,
                format!("'{other}' is not a command (hold, return, land-here, resume)"),
            ),
        }
    }

    /// What the operator's orders and limits do to the brain's command this step.
    pub(crate) fn live_override(&mut self, now: f64, st_landed: bool, cmd: Command) -> Command {
        if self.human() {
            if self.live.hold || self.live.land {
                self.live.hold = false;
                self.live.land = false;
            }
            return cmd;
        }
        if self.live.land && !st_landed {
            return Command::LandHere;
        }
        if self.live.hold {
            if matches!(
                self.brain.phase(),
                Phase::Takeoff | Phase::Transit | Phase::Patrol
            ) && !st_landed
            {
                return Command::Idle;
            }
            // The energy rule took the drone home: the hold is over.
            self.live.hold = false;
            self.ev(
                now,
                "info",
                "command.ended",
                format!("{}: the energy rule ended the hold", self.name()),
                json!({"name": "hold"}),
            );
        }
        match cmd {
            Command::Takeoff { agl } => Command::Takeoff {
                agl: self.clamp_agl(agl),
            },
            Command::Goto { x, y, agl } => Command::Goto {
                x,
                y,
                agl: self.clamp_agl(agl),
            },
            c => c,
        }
    }

    fn clamp_agl(&self, agl: f64) -> f64 {
        agl.min(self.live.ceiling)
            .max(self.live.min_agl.min(self.live.ceiling))
    }

    /// After the vehicle moved: has a land-here or a return finished?
    pub(crate) fn live_after(&mut self, now: f64, touched_down: bool, landed: bool, pos: [f64; 3]) {
        let Some(ack) = self.live.ack.clone().filter(|a| a.state == "accepted") else {
            return;
        };
        if landed && (touched_down || ack.name == "return") {
            self.live.land = false;
            self.ev(
                now,
                "info",
                "command.done",
                format!("{} is on a pad", self.name()),
                json!({"id": ack.id, "name": ack.name}),
            );
            self.ack(&ack.id, &ack.name, "done", "");
            return;
        }
        if ack.name == "land-here"
            && self.live.land
            && !landed
            && pos[2] - self.site_ground(pos[0], pos[1]) <= 0.3
        {
            let water = self.site_ground(pos[0], pos[1]) <= 0.0;
            self.live.land = false;
            self.live.down = true;
            self.circle = None;
            self.ev(
                now,
                "error",
                if water {
                    "command.lost"
                } else {
                    "command.down"
                },
                format!(
                    "{} landed at ({:.0}, {:.0}){}",
                    self.name(),
                    pos[0],
                    pos[1],
                    if water {
                        " on water: counted as lost"
                    } else {
                        ": down until a person puts it back on a pad"
                    }
                ),
                json!({"id": ack.id, "x": pos[0].round(), "y": pos[1].round(), "water": water}),
            );
            if water {
                self.lost = true;
            }
            self.ack(
                &ack.id,
                &ack.name,
                "done",
                if water {
                    "landed on water; the twin counts the drone as lost"
                } else {
                    "landed where it was; down"
                },
            );
        }
    }
}

/// The files of the work folder this module reads and writes.
pub struct Files {
    dir: PathBuf,
    last_poll: f64,
    last_order: String,
}

impl Files {
    pub fn new(dir: &Path) -> Files {
        let last_order = std::fs::read_to_string(dir.join("command-ack.json"))
            .ok()
            .and_then(|t| serde_json::from_str::<CommandAck>(&t).ok())
            .map(|a| a.id)
            .unwrap_or_default();
        Files {
            dir: dir.to_path_buf(),
            last_poll: f64::NEG_INFINITY,
            last_order,
        }
    }

    /// At start: a record kept for this drone applies before the first step (values that do not fit this release are left out).
    pub fn start(&mut self, core: &mut DroneCore, now: f64) {
        if let Some(f) = read_json::<ParamsFile>(&self.dir.join("params.json")) {
            core.apply_file(now, &f, true);
        }
        // A command of the process before this one was carried out (or refused) then: its id is in `last_order`, if it was acked.
        self.flush(core);
    }

    /// Every 0.25 wall seconds: read what the agent kept, apply it, write back.
    pub fn poll(&mut self, core: &mut DroneCore, now: f64, wall: f64) {
        if wall - self.last_poll >= 0.25 {
            self.last_poll = wall;
            if let Some(f) = read_json::<ParamsFile>(&self.dir.join("params.json")) {
                core.apply_file(now, &f, false);
            }
            if let Some(o) = read_json::<CommandOrder>(&self.dir.join("command.json")) {
                if o.id != self.last_order {
                    self.last_order = o.id.clone();
                    core.command(now, &o);
                }
            }
        }
        self.flush(core);
    }

    pub fn flush(&mut self, core: &mut DroneCore) {
        if core.live.dirty {
            core.live.dirty = false;
            write_json(&self.dir.join("params-applied.json"), &core.applied());
        }
        if core.live.ack_dirty {
            core.live.ack_dirty = false;
            if let Some(a) = &core.live.ack {
                write_json(&self.dir.join("command-ack.json"), a);
            }
        }
    }
}

fn read_json<T: serde::de::DeserializeOwned>(p: &Path) -> Option<T> {
    serde_json::from_str(&std::fs::read_to_string(p).ok()?).ok()
}

fn write_json<T: serde::Serialize>(p: &Path, v: &T) {
    let tmp = p.with_extension("tmp");
    let text: Value = serde_json::to_value(v).unwrap_or(Value::Null);
    if std::fs::write(&tmp, text.to_string()).is_ok() {
        let _ = std::fs::rename(&tmp, p);
    }
}
