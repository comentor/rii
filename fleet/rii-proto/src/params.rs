//! Parameters and commands from mission control (docs/params.md).
//!
//! Three layers: a **release** is code; **parameters** are configuration the operator sets, each with a unit, a default and hard
//! limits; **commands** are actions in flight. This module is the one place that knows the parameters:
//!
//! * [`registry`] — one row per parameter (name, unit, default, hard limits, in flight or on the pad only, the health numbers it
//!   can move). The brain's defaults and flags, the CLI's checks, the mission-control form and the table of docs/params.md read it.
//! * [`Envelope`] — the `[envelope]` table of a release's `brain.toml`: what range of each parameter the release's author lets an
//!   operator set live. It is signed with the release (stage 1 signs the archive).
//! * [`ParamRecord`] — what the operator signs to set values: a full set of overrides, one generation per device.
//! * [`check_values`] — the one check every holder of a value runs (the CLI, the agent, the brain): registry, envelope, flight state.
//! * [`AppliedParams`], [`CommandAck`] — what the brain writes back: desired against applied, and which command it carried out.

use crate::trust::{KeyPair, Signed, MAX_RECORD_LIFE_SECONDS};
use serde::{Deserialize, Serialize};
use std::collections::BTreeMap;
use std::path::Path;

/// The purpose line of a parameter record's signature (a record signed for another purpose is no parameter record).
pub const PURPOSE_PARAMS: &str = "params";
pub const PARAMS_PROTO: u16 = 1;

/// The names of the commands in flight (docs/params.md).
pub const COMMANDS: [&str; 4] = ["hold", "return", "land-here", "resume"];

/// One parameter.
#[derive(Clone, Debug, Serialize)]
pub struct ParamDef {
    pub name: &'static str,
    pub unit: &'static str,
    /// What a release without a value of its own flies.
    pub default: f64,
    /// The drone refuses a value outside these, whatever any signature says.
    pub hard_min: f64,
    pub hard_max: f64,
    /// A step for an input field and for rounding in a display (not a limit).
    pub step: f64,
    /// False: the value is changed only while the drone stands on its pad.
    pub in_flight: bool,
    /// The health numbers (`payloads/fleet-policy.toml`, `[health]`) this parameter can move. The bounds themselves live there.
    pub moves: &'static [&'static str],
    pub doc: &'static str,
}

/// The parameters. The defaults the patrol owns are read from [`patrol_core::Params`]; the others are this table's own.
pub fn registry() -> Vec<ParamDef> {
    let p = patrol_core::Params::default();
    vec![
        ParamDef {
            name: "agl",
            unit: "m",
            default: p.agl,
            hard_min: 20.0,
            hard_max: CEILING_DEFAULT_M,
            step: 5.0,
            in_flight: true,
            moves: &["min_landing_charge", "return_cost_error"],
            doc: "Cruise height above the ground under the drone.",
        },
        ParamDef {
            name: "min_agl",
            unit: "m",
            default: MIN_AGL_DEFAULT_M,
            hard_min: 10.0,
            hard_max: 100.0,
            step: 5.0,
            in_flight: true,
            moves: &[],
            doc: "The lowest height over the highest ground under a leg (the drone climbs over a ridge by this much).",
        },
        ParamDef {
            name: "ceiling",
            unit: "m",
            default: CEILING_DEFAULT_M,
            hard_min: 30.0,
            hard_max: CEILING_DEFAULT_M,
            step: 5.0,
            in_flight: true,
            moves: &[],
            doc: "The highest height above the ground the drone flies at (the open-category rule of the EU and Canada: 120 m). It can be lowered, never raised.",
        },
        ParamDef {
            name: "speed",
            unit: "m/s",
            default: p.speed,
            hard_min: 3.0,
            hard_max: 15.0,
            step: 1.0,
            in_flight: true,
            moves: &["min_landing_charge", "return_cost_error", "sector_age_p95"],
            doc: "Cruise airspeed.",
        },
        ParamDef {
            name: "reserve",
            unit: "share of the battery",
            default: p.reserve,
            hard_min: 0.10,
            hard_max: 0.50,
            step: 0.01,
            in_flight: true,
            moves: &["min_landing_charge"],
            doc: "What must remain of the battery at touchdown: the drone leaves for its hub when the way home would eat into it.",
        },
        ParamDef {
            name: "charge_to",
            unit: "share of the battery",
            default: p.charge_to,
            hard_min: 0.30,
            hard_max: 1.0,
            step: 0.05,
            in_flight: false,
            moves: &["min_landing_charge", "airborne_min"],
            doc: "The charge a pad tops the battery up to before the next sortie.",
        },
        ParamDef {
            name: "charge_s",
            unit: "s",
            default: CHARGE_S_DEFAULT,
            hard_min: 5.0,
            hard_max: 1800.0,
            step: 5.0,
            in_flight: false,
            moves: &["airborne_min"],
            doc: "Seconds on the pad for a full battery (the drone's own charge timer).",
        },
        ParamDef {
            name: "stagger_s",
            unit: "s",
            default: p.stagger_s,
            hard_min: 0.0,
            hard_max: 600.0,
            step: 10.0,
            in_flight: true,
            moves: &["airborne_min"],
            doc: "The wanted gap between two drones leaving for the hub.",
        },
        ParamDef {
            name: "threshold",
            unit: "0..1",
            default: THRESHOLD_DEFAULT,
            hard_min: 0.05,
            hard_max: 0.95,
            step: 0.05,
            in_flight: true,
            moves: &["false_alarms"],
            doc: "The detector's alarm threshold: higher raises fewer alarms, false ones and true ones.",
        },
    ]
}

/// The ceiling above the ground, m: the open-category limit (EU, Canada). The hard maximum of the cruise height and of the ceiling.
pub const CEILING_DEFAULT_M: f64 = 120.0;
pub const MIN_AGL_DEFAULT_M: f64 = 30.0;
pub const CHARGE_S_DEFAULT: f64 = 90.0;
pub const THRESHOLD_DEFAULT: f64 = 0.5;

pub fn lookup(name: &str) -> Option<ParamDef> {
    registry().into_iter().find(|d| d.name == name)
}

/// The default of a parameter by name (the registry has it; a name that is not there is a bug of the caller).
pub fn default_of(name: &str) -> f64 {
    lookup(name)
        .unwrap_or_else(|| panic!("'{name}' is not a parameter"))
        .default
}

/// A value for people: no more digits than the step has.
pub fn show(d: &ParamDef, v: f64) -> String {
    let digits = if d.step >= 1.0 {
        0
    } else if d.step >= 0.1 {
        1
    } else {
        2
    };
    let t = format!("{v:.digits$}");
    let t = if v.fract() != 0.0 && digits == 0 {
        format!("{v}")
    } else {
        t
    };
    if d.unit.starts_with("share") || d.unit == "0..1" {
        t
    } else {
        format!("{t} {}", d.unit)
    }
}

// ───────────────────────── the envelope ─────────────────────────

/// The range of each parameter a release lets an operator set live: the `[envelope]` table of its `brain.toml`
/// (`agl = [50, 90]`). A parameter with no entry has no live range (changing it needs a config rollout, stage G2). A table that
/// cannot be read is no envelope at all, and says why in `error`: a doubtful promise is no promise.
#[derive(Clone, Debug, Default, PartialEq, Serialize, Deserialize)]
pub struct Envelope {
    pub ranges: BTreeMap<String, (f64, f64)>,
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub error: Option<String>,
}

impl Envelope {
    /// The envelope of a `brain.toml` text. Never fails: see [`Envelope::error`].
    pub fn from_toml(text: &str) -> Envelope {
        let v: toml::Value = match toml::from_str(text) {
            Ok(v) => v,
            Err(e) => {
                return Envelope {
                    ranges: BTreeMap::new(),
                    error: Some(format!("brain.toml cannot be read: {}", e.message())),
                }
            }
        };
        let Some(table) = v.get("envelope") else {
            return Envelope::default();
        };
        let Some(table) = table.as_table() else {
            return Envelope {
                ranges: BTreeMap::new(),
                error: Some("[envelope] is not a table".into()),
            };
        };
        let mut ranges = BTreeMap::new();
        let mut problems = vec![];
        for (name, range) in table {
            let Some(def) = lookup(name) else {
                problems.push(format!("'{name}' is not a parameter"));
                continue;
            };
            let pair: Option<Vec<f64>> = range.as_array().filter(|a| a.len() == 2).and_then(|a| {
                a.iter()
                    .map(|x| x.as_float().or_else(|| x.as_integer().map(|i| i as f64)))
                    .collect()
            });
            match pair {
                Some(p) if p[0].is_finite() && p[1].is_finite() && p[0] <= p[1] => {
                    // A range that is all outside the hard limits allows nothing: a promise that cannot be kept.
                    if p[1] < def.hard_min || p[0] > def.hard_max {
                        problems.push(format!(
                            "{name} = [{}, {}] is wholly outside the hard limits {}..{}",
                            p[0], p[1], def.hard_min, def.hard_max
                        ));
                    } else {
                        ranges.insert(name.clone(), (p[0], p[1]));
                    }
                }
                _ => problems.push(format!("{name} must be [min, max] with min <= max")),
            }
        }
        if problems.is_empty() {
            Envelope {
                ranges,
                error: None,
            }
        } else {
            Envelope {
                ranges: BTreeMap::new(),
                error: Some(format!(
                    "[envelope] of brain.toml is not valid, so the release declares none: {}",
                    problems.join("; ")
                )),
            }
        }
    }

    /// The envelope of the release in `dir` (its `brain.toml`); a release without the file declares none.
    pub fn read(dir: &Path) -> Envelope {
        match std::fs::read_to_string(dir.join("brain.toml")) {
            Ok(t) => Envelope::from_toml(&t),
            Err(e) if e.kind() == std::io::ErrorKind::NotFound => Envelope::default(),
            Err(e) => Envelope {
                ranges: BTreeMap::new(),
                error: Some(format!("brain.toml cannot be read: {e}")),
            },
        }
    }

    /// What may be set live: the envelope's range cut by the hard limits. None: no range declared.
    pub fn allowed(&self, name: &str) -> Option<(f64, f64)> {
        let d = lookup(name)?;
        let (lo, hi) = *self.ranges.get(name)?;
        let (lo, hi) = (lo.max(d.hard_min), hi.min(d.hard_max));
        (lo <= hi).then_some((lo, hi))
    }
}

// ───────────────────────── the check ─────────────────────────

/// Why a set of values is not to be applied now; empty = fine. The one check of every holder of a value: the CLI before it signs,
/// the agent before it keeps a record, the brain before it flies one. `flying`: the drone is off its pad with a payload that runs.
/// `ceiling`: the highest height this drone is limited to now (never above the registry's). Every reason is a sentence for a person.
pub fn check_values(
    values: &BTreeMap<String, f64>,
    env: &Envelope,
    flying: bool,
    ceiling: Option<f64>,
) -> Vec<String> {
    let mut why = vec![];
    for (name, &v) in values {
        let Some(def) = lookup(name) else {
            why.push(format!(
                "'{name}' is not a parameter (have: {})",
                registry()
                    .iter()
                    .map(|d| d.name)
                    .collect::<Vec<_>>()
                    .join(", ")
            ));
            continue;
        };
        if !v.is_finite() {
            why.push(format!("{name}: not a number"));
            continue;
        }
        if v < def.hard_min || v > def.hard_max {
            why.push(format!("{name} {} is outside the hard limits {} to {} that every drone keeps whatever is signed", show(&def, v), show(&def, def.hard_min), show(&def, def.hard_max)));
            continue;
        }
        if name == "agl" {
            if let Some(c) = ceiling.filter(|c| v > *c) {
                why.push(format!(
                    "agl {} is above this drone's ceiling {}",
                    show(&def, v),
                    show(&def, c)
                ));
                continue;
            }
        }
        if !def.in_flight && flying {
            why.push(format!(
                "{name} is changed only while the drone is on its pad (it is flying)"
            ));
            continue;
        }
        match env.allowed(name) {
            None if env.ranges.contains_key(name) => why.push(format!("{name}: the release's envelope and the hard limits do not meet, so no value is allowed")),
            None => why.push(format!(
                "{name}: this release declares no envelope for it{}; a value that needs one needs a config rollout (stage G2, not built yet)",
                env.error.as_deref().map(|e| format!(" ({e})")).unwrap_or_default()
            )),
            Some((lo, hi)) if v < lo || v > hi => why.push(format!("{name} {} is outside this release's envelope {} to {}: such a value needs a config rollout (stage G2, not built yet)", show(&def, v), show(&def, lo), show(&def, hi))),
            Some(_) => {}
        }
    }
    // Two values of one record that cannot both be flown.
    if let (Some(a), Some(c)) = (values.get("agl"), values.get("ceiling")) {
        if a > c {
            why.push(format!("agl {a} is above the ceiling {c} set with it"));
        }
    }
    if let (Some(a), Some(m)) = (values.get("agl"), values.get("min_agl")) {
        if a < m {
            why.push(format!("agl {a} is below min_agl {m} set with it"));
        }
    }
    why
}

/// `name=value` words as the CLI and the page give them: `agl=75 speed=8`. `name=default` is [`None`] (the override is dropped).
pub fn parse_pairs(words: &[String]) -> Result<Vec<(String, Option<f64>)>, String> {
    let mut out: Vec<(String, Option<f64>)> = vec![];
    for w in words {
        let (name, value) = w
            .split_once('=')
            .ok_or_else(|| format!("'{w}' is not name=value (like agl=75)"))?;
        if lookup(name).is_none() {
            return Err(format!(
                "'{name}' is not a parameter (have: {})",
                registry()
                    .iter()
                    .map(|d| d.name)
                    .collect::<Vec<_>>()
                    .join(", ")
            ));
        }
        if out.iter().any(|(n, _)| n == name) {
            return Err(format!("{name} is given twice"));
        }
        let v = if value == "default" {
            None
        } else {
            Some(
                value
                    .parse::<f64>()
                    .ok()
                    .filter(|x| x.is_finite())
                    .ok_or_else(|| format!("'{value}' is not a number (for {name})"))?,
            )
        };
        out.push((name.to_string(), v));
    }
    if out.is_empty() {
        return Err("no name=value given (like agl=75)".into());
    }
    Ok(out)
}

// ───────────────────────── the record ─────────────────────────

/// What the operator signs to set parameters of one device: the full set of overrides (a value that is not in it is the release's
/// own). One generation per device, above every earlier one; a drone acts on a generation above the highest it accepted.
#[derive(Serialize, Deserialize, Clone, Debug, PartialEq, Default)]
pub struct ParamRecord {
    #[serde(default)]
    pub proto: u16,
    pub device: String,
    pub fleet: String,
    pub generation: u64,
    pub set_at: f64,
    pub expires_at: f64,
    pub values: BTreeMap<String, f64>,
    /// Who signed it, for the event log (the fingerprint of the operator key).
    #[serde(default)]
    pub by: String,
    #[serde(default)]
    pub note: String,
}

impl ParamRecord {
    pub fn check_proto(&self) -> Result<(), String> {
        if self.proto > PARAMS_PROTO {
            return Err(format!("the parameter record is of protocol version {}; this build reads up to {PARAMS_PROTO}", self.proto));
        }
        Ok(())
    }
}

pub fn sign_params(r: &ParamRecord, key: &KeyPair) -> Signed {
    key.sign(
        PURPOSE_PARAMS,
        serde_json::to_string(r).expect("a record serialises"),
    )
}

/// The record in `s`, when an operator key signed it for this device and fleet and it is well formed. Time and order are the
/// caller's: [`params_expired`] and the generation it holds.
pub fn open_params(
    s: &Signed,
    operator_keys: &[String],
    device: &str,
    fleet: &str,
) -> Result<ParamRecord, String> {
    let text = s.verify(PURPOSE_PARAMS, operator_keys)?;
    let r: ParamRecord = serde_json::from_str(text)
        .map_err(|e| format!("the signed text is not a parameter record ({e})"))?;
    r.check_proto()?;
    if r.device != device {
        return Err(format!(
            "the record is signed for {}, not for {device}",
            r.device
        ));
    }
    if r.fleet != fleet {
        return Err(format!(
            "the record is signed for fleet '{}', not for '{fleet}'",
            r.fleet
        ));
    }
    if r.expires_at <= 0.0 {
        return Err("the record has no expiry".into());
    }
    if r.expires_at - r.set_at > MAX_RECORD_LIFE_SECONDS {
        return Err("the record lives longer than the longest life an agent accepts".into());
    }
    if r.generation == 0 {
        return Err("the record has no generation".into());
    }
    Ok(r)
}

pub fn params_expired(r: &ParamRecord, now: f64) -> Option<String> {
    (r.expires_at < now).then(|| {
        format!(
            "the parameter record (generation {}) expired {:.0} s ago",
            r.generation,
            now - r.expires_at
        )
    })
}

/// The record inside an envelope read only for its order and its device (a hub does not trust it; the drone checks).
pub fn peek_params(s: &Signed) -> Result<ParamRecord, String> {
    serde_json::from_str(&s.payload).map_err(|e| format!("not a parameter record ({e})"))
}

// ───────────────────────── what the brain writes back ─────────────────────────

/// What the drone flies with now (`work/params-applied.json`, and `params` in its telemetry).
#[derive(Serialize, Deserialize, Clone, Debug, PartialEq, Default)]
pub struct AppliedParams {
    /// The generation of the record applied (0: none, the release's own values).
    pub generation: u64,
    /// Every parameter's value in force, by name.
    pub values: BTreeMap<String, f64>,
    /// Which of them come from the record (the rest are the release's own).
    #[serde(default)]
    pub overridden: Vec<String>,
    /// Unix time it was applied.
    #[serde(default)]
    pub at: f64,
    /// A record the brain refused, with the reason (the generation it saw last and did not apply), or a value it had to hold back.
    #[serde(default)]
    pub refused: Vec<String>,
}

/// The state of a command in flight, as the brain reports it (`work/command-ack.json`, `command` in its telemetry).
#[derive(Serialize, Deserialize, Clone, Debug, PartialEq, Default)]
pub struct CommandAck {
    pub id: String,
    pub name: String,
    /// `accepted` (under way) · `done` · `refused`.
    pub state: String,
    #[serde(default)]
    pub why: String,
    /// Unix time of this state.
    #[serde(default)]
    pub at: f64,
}

/// What the agent keeps of a command it was sent (`work/command.json`), for the brain to read.
#[derive(Serialize, Deserialize, Clone, Debug, PartialEq, Default)]
pub struct CommandOrder {
    pub id: String,
    pub name: String,
    pub at: f64,
}

/// What the agent keeps of a record it accepted, for the brain to read (`work/params.json`): the signature was checked, the
/// brain checks the values again with its own envelope and ceiling.
#[derive(Serialize, Deserialize, Clone, Debug, PartialEq, Default)]
pub struct ParamsFile {
    pub generation: u64,
    pub set_at: f64,
    pub by: String,
    pub values: BTreeMap<String, f64>,
}

/// The agent's answer to `GET /params`: desired against applied, with the limits that apply.
#[derive(Serialize, Deserialize, Clone, Debug, Default)]
pub struct ParamsView {
    pub device: String,
    /// The release whose envelope applies, if one runs.
    pub release: Option<String>,
    pub envelope: Envelope,
    /// The highest generation this agent accepted (0: none).
    pub accepted_generation: u64,
    pub desired: Option<ParamsFile>,
    pub applied: Option<AppliedParams>,
    /// The latest records the agent refused: `(generation, reason, unix time)`.
    pub refused: Vec<(u64, String, f64)>,
    pub command: Option<CommandAck>,
    /// The drone is off its pad with a payload running (pad-only parameters are refused).
    pub flying: bool,
}

#[cfg(test)]
mod tests {

    /// The table in docs/params.md is the registry written out; this fails when one is edited without the other.
    #[test]
    fn the_table_in_the_docs_is_the_registry() {
        let doc =
            std::fs::read_to_string(concat!(env!("CARGO_MANIFEST_DIR"), "/../../docs/params.md"))
                .expect("docs/params.md");
        let rows: Vec<&str> = doc
            .lines()
            .filter(|l| {
                l.starts_with("| `")
                    && (l.ends_with("| in flight |") || l.ends_with("| pad only |"))
            })
            .collect();
        for d in registry() {
            let want = format!(
                "| `{}` | {} | {}..{} | {} | {} |",
                d.name,
                d.unit,
                d.hard_min,
                d.hard_max,
                d.default,
                if d.in_flight { "in flight" } else { "pad only" }
            );
            assert!(
                rows.contains(&want.as_str()),
                "docs/params.md has no row {want:?}"
            );
        }
        assert_eq!(
            rows.len(),
            registry().len(),
            "docs/params.md lists a parameter the registry does not have"
        );
    }
    use super::*;
    use crate::trust::KeyPair;

    fn vals(p: &[(&str, f64)]) -> BTreeMap<String, f64> {
        p.iter().map(|(k, v)| (k.to_string(), *v)).collect()
    }

    fn env(text: &str) -> Envelope {
        Envelope::from_toml(text)
    }

    #[test]
    fn the_defaults_the_patrol_owns_are_the_patrols() {
        let p = patrol_core::Params::default();
        assert_eq!(default_of("agl"), p.agl);
        assert_eq!(default_of("speed"), p.speed);
        assert_eq!(default_of("reserve"), p.reserve);
        assert_eq!(default_of("charge_to"), p.charge_to);
        assert_eq!(default_of("stagger_s"), p.stagger_s);
    }

    #[test]
    fn every_default_is_inside_its_own_hard_limits_and_the_names_are_unique() {
        let r = registry();
        for d in &r {
            assert!(
                d.hard_min <= d.default && d.default <= d.hard_max,
                "{} default {} outside {}..{}",
                d.name,
                d.default,
                d.hard_min,
                d.hard_max
            );
            assert!(d.hard_min < d.hard_max);
        }
        let mut names: Vec<&str> = r.iter().map(|d| d.name).collect();
        names.sort();
        names.dedup();
        assert_eq!(names.len(), r.len());
    }

    #[test]
    fn the_health_numbers_a_parameter_moves_are_numbers_the_policy_knows() {
        let policy = include_str!("../../../payloads/fleet-policy.toml");
        let t: toml::Value = toml::from_str(policy).unwrap();
        let health = t["health"].as_table().unwrap();
        for d in registry() {
            for m in d.moves {
                assert!(
                    health.contains_key(*m),
                    "{} says it moves {m}, which fleet-policy.toml has no bound for",
                    d.name
                );
            }
        }
    }

    #[test]
    fn an_envelope_is_read_cut_by_the_hard_limits_and_a_bad_one_is_none() {
        let e = env(
            "logic = \"v2\"\n[envelope]\nagl = [50, 90]\nspeed = [6.5, 12]\nceiling = [60, 200]\n",
        );
        assert_eq!(e.error, None);
        assert_eq!(e.allowed("agl"), Some((50.0, 90.0)));
        assert_eq!(e.allowed("speed"), Some((6.5, 12.0)));
        assert_eq!(
            e.allowed("ceiling"),
            Some((60.0, 120.0)),
            "the hard maximum cuts a crafted envelope"
        );
        assert_eq!(e.allowed("reserve"), None, "no entry: no live range");
        assert_eq!(env("logic = \"v2\"\n").ranges.len(), 0);
        for bad in [
            "[envelope]\nagl = [90, 50]\n",
            "[envelope]\nagl = 70\n",
            "[envelope]\nwarp = [1, 2]\n",
            "[envelope]\nagl = [500, 600]\n",
            "logic = [",
        ] {
            let e = env(bad);
            assert!(e.error.is_some() && e.ranges.is_empty(), "{bad}: {e:?}");
        }
    }

    #[test]
    fn a_value_is_refused_by_the_hard_limits_the_envelope_the_ceiling_and_the_pad() {
        let e = env("[envelope]\nagl = [50, 90]\ncharge_to = [0.5, 1.0]\nceiling = [30, 120]\n");
        let ok = |p: &[(&str, f64)], flying: bool| check_values(&vals(p), &e, flying, Some(120.0));
        assert!(ok(&[("agl", 75.0)], true).is_empty());
        let w = ok(&[("agl", 100.0)], true);
        assert!(
            w[0].contains("outside this release's envelope") && w[0].contains("config rollout"),
            "{w:?}"
        );
        let w = check_values(
            &vals(&[("agl", 150.0)]),
            &env("[envelope]\nagl = [20, 300]\n"),
            true,
            Some(120.0),
        );
        assert!(
            w[0].contains("hard limits"),
            "a crafted envelope does not lift the hard maximum: {w:?}"
        );
        let w = check_values(
            &vals(&[("agl", 100.0)]),
            &env("[envelope]\nagl = [20, 120]\n"),
            true,
            Some(90.0),
        );
        assert!(w[0].contains("above this drone's ceiling"), "{w:?}");
        assert!(ok(&[("speed", 9.0)], true)[0].contains("declares no envelope"));
        assert!(ok(&[("charge_to", 0.6)], true)[0].contains("only while the drone is on its pad"));
        assert!(ok(&[("charge_to", 0.6)], false).is_empty());
        assert!(ok(&[("warp", 1.0)], true)[0].contains("not a parameter"));
        assert!(ok(&[("agl", f64::NAN)], true)[0].contains("not a number"));
        assert!(ok(&[("agl", 80.0), ("ceiling", 70.0)], true)
            .iter()
            .any(|w| w.contains("above the ceiling")));
    }

    #[test]
    fn pairs_are_read_and_default_drops_an_override() {
        let w = |s: &str| s.split_whitespace().map(String::from).collect::<Vec<_>>();
        assert_eq!(
            parse_pairs(&w("agl=75 speed=default")).unwrap(),
            vec![("agl".to_string(), Some(75.0)), ("speed".to_string(), None)]
        );
        assert!(parse_pairs(&w("agl")).is_err());
        assert!(parse_pairs(&w("agl=x")).is_err());
        assert!(parse_pairs(&w("warp=1")).is_err());
        assert!(parse_pairs(&w("agl=1 agl=2")).is_err());
        assert!(parse_pairs(&[]).is_err());
    }

    fn record(device: &str, generation: u64) -> ParamRecord {
        ParamRecord {
            proto: 1,
            device: device.into(),
            fleet: "f".into(),
            generation,
            set_at: 1000.0,
            expires_at: 2000.0,
            values: vals(&[("agl", 70.0)]),
            by: "ab".into(),
            note: String::new(),
        }
    }

    #[test]
    fn a_record_is_opened_only_for_its_device_and_fleet_by_the_operators_key() {
        let k = KeyPair::generate();
        let keys = vec![k.public_hex()];
        let s = sign_params(&record("d1", 3), &k);
        assert_eq!(open_params(&s, &keys, "d1", "f").unwrap().generation, 3);
        assert!(open_params(&s, &keys, "d2", "f")
            .unwrap_err()
            .contains("not for d2"));
        assert!(open_params(&s, &keys, "d1", "g")
            .unwrap_err()
            .contains("fleet"));
        let stranger = KeyPair::generate();
        assert!(
            open_params(&sign_params(&record("d1", 3), &stranger), &keys, "d1", "f")
                .unwrap_err()
                .contains("not one this device trusts")
        );
        // A signature made for a release record is none for a parameter record.
        let as_desired = k.sign(
            crate::trust::PURPOSE_DESIRED,
            serde_json::to_string(&record("d1", 3)).unwrap(),
        );
        assert!(open_params(&as_desired, &keys, "d1", "f").is_err());
        assert!(params_expired(&record("d1", 3), 2500.0).is_some());
        assert!(params_expired(&record("d1", 3), 1500.0).is_none());
        let mut no_gen = record("d1", 0);
        no_gen.generation = 0;
        assert!(open_params(&sign_params(&no_gen, &k), &keys, "d1", "f").is_err());
    }

    #[test]
    fn values_are_shown_with_the_digits_of_their_step() {
        let a = lookup("agl").unwrap();
        assert_eq!(show(&a, 75.0), "75 m");
        let r = lookup("reserve").unwrap();
        assert_eq!(show(&r, 0.2), "0.20");
    }
}
