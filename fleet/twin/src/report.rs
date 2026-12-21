//! What a person reads after a run: every health number of every drone against its bound, and
//! one verdict line. The numbers and the checks are the ones rii uses
//! (`rii_proto::twin_numbers`, `check_health`), so the twin and a rollout never disagree.

use rii_proto::{check_health, twin_numbers, Bound, Check, Verdict, FLEET_WIDE};
use serde_json::Value;
use std::collections::BTreeMap;

pub struct Report {
    /// The table, one line per health number.
    pub lines: Vec<String>,
    /// "healthy" or "unhealthy: …".
    pub verdict: String,
    pub healthy: bool,
}

const GREEN: &str = "\x1b[32m";
const RED: &str = "\x1b[1;31m";
const DIM: &str = "\x1b[2m";
const RESET: &str = "\x1b[0m";

fn paint(text: String, verdict: Verdict, color: bool) -> String {
    if !color {
        return text;
    }
    let c = match verdict {
        Verdict::Green => GREEN,
        Verdict::Red => RED,
        Verdict::Skipped => DIM,
    };
    format!("{c}{text}{RESET}")
}

fn value(c: &Check) -> String {
    c.value.map(|v| v.to_string()).unwrap_or_else(|| "—".into())
}

/// Holds the run's numbers against `bounds`. `color` = ANSI colours (only for a terminal).
pub fn health(summary: &Value, bounds: &BTreeMap<String, Bound>, color: bool) -> Report {
    let drones: Vec<(String, String)> = summary["drones"]
        .as_array()
        .map(|a| {
            a.iter()
                .map(|d| {
                    (
                        format!("d{}", d["id"]),
                        d["logic"].as_str().unwrap_or("?").to_string(),
                    )
                })
                .collect()
        })
        .unwrap_or_default();
    let checks: Vec<Vec<Check>> = (1..=drones.len())
        .map(|i| check_health(&twin_numbers(summary, i), bounds))
        .collect();
    const W: usize = 9;
    let mut lines = vec![format!(
        "{:<20} {:<10} {}",
        "number",
        "bound",
        drones
            .iter()
            .map(|(id, logic)| format!(
                "{:<W$}",
                format!("{id} {}", logic.split('-').next().unwrap_or(""))
            ))
            .collect::<Vec<_>>()
            .join(" ")
    )];
    let (mut reds, mut skipped) = (vec![], vec![]);
    for (row, name) in bounds.keys().enumerate() {
        let fleet_wide = FLEET_WIDE.contains(&name.as_str());
        let cells: Vec<&Check> = checks.iter().map(|c| &c[row]).collect();
        let Some(first) = cells.first() else { continue };
        let shown: Vec<String> = if fleet_wide {
            vec![paint(format!("{:<W$}", value(first)), first.verdict, color) + " (whole fleet)"]
        } else {
            cells
                .iter()
                .map(|c| paint(format!("{:<W$}", value(c)), c.verdict, color))
                .collect()
        };
        lines.push(format!(
            "{name:<20} {:<10} {}",
            first.bound(),
            shown.join(" ")
        ));
        for (k, c) in cells.iter().enumerate() {
            match c.verdict {
                Verdict::Red => reds.push(if fleet_wide {
                    format!("{name} = {}, bound {}", value(c), c.bound())
                } else {
                    format!(
                        "{} ({}) {name} = {}, bound {}",
                        drones[k].0,
                        drones[k].1,
                        value(c),
                        c.bound()
                    )
                }),
                Verdict::Skipped if !skipped.contains(name) => skipped.push(name.clone()),
                _ => {}
            }
            if fleet_wide {
                break;
            }
        }
    }
    let healthy = reds.is_empty();
    let verdict = if healthy {
        let tail = if skipped.is_empty() {
            String::new()
        } else {
            format!(" (no number: {})", skipped.join(", "))
        };
        paint("healthy".into(), Verdict::Green, color) + &tail
    } else {
        paint(
            format!("unhealthy: {}", reds.join("; ")),
            Verdict::Red,
            color,
        )
    };
    Report {
        lines,
        verdict,
        healthy,
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use serde_json::json;

    fn summary(err_d1: f64) -> Value {
        let drone = |id: u32, logic: &str, err: f64| json!({"id": id, "logic": logic, "min_landing_battery": 0.21, "return_cost_error": {"returns": 2, "median": err, "max": err}, "detector": null});
        json!({
            "drones": [drone(1, "v3-bad", err_d1), drone(2, "v2-stale-greedy", 0.0)],
            "freshness_after_warmup": {"worst_sector_p95_age_s": 900.0},
            "min_airborne_after_first_minute": 2, "sector_double_owner_s": 0.0,
        })
    }

    fn bounds() -> BTreeMap<String, Bound> {
        let mut b = BTreeMap::new();
        b.insert(
            "min_landing_charge".into(),
            Bound {
                min: Some(0.18),
                max: None,
            },
        );
        b.insert(
            "return_cost_error".into(),
            Bound {
                min: None,
                max: Some(0.03),
            },
        );
        b.insert(
            "sector_age_p95".into(),
            Bound {
                min: None,
                max: Some(1800.0),
            },
        );
        b.insert(
            "false_alarms".into(),
            Bound {
                min: None,
                max: Some(2.0),
            },
        );
        b
    }

    #[test]
    fn a_red_number_makes_one_line_with_the_number_and_its_bound() {
        let r = health(&summary(0.052), &bounds(), false);
        assert!(!r.healthy);
        assert_eq!(
            r.verdict,
            "unhealthy: d1 (v3-bad) return_cost_error = 0.052, bound ≤ 0.03"
        );
        assert!(r
            .lines
            .iter()
            .any(|l| l.starts_with("return_cost_error") && l.contains("0.052")));
        assert!(
            r.lines.iter().all(|l| !l.contains('\x1b')),
            "no colour when not asked"
        );
    }

    #[test]
    fn healthy_says_so_and_names_what_had_no_number() {
        let r = health(&summary(0.01), &bounds(), false);
        assert!(r.healthy);
        assert_eq!(r.verdict, "healthy (no number: false_alarms)");
    }

    #[test]
    fn colour_only_when_asked() {
        let r = health(&summary(0.052), &bounds(), true);
        assert!(r.verdict.starts_with(RED) && r.verdict.ends_with(RESET));
        let row = r
            .lines
            .iter()
            .find(|l| l.starts_with("min_landing_charge"))
            .unwrap();
        assert!(row.contains(GREEN));
    }
}
