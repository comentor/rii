//! The compatibility gate on the operator's side: before any drone is written a desired state, compare
//! what the release needs with the facts each drone reported to the hubs (the pull path: no drone is
//! contacted). A drone that does not satisfy the release is held; a held canary stops the rollout
//! before anything is written. Docs: docs/rii.md, "The compatibility gate".

use crate::{Device, Run};

pub(crate) enum Outcome<'a> {
    /// Nothing written yet and the rollout must not go on (the verdict is already set).
    Abort,
    /// The drones that may be written, in fleet order (the canary first).
    Go(Vec<&'a Device>),
}

/// Reads the drones' facts from the hubs and splits them. Notes every held drone in the record
/// (step `device.held`, `run.held`). A release with no requirements lets every drone through.
pub(crate) async fn apply<'a>(run: &mut Run<'_>, drones: &[&'a Device]) -> Outcome<'a> {
    let Some((req, from)) = run.requires.clone() else { return Outcome::Go(drones.to_vec()) };
    let needs: Vec<String> = req.platform.iter().map(|_| ()).take(1).map(|_| format!("platform {} ({})", req.platform.join("|"), from["platform"])).chain(req.specs.iter().map(|(k, v)| format!("{k} {} ({})", rii_proto::facts::pretty(v), from.get(k).copied().unwrap_or("?")))).collect();
    run.step("", "rollout.requires", format!("the release needs: {}", needs.join(", ")));
    let reports = run.fleet.pull_view().await.1;
    let mut go = vec![];
    for d in drones {
        let facts = reports.get(&d.name).and_then(|r| r.facts.as_ref());
        let unmet = req.unmet(facts);
        if unmet.is_empty() {
            go.push(*d);
        } else {
            let why = unmet.join("; ");
            run.step(&d.name, "device.held", format!("HELD, no desired state written: {why}"));
            run.held.push((d.name.clone(), why));
        }
    }
    if let Some((canary, why)) = drones.first().and_then(|c| run.held.iter().find(|(n, _)| *n == c.name).cloned()) {
        run.rec.canary = Some(canary.clone());
        run.rec.verdict = "held".into();
        run.rec.reason = Some(format!("the canary {canary} is held: {why}"));
        run.step("", "rollout.held", format!("rollout HELD: the canary {canary} cannot run this release ({why}); nothing was written to any hub, no device was touched"));
        return Outcome::Abort;
    }
    Outcome::Go(go)
}
