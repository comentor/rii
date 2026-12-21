//! The compatibility gate on the operator's side: before any drone is written a desired state, compare
//! what the release needs with the facts each drone reported to the hubs (the pull path: no drone is
//! contacted), or, with --direct, with what each drone says about itself (`GET /system`). A drone that does not satisfy the release is held; a held canary stops the rollout
//! before anything is written. Docs: docs/rii.md, "The compatibility gate".

use crate::{Device, Run};
use std::collections::BTreeMap;

pub(crate) enum Outcome<'a> {
    /// Nothing written yet and the rollout must not go on (the verdict is already set).
    Abort,
    /// The drones that may be written, in fleet order (the canary first).
    Go(Vec<&'a Device>),
}

/// Reads the drones' facts from the hubs and splits them. Notes every held drone in the record
/// (step `device.held`, `run.held`). A release with no requirements lets every drone through.
pub(crate) async fn apply<'a>(run: &mut Run<'_>, drones: &[&'a Device]) -> Outcome<'a> {
    let Some((req, from)) = run.requires.clone() else {
        return Outcome::Go(drones.to_vec());
    };
    let mut needs: Vec<String> = vec![];
    if !req.platform.is_empty() {
        needs.push(format!(
            "platform {} ({})",
            req.platform.join("|"),
            from["platform"]
        ));
    }
    needs.extend(req.specs.iter().map(|(k, v)| {
        format!(
            "{k} {} ({})",
            rii_proto::facts::pretty(v),
            from.get(k).copied().unwrap_or("?")
        )
    }));
    needs.extend(
        req.lock_lines()
            .into_iter()
            .map(|l| format!("{l} (pixi.lock)")),
    );
    run.step(
        "",
        "rollout.requires",
        format!("the release needs: {}", needs.join(", ")),
    );
    // The hubs' reports; with --direct the fleet may have no hub, so each device is asked what it is. One that does
    // not answer has unknown facts, and unknown is unmet.
    let mut known: BTreeMap<String, rii_proto::Facts> = BTreeMap::new();
    if run.direct {
        for d in drones {
            if let Some(f) = run.fleet.system(d, false).await.ok().and_then(|s| s.facts) {
                known.insert(d.name.clone(), f);
            }
        }
    } else {
        known = run
            .fleet
            .pull_view()
            .await
            .1
            .into_iter()
            .filter_map(|(n, r)| r.facts.map(|f| (n, f)))
            .collect();
    }
    run.facts = known;
    let known = &run.facts;
    let mut go = vec![];
    let mut held = vec![];
    for d in drones {
        let facts = known.get(&d.name);
        let unmet = req.unmet(facts);
        if unmet.is_empty() {
            go.push(*d);
        } else {
            let why = unmet.join("; ");
            held.push((d.name.clone(), why));
        }
    }
    for (name, why) in held {
        run.step(
            &name,
            "device.held",
            format!("HELD, no desired state written: {why}"),
        );
        run.held.push((name, why));
    }
    if let Some((canary, why)) = drones
        .first()
        .and_then(|c| run.held.iter().find(|(n, _)| *n == c.name).cloned())
    {
        run.rec.canary = Some(canary.clone());
        run.rec.verdict = "held".into();
        run.rec.reason = Some(format!("the canary {canary} is held: {why}"));
        run.step("", "rollout.held", format!("rollout HELD: the canary {canary} cannot run this release ({why}); nothing was written to any hub, no device was touched"));
        return Outcome::Abort;
    }
    Outcome::Go(go)
}
