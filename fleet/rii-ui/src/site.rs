//! The map's ground truth, sent once: the grid, land and sea, the sectors, the hubs.

use anyhow::{Context, Result};
use patrol_core::{Params, Site};
use serde_json::{json, Value};
use std::path::Path;

/// The fleet's name of a hub of the site: `beach` → `hub-beach` (fleet.toml).
pub fn hub_device(name: &str) -> String {
    format!("hub-{name}")
}

fn r1(v: f64) -> f64 {
    (v * 10.0).round() / 10.0
}

pub fn describe(site: &Site, dir: &Path) -> Result<String> {
    let meta: Value =
        serde_json::from_str(&std::fs::read_to_string(dir.join("site.json")).context("site.json")?)
            .context("site.json")?;
    // Which hub each sector belongs to, as the site picker wrote it.
    let hub_of = |id: u8| -> Option<String> {
        meta["sectors"]
            .as_array()?
            .iter()
            .find(|s| s["id"].as_u64() == Some(id as u64))?["hub"]
            .as_str()
            .map(hub_device)
    };
    let mut p = Params::default();
    if let Some((agl, swath)) = twin::site_operating_point(dir) {
        p.agl = agl;
        p.swath = swath;
    }
    let v = json!({
        "rows": site.rows, "cols": site.cols, "cell_m": site.cell_m,
        "heights": site.heights.iter().map(|h| r1(*h as f64)).collect::<Vec<_>>(),
        "sectors": site.sectors,
        "weights": site.weights.iter().map(|w| (*w as f64 * 100.0).round() / 100.0).collect::<Vec<_>>(),
        "hubs": site.hubs.iter().map(|h| json!({"device": hub_device(&h.name), "name": h.name, "x": h.x, "y": h.y, "z": h.z, "pads": h.pads})).collect::<Vec<_>>(),
        "sector_info": site.sector_info.iter().map(|s| json!({
            "id": s.id, "cells": s.cells.len(), "weight": r1(s.weight),
            "centroid": [r1(s.centroid.0), r1(s.centroid.1)], "hub": hub_of(s.id),
        })).collect::<Vec<_>>(),
        "name": meta["name"].as_str().unwrap_or("site"),
        "attribution": meta["attribution"].as_str(),
        // The base layer: served at /api/site/ortho.jpg; it covers the square plus `margin_m` on every side.
        "ortho": meta["ortho"].get("margin_m").map(|m| json!({"margin_m": m, "px": meta["ortho"]["px"]})),
        "fresh_target_s": meta["patrol"]["fresh_target_s"].as_f64(),
        "latlon": meta["bbox"]["sw_latlon"],
        "params": {"swath": p.swath, "agl": p.agl, "speed": p.speed, "fresh_t": p.fresh_t, "reserve": p.reserve},
    });
    Ok(v.to_string())
}

/// The site's orthophoto (`site.json` → `ortho.file`, next to it), if it names one and the file is there. The name must
/// lie inside the site folder (no absolute path, no `..`, no link out of it): the file is served to the browser.
pub fn ortho(dir: &Path) -> Option<Vec<u8>> {
    let meta: Value =
        serde_json::from_str(&std::fs::read_to_string(dir.join("site.json")).ok()?).ok()?;
    let file = meta["ortho"]["file"].as_str()?;
    match crate::term::inside(dir, file) {
        Ok(p) => std::fs::read(p).ok(),
        Err(_) => {
            eprintln!("rii-ui: site.json names an orthophoto that is not a file inside the site folder: ignored");
            None
        }
    }
}

/// The freshness target the site asks for, seconds (`site.json` → `patrol.fresh_target_s`).
pub fn fresh_target(dir: &Path) -> Option<f64> {
    let meta: Value =
        serde_json::from_str(&std::fs::read_to_string(dir.join("site.json")).ok()?).ok()?;
    meta["patrol"]["fresh_target_s"].as_f64()
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn the_orthophoto_is_a_file_inside_the_site_folder_and_nothing_else() {
        let base = std::env::temp_dir().join(format!("rii-ui-site-{}", std::process::id()));
        let _ = std::fs::remove_dir_all(&base);
        let site = base.join("site");
        std::fs::create_dir_all(&site).unwrap();
        std::fs::write(base.join("secret.txt"), "secret").unwrap();
        std::fs::write(site.join("o.jpg"), "photo").unwrap();
        let point_at = |file: &str| {
            std::fs::write(
                site.join("site.json"),
                json!({"ortho": {"file": file}}).to_string(),
            )
            .unwrap()
        };

        point_at("o.jpg");
        assert_eq!(ortho(&site), Some(b"photo".to_vec()));
        point_at("./o.jpg");
        assert_eq!(ortho(&site), Some(b"photo".to_vec()));
        point_at("../secret.txt");
        assert_eq!(ortho(&site), None, "up and out");
        point_at(&base.join("secret.txt").display().to_string());
        assert_eq!(ortho(&site), None, "an absolute path");
        std::os::unix::fs::symlink(base.join("secret.txt"), site.join("link.jpg")).unwrap();
        point_at("link.jpg");
        assert_eq!(ortho(&site), None, "a link that leads out");
        point_at("missing.jpg");
        assert_eq!(ortho(&site), None);
        let _ = std::fs::remove_dir_all(&base);
    }
}
