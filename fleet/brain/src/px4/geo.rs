//! Site frame ↔ PX4, a port of `sim/box/baylib.py` (the scripts that fly the simulated world on the box).
//!
//! Two projections, one per side, as the real code does it:
//! - Gazebo's NavSat makes the GPS fix from the world position: WGS84 ellipsoid, the ENU tangent
//!   plane at the world origin → ECEF → geodetic.
//! - PX4 turns lat/lon into its local NED x/y around its reference point with an azimuthal
//!   equidistant projection on a sphere of radius 6371000 m.
//!
//! At 47.4° N they differ by 0.28 % eastwards: taking PX4's metres for site metres puts the
//! drone 1.4 m off after a 510 m leg. Height: PX4's z is relative, 0 on the spawn pad, so the
//! height of the landing gear above the sea = spawn pad top − z.

use anyhow::{Context, Result};
use serde_json::Value;
use std::path::Path;

pub const WGS84_A: f64 = 6378137.0;
pub const WGS84_E2: f64 = 6.69437999014e-3;
/// PX4's CONSTANTS_RADIUS_OF_EARTH (src/lib/geo).
pub const PX4_EARTH_R: f64 = 6371000.0;

pub fn geo_to_ecef(lat: f64, lon: f64, h: f64) -> [f64; 3] {
    let (s, c) = (lat.sin(), lat.cos());
    let n = WGS84_A / (1.0 - WGS84_E2 * s * s).sqrt();
    [
        (n + h) * c * lon.cos(),
        (n + h) * c * lon.sin(),
        (n * (1.0 - WGS84_E2) + h) * s,
    ]
}

pub fn ecef_to_geo(p: [f64; 3]) -> (f64, f64, f64) {
    let [x, y, z] = p;
    let lon = y.atan2(x);
    let r = x.hypot(y);
    let mut lat = z.atan2(r * (1.0 - WGS84_E2));
    for _ in 0..6 {
        let s = lat.sin();
        let n = WGS84_A / (1.0 - WGS84_E2 * s * s).sqrt();
        let h = r / lat.cos() - n;
        lat = z.atan2(r * (1.0 - WGS84_E2 * n / (n + h)));
    }
    let s = lat.sin();
    let n = WGS84_A / (1.0 - WGS84_E2 * s * s).sqrt();
    (lat, lon, r / lat.cos() - n)
}

/// ECEF → ENU rotation at (lat0, lon0).
pub fn enu_rot(lat0: f64, lon0: f64) -> [[f64; 3]; 3] {
    let (sl, cl, so, co) = (lat0.sin(), lat0.cos(), lon0.sin(), lon0.cos());
    [
        [-so, co, 0.0],
        [-sl * co, -sl * so, cl],
        [cl * co, cl * so, sl],
    ]
}

/// lat/lon (rad) → PX4 local x north, y east (m).
pub fn px4_project(lat0: f64, lon0: f64, lat: f64, lon: f64) -> (f64, f64) {
    let (sl0, cl0) = (lat0.sin(), lat0.cos());
    let (sl, cl, cdl) = (lat.sin(), lat.cos(), (lon - lon0).cos());
    let arg = (sl0 * sl + cl0 * cl * cdl).clamp(-1.0, 1.0);
    let c = arg.acos();
    let k = if c.abs() > 0.0 { c / c.sin() } else { 1.0 };
    (
        k * (cl0 * sl - sl0 * cl * cdl) * PX4_EARTH_R,
        k * cl * (lon - lon0).sin() * PX4_EARTH_R,
    )
}

/// PX4 local x north, y east (m) → lat/lon (rad).
pub fn px4_reproject(lat0: f64, lon0: f64, x: f64, y: f64) -> (f64, f64) {
    let (xr, yr) = (x / PX4_EARTH_R, y / PX4_EARTH_R);
    let c = xr.hypot(yr);
    if c == 0.0 {
        return (lat0, lon0);
    }
    let (sc, cc) = (c.sin(), c.cos());
    let (sl0, cl0) = (lat0.sin(), lat0.cos());
    let lat = (cc * sl0 + xr * sc * cl0 / c).asin();
    let lon = lon0 + (yr * sc).atan2(c * cl0 * cc - xr * sl0 * sc);
    (lat, lon)
}

/// The simulated world (sim/world/bc/bc.json): where the site's origin is on the globe, and the
/// top of the pad PX4 booted on.
#[derive(Clone, Debug)]
pub struct Bay {
    pub lat0: f64,
    pub lon0: f64,
    pub h0: f64,
    ecef0: [f64; 3],
    rot: [[f64; 3]; 3],
    /// Height above the sea of the pad top the vehicle spawned on (PX4's z = 0).
    pub spawn_top: f64,
    /// (name, centre x, centre y, top z) of every pad in the world.
    pub pads: Vec<(String, f64, f64, f64)>,
    /// Where the SITE's origin is in the world frame (x east, y north, m). The bay's world is built around the
    /// patrol square (0, 0); the bc world is 4 km wide and the square starts at (900, 1290).
    pub site_origin: (f64, f64),
}

impl Bay {
    pub fn new(lat0_deg: f64, lon0_deg: f64, h0: f64, spawn_top: f64) -> Bay {
        let (lat0, lon0) = (lat0_deg.to_radians(), lon0_deg.to_radians());
        Bay {
            lat0,
            lon0,
            h0,
            ecef0: geo_to_ecef(lat0, lon0, h0),
            rot: enu_rot(lat0, lon0),
            spawn_top,
            pads: vec![],
            site_origin: (0.0, 0.0),
        }
    }

    /// Reads the world file (bc.json); the vehicle spawned on `spawn_pad` (None: the world's own spawn pad).
    pub fn load(path: &Path, spawn_pad: Option<&str>) -> Result<Bay> {
        let v: Value = serde_json::from_str(
            &std::fs::read_to_string(path).with_context(|| format!("{}", path.display()))?,
        )?;
        let sph = &v["spherical"];
        let pads = v["pads"]
            .as_array()
            .context("pads")?
            .iter()
            .enumerate()
            .map(|(i, p)| -> Result<(String, f64, f64, f64)> {
                let num = |x: &Value, what: &str| {
                    x.as_f64().with_context(|| {
                        format!("{}: pad {i} has no number for {what}", path.display())
                    })
                };
                Ok((
                    p["name"]
                        .as_str()
                        .with_context(|| format!("{}: pad {i} has no name", path.display()))?
                        .to_string(),
                    num(&p["center_m"][0], "center_m[0]")?,
                    num(&p["center_m"][1], "center_m[1]")?,
                    num(&p["top_z_m"], "top_z_m")?,
                ))
            })
            .collect::<Result<Vec<_>>>()?;
        let spawn = spawn_pad
            .map(str::to_string)
            .or_else(|| v["spawn"]["pad"].as_str().map(str::to_string))
            .context("spawn pad")?;
        let top = pads
            .iter()
            .find(|p| p.0 == spawn)
            .with_context(|| format!("no pad '{spawn}' in {}", path.display()))?
            .3;
        let mut b = Bay::new(
            sph["lat_deg"].as_f64().context("lat_deg")?,
            sph["lon_deg"].as_f64().context("lon_deg")?,
            sph["elevation_m"].as_f64().unwrap_or(0.0),
            top,
        );
        b.pads = pads;
        Ok(b)
    }

    /// Puts the site's frame where the world's pads say it is: the site's hub `name` is at (sx, sy) in the site
    /// frame and its pad is at the same place in the world, so the origin of the site is the difference. Pad
    /// centres are moved into the site frame too. Errors if the pad is not in the world file.
    pub fn align_site(&mut self, hub: &str, sx: f64, sy: f64) -> Result<()> {
        let p = self
            .pads
            .iter()
            .find(|p| p.0 == hub)
            .with_context(|| format!("no pad '{hub}' in the world file"))?;
        self.site_origin = (p.1 - sx, p.2 - sy);
        for p in &mut self.pads {
            p.1 -= self.site_origin.0;
            p.2 -= self.site_origin.1;
        }
        Ok(())
    }

    /// Site (the patrol square's frame) → geodetic (rad).
    pub fn world_to_geo(&self, x: f64, y: f64, z: f64) -> (f64, f64) {
        let (x, y) = (x + self.site_origin.0, y + self.site_origin.1);
        let v = [x, y, z - self.h0];
        let r = &self.rot;
        // ecef0 + rotᵀ · v
        let p = [
            self.ecef0[0] + r[0][0] * v[0] + r[1][0] * v[1] + r[2][0] * v[2],
            self.ecef0[1] + r[0][1] * v[0] + r[1][1] * v[1] + r[2][1] * v[2],
            self.ecef0[2] + r[0][2] * v[0] + r[1][2] * v[1] + r[2][2] * v[2],
        ];
        let (lat, lon, _) = ecef_to_geo(p);
        (lat, lon)
    }

    /// Geodetic (rad, height h) → site x east, y north.
    pub fn geo_to_world(&self, lat: f64, lon: f64, h: f64) -> (f64, f64) {
        let (x, y) = self.geo_to_world_frame(lat, lon, h);
        (x - self.site_origin.0, y - self.site_origin.1)
    }

    fn geo_to_world_frame(&self, lat: f64, lon: f64, h: f64) -> (f64, f64) {
        let e = geo_to_ecef(lat, lon, h);
        let d = [
            e[0] - self.ecef0[0],
            e[1] - self.ecef0[1],
            e[2] - self.ecef0[2],
        ];
        let r = &self.rot;
        (
            r[0][0] * d[0] + r[0][1] * d[1] + r[0][2] * d[2],
            r[1][0] * d[0] + r[1][1] * d[1] + r[1][2] * d[2],
        )
    }

    /// PX4 local position (NED, around the reference in degrees) → site (x, y, z of the landing gear).
    pub fn to_world(&self, n: f64, e: f64, d: f64, ref_lat_deg: f64, ref_lon_deg: f64) -> [f64; 3] {
        let z = self.spawn_top - d;
        let (lat, lon) = px4_reproject(ref_lat_deg.to_radians(), ref_lon_deg.to_radians(), n, e);
        let (x, y) = self.geo_to_world(lat, lon, z);
        [x, y, z]
    }

    /// Site point → PX4 local NED setpoint for the given reference.
    pub fn to_local(&self, x: f64, y: f64, z: f64, ref_lat_deg: f64, ref_lon_deg: f64) -> [f64; 3] {
        let (lat, lon) = self.world_to_geo(x, y, z);
        let (n, e) = px4_project(ref_lat_deg.to_radians(), ref_lon_deg.to_radians(), lat, lon);
        [n, e, self.spawn_top - z]
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    // Reference numbers from sim/box/baylib.py (pixi python, numpy float64) for the Nanaimo world's origin.
    fn bay() -> Bay {
        Bay::new(49.162, -123.9547, 0.0, 3.643)
    }
    fn close(a: f64, b: f64, tol: f64) {
        assert!((a - b).abs() <= tol, "{a} vs {b}");
    }

    #[test]
    fn ecef_both_ways_as_baylib() {
        let p = geo_to_ecef(47.40f64.to_radians(), 8.55f64.to_radians(), 120.0);
        close(p[0], 4277072.65819036, 1e-6);
        close(p[1], 643029.1068332545, 1e-6);
        close(p[2], 4672067.742332874, 1e-6);
        let (lat, lon, h) = ecef_to_geo(p);
        close(lat, 0.8272860654453122, 1e-13);
        close(lon, 0.14922565104551516, 1e-13);
        close(h, 119.99999999906868, 1e-6);
    }

    #[test]
    fn px4_sphere_both_ways_as_baylib() {
        let b = bay();
        let (n, e) = px4_project(
            b.lat0,
            b.lon0,
            49.1650f64.to_radians(),
            (-123.9490f64).to_radians(),
        );
        close(n, 333.6003766383226, 1e-6);
        close(e, 414.4382306104231, 1e-6);
        let (lat, lon) = px4_reproject(b.lat0, b.lon0, 510.0, -120.0);
        close(lat, 0.858118816887795, 1e-13);
        close(lon, -2.163446444628023, 1e-13);
    }

    #[test]
    fn site_and_px4_frames_as_baylib() {
        let b = bay();
        let (lat, lon) = b.world_to_geo(1005.0, 1215.0, 102.84);
        close(lat, 0.8582294263671256, 1e-13);
        close(lon, -2.1631770908404486, 1e-13);
        let (x, y) = b.geo_to_world(lat, lon, 102.84);
        close(x, 1004.9999693555319, 1e-6);
        close(y, 1214.9999628444089, 1e-6);
        // PX4's reference: the beach pad, where the vehicle booted.
        let (rlat, rlon) = b.world_to_geo(981.5, 1606.5, 3.643);
        close(rlat.to_degrees(), 49.17644445862442, 1e-11);
        close(rlon.to_degrees(), -123.94123875519287, 1e-11);
        let (rlat, rlon) = (49.17644445862442, -123.94123875519287);
        let w = b.to_world(750.0, 510.0, -60.0, rlat, rlon);
        close(w[0], 1492.9338398147725, 1e-6);
        close(w[1], 2356.736881383031, 1e-6);
        close(w[2], 63.643, 1e-9);
        let l = b.to_local(1005.0, 1215.0, 102.84, rlat, rlon);
        close(l[0], -391.4587825021609, 1e-6);
        close(l[1], 23.343724817561206, 1e-6);
        close(l[2], -99.197, 1e-9);
        // The sphere is not the ellipsoid: PX4's metres taken for site metres would be 1.4 m off.
        assert!((w[0] - (981.5 + 510.0)).abs() > 1.0);
    }

    #[test]
    fn bc_json_loads_and_matches_the_site() {
        // The Nanaimo world: the world file; its pad centres are the bc site's hubs (x_km, y_km).
        let root = Path::new(env!("CARGO_MANIFEST_DIR")).join("../..");
        let b = Bay::load(&root.join("sim/world/bc/bc.json"), None).unwrap();
        close(b.lat0.to_degrees(), 49.162, 1e-9);
        close(b.lon0.to_degrees(), -123.9547, 1e-9);
        close(b.spawn_top, 3.643, 1e-9);
        assert_eq!(b.pads.len(), 2);
        close(
            Bay::load(&root.join("sim/world/bc/bc.json"), Some("hill"))
                .unwrap()
                .spawn_top,
            11.6871,
            1e-9,
        );
        let site: Value = serde_json::from_str(
            &std::fs::read_to_string(root.join("patrol/site-bc/site.json")).unwrap(),
        )
        .unwrap();
        for h in site["hubs"].as_array().unwrap() {
            let name = h["name"].as_str().unwrap();
            let pad = b
                .pads
                .iter()
                .find(|p| p.0 == name)
                .unwrap_or_else(|| panic!("no pad {name}"));
            close(pad.1, h["x_km"].as_f64().unwrap() * 1000.0, 1.0);
            close(pad.2, h["y_km"].as_f64().unwrap() * 1000.0, 1.0);
        }
        // the patrol square starts at (900, 1290) in this world: the hub's local metres fix it
        let mut b2 = b.clone();
        b2.align_site("beach", 81.5, 316.5).unwrap();
        close(b2.site_origin.0, 900.0, 1e-9);
        close(b2.site_origin.1, 1290.0, 1e-9);
        close(b2.pads[1].1, 960.5, 1e-9);
        let (lat2, lon2) = b2.world_to_geo(81.5, 316.5, 3.643);
        close(lat2.to_degrees(), 49.176444, 2e-6);
        close(lon2.to_degrees(), -123.941239, 2e-6);
        let (x, y) = b2.geo_to_world(lat2, lon2, 3.643);
        close(x, 81.5, 1e-3);
        close(y, 316.5, 1e-3);
        // the beach pad is at the lat/lon the site names (49.176444, -123.941239)
        let (lat, lon) = b.world_to_geo(981.5, 1606.5, 3.643);
        close(lat.to_degrees(), 49.176444, 2e-6);
        close(lon.to_degrees(), -123.941239, 2e-6);
    }

    /// A world file with a pad that lacks its centre or top used to load with 0.0 there, and the drone then landed at
    /// the wrong place without a word. It is an error that names the pad and the field.
    #[test]
    fn a_world_file_with_a_pad_missing_a_number_is_refused() {
        let dir = std::env::temp_dir().join(format!("brain-bay-{}", std::process::id()));
        std::fs::create_dir_all(&dir).unwrap();
        let world = |pad: &str| {
            format!(
                r#"{{"spherical": {{"lat_deg": 49.0, "lon_deg": -123.0}}, "spawn": {{"pad": "a"}}, "pads": [{pad}]}}"#
            )
        };
        let load = |name: &str, pad: &str| {
            let p = dir.join(name);
            std::fs::write(&p, world(pad)).unwrap();
            Bay::load(&p, None)
        };
        let b = load(
            "ok.json",
            r#"{"name": "a", "center_m": [1.0, 2.0], "top_z_m": 3.0}"#,
        )
        .unwrap();
        assert_eq!(b.pads, vec![("a".to_string(), 1.0, 2.0, 3.0)]);
        for (what, pad) in [
            ("top_z_m", r#"{"name": "a", "center_m": [1.0, 2.0]}"#),
            (
                "center_m[1]",
                r#"{"name": "a", "center_m": [1.0], "top_z_m": 3.0}"#,
            ),
            ("center_m[0]", r#"{"name": "a", "top_z_m": 3.0}"#),
            (
                "center_m[0]",
                r#"{"name": "a", "center_m": ["x", 2.0], "top_z_m": 3.0}"#,
            ),
        ] {
            let e = format!("{:#}", load("bad.json", pad).unwrap_err());
            assert!(e.contains(what) && e.contains("pad 0"), "{what}: {e}");
        }
        let e = format!(
            "{:#}",
            load("noname.json", r#"{"center_m": [1.0, 2.0], "top_z_m": 3.0}"#).unwrap_err()
        );
        assert!(e.contains("no name"), "{e}");
        let _ = std::fs::remove_dir_all(&dir);
    }
}
