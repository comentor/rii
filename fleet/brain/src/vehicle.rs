//! The drone under the brain: a [`Vehicle`] carries out the brain's [`Command`]s and says where
//! it is. Two backends: [`Kinematic`] (the twin's point mass, in-process) and `px4::Px4`
//! (a PX4 autopilot over MAVLink).

use anyhow::{Context, Result};
use patrol_core::{Body, Command, LandProfile, Params, Site};
use serde::{Deserialize, Serialize};
use std::path::PathBuf;
use std::sync::Arc;
use twin::world::{gust_step, Rng};

/// Who flies the drone.
#[derive(Clone, Copy, Debug, PartialEq, Eq, Serialize)]
pub enum Control {
    Brain,
    /// A person (or the autopilot's own failsafe): the brain only watches.
    Human,
}

#[derive(Clone, Debug, PartialEq)]
pub struct VehicleState {
    /// Site frame: x east, y north, z metres above the sea.
    pub pos: [f64; 3],
    /// 0..1
    pub battery: f64,
    /// The hub whose pad the drone stands on.
    pub landed: Option<u8>,
    pub vel_mps: f64,
    pub heading_deg: f64,
    pub control: Control,
    /// Why the control is what it is, in a few words (`mode POSCTL`).
    pub control_note: String,
    /// `ok` · `lost` · `none` (the kinematic backend has no autopilot).
    pub link: &'static str,
    /// The vehicle knows where it is and can take commands.
    pub ready: bool,
    /// Why it is not ready, in a few words, while `ready` is false. The words do not change from one step to the next, so
    /// the drone can say them once.
    pub why_not_ready: Option<String>,
    /// The battery ran out in the air; the drone is gone.
    pub lost: bool,
}

/// What carrying out one command did.
#[derive(Clone, Copy, Debug, Default, PartialEq)]
pub struct Applied {
    pub took_off: bool,
    pub touched_down: Option<u8>,
    pub charged: bool,
    /// Horizontal metres moved.
    pub moved_m: f64,
}

pub trait Vehicle: Send {
    fn state(&self) -> VehicleState;
    /// Read what the autopilot sent since the last call (`now`: sim seconds).
    fn poll(&mut self, _now: f64) {}
    /// Carry out `cmd` for the next `dt` sim seconds.
    fn apply(&mut self, now: f64, dt: f64, cmd: &Command) -> Applied;
    /// A hub runs the charge timer of this drone's pad (true) or nobody does (false: the vehicle
    /// charges on its own timer).
    fn set_hub_charging(&mut self, _on: bool) {}
    /// The hub says the charge on its pad is done.
    fn hub_charged(&mut self) -> bool {
        false
    }
    /// The wind the vehicle measures, if it measures one (the air's velocity, site frame).
    fn measured_wind(&self) -> Option<[f64; 2]> {
        None
    }
    /// How the autopilot lands, if the vehicle knows (PX4: read from its parameters). None: it descends at `Params::descend_ms`.
    fn landing_profile(&self) -> Option<LandProfile> {
        None
    }
    /// A person takes the drone over (true) or gives it back (false): the kinematic backend's
    /// stand-in for a mode switch on the remote. A real autopilot reports it itself.
    fn set_human(&mut self, _on: bool) {}
    /// The weather of the scenario changed (the kinematic backend flies in it; a real vehicle
    /// flies in the real one).
    fn set_weather(&mut self, _mean_wind: [f64; 2], _gust: f64) {}
    /// An operator's live change of the parameters the vehicle itself reads: the patrol's `Params` (speed, reserve, charge
    /// target), the pad charge time and the lowest height over a leg's ground.
    fn set_params(&mut self, _p: &Params, _charge_s: f64, _min_agl: f64) {}
    /// Keep the vehicle's state over a restart of the process.
    fn save(&self) -> Result<()> {
        Ok(())
    }
}

/// The pad every drone starts on: the drones fill the hubs in order, as in the twin.
pub fn start_hub(site: &Site, id: u8) -> u8 {
    let mut slot = 0u8;
    for h in &site.hubs {
        for _ in 0..h.pads {
            slot += 1;
            if slot == id {
                return h.id;
            }
        }
    }
    site.hubs.last().map(|h| h.id).unwrap_or(0)
}

// ───────────────────────────── kinematic backend ─────────────────────────────

#[derive(Serialize, Deserialize)]
struct Saved {
    body: Body,
    lost: bool,
}

/// The twin's point mass, flown in-process: [`Body::step`] in the mean wind plus gusts.
/// The gusts are one seeded series stepped every 0.1 s of sim time from t = 0, so every process
/// with the same seed and epoch flies in the same gusts (in the twin they are the same over the bay).
pub struct Kinematic {
    site: Arc<Site>,
    p: Params,
    pub body: Body,
    mean_wind: [f64; 2],
    gust_sigma: f64,
    gust: [f64; 2],
    gust_rng: Rng,
    gust_k: i64,
    charge_s: f64,
    hub_charging: bool,
    human: bool,
    vel: f64,
    heading: f64,
    lost: bool,
    hold: Option<(f64, f64)>,
    path: Option<PathBuf>,
}

/// Sim seconds between two gust steps (the twin's step).
pub const GUST_DT: f64 = 0.1;

impl Kinematic {
    /// On its start pad, charged; or where `path` (vehicle.json) says it was.
    #[allow(clippy::too_many_arguments)] // one argument per setting of the twin's vehicle (site, params, id, wind, gust, seed, charge, saved path), set at one call in main.rs
    pub fn new(
        site: Arc<Site>,
        p: Params,
        id: u8,
        mean_wind: [f64; 2],
        gust: f64,
        seed: u64,
        charge_s: f64,
        path: Option<PathBuf>,
    ) -> Result<Kinematic> {
        let hub = start_hub(&site, id);
        let mut body = Body::on_pad(site.hub(hub), charge_s);
        body.battery = p.charge_to.min(1.0);
        let mut lost = false;
        if let Some(p) = path.as_ref().filter(|p| p.exists()) {
            let s: Saved = serde_json::from_str(&std::fs::read_to_string(p)?)
                .with_context(|| format!("{}", p.display()))?;
            body = s.body;
            lost = s.lost;
        }
        Ok(Kinematic {
            site,
            p,
            body,
            mean_wind,
            gust_sigma: gust,
            gust: [0.0; 2],
            gust_rng: Rng(seed ^ 0x6057_0000_0000_0001),
            gust_k: 0,
            charge_s,
            hub_charging: false,
            human: false,
            vel: 0.0,
            heading: 0.0,
            lost,
            hold: None,
            path,
        })
    }

    /// The air's velocity at sim time `now`: the mean wind plus the gust of that step.
    pub fn wind_at(&mut self, now: f64) -> [f64; 2] {
        let k = (now / GUST_DT).round() as i64;
        if self.gust_sigma > 0.0 {
            while self.gust_k < k {
                gust_step(&mut self.gust, self.gust_sigma, GUST_DT, &mut self.gust_rng);
                self.gust_k += 1;
            }
        }
        [
            self.mean_wind[0] + self.gust[0],
            self.mean_wind[1] + self.gust[1],
        ]
    }
}

impl Vehicle for Kinematic {
    fn state(&self) -> VehicleState {
        VehicleState {
            pos: [self.body.x, self.body.y, self.body.z],
            battery: self.body.battery,
            landed: self.body.landed,
            vel_mps: self.vel,
            heading_deg: self.heading,
            control: if self.human {
                Control::Human
            } else {
                Control::Brain
            },
            control_note: if self.human {
                "a person holds the drone (control topic)".into()
            } else {
                String::new()
            },
            link: "none",
            ready: true,
            why_not_ready: None,
            lost: self.lost,
        }
    }

    fn apply(&mut self, now: f64, dt: f64, cmd: &Command) -> Applied {
        if self.lost {
            return Applied::default();
        }
        let wind = self.wind_at(now);
        // A person on the sticks holds the drone where it is; on the pad it stays on the pad.
        let held;
        let cmd = if self.human {
            if self.body.landed.is_some() {
                &Command::Idle
            } else {
                let (x, y) = *self.hold.get_or_insert((self.body.x, self.body.y));
                held = Command::Goto {
                    x,
                    y,
                    agl: self.body.z - self.site.ground(self.body.x, self.body.y),
                };
                &held
            }
        } else {
            self.hold = None;
            cmd
        };
        let (x0, y0) = (self.body.x, self.body.y);
        let charge_s = if self.hub_charging {
            f64::INFINITY
        } else {
            self.charge_s
        };
        let m = self.body.step(&self.site, &self.p, cmd, wind, dt, charge_s);
        let (dx, dy) = (self.body.x - x0, self.body.y - y0);
        let moved = (dx * dx + dy * dy).sqrt();
        self.vel = moved / dt;
        if moved > 1e-6 {
            self.heading = (dx.atan2(dy).to_degrees() + 360.0) % 360.0;
        }
        if self.body.landed.is_none() && self.body.battery <= 0.0 {
            self.body.battery = 0.0;
            self.lost = true;
        }
        Applied {
            took_off: m.took_off,
            touched_down: m.touched_down,
            charged: m.charged,
            moved_m: moved,
        }
    }

    fn set_hub_charging(&mut self, on: bool) {
        self.hub_charging = on;
    }

    fn hub_charged(&mut self) -> bool {
        self.body.charge_full()
    }

    fn set_weather(&mut self, mean_wind: [f64; 2], gust: f64) {
        self.mean_wind = mean_wind;
        self.gust_sigma = gust;
    }

    fn set_human(&mut self, on: bool) {
        self.human = on;
    }

    fn set_params(&mut self, p: &Params, charge_s: f64, _min_agl: f64) {
        self.p = p.clone();
        self.charge_s = charge_s;
    }

    fn save(&self) -> Result<()> {
        if let Some(p) = &self.path {
            let tmp = p.with_extension("json.tmp");
            std::fs::write(
                &tmp,
                serde_json::to_vec(&Saved {
                    body: self.body,
                    lost: self.lost,
                })?,
            )?;
            std::fs::rename(&tmp, p)?;
        }
        Ok(())
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    fn site() -> Arc<Site> {
        twin::load_site(
            &std::path::Path::new(env!("CARGO_MANIFEST_DIR")).join("../../patrol/site-bc"),
        )
        .unwrap()
    }

    #[test]
    fn drones_fill_the_hubs_in_order() {
        let s = site();
        assert_eq!(
            (1..=4).map(|i| start_hub(&s, i)).collect::<Vec<_>>(),
            vec![0, 0, 1, 1]
        );
    }

    #[test]
    fn the_same_seed_gives_the_same_gusts_whenever_a_process_starts() {
        let s = site();
        let mut a = Kinematic::new(
            s.clone(),
            Params::default(),
            1,
            [-3.0, 0.0],
            1.5,
            9,
            90.0,
            None,
        )
        .unwrap();
        let mut b =
            Kinematic::new(s, Params::default(), 2, [-3.0, 0.0], 1.5, 9, 90.0, None).unwrap();
        for k in 0..500 {
            a.wind_at(k as f64 * 0.1);
        }
        // b starts late and catches up: the same gust at the same sim time.
        assert_eq!(a.wind_at(50.0), b.wind_at(50.0));
        assert_ne!(a.wind_at(50.0), [-3.0, 0.0]);
    }

    #[test]
    fn a_person_holds_the_drone_and_the_state_survives_a_restart() {
        let s = site();
        let dir = std::env::temp_dir().join(format!("brain-veh-{}", std::process::id()));
        std::fs::create_dir_all(&dir).unwrap();
        let path = dir.join("vehicle.json");
        let _ = std::fs::remove_file(&path);
        let mut v = Kinematic::new(
            s.clone(),
            Params::default(),
            1,
            [0.0; 2],
            0.0,
            1,
            90.0,
            Some(path.clone()),
        )
        .unwrap();
        let mut now = 0.0;
        for _ in 0..300 {
            v.apply(now, 0.1, &Command::Takeoff { agl: 60.0 });
            now += 0.1;
        }
        assert!(v.state().landed.is_none());
        v.set_human(true);
        let before = v.state().pos;
        for _ in 0..50 {
            v.apply(
                now,
                0.1,
                &Command::Goto {
                    x: 0.0,
                    y: 0.0,
                    agl: 60.0,
                },
            );
            now += 0.1;
        }
        let after = v.state().pos;
        assert!(
            (before[0] - after[0]).abs() < 1e-9 && (before[1] - after[1]).abs() < 1e-9,
            "held in place"
        );
        assert_eq!(v.state().control, Control::Human);
        v.save().unwrap();
        let w =
            Kinematic::new(s, Params::default(), 1, [0.0; 2], 0.0, 1, 90.0, Some(path)).unwrap();
        assert_eq!(w.state().pos, after);
        assert_eq!(w.state().battery, v.state().battery);
    }
}
