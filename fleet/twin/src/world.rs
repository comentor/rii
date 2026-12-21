//! The world around the drones, apart from their bodies (those are [`patrol_core::Body`]): the
//! randomness, the gusts, the boats and the camera's look at them. The twin runs four drones in
//! it; the brain's kinematic backend runs one, with the same code.

use crate::coastal_strip;
use crate::detector::LightParams;
use patrol_core::Site;

/// Seed salt of the detector's stream: switching the detector on does not change the gusts or the mail.
pub const BOAT_SALT: u64 = 0xB0A7_D07E_C7ED_5EED;

/// Time constant of the gusts (an Ornstein–Uhlenbeck process), seconds.
pub const GUST_TAU_S: f64 = 8.0;

/// splitmix64: small, fast and the same on every machine.
#[derive(Clone, Debug)]
pub struct Rng(pub u64);

impl Rng {
    pub fn next_u64(&mut self) -> u64 {
        self.0 = self.0.wrapping_add(0x9E37_79B9_7F4A_7C15);
        let mut z = self.0;
        z = (z ^ (z >> 30)).wrapping_mul(0xBF58_476D_1CE4_E5B9);
        z = (z ^ (z >> 27)).wrapping_mul(0x94D0_49BB_1331_11EB);
        z ^ (z >> 31)
    }
    pub fn unit(&mut self) -> f64 {
        (self.next_u64() >> 11) as f64 / (1u64 << 53) as f64
    }
    pub fn normal(&mut self) -> f64 {
        let (u, v) = (self.unit().max(1e-12), self.unit());
        (-2.0 * u.ln()).sqrt() * (std::f64::consts::TAU * v).cos()
    }
}

/// One step of the gusts: each axis relaxes to zero and is kicked by noise of std `sigma`.
pub fn gust_step(g: &mut [f64; 2], sigma: f64, dt: f64, rng: &mut Rng) {
    for x in g.iter_mut() {
        *x += -*x / GUST_TAU_S * dt + sigma * (2.0 * dt / GUST_TAU_S).sqrt() * rng.normal();
    }
}

/// A boat that turns up at a point of the coastal strip and stays for a while.
#[derive(Clone, Debug)]
pub struct Boat {
    pub x: f64,
    pub y: f64,
    pub from: f64,
    pub until: f64,
    pub found_at: Option<f64>,
    /// Is the boat inside each drone's footprint (a pass is the moment it enters).
    pub under: Vec<bool>,
}

/// `n` boats at random points of the coastal strip, each staying `dwell_s` within [0, end_s].
pub fn draw_boats(
    site: &Site,
    n: u32,
    dwell_s: f64,
    end_s: f64,
    drones: usize,
    rng: &mut Rng,
) -> Vec<Boat> {
    let strip = coastal_strip(site);
    let mut boats = vec![];
    for _ in 0..if strip.is_empty() { 0 } else { n } {
        let (cx, cy) = site.center(strip[(rng.next_u64() % strip.len() as u64) as usize]);
        let (x, y) = (
            cx + (rng.unit() - 0.5) * site.cell_m,
            cy + (rng.unit() - 0.5) * site.cell_m,
        );
        let from = rng.unit() * (end_s - dwell_s).max(0.0);
        boats.push(Boat {
            x,
            y,
            from,
            until: from + dwell_s,
            found_at: None,
            under: vec![false; drones],
        });
    }
    boats
}

/// What one look of drone `k`'s camera gave.
#[derive(Clone, Copy, Debug, Default, PartialEq)]
pub struct Look {
    /// Where the alarm is and whether a real boat raised it.
    pub alarm: Option<((f64, f64), bool)>,
    /// Metres of path that counted as surveyed.
    pub surveyed_m: f64,
}

/// One look of drone `k` at (x, y) after moving `step_m`: a pass of the footprint (radius² `r2`)
/// over a boat may find it; every km of path may raise a false alarm. A busy drone (circling)
/// raises no new alarm, and a found boat raises none again.
#[allow(clippy::too_many_arguments)] // the one detection step, shared by the twin and the brain's emulated detector; a struct would only be built and unpacked at both call sites
pub fn look(
    lp: &LightParams,
    boats: &mut [Boat],
    k: usize,
    x: f64,
    y: f64,
    step_m: f64,
    looking: bool,
    busy: bool,
    r2: f64,
    now: f64,
    rng: &mut Rng,
) -> Look {
    let mut out = Look::default();
    for b in boats.iter_mut() {
        let inside = looking
            && now >= b.from
            && now < b.until
            && (b.x - x).powi(2) + (b.y - y).powi(2) <= r2;
        let pass = inside && !b.under[k];
        b.under[k] = inside;
        if pass && !busy && b.found_at.is_none() && out.alarm.is_none() && rng.unit() < lp.p_detect
        {
            b.found_at = Some(now);
            out.alarm = Some(((b.x, b.y), true));
        }
    }
    if looking && !busy {
        out.surveyed_m = step_m;
        if rng.unit() < lp.p_false(step_m) && out.alarm.is_none() {
            out.alarm = Some(((x, y), false));
        }
    }
    out
}
