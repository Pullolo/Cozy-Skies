//! The planet: a sphere of 600 km radius with surface gravity 9.81 m/s^2, so you can climb out
//! of the atmosphere and orbit it (low orbit ~2.3 km/s, ~30 min around).
//!
//! # Frames
//!
//! * **Planet frame** (f64): centre at the origin, not rotating. The home airfield sits at
//!   the north pole of the frame, `(0, R, 0)`, and the home tangent frame has the planet's
//!   axes, so near home planet X/Z are the terrain's X/Z.
//! * **Local frame** (f32, what the physics and renderer use): a flat-looking frame tangent
//!   to the planet at a surface point, +Y up there, planet centre at `(0, -R, 0)`. It is the
//!   floating origin: the world re-bases it under the player every few hundred metres
//!   (`World::rebase`), so coordinates stay small and `Vec3::Y` stays "up" to within a few
//!   hundredths of a degree. `Frame::rot` maps local axes to planet axes; local point `p` is
//!   planet point `rot * (p + R Y)`.
//! * **Home map** (the terrain's X/Z): azimuthal equidistant coordinates around home, i.e.
//!   arc length along the surface. The terrain heightfield is defined in it and bent onto
//!   the sphere, by `Ground` for the physics and by the vertex shaders for the renderer.
//!
//! Physics in the local frame is exact Cartesian: central inverse-square gravity towards
//! `(0, -R, 0)`, so orbits come out of the integration without any special case.
use crate::airfield::Airfield;
use crate::airfield::Surface;
use crate::terrain::Terrain;
use glam::{DQuat, DVec3, Quat, Vec3};

/// Planet radius (m)
pub const RADIUS: f32 = 600_000.0;
pub const RADIUS_F64: f64 = 600_000.0;
/// Surface gravity (m/s^2)
pub const G0: f32 = crate::atmosphere::GRAVITY;
/// Gravitational parameter GM (m^3/s^2)
pub const MU: f64 = 9.81 * RADIUS_F64 * RADIUS_F64;
/// Sea level of the planet's ocean (m above the sphere)
pub const SEA_LEVEL: f32 = 0.0;
/// Where the detailed home terrain hands over to the planet's own relief (map distance, m)
pub const HOME_INNER: f32 = 30_000.0;
pub const HOME_OUTER: f32 = 55_000.0;

/// Planet centre in the local frame
pub fn centre() -> Vec3 {
    Vec3::new(0.0, -RADIUS, 0.0)
}

/// Altitude above the sphere of a local point (cancellation-free)
pub fn altitude(p: Vec3) -> f32 {
    let (x, y, z) = (p.x as f64, p.y as f64, p.z as f64);
    let r = RADIUS_F64;
    let s = (x * x + z * z + (y + r) * (y + r)).sqrt();
    ((x * x + z * z + y * y + 2.0 * r * y) / (s + r)) as f32
}

/// Local "up" (radial unit vector) at a local point
pub fn up_at(p: Vec3) -> Vec3 {
    let d = DVec3::new(p.x as f64, p.y as f64 + RADIUS_F64, p.z as f64);
    d.normalize().as_vec3()
}

/// Gravitational acceleration (m/s^2, local frame) at a local point
pub fn gravity(p: Vec3) -> Vec3 {
    let d = DVec3::new(p.x as f64, p.y as f64 + RADIUS_F64, p.z as f64);
    let r2 = d.length_squared();
    (-d * (MU / (r2 * r2.sqrt()))).as_vec3()
}

/// Circular orbit speed (m/s) at an altitude
pub fn orbit_speed(alt: f32) -> f32 {
    (MU / (RADIUS_F64 + alt as f64)).sqrt() as f32
}

/// Keplerian orbit of a state (local frame): apoapsis / periapsis altitudes (m), and whether
/// the orbit is closed. Periapsis below the surface means the trajectory comes down.
#[derive(Clone, Copy, Debug, Default, PartialEq)]
pub struct Orbit {
    pub apoapsis: f32,
    pub periapsis: f32,
    pub eccentricity: f32,
    /// Orbital period (s), infinite when not bound
    pub period: f32,
    pub bound: bool,
}

pub fn orbit(pos: Vec3, vel: Vec3) -> Orbit {
    let r = DVec3::new(pos.x as f64, pos.y as f64 + RADIUS_F64, pos.z as f64);
    let v = vel.as_dvec3();
    let rl = r.length();
    let energy = v.length_squared() * 0.5 - MU / rl;
    let h = r.cross(v);
    let e_vec = v.cross(h) / MU - r / rl;
    let e = e_vec.length();
    if energy >= 0.0 {
        let rp = h.length_squared() / MU / (1.0 + e);
        return Orbit { apoapsis: f32::INFINITY, periapsis: (rp - RADIUS_F64) as f32, eccentricity: e as f32, period: f32::INFINITY, bound: false };
    }
    let a = -MU / (2.0 * energy);
    let period = std::f64::consts::TAU * (a * a * a / MU).sqrt();
    Orbit { apoapsis: (a * (1.0 + e) - RADIUS_F64) as f32, periapsis: (a * (1.0 - e) - RADIUS_F64) as f32, eccentricity: e as f32, period: period as f32, bound: true }
}

/// The local frame's placement on the planet (the floating origin)
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Frame {
    /// Local axes -> planet axes
    pub rot: DQuat,
}

impl Default for Frame {
    fn default() -> Self {
        Frame { rot: DQuat::IDENTITY }
    }
}

impl Frame {
    /// Planet-frame position of a local point
    pub fn to_planet(&self, p: Vec3) -> DVec3 {
        self.rot * DVec3::new(p.x as f64, p.y as f64 + RADIUS_F64, p.z as f64)
    }
    /// Local position of a planet-frame point
    pub fn to_local(&self, p: DVec3) -> Vec3 {
        let l = self.rot.inverse() * p;
        Vec3::new(l.x as f32, (l.y - RADIUS_F64) as f32, l.z as f32)
    }
    pub fn dir_to_planet(&self, d: Vec3) -> Vec3 {
        (self.rot * d.as_dvec3()).as_vec3()
    }
    pub fn dir_to_local(&self, d: Vec3) -> Vec3 {
        (self.rot.inverse() * d.as_dvec3()).as_vec3()
    }

    /// Rigid transform taking home-tangent-frame coordinates (the terrain's own space, bent
    /// onto the sphere) to this local frame: `local = rot * home + offset`. Computed in f64,
    /// so it stays exact when home is far away.
    pub fn home_to_local(&self) -> (Quat, Vec3) {
        let inv = self.rot.inverse();
        let r = DVec3::new(0.0, RADIUS_F64, 0.0);
        let off = inv * r - r;
        (inv.as_quat(), off.as_vec3())
    }

    /// Distance along the surface from home (m)
    pub fn home_distance(&self, p: Vec3) -> f32 {
        let u = self.to_planet(p).normalize();
        (u.y.clamp(-1.0, 1.0).acos() * RADIUS_F64) as f32
    }

    /// Re-base onto the surface point below local point `p`: returns the change to apply to
    /// everything expressed in the old frame
    pub fn rebase(&mut self, p: Vec3) -> Rebase {
        let up = DVec3::new(p.x as f64, p.y as f64 + RADIUS_F64, p.z as f64).normalize();
        let q = DQuat::from_rotation_arc(DVec3::Y, up);
        self.rot = (self.rot * q).normalize();
        Rebase { inv: q.inverse() }
    }

    /// Switch to another frame: the change to apply to everything in this one
    pub fn change_to(&mut self, new: Frame) -> Rebase {
        let inv = (new.rot.inverse() * self.rot).normalize();
        self.rot = new.rot;
        Rebase { inv }
    }
}

/// A change of local frame: old local -> new local
#[derive(Clone, Copy, Debug)]
pub struct Rebase {
    inv: DQuat,
}

impl Rebase {
    /// Two changes in a row (`self` first)
    pub fn then(&self, next: &Rebase) -> Rebase {
        Rebase { inv: (next.inv * self.inv).normalize() }
    }

    pub fn pos(&self, p: Vec3) -> Vec3 {
        let r = DVec3::new(0.0, RADIUS_F64, 0.0);
        (self.inv * (p.as_dvec3() + r) - r).as_vec3()
    }
    pub fn dir(&self, d: Vec3) -> Vec3 {
        (self.inv * d.as_dvec3()).as_vec3()
    }
    pub fn pos_f64(&self, p: DVec3) -> DVec3 {
        let r = DVec3::new(0.0, RADIUS_F64, 0.0);
        self.inv * (p + r) - r
    }
    pub fn dir_f64(&self, d: DVec3) -> DVec3 {
        self.inv * d
    }
    pub fn rot(&self, q: Quat) -> Quat {
        (self.inv.as_quat() * q).normalize()
    }
    /// The rotation part (old local axes -> new local axes)
    pub fn quat(&self) -> Quat {
        self.inv.as_quat()
    }
}

// ---------------------------------------------------------------------------- home map

/// Home map coordinates (x, z) of a planet-frame unit direction (azimuthal equidistant)
pub fn map_of_dir(u: DVec3) -> (f64, f64) {
    let h = (u.x * u.x + u.z * u.z).sqrt();
    if h < 1e-12 {
        return (0.0, 0.0);
    }
    let ang = h.atan2(u.y);
    let s = ang * RADIUS_F64 / h;
    (u.x * s, u.z * s)
}

/// Planet-frame unit direction of home map coordinates
pub fn dir_of_map(x: f64, z: f64) -> DVec3 {
    let d = (x * x + z * z).sqrt();
    if d < 1e-9 {
        return DVec3::Y;
    }
    let phi = d / RADIUS_F64;
    let s = phi.sin() / d;
    DVec3::new(x * s, phi.cos(), z * s)
}

/// Bend a point given in home map coordinates (x, z along the surface, y height above the
/// sphere) into the home tangent frame (what the renderer's vertex shaders do too)
pub fn bend(p: Vec3) -> Vec3 {
    let (x, z) = (p.x as f64, p.z as f64);
    let d = (x * x + z * z).sqrt();
    if d < 1e-6 {
        return p;
    }
    let r = RADIUS_F64;
    let phi = d / r;
    let h = p.y as f64;
    let horiz = (r + h) * phi.sin() / d;
    let half = (phi * 0.5).sin();
    // (r + h) cos(phi) - r without cancellation
    let y = h * phi.cos() - 2.0 * r * half * half;
    Vec3::new((x * horiz) as f32, y as f32, (z * horiz) as f32)
}

// ---------------------------------------------------------------------------- planet relief

fn hash3(x: i32, y: i32, z: i32, seed: u32) -> f32 {
    let mut h = (x as u32).wrapping_mul(0x8DA6_B343) ^ (y as u32).wrapping_mul(0xD816_3841) ^ (z as u32).wrapping_mul(0xCB1A_B31F) ^ seed.wrapping_mul(0x9E37_79B9);
    h ^= h >> 13;
    h = h.wrapping_mul(0x5BD1_E995);
    h ^= h >> 15;
    (h & 0xFFFF) as f32 / 65535.0
}

fn value3(p: DVec3, seed: u32) -> f32 {
    let f = p.floor();
    let t = p - f;
    let s = |v: f64| (v * v * (3.0 - 2.0 * v)) as f32;
    let (tx, ty, tz) = (s(t.x), s(t.y), s(t.z));
    let (ix, iy, iz) = (f.x as i32, f.y as i32, f.z as i32);
    let c = |dx, dy, dz| hash3(ix + dx, iy + dy, iz + dz, seed);
    let x00 = c(0, 0, 0) + (c(1, 0, 0) - c(0, 0, 0)) * tx;
    let x10 = c(0, 1, 0) + (c(1, 1, 0) - c(0, 1, 0)) * tx;
    let x01 = c(0, 0, 1) + (c(1, 0, 1) - c(0, 0, 1)) * tx;
    let x11 = c(0, 1, 1) + (c(1, 1, 1) - c(0, 1, 1)) * tx;
    let y0 = x00 + (x10 - x00) * ty;
    let y1 = x01 + (x11 - x01) * ty;
    (y0 + (y1 - y0) * tz) * 2.0 - 1.0
}

fn fbm3(p: DVec3, octaves: u32, seed: u32) -> f32 {
    let (mut sum, mut amp, mut freq, mut norm) = (0.0, 0.5, 1.0, 0.0);
    for o in 0..octaves {
        sum += amp * value3(p * freq, seed.wrapping_add(o * 977));
        norm += amp;
        amp *= 0.5;
        freq *= 2.07;
    }
    sum / norm
}

fn smooth(e0: f32, e1: f32, x: f32) -> f32 {
    let t = ((x - e0) / (e1 - e0)).clamp(0.0, 1.0);
    t * t * (3.0 - 2.0 * t)
}

/// Which world's relief: every planet has the same size and gravity (so the flight physics is
/// the same everywhere), but its own continents, seas and mountains. The home planet also
/// carries the detailed valley around the airfield.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Relief {
    /// Noise seed (0 = the home planet's continents)
    pub seed: u32,
    /// The detailed home valley sits at the frame's north pole
    pub home: bool,
    /// Continent offset: higher = more land (home 0.07)
    pub land: f32,
    /// Scale of the mountain ranges (home 1)
    pub mountains: f32,
    /// Liquid seas fill the basins (else dry basins / frozen plains at the same height)
    pub seas: bool,
    /// Small-scale surface (other worlds; the home valley has its own terrain): amplitude of
    /// the rolling hills (~3 km across, m), of the rough ground (~250 m, m), of the dune
    /// ridges in the dry lowlands (m), and the step height of mesa terraces (m, 0 = none)
    pub hills: f32,
    pub rough: f32,
    pub dunes: f32,
    pub terrace: f32,
}

impl Default for Relief {
    fn default() -> Self {
        Relief::HOME
    }
}

impl Relief {
    pub const HOME: Relief = Relief { seed: 0, home: true, land: 0.07, mountains: 1.0, seas: true, hills: 0.0, rough: 0.0, dunes: 0.0, terrace: 0.0 };

    fn offset(&self, k: f64) -> DVec3 {
        if self.seed == 0 {
            return DVec3::ZERO;
        }
        let h = |n: u32| hash3(self.seed as i32, n as i32, k as i32, 77) as f64 * 40.0;
        DVec3::new(h(1), h(2), h(3))
    }
}

/// The planet's own relief away from home (m above the sphere; below `SEA_LEVEL` = ocean):
/// smooth continents with mountain belts, at wavelengths of tens of km and more, so the
/// renderer's planet mesh can follow it. Home always sits on land.
pub fn planet_elevation(u: DVec3) -> f32 {
    relief_elevation(u, &Relief::HOME)
}

/// A world's relief (see `planet_elevation`)
pub fn relief_elevation(u: DVec3, r: &Relief) -> f32 {
    // continent scale: ~8 blobs around the planet
    let c = fbm3(u * 2.2 + DVec3::new(3.1, 7.7, 1.3) + r.offset(1.0), 5, 11 + r.seed);
    let ridge = 1.0 - fbm3(u * 9.0 + DVec3::new(5.0, 1.0, 9.0) + r.offset(2.0), 4, 23 + r.seed).abs();
    let mut e = (c + r.land) * 2600.0;
    // mountain ranges along ridge lines, inland
    let land = smooth(0.0, 500.0, e);
    let ranges = smooth(0.0, 0.3, fbm3(u * 3.3 + DVec3::new(1.7, 4.2, 8.8) + r.offset(3.0), 3, 31 + r.seed));
    e += land * ranges * ridge.powi(6) * 3400.0 * r.mountains;
    if !r.home {
        return e;
    }
    // home continent: rolling land around the valley, ~250-500 m
    let home = smooth(0.985, 0.9995, u.y as f32);
    let home_e = 320.0 + fbm3(u * 40.0, 3, 5) * 180.0;
    e + (home_e - e) * home
}

/// Ocean, and the home lake, as one water model: water level at a direction (m), or `None`
#[derive(Clone, Copy, Debug)]
pub struct Elevation {
    /// Ground height above the sphere (m)
    pub ground: f32,
    /// Water surface above the sphere (m), if the ground is below it
    pub water: Option<f32>,
}

/// Ground and water elevation at a planet-frame direction, blending the detailed home
/// terrain into the planet relief
pub fn elevation(t: &Terrain, u: DVec3) -> Elevation {
    relief_at(t, &Relief::HOME, u)
}

/// The small-scale surface of another world (m, added to `relief_elevation`): rolling hills,
/// rough ground, dune fields in the dry lowlands and mesa terraces, at wavelengths of tens of
/// metres to a few km. Too fine for the planet mesh; the surface renderer and the physics
/// both use it (through `relief_at`).
pub fn relief_detail(u: DVec3, r: &Relief, base: f32) -> f32 {
    if r.home {
        return 0.0;
    }
    let p = u * RADIUS_F64;
    let off = r.offset(4.0) * 50.0;
    let mut e = base;
    // under the sea the floor only gets the gentle part
    let land = smooth(-60.0, 40.0, base);
    if r.hills > 0.0 {
        let h = fbm3((p + off) / 3200.0, 4, 41 + r.seed);
        e += h * r.hills * (0.35 + 0.65 * land);
    }
    if r.rough > 0.0 {
        e += fbm3((p + off) / 260.0, 3, 53 + r.seed) * r.rough * land;
    }
    if r.dunes > 0.0 {
        // dune fields in patches of lowland, ridges across a wind direction, warped
        let field = smooth(0.0, 0.35, fbm3((p + off) / 7000.0, 2, 59 + r.seed)) * (1.0 - smooth(300.0, 900.0, base)) * land;
        if field > 0.0 {
            let warp = fbm3((p + off) / 1100.0, 2, 61 + r.seed) as f64;
            let s = (p.x * 0.8 + p.z * 0.6 - p.y * 0.2) / 95.0 + warp * 5.0;
            let ridge = 1.0 - (s.sin().abs() as f32);
            e += ridge * ridge * r.dunes * field;
        }
    }
    if r.terrace > 0.0 && e > 0.0 {
        // stepped mesas where the region asks for them
        let mask = smooth(-0.05, 0.25, fbm3((p + off) / 9000.0, 2, 67 + r.seed));
        if mask > 0.0 {
            let t = e / r.terrace;
            let stepped = (t.floor() + smooth(0.6, 1.0, t.fract())) * r.terrace;
            e += (stepped - e) * mask;
        }
    }
    e - base
}

/// Ground and water elevation of a world (`elevation` for any relief)
pub fn relief_at(t: &Terrain, r: &Relief, u: DVec3) -> Elevation {
    let mut e = relief_at_coarse(t, r, u);
    if !r.home {
        e.ground += relief_detail(u, r, e.ground);
        e.water = (r.seas && e.ground < SEA_LEVEL).then_some(SEA_LEVEL);
    }
    e
}

/// `relief_at` without the small-scale surface (for the whole-planet mesh)
pub fn relief_at_coarse(t: &Terrain, r: &Relief, u: DVec3) -> Elevation {
    if !r.home {
        let ground = relief_elevation(u, r);
        let water = (r.seas && ground < SEA_LEVEL).then_some(SEA_LEVEL);
        return Elevation { ground, water };
    }
    let (mx, mz) = map_of_dir(u);
    let d = (mx * mx + mz * mz).sqrt() as f32;
    let (x, z) = (mx as f32, mz as f32);
    let half = crate::terrain::HALF - t.cell;
    let home_w = if t.flat { 1.0 } else { 1.0 - smooth(HOME_INNER, HOME_OUTER, d) };
    let ground;
    let mut water = None;
    if home_w > 0.0 {
        let local = if x.abs() < half && z.abs() < half { t.height(x, z) } else { t.natural(x, z) };
        if local < t.water_level && home_w >= 1.0 {
            water = Some(t.water_level);
        }
        ground = if home_w < 1.0 {
            let far = planet_elevation(u);
            far + (local - far) * home_w
        } else {
            local
        };
    } else {
        ground = planet_elevation(u);
    }
    if ground < SEA_LEVEL && water.is_none() {
        water = Some(SEA_LEVEL);
    }
    Elevation { ground, water }
}

/// The ground as seen from the local frame: the terrain heightfield bent onto the planet,
/// plus the ocean. Same API shape as `Terrain` (height / normal / surface at local X, Z), so
/// the gear, crash checks and instruments use it unchanged. Heights are local Y values of
/// the surface on the radial line through (x, 0, z).
#[derive(Clone, Copy)]
pub struct Ground<'a> {
    pub terrain: &'a Terrain,
    pub frame: Frame,
    pub relief: Relief,
}

impl<'a> Ground<'a> {
    pub fn new(terrain: &'a Terrain, frame: Frame) -> Ground<'a> {
        Ground { terrain, frame, relief: Relief::HOME }
    }

    pub fn with_relief(terrain: &'a Terrain, frame: Frame, relief: Relief) -> Ground<'a> {
        Ground { terrain, frame, relief }
    }

    /// Map distance from home at which the detailed valley no longer matters (infinite away
    /// from the home planet)
    fn home_inner(&self) -> f32 {
        if self.relief.home { HOME_INNER } else { -1.0 }
    }

    pub fn airfield(&self) -> &Airfield {
        &self.terrain.airfield
    }

    fn dir(&self, x: f32, z: f32) -> DVec3 {
        let r = RADIUS_F64;
        self.frame.rot * DVec3::new(x as f64, r, z as f64).normalize()
    }

    /// Local Y of a point at height `e` above the sphere on the radial through (x, ., z)
    fn y_at(x: f32, z: f32, e: f32) -> f32 {
        let (x, z) = (x as f64, z as f64);
        let r = RADIUS_F64;
        let h2 = x * x + z * z;
        let s = (h2 + r * r).sqrt();
        (e as f64 * r / s - r * h2 / (s * (s + r))) as f32
    }

    pub fn elevation(&self, x: f32, z: f32) -> Elevation {
        relief_at(self.terrain, &self.relief, self.dir(x, z))
    }

    /// Ground height (local Y) under local (x, z)
    pub fn height(&self, x: f32, z: f32) -> f32 {
        Self::y_at(x, z, self.elevation(x, z).ground)
    }

    /// Ground or water surface height (local Y): what an aircraft would hit
    pub fn surface_height(&self, x: f32, z: f32) -> f32 {
        let e = self.elevation(x, z);
        Self::y_at(x, z, e.water.map_or(e.ground, |w| w.max(e.ground)))
    }

    /// Surface height (local Y) and whether it is water
    pub fn contact(&self, x: f32, z: f32) -> (f32, bool) {
        let e = self.elevation(x, z);
        match e.water {
            Some(w) if w > e.ground => (Self::y_at(x, z, w), true),
            _ => (Self::y_at(x, z, e.ground), false),
        }
    }

    /// Water surface height (local Y) if there is water here
    pub fn water_height(&self, x: f32, z: f32) -> Option<f32> {
        self.elevation(x, z).water.map(|w| Self::y_at(x, z, w))
    }

    /// Ground normal (local frame)
    pub fn normal(&self, x: f32, z: f32) -> Vec3 {
        let u = self.dir(x, z);
        let (mx, mz) = map_of_dir(u);
        let d = (mx * mx + mz * mz).sqrt() as f32;
        if d >= self.home_inner() && !self.relief.home {
            // other worlds: the gradient of the (small-scale) relief; flat on water
            let e = self.elevation(x, z);
            if e.water.is_some_and(|w| w > e.ground) {
                return up_at(Vec3::new(x, 0.0, z));
            }
            let s = 2.0;
            let dx = self.height(x + s, z) - self.height(x - s, z);
            let dz = self.height(x, z + s) - self.height(x, z - s);
            return Vec3::new(-dx / (2.0 * s), 1.0, -dz / (2.0 * s)).normalize();
        }
        let n_map = if d < self.home_inner() { self.terrain.normal(mx as f32, mz as f32) } else { Vec3::Y };
        let tangent = DQuat::from_rotation_arc(DVec3::Y, u);
        self.frame.dir_to_local((tangent * n_map.as_dvec3()).as_vec3()).normalize()
    }

    /// Surface type under local (x, z)
    pub fn surface(&self, x: f32, z: f32) -> Surface {
        let u = self.dir(x, z);
        let (mx, mz) = map_of_dir(u);
        let d = (mx * mx + mz * mz).sqrt() as f32;
        if d < self.home_inner() {
            return self.terrain.surface(mx as f32, mz as f32);
        }
        let e = relief_at(self.terrain, &self.relief, u);
        if e.water.is_some_and(|w| w > e.ground) {
            Surface::Water
        } else if e.ground > 1500.0 || (!self.relief.home && self.normal(x, z).dot(up_at(Vec3::new(x, 0.0, z))) < 0.85) {
            Surface::Rock
        } else {
            Surface::Grass
        }
    }

    /// Home map (x, z) of a local point (the terrain's coordinates)
    pub fn to_map(&self, p: Vec3) -> (f32, f32) {
        let (x, z) = map_of_dir(self.dir(p.x, p.z));
        (x as f32, z as f32)
    }

    /// Local position of a home map point at height `h` above the sphere
    pub fn from_map(&self, x: f32, z: f32, h: f32) -> Vec3 {
        let u = dir_of_map(x as f64, z as f64);
        self.frame.to_local(u * (RADIUS_F64 + h as f64))
    }

    /// March a ray against the ground; returns the hit distance
    pub fn raycast(&self, origin: Vec3, dir: Vec3, max_dist: f32) -> Option<f32> {
        let step = 12.0f32.max(max_dist / 400.0);
        let mut t = 0.0;
        let mut prev = origin.y - self.surface_height(origin.x, origin.z);
        if prev <= 0.0 {
            return Some(0.0);
        }
        while t < max_dist {
            let nt = (t + step).min(max_dist);
            let p = origin + dir * nt;
            let d = p.y - self.surface_height(p.x, p.z);
            if d <= 0.0 {
                let f = prev / (prev - d);
                return Some(t + (nt - t) * f);
            }
            prev = d;
            t = nt;
        }
        None
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn map_round_trip_and_bend() {
        for (x, z) in [(0.0, 0.0), (1200.0, -300.0), (20_000.0, 15_000.0), (-400_000.0, 90_000.0)] {
            let u = dir_of_map(x, z);
            let (a, b) = map_of_dir(u);
            assert!((a - x).abs() < 1e-3 && (b - z).abs() < 1e-3, "{x},{z} -> {a},{b}");
        }
        // 20 km out the surface has dropped d^2 / 2R = 333 m
        let p = bend(Vec3::new(20_000.0, 0.0, 0.0));
        assert!((p.y + 333.3).abs() < 1.0, "{p}");
        assert!((p.x - 19_996.3).abs() < 0.5, "{p}");
    }

    #[test]
    fn ground_matches_terrain_at_home() {
        let t = Terrain::generate(7);
        let g = Ground::new(&t, Frame::default());
        let e = t.airfield.elevation;
        assert!((g.height(0.0, 0.0) - e).abs() < 0.01);
        // 1 km down the runway: same elevation, minus the curvature drop (0.83 m)
        let h = g.height(1000.0, 0.0);
        assert!((h - (e - 0.833)).abs() < 0.05, "{h}");
        assert!((g.normal(0.0, 0.0) - Vec3::Y).length() < 1e-4);
    }

    #[test]
    fn rebase_preserves_ground_and_gravity() {
        let t = Terrain::generate(7);
        let mut f = Frame::default();
        let p = Vec3::new(3000.0, 500.0, -2000.0);
        let g0 = Ground::new(&t, f);
        let h0 = altitude(p) - (altitude(Vec3::new(p.x, g0.height(p.x, p.z), p.z)));
        let grav0 = gravity(p);
        let rb = f.rebase(p);
        let q = rb.pos(p);
        assert!(q.x.abs() < 0.01 && q.z.abs() < 0.01, "{q}");
        assert!((q.y - altitude(p)).abs() < 0.01);
        let g1 = Ground::new(&t, f);
        let h1 = q.y - g1.height(q.x, q.z);
        // (the radial through the point and through its ground column differ slightly)
        assert!((h0 - h1).abs() < 0.3, "{h0} {h1}");
        assert!((rb.dir(grav0) - gravity(q)).length() < 1e-4);
    }

    #[test]
    fn orbit_elements() {
        let alt = 100_000.0;
        let v = orbit_speed(alt);
        let o = orbit(Vec3::new(0.0, alt, 0.0), Vec3::new(v, 0.0, 0.0));
        assert!(o.bound && (o.apoapsis - alt).abs() < 50.0 && (o.periapsis - alt).abs() < 50.0, "{o:?}");
    }
}
