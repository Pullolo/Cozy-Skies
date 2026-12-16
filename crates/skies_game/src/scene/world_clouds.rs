//! Cumulus over the other worlds: the same soft puff clouds as over the home valley, scattered
//! on a lattice fixed to the planet (cube-sphere face cells of 2.6 km, each with its own seed)
//! around the camera, where the world's cloud cover (`planet::cloud_density`, the noise the
//! planet shader's cloud layer uses from above) says there are clouds. Colours, cover and
//! the height of the cloud base come from the world's `PlanetLook`.
//!
//! The clouds are built flat in the tangent frame of an anchor point near the camera and bent
//! onto the sphere like the home scenery; the set is rebuilt around a new anchor (the same
//! clouds, since they belong to planet cells) when the camera has moved far enough.
use super::clouds::Clouds;
use super::planet::{cloud_density, PlanetLook};
use super::surface::{face_dir, face_of, units};
use super::Stats;
use crate::render::gpu::{Environment, Gpu, View};
use macroquad::math::{Mat4, Quat, Vec3};
use skies_core::glam::{DQuat, DVec3};
use skies_core::planet::{self, Frame, Relief, RADIUS_F64};
use skies_core::rng::Rng;
use skies_core::terrain::Terrain;
use std::collections::HashSet;

/// Lattice cell (m) and how far out clouds are built (m)
const CELL: f64 = 2600.0;
const RANGE: f64 = 30_000.0;
/// Rebuild when the camera is this far from the anchor (m)
const REBUILD: f64 = 9_000.0;
/// No cumulus above this camera altitude (the planet's cloud layer takes over)
pub const MAX_ALT: f32 = 24_000.0;

pub struct WorldClouds {
    key: Option<(Relief, u32)>,
    anchor: Frame,
    clouds: Option<Clouds>,
}

impl Default for WorldClouds {
    fn default() -> Self {
        Self::new()
    }
}

impl WorldClouds {
    pub fn new() -> WorldClouds {
        WorldClouds { key: None, anchor: Frame::default(), clouds: None }
    }

    /// Keep clouds around the eye (planet frame) on world `relief` (`seed`: the world's cloud
    /// seed); none at home (the valley has its own)
    pub fn update(&mut self, t: &Terrain, relief: &Relief, look: &PlanetLook, seed: f32, eye: DVec3, sun_planet: Vec3) {
        if relief.home || (eye.length() - RADIUS_F64) as f32 > MAX_ALT + 2000.0 {
            self.clouds = None;
            self.key = None;
            return;
        }
        let key = (*relief, seed.to_bits());
        let anchor_dir = self.anchor.rot * DVec3::Y;
        let far = (eye.normalize() - anchor_dir).length() * RADIUS_F64 > REBUILD;
        if self.key != Some(key) || self.clouds.is_none() || far {
            self.key = Some(key);
            self.anchor = Frame { rot: DQuat::from_rotation_arc(DVec3::Y, eye.normalize()) };
            self.clouds = Some(build(t, relief, look, seed, &self.anchor, sun_planet));
        }
    }

    /// Draw in the blended pass (`view` in the local frame of `frame`)
    pub fn draw(&self, gpu: &mut Gpu, view: &View, env: &Environment, frame: &Frame) {
        let Some(c) = &self.clouds else { return };
        // anchor-tangent coordinates -> local: local = q * a + q * r - r, with q = F^-1 * A
        let q = frame.rot.inverse() * self.anchor.rot;
        let r = DVec3::new(0.0, RADIUS_F64, 0.0);
        let off = q * r - r;
        let m = Mat4::from_rotation_translation(Quat::from_xyzw(q.x as f32, q.y as f32, q.z as f32, q.w as f32), off.as_vec3());
        let cv = view.transformed(m, planet::RADIUS);
        let env = Environment { sun_dir: (m.inverse().transform_vector3(env.sun_dir)).normalize(), ..*env };
        let mut st = Stats::default();
        gpu.bend = planet::RADIUS;
        c.draw(gpu, &cv, &env, &mut st);
        gpu.bend = 0.0;
    }

    #[cfg(test)]
    pub fn count(&self) -> usize {
        self.clouds.as_ref().map_or(0, |c| c.len())
    }
}

fn build(t: &Terrain, relief: &Relief, look: &PlanetLook, seed: f32, anchor: &Frame, sun_planet: Vec3) -> Clouds {
    let mut clouds = Clouds::empty(look.cloud_lit, look.cloud_shadow);
    let sun = anchor.dir_to_local(sun_planet);
    let su = units(CELL);
    let mut seen = HashSet::new();
    // walk the tangent plane finer than the cells, so every cell in range is found once
    let step = CELL * 0.5;
    let n = (RANGE / step) as i64;
    for j in -n..=n {
        for i in -n..=n {
            let (x, z) = (i as f64 * step, j as f64 * step);
            if x * x + z * z > RANGE * RANGE {
                continue;
            }
            let p = anchor.to_planet(Vec3::new(x as f32, 0.0, z as f32));
            let (face, a, b) = face_of(p.normalize());
            let cell = (face, (a / su).floor() as i64, (b / su).floor() as i64);
            if !seen.insert(cell) {
                continue;
            }
            let h = skies_core::rng::hash2(cell.1 as i32 ^ (cell.0 as i32 * 7919), cell.2 as i32, 0xC10D ^ seed.to_bits());
            let mut rng = Rng::new((h * 4_294_967_000.0) as u64 ^ ((cell.0 as u64) << 40));
            let u = face_dir(face, (cell.1 as f64 + rng.range(0.15, 0.85) as f64) * su, (cell.2 as f64 + rng.range(0.15, 0.85) as f64) * su);
            let dens = cloud_density(u, seed, look.cloud_cover);
            if !rng.chance(dens * 0.9) {
                continue;
            }
            let big = rng.chance(0.25 + 0.4 * dens);
            let rad = if big { rng.range(450.0, 800.0) } else { rng.range(220.0, 450.0) };
            let height = rad * rng.range(0.6, 1.05) * (0.7 + 0.5 * dens);
            // the base sits above the ground (or sea) under the cloud
            let mut ground: f32 = 0.0;
            let tangent = u.cross(DVec3::Y).normalize_or(DVec3::X);
            let bitangent = u.cross(tangent);
            for k in 0..5 {
                let d = if k == 0 {
                    u
                } else {
                    let ang = k as f64 * std::f64::consts::FRAC_PI_2;
                    (u * RADIUS_F64 + (tangent * ang.cos() + bitangent * ang.sin()) * rad as f64).normalize()
                };
                let e = planet::relief_at(t, relief, d);
                ground = ground.max(e.water.map_or(e.ground, |w| w.max(e.ground)));
            }
            let base = look.cloud_base * rng.range(0.9, 1.15) + ground.max(0.0) * 0.5;
            let base = base.max(ground + 350.0);
            let l = anchor.to_local(u * RADIUS_F64);
            // flat anchor-tangent coordinates (the shader bends them back onto the sphere)
            clouds.add(&mut rng, Vec3::new(l.x, base, l.z), rad, height, sun);
        }
    }
    clouds
}

#[cfg(test)]
mod tests {
    use super::*;
    use skies_core::universe::{Place, Target, Universe};

    #[test]
    fn clouds_gather_where_the_cover_says() {
        let u = Universe::generate(7);
        let t = Terrain::generate(7);
        for p in 0..2 {
            let loc = u.arrival_loc(&Target { galaxy: 0, system: 2, place: Place::Planet(p) });
            let w = u.planet(loc);
            let look = PlanetLook::of(w.kind);
            let mut total = 0;
            let mut cover = 0.0;
            let samples = 12;
            for k in 0..samples {
                let d = DVec3::new((k as f64 * 1.7).sin(), 0.4 + (k as f64 * 0.9).cos() * 0.5, (k as f64 * 2.3).cos()).normalize();
                for s in 0..50 {
                    cover += cloud_density((d + DVec3::new(s as f64 * 0.01, 0.0, 0.0)).normalize(), 3.5, look.cloud_cover) / (50 * samples) as f32;
                }
                let mut c = WorldClouds::new();
                let start = std::time::Instant::now();
                c.update(&t, &w.relief, &look, 3.5, d * (RADIUS_F64 + 1000.0), Vec3::Y);
                total += c.count();
                if k == 0 {
                    println!("build {:.1} ms", start.elapsed().as_secs_f64() * 1000.0);
                }
            }
            println!("{:?}: {} clouds over {samples} places, mean cover {cover:.2}", w.kind, total);
            assert!(total > 0, "no clouds at all on {:?}", w.kind);
        }
    }
}
