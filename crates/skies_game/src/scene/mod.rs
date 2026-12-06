//! The static world: painted low-poly terrain in distance-LOD tiles with a far landscape ring,
//! the lake, the airfield (paint, lights, buildings), forests, villages and roads, sky dome,
//! cumulus clouds, and the lighting / fog / colour-grade environment.
//!
//! Frame use (main.rs): `update` once per frame (builds fine terrain / tree tiles around the
//! camera, animates), `draw_shadow_casters` in the shadow pass, `draw_opaque` first in the
//! scene pass, then the aircraft, then `draw_alpha` (clouds) before `gpu.end_scene()`.
mod land;
mod terrain;

use crate::render::gpu::{DrawParams, Environment, Gpu, GpuMesh, View};
use crate::render::mesh::{mix, rgb, MeshBuilder};
use crate::render::post::Grade;
use land::Land;
use macroquad::math::{Mat4, Vec3};
use skies_core::terrain::Terrain;
use std::cell::Cell;
use terrain::TerrainLayer;

/// Draw-call / triangle counters of the scene's own draws (`SKIES_SCENE_STATS=1` prints them)
#[derive(Clone, Copy, Debug, Default)]
pub struct Stats {
    pub calls: u32,
    pub chunks: u32,
    pub tris: u32,
}

impl Stats {
    pub fn add(&mut self, index_count: i32) {
        self.chunks += 1;
        self.tris += index_count as u32 / 3;
    }

    /// `gpu.draw` with the same per-chunk culling counted
    pub fn draw_mesh(&mut self, gpu: &mut Gpu, mesh: &GpuMesh, view: &View, env: &Environment, p: &DrawParams) {
        self.draw_mesh_at(gpu, mesh, view, env, Mat4::IDENTITY, p, false);
    }

    #[allow(clippy::too_many_arguments)]
    pub fn draw_mesh_at(&mut self, gpu: &mut Gpu, mesh: &GpuMesh, view: &View, env: &Environment, model: Mat4, p: &DrawParams, alpha: bool) {
        let t = model.w_axis.truncate();
        let mut any = false;
        for c in &mesh.chunks {
            let (min, max) = (c.min + t, c.max + t);
            if p.cull_dist > 0.0 && view.eye.clamp(min, max).distance(view.eye) > p.cull_dist {
                continue;
            }
            if view.aabb_visible(min, max) {
                self.add(c.count);
                any = true;
            }
        }
        if any {
            self.calls += 1;
            gpu.draw(mesh, view, env, model, p, alpha);
        }
    }
}

pub struct Scene {
    pub env: Environment,
    pub sky_top: [f32; 3],
    pub sky_horizon: [f32; 3],
    pub water_shallow: [f32; 3],
    pub grade: Grade,
    land: Land,
    terrain: TerrainLayer,
    sky: GpuMesh,
    runway: GpuMesh,
    time: f32,
    eye: Vec3,
    stats: Cell<Stats>,
    print_stats: bool,
    frame: u32,
}

fn sky_dome() -> MeshBuilder {
    let mut m = MeshBuilder::new();
    let rings = 16;
    let segs = 32;
    let r = 1000.0;
    let pt = |p: f32, t: f32| Vec3::new(p.cos() * t.cos(), p.sin(), p.cos() * t.sin()) * r;
    let c = [255u8; 4];
    for i in 0..rings {
        let p0 = -0.6 + i as f32 / rings as f32 * (std::f32::consts::FRAC_PI_2 + 0.6);
        let p1 = -0.6 + (i + 1) as f32 / rings as f32 * (std::f32::consts::FRAC_PI_2 + 0.6);
        for j in 0..segs {
            let t0 = j as f32 / segs as f32 * std::f32::consts::TAU;
            let t1 = (j + 1) as f32 / segs as f32 * std::f32::consts::TAU;
            let v = [pt(p0, t0), pt(p0, t1), pt(p1, t1), pt(p1, t0)];
            m.tri_smooth([(v[0], Vec3::Y, c), (v[1], Vec3::Y, c), (v[2], Vec3::Y, c)]);
            m.tri_smooth([(v[0], Vec3::Y, c), (v[2], Vec3::Y, c), (v[3], Vec3::Y, c)]);
        }
    }
    let cap = Vec3::new(0.0, -r, 0.0);
    for j in 0..segs {
        let t0 = j as f32 / segs as f32 * std::f32::consts::TAU;
        let t1 = (j + 1) as f32 / segs as f32 * std::f32::consts::TAU;
        m.tri_smooth([(pt(-0.6, t0), Vec3::Y, c), (cap, Vec3::Y, c), (pt(-0.6, t1), Vec3::Y, c)]);
    }
    m
}

fn runway_mesh(t: &Terrain) -> MeshBuilder {
    let mut m = MeshBuilder::new();
    let af = &t.airfield;
    let rw = &af.runway;
    let (d, r) = (rw.dir(), rw.right());
    let c = rw.center;
    let w = r * rw.width * 0.5;
    let (a, b) = (c + d * rw.length * 0.5, c - d * rw.length * 0.5);
    m.quad(b - w, b + w, a + w, a - w, rgb([0.30, 0.31, 0.33]));
    m
}

impl Scene {
    pub fn build(t: &Terrain, gpu: &mut Gpu) -> Scene {
        let t0 = std::time::Instant::now();
        let land = Land::plan(t);
        let t1 = std::time::Instant::now();
        let terrain = TerrainLayer::build(t, &land, gpu);
        let t2 = std::time::Instant::now();
        let print_stats = std::env::var("SKIES_SCENE_STATS").is_ok();
        if print_stats {
            println!("scene: land plan {:.0} ms, terrain {:.0} ms, {} villages, {} houses, {} roads", (t1 - t0).as_secs_f32() * 1000.0, (t2 - t1).as_secs_f32() * 1000.0, land.villages.len(), land.houses.len(), land.roads.len());
        }
        let sun = Vec3::new(-0.42, 0.62, 0.52).normalize();
        Scene {
            env: Environment { sun_dir: sun, sun_color: [1.05, 0.97, 0.86], ambient: [0.42, 0.47, 0.56], fog_color: [0.74, 0.82, 0.92], fog_density: 0.000052, time: 0.0, night: 0.0, aurora: 0.0 },
            sky_top: [0.27, 0.50, 0.88],
            sky_horizon: [0.76, 0.85, 0.95],
            water_shallow: [0.36, 0.66, 0.66],
            grade: Grade { lift: [0.96, 0.97, 1.04], gain: [1.04, 1.01, 0.95], saturation: 1.06, warmth: 0.45, ..Grade::default() },
            runway: gpu.upload(&runway_mesh(t)),
            land,
            terrain,
            sky: gpu.upload(&sky_dome()),
            time: 0.0,
            eye: Vec3::new(f32::MAX, 0.0, 0.0),
            stats: Cell::new(Stats::default()),
            print_stats,
            frame: 0,
        }
    }

    /// Per frame, before drawing: builds the fine terrain / tree tiles around `eye`
    pub fn update(&mut self, gpu: &mut Gpu, t: &Terrain, dt: f32, eye: Vec3) {
        self.time += dt;
        let jumped = self.eye.distance(eye) > 1500.0;
        self.eye = eye;
        self.terrain.update(gpu, t, eye, jumped);
        self.frame += 1;
        if self.print_stats && self.frame % 20 == 1 {
            let s = self.stats.get();
            println!("scene stats: {} draw calls, {} chunks, {} tris", s.calls, s.chunks, s.tris);
        }
    }

    fn frame_env(&self) -> Environment {
        Environment { time: self.time, ..self.env }
    }

    pub fn draw_shadow_casters(&self, _gpu: &mut Gpu, _light: &View) {}

    pub fn draw_opaque(&self, gpu: &mut Gpu, view: &View) {
        let env = self.frame_env();
        let mut st = Stats::default();
        gpu.draw_sky(&self.sky, view, &env, self.sky_top, self.sky_horizon);
        self.terrain.draw(gpu, view, &env, &mut st);
        if let Some(w) = &self.terrain.water {
            gpu.draw_water(w, view, &env, mix(self.sky_horizon, self.sky_top, 0.4), self.water_shallow);
        }
        let ground = DrawParams { cast_shadow: false, ..Default::default() };
        gpu.set_polygon_offset(Some((-1.0, -4.0)));
        st.draw_mesh(gpu, &self.runway, view, &env, &ground);
        gpu.set_polygon_offset(None);
        let _ = &self.land;
        self.stats.set(st);
    }

    /// Translucent scenery (clouds); after the opaque world and the aircraft
    pub fn draw_alpha(&self, _gpu: &mut Gpu, _view: &View) {}
}
