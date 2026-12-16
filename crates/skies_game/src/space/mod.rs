//! Space around the simulated planet: which world the ship is on (`Loc`), its look, the
//! other bodies of its star system drawn as a backdrop (planets, gas giants, moons, rings, a
//! black hole), other stars and galaxies in the sky, and the points of interest that orbit
//! the current planet (asteroid fields with gates, derelict stations, beacons).
//!
//! Distances: far bodies are drawn at a compressed distance (`squeeze`) and scaled by the
//! same factor, so they keep their apparent size and direction while fitting one depth range
//! (backdrop pass: its own projection, drawn after the sky and before the planet).
pub mod activity;
pub mod meshes;

use crate::render::gpu::{DrawParams, Environment, Gpu, GpuMesh, SpaceLook, View};
use crate::render::mesh::{rgba, MeshBuilder};
use crate::scene::planet::{PlanetLook, PlanetMesh};
use macroquad::math::{Mat4, Quat, Vec3};
use skies_core::glam::{DMat3, DQuat, DVec3};
use skies_core::planet::{Frame, RADIUS_F64};
use skies_core::rng::Rng;
use skies_core::terrain::Terrain;
use skies_core::universe::{Loc, PoiKind, Rock, Universe, SYSTEM_UNIT};

/// Distance beyond which far things are drawn compressed (m)
const SQUEEZE_FROM: f32 = 5.0e5;

/// Drawn distance for a true distance `d` (m)
fn squeeze(d: f32) -> f32 {
    if d < SQUEEZE_FROM { d } else { SQUEEZE_FROM * (d / SQUEEZE_FROM).powf(0.4) }
}

/// Backdrop projection range
pub const BACK_NEAR: f32 = 2.0e3;
pub const BACK_FAR: f32 = 4.0e8;
/// Sky objects (stars of other systems, galaxies) sit this far out
const SKY_DIST: f32 = 2.0e8;

struct BodyRings {
    mesh: GpuMesh,
    /// Ring plane normal (planet frame)
    normal: DVec3,
}

struct BlackParts {
    disk: GpuMesh,
    disk_r: f64,
    normal: DVec3,
}

/// Something of this system drawn in the backdrop
struct Body {
    /// Centre relative to the current planet's centre (planet frame, m)
    pos: DVec3,
    radius: f64,
    mesh: GpuMesh,
    rings: Option<BodyRings>,
    black: Option<BlackParts>,
}

struct SkyGlow {
    dir: Vec3,
    /// Angular radius (rad)
    size: f32,
    color: [f32; 3],
    bright: f32,
}

struct SkyGalaxy {
    dir: DVec3,
    normal: DVec3,
    size: f32,
    mesh: GpuMesh,
}

/// Meshes of one point of interest
pub struct PoiView {
    pub index: usize,
    pub kind: PoiKind,
    /// Asteroid field: rocks (field axes) for collisions
    pub rocks: Vec<Rock>,
    a: Option<GpuMesh>,
    b: Option<GpuMesh>,
    c: Option<GpuMesh>,
}

pub struct Space {
    pub uni: Universe,
    pub loc: Loc,
    /// Universe clock (s): drives the orbits of the points of interest
    pub clock: f64,
    pub look: PlanetLook,
    pub planet: PlanetMesh,
    rings: Option<BodyRings>,
    bodies: Vec<Body>,
    glows: Vec<SkyGlow>,
    galaxies: Vec<SkyGalaxy>,
    pub pois: Vec<PoiView>,
    glow: GpuMesh,
    halo: GpuMesh,
    gate: GpuMesh,
}

/// Rotation taking +Y to `n`
fn up_to(n: DVec3) -> Quat {
    Quat::from_rotation_arc(Vec3::Y, n.as_vec3().normalize())
}

impl Space {
    pub fn new(t: &Terrain, gpu: &mut Gpu) -> Space {
        let uni = Universe::generate(std::env::var("SKIES_UNIVERSE").ok().and_then(|v| v.parse().ok()).unwrap_or(7));
        let loc = Loc::default();
        let p = uni.planet(loc).clone();
        let look = PlanetLook::of(p.kind);
        let planet = PlanetMesh::build(t, &p.relief, &look, gpu);
        let mut s = Space {
            uni,
            loc,
            clock: 0.0,
            look,
            planet,
            rings: None,
            bodies: Vec::new(),
            glows: Vec::new(),
            galaxies: Vec::new(),
            pois: Vec::new(),
            glow: gpu.upload(&meshes::glow()),
            halo: gpu.upload(&meshes::halo_ring(0.08)),
            gate: gpu.upload(&meshes::torus(0.06, 48, 8, rgba([1.0, 1.0, 1.0], 1.0))),
        };
        s.build_surroundings(gpu);
        s
    }

    pub fn at_home(&self) -> bool {
        self.loc == Loc::default()
    }

    /// Direction to this system's star (planet frame)
    pub fn sun_dir(&self) -> Vec3 {
        self.uni.system(self.loc).sun_dir(self.loc.planet).as_vec3()
    }

    /// The star's light colour, relative to the home sun's
    pub fn sun_tint(&self) -> [f32; 3] {
        let c = self.uni.system(self.loc).star.color;
        let home = [1.0, 0.95, 0.85];
        [c[0] / home[0], c[1] / home[1], c[2] / home[2]]
    }

    /// How the sky looks from here: this galaxy's band, the system's nebula, the air colour
    pub fn look_for(&self, space: f32, horizon_dip: f32, star_rot: Quat) -> SpaceLook {
        let gal = &self.uni.galaxies[self.loc.galaxy];
        let sys = self.uni.system(self.loc);
        let mut l = SpaceLook { space, horizon_dip, star_rot, air: self.look.air, ..Default::default() };
        l.band_dir = gal.band.as_vec3();
        let t = gal.tint;
        l.band_color = if self.loc.galaxy == 0 { l.band_color } else { [0.06 + t[0] * 0.07, 0.06 + t[1] * 0.07, 0.08 + t[2] * 0.09] };
        if let Some(n) = &sys.nebula {
            l.nebula_dir = n.dir.as_vec3();
            l.nebula_size = n.size;
            l.nebula_a = [n.colors[0][0], n.colors[0][1], n.colors[0][2], 1.0];
            l.nebula_b = [n.colors[1][0], n.colors[1][1], n.colors[1][2], 1.0];
        }
        l
    }

    /// Move to another world: rebuild its planet and everything around it
    pub fn go_to(&mut self, loc: Loc, t: &Terrain, gpu: &mut Gpu) {
        if loc == self.loc {
            return;
        }
        self.loc = loc;
        let p = self.uni.planet(loc).clone();
        self.look = PlanetLook::of(p.kind);
        let old = std::mem::replace(&mut self.planet, PlanetMesh::build(t, &p.relief, &self.look, gpu));
        gpu.free(old.mesh);
        self.free_surroundings(gpu);
        self.build_surroundings(gpu);
    }

    fn free_surroundings(&mut self, gpu: &mut Gpu) {
        if let Some(r) = self.rings.take() {
            gpu.free(r.mesh);
        }
        for b in self.bodies.drain(..) {
            gpu.free(b.mesh);
            if let Some(r) = b.rings {
                gpu.free(r.mesh);
            }
            if let Some(k) = b.black {
                gpu.free(k.disk);
            }
        }
        for g in self.galaxies.drain(..) {
            gpu.free(g.mesh);
        }
        for p in self.pois.drain(..) {
            for m in [p.a, p.b, p.c].into_iter().flatten() {
                gpu.free(m);
            }
        }
        self.glows.clear();
    }

    fn build_surroundings(&mut self, gpu: &mut Gpu) {
        let loc = self.loc;
        let gal = &self.uni.galaxies[loc.galaxy];
        let sys = &gal.systems[loc.system];
        let me = &sys.planets[loc.planet];
        let here = sys.planet_pos(loc.planet) * SYSTEM_UNIT;
        let r = RADIUS_F64;
        // own rings (drawn with the planet)
        self.rings = me.rings.map(|g| BodyRings { mesh: gpu.upload(&meshes::rings(g.inner as f32, g.outer as f32, g.tint, loc.planet as u32 + 3)), normal: g.normal });
        // own moons
        for m in &me.moons {
            let mesh = gpu.upload(&meshes::moon(m.tint, m.seed));
            self.bodies.push(Body { pos: m.offset, radius: m.radius, mesh, rings: None, black: None });
        }
        // the other worlds of the system
        for (i, p) in sys.planets.iter().enumerate() {
            if i == loc.planet {
                continue;
            }
            let look = PlanetLook::of(p.kind);
            let mesh = gpu.upload(&meshes::world(&p.relief, &look));
            let rings = p.rings.map(|g| BodyRings { mesh: gpu.upload(&meshes::rings(g.inner as f32, g.outer as f32, g.tint, i as u32 + 3)), normal: g.normal });
            self.bodies.push(Body { pos: sys.planet_pos(i) * SYSTEM_UNIT - here, radius: r, mesh, rings, black: None });
        }
        for g in &sys.giants {
            let mesh = gpu.upload(&meshes::giant(g.bands, g.seed));
            let rings = g.rings.map(|k| BodyRings { mesh: gpu.upload(&meshes::rings(k.inner as f32, k.outer as f32, k.tint, g.seed)), normal: k.normal });
            self.bodies.push(Body { pos: sys.at(g.orbit, g.angle) * SYSTEM_UNIT - here, radius: g.radius, mesh, rings, black: None });
        }
        if let Some(bh) = &sys.black_hole {
            let mesh = gpu.upload(&meshes::sphere(16, 32, &|_| [0, 0, 0, 255]));
            let disk = gpu.upload(&meshes::accretion_disk((bh.horizon * 1.6 / bh.disk) as f32));
            self.bodies.push(Body { pos: bh.pos * SYSTEM_UNIT - here, radius: bh.horizon, mesh, rings: None, black: Some(BlackParts { disk, disk_r: bh.disk, normal: bh.normal }) });
        }
        // other stars of this galaxy, as soft points
        for (i, s) in gal.systems.iter().enumerate() {
            if i == loc.system {
                continue;
            }
            let d = s.pos - sys.pos;
            let ly = d.length() as f32;
            self.glows.push(SkyGlow { dir: d.normalize().as_vec3(), size: (0.9 / ly.max(60.0)).clamp(0.0015, 0.012), color: s.star.color, bright: (180.0 / ly).clamp(0.35, 1.4) });
        }
        // other galaxies
        for (i, g) in self.uni.galaxies.iter().enumerate() {
            if i == loc.galaxy {
                continue;
            }
            let d = g.pos - gal.pos;
            let mly = d.length() as f32;
            let mesh = gpu.upload(&meshes::galaxy(g.kind, g.tint, i as u32 * 7 + 1));
            self.galaxies.push(SkyGalaxy { dir: d.normalize(), normal: g.normal, size: (0.55 / mly).clamp(0.05, 0.16), mesh });
        }
        // points of interest around this planet
        let mut rng = Rng::new(loc.galaxy as u64 * 977 + loc.system as u64 * 31 + loc.planet as u64);
        for (i, poi) in me.pois.iter().enumerate() {
            let mut v = PoiView { index: i, kind: poi.kind, rocks: Vec::new(), a: None, b: None, c: None };
            match poi.kind {
                PoiKind::AsteroidField => {
                    let rocks = poi.rocks();
                    let tint = meshes::rock_tint(&mut rng);
                    let mut m = MeshBuilder::new();
                    for rk in &rocks {
                        let s = rk.seed;
                        let rot = Quat::from_euler(macroquad::math::EulerRot::XYZ, (s % 628) as f32 * 0.01, (s / 7 % 628) as f32 * 0.01, 0.0);
                        let at = Mat4::from_scale_rotation_translation(Vec3::splat(rk.radius), rot, rk.offset.as_vec3());
                        meshes::rock(&mut m, at, s, tint);
                    }
                    v.a = Some(gpu.upload(&m));
                    v.rocks = rocks;
                }
                PoiKind::Derelict => {
                    let (hull, ring, lights) = meshes::station(poi.seed);
                    v.a = Some(gpu.upload(&hull));
                    v.b = Some(gpu.upload(&ring));
                    v.c = Some(gpu.upload(&lights));
                }
                PoiKind::Beacon => {
                    let (body, crystal) = meshes::beacon();
                    v.a = Some(gpu.upload(&body));
                    v.b = Some(gpu.upload(&crystal));
                }
            }
            self.pois.push(v);
        }
    }

    /// Planet-frame state of a point of interest now: centre, velocity, orbit axes
    pub fn poi_state(&self, i: usize) -> (DVec3, DVec3, DMat3) {
        let poi = &self.uni.planet(self.loc).pois[i];
        let (p, v) = poi.orbit.state(self.clock);
        (p, v, poi.orbit.axes(self.clock))
    }

    /// Model matrix (local frame) of a point of interest: origin at its centre, axes =
    /// prograde, radial out, normal
    pub fn poi_model(&self, i: usize, frame: &Frame) -> Mat4 {
        let (p, _, ax) = self.poi_state(i);
        let rot = (frame.rot.inverse() * DQuat::from_mat3(&ax)).as_quat();
        Mat4::from_rotation_translation(rot, frame.to_local(p))
    }

    /// Did the ship (planet-frame position, bounding radius) hit a rock or a station?
    pub fn collides(&self, pos: DVec3, radius: f64) -> bool {
        for v in &self.pois {
            let (c, _, ax) = self.poi_state(v.index);
            let rel = ax.transpose() * (pos - c);
            match v.kind {
                PoiKind::AsteroidField => {
                    if rel.length() > 9000.0 {
                        continue;
                    }
                    // rocks are lumpy: count ~80 % of the radius as solid
                    if v.rocks.iter().any(|r| (rel - r.offset).length() < r.radius as f64 * 0.8 + radius) {
                        return true;
                    }
                }
                PoiKind::Derelict => {
                    // hub: a capsule along X from -150 to 120, radius ~34
                    let x = rel.x.clamp(-150.0, 120.0);
                    if (rel - DVec3::new(x, 0.0, 0.0)).length() < 30.0 + radius {
                        return true;
                    }
                }
                PoiKind::Beacon => {
                    let y = rel.y.clamp(-18.0, 50.0);
                    if (rel - DVec3::new(0.0, y, 0.0)).length() < 6.0 + radius {
                        return true;
                    }
                }
            }
        }
        false
    }

    /// Light for a body at `pos` (relative to this planet's centre): its own sun direction
    fn body_env(&self, base: &Environment, frame: &Frame, pos: DVec3) -> Environment {
        let sys = self.uni.system(self.loc);
        let abs = sys.planet_pos(self.loc.planet) * SYSTEM_UNIT + pos;
        let mut e = *base;
        e.sun_dir = frame.dir_to_local((-abs).normalize().as_vec3());
        let c = sys.star.color;
        e.sun_color = [c[0] * 1.25, c[1] * 1.25, c[2] * 1.25];
        e.ambient = [0.018, 0.02, 0.03];
        e
    }

    /// The backdrop: galaxies, other stars, the system's bodies. `veil` (0..1) fades them
    /// into the `sky` colour inside the atmosphere. Draw after the sky, then clear depth.
    #[allow(clippy::too_many_arguments)]
    pub fn draw_backdrop(&self, gpu: &mut Gpu, view: &View, env: &Environment, frame: &Frame, veil: f32, sky: [f32; 3], time: f32) {
        let eye = view.eye;
        let to_local = frame.rot.inverse().as_quat();
        let mut e = *env;
        e.fog_color = sky;
        e.fog_density = 1.0;
        let fade = |p: &mut DrawParams| {
            if veil > 0.01 {
                p.fog = true;
                p.fog_max = veil.min(0.995);
            } else {
                p.fog = false;
            }
        };
        let billboard = |pos: Vec3| Quat::from_rotation_arc(Vec3::Z, (eye - pos).normalize_or(Vec3::Z));
        // galaxies and stars: alpha, unlit, far out (they don't write depth)
        let sky_alpha = (1.0 - veil * 1.15).clamp(0.0, 1.0);
        if sky_alpha > 0.0 {
            for g in &self.galaxies {
                let dir = frame.dir_to_local(g.dir.as_vec3());
                let pos = eye + dir * SKY_DIST;
                let rot = to_local * up_to(g.normal);
                let m = Mat4::from_scale_rotation_translation(Vec3::splat(g.size * SKY_DIST), rot, pos);
                let p = DrawParams { unlit: 1.0, fog: false, cast_shadow: false, receive_shadow: false, tint: [1.0, 1.0, 1.0, 0.7 * sky_alpha], ..Default::default() };
                gpu.draw(&g.mesh, view, &e, m, &p, true);
            }
            for s in &self.glows {
                let dir = frame.dir_to_local(s.dir);
                let pos = eye + dir * SKY_DIST;
                let m = Mat4::from_scale_rotation_translation(Vec3::splat(s.size * SKY_DIST), billboard(pos), pos);
                let b = s.bright * 1.3;
                let p = DrawParams { unlit: 1.0, fog: false, cast_shadow: false, receive_shadow: false, tint: [s.color[0] * b, s.color[1] * b, s.color[2] * b, sky_alpha], ..Default::default() };
                gpu.draw(&self.glow, view, &e, m, &p, true);
            }
        }
        // bodies, far to near
        let cam = frame.to_planet(eye);
        let mut order: Vec<(f64, usize)> = self.bodies.iter().enumerate().map(|(i, b)| ((b.pos - cam).length(), i)).collect();
        order.sort_by(|a, b| b.0.total_cmp(&a.0));
        for (dist, i) in order {
            let b = &self.bodies[i];
            let d = dist as f32;
            if d < b.radius as f32 * 1.05 {
                continue;
            }
            let k = squeeze(d) / d;
            let dir = frame.dir_to_local(((b.pos - cam) / dist).as_vec3());
            let pos = eye + dir * squeeze(d);
            let scale = b.radius as f32 * k;
            let be = self.body_env(&e, frame, b.pos);
            let mut p = DrawParams { cast_shadow: false, receive_shadow: false, rim: 0.25, ..Default::default() };
            fade(&mut p);
            if let Some(bh) = &b.black {
                // glow behind, the horizon, the disk, the photon ring
                let hot = [1.6, 1.15, 0.8];
                let gs = bh.disk_r as f32 * k * 1.7;
                let gp = DrawParams { unlit: 1.0, fog: false, cast_shadow: false, receive_shadow: false, tint: [hot[0] * 0.5, hot[1] * 0.35, hot[2] * 0.3, 0.55 * (1.0 - veil)], ..Default::default() };
                gpu.draw(&self.glow, view, &be, Mat4::from_scale_rotation_translation(Vec3::splat(gs), billboard(pos), pos), &gp, true);
                let hp = DrawParams { unlit: 1.0, ..p };
                gpu.draw(&b.mesh, view, &be, Mat4::from_scale_rotation_translation(Vec3::splat(scale), Quat::IDENTITY, pos), &hp, false);
                // the disk turns slowly
                let spin = Quat::from_rotation_y(time * 0.05);
                let dm = Mat4::from_scale_rotation_translation(Vec3::splat(bh.disk_r as f32 * k), to_local * up_to(bh.normal) * spin, pos);
                let dp = DrawParams { unlit: 1.0, fog: false, cast_shadow: false, receive_shadow: false, tint: [1.7, 1.5, 1.4, 1.0 - veil], ..Default::default() };
                gpu.draw(&bh.disk, view, &be, dm, &dp, true);
                let rp = DrawParams { tint: [2.2, 1.7, 1.2, 0.9 * (1.0 - veil)], ..dp };
                gpu.draw(&self.halo, view, &be, Mat4::from_scale_rotation_translation(Vec3::splat(scale * 1.55), billboard(pos), pos), &rp, true);
                continue;
            }
            gpu.draw(&b.mesh, view, &be, Mat4::from_scale_rotation_translation(Vec3::splat(scale), to_local, pos), &p, false);
            if let Some(r) = &b.rings {
                let rm = Mat4::from_scale_rotation_translation(Vec3::splat(scale), to_local * up_to(r.normal), pos);
                let rp = DrawParams { unlit: 0.35, ..p };
                gpu.draw(&r.mesh, view, &be, rm, &rp, true);
            }
        }
    }

    /// This planet's own rings, in the planet pass (`m_planet` places the planet frame)
    pub fn draw_own_rings(&self, gpu: &mut Gpu, view: &View, env: &Environment, m_planet: Mat4) {
        let Some(r) = &self.rings else { return };
        let m = m_planet * Mat4::from_scale_rotation_translation(Vec3::splat(RADIUS_F64 as f32), up_to(r.normal), Vec3::ZERO);
        let p = DrawParams { unlit: 0.35, fog: false, cast_shadow: false, receive_shadow: false, ..Default::default() };
        gpu.draw(&r.mesh, view, env, m, &p, true);
    }

    /// Farthest point of this planet's rings (planet radii), for the planet pass depth range
    pub fn ring_extent(&self) -> f32 {
        self.uni.planet(self.loc).rings.map_or(0.0, |r| r.outer as f32)
    }

    /// Points of interest near the eye, in the main scene pass. `next_gate`: the gate to fly
    /// through next (lit up), per field.
    pub fn draw_pois(&self, gpu: &mut Gpu, view: &View, env: &Environment, frame: &Frame, time: f32, next_gate: impl Fn(usize) -> Option<usize>) {
        let me = self.uni.planet(self.loc);
        for v in &self.pois {
            let m = self.poi_model(v.index, frame);
            let centre = m.w_axis.truncate();
            let dist = centre.distance(view.eye);
            if dist > 150_000.0 {
                continue;
            }
            let solid = DrawParams { gloss: 0.2, rim: 0.2, fog: false, receive_shadow: false, ..Default::default() };
            let glowp = |c: [f32; 3], a: f32| DrawParams { unlit: 1.0, fog: false, cast_shadow: false, receive_shadow: false, tint: [c[0], c[1], c[2], a], ..Default::default() };
            match v.kind {
                PoiKind::AsteroidField => {
                    if let Some(a) = &v.a {
                        gpu.draw(a, view, env, m, &DrawParams { gloss: 0.0, ..solid }, false);
                    }
                    let gates = me.pois[v.index].gates();
                    let next = next_gate(v.index);
                    for (gi, g) in gates.iter().enumerate() {
                        let rot = Quat::from_rotation_arc(Vec3::Z, g.normal.as_vec3());
                        let gm = m * Mat4::from_scale_rotation_translation(Vec3::splat(g.radius as f32), rot, g.centre.as_vec3());
                        let lit = next == Some(gi);
                        let pulse = 0.75 + 0.25 * (time * 4.0).sin();
                        let c = if lit { [1.0 * 2.2 * pulse, 0.72 * 2.2 * pulse, 0.3 * 2.2 * pulse] } else { [0.35, 0.95, 0.9] };
                        gpu.draw(&self.gate, view, env, gm, &glowp(c, 1.0), false);
                        if lit {
                            // a soft beacon on the next gate, visible from far off
                            let gp = gm.w_axis.truncate();
                            let size = g.radius as f32 * 1.6 + gp.distance(view.eye) * 0.01;
                            let rot = Quat::from_rotation_arc(Vec3::Z, (view.eye - gp).normalize_or(Vec3::Z));
                            gpu.draw(&self.glow, view, env, Mat4::from_scale_rotation_translation(Vec3::splat(size), rot, gp), &glowp([1.0, 0.7, 0.35], 0.35 * pulse), true);
                        }
                    }
                }
                PoiKind::Derelict => {
                    if let Some(a) = &v.a {
                        gpu.draw(a, view, env, m, &solid, false);
                    }
                    if let Some(b) = &v.b {
                        let spin = Mat4::from_quat(Quat::from_rotation_x(time * 0.06));
                        gpu.draw(b, view, env, m * Mat4::from_translation(Vec3::new(-20.0, 0.0, 0.0)) * spin * Mat4::from_translation(Vec3::new(20.0, 0.0, 0.0)), &solid, false);
                    }
                    if let Some(c) = &v.c {
                        gpu.draw(c, view, env, m, &glowp([2.0, 1.8, 1.6], 1.0), false);
                    }
                    // running lights you can see from afar: the dock blinks amber, the mast white
                    let blink = if (time * 1.1).fract() < 0.45 { 1.0 } else { 0.25 };
                    for (at, c, a) in [(Vec3::new(-155.0, 0.0, 0.0), [1.0, 0.62, 0.25], blink), (Vec3::new(-40.0, 58.0, 0.0), [0.9, 0.95, 1.0], 0.7)] {
                        let pos = m.transform_point3(at);
                        let size = 25.0 + pos.distance(view.eye) * 0.012;
                        let rot = Quat::from_rotation_arc(Vec3::Z, (view.eye - pos).normalize_or(Vec3::Z));
                        gpu.draw(&self.glow, view, env, Mat4::from_scale_rotation_translation(Vec3::splat(size), rot, pos), &glowp([c[0] * 1.6, c[1] * 1.6, c[2] * 1.6], a), true);
                    }
                }
                PoiKind::Beacon => {
                    if let Some(a) = &v.a {
                        gpu.draw(a, view, env, m, &solid, false);
                    }
                    let pulse = 0.6 + 0.4 * (time * 2.0).sin().abs();
                    if let Some(b) = &v.b {
                        gpu.draw(b, view, env, m * Mat4::from_rotation_y(time * 0.4), &glowp([0.5 * 2.4 * pulse, 1.0 * 2.4 * pulse, 0.95 * 2.4 * pulse], 1.0), false);
                    }
                    // a soft halo you can see from afar
                    let pos = m.transform_point3(Vec3::new(0.0, 36.0, 0.0));
                    let size = 90.0 + dist * 0.02;
                    let rot = Quat::from_rotation_arc(Vec3::Z, (view.eye - pos).normalize_or(Vec3::Z));
                    gpu.draw(&self.glow, view, env, Mat4::from_scale_rotation_translation(Vec3::splat(size), rot, pos), &glowp([0.4 * pulse, 1.0 * pulse, 0.9 * pulse], 0.8), true);
                }
            }
        }
    }
}
