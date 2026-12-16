//! The close-up surface of the other worlds: a terrain patch around the camera in three
//! nested levels (30, 120 and 480 m cells, about 46 km across in all), sampled from the same
//! relief as the physics (`skies_core::planet::relief_at`, with its small-scale hills, dunes
//! and terraces), coloured like the planet mesh, and scattered with things that belong to the
//! world: trees and boulders on green worlds, hoodoos in the deserts, ice spires, basalt
//! columns with glowing vents, giant mushrooms and crystals.
//!
//! The patch is drawn after the whole-planet mesh (with the depth cleared, like the home
//! scenery) and covers it where it reaches. Its vertices sit on a lattice fixed to the planet
//! (the cube-sphere face coordinates), so rebuilding it around a moving camera never shifts
//! the ground, only adds and drops cells. Builds run on a worker thread.
use super::planet::{surface_color, PlanetLook};
use crate::render::gpu::{DrawParams, Environment, Gpu, GpuMesh, View};
use crate::render::mesh::{mix, rgb, shade, sway, MeshBuilder, MeshChunk, Vertex};
use macroquad::math::{Mat4, Quat, Vec3};
use skies_core::glam::{DQuat, DVec3};
use skies_core::planet::{self, Frame, Relief, RADIUS_F64};
use skies_core::rng::Rng;
use skies_core::terrain::Terrain;
use skies_core::universe::WorldKind;
use std::f64::consts::FRAC_PI_4;
use std::sync::mpsc::{channel, Receiver};
use std::sync::Arc;

/// Cell size of the finest level (m); each next level is 4x coarser
const CELL0: f64 = 30.0;
/// Half size of every level in its own cells (the finer level fills the middle quarter)
const HALF: i64 = 48;
const LEVELS: usize = 3;
/// The coarsest level fades out from this ring (its cells) to its edge
const RIM0: i64 = HALF - 14;
/// Spacing of the prop lattice (m) and how far out props go (m)
const PROP_CELL: f64 = 42.0;
const PROP_RANGE: f64 = 1350.0;
/// No patch above this altitude (the planet mesh is enough)
const MAX_ALT: f32 = 90_000.0;
/// Fully there below this altitude (fading in from `MAX_ALT`)
const FADE_ALT: f32 = 65_000.0;

/// Cube-sphere face direction (the same warp as the planet mesh)
pub(super) fn face_dir(face: usize, a: f64, b: f64) -> DVec3 {
    let (a, b) = ((a * FRAC_PI_4).tan(), (b * FRAC_PI_4).tan());
    let v = match face {
        0 => DVec3::new(1.0, b, -a),
        1 => DVec3::new(-1.0, b, a),
        2 => DVec3::new(a, 1.0, -b),
        3 => DVec3::new(a, -1.0, b),
        4 => DVec3::new(a, b, 1.0),
        _ => DVec3::new(-a, b, -1.0),
    };
    v.normalize()
}

/// Face and face coordinates of a direction (inverse of `face_dir`)
pub(super) fn face_of(d: DVec3) -> (usize, f64, f64) {
    let ax = d.abs();
    let (face, m) = if ax.x >= ax.y && ax.x >= ax.z {
        (if d.x > 0.0 { 0 } else { 1 }, ax.x)
    } else if ax.y >= ax.z {
        (if d.y > 0.0 { 2 } else { 3 }, ax.y)
    } else {
        (if d.z > 0.0 { 4 } else { 5 }, ax.z)
    };
    let v = d / m;
    let (a, b) = match face {
        0 => (-v.z, v.y),
        1 => (v.z, v.y),
        2 => (v.x, -v.z),
        3 => (v.x, v.z),
        4 => (v.x, v.y),
        _ => (-v.x, v.y),
    };
    (face, a.atan() / FRAC_PI_4, b.atan() / FRAC_PI_4)
}

/// Face units per metre (at the face centre)
pub(super) fn units(m: f64) -> f64 {
    m / (RADIUS_F64 * FRAC_PI_4)
}

/// Where a patch is built: the face, and the lattice centres of the levels (finest units)
#[derive(Clone, Copy, PartialEq, Eq, Debug)]
struct Layout {
    face: usize,
    /// Finest level centre (multiple of 4)
    c0: (i64, i64),
    /// Centre of the two coarse levels in coarsest-level units
    c2: (i64, i64),
}

impl Layout {
    fn around(d: DVec3) -> Layout {
        let (face, a, b) = face_of(d);
        let (ga, gb) = (a / units(CELL0), b / units(CELL0));
        Layout { face, c0: ((ga / 4.0).round() as i64 * 4, (gb / 4.0).round() as i64 * 4), c2: ((ga / 16.0).round() as i64, (gb / 16.0).round() as i64) }
    }

    /// Centre of level `l` in that level's own cells
    fn centre(&self, l: usize) -> (i64, i64) {
        match l {
            0 => self.c0,
            1 => (self.c2.0 * 4, self.c2.1 * 4),
            _ => self.c2,
        }
    }

    fn origin(&self) -> DVec3 {
        let s = units(CELL0);
        face_dir(self.face, self.c0.0 as f64 * s, self.c0.1 as f64 * s) * RADIUS_F64
    }
}

/// A built patch on the CPU (sent from the worker)
struct Built {
    layout: Layout,
    origin: DVec3,
    ground: MeshBuilder,
    rim: MeshBuilder,
    props: MeshBuilder,
    glow: MeshBuilder,
}

struct Patch {
    layout: Layout,
    origin: DVec3,
    ground: GpuMesh,
    rim: GpuMesh,
    props: GpuMesh,
    glow: GpuMesh,
}

pub struct Surface {
    relief: Option<Relief>,
    kind: WorldKind,
    patch: Option<Patch>,
    job: Option<(Layout, Receiver<Built>)>,
    /// Builds finished (for tests and stats)
    pub builds: u32,
}

impl Default for Surface {
    fn default() -> Self {
        Self::new()
    }
}

impl Surface {
    pub fn new() -> Surface {
        Surface { relief: None, kind: WorldKind::Verdant, patch: None, job: None, builds: 0 }
    }

    /// Keep the patch around the eye (planet frame) on the current world; none at home (the
    /// home planet has its own scenery) and high above the ground
    pub fn update(&mut self, relief: Relief, kind: WorldKind, eye: DVec3, terrain: &Arc<Terrain>, gpu: &mut Gpu) {
        if relief.home {
            self.clear(gpu);
            return;
        }
        if self.relief != Some(relief) {
            self.clear(gpu);
            self.relief = Some(relief);
            self.kind = kind;
        }
        // a finished build replaces the patch
        if let Some((_, rx)) = &self.job {
            match rx.try_recv() {
                Ok(b) => {
                    self.job = None;
                    let p = Patch { layout: b.layout, origin: b.origin, ground: gpu.upload(&b.ground), rim: gpu.upload(&b.rim), props: gpu.upload(&b.props), glow: gpu.upload(&b.glow) };
                    if let Some(old) = self.patch.replace(p) {
                        free(gpu, old);
                    }
                    self.builds += 1;
                }
                Err(std::sync::mpsc::TryRecvError::Disconnected) => self.job = None,
                Err(std::sync::mpsc::TryRecvError::Empty) => {}
            }
        }
        let alt = (eye.length() - RADIUS_F64) as f32;
        if alt > MAX_ALT {
            return;
        }
        let want = Layout::around(eye.normalize());
        let have = self.job.as_ref().map(|j| j.0).or(self.patch.as_ref().map(|p| p.layout));
        let stale = match have {
            None => true,
            Some(h) => h.face != want.face || h.c2 != want.c2 || (h.c0.0 - want.c0.0).abs() >= 8 || (h.c0.1 - want.c0.1).abs() >= 8,
        };
        if stale && self.job.is_none() {
            let (tx, rx) = channel();
            let t = terrain.clone();
            std::thread::spawn(move || {
                let _ = tx.send(build(&t, &relief, kind, want));
            });
            self.job = Some((want, rx));
        }
    }

    pub fn clear(&mut self, gpu: &mut Gpu) {
        if let Some(p) = self.patch.take() {
            free(gpu, p);
        }
        self.job = None;
        self.relief = None;
    }

    /// Draw the patch (local-frame view): after the planet mesh, with the depth cleared
    pub fn draw(&self, gpu: &mut Gpu, view: &View, env: &Environment, frame: &Frame) {
        let Some(p) = &self.patch else { return };
        // local = inv(frame) * (origin + v) - (0, R, 0), in f64 so it stays exact
        let inv: DQuat = frame.rot.inverse();
        let t = inv * p.origin - DVec3::new(0.0, RADIUS_F64, 0.0);
        let q = Quat::from_xyzw(inv.x as f32, inv.y as f32, inv.z as f32, inv.w as f32);
        let model = Mat4::from_rotation_translation(q, t.as_vec3());
        let ground = DrawParams { cast_shadow: false, receive_shadow: false, ..Default::default() };
        // fades in on the way down (and the outer band always fades into the planet mesh)
        let fade = 1.0 - smooth01((planet::altitude(view.eye) - FADE_ALT) / (MAX_ALT - FADE_ALT));
        if fade <= 0.0 {
            return;
        }
        if fade < 1.0 {
            gpu.draw(&p.ground, view, env, model, &DrawParams { tint: [1.0, 1.0, 1.0, fade], ..ground }, true);
        } else {
            gpu.draw(&p.ground, view, env, model, &ground, false);
        }
        gpu.draw(&p.rim, view, env, model, &DrawParams { tint: [1.0, 1.0, 1.0, fade], ..ground }, true);
        gpu.draw(&p.props, view, env, model, &DrawParams { cull_dist: 6000.0, ..ground }, false);
        let k = 1.4 + 1.2 * env.night;
        gpu.draw(&p.glow, view, env, model, &DrawParams { tint: [k, k, k, 1.0], unlit: 1.0, cull_dist: 9000.0, ..ground }, false);
    }
}

fn smooth01(x: f32) -> f32 {
    let x = x.clamp(0.0, 1.0);
    x * x * (3.0 - 2.0 * x)
}

fn free(gpu: &mut Gpu, p: Patch) {
    gpu.free(p.ground);
    gpu.free(p.rim);
    gpu.free(p.props);
    gpu.free(p.glow);
}

/// Ground (or sea surface) at a direction: (height above the sphere, ground elevation, water)
fn sample(t: &Terrain, r: &Relief, u: DVec3) -> (f32, f32, bool) {
    let e = planet::relief_at(t, r, u);
    match e.water {
        Some(w) if w > e.ground => (w, e.ground, true),
        _ => (e.ground, e.ground, false),
    }
}

fn build(t: &Terrain, r: &Relief, kind: WorldKind, layout: Layout) -> Built {
    let look = PlanetLook::of(kind);
    let origin = layout.origin();
    let mut ground = MeshBuilder::new();
    let mut rim = MeshBuilder::new();
    for l in 0..LEVELS {
        build_level(t, r, &look, layout, l, origin, &mut ground, &mut rim);
    }
    let mut props = MeshBuilder::new();
    let mut glow = MeshBuilder::new();
    build_props(t, r, kind, layout, origin, &mut props, &mut glow);
    Built { layout, origin, ground, rim, props, glow }
}

/// One level of the patch: (2 HALF + 1)^2 vertices in tiles of 24 cells, with the middle cut
/// out for the finer level and the outer rim stitched to the coarser one (its vertices put on
/// the coarse edges, so there are no cracks); the outer band of the coarsest level goes to
/// `rim` instead, with vertex alpha fading to 0 at the edge, so the patch melts into the
/// planet mesh instead of ending at a hard line
#[allow(clippy::too_many_arguments)]
fn build_level(t: &Terrain, r: &Relief, look: &PlanetLook, layout: Layout, l: usize, origin: DVec3, out: &mut MeshBuilder, rim: &mut MeshBuilder) {
    let cell = CELL0 * 4f64.powi(l as i32);
    let s = units(cell);
    let (ca, cb) = layout.centre(l);
    let n = HALF;
    let w = (2 * n + 3) as usize; // with a one-vertex border for the normals
    let idx = |i: i64, j: i64| ((j + n + 1) as usize) * w + (i + n + 1) as usize;
    let mut pos = vec![DVec3::ZERO; w * w];
    let mut info = vec![(DVec3::ZERO, 0.0f32, false); w * w];
    for j in -n - 1..=n + 1 {
        for i in -n - 1..=n + 1 {
            let u = face_dir(layout.face, (ca + i) as f64 * s, (cb + j) as f64 * s);
            let (h, g, water) = sample(t, r, u);
            pos[idx(i, j)] = u * (RADIUS_F64 + h as f64) - origin;
            info[idx(i, j)] = (u, g, water);
        }
    }
    // normals from the unstitched samples
    let mut nrm = vec![Vec3::Y; w * w];
    for j in -n..=n {
        for i in -n..=n {
            let du = pos[idx(i + 1, j)] - pos[idx(i - 1, j)];
            let dv = pos[idx(i, j + 1)] - pos[idx(i, j - 1)];
            let (u, _, water) = info[idx(i, j)];
            let mut c = du.cross(dv).normalize();
            if c.dot(u) < 0.0 {
                c = -c;
            }
            nrm[idx(i, j)] = if water { u.as_vec3() } else { c.as_vec3() };
        }
    }
    // stitch the rim onto the coarser level's edges (lattice every 4 cells)
    if l + 1 < LEVELS {
        let fix = |k: i64| -> Option<(i64, i64, f64)> {
            let m = k.rem_euclid(4);
            (m != 0).then(|| (k - m, k - m + 4, m as f64 / 4.0))
        };
        for k in -n..=n {
            for (i, j, along_i) in [(k, -n, true), (k, n, true), (-n, k, false), (n, k, false)] {
                if let Some((k0, k1, f)) = fix(k) {
                    let (a, b) = if along_i { (idx(k0, j), idx(k1, j)) } else { (idx(i, k0), idx(i, k1)) };
                    pos[idx(i, j)] = pos[a] + (pos[b] - pos[a]) * f;
                }
            }
        }
    }
    // the finer level's area (cells), relative to this centre
    let hole = (l > 0).then(|| {
        let (fa, fb) = layout.centre(l - 1);
        (((fa - n) / 4 - ca, (fa + n) / 4 - ca), ((fb - n) / 4 - cb, (fb + n) / 4 - cb))
    });
    let vertex = |i: i64, j: i64| -> Vertex {
        let k = idx(i, j);
        let (u, g, water) = info[k];
        let n3 = nrm[k];
        let slope = (1.0 - n3.dot(u.as_vec3())).max(0.0);
        let mut c = surface_color(u, g, water, slope, look);
        // a little cell-to-cell variation so the close ground isn't flat paint
        let v = 0.94 + 0.12 * skies_core::rng::hash2((ca + i) as i32, (cb + j) as i32, 17 + l as u32);
        c = shade(c, if water { 1.0 } else { v });
        Vertex { pos: pos[k].as_vec3().to_array(), normal: n3.to_array(), color: rgb(c) }
    };
    let tile = 24;
    let outer = l + 1 == LEVELS;
    let mut t0 = -n;
    while t0 < n {
        let mut s0 = -n;
        while s0 < n {
            let mut ch = MeshChunk { min: Vec3::splat(f32::MAX), max: Vec3::splat(f32::MIN), ..Default::default() };
            let mut chr = MeshChunk { min: Vec3::splat(f32::MAX), max: Vec3::splat(f32::MIN), ..Default::default() };
            let (i1, j1) = ((s0 + tile).min(n), (t0 + tile).min(n));
            let cols = (i1 - s0 + 1) as usize;
            for j in t0..=j1 {
                for i in s0..=i1 {
                    let v = vertex(i, j);
                    let p = Vec3::from(v.pos);
                    ch.min = ch.min.min(p);
                    ch.max = ch.max.max(p);
                    ch.vertices.push(v);
                    if outer {
                        let ring = i.abs().max(j.abs()) as f32;
                        let a = 1.0 - smooth01((ring - RIM0 as f32) / (n - RIM0) as f32);
                        let mut v = v;
                        v.color[3] = (a * 255.0).round() as u8;
                        chr.vertices.push(v);
                    }
                }
            }
            chr.min = ch.min;
            chr.max = ch.max;
            for j in t0..j1 {
                for i in s0..i1 {
                    if let Some(((hi0, hi1), (hj0, hj1))) = hole
                        && i >= hi0
                        && i < hi1
                        && j >= hj0
                        && j < hj1
                    {
                        continue;
                    }
                    let a = ((j - t0) as usize * cols + (i - s0) as usize) as u16;
                    let b = a + 1;
                    let c = a + cols as u16;
                    let d = c + 1;
                    let in_rim = outer && (i.abs().max((i + 1).abs()).max(j.abs()).max((j + 1).abs())) > RIM0;
                    if in_rim { &mut chr } else { &mut ch }.indices.extend_from_slice(&[a, b, c, b, d, c]);
                }
            }
            if !ch.indices.is_empty() {
                out.chunks.push(ch);
            }
            if !chr.indices.is_empty() {
                rim.chunks.push(chr);
            }
            s0 += tile;
        }
        t0 += tile;
    }
}

// ------------------------------------------------------------------------------- props

/// Scatter the world's things on a lattice fixed to the planet (stable across rebuilds)
fn build_props(t: &Terrain, r: &Relief, kind: WorldKind, layout: Layout, origin: DVec3, props: &mut MeshBuilder, glow: &mut MeshBuilder) {
    let s0 = units(CELL0);
    let sp = units(PROP_CELL);
    let (ca, cb) = (layout.c0.0 as f64 * s0, layout.c0.1 as f64 * s0);
    let span = units(PROP_RANGE);
    let (ia0, ia1) = (((ca - span) / sp).floor() as i64, ((ca + span) / sp).ceil() as i64);
    let (ib0, ib1) = (((cb - span) / sp).floor() as i64, ((cb + span) / sp).ceil() as i64);
    let look = PlanetLook::of(kind);
    for ib in ib0..=ib1 {
        for ia in ia0..=ia1 {
            let seed = (ia as u64).wrapping_mul(0x9E37_79B9_7F4A_7C15) ^ (ib as u64).wrapping_mul(0xC2B2_AE3D_27D4_EB4F) ^ ((layout.face as u64) << 56) ^ r.seed as u64;
            let mut rng = Rng::new(seed);
            let density = rng.f32();
            if density > 0.5 {
                continue;
            }
            let (a, b) = ((ia as f64 + rng.f32() as f64) * sp, (ib as f64 + rng.f32() as f64) * sp);
            let u = face_dir(layout.face, a, b);
            let (h, g, water) = sample(t, r, u);
            if water {
                continue;
            }
            // slope from two nearby samples
            let e = 3.0 / RADIUS_F64;
            let tan_a = face_dir(layout.face, a + e, b);
            let tan_b = face_dir(layout.face, a, b + e);
            let (ha, _, _) = sample(t, r, tan_a);
            let (hb, _, _) = sample(t, r, tan_b);
            let slope = ((ha - h).abs().max((hb - h).abs()) / 3.0).min(5.0);
            let base = u * (RADIUS_F64 + h as f64) - origin;
            let up = u.as_vec3();
            let yaw = rng.range(0.0, std::f32::consts::TAU);
            let rot = Quat::from_rotation_arc(Vec3::Y, up) * Quat::from_rotation_y(yaw);
            let at = |lift: f32, scale: f32| Mat4::from_scale_rotation_translation(Vec3::splat(scale), rot, base.as_vec3() + up * lift);
            let ground = surface_color(u, g, false, slope * 0.3, &look);
            place_prop(kind, &mut rng, density, slope, g, ground, &at, props, glow);
        }
    }
}

/// One prop of the world's kind (or nothing) at the frame `at(lift, scale)` (Y = up)
#[allow(clippy::too_many_arguments)]
fn place_prop(kind: WorldKind, rng: &mut Rng, density: f32, slope: f32, elev: f32, ground: [f32; 3], at: &dyn Fn(f32, f32) -> Mat4, m: &mut MeshBuilder, glow: &mut MeshBuilder) {
    let steep = slope > 0.7;
    let rock_col = mix(ground, [0.45, 0.43, 0.40], 0.55);
    match kind {
        WorldKind::Verdant | WorldKind::Ocean => {
            if !steep && elev < 1500.0 && density < 0.38 {
                if rng.chance(0.55) {
                    conifer(m, at(-0.5, rng.range(0.8, 1.4)), rng);
                } else {
                    round_tree(m, at(-0.5, rng.range(0.8, 1.3)), rng);
                }
            } else if density < 0.45 {
                boulder(m, at(-0.4, rng.range(1.0, 3.0)), rock_col, rng);
            }
        }
        WorldKind::Desert => {
            if density < 0.06 {
                hoodoo(m, at(-1.0, rng.range(0.8, 1.6)), rng);
            } else if density < 0.2 {
                boulder(m, at(-0.4, rng.range(0.8, 2.4)), mix(ground, [0.55, 0.36, 0.24], 0.6), rng);
            } else if density < 0.32 && !steep {
                shrub(m, at(-0.2, rng.range(0.7, 1.3)), [0.42, 0.38, 0.22]);
            }
        }
        WorldKind::Ice => {
            if density < 0.12 {
                ice_spire(m, at(-1.0, rng.range(0.7, 1.8)), rng);
            } else if density < 0.3 {
                boulder(m, at(-0.5, rng.range(1.0, 3.5)), [0.88, 0.92, 0.97], rng);
            }
        }
        WorldKind::Lava => {
            if density < 0.1 {
                basalt(m, at(-1.0, rng.range(0.8, 1.5)), rng);
            } else if density < 0.17 {
                vent(m, glow, at(-0.3, rng.range(0.8, 1.6)), rng);
            } else if density < 0.32 {
                boulder(m, at(-0.4, rng.range(0.8, 2.5)), [0.17, 0.15, 0.15], rng);
            }
        }
        WorldKind::Toxic => {
            if density < 0.14 && !steep {
                mushroom(m, at(-0.5, rng.range(0.7, 1.6)), rng);
            } else if density < 0.22 {
                crystals(m, glow, at(-0.5, rng.range(0.7, 1.5)), rng);
            } else if density < 0.3 {
                boulder(m, at(-0.4, rng.range(0.8, 2.2)), mix(ground, [0.40, 0.30, 0.38], 0.5), rng);
            }
        }
    }
}

fn local(at: Mat4, t: Vec3, r: Quat, s: Vec3) -> Mat4 {
    at * Mat4::from_scale_rotation_translation(s, r, t)
}

fn conifer(m: &mut MeshBuilder, at: Mat4, rng: &mut Rng) {
    let h = rng.range(9.0, 16.0);
    let g = [0.13 + rng.range(0.0, 0.05), 0.30 + rng.range(0.0, 0.08), 0.15];
    m.cylinder(local(at, Vec3::Y * 1.5, Quat::IDENTITY, Vec3::ONE), 0.35, 1.5, 5, rgb([0.30, 0.22, 0.15]), rgb([0.30, 0.22, 0.15]));
    m.frustum(local(at, Vec3::Y * (2.0 + h * 0.3), Quat::IDENTITY, Vec3::ONE), h * 0.28, 0.0, h * 0.3, 7, sway(rgb(g), 0.3), rgb(g));
    m.frustum(local(at, Vec3::Y * (2.0 + h * 0.68), Quat::IDENTITY, Vec3::ONE), h * 0.2, 0.0, h * 0.26, 7, sway(rgb(shade(g, 1.12)), 0.6), rgb(g));
}

fn round_tree(m: &mut MeshBuilder, at: Mat4, rng: &mut Rng) {
    let h = rng.range(6.0, 10.0);
    let g = [0.24 + rng.range(0.0, 0.08), 0.40 + rng.range(0.0, 0.08), 0.17];
    m.cylinder(local(at, Vec3::Y * h * 0.3, Quat::IDENTITY, Vec3::ONE), 0.35, h * 0.3, 5, rgb([0.34, 0.25, 0.17]), rgb([0.34, 0.25, 0.17]));
    m.blob(local(at, Vec3::Y * h * 0.75, Quat::IDENTITY, Vec3::ONE), Vec3::new(h * 0.38, h * 0.32, h * 0.38), 3, 7, sway(rgb(g), 0.5));
}

fn boulder(m: &mut MeshBuilder, at: Mat4, col: [f32; 3], rng: &mut Rng) {
    let s = Vec3::new(rng.range(1.0, 1.8), rng.range(0.6, 1.1), rng.range(0.9, 1.5));
    m.blob(local(at, Vec3::Y * s.y * 0.5, Quat::from_rotation_z(rng.range(-0.3, 0.3)), Vec3::ONE), s, 3, 5, rgb(shade(col, rng.range(0.85, 1.1))));
}

fn shrub(m: &mut MeshBuilder, at: Mat4, col: [f32; 3]) {
    m.blob(local(at, Vec3::Y * 0.5, Quat::IDENTITY, Vec3::ONE), Vec3::new(1.4, 0.8, 1.4), 2, 6, sway(rgb(col), 0.5));
}

fn hoodoo(m: &mut MeshBuilder, at: Mat4, rng: &mut Rng) {
    // stacked, weathered rock column with a cap stone
    let bands = [[0.74, 0.46, 0.30], [0.82, 0.58, 0.40], [0.66, 0.40, 0.27]];
    let mut y = 0.0;
    let n = rng.range_i(2, 5);
    let mut r = rng.range(2.4, 3.6);
    for k in 0..n {
        let h = rng.range(3.0, 6.0);
        m.box_tapered(local(at, Vec3::Y * (y + h * 0.5), Quat::from_rotation_y(rng.range(0.0, 1.5)), Vec3::ONE), Vec3::new(r, h * 0.5, r * 0.9), 0.82, rgb(bands[k as usize % 3]));
        y += h;
        r *= 0.86;
    }
    m.box_tapered(local(at, Vec3::Y * (y + 0.8), Quat::from_rotation_y(rng.range(0.0, 1.5)), Vec3::ONE), Vec3::new(r * 1.5, 0.8, r * 1.3), 0.9, rgb([0.52, 0.32, 0.22]));
}

fn ice_spire(m: &mut MeshBuilder, at: Mat4, rng: &mut Rng) {
    let k = rng.range_i(1, 4);
    for i in 0..k {
        let h = rng.range(8.0, 22.0) * if i == 0 { 1.0 } else { 0.6 };
        let off = if i == 0 { Vec3::ZERO } else { Vec3::new(rng.range(-3.0, 3.0), 0.0, rng.range(-3.0, 3.0)) };
        let lean = Quat::from_rotation_x(rng.range(-0.2, 0.2)) * Quat::from_rotation_z(rng.range(-0.2, 0.2));
        let col = mix([0.62, 0.80, 0.95], [0.90, 0.96, 1.0], rng.f32());
        m.frustum(local(at, off + Vec3::Y * h * 0.5, lean, Vec3::ONE), h * 0.16, 0.0, h * 0.5, 5, rgb(col), rgb(col));
    }
}

fn basalt(m: &mut MeshBuilder, at: Mat4, rng: &mut Rng) {
    // a cluster of hexagonal columns
    for _ in 0..rng.range_i(3, 7) {
        let h = rng.range(2.0, 9.0);
        let off = Vec3::new(rng.range(-2.5, 2.5), 0.0, rng.range(-2.5, 2.5));
        let c = shade([0.20, 0.18, 0.18], rng.range(0.85, 1.2));
        m.cylinder(local(at, off + Vec3::Y * h * 0.5, Quat::IDENTITY, Vec3::ONE), 0.9, h * 0.5, 6, rgb(c), rgb(shade(c, 1.2)));
    }
}

fn vent(m: &mut MeshBuilder, glow: &mut MeshBuilder, at: Mat4, rng: &mut Rng) {
    // a low cone of slag around a glowing mouth
    let r = rng.range(3.0, 5.0);
    m.frustum(local(at, Vec3::Y * 0.8, Quat::IDENTITY, Vec3::ONE), r, r * 0.45, 0.8, 8, rgb([0.14, 0.12, 0.12]), rgb([0.14, 0.12, 0.12]));
    glow.blob(local(at, Vec3::Y * 1.55, Quat::IDENTITY, Vec3::ONE), Vec3::new(r * 0.42, 0.25, r * 0.42), 2, 8, rgb([1.0, 0.42, 0.10]));
}

fn mushroom(m: &mut MeshBuilder, at: Mat4, rng: &mut Rng) {
    let h = rng.range(5.0, 12.0);
    let cap = mix([0.62, 0.34, 0.58], [0.86, 0.66, 0.30], rng.f32());
    m.frustum(local(at, Vec3::Y * h * 0.5, Quat::from_rotation_z(rng.range(-0.12, 0.12)), Vec3::ONE), h * 0.09, h * 0.06, h * 0.5, 6, rgb([0.86, 0.82, 0.70]), rgb([0.86, 0.82, 0.70]));
    m.blob(local(at, Vec3::Y * h, Quat::IDENTITY, Vec3::ONE), Vec3::new(h * 0.42, h * 0.16, h * 0.42), 3, 8, rgb(cap));
}

fn crystals(m: &mut MeshBuilder, glow: &mut MeshBuilder, at: Mat4, rng: &mut Rng) {
    let col = mix([0.30, 0.95, 0.80], [0.75, 0.45, 1.0], rng.f32());
    for i in 0..rng.range_i(3, 6) {
        let h = rng.range(1.5, 5.0) * if i == 0 { 1.4 } else { 1.0 };
        let off = Vec3::new(rng.range(-1.2, 1.2), 0.0, rng.range(-1.2, 1.2));
        let lean = Quat::from_rotation_x(rng.range(-0.4, 0.4)) * Quat::from_rotation_z(rng.range(-0.4, 0.4));
        glow.frustum(local(at, off + Vec3::Y * h * 0.45, lean, Vec3::ONE), h * 0.14, 0.0, h * 0.5, 5, rgb(col), rgb(col));
    }
    m.blob(local(at, Vec3::Y * 0.2, Quat::IDENTITY, Vec3::ONE), Vec3::new(2.2, 0.6, 2.2), 2, 6, rgb([0.30, 0.24, 0.28]));
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn face_coordinates_round_trip() {
        for face in 0..6 {
            for &(a, b) in &[(0.0, 0.0), (0.3, -0.7), (-0.95, 0.9)] {
                let d = face_dir(face, a, b);
                let (f, a2, b2) = face_of(d);
                assert_eq!(f, face, "face of {d:?}");
                assert!((a - a2).abs() < 1e-9 && (b - b2).abs() < 1e-9, "{face}: ({a}, {b}) -> ({a2}, {b2})");
            }
        }
    }

    #[test]
    fn levels_nest_and_the_lattice_holds_still() {
        // the finer level's area lies inside the coarser one, and a nearby camera keeps the
        // same coarse centres (no rebuild churn, no swimming)
        let d = DVec3::new(0.2, 0.9, -0.3).normalize();
        let l = Layout::around(d);
        assert_eq!(l.c0.0 % 4, 0);
        let (fa, _) = l.centre(0);
        let (c1a, _) = l.centre(1);
        assert!(((fa - HALF) / 4 - c1a).abs() < HALF && ((fa + HALF) / 4 - c1a).abs() < HALF);
        let step = DQuat::from_axis_angle(DVec3::X, 20.0 / RADIUS_F64);
        let l2 = Layout::around(step * d);
        assert_eq!(l2.face, l.face);
        assert!((l2.c0.0 - l.c0.0).abs() <= 4 && (l2.c0.1 - l.c0.1).abs() <= 4);
    }

    #[test]
    fn builds_a_patch_on_every_kind_of_world() {
        let t = Terrain::generate(7);
        let u = skies_core::universe::Universe::generate(7);
        for kind in [WorldKind::Verdant, WorldKind::Ocean, WorldKind::Desert, WorldKind::Ice, WorldKind::Lava, WorldKind::Toxic] {
            let Some(p) = u.galaxies.iter().flat_map(|g| g.systems.iter()).flat_map(|s| s.planets.iter()).find(|p| p.kind == kind && !p.relief.home) else { continue };
            let start = std::time::Instant::now();
            let b = build(&t, &p.relief, kind, Layout::around(DVec3::new(0.1, 0.7, 0.7).normalize()));
            let ms = start.elapsed().as_secs_f32() * 1000.0;
            println!("{kind:?}: ground {} verts, props {} verts, glow {} verts, {ms:.0} ms", b.ground.vertex_count(), b.props.vertex_count(), b.glow.vertex_count());
            assert!(b.ground.vertex_count() > 20_000);
            assert!(b.props.vertex_count() + b.glow.vertex_count() < 400_000);
            for c in &b.ground.chunks {
                assert!(c.vertices.iter().all(|v| v.pos.iter().all(|x| x.is_finite())));
            }
        }
    }
}
