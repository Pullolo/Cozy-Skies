//! Trees: forests, copses, hedgerows along field edges, lone trees in the meadows and
//! village gardens. Planted from the land-use functions, so they stand on forest-coloured
//! ground and never in the airfield's clear zones, on roads, in houses or in the lake.
//! Built lazily per 500 m tile around the camera in two LODs (full low-poly trees near,
//! thinned 4-sided shapes farther out); beyond that the dark canopy colour of the ground
//! carries the forest. All visible tiles of a LOD go out in one draw call.
use super::land::{smoothstep, Land};
use super::terrain::lod_height;
use super::Stats;
use crate::render::gpu::{DrawParams, Environment, Gpu, GpuChunk, GpuMesh, View};
use crate::render::mesh::{rgb, sway, MeshBuilder};
use crate::render::Quality;
use macroquad::math::{Mat4, Vec2, Vec3};
use skies_core::airfield::FIELD_ELEVATION;
use skies_core::noise::value2;
use skies_core::rng::hash2;
use skies_core::terrain::Terrain;

const TILE_M: f32 = 500.0;
/// Candidate spacing of the planting grid (TILE_M / 56)
const SPACING: f32 = TILE_M / 56.0;

#[derive(Clone, Copy, Debug)]
struct Tree {
    pos: Vec3,
    /// ground height on the coarser LOD surfaces (far trees sit on this)
    low: f32,
    h: f32,
    r: f32,
    conifer: bool,
    col: [f32; 3],
    /// kept in the thinned far LOD
    far: bool,
    seed: u32,
}

struct TreeTile {
    x0: f32,
    z0: f32,
    /// ground height at the centre (for 3D camera distance)
    y: f32,
    trees: Option<Vec<Tree>>,
    near: Option<GpuMesh>,
    far: Option<GpuMesh>,
    /// forest canopy slab drawn where the real trees are not
    shell: Option<GpuMesh>,
}

/// Distances (m) and density for a quality level
#[derive(Clone, Copy)]
struct Reach {
    near: f32,
    far: f32,
    density: f32,
}

fn reach(q: Quality) -> Reach {
    match q {
        Quality::Low => Reach { near: 1000.0, far: 2800.0, density: 0.75 },
        Quality::Medium => Reach { near: 1400.0, far: 3800.0, density: 0.9 },
        _ => Reach { near: 1800.0, far: 4800.0, density: 1.0 },
    }
}

/// Canopy slabs of BLOCK x BLOCK tiles merged into one mesh, used when the whole block is
/// beyond the near-tree range (keeps the GPU draw count low in the distance)
const BLOCK: usize = 4;

struct ShellBlock {
    x0: f32,
    z0: f32,
    y: f32,
    shell: Option<GpuMesh>,
}

pub struct TreeLayer {
    tiles: Vec<TreeTile>,
    /// tiles per side
    n: usize,
    blocks: Vec<ShellBlock>,
    reach: Reach,
    primed: bool,
}

/// Random 0..1 for tree `seed`, channel `k`
fn rnd(seed: u32, k: u32) -> f32 {
    hash2(seed as i32, k as i32, 0x7EE5)
}

impl TreeLayer {
    pub fn new(t: &Terrain, land: &Land, gpu: &mut Gpu) -> TreeLayer {
        let size = (t.n - 1) as f32 * t.cell;
        let n = (size / TILE_M).ceil() as usize;
        let shells = canopy_shells(t, land, n);
        let mut tiles = Vec::with_capacity(n * n);
        for tz in 0..n {
            for tx in 0..n {
                let (x0, z0) = (t.origin.x + tx as f32 * TILE_M, t.origin.y + tz as f32 * TILE_M);
                let y = t.height(x0 + TILE_M * 0.5, z0 + TILE_M * 0.5);
                let m = &shells[tiles.len()];
                let shell = (!m.chunks.is_empty()).then(|| gpu.upload(m));
                tiles.push(TreeTile { x0, z0, y, trees: None, near: None, far: None, shell });
            }
        }
        let nb = n.div_ceil(BLOCK);
        let mut blocks = Vec::with_capacity(nb * nb);
        for bz in 0..nb {
            for bx in 0..nb {
                let mut m = MeshBuilder::new();
                for tz in bz * BLOCK..((bz + 1) * BLOCK).min(n) {
                    for tx in bx * BLOCK..((bx + 1) * BLOCK).min(n) {
                        m.append(&shells[tz * n + tx]);
                    }
                }
                let (x0, z0) = (t.origin.x + (bx * BLOCK) as f32 * TILE_M, t.origin.y + (bz * BLOCK) as f32 * TILE_M);
                let span = BLOCK as f32 * TILE_M;
                let y = t.height(x0 + span * 0.5, z0 + span * 0.5);
                let shell = (!m.chunks.is_empty()).then(|| gpu.upload(&m));
                blocks.push(ShellBlock { x0, z0, y, shell });
            }
        }
        TreeLayer { tiles, n, blocks, reach: reach(crate::render::quality()), primed: false }
    }

    fn block_dist(b: &ShellBlock, eye: Vec3) -> f32 {
        let p = Vec2::new(eye.x, eye.z);
        let lo = Vec2::new(b.x0, b.z0);
        let dh = p.clamp(lo, lo + Vec2::splat(BLOCK as f32 * TILE_M)).distance(p);
        let dv = (eye.y - b.y - 300.0).max(0.0);
        (dh * dh + dv * dv).sqrt()
    }

    fn tile_dist(tile: &TreeTile, eye: Vec3) -> f32 {
        let p = Vec2::new(eye.x, eye.z);
        let lo = Vec2::new(tile.x0, tile.z0);
        let dh = p.clamp(lo, lo + Vec2::splat(TILE_M)).distance(p);
        let dv = (eye.y - tile.y - 40.0).max(0.0);
        (dh * dh + dv * dv).sqrt()
    }

    /// Plant / mesh / free tiles around the camera: everything needed at once on the first
    /// call or after a camera jump (in parallel), afterwards two meshes per frame.
    pub fn update(&mut self, gpu: &mut Gpu, t: &Terrain, land: &Land, eye: Vec3, jumped: bool) {
        let r = self.reach;
        // (distance, tile, want near mesh)
        let mut todo: Vec<(f32, usize, bool)> = Vec::new();
        for (k, tile) in self.tiles.iter_mut().enumerate() {
            let d = Self::tile_dist(tile, eye);
            if d > r.near + 700.0
                && let Some(m) = tile.near.take()
            {
                gpu.free(m);
            }
            if d > r.far + 800.0 {
                if let Some(m) = tile.far.take() {
                    gpu.free(m);
                }
                tile.trees = None;
            }
            if d < r.near + 300.0 && tile.near.is_none() {
                todo.push((d, k, true));
            } else if d < r.far + 300.0 && tile.far.is_none() {
                todo.push((d, k, false));
            }
        }
        if todo.is_empty() {
            return;
        }
        todo.sort_by(|a, b| a.0.total_cmp(&b.0));
        let all = !self.primed || jumped;
        self.primed = true;
        if !all {
            todo.truncate(2);
        }
        // plant missing tiles (in parallel when there are many)
        let need: Vec<usize> = todo.iter().map(|x| x.1).filter(|&k| self.tiles[k].trees.is_none()).collect();
        let planted: Vec<(usize, Vec<Tree>)> = if need.len() > 2 {
            let per = need.len().div_ceil(4);
            let tiles = &self.tiles;
            let rd = r.density;
            std::thread::scope(|s| {
                let hs: Vec<_> = need.chunks(per).map(|ks| s.spawn(move || ks.iter().map(|&k| (k, plant(t, land, tiles[k].x0, tiles[k].z0, rd))).collect::<Vec<_>>())).collect();
                hs.into_iter().flat_map(|h| h.join().unwrap()).collect()
            })
        } else {
            need.iter().map(|&k| (k, plant(t, land, self.tiles[k].x0, self.tiles[k].z0, r.density))).collect()
        };
        for (k, trees) in planted {
            self.tiles[k].trees = Some(trees);
        }
        for &(_, k, near) in &todo {
            let tile = &mut self.tiles[k];
            let trees = tile.trees.as_deref().unwrap_or(&[]);
            if near {
                tile.near = Some(gpu.upload(&near_mesh(trees)));
            } else {
                tile.far = Some(gpu.upload(&far_mesh(trees)));
            }
        }
    }

    fn visible_chunks(&self, view: &View, stats: &mut Stats, max_near: f32) -> Vec<GpuChunk> {
        let mut out = Vec::new();
        let shadow = max_near < self.reach.near;
        let mut push = |m: &GpuMesh, out: &mut Vec<GpuChunk>| {
            for c in &m.chunks {
                if view.aabb_visible(c.min, c.max) {
                    stats.add(c.count);
                    out.push(GpuChunk { vb: c.vb, ib: c.ib, count: c.count, min: c.min, max: c.max });
                }
            }
        };
        let nb = self.n.div_ceil(BLOCK);
        for (k, block) in self.blocks.iter().enumerate() {
            let (bx, bz) = (k % nb, k / nb);
            // the whole block beyond the near trees: one merged canopy mesh
            let merged = !shadow && Self::block_dist(block, view.eye) > self.reach.near + 50.0;
            if merged && let Some(m) = &block.shell {
                push(m, &mut out);
            }
            for tz in bz * BLOCK..((bz + 1) * BLOCK).min(self.n) {
                for tx in bx * BLOCK..((bx + 1) * BLOCK).min(self.n) {
                    let tile = &self.tiles[tz * self.n + tx];
                    let d = Self::tile_dist(tile, view.eye);
                    let near = d < self.reach.near.min(max_near) && tile.near.is_some();
                    let meshes = [
                        if near { tile.near.as_ref() } else { None },
                        if !near && !shadow && d < self.reach.far { tile.far.as_ref() } else { None },
                        if !near && !shadow && !merged { tile.shell.as_ref() } else { None },
                    ];
                    for m in meshes.into_iter().flatten() {
                        push(m, &mut out);
                    }
                }
            }
        }
        out
    }

    pub fn draw(&self, gpu: &mut Gpu, view: &View, env: &Environment, stats: &mut Stats) {
        let chunks = self.visible_chunks(view, stats, f32::MAX);
        if !chunks.is_empty() {
            stats.calls += 1;
            let p = DrawParams { rim: 0.15, ..Default::default() };
            gpu.draw(&GpuMesh { chunks }, view, env, Mat4::IDENTITY, &p, false);
        }
    }

    /// Near trees into the shadow map (the light view culls them to the shadowed area)
    pub fn draw_shadow_casters(&self, gpu: &mut Gpu, light: &View, env: &Environment) {
        let mut st = Stats::default();
        let chunks = self.visible_chunks(light, &mut st, 600.0);
        if !chunks.is_empty() {
            gpu.draw(&GpuMesh { chunks }, light, env, Mat4::IDENTITY, &DrawParams::default(), false);
        }
    }
}

/// All trees of the tile whose lower corner is (x0, z0)
fn plant(t: &Terrain, land: &Land, x0: f32, z0: f32, density: f32) -> Vec<Tree> {
    let mut out = Vec::new();
    let fe = FIELD_ELEVATION;
    let seed = land.seed;
    let gi0 = ((x0 - t.origin.x) / SPACING).round() as i32;
    let gj0 = ((z0 - t.origin.y) / SPACING).round() as i32;
    let cells = (TILE_M / SPACING).round() as i32;
    let n = t.n - 1;
    let farmed = |i: usize, j: usize| land.farmed(i, j);
    // tests shared by every tree: not in a clear zone, the lake, on a road or in a house
    let free = |x: f32, z: f32, r: f32| land.clear_zone(t, x, z) < 0.02 && land.road_clearance(x, z) > r * 0.6 + 3.0 && land.house_clearance(x, z) > r * 0.7 + 1.5;
    let push = |x: f32, z: f32, kind: u8, sd: u32, out: &mut Vec<Tree>| {
        // kind 0 forest, 1 hedgerow, 2 lone / garden
        let h0 = t.height(x, z);
        let conifer_share = match kind {
            0 => (0.15 + smoothstep(fe + 40.0, fe + 380.0, h0) * 0.7 + (value2(x / 400.0, z / 400.0, seed ^ 0xC0) * 0.3)).clamp(0.0, 0.95),
            1 => 0.05,
            _ => 0.15,
        };
        let conifer = rnd(sd, 1) < conifer_share;
        let (u, v) = (rnd(sd, 2), rnd(sd, 3));
        let (h, r) = match (conifer, kind) {
            (true, _) => {
                let h = 14.0 + 9.0 * u;
                (h, h * (0.22 + 0.07 * v))
            }
            (false, 1) => {
                let h = 8.0 + 6.0 * u;
                (h, h * (0.34 + 0.08 * v))
            }
            (false, 2) => {
                let h = 10.0 + 9.0 * u;
                (h, h * (0.36 + 0.1 * v))
            }
            _ => {
                let h = 11.0 + 7.0 * u;
                (h, h * (0.34 + 0.08 * v))
            }
        };
        let tint = 0.82 + 0.3 * rnd(sd, 4);
        let col = if conifer {
            [0.10 * tint, 0.20 * tint, 0.11 * tint]
        } else {
            let w = rnd(sd, 5);
            let a = [0.19, 0.31, 0.12];
            let b = [0.29, 0.37, 0.14];
            [(a[0] + (b[0] - a[0]) * w) * tint, (a[1] + (b[1] - a[1]) * w) * tint, (a[2] + (b[2] - a[2]) * w) * tint]
        };
        let low = lod_height(t, x, z, 2).min(lod_height(t, x, z, 4)).min(h0);
        out.push(Tree { pos: Vec3::new(x, h0, z), low, h, r, conifer, col, far: kind != 0 && rnd(sd, 6) < 0.7, seed: sd });
    };
    for gj in gj0..gj0 + cells {
        for gi in gi0..gi0 + cells {
            let sd = (gi as u32).wrapping_mul(73_856_093) ^ (gj as u32).wrapping_mul(19_349_663) ^ seed;
            let pick = hash2(gi, gj, seed ^ 0x7EE5);
            let x = t.origin.x + (gi as f32 + 0.5 + (hash2(gi, gj, seed ^ 0xA1) - 0.5) * 0.85) * SPACING;
            let z = t.origin.y + (gj as f32 + 0.5 + (hash2(gi, gj, seed ^ 0xB2) - 0.5) * 0.85) * SPACING;
            if x < x0 || z < z0 || x >= x0 + TILE_M || z >= z0 + TILE_M {
                continue;
            }
            let h = t.height(x, z);
            let ny = t.normal(x, z).y;
            let f = land.forest(t, x, z, h, ny);
            if pick < f * 0.92 * density {
                if free(x, z, 6.0) {
                    push(x, z, 0, sd, &mut out);
                }
                continue;
            }
            // lone trees in the meadows and trees in village gardens
            let village = land.village(x, z);
            let lone = 0.004 + 0.02 * smoothstep(0.55, 0.8, value2(x / 300.0, z / 300.0, seed ^ 0x10E)) + 0.09 * village;
            if pick > 1.0 - lone * density && f < 0.05 && ny > 0.85 && h > t.water_level + 3.0 && h < 1200.0 {
                let (i, j) = (((x - t.origin.x) / t.cell) as usize, ((z - t.origin.y) / t.cell) as usize);
                if i < n && j < n && !farmed(i, j) && free(x, z, 6.0) {
                    push(x, z, 2, sd, &mut out);
                }
            }
        }
    }
    // hedgerows along some field edges
    let (ci0, cj0) = (((x0 - t.origin.x) / t.cell).round() as usize, ((z0 - t.origin.y) / t.cell).round() as usize);
    let cn = (TILE_M / t.cell).round() as usize;
    for j in cj0..(cj0 + cn).min(n - 1) {
        for i in ci0..(ci0 + cn).min(n - 1) {
            let a = land.fields.id(i, j);
            for (di, dj) in [(1usize, 0usize), (0, 1)] {
                let b = land.fields.id(i + di, j + dj);
                if a == b || !land.fields.hedge(a, b) || !(farmed(i, j) || farmed(i + di, j + dj)) {
                    continue;
                }
                // the shared edge, from p to q
                let p = Vec2::new(t.origin.x + (i + di) as f32 * t.cell, t.origin.y + (j + dj) as f32 * t.cell);
                let q = p + if di == 1 { Vec2::new(0.0, t.cell) } else { Vec2::new(t.cell, 0.0) };
                for k in 0..3u32 {
                    let sd = (i as u32).wrapping_mul(2_654_435_761) ^ (j as u32).wrapping_mul(40_503) ^ (k + di as u32 * 7) ^ seed;
                    if rnd(sd, 9) > 0.8 * density {
                        continue;
                    }
                    let u = (k as f32 + 0.2 + 0.6 * rnd(sd, 10)) / 3.0;
                    let side = (rnd(sd, 11) - 0.5) * 2.0;
                    let off = if di == 1 { Vec2::new(side, 0.0) } else { Vec2::new(0.0, side) };
                    let s = p + (q - p) * u + off;
                    let h = t.height(s.x, s.y);
                    if h > t.water_level + 2.0 && t.normal(s.x, s.y).y > 0.8 && free(s.x, s.y, 4.0) {
                        push(s.x, s.y, 1, sd, &mut out);
                    }
                }
            }
        }
    }
    out
}

fn ring(n: usize, rot: f32) -> impl Iterator<Item = Vec3> {
    (0..n).map(move |k| {
        let a = rot + k as f32 / n as f32 * std::f32::consts::TAU;
        Vec3::new(a.cos(), 0.0, a.sin())
    })
}

fn col(c: [f32; 3], f: f32, w: f32) -> [u8; 4] {
    sway(rgb([c[0] * f, c[1] * f, c[2] * f]), w)
}

/// Open cone (sides only) from a ring at `y0` of radius r to the apex at `y1`
#[allow(clippy::too_many_arguments)]
fn cone(m: &mut MeshBuilder, c: Vec3, y0: f32, y1: f32, r: f32, n: usize, rot: f32, color: [f32; 3], wiggle: u32) {
    let apex = Vec3::new(c.x, y1, c.z);
    let pts: Vec<Vec3> = ring(n, rot).enumerate().map(|(k, d)| {
        let jr = 0.88 + 0.24 * rnd(wiggle, 20 + k as u32);
        Vec3::new(c.x, y0 - 0.4 * rnd(wiggle, 40 + k as u32), c.z) + d * r * jr
    }).collect();
    let slope = r / (y1 - y0);
    for k in 0..n {
        let (a, b) = (pts[k], pts[(k + 1) % n]);
        let na = (Vec3::new(a.x - c.x, 0.0, a.z - c.z).normalize_or_zero() + Vec3::Y * slope).normalize();
        let nb = (Vec3::new(b.x - c.x, 0.0, b.z - c.z).normalize_or_zero() + Vec3::Y * slope).normalize();
        let nt = (na + nb).normalize();
        m.tri_smooth([(a, na, col(color, 0.72, 0.12)), (apex, nt, col(color, 1.15, 0.55)), (b, nb, col(color, 0.72, 0.12))]);
    }
}

/// Trunk as a 3-sided prism
fn trunk(m: &mut MeshBuilder, base: Vec3, top: f32, r: f32, rot: f32) {
    let c = rgb([0.27, 0.21, 0.15]);
    let pts: Vec<Vec3> = ring(3, rot).map(|d| d * r).collect();
    for k in 0..3 {
        let (a, b) = (pts[k], pts[(k + 1) % 3]);
        let lo_a = base + a - Vec3::Y * 1.5;
        let lo_b = base + b - Vec3::Y * 1.5;
        let hi_a = Vec3::new(base.x + a.x, top, base.z + a.z);
        let hi_b = Vec3::new(base.x + b.x, top, base.z + b.z);
        m.quad(lo_a, hi_a, hi_b, lo_b, c);
    }
}

/// Lumpy low-poly crown: bottom point, two staggered 5-rings, top point (20 triangles)
fn crown(m: &mut MeshBuilder, c: Vec3, r: f32, hv: f32, color: [f32; 3], sd: u32) {
    let rot = rnd(sd, 30) * std::f32::consts::TAU;
    let bot = c - Vec3::Y * hv;
    let top = c + Vec3::Y * hv * (0.9 + 0.2 * rnd(sd, 31));
    let ra: Vec<Vec3> = ring(5, rot).enumerate().map(|(k, d)| c + d * r * (0.85 + 0.25 * rnd(sd, 32 + k as u32)) - Vec3::Y * hv * 0.38).collect();
    let rb: Vec<Vec3> = ring(5, rot + 0.63).enumerate().map(|(k, d)| c + d * r * (0.78 + 0.22 * rnd(sd, 38 + k as u32)) + Vec3::Y * hv * 0.42).collect();
    let nrm = |p: Vec3| {
        let d = p - c;
        (Vec3::new(d.x / r, d.y / hv * 0.8, d.z / r) + Vec3::Y * 0.25).normalize_or(Vec3::Y)
    };
    let v = |p: Vec3, f: f32, w: f32| (p, nrm(p), col(color, f, w));
    for k in 0..5 {
        let (a0, a1) = (ra[k], ra[(k + 1) % 5]);
        let (b0, b1) = (rb[k], rb[(k + 1) % 5]);
        m.tri_smooth([v(bot, 0.62, 0.05), v(a0, 0.82, 0.2), v(a1, 0.82, 0.2)]);
        m.tri_smooth([v(a0, 0.82, 0.2), v(b0, 1.02, 0.4), v(a1, 0.82, 0.2)]);
        m.tri_smooth([v(a1, 0.82, 0.2), v(b0, 1.02, 0.4), v(b1, 1.02, 0.4)]);
        m.tri_smooth([v(b0, 1.02, 0.4), v(top, 1.14, 0.55), v(b1, 1.02, 0.4)]);
    }
}

fn near_mesh(trees: &[Tree]) -> MeshBuilder {
    let mut m = MeshBuilder::new();
    for (k, tr) in trees.iter().enumerate() {
        if k.is_multiple_of(400) {
            // spatially coherent chunks (trees are planted row by row) for culling
            m.begin_chunk();
        }
        let rot = rnd(tr.seed, 7) * std::f32::consts::TAU;
        let p = tr.pos;
        if tr.conifer {
            trunk(&mut m, p, p.y + tr.h * 0.3, 0.06 * tr.h * 0.5 + 0.12, rot);
            cone(&mut m, p, p.y + tr.h * 0.14, p.y + tr.h * 0.68, tr.r, 6, rot, tr.col, tr.seed);
            cone(&mut m, p, p.y + tr.h * 0.46, p.y + tr.h, tr.r * 0.68, 6, rot + 0.5, [tr.col[0] * 1.08, tr.col[1] * 1.08, tr.col[2] * 1.08], tr.seed ^ 0x55);
        } else {
            let hv = tr.h * 0.36;
            trunk(&mut m, p, p.y + tr.h * 0.5, 0.05 * tr.h * 0.5 + 0.12, rot);
            crown(&mut m, Vec3::new(p.x, p.y + tr.h - hv, p.z), tr.r, hv, tr.col, tr.seed);
        }
    }
    m
}

fn far_mesh(trees: &[Tree]) -> MeshBuilder {
    let mut m = MeshBuilder::new();
    for (k, tr) in trees.iter().filter(|t| t.far).enumerate() {
        if k.is_multiple_of(1500) {
            m.begin_chunk();
        }
        let rot = rnd(tr.seed, 7) * std::f32::consts::TAU;
        let base = Vec3::new(tr.pos.x, tr.low - 1.0, tr.pos.z);
        let r = tr.r * 1.3;
        let pts: Vec<Vec3> = ring(4, rot).map(|d| d * r).collect();
        let c = rgb(tr.col);
        let dark = rgb([tr.col[0] * 0.7, tr.col[1] * 0.7, tr.col[2] * 0.7]);
        let light = rgb([tr.col[0] * 1.12, tr.col[1] * 1.12, tr.col[2] * 1.12]);
        let top = base + Vec3::Y * (tr.h + 1.0);
        if tr.conifer {
            let y0 = base.y + 1.0 + tr.h * 0.1;
            for i in 0..4 {
                let (a, b) = (pts[i], pts[(i + 1) % 4]);
                let (pa, pb) = (Vec3::new(base.x + a.x, y0, base.z + a.z), Vec3::new(base.x + b.x, y0, base.z + b.z));
                let n = ((a + b).normalize() + Vec3::Y * 0.3).normalize();
                m.tri_smooth([(pa, n, dark), (top, n, light), (pb, n, dark)]);
            }
        } else {
            let mid = base.y + 1.0 + tr.h * 0.62;
            let bot = Vec3::new(base.x, base.y + tr.h * 0.25, base.z);
            for i in 0..4 {
                let (a, b) = (pts[i], pts[(i + 1) % 4]);
                let (pa, pb) = (Vec3::new(base.x + a.x, mid, base.z + a.z), Vec3::new(base.x + b.x, mid, base.z + b.z));
                let n = (a + b).normalize();
                m.tri_smooth([(pa, (n + Vec3::Y * 0.6).normalize(), c), (top, Vec3::Y, light), (pb, (n + Vec3::Y * 0.6).normalize(), c)]);
                m.tri_smooth([(pa, (n - Vec3::Y * 0.2).normalize(), c), (pb, (n - Vec3::Y * 0.2).normalize(), c), (bot, -Vec3::Y, dark)]);
            }
        }
    }
    m
}

/// Canopy height of the distant forest slab above the (LOD 1) ground
const CANOPY: f32 = 14.0;
/// Forest density that counts as "inside" the slab
const CANOPY_TH: f32 = 0.3;

/// Forest canopy slabs for every tile (tile order as `TreeLayer::tiles`): marching squares
/// on the forest density sampled every 50 m give crisp, smooth outlines; the top follows the
/// ground 14 m up with a mottled canopy colour, and dark skirts close the forest edges.
fn canopy_shells(t: &Terrain, land: &Land, ntiles: usize) -> Vec<MeshBuilder> {
    let step = 2usize;
    let g = (t.n - 1) / step + 1;
    let s = t.cell * step as f32;
    let mut dens = vec![0.0f32; g * g];
    std::thread::scope(|sc| {
        let rows = g.div_ceil(4);
        for (k, chunk) in dens.chunks_mut(rows * g).enumerate() {
            sc.spawn(move || {
                for (r, row) in chunk.chunks_mut(g).enumerate() {
                    let j = k * rows + r;
                    for (i, d) in row.iter_mut().enumerate() {
                        let (x, z) = (t.origin.x + i as f32 * s, t.origin.y + j as f32 * s);
                        *d = land.forest(t, x, z, t.grid((i * step) as isize, (j * step) as isize), t.normal(x, z).y);
                    }
                }
            });
        }
    });
    let per = (TILE_M / s).round() as usize;
    let mut out = Vec::with_capacity(ntiles * ntiles);
    for tz in 0..ntiles {
        for tx in 0..ntiles {
            let mut m = MeshBuilder::new();
            for j in tz * per..((tz + 1) * per).min(g - 1) {
                for i in tx * per..((tx + 1) * per).min(g - 1) {
                    shell_cell(&mut m, t, &dens, g, s, i, j);
                }
            }
            out.push(m);
        }
    }
    out
}

fn shell_cell(m: &mut MeshBuilder, t: &Terrain, dens: &[f32], g: usize, s: f32, i: usize, j: usize) {
    // corners counter-clockwise seen from above: (i,j) (i,j+1) (i+1,j+1) (i+1,j)
    let corners = [(i, j), (i, j + 1), (i + 1, j + 1), (i + 1, j)];
    let val: [f32; 4] = corners.map(|(a, b)| dens[b * g + a]);
    if val.iter().all(|&v| v < CANOPY_TH) {
        return;
    }
    let pos = |(a, b): (usize, usize)| Vec2::new(t.origin.x + a as f32 * s, t.origin.y + b as f32 * s);
    // polygon of the inside part: corners inside plus the crossing points on the cell edges
    let mut poly: Vec<(Vec2, bool)> = Vec::with_capacity(8);
    for k in 0..4 {
        let (va, vb) = (val[k], val[(k + 1) % 4]);
        let (pa, pb) = (pos(corners[k]), pos(corners[(k + 1) % 4]));
        if va >= CANOPY_TH {
            poly.push((pa, false));
        }
        if (va >= CANOPY_TH) != (vb >= CANOPY_TH) {
            let f = ((CANOPY_TH - va) / (vb - va)).clamp(0.02, 0.98);
            poly.push((pa + (pb - pa) * f, true));
        }
    }
    if poly.len() < 3 {
        return;
    }
    // lumpy top: crowns of uneven height
    let top = |p: Vec2| Vec3::new(p.x, lod_height(t, p.x, p.y, 2) + CANOPY + 4.0 * value2(p.x / 38.0, p.y / 38.0, 0xC9), p.y);
    let color = |p: Vec2, f: f32| {
        let v = value2(p.x / 70.0, p.y / 70.0, 0xCA) * 0.5 + 0.5;
        let w = value2(p.x / 400.0, p.y / 400.0, 0xCB) * 0.5 + 0.5;
        let c = [0.13 + 0.06 * w, 0.23 + 0.05 * w, 0.11 + 0.02 * w];
        let k = (0.72 + 0.5 * v) * f;
        rgb([c[0] * k, c[1] * k, c[2] * k])
    };
    let vert = |p: Vec2, edge: bool| {
        let n = (t.normal(p.x, p.y) + Vec3::Y * 0.6).normalize();
        (top(p), n, color(p, if edge { 0.85 } else { 1.0 }))
    };
    let v0 = vert(poly[0].0, poly[0].1);
    for k in 1..poly.len() - 1 {
        m.tri_smooth([v0, vert(poly[k + 1].0, poly[k + 1].1), vert(poly[k].0, poly[k].1)]);
    }
    // skirts along the outline (consecutive crossing points)
    for k in 0..poly.len() {
        let (a, b) = (poly[k], poly[(k + 1) % poly.len()]);
        if !(a.1 && b.1) {
            continue;
        }
        let (ta, tb) = (top(a.0), top(b.0));
        let (ba, bb) = (Vec3::new(ta.x, ta.y - CANOPY - 3.0, ta.z), Vec3::new(tb.x, tb.y - CANOPY - 3.0, tb.z));
        let d = tb - ta;
        let n = Vec3::new(d.z, 0.0, -d.x).normalize_or_zero();
        let (ct, cb) = (color(a.0, 0.9), color(a.0, 0.72));
        m.tri_smooth([(ta, n, ct), (ba, n, cb), (bb, n, cb)]);
        m.tri_smooth([(ta, n, ct), (bb, n, cb), (tb, n, ct)]);
    }
}
