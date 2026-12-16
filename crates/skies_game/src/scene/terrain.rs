//! Terrain rendering: painted low-poly ground in 1 km tiles with four distance LODs (the two
//! finest built on demand around the camera), the lake surface, and a coarse, heavily fogged
//! ring of distant landscape from `Terrain::natural` out to 60 km so there is no world edge.
use super::land::{mix3, Land};
use super::Stats;
use crate::render::gpu::{DrawParams, Environment, Gpu, GpuChunk, GpuMesh, View};
use crate::render::mesh::{rgb, rgba, shade, MeshBuilder, MeshChunk, Vertex};
use macroquad::math::{Mat4, Vec3};
use skies_core::noise::value2;
use skies_core::terrain::Terrain;

/// Terrain tile size in grid cells (40 * 25 m = 1 km)
pub const TILE: usize = 40;
/// LOD steps in grid cells and the distance (m) up to which each is used
pub const LOD_STEP: [usize; 4] = [1, 2, 4, 8];
const LOD_DIST: [f32; 3] = [3000.0, 8000.0, 14000.0];
/// Lazily built fine LODs: build below the first distance, free beyond the second
const LAZY: [(f32, f32); 2] = [(3400.0, 4600.0), (8500.0, 10000.0)];

/// Ground colour per terrain cell, with box-filtered mips for the coarse LODs
pub struct GroundColors {
    /// mips[l] has (n >> l)^2 entries
    mips: Vec<Vec<[f32; 3]>>,
    /// hard[l]: the LOD cell is plain field (flat colour, crisp edges)
    hard: Vec<Vec<bool>>,
    n: usize,
}

impl GroundColors {
    pub fn build(t: &Terrain, land: &Land) -> GroundColors {
        let n = t.n - 1;
        let mut base = vec![([0.0f32; 3], false); n * n];
        let threads = 4;
        let rows_per = n.div_ceil(threads);
        std::thread::scope(|s| {
            for (k, chunk) in base.chunks_mut(rows_per * n).enumerate() {
                s.spawn(move || {
                    for (r, row) in chunk.chunks_mut(n).enumerate() {
                        let j = k * rows_per + r;
                        for (i, out) in row.iter_mut().enumerate() {
                            let h00 = t.grid(i as isize, j as isize);
                            let h10 = t.grid(i as isize + 1, j as isize);
                            let h01 = t.grid(i as isize, j as isize + 1);
                            let h11 = t.grid(i as isize + 1, j as isize + 1);
                            let dhdx = ((h10 + h11) - (h00 + h01)) / (2.0 * t.cell);
                            let dhdz = ((h01 + h11) - (h00 + h10)) / (2.0 * t.cell);
                            let ny = 1.0 / (1.0 + dhdx * dhdx + dhdz * dhdz).sqrt();
                            let x = t.origin.x + (i as f32 + 0.5) * t.cell;
                            let z = t.origin.y + (j as f32 + 0.5) * t.cell;
                            let h = (h00 + h10 + h01 + h11) * 0.25;
                            *out = land.ground_color(t, i, j, x, z, h, ny);
                        }
                    }
                });
            }
        });
        let mut mips = vec![base.iter().map(|b| b.0).collect::<Vec<_>>()];
        let mut hard = vec![base.iter().map(|b| b.1).collect::<Vec<_>>()];
        let mut m = n;
        for _ in 1..4 {
            let prev = hard.last().unwrap();
            let h = m / 2;
            // mostly plain field: drawn flat with one child's colour (crisp, slightly stepped)
            let next: Vec<bool> = (0..h * h).map(|k| (k % h, k / h)).map(|(i, j)| [(0, 0), (1, 0), (0, 1), (1, 1)].iter().filter(|&&(di, dj)| prev[(j * 2 + dj) * m + i * 2 + di]).count() >= 3).collect();
            hard.push(next);
            m = h;
        }
        let mut m = n;
        for _ in 1..4 {
            let prev = mips.last().unwrap();
            let h = m / 2;
            let mut next = vec![[0.0f32; 3]; h * h];
            for j in 0..h {
                for i in 0..h {
                    let mut c = [0.0f32; 3];
                    for (di, dj) in [(0, 0), (1, 0), (0, 1), (1, 1)] {
                        let p = prev[(j * 2 + dj) * m + i * 2 + di];
                        c = [c[0] + p[0] * 0.25, c[1] + p[1] * 0.25, c[2] + p[2] * 0.25];
                    }
                    next[j * h + i] = c;
                }
            }
            mips.push(next);
            m = h;
        }
        GroundColors { mips, hard, n }
    }

    /// The LOD cell at grid vertex (i, j) is plain field
    pub fn hard(&self, l: usize, i: usize, j: usize) -> bool {
        let m = self.n >> l;
        let (ci, cj) = ((i >> l).min(m - 1), (j >> l).min(m - 1));
        self.hard[l][cj * m + ci]
    }

    /// Colour of the LOD cell whose lower corner is grid vertex (i, j) at LOD level `l`
    pub fn at(&self, l: usize, i: usize, j: usize) -> [f32; 3] {
        let m = self.n >> l;
        let (ci, cj) = ((i >> l).min(m - 1), (j >> l).min(m - 1));
        self.mips[l][cj * m + ci]
    }

    /// Smooth colour at grid vertex (i, j) for LOD level `l`: mean of the 4 cells around it
    pub fn vertex(&self, l: usize, i: usize, j: usize) -> [f32; 3] {
        let s = 1usize << l;
        let (ia, ja) = (i.saturating_sub(s), j.saturating_sub(s));
        let c = [self.at(l, ia, ja), self.at(l, i, ja), self.at(l, ia, j), self.at(l, i, j)];
        let mut o = [0.0f32; 3];
        for k in c {
            o = [o[0] + k[0] * 0.25, o[1] + k[1] * 0.25, o[2] + k[2] * 0.25];
        }
        o
    }
}

/// Height of the triangulated LOD surface with vertex spacing `step` cells
pub fn lod_height(t: &Terrain, x: f32, z: f32, step: usize) -> f32 {
    let s = step as f32 * t.cell;
    let m = ((t.n - 1) / step) as f32;
    let gx = ((x - t.origin.x) / s).clamp(0.0, m - 1e-3);
    let gz = ((z - t.origin.y) / s).clamp(0.0, m - 1e-3);
    let (i, j) = (gx.floor(), gz.floor());
    let (fx, fz) = (gx - i, gz - j);
    let st = step as isize;
    let (i, j) = (i as isize * st, j as isize * st);
    let h00 = t.grid(i, j);
    let h10 = t.grid(i + st, j);
    let h01 = t.grid(i, j + st);
    let h11 = t.grid(i + st, j + st);
    if fx >= fz {
        h00 + (h10 - h00) * fx + (h11 - h10) * fz
    } else {
        h00 + (h11 - h01) * fx + (h01 - h00) * fz
    }
}

/// Highest of the near LOD surfaces: decals (roads) placed at this height are never buried
/// whichever LOD the terrain under them is drawn with
pub fn decal_height(t: &Terrain, x: f32, z: f32) -> f32 {
    lod_height(t, x, z, 1).max(lod_height(t, x, z, 2)).max(lod_height(t, x, z, 4))
}

fn tile_mesh(t: &Terrain, colors: &GroundColors, tx: usize, tz: usize, lod: usize) -> MeshBuilder {
    let step = LOD_STEP[lod];
    let mut m = MeshBuilder::new();
    let i0 = tx * TILE;
    let j0 = tz * TILE;
    let i1 = (i0 + TILE).min(t.n - 1);
    let j1 = (j0 + TILE).min(t.n - 1);
    let v = |i: usize, j: usize| Vec3::new(t.origin.x + i as f32 * t.cell, t.grid(i as isize, j as isize), t.origin.y + j as f32 * t.cell);
    let mut j = j0;
    while j < j1 {
        let jn = (j + step).min(j1);
        let mut i = i0;
        while i < i1 {
            let inx = (i + step).min(i1);
            // plain field cells: flat colour (crisp edges) with a gentle in-field gradient
            let flat = (lod <= 1 && colors.hard(lod, i, j)).then(|| colors.at(0, i + step / 2, j + step / 2));
            let col = |i: usize, j: usize| match flat {
                Some(c) => {
                    let p = v(i, j);
                    rgb(shade(c, 0.95 + 0.1 * (value2(p.x / 140.0, p.z / 140.0, 31) * 0.5 + 0.5)))
                }
                None => rgb(colors.vertex(lod, i, j)),
            };
            let a = (v(i, j), col(i, j));
            let b = (v(inx, j), col(inx, j));
            let c = (v(inx, jn), col(inx, jn));
            let d = (v(i, jn), col(i, jn));
            // diagonal a-c, matching Terrain::height; counter-clockwise seen from above.
            // Faceted lighting (face normals), smooth colours.
            for tri in [[a, c, b], [a, d, c]] {
                let n = (tri[1].0 - tri[0].0).cross(tri[2].0 - tri[0].0).normalize_or_zero();
                m.tri_smooth([(tri[0].0, n, tri[0].1), (tri[1].0, n, tri[1].1), (tri[2].0, n, tri[2].1)]);
            }
            i = inx;
        }
        j = jn;
    }
    // skirts hide cracks between neighbouring LODs
    let skirt = 10.0 + 12.0 * step as f32;
    let mut edge = |p: Vec3, q: Vec3, ci: usize, cj: usize| {
        let (pd, qd) = (p - Vec3::Y * skirt, q - Vec3::Y * skirt);
        let col = rgb(shade(colors.at(lod, ci, cj), 0.85));
        m.quad(p, q, qd, pd, col);
    };
    let mut i = i0;
    while i < i1 {
        let inx = (i + step).min(i1);
        edge(v(i, j0), v(inx, j0), i, j0);
        edge(v(inx, j1), v(i, j1), i, j1.saturating_sub(1));
        i = inx;
    }
    let mut j = j0;
    while j < j1 {
        let jn = (j + step).min(j1);
        edge(v(i0, jn), v(i0, j), i0, j);
        edge(v(i1, j), v(i1, jn), i1.saturating_sub(1), j);
        j = jn;
    }
    m
}

pub struct TerrainTile {
    pub min: Vec3,
    pub max: Vec3,
    /// Meshes per LOD (finest first); the two finest are built on demand
    pub lods: [Option<GpuMesh>; 4],
}

pub struct TerrainLayer {
    pub tiles: Vec<TerrainTile>,
    ntiles: usize,
    pub colors: GroundColors,
    pub far: GpuMesh,
    pub water: Option<GpuMesh>,
    primed: bool,
}

impl TerrainLayer {
    pub fn build(t: &Terrain, land: &Land, gpu: &mut Gpu) -> TerrainLayer {
        let colors = GroundColors::build(t, land);
        let ntiles = (t.n - 1).div_ceil(TILE);
        let mut tiles = Vec::new();
        for tz in 0..ntiles {
            for tx in 0..ntiles {
                let i0 = tx * TILE;
                let j0 = tz * TILE;
                let i1 = (i0 + TILE).min(t.n - 1);
                let j1 = (j0 + TILE).min(t.n - 1);
                let mut hmin = f32::MAX;
                let mut hmax = f32::MIN;
                for j in j0..=j1 {
                    for i in i0..=i1 {
                        let h = t.grid(i as isize, j as isize);
                        hmin = hmin.min(h);
                        hmax = hmax.max(h);
                    }
                }
                let min = Vec3::new(t.origin.x + i0 as f32 * t.cell, hmin - 110.0, t.origin.y + j0 as f32 * t.cell);
                let max = Vec3::new(t.origin.x + i1 as f32 * t.cell, hmax, t.origin.y + j1 as f32 * t.cell);
                let mut lods: [Option<GpuMesh>; 4] = [None, None, None, None];
                for (l, lod) in lods.iter_mut().enumerate().skip(2) {
                    *lod = Some(gpu.upload(&tile_mesh(t, &colors, tx, tz, l)));
                }
                tiles.push(TerrainTile { min, max, lods });
            }
        }
        let far = gpu.upload(&far_ring(t, land));
        let water = Some(gpu.upload(&water_mesh(t)));
        TerrainLayer { tiles, ntiles, colors, far, water, primed: false }
    }

    /// Build / free the fine LODs around the camera. The first call (or a camera jump)
    /// builds everything needed at once; afterwards a few meshes per frame.
    pub fn update(&mut self, gpu: &mut Gpu, t: &Terrain, eye: Vec3, jumped: bool) {
        let mut todo: Vec<(f32, usize, usize)> = Vec::new();
        for (k, tile) in self.tiles.iter_mut().enumerate() {
            let d = eye.clamp(tile.min, tile.max).distance(eye);
            for (l, &(build, free)) in LAZY.iter().enumerate() {
                if tile.lods[l].is_some() && d > free {
                    gpu.free(tile.lods[l].take().unwrap());
                } else if tile.lods[l].is_none() && d < build {
                    todo.push((d, k, l));
                }
            }
        }
        todo.sort_by(|a, b| a.0.total_cmp(&b.0));
        let budget = if !self.primed || jumped { usize::MAX } else { 4 };
        self.primed = true;
        for &(_, k, l) in todo.iter().take(budget) {
            let (tx, tz) = (k % self.ntiles, k / self.ntiles);
            self.tiles[k].lods[l] = Some(gpu.upload(&tile_mesh(t, &self.colors, tx, tz, l)));
        }
    }

    pub fn draw(&self, gpu: &mut Gpu, view: &View, env: &Environment, stats: &mut Stats) {
        let ground = DrawParams { cast_shadow: false, ..Default::default() };
        let mut vis: Vec<(f32, usize)> = Vec::new();
        for (i, t) in self.tiles.iter().enumerate() {
            if view.aabb_visible(t.min, t.max) {
                vis.push((view.eye.clamp(t.min, t.max).distance(view.eye), i));
            }
        }
        // front to back (early depth rejection), all tiles in one draw (one uniform upload)
        vis.sort_by(|a, b| a.0.total_cmp(&b.0));
        let mut chunks = Vec::with_capacity(vis.len());
        for (d, i) in vis {
            let t = &self.tiles[i];
            let want = LOD_DIST.iter().position(|&ld| d < ld).unwrap_or(3);
            if let Some(m) = (want..4).chain((0..want).rev()).find_map(|l| t.lods[l].as_ref()) {
                for c in &m.chunks {
                    stats.add(c.count);
                    chunks.push(GpuChunk { vb: c.vb, ib: c.ib, count: c.count, min: c.min, max: c.max });
                }
            }
        }
        if !chunks.is_empty() {
            stats.calls += 1;
            gpu.draw(&GpuMesh { chunks }, view, env, Mat4::IDENTITY, &ground, false);
        }
        let far = DrawParams { cast_shadow: false, receive_shadow: false, ..Default::default() };
        stats.draw_mesh(gpu, &self.far, view, env, &far);
    }
}

/// Distant landscape: square bands of growing cell size around the height grid, each with a
/// skirt on its inner edge so the T-junctions between bands never open a crack.
fn far_ring(t: &Terrain, land: &Land) -> MeshBuilder {
    let mut m = MeshBuilder::new();
    let half = (t.n - 1) as f32 * t.cell * 0.5;
    let bands = [(half, half + 4000.0, 250.0f32), (half + 4000.0, half + 12_000.0, 500.0), (half + 12_000.0, half + 24_000.0, 1000.0), (half + 24_000.0, half + 48_000.0, 2000.0)];
    for (a, b, s) in bands {
        m.begin_chunk();
        let k = (2.0 * b / s).round() as usize;
        let mut h = vec![0.0f32; (k + 1) * (k + 1)];
        for j in 0..=k {
            for i in 0..=k {
                let (x, z) = (-b + i as f32 * s, -b + j as f32 * s);
                // the same relief as the physics (home terrain blending into the planet's own),
                // bent onto the sphere by the shader; beyond it the planet mesh takes over
                let e = skies_core::planet::elevation(t, skies_core::planet::dir_of_map(x as f64, z as f64));
                h[j * (k + 1) + i] = e.ground.max(skies_core::planet::SEA_LEVEL + 2.0);
            }
        }
        let p = |i: usize, j: usize| Vec3::new(-b + i as f32 * s, h[j * (k + 1) + i], -b + j as f32 * s);
        let mut cols = vec![[0u8; 4]; (k + 1) * (k + 1)];
        for j in 0..=k {
            for i in 0..=k {
                let (il, ir, jl, jr) = (i.saturating_sub(1), (i + 1).min(k), j.saturating_sub(1), (j + 1).min(k));
                let dx = (p(ir, j).y - p(il, j).y) / ((ir - il) as f32 * s);
                let dz = (p(i, jr).y - p(i, jl).y) / ((jr - jl) as f32 * s);
                let ny = 1.0 / (1.0 + dx * dx + dz * dz).sqrt();
                cols[j * (k + 1) + i] = rgb(far_color(t, land, p(i, j), ny));
            }
        }
        let inside = |x0: f32, z0: f32| x0 >= -a - 1.0 && x0 + s <= a + 1.0 && z0 >= -a - 1.0 && z0 + s <= a + 1.0;
        for j in 0..k {
            for i in 0..k {
                let (x0, z0) = (-b + i as f32 * s, -b + j as f32 * s);
                if inside(x0, z0) {
                    continue;
                }
                let v = |i: usize, j: usize| (p(i, j), cols[j * (k + 1) + i]);
                let (v00, v10, v11, v01) = (v(i, j), v(i + 1, j), v(i + 1, j + 1), v(i, j + 1));
                // faceted lighting, smooth per-vertex colours (no blocky cells)
                for tri in [[v00, v11, v10], [v00, v01, v11]] {
                    let n = (tri[1].0 - tri[0].0).cross(tri[2].0 - tri[0].0).normalize_or_zero();
                    m.tri_smooth([(tri[0].0, n, tri[0].1), (tri[1].0, n, tri[1].1), (tri[2].0, n, tri[2].1)]);
                }
            }
        }
        // inner skirt
        let ia = ((b - a) / s).round() as usize;
        let ib = k - ia;
        let drop = 30.0 + s * 0.08;
        let mut skirt = |p0: Vec3, p1: Vec3| {
            let col = rgb(shade(far_color(t, land, (p0 + p1) * 0.5, 1.0), 0.85));
            m.quad(p0, p1, p1 - Vec3::Y * drop, p0 - Vec3::Y * drop, col);
        };
        for q in ia..ib {
            skirt(p(q, ia), p(q + 1, ia));
            skirt(p(q + 1, ib), p(q, ib));
            skirt(p(ia, q + 1), p(ia, q));
            skirt(p(ib, q), p(ib, q + 1));
        }
    }
    m
}

fn far_color(t: &Terrain, land: &Land, p: Vec3, ny: f32) -> [f32; 3] {
    let n = t.n - 1;
    // outside the grid the field pattern repeats instead of smearing the edge cells
    let i = (((p.x - t.origin.x) / t.cell).floor() as i64).rem_euclid(n as i64) as usize;
    let j = (((p.z - t.origin.y) / t.cell).floor() as i64).rem_euclid(n as i64) as usize;
    let c = land.ground_color(t, i, j, p.x, p.z, p.y, ny).0;
    // coarse facets would look too contrasty: soften towards the average landscape tone
    mix3(c, [0.34, 0.42, 0.26], 0.15)
}

fn water_mesh(t: &Terrain) -> MeshBuilder {
    let mut m = MeshBuilder::new();
    let deep = [0.13, 0.36, 0.48];
    let lc = t.lake_center;
    let r = t.lake_radius * 1.35;
    let step = 2usize;
    let gi = |x: f32| ((x - t.origin.x) / t.cell) as usize;
    let gj = |z: f32| ((z - t.origin.y) / t.cell) as usize;
    let (ia, ib) = (gi(lc.x - r.x) / step * step, gi(lc.x + r.x));
    let (ja, jb) = (gj(lc.y - r.y) / step * step, gj(lc.y + r.y));
    let level = t.water_level;
    let mut ch = MeshChunk { min: Vec3::splat(f32::MAX), max: Vec3::splat(f32::MIN), ..Default::default() };
    let w = (ib - ia) / step + 1;
    let h = (jb - ja) / step + 1;
    for jj in 0..h {
        for ii in 0..w {
            let (i, j) = (ia + ii * step, ja + jj * step);
            let p = Vec3::new(t.origin.x + i as f32 * t.cell, level, t.origin.y + j as f32 * t.cell);
            let depth = level - t.grid(i as isize, j as isize);
            ch.vertices.push(Vertex { pos: p.to_array(), normal: [0.0, 1.0, 0.0], color: rgba(deep, (depth / 4.0).clamp(0.0, 1.0)) });
            ch.min = ch.min.min(p);
            ch.max = ch.max.max(p);
        }
    }
    for jj in 0..h - 1 {
        for ii in 0..w - 1 {
            let wet = [(0, 0), (1, 0), (0, 1), (1, 1)].iter().any(|(di, dj)| {
                let (i, j) = (ia + (ii + di) * step, ja + (jj + dj) * step);
                t.grid(i as isize, j as isize) < level + 0.3
            });
            if !wet {
                continue;
            }
            let i0 = (jj * w + ii) as u16;
            let (i1, i2, i3) = (i0 + 1, i0 + w as u16, i0 + w as u16 + 1);
            ch.indices.extend_from_slice(&[i0, i3, i1, i0, i2, i3]);
        }
    }
    m.chunks.push(ch);
    m
}
