//! The static world: painted low-poly terrain in distance-LOD tiles, the lake, the runway,
//! sky dome, and the lighting / fog / colour-grade environment.
use crate::render::gpu::{DrawParams, Environment, Gpu, GpuMesh, View};
use crate::render::mesh::{mix, rgb, rgba, shade, MeshBuilder, MeshChunk, Vertex};
use crate::render::post::Grade;
use macroquad::math::{Mat4, Vec3};
use skies_core::noise::{fbm, value2};
use skies_core::terrain::Terrain;

/// Terrain tile size in grid cells (40 * 25 m = 1 km)
const TILE: usize = 40;
/// LOD steps in grid cells and the distance (m) up to which each is used
const LOD_STEP: [usize; 4] = [1, 2, 4, 8];
const LOD_DIST: [f32; 3] = [2500.0, 5500.0, 11000.0];

pub struct TerrainTile {
    pub min: Vec3,
    pub max: Vec3,
    /// Meshes per LOD (finest first); fine LODs only exist near the airfield
    pub lods: [Option<GpuMesh>; 4],
}

pub struct Scene {
    pub tiles: Vec<TerrainTile>,
    pub runway: GpuMesh,
    pub water: Option<GpuMesh>,
    pub sky: GpuMesh,
    pub env: Environment,
    pub sky_top: [f32; 3],
    pub sky_horizon: [f32; 3],
    pub water_shallow: [f32; 3],
    pub grade: Grade,
}

fn smoothstep(e0: f32, e1: f32, x: f32) -> f32 {
    let t = ((x - e0) / (e1 - e0)).clamp(0.0, 1.0);
    t * t * (3.0 - 2.0 * t)
}

/// Ground colour at a point (flat-shaded per triangle)
pub fn ground_color(t: &Terrain, x: f32, y: f32, z: f32, ny: f32) -> [f32; 3] {
    let grass_a = [0.46, 0.66, 0.30];
    let grass_b = [0.58, 0.72, 0.34];
    let forest = [0.24, 0.44, 0.24];
    let rock = [0.56, 0.53, 0.50];
    let snow = [0.95, 0.96, 1.0];
    let sand = [0.86, 0.80, 0.62];
    let n1 = fbm(x / 420.0, z / 420.0, 3, 11) * 0.5 + 0.5;
    let mut c = mix(grass_a, grass_b, n1);
    // farmland patchwork in the valley
    let valley = 1.0 - smoothstep(t.airfield.elevation + 25.0, t.airfield.elevation + 90.0, y);
    if valley > 0.0 {
        let fx = (x / 210.0).floor();
        let fz = (z / 160.0).floor();
        let h = value2(fx * 1.7 + 0.3, fz * 1.3 + 0.7, 5) * 0.5 + 0.5;
        let field = if h < 0.25 {
            [0.82, 0.74, 0.40]
        } else if h < 0.45 {
            [0.62, 0.74, 0.32]
        } else if h < 0.55 {
            [0.66, 0.52, 0.36]
        } else {
            c
        };
        c = mix(c, field, valley * 0.85);
    }
    // forests on the hills
    let f = fbm(x / 650.0 + 9.0, z / 650.0, 4, 23);
    let forest_amt = smoothstep(0.05, 0.25, f) * smoothstep(t.airfield.elevation + 15.0, t.airfield.elevation + 80.0, y) * (1.0 - smoothstep(1300.0, 1600.0, y));
    c = mix(c, forest, forest_amt);
    // rock on steep slopes and high up
    let steep = 1.0 - smoothstep(0.62, 0.86, ny);
    let high = smoothstep(1100.0, 1500.0, y);
    c = mix(c, rock, steep.max(high * 0.8));
    // snow caps
    let sn = smoothstep(1650.0, 1900.0, y + value2(x / 300.0, z / 300.0, 3) * 120.0) * smoothstep(0.45, 0.75, ny);
    c = mix(c, snow, sn);
    // beaches
    if y < t.water_level + 3.0 {
        c = mix(c, sand, smoothstep(t.water_level + 3.0, t.water_level + 0.5, y));
    }
    let speck = value2(x / 31.0, z / 31.0, 77) * 0.04;
    shade(c, 1.0 + speck)
}

fn tile_mesh(t: &Terrain, tx: usize, tz: usize, step: usize) -> MeshBuilder {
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
            let a = v(i, j);
            let b = v(inx, j);
            let c = v(inx, jn);
            let d = v(i, jn);
            // diagonal a-c, matching Terrain::height; counter-clockwise seen from above
            for tri in [[a, c, b], [a, d, c]] {
                let n = (tri[1] - tri[0]).cross(tri[2] - tri[0]).normalize_or_zero();
                let ctr = (tri[0] + tri[1] + tri[2]) / 3.0;
                let col = rgb(ground_color(t, ctr.x, ctr.y, ctr.z, n.y));
                m.tri_n(tri[0], tri[1], tri[2], n, col);
            }
            i = inx;
        }
        j = jn;
    }
    // skirts hide cracks between neighbouring LODs
    let skirt = 12.0 * step as f32;
    let edge_col = rgb(shade([0.42, 0.55, 0.30], 0.8));
    let mut edge = |p: Vec3, q: Vec3| {
        let (pd, qd) = (p - Vec3::Y * skirt, q - Vec3::Y * skirt);
        m.quad(p, q, qd, pd, edge_col);
    };
    let mut i = i0;
    while i < i1 {
        let inx = (i + step).min(i1);
        edge(v(i, j0), v(inx, j0));
        edge(v(inx, j1), v(i, j1));
        i = inx;
    }
    let mut j = j0;
    while j < j1 {
        let jn = (j + step).min(j1);
        edge(v(i0, jn), v(i0, j));
        edge(v(i1, j), v(i1, jn));
        j = jn;
    }
    m
}

fn water_mesh(t: &Terrain) -> MeshBuilder {
    let mut m = MeshBuilder::new();
    let deep = [0.16, 0.42, 0.56];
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

fn runway_mesh(t: &Terrain) -> MeshBuilder {
    let mut m = MeshBuilder::new();
    let af = &t.airfield;
    let y = af.elevation;
    let asphalt = rgb([0.30, 0.31, 0.33]);
    let taxi = rgb([0.36, 0.36, 0.37]);
    let white = rgb([0.93, 0.93, 0.90]);
    let rw = &af.runway;
    let d = rw.dir();
    let r = rw.right();
    let quad_at = |m: &mut MeshBuilder, c: Vec3, along: f32, across: f32, col: [u8; 4], lift: f32| {
        let a = c + d * along * 0.5;
        let b = c - d * along * 0.5;
        let w = r * across * 0.5;
        let up = Vec3::Y * lift;
        // counter-clockwise from above
        m.quad(b - w + up, b + w + up, a + w + up, a - w + up, col);
    };
    let c = Vec3::new(rw.center.x, y, rw.center.z);
    quad_at(&mut m, c, rw.length, rw.width, asphalt, 0.0);
    // centre line dashes
    let mut s = -rw.length * 0.5 + 120.0;
    while s < rw.length * 0.5 - 120.0 {
        quad_at(&mut m, c + d * (s + 15.0), 30.0, 0.9, white, 0.02);
        s += 50.0;
    }
    for tw in &af.taxiways {
        let a = Vec3::new(tw.a.x, y, tw.a.y);
        let b = Vec3::new(tw.b.x, y, tw.b.y);
        let dd = (b - a).normalize_or_zero();
        let rr = Vec3::new(-dd.z, 0.0, dd.x) * tw.width * 0.5;
        let ext = dd * tw.width * 0.5;
        let (a, b) = (a - ext, b + ext);
        m.quad(a - rr + Vec3::Y * -0.01, a + rr - Vec3::Y * 0.01, b + rr - Vec3::Y * 0.01, b - rr - Vec3::Y * 0.01, taxi);
    }
    let (lo, hi) = af.apron;
    m.quad(Vec3::new(lo.x, y - 0.01, lo.y), Vec3::new(lo.x, y - 0.01, hi.y), Vec3::new(hi.x, y - 0.01, hi.y), Vec3::new(hi.x, y - 0.01, lo.y), taxi);
    m
}

fn sky_dome() -> MeshBuilder {
    let mut m = MeshBuilder::new();
    let rings = 12;
    let segs = 24;
    let r = 1000.0;
    for i in 0..rings {
        let p0 = -0.6 + i as f32 / rings as f32 * (std::f32::consts::FRAC_PI_2 + 0.6);
        let p1 = -0.6 + (i + 1) as f32 / rings as f32 * (std::f32::consts::FRAC_PI_2 + 0.6);
        for j in 0..segs {
            let t0 = j as f32 / segs as f32 * std::f32::consts::TAU;
            let t1 = (j + 1) as f32 / segs as f32 * std::f32::consts::TAU;
            let pt = |p: f32, t: f32| Vec3::new(p.cos() * t.cos(), p.sin(), p.cos() * t.sin()) * r;
            let v = [pt(p0, t0), pt(p0, t1), pt(p1, t1), pt(p1, t0)];
            let c = [255u8; 4];
            m.tri_smooth([(v[0], Vec3::Y, c), (v[1], Vec3::Y, c), (v[2], Vec3::Y, c)]);
            m.tri_smooth([(v[0], Vec3::Y, c), (v[2], Vec3::Y, c), (v[3], Vec3::Y, c)]);
        }
    }
    let cap = Vec3::new(0.0, -r, 0.0);
    for j in 0..segs {
        let t0 = j as f32 / segs as f32 * std::f32::consts::TAU;
        let t1 = (j + 1) as f32 / segs as f32 * std::f32::consts::TAU;
        let p = -0.6f32;
        let a = Vec3::new(p.cos() * t0.cos(), p.sin(), p.cos() * t0.sin()) * r;
        let b = Vec3::new(p.cos() * t1.cos(), p.sin(), p.cos() * t1.sin()) * r;
        m.tri_smooth([(a, Vec3::Y, [255; 4]), (cap, Vec3::Y, [255; 4]), (b, Vec3::Y, [255; 4])]);
    }
    m
}

impl Scene {
    pub fn build(t: &Terrain, gpu: &mut Gpu) -> Scene {
        let ntiles = (t.n - 1).div_ceil(TILE);
        let field = Vec3::new(0.0, t.airfield.elevation, 0.0);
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
                let min = Vec3::new(t.origin.x + i0 as f32 * t.cell, hmin - 100.0, t.origin.y + j0 as f32 * t.cell);
                let max = Vec3::new(t.origin.x + i1 as f32 * t.cell, hmax, t.origin.y + j1 as f32 * t.cell);
                let d = field.clamp(min, max).distance(field);
                let mut lods: [Option<GpuMesh>; 4] = [None, None, None, None];
                for (l, step) in LOD_STEP.iter().enumerate() {
                    // fine levels only where you fly low (around the field); coarse everywhere
                    let wanted = match l {
                        0 => d < 4500.0,
                        1 => d < 9000.0,
                        _ => true,
                    };
                    if wanted {
                        lods[l] = Some(gpu.upload(&tile_mesh(t, tx, tz, *step)));
                    }
                }
                tiles.push(TerrainTile { min, max, lods });
            }
        }
        let sun = Vec3::new(-0.42, 0.62, 0.52).normalize();
        Scene {
            tiles,
            runway: gpu.upload(&runway_mesh(t)),
            water: Some(gpu.upload(&water_mesh(t))),
            sky: gpu.upload(&sky_dome()),
            env: Environment { sun_dir: sun, sun_color: [1.05, 0.97, 0.86], ambient: [0.42, 0.47, 0.56], fog_color: [0.78, 0.86, 0.94], fog_density: 0.000055, time: 0.0, night: 0.0, aurora: 0.0 },
            sky_top: [0.30, 0.55, 0.90],
            sky_horizon: [0.80, 0.89, 0.97],
            water_shallow: [0.40, 0.75, 0.75],
            grade: Grade { lift: [0.96, 0.97, 1.04], gain: [1.04, 1.01, 0.95], saturation: 1.08, warmth: 0.5, ..Grade::default() },
        }
    }

    pub fn draw_shadow_casters(&self, _gpu: &mut Gpu, _light: &View) {}

    pub fn draw_opaque(&self, gpu: &mut Gpu, view: &View) {
        let env = self.env;
        gpu.draw_sky(&self.sky, view, &env, self.sky_top, self.sky_horizon);
        let ground = DrawParams { cast_shadow: false, ..Default::default() };
        let mut vis: Vec<(f32, usize)> = Vec::new();
        for (i, t) in self.tiles.iter().enumerate() {
            if view.aabb_visible(t.min, t.max) {
                vis.push((view.eye.clamp(t.min, t.max).distance(view.eye), i));
            }
        }
        vis.sort_by(|a, b| a.0.total_cmp(&b.0));
        for (d, i) in vis {
            let t = &self.tiles[i];
            let want = LOD_DIST.iter().position(|&ld| d < ld).unwrap_or(3);
            if let Some(m) = (want..4).chain((0..want).rev()).find_map(|l| t.lods[l].as_ref()) {
                gpu.draw(m, view, &env, Mat4::IDENTITY, &ground, false);
            }
        }
        if let Some(w) = &self.water {
            gpu.draw_water(w, view, &env, mix(self.sky_horizon, self.sky_top, 0.4), self.water_shallow);
        }
        gpu.set_polygon_offset(Some((-1.0, -4.0)));
        gpu.draw(&self.runway, view, &env, Mat4::IDENTITY, &ground, false);
        gpu.set_polygon_offset(None);
    }
}
