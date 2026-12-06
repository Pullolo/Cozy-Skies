//! Villages and roads: asphalt ribbons with gravel shoulders draped on the terrain (decals,
//! drawn with polygon offset), and the planner's houses, barns and churches as low-poly
//! buildings with plastered walls, red or grey gabled roofs, windows and chimneys. Each
//! sits on a plinth that reaches below the lowest ground of its footprint, so slopes and
//! coarse terrain LODs never leave it floating.
use super::buildings::Frame;
use super::land::{House, Land};
use super::terrain::{decal_height, lod_height};
use super::Stats;
use crate::render::gpu::{DrawParams, Environment, Gpu, GpuMesh, View};
use crate::render::mesh::{rgb, shade, MeshBuilder};
use macroquad::math::{Mat4, Vec2, Vec3};
use skies_core::rng::Rng;
use skies_core::terrain::Terrain;

pub struct SettleLayer {
    roads: GpuMesh,
    houses: GpuMesh,
}

const ASPHALT: [f32; 3] = [0.32, 0.32, 0.33];
const SHOULDER: [f32; 3] = [0.50, 0.48, 0.42];

impl SettleLayer {
    pub fn build(t: &Terrain, land: &Land, gpu: &mut Gpu) -> SettleLayer {
        let mut roads = MeshBuilder::new();
        for r in &land.roads {
            road_mesh(&mut roads, t, &r.pts, r.width);
        }
        let mut houses = MeshBuilder::new();
        for v in &land.villages {
            houses.begin_chunk();
            for h in land.houses.iter().filter(|h| h.pos.distance(v.center) < v.radius * 1.3) {
                building(&mut houses, t, h);
            }
        }
        SettleLayer { roads: gpu.upload(&roads), houses: gpu.upload(&houses) }
    }

    pub fn draw_ground(&self, gpu: &mut Gpu, view: &View, env: &Environment, st: &mut Stats) {
        gpu.set_polygon_offset(Some((-1.0, -4.0)));
        st.draw_mesh(gpu, &self.roads, view, env, &DrawParams { cast_shadow: false, cull_dist: 7000.0, ..Default::default() });
        gpu.set_polygon_offset(None);
    }

    pub fn draw_objects(&self, gpu: &mut Gpu, view: &View, env: &Environment, st: &mut Stats) {
        st.draw_mesh(gpu, &self.houses, view, env, &DrawParams { cull_dist: 12_000.0, ..Default::default() });
    }

    pub fn draw_shadow_casters(&self, gpu: &mut Gpu, light: &View, env: &Environment) {
        gpu.draw(&self.houses, light, env, Mat4::IDENTITY, &DrawParams::default(), false);
    }
}

/// Ribbon along a dense polyline: asphalt with gravel shoulders, in ~700 m chunks
fn road_mesh(m: &mut MeshBuilder, t: &Terrain, pts: &[Vec2], width: f32) {
    if pts.len() < 2 {
        return;
    }
    let on = |p: Vec2| Vec3::new(p.x, decal_height(t, p.x, p.y), p.y);
    let side = |k: usize| {
        let a = pts[k.saturating_sub(1)];
        let b = pts[(k + 1).min(pts.len() - 1)];
        let d = (b - a).normalize_or_zero();
        Vec2::new(-d.y, d.x)
    };
    let hw = width * 0.5;
    let sw = 1.3;
    for k in 0..pts.len() - 1 {
        if k % 60 == 0 {
            m.begin_chunk();
        }
        let (a, b) = (pts[k], pts[k + 1]);
        let (sa, sb) = (side(k), side(k + 1));
        // per-segment patchwork of older and newer asphalt
        let tone = 0.94 + 0.12 * skies_core::rng::hash2(a.x as i32, a.y as i32, 0xA5);
        let col = rgb(shade(ASPHALT, tone));
        let sh = rgb(SHOULDER);
        let quad = |m: &mut MeshBuilder, p0: Vec2, p1: Vec2, q1: Vec2, q0: Vec2, c: [u8; 4]| {
            let (p0, p1, q1, q0) = (on(p0), on(p1), on(q1), on(q0));
            m.tri_n(p0, q0, q1, Vec3::Y, c);
            m.tri_n(p0, q1, p1, Vec3::Y, c);
        };
        quad(m, a - sa * hw, b - sb * hw, b + sb * hw, a + sa * hw, col);
        quad(m, a - sa * (hw + sw), b - sb * (hw + sw), b - sb * hw, a - sa * hw, sh);
        quad(m, a + sa * hw, b + sb * hw, b + sb * (hw + sw), a + sa * (hw + sw), sh);
        // dashed white centre line on the wider roads
        if width >= 6.0 && k % 2 == 0 {
            let d = (b - a).normalize_or_zero();
            let (c0, c1) = (a + d * 2.0, a + d * 7.0);
            let n = Vec2::new(-d.y, d.x) * 0.08;
            quad(m, c0 - n, c1 - n, c1 + n, c0 + n, rgb([0.82, 0.82, 0.78]));
        }
    }
}

fn pick<T: Copy>(rng: &mut Rng, items: &[(T, f32)]) -> T {
    let total: f32 = items.iter().map(|i| i.1).sum();
    let mut x = rng.range(0.0, total);
    for &(v, w) in items {
        if x < w {
            return v;
        }
        x -= w;
    }
    items[items.len() - 1].0
}

/// Gabled roof over the local box (-hx..hx, -hz..hz) with the ridge along local Z (or X when
/// `ridge_x`), eaves at height `e`, ridge `rise` above, overhang `o`; gable walls in `wall`
#[allow(clippy::too_many_arguments)]
fn gable_roof(m: &mut MeshBuilder, f: &Frame, hx: f32, hz: f32, e: f32, rise: f32, o: f32, ridge_x: bool, roof: [f32; 3], wall: [f32; 3]) {
    // work in a ridge-along-Z frame: half span `s`, half length `l`
    let (s, l) = if ridge_x { (hz, hx) } else { (hx, hz) };
    let p = |x: f32, y: f32, z: f32| if ridge_x { f.p(z, y, -x) } else { f.p(x, y, z) };
    let slope = rise / s;
    let (xo, yo) = (s + o, e - o * slope);
    let rc = rgb(roof);
    let rd = rgb(shade(roof, 0.92));
    // the two roof planes
    m.quad(p(-xo, yo, -l - o * 0.8), p(0.0, e + rise, -l - o * 0.8), p(0.0, e + rise, l + o * 0.8), p(-xo, yo, l + o * 0.8), rc);
    m.quad(p(xo, yo, l + o * 0.8), p(0.0, e + rise, l + o * 0.8), p(0.0, e + rise, -l - o * 0.8), p(xo, yo, -l - o * 0.8), rd);
    // gable triangles
    let wc = rgb(wall);
    m.tri(p(-s, e, -l), p(s, e, -l), p(0.0, e + rise, -l), wc);
    m.tri(p(s, e, l), p(-s, e, l), p(0.0, e + rise, l), wc);
}

/// Dark window / door boxes along a wall
#[allow(clippy::too_many_arguments)]
fn openings(m: &mut MeshBuilder, f: &Frame, along_x: bool, at: f32, from: f32, to: f32, n: usize, y0: f32, y1: f32, w: f32) {
    let col = rgb([0.16, 0.18, 0.21]);
    for k in 0..n {
        let u = from + (to - from) * (k as f32 + 0.5) / n as f32;
        let (c, half) = if along_x { (Vec3::new(u, (y0 + y1) * 0.5, at), Vec3::new(w * 0.5, (y1 - y0) * 0.5, 0.07)) } else { (Vec3::new(at, (y0 + y1) * 0.5, u), Vec3::new(0.07, (y1 - y0) * 0.5, w * 0.5)) };
        m.cube(f.at(c.x, c.y, c.z), half, col);
    }
}

fn building(m: &mut MeshBuilder, t: &Terrain, h: &House) {
    let mut rng = Rng::new(h.seed as u64 ^ 0xB11D);
    let (hx, hz) = (h.size.x * 0.5, h.size.y * 0.5);
    // ground under the footprint: floor on the highest corner, plinth below the lowest of
    // every terrain LOD
    let (c, s) = (h.yaw.cos(), h.yaw.sin());
    let corner = |x: f32, z: f32| h.pos + Vec2::new(x * c + z * s, -x * s + z * c);
    let mut hi = f32::MIN;
    let mut lo = f32::MAX;
    for (x, z) in [(-hx, -hz), (hx, -hz), (hx, hz), (-hx, hz), (0.0, 0.0)] {
        let p = corner(x, z);
        hi = hi.max(t.height(p.x, p.y));
        for st in [1, 2, 4] {
            lo = lo.min(lod_height(t, p.x, p.y, st));
        }
    }
    let f = Frame::new(Vec3::new(h.pos.x, hi + 0.3, h.pos.y), h.yaw);
    let plinth = [0.52, 0.50, 0.47];
    f.bx(m, Vec3::new(-hx - 0.15, lo - hi - 1.5, -hz - 0.15), Vec3::new(hx + 0.15, 0.2, hz + 0.15), plinth);
    match h.kind {
        1 => {
            // barn: timber or block walls, big door in the gable end facing the road
            let wall = pick(&mut rng, &[([0.46, 0.19, 0.14], 3.0), ([0.42, 0.32, 0.23], 2.0), ([0.60, 0.59, 0.56], 2.0)]);
            let roof = pick(&mut rng, &[([0.40, 0.41, 0.43], 3.0), ([0.52, 0.24, 0.17], 2.0), ([0.30, 0.31, 0.33], 1.0)]);
            let e = rng.range(4.5, 6.0);
            f.bx(m, Vec3::new(-hx, 0.2, -hz), Vec3::new(hx, e, hz), wall);
            gable_roof(m, &f, hx, hz, e, hx * 0.55, 0.5, false, roof, wall);
            m.cube(f.at(0.0, e * 0.42, -hz), Vec3::new(hx * 0.42, e * 0.42, 0.08), rgb(shade(wall, 0.55)));
        }
        2 => {
            // church: white nave, steep red roof, west tower with a spire
            let wall = [0.88, 0.87, 0.82];
            let roof = pick(&mut rng, &[([0.55, 0.23, 0.16], 3.0), ([0.30, 0.31, 0.34], 1.0)]);
            let e = 8.5;
            // the nave starts 5 m behind the tower front
            f.bx(m, Vec3::new(-hx, 0.2, -hz + 5.0), Vec3::new(hx, e, hz), wall);
            let nave = Frame { m: f.at(0.0, 0.0, 2.5) };
            gable_roof(m, &nave, hx, hz - 2.5, e, hx * 1.0, 0.5, false, roof, wall);
            let tw = 3.2;
            let th = 22.0;
            f.bx(m, Vec3::new(-tw, 0.2, -hz), Vec3::new(tw, th, -hz + tw * 2.0), wall);
            openings(m, &f, false, -hx, -hz + 7.0, hz - 2.0, 4, 3.0, 6.8, 1.2);
            openings(m, &f, false, hx, -hz + 7.0, hz - 2.0, 4, 3.0, 6.8, 1.2);
            openings(m, &f, true, -hz, -1.0, 1.0, 1, 0.2, 3.2, 1.8);
            // belfry openings and the spire
            for zf in [-hz, -hz + tw * 2.0] {
                openings(m, &f, true, zf, -1.2, 1.2, 1, th - 4.5, th - 1.5, 1.2);
            }
            let spire = pick(&mut rng, &[([0.30, 0.46, 0.41], 2.0), ([0.27, 0.28, 0.31], 2.0)]);
            let apex = f.p(0.0, th + 11.0, -hz + tw);
            let base = [(-tw, -hz), (tw, -hz), (tw, -hz + tw * 2.0), (-tw, -hz + tw * 2.0)].map(|(x, z)| f.p(x * 1.05, th, z));
            for k in 0..4 {
                m.tri(base[k], base[(k + 1) % 4], apex, rgb(shade(spire, 0.9 + 0.05 * k as f32)));
            }
        }
        _ => {
            // house: plastered walls, 1-2 storeys, gabled roof along the longer side
            let wall = pick(&mut rng, &[([0.86, 0.82, 0.70], 3.0), ([0.89, 0.88, 0.84], 3.0), ([0.86, 0.76, 0.54], 1.5), ([0.82, 0.68, 0.62], 1.0), ([0.72, 0.72, 0.69], 1.0)]);
            let roof = pick(&mut rng, &[([0.60, 0.25, 0.17], 4.0), ([0.50, 0.21, 0.15], 2.0), ([0.42, 0.29, 0.21], 1.0), ([0.32, 0.33, 0.36], 1.5), ([0.24, 0.25, 0.27], 1.0)]);
            let storeys = if rng.chance(0.55) { 2.0 } else { 1.0 };
            let e = 0.4 + 2.8 * storeys;
            f.bx(m, Vec3::new(-hx, 0.2, -hz), Vec3::new(hx, e, hz), wall);
            let ridge_x = hx > hz;
            let half_span = if ridge_x { hz } else { hx };
            gable_roof(m, &f, hx, hz, e, half_span * rng.range(0.75, 0.95), 0.45, ridge_x, roof, wall);
            // windows on all four sides, a door at the front
            for st in 0..storeys as usize {
                let (y0, y1) = (1.1 + st as f32 * 2.8, 2.4 + st as f32 * 2.8);
                let nf = ((hx * 2.0) / 3.2) as usize;
                openings(m, &f, true, -hz, -hx + 1.0, hx - 1.0, nf.max(1), y0, y1, 1.0);
                openings(m, &f, true, hz, -hx + 1.0, hx - 1.0, nf.max(1), y0, y1, 1.0);
                let ns = ((hz * 2.0) / 3.6) as usize;
                openings(m, &f, false, -hx, -hz + 1.0, hz - 1.0, ns.max(1), y0, y1, 1.0);
                openings(m, &f, false, hx, -hz + 1.0, hz - 1.0, ns.max(1), y0, y1, 1.0);
            }
            m.cube(f.at(hx * 0.3, 1.25, -hz), Vec3::new(0.55, 1.05, 0.09), rgb([0.36, 0.24, 0.16]));
            // chimney through the roof near the ridge
            let (cx, cz) = if ridge_x { (hx * 0.5, 0.6) } else { (0.6, hz * 0.5) };
            f.bx(m, Vec3::new(cx - 0.35, e, cz - 0.35), Vec3::new(cx + 0.35, e + half_span * 0.9 + 1.0, cz + 0.35), [0.55, 0.36, 0.30]);
        }
    }
}
