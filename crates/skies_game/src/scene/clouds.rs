//! Fair-weather cumulus between ~1500 and 2600 m: each cloud is a dome of soft, camera-facing
//! puffs (a dense core fading to a transparent rim) over a flat grey base. Puffs are shaded
//! on the CPU (sunlit tops and sun side, cool blue-grey shadow side and base), drawn unlit
//! in the blended pass, sorted back to front and faded out with distance and when the camera
//! gets very close. Inside a cloud a full-screen white-out takes over.
use super::land::smoothstep;
use super::Stats;
use crate::render::gpu::{DrawParams, Environment, Gpu, View};
use crate::render::mesh::Vertex;
use macroquad::math::{Mat4, Vec3};
use skies_core::rng::Rng;
use skies_core::terrain::Terrain;
use std::cell::Cell;

struct Puff {
    pos: Vec3,
    r: f32,
    /// 0 = shadowed underside .. 1 = sunlit top
    light: f32,
    /// horizontal disc (the cloud's flat base) instead of a billboard
    base: bool,
}

pub struct Clouds {
    puffs: Vec<Puff>,
    /// per cloud: (centre, bounding radius, first puff, end puff)
    clouds: Vec<(Vec3, f32, usize, usize)>,
    /// how deep the camera is inside a cloud (0..1), for the white-out
    inside: Cell<f32>,
    /// sunlit and shadowed colour
    lit: [f32; 3],
    shadow: [f32; 3],
}

const FADE_START: f32 = 13_000.0;
const FADE_END: f32 = 19_000.0;
const LIT: [f32; 3] = [1.0, 0.985, 0.95];
const SHADOW: [f32; 3] = [0.52, 0.57, 0.67];

impl Clouds {
    pub fn new(t: &Terrain, sun: Vec3) -> Clouds {
        let mut rng = Rng::new(t.seed as u64 ^ 0xC10D);
        let mut c = Clouds::empty(LIT, SHADOW);
        let cell = 2600.0;
        let n = 22;
        let half = n as f32 * cell * 0.5;
        let ground = |x: f32, z: f32| if x.abs() < 11_900.0 && z.abs() < 11_900.0 { t.height(x, z) } else { t.natural(x, z) };
        for j in 0..n {
            for i in 0..n {
                // cloud streets: coverage varies in broad bands
                let band = (0.5 + 0.5 * ((i as f32 * 0.55 + j as f32 * 0.2).sin())).powf(1.5);
                if !rng.chance(0.35 + 0.5 * band) {
                    continue;
                }
                let cx = -half + (i as f32 + rng.range(0.15, 0.85)) * cell;
                let cz = -half + (j as f32 + rng.range(0.15, 0.85)) * cell;
                let big = rng.chance(0.3);
                let rad = if big { rng.range(450.0, 750.0) } else { rng.range(220.0, 450.0) };
                let height = rad * rng.range(0.7, 1.1);
                // cloud base ~1500 m, always well clear of the hills below
                let mut hmax = ground(cx, cz);
                for k in 0..8 {
                    let a = k as f32 * 0.785;
                    hmax = hmax.max(ground(cx + a.cos() * rad, cz + a.sin() * rad));
                }
                let base = (1450.0 + rng.range(0.0, 200.0)).max(hmax + 300.0);
                if base + height > 2700.0 && base > 1700.0 {
                    continue;
                }
                c.add(&mut rng, Vec3::new(cx, base, cz), rad, height, sun);
            }
        }
        c
    }

    /// No clouds yet, in these colours (sunlit, shadowed)
    pub fn empty(lit: [f32; 3], shadow: [f32; 3]) -> Clouds {
        Clouds { puffs: Vec::new(), clouds: Vec::new(), inside: Cell::new(0.0), lit, shadow }
    }

    /// One cumulus: base centre, radius, height; shaded for the sun direction
    pub fn add(&mut self, rng: &mut Rng, at: Vec3, rad: f32, height: f32, sun: Vec3) {
        let (cx, base, cz) = (at.x, at.y, at.z);
        let puffs = &mut self.puffs;
        {
            {
                let first = puffs.len();
                let np = 14 + (rad / 30.0) as usize;
                let stretch = rng.range(0.6, 0.9);
                let turn = rng.range(0.0, std::f32::consts::TAU);
                for q in 0..np {
                    let a = rng.range(0.0, std::f32::consts::TAU);
                    // the first third forms the wide, flat-bottomed base; the rest the
                    // cauliflower dome on top
                    let low = q < np / 3;
                    let u = if low { rng.range(0.2, 1.0).sqrt() } else { rng.range(0.0, 0.85).sqrt() };
                    let (lx, lz) = (a.cos() * u * rad, a.sin() * u * rad * stretch);
                    let (ox, oz) = (lx * turn.cos() - lz * turn.sin(), lx * turn.sin() + lz * turn.cos());
                    let dome = (1.0 - u * u).max(0.0).sqrt();
                    let up = if low { rng.range(0.0, 0.15) } else { rng.range(0.25, 1.0) * dome };
                    let r = rad * if low { rng.range(0.22, 0.32) } else { (0.22 + 0.16 * dome) * rng.range(0.8, 1.15) };
                    let pos = Vec3::new(cx + ox, base + r * 0.5 + up * (height - r * 0.7).max(0.0), cz + oz);
                    let dir = (pos - Vec3::new(cx, base + height * 0.35, cz)).normalize_or(Vec3::Y);
                    let hf = ((pos.y - base) / height).clamp(0.0, 1.0);
                    let light = (0.05 + 0.45 * (dir.dot(sun) * 0.5 + 0.5) + 0.55 * hf).clamp(0.0, 1.0);
                    puffs.push(Puff { pos, r, light, base: false });
                }
                puffs.push(Puff { pos: Vec3::new(cx, base + 15.0, cz), r: rad * 0.85, light: 0.0, base: true });
                self.clouds.push((Vec3::new(cx, base + height * 0.5, cz), rad * 1.4 + height, first, puffs.len()));
            }
        }
    }

    #[cfg(test)]
    pub fn len(&self) -> usize {
        self.clouds.len()
    }

    /// Centre and radius of the cloud nearest to `p` (test hooks / logging)
    pub fn nearest(&self, p: Vec3) -> Option<(Vec3, f32)> {
        self.clouds.iter().min_by(|a, b| a.0.distance(p).total_cmp(&b.0.distance(p))).map(|c| (c.0, c.1))
    }

    pub fn draw(&self, gpu: &mut Gpu, view: &View, env: &Environment, stats: &mut Stats) {
        let eye = view.eye;
        let fwd = view.forward();
        let right = fwd.cross(Vec3::Y).normalize_or(Vec3::X);
        let up = right.cross(fwd).normalize_or(Vec3::Y);
        let mut vis: Vec<(f32, usize)> = Vec::new();
        let mut inside = 0.0f32;
        for &(c, br, a, b) in &self.clouds {
            let dc = c.distance(eye);
            if dc - br > FADE_END {
                continue;
            }
            let near = dc < br;
            if !near && !view.sphere_visible(c, br) {
                continue;
            }
            for k in a..b {
                let p = &self.puffs[k];
                let d = p.pos.distance(eye);
                if near && !p.base {
                    inside = inside.max(1.0 - d / (p.r * 0.75));
                }
                if view.sphere_visible(p.pos, p.r) {
                    vis.push((d, k));
                }
            }
        }
        self.inside.set(inside.clamp(0.0, 1.0));
        // back to front; drop the farthest when over the streaming budget
        vis.sort_by(|a, b| b.0.total_cmp(&a.0));
        let budget = 55_000 / 17;
        if vis.len() > budget {
            vis.drain(..vis.len() - budget);
        }
        let mut verts: Vec<Vertex> = Vec::with_capacity(vis.len() * 17);
        let mut idx: Vec<u16> = Vec::with_capacity(vis.len() * 72);
        let ring: [(f32, f32); 8] = std::array::from_fn(|i| {
            let a = i as f32 / 8.0 * std::f32::consts::TAU + 0.2;
            (a.cos(), a.sin())
        });
        let sun = env.sun_dir;
        // (unlit: dimmed on the night side)
        let dim = 1.0 - 0.85 * env.night;
        for &(d, k) in &vis {
            let p = &self.puffs[k];
            // distance fade and close-up fade (the white-out takes over inside)
            let fade = (1.0 - smoothstep(FADE_START, FADE_END, d)) * smoothstep(p.r * 0.35, p.r * 0.9, d);
            if fade <= 0.01 {
                continue;
            }
            let (ax, ay) = if p.base { (Vec3::X, Vec3::Z) } else { (right, up) };
            let core = if p.base { 0.8 } else { 0.96 } * fade;
            let shade = |dir: Vec3, extra: f32| -> [f32; 3] {
                let l = if p.base { 0.0 } else { (p.light + 0.3 * dir.dot(sun) + 0.12 * dir.y + extra).clamp(0.0, 1.0) };
                std::array::from_fn(|c| (self.shadow[c] + (self.lit[c] - self.shadow[c]) * l) * dim)
            };
            let base = verts.len() as u16;
            let to_eye = (eye - p.pos).normalize_or(Vec3::Y);
            let push = |verts: &mut Vec<Vertex>, pos: Vec3, c: [f32; 3], a: f32| {
                let col = [(c[0] * 255.0) as u8, (c[1] * 255.0) as u8, (c[2] * 255.0) as u8, (a.clamp(0.0, 1.0) * 255.0) as u8];
                verts.push(Vertex { pos: pos.to_array(), normal: to_eye.to_array(), color: col });
            };
            push(&mut verts, p.pos, shade(Vec3::ZERO, 0.05), core);
            for (cx, cy) in ring {
                let dir = ax * cx + ay * cy;
                push(&mut verts, p.pos + dir * p.r * 0.68, shade(dir, 0.0), core * 0.85);
            }
            for (cx, cy) in ring {
                let dir = ax * cx + ay * cy;
                push(&mut verts, p.pos + dir * p.r, shade(dir, 0.0), 0.0);
            }
            for i in 0..8u16 {
                let j = (i + 1) % 8;
                idx.extend_from_slice(&[base, base + 1 + i, base + 1 + j]);
                idx.extend_from_slice(&[base + 1 + i, base + 9 + i, base + 9 + j]);
                idx.extend_from_slice(&[base + 1 + i, base + 9 + j, base + 1 + j]);
            }
        }
        let p = DrawParams { unlit: 1.0, cast_shadow: false, receive_shadow: false, ..Default::default() };
        if !idx.is_empty() {
            stats.calls += 1;
            stats.chunks += 1;
            stats.tris += idx.len() as u32 / 3;
            gpu.draw_dynamic(&verts, &idx, view, env, Mat4::IDENTITY, &p, 1);
        }
        // white-out inside a cloud: a screen-filling quad just in front of the camera
        let w = smoothstep(0.0, 0.45, self.inside.get()) * 0.93;
        if w > 0.01 {
            let c = std::array::from_fn::<f32, 3, _>(|i| self.shadow[i] + (self.lit[i] - self.shadow[i]) * 0.75);
            let col = [(c[0] * 255.0) as u8, (c[1] * 255.0) as u8, (c[2] * 255.0) as u8, (w * 255.0) as u8];
            // beyond every camera's near plane (0.5 m), wide enough for any field of view
            let centre = eye + fwd * 0.7;
            let (rx, uy) = (right * 3.5, up * 3.5);
            let n = (-fwd).to_array();
            let q = [centre - rx - uy, centre + rx - uy, centre + rx + uy, centre - rx + uy];
            let verts: Vec<Vertex> = q.iter().map(|p| Vertex { pos: p.to_array(), normal: n, color: col }).collect();
            stats.calls += 1;
            gpu.draw_dynamic(&verts, &[0, 1, 2, 0, 2, 3], view, env, Mat4::IDENTITY, &p, 2);
        }
    }
}
