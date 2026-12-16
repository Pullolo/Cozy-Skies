//! Particle effects without textures: soft round puffs (a triangle fan whose rim fades to
//! zero alpha) and camera-facing ribbons. Crash fireball and smoke column, tyre smoke on
//! touchdown, dust on scrapes, wingtip vapour trails at high G, LEX vapour at high alpha and
//! the vapour cone around Mach 1.
use crate::render::gpu::{DrawParams, Environment, Gpu, View};
use crate::render::mesh::MeshBuilder;
use macroquad::math::{Quat, Vec3};
use skies_core::aero::smoothstep;
use skies_core::aircraft::{Aircraft, AircraftEvent};
use std::collections::VecDeque;

#[derive(Clone, Copy, PartialEq, Eq)]
enum Kind {
    Fire,
    Smoke,
    Dust,
    Vapour,
}

#[derive(Clone, Copy)]
struct Particle {
    kind: Kind,
    pos: Vec3,
    vel: Vec3,
    age: f32,
    life: f32,
    size0: f32,
    size1: f32,
    color: [f32; 3],
    alpha: f32,
    /// velocity decay (1/s) and buoyancy (m/s^2)
    drag: f32,
    lift: f32,
}

#[derive(Clone, Copy)]
struct TrailPoint {
    pos: Vec3,
    age: f32,
    strength: f32,
}

#[derive(Default)]
struct Trail {
    points: VecDeque<TrailPoint>,
}

const TRAIL_LIFE: f32 = 1.4;

pub struct Fx {
    parts: Vec<Particle>,
    trails: [Trail; 2],
    rng: u32,
    wreck: Option<Vec3>,
    wreck_t: f32,
    spawn_acc: f32,
    /// camera shake impulse from impacts (decays)
    pub impact: f32,
}

impl Fx {
    pub fn new() -> Fx {
        Fx { parts: Vec::new(), trails: Default::default(), rng: 0x1234_5678, wreck: None, wreck_t: 0.0, spawn_acc: 0.0, impact: 0.0 }
    }

    pub fn clear(&mut self) {
        self.parts.clear();
        for t in &mut self.trails {
            t.points.clear();
        }
        self.wreck = None;
        self.impact = 0.0;
    }

    /// Follow the world's floating origin
    pub fn rebase(&mut self, rb: &skies_core::planet::Rebase) {
        for p in &mut self.parts {
            p.pos = rb.pos(p.pos);
            p.vel = rb.dir(p.vel);
        }
        for t in &mut self.trails {
            for q in &mut t.points {
                q.pos = rb.pos(q.pos);
            }
        }
        self.wreck = self.wreck.map(|w| rb.pos(w));
    }

    fn rand(&mut self) -> f32 {
        // xorshift32
        let mut x = self.rng;
        x ^= x << 13;
        x ^= x >> 17;
        x ^= x << 5;
        self.rng = x;
        (x >> 8) as f32 / (1u32 << 24) as f32
    }

    fn rand_dir(&mut self) -> Vec3 {
        loop {
            let v = Vec3::new(self.rand() * 2.0 - 1.0, self.rand() * 2.0 - 1.0, self.rand() * 2.0 - 1.0);
            let l = v.length_squared();
            if l > 0.01 && l <= 1.0 {
                return v / l.sqrt();
            }
        }
    }

    fn push(&mut self, p: Particle) {
        if self.parts.len() < 1500 {
            self.parts.push(p);
        }
    }

    fn crash(&mut self, pos: Vec3, vel: Vec3) {
        self.wreck = Some(pos);
        self.wreck_t = 0.0;
        self.impact = 1.0;
        let carry = Vec3::new(vel.x, 0.0, vel.z) * 0.25;
        for _ in 0..70 {
            let d = self.rand_dir();
            let d = Vec3::new(d.x, d.y.abs() * 0.8 + 0.1, d.z);
            let sp = 8.0 + self.rand() * 28.0;
            let life = 0.9 + self.rand() * 1.6;
            let warm = self.rand();
            let p = Particle {
                kind: Kind::Fire,
                pos: pos + d * self.rand() * 4.0,
                vel: carry + d * sp,
                age: 0.0,
                life,
                size0: 3.0 + self.rand() * 3.0,
                size1: 9.0 + self.rand() * 10.0,
                color: [1.0, 0.32 + 0.3 * warm, 0.06 + 0.08 * warm],
                alpha: 0.9,
                drag: 1.6,
                lift: 4.0,
            };
            self.push(p);
        }
        for _ in 0..40 {
            let d = self.rand_dir();
            let d = Vec3::new(d.x, d.y.abs() * 0.6 + 0.2, d.z);
            let life = 5.0 + self.rand() * 5.0;
            let p = Particle {
                kind: Kind::Smoke,
                pos: pos + d * 3.0,
                vel: carry * 0.5 + d * (5.0 + self.rand() * 12.0),
                age: 0.0,
                life,
                size0: 4.0,
                size1: 14.0 + self.rand() * 8.0,
                color: [0.24, 0.23, 0.22],
                alpha: 0.4,
                drag: 0.9,
                lift: 1.5,
            };
            self.push(p);
        }
    }

    fn dust(&mut self, pos: Vec3, vel: Vec3, n: usize, size: f32, color: [f32; 3], alpha: f32) {
        for _ in 0..n {
            let d = self.rand_dir();
            let life = 0.8 + self.rand() * 1.2;
            let p = Particle {
                kind: Kind::Dust,
                pos: pos + d * 0.3,
                vel: vel + d * 2.0 + Vec3::Y * 0.8,
                age: 0.0,
                life,
                size0: size * 0.4,
                size1: size * (1.6 + self.rand()),
                color,
                alpha,
                drag: 2.2,
                lift: 0.6,
            };
            self.push(p);
        }
    }

    /// Advance by `dt`: spawn from the step events and the aircraft state
    pub fn update(&mut self, a: &Aircraft, events: &[AircraftEvent], dt: f32) {
        for e in events {
            match *e {
                AircraftEvent::Crash(info) => self.crash(info.pos, info.vel),
                AircraftEvent::Touchdown { wheel, sink, speed } if sink > 0.4 && speed > 20.0 => {
                    if let Some(g) = a.params.gear.get(wheel) {
                        let local = g.attach + Vec3::NEG_Y * (g.length + g.wheel_radius * 0.8);
                        let p = a.pos + a.rot * local;
                        let n = (2.0 + sink * 3.0) as usize;
                        self.dust(p, a.vel * 0.15, n, 1.4 + sink * 0.4, [0.78, 0.78, 0.76], 0.55);
                        self.impact = self.impact.max((sink * 0.15).min(0.5));
                    }
                }
                AircraftEvent::Scrape { pos, speed } if speed > 5.0 => {
                    self.dust(pos, a.vel * 0.2, 2, 1.2, [0.55, 0.5, 0.42], 0.5);
                }
                _ => {}
            }
        }
        self.impact = (self.impact - dt * 1.2).max(0.0);

        // the wreck burns and smokes
        if let Some(w) = self.wreck {
            self.wreck_t += dt;
            self.spawn_acc += dt;
            let fade = 1.0 - smoothstep(25.0, 60.0, self.wreck_t);
            while self.spawn_acc > 0.09 {
                self.spawn_acc -= 0.09;
                if fade <= 0.0 {
                    continue;
                }
                let j = Vec3::new(self.rand() - 0.5, 0.0, self.rand() - 0.5) * 5.0;
                let life = 7.0 + self.rand() * 5.0;
                let p = Particle {
                    kind: Kind::Smoke,
                    pos: w + j + Vec3::Y * 2.0,
                    vel: Vec3::new(2.0, 9.0 + self.rand() * 4.0, 0.8),
                    age: 0.0,
                    life,
                    size0: 2.0,
                    size1: 10.0 + self.rand() * 8.0,
                    color: [0.3, 0.29, 0.28],
                    alpha: 0.28 * fade,
                    drag: 0.15,
                    lift: 0.4,
                };
                self.push(p);
                if self.rand() < 0.6 {
                    let life = 0.5 + self.rand() * 0.6;
                    let p = Particle {
                        kind: Kind::Fire,
                        pos: w + j * 0.6 + Vec3::Y * 0.5,
                        vel: Vec3::Y * (4.0 + self.rand() * 4.0),
                        age: 0.0,
                        life,
                        size0: 1.5 + self.rand() * 1.5,
                        size1: 3.5 + self.rand() * 2.0,
                        color: [1.0, 0.42, 0.1],
                        alpha: 0.75 * fade,
                        drag: 0.5,
                        lift: 2.0,
                    };
                    self.push(p);
                }
            }
        }

        // tyre smoke while the tyres slide
        for (i, w) in a.wheels.iter().enumerate() {
            if w.contact && w.skid > 0.3 && a.vel.length() > 8.0 && self.rand() < w.skid * dt * 30.0 {
                let g = &a.params.gear[i];
                let p = a.pos + a.rot * (g.attach + Vec3::NEG_Y * (g.length - w.compression + g.wheel_radius * 0.8));
                self.dust(p, a.vel * 0.1, 1, 1.0, [0.8, 0.8, 0.78], 0.35);
            }
        }

        // vapour: wingtip trails at high load factor, puffs over the wing at high alpha
        let t = &a.tele;
        let humid = smoothstep(60.0, 120.0, t.tas) * (1.0 - smoothstep(9000.0, 13000.0, a.pos.y));
        let tip_strength = smoothstep(3.5, 6.5, t.nz.abs()) * humid;
        for (i, side) in [-1.0f32, 1.0].into_iter().enumerate() {
            let tip = a.pos + a.rot * Vec3::new(side * 5.3, -0.05, 1.9);
            let tr = &mut self.trails[i];
            tr.points.push_back(TrailPoint { pos: tip, age: 0.0, strength: tip_strength });
        }
        for tr in &mut self.trails {
            for p in &mut tr.points {
                p.age += dt;
            }
            while tr.points.front().is_some_and(|p| p.age > TRAIL_LIFE) || tr.points.len() > 400 {
                tr.points.pop_front();
            }
            if tr.points.iter().all(|p| p.strength < 0.01) {
                tr.points.clear();
            }
        }
        let lex = smoothstep(12.0, 20.0, t.alpha.to_degrees()) * humid * smoothstep(2.0, 4.0, t.nz);
        if lex > 0.01 && self.rand() < lex * dt * 90.0 {
            for side in [-1.0f32, 1.0] {
                let p = a.pos + a.rot * Vec3::new(side * (1.0 + self.rand() * 1.8), 0.45, -1.5 + self.rand() * 3.0);
                let life = 0.25 + self.rand() * 0.25;
                let p = Particle {
                    kind: Kind::Vapour,
                    pos: p - a.vel * 0.9 * dt,
                    vel: a.vel * 0.9,
                    age: 0.0,
                    life,
                    size0: 0.8,
                    size1: 2.2,
                    color: [0.95, 0.96, 1.0],
                    alpha: 0.35 * lex,
                    drag: 6.0,
                    lift: 0.0,
                };
                self.push(p);
            }
        }

        // vapour cone around Mach 1: the shock collar that condenses humid air into a white
        // skirt around the jet from the canopy back to the wing, riding along with it
        let cone = smoothstep(0.94, 0.985, t.mach) * (1.0 - smoothstep(1.02, 1.07, t.mach)) * humid;
        if cone > 0.01 {
            let n = (cone * 1100.0 * dt).ceil() as usize;
            for _ in 0..n {
                let ang = self.rand() * std::f32::consts::TAU;
                let z = -1.0 + self.rand() * 3.2;
                // a cone opening backwards: narrow at the canopy, widest at the wing trailing edge
                let r = 1.6 + (z + 1.0) * 0.75 + self.rand() * 0.4;
                let local = Vec3::new(ang.cos() * r * 1.15, ang.sin() * r * 0.8 + 0.2, z);
                let life = 0.12 + self.rand() * 0.14;
                let p = Particle {
                    kind: Kind::Vapour,
                    // (the integration below moves it by one step: start it one step back)
                    pos: a.pos + a.rot * local - a.vel * dt,
                    vel: a.vel,
                    age: 0.0,
                    life,
                    size0: 1.8,
                    size1: 3.2,
                    color: [0.96, 0.97, 1.0],
                    alpha: 0.7 * cone,
                    drag: 0.0,
                    lift: 0.0,
                };
                self.push(p);
            }
        }

        for p in &mut self.parts {
            p.age += dt;
            p.vel *= (-p.drag * dt).exp();
            p.vel.y += p.lift * dt;
            p.pos += p.vel * dt;
        }
        self.parts.retain(|p| p.age < p.life);
    }

    /// Draw the transparent effects (after the opaque scene)
    pub fn draw(&self, gpu: &mut Gpu, view: &View, env: &Environment, cam_rot: Quat) {
        if self.parts.is_empty() && self.trails.iter().all(|t| t.points.is_empty()) {
            return;
        }
        let right = cam_rot * Vec3::X;
        let up = cam_rot * Vec3::Y;
        let eye = view.eye;
        let mut order: Vec<(f32, usize)> = self.parts.iter().enumerate().map(|(i, p)| (p.pos.distance_squared(eye), i)).collect();
        order.sort_by(|a, b| b.0.total_cmp(&a.0));
        let mut smoke = MeshBuilder::new();
        let mut fire = MeshBuilder::new();
        let n_seg = 10;
        for (_, i) in order {
            let p = &self.parts[i];
            let f = p.age / p.life;
            let size = p.size0 + (p.size1 - p.size0) * (1.0 - (1.0 - f) * (1.0 - f));
            let (col, a, mb) = match p.kind {
                Kind::Fire => {
                    // white-hot core cooling to dull red, then gone
                    let heat = 1.0 - f;
                    let c = [p.color[0], p.color[1] * (0.4 + 0.6 * heat), p.color[2] * heat];
                    (c, p.alpha * (1.0 - f * f), &mut fire)
                }
                _ => {
                    let fade_in = smoothstep(0.0, 0.08, f);
                    (p.color, p.alpha * fade_in * (1.0 - f) * (1.0 - f), &mut smoke)
                }
            };
            if a < 0.004 {
                continue;
            }
            let ca = [(col[0] * 255.0) as u8, (col[1] * 255.0) as u8, (col[2] * 255.0) as u8, (a.min(1.0) * 255.0) as u8];
            let cr = [ca[0], ca[1], ca[2], 0];
            let n = (eye - p.pos).normalize_or(Vec3::Y);
            let mut prev = p.pos + right * size;
            for k in 1..=n_seg {
                let ang = k as f32 / n_seg as f32 * std::f32::consts::TAU;
                let q = p.pos + (right * ang.cos() + up * ang.sin()) * size;
                mb.tri_smooth([(p.pos, n, ca), (prev, n, cr), (q, n, cr)]);
                prev = q;
            }
        }
        // wingtip vapour ribbons
        let mut vap = MeshBuilder::new();
        for tr in &self.trails {
            let pts = &tr.points;
            for k in 1..pts.len() {
                let (p0, p1) = (pts[k - 1], pts[k]);
                if p0.strength < 0.01 && p1.strength < 0.01 {
                    continue;
                }
                let dir = p1.pos - p0.pos;
                if dir.length_squared() < 1e-4 {
                    continue;
                }
                let w0 = 0.22 + p0.age * 1.8;
                let w1 = 0.22 + p1.age * 1.8;
                let s0 = dir.cross(eye - p0.pos).normalize_or(Vec3::Y);
                let s1 = dir.cross(eye - p1.pos).normalize_or(Vec3::Y);
                let a0 = p0.strength * 0.8 * (1.0 - p0.age / TRAIL_LIFE).powi(2);
                let a1 = p1.strength * 0.8 * (1.0 - p1.age / TRAIL_LIFE).powi(2);
                let c0 = [240, 243, 250, (a0 * 255.0) as u8];
                let c1 = [240, 243, 250, (a1 * 255.0) as u8];
                let e0 = [240, 243, 250, 0];
                let n = (eye - p0.pos).normalize_or(Vec3::Y);
                // two half-strips: opaque centre line fading to the edges
                for s in [1.0f32, -1.0] {
                    let (a, b) = (p0.pos, p1.pos);
                    let (ae, be) = (p0.pos + s0 * w0 * s, p1.pos + s1 * w1 * s);
                    mb_quad(&mut vap, [a, b, be, ae], [c0, c1, e0, e0], n);
                }
            }
        }
        let base = DrawParams { unlit: 1.0, fog: true, cast_shadow: false, receive_shadow: false, ..Default::default() };
        // smoke is lit by the sky a little: darker at dusk
        let amb = env.ground_ambient();
        let l = (0.6 + 0.8 * (amb[0] + amb[1] + amb[2]) / 3.0).clamp(0.5, 1.4);
        gpu.draw_builder(&vap, view, env, macroquad::math::Mat4::IDENTITY, &DrawParams { tint: [l, l, l, 1.0], ..base }, 1);
        gpu.draw_builder(&smoke, view, env, macroquad::math::Mat4::IDENTITY, &DrawParams { tint: [l, l, l, 1.0], ..base }, 1);
        gpu.draw_builder(&fire, view, env, macroquad::math::Mat4::IDENTITY, &DrawParams { tint: [2.0, 1.5, 1.1, 1.0], fog: false, ..base }, 1);
    }
}

/// Quad with per-vertex colours, both windings (seen from either side)
fn mb_quad(mb: &mut MeshBuilder, p: [Vec3; 4], c: [[u8; 4]; 4], n: Vec3) {
    mb.tri_smooth([(p[0], n, c[0]), (p[1], n, c[1]), (p[2], n, c[2])]);
    mb.tri_smooth([(p[0], n, c[0]), (p[2], n, c[2]), (p[3], n, c[3])]);
    mb.tri_smooth([(p[0], n, c[0]), (p[2], n, c[2]), (p[1], n, c[1])]);
    mb.tri_smooth([(p[0], n, c[0]), (p[3], n, c[3]), (p[2], n, c[2])]);
}
