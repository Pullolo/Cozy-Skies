//! Procedural airfield buildings and props, built in a local frame (origin = footprint centre
//! at ground level, local -Z = front) and placed with a transform: arched hangars, hardened
//! aircraft shelters, the control tower, flat-roofed offices, fuel tanks, the radome tower,
//! a rotating surveillance antenna, vehicles, the windsock and small fixtures.
use crate::render::mesh::{rgb, shade, MeshBuilder};
use macroquad::math::{Mat4, Quat, Vec2, Vec3};

pub const CONCRETE: [f32; 3] = [0.60, 0.59, 0.56];
pub const DARK: [f32; 3] = [0.16, 0.17, 0.18];
pub const GLASS: [f32; 3] = [0.17, 0.26, 0.31];

/// Local frame helper
#[derive(Clone, Copy)]
pub struct Frame {
    pub m: Mat4,
}

impl Frame {
    pub fn new(pos: Vec3, yaw: f32) -> Frame {
        Frame { m: Mat4::from_rotation_translation(Quat::from_rotation_y(yaw), pos) }
    }

    pub fn p(&self, x: f32, y: f32, z: f32) -> Vec3 {
        self.m.transform_point3(Vec3::new(x, y, z))
    }

    pub fn at(&self, x: f32, y: f32, z: f32) -> Mat4 {
        self.m * Mat4::from_translation(Vec3::new(x, y, z))
    }

    pub fn atr(&self, x: f32, y: f32, z: f32, r: Quat) -> Mat4 {
        self.m * Mat4::from_rotation_translation(r, Vec3::new(x, y, z))
    }

    /// Axis-aligned (local) box from min to max corner
    pub fn bx(&self, m: &mut MeshBuilder, lo: Vec3, hi: Vec3, col: [f32; 3]) {
        let c = (lo + hi) * 0.5;
        m.cube(self.at(c.x, c.y, c.z), (hi - lo) * 0.5, rgb(col));
    }
}

/// Fan-fill a convex polygon given in local XY at depth z (a gable / arch end wall)
fn end_wall(m: &mut MeshBuilder, f: &Frame, prof: &[Vec2], z: f32, col: [f32; 3]) {
    let c = prof.iter().fold(Vec2::ZERO, |a, p| a + *p) / prof.len() as f32;
    for k in 0..prof.len() {
        let (a, b) = (prof[k], prof[(k + 1) % prof.len()]);
        m.tri(f.p(c.x, c.y, z), f.p(a.x, a.y, z), f.p(b.x, b.y, z), rgb(col));
    }
}

/// Extrude an open profile (local XY) from z0 to z1 in `bays` panels of alternating shade
fn shell(m: &mut MeshBuilder, f: &Frame, prof: &[Vec2], z0: f32, z1: f32, bays: usize, col: impl Fn(usize) -> [f32; 3]) {
    for b in 0..bays {
        let (za, zb) = (z0 + (z1 - z0) * b as f32 / bays as f32, z0 + (z1 - z0) * (b + 1) as f32 / bays as f32);
        let tone = if b % 2 == 0 { 1.0 } else { 0.965 };
        for k in 0..prof.len() - 1 {
            let (p, q) = (prof[k], prof[k + 1]);
            let c = rgb(shade(col(k), tone));
            m.quad(f.p(p.x, p.y, za), f.p(q.x, q.y, za), f.p(q.x, q.y, zb), f.p(p.x, p.y, zb), c);
        }
    }
}

/// Vertical stroke-font glyph painted on a wall facing local -Z at depth z
#[allow(clippy::too_many_arguments)]
fn wall_text(m: &mut MeshBuilder, f: &Frame, s: &str, cx: f32, cy: f32, z: f32, h: f32, col: [f32; 3]) {
    let w = h * 0.55;
    let stroke = h * 0.13;
    let n = s.chars().count() as f32;
    let gap = w * 0.35;
    let total = n * w + (n - 1.0) * gap;
    for (k, ch) in s.chars().enumerate() {
        let ox = cx + total * 0.5 - k as f32 * (w + gap);
        // seen from the front (-Z) the glyph's right is local -X
        let (sx, sy) = ((w - stroke) / 3.0, (h - stroke) / 5.0);
        for line in super::paint::glyph_strokes(ch) {
            for seg in line.windows(2) {
                let a = Vec2::new(ox - stroke * 0.5 - seg[0].0 * sx, cy - h * 0.5 + stroke * 0.5 + seg[0].1 * sy);
                let b = Vec2::new(ox - stroke * 0.5 - seg[1].0 * sx, cy - h * 0.5 + stroke * 0.5 + seg[1].1 * sy);
                let d = (b - a).normalize_or_zero();
                let e = d * stroke * 0.5;
                let nrm = Vec2::new(-d.y, d.x) * stroke * 0.5;
                let (a, b) = (a - e, b + e);
                m.quad(f.p(a.x - nrm.x, a.y - nrm.y, z), f.p(a.x + nrm.x, a.y + nrm.y, z), f.p(b.x + nrm.x, b.y + nrm.y, z), f.p(b.x - nrm.x, b.y - nrm.y, z), rgb(col));
            }
        }
    }
}

/// Arched maintenance hangar: half width sx, half depth sz, height h; big sliding doors at
/// the front (-Z), a lean-to workshop on one side
pub fn hangar(m: &mut MeshBuilder, f: &Frame, sx: f32, sz: f32, h: f32, number: &str, tint: f32) {
    let wall = shade([0.64, 0.66, 0.60], tint);
    let roof = shade([0.47, 0.52, 0.46], tint);
    let hw = h * 0.40;
    let ah = h - hw;
    let r = (sx * sx + ah * ah) / (2.0 * ah);
    let yc = h - r;
    let phi0 = (sx / r).asin();
    let n = 12;
    let mut prof = vec![Vec2::new(-sx, 0.0)];
    for k in 0..=n {
        let phi = -phi0 + 2.0 * phi0 * k as f32 / n as f32;
        prof.push(Vec2::new(r * phi.sin(), yc + r * phi.cos()));
    }
    prof.push(Vec2::new(sx, 0.0));
    let walls = |k: usize| if k == 0 || k == n + 1 { wall } else { roof };
    shell(m, f, &prof, -sz, sz, 8, walls);
    // end walls
    let front = shade([0.70, 0.71, 0.66], tint);
    end_wall(m, f, &prof, -sz, front);
    end_wall(m, f, &prof, sz, shade(front, 0.95));
    // plinth
    f.bx(m, Vec3::new(-sx - 1.0, -0.6, -sz - 1.5), Vec3::new(sx + 1.0, 0.12, sz + 1.0), CONCRETE);
    // sliding doors (4 leaves) under a header beam
    let arch_y = |x: f32| yc + (r * r - x * x).max(0.0).sqrt();
    let dw = sx * 0.9;
    let dh = (arch_y(dw) - 0.9).min(h * 0.72);
    let leaves = 4;
    for k in 0..leaves {
        let x0 = -dw + 2.0 * dw * k as f32 / leaves as f32;
        let x1 = x0 + 2.0 * dw / leaves as f32 - 0.18;
        let tone = [1.0, 0.95, 1.02, 0.97][k];
        f.bx(m, Vec3::new(x0, 0.1, -sz - 0.35), Vec3::new(x1, dh, -sz - 0.05), shade([0.42, 0.47, 0.43], tone * tint));
        // vertical stiffener ribs
        for q in 1..3 {
            let x = x0 + (x1 - x0) * q as f32 / 3.0;
            f.bx(m, Vec3::new(x - 0.08, 0.1, -sz - 0.42), Vec3::new(x + 0.08, dh, -sz - 0.33), shade([0.36, 0.40, 0.37], tint));
        }
    }
    f.bx(m, Vec3::new(-dw - 0.3, dh, -sz - 0.5), Vec3::new(dw + 0.3, dh + 0.9, -sz), shade([0.33, 0.35, 0.34], tint));
    // door track
    f.bx(m, Vec3::new(-sx - 0.5, 0.0, -sz - 0.6), Vec3::new(sx + 0.5, 0.12, -sz - 0.4), DARK);
    // hangar number on the header wall above the doors
    let ny = dh + 0.9 + (arch_y(0.0) - dh - 0.9) * 0.45;
    if arch_y(0.0) - dh > 3.5 {
        wall_text(m, f, number, 0.0, ny, -sz - 0.03, ((arch_y(0.0) - dh - 0.9) * 0.55).min(4.0), [0.95, 0.95, 0.92]);
    }
    // back door
    f.bx(m, Vec3::new(-1.2, 0.0, sz), Vec3::new(1.2, 2.4, sz + 0.12), DARK);
    // lean-to workshop with a window band
    let lx = sx + 5.0;
    f.bx(m, Vec3::new(sx - 0.2, 0.0, -sz * 0.55), Vec3::new(lx, 4.2, sz * 0.75), shade([0.76, 0.75, 0.70], tint));
    f.bx(m, Vec3::new(sx - 0.2, 4.2, -sz * 0.55 - 0.3), Vec3::new(lx + 0.3, 4.5, sz * 0.75 + 0.3), [0.33, 0.34, 0.36]);
    f.bx(m, Vec3::new(lx, 1.6, -sz * 0.45), Vec3::new(lx + 0.06, 2.8, sz * 0.65), GLASS);
    f.bx(m, Vec3::new(sx + 1.0, 0.0, -sz * 0.55 - 0.06), Vec3::new(sx + 2.4, 2.3, -sz * 0.55), DARK);
}

/// Hardened aircraft shelter: thick concrete half-ellipse vault with blast doors
pub fn shelter(m: &mut MeshBuilder, f: &Frame, sx: f32, sz: f32, h: f32) {
    let n = 12;
    let mut prof = Vec::new();
    for k in 0..=n {
        let a = std::f32::consts::PI * (1.0 - k as f32 / n as f32);
        prof.push(Vec2::new(sx * a.cos(), h * a.sin().powf(0.8)));
    }
    let conc = |k: usize| shade(CONCRETE, 0.92 + 0.08 * ((k as f32 * 1.7).sin() * 0.5 + 0.5));
    shell(m, f, &prof, -sz, sz, 5, conc);
    end_wall(m, f, &prof, sz, shade(CONCRETE, 0.9));
    // front headwall: a frame around the door opening
    let mut front = prof.clone();
    front.push(Vec2::new(-sx, 0.0));
    end_wall(m, f, &prof, -sz, shade(CONCRETE, 1.04));
    f.bx(m, Vec3::new(-sx - 0.6, 0.0, -sz - 1.2), Vec3::new(-sx * 0.82, h * 0.72, -sz), shade(CONCRETE, 1.06));
    f.bx(m, Vec3::new(sx * 0.82, 0.0, -sz - 1.2), Vec3::new(sx + 0.6, h * 0.72, -sz), shade(CONCRETE, 1.06));
    // two steel blast door leaves
    let dh = h * 0.66;
    f.bx(m, Vec3::new(-sx * 0.82, 0.05, -sz - 1.0), Vec3::new(-0.08, dh, -sz - 0.2), [0.40, 0.43, 0.38]);
    f.bx(m, Vec3::new(0.08, 0.05, -sz - 1.0), Vec3::new(sx * 0.82, dh, -sz - 0.2), [0.38, 0.41, 0.36]);
    for x in [-sx * 0.6, -sx * 0.3, sx * 0.3, sx * 0.6] {
        f.bx(m, Vec3::new(x - 0.1, 0.05, -sz - 1.1), Vec3::new(x + 0.1, dh, -sz - 0.95), [0.32, 0.34, 0.30]);
    }
    f.bx(m, Vec3::new(-sx * 0.9, dh, -sz - 1.2), Vec3::new(sx * 0.9, dh + 0.8, -sz), shade(CONCRETE, 0.9));
    // exhaust vent block at the rear
    f.bx(m, Vec3::new(-3.0, 0.0, sz), Vec3::new(3.0, 4.5, sz + 3.0), shade(CONCRETE, 0.95));
    f.bx(m, Vec3::new(-2.2, 1.0, sz + 3.0), Vec3::new(2.2, 3.8, sz + 3.05), DARK);
    f.bx(m, Vec3::new(-sx - 1.0, -0.6, -sz - 1.5), Vec3::new(sx + 1.0, 0.1, sz + 3.5), shade(CONCRETE, 0.97));
}

/// Control tower: two-storey base, shaft, octagonal glass cab with a catwalk, roof masts.
/// Glass goes into `glass` (drawn glossy).
pub fn tower(m: &mut MeshBuilder, glass: &mut MeshBuilder, f: &Frame, h: f32) -> Vec3 {
    let wall = [0.86, 0.84, 0.79];
    // base block behind the shaft
    f.bx(m, Vec3::new(-10.0, -0.5, -2.0), Vec3::new(10.0, 6.6, 12.0), wall);
    f.bx(m, Vec3::new(-10.3, 6.6, -2.3), Vec3::new(10.3, 7.2, 12.3), [0.40, 0.40, 0.42]);
    for y in [1.2f32, 4.4] {
        f.bx(glass, Vec3::new(-9.0, y, -2.08), Vec3::new(9.0, y + 1.4, -2.0), GLASS);
        f.bx(glass, Vec3::new(-9.0, y, 12.0), Vec3::new(9.0, y + 1.4, 12.08), GLASS);
        f.bx(glass, Vec3::new(10.0, y, 0.0), Vec3::new(10.08, y + 1.4, 10.0), GLASS);
    }
    f.bx(m, Vec3::new(-1.5, 0.0, -3.2), Vec3::new(1.5, 2.6, -2.0), [0.30, 0.31, 0.33]);
    f.bx(m, Vec3::new(-2.5, 2.6, -4.0), Vec3::new(2.5, 2.9, -2.0), [0.50, 0.50, 0.52]);
    // shaft
    let top = h - 6.5;
    f.bx(m, Vec3::new(-3.0, 0.0, -3.0), Vec3::new(3.0, top, 3.0), [0.82, 0.81, 0.77]);
    f.bx(glass, Vec3::new(-0.7, 7.5, -3.06), Vec3::new(0.7, top - 1.0, -3.0), GLASS);
    let oct = |r: f32| -> Vec<Vec2> { (0..8).map(|k| { let a = (k as f32 + 0.5) / 8.0 * std::f32::consts::TAU; Vec2::new(a.cos() * r, a.sin() * r) }).collect() };
    let ring = |m: &mut MeshBuilder, r0: f32, r1: f32, y0: f32, y1: f32, col: [f32; 3]| {
        let (a, b) = (oct(r0), oct(r1));
        for k in 0..8 {
            let j = (k + 1) % 8;
            m.quad(f.p(a[k].x, y0, a[k].y), f.p(a[j].x, y0, a[j].y), f.p(b[j].x, y1, b[j].y), f.p(b[k].x, y1, b[k].y), rgb(col));
        }
    };
    let cap = |m: &mut MeshBuilder, r: f32, y: f32, col: [f32; 3]| {
        let a = oct(r);
        for k in 0..8 {
            let j = (k + 1) % 8;
            m.tri(f.p(0.0, y, 0.0), f.p(a[j].x, y, a[j].y), f.p(a[k].x, y, a[k].y), rgb(col));
        }
    };
    // cab floor + catwalk
    ring(m, 4.2, 6.0, top - 0.6, top, [0.36, 0.37, 0.39]);
    cap(m, 6.0, top, [0.42, 0.42, 0.44]);
    ring(m, 6.0, 6.0, top, top + 1.0, [0.70, 0.71, 0.72]);
    cap(m, 4.2, top - 0.6, [0.30, 0.30, 0.32]);
    // glass cab leaning outwards, with mullions
    ring(glass, 4.5, 5.2, top, top + 3.4, GLASS);
    for p in oct(4.85) {
        m.cube(f.atr(p.x, top + 1.7, p.y, Quat::from_rotation_y(-p.y.atan2(p.x))), Vec3::new(0.12, 1.72, 0.12), rgb([0.25, 0.26, 0.28]));
    }
    // roof with overhang
    ring(m, 5.8, 5.8, top + 3.4, top + 4.1, [0.30, 0.31, 0.33]);
    cap(m, 5.8, top + 4.1, [0.38, 0.38, 0.40]);
    cap(m, 5.8, top + 3.4, [0.30, 0.31, 0.33]);
    f.bx(m, Vec3::new(-1.5, top + 4.1, -1.5), Vec3::new(1.5, top + 5.0, 1.5), [0.55, 0.55, 0.56]);
    // masts
    m.cylinder(f.at(0.0, top + 7.0, 0.0), 0.09, 2.2, 5, rgb([0.80, 0.80, 0.80]), rgb([0.8; 3]));
    m.cylinder(f.at(2.5, top + 5.6, 1.5), 0.06, 1.5, 4, rgb([0.80, 0.80, 0.80]), rgb([0.8; 3]));
    m.frustum(f.atr(-2.6, top + 4.6, 1.0, Quat::from_rotation_x(-0.9)), 0.6, 0.05, 0.25, 8, rgb([0.9, 0.9, 0.9]), rgb([0.8, 0.8, 0.8]));
    f.p(0.0, top + 9.3, 0.0)
}

/// Flat-roofed office / ops building (`garage`: fire station with roll-up doors at the front)
#[allow(clippy::too_many_arguments)]
pub fn office(m: &mut MeshBuilder, glass: &mut MeshBuilder, f: &Frame, sx: f32, sz: f32, h: f32, wall: [f32; 3], garage: bool) {
    f.bx(m, Vec3::new(-sx, -0.6, -sz), Vec3::new(sx, h, sz), wall);
    // roof slab, parapet
    f.bx(m, Vec3::new(-sx + 0.3, h, -sz + 0.3), Vec3::new(sx - 0.3, h + 0.15, sz - 0.3), [0.33, 0.33, 0.35]);
    let pc = shade(wall, 0.9);
    f.bx(m, Vec3::new(-sx, h, -sz), Vec3::new(sx, h + 0.7, -sz + 0.3), pc);
    f.bx(m, Vec3::new(-sx, h, sz - 0.3), Vec3::new(sx, h + 0.7, sz), pc);
    f.bx(m, Vec3::new(-sx, h, -sz), Vec3::new(-sx + 0.3, h + 0.7, sz), pc);
    f.bx(m, Vec3::new(sx - 0.3, h, -sz), Vec3::new(sx, h + 0.7, sz), pc);
    // rooftop plant
    f.bx(m, Vec3::new(-sx * 0.5, h + 0.15, 0.0), Vec3::new(-sx * 0.5 + 2.4, h + 1.4, 1.8), [0.62, 0.63, 0.64]);
    f.bx(m, Vec3::new(sx * 0.3, h + 0.15, -1.5), Vec3::new(sx * 0.3 + 1.6, h + 1.1, 0.0), [0.58, 0.59, 0.60]);
    let floors = ((h / 3.2).floor() as usize).max(1);
    for k in 0..floors {
        let y = k as f32 * 3.2 + 1.1;
        let x0 = if garage && k == 0 { sx * 0.05 } else { -sx + 1.0 };
        f.bx(glass, Vec3::new(x0, y, -sz - 0.06), Vec3::new(sx - 1.0, y + 1.3, -sz), GLASS);
        f.bx(glass, Vec3::new(-sx + 1.0, y, sz), Vec3::new(sx - 1.0, y + 1.3, sz + 0.06), GLASS);
        f.bx(glass, Vec3::new(-sx - 0.06, y, -sz + 1.0), Vec3::new(-sx, y + 1.3, sz - 1.0), GLASS);
        f.bx(glass, Vec3::new(sx, y, -sz + 1.0), Vec3::new(sx + 0.06, y + 1.3, sz - 1.0), GLASS);
    }
    if garage {
        for k in 0..3 {
            let x0 = -sx + 1.0 + k as f32 * 5.2;
            f.bx(m, Vec3::new(x0, 0.0, -sz - 0.1), Vec3::new(x0 + 4.4, 4.4, -sz), [0.72, 0.14, 0.10]);
            for q in 1..5 {
                let y = q as f32 * 0.88;
                f.bx(m, Vec3::new(x0, y - 0.04, -sz - 0.14), Vec3::new(x0 + 4.4, y + 0.04, -sz - 0.1), [0.55, 0.10, 0.08]);
            }
        }
    } else {
        f.bx(m, Vec3::new(-1.0, 0.0, -sz - 0.1), Vec3::new(1.0, 2.3, -sz), [0.28, 0.30, 0.32]);
        f.bx(m, Vec3::new(-2.0, 2.6, -sz - 1.6), Vec3::new(2.0, 2.85, -sz), [0.55, 0.55, 0.56]);
    }
}

/// Vertical fuel tank with a conical roof, ring stiffeners, a ladder and a bund wall
pub fn fuel_tank(m: &mut MeshBuilder, f: &Frame, r: f32, h: f32) {
    let white = [0.86, 0.87, 0.85];
    m.cylinder(f.at(0.0, h * 0.5, 0.0), r, h * 0.5, 16, rgb(white), rgb(white));
    for y in [h * 0.33, h * 0.66] {
        m.cylinder(f.at(0.0, y, 0.0), r + 0.06, 0.12, 16, rgb([0.74, 0.75, 0.74]), rgb([0.74, 0.75, 0.74]));
    }
    m.frustum(f.at(0.0, h + 0.6, 0.0), r + 0.1, 0.8, 0.6, 16, rgb([0.78, 0.79, 0.78]), rgb([0.78, 0.79, 0.78]));
    f.bx(m, Vec3::new(r - 0.1, 0.0, -0.4), Vec3::new(r + 0.6, h + 0.3, 0.4), [0.55, 0.56, 0.55]);
    let b = r + 2.3;
    let wc = shade(CONCRETE, 0.95);
    f.bx(m, Vec3::new(-b, -0.5, -b), Vec3::new(b, 1.0, -b + 0.3), wc);
    f.bx(m, Vec3::new(-b, -0.5, b - 0.3), Vec3::new(b, 1.0, b), wc);
    f.bx(m, Vec3::new(-b, -0.5, -b), Vec3::new(-b + 0.3, 1.0, b), wc);
    f.bx(m, Vec3::new(b - 0.3, -0.5, -b), Vec3::new(b, 1.0, b), wc);
    f.bx(m, Vec3::new(-b, -0.5, -b), Vec3::new(b, 0.05, b), shade(CONCRETE, 0.85));
}

/// Radome on a braced steel tower with an equipment hut; returns the top point
pub fn radome(m: &mut MeshBuilder, f: &Frame, s: f32, h: f32) -> Vec3 {
    let steel = [0.62, 0.63, 0.64];
    let l = s * 0.7;
    let top = h - 1.0;
    for (x, z) in [(-l, -l), (l, -l), (l, l), (-l, l)] {
        f.bx(m, Vec3::new(x - 0.25, 0.0, z - 0.25), Vec3::new(x + 0.25, top, z + 0.25), steel);
    }
    // cross bracing on each face
    for lvl in 0..2 {
        let (y0, y1) = (lvl as f32 * top * 0.5, (lvl + 1) as f32 * top * 0.5);
        for side in 0..4 {
            let rot = Quat::from_rotation_y(side as f32 * std::f32::consts::FRAC_PI_2);
            let a = rot * Vec3::new(-l, y0, -l);
            let b = rot * Vec3::new(l, y1, -l);
            let c = rot * Vec3::new(l, y0, -l);
            let d = rot * Vec3::new(-l, y1, -l);
            for (p, q) in [(a, b), (c, d)] {
                let mid = (p + q) * 0.5;
                let dir = q - p;
                let len = dir.length();
                let r = Quat::from_rotation_arc(Vec3::Y, dir / len);
                m.cube(f.m * Mat4::from_rotation_translation(r, mid), Vec3::new(0.09, len * 0.5, 0.09), rgb(steel));
            }
        }
        f.bx(m, Vec3::new(-l, y1 - 0.15, -l), Vec3::new(l, y1 + 0.15, l), steel);
    }
    f.bx(m, Vec3::new(-s - 0.4, top, -s - 0.4), Vec3::new(s + 0.4, top + 0.5, s + 0.4), [0.50, 0.51, 0.52]);
    let rr = s * 1.05;
    m.blob(f.at(0.0, top + 0.5 + rr * 0.75, 0.0), Vec3::splat(rr), 7, 12, rgb([0.94, 0.94, 0.93]));
    f.bx(m, Vec3::new(-s - 3.5, -0.4, -2.0), Vec3::new(-s - 0.5, 2.8, 2.0), [0.76, 0.77, 0.72]);
    f.p(0.0, top + 0.5 + rr * 1.75, 0.0)
}

/// Surveillance radar antenna (rotates about local Y at the origin): curved reflector,
/// feed boom and turntable
pub fn radar_antenna(m: &mut MeshBuilder) {
    let grey = [0.72, 0.74, 0.76];
    let n = 8;
    let (w, rad) = (9.0f32, 7.0f32);
    let span = w / rad;
    for k in 0..n {
        let a0 = -span * 0.5 + span * k as f32 / n as f32;
        let a1 = a0 + span / n as f32;
        let p = |a: f32, y: f32| Vec3::new(a.sin() * rad, y, rad - a.cos() * rad - 1.0 + y * 0.25);
        let c = rgb(shade(grey, 0.95 + 0.05 * (k % 2) as f32));
        m.quad(p(a0, 1.0), p(a1, 1.0), p(a1, 3.6), p(a0, 3.6), c);
    }
    m.cube(Mat4::from_translation(Vec3::new(0.0, 1.2, -1.6)), Vec3::new(0.1, 0.1, 1.4), rgb(DARK));
    m.cube(Mat4::from_translation(Vec3::new(0.0, 1.2, -3.0)), Vec3::new(0.35, 0.3, 0.3), rgb(grey));
    m.cube(Mat4::from_translation(Vec3::new(0.0, 0.6, 0.0)), Vec3::new(0.8, 0.6, 0.8), rgb([0.5, 0.52, 0.54]));
}

/// Lattice tower for the rotating antenna (height h); antenna sits on top
pub fn lattice_tower(m: &mut MeshBuilder, f: &Frame, h: f32) {
    let steel = [0.58, 0.59, 0.60];
    let l = 1.6;
    for (x, z) in [(-l, -l), (l, -l), (l, l), (-l, l)] {
        let lean = Quat::from_rotation_arc(Vec3::Y, Vec3::new(-x * 0.06, 1.0, -z * 0.06).normalize());
        m.cube(f.atr(x * 0.97, h * 0.5, z * 0.97, lean), Vec3::new(0.12, h * 0.5, 0.12), rgb(steel));
    }
    for k in 1..4 {
        let y = h * k as f32 / 4.0;
        f.bx(m, Vec3::new(-l, y - 0.08, -l), Vec3::new(l, y + 0.08, l), steel);
    }
    f.bx(m, Vec3::new(-l - 0.5, h, -l - 0.5), Vec3::new(l + 0.5, h + 0.3, l + 0.5), [0.45, 0.46, 0.47]);
    f.bx(m, Vec3::new(-2.5, -0.3, -2.5), Vec3::new(2.5, 0.2, 2.5), CONCRETE);
}

/// Windsock sleeve along local +X from the pivot: 5 alternating orange / white bands
pub fn windsock_sleeve(m: &mut MeshBuilder) {
    let len = 3.6;
    let rot = Quat::from_rotation_z(-std::f32::consts::FRAC_PI_2);
    for k in 0..5 {
        let t0 = k as f32 / 5.0;
        let t1 = (k + 1) as f32 / 5.0;
        let r0 = 0.45 - 0.22 * t0;
        let r1 = 0.45 - 0.22 * t1;
        let col = if k % 2 == 0 { [0.95, 0.40, 0.10] } else { [0.95, 0.95, 0.93] };
        let x = (t0 + t1) * 0.5 * len + 0.25;
        m.frustum(Mat4::from_rotation_translation(rot, Vec3::new(x, 0.0, 0.0)), r0, r1, len * 0.1, 10, rgb(col), rgb(col));
    }
    // mouth ring
    m.frustum(Mat4::from_rotation_translation(rot, Vec3::new(0.2, 0.0, 0.0)), 0.48, 0.48, 0.05, 10, rgb([0.3, 0.3, 0.3]), rgb([0.3, 0.3, 0.3]));
}

pub fn windsock_pole(m: &mut MeshBuilder, f: &Frame, h: f32) {
    f.bx(m, Vec3::new(-1.0, -0.5, -1.0), Vec3::new(1.0, 0.15, 1.0), CONCRETE);
    for k in 0..4 {
        let y0 = k as f32 * h / 4.0;
        let col = if k % 2 == 0 { [0.95, 0.95, 0.93] } else { [0.92, 0.40, 0.12] };
        m.cylinder(f.at(0.0, y0 + h / 8.0, 0.0), 0.08, h / 8.0, 6, rgb(col), rgb(col));
    }
}

fn wheels(m: &mut MeshBuilder, f: &Frame, xs: f32, zs: &[f32], r: f32) {
    let rot = Quat::from_rotation_z(std::f32::consts::FRAC_PI_2);
    for &z in zs {
        for x in [-xs, xs] {
            m.cylinder(f.atr(x, r, z, rot), r, 0.18, 8, rgb([0.10, 0.10, 0.11]), rgb([0.35, 0.35, 0.36]));
        }
    }
}

/// Car facing local -Z
pub fn car(m: &mut MeshBuilder, f: &Frame, col: [f32; 3]) {
    f.bx(m, Vec3::new(-0.88, 0.35, -2.2), Vec3::new(0.88, 1.0, 2.2), col);
    m.box_tapered(f.at(0.0, 1.32, 0.2), Vec3::new(0.82, 0.32, 1.15), 0.82, rgb(shade(col, 0.95)));
    f.bx(m, Vec3::new(-0.8, 1.05, -0.95), Vec3::new(0.8, 1.55, -0.9), GLASS);
    wheels(m, f, 0.8, &[-1.4, 1.4], 0.34);
}

/// Fuel bowser: cab + tank, facing local -Z
pub fn tanker(m: &mut MeshBuilder, f: &Frame) {
    f.bx(m, Vec3::new(-1.25, 0.6, -4.6), Vec3::new(1.25, 2.9, -2.6), [0.86, 0.86, 0.84]);
    f.bx(m, Vec3::new(-1.15, 1.9, -4.65), Vec3::new(1.15, 2.6, -4.6), GLASS);
    f.bx(m, Vec3::new(-1.0, 0.5, -2.6), Vec3::new(1.0, 0.9, 4.3), DARK);
    let rot = Quat::from_rotation_x(std::f32::consts::FRAC_PI_2);
    m.cylinder(f.atr(0.0, 2.0, 0.9, rot), 1.15, 3.3, 12, rgb([0.80, 0.82, 0.80]), rgb([0.70, 0.72, 0.70]));
    f.bx(m, Vec3::new(-1.2, 1.4, 4.1), Vec3::new(1.2, 1.6, 4.35), [0.9, 0.75, 0.15]);
    wheels(m, f, 1.05, &[-3.6, 1.8, 3.3], 0.5);
}

/// Airport fire engine (red), facing local -Z
pub fn fire_truck(m: &mut MeshBuilder, f: &Frame) {
    let red = [0.78, 0.12, 0.08];
    f.bx(m, Vec3::new(-1.3, 0.7, -5.0), Vec3::new(1.3, 3.2, 4.6), red);
    f.bx(m, Vec3::new(-1.2, 2.1, -5.05), Vec3::new(1.2, 2.9, -5.0), GLASS);
    f.bx(m, Vec3::new(-1.31, 1.3, -1.5), Vec3::new(1.31, 1.45, 4.0), [0.92, 0.92, 0.88]);
    f.bx(m, Vec3::new(-0.7, 3.2, -4.4), Vec3::new(0.7, 3.4, -4.0), [0.2, 0.3, 0.9]);
    f.bx(m, Vec3::new(-0.3, 3.2, 1.0), Vec3::new(0.3, 3.7, 2.6), [0.85, 0.85, 0.85]);
    wheels(m, f, 1.15, &[-3.6, 1.2, 3.2], 0.6);
}

/// Aircraft tug / small service vehicle, facing local -Z
pub fn tug(m: &mut MeshBuilder, f: &Frame, col: [f32; 3]) {
    f.bx(m, Vec3::new(-1.0, 0.35, -1.8), Vec3::new(1.0, 1.1, 1.8), col);
    f.bx(m, Vec3::new(-0.8, 1.1, 0.4), Vec3::new(0.8, 2.0, 1.6), shade(col, 0.9));
    f.bx(m, Vec3::new(-0.75, 1.2, 0.35), Vec3::new(0.75, 1.9, 0.4), GLASS);
    wheels(m, f, 0.9, &[-1.1, 1.1], 0.4);
}

/// Small raised light fixture (edge / threshold light) with a lens colour
pub fn light_fixture(m: &mut MeshBuilder, p: Vec3, lens: [f32; 3]) {
    m.cylinder(Mat4::from_translation(p + Vec3::Y * 0.15), 0.07, 0.15, 5, rgb([0.85, 0.82, 0.30]), rgb([0.85, 0.82, 0.30]));
    m.cylinder(Mat4::from_translation(p + Vec3::Y * 0.36), 0.13, 0.06, 6, rgb(lens), rgb(lens));
}
