//! Surface details on the F-35A skin: panel / door outlines (weapons bays with sawtooth ends,
//! the air-refuelling receptacle door on the spine), the gun bulge on the upper left, the
//! faceted targeting window under the chin, blade antennas, and the dim position and
//! formation lights (drawn separately, unlit). Generic low-visibility only: no markings.
use super::f35_body::{self as body, Mode, I_B, I_C, I_TOP};
use super::f35_parts as parts;
use super::loft;
use super::paint;
use crate::render::mesh::{rgb, MeshBuilder};
use macroquad::math::{Mat4, Quat, Vec2, Vec3};

/// Height of the fuselage's lower (belly) surface at |x|, z (aft of the intake lip)
fn belly_y(x: f32, z: f32) -> f32 {
    let h = body::half_section(z, Mode::Cowl);
    surface_y(&h[0..=I_B], x.abs())
}

/// Height of the upper surface at |x|, z (chine .. top centre)
fn upper_y(x: f32, z: f32) -> f32 {
    let h = body::half_section(z, Mode::Cowl);
    let mut pts: Vec<Vec2> = h[I_C..=I_TOP].to_vec();
    pts.reverse();
    surface_y(&pts, x.abs())
}

/// Linear interpolation of y over a polyline with increasing x
fn surface_y(pts: &[Vec2], x: f32) -> f32 {
    for w in pts.windows(2) {
        let (a, b) = (w[0], w[1]);
        if (x >= a.x && x <= b.x) || (x <= a.x && x >= b.x) {
            let t = if (b.x - a.x).abs() < 1e-5 { 0.0 } else { (x - a.x) / (b.x - a.x) };
            return a.y + (b.y - a.y) * t;
        }
    }
    pts.last().map(|p| p.y).unwrap_or(0.0)
}

/// A thin line on the skin from `a` to `b` (x, z), `surf` gives the surface height, `off` the
/// signed lift off the skin (negative below the belly)
fn line(m: &mut MeshBuilder, a: Vec2, b: Vec2, surf: &dyn Fn(f32, f32) -> f32, off: f32, w: f32, col: [u8; 4]) {
    let n = (((b - a).length() / 0.25).ceil() as usize).max(1);
    let d = (b - a).normalize_or_zero();
    let side = Vec2::new(-d.y, d.x) * (w * 0.5);
    for i in 0..n {
        let p0 = a.lerp(b, i as f32 / n as f32);
        let p1 = a.lerp(b, (i + 1) as f32 / n as f32);
        let q = |p: Vec2| Vec3::new(p.x, surf(p.x, p.y) + off, p.y);
        m.quad(q(p0 - side), q(p1 - side), q(p1 + side), q(p0 + side), col);
    }
}

/// Closed polyline outline
fn outline(m: &mut MeshBuilder, pts: &[Vec2], surf: &dyn Fn(f32, f32) -> f32, off: f32, w: f32, col: [u8; 4]) {
    for i in 0..pts.len() {
        line(m, pts[i], pts[(i + 1) % pts.len()], surf, off, w, col);
    }
}

/// Rectangle x0..x1, z0..z1 with sawtooth fore and aft ends (`teeth` per end)
fn sawtooth_panel(x0: f32, x1: f32, z0: f32, z1: f32, teeth: usize, depth: f32) -> Vec<Vec2> {
    let mut p = Vec::new();
    for k in 0..=teeth * 2 {
        let x = x0 + (x1 - x0) * k as f32 / (teeth * 2) as f32;
        p.push(Vec2::new(x, z0 - if k % 2 == 1 { depth } else { 0.0 }));
    }
    for k in 0..=teeth * 2 {
        let x = x1 - (x1 - x0) * k as f32 / (teeth * 2) as f32;
        p.push(Vec2::new(x, z1 + if k % 2 == 1 { depth } else { 0.0 }));
    }
    p
}

pub fn build_details(m: &mut MeshBuilder) {
    let seam = rgb(paint::shade_skin(0.72));
    let belly = |x: f32, z: f32| belly_y(x, z);
    let top = |x: f32, z: f32| upper_y(x, z);
    // weapons bays: two bays side by side, each closed by an inner and an outer door
    for s in [-1.0f32, 1.0] {
        let (xi, xo) = (0.08 * s, 0.92 * s);
        let (a, b) = if s > 0.0 { (xi, xo) } else { (xo, xi) };
        outline(m, &sawtooth_panel(a, b, -3.0, 0.0, 3, 0.12), &belly, -0.004, 0.014, seam);
        line(m, Vec2::new(0.42 * s, -3.0), Vec2::new(0.42 * s, 0.0), &belly, -0.004, 0.012, seam);
    }
    // nose-gear area access panels and the belly keel seam
    line(m, Vec2::new(0.0, -4.6), Vec2::new(0.0, -3.1), &belly, -0.004, 0.01, seam);
    // spine: air-refuelling receptacle door (closed) and a few access panels
    outline(m, &[Vec2::new(-0.13, -2.25), Vec2::new(0.13, -2.25), Vec2::new(0.13, -1.55), Vec2::new(-0.13, -1.55)], &top, 0.004, 0.012, seam);
    outline(m, &sawtooth_panel(-0.32, 0.32, 0.4, 1.4, 2, 0.08), &top, 0.004, 0.012, seam);
    for s in [-1.0f32, 1.0] {
        outline(m, &[Vec2::new(0.55 * s, -1.2), Vec2::new(0.85 * s, -1.2), Vec2::new(0.85 * s, -0.5), Vec2::new(0.55 * s, -0.5)], &top, 0.004, 0.01, seam);
    }
    // gun bulge on the upper left over the wing root, with the closed muzzle door at its front
    let gx = -1.08;
    let gz = -0.65;
    let gy = upper_y(gx, gz);
    loft::ellipsoid(m, Mat4::from_translation(Vec3::new(gx, gy - 0.02, gz)) * Mat4::from_quat(Quat::from_rotation_z(0.45)), Vec3::new(0.11, 0.07, 1.05), 6, 14, rgb(paint::SKIN));
    loft::ellipsoid(m, Mat4::from_translation(Vec3::new(gx - 0.005, gy + 0.03, gz - 0.92)) * Mat4::from_quat(Quat::from_rotation_z(0.45)), Vec3::new(0.06, 0.03, 0.12), 4, 8, rgb(paint::EDGE));
    // targeting window under the chin: a faceted sapphire bump
    let ez = -7.0;
    let ey = belly_y(0.0, ez);
    loft::ellipsoid(m, Mat4::from_translation(Vec3::new(0.0, ey + 0.02, ez)), Vec3::new(0.15, 0.085, 0.24), 3, 7, rgb([0.10, 0.09, 0.07]));
    // blade antennas: spine and belly
    for (z, up) in [(-0.9f32, true), (1.8, true), (-4.3, false), (-1.0, false)] {
        let y = if up { upper_y(0.0, z) } else { belly_y(0.0, z) };
        let sy = if up { 1.0 } else { -1.0 };
        let base = Vec3::new(0.0, y, z);
        let pts = [base + Vec3::new(0.0, 0.0, -0.10), base + Vec3::new(0.0, 0.0, 0.14), base + Vec3::new(0.0, sy * 0.16, 0.16), base + Vec3::new(0.0, sy * 0.16, 0.06)];
        for x in [-0.008f32, 0.008] {
            let q: Vec<Vec3> = pts.iter().map(|p| *p + Vec3::X * x).collect();
            m.quad(q[0], q[1], q[2], q[3], rgb(paint::EDGE));
        }
    }
}

/// Position lights (red left wingtip, green right, white tail) and formation light strips
/// (forebody sides): grey levels; the caller tints them per light colour
pub struct Lights {
    pub red: MeshBuilder,
    pub green: MeshBuilder,
    pub white: MeshBuilder,
    pub strips: MeshBuilder,
}

pub fn build_lights() -> Lights {
    let mut red = MeshBuilder::new();
    let mut green = MeshBuilder::new();
    let mut white = MeshBuilder::new();
    let mut strips = MeshBuilder::new();
    let lamp = rgb([1.0, 1.0, 1.0]);
    let tip_y = parts::WING_Y0 - (parts::WING_TIP_X - parts::WING_ROOT_X) * parts::ANHEDRAL.tan();
    let tip = Vec3::new(parts::WING_TIP_X - 0.04, tip_y, parts::WING_TIP_LE + 0.25);
    loft::boxed(&mut green, Mat4::from_translation(tip), Vec3::new(0.02, 0.02, 0.06), lamp);
    loft::boxed(&mut red, Mat4::from_translation(tip * Vec3::new(-1.0, 1.0, 1.0)), Vec3::new(0.02, 0.02, 0.06), lamp);
    loft::boxed(&mut white, Mat4::from_translation(Vec3::new(0.95, 0.30, 6.05)), Vec3::new(0.03, 0.02, 0.02), lamp);
    // formation strips on the forebody sides above the chine
    for s in [-1.0f32, 1.0] {
        let z = -5.2;
        let h = body::half_section(z, Mode::Fore);
        let x = (h[I_C].x + 0.004) * s;
        let y = h[I_C].y + 0.09;
        let t = Mat4::from_translation(Vec3::new(x, y, z)) * Mat4::from_quat(Quat::from_rotation_z(s * -0.5));
        loft::boxed(&mut strips, t, Vec3::new(0.004, 0.018, 0.25), lamp);
    }
    Lights { red, green, white, strips }
}
