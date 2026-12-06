//! Airfield lights as glowing points: camera-facing emissive hexagons (unlit, tint > 1 so they
//! bloom) that never shrink below ~1.5 px, so the runway reads from many kilometres out.
//! Directional fixtures behave like the real ones: threshold bars show green from the
//! approach and red from the runway, approach lights are only seen from the approach, and
//! each PAPI unit turns white or red with the viewer's elevation angle.
use crate::render::gpu::{DrawParams, Environment, Gpu, View};
use crate::render::mesh::{rgb, Vertex};
use macroquad::math::{Mat4, Vec3};

#[derive(Clone, Copy, Debug)]
pub enum LightKind {
    /// Always on, seen from everywhere
    Steady,
    /// Seen only from the half-space `out` points into
    Directional { out: Vec3 },
    /// Green from the `out` side (approach), red from the other side (runway end)
    Threshold { out: Vec3 },
    /// PAPI unit: white above `angle` (deg) seen from the `out` side, red below
    Papi { out: Vec3, angle: f32 },
    /// On for `on` seconds every `period`, starting at `phase`
    Flash { period: f32, phase: f32, on: f32 },
}

#[derive(Clone, Copy, Debug)]
pub struct Light {
    pub pos: Vec3,
    pub color: [f32; 3],
    pub kind: LightKind,
    /// Physical radius of the lit lens (m)
    pub size: f32,
    /// Farther than this it is not drawn (m)
    pub range: f32,
}

impl Light {
    pub fn new(pos: Vec3, color: [f32; 3], kind: LightKind, size: f32, range: f32) -> Light {
        Light { pos, color, kind, size, range }
    }
}

// Colours are scaled so the brightest channel times the 1.7 emissive tint lands just above
// 1.0: brighter values would clip in the 8-bit target and shift the hue (green -> cyan).
pub const WHITE: [f32; 3] = [0.60, 0.57, 0.50];
pub const GREEN: [f32; 3] = [0.10, 0.60, 0.26];
pub const RED: [f32; 3] = [0.60, 0.08, 0.05];
pub const BLUE: [f32; 3] = [0.15, 0.25, 0.60];
pub const YELLOW: [f32; 3] = [0.60, 0.45, 0.09];

/// Colour of a light for the viewer at `eye` at time `t` (None = not visible / dark)
fn shade(l: &Light, eye: Vec3, t: f32) -> Option<[f32; 3]> {
    match l.kind {
        LightKind::Steady => Some(l.color),
        LightKind::Directional { out } => ((eye - l.pos).dot(out) > 0.0).then_some(l.color),
        LightKind::Threshold { out } => Some(if (eye - l.pos).dot(out) > 0.0 { GREEN } else { RED }),
        LightKind::Papi { out, angle } => {
            let d = eye - l.pos;
            let h = Vec3::new(d.x, 0.0, d.z);
            let hl = h.length();
            // +-30 deg beam either side of the approach
            if hl < 1.0 || h.dot(out) < hl * 0.86 {
                return None;
            }
            let elev = d.y.atan2(hl).to_degrees();
            let k = ((elev - angle) / 0.08 * 0.5 + 0.5).clamp(0.0, 1.0);
            Some([RED[0] + (WHITE[0] - RED[0]) * k, RED[1] + (WHITE[1] - RED[1]) * k, RED[2] + (WHITE[2] - RED[2]) * k])
        }
        LightKind::Flash { period, phase, on } => (((t + phase).rem_euclid(period)) < on).then_some(l.color),
    }
}

/// Build and draw this frame's glows (one dynamic draw)
pub fn draw(gpu: &mut Gpu, view: &View, env: &Environment, lights: &[Light], t: f32, stats: &mut super::Stats) {
    let fwd = view.forward();
    let right = fwd.cross(Vec3::Y).normalize_or(Vec3::X);
    let up = right.cross(fwd).normalize_or(Vec3::Y);
    // projection scale: metres per pixel at distance d = d * k
    let vp = view.view_proj;
    let p11 = Vec3::new(vp.x_axis.y, vp.y_axis.y, vp.z_axis.y).length().max(1e-3);
    let sh = macroquad::window::screen_height().max(1.0);
    let k = 2.0 / (p11 * sh);
    let mut verts: Vec<Vertex> = Vec::with_capacity(lights.len() * 7);
    let mut idx: Vec<u16> = Vec::with_capacity(lights.len() * 18);
    let ring: [(f32, f32); 6] = std::array::from_fn(|i| {
        let a = i as f32 / 6.0 * std::f32::consts::TAU + 0.26;
        (a.cos(), a.sin())
    });
    for l in lights {
        let to = view.eye - l.pos;
        let d = to.length();
        if d > l.range || d < 0.3 {
            continue;
        }
        let r = l.size.max(d * k * 1.25);
        if !view.sphere_visible(l.pos, r) {
            continue;
        }
        let Some(c) = shade(l, view.eye, t) else { continue };
        if verts.len() + 7 > 60_000 {
            break;
        }
        // pull the disc towards the viewer and up a little so the ground never cuts it
        let dir = to / d;
        let p = l.pos + dir * (r * 1.2).min(d * 0.3) + Vec3::Y * (r * 0.4);
        let base = verts.len() as u16;
        let col = rgb(c);
        let n = dir.to_array();
        verts.push(Vertex { pos: p.to_array(), normal: n, color: col });
        for (cx, cy) in ring {
            let q = p + (right * cx + up * cy) * r;
            verts.push(Vertex { pos: q.to_array(), normal: n, color: col });
        }
        for i in 0..6u16 {
            idx.extend_from_slice(&[base, base + 1 + i, base + 1 + (i + 1) % 6]);
        }
    }
    if idx.is_empty() {
        return;
    }
    stats.calls += 1;
    stats.chunks += 1;
    stats.tris += idx.len() as u32 / 3;
    let p = DrawParams { unlit: 1.0, tint: [1.7, 1.7, 1.7, 1.0], cast_shadow: false, receive_shadow: false, ..Default::default() };
    gpu.draw_dynamic(&verts, &idx, view, env, Mat4::IDENTITY, &p, 0);
}
