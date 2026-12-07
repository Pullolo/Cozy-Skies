//! F-35A cockpit: ejection seat, side consoles with the side-stick (right) and throttle (left),
//! the low glare shield over the panoramic cockpit display (two touch screens side by side, no
//! head-up display), and the pilot, who is only drawn from outside.
//! Body frame: +X right, +Y up, -Z forward; the pilot's eye is at (0, 1.05, -5.0).
use super::loft::{self, Smooth};
use super::paint;
use crate::render::mesh::{rgb, MeshBuilder};
use macroquad::math::{Mat4, Quat, Vec3};

/// Panoramic display: centre, half width / height, tilt back from vertical (rad)
const PCD_CENTRE: Vec3 = Vec3::new(0.0, 0.605, -5.83);
const PCD_HALF: (f32, f32) = (0.27, 0.105);
const PCD_TILT: f32 = 0.42;

fn dark(v: f32) -> [u8; 4] {
    rgb([v, v * 1.02, v * 1.06])
}

/// A box from `a` to `b` (opposite corners, axis aligned) rotated by `r` about `pivot`
fn block(m: &mut MeshBuilder, a: Vec3, b: Vec3, pivot: Vec3, r: Quat, color: [u8; 4]) {
    let c = (a + b) * 0.5;
    let t = Mat4::from_translation(pivot) * Mat4::from_quat(r) * Mat4::from_translation(c - pivot);
    loft::boxed(m, t, (b - a).abs() * 0.5, color);
}

/// Seat, consoles, controls, glare shield and the display bezel (lit, opaque)
pub fn build_cockpit(m: &mut MeshBuilder) {
    let seat = dark(0.10);
    let console = rgb(paint::COCKPIT);
    let none = Quat::IDENTITY;
    // ejection seat, leaning back ~17 deg about the seat pan's rear edge
    let lean = Quat::from_rotation_x(-0.30);
    let hinge = Vec3::new(0.0, 0.46, -4.70);
    block(m, Vec3::new(-0.24, 0.36, -5.16), Vec3::new(0.24, 0.48, -4.70), hinge, none, seat);
    block(m, Vec3::new(-0.25, 0.46, -4.72), Vec3::new(0.25, 1.06, -4.58), hinge, lean, seat);
    // head box (wider, with the canopy breakers on top) and side rails
    block(m, Vec3::new(-0.21, 1.02, -4.76), Vec3::new(0.21, 1.32, -4.54), hinge, lean, dark(0.13));
    for s in [-1.0f32, 1.0] {
        block(m, Vec3::new(s * 0.20 - 0.015, 1.32, -4.70), Vec3::new(s * 0.20 + 0.015, 1.38, -4.62), hinge, lean, dark(0.30));
        block(m, Vec3::new(s * 0.27 - 0.03, 0.40, -4.74), Vec3::new(s * 0.27 + 0.03, 1.10, -4.60), hinge, lean, dark(0.16));
    }
    // firing handle between the knees (yellow and black)
    block(m, Vec3::new(-0.06, 0.48, -5.17), Vec3::new(0.06, 0.52, -5.13), hinge, none, rgb([0.75, 0.62, 0.10]));
    // side consoles along the tub walls
    for s in [-1.0f32, 1.0] {
        block(m, Vec3::new(s * 0.26, 0.30, -5.55), Vec3::new(s * 0.47, 0.57, -4.55), Vec3::ZERO, none, console);
        // a few dim panels on top
        for k in 0..3 {
            let z = -5.45 + k as f32 * 0.3;
            block(m, Vec3::new(s * 0.29, 0.571, z), Vec3::new(s * 0.44, 0.575, z + 0.22), Vec3::ZERO, none, dark(0.07));
        }
    }
    // side-stick (right): short grip on a pivot, slightly forward of the armrest
    loft::rod(m, Vec3::new(0.33, 0.575, -5.02), Vec3::new(0.33, 0.64, -5.04), 0.018, 8, dark(0.08));
    loft::ellipsoid(m, Mat4::from_translation(Vec3::new(0.33, 0.69, -5.05)), Vec3::new(0.028, 0.06, 0.035), 6, 10, dark(0.09));
    block(m, Vec3::new(0.30, 0.575, -4.95), Vec3::new(0.40, 0.62, -4.70), Vec3::ZERO, none, dark(0.12));
    // throttle (left): grip on a short arm in a slot
    block(m, Vec3::new(-0.345, 0.575, -5.06), Vec3::new(-0.315, 0.58, -4.86), Vec3::ZERO, none, dark(0.03));
    loft::rod(m, Vec3::new(-0.33, 0.575, -4.96), Vec3::new(-0.33, 0.63, -5.0), 0.02, 8, dark(0.1));
    block(m, Vec3::new(-0.37, 0.62, -5.05), Vec3::new(-0.29, 0.68, -4.95), Vec3::ZERO, none, dark(0.09));
    block(m, Vec3::new(-0.40, 0.575, -4.95), Vec3::new(-0.30, 0.62, -4.70), Vec3::ZERO, none, dark(0.12));
    // instrument panel body under the display, and the low glare shield over it
    let tilt = Quat::from_rotation_x(-PCD_TILT);
    let (hw, hh) = PCD_HALF;
    block(m, Vec3::new(-hw - 0.05, PCD_CENTRE.y - hh - 0.05, PCD_CENTRE.z - 0.10), Vec3::new(hw + 0.05, PCD_CENTRE.y + hh + 0.03, PCD_CENTRE.z - 0.005), PCD_CENTRE, tilt, dark(0.06));
    block(m, Vec3::new(-0.20, 0.30, -5.86), Vec3::new(0.20, PCD_CENTRE.y - hh - 0.02, -5.70), Vec3::ZERO, none, console);
    let brow: Vec<Vec<Vec3>> = [(-5.98, 0.735), (-5.86, 0.765), (-5.74, 0.755)]
        .iter()
        .map(|&(z, y)| (0..=10).map(|k| { let x = -0.40 + 0.08 * k as f32; Vec3::new(x, y - 0.12 * (x / 0.40).powi(4), z) }).collect())
        .collect();
    loft::loft(m, &brow, false, Smooth { along: true, around: true, crease_cos: 0.5 }, &mut |_, _, _, _| dark(0.05));
    // rudder pedals
    for s in [-1.0f32, 1.0] {
        block(m, Vec3::new(s * 0.13 - 0.06, 0.36, -5.78), Vec3::new(s * 0.13 + 0.06, 0.52, -5.74), Vec3::new(0.0, 0.36, -5.76), Quat::from_rotation_x(-0.35), dark(0.15));
    }
}

/// Display content (drawn unlit): two screens of muted map / system pages, no text
pub fn build_screens(m: &mut MeshBuilder) {
    let tilt = Mat4::from_translation(PCD_CENTRE) * Mat4::from_quat(Quat::from_rotation_x(-PCD_TILT));
    let (hw, hh) = PCD_HALF;
    let mut quad = |x0: f32, y0: f32, x1: f32, y1: f32, lift: f32, c: [f32; 3]| {
        let p = |x: f32, y: f32| tilt.transform_point3(Vec3::new(x, y, lift));
        m.quad(p(x0, y0), p(x1, y0), p(x1, y1), p(x0, y1), rgb(c));
    };
    // two screen backgrounds with a thin gap
    quad(-hw, -hh, -0.004, hh, 0.0, [0.03, 0.04, 0.06]);
    quad(0.004, -hh, hw, hh, 0.0, [0.03, 0.04, 0.06]);
    // left: moving map (terrain patches, a route line, ownship)
    let patches = [(-0.25, -0.09, -0.15, 0.0, [0.10, 0.16, 0.08]), (-0.15, -0.05, -0.06, 0.07, [0.16, 0.14, 0.08]), (-0.24, 0.0, -0.16, 0.09, [0.08, 0.13, 0.07]), (-0.10, -0.095, -0.02, -0.03, [0.06, 0.10, 0.16]), (-0.06, 0.02, -0.015, 0.095, [0.12, 0.17, 0.09])];
    for (x0, y0, x1, y1, c) in patches {
        quad(x0, y0, x1, y1, 0.001, c);
    }
    quad(-0.20, -0.003, -0.04, 0.003, 0.002, [0.45, 0.40, 0.60]);
    quad(-0.135, -0.015, -0.115, 0.015, 0.003, [0.85, 0.85, 0.85]);
    // right: system pages (engine / fuel bars, a small attitude block)
    for k in 0..4 {
        let x = 0.03 + k as f32 * 0.035;
        let h = [0.11, 0.08, 0.13, 0.06][k];
        quad(x, -0.08, x + 0.02, -0.08 + h, 0.001, [0.10, 0.34, 0.20]);
    }
    quad(0.18, -0.02, 0.255, 0.035, 0.001, [0.08, 0.16, 0.34]);
    quad(0.18, -0.085, 0.255, -0.02, 0.001, [0.20, 0.14, 0.06]);
    quad(0.03, 0.06, 0.255, 0.064, 0.001, [0.45, 0.48, 0.50]);
}

/// The pilot (exterior views only): helmet with a dark visor, torso in a sage flight suit with
/// the harness, arms to the stick and throttle, legs to the pedals
pub fn build_pilot(m: &mut MeshBuilder) {
    let suit = rgb([0.33, 0.35, 0.28]);
    let harness = dark(0.09);
    let lean = Quat::from_rotation_x(-0.30);
    let hinge = Vec3::new(0.0, 0.46, -4.70);
    block(m, Vec3::new(-0.20, 0.50, -4.90), Vec3::new(0.20, 0.96, -4.68), hinge, lean, suit);
    block(m, Vec3::new(-0.21, 0.62, -4.92), Vec3::new(0.21, 0.90, -4.88), hinge, lean, harness);
    // helmet (large, with the display visor) and neck
    loft::rod(m, Vec3::new(0.0, 0.92, -4.86), Vec3::new(0.0, 1.04, -4.9), 0.06, 8, suit);
    loft::ellipsoid(m, Mat4::from_translation(Vec3::new(0.0, 1.11, -4.92)), Vec3::new(0.135, 0.15, 0.16), 8, 14, dark(0.20));
    loft::ellipsoid(m, Mat4::from_translation(Vec3::new(0.0, 1.085, -4.99)) * Mat4::from_quat(Quat::from_rotation_x(0.2)), Vec3::new(0.12, 0.085, 0.11), 6, 12, dark(0.03));
    // arms
    for (s, hand) in [(1.0f32, Vec3::new(0.33, 0.69, -5.03)), (-1.0, Vec3::new(-0.33, 0.68, -5.0))] {
        let shoulder = Vec3::new(s * 0.21, 0.90, -4.80);
        let elbow = Vec3::new(s * 0.30, 0.70, -4.78);
        loft::rod(m, shoulder, elbow, 0.055, 8, suit);
        loft::rod(m, elbow, hand, 0.045, 8, suit);
        loft::ellipsoid(m, Mat4::from_translation(hand), Vec3::splat(0.045), 5, 8, dark(0.12));
    }
    // legs
    for s in [-1.0f32, 1.0] {
        let hip = Vec3::new(s * 0.11, 0.55, -4.92);
        let knee = Vec3::new(s * 0.13, 0.66, -5.38);
        let foot = Vec3::new(s * 0.13, 0.44, -5.72);
        loft::rod(m, hip, knee, 0.075, 8, suit);
        loft::rod(m, knee, foot, 0.06, 8, suit);
        block(m, foot + Vec3::new(-0.05, -0.05, -0.08), foot + Vec3::new(0.05, 0.04, 0.06), foot, none_q(), dark(0.08));
    }
}

fn none_q() -> Quat {
    Quat::IDENTITY
}
