//! F-35A landing gear: the nose leg retracts forwards into the bay under the cockpit, the main
//! legs swing inwards (shortening) into bays in the lower fuselage, the wheels lying flat.
//! Bays are open boxes behind holes left in the fuselage loft; doors have sawtooth ends.
//! Meshes are built in each part's own frame; `jet.rs` places them every frame.
use super::f35_body::{self as body, Mode, I_B, I_L, MAIN_BAY, NOSE_BAY};
use super::loft::{self, Smooth};
use super::paint;
use crate::render::mesh::{rgb, MeshBuilder};
use macroquad::math::{Mat4, Quat, Vec2, Vec3};

/// Nose leg trunnion (pivot of the forward retraction)
pub const NOSE_TRUNNION: Vec3 = Vec3::new(0.0, -0.40, -5.40);
/// Main leg trunnion (right side; pivot of the inward retraction)
pub const MAIN_TRUNNION: Vec3 = Vec3::new(1.17, -0.36, 0.55);
/// Main wheel centre sits this far outboard of the leg's axle hub
pub const MAIN_HUB_OFFSET: f32 = 0.16;
/// Retraction angles (rad; nose about +X: forwards, right main about +Z: inwards) and how much
/// each leg shortens when stowed (m)
pub const NOSE_RETRACT: f32 = 103.0 * std::f32::consts::PI / 180.0;
pub const NOSE_SHORTEN: f32 = 0.35;
pub const MAIN_RETRACT: f32 = -95.0 * std::f32::consts::PI / 180.0;
pub const MAIN_SHORTEN: f32 = 0.45;
/// Door opening angles (rad, right side, about +Z): nose doors (outer hinge), main wheel door
/// (inner hinge, belly) and main side door (lower hinge, hangs inboard of the leg)
pub const NOSE_DOOR_OPEN: f32 = 88.0 * std::f32::consts::PI / 180.0;
pub const MAIN_DOOR_OPEN: f32 = -100.0 * std::f32::consts::PI / 180.0;
pub const SIDE_DOOR_OPEN: f32 = -118.0 * std::f32::consts::PI / 180.0;

/// Rotation taking -Y to `d`
pub fn down_to(d: Vec3) -> Quat {
    Quat::from_rotation_arc(Vec3::NEG_Y, d.normalize_or(Vec3::NEG_Y))
}

// ---------------------------------------------------------------------- wheels

/// Wheel centred at the origin, axle along X: tyre, rim and hub (spins about X)
pub fn build_wheel(m: &mut MeshBuilder, radius: f32, width: f32, main: bool) {
    let to_x = Mat4::from_quat(Quat::from_rotation_y(std::f32::consts::FRAC_PI_2));
    let hw = width * 0.5;
    let rim = radius * 0.66;
    // tyre cross-section (z = across the tread, r) from one sidewall to the other
    let prof = [
        (-hw * 0.86, rim),
        (-hw, rim + (radius - rim) * 0.35),
        (-hw * 0.96, radius - 0.03),
        (-hw * 0.72, radius - 0.003),
        (hw * 0.72, radius - 0.003),
        (hw * 0.96, radius - 0.03),
        (hw, rim + (radius - rim) * 0.35),
        (hw * 0.86, rim),
    ];
    loft::lathe_z(m, to_x, &prof, 28, 0.0, Smooth { along: true, around: true, crease_cos: 0.5 }, &mut |_, j| {
        // a few darker tread blocks so the spin is visible
        let k = if j % 7 == 0 { 0.65 } else { 1.0 };
        rgb([paint::TYRE[0] * k, paint::TYRE[1] * k, paint::TYRE[2] * k])
    });
    // rims / hubs: dished discs on both sides, gloss white with a darker centre
    for side in [-1.0f32, 1.0] {
        let x0 = side * hw * 0.86;
        let x1 = side * hw * 0.55;
        let ring = |x: f32, r: f32| -> Vec<Vec3> { (0..20).map(|k| { let a = k as f32 / 20.0 * std::f32::consts::TAU; Vec3::new(x, a.cos() * r, a.sin() * r) }).collect() };
        let rings = if side > 0.0 { vec![ring(x0, rim), ring(x1, rim * 0.55)] } else { vec![ring(x1, rim * 0.55), ring(x0, rim)] };
        loft::loft(m, &rings, true, Smooth { along: true, around: true, crease_cos: 0.5 }, &mut |_, _, _, _| rgb(paint::GEAR_WHITE));
        let inner = ring(x1, rim * 0.55);
        loft::cap(m, &inner, Vec3::X * side, rgb(if main { [0.55, 0.56, 0.56] } else { [0.62, 0.63, 0.63] }));
        // hub nut
        let nut = ring(x1 + side * 0.012, rim * 0.18);
        loft::cap(m, &nut, Vec3::X * side, rgb([0.35, 0.35, 0.36]));
    }
}

// ---------------------------------------------------------------------- legs

/// Nose leg upper part (fixed to the trunnion, along -Y): shock strut, drag brace stub, lights
pub fn build_nose_upper(m: &mut MeshBuilder) {
    let white = rgb(paint::GEAR_WHITE);
    loft::rod(m, Vec3::new(0.0, 0.05, 0.0), Vec3::new(0.0, -0.62, 0.0), 0.068, 12, white);
    // collar and the trunnion cross tube
    loft::rod(m, Vec3::new(0.0, -0.55, 0.0), Vec3::new(0.0, -0.62, 0.0), 0.08, 12, rgb([0.62, 0.63, 0.63]));
    loft::rod(m, Vec3::new(-0.16, 0.0, 0.0), Vec3::new(0.16, 0.0, 0.0), 0.05, 10, white);
    // drag brace going forward-up into the bay
    loft::beam(m, Vec3::new(0.0, -0.30, -0.02), Vec3::new(0.0, 0.05, -0.45), 0.06, 0.05, Vec3::X, white);
    // taxi / landing lights on the strut (lens faces forward)
    loft::boxed(m, Mat4::from_translation(Vec3::new(0.0, -0.40, -0.085)), Vec3::new(0.06, 0.035, 0.03), rgb([0.75, 0.76, 0.76]));
    loft::boxed(m, Mat4::from_translation(Vec3::new(0.0, -0.40, -0.117)), Vec3::new(0.045, 0.025, 0.004), rgb([0.92, 0.93, 0.88]));
}

/// Nose leg lower part (origin at the axle; slides and steers): piston, fork, torque links
pub fn build_nose_lower(m: &mut MeshBuilder, wheel_w: f32) {
    let chrome = rgb(paint::CHROME);
    let white = rgb(paint::GEAR_WHITE);
    loft::rod(m, Vec3::new(0.0, 0.10, 0.0), Vec3::new(0.0, 0.78, 0.0), 0.046, 12, chrome);
    // fork: crown and two blades either side of the wheel, axle
    let hw = wheel_w * 0.5 + 0.035;
    loft::beam(m, Vec3::new(-hw, 0.14, 0.0), Vec3::new(hw, 0.14, 0.0), 0.09, 0.06, Vec3::Z, white);
    for s in [-1.0f32, 1.0] {
        loft::beam(m, Vec3::new(s * hw, 0.16, 0.0), Vec3::new(s * hw, -0.02, 0.0), 0.035, 0.07, Vec3::Z, white);
    }
    loft::rod(m, Vec3::new(-hw - 0.02, 0.0, 0.0), Vec3::new(hw + 0.02, 0.0, 0.0), 0.025, 8, rgb([0.5, 0.5, 0.52]));
    // torque links (aft side)
    loft::beam(m, Vec3::new(0.0, 0.17, 0.05), Vec3::new(0.0, 0.33, 0.13), 0.03, 0.025, Vec3::X, white);
    loft::beam(m, Vec3::new(0.0, 0.33, 0.13), Vec3::new(0.0, 0.50, 0.05), 0.03, 0.025, Vec3::X, white);
}

/// Main leg upper part (fixed to the trunnion, along -Y)
pub fn build_main_upper(m: &mut MeshBuilder) {
    let white = rgb(paint::GEAR_WHITE);
    loft::rod(m, Vec3::new(0.0, 0.06, 0.0), Vec3::new(0.0, -0.66, 0.0), 0.09, 14, white);
    loft::rod(m, Vec3::new(0.0, -0.58, 0.0), Vec3::new(0.0, -0.66, 0.0), 0.105, 14, rgb([0.62, 0.63, 0.63]));
    // trunnion pins (fore/aft) and the side brace going up-inboard into the bay
    loft::rod(m, Vec3::new(0.0, 0.0, -0.2), Vec3::new(0.0, 0.0, 0.2), 0.06, 10, white);
    loft::beam(m, Vec3::new(0.0, -0.42, -0.05), Vec3::new(-0.42, -0.05, -0.32), 0.07, 0.06, Vec3::Y, white);
    loft::beam(m, Vec3::new(0.0, -0.42, 0.05), Vec3::new(-0.40, -0.05, 0.30), 0.06, 0.05, Vec3::Y, white);
    // hydraulic line
    loft::rod(m, Vec3::new(0.095, 0.0, 0.04), Vec3::new(0.095, -0.6, 0.04), 0.012, 6, rgb([0.25, 0.25, 0.26]));
}

/// Main leg lower part (origin at the axle hub, leg along +Y): piston, hub, brake, links
pub fn build_main_lower(m: &mut MeshBuilder) {
    let chrome = rgb(paint::CHROME);
    let white = rgb(paint::GEAR_WHITE);
    loft::rod(m, Vec3::new(0.0, 0.12, 0.0), Vec3::new(0.0, 0.85, 0.0), 0.066, 14, chrome);
    // axle housing towards the wheel (outboard, +X) and the brake disc pack
    loft::beam(m, Vec3::new(0.0, 0.20, 0.0), Vec3::new(0.0, -0.05, 0.0), 0.15, 0.17, Vec3::Z, white);
    loft::rod(m, Vec3::new(0.0, 0.0, 0.0), Vec3::new(MAIN_HUB_OFFSET - 0.02, 0.0, 0.0), 0.05, 10, rgb([0.45, 0.45, 0.47]));
    loft::rod(m, Vec3::new(MAIN_HUB_OFFSET - 0.09, 0.0, 0.0), Vec3::new(MAIN_HUB_OFFSET - 0.05, 0.0, 0.0), 0.17, 16, rgb([0.30, 0.29, 0.28]));
    // torque links (forward side)
    loft::beam(m, Vec3::new(0.0, 0.18, -0.08), Vec3::new(0.0, 0.40, -0.18), 0.04, 0.03, Vec3::X, white);
    loft::beam(m, Vec3::new(0.0, 0.40, -0.18), Vec3::new(0.0, 0.62, -0.08), 0.04, 0.03, Vec3::X, white);
}

// ---------------------------------------------------------------------- bays

/// Bay interior: open box from the loft hole up to a ceiling at `ceil`. `edge(z)` gives the
/// hole's cross-section polyline (right side, x/y) at z; walls are lofted between the hole and
/// the ceiling.
fn bay_box(m: &mut MeshBuilder, z0: f32, z1: f32, ceil: f32, edge: &dyn Fn(f32) -> Vec<Vec2>) {
    let col = rgb(paint::BAY);
    let dark = rgb(shade3(paint::BAY, 0.78));
    let e0 = edge(z0);
    let e1 = edge(z1);
    let up = |p: Vec2| Vec2::new(p.x, ceil);
    let v3 = |p: Vec2, z: f32| Vec3::new(p.x, p.y, z);
    // front and aft walls
    for (e, z) in [(&e0, z0), (&e1, z1)] {
        let rings = vec![e.iter().map(|p| v3(*p, z)).collect::<Vec<_>>(), e.iter().map(|p| v3(up(*p), z)).collect()];
        loft::loft(m, &rings, false, Smooth { along: false, around: false, crease_cos: 1.0 }, &mut |_, _, _, _| col);
    }
    // side walls at both ends of the polyline
    for (a, b) in [(e0[0], e1[0]), (*e0.last().unwrap(), *e1.last().unwrap())] {
        let rings = vec![vec![v3(a, z0), v3(up(a), z0)], vec![v3(b, z1), v3(up(b), z1)]];
        loft::loft(m, &rings, false, Smooth { along: false, around: false, crease_cos: 1.0 }, &mut |_, _, _, _| col);
    }
    // ceiling
    let xs: Vec<f32> = e0.iter().map(|p| p.x).collect();
    let (xa, xb) = (xs.iter().cloned().fold(f32::MAX, f32::min), xs.iter().cloned().fold(f32::MIN, f32::max));
    let ceilq = [Vec3::new(xa, ceil, z0), Vec3::new(xb, ceil, z0), Vec3::new(xb, ceil, z1), Vec3::new(xa, ceil, z1)];
    loft::poly(m, &ceilq, Vec3::NEG_Y, dark);
    // a few ribs on the ceiling
    let n = ((z1 - z0) / 0.3) as usize;
    for k in 1..n.max(1) {
        let z = z0 + (z1 - z0) * k as f32 / n as f32;
        loft::boxed(m, Mat4::from_translation(Vec3::new((xa + xb) * 0.5, ceil - 0.025, z)), Vec3::new((xb - xa) * 0.5, 0.025, 0.02), col);
    }
}

fn shade3(c: [f32; 3], f: f32) -> [f32; 3] {
    [c[0] * f, c[1] * f, c[2] * f]
}

/// Nose bay box (spans the centre line) and the right main bay box
pub fn build_bays(m: &mut MeshBuilder) {
    // nose: hole between -x0 .. x0 where x0 = the first belly point
    let nose_edge = |z: f32| -> Vec<Vec2> {
        let h = body::half_section(z, Mode::Fore);
        vec![Vec2::new(-h[1].x, h[1].y), Vec2::new(0.0, h[0].y), Vec2::new(h[1].x, h[1].y)]
    };
    bay_box(m, NOSE_BAY.0, NOSE_BAY.1, 0.14, &nose_edge);
    let main_edge = |z: f32| -> Vec<Vec2> {
        let h = body::half_section(z, Mode::Cowl);
        h[1..=I_L].to_vec()
    };
    let mut r = MeshBuilder::new();
    bay_box(&mut r, MAIN_BAY.0, MAIN_BAY.1, -0.30, &main_edge);
    m.append(&r);
    m.append(&loft::mirrored(&r));
}

// ---------------------------------------------------------------------- doors

/// A door panel following the fuselage section polyline `edge` (right side, x/y) between
/// z0..z1, with sawtooth fore and aft ends (teeth `tooth` deep), standing `lift` proud of the
/// skin. Outer face painted, inner face bay white.
pub fn door_panel(m: &mut MeshBuilder, edge: &[Vec2], z0: f32, z1: f32, tooth: f32, lift: f32) {
    // resample the edge by arc length into n columns
    let mut acc = vec![0.0f32];
    for w in edge.windows(2) {
        acc.push(acc.last().unwrap() + (w[1] - w[0]).length());
    }
    let total = *acc.last().unwrap();
    let ncol = ((total / 0.09).ceil() as usize).max(2) * 2;
    let at = |s: f32| -> (Vec2, Vec2) {
        let d = s * total;
        let i = (0..edge.len() - 1).find(|&i| d <= acc[i + 1]).unwrap_or(edge.len() - 2);
        let t = ((d - acc[i]) / (acc[i + 1] - acc[i]).max(1e-6)).clamp(0.0, 1.0);
        let p = edge[i].lerp(edge[i + 1], t);
        let dir = (edge[i + 1] - edge[i]).normalize_or_zero();
        (p, Vec2::new(dir.y, -dir.x))
    };
    let thick = 0.022;
    for (face, off, flip) in [(0, lift, false), (1, lift - thick, true)] {
        let col = if face == 0 { paint::skin(Vec3::new(edge[0].x, edge[0].y, z0), Vec3::NEG_Y) } else { rgb(paint::BAY) };
        let mut rings: Vec<Vec<Vec3>> = Vec::new();
        // two rows across: fore zigzag edge and aft zigzag edge, columns along the section
        for row in 0..2 {
            let mut r = Vec::new();
            for c in 0..=ncol {
                let s = c as f32 / ncol as f32;
                let (p, n) = at(s);
                let q = p + n * off;
                let tip = if c % 2 == 0 { 0.0 } else { tooth };
                let z = if row == 0 { z0 - tip } else { z1 + tip };
                r.push(Vec3::new(q.x, q.y, z));
            }
            rings.push(r);
        }
        if flip {
            rings.reverse();
        }
        loft::loft(m, &rings, false, Smooth { along: false, around: true, crease_cos: 0.9 }, &mut |_, _, _, _| col);
    }
}

/// Right main wheel door (belly part of the bay, hinged at its inner edge): returns the hinge
/// point and axis
pub fn build_main_door(m: &mut MeshBuilder) -> (Vec3, Vec3) {
    let zc = (MAIN_BAY.0 + MAIN_BAY.1) * 0.5;
    let h = body::half_section(zc, Mode::Cowl);
    let edge: Vec<Vec2> = h[1..=I_B].to_vec();
    door_panel(m, &edge, MAIN_BAY.0, MAIN_BAY.1, 0.06, 0.004);
    (Vec3::new(h[1].x, h[1].y, zc), Vec3::Z)
}

/// Right main side door (lower side of the bay where the leg passes, hinged at its lower
/// edge): returns the hinge point and axis
pub fn build_side_door(m: &mut MeshBuilder) -> (Vec3, Vec3) {
    let zc = (MAIN_BAY.0 + MAIN_BAY.1) * 0.5;
    let h = body::half_section(zc, Mode::Cowl);
    let edge: Vec<Vec2> = h[I_B..=I_L].to_vec();
    door_panel(m, &edge, MAIN_BAY.0, MAIN_BAY.1, 0.05, 0.004);
    (Vec3::new(h[I_B].x, h[I_B].y, zc), Vec3::Z)
}

/// Right nose door (half the nose bay, hinged at its outer edge) and its hinge point
pub fn build_nose_door(m: &mut MeshBuilder) -> (Vec3, Vec3) {
    let zc = (NOSE_BAY.0 + NOSE_BAY.1) * 0.5;
    let h0 = body::half_section(NOSE_BAY.0, Mode::Fore);
    let h1 = body::half_section(NOSE_BAY.1, Mode::Fore);
    // the hole is a trapezoid (narrower at the front): build the door between the two ends
    let rows = [(NOSE_BAY.0, h0), (NOSE_BAY.1, h1)];
    let thick = 0.02;
    for (face, off) in [(0, 0.004f32), (1, 0.004 - thick)] {
        let col = if face == 0 { paint::skin(Vec3::new(0.0, h0[0].y, zc), Vec3::NEG_Y) } else { rgb(paint::BAY) };
        let n = 6;
        let mut rings: Vec<Vec<Vec3>> = Vec::new();
        for (ri, (z, h)) in rows.iter().enumerate() {
            let mut r = Vec::new();
            for c in 0..=n {
                let s = c as f32 / n as f32;
                let p = h[0].lerp(h[1], s);
                let tip = if c % 2 == 0 { 0.0 } else { 0.05 };
                let zz = if ri == 0 { z - tip } else { z + tip };
                r.push(Vec3::new(p.x, p.y - off, zz));
            }
            rings.push(r);
        }
        if face == 1 {
            rings.reverse();
        }
        loft::loft(m, &rings, false, Smooth { along: false, around: true, crease_cos: 0.9 }, &mut |_, _, _, _| col);
    }
    // hinge along the outer edge (the hole widens aft)
    let a = Vec3::new(h0[1].x, h0[1].y, NOSE_BAY.0);
    let b = Vec3::new(h1[1].x, h1[1].y, NOSE_BAY.1);
    (a, (b - a).normalize())
}
