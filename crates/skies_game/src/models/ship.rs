//! Procedural "Shrike" light interceptor: a faceted wedge hull with sharp chines, short cranked
//! wings ending in thruster pods, outward-canted fins, a plasma drive, three landing legs and
//! glowing manoeuvring thrusters. An original design (no existing spacecraft).
//! Body frame matches `skies_core::params`: +X right, +Y up, -Z forward, origin at the CG.
use super::loft::{self, cap};
use crate::render::gpu::{DrawParams, Environment, Gpu, GpuMesh, View};
use crate::render::mesh::{MeshBuilder, rgb, rgba, shade};
use macroquad::math::{Mat4, Quat, Vec3};
use skies_core::aircraft::Aircraft;
use skies_core::params::AircraftParams;

/// What the renderer needs of the ship for one frame
#[derive(Clone, Debug, Default)]
pub struct ShipPose {
    /// Gear 0 (stowed) .. 1 (down)
    pub gear: f32,
    /// Leg compression (m) per leg (front, left, right)
    pub legs: Vec<f32>,
    pub spool: f32,
    pub afterburner: f32,
    /// Thruster use -1..1 per body axis (side, lift, retro) and attitude torque (pitch, yaw, roll)
    pub rcs: Vec3,
    pub torque: Vec3,
    pub time: f32,
    /// 0..1 entry heating (the entry brake at work): a glowing sheath around the nose
    pub heat: f32,
}

impl ShipPose {
    pub fn from_aircraft(a: &Aircraft, time: f32) -> ShipPose {
        ShipPose {
            gear: a.surfaces.gear,
            legs: a.wheels.iter().map(|w| w.compression).collect(),
            spool: a.engine.spool,
            afterburner: a.engine.ab,
            rcs: a.rcs,
            torque: a.rcs_torque,
            time,
            heat: a.entry_brake,
        }
    }
}

// ------------------------------------------------------------------------------ livery
const HULL: [f32; 3] = [0.74, 0.745, 0.74];
const HULL_UNDER: [f32; 3] = [0.56, 0.57, 0.58];
const GRAPHITE: [f32; 3] = [0.12, 0.125, 0.135];
const ACCENT: [f32; 3] = [0.95, 0.40, 0.10];
const METAL: [f32; 3] = [0.30, 0.31, 0.33];
const DARK: [u8; 4] = [10, 11, 13, 255];

/// Faceted panel: flat-shaded quads between consecutive closed rings, each face oriented away
/// from the rings' centre line (the sections are convex)
fn hull(m: &mut MeshBuilder, rings: &[Vec<Vec3>], color: &mut dyn FnMut(usize, usize, Vec3, Vec3) -> [u8; 4]) {
    for i in 0..rings.len() - 1 {
        let (r0, r1) = (&rings[i], &rings[i + 1]);
        let c = (r0.iter().copied().sum::<Vec3>() / r0.len() as f32 + r1.iter().copied().sum::<Vec3>() / r1.len() as f32) * 0.5;
        let np = r0.len();
        for j in 0..np {
            let k = (j + 1) % np;
            let (a, b, cc, d) = (r0[j], r0[k], r1[k], r1[j]);
            let fc = (a + b + cc + d) * 0.25;
            let mut n = (cc - a).cross(d - b).normalize_or_zero();
            if n == Vec3::ZERO {
                continue;
            }
            if n.dot(fc - c) < 0.0 {
                n = -n;
            }
            let col = color(i, j, fc, n);
            // two triangles, each wound counter-clockwise seen from `n`
            for t in [[a, b, cc], [a, cc, d]] {
                let tn = (t[1] - t[0]).cross(t[2] - t[0]);
                if tn.length_squared() < 1e-12 {
                    continue;
                }
                if tn.dot(n) >= 0.0 {
                    m.tri_smooth([(t[0], n, col), (t[1], n, col), (t[2], n, col)]);
                } else {
                    m.tri_smooth([(t[0], n, col), (t[2], n, col), (t[1], n, col)]);
                }
            }
        }
    }
}

/// Upper skin light, lower skin darker, with a soft band at the chines
fn skin(_p: Vec3, n: Vec3) -> [u8; 4] {
    let t = ((n.y + 0.15) / 0.5).clamp(0.0, 1.0);
    rgb([HULL_UNDER[0] + (HULL[0] - HULL_UNDER[0]) * t, HULL_UNDER[1] + (HULL[1] - HULL_UNDER[1]) * t, HULL_UNDER[2] + (HULL[2] - HULL_UNDER[2]) * t])
}

/// Fuselage section at station z: (half width, top, bottom, centre height)
const STATIONS: [(f32, f32, f32, f32, f32); 11] = [
    (-7.3, 0.02, 0.02, 0.02, -0.12),
    (-6.6, 0.30, 0.16, 0.14, -0.10),
    (-5.6, 0.62, 0.34, 0.30, -0.06),
    (-4.4, 0.86, 0.48, 0.42, -0.02),
    (-3.0, 1.05, 0.58, 0.50, 0.0),
    (-1.4, 1.22, 0.62, 0.55, 0.0),
    (0.4, 1.28, 0.60, 0.56, 0.0),
    (2.2, 1.22, 0.56, 0.52, 0.0),
    (4.0, 1.02, 0.52, 0.46, 0.02),
    (5.4, 0.84, 0.48, 0.42, 0.04),
    (6.0, 0.76, 0.46, 0.40, 0.05),
];

fn section(z: f32, w: f32, top: f32, bot: f32, cy: f32) -> Vec<Vec3> {
    [(w, 0.0), (0.66 * w, 0.72 * top), (0.22 * w, top), (-0.22 * w, top), (-0.66 * w, 0.72 * top), (-w, 0.0), (-0.55 * w, -bot), (0.55 * w, -bot)]
        .iter()
        .map(|&(x, y)| Vec3::new(x, cy + y, z))
        .collect()
}

/// Top of the hull at station z (for the canopy)
fn top_at(z: f32) -> (f32, f32) {
    let s = &STATIONS;
    for i in 0..s.len() - 1 {
        if z >= s[i].0 && z <= s[i + 1].0 {
            let t = (z - s[i].0) / (s[i + 1].0 - s[i].0);
            let w = s[i].1 + (s[i + 1].1 - s[i].1) * t;
            let top = s[i].2 + (s[i + 1].2 - s[i].2) * t;
            let cy = s[i].4 + (s[i + 1].4 - s[i].4) * t;
            return (w, cy + top);
        }
    }
    (0.0, 0.0)
}

fn build_fuselage(m: &mut MeshBuilder) {
    let rings: Vec<Vec<Vec3>> = STATIONS.iter().map(|&(z, w, t, b, cy)| section(z, w, t, b, cy)).collect();
    hull(m, &rings, &mut |i, j, p, n| {
        // graphite nose cone and dark chine facets, an accent stripe along the upper flank
        if i == 0 || (i == 1 && n.y > -0.2) {
            return rgb(GRAPHITE);
        }
        if j == 0 || j == 4 {
            // the upper flank facets (between chine and shoulder)
            if (p.z > -4.2 && p.z < -3.6) || (p.z > 4.4 && p.z < 4.9) {
                return rgb(ACCENT);
            }
            return rgb(shade(HULL, 0.86));
        }
        if j == 6 {
            return rgb(shade(HULL_UNDER, 0.85));
        }
        skin(p, n)
    });
    // tail end around the drive
    let last = rings.last().unwrap();
    cap(m, last, Vec3::Z, rgb(METAL));
    // side intakes under the chines: dark wedges with a lit lip
    for s in [-1.0f32, 1.0] {
        let x0 = 1.18 * s;
        let x1 = 1.52 * s;
        let p = [
            Vec3::new(x0, -0.42, -1.9),
            Vec3::new(x1, -0.36, -1.7),
            Vec3::new(x1, -0.30, 1.6),
            Vec3::new(x0, -0.40, 2.0),
            Vec3::new(x0, -0.02, -2.1),
            Vec3::new(x1, -0.04, -1.9),
            Vec3::new(x1, -0.10, 1.6),
            Vec3::new(x0, -0.06, 2.0),
        ];
        let p = if s < 0.0 { [p[1], p[0], p[3], p[2], p[5], p[4], p[7], p[6]] } else { p };
        loft::hexa(m, p, rgb(shade(HULL_UNDER, 0.95)));
        // intake mouth (slightly proud of the front face)
        let mouth = [Vec3::new(x0 + 0.04 * s, -0.38, -1.93), Vec3::new(x1 - 0.04 * s, -0.33, -1.73), Vec3::new(x1 - 0.04 * s, -0.07, -1.93), Vec3::new(x0 + 0.04 * s, -0.05, -2.13)];
        loft::poly(m, &mouth, Vec3::new(0.0, 0.0, -1.0), DARK);
    }
    // dorsal spine fairing behind the canopy with a graphite stripe
    let spine: Vec<Vec<Vec3>> = [(-1.6, 0.05, 0.0), (-0.8, 0.22, 0.12), (2.8, 0.24, 0.12), (4.6, 0.16, 0.04)]
        .iter()
        .map(|&(z, w, h): &(f32, f32, f32)| {
            let (_, top) = top_at(z);
            vec![Vec3::new(w, top - 0.02, z), Vec3::new(w * 0.6, top + h, z), Vec3::new(-w * 0.6, top + h, z), Vec3::new(-w, top - 0.02, z)]
        })
        .collect();
    hull(m, &spine, &mut |_, j, _, _| if j == 1 { rgb(GRAPHITE) } else { rgb(shade(HULL, 0.94)) });
    cap(m, spine.last().unwrap(), Vec3::Z, rgb(METAL));
    // ventral lift-thruster grilles (glow meshes sit on top of these)
    for z in [-4.6f32, 1.0] {
        let (w, y) = (if z < 0.0 { 0.26 } else { 0.42 }, if z < 0.0 { -0.47 } else { -0.565 });
        let g = [Vec3::new(-w, y, z - 0.45), Vec3::new(w, y, z - 0.45), Vec3::new(w, y, z + 0.45), Vec3::new(-w, y, z + 0.45)];
        loft::poly(m, &g, -Vec3::Y, DARK);
    }
}

/// One lifting panel from root to tip: diamond-ish 6-point sections (LE, upper 30/70 %, TE,
/// lower 70/30 %)
fn panel(stations: &[(Vec3, f32, f32)], up: Vec3) -> Vec<Vec<Vec3>> {
    stations
        .iter()
        .map(|&(le, chord, th)| {
            let p = |f: f32, s: f32| le + Vec3::Z * (f * chord) + up * (s * th * 0.5);
            vec![p(0.0, 0.0), p(0.3, 1.0), p(0.72, 0.8), p(1.0, 0.0), p(0.72, -0.8), p(0.3, -1.0)]
        })
        .collect()
}

fn build_wing(m: &mut MeshBuilder) {
    // cranked planform, slight anhedral (matches the -4° dihedral in the flight model)
    let dih = (-4.0f32).to_radians();
    let y = |x: f32| -0.08 + (x - 1.0) * dih.tan();
    let st = [(Vec3::new(1.0, y(1.0), -1.6), 5.2, 0.26), (Vec3::new(2.6, y(2.6), 0.6), 3.4, 0.17), (Vec3::new(4.35, y(4.35), 2.0), 2.2, 0.1)];
    let rings = panel(&st, Vec3::Y);
    hull(m, &rings, &mut |i, j, p, n| {
        // accent leading-edge band on the outer panel, graphite trailing edges
        if i == 1 && (j == 0 || j == 5) {
            return rgb(ACCENT);
        }
        if j == 2 || j == 3 {
            return rgb(shade(GRAPHITE, 1.6));
        }
        skin(p, n)
    });
    // wingtip thruster pod: hexagonal, pointed front, open rear nozzle
    let px = 4.55;
    let py = y(4.55);
    let pod: Vec<Vec<Vec3>> = [(0.6, 0.02), (1.3, 0.17), (2.0, 0.24), (4.2, 0.24), (4.7, 0.2)]
        .iter()
        .map(|&(z, r)| (0..6).map(|k| {
            let a = (k as f32 + 0.5) / 6.0 * std::f32::consts::TAU;
            Vec3::new(px + a.cos() * r * 0.85, py + a.sin() * r, z)
        }).collect())
        .collect();
    hull(m, &pod, &mut |i, _, p, n| if i == 0 { rgb(ACCENT) } else if i == 3 { rgb(GRAPHITE) } else { skin(p, n) });
    cap(m, pod.last().unwrap(), Vec3::Z, rgb(METAL));
}

fn build_fin(m: &mut MeshBuilder) {
    // canted 35° outwards from vertical
    let cant = 35.0f32.to_radians();
    let out = Vec3::new(cant.sin(), cant.cos(), 0.0);
    let side = Vec3::new(cant.cos(), -cant.sin(), 0.0);
    let root = Vec3::new(0.72, 0.42, 2.9);
    let st = [(root, 3.1, 0.16), (root + out * 1.0 + Vec3::Z * 1.05, 2.1, 0.11), (root + out * 1.85 + Vec3::Z * 2.0, 1.25, 0.06)];
    let rings = panel(&st, side);
    hull(m, &rings, &mut |i, j, p, n| {
        if i == 1 {
            return rgb(GRAPHITE);
        }
        if j == 0 || j == 5 {
            return rgb(shade(HULL, 0.8));
        }
        skin(p, n)
    });
    cap(m, rings.last().unwrap(), out, rgb(ACCENT));
}

/// Canopy glass: a faceted bubble over the cockpit
fn build_canopy() -> MeshBuilder {
    let mut g = MeshBuilder::new();
    let st: Vec<(f32, f32, f32)> = vec![(-5.6, 0.0, 0.0), (-4.9, 0.30, 0.26), (-4.1, 0.44, 0.52), (-3.1, 0.5, 0.64), (-2.0, 0.44, 0.46), (-1.1, 0.2, 0.12)];
    let rings: Vec<Vec<Vec3>> = st
        .iter()
        .map(|&(z, w, h)| {
            let (_, top) = top_at(z);
            let b = top - 0.06;
            vec![Vec3::new(w, b, z), Vec3::new(w * 0.8, b + h * 0.7, z), Vec3::new(w * 0.3, b + h, z), Vec3::new(-w * 0.3, b + h, z), Vec3::new(-w * 0.8, b + h * 0.7, z), Vec3::new(-w, b, z)]
        })
        .collect();
    // open at the bottom (the hull closes it): build as a closed ring with the base facet transparent
    hull(&mut g, &rings, &mut |_, j, _, n| {
        if j == 5 {
            return [0, 0, 0, 0];
        }
        let t = n.y.clamp(0.0, 1.0);
        rgba([0.10 + 0.08 * t, 0.16 + 0.1 * t, 0.20 + 0.12 * t], 0.68)
    });
    // drop the invisible base triangles
    for ch in &mut g.chunks {
        let keep: Vec<u16> = ch.indices.chunks(3).filter(|t| ch.vertices[t[0] as usize].color[3] != 0).flatten().copied().collect();
        ch.indices = keep;
    }
    g
}

/// Cockpit tub, seat, pilot and the dashboard (screens separate)
fn build_cockpit(m: &mut MeshBuilder, screens: &mut MeshBuilder, pilot: &mut MeshBuilder) {
    let c = rgb([0.09, 0.095, 0.1]);
    let (_, top) = top_at(-3.4);
    // tub floor and dash
    loft::boxed(m, Mat4::from_translation(Vec3::new(0.0, top - 0.08, -3.4)), Vec3::new(0.42, 0.04, 1.4), c);
    loft::boxed(m, Mat4::from_translation(Vec3::new(0.0, top - 0.02, -4.75)), Vec3::new(0.4, 0.09, 0.22), c);
    // seat
    loft::boxed(m, Mat4::from_translation(Vec3::new(0.0, top + 0.25, -2.62)), Vec3::new(0.26, 0.4, 0.08), rgb([0.2, 0.2, 0.21]));
    // two small screens and a centre strip on the dash's sloped back face
    for (x, w) in [(-0.2f32, 0.11f32), (0.2, 0.11), (0.0, 0.04)] {
        let y0 = top - 0.02;
        let q = [Vec3::new(x - w, y0, -4.52), Vec3::new(x + w, y0, -4.52), Vec3::new(x + w, y0 + 0.08, -4.56), Vec3::new(x - w, y0 + 0.08, -4.56)];
        loft::poly(screens, &q, Vec3::new(0.0, 0.45, 1.0), rgb([0.08, 0.28, 0.33]));
    }
    // pilot: helmet and shoulders
    loft::ellipsoid(pilot, Mat4::from_translation(Vec3::new(0.0, top + 0.4, -3.32)), Vec3::new(0.15, 0.17, 0.17), 6, 10, rgb([0.85, 0.86, 0.84]));
    loft::ellipsoid(pilot, Mat4::from_translation(Vec3::new(0.0, top + 0.42, -3.47)), Vec3::new(0.11, 0.07, 0.03), 3, 8, rgb([0.05, 0.05, 0.06]));
    loft::boxed(pilot, Mat4::from_translation(Vec3::new(0.0, top + 0.12, -3.22)), Vec3::new(0.24, 0.12, 0.14), rgb([0.22, 0.24, 0.22]));
}

/// Drive bell (static) and the hot glow disc inside it
fn build_drive(m: &mut MeshBuilder, glow: &mut MeshBuilder, nozzle: Vec3, r: f32) {
    let t = Mat4::from_translation(Vec3::new(nozzle.x, nozzle.y, 0.0));
    let z0 = 5.9;
    let prof = [(z0, r * 1.15), (nozzle.z - 0.25, r * 1.08), (nozzle.z + 0.25, r * 1.18)];
    loft::lathe_z(m, t, &prof, 12, 0.5, loft::SMOOTH, &mut |i, _| if i == 1 { rgb(GRAPHITE) } else { rgb(METAL) });
    // inside of the bell (reverse profile so normals face inwards)
    let inner = [(nozzle.z + 0.25, r * 1.1), (nozzle.z - 0.2, r * 0.98)];
    loft::lathe_z(m, t, &inner, 12, 0.5, loft::SMOOTH, &mut |_, _| rgb([0.18, 0.18, 0.2]));
    let ring: Vec<Vec3> = (0..16)
        .map(|k| {
            let a = k as f32 / 16.0 * std::f32::consts::TAU;
            // well inside the bell, clear of the hull's rear cap at z 6.0 (5 cm from it, the
            // disc z-fought with the cap on coarse depth buffers)
            Vec3::new(nozzle.x + a.cos() * r, nozzle.y + a.sin() * r, nozzle.z)
        })
        .collect();
    cap(glow, &ring, Vec3::Z, [255, 255, 255, 255]);
}

/// Thruster glow patches: (group, quad). Groups: 0 lift (down-facing), 1 lift down (up-facing),
/// 2 side right-facing, 3 side left-facing, 4 retro (forward-facing), 5 pitch, 6 yaw, 7 roll
fn build_rcs() -> Vec<MeshBuilder> {
    let mut g: Vec<MeshBuilder> = (0..8).map(|_| MeshBuilder::new()).collect();
    let white = [255, 255, 255, 255];
    let quad = |m: &mut MeshBuilder, c: Vec3, u: Vec3, v: Vec3, n: Vec3| {
        let q = [c - u - v, c + u - v, c + u + v, c - u + v];
        loft::poly(m, &q, n, white);
    };
    // lift vents under the hull (on the grilles)
    quad(&mut g[0], Vec3::new(0.0, -0.475, -4.6), Vec3::X * 0.22, Vec3::Z * 0.4, -Vec3::Y);
    quad(&mut g[0], Vec3::new(0.0, -0.57, 1.0), Vec3::X * 0.38, Vec3::Z * 0.4, -Vec3::Y);
    // pod rear nozzles (main pod glow joins the lift and retro groups visually)
    let dih = (-4.0f32).to_radians();
    let py = -0.08 + 3.55 * dih.tan();
    for s in [-1.0f32, 1.0] {
        let px = 4.55 * s;
        // up-facing vents on the pods (push down)
        quad(&mut g[1], Vec3::new(px, py + 0.245, 3.2), Vec3::X * 0.1, Vec3::Z * 0.3, Vec3::Y);
        // side vents on the outboard faces of the pods
        let grp = if s > 0.0 { 2 } else { 3 };
        quad(&mut g[grp], Vec3::new(px + 0.21 * s, py, 3.0), Vec3::Y * 0.1, Vec3::Z * 0.25, Vec3::X * s);
        // forward-facing retro ports behind the pod nose
        quad(&mut g[4], Vec3::new(px, py - 0.06, 1.25), Vec3::X * 0.09, Vec3::Y * 0.06, -Vec3::Z);
        // roll: pod top/bottom pairs
        quad(&mut g[7], Vec3::new(px, py - 0.245, 3.9), Vec3::X * 0.08, Vec3::Z * 0.12, -Vec3::Y);
    }
    // pitch and yaw quads on the nose
    quad(&mut g[5], Vec3::new(0.0, 0.25, -6.0), Vec3::X * 0.1, Vec3::Z * 0.1, Vec3::Y);
    quad(&mut g[5], Vec3::new(0.0, -0.22, -6.0), Vec3::X * 0.1, Vec3::Z * 0.1, -Vec3::Y);
    quad(&mut g[6], Vec3::new(0.48, -0.05, -5.9), Vec3::Y * 0.08, Vec3::Z * 0.1, Vec3::X);
    quad(&mut g[6], Vec3::new(-0.48, -0.05, -5.9), Vec3::Y * 0.08, Vec3::Z * 0.1, -Vec3::X);
    g
}

/// Landing leg (one mesh in the leg's own frame: hinge at the origin, foot below)
fn build_leg(m: &mut MeshBuilder, len: f32) {
    let white = rgb([0.78, 0.79, 0.78]);
    loft::rod(m, Vec3::ZERO, Vec3::new(0.0, -len * 0.55, 0.0), 0.075, 8, white);
    loft::rod(m, Vec3::new(0.0, -len * 0.5, 0.0), Vec3::new(0.0, -len, 0.0), 0.05, 8, rgb(super::paint::CHROME));
    // splayed foot pad
    let t = Mat4::from_translation(Vec3::new(0.0, -len, 0.0)) * Mat4::from_quat(Quat::from_rotation_x(-std::f32::consts::FRAC_PI_2));
    loft::lathe_z(m, t, &[(-0.04, 0.12), (0.06, 0.3), (0.16, 0.3)], 8, 0.5, loft::SMOOTH, &mut |_, _| rgb(GRAPHITE));
    let ring: Vec<Vec3> = (0..8).map(|k| {
        let a = (k as f32 + 0.5) / 8.0 * std::f32::consts::TAU;
        Vec3::new(a.cos() * 0.3, -len - 0.16, a.sin() * 0.3)
    }).collect();
    cap(m, &ring, -Vec3::Y, rgb(GRAPHITE));
}

pub struct ShipModel {
    body: GpuMesh,
    pit: GpuMesh,
    screens: GpuMesh,
    pilot: GpuMesh,
    glass: GpuMesh,
    glow: GpuMesh,
    rcs: Vec<GpuMesh>,
    lights: [GpuMesh; 3],
    leg: GpuMesh,
    /// Leg hinge points and lengths (from the gear definitions)
    legs: Vec<(Vec3, f32, f32)>,
    params: AircraftParams,
}

const SKIN_P: DrawParams = DrawParams {
    tint: [1.0; 4],
    unlit: 0.0,
    rim: 0.3,
    fog: true,
    gloss: 0.35,
    ao_y: [0.0, 0.0],
    depth_bias: 0.0,
    cast_shadow: true,
    receive_shadow: true,
    cull_dist: 0.0,
    vertex_gloss: false,
    fog_max: 0.0,
    pull: 0.0,
};

impl ShipModel {
    pub fn new(gpu: &mut Gpu, params: &AircraftParams) -> ShipModel {
        let mut m = MeshBuilder::new();
        build_fuselage(&mut m);
        let mut right = MeshBuilder::new();
        build_wing(&mut right);
        build_fin(&mut right);
        m.append(&right);
        m.append(&loft::mirrored(&right));
        let mut glow = MeshBuilder::new();
        build_drive(&mut m, &mut glow, params.nozzle, params.nozzle_radius);
        let (mut pit, mut screens, mut pilot) = (MeshBuilder::new(), MeshBuilder::new(), MeshBuilder::new());
        build_cockpit(&mut pit, &mut screens, &mut pilot);
        let rcs = build_rcs().iter().map(|b| gpu.upload(b)).collect();
        // position lights: wingtip pods (red left, green right), white tail
        let dih = (-4.0f32).to_radians();
        let py = -0.08 + 3.55 * dih.tan();
        let light = |p: Vec3| {
            let mut b = MeshBuilder::new();
            loft::ellipsoid(&mut b, Mat4::from_translation(p), Vec3::splat(0.06), 4, 6, [255, 255, 255, 255]);
            b
        };
        let lights = [light(Vec3::new(-4.55, py + 0.26, 2.6)), light(Vec3::new(4.55, py + 0.26, 2.6)), light(Vec3::new(0.0, top_at(4.4).1 + 0.12, 4.4))].map(|b| gpu.upload(&b));
        let mut leg = MeshBuilder::new();
        let len = params.gear.first().map(|g| g.length).unwrap_or(0.9);
        build_leg(&mut leg, len);
        ShipModel {
            body: gpu.upload(&m),
            pit: gpu.upload(&pit),
            screens: gpu.upload(&screens),
            pilot: gpu.upload(&pilot),
            glass: gpu.upload(&build_canopy()),
            glow: gpu.upload(&glow),
            rcs,
            lights,
            leg: gpu.upload(&leg),
            legs: params.gear.iter().map(|g| (g.attach, g.length, g.wheel_radius)).collect(),
            params: params.clone(),
        }
    }

    /// Opaque parts at `model` (body -> world). `cockpit`: the camera is at the pilot's eye.
    pub fn draw(&self, gpu: &mut Gpu, view: &View, env: &Environment, model: Mat4, pose: &ShipPose, cockpit: bool) {
        gpu.draw(&self.body, view, env, model, &SKIN_P, false);
        // legs swing back into the hull as the gear retracts; compression shortens them
        if pose.gear > 0.02 {
            let fold = (1.0 - pose.gear) * 1.45;
            for (i, &(attach, len, foot)) in self.legs.iter().enumerate() {
                let comp = pose.legs.get(i).copied().unwrap_or(0.0);
                // the mesh's foot bottom sits at -(len + 0.16); the physics foot at -(len + foot - comp)
                let sy = ((len + foot - comp) / (len + 0.16)).max(0.3);
                let xf = Mat4::from_translation(attach) * Mat4::from_quat(Quat::from_rotation_x(fold)) * Mat4::from_scale(Vec3::new(1.0, sy, 1.0));
                gpu.draw(&self.leg, view, env, model * xf, &SKIN_P, false);
            }
        }
        if gpu.in_shadow_pass() {
            return;
        }
        let pit_p = DrawParams { gloss: 0.1, cast_shadow: false, ..Default::default() };
        gpu.draw(&self.pit, view, env, model, &pit_p, false);
        let k = 0.9 + 0.5 * env.night;
        gpu.draw(&self.screens, view, env, model, &DrawParams { tint: [k, k, k, 1.0], unlit: 1.0, cast_shadow: false, ..Default::default() }, false);
        if !cockpit {
            gpu.draw(&self.pilot, view, env, model, &pit_p, false);
        }
        // drive core: a blue-white plasma glow that brightens with power, violet-hot in boost
        let spool = pose.spool.clamp(0.0, 1.0);
        let ab = pose.afterburner.clamp(0.0, 1.0);
        let flick = 1.0 + 0.05 * (pose.time * 47.0).sin();
        let e = (0.35 + 1.4 * spool + 1.6 * ab) * flick;
        let tint = [e * (0.45 + 0.35 * ab), e * (0.75 + 0.05 * ab), e * 1.15, 1.0];
        // glow surfaces sit just on the hull: pulled towards the eye so they always win the
        // depth test against what they lie on
        gpu.draw(&self.glow, view, env, model, &DrawParams { tint, unlit: 1.0, cast_shadow: false, receive_shadow: false, pull: 0.002, ..Default::default() }, false);
        // manoeuvring thrusters: pale cyan flares per group
        let r = pose.rcs;
        let t = pose.torque;
        let lvl = [r.y.max(0.0), (-r.y).max(0.0), (-r.x).max(0.0), r.x.max(0.0), r.z.abs(), t.x.abs(), t.y.abs(), t.z.abs()];
        for (mesh, &l) in self.rcs.iter().zip(lvl.iter()) {
            let base = 0.12 + 0.25 * env.night;
            let e = base + 2.6 * l.clamp(0.0, 1.0);
            gpu.draw(mesh, view, env, model, &DrawParams { tint: [e * 0.7, e * 0.95, e * 1.2, 1.0], unlit: 1.0, cast_shadow: false, receive_shadow: false, pull: 0.002, ..Default::default() }, false);
        }
        let k = 0.9 + 1.2 * env.night;
        let blink = if (pose.time * 1.1).fract() < 0.08 { 3.0 } else { 1.0 };
        let cols = [[1.4 * k, 0.15 * k, 0.12 * k], [0.15 * k, 1.3 * k, 0.5 * k], [1.2 * k * blink, 1.2 * k * blink, 1.15 * k * blink]];
        for (mesh, c) in self.lights.iter().zip(cols) {
            gpu.draw(mesh, view, env, model, &DrawParams { tint: [c[0], c[1], c[2], 1.0], unlit: 1.0, cast_shadow: false, ..Default::default() }, false);
        }
    }

    /// Translucent parts (canopy glass, drive plume); call after the opaque scene
    pub fn draw_alpha(&self, gpu: &mut Gpu, view: &View, env: &Environment, model: Mat4, pose: &ShipPose, cockpit: bool) {
        let plume = build_plume(self.params.nozzle, self.params.nozzle_radius, pose.spool, pose.afterburner, pose.time);
        let plume_p = DrawParams { tint: [1.0, 1.0, 1.0, 1.0], unlit: 1.0, cast_shadow: false, receive_shadow: false, ..Default::default() };
        let glass_p = DrawParams { rim: 0.9, gloss: 0.95, ..Default::default() };
        let glass_p = if cockpit { DrawParams { tint: [1.0, 1.0, 1.0, 0.12], rim: 0.0, gloss: 0.3, ..glass_p } } else { glass_p };
        let d_glass = (model.transform_point3(Vec3::new(0.0, 0.9, -3.4)) - view.eye).length();
        let d_plume = (model.transform_point3(self.params.nozzle + Vec3::Z * 2.0) - view.eye).length();
        if d_plume > d_glass {
            gpu.draw_builder(&plume, view, env, model, &plume_p, 1);
        }
        gpu.draw(&self.glass, view, env, model, &glass_p, true);
        if d_plume <= d_glass {
            gpu.draw_builder(&plume, view, env, model, &plume_p, 1);
        }
        if pose.heat > 0.02 {
            let sheath = build_sheath(pose.heat, pose.time);
            gpu.draw_builder(&sheath, view, env, model, &plume_p, 1);
        }
    }
}

/// Entry heating: a glowing bow-shock sheath wrapped around the nose and trailing past the
/// wings, flickering, brighter the harder the entry brake works
fn build_sheath(heat: f32, time: f32) -> MeshBuilder {
    let mut m = MeshBuilder::new();
    let flick = 1.0 + 0.08 * (time * 41.0).sin() + 0.05 * (time * 73.0 + 1.3).sin();
    let a0 = (0.55 * heat.min(1.0)) * flick;
    let n = 16;
    let sm = loft::Smooth { along: true, around: true, crease_cos: -1.0 };
    // outer sheath: from just ahead of the nose, opening out behind the craft
    let prof: Vec<(f32, f32)> = (0..=n)
        .map(|i| {
            let s = i as f32 / n as f32;
            (-8.4 + s * (17.0 + 6.0 * heat), 0.25 + 6.2 * s.powf(0.55) * (0.8 + 0.2 * heat))
        })
        .collect();
    loft::lathe_z(&mut m, Mat4::IDENTITY, &prof, 24, 0.0, sm, &mut |i, j| {
        let s = i as f32 / n as f32;
        let streak = 0.75 + 0.25 * ((j as f32 * 2.3 + time * 9.0).sin() * (s * 11.0 - time * 25.0).sin()).abs();
        // white-hot at the nose, orange, then a faint pink tail
        let c = if s < 0.25 { [1.0, 0.92 - s * 0.8, 0.7 - s * 1.6] } else { [1.0, 0.72 - (s - 0.25) * 0.35, 0.3 + (s - 0.25) * 0.4] };
        rgba(c, a0 * (1.0 - s).powf(1.4) * streak)
    });
    // a bright cap over the nose
    let cap: Vec<(f32, f32)> = (0..=6)
        .map(|i| {
            let s = i as f32 / 6.0;
            (-7.9 + s * 2.6, 0.05 + 1.1 * s.sqrt())
        })
        .collect();
    loft::lathe_z(&mut m, Mat4::IDENTITY, &cap, 16, 0.0, sm, &mut |i, _| {
        let s = i as f32 / 6.0;
        rgba([1.0, 0.95, 0.85], a0 * 1.3 * (1.0 - s))
    });
    m
}

/// The drive's plasma plume: a short translucent blue cone with bright bands, longer in boost
fn build_plume(exit: Vec3, r: f32, spool: f32, ab: f32, time: f32) -> MeshBuilder {
    let mut m = MeshBuilder::new();
    let power = (spool * 0.6 + ab).clamp(0.0, 1.6);
    if power < 0.05 {
        return m;
    }
    let flick = 1.0 + 0.06 * (time * 33.0).sin() + 0.04 * (time * 57.0 + 0.7).sin();
    let len = r * (1.5 + 3.0 * spool + 7.0 * ab) * flick;
    let t = Mat4::from_translation(Vec3::new(exit.x, exit.y, 0.0));
    let z0 = exit.z - 0.1;
    let n = 12;
    let prof: Vec<(f32, f32)> = (0..=n)
        .map(|i| {
            let s = i as f32 / n as f32;
            (z0 + s * len, (r * (0.95 - 0.85 * s.powf(1.3))).max(0.02))
        })
        .collect();
    let sm = loft::Smooth { along: true, around: true, crease_cos: -1.0 };
    let a0 = (0.25 + 0.3 * ab).min(0.6) * power.min(1.0);
    loft::lathe_z(&mut m, t, &prof, 20, 0.0, sm, &mut |i, _| {
        let s = i as f32 / n as f32;
        let band = 0.75 + 0.25 * (s * 18.0 - time * 30.0).sin().abs();
        rgba([0.45 + 0.35 * ab, 0.7, 1.0], a0 * (1.0 - s).powf(1.1) * band)
    });
    // hot core
    let core: Vec<(f32, f32)> = (0..=n)
        .map(|i| {
            let s = i as f32 / n as f32;
            (z0 + 0.05 + s * len * 0.6, (r * 0.5 * (1.0 - s)).max(0.01))
        })
        .collect();
    loft::lathe_z(&mut m, t, &core, 14, 0.0, sm, &mut |i, _| {
        let s = i as f32 / n as f32;
        rgba([0.85, 0.92, 1.0], a0 * 1.2 * (1.0 - s))
    });
    m
}
