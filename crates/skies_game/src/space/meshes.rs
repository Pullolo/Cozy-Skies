//! Procedural meshes for space: bodies seen from afar (worlds, gas giants, moons), rings,
//! the black hole, galaxy discs, soft glows, and the things to visit up close (asteroids,
//! race gates, a derelict station, a signal beacon). Low-poly and flat-shaded where it
//! reads as "cozy model", smooth where it is far away.
use crate::render::mesh::{mix, MeshBuilder};
use crate::scene::planet::{surface_color, PlanetLook};
use macroquad::math::{Mat4, Quat, Vec3};
use skies_core::planet::{relief_elevation, Relief, SEA_LEVEL};
use skies_core::rng::Rng;
use skies_core::universe::GalaxyKind;
use std::f32::consts::{PI, TAU};

fn rgba(c: [f32; 3], a: f32) -> [u8; 4] {
    [(c[0].clamp(0.0, 1.0) * 255.0) as u8, (c[1].clamp(0.0, 1.0) * 255.0) as u8, (c[2].clamp(0.0, 1.0) * 255.0) as u8, (a.clamp(0.0, 1.0) * 255.0) as u8]
}

/// Unit sphere (smooth), coloured per vertex by `color(direction)`
pub fn sphere(rings: usize, segs: usize, color: &dyn Fn(Vec3) -> [u8; 4]) -> MeshBuilder {
    let mut m = MeshBuilder::new();
    let p = |i: usize, j: usize| {
        let th = i as f32 / rings as f32 * PI;
        let ph = j as f32 / segs as f32 * TAU;
        Vec3::new(th.sin() * ph.cos(), th.cos(), th.sin() * ph.sin())
    };
    for i in 0..rings {
        for j in 0..segs {
            let (a, b, c, d) = (p(i, j), p(i, j + 1), p(i + 1, j + 1), p(i + 1, j));
            // outward, counter-clockwise from outside
            if i > 0 {
                m.tri_smooth([(a, a, color(a)), (b, b, color(b)), (c, c, color(c))]);
            }
            if i + 1 < rings {
                m.tri_smooth([(a, a, color(a)), (c, c, color(c)), (d, d, color(d))]);
            }
        }
    }
    m
}

/// Another world of the system seen from afar: its relief and colours
pub fn world(relief: &Relief, look: &PlanetLook) -> MeshBuilder {
    sphere(36, 72, &|d| {
        let u = d.as_dvec3();
        let e = relief_elevation(u, relief);
        let water = relief.seas && e < SEA_LEVEL;
        rgba(surface_color(u, e, water, 0.0, look), 1.0)
    })
}

fn hash(n: u32) -> f32 {
    let mut h = n.wrapping_mul(0x9E37_79B1);
    h ^= h >> 15;
    h = h.wrapping_mul(0x85EB_CA77);
    h ^= h >> 13;
    (h & 0xffff) as f32 / 65535.0
}

/// Smooth value noise on the unit sphere (for colours)
fn snoise(d: Vec3, k: f32, seed: u32) -> f32 {
    let p = d * k + Vec3::splat(seed as f32 * 0.37);
    let i = p.floor();
    let f = p - i;
    let f = f * f * (Vec3::splat(3.0) - 2.0 * f);
    let c = |x: i32, y: i32, z: i32| hash((i.x as i32 + x) as u32 ^ ((i.y as i32 + y) as u32).wrapping_mul(7919) ^ ((i.z as i32 + z) as u32).wrapping_mul(104_729) ^ seed);
    let l = |a: f32, b: f32, t: f32| a + (b - a) * t;
    l(
        l(l(c(0, 0, 0), c(1, 0, 0), f.x), l(c(0, 1, 0), c(1, 1, 0), f.x), f.y),
        l(l(c(0, 0, 1), c(1, 0, 1), f.x), l(c(0, 1, 1), c(1, 1, 1), f.x), f.y),
        f.z,
    )
}

/// Gas giant: soft latitude bands with turbulence and a big storm
pub fn giant(bands: [[f32; 3]; 3], seed: u32) -> MeshBuilder {
    sphere(40, 80, &|d| {
        let turb = snoise(d, 3.0, seed) * 0.6 + snoise(d, 9.0, seed + 3) * 0.25;
        let lat = d.y + turb * 0.18;
        let b = (lat * 9.0 + (seed % 7) as f32).sin() * 0.5 + 0.5;
        let b2 = (lat * 23.0).sin() * 0.5 + 0.5;
        let mut c = mix(bands[0], bands[1], b);
        c = mix(c, bands[2], b2 * 0.35);
        // a storm eye
        let spot = Vec3::new(0.8, -0.25, 0.55).normalize();
        let s = (1.0 - (d.dot(spot) - 0.97).abs() / 0.03).clamp(0.0, 1.0);
        c = mix(c, [bands[1][0] * 1.15, bands[1][1] * 0.85, bands[1][2] * 0.8], s);
        rgba(c, 1.0)
    })
}

/// Grey moon with darker maria and crater speckle
pub fn moon(tint: [f32; 3], seed: u32) -> MeshBuilder {
    sphere(24, 48, &|d| {
        let maria = (snoise(d, 2.2, seed) - 0.45).clamp(0.0, 1.0) * 1.4;
        let speck = snoise(d, 14.0, seed + 9);
        let f = 0.82 - maria * 0.35 + (speck - 0.5) * 0.18;
        rgba([tint[0] * f, tint[1] * f, tint[2] * f], 1.0)
    })
}

/// Flat annulus in the XZ plane (two-sided), radii in units, coloured by `color(r 0..1, angle)`
pub fn annulus(inner: f32, outer: f32, n_r: usize, segs: usize, color: &dyn Fn(f32, f32) -> [u8; 4]) -> MeshBuilder {
    let mut m = MeshBuilder::new();
    for i in 0..n_r {
        for j in 0..segs {
            let r0 = inner + (outer - inner) * i as f32 / n_r as f32;
            let r1 = inner + (outer - inner) * (i + 1) as f32 / n_r as f32;
            let a0 = j as f32 / segs as f32 * TAU;
            let a1 = (j + 1) as f32 / segs as f32 * TAU;
            let p = |r: f32, a: f32| Vec3::new(r * a.cos(), 0.0, r * a.sin());
            let c = |r: f32, a: f32| color((r - inner) / (outer - inner), a);
            let v = [(p(r0, a0), c(r0, a0)), (p(r1, a0), c(r1, a0)), (p(r1, a1), c(r1, a1)), (p(r0, a1), c(r0, a1))];
            for n in [Vec3::Y, -Vec3::Y] {
                let q = |k: usize| (v[k].0, n, v[k].1);
                if n.y > 0.0 {
                    m.tri_smooth([q(0), q(2), q(1)]);
                    m.tri_smooth([q(0), q(3), q(2)]);
                } else {
                    m.tri_smooth([q(0), q(1), q(2)]);
                    m.tri_smooth([q(0), q(2), q(3)]);
                }
            }
        }
    }
    m
}

/// Planetary rings (radii in planet radii): banded, with gaps
pub fn rings(inner: f32, outer: f32, tint: [f32; 3], seed: u32) -> MeshBuilder {
    annulus(inner, outer, 48, 128, &|r, _| {
        let b = (r * 37.0 + seed as f32).sin() * 0.5 + 0.5;
        let fine = (r * 131.0).sin() * 0.5 + 0.5;
        let gap = if (0.55..0.6).contains(&r) { 0.1 } else { 1.0 };
        let edge = (r * 12.0).min((1.0 - r) * 12.0).clamp(0.0, 1.0);
        let a = (0.25 + 0.45 * b + 0.2 * fine) * gap * edge;
        let f = 0.8 + 0.3 * b;
        rgba([tint[0] * f, tint[1] * f, tint[2] * f], a)
    })
}

/// Accretion disk (unit = disk outer radius): white-hot inside to deep red, spiral streaks
pub fn accretion_disk(inner: f32) -> MeshBuilder {
    annulus(inner, 1.0, 40, 160, &|r, a| {
        let streak = ((a * 3.0 + r * 18.0).sin() * 0.5 + 0.5) * 0.35 + 0.65;
        let hot = mix([1.0, 0.95, 0.85], [1.0, 0.55, 0.2], (r * 2.2).min(1.0));
        let c = mix(hot, [0.55, 0.12, 0.10], ((r - 0.45) * 1.8).clamp(0.0, 1.0));
        let alpha = (1.0 - r).powf(0.8) * streak * (r * 25.0).min(1.0);
        rgba(c, alpha)
    })
}

/// Soft round glow facing +Z (unit radius): bright core fading out
pub fn glow() -> MeshBuilder {
    let mut m = MeshBuilder::new();
    let segs = 32;
    let rs = [0.0f32, 0.08, 0.2, 0.4, 0.65, 1.0];
    let al = [1.0f32, 0.85, 0.45, 0.18, 0.06, 0.0];
    for i in 0..rs.len() - 1 {
        for j in 0..segs {
            let a0 = j as f32 / segs as f32 * TAU;
            let a1 = (j + 1) as f32 / segs as f32 * TAU;
            let p = |r: f32, a: f32| Vec3::new(r * a.cos(), r * a.sin(), 0.0);
            let c0 = rgba([1.0; 3], al[i]);
            let c1 = rgba([1.0; 3], al[i + 1]);
            let n = Vec3::Z;
            m.tri_smooth([(p(rs[i], a0), n, c0), (p(rs[i + 1], a0), n, c1), (p(rs[i + 1], a1), n, c1)]);
            if i > 0 {
                m.tri_smooth([(p(rs[i], a0), n, c0), (p(rs[i + 1], a1), n, c1), (p(rs[i], a1), n, c0)]);
            }
        }
    }
    m
}

/// Thin bright ring facing +Z (unit radius = middle of the ring)
pub fn halo_ring(width: f32) -> MeshBuilder {
    let mut m = MeshBuilder::new();
    let segs = 96;
    let rs = [1.0 - width, 1.0 - width * 0.3, 1.0, 1.0 + width * 0.3, 1.0 + width];
    let al = [0.0, 0.7, 1.0, 0.7, 0.0];
    for i in 0..4 {
        for j in 0..segs {
            let a0 = j as f32 / segs as f32 * TAU;
            let a1 = (j + 1) as f32 / segs as f32 * TAU;
            let p = |r: f32, a: f32| Vec3::new(r * a.cos(), r * a.sin(), 0.0);
            let (c0, c1) = (rgba([1.0; 3], al[i]), rgba([1.0; 3], al[i + 1]));
            let n = Vec3::Z;
            m.tri_smooth([(p(rs[i], a0), n, c0), (p(rs[i + 1], a0), n, c1), (p(rs[i + 1], a1), n, c1)]);
            m.tri_smooth([(p(rs[i], a0), n, c0), (p(rs[i + 1], a1), n, c1), (p(rs[i], a1), n, c0)]);
        }
    }
    m
}

/// A galaxy seen from outside: a disc in the XZ plane (unit radius), arms per kind
pub fn galaxy(kind: GalaxyKind, tint: [f32; 3], seed: u32) -> MeshBuilder {
    let arms = match kind {
        GalaxyKind::Spiral => 2.0,
        GalaxyKind::Barred => 2.0,
        GalaxyKind::Elliptical => 0.0,
        GalaxyKind::Ring => 0.0,
    };
    annulus(0.0, 1.0, 24, 96, &|r, a| {
        let core = (-r * r * 18.0).exp();
        let body = match kind {
            GalaxyKind::Elliptical => (-r * r * 4.0).exp(),
            GalaxyKind::Ring => (-((r - 0.72) * 9.0).powi(2)).exp() * (0.75 + 0.25 * (a * 5.0 + seed as f32).sin()),
            _ => {
                let twist = a * arms - r.max(0.05).ln() * 2.6 + seed as f32;
                let arm = (twist.cos() * 0.5 + 0.5).powf(3.0);
                let bar = if kind == GalaxyKind::Barred { (-((r * a.sin()) * 14.0).powi(2)).exp() * (r < 0.35) as i32 as f32 } else { 0.0 };
                (arm * (1.0 - r).powf(0.7) + bar) * (1.0 - r * 0.6)
            }
        };
        let c = mix(tint, [1.0, 0.96, 0.88], core);
        rgba(c, ((body * 0.75 + core) * (1.0 - r).powf(0.4)).min(1.0))
    })
}

/// A lumpy asteroid (unit radius), flat-shaded
pub fn rock(m: &mut MeshBuilder, at: Mat4, seed: u32, tint: [f32; 3]) {
    // icosahedron subdivided once, pushed in and out
    let t = (1.0 + 5f32.sqrt()) / 2.0;
    let mut v: Vec<Vec3> = [
        (-1.0, t, 0.0), (1.0, t, 0.0), (-1.0, -t, 0.0), (1.0, -t, 0.0),
        (0.0, -1.0, t), (0.0, 1.0, t), (0.0, -1.0, -t), (0.0, 1.0, -t),
        (t, 0.0, -1.0), (t, 0.0, 1.0), (-t, 0.0, -1.0), (-t, 0.0, 1.0),
    ]
    .iter()
    .map(|&(x, y, z)| Vec3::new(x, y, z).normalize())
    .collect();
    let mut faces: Vec<[usize; 3]> = vec![
        [0, 11, 5], [0, 5, 1], [0, 1, 7], [0, 7, 10], [0, 10, 11], [1, 5, 9], [5, 11, 4], [11, 10, 2], [10, 7, 6], [7, 1, 8],
        [3, 9, 4], [3, 4, 2], [3, 2, 6], [3, 6, 8], [3, 8, 9], [4, 9, 5], [2, 4, 11], [6, 2, 10], [8, 6, 7], [9, 8, 1],
    ];
    let mut mid = std::collections::HashMap::new();
    let mut split = |a: usize, b: usize, v: &mut Vec<Vec3>| -> usize {
        *mid.entry((a.min(b), a.max(b))).or_insert_with(|| {
            v.push(((v[a] + v[b]) * 0.5).normalize());
            v.len() - 1
        })
    };
    let mut nf = Vec::new();
    for f in &faces {
        let (a, b, c) = (split(f[0], f[1], &mut v), split(f[1], f[2], &mut v), split(f[2], f[0], &mut v));
        nf.extend_from_slice(&[[f[0], a, c], [f[1], b, a], [f[2], c, b], [a, b, c]]);
    }
    faces = nf;
    // squash and dent
    let stretch = Vec3::new(1.0 + hash(seed) * 0.6, 0.65 + hash(seed + 1) * 0.3, 0.8 + hash(seed + 2) * 0.4);
    let pts: Vec<Vec3> = v.iter().map(|&d| d * stretch * (0.78 + 0.32 * snoise(d, 2.3, seed))).collect();
    let shade = 0.75 + hash(seed + 5) * 0.4;
    for f in &faces {
        let (a, b, c) = (at.transform_point3(pts[f[0]]), at.transform_point3(pts[f[1]]), at.transform_point3(pts[f[2]]));
        let n = (b - a).cross(c - a).normalize_or_zero();
        let k = shade * (0.9 + 0.2 * hash(seed ^ (f[0] as u32 * 31 + f[1] as u32)));
        let col = rgba([tint[0] * k, tint[1] * k, tint[2] * k], 1.0);
        // keep outward winding (the icosahedron faces are counter-clockwise from outside)
        let centre = at.transform_point3(Vec3::ZERO);
        if n.dot(a - centre) >= 0.0 {
            m.tri_smooth([(a, n, col), (b, n, col), (c, n, col)]);
        } else {
            m.tri_smooth([(a, -n, col), (c, -n, col), (b, -n, col)]);
        }
    }
}

/// Torus around the Z axis (major radius 1), tube radius `r`
pub fn torus(r: f32, segs: usize, tube: usize, color: [u8; 4]) -> MeshBuilder {
    let mut m = MeshBuilder::new();
    let p = |i: usize, j: usize| {
        let a = i as f32 / segs as f32 * TAU;
        let b = j as f32 / tube as f32 * TAU;
        let c = Vec3::new(a.cos(), a.sin(), 0.0);
        let n = c * b.cos() + Vec3::Z * b.sin();
        (c + n * r, n)
    };
    for i in 0..segs {
        for j in 0..tube {
            let (a, b, c, d) = (p(i, j), p(i + 1, j), p(i + 1, j + 1), p(i, j + 1));
            m.tri_smooth([(a.0, a.1, color), (b.0, b.1, color), (c.0, c.1, color)]);
            m.tri_smooth([(a.0, a.1, color), (c.0, c.1, color), (d.0, d.1, color)]);
        }
    }
    m
}

fn boxed(m: &mut MeshBuilder, at: Mat4, half: Vec3, col: [u8; 4]) {
    m.cube(at, half, col);
}

/// Derelict station in orbit axes (X = prograde): a hub along X with the dock at -X, a
/// habitat ring (spun separately), spokes and solar wings. Returns (hull, ring, lights).
pub fn station(seed: u32) -> (MeshBuilder, MeshBuilder, MeshBuilder) {
    let mut hull = MeshBuilder::new();
    let white = rgba([0.78, 0.77, 0.74], 1.0);
    let grey = rgba([0.48, 0.48, 0.50], 1.0);
    let rust = rgba([0.62, 0.42, 0.30], 1.0);
    let panel = rgba([0.16, 0.22, 0.36], 1.0);
    let along_x = Quat::from_rotation_z(-PI / 2.0);
    // hub: stacked cylinders
    for (x, r, h, c) in [(-130.0, 14.0, 20.0, grey), (-90.0, 26.0, 60.0, white), (-20.0, 34.0, 80.0, white), (50.0, 26.0, 60.0, rust), (100.0, 18.0, 40.0, grey)] {
        hull.cylinder(Mat4::from_rotation_translation(along_x, Vec3::new(x, 0.0, 0.0)), r, h * 0.5, 16, c, c);
    }
    // docking collar
    hull.cylinder(Mat4::from_rotation_translation(along_x, Vec3::new(-145.0, 0.0, 0.0)), 9.0, 6.0, 12, rgba([0.9, 0.62, 0.2], 1.0), grey);
    // solar wings on a truss
    boxed(&mut hull, Mat4::from_translation(Vec3::new(80.0, 0.0, 0.0)), Vec3::new(4.0, 4.0, 160.0), grey);
    for s in [-1.0f32, 1.0] {
        for k in 0..3 {
            let z = s * (55.0 + k as f32 * 38.0);
            // one wing torn half off
            let tilt = if s > 0.0 && k == 2 { 0.5 + hash(seed) * 0.4 } else { 0.15 };
            boxed(&mut hull, Mat4::from_rotation_translation(Quat::from_rotation_z(tilt), Vec3::new(80.0, 0.0, z)), Vec3::new(30.0, 0.6, 16.0), panel);
        }
    }
    // antenna dish
    hull.frustum(Mat4::from_rotation_translation(Quat::from_rotation_x(0.6), Vec3::new(-40.0, 40.0, 0.0)), 2.0, 18.0, 4.0, 14, white, grey);
    // the habitat ring around the hub (spins about X)
    let mut ring = torus(0.08, 64, 10, white);
    let rot = Mat4::from_quat(Quat::from_rotation_y(PI / 2.0)) * Mat4::from_scale(Vec3::splat(170.0));
    let mut r2 = MeshBuilder::new();
    r2.append_transformed(&ring, rot);
    ring = r2;
    for k in 0..4 {
        let a = k as f32 / 4.0 * TAU + 0.4;
        let dir = Vec3::new(0.0, a.cos(), a.sin());
        let q = Quat::from_rotation_arc(Vec3::Y, dir);
        ring.cylinder(Mat4::from_rotation_translation(q, dir * 100.0 + Vec3::new(-20.0, 0.0, 0.0)), 5.0, 62.0, 8, grey, grey);
    }
    // lights: the docking port, window strips along the hub and round the ring
    let mut lights = MeshBuilder::new();
    let warm = rgba([1.0, 0.8, 0.5], 1.0);
    lights.blob(Mat4::from_translation(Vec3::new(-150.0, 0.0, 0.0)), Vec3::splat(5.0), 4, 8, rgba([1.0, 0.6, 0.2], 1.0));
    for (x, r) in [(-90.0, 26.4), (-20.0, 34.4)] {
        for k in 0..10 {
            let a = k as f32 / 10.0 * TAU;
            if hash(seed + 40 + k) < 0.3 {
                continue;
            }
            let at = Vec3::new(x, a.cos() * r, a.sin() * r);
            lights.cube(Mat4::from_rotation_translation(Quat::from_rotation_x(a), at), Vec3::new(18.0, 0.5, 2.5), warm);
        }
    }
    for k in 0..24 {
        let a = k as f32 / 24.0 * TAU;
        if hash(seed + k) < 0.35 {
            continue;
        }
        let p = Vec3::new(-20.0, a.cos() * 175.0, a.sin() * 175.0);
        lights.cube(Mat4::from_rotation_translation(Quat::from_rotation_x(a), p), Vec3::new(9.0, 0.5, 6.0), warm);
    }
    (hull, ring, lights)
}

/// Signal beacon: a tall crystal spire with fins (Y up, ~60 m)
pub fn beacon() -> (MeshBuilder, MeshBuilder) {
    let mut body = MeshBuilder::new();
    let dark = rgba([0.22, 0.24, 0.30], 1.0);
    body.frustum(Mat4::IDENTITY, 6.0, 2.0, 18.0, 6, dark, dark);
    for k in 0..3 {
        let a = k as f32 / 3.0 * TAU;
        boxed(&mut body, Mat4::from_rotation_translation(Quat::from_rotation_y(a), Vec3::new(a.cos() * 8.0, -12.0, -a.sin() * 8.0)), Vec3::new(7.0, 6.0, 0.6), dark);
    }
    let mut crystal = MeshBuilder::new();
    let c = rgba([1.0, 1.0, 1.0], 1.0);
    // elongated octahedron above the spire
    let top = Vec3::new(0.0, 52.0, 0.0);
    let bot = Vec3::new(0.0, 20.0, 0.0);
    let ring: Vec<Vec3> = (0..6).map(|k| {
        let a = k as f32 / 6.0 * TAU;
        Vec3::new(a.cos() * 5.0, 34.0, a.sin() * 5.0)
    }).collect();
    for k in 0..6 {
        let (a, b) = (ring[k], ring[(k + 1) % 6]);
        let n1 = (b - a).cross(top - a).normalize();
        crystal.tri_smooth([(a, -n1, c), (top, -n1, c), (b, -n1, c)]);
        let n2 = (bot - a).cross(b - a).normalize();
        crystal.tri_smooth([(a, -n2, c), (b, -n2, c), (bot, -n2, c)]);
    }
    (body, crystal)
}

/// Random tint for a field's rocks
pub fn rock_tint(r: &mut Rng) -> [f32; 3] {
    let base = [[0.46, 0.42, 0.38], [0.40, 0.38, 0.40], [0.52, 0.44, 0.36], [0.36, 0.36, 0.38]];
    *r.pick(&base)
}
