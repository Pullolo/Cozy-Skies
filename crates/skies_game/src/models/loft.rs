//! Modelling helpers for the aircraft: lofts through cross-section rings (faceted around,
//! smooth along), airfoil panels (wings, tails, control surfaces), lathes, caps and mirroring.
//! Everything goes through the public `MeshBuilder` API (explicit per-vertex normals).
use crate::render::mesh::{MeshBuilder, Vertex};
use macroquad::math::{Mat4, Vec3};

/// Face normal of the quad a-b-c-d (works for quads collapsed into triangles)
fn quad_normal(a: Vec3, b: Vec3, c: Vec3, d: Vec3) -> Vec3 {
    (c - a).cross(d - b).normalize_or_zero()
}

/// How normals are shared between neighbouring faces of a loft
#[derive(Clone, Copy)]
pub struct Smooth {
    /// Share normals along the loft direction (between rings)
    pub along: bool,
    /// Share normals around each ring
    pub around: bool,
    /// Neighbours whose face normals differ by more than this angle (cosine) stay creased
    pub crease_cos: f32,
}

/// Faceted bands around, smooth along the length (the chamfered fuselage look)
pub const FACETED: Smooth = Smooth { along: true, around: false, crease_cos: 0.80 };
/// Smooth everywhere except sharp creases (glass, tyres, nozzle)
pub const SMOOTH: Smooth = Smooth { along: true, around: true, crease_cos: 0.55 };

/// Loft through `rings` (all with the same point count). `closed`: each ring is a closed loop.
/// Outward faces need rings ordered so that cross(around, along) points outwards.
/// `color(ring_i, point_j, quad_centre, face_normal)` colours each quad; a colour with alpha 0
/// leaves the quad out (a hole).
pub fn loft(m: &mut MeshBuilder, rings: &[Vec<Vec3>], closed: bool, sm: Smooth, color: &mut dyn FnMut(usize, usize, Vec3, Vec3) -> [u8; 4]) {
    let nr = rings.len();
    if nr < 2 {
        return;
    }
    let np = rings[0].len();
    let nq = if closed { np } else { np - 1 };
    let nxt = |j: usize| (j + 1) % np;
    // face normals
    let mut fnorm = vec![vec![Vec3::ZERO; nq]; nr - 1];
    for i in 0..nr - 1 {
        for j in 0..nq {
            let (a, b, c, d) = (rings[i][j], rings[i][nxt(j)], rings[i + 1][nxt(j)], rings[i + 1][j]);
            fnorm[i][j] = quad_normal(a, b, c, d);
        }
    }
    let face = |i: isize, j: isize| -> Option<Vec3> {
        if i < 0 || i >= (nr - 1) as isize {
            return None;
        }
        let j = if closed { j.rem_euclid(nq as isize) } else { j };
        if j < 0 || j >= nq as isize {
            return None;
        }
        let n = fnorm[i as usize][j as usize];
        (n != Vec3::ZERO).then_some(n)
    };
    for i in 0..nr - 1 {
        for j in 0..nq {
            let n0 = fnorm[i][j];
            if n0 == Vec3::ZERO {
                continue;
            }
            let (ii, jj) = (i as isize, j as isize);
            // vertex normal for corner (di along, dj around) of this quad
            let corner = |di: isize, dj: isize| -> Vec3 {
                let mut acc = n0;
                let mut add = |n: Option<Vec3>| {
                    if let Some(n) = n {
                        if n.dot(n0) > sm.crease_cos {
                            acc += n;
                        }
                    }
                };
                // neighbouring quads sharing this corner
                let ai = if di == 0 { ii - 1 } else { ii + 1 };
                let aj = if dj == 0 { jj - 1 } else { jj + 1 };
                if sm.along {
                    add(face(ai, jj));
                }
                if sm.around {
                    add(face(ii, aj));
                }
                if sm.along && sm.around {
                    add(face(ai, aj));
                }
                acc.normalize_or_zero()
            };
            let (a, b, c, d) = (rings[i][j], rings[i][nxt(j)], rings[i + 1][nxt(j)], rings[i + 1][j]);
            let (na, nb, nc, nd) = (corner(0, 0), corner(0, 1), corner(1, 1), corner(1, 0));
            let centre = (a + b + c + d) * 0.25;
            let col = color(i, j, centre, n0);
            if col[3] == 0 {
                // alpha 0 = leave a hole (opaque meshes never use alpha 0)
                continue;
            }
            if (b - a).cross(c - a).length_squared() > 1e-12 {
                m.tri_smooth([(a, na, col), (b, nb, col), (c, nc, col)]);
            }
            if (c - a).cross(d - a).length_squared() > 1e-12 {
                m.tri_smooth([(a, na, col), (c, nc, col), (d, nd, col)]);
            }
        }
    }
}

/// Flat cap over a closed ring (fan from its centroid). `out` = direction the cap faces.
pub fn cap(m: &mut MeshBuilder, ring: &[Vec3], out: Vec3, color: [u8; 4]) {
    if ring.len() < 3 {
        return;
    }
    let c = ring.iter().copied().sum::<Vec3>() / ring.len() as f32;
    let n = out.normalize_or_zero();
    for k in 0..ring.len() {
        let (a, b) = (ring[k], ring[(k + 1) % ring.len()]);
        if (a - c).cross(b - c).length_squared() < 1e-12 {
            continue;
        }
        // keep counter-clockwise when seen from `out`
        if (a - c).cross(b - c).dot(n) >= 0.0 {
            m.tri_smooth([(c, n, color), (a, n, color), (b, n, color)]);
        } else {
            m.tri_smooth([(c, n, color), (b, n, color), (a, n, color)]);
        }
    }
}

/// Flat convex polygon with a given facing
pub fn poly(m: &mut MeshBuilder, pts: &[Vec3], out: Vec3, color: [u8; 4]) {
    if pts.len() < 3 {
        return;
    }
    let n = out.normalize_or_zero();
    for k in 1..pts.len() - 1 {
        let (a, b, c) = (pts[0], pts[k], pts[k + 1]);
        if (b - a).cross(c - a).dot(n) >= 0.0 {
            m.tri_smooth([(a, n, color), (b, n, color), (c, n, color)]);
        } else {
            m.tri_smooth([(a, n, color), (c, n, color), (b, n, color)]);
        }
    }
}

/// Mirror a mesh across the X = 0 plane (left side from right side), keeping winding valid
pub fn mirrored(src: &MeshBuilder) -> MeshBuilder {
    let mut out = MeshBuilder::new();
    for ch in &src.chunks {
        for t in ch.indices.chunks(3) {
            let v: Vec<Vertex> = t.iter().map(|&i| ch.vertices[i as usize]).collect();
            let f = |v: &Vertex| (Vec3::new(-v.pos[0], v.pos[1], v.pos[2]), Vec3::new(-v.normal[0], v.normal[1], v.normal[2]), v.color);
            out.tri_smooth([f(&v[0]), f(&v[2]), f(&v[1])]);
        }
    }
    out
}

/// Append `src` transformed by `t` (normals rotated) - re-export of the builder method for brevity
pub fn add(m: &mut MeshBuilder, src: &MeshBuilder, t: Mat4) {
    m.append_transformed(src, t);
}

// ---------------------------------------------------------------------- airfoil panels

/// One spanwise station of a lifting surface
#[derive(Clone, Copy, Debug)]
pub struct Foil {
    /// Leading-edge point
    pub le: Vec3,
    /// Vector from leading edge to trailing edge
    pub chord: Vec3,
    /// Thickness direction (unit, "upper" side)
    pub up: Vec3,
    /// Maximum thickness (m)
    pub t: f32,
}

impl Foil {
    pub fn lerp(&self, o: &Foil, s: f32) -> Foil {
        Foil { le: self.le.lerp(o.le, s), chord: self.chord.lerp(o.chord, s), up: self.up.lerp(o.up, s).normalize_or_zero(), t: self.t + (o.t - self.t) * s }
    }

    /// Point on the surface at chord fraction `f`, `side` +1 upper / -1 lower (0 = camber line)
    pub fn at(&self, f: f32, side: f32) -> Vec3 {
        self.le + self.chord * f + self.up * (half_thickness(f) * self.t * side)
    }
}

/// Symmetric section half thickness (fraction of max thickness, max 0.5 at ~35 % chord):
/// a fairly sharp-nosed fighter section with a closed trailing edge
pub fn half_thickness(f: f32) -> f32 {
    let f = f.clamp(0.0, 1.0);
    let y = 0.2969 * f.powf(0.62) - 0.1260 * f - 0.3516 * f * f + 0.2843 * f * f * f - 0.1036 * f * f * f * f;
    (y * 5.0 * 0.95).max(0.0)
}

/// Closed solid of a lifting surface through span `stations` (at least 2), covering chord
/// fractions `f0(k)..f1(k)` at station `k` (cut faces at both chord ends), capped at both span
/// ends. `n` chord points per side (cosine spacing: denser at both chord ends).
/// Outward faces need cross(chord, span) . up > 0 (right-hand panels: chord backwards (+Z),
/// span outwards (+X), up +Y); mirror the mesh for left-hand parts.
/// `color(point, normal)` colours each quad.
pub fn foil_solid(m: &mut MeshBuilder, stations: &[Foil], f0: &dyn Fn(usize) -> f32, f1: &dyn Fn(usize) -> f32, n: usize, color: &mut dyn FnMut(Vec3, Vec3) -> [u8; 4]) {
    if stations.len() < 2 {
        return;
    }
    let rings: Vec<Vec<Vec3>> = stations
        .iter()
        .enumerate()
        .map(|(k, s)| {
            let (a, b) = (f0(k), f1(k));
            let fs: Vec<f32> = (0..n).map(|i| a + (b - a) * (0.5 - 0.5 * (std::f32::consts::PI * i as f32 / (n - 1) as f32).cos())).collect();
            // upper surface LE -> TE, then lower surface TE -> LE
            let mut r: Vec<Vec3> = fs.iter().map(|&f| s.at(f, 1.0)).collect();
            r.extend(fs.iter().rev().map(|&f| s.at(f, -1.0)));
            r
        })
        .collect();
    loft(m, &rings, true, Smooth { along: true, around: true, crease_cos: 0.9 }, &mut |_, _, c, nn| color(c, nn));
    let first = &rings[0];
    let last = &rings[rings.len() - 1];
    let span = (stations[stations.len() - 1].le - stations[0].le).normalize_or_zero();
    let c0 = color(first.iter().copied().sum::<Vec3>() / first.len() as f32, -span);
    cap(m, first, -span, c0);
    let c1 = color(last.iter().copied().sum::<Vec3>() / last.len() as f32, span);
    cap(m, last, span, c1);
}

// ---------------------------------------------------------------------- lathes / primitives

/// Surface of revolution around the local Z axis of `t`: profile of (z, radius) pairs.
/// `color(profile_segment, around_segment)`. Rings run along +Z, so the profile must go
/// "forwards" along the outside (outward normals); reverse it for inside surfaces.
pub fn lathe_z(m: &mut MeshBuilder, t: Mat4, profile: &[(f32, f32)], segs: usize, phase: f32, sm: Smooth, color: &mut dyn FnMut(usize, usize) -> [u8; 4]) {
    let rings: Vec<Vec<Vec3>> = profile
        .iter()
        .map(|&(z, r)| {
            (0..segs)
                .map(|k| {
                    // counter-clockwise seen from +Z so that cross(around, along) points outwards
                    let a = (k as f32 + phase) / segs as f32 * std::f32::consts::TAU;
                    t.transform_point3(Vec3::new(a.cos() * r, a.sin() * r, z))
                })
                .collect()
        })
        .collect();
    loft(m, &rings, true, sm, &mut |i, j, _, _| color(i, j));
}

/// Cylinder between two points (axis a -> b), radius r, flat capped
pub fn rod(m: &mut MeshBuilder, a: Vec3, b: Vec3, r: f32, segs: usize, color: [u8; 4]) {
    let t = frame_z(a, b);
    let len = (b - a).length();
    lathe_z(m, t, &[(0.0, r), (len, r)], segs, 0.5, SMOOTH, &mut |_, _| color);
    let ring = |z: f32| -> Vec<Vec3> {
        (0..segs)
            .map(|k| {
                let ang = (k as f32 + 0.5) / segs as f32 * std::f32::consts::TAU;
                t.transform_point3(Vec3::new(ang.cos() * r, ang.sin() * r, z))
            })
            .collect()
    };
    let dir = (b - a).normalize_or_zero();
    cap(m, &ring(0.0), -dir, color);
    cap(m, &ring(len), dir, color);
}

/// Transform whose local +Z runs from `a` towards `b` (origin at `a`)
pub fn frame_z(a: Vec3, b: Vec3) -> Mat4 {
    let z = (b - a).normalize_or(Vec3::Z);
    let helper = if z.y.abs() < 0.9 { Vec3::Y } else { Vec3::X };
    let x = helper.cross(z).normalize();
    let y = z.cross(x);
    Mat4::from_cols(x.extend(0.0), y.extend(0.0), z.extend(0.0), a.extend(1.0))
}

/// Box with 8 explicit corners (bottom 4 counter-clockwise from below, then top 4) with flat
/// normals pointing outwards
pub fn hexa(m: &mut MeshBuilder, p: [Vec3; 8], color: [u8; 4]) {
    let c = p.iter().copied().sum::<Vec3>() / 8.0;
    let faces = [[0, 1, 2, 3], [7, 6, 5, 4], [3, 2, 6, 7], [1, 0, 4, 5], [0, 3, 7, 4], [2, 1, 5, 6]];
    for f in faces {
        let q = [p[f[0]], p[f[1]], p[f[2]], p[f[3]]];
        let fc = (q[0] + q[1] + q[2] + q[3]) * 0.25;
        let mut n = quad_normal(q[0], q[1], q[2], q[3]);
        if n == Vec3::ZERO {
            continue;
        }
        if n.dot(fc - c) < 0.0 {
            n = -n;
        }
        poly(m, &q, n, color);
    }
}

/// Box from a centre, half extents and a transform
pub fn boxed(m: &mut MeshBuilder, t: Mat4, h: Vec3, color: [u8; 4]) {
    let p = [
        Vec3::new(-h.x, -h.y, -h.z),
        Vec3::new(h.x, -h.y, -h.z),
        Vec3::new(h.x, -h.y, h.z),
        Vec3::new(-h.x, -h.y, h.z),
        Vec3::new(-h.x, h.y, -h.z),
        Vec3::new(h.x, h.y, -h.z),
        Vec3::new(h.x, h.y, h.z),
        Vec3::new(-h.x, h.y, h.z),
    ];
    hexa(m, p.map(|v| t.transform_point3(v)), color);
}

/// Square-ish beam between two points (width w across, thickness d along `up`)
pub fn beam(m: &mut MeshBuilder, a: Vec3, b: Vec3, w: f32, d: f32, up: Vec3, color: [u8; 4]) {
    let dir = (b - a).normalize_or(Vec3::Z);
    let side = dir.cross(up).normalize_or(Vec3::X) * (w * 0.5);
    let upv = side.cross(dir).normalize_or(Vec3::Y) * (d * 0.5);
    let p = [a - side - upv, a + side - upv, b + side - upv, b - side - upv, a - side + upv, a + side + upv, b + side + upv, b - side + upv];
    hexa(m, p, color);
}

/// Smooth ellipsoid
pub fn ellipsoid(m: &mut MeshBuilder, t: Mat4, r: Vec3, rings: usize, segs: usize, color: [u8; 4]) {
    let mut rs = Vec::new();
    for i in 0..=rings {
        let phi = i as f32 / rings as f32 * std::f32::consts::PI;
        // from -Z pole to +Z pole
        let z = -phi.cos();
        let rad = phi.sin();
        rs.push(
            (0..segs)
                .map(|k| {
                    let a = k as f32 / segs as f32 * std::f32::consts::TAU;
                    t.transform_point3(Vec3::new(a.cos() * rad * r.x, a.sin() * rad * r.y, z * r.z))
                })
                .collect::<Vec<_>>(),
        );
    }
    loft(m, &rs, true, Smooth { along: true, around: true, crease_cos: -1.0 }, &mut |_, _, _, _| color);
}
