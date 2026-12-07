//! F-35A outer mould line: the fuselage as a loft through cross-sections generated from
//! authored key-point curves along the body (nose tip z = -9.1 .. nozzle base z = 5.65), the
//! DSI intakes (bump + forward-swept, raked mouth), the cockpit tub under the bubble canopy,
//! the canopy glass, the tail booms and the gear-bay openings.
//!
//! Body frame: +X right, +Y up, -Z forward, origin at the CG.
//!
//! Every station's right half section runs from the keel (bottom centre) to the top centre
//! through key points: belly edge `B`, lower-side point `L`, chine `C` (the sharp edge running
//! from the nose into the wing leading edge, later the stabilator root line on the booms),
//! shoulder `S` and the canopy sill / spine edge `T`. Ahead of the intake lip the section is in
//! [`Mode::Fore`]: `B..L` is the fuselage side wall carrying the diverterless-intake bump and
//! `L..C` the shelf under the chine. Behind the lip it is [`Mode::Cowl`]: `B..L` is the cowl
//! bottom and `L..C` the cowl's outer side. The mouth is the surface between the two.
use super::loft::{self, Smooth};
use super::paint;
use crate::render::mesh::MeshBuilder;
use macroquad::math::{Vec2, Vec3};

// ---------------------------------------------------------------------- curves

/// A smooth curve through (z, value) knots: monotone cubic (no overshoot), clamped at the ends
pub struct Curve(pub &'static [(f32, f32)]);

impl Curve {
    pub fn at(&self, z: f32) -> f32 {
        let k = self.0;
        let n = k.len();
        if n == 1 || z <= k[0].0 {
            return k[0].1;
        }
        if z >= k[n - 1].0 {
            return k[n - 1].1;
        }
        let i = (0..n - 1).find(|&i| z <= k[i + 1].0).unwrap_or(n - 2);
        let slope = |j: usize| -> f32 { (k[j + 1].1 - k[j].1) / (k[j + 1].0 - k[j].0) };
        let tangent = |j: usize| -> f32 {
            if j == 0 {
                return slope(0);
            }
            if j == n - 1 {
                return slope(n - 2);
            }
            let (dl, dr) = (slope(j - 1), slope(j));
            if dl * dr <= 0.0 {
                0.0
            } else {
                2.0 / (1.0 / dl + 1.0 / dr)
            }
        };
        let (z0, z1) = (k[i].0, k[i + 1].0);
        let h = z1 - z0;
        let t = (z - z0) / h;
        let (t2, t3) = (t * t, t * t * t);
        (2.0 * t3 - 3.0 * t2 + 1.0) * k[i].1 + (t3 - 2.0 * t2 + t) * h * tangent(i) + (-2.0 * t3 + 3.0 * t2) * k[i + 1].1 + (t3 - t2) * h * tangent(i + 1)
    }
}

pub fn smoothstep(e0: f32, e1: f32, x: f32) -> f32 {
    let t = ((x - e0) / (e1 - e0)).clamp(0.0, 1.0);
    t * t * (3.0 - 2.0 * t)
}

// ---------------------------------------------------------------------- layout constants

pub const NOSE_Z: f32 = -9.1;
/// Canopy glass: front tip and aft end (z)
pub const CANOPY_FRONT: f32 = -6.45;
pub const CANOPY_AFT: f32 = -3.1;
/// Where the fuselage ends in the round nozzle shroud
pub const BODY_END: f32 = 5.65;
pub const SHROUD_R: f32 = 0.68;
/// Aft body starts blending from the boom section into the round shroud
const AFT_BLEND: f32 = 4.6;

/// Nose gear bay (z range) and main gear bays (z range)
pub const NOSE_BAY: (f32, f32) = (-6.7, -5.0);
pub const MAIN_BAY: (f32, f32) = (0.12, 1.08);

/// Intake lip plane: z of the lip at (x, y) on the right side (forward-swept: the outer edge
/// leads a little in plan; raked in profile: the top leads)
pub fn lip_z(x: f32, y: f32) -> f32 {
    -3.434 - 0.25 * x - 0.40 * y
}

// keel (bottom centre) height
const KEEL: Curve = Curve(&[(-9.1, 0.0), (-8.85, -0.10), (-8.55, -0.19), (-8.2, -0.27), (-7.8, -0.34), (-7.4, -0.40), (-7.0, -0.455), (-6.6, -0.51), (-6.2, -0.56), (-5.8, -0.61), (-5.4, -0.66), (-5.0, -0.71), (-4.6, -0.75), (-4.2, -0.785), (-3.8, -0.81), (-3.4, -0.83), (-3.0, -0.845), (-2.4, -0.85), (3.6, -0.85), (4.2, -0.835), (4.6, -0.81)]);
// belly edge
const BX: Curve = Curve(&[(-9.1, 0.0), (-8.85, 0.04), (-8.55, 0.08), (-8.2, 0.12), (-7.8, 0.155), (-7.4, 0.19), (-7.0, 0.22), (-6.6, 0.245), (-6.2, 0.27), (-5.8, 0.295), (-5.4, 0.32), (-5.0, 0.345), (-4.6, 0.37), (-4.2, 0.395), (-3.8, 0.42), (-3.1, 0.45), (-2.7, 0.52), (-2.2, 0.66), (-1.6, 0.84), (-1.0, 0.96), (0.0, 1.0), (2.9, 1.0), (3.6, 0.95), (4.2, 0.91), (4.6, 0.90)]);
const BY_OFF: Curve = Curve(&[(-9.1, 0.0), (-7.0, 0.02), (-4.0, 0.03), (-3.1, 0.04), (-2.5, 0.025), (-1.0, 0.012), (3.0, 0.012), (4.6, 0.01)]);
// lower-side point, fore mode (top inner corner of the intake mouth at the lip)
const LFX: Curve = Curve(&[(-9.1, 0.0), (-8.85, 0.075), (-8.55, 0.155), (-8.2, 0.24), (-7.8, 0.32), (-7.4, 0.40), (-7.0, 0.48), (-6.6, 0.55), (-6.2, 0.615), (-5.8, 0.665), (-5.4, 0.695), (-5.0, 0.70), (-4.6, 0.69), (-4.2, 0.67), (-3.8, 0.645), (-3.3, 0.625), (-2.5, 0.625)]);
const LFY: Curve = Curve(&[(-9.1, 0.0), (-8.85, -0.05), (-8.55, -0.095), (-8.2, -0.135), (-7.8, -0.17), (-7.4, -0.20), (-7.0, -0.225), (-6.6, -0.245), (-6.2, -0.255), (-5.8, -0.25), (-5.4, -0.22), (-5.0, -0.17), (-4.6, -0.12), (-4.2, -0.07), (-3.8, -0.035), (-3.3, -0.02), (-2.5, -0.02)]);
// lower-side point, cowl mode (bottom outer corner of the intake cowl, then the lower side)
const LCX: Curve = Curve(&[(-3.6, 0.97), (-3.0, 1.01), (-2.5, 1.07), (-1.8, 1.15), (-1.0, 1.21), (0.0, 1.25), (1.0, 1.25), (2.0, 1.2), (2.9, 1.1), (3.6, 1.02), (4.2, 1.0), (4.6, 0.99)]);
const LCY: Curve = Curve(&[(-3.6, -0.71), (-3.0, -0.71), (-2.5, -0.69), (-1.8, -0.62), (-1.0, -0.53), (0.0, -0.46), (1.0, -0.43), (2.0, -0.41), (2.9, -0.40), (4.6, -0.40)]);
// chine: a gently convex ogive in plan from the nose to the intake's top outer corner, then
// the cowl edge into the wing root, then the stabilator root line on the booms
const CX: Curve = Curve(&[(-9.1, 0.0), (-8.85, 0.11), (-8.55, 0.225), (-8.2, 0.34), (-7.8, 0.455), (-7.4, 0.56), (-7.0, 0.655), (-6.6, 0.745), (-6.2, 0.83), (-5.8, 0.91), (-5.4, 0.985), (-5.0, 1.06), (-4.6, 1.13), (-4.2, 1.195), (-3.8, 1.25), (-3.4, 1.29), (-3.0, 1.33), (-2.5, 1.375), (-2.0, 1.42), (-1.66, 1.455), (-1.0, 1.48), (0.0, 1.49), (2.0, 1.49), (2.6, 1.47), (3.0, 1.40), (3.5, 1.22), (4.0, 1.14), (4.6, 1.13)]);
const CY: Curve = Curve(&[(-9.1, 0.0), (-8.2, 0.03), (-7.0, 0.065), (-6.0, 0.10), (-5.0, 0.14), (-4.2, 0.175), (-3.8, 0.19), (-3.0, 0.17), (-2.4, 0.14), (-1.66, 0.09), (-1.0, 0.05), (0.0, 0.025), (2.9, 0.02), (3.6, 0.0), (4.6, 0.0)]);
// shoulder (upper side), rising to the fin roots on the booms
const SX: Curve = Curve(&[(-9.1, 0.0), (-8.85, 0.05), (-8.55, 0.11), (-8.2, 0.17), (-7.8, 0.235), (-7.4, 0.30), (-7.0, 0.365), (-6.6, 0.43), (-6.2, 0.495), (-5.8, 0.57), (-5.4, 0.645), (-5.0, 0.72), (-4.6, 0.80), (-4.2, 0.875), (-3.8, 0.94), (-3.45, 0.98), (-3.0, 1.03), (-2.0, 1.09), (-1.0, 1.14), (0.0, 1.16), (1.0, 1.2), (2.0, 1.3), (2.9, 1.38), (4.6, 1.38)]);
const SY: Curve = Curve(&[(-9.1, 0.0), (-8.85, 0.05), (-8.55, 0.11), (-8.2, 0.165), (-7.8, 0.215), (-7.4, 0.26), (-7.0, 0.30), (-6.6, 0.345), (-6.2, 0.39), (-5.8, 0.43), (-5.4, 0.465), (-5.0, 0.49), (-4.6, 0.51), (-4.2, 0.52), (-3.8, 0.53), (-3.45, 0.52), (-3.0, 0.50), (-2.0, 0.48), (-1.0, 0.47), (0.0, 0.47), (1.0, 0.50), (2.0, 0.60), (2.9, 0.74), (4.6, 0.74)]);
// canopy sill (under the glass) / spine edge / inner top edge of the booms
const TX: Curve = Curve(&[(-9.1, 0.0), (-8.85, 0.035), (-8.55, 0.07), (-8.2, 0.095), (-7.8, 0.11), (-7.4, 0.12), (-7.0, 0.125), (-6.6, 0.13), (-6.45, 0.13), (-6.2, 0.31), (-5.9, 0.41), (-5.5, 0.47), (-5.0, 0.50), (-4.5, 0.51), (-4.0, 0.49), (-3.6, 0.43), (-3.3, 0.34), (-3.1, 0.27), (-2.5, 0.42), (-1.8, 0.50), (-1.0, 0.55), (0.0, 0.58), (1.0, 0.62), (2.0, 0.75), (2.9, 1.0), (4.2, 0.98), (4.6, 0.96)]);
const TY: Curve = Curve(&[(-9.1, 0.0), (-8.85, 0.07), (-8.55, 0.145), (-8.2, 0.215), (-7.8, 0.28), (-7.4, 0.335), (-7.0, 0.38), (-6.6, 0.445), (-6.45, 0.50), (-6.2, 0.59), (-5.9, 0.68), (-5.5, 0.75), (-5.0, 0.785), (-4.5, 0.80), (-4.0, 0.82), (-3.6, 0.86), (-3.3, 0.92), (-3.1, 0.97), (-2.5, 0.90), (-1.8, 0.86), (-1.0, 0.83), (0.0, 0.80), (1.0, 0.78), (2.0, 0.77), (2.9, 0.77), (3.6, 0.76), (4.2, 0.75), (4.6, 0.74)]);
// top centre: forebody top, the cockpit tub floor under the canopy, then the spine
const TOP: Curve = Curve(&[(-9.1, 0.0), (-8.85, 0.095), (-8.55, 0.18), (-8.2, 0.26), (-7.8, 0.325), (-7.4, 0.38), (-7.0, 0.425), (-6.6, 0.47), (-6.45, 0.502), (-6.25, 0.49), (-6.0, 0.43), (-5.75, 0.34), (-5.5, 0.30), (-4.1, 0.30), (-3.8, 0.40), (-3.5, 0.62), (-3.25, 0.88), (-3.1, 1.04), (-2.5, 1.01), (-1.8, 0.975), (-1.0, 0.94), (0.0, 0.905), (1.0, 0.87), (2.0, 0.83), (2.9, 0.79), (3.6, 0.765), (4.2, 0.735), (4.6, 0.72)]);
// canopy glass top line
pub const GLASS_TOP: Curve = Curve(&[(-6.45, 0.503), (-6.15, 0.70), (-5.85, 0.90), (-5.55, 1.09), (-5.25, 1.255), (-5.0, 1.37), (-4.75, 1.44), (-4.5, 1.465), (-4.25, 1.455), (-3.95, 1.405), (-3.65, 1.315), (-3.35, 1.185), (-3.1, 1.05)]);
// bulges (outward offset at the middle of a segment, fraction of its length) and the top arc
// fullness
const GA: Curve = Curve(&[(-9.1, 0.01), (-7.0, 0.015), (-3.0, 0.012), (4.6, 0.01)]);
const GBF: Curve = Curve(&[(-9.1, 0.02), (-7.0, 0.02), (-5.5, 0.015), (-4.8, 0.0), (-2.5, 0.0)]);
const GCF: Curve = Curve(&[(-9.1, 0.02), (-7.0, 0.02), (-5.0, 0.02), (-3.5, 0.0)]);
const GBC: Curve = Curve(&[(-3.6, 0.0), (-2.5, 0.015), (-1.0, 0.04), (2.0, 0.04), (3.6, 0.0)]);
const GCC: Curve = Curve(&[(-3.6, 0.02), (-2.5, 0.04), (-1.0, 0.05), (1.5, 0.05), (2.9, 0.0)]);
const GD: Curve = Curve(&[(-9.1, 0.025), (-7.0, 0.025), (-5.0, 0.04), (-3.0, 0.07), (0.0, 0.07), (1.5, 0.05), (2.9, 0.0)]);
const GE: Curve = Curve(&[(-9.1, 0.03), (-7.0, 0.03), (-6.45, 0.04), (-5.0, 0.05), (-3.0, 0.05), (0.0, 0.05), (2.0, 0.02), (2.9, 0.0)]);
const GF: Curve = Curve(&[(-9.1, 0.4), (-6.45, 0.5), (-6.0, 0.85), (-3.6, 0.85), (-3.1, 0.55), (2.0, 0.6), (2.9, 0.25), (4.6, 0.25)]);

/// Which side of the intake lip a section describes
#[derive(Clone, Copy, PartialEq, Debug)]
pub enum Mode {
    Fore,
    Cowl,
}

/// Points per right half section, keel .. top centre inclusive
pub const HALF: usize = 25;
/// Points per full ring
pub const RING: usize = 2 * HALF - 2;
/// Key point indices in the half section
pub const I_B: usize = 4;
pub const I_L: usize = 8;
pub const I_C: usize = 12;
pub const I_S: usize = 16;
pub const I_T: usize = 19;
pub const I_TOP: usize = 24;

/// Key points of one station (right half)
#[derive(Clone, Copy, Debug)]
pub struct Keys {
    pub keel: Vec2,
    pub b: Vec2,
    pub l: Vec2,
    pub c: Vec2,
    pub s: Vec2,
    pub t: Vec2,
    pub top: f32,
}

pub fn keys(z: f32, mode: Mode) -> Keys {
    let k = KEEL.at(z);
    let l = match mode {
        Mode::Fore => Vec2::new(LFX.at(z), LFY.at(z)),
        Mode::Cowl => Vec2::new(LCX.at(z), LCY.at(z)),
    };
    Keys {
        keel: Vec2::new(0.0, k),
        b: Vec2::new(BX.at(z), k + BY_OFF.at(z)),
        l,
        c: Vec2::new(CX.at(z), CY.at(z)),
        s: Vec2::new(SX.at(z), SY.at(z)),
        t: Vec2::new(TX.at(z), TY.at(z)),
        top: TOP.at(z),
    }
}

/// Outward normal of a segment a -> b of the right half (sections run counter-clockwise
/// seen from behind: keel -> right side -> top)
fn seg_out(a: Vec2, b: Vec2) -> Vec2 {
    let d = (b - a).normalize_or_zero();
    Vec2::new(d.y, -d.x)
}

/// Point on a bulged segment: straight line plus a parabolic outward offset of `bulge` times
/// the segment length at its middle
fn bulged(a: Vec2, b: Vec2, u: f32, bulge: f32) -> Vec2 {
    a.lerp(b, u) + seg_out(a, b) * (bulge * (b - a).length() * 4.0 * u * (1.0 - u))
}

/// The diverterless supersonic inlet bump on the side wall ahead of the intake (outward
/// offset, m) at `z`, at height fraction `v` (0 = belly edge, 1 = mouth top)
pub fn dsi_bump(z: f32, v: f32) -> f32 {
    let along = if z < -4.35 { smoothstep(-5.5, -4.35, z) } else { 1.0 - 0.7 * smoothstep(-4.35, -2.8, z) };
    let across = (std::f32::consts::PI * v.clamp(0.0, 1.0)).sin().powf(0.8) * (0.75 + 0.25 * v);
    0.17 * along * across
}

/// Right half section at `z` (x, y), keel first, top centre last
pub fn half_section(z: f32, mode: Mode) -> [Vec2; HALF] {
    let k = keys(z, mode);
    let mut p = [Vec2::ZERO; HALF];
    // A: flat belly keel -> B, points at fractions that line up with the gear bay openings
    let a1 = 0.62 + (0.05 - 0.62) * smoothstep(-4.9, -0.3, z);
    let fr = [0.0, a1, 0.86, 0.95];
    for (i, f) in fr.iter().enumerate() {
        p[i] = bulged(k.keel, k.b, *f, GA.at(z));
    }
    // B: side wall (fore, with the inlet bump) or cowl bottom / lower side (cowl)
    for i in 0..4 {
        let u = i as f32 / 4.0;
        p[I_B + i] = match mode {
            Mode::Fore => bulged(k.b, k.l, u, GBF.at(z)) + seg_out(k.b, k.l) * dsi_bump(z, u),
            Mode::Cowl => bulged(k.b, k.l, u, GBC.at(z)),
        };
    }
    // C: shelf under the chine (fore) or cowl outer side (cowl)
    let gc = if mode == Mode::Fore { GCF.at(z) } else { GCC.at(z) };
    for i in 0..4 {
        p[I_L + i] = bulged(k.l, k.c, i as f32 / 4.0, gc);
    }
    // D: chine -> shoulder, E: shoulder -> sill / spine edge
    for i in 0..4 {
        p[I_C + i] = bulged(k.c, k.s, i as f32 / 4.0, GD.at(z));
    }
    for i in 0..3 {
        p[I_S + i] = bulged(k.s, k.t, i as f32 / 3.0, GE.at(z));
    }
    // F: quadratic Bezier from T to the top centre (horizontal there). Over the outer skin it
    // continues the E slope; under the canopy it drops into the cockpit tub (sill edge, wall,
    // floor).
    let top = Vec2::new(0.0, k.top);
    let full = GF.at(z);
    let ctrl = if k.top < k.t.y - 0.03 {
        Vec2::new(k.t.x * 0.95, k.top)
    } else {
        let d = (k.t - k.s).normalize_or_zero();
        let reach = if d.y > 0.05 { ((k.top - k.t.y) / d.y).max(0.0) } else { 0.0 };
        let mut c = k.t + d * reach;
        c.x = c.x.clamp(0.0, k.t.x);
        c.y = k.top;
        c
    };
    let ctrl = ((k.t + top) * 0.5).lerp(ctrl, full);
    for i in 0..=5 {
        let u = i as f32 / 5.0;
        let w = 1.0 - u;
        p[I_T + i] = k.t * (w * w) + ctrl * (2.0 * w * u) + top * (u * u);
    }
    p[I_TOP].x = 0.0;
    // aft: blend into the round nozzle shroud
    if z > AFT_BLEND {
        let b = smoothstep(AFT_BLEND, BODY_END, z);
        for (i, q) in p.iter_mut().enumerate() {
            let th = -std::f32::consts::FRAC_PI_2 + std::f32::consts::PI * i as f32 / (HALF - 1) as f32;
            *q = q.lerp(Vec2::new(th.cos(), th.sin()) * SHROUD_R, b);
        }
    }
    p
}

/// Half-section index of full-ring point `j` and its side (+1 right, -1 left)
pub fn ring_index(j: usize) -> (usize, f32) {
    if j < HALF {
        (j, 1.0)
    } else {
        (RING - j, -1.0)
    }
}

/// Is half index `h` part of the intake mouth outline (B .. C)?
fn intake_pt(h: usize) -> bool {
    (I_B..=I_C).contains(&h)
}

fn intake_inner(h: usize) -> bool {
    h > I_B && h < I_C
}

// ---------------------------------------------------------------------- rings

/// One ring of the fuselage loft
#[derive(Clone, Copy, Debug)]
enum Ring {
    /// Plain station at z
    Plain(Mode, f32),
    /// Ring following the intake lip plane: z = lip_z + `dz_in` for the mouth points,
    /// + `dz_edge` for the mouth's end points (belly edge, chine), + `dz_out` elsewhere
    Lip { mode: Mode, dz_in: f32, dz_edge: f32, dz_out: f32, tag: LipTag },
}

#[derive(Clone, Copy, Debug, PartialEq)]
enum LipTag {
    Before,
    Wall,
    Deep,
    Mouth,
    Edge,
    After,
}

/// Lip-plane z of every half-section point (from a reference section)
fn lip_refs(mode: Mode) -> [f32; HALF] {
    let sec = half_section(-3.6, mode);
    let zb = lip_z(sec[I_B].x, sec[I_B].y);
    let zc = lip_z(sec[I_C].x, sec[I_C].y);
    let mut out = [0.0; HALF];
    for (h, o) in out.iter_mut().enumerate() {
        *o = if h < I_B {
            zb
        } else if h > I_C {
            zc
        } else {
            lip_z(sec[h].x, sec[h].y)
        };
    }
    out
}

fn ring_list() -> Vec<Ring> {
    use Mode::*;
    let mut r = Vec::new();
    let fore = [
        -9.1, -9.02, -8.92, -8.8, -8.66, -8.5, -8.33, -8.15, -7.95, -7.75, -7.55, -7.35, -7.15, -6.95, NOSE_BAY.0, -6.55, CANOPY_FRONT, -6.33, -6.2, -6.07, -5.94, -5.8, -5.65, -5.5, -5.35, -5.2, NOSE_BAY.1, -4.85, -4.68, -4.5,
    ];
    for z in fore {
        r.push(Ring::Plain(Fore, z));
    }
    // intake lip
    r.push(Ring::Lip { mode: Fore, dz_in: -0.25, dz_edge: -0.25, dz_out: -0.33, tag: LipTag::Before });
    r.push(Ring::Lip { mode: Fore, dz_in: 0.0, dz_edge: 0.0, dz_out: -0.16, tag: LipTag::Wall });
    r.push(Ring::Lip { mode: Fore, dz_in: 0.55, dz_edge: 0.01, dz_out: 0.0, tag: LipTag::Deep });
    r.push(Ring::Lip { mode: Cowl, dz_in: 0.015, dz_edge: 0.015, dz_out: 0.12, tag: LipTag::Mouth });
    r.push(Ring::Lip { mode: Cowl, dz_in: 0.05, dz_edge: 0.05, dz_out: 0.24, tag: LipTag::Edge });
    r.push(Ring::Lip { mode: Cowl, dz_in: 0.28, dz_edge: 0.28, dz_out: 0.40, tag: LipTag::After });
    let aft = [
        -2.55, -2.3, -2.05, -1.8, -1.5, -1.2, -0.9, -0.6, -0.3, 0.0, MAIN_BAY.0, 0.44, 0.76, MAIN_BAY.1, 1.4, 1.75, 2.1, 2.45, 2.75, 3.0, 3.25, 3.5, 3.75, 4.0, 4.25, 4.5, 4.7, 4.9, 5.08, 5.24, 5.38, 5.5, 5.6, BODY_END,
    ];
    for z in aft {
        r.push(Ring::Plain(Cowl, z));
    }
    r
}

/// Is the loft quad between rings at z0..z1 and half points h0..h1 (h1 = h0 + 1) a gear bay
/// opening?
fn bay_hole(z0: f32, z1: f32, h0: usize) -> bool {
    let zc = (z0 + z1) * 0.5;
    if zc > NOSE_BAY.0 && zc < NOSE_BAY.1 {
        return h0 == 0;
    }
    if zc > MAIN_BAY.0 && zc < MAIN_BAY.1 {
        return (1..I_L).contains(&h0);
    }
    false
}

/// Build the fuselage skin into `m`. Returns nothing; colours come from `paint`.
pub fn build_fuselage(m: &mut MeshBuilder) {
    let rings = ring_list();
    let refs_f = lip_refs(Mode::Fore);
    let refs_c = lip_refs(Mode::Cowl);
    let mut pts: Vec<Vec<Vec3>> = Vec::with_capacity(rings.len());
    for ring in &rings {
        let mut out = Vec::with_capacity(RING);
        match *ring {
            Ring::Plain(mode, z) => {
                let h = half_section(z, mode);
                for j in 0..RING {
                    let (hi, side) = ring_index(j);
                    out.push(Vec3::new(h[hi].x * side, h[hi].y, z));
                }
            }
            Ring::Lip { mode, dz_in, dz_edge, dz_out, .. } => {
                let refs = if mode == Mode::Fore { &refs_f } else { &refs_c };
                for j in 0..RING {
                    let (hi, side) = ring_index(j);
                    let dz = if intake_inner(hi) {
                        dz_in
                    } else if intake_pt(hi) {
                        dz_edge
                    } else {
                        dz_out
                    };
                    let z = refs[hi] + dz;
                    let h = half_section(z, mode);
                    out.push(Vec3::new(h[hi].x * side, h[hi].y, z));
                }
            }
        }
        pts.push(out);
    }
    if std::env::var("SKIES_MODEL_STATS").is_ok() {
        for i in 1..pts.len() {
            for j in 0..RING {
                if pts[i][j].z <= pts[i - 1][j].z + 1e-4 && !matches!(rings[i - 1], Ring::Lip { tag: LipTag::Deep, .. }) {
                    println!("fuselage ring {i} point {j}: z {} after {}", pts[i][j].z, pts[i - 1][j].z);
                }
            }
        }
    }
    let tags: Vec<Option<LipTag>> = rings.iter().map(|r| if let Ring::Lip { tag, .. } = r { Some(*tag) } else { None }).collect();
    let zs: Vec<f32> = rings.iter().map(|r| if let Ring::Plain(_, z) = r { *z } else { -3.6 }).collect();
    let sm = Smooth { along: true, around: true, crease_cos: 0.8 };
    loft::loft(m, &pts, true, sm, &mut |i, j, c, n| {
        let (h0, _) = ring_index(j);
        let (h1, _) = ring_index((j + 1) % RING);
        let hmin = h0.min(h1);
        let pair_in = intake_pt(h0) && intake_pt(h1);
        // inside the intake: the duct walls behind the lip and the mouth
        if pair_in {
            match (tags[i], tags.get(i + 1).copied().flatten()) {
                (Some(LipTag::Wall), Some(LipTag::Deep)) => return paint::INTAKE_DEEP,
                (Some(LipTag::Deep), Some(LipTag::Mouth)) => return paint::INTAKE,
                (Some(LipTag::Mouth), Some(LipTag::Edge)) => return paint::lip(c, n),
                _ => {}
            }
        }
        if tags[i].is_none() && tags.get(i + 1).copied().flatten().is_none() && bay_hole(zs[i], zs[i + 1], hmin) {
            return [0, 0, 0, 0];
        }
        // the cockpit tub under the glass
        if hmin >= I_T && c.z > CANOPY_FRONT && c.z < CANOPY_AFT {
            return crate::render::mesh::rgb(paint::COCKPIT);
        }
        paint::skin(c, n)
    });
}

/// Canopy glass: a bubble from the sill line up to `GLASS_TOP`, one piece, no bow frame.
/// Returns the glass rings (left sill -> right sill) for the frame and interior builders.
pub fn canopy_rings() -> Vec<Vec<Vec3>> {
    let n = 26;
    let segs = 28;
    (0..=n)
        .map(|i| {
            let s = i as f32 / n as f32;
            // denser at both ends
            let s = 0.5 - 0.5 * (std::f32::consts::PI * s).cos();
            let z = CANOPY_FRONT + (CANOPY_AFT - CANOPY_FRONT) * s;
            let k = keys(z, Mode::Fore);
            let (w, ys) = (k.t.x, k.t.y);
            let yt = GLASS_TOP.at(z).max(ys + 0.002);
            let h = yt - ys;
            (0..=segs)
                .map(|q| {
                    // superellipse from the left sill (th = -pi/2) over the top to the right sill
                    let th = -std::f32::consts::FRAC_PI_2 + std::f32::consts::PI * q as f32 / segs as f32;
                    let (sn, cs) = th.sin_cos();
                    let e = 2.0 / 2.5;
                    let x = w * sn.signum() * sn.abs().powf(e);
                    let y = ys + h * cs.abs().powf(e);
                    Vec3::new(x, y, z)
                })
                .collect()
        })
        .collect()
}

pub fn build_glass(m: &mut MeshBuilder, rings: &[Vec<Vec3>]) {
    loft::loft(m, rings, false, Smooth { along: true, around: true, crease_cos: -1.0 }, &mut |_, _, c, n| paint::glass(c, n));
}

/// Canopy frame: a thin band along the sill on both sides and across the aft end, standing
/// just proud of the glass
pub fn build_canopy_frame(m: &mut MeshBuilder, rings: &[Vec<Vec3>]) {
    let col = paint::FRAME;
    let nseg = rings[0].len();
    // side bands: along each sill, from the glass edge up ~4.5 cm along the glass
    for side in [0usize, 1] {
        let mut band: Vec<Vec<Vec3>> = Vec::new();
        for r in rings {
            let (e, inner) = if side == 0 { (r[0], r[1]) } else { (r[nseg - 1], r[nseg - 2]) };
            let up = (inner - e).normalize_or_zero();
            let out = Vec3::new(e.x.signum() * 0.9, 0.45, 0.0).normalize_or_zero();
            let a = e + out * 0.004 - up * 0.004;
            let b = e + up * 0.045 + out * 0.006;
            band.push(if side == 0 { vec![a, b] } else { vec![b, a] });
        }
        loft::loft(m, &band, false, Smooth { along: true, around: false, crease_cos: 0.5 }, &mut |_, _, _, _| col);
    }
    // aft bow: across the last rings
    let last = &rings[rings.len() - 1];
    let prev = &rings[rings.len() - 3];
    let band: Vec<Vec<Vec3>> = vec![
        prev.iter().zip(last.iter()).map(|(p, l)| *p + (*l - *p) * 0.35 + Vec3::Y * 0.006).collect(),
        last.iter().map(|l| *l + Vec3::new(0.0, 0.008, 0.01)).collect(),
    ];
    loft::loft(m, &band, false, Smooth { along: false, around: true, crease_cos: 0.5 }, &mut |_, _, _, _| col);
}

// ---------------------------------------------------------------------- tail booms

/// Right tail boom (aft extension carrying the fin and the stabilator) from inside the aft
/// fuselage to its pointed tail
pub fn build_boom(m: &mut MeshBuilder) {
    let base: [Vec2; 9] = [
        Vec2::new(0.76, -0.79),
        Vec2::new(0.905, -0.805),
        Vec2::new(1.005, -0.40),
        Vec2::new(1.135, 0.0),
        Vec2::new(1.26, 0.37),
        Vec2::new(1.385, 0.745),
        Vec2::new(0.985, 0.755),
        Vec2::new(0.86, 0.35),
        Vec2::new(0.79, -0.25),
    ];
    let zs = [4.3, 4.6, 4.9, 5.2, 5.45, 5.65, 5.82, 5.95, 6.05, 6.12];
    let rings: Vec<Vec<Vec3>> = zs
        .iter()
        .map(|&z| {
            // taper to a vertical knife edge at the tail
            let t = smoothstep(5.25, 6.12, z);
            let cx = 1.08;
            base.iter()
                .map(|p| {
                    let x = cx + (p.x - cx) * (1.0 - 0.93 * t);
                    let y = p.y * (1.0 - 0.6 * t * t) + 0.02 * t;
                    Vec3::new(x, y, z)
                })
                .collect()
        })
        .collect();
    loft::loft(m, &rings, true, Smooth { along: true, around: true, crease_cos: 0.8 }, &mut |_, _, c, n| paint::skin(c, n));
    let last = rings.last().unwrap();
    loft::cap(m, last, Vec3::Z, paint::skin(last[0], Vec3::Z));
}

/// Debug: write half sections (`z mode x0 y0 x1 y1 ...`) for plotting (`SKIES_DUMP_SECTIONS`)
pub fn dump_sections(path: &str) {
    let mut s = String::new();
    let mut z = -9.0;
    while z <= BODY_END + 1e-3 {
        for mode in [Mode::Fore, Mode::Cowl] {
            let h = half_section(z, mode);
            s += &format!("{z:.2} {}", if mode == Mode::Fore { "F" } else { "C" });
            for p in h {
                s += &format!(" {:.4} {:.4}", p.x, p.y);
            }
            s.push('\n');
        }
        z += 0.1;
    }
    let _ = std::fs::write(path, s);
}
