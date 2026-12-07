//! F-35A lifting surfaces (wing with leading-edge flaps and flaperons, all-moving stabilators,
//! canted twin fins with rudders) and the engine nozzle. Right-hand parts only; the left side
//! is mirrored. Planform numbers match `skies_core::params::AircraftParams::default()`.
use super::loft::{self, Foil, Smooth};
use super::paint;
use crate::render::mesh::{rgb, rgba, MeshBuilder};
use macroquad::math::Vec3;

// ---------------------------------------------------------------------- wing

/// Exposed wing root (x), its leading edge (z) and chord; tip likewise
pub const WING_ROOT_X: f32 = 1.25;
pub const WING_ROOT_LE: f32 = -1.8;
pub const WING_ROOT_CHORD: f32 = 5.5;
pub const WING_TIP_X: f32 = 5.35;
pub const WING_TIP_LE: f32 = 0.97;
pub const WING_TIP_CHORD: f32 = 1.6;
/// Chord-plane height at the root and anhedral
pub const WING_Y0: f32 = 0.02;
pub const ANHEDRAL: f32 = 1.0 * std::f32::consts::PI / 180.0;
/// Leading-edge flap chord fraction and flaperon hinge fraction
pub const F_LEF: f32 = 0.13;
pub const F_FLAPERON: f32 = 0.79;
/// Spanwise extent of the leading-edge flap / flaperon
pub const X_CS_IN: f32 = 1.42;
pub const X_FLAPERON_OUT: f32 = 3.45;

/// Wing section at span position x (extends inboard into the fuselage)
pub fn wing_foil(x: f32) -> Foil {
    let s = (x - WING_ROOT_X) / (WING_TIP_X - WING_ROOT_X);
    let le_z = WING_ROOT_LE + (WING_TIP_LE - WING_ROOT_LE) * s;
    let chord = WING_ROOT_CHORD + (WING_TIP_CHORD - WING_ROOT_CHORD) * s;
    let y = WING_Y0 - (x - WING_ROOT_X) * ANHEDRAL.tan();
    let tc = 0.05 - 0.012 * s.clamp(0.0, 1.0);
    Foil { le: Vec3::new(x, y, le_z), chord: Vec3::new(0.0, 0.0, chord), up: Vec3::new(ANHEDRAL.sin(), ANHEDRAL.cos(), 0.0), t: chord * tc }
}

/// Stabilator leading edge z at span x (for the wing-root trailing-edge notch)
fn stab_le_z(x: f32) -> f32 {
    STAB_ROOT_LE + (STAB_TIP_LE - STAB_ROOT_LE) * (x - STAB_ROOT_X) / (STAB_TIP_X - STAB_ROOT_X)
}

fn wing_color(f0: f32) -> impl FnMut(Vec3, Vec3) -> [u8; 4] {
    move |p: Vec3, n: Vec3| {
        // darker band near the leading edge
        let f = wing_chord_frac(p);
        let edge = if f0 < 0.01 { 1.0 - (f / 0.08).clamp(0.0, 1.0) } else { 0.0 };
        paint::surface(p, n, edge * 0.8)
    }
}

/// Chord fraction of a point on the wing
pub fn wing_chord_frac(p: Vec3) -> f32 {
    let f = wing_foil(p.x.abs());
    (p.z - f.le.z) / f.chord.z
}

/// Fixed wing (right): root block (with the trailing-edge notch clearing the stabilator),
/// centre box between the leading-edge flap and the flaperon, outer panel to the tip
pub fn build_wing_fixed(m: &mut MeshBuilder) {
    // root block: full chord, trailing edge pulled forward to clear the stabilator root
    let root: Vec<Foil> = [1.0, X_CS_IN].iter().map(|&x| wing_foil(x)).collect();
    let root_te = |k: usize| -> f32 {
        let f = root[k];
        let te = (stab_le_z(f.le.x) - 0.06).min(f.le.z + f.chord.z);
        (te - f.le.z) / f.chord.z
    };
    loft::foil_solid(m, &root, &|_| 0.0, &root_te, 14, &mut wing_color(0.0));
    let mid: Vec<Foil> = [X_CS_IN, 2.4, X_FLAPERON_OUT].iter().map(|&x| wing_foil(x)).collect();
    loft::foil_solid(m, &mid, &|_| F_LEF, &|_| F_FLAPERON, 12, &mut wing_color(F_LEF));
    let outer: Vec<Foil> = [X_FLAPERON_OUT, 4.4, WING_TIP_X].iter().map(|&x| wing_foil(x)).collect();
    loft::foil_solid(m, &outer, &|_| F_LEF, &|_| 1.0, 12, &mut wing_color(F_LEF));
}

/// Right leading-edge flap and its hinge axis (point, unit direction outboard)
pub fn build_lef(m: &mut MeshBuilder) -> (Vec3, Vec3) {
    let st: Vec<Foil> = [X_CS_IN, 3.4, WING_TIP_X].iter().map(|&x| wing_foil(x)).collect();
    loft::foil_solid(m, &st, &|_| 0.0, &|_| F_LEF, 10, &mut wing_color(0.0));
    let a = st[0].at(F_LEF, -0.6);
    let b = st[2].at(F_LEF, -0.6);
    (a, (b - a).normalize())
}

/// Right flaperon and its hinge axis
pub fn build_flaperon(m: &mut MeshBuilder) -> (Vec3, Vec3) {
    let st: Vec<Foil> = [X_CS_IN, 2.4, X_FLAPERON_OUT].iter().map(|&x| wing_foil(x)).collect();
    loft::foil_solid(m, &st, &|_| F_FLAPERON, &|_| 1.0, 9, &mut wing_color(F_FLAPERON));
    let a = st[0].at(F_FLAPERON, 0.0);
    let b = st[2].at(F_FLAPERON, 0.0);
    (a, (b - a).normalize())
}

// ---------------------------------------------------------------------- stabilator

pub const STAB_ROOT_X: f32 = 1.1;
pub const STAB_ROOT_LE: f32 = 3.4;
pub const STAB_ROOT_CHORD: f32 = 2.6;
pub const STAB_TIP_X: f32 = 3.45;
pub const STAB_TIP_LE: f32 = 5.37;
pub const STAB_TIP_CHORD: f32 = 1.0;
pub const STAB_PIVOT: Vec3 = Vec3::new(0.0, 0.0, 4.7);

fn stab_foil(x: f32) -> Foil {
    let s = (x - STAB_ROOT_X) / (STAB_TIP_X - STAB_ROOT_X);
    let chord = STAB_ROOT_CHORD + (STAB_TIP_CHORD - STAB_ROOT_CHORD) * s;
    Foil { le: Vec3::new(x, 0.0, stab_le_z(x)), chord: Vec3::new(0.0, 0.0, chord), up: Vec3::Y, t: chord * 0.042 }
}

/// Right stabilator (pivot at `STAB_PIVOT`, axis +X)
pub fn build_stab(m: &mut MeshBuilder) {
    let st: Vec<Foil> = [0.92, STAB_ROOT_X, 2.3, STAB_TIP_X].iter().map(|&x| stab_foil(x)).collect();
    loft::foil_solid(m, &st, &|_| 0.0, &|_| 1.0, 13, &mut |p, n| {
        let f = stab_foil(p.x.abs());
        let fr = (p.z - f.le.z) / f.chord.z;
        paint::surface(p, n, (1.0 - fr / 0.07).clamp(0.0, 1.0) * 0.8)
    });
}

// ---------------------------------------------------------------------- vertical tails

pub const FIN_CANT: f32 = 25.0 * std::f32::consts::PI / 180.0;
pub const FIN_ROOT: Vec3 = Vec3::new(1.35, 0.75, 2.9);
pub const FIN_ROOT_CHORD: f32 = 2.8;
pub const FIN_TIP_CHORD: f32 = 1.1;
pub const FIN_SPAN: f32 = 2.15;
pub const FIN_LE_SWEEP: f32 = 40.0 * std::f32::consts::PI / 180.0;
pub const F_RUDDER: f32 = 0.7;
const RUDDER_SPAN: (f32, f32) = (0.07, 0.93);

/// Span direction of the right fin (canted outwards)
pub fn fin_span_dir() -> Vec3 {
    Vec3::new(FIN_CANT.sin(), FIN_CANT.cos(), 0.0)
}

fn fin_foil(s: f32) -> Foil {
    let span = fin_span_dir();
    let le = FIN_ROOT + span * (s * FIN_SPAN) + Vec3::Z * (s * FIN_SPAN * FIN_LE_SWEEP.tan());
    let chord = FIN_ROOT_CHORD + (FIN_TIP_CHORD - FIN_ROOT_CHORD) * s.max(0.0);
    // "upper" side = inboard face, so that cross(chord, span) . up > 0
    let up = Vec3::new(-FIN_CANT.cos(), FIN_CANT.sin(), 0.0);
    Foil { le, chord: Vec3::new(0.0, 0.0, chord), up, t: chord * (0.046 - 0.008 * s.max(0.0)) }
}

fn fin_color() -> impl FnMut(Vec3, Vec3) -> [u8; 4] {
    |p: Vec3, n: Vec3| {
        let rel = p - FIN_ROOT;
        let s = (rel.dot(fin_span_dir()) / FIN_SPAN).clamp(0.0, 1.0);
        let f = fin_foil(s);
        let fr = (p.z - f.le.z) / f.chord.z;
        paint::surface(p, n, (1.0 - fr / 0.06).clamp(0.0, 1.0) * 0.8)
    }
}

/// Right fin (fixed part)
pub fn build_fin(m: &mut MeshBuilder) {
    let root: Vec<Foil> = [-0.08, RUDDER_SPAN.0].iter().map(|&s| fin_foil(s)).collect();
    loft::foil_solid(m, &root, &|_| 0.0, &|_| 1.0, 12, &mut fin_color());
    let mid: Vec<Foil> = [RUDDER_SPAN.0, 0.5, RUDDER_SPAN.1].iter().map(|&s| fin_foil(s)).collect();
    loft::foil_solid(m, &mid, &|_| 0.0, &|_| F_RUDDER, 12, &mut fin_color());
    let tip: Vec<Foil> = [RUDDER_SPAN.1, 1.0].iter().map(|&s| fin_foil(s)).collect();
    loft::foil_solid(m, &tip, &|_| 0.0, &|_| 1.0, 12, &mut fin_color());
}

/// Right rudder and its hinge axis (root -> tip)
pub fn build_rudder(m: &mut MeshBuilder) -> (Vec3, Vec3) {
    let st: Vec<Foil> = [RUDDER_SPAN.0, RUDDER_SPAN.1].iter().map(|&s| fin_foil(s)).collect();
    loft::foil_solid(m, &st, &|_| F_RUDDER, &|_| 1.0, 8, &mut fin_color());
    let a = st[0].at(F_RUDDER, 0.0);
    let b = st[1].at(F_RUDDER, 0.0);
    (a, (b - a).normalize())
}

// ---------------------------------------------------------------------- nozzle

/// Fixed nozzle shroud from the fuselage end to the petal hinge ring
pub fn build_nozzle_shroud(m: &mut MeshBuilder, exit: Vec3, r_exit: f32) {
    let z0 = super::f35_body::BODY_END;
    let r0 = super::f35_body::SHROUD_R;
    let zh = exit.z - 0.34;
    let rh = r_exit + 0.05;
    let t = macroquad::math::Mat4::from_translation(Vec3::new(exit.x, exit.y, 0.0));
    let prof = [(z0 - 0.05, r0), (z0 + 0.1, r0 - 0.004), (zh - 0.12, rh + 0.012), (zh, rh)];
    loft::lathe_z(m, t, &prof, 40, 0.0, Smooth { along: true, around: true, crease_cos: 0.7 }, &mut |i, j| {
        let base = [0.30, 0.305, 0.31];
        let k = if i == 2 { 1.12 } else { 1.0 } * if j % 2 == 0 { 1.0 } else { 0.96 };
        rgb([base[0] * k, base[1] * k, base[2] * k * 0.98])
    });
    // dark inner liner (seen through the exit) and the turbine face at the back
    let inner = [(exit.z + 0.02, r_exit - 0.03), (exit.z - 0.35, r_exit - 0.05), (exit.z - 0.75, r_exit - 0.12)];
    let rev: Vec<(f32, f32)> = inner.iter().rev().copied().collect();
    loft::lathe_z(m, t, &rev, 32, 0.0, Smooth { along: true, around: true, crease_cos: 0.7 }, &mut |i, _| {
        let v = [0.10, 0.075, 0.06][i.min(2)];
        rgb([v * 1.1, v, v * 0.9])
    });
    // turbine face closing the liner (the afterburner glow is drawn over it)
    let zf = exit.z - 0.75;
    let rf = r_exit - 0.12;
    let ring: Vec<Vec3> = (0..32).map(|k| {
        let a = k as f32 / 32.0 * std::f32::consts::TAU;
        Vec3::new(exit.x + a.cos() * rf, exit.y + a.sin() * rf, zf)
    }).collect();
    loft::cap(m, &ring, Vec3::Z, rgb([0.05, 0.045, 0.04]));
}

/// Nozzle petals ring (closed or opened by `open` 0..1) with the serrated low-observable edge.
/// Rebuilt per frame (cheap) so the petals can open with the afterburner.
pub fn build_petals(m: &mut MeshBuilder, exit: Vec3, r_exit: f32, open: f32) {
    let n = 15;
    let zh = exit.z - 0.34;
    let rh = r_exit + 0.05;
    let r_end = r_exit + 0.055 * open;
    let tooth = 0.11;
    let segs = n * 4;
    // ring of the petal body from the hinge to the tooth roots, then the teeth
    let ring = |z: f32, r: f32, k: usize, dz: f32| -> Vec3 {
        let a = k as f32 / segs as f32 * std::f32::consts::TAU;
        Vec3::new(exit.x + a.cos() * r, exit.y + a.sin() * r, z + dz)
    };
    let z_root = exit.z - tooth * 0.6;
    let r_at = |z: f32| rh + (r_end - rh) * ((z - zh) / (exit.z + tooth * 0.4 - zh));
    let mut rings = Vec::new();
    for &(z, inset) in &[(zh, 0.0f32), (zh + 0.12, 0.0), (z_root, 0.0)] {
        rings.push((0..segs).map(|k| ring(z, r_at(z) - inset, k, 0.0)).collect::<Vec<_>>());
    }
    // the serrations: every 4th point is a tooth tip (sawtooth trailing edge)
    let teeth: Vec<Vec3> = (0..segs)
        .map(|k| {
            let ph = (k % 4) as f32;
            let tip = 1.0 - (ph - 2.0).abs() / 2.0; // 0 at notches, 1 at tips
            let z = z_root + tooth * tip;
            ring(z, r_at(z), k, 0.0)
        })
        .collect();
    rings.push(teeth);
    let col = |i: usize, j: usize| -> [u8; 4] {
        // tan heat tint grows towards the exit; petals alternate slightly
        let t = i as f32 / 3.0;
        let base = [0.33 + 0.08 * t, 0.32 + 0.05 * t, 0.31 + 0.01 * t];
        let k = if (j / 4).is_multiple_of(2) { 1.0 } else { 0.93 };
        rgb([base[0] * k, base[1] * k, base[2] * k])
    };
    loft::loft(m, &rings, true, Smooth { along: true, around: true, crease_cos: 0.6 }, &mut |i, j, _, _| col(i, j));
    // inner face of the petals (dark, sooty), slightly inside
    let inner: Vec<Vec<Vec3>> = rings
        .iter()
        .rev()
        .map(|r| r.iter().map(|p| Vec3::new(exit.x + (p.x - exit.x) * 0.97, exit.y + (p.y - exit.y) * 0.97, p.z)).collect())
        .collect();
    loft::loft(m, &inner, true, Smooth { along: true, around: true, crease_cos: 0.6 }, &mut |_, _, _, _| rgb([0.12, 0.10, 0.09]));
}

/// Hot section seen through the nozzle: the turbine face and the deep end of the liner, in grey
/// levels (white = hottest). Drawn unlit; the tint gives the colour and the emission.
pub fn build_nozzle_glow(m: &mut MeshBuilder, exit: Vec3, r_exit: f32) {
    let t = macroquad::math::Mat4::from_translation(Vec3::new(exit.x, exit.y, 0.0));
    // liner just inside the dark one, from the turbine face towards the exit (fading)
    let prof = [(exit.z - 0.745, (r_exit - 0.12) * 0.985), (exit.z - 0.5, (r_exit - 0.075) * 0.985), (exit.z - 0.2, (r_exit - 0.045) * 0.985)];
    loft::lathe_z(m, t, &prof, 32, 0.0, Smooth { along: true, around: true, crease_cos: 0.7 }, &mut |i, _| {
        let v = [0.85, 0.35, 0.0][i.min(2)];
        rgb([v, v, v])
    });
    // turbine face: afterburner spray rings and flameholder in front of a darker hub
    let zf = exit.z - 0.74;
    let rf = r_exit - 0.125;
    let n = 32;
    let bands = [(0.0, 0.25, 0.35), (0.25, 0.5, 0.75), (0.5, 0.56, 1.0), (0.56, 0.8, 0.7), (0.8, 0.86, 1.0), (0.86, 1.0, 0.8)];
    for k in 0..n {
        let a0 = k as f32 / n as f32 * std::f32::consts::TAU;
        let a1 = (k + 1) as f32 / n as f32 * std::f32::consts::TAU;
        let p = |a: f32, r: f32| Vec3::new(exit.x + a.cos() * r, exit.y + a.sin() * r, zf);
        for &(r0, r1, v) in &bands {
            m.quad(p(a0, rf * r0), p(a1, rf * r0), p(a1, rf * r1), p(a0, rf * r1), rgb([v, v, v]));
        }
    }
}

/// Afterburner plume behind the nozzle (alpha pipeline, unlit, emissive tint): an orange
/// outer flame, a yellow-white core pinched at the shock diamonds, and the bright diamonds
/// themselves. `ab` 0..1 scales length and opacity; `time` drives the flicker.
pub fn build_flame(m: &mut MeshBuilder, exit: Vec3, r_exit: f32, ab: f32, time: f32) {
    if ab <= 0.01 {
        return;
    }
    let flick = 1.0 + 0.07 * (time * 37.0).sin() + 0.05 * (time * 23.0 + 1.3).sin() + 0.03 * (time * 61.0).sin();
    let len = r_exit * (3.5 + 6.0 * ab) * flick;
    let t = macroquad::math::Mat4::from_translation(Vec3::new(exit.x, exit.y, 0.0));
    let z0 = exit.z - 0.25;
    let n = 14;
    let a_scale = ab.min(1.0);
    // outer plume
    let outer: Vec<(f32, f32)> = (0..=n)
        .map(|i| {
            let s = i as f32 / n as f32;
            let r = r_exit * (0.93 + 0.12 * (s * 3.0).min(1.0) - 0.9 * s.powf(1.6));
            (z0 + s * (len + 0.25), r.max(0.02))
        })
        .collect();
    loft::lathe_z(m, t, &outer, 24, 0.0, Smooth { along: true, around: true, crease_cos: -1.0 }, &mut |i, _| {
        let s = i as f32 / n as f32;
        let a = a_scale * 0.5 * (1.0 - s).powf(1.2) * (s * 8.0).clamp(0.5, 1.0);
        let c = [1.0, 0.55 - 0.15 * s, 0.22 - 0.1 * s];
        rgba(c, a)
    });
    // core with diamond pinches
    let spacing = r_exit * 2.1;
    let core_len = len * 0.72;
    let nc = 28;
    let core: Vec<(f32, f32)> = (0..=nc)
        .map(|i| {
            let s = i as f32 / nc as f32;
            let d = s * core_len;
            let pinch = 0.72 + 0.28 * (std::f32::consts::PI * d / spacing).cos().abs();
            (z0 + 0.1 + d, (r_exit * 0.68 * (1.0 - s.powf(1.4)) * pinch).max(0.01))
        })
        .collect();
    loft::lathe_z(m, t, &core, 20, 0.0, Smooth { along: true, around: true, crease_cos: -1.0 }, &mut |i, _| {
        let s = i as f32 / nc as f32;
        rgba([1.0, 0.86 - 0.2 * s, 0.55 - 0.25 * s], a_scale * 0.55 * (1.0 - s))
    });
    // shock diamonds: small bright double cones on the axis
    for k in 0..4 {
        let zc = z0 + 0.1 + spacing * (k as f32 + 0.5);
        if zc > z0 + core_len {
            break;
        }
        let rd = r_exit * (0.26 - 0.04 * k as f32);
        let hl = spacing * 0.32;
        let prof = [(zc - hl, 0.01), (zc - hl * 0.5, rd * 0.62), (zc, rd), (zc + hl * 0.5, rd * 0.62), (zc + hl, 0.01)];
        let fade = a_scale * (0.42 - 0.08 * k as f32) * (0.9 + 0.1 * (time * 47.0 + k as f32).sin());
        loft::lathe_z(m, t, &prof, 16, 0.0, Smooth { along: true, around: true, crease_cos: -1.0 }, &mut |i, _| {
            let edge = if i == 0 || i == 3 { 0.35 } else { 1.0 };
            rgba([1.0, 0.88, 0.62], fade * edge)
        });
    }
}
