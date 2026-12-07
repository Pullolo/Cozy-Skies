//! Colours of the F-35A: the dark-grey radar-absorbent finish with subtle tonal patches
//! (coating repairs and tape lines), the gold-tinted canopy, bays, tyres and hot metal.
//! All colours are vertex colours (no textures).
use crate::render::mesh::{mix, rgb, rgba, shade};
use macroquad::math::Vec3;

/// The basic skin colour (low-gloss dark/haze grey)
pub const SKIN: [f32; 3] = [0.36, 0.38, 0.40];
/// Darker edge treatment (leading edges, canopy surround)
pub const EDGE: [f32; 3] = [0.29, 0.305, 0.32];

pub const INTAKE: [u8; 4] = [14, 15, 17, 255];
pub const INTAKE_DEEP: [u8; 4] = [7, 7, 8, 255];
pub const FRAME: [u8; 4] = [52, 55, 58, 255];
/// Gear legs, wheel hubs, bay interiors and door insides: gloss white / light grey
pub const GEAR_WHITE: [f32; 3] = [0.80, 0.81, 0.80];
pub const BAY: [f32; 3] = [0.70, 0.71, 0.70];
pub const TYRE: [f32; 3] = [0.07, 0.07, 0.075];
pub const CHROME: [f32; 3] = [0.78, 0.80, 0.82];
/// Cockpit interior
pub const COCKPIT: [f32; 3] = [0.13, 0.135, 0.14];

fn hash(a: i32, b: i32, c: i32) -> f32 {
    let mut h = (a as u32).wrapping_mul(374761393) ^ (b as u32).wrapping_mul(668265263) ^ (c as u32).wrapping_mul(2147483647);
    h = (h ^ (h >> 13)).wrapping_mul(1274126177);
    h ^= h >> 16;
    (h & 0xffff) as f32 / 65535.0
}

/// Subtle per-panel tone: the skin is broken into panels (~0.7 m along, bands around), each a
/// shade lighter or darker, the way coating patches show on the real jet
pub fn tone(p: Vec3) -> f32 {
    let zi = ((p.z + 20.0) / 0.72).floor() as i32;
    let xi = (p.x.abs() / 0.55).floor() as i32;
    let yi = ((p.y + 2.0) / 0.5).floor() as i32;
    let h = hash(zi, xi, yi);
    // most panels nearly identical, a few faintly patched
    if h > 0.93 {
        1.035
    } else if h < 0.06 {
        0.965
    } else {
        0.995 + 0.012 * (h - 0.5)
    }
}

/// Fuselage / boom skin at `p` with face normal `n`
pub fn skin(p: Vec3, n: Vec3) -> [u8; 4] {
    // undersides lighter so bays, doors and shapes read in the shade below the jet
    let mut c = shade(SKIN, tone(p) * under(n));
    if p.z < -7.25 {
        c = shade(c, 0.95);
    }
    rgb(c)
}

/// Brightening of downward-facing skin (1 on top .. 1.5 straight down)
fn under(n: Vec3) -> f32 {
    let t = ((-n.y - 0.2) / 0.7).clamp(0.0, 1.0);
    1.0 + 0.5 * t * t * (3.0 - 2.0 * t)
}

/// Intake cowl lip: a lighter polished edge that catches the light
pub fn lip(_p: Vec3, _n: Vec3) -> [u8; 4] {
    rgb(shade(SKIN, 1.22))
}

/// Wings and tails: `edge` 0..1 = nearness to the leading edge (darker edge band)
pub fn surface(p: Vec3, n: Vec3, edge: f32) -> [u8; 4] {
    let c = shade(SKIN, tone(p) * under(n));
    rgb(mix(c, EDGE, edge.clamp(0.0, 1.0)))
}

/// Canopy glass (alpha pipeline): gold/bronze tinted, fairly opaque from outside
pub fn glass(_p: Vec3, n: Vec3) -> [u8; 4] {
    let c = mix([0.36, 0.30, 0.17], [0.46, 0.40, 0.24], n.y.clamp(0.0, 1.0));
    rgba(c, 0.62)
}

/// The skin colour scaled by `f` (panel seams, shading)
pub fn shade_skin(f: f32) -> [f32; 3] {
    shade(SKIN, f)
}

