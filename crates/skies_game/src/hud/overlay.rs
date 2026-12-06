//! Full-screen overlays drawn over the HUD: the pilot's vision under G (grey-out tunnel
//! closing to a black-out, red-out), "G-LOC", the crash screen, the controls help panel and
//! its one-line hint. Gradients are per-vertex coloured meshes (smooth, no textures).
use super::paint::{Align, Ink, Painter, with_alpha};
use super::{GREEN, Hud, smoothstep};
use macroquad::prelude::*;
use skies_core::aircraft::{CrashInfo, CrashKind};

/// Radial gradient over the whole screen: `stops` are (radius px, colour), radii ascending
/// starting at 0; the last colour continues to the screen corners.
fn radial(p: &mut Painter, centre: Vec2, sw: f32, sh: f32, stops: &[(f32, Color)]) {
    const SEG: usize = 48;
    let far = (sw * sw + sh * sh).sqrt();
    let mut rings: Vec<(f32, Color)> = stops.iter().copied().filter(|s| s.0 < far).collect();
    if let Some(&(_, c)) = stops.last() {
        rings.push((far, c));
    }
    if rings.len() < 2 {
        return;
    }
    let mut verts: Vec<(Vec2, Color)> = Vec::with_capacity(1 + SEG * rings.len());
    let mut idx: Vec<u16> = Vec::with_capacity(SEG * 6 * rings.len());
    verts.push((centre, rings[0].1));
    for &(r, c) in &rings[1..] {
        for i in 0..SEG {
            let a = i as f32 / SEG as f32 * std::f32::consts::TAU;
            verts.push((centre + Vec2::from_angle(a) * r, c));
        }
    }
    let ring = |k: usize, i: usize| (1 + k * SEG + i % SEG) as u16;
    for i in 0..SEG {
        idx.extend_from_slice(&[0, ring(0, i), ring(0, i + 1)]);
    }
    for k in 0..rings.len() - 2 {
        for i in 0..SEG {
            let (a, b, c, d) = (ring(k, i), ring(k, i + 1), ring(k + 1, i), ring(k + 1, i + 1));
            idx.extend_from_slice(&[a, c, b, b, c, d]);
        }
    }
    p.fill_mesh(&verts, &idx);
}

/// Smooth radial ramp from `inner` (alpha a0) to `outer` (alpha a1) in `n` rings
fn ramp(c: Color, inner: f32, outer: f32, a0: f32, a1: f32, n: usize) -> Vec<(f32, Color)> {
    let mut stops = vec![(0.0, with_alpha(c, a0))];
    for i in 0..=n {
        let f = i as f32 / n as f32;
        let r = inner.max(0.0) + (outer - inner.max(0.0)) * f;
        let s = f * f * (3.0 - 2.0 * f);
        if r > 0.5 {
            stops.push((r, with_alpha(c, a0 + (a1 - a0) * s)));
        }
    }
    stops
}

/// Grey-out (desaturating wash + tunnel closing in), black-out, red-out, "G-LOC"
pub(super) fn vision(h: &Hud, p: &mut Painter) {
    let pilot = &h.a.pilot;
    let (sw, sh) = (h.s.screen_w, h.s.screen_h);
    let full = Rect::new(0.0, 0.0, sw, sh);
    let c = vec2(sw * 0.5, sh * 0.5);
    let rmax = 0.5 * (sw * sw + sh * sh).sqrt();
    let g = pilot.grey.clamp(0.0, 1.0);
    if g > 0.005 {
        // colour drains first (a grey veil), then the edges close in
        p.fill_rect(full, Color::new(0.34, 0.35, 0.37, 0.5 * smoothstep(0.02, 0.8, g)));
        let vis = 1.0 - g;
        let inner = rmax * (1.3 * vis - 0.14);
        let outer = inner.max(0.0) + rmax * (0.22 + 0.5 * vis);
        let centre_a = 0.92 * smoothstep(0.78, 1.0, g);
        let edge_a = smoothstep(0.0, 0.45, g);
        radial(p, c, sw, sh, &ramp(Color::new(0.01, 0.01, 0.012, 1.0), inner, outer, centre_a, edge_a, 7));
        if g > 0.985 {
            p.fill_rect(full, Color::new(0.0, 0.0, 0.0, smoothstep(0.985, 1.0, g)));
        }
    }
    let r = pilot.red.clamp(0.0, 1.0);
    if r > 0.005 {
        // darken first so greens don't turn olive, then tint red
        p.fill_rect(full, Color::new(0.05, 0.0, 0.0, 0.3 * smoothstep(0.0, 0.9, r)));
        p.fill_rect(full, Color::new(0.6, 0.0, 0.03, 0.5 * smoothstep(0.0, 0.9, r)));
        let inner = rmax * (0.85 - 0.75 * r);
        radial(p, c, sw, sh, &ramp(Color::new(0.3, 0.0, 0.01, 1.0), inner, inner + rmax * 0.7, 0.15 * r, 0.9 * r.sqrt(), 6));
    }
    if pilot.gloc > 0.0 {
        p.flush();
        let k = h.s.screen_w.min(h.s.screen_h) / 720.0;
        let pulse = 0.55 + 0.25 * (h.s.time * 2.2).sin();
        let ink = Ink { core: Color::new(0.62, 0.62, 0.64, pulse), glow: Color::new(0.5, 0.5, 0.55, 0.12 * pulse), width: 2.0 * k, glow_w: 5.0 * k, halo: 0.0, halo_w: 0.0 };
        p.text("G-LOC", c, 34.0 * k, Align::Center, 0.0, ink);
    }
}

thread_local! {
    /// Time the current crash was first drawn (cleared when flying again)
    static CRASH_T0: std::cell::RefCell<Option<f32>> = const { std::cell::RefCell::new(None) };
}

/// Forget the crash time (called every frame the aircraft is not crashed)
pub(super) fn crash_reset() {
    CRASH_T0.with(|t| *t.borrow_mut() = None);
}

/// Darkened screen with the crash kind, impact speed and how to restart
pub(super) fn crash(h: &Hud, p: &mut Painter, info: &CrashInfo) {
    let (sw, sh) = (h.s.screen_w, h.s.screen_h);
    let k = sw.min(sh) / 720.0;
    let c = vec2(sw * 0.5, sh * 0.5);
    let rmax = 0.5 * (sw * sw + sh * sh).sqrt();
    // fade in over the first moments after the impact
    let since = h.s.time - CRASH_T0.with(|t| *t.borrow_mut().get_or_insert(h.s.time));
    let f = smoothstep(0.0, 0.7, since);
    p.fill_rect(Rect::new(0.0, 0.0, sw, sh), Color::new(0.02, 0.01, 0.01, 0.5 * f));
    radial(p, c, sw, sh, &ramp(Color::new(0.0, 0.0, 0.0, 1.0), rmax * 0.25, rmax, 0.0, 0.6 * f, 6));
    let panel = Rect::new(c.x - 250.0 * k, c.y - 78.0 * k, 500.0 * k, 156.0 * k);
    p.fill_round_rect(panel, 10.0 * k, Color::new(0.06, 0.02, 0.02, 0.6 * f), 14.0 * k);
    p.flush();
    let red = Ink { core: Color::new(1.0, 0.42, 0.34, 1.0), glow: Color::new(1.0, 0.18, 0.1, 0.35), width: 3.0 * k, glow_w: 7.0 * k, halo: 0.4, halo_w: 4.0 * k }.fade(f);
    let white = Ink { core: Color::new(0.96, 0.93, 0.88, 1.0), glow: Color::new(1.0, 0.85, 0.7, 0.1), width: 1.5 * k, glow_w: 3.5 * k, halo: 0.35, halo_w: 2.5 * k }.fade(f);
    p.text("CRASHED", c + vec2(0.0, -38.0 * k), 40.0 * k, Align::Center, 0.0, red);
    let kind = match info.kind {
        CrashKind::GroundImpact => "GROUND IMPACT",
        CrashKind::HardLanding => "GEAR COLLAPSED - HARD LANDING",
        CrashKind::Water => "WATER IMPACT",
    };
    p.text(kind, c + vec2(0.0, 14.0 * k), 15.0 * k, Align::Center, 0.0, white);
    let speed = info.vel.length() * 3.6;
    let sink = (-info.vel.y).max(0.0);
    let detail = format!("{speed:.0} KM/H   SINK {sink:.0} M/S");
    p.text(&detail, c + vec2(0.0, 36.0 * k), 12.0 * k, Align::Center, 0.0, white.fade(0.75));
    let blink = (0.55 + 0.45 * (h.s.time * 3.0).sin().abs()) * f;
    p.text("PRESS R TO RESET", c + vec2(0.0, 62.0 * k), 12.0 * k, Align::Center, 0.0, Ink { core: with_alpha(GREEN, blink), glow: with_alpha(GREEN, 0.15 * blink), ..white });
}

const HELP: &[(&str, &str)] = &[
    ("MOUSE", "AIM (INSTRUCTOR)"),
    ("W / S", "THROTTLE"),
    ("SHIFT", "AFTERBURNER (FULL THROTTLE)"),
    ("A / D", "RUDDER"),
    ("ARROWS / PAD", "STICK (MANUAL)"),
    ("G", "GEAR"),
    ("F", "FLAPS"),
    ("B", "AIRBRAKE + WHEEL BRAKES"),
    ("C", "CAMERA"),
    ("RIGHT MOUSE", "HOLD: FREE LOOK"),
    ("R", "RESET"),
    ("V", "INSTRUCTOR / MANUAL"),
    ("L", "LIMITER ON / OFF"),
    ("H", "HELP"),
    ("ESC", "QUIT"),
];

fn panel_inks(k: f32) -> (Ink, Ink) {
    let white = Ink { core: Color::new(0.93, 0.94, 0.92, 1.0), glow: Color::new(0.9, 0.95, 1.0, 0.06), width: 1.2 * k, glow_w: 2.5 * k, halo: 0.0, halo_w: 0.0 };
    let key = Ink { core: Color::new(0.62, 1.0, 0.68, 1.0), glow: with_alpha(GREEN, 0.12), ..white };
    (white, key)
}

/// Semi-transparent controls panel
pub(super) fn help(h: &Hud, p: &mut Painter) {
    let (sw, sh) = (h.s.screen_w, h.s.screen_h);
    let k = sw.min(sh) / 720.0;
    let row = 22.0 * k;
    let size = 11.5 * k;
    let (w, top_pad) = (560.0 * k, 58.0 * k);
    let ht = top_pad + row * HELP.len() as f32 + 30.0 * k;
    let r = Rect::new(sw * 0.5 - w * 0.5, sh * 0.5 - ht * 0.5, w, ht);
    p.fill_round_rect(r, 10.0 * k, Color::new(0.02, 0.04, 0.05, 0.86), 12.0 * k);
    let (white, key) = panel_inks(k);
    let edge = [vec2(r.x, r.y), vec2(r.x + r.w, r.y), vec2(r.x + r.w, r.y + r.h), vec2(r.x, r.y + r.h)];
    p.flush();
    p.polyline(&edge, true, key.fade(0.35).width(1.0 * k));
    p.text("CONTROLS", vec2(r.x + 28.0 * k, r.y + 28.0 * k), 15.0 * k, Align::Left, 0.0, key.width(1.6 * k));
    p.line(vec2(r.x + 28.0 * k, r.y + 44.0 * k), vec2(r.x + r.w - 28.0 * k, r.y + 44.0 * k), key.fade(0.3).width(1.0 * k));
    let col = r.x + 196.0 * k;
    for (i, (keyname, action)) in HELP.iter().enumerate() {
        let y = r.y + top_pad + row * (i as f32 + 0.5);
        p.text(keyname, vec2(col - 16.0 * k, y), size, Align::Right, 0.0, key);
        p.text(action, vec2(col + 8.0 * k, y), size, Align::Left, 0.0, white);
    }
    p.text("H: CLOSE", vec2(r.x + r.w - 28.0 * k, r.y + r.h - 16.0 * k), 9.5 * k, Align::Right, 0.0, white.fade(0.5));
}

/// "H: HELP" in the bottom-left corner while the panel is hidden
pub(super) fn hint(h: &Hud, p: &mut Painter) {
    let k = h.s.screen_w.min(h.s.screen_h) / 720.0;
    let (white, _) = panel_inks(k);
    p.text("H: HELP", vec2(14.0 * k, h.s.screen_h - 16.0 * k), 10.0 * k, Align::Left, 0.0, Ink { halo: 0.35, halo_w: 2.2 * k, ..white.fade(0.6) });
}
