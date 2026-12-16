//! Full-screen overlays drawn over the HUD: the pilot's vision under G (grey-out tunnel
//! closing to a black-out, red-out), "G-LOC", the crash screen, the controls help panel and
//! its one-line hint. Gradients are per-vertex coloured meshes (smooth, no textures).
use super::paint::{Align, Ink, Painter, with_alpha};
use super::{GREEN, Hud, WARM_WHITE, smoothstep};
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
        CrashKind::Collision => "COLLISION",
    };
    p.text(kind, c + vec2(0.0, 14.0 * k), 15.0 * k, Align::Center, 0.0, white);
    let speed = info.vel.length() * 3.6;
    let sink = (-info.vel.y).max(0.0);
    let detail = format!("{speed:.0} KM/H   SINK {sink:.0} M/S");
    p.text(&detail, c + vec2(0.0, 36.0 * k), 12.0 * k, Align::Center, 0.0, white.fade(0.75));
    let blink = (0.55 + 0.45 * (h.s.time * 3.0).sin().abs()) * f;
    p.text("PRESS R TO RESET", c + vec2(0.0, 62.0 * k), 12.0 * k, Align::Center, 0.0, Ink { core: with_alpha(GREEN, blink), glow: with_alpha(GREEN, 0.15 * blink), ..white });
}

/// Controls: (key, action, optional second line)
const KEYS: &[(&str, &str, &str)] = &[
    ("MOUSE", "AIM (INSTRUCTOR)", "CLICK CAPTURES, ESC RELEASES"),
    ("W / S", "THROTTLE", ""),
    ("W AT 100%", "AFTERBURNER", "KEEP HOLDING W"),
    ("A / D", "ROLL", ""),
    ("Q / E", "RUDDER", ""),
    ("ARROWS", "STICK: PITCH AND ROLL", "INSTRUCTOR: TAKE OVER THAT AXIS"),
    ("G", "GEAR", ""),
    ("F", "FLAPS", ""),
    ("B", "AIRBRAKE + WHEEL BRAKES", ""),
    ("C", "CAMERA", ""),
    ("R", "RESET", ""),
    ("V", "INSTRUCTOR / MANUAL", ""),
    ("L", "LIMITER ON / OFF", "G, ALPHA AND ROLL RATE"),
    ("T", "TRIM TO STICK (MANUAL)", ""),
    ("P", "PAUSE", ""),
    ("RMB / CTRL HOLD", "FREE LOOK", ""),
];

/// The space interceptor's keys
const SHIP_KEYS: &[(&str, &str, &str)] = &[
    ("MOUSE", "POINT THE NOSE", "IT GOES WHERE IT POINTS"),
    ("W / S", "THROTTLE", "HOLD W AT 100%: BOOST"),
    ("SPACE / SHIFT", "THRUST UP / DOWN", "LIFT OFF, HOVER, LAND"),
    ("Q / E", "STRAFE LEFT / RIGHT", ""),
    ("A / D", "ROLL", ""),
    ("F", "FLIGHT ASSIST ON / OFF", "OFF: COAST FREELY (ORBITS)"),
    ("B", "RETRO THRUST + BRAKES", ""),
    ("G", "LANDING LEGS", ""),
    ("M", "STAR MAP: PICK A TARGET", ""),
    ("J HOLD", "HYPERJUMP", "ABOVE 70 KM, NOSE ON THE MARKER"),
    ("TAB", "SWITCH TO THE JET", ""),
    ("C", "CAMERA", ""),
    ("R", "RESET", ""),
    ("L", "G LIMITER ON / OFF", ""),
    ("P", "PAUSE", ""),
    ("RMB / CTRL HOLD", "FREE LOOK", ""),
];

const PAD: &[(&str, &str, &str)] = &[
    ("LEFT STICK", "AIM (INSTRUCTOR)", "STICK (MANUAL)"),
    ("RIGHT STICK X", "RUDDER", ""),
    ("RT / LT", "THROTTLE UP / DOWN", "RT AT 100%: AFTERBURNER"),
    ("RB", "AFTERBURNER", ""),
    ("LB + R STICK", "LOOK AROUND", ""),
    ("A", "GEAR", ""),
    ("X", "FLAPS", ""),
    ("B", "BRAKES", ""),
    ("Y", "CAMERA", ""),
    ("BACK", "INSTRUCTOR / MANUAL", ""),
    ("START", "RESET", ""),
    ("D-PAD UP", "LIMITER", ""),
    ("D-PAD DOWN", "HELP", ""),
];

fn panel_inks(k: f32) -> (Ink, Ink) {
    let white = Ink { core: Color::new(0.93, 0.94, 0.92, 1.0), glow: Color::new(0.9, 0.95, 1.0, 0.06), width: 1.2 * k, glow_w: 2.5 * k, halo: 0.0, halo_w: 0.0 };
    let key = Ink { core: Color::new(0.62, 1.0, 0.68, 1.0), glow: with_alpha(GREEN, 0.12), ..white };
    (white, key)
}

/// One column of the help panel; returns its height (px)
#[allow(clippy::too_many_arguments)]
fn help_column(p: &mut Painter, title: &str, rows: &[(&str, &str, &str)], x: f32, y: f32, key_w: f32, k: f32, white: Ink, key: Ink) -> f32 {
    let size = 10.5 * k;
    let row = 20.0 * k;
    let sub_row = 13.0 * k;
    p.text(title, vec2(x, y), 12.0 * k, Align::Left, 0.0, key.width(1.4 * k));
    let mut cy = y + 26.0 * k;
    let col = x + key_w;
    for &(name, action, second) in rows {
        p.text(name, vec2(col - 12.0 * k, cy), size, Align::Right, 0.0, key);
        p.text(action, vec2(col + 4.0 * k, cy), size, Align::Left, 0.0, white);
        if !second.is_empty() {
            cy += sub_row;
            p.text(second, vec2(col + 4.0 * k, cy), 8.5 * k, Align::Left, 0.0, white.fade(0.6));
        }
        cy += row;
    }
    cy - y
}

/// Semi-transparent controls panel: keyboard and mouse on the left, gamepad on the right
pub(super) fn help(h: &Hud, p: &mut Painter) {
    let (sw, sh) = (h.s.screen_w, h.s.screen_h);
    // fit narrow windows
    let k = (sw.min(sh) / 720.0).min(sw * 0.96 / 900.0).min(sh * 0.96 / 498.0);
    let (white, key) = panel_inks(k);
    let (w, ht) = (900.0 * k, 498.0 * k);
    let r = Rect::new(sw * 0.5 - w * 0.5, sh * 0.5 - ht * 0.5, w, ht);
    p.fill_round_rect(r, 10.0 * k, Color::new(0.02, 0.04, 0.05, 0.86), 12.0 * k);
    p.flush();
    let edge = [vec2(r.x, r.y), vec2(r.x + r.w, r.y), vec2(r.x + r.w, r.y + r.h), vec2(r.x, r.y + r.h)];
    p.polyline(&edge, true, key.fade(0.35).width(1.0 * k));
    let pad = 28.0 * k;
    p.text("CONTROLS", vec2(r.x + pad, r.y + 26.0 * k), 15.0 * k, Align::Left, 0.0, key.width(1.6 * k));
    p.line(vec2(r.x + pad, r.y + 42.0 * k), vec2(r.x + r.w - pad, r.y + 42.0 * k), key.fade(0.3).width(1.0 * k));
    let top = r.y + 64.0 * k;
    help_column(p, "KEYBOARD + MOUSE", if h.ship() { SHIP_KEYS } else { KEYS }, r.x + pad, top, 128.0 * k, k, white, key);
    let x2 = r.x + r.w * 0.5 + 6.0 * k;
    p.line(vec2(x2 - 18.0 * k, top - 6.0 * k), vec2(x2 - 18.0 * k, r.y + r.h - 40.0 * k), key.fade(0.2).width(1.0 * k));
    help_column(p, "GAMEPAD", PAD, x2, top, 150.0 * k, k, white, key);
    let foot = r.y + r.h - 18.0 * k;
    p.text("CLOSE THE WINDOW TO QUIT", vec2(r.x + pad, foot), 9.0 * k, Align::Left, 0.0, white.fade(0.5));
    p.text("H: CLOSE", vec2(r.x + r.w - pad, foot), 9.0 * k, Align::Right, 0.0, white.fade(0.5));
}

/// Calm "PAUSED" box in the centre
pub(super) fn paused(h: &Hud, p: &mut Painter) {
    let (sw, sh) = (h.s.screen_w, h.s.screen_h);
    let k = sw.min(sh) / 720.0;
    let c = vec2(sw * 0.5, sh * 0.5);
    let r = Rect::new(c.x - 110.0 * k, c.y - 38.0 * k, 220.0 * k, 76.0 * k);
    p.fill_round_rect(r, 8.0 * k, Color::new(0.02, 0.04, 0.05, 0.9), 10.0 * k);
    p.flush();
    let (white, key) = panel_inks(k);
    let edge = [vec2(r.x, r.y), vec2(r.x + r.w, r.y), vec2(r.x + r.w, r.y + r.h), vec2(r.x, r.y + r.h)];
    p.polyline(&edge, true, key.fade(0.35).width(1.0 * k));
    p.text("PAUSED", c + vec2(0.0, -8.0 * k), 22.0 * k, Align::Center, 0.0, white.width(2.0 * k));
    p.text("P: RESUME", c + vec2(0.0, 20.0 * k), 9.5 * k, Align::Center, 0.0, white.fade(0.55));
}

/// Instructor mode without a captured mouse: a small hint under the centre
pub(super) fn capture_hint(h: &Hud, p: &mut Painter) {
    let k = h.s.screen_w.min(h.s.screen_h) / 720.0;
    // below the aircraft in the external cameras, above the bank scale in the cockpit
    let pos = if h.s.cockpit { h.at(0.0, 74.0) } else { h.at(0.0, 222.0) };
    let size = 10.5 * k;
    let text = "CLICK TO CAPTURE THE MOUSE";
    let w = super::font::text_width(text, size);
    let r = Rect::new(pos.x - w * 0.5 - 12.0 * k, pos.y - 11.0 * k, w + 24.0 * k, 22.0 * k);
    p.fill_round_rect(r, 11.0 * k, Color::new(0.03, 0.03, 0.03, 0.7), 4.0 * k);
    p.flush();
    let ink = Ink { core: WARM_WHITE, glow: Color::new(1.0, 0.8, 0.55, 0.1), width: 1.2 * k, glow_w: 2.5 * k, halo: 0.0, halo_w: 0.0 };
    p.text(text, pos, size, Align::Center, 0.0, ink);
}

/// "H: HELP" in the bottom-left corner while the panel is hidden
pub(super) fn hint(h: &Hud, p: &mut Painter) {
    let k = h.s.screen_w.min(h.s.screen_h) / 720.0;
    let (white, _) = panel_inks(k);
    p.text("H: HELP", vec2(14.0 * k, h.s.screen_h - 16.0 * k), 10.0 * k, Align::Left, 0.0, Ink { halo: 0.35, halo_w: 2.2 * k, ..white.fade(0.6) });
}
