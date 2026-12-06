//! Target designation for the traffic aircraft: corner brackets around it with its range and
//! closing speed underneath, or, when it is off screen or behind the camera, an open green
//! arrow inside the HUD field edge (the instructor's aim arrow is a solid warm-white
//! triangle right on the edge, so the two never read alike).
use super::layout::*;
use super::paint::{Align, Ink, Painter};
use super::{Hud, TargetInfo};
use macroquad::prelude::*;

/// Beyond this range (m) the target is not shown
const MAX_RANGE: f32 = 30_000.0;
/// Smallest bracket half-size (design units); it grows with the target's apparent size
const BOX_MIN: f32 = 20.0;
const BOX_MAX: f32 = 140.0;
/// Bracket arm length as a fraction of the box side
const ARM: f32 = 0.36;

/// "850 M" below 1 km, "2.4 KM" below 10 km, "14 KM" beyond
fn range_text(m: f32) -> String {
    if m < 995.0 {
        format!("{:.0} M", (m / 10.0).round() * 10.0)
    } else if m < 9950.0 {
        format!("{:.1} KM", m / 1000.0)
    } else {
        format!("{:.0} KM", m / 1000.0)
    }
}

pub(super) fn draw(h: &Hud, p: &mut Painter, t: &TargetInfo) {
    let a = h.a;
    let to = t.pos - a.pos;
    let range = to.length();
    if !t.vel.is_finite() || !(1.0..=MAX_RANGE).contains(&range) {
        return;
    }
    // closing speed: + while the range shrinks
    let closing = (a.vel - t.vel).dot(to / range) * 3.6;
    let range_s = range_text(range);
    let closing_s = format!("{:+.0} KM/H", closing);
    let ink = h.ink;
    let k = h.k;
    let (sw, sh) = (h.s.screen_w, h.s.screen_h);
    let view = t.pos - h.s.eye;
    let dir = view.normalize_or_zero();
    if dir == Vec3::ZERO {
        return;
    }
    let m = 28.0 * k;
    let on_screen = Rect::new(m, m, sw - 2.0 * m, sh - 2.0 * m);
    match h.project(dir) {
        Some(q) if on_screen.contains(q) => {
            // apparent half wingspan: a 5.5 m offset across the line of sight
            let across = view.cross(Vec3::Y).normalize_or(Vec3::X) * 5.5;
            let span = h.project((view + across).normalize()).map_or(0.0, |e| e.distance(q));
            let half = (span * 1.25).clamp(BOX_MIN * k, BOX_MAX * k);
            brackets(p, q, half, ink.width(ink.width * 1.4));
            // labels under the box, above it near the bottom of the screen
            let below = q.y + half + 30.0 * k < sh - 8.0 * k;
            let (y0, y1) = if below { (q.y + half + 11.0 * k, q.y + half + 25.0 * k) } else { (q.y - half - 25.0 * k, q.y - half - 11.0 * k) };
            p.text(&range_s, vec2(q.x, y0), T_DATA * k, Align::Center, 0.0, ink);
            p.text(&closing_s, vec2(q.x, y1), T_SMALL * k, Align::Center, 0.0, ink.fade(0.85));
        }
        _ => {
            let c = h.clip(dir);
            let d = vec2(c.x * sw, -c.y * sh);
            let d = if d.length_squared() > 1e-9 { d.normalize() } else { vec2(0.0, 1.0) };
            let f = h.field();
            // inside the aim arrow's ring, so both can show in the same direction
            let half = f.size() * 0.5 - vec2(44.0, 44.0) * k;
            let centre = f.center();
            let s = (half.x / d.x.abs().max(1e-6)).min(half.y / d.y.abs().max(1e-6));
            let tip = centre + d * s;
            arrow(p, tip, d, k, ink);
            // range beside the arrow's tail, towards the centre
            let w = super::font::text_width(&range_s, T_SMALL * k);
            let label = tip - d * (36.0 * k + 0.5 * w * d.x.abs() + 0.5 * T_SMALL * k * d.y.abs());
            p.text(&range_s, label, T_SMALL * k, Align::Center, 0.0, ink);
        }
    }
}

/// Four corner brackets of a square centred on `c`
fn brackets(p: &mut Painter, c: Vec2, half: f32, ink: Ink) {
    let arm = 2.0 * half * ARM;
    for (sx, sy) in [(-1.0, -1.0), (1.0, -1.0), (1.0, 1.0), (-1.0, 1.0)] {
        let corner = c + vec2(sx, sy) * half;
        p.polyline(&[corner - vec2(0.0, sy * arm), corner, corner - vec2(sx * arm, 0.0)], false, ink);
    }
}

/// Open arrow (shaft and chevron head) with its tip at `tip`, pointing along `d`
fn arrow(p: &mut Painter, tip: Vec2, d: Vec2, k: f32, ink: Ink) {
    let n = vec2(-d.y, d.x);
    let (head, wing, shaft) = (12.0 * k, 9.0 * k, 28.0 * k);
    let ink = ink.width(ink.width * 1.5);
    p.polyline(&[tip - d * head + n * wing, tip, tip - d * head - n * wing], false, ink);
    p.line(tip - d * 1.5 * k, tip - d * shaft, ink);
}
