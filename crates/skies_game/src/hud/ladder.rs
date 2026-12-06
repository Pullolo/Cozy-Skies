//! Conformal symbols, placed by projecting world directions through the camera: the pitch
//! ladder (horizon + 5-degree rungs in the vertical plane of the flight path; the rungs only
//! in the cockpit), the flight path marker, the boresight "W" and the instructor's aim
//! marker. Also the cockpit's bank-angle scale.
use super::layout::*;
use super::paint::{Align, Ink, Painter};
use super::{Hud, WARM_WHITE, smoothstep};
use macroquad::prelude::*;

/// Rung geometry (design units): half-length of each rung half, centre gap, tip length
const RUNG_LEN: f32 = 58.0;
const RUNG_GAP: f32 = 26.0;
const TIP: f32 = 7.0;
const HORIZON_LEN: f32 = 190.0;

fn wrap180(d: f32) -> f32 {
    (d + 540.0).rem_euclid(360.0) - 180.0
}

/// Unit horizontal direction the ladder lies along: the flight path's track when the
/// velocity is meaningful and near the nose, else the nose heading (with a fallback near
/// the vertical, where the heading is undefined).
fn ladder_dir(h: &Hud) -> Vec3 {
    let a = h.a;
    let fwd = a.forward();
    let up = a.up();
    let fh = vec3(fwd.x, 0.0, fwd.z);
    // nose near the vertical: the belly / back points along the heading
    let back = vec3(-up.x, 0.0, -up.z) * fwd.y.signum();
    let b = 1.0 - smoothstep(0.05, 0.25, fh.length());
    let nose = (fh.normalize_or_zero() * (1.0 - b) + back.normalize_or_zero() * b).normalize_or(Vec3::NEG_Z);
    let sp = a.vel.length();
    if sp < 1.0 {
        return nose;
    }
    let v = a.vel / sp;
    let vh = vec3(v.x, 0.0, v.z);
    let w = smoothstep(12.0, 35.0, sp) * smoothstep(0.82, 0.96, v.dot(fwd)) * smoothstep(0.1, 0.3, vh.length());
    if w <= 0.0 {
        return nose;
    }
    let az_n = nose.x.atan2(-nose.z).to_degrees();
    let az_v = vh.x.atan2(-vh.z).to_degrees();
    let az = (az_n + wrap180(az_v - az_n) * w).to_radians();
    vec3(az.sin(), 0.0, -az.cos())
}

/// Screen direction of the projected tangent at `d` along world direction `r`
fn tangent(h: &Hud, d: Vec3, r: Vec3) -> Option<Vec2> {
    let e = 0.004;
    let a = h.project((d - r * e).normalize())?;
    let b = h.project((d + r * e).normalize())?;
    let t = b - a;
    (t.length_squared() > 1e-8).then(|| t.normalize())
}

pub(super) fn draw(h: &Hud, p: &mut Painter) {
    let field = h.field();
    let k = h.k;
    let ink = h.ink;
    let hdir = ladder_dir(h);
    let right = vec3(-hdir.z, 0.0, hdir.x);
    let margin = (RUNG_GAP + RUNG_LEN + 30.0) * k;
    let expanded = Rect::new(field.x - margin, field.y - margin, field.w + 2.0 * margin, field.h + 2.0 * margin);
    p.set_clip(Some(field));
    for step in -18i32..=18 {
        let pitch = step as f32 * 5.0;
        let pr = pitch.to_radians();
        let d = hdir * pr.cos() + Vec3::Y * pr.sin();
        let Some(c) = h.project(d) else { continue };
        if !expanded.contains(c) {
            continue;
        }
        // rung direction (left -> right) and its normal pointing to the horizon
        let along = if step.abs() == 18 { tangent(h, Vec3::Y * pr.sin() + hdir * 0.05, right) } else { tangent(h, d, right) };
        let Some(along) = along else { continue };
        let down = vec2(-along.y, along.x);
        if step == 0 {
            let (g, l) = (RUNG_GAP * 0.6 * k, HORIZON_LEN * k);
            p.line(c - along * l, c - along * g, ink);
            p.line(c + along * g, c + along * l, ink);
            continue;
        }
        if !h.s.cockpit {
            // external cameras: horizon only, the rungs would lie over the aircraft
            continue;
        }
        if step.abs() == 18 {
            // zenith / nadir
            let r = 9.0 * k;
            p.circle(c, r, ink);
            if step < 0 {
                p.line(c + (along + down) * r * 0.7, c - (along + down) * r * 0.7, ink);
                p.line(c + (along - down) * r * 0.7, c - (along - down) * r * 0.7, ink);
            } else {
                p.line(c - down * r, c - down * (r + 6.0 * k), ink);
            }
            continue;
        }
        let tip_dir = if step > 0 { down } else { -down };
        let (g, l, tip) = (RUNG_GAP * k, (RUNG_GAP + RUNG_LEN) * k, TIP * k);
        for s in [-1.0f32, 1.0] {
            let inner = c + along * (g * s);
            let outer = c + along * (l * s);
            if step > 0 {
                p.polyline(&[inner, outer, outer + tip_dir * tip], false, ink);
            } else {
                // dashed below the horizon, from the inside out so the tip keeps its dash
                p.dashed(outer, inner, 9.0 * k, 5.0 * k, ink);
                p.line(outer, outer + tip_dir * tip, ink);
            }
            let lab = format!("{}", step.abs() * 5);
            let size = T_LABEL * 0.95 * k;
            let lp = outer + along * (s * (6.0 * k + super::font::text_width(&lab, size) * 0.5)) + tip_dir * (tip * 0.45);
            let angle = along.y.atan2(along.x);
            p.text(&lab, lp, size, Align::Center, angle, ink);
        }
    }
    p.set_clip(None);
}

/// Bank-angle scale under the cockpit ladder: a fixed arc about the HUD centre with ticks at
/// 0, 10, 20, 30, 45 and 60 degrees each side, and a pointer that hangs toward the true
/// vertical (it swings right in a right bank, like the ladder's ground side).
pub(super) fn bank_scale(h: &Hud, p: &mut Painter) {
    const R: f32 = 194.0;
    const SPAN: f32 = 62.0;
    let ink = h.ink;
    let on_arc = |deg: f32, r: f32| {
        let t = deg.to_radians();
        h.at(r * t.sin(), r * t.cos())
    };
    let arc: Vec<Vec2> = (0..=40).map(|i| on_arc(-SPAN + 2.0 * SPAN * i as f32 / 40.0, R)).collect();
    p.polyline(&arc, false, ink);
    for (deg, len) in [(0.0, 9.0), (10.0, 5.0), (20.0, 5.0), (30.0, 9.0), (45.0, 5.0), (60.0, 9.0)] {
        for side in [-1.0, 1.0] {
            if deg == 0.0 && side > 0.0 {
                continue;
            }
            p.line(on_arc(deg * side, R), on_arc(deg * side, R + len), ink);
        }
    }
    let bank = h.a.tele.bank;
    if !bank.is_finite() {
        return;
    }
    // pinned at the ends beyond the scale
    let b = bank.clamp(-SPAN - 4.0, SPAN + 4.0);
    let t = b.to_radians();
    let (dir, side) = (vec2(t.sin(), t.cos()), vec2(t.cos(), -t.sin()));
    let tip = h.at(dir.x * (R - 2.5), dir.y * (R - 2.5));
    let base = h.at(dir.x * (R - 13.0), dir.y * (R - 13.0));
    let half = side * 5.5 * h.k;
    p.polyline(&[tip, base + half, base - half], true, ink);
}

/// Flight path marker, boresight and instructor aim marker
pub(super) fn markers(h: &Hud, p: &mut Painter) {
    let a = h.a;
    let k = h.k;
    let ink = h.ink;
    let field = h.field();
    let fwd = a.forward();
    // nose direction; None when it is behind or far outside the view (external cameras)
    let bore = h.project(fwd).filter(|b| b.distance(h.c) < 3.0 * h.s.screen_w.max(h.s.screen_h));

    // boresight / waterline "W" (only inside the field)
    if let Some(b) = bore.filter(|b| field.contains(*b)) {
        let w: Vec<Vec2> = [(-22.0, 0.0), (-11.0, 0.0), (-5.5, 7.0), (0.0, 0.0), (5.5, 7.0), (11.0, 0.0), (22.0, 0.0)].iter().map(|&(x, y)| b + vec2(x, y) * k).collect();
        p.polyline(&w, false, ink);
    }

    // flight path marker: blends to the boresight when (nearly) stopped; hidden when its
    // direction is behind the camera, crossed out when held at the field edge
    let sp = a.vel.length();
    let vel_pos = if sp > 0.5 { h.project(a.vel / sp) } else { None };
    let blend = smoothstep(6.0, 20.0, sp);
    let pos = match (vel_pos, bore) {
        (Some(v), Some(b)) => Some(b.lerp(v, blend)),
        (Some(v), None) if blend >= 1.0 => Some(v),
        (None, Some(b)) if blend <= 0.0 => Some(b),
        _ => None,
    };
    if let Some(pos) = pos.filter(|q| q.is_finite()) {
        let r = 7.0 * k;
        let inner = Rect::new(field.x + 24.0 * k, field.y + 12.0 * k, field.w - 48.0 * k, field.h - 24.0 * k);
        let limited = !inner.contains(pos);
        let pos = pos.clamp(inner.point(), inner.point() + inner.size());
        p.circle(pos, r, ink);
        p.line(pos + vec2(-r, 0.0), pos + vec2(-r - 12.0 * k, 0.0), ink);
        p.line(pos + vec2(r, 0.0), pos + vec2(r + 12.0 * k, 0.0), ink);
        p.line(pos + vec2(0.0, -r), pos + vec2(0.0, -r - 7.0 * k), ink);
        if limited {
            let d = r * 1.25;
            p.line(pos + vec2(-d, -d), pos + vec2(d, d), ink);
            p.line(pos + vec2(-d, d), pos + vec2(d, -d), ink);
        }
    }

    // instructor aim marker
    if let Some(dir) = h.s.aim_dir.filter(|_| h.s.instructor) {
        aim_marker(h, p, dir);
    }
}

fn aim_marker(h: &Hud, p: &mut Painter, dir: Vec3) {
    let k = h.k;
    let ink = Ink { core: WARM_WHITE, glow: Color::new(1.0, 0.75, 0.45, 0.22), ..h.ink };
    let (sw, sh) = (h.s.screen_w, h.s.screen_h);
    let m = 24.0 * k;
    let on_screen = Rect::new(m, m, sw - 2.0 * m, sh - 2.0 * m);
    match h.project(dir) {
        Some(q) if on_screen.contains(q) => {
            p.circle(q, 12.0 * k, ink);
            p.circle(q, 1.5 * k, ink.width(ink.width * 1.4));
        }
        _ => {
            // off-screen or behind: an arrow on the HUD field edge pointing at it
            let c = h.clip(dir);
            let d = vec2(c.x * sw, -c.y * sh);
            let d = if d.length_squared() > 1e-9 { d.normalize() } else { vec2(0.0, 1.0) };
            let f = h.field();
            let half = f.size() * 0.5 - vec2(14.0, 14.0) * k;
            let centre = f.center();
            let t = (half.x / d.x.abs().max(1e-6)).min(half.y / d.y.abs().max(1e-6));
            let tip = centre + d * t;
            let n = vec2(-d.y, d.x);
            let (len, wid) = (20.0 * k, 10.0 * k);
            let base = tip - d * len;
            let tri = [base + n * wid, tip, base - n * wid];
            // solid arrowhead on a slightly larger dark underlay; a halo-less stroke of the
            // same colour anti-aliases its edges
            let centre = (tri[0] + tri[1] + tri[2]) / 3.0;
            let grow = 1.0 + 3.0 * k / wid;
            let under: Vec<Vec2> = tri.iter().map(|&v| centre + (v - centre) * grow).collect();
            p.fill_poly(&under, Color::new(0.0, 0.04, 0.02, 0.45));
            p.fill_poly(&tri, WARM_WHITE);
            p.polyline(&tri, true, Ink { halo: 0.0, ..ink }.width(1.0 * k));
        }
    }
}
