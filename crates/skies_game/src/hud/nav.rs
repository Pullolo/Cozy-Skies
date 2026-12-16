//! Navigation overlay in the flight view: the course marker (amber diamond with the target's
//! name and distance, or an arrow at the screen edge), markers for nearby points of interest,
//! the hyperjump prompt with its charge ring, activity progress, discovery toasts, and the
//! jump itself (stretching star streaks, a flash, a fading tunnel).
use super::font;
use super::paint::{with_alpha, Align, Ink, Painter};
use crate::space::activity::{Toast, JUMP_SWAP, JUMP_TIME};
use macroquad::prelude::*;

const AMBER: Color = Color::new(1.0, 0.74, 0.38, 1.0);
const TEAL: Color = Color::new(0.45, 0.93, 0.88, 1.0);
const CREAM: Color = Color::new(0.96, 0.93, 0.86, 1.0);
const NAVY: Color = Color::new(0.025, 0.04, 0.075, 0.82);

fn ink(c: Color, k: f32) -> Ink {
    Ink { core: c, glow: with_alpha(c, 0.12), width: 1.3 * k, glow_w: 3.0 * k, halo: 0.45, halo_w: 2.4 * k }
}

pub struct Marker {
    /// Local-frame position (or a far point along the direction)
    pub pos: Vec3,
    pub name: String,
    pub dist: String,
}

pub struct NavView<'a> {
    pub view_proj: Mat4,
    pub time: f32,
    pub course: Option<Marker>,
    /// Course target aligned for the jump (marker turns solid)
    pub aligned: bool,
    /// Jump prompt / reason it is blocked
    pub prompt: Option<String>,
    pub can_jump: bool,
    pub charge: f32,
    pub status: Option<String>,
    pub pois: Vec<Marker>,
    /// The next gate of a gate run
    pub gate: Option<Marker>,
    pub toasts: &'a [Toast],
    pub jump: Option<f32>,
    pub hidden: bool,
}

fn project(v: &NavView, p: Vec3, sw: f32, sh: f32) -> Option<Vec2> {
    let c = v.view_proj * p.extend(1.0);
    if c.w <= 1e-5 || !c.is_finite() {
        return None;
    }
    let n = vec2(c.x, c.y) / c.w;
    Some(vec2((n.x * 0.5 + 0.5) * sw, (1.0 - (n.y * 0.5 + 0.5)) * sh))
}

pub fn draw(v: &NavView) {
    let (sw, sh) = (screen_width(), screen_height());
    let k = sw.min(sh) / 720.0;
    let mut p = Painter::new();
    let cream = ink(CREAM, k);
    let amber = ink(AMBER, k);
    let teal = ink(TEAL, k);
    if let Some(t) = v.jump {
        jump_fx(&mut p, t, sw, sh, k);
        p.flush();
        return;
    }
    if !v.hidden {
        // ------------------------------------------------------------ points of interest
        for m in &v.pois {
            if let Some(s) = project(v, m.pos, sw, sh).filter(|s| s.x > 0.0 && s.y > 0.0 && s.x < sw && s.y < sh) {
                let r = 5.0 * k;
                p.polyline(&[s + vec2(0.0, -r), s + vec2(r, 0.0), s + vec2(0.0, r), s + vec2(-r, 0.0)], true, teal.fade(0.8));
                p.text(&m.name, s + vec2(10.0 * k, -5.0 * k), 8.5 * k, Align::Left, 0.0, teal.fade(0.8));
                p.text(&m.dist, s + vec2(10.0 * k, 7.0 * k), 8.0 * k, Align::Left, 0.0, cream.fade(0.55));
            }
        }
        // ------------------------------------------------------------ next gate
        if let Some(m) = &v.gate {
            let pulse = 0.65 + 0.35 * (v.time * 4.0).sin();
            match project(v, m.pos, sw, sh).filter(|s| s.x > 30.0 * k && s.y > 30.0 * k && s.x < sw - 30.0 * k && s.y < sh - 30.0 * k) {
                Some(s) => {
                    p.circle(s, 11.0 * k, amber.fade(pulse).width(1.6 * k));
                    p.text(&m.name, s + vec2(16.0 * k, -5.0 * k), 9.5 * k, Align::Left, 0.0, amber);
                    p.text(&m.dist, s + vec2(16.0 * k, 9.0 * k), 8.5 * k, Align::Left, 0.0, cream.fade(0.8));
                }
                None => edge_arrow(&mut p, v, m, 10.0 * k, sw, sh, k, pulse),
            }
        }
        // ------------------------------------------------------------ course marker
        if let Some(m) = &v.course {
            let pulse = 0.65 + 0.35 * (v.time * 3.0).sin();
            let on = project(v, m.pos, sw, sh).filter(|s| s.x > 30.0 * k && s.y > 30.0 * k && s.x < sw - 30.0 * k && s.y < sh - 30.0 * k);
            match on {
                Some(s) => {
                    let r = 13.0 * k;
                    let dia = [s + vec2(0.0, -r), s + vec2(r, 0.0), s + vec2(0.0, r), s + vec2(-r, 0.0)];
                    if v.aligned {
                        p.fill_poly(&dia, with_alpha(AMBER, 0.25));
                    }
                    p.polyline(&dia, true, amber.width(1.8 * k).fade(if v.aligned { 1.0 } else { pulse }));
                    let r2 = r + 7.0 * k;
                    for a in 0..4 {
                        let d = Vec2::from_angle(a as f32 * std::f32::consts::FRAC_PI_2 + std::f32::consts::FRAC_PI_4);
                        p.line(s + d * r2, s + d * (r2 + 6.0 * k), amber.fade(0.6));
                    }
                    p.text(&m.name, s + vec2(0.0, -r - 18.0 * k), 11.0 * k, Align::Center, 0.0, amber);
                    p.text(&m.dist, s + vec2(0.0, r + 16.0 * k), 9.5 * k, Align::Center, 0.0, cream);
                    if let Some(st) = &v.status {
                        p.text(st, s + vec2(0.0, r + 31.0 * k), 9.0 * k, Align::Center, 0.0, teal);
                    }
                    if v.charge > 0.0 {
                        let n = 48;
                        let end = (v.charge * n as f32) as usize;
                        let pts: Vec<Vec2> = (0..=end).map(|i| s + Vec2::from_angle(-std::f32::consts::FRAC_PI_2 + i as f32 / n as f32 * std::f32::consts::TAU) * (r + 16.0 * k)).collect();
                        p.polyline(&pts, false, amber.width(3.0 * k));
                    }
                }
                None => edge_arrow(&mut p, v, m, 14.0 * k, sw, sh, k, pulse),
            }
        } else if let Some(st) = &v.status {
            p.text(st, vec2(sw * 0.5, sh * 0.5 + 90.0 * k), 10.0 * k, Align::Center, 0.0, teal);
        }
        // ------------------------------------------------------------ jump prompt
        if let Some(text) = &v.prompt {
            let size = 10.0 * k;
            let w = font::text_width(text, size) + 40.0 * k;
            let r = Rect::new(sw * 0.5 - w * 0.5, sh - 92.0 * k, w, 28.0 * k);
            p.fill_round_rect(r, r.h * 0.5, NAVY, 6.0 * k);
            if v.can_jump && v.charge > 0.0 {
                p.fill_round_rect(Rect::new(r.x, r.y, r.w * v.charge, r.h), r.h * 0.5, with_alpha(AMBER, 0.3), 0.0);
            }
            p.flush();
            p.text(text, r.center(), size, Align::Center, 0.0, if v.can_jump { amber } else { cream.fade(0.75) });
        }
    }
    // ------------------------------------------------------------ toasts
    let mut y = 12.0 * k;
    for t in v.toasts.iter().take(1) {
        let a = (t.age / 0.3).min(1.0) * ((crate::space::activity::TOAST_TIME - t.age) / 0.8).clamp(0.0, 1.0);
        let slide = (1.0 - (t.age / 0.3).min(1.0)) * 30.0 * k;
        let w = font::text_width(&t.title, 12.0 * k).max(font::text_width(&t.text, 9.5 * k)) + 56.0 * k;
        let r = Rect::new(sw * 0.5 - w * 0.5, y - slide, w, 46.0 * k);
        p.fill_round_rect(r, 14.0 * k, with_alpha(NAVY, 0.88 * a), 8.0 * k);
        p.fill_round_rect(Rect::new(r.x + 14.0 * k, r.y + r.h * 0.5 - 3.0 * k, 6.0 * k, 6.0 * k), 3.0 * k, with_alpha(AMBER, a), 2.0 * k);
        p.flush();
        p.text(&t.title, vec2(r.x + 30.0 * k, r.y + 16.0 * k), 12.0 * k, Align::Left, 0.0, amber.fade(a));
        p.text(&t.text, vec2(r.x + 30.0 * k, r.y + 32.0 * k), 9.5 * k, Align::Left, 0.0, cream.fade(a * 0.85));
        y += 52.0 * k;
    }
    p.flush();
}

/// An arrow at the screen edge pointing the way to an off-screen marker
#[allow(clippy::too_many_arguments)]
fn edge_arrow(p: &mut Painter, v: &NavView, m: &Marker, a: f32, sw: f32, sh: f32, k: f32, pulse: f32) {
    let cream = ink(CREAM, k);
    let amber = ink(AMBER, k);
    let c = vec2(sw * 0.5, sh * 0.5);
    let clip = v.view_proj * m.pos.extend(1.0);
    let mut d = vec2(clip.x, -clip.y);
    if clip.w < 0.0 {
        d = -d;
    }
    let d = d.normalize_or(vec2(0.0, -1.0));
    let ex = sw * 0.5 - 60.0 * k;
    let ey = sh * 0.5 - 60.0 * k;
    let t = (ex / d.x.abs().max(1e-4)).min(ey / d.y.abs().max(1e-4));
    let at = c + d * t;
    let n = vec2(-d.y, d.x);
    p.fill_poly(&[at + d * a, at - d * a * 0.6 + n * a * 0.7, at - d * a * 0.6 - n * a * 0.7], with_alpha(AMBER, 0.75 * pulse));
    let label_at = at - d * 34.0 * k;
    p.text(&m.name, label_at + vec2(0.0, -7.0 * k), 9.5 * k, Align::Center, 0.0, amber);
    p.text(&m.dist, label_at + vec2(0.0, 8.0 * k), 8.5 * k, Align::Center, 0.0, cream.fade(0.8));
}

/// The jump: star streaks stretch from the centre, a flash at the swap, then the tunnel
/// fades out over the new place
fn jump_fx(p: &mut Painter, t: f32, sw: f32, sh: f32, k: f32) {
    let c = vec2(sw * 0.5, sh * 0.5);
    let far = (sw * sw + sh * sh).sqrt() * 0.5;
    // darkening veil: in, hold, out
    let veil = if t < JUMP_SWAP { (t / JUMP_SWAP).powf(1.5) } else { (1.0 - (t - JUMP_SWAP) / (JUMP_TIME - JUMP_SWAP)).max(0.0).powf(0.7) };
    p.fill_rect(Rect::new(0.0, 0.0, sw, sh), Color::new(0.02, 0.03, 0.08, 0.85 * veil));
    p.flush();
    // streaks
    let speed = if t < JUMP_SWAP { (t / JUMP_SWAP).powi(2) } else { 1.0 - (t - JUMP_SWAP) / (JUMP_TIME - JUMP_SWAP) };
    let h = super::map::hash01;
    for i in 0..220u32 {
        let ang = h(i * 5 + 1) * std::f32::consts::TAU;
        let base = 0.08 + h(i * 5 + 2) * 0.9;
        let ph = (base + t * (0.25 + speed * 2.5)).fract();
        let r0 = ph * ph * far * 1.1;
        let len = (12.0 + speed * 260.0 * ph) * k;
        let d = Vec2::from_angle(ang);
        let warm = h(i * 5 + 3);
        let col = if warm < 0.3 { AMBER } else if warm < 0.6 { TEAL } else { CREAM };
        let a = (ph * 1.5).min(1.0) * (0.25 + 0.75 * speed) * veil.max(0.2);
        let ink = Ink { core: with_alpha(col, a), glow: with_alpha(col, a * 0.2), width: (1.0 + speed * 1.4) * k, glow_w: 3.0 * k, halo: 0.0, halo_w: 0.0 };
        p.line(c + d * r0, c + d * (r0 + len), ink);
    }
    p.flush();
    // the flash at the swap
    let f = (1.0 - (t - JUMP_SWAP).abs() / 0.35).max(0.0);
    if f > 0.0 {
        p.fill_rect(Rect::new(0.0, 0.0, sw, sh), Color::new(0.85, 0.92, 1.0, f * 0.9));
        p.flush();
    }
}
