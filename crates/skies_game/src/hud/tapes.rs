//! Moving tapes: indicated airspeed (left, km/h), altitude (right, m) and heading (top in
//! the external cameras, bottom in the cockpit), each with a boxed current value. Tape
//! contents are clipped to their window and hidden behind the readout box.
use super::layout::*;
use super::paint::{Align, Painter};
use super::{Hud, smoothstep};
use macroquad::prelude::*;

struct Tape<'a> {
    /// Spine x (design units)
    spine_x: f32,
    /// -1: scale and labels left of the spine, +1: right
    side: f32,
    value: f32,
    /// Design px per value unit
    ppu: f32,
    /// Value step between ticks; every `major`-th tick is long and labelled
    minor: f32,
    major: i32,
    min_value: Option<f32>,
    label: &'a dyn Fn(f32) -> String,
    readout: String,
    /// Readout box width and tape window width (design units)
    box_w: f32,
    width: f32,
}

const BOX_H: f32 = 24.0;
const MAJOR_LEN: f32 = 11.0;
const MINOR_LEN: f32 = 6.0;
const LABEL_DX: f32 = 16.0;
/// Labels fade out over this distance (design units) before touching a window edge
const LABEL_FADE: f32 = 9.0;

/// Label opacity from its distance to the nearest window edge (negative = crossing it)
fn edge_fade(margin: f32) -> f32 {
    if margin <= 0.0 { 0.0 } else { smoothstep(0.0, LABEL_FADE, margin) }
}
/// Readout box pointer tip distance from the spine
const BOX_TIP: f32 = 4.0;

fn vertical(h: &Hud, p: &mut Painter, t: &Tape) {
    let half = TAPE_HALF_H;
    let ink = h.ink;
    let sx = t.spine_x;
    let out = sx + t.side * t.width;
    // two windows: above and below the readout box
    let gap = BOX_H * 0.5 + 3.0;
    let (x0, x1) = (sx.min(out) - 3.0, sx.max(out) + 3.0);
    let windows = [h.rect(x0, -half, x1, -gap), h.rect(x0, gap, x1, half)];
    let span = half / t.ppu + t.minor;
    // a diverged simulation must not turn into a huge loop
    let value = if t.value.is_finite() { t.value.clamp(-1e6, 1e6) } else { 0.0 };
    let i0 = ((value - span) / t.minor).floor() as i64;
    let i1 = ((value + span) / t.minor).ceil() as i64;
    // spine and ticks are clipped to the windows
    for w in windows {
        p.set_clip(Some(w));
        p.line(h.at(sx, -half), h.at(sx, half), ink);
        for i in i0..=i1 {
            let m = i as f32 * t.minor;
            if t.min_value.is_some_and(|lo| m < lo - 1e-3) {
                continue;
            }
            let y = (value - m) * t.ppu;
            let len = if i.rem_euclid(t.major as i64) == 0 { MAJOR_LEN } else { MINOR_LEN };
            p.line(h.at(sx, y), h.at(sx + t.side * len, y), ink);
        }
    }
    p.set_clip(None);
    // labels: only when the whole glyph box is inside a window, fading out near its edges
    let th = T_LABEL * 0.5 + 1.0;
    let align = if t.side < 0.0 { Align::Right } else { Align::Left };
    for i in i0..=i1 {
        let m = i as f32 * t.minor;
        if i.rem_euclid(t.major as i64) != 0 || t.min_value.is_some_and(|lo| m < lo - 1e-3) {
            continue;
        }
        let y = (value - m) * t.ppu;
        let (lo, hi) = if y < 0.0 { (-half, -gap) } else { (gap, half) };
        let f = edge_fade((y - th - lo).min(hi - (y + th)));
        if f > 0.0 {
            p.text(&(t.label)(m), h.at(sx + t.side * LABEL_DX, y), T_LABEL * h.k, align, 0.0, ink.fade(f));
        }
    }
    // readout box with a pointer to the spine
    let xi = sx + t.side * BOX_IN;
    let xo = sx + t.side * (BOX_IN + t.box_w);
    let tip = sx + t.side * BOX_TIP;
    let hb = BOX_H * 0.5;
    let pts: Vec<Vec2> = [(xo, -hb), (xi, -hb), (xi, -5.0), (tip, 0.0), (xi, 5.0), (xi, hb), (xo, hb)].iter().map(|&(x, y)| h.at(x, y)).collect();
    p.fill_poly(&pts, Color::new(0.0, 0.04, 0.02, 0.32 * ink.core.a));
    p.polyline(&pts, true, ink);
    // numbers right-aligned (against the pointer on the speed tape)
    p.text(&t.readout, h.at(xi.max(xo) - 5.0, 0.5), T_BOX * h.k, Align::Right, 0.0, ink);
}

pub(super) fn speed(h: &Hud, p: &mut Painter) {
    // in thin air the interceptor shows its true speed; in space the speed relative to the
    // orbit it flies in (the orbital speed itself is in the orbit readout below)
    let kmh = if h.ship() && h.space() > 0.3 { h.a.rel_vel().length() * 3.6 } else { h.a.tele.ias * 3.6 };
    vertical(
        h,
        p,
        &Tape {
            spine_x: -SPINE_X,
            side: -1.0,
            value: kmh,
            ppu: 1.0,
            minor: 10.0,
            major: 5,
            min_value: Some(0.0),
            label: &|m| format!("{m:.0}"),
            readout: format!("{:.0}", kmh.max(0.0)),
            box_w: SPEED_BOX_W,
            width: 64.0,
        },
    );
}

pub(super) fn altitude(h: &Hud, p: &mut Painter) {
    let alt = h.a.tele.altitude;
    vertical(
        h,
        p,
        &Tape {
            spine_x: SPINE_X,
            side: 1.0,
            value: if alt > 20_000.0 { alt / 100.0 } else { alt },
            ppu: 0.5,
            minor: 20.0,
            major: 5,
            min_value: None,
            label: &|m| format!("{m:.0}"),
            // above 20 km in kilometres (the tape scale shows hundreds of metres)
            readout: if alt > 20_000.0 { format!("{:.1}K", alt / 1000.0) } else { format!("{:.0}", alt) },
            box_w: ALT_BOX_W,
            width: 72.0,
        },
    );
}

pub(super) fn heading(h: &Hud, p: &mut Painter) {
    let ink = h.ink;
    let hdg = if h.a.tele.heading.is_finite() { h.a.tele.heading.rem_euclid(360.0) } else { 0.0 };
    // design y for the top placement, mirrored for the bottom one
    let sy = if h.hdg_top { 1.0 } else { -1.0 };
    let y = |v: f32| v * sy;
    let ppd = 4.0;
    let hw = HDG_HALF_W;
    let win = h.rect(-hw, y(HDG_LABEL_Y - 9.0), hw, y(HDG_BASE_Y + 2.0));
    let span = hw / ppd + 10.0;
    let i0 = ((hdg - span) / 5.0).floor() as i32;
    let i1 = ((hdg + span) / 5.0).ceil() as i32;
    for i in i0..=i1 {
        let deg = i * 5;
        let x = (deg as f32 - hdg) * ppd;
        let major = deg.rem_euclid(10) == 0;
        let len = if major { 10.0 } else { 5.0 };
        p.set_clip(Some(win));
        p.line(h.at(x, y(HDG_BASE_Y)), h.at(x, y(HDG_BASE_Y - len)), ink);
        p.set_clip(None);
        if major {
            // whole label inside the window, fading near its ends
            let lab = format!("{:02}", deg.rem_euclid(360) / 10);
            let half_w = super::font::text_width(&lab, T_LABEL) * 0.5 + 1.0;
            let f = edge_fade((x - half_w + hw).min(hw - (x + half_w)));
            if f > 0.0 {
                p.text(&lab, h.at(x, y(HDG_LABEL_Y)), T_LABEL * h.k, Align::Center, 0.0, ink.fade(f));
            }
        }
    }
    // caret pointing at the tape
    let cy = HDG_BASE_Y + 3.0;
    p.polyline(&[h.at(-5.0, y(cy + 6.0)), h.at(0.0, y(cy)), h.at(5.0, y(cy + 6.0))], false, ink);
    // readout box
    let (bw, bh) = (25.0, 11.0);
    let r = h.rect(-bw, y(HDG_BOX_Y) - bh, bw, y(HDG_BOX_Y) + bh);
    p.fill_rect(r, Color::new(0.0, 0.04, 0.02, 0.32 * ink.core.a));
    let pts = [vec2(r.x, r.y), vec2(r.x + r.w, r.y), vec2(r.x + r.w, r.y + r.h), vec2(r.x, r.y + r.h)];
    p.polyline(&pts, true, ink);
    let shown = (hdg.round() as i32).rem_euclid(360);
    p.text(&format!("{shown:03}"), h.at(0.0, y(HDG_BOX_Y) + 0.5), T_BOX * 0.92 * h.k, Align::Center, 0.0, ink);
}
