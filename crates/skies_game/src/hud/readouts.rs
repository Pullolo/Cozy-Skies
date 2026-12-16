//! Text readouts around the tapes (G, AoA, Mach, max G, throttle, radar altitude, vertical
//! speed), configuration annunciators (gear, flaps, brakes), the instructor mode, and the
//! big flashing warnings (PULL UP, STALL, OVER-G, GEAR).
use super::layout::*;
use super::paint::{Align, Ink, Painter, with_alpha};
use super::{AMBER, Hud, RED};
use macroquad::prelude::*;

/// Outer edges of the speed / altitude readout boxes (design units): the text columns
const COL_L: f32 = -(SPINE_X + BOX_IN + SPEED_BOX_W) + 1.0;
const COL_R: f32 = SPINE_X + BOX_IN + ALT_BOX_W - 1.0;

fn row_below(i: f32) -> f32 {
    ROW0 + i * ROW_DY
}

fn row_above(i: f32) -> f32 {
    -ROW0 - i * ROW_DY
}

pub(super) fn draw(h: &Hud, p: &mut Painter) {
    let a = h.a;
    let t = &a.tele;
    let k = h.k;
    let ink = h.ink;
    let dim = ink.fade(0.8);
    let left = |p: &mut Painter, s: &str, y: f32, size: f32, ink: Ink| p.text(s, h.at(COL_L, y), size * k, Align::Left, 0.0, ink);
    let right = |p: &mut Painter, s: &str, y: f32, size: f32, ink: Ink| p.text(s, h.at(COL_R, y), size * k, Align::Right, 0.0, ink);

    // ---------------------------------------------------------------- above the speed tape
    left(p, &format!("G {:.1}", t.nz_smooth), row_above(1.0), T_DATA * 1.12, ink);
    if !h.ship() || (t.tas > 40.0 && h.space() < 0.5) {
        left(p, &format!("α {:.1}", t.alpha.to_degrees()), row_above(0.0), T_DATA, ink);
    }

    // ---------------------------------------------------------------- below the speed tape
    if t.mach >= 0.5 && h.space() < 0.5 {
        left(p, &format!("M {:.2}", t.mach), row_below(0.0), T_DATA, ink);
    }
    left(p, &format!("MAX {:.1}", t.nz_max.max(1.0)), row_below(1.0), T_SMALL, dim);
    // configuration annunciators, stacked
    let mut rows: Vec<(String, Ink)> = Vec::new();
    let gear = a.surfaces.gear;
    let transit = gear > 0.001 && gear < 0.999;
    if transit {
        let label = if a.controls.gear_down { "GEAR DN" } else { "GEAR UP" };
        rows.push((label.into(), ink.fade(if h.blink(2.5, 0.55) { 1.0 } else { 0.15 })));
    } else if gear >= 0.999 {
        rows.push(("GEAR DN".into(), ink));
    } else {
        rows.push(("GEAR UP".into(), dim));
    }
    if a.controls.flaps > 0 && !h.ship() {
        rows.push((format!("FLAPS {}", a.controls.flaps), ink));
    }
    if a.surfaces.airbrake > 0.05 {
        rows.push((if h.ship() { "RETRO" } else { "SPD BRK" }.into(), ink));
    }
    if a.controls.wheel_brake > 0.05 && t.on_ground {
        rows.push(("BRAKE".into(), ink));
    }
    for (i, (s, ink)) in rows.iter().enumerate() {
        left(p, s, row_below(2.4 + i as f32), T_DATA, *ink);
    }

    // ---------------------------------------------------------------- above the altitude tape
    let thr = (a.controls.throttle * 100.0).round();
    right(p, &format!("THR {thr:.0}%"), row_above(1.0), T_DATA * 1.12, ink);
    // engine spool, and the afterburner (boxed, flickering while it lights) to its right
    let mut spool_x = COL_R;
    if a.engine.ab > 0.0 {
        let lit = a.engine.ab > 0.95 || h.blink(6.0, 0.5);
        let ab_ink = if lit { ink } else { ink.fade(0.35) };
        let y = row_above(0.0);
        let label = if h.ship() { "BOOST" } else { "AB" };
        let w = super::font::text_width(label, T_DATA);
        let r = h.rect(COL_R - w - 8.0, y - T_DATA * 0.5 - 4.0, COL_R, y + T_DATA * 0.5 + 4.0);
        p.text(label, r.center(), T_DATA * k, Align::Center, 0.0, ab_ink);
        p.polyline(&[vec2(r.x, r.y), vec2(r.x + r.w, r.y), vec2(r.x + r.w, r.y + r.h), vec2(r.x, r.y + r.h)], true, ab_ink.width(ab_ink.width * 0.85));
        spool_x = COL_R - w - 16.0;
    }
    p.text(&format!("N {:.0}%", a.engine.spool * 100.0), h.at(spool_x, row_above(0.0)), T_SMALL * k, Align::Right, 0.0, dim);

    // ---------------------------------------------------------------- below the altitude tape
    if t.radar_alt < 600.0 {
        right(p, &format!("R {:.0}", t.radar_alt), row_below(0.0), T_DATA, ink);
    }
    let vs = t.vertical_speed;
    let vs_txt = if vs.abs() < 0.5 { "VS 0".to_string() } else { format!("VS {vs:+.0}") };
    right(p, &vs_txt, row_below(1.0), T_SMALL, dim);
    // instructor / manual and the limiter (the interceptor: flight assist)
    if h.ship() {
        let on = a.controls.assist;
        right(p, if on { "ASSIST" } else { "ASSIST OFF" }, row_below(2.4), T_DATA, if on { ink } else { ink.fade(if h.blink(1.5, 0.7) { 1.0 } else { 0.4 }) });
        let lim = if h.s.limiter { "LIM ON" } else { "LIM OFF" };
        right(p, lim, row_below(3.4), T_DATA, if h.s.limiter { dim } else { ink });
        if a.entry_brake > 0.02 {
            let hot = Ink { core: Color::new(1.0, 0.66, 0.32, ink.core.a), glow: Color::new(1.0, 0.45, 0.15, ink.glow.a), ..ink };
            right(p, "ENTRY BRAKE", row_below(4.6), T_DATA, if h.blink(0.8, 0.6) { hot } else { hot.fade(0.55) });
        }
        orbit(h, p);
        return;
    }
    let mode = if h.s.instructor { "INSTR" } else { "MAN" };
    right(p, mode, row_below(2.4), T_DATA, ink);
    let lim = if h.s.limiter { "LIM ON" } else { "LIM OFF" };
    right(p, lim, row_below(3.4), T_DATA, if h.s.limiter { dim } else { ink });
}

/// Interceptor flight data below the centre: space flag, orbit apoapsis / periapsis and
/// time-to-apoapsis style numbers when high or fast
fn orbit(h: &Hud, p: &mut Painter) {
    let a = h.a;
    let t = &a.tele;
    let k = h.k;
    let ink = h.ink;
    let dim = ink.fade(0.75);
    let space = h.space();
    let speed = a.vel.length();
    if t.altitude < 15_000.0 && speed < 700.0 {
        return;
    }
    let o = skies_core::planet::orbit(a.pos, a.vel);
    let y0 = 198.0;
    let mut lines: Vec<(String, Ink)> = Vec::new();
    if space > 0.99 {
        lines.push(("SPACE".into(), ink));
    } else if space > 0.0 {
        lines.push((format!("ATMO {:.0}%", (1.0 - space) * 100.0), dim));
    }
    let km = |m: f32| if m.abs() < 10_000_000.0 { format!("{:.1} KM", m / 1000.0) } else { "---".into() };
    if o.bound {
        let pe_ink = if o.periapsis < skies_core::atmosphere::SPACE { ink.fade(0.55) } else { ink };
        if o.periapsis > 0.0 {
            lines.push((format!("AP {}   PE {}", km(o.apoapsis), km(o.periapsis)), pe_ink));
        } else {
            lines.push((format!("AP {}   SUBORBITAL", km(o.apoapsis)), pe_ink));
        }
        let circ = skies_core::planet::orbit_speed(t.altitude);
        lines.push((format!("V {:.0} M/S   ORB {:.0}", speed, circ), dim));
        if o.periapsis > skies_core::atmosphere::SPACE {
            lines.push((format!("ORBIT  {:.0} MIN", o.period / 60.0), ink));
        }
    } else {
        lines.push(("ESCAPE".into(), ink));
    }
    for (i, (s, ink)) in lines.iter().enumerate() {
        p.text(s, h.at(0.0, y0 + i as f32 * ROW_DY), T_DATA * k, Align::Center, 0.0, *ink);
    }
}

/// Big flashing warnings, stacked above the centre
pub(super) fn warnings(h: &Hud, p: &mut Painter) {
    let a = h.a;
    let t = &a.tele;
    let mut list: Vec<(&str, Color, f32)> = Vec::new();
    if !t.on_ground {
        let sink = -t.vertical_speed;
        let landing = a.surfaces.gear >= 0.999 && sink < 12.0;
        let tti = if sink > 1.0 { t.radar_alt / sink } else { f32::INFINITY };
        if sink > 4.0 && tti < 5.0 && !landing {
            list.push(("PULL UP", RED, 3.0));
        }
        if t.stall_warning > 0.3 && !h.ship() {
            list.push(("STALL", RED, 2.5 + 3.0 * t.stall_warning));
        }
        if t.nz_smooth > 9.0 {
            list.push(("OVER-G", AMBER, 3.0));
        }
        let gear_wanted = if h.ship() { t.radar_alt < 12.0 && t.vertical_speed < -1.0 } else { t.radar_alt < 250.0 && t.ias * 3.6 < 330.0 && t.vertical_speed < 2.0 };
        if gear_wanted && a.surfaces.gear < 0.999 {
            list.push(("GEAR", AMBER, 2.0));
        }
    }
    let k = h.k;
    let size = 32.0;
    let box_h = size + 20.0;
    for (i, (label, color, hz)) in list.iter().enumerate() {
        let on = h.blink(*hz, 0.62);
        let f = if on { 1.0 } else { 0.25 };
        let y = -128.0 + i as f32 * (box_h + 8.0);
        let c = h.at(0.0, y);
        let w = super::font::text_width(label, size * k);
        let r = Rect::new(c.x - w * 0.5 - 18.0 * k, c.y - box_h * 0.5 * k, w + 36.0 * k, box_h * k);
        // dark backdrop (stays while the text blinks), double frame
        p.fill_round_rect(r, 4.0 * k, Color::new(0.16 * color.r, 0.03 * color.g, 0.0, 0.7), 5.0 * k);
        let core = Color::new(color.r, color.g * 0.85 + 0.12, color.b * 0.8 + 0.1, f);
        let ink = Ink { core, glow: with_alpha(*color, 0.45 * f), width: 3.2 * k, glow_w: 7.0 * k, halo: 0.5 * f, halo_w: 3.6 * k };
        p.text(label, c + vec2(0.0, 0.5 * k), size * k, Align::Center, 0.0, ink.width(3.4 * k));
        let frame = |p: &mut Painter, r: Rect, ink: Ink| p.polyline(&[vec2(r.x, r.y), vec2(r.x + r.w, r.y), vec2(r.x + r.w, r.y + r.h), vec2(r.x, r.y + r.h)], true, ink);
        frame(p, r, ink.width(2.0 * k));
        let g = 4.0 * k;
        frame(p, Rect::new(r.x + g, r.y + g, r.w - 2.0 * g, r.h - 2.0 * g), ink.width(1.0 * k).fade(0.6));
    }
}
