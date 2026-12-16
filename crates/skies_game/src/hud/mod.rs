//! Fighter HUD and screen overlays.
//!
//! The green symbology (tapes, conformal pitch ladder, flight path marker, readouts,
//! warnings, the traffic target's brackets) is drawn with glowing vector strokes (`paint`, `font`) on top of the 3D frame;
//! the pilot's vision effects (grey-out / black-out tunnel, red-out), the crash screen and the
//! controls help are full-screen overlays drawn after it (`overlay`).
//!
//! Layout is in design units: one unit is one pixel of a 720 px tall window (scaled by
//! `min(screen_w, screen_h) / 720`), relative to the HUD centre. In the cockpit the HUD is a
//! smaller field in the screen centre (as if on the combiner glass) with the full pitch
//! ladder, a bank-angle scale and the heading tape at the bottom; in the external cameras it
//! is larger and compact (heading tape at the top, horizon line but no ladder rungs over the
//! jet). The ladder, flight path marker, boresight and aim marker are always placed by
//! projecting world directions through the camera, so the horizon line overlays the real
//! horizon.
//!
//! Test hook: `SKIES_HUD_DEMO=<name>[,<name>...]` fakes selected values for screenshots (see
//! `demo.rs`).
mod demo;
mod font;
mod ladder;
pub mod map;
pub mod nav;
mod overlay;
mod paint;
mod readouts;
mod tapes;
mod target;

use macroquad::prelude::*;
use paint::{Ink, Painter};
use skies_core::aircraft::Aircraft;

/// What the HUD needs for one frame
pub struct HudState<'a> {
    pub aircraft: &'a Aircraft,
    /// Camera matrices, to project world directions (velocity vector, nose, aim point) to
    /// the screen: clip = view_proj * vec4(eye + dir * 1000, 1)
    pub view_proj: Mat4,
    pub eye: Vec3,
    /// Logical screen size (macroquad 2D units)
    pub screen_w: f32,
    pub screen_h: f32,
    /// Camera is in the cockpit (HUD drawn as on the combiner glass)
    pub cockpit: bool,
    /// Instructor (mouse aim) mode active, and its alpha/G limiter
    pub instructor: bool,
    pub limiter: bool,
    /// Instructor target direction (world, unit), if any
    pub aim_dir: Option<Vec3>,
    /// Seconds since start (blinking)
    pub time: f32,
    /// Show the controls help panel
    pub show_help: bool,
    /// Game paused (a calm "PAUSED" box in the centre)
    pub paused: bool,
    /// Mouse captured for instructor aiming; when false (and instructor is on) a hint asks
    /// for a click (not while paused or crashed)
    pub mouse_captured: bool,
    /// Aircraft to chase, if any (brackets with range and closing speed, or an edge arrow)
    pub target: Option<TargetInfo>,
}

/// Another aircraft the HUD designates
#[derive(Clone, Copy, Debug)]
pub struct TargetInfo {
    /// World position (render-interpolated)
    pub pos: Vec3,
    /// World velocity (m/s)
    pub vel: Vec3,
}

/// HUD phosphor green (slightly warm)
pub const GREEN: Color = Color::new(0.45, 1.0, 0.55, 1.0);
/// Warning colours
pub const RED: Color = Color::new(1.0, 0.24, 0.18, 1.0);
pub const AMBER: Color = Color::new(1.0, 0.7, 0.16, 1.0);
/// Instructor aim marker
pub const WARM_WHITE: Color = Color::new(1.0, 0.93, 0.8, 1.0);

/// Design-unit layout constants (relative to the HUD centre, y down)
mod layout {
    /// x of the speed (-) and altitude (+) tape spines
    pub const SPINE_X: f32 = 232.0;
    /// Half height of the vertical tapes
    pub const TAPE_HALF_H: f32 = 128.0;
    /// Readout boxes: inner edge distance from the spine, widths (speed: 4 digits,
    /// altitude: 5 digits)
    pub const BOX_IN: f32 = 13.0;
    pub const SPEED_BOX_W: f32 = 68.0;
    pub const ALT_BOX_W: f32 = 82.0;
    /// Heading tape: label row, tick base (the caret sits just below it), readout box centre
    /// (top placement; the bottom placement mirrors them)
    pub const HDG_LABEL_Y: f32 = -272.0;
    pub const HDG_BASE_Y: f32 = -251.0;
    pub const HDG_BOX_Y: f32 = -228.0;
    pub const HDG_HALF_W: f32 = 125.0;
    /// First readout row below / above the vertical tapes, and the row pitch
    pub const ROW0: f32 = 150.0;
    pub const ROW_DY: f32 = 19.0;
    /// Text sizes (cap height)
    pub const T_BOX: f32 = 16.0;
    pub const T_LABEL: f32 = 11.5;
    pub const T_DATA: f32 = 12.5;
    pub const T_SMALL: f32 = 11.0;
}

/// Per-frame HUD context: scale, centre, projection, ink
pub(crate) struct Hud<'a> {
    pub s: &'a HudState<'a>,
    pub a: &'a Aircraft,
    /// Logical px per design unit
    pub k: f32,
    /// HUD centre (screen px)
    pub c: Vec2,
    /// Heading tape at the top (external cameras) or the bottom (cockpit)
    pub hdg_top: bool,
    pub ink: Ink,
}

impl<'a> Hud<'a> {
    fn new(s: &'a HudState<'a>) -> Hud<'a> {
        let base = s.screen_w.min(s.screen_h) / 720.0;
        let k = base * if s.cockpit { 0.84 } else { 1.0 };
        let c = vec2(s.screen_w * 0.5, s.screen_h * 0.5);
        let w = (1.3 * k).max(1.0);
        let ink = Ink {
            core: Color::new(0.62, 1.0, 0.68, 1.0),
            glow: Color::new(GREEN.r * 0.8, GREEN.g, GREEN.b * 0.85, 0.2),
            width: w,
            glow_w: 3.6 * k.max(0.8),
            halo: 0.5,
            halo_w: w * 0.5 + 2.6 * k.max(0.8),
        };
        Hud { s, a: s.aircraft, k, c, hdg_top: !s.cockpit, ink }
    }

    /// Design coordinates -> screen
    pub fn at(&self, x: f32, y: f32) -> Vec2 {
        self.c + vec2(x, y) * self.k
    }

    /// Screen rectangle spanning two design-space corners
    pub fn rect(&self, x0: f32, y0: f32, x1: f32, y1: f32) -> Rect {
        let a = self.at(x0.min(x1), y0.min(y1));
        let b = self.at(x0.max(x1), y0.max(y1));
        Rect::new(a.x, a.y, b.x - a.x, b.y - a.y)
    }

    /// Clip-space position of a world direction (a point far along it from the eye)
    pub fn clip(&self, dir: Vec3) -> Vec4 {
        self.s.view_proj * (self.s.eye + dir * 1000.0).extend(1.0)
    }

    /// Screen position of a world direction, None when it is behind the camera
    pub fn project(&self, dir: Vec3) -> Option<Vec2> {
        let c = self.clip(dir);
        if c.w <= 1e-5 || !c.is_finite() {
            return None;
        }
        let n = vec2(c.x, c.y) / c.w;
        Some(vec2((n.x * 0.5 + 0.5) * self.s.screen_w, (1.0 - (n.y * 0.5 + 0.5)) * self.s.screen_h))
    }

    /// Field the projected symbols (ladder, FPM) are clipped to: between the tape spines,
    /// from the heading readout to just above the lower readout rows
    pub fn field(&self) -> Rect {
        use layout::*;
        let x = SPINE_X - 16.0;
        // cockpit: the bottom stops above the bank scale's lowest ticks
        if self.hdg_top { self.rect(-x, HDG_BOX_Y + 16.0, x, 206.0) } else { self.rect(-x, -206.0, x, 178.0) }
    }

    /// Square-wave blink: true for the first `duty` fraction of each period
    pub fn blink(&self, hz: f32, duty: f32) -> bool {
        (self.s.time * hz).fract() < duty
    }

    /// Flying the space interceptor (thrusters, flight assist)
    pub fn ship(&self) -> bool {
        self.a.params.thrusters.is_some()
    }

    /// 0 in the air .. 1 in space
    pub fn space(&self) -> f32 {
        skies_core::atmosphere::space_factor(self.a.tele.altitude)
    }
}

pub(crate) fn smoothstep(e0: f32, e1: f32, x: f32) -> f32 {
    let t = ((x - e0) / (e1 - e0)).clamp(0.0, 1.0);
    t * t * (3.0 - 2.0 * t)
}

pub fn draw(s: &HudState) {
    // test hook: fake values on a clone of the aircraft
    let demo = demo::apply(s);
    let st;
    let s = match &demo {
        Some(d) => {
            st = HudState {
                aircraft: &d.ac,
                view_proj: d.view_proj,
                instructor: d.instructor,
                limiter: d.limiter,
                aim_dir: d.aim_dir,
                show_help: d.show_help,
                paused: d.paused,
                mouse_captured: d.mouse_captured,
                target: d.target,
                ..*s
            };
            &st
        }
        None => s,
    };
    let a = s.aircraft;
    let mut p = Painter::new();
    let mut h = Hud::new(s);
    if a.crashed.is_some() {
        h.ink = h.ink.fade(0.3);
    }

    // ------------------------------------------------------------- green symbology
    ladder::draw(&h, &mut p);
    tapes::speed(&h, &mut p);
    tapes::altitude(&h, &mut p);
    tapes::heading(&h, &mut p);
    if s.cockpit {
        ladder::bank_scale(&h, &mut p);
    }
    readouts::draw(&h, &mut p);
    ladder::markers(&h, &mut p);
    if let (Some(t), None) = (&s.target, &a.crashed) {
        target::draw(&h, &mut p, t);
    }
    p.flush();
    if a.crashed.is_none() {
        readouts::warnings(&h, &mut p);
        p.flush();
    }

    // ------------------------------------------------------------- overlays
    overlay::vision(&h, &mut p);
    p.flush();
    match a.crashed {
        Some(info) => overlay::crash(&h, &mut p, &info),
        None => overlay::crash_reset(),
    }
    if s.instructor && !s.mouse_captured && !s.paused && a.crashed.is_none() {
        overlay::capture_hint(&h, &mut p);
    }
    if s.paused {
        overlay::paused(&h, &mut p);
    }
    if s.show_help {
        overlay::help(&h, &mut p);
    } else {
        overlay::hint(&h, &mut p);
    }
    p.flush();
}
