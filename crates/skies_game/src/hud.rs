//! Fighter HUD and screen overlays. PLACEHOLDER (debug text) until the real HUD lands.
use macroquad::prelude::*;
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
}

pub fn draw(s: &HudState) {
    let a = s.aircraft;
    let t = &a.tele;
    let txt = format!(
        "IAS {:4.0} km/h  ALT {:5.0} m  AoA {:5.1}  G {:4.1}  THR {:3.0}% {}  GEAR {}  FLAPS {}  {}",
        t.ias * 3.6,
        t.altitude,
        t.alpha.to_degrees(),
        t.nz_smooth,
        a.controls.throttle * 100.0,
        if a.engine.ab > 0.0 { "AB" } else { "  " },
        if a.gear_locked_down() { "DN" } else { "UP" },
        a.controls.flaps,
        if a.crashed.is_some() { "CRASHED (R)" } else { "" }
    );
    draw_text(&txt, 12.0, 24.0, 22.0, WHITE);
}
