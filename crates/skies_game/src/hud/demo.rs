//! `SKIES_HUD_DEMO=<name>[,<name>...]`: fakes selected values on a clone of the aircraft so
//! every HUD state can be screenshotted headless. Names:
//! `stall`, `pullup`, `overg`, `gearwarn` (warnings); `grey` (grey-out tunnel), `gloc`
//! (grey 0.9), `blackout` (G-LOC), `redout`; `crash`, `hard`, `water` (crash overlay);
//! `bank` (60 deg right bank, 10 deg pitch: the view is rotated to match), `inverted`,
//! `vertical` (88 deg nose up), `dive` (70 deg down, 30 left bank); `instr` (aim
//! 8 deg right / up), `instrback` (aim behind: edge arrow), `manual` (MAN, LIM OFF);
//! `help`, `paused`, `nocapture` (instructor without a captured mouse); `transit` (gear moving), `config` (flaps 2, speed brake), `ab` (afterburner),
//! `mach` (M 0.93); `target` (traffic 2.4 km ahead, slightly right, closing), `targetnear`
//! (350 m ahead), `targetside` (90 deg right: edge arrow), `targetbehind` (behind, left).
use super::HudState;
use macroquad::prelude::*;
use skies_core::aircraft::{Aircraft, CrashInfo, CrashKind};
use std::sync::OnceLock;

pub(super) struct Demo {
    pub ac: Aircraft,
    pub view_proj: Mat4,
    eye: Vec3,
    pub instructor: bool,
    pub limiter: bool,
    pub aim_dir: Option<Vec3>,
    pub show_help: bool,
    pub paused: bool,
    pub mouse_captured: bool,
    pub target: Option<super::TargetInfo>,
}

fn names() -> &'static [String] {
    static NAMES: OnceLock<Vec<String>> = OnceLock::new();
    NAMES.get_or_init(|| std::env::var("SKIES_HUD_DEMO").map(|v| v.split(',').map(|s| s.trim().to_lowercase()).filter(|s| !s.is_empty()).collect()).unwrap_or_default())
}

/// Recompute the attitude part of the telemetry from `rot` / `vel` (as the core does)
fn attitude_telemetry(a: &mut Aircraft) {
    let (fwd, right, up) = (a.forward(), a.right(), a.up());
    let t = &mut a.tele;
    t.heading = fwd.x.atan2(-fwd.z).to_degrees().rem_euclid(360.0);
    t.pitch = fwd.y.clamp(-1.0, 1.0).asin().to_degrees();
    t.bank = (-right.y).atan2(up.y).to_degrees();
    let sp = a.vel.length();
    t.fpa = if sp > 1.0 { (a.vel.y / sp).clamp(-1.0, 1.0).asin().to_degrees() } else { 0.0 };
    t.track = if sp > 1.0 { a.vel.x.atan2(-a.vel.z).to_degrees().rem_euclid(360.0) } else { t.heading };
    t.vertical_speed = a.vel.y;
}

/// Put the aircraft in a new attitude (keeping its body-relative velocity) and rotate the
/// camera with it, as a cockpit camera would follow
fn set_attitude(d: &mut Demo, rot: Quat) {
    let old = d.ac.rot;
    let delta = rot * old.inverse();
    d.ac.vel = delta * d.ac.vel;
    d.ac.rot = rot;
    // a world direction e is seen as the camera saw old * rot^-1 * e before (rotating about
    // the eye, as the HUD projects points at eye + dir * 1000)
    d.view_proj = d.view_proj * Mat4::from_translation(d.eye) * Mat4::from_quat(old * rot.inverse()) * Mat4::from_translation(-d.eye);
    attitude_telemetry(&mut d.ac);
}

/// Pitch / bank (deg, + = nose up / right wing down) at the current heading
fn attitude(d: &mut Demo, pitch: f32, bank: f32) {
    let rot = Quat::from_rotation_y(-d.ac.tele.heading.to_radians()) * Quat::from_rotation_x(pitch.to_radians()) * Quat::from_rotation_z(-bank.to_radians());
    set_attitude(d, rot);
}

fn crash(d: &mut Demo, kind: CrashKind, speed: f32, sink: f32) {
    let fwd = d.ac.forward();
    let flat = vec3(fwd.x, 0.0, fwd.z).normalize_or(Vec3::NEG_Z);
    d.ac.crashed = Some(CrashInfo { kind, pos: d.ac.pos, vel: flat * speed - Vec3::Y * sink });
    d.ac.vel = Vec3::ZERO;
}

/// A traffic aircraft at `range` (m), `bearing` / `elev` (deg) from the nose's heading, flying
/// level along the player's heading at `speed` (m/s)
fn target_at(a: &Aircraft, range: f32, bearing: f32, elev: f32, speed: f32) -> super::TargetInfo {
    let fwd = a.forward();
    let hdg = fwd.x.atan2(-fwd.z) + bearing.to_radians();
    let e = elev.to_radians();
    let dir = vec3(hdg.sin() * e.cos(), e.sin(), -hdg.cos() * e.cos());
    let flat = vec3(fwd.x, 0.0, fwd.z).normalize_or(Vec3::NEG_Z);
    super::TargetInfo { pos: a.pos + dir * range, vel: flat * speed }
}

pub(super) fn apply(s: &HudState) -> Option<Demo> {
    let names = names();
    if names.is_empty() {
        return None;
    }
    let mut d = Demo { ac: s.aircraft.clone(), view_proj: s.view_proj, eye: s.eye, instructor: s.instructor, limiter: s.limiter, aim_dir: s.aim_dir, show_help: s.show_help, paused: s.paused, mouse_captured: s.mouse_captured, target: s.target };
    for n in names {
        let a = &mut d.ac;
        match n.as_str() {
            "stall" => {
                a.tele.stall_warning = 1.0;
                a.tele.alpha = 17.5f32.to_radians();
                a.tele.ias = 52.0;
                a.tele.on_ground = false;
            }
            "pullup" => {
                a.tele.vertical_speed = -48.0;
                a.tele.radar_alt = 190.0;
                a.tele.on_ground = false;
                a.surfaces.gear = 0.0;
            }
            "overg" => {
                a.tele.nz_smooth = 9.4;
                a.tele.nz_max = 9.6;
                a.pilot.grey = 0.3;
            }
            "gearwarn" => {
                a.tele.ias = 72.0;
                a.tele.radar_alt = 120.0;
                a.tele.vertical_speed = -4.0;
                a.tele.on_ground = false;
                a.surfaces.gear = 0.0;
                a.controls.gear_down = false;
            }
            "grey" => a.pilot.grey = 0.5,
            "gloc" => a.pilot.grey = 0.9,
            "blackout" => {
                a.pilot.grey = 1.0;
                a.pilot.gloc = 2.0;
            }
            "redout" => a.pilot.red = 0.7,
            "crash" => crash(&mut d, CrashKind::GroundImpact, 86.0, 14.0),
            "hard" => crash(&mut d, CrashKind::HardLanding, 72.0, 6.5),
            "water" => crash(&mut d, CrashKind::Water, 140.0, 20.0),
            "bank" => attitude(&mut d, 10.0, 60.0),
            "inverted" => attitude(&mut d, -4.0, 180.0),
            "vertical" => attitude(&mut d, 88.0, 20.0),
            "dive" => attitude(&mut d, -70.0, -30.0),
            "instr" | "instrback" => {
                d.instructor = true;
                let (fwd, right, up) = (a.forward(), a.right(), a.up());
                d.aim_dir = Some(if n == "instr" {
                    let r = 8f32.to_radians();
                    (fwd + right * r.tan() + up * r.tan()).normalize()
                } else {
                    (-fwd * 0.6 + right * 0.8 - up * 0.2).normalize()
                });
            }
            "manual" => {
                d.instructor = false;
                d.limiter = false;
            }
            "target" => d.target = Some(target_at(a, 2400.0, 9.0, 1.5, 120.0)),
            "targetnear" => d.target = Some(target_at(a, 350.0, -4.0, 1.0, 140.0)),
            "targetside" => d.target = Some(target_at(a, 4200.0, 90.0, 2.0, 180.0)),
            "targetbehind" => d.target = Some(target_at(a, 6800.0, -150.0, -3.0, 190.0)),
            "help" => d.show_help = true,
            "paused" => d.paused = true,
            "nocapture" => {
                d.instructor = true;
                d.mouse_captured = false;
            }
            "transit" => {
                a.surfaces.gear = 0.5;
                a.controls.gear_down = true;
            }
            "config" => {
                a.controls.flaps = 2;
                a.surfaces.airbrake = 1.0;
                a.controls.airbrake = true;
            }
            "ab" => {
                a.controls.throttle = 1.0;
                a.controls.afterburner = true;
                a.engine.ab = 1.0;
                a.engine.spool = 1.0;
            }
            "mach" => {
                a.tele.mach = 0.93;
                a.tele.ias = 290.0;
            }
            _ => {}
        }
    }
    Some(d)
}
