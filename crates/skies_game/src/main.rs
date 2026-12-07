//! Cozy Skies: flying a fighter jet over a procedural valley (proof of concept).
// no console window next to the game in release builds on Windows
#![cfg_attr(all(windows, not(debug_assertions)), windows_subsystem = "windows")]
mod audio;
mod camera;
mod fx;
mod hud;
mod input;
mod models;
mod render;
mod scene;

use camera::{Aim, CamInput, CamMode, FlightCam};
use input::Input;
use macroquad::prelude::*;
use models::jet::{JetModel, JetPose};
use render::gpu::Gpu;
use scene::Scene;
use skies_core::aero::smoothstep;
use skies_core::control::{ControlMode, FlightControl};
use skies_core::params::AircraftParams;
use skies_core::sim::{Spawn, World};
use skies_core::terrain::Terrain;
use std::sync::Arc;

fn window_conf() -> Conf {
    let (w, h) = std::env::var("SKIES_WINDOW").ok().and_then(|v| v.split_once('x').and_then(|(a, b)| Some((a.parse().ok()?, b.parse().ok()?)))).unwrap_or((1280, 720));
    Conf {
        window_title: "Cozy Skies".to_owned(),
        window_width: w,
        window_height: h,
        high_dpi: true,
        sample_count: 4,
        window_resizable: true,
        ..Default::default()
    }
}

/// Environment test hooks (headless screenshots, scripted starts)
struct Hooks {
    /// Simulation times (s) at which to save a screenshot
    shots: Vec<f32>,
    shot_dir: String,
    exit_after: Option<f32>,
    /// Fixed frame step (s) so screenshots are deterministic under a slow software renderer
    fixed_dt: Option<f32>,
    cam: Option<CamMode>,
    spawn: Spawn,
    /// Scripted pilot for tests and screenshots: "takeoff", "turn" (takeoff, then a hard
    /// turn), "pattern" (takeoff, circuit, landing approach)
    auto: Option<String>,
    /// Start in manual mode
    manual: bool,
}

impl Hooks {
    fn from_env() -> Hooks {
        let get = |k: &str| std::env::var(k).ok().filter(|s| !s.is_empty());
        let cam = get("SKIES_CAM").and_then(|s| {
            if s == "cockpit" {
                Some(CamMode::Cockpit)
            } else if s == "chase" {
                Some(CamMode::Chase)
            } else if let Some(rest) = s.strip_prefix("fixed:") {
                // fixed:ex,ey,ez,tx,ty,tz (world eye and look-at target)
                let v: Vec<f32> = rest.split(',').filter_map(|x| x.parse().ok()).collect();
                (v.len() == 6).then(|| CamMode::Fixed { eye: Vec3::new(v[0], v[1], v[2]), target: Vec3::new(v[3], v[4], v[5]) })
            } else if let Some(rest) = s.strip_prefix("orbit:") {
                let v: Vec<f32> = rest.split(',').filter_map(|x| x.parse().ok()).collect();
                Some(CamMode::Orbit { yaw: *v.first().unwrap_or(&30.0), pitch: *v.get(1).unwrap_or(&15.0), dist: *v.get(2).unwrap_or(&25.0) })
            } else {
                None
            }
        });
        let spawn = match get("SKIES_SPAWN").as_deref() {
            Some("air") => Spawn::Air { dist: 6000.0, height: 600.0, speed: 160.0 },
            Some("approach") => Spawn::Air { dist: 5000.0, height: 280.0, speed: 85.0 },
            Some("runway27") => Spawn::Runway(1),
            _ => Spawn::Runway(0),
        };
        Hooks {
            shots: get("SKIES_SHOTS").map(|s| s.split(',').filter_map(|v| v.parse().ok()).collect()).unwrap_or_default(),
            shot_dir: get("SKIES_SHOT_DIR").unwrap_or_else(|| ".".into()),
            exit_after: get("SKIES_EXIT_AFTER").and_then(|v| v.parse().ok()),
            fixed_dt: get("SKIES_FIXED_DT").and_then(|v| v.parse().ok()),
            cam,
            spawn,
            auto: get("SKIES_AUTO"),
            manual: get("SKIES_MANUAL").is_some(),
        }
    }
}

/// State of the scripted pilot between frames
#[derive(Default)]
struct AutoState {
    at: skies_core::traffic::AutoThrottle,
    touched: bool,
    nose_down: bool,
}

/// Scripted approach and landing on runway 09 (start with SKIES_SPAWN=approach): aim at a
/// point 320 m past the threshold, flare below 12 m by aiming the flight path shallower,
/// then keep the aim level along the runway and brake once the nose wheel is down
fn auto_land(w: &World, c: &mut skies_core::aircraft::ControlInputs, ap: &mut AutoState, dt: f32) -> Vec3 {
    let a = &w.aircraft;
    let rw = &w.terrain.airfield.runway;
    let h = rw.heading_deg.to_radians();
    let along = Vec3::new(h.sin(), 0.0, -h.cos());
    c.gear_down = true;
    c.flaps = 2;
    if a.wheels.iter().any(|w| w.contact) {
        ap.touched = true;
    }
    if !ap.touched {
        let ra = a.tele.radar_alt;
        let aim = rw.threshold(0) + rw.dir() * 320.0;
        let mut d = (aim - a.pos).normalize();
        if ra < 12.0 {
            let v = a.vel.length().max(30.0);
            let fpa = ((-0.7 - 0.16 * ra) / v).asin();
            d = along * fpa.cos() + Vec3::Y * fpa.sin();
            c.throttle = if ra < 2.0 { 0.0 } else { ap.at.update(a, (285.0 - 25.0 * (1.0 - ra / 12.0)) / 3.6, dt) };
        } else {
            c.throttle = ap.at.update(a, 285.0 / 3.6, dt);
        }
        let (_, side) = rw.local(a.pos);
        return (d - rw.right() * (side * 0.004).clamp(-0.05, 0.05)).normalize();
    }
    c.throttle = 0.0;
    if a.wheels[0].contact {
        ap.nose_down = true;
    }
    c.wheel_brake = if ap.nose_down { 1.0 } else { 0.0 };
    c.airbrake = true;
    let (_, side) = rw.local(a.pos);
    (along - rw.right() * (side * 0.02).clamp(-0.2, 0.2)).normalize()
}

/// The scripted test pilot: flies through the same inputs as the player (levers and the
/// instructor's aim). Returns the aim direction to use.
fn auto_pilot(kind: &str, w: &World, inp: &mut Input, ap: &mut AutoState, dt: f32) -> Vec3 {
    let a = &w.aircraft;
    let tl = &a.tele;
    let c = &mut inp.pilot;
    let hdg = w.terrain.airfield.runway.heading_deg.to_radians();
    let dir_at = |hdg: f32, el_deg: f32| {
        let e = el_deg.to_radians();
        Vec3::new(hdg.sin() * e.cos(), e.sin(), -hdg.cos() * e.cos())
    };
    c.wheel_brake = 0.0;
    c.airbrake = false;
    if kind == "land" {
        return auto_land(w, c, ap, dt);
    }
    let agl = tl.radar_alt;
    let airborne = !tl.on_ground;
    if !airborne && tl.ias * 3.6 < 250.0 && agl < 3.0 && kind != "dive" {
        c.throttle = 1.0;
        c.afterburner = true;
        return dir_at(hdg, 0.0);
    }
    if airborne && agl > 12.0 {
        c.gear_down = false;
    }
    if agl > 150.0 {
        c.flaps = 0;
    }
    let climb_done = a.pos.y > w.terrain.airfield.elevation + 500.0;
    match kind {
        "chase" if airborne => {
            // lead pursuit of the first traffic aircraft
            let Some(tr) = w.traffic.first() else { return dir_at(hdg, 0.0) };
            let t = &tr.aircraft;
            let d = t.pos - a.pos;
            let dist = d.length();
            let lead = dist / 400.0;
            // close in at up to +250 km/h, then sit 300 m behind
            let want = t.tele.ias + ((dist - 300.0) * 0.08).clamp(-25.0, 70.0);
            let err = want - tl.ias;
            c.throttle = (0.75 + err * 0.03).clamp(0.0, 1.0);
            c.afterburner = err > 25.0;
            let mut aim = (t.pos + t.vel * lead - a.pos).normalize();
            // keep clear of the ground
            if agl < 300.0 {
                aim = (aim + Vec3::Y * (300.0 - agl) * 0.004).normalize();
            }
            aim
        }
        "boom" => {
            // climb high, then accelerate on full afterburner through Mach 1 in a shallow dive
            c.throttle = 1.0;
            c.afterburner = true;
            if a.pos.y < w.terrain.airfield.elevation + 3500.0 && !ap.nose_down {
                dir_at(hdg, 25.0)
            } else {
                ap.nose_down = true;
                dir_at(hdg, -4.0)
            }
        }
        "dive" => {
            c.throttle = 0.6;
            c.afterburner = false;
            dir_at(hdg, -35.0)
        }
        "turn" if climb_done || w.time > 40.0 => {
            // a sustained max-performance level turn to the right: aim 70 degrees right of the
            // current flight path
            c.afterburner = true;
            c.throttle = 1.0;
            let v = a.vel;
            let h = v.x.atan2(-v.z) + 70f32.to_radians();
            dir_at(h, 0.0)
        }
        _ => {
            if agl > 300.0 {
                c.afterburner = false;
                c.throttle = 0.9;
                dir_at(hdg, 3.0)
            } else {
                dir_at(hdg, 11.0)
            }
        }
    }
}

#[macroquad::main(window_conf)]
async fn main() {
    let hooks = Hooks::from_env();
    let seed: u32 = std::env::var("SKIES_SEED").ok().and_then(|v| v.parse().ok()).unwrap_or(7);
    let terrain = Arc::new(Terrain::generate(seed));
    let params = AircraftParams::default();
    let mut world = World::new(terrain.clone(), params.clone(), hooks.spawn);
    // a second aircraft flying a loop around the valley, to chase (SKIES_TRAFFIC=0: none)
    if std::env::var("SKIES_TRAFFIC").map_or(true, |v| v != "0") {
        world.traffic.push(skies_core::traffic::Traffic::circuit(&terrain, params.clone(), 4500.0, 700.0));
    }
    let mut input = Input::new(world.aircraft.controls);
    let mut fc = FlightControl::default();
    if hooks.manual {
        fc.mode = ControlMode::Manual;
    }
    fc.reset(&world.aircraft);
    let mut aim = Aim::new(flight_path(&world.aircraft));
    let mut gpu = Gpu::new();
    let mut scene = Scene::build(&terrain, &mut gpu);
    let jet = JetModel::new(&mut gpu, &params);
    let mut fx = fx::Fx::new();
    let mut cam = FlightCam::new();
    if let Some(m) = hooks.cam {
        cam.mode = m;
    }
    audio::init();
    // capture the mouse for the instructor right away (not in scripted / headless runs)
    let scripted = hooks.fixed_dt.is_some() || hooks.auto.is_some();
    if !scripted {
        input.grab(true);
    }
    let mut sim_time = 0.0f32;
    let mut shot_i = 0usize;
    let mut paused = false;
    let mut show_help = false;
    let mut prev_eye: Option<Vec3> = None;
    let mut auto_state = AutoState::default();
    loop {
        let dt = hooks.fixed_dt.unwrap_or_else(get_frame_time).min(0.1);
        let instructor = fc.mode == ControlMode::Instructor;
        let act = input.update(dt, instructor);
        if act.toggle_pause {
            paused = !paused;
            // free the mouse while paused, take it back after
            if !scripted {
                input.grab(!paused);
            }
        }
        if act.toggle_help {
            show_help = !show_help;
        }
        if act.toggle_limiter {
            fc.lim.enabled = !fc.lim.enabled;
        }
        if act.camera {
            cam.cycle();
        }
        if act.toggle_mode {
            fc.mode = if instructor { ControlMode::Manual } else { ControlMode::Instructor };
            fc.reset(&world.aircraft);
            aim = Aim::new(flight_path(&world.aircraft));
            // manual mode starts trimmed where the instructor left the stick
            if fc.mode == ControlMode::Manual {
                input.pilot.pitch_trim = (world.aircraft.controls.pitch + world.aircraft.controls.pitch_trim).clamp(-1.0, 1.0);
            } else {
                input.pilot.pitch_trim = 0.0;
            }
        }
        if act.trim && fc.mode == ControlMode::Manual {
            input.pilot.pitch_trim = (input.pilot.pitch_trim + input.pilot.pitch).clamp(-1.0, 1.0);
        }
        if act.reset {
            world.reset(world.spawn);
            input.reset(world.aircraft.controls);
            fc.reset(&world.aircraft);
            aim = Aim::new(flight_path(&world.aircraft));
            fx.clear();
            cam.snap();
            paused = false;
        }
        let instructor = fc.mode == ControlMode::Instructor;

        // ------------------------------------------------------------------ aim
        let crashed = world.aircraft.crashed.is_some();
        if let Some(kind) = hooks.auto.as_deref() {
            if !crashed {
                aim = Aim::new(auto_pilot(kind, &world, &mut input, &mut auto_state, dt));
            }
        } else if !paused {
            aim.turn(act.aim);
            // the aim follows the flight path while the stick flies (or nobody does)
            if !instructor || fc.overriding || act.stick_active || crashed {
                aim.follow(flight_path(&world.aircraft), 5.0, dt);
            }
            aim.level(dt);
        }
        let aim_dir = aim.dir();

        // ------------------------------------------------------------------ simulate
        let step_dt = if paused { 0.0 } else { dt };
        let pilot = input.pilot;
        let alpha = world.update_with(step_dt, |a, sdt| fc.controls(a, &pilot, aim_dir, sdt));
        let events = world.take_events();
        sim_time += step_dt;
        fx.update(&world.aircraft, &events, step_dt);
        let (pos, rot) = world.render_pose(alpha);
        let a = &world.aircraft;
        let tl = &a.tele;
        let shake = (smoothstep(5.0, 9.5, tl.nz.abs()) * 0.7)
            .max(tl.stall * smoothstep(40.0, 110.0, tl.tas) * 0.8)
            .max(if tl.on_ground { smoothstep(15.0, 90.0, tl.tas) * 0.18 } else { 0.0 })
            .max(fx.impact);
        cam.update(&CamInput {
            pos,
            rot,
            vel: a.vel,
            eye_local: params.eye,
            aim: (instructor && !crashed).then_some(aim.rot),
            look: act.look,
            free_look: act.free_look,
            shake: if paused { 0.0 } else { shake },
            crashed,
            terrain: &terrain,
            time: sim_time,
            dt: step_dt.max(if paused { dt } else { 0.0 }),
        });

        // ------------------------------------------------------------------ 3D
        let dpi = screen_dpi_scale();
        let (sw, sh) = (screen_width(), screen_height());
        let view = cam.view(sw / sh);
        scene.update(&mut gpu, &terrain, dt, view.eye);
        let mut env = scene.env;
        env.time = sim_time;
        let model = Mat4::from_rotation_translation(rot, pos);
        let pose = JetPose::from_aircraft(a, sim_time);
        let cockpit = cam.mode == CamMode::Cockpit;
        let others: Vec<(Mat4, JetPose)> = world
            .traffic
            .iter()
            .filter(|t| t.aircraft.pos.distance(view.eye) < 25_000.0)
            .map(|t| {
                let (p, r) = t.render_pose(alpha);
                (Mat4::from_rotation_translation(r, p), JetPose::from_aircraft(&t.aircraft, sim_time))
            })
            .collect();
        let shadows = gpu.begin_frame(render::quality());
        if shadows && let Some(light) = gpu.begin_shadow(pos, &env) {
            scene.draw_shadow_casters(&mut gpu, &light);
            jet.draw(&mut gpu, &light, &env, model, &pose, false);
            for (m, p) in &others {
                jet.draw(&mut gpu, &light, &env, *m, p, false);
            }
            gpu.end_shadow();
        }
        gpu.begin_scene(0, 0, (sw * dpi) as i32, (sh * dpi) as i32);
        scene.draw_opaque(&mut gpu, &view);
        jet.draw(&mut gpu, &view, &env, model, &pose, cockpit);
        for (m, p) in &others {
            jet.draw(&mut gpu, &view, &env, *m, p, false);
        }
        // transparent: the clouds (far), then smoke, fire and vapour (near)
        scene.draw_alpha(&mut gpu, &view);
        // canopy glass and afterburner flames
        jet.draw_alpha(&mut gpu, &view, &env, model, &pose, cockpit);
        for (m, p) in &others {
            jet.draw_alpha(&mut gpu, &view, &env, *m, p, false);
        }
        let cam_rot = camera::look_rot(cam.target - cam.eye, cam.up);
        fx.draw(&mut gpu, &view, &env, cam_rot);
        gpu.end_scene();
        gpu.finish_frame(&scene.grade, sim_time);

        // ------------------------------------------------------------------ 2D
        hud::draw(&hud::HudState {
            aircraft: a,
            view_proj: view.view_proj,
            eye: view.eye,
            screen_w: sw,
            screen_h: sh,
            cockpit,
            instructor,
            limiter: fc.lim.enabled,
            aim_dir: instructor.then_some(aim_dir),
            time: sim_time,
            show_help,
            paused,
            mouse_captured: input.grabbed || scripted,
            target: world.traffic.first().map(|t| {
                let (p, _) = t.render_pose(alpha);
                hud::TargetInfo { pos: p, vel: t.aircraft.vel }
            }),
        });
        // closing speed between the aircraft and the listener (Doppler): + = approaching
        let cam_vel = match prev_eye {
            Some(p) if step_dt > 0.0 => (view.eye - p) / step_dt,
            _ => a.vel,
        };
        prev_eye = Some(view.eye);
        let to_cam = (view.eye - pos).normalize_or_zero();
        let closing = (a.vel - cam_vel).dot(to_cam);
        audio::frame(&audio::AudioInput {
            aircraft: a,
            events: &events,
            cockpit,
            cam_distance: view.eye.distance(pos),
            closing_speed: if closing.is_finite() { closing.clamp(-400.0, 400.0) } else { 0.0 },
            paused,
            dt,
        });

        if shot_i < hooks.shots.len() && sim_time >= hooks.shots[shot_i] {
            let img = get_screen_data();
            let path = format!("{}/shot_{:02}_{:.0}s.png", hooks.shot_dir, shot_i, hooks.shots[shot_i]);
            img.export_png(&path);
            println!("saved {path}  ias {:.0} km/h  M {:.2}  alt {:.0} m  agl {:.0}  nz {:.1}  pitch {:.1}  bank {:.1}  crashed {}", tl.ias * 3.6, tl.mach, a.pos.y, tl.radar_alt, tl.nz, tl.pitch, tl.bank, crashed);
            shot_i += 1;
        }
        if hooks.exit_after.is_some_and(|t| sim_time >= t) {
            break;
        }
        next_frame().await;
    }
    audio::shutdown();
}

/// Where the aircraft is going: its velocity when moving, else its nose (level)
fn flight_path(a: &skies_core::aircraft::Aircraft) -> Vec3 {
    if a.tele.tas > 20.0 {
        a.vel.normalize()
    } else {
        let f = a.forward();
        Vec3::new(f.x, 0.0, f.z).normalize_or(Vec3::NEG_Z)
    }
}
