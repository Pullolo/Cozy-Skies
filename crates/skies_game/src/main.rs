//! Cozy Skies: flying a fighter jet over a procedural valley (proof of concept).
mod audio;
mod camera;
mod hud;
mod models;
mod render;
mod scene;

use camera::{CamMode, FlightCam};
use macroquad::prelude::*;
use models::jet::{JetModel, JetPose};
use render::gpu::Gpu;
use scene::Scene;
use skies_core::aircraft::ControlInputs;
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
        }
    }
}

/// Simple keyboard controls (the full input layer comes later)
fn keyboard_controls(c: &mut ControlInputs, dt: f32) {
    let axis = |neg: KeyCode, pos: KeyCode| (is_key_down(pos) as i32 - is_key_down(neg) as i32) as f32;
    if is_key_down(KeyCode::W) {
        c.throttle = (c.throttle + dt * 0.6).min(1.0);
    }
    if is_key_down(KeyCode::S) {
        c.throttle = (c.throttle - dt * 0.6).max(0.0);
    }
    c.afterburner = is_key_down(KeyCode::LeftShift) && c.throttle > 0.99;
    c.pitch = axis(KeyCode::Up, KeyCode::Down);
    c.roll = axis(KeyCode::Left, KeyCode::Right);
    c.yaw = axis(KeyCode::A, KeyCode::D);
    c.nose_steer = c.yaw;
    if is_key_pressed(KeyCode::G) {
        c.gear_down = !c.gear_down;
    }
    if is_key_pressed(KeyCode::F) {
        c.flaps = (c.flaps + 1) % 3;
    }
    c.wheel_brake = if is_key_down(KeyCode::B) { 1.0 } else { 0.0 };
    c.airbrake = is_key_down(KeyCode::B);
}

#[macroquad::main(window_conf)]
async fn main() {
    let hooks = Hooks::from_env();
    let seed: u32 = std::env::var("SKIES_SEED").ok().and_then(|v| v.parse().ok()).unwrap_or(7);
    let terrain = Arc::new(Terrain::generate(seed));
    let params = AircraftParams::default();
    let mut world = World::new(terrain.clone(), params.clone(), hooks.spawn);
    let mut controls = world.aircraft.controls;
    let mut gpu = Gpu::new();
    let mut scene = Scene::build(&terrain, &mut gpu);
    let jet = JetModel::new(&mut gpu, &params);
    let mut cam = FlightCam::new();
    if let Some(m) = hooks.cam {
        cam.mode = m;
    }
    audio::init();
    let mut sim_time = 0.0f32;
    let mut shot_i = 0usize;
    loop {
        let dt = hooks.fixed_dt.unwrap_or_else(get_frame_time).min(0.1);
        keyboard_controls(&mut controls, dt);
        if is_key_pressed(KeyCode::R) {
            world.reset(world.spawn);
            controls = world.aircraft.controls;
            cam.snap();
        }
        if is_key_pressed(KeyCode::C) {
            cam.mode = match cam.mode {
                CamMode::Chase => CamMode::Cockpit,
                _ => CamMode::Chase,
            };
        }
        let alpha = world.update(dt, &controls);
        let events = world.take_events();
        sim_time += dt;
        let (pos, rot) = world.render_pose(alpha);
        cam.update(pos, rot, params.eye, &terrain, dt);

        // ------------------------------------------------------------------ 3D
        let dpi = screen_dpi_scale();
        let (sw, sh) = (screen_width(), screen_height());
        let view = cam.view(sw / sh);
        scene.update(&mut gpu, &terrain, dt, view.eye);
        let mut env = scene.env;
        env.time = sim_time;
        let model = Mat4::from_rotation_translation(rot, pos);
        let pose = JetPose::from_aircraft(&world.aircraft, sim_time);
        let cockpit = cam.mode == CamMode::Cockpit;
        let shadows = gpu.begin_frame(render::quality());
        if shadows {
            if let Some(light) = gpu.begin_shadow(pos, &env) {
                scene.draw_shadow_casters(&mut gpu, &light);
                jet.draw(&mut gpu, &light, &env, model, &pose, false);
                gpu.end_shadow();
            }
        }
        gpu.begin_scene(0, 0, (sw * dpi) as i32, (sh * dpi) as i32);
        scene.draw_opaque(&mut gpu, &view);
        jet.draw(&mut gpu, &view, &env, model, &pose, cockpit);
        scene.draw_alpha(&mut gpu, &view);
        gpu.end_scene();
        gpu.finish_frame(&scene.grade, sim_time);

        // ------------------------------------------------------------------ 2D
        hud::draw(&hud::HudState {
            aircraft: &world.aircraft,
            view_proj: view.view_proj,
            eye: view.eye,
            screen_w: sw,
            screen_h: sh,
            cockpit,
            instructor: false,
            limiter: true,
            aim_dir: None,
            time: sim_time,
            show_help: false,
        });
        audio::frame(&audio::AudioInput {
            aircraft: &world.aircraft,
            events: &events,
            cockpit,
            cam_distance: view.eye.distance(pos),
            closing_speed: 0.0,
            paused: false,
            dt,
        });

        if shot_i < hooks.shots.len() && sim_time >= hooks.shots[shot_i] {
            let img = get_screen_data();
            let path = format!("{}/shot_{:02}_{:.0}s.png", hooks.shot_dir, shot_i, hooks.shots[shot_i]);
            img.export_png(&path);
            println!("saved {path}");
            shot_i += 1;
        }
        if hooks.exit_after.is_some_and(|t| sim_time >= t) {
            break;
        }
        next_frame().await;
    }
}
