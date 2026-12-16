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
mod space;

use camera::{Aim, CamInput, CamMode, FlightCam};
use input::Input;
use macroquad::prelude::*;
use models::jet::{JetModel, JetPose};
use models::ship::{ShipModel, ShipPose};
use render::gpu::Gpu;
use scene::Scene;
use skies_core::aero::smoothstep;
use skies_core::control::{ControlMode, FlightControl};
use skies_core::params::AircraftParams;
use skies_core::planet::{self, Rebase};
use skies_core::ship::ShipControl;
use skies_core::sim::{Spawn, World};
use skies_core::terrain::Terrain;
use skies_core::universe::{Place, Target};
use space::activity::Nav;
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
    /// Start in the space interceptor (SKIES_SHIP=1)
    ship: bool,
    /// SKIES_SPAWN was given (else each craft starts where it belongs)
    spawn_set: bool,
    /// Start at a target (hyperjump arrival): SKIES_GOTO=galaxy,system,planet[,poi | ,bh]
    goto: Option<Target>,
    /// Course set at the start (same format): SKIES_COURSE
    course: Option<Target>,
    /// Open the star map at the start: SKIES_MAP=universe | galaxy | system | log
    map: Option<String>,
    /// Hold the jump key from this time (s): SKIES_JUMP_AT
    jump_at: Option<f32>,
}

/// "g,s,p" (planet), "g,s,p,i" (point of interest), "g,s,bh" (black hole), "g,s" (system)
fn parse_target(v: &str) -> Option<Target> {
    let parts: Vec<&str> = v.split(',').map(str::trim).collect();
    let n = |i: usize| parts.get(i).and_then(|x| x.parse::<usize>().ok());
    let (galaxy, system) = (n(0)?, n(1)?);
    let place = match (parts.get(2), n(2), n(3)) {
        (Some(&"bh"), _, _) => Place::BlackHole,
        (_, Some(p), Some(i)) => Place::Poi(p, i),
        (_, Some(p), None) => Place::Planet(p),
        _ => Place::System,
    };
    Some(Target { galaxy, system, place })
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
            Some("pad") => Spawn::Pad,
            // circular low orbit over the field
            Some("orbit") => Spawn::Air { dist: 0.0, height: 120_000.0, speed: planet::orbit_speed(120_000.0) },
            Some(h) if h.starts_with("high") => Spawn::Air { dist: 0.0, height: h[4..].parse::<f32>().unwrap_or(40.0) * 1000.0, speed: 900.0 },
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
            ship: get("SKIES_SHIP").is_some_and(|v| v != "0"),
            spawn_set: get("SKIES_SPAWN").is_some(),
            goto: get("SKIES_GOTO").and_then(|v| parse_target(&v)),
            course: get("SKIES_COURSE").and_then(|v| parse_target(&v)),
            map: get("SKIES_MAP"),
            jump_at: get("SKIES_JUMP_AT").and_then(|v| v.parse().ok()),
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

/// Scripted interceptor pilot: "hover" (lift off, gear up, hover), "climb" (then a boosted
/// 35° climb out of the atmosphere), "turn" (lift off, then hard turns)
fn auto_ship(kind: &str, w: &World, c: &mut skies_core::aircraft::ControlInputs, ap: &mut AutoState) -> Vec3 {
    let a = &w.aircraft;
    let tl = &a.tele;
    let up = planet::up_at(a.pos);
    let f = a.forward();
    let level = (f - up * f.dot(up)).normalize_or(Vec3::NEG_Z);
    c.lift = 0.0;
    if w.time < 4.0 {
        c.lift = 1.0;
        c.throttle = 0.0;
        return level;
    }
    if tl.radar_alt > 10.0 {
        c.gear_down = false;
    }
    match kind {
        "climb" if w.time > 6.0 => {
            c.throttle = 1.0;
            c.afterburner = w.time > 9.0;
            (level * 35f32.to_radians().cos() + up * 35f32.to_radians().sin()).normalize()
        }
        "turn" if w.time > 6.0 => {
            c.throttle = 1.0;
            c.afterburner = true;
            if !ap.nose_down && tl.tas < 150.0 {
                return (level * 0.97 + up * 0.25).normalize();
            }
            ap.nose_down = true;
            let right = level.cross(up);
            (level * 0.3 + right).normalize()
        }
        _ => level,
    }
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
    if a.params.thrusters.is_some() {
        return auto_ship(kind, w, c, ap);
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
    let jet_params = AircraftParams::default();
    let ship_params = skies_core::ship::interceptor();
    let mut ship = hooks.ship || hooks.goto.is_some();
    let mut world = make_world(&terrain, &jet_params, &ship_params, ship, &hooks);
    let mut input = Input::new(world.aircraft.controls);
    let mut sc = ShipControl::default();
    let mut fc = FlightControl::default();
    if hooks.manual {
        fc.mode = ControlMode::Manual;
    }
    fc.reset(&world.aircraft);
    let mut aim = Aim::new(flight_path(&world.aircraft));
    let mut gpu = Gpu::new();
    let mut scene = Scene::build(&terrain, &mut gpu);
    let jet = JetModel::new(&mut gpu, &jet_params);
    let ship_model = ShipModel::new(&mut gpu, &ship_params);
    let mut space = space::Space::new(&terrain, &mut gpu);
    let mut nav = Nav::default();
    // the close-up ground of the other worlds
    let mut surface = scene::surface::Surface::new();
    let mut world_clouds = scene::world_clouds::WorldClouds::new();
    nav.start(&space);
    nav.course = hooks.course;
    let mut map = hud::map::MapState::new();
    // where R puts the ship back (the last hyperjump's arrival; None: the spawn at home)
    let mut last_arrival: Option<Target> = None;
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
    // wall-clock run time (also runs while paused, in the map, during a jump): screenshots
    let mut run_time = 0.0f32;
    let mut shot_i = 0usize;
    let mut paused = false;
    let mut show_help = false;
    let mut prev_eye: Option<Vec3> = None;
    let mut auto_state = AutoState::default();
    if let Some(t) = hooks.goto {
        arrive(t, &mut space, &mut world, &terrain, &mut gpu, &mut scene, &mut nav);
        last_arrival = Some(t);
        // closer look for screenshots: SKIES_GOTO_DIST=metres behind (and a little above)
        if let (Place::Poi(_, i), Some(d)) = (t.place, std::env::var("SKIES_GOTO_DIST").ok().and_then(|v| v.parse::<f64>().ok())) {
            let (c, v, ax) = space.poi_state(i);
            world.place(c - ax.x_axis * d + ax.y_axis * d * 0.25, v, ax.x_axis * 0.97 - ax.y_axis * 0.25);
            world.rebased = None;
        }
        // low over the surface for screenshots: SKIES_GOTO_ALT=metres above the ground
        if let (Place::Planet(_), Some(alt)) = (t.place, std::env::var("SKIES_GOTO_ALT").ok().and_then(|v| v.parse::<f64>().ok())) {
            use skies_core::planet;
            let u = world.frame.to_planet(world.aircraft.pos).normalize();
            let h = planet::relief_at(&terrain, &world.relief, u).ground as f64;
            let east = glam::DVec3::Y.cross(u).normalize();
            let fwd = (east * 0.97 - u * 0.25).normalize();
            // SKIES_GOTO_SPEED: along the nose (160 m/s level by default)
            let vel = match std::env::var("SKIES_GOTO_SPEED").ok().and_then(|v| v.parse::<f64>().ok()) {
                Some(v) => fwd * v,
                None => east * 160.0,
            };
            world.place(u * (planet::RADIUS_F64 + h.max(0.0) + alt), vel, fwd);
            world.rebased = None;
        }
        input.reset(world.aircraft.controls);
        input.pilot.assist = true;
        input.pilot.gear_down = false;
        aim = Aim::new(world.aircraft.forward());
        cam.snap();
    }
    if let Some(level) = hooks.map.as_deref() {
        map.open_at(&space, &nav);
        let l = space.loc;
        match level {
            "universe" => map.level = hud::map::Level::Universe,
            "galaxy" => map.level = hud::map::Level::Galaxy(l.galaxy),
            "log" => map.log = true,
            _ => {}
        }
    }
    loop {
        let dt = hooks.fixed_dt.unwrap_or_else(get_frame_time).min(0.1);
        let instructor = fc.mode == ControlMode::Instructor || ship;
        let mut act = if map.open { input::Actions::default() } else { input.update(dt, instructor, ship) };
        if hooks.jump_at.is_some_and(|t| run_time >= t) {
            act.jump = true;
        }
        if act.map {
            map.open_at(&space, &nav);
            if !scripted {
                input.grab(false);
            }
        }
        if act.switch_craft {
            ship = !ship;
            // the jet lives at home: switching always goes back there
            space.go_to(skies_core::universe::Loc::default(), &terrain, &mut gpu);
            apply_look(&space, &mut scene);
            last_arrival = None;
            world = make_world(&terrain, &jet_params, &ship_params, ship, &hooks);
            input.reset(world.aircraft.controls);
            fc.reset(&world.aircraft);
            sc = ShipControl::default();
            aim = Aim::new(flight_path(&world.aircraft));
            fx.clear();
            cam.snap();
            paused = false;
        }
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
            if ship {
                sc.limit = !sc.limit;
            } else {
                fc.lim.enabled = !fc.lim.enabled;
            }
        }
        if act.camera {
            cam.cycle();
        }
        if act.toggle_mode && !ship {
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
            match last_arrival {
                Some(t) => {
                    arrive(t, &mut space, &mut world, &terrain, &mut gpu, &mut scene, &mut nav);
                    input.reset(world.aircraft.controls);
                    input.pilot.assist = true;
                    input.pilot.gear_down = false;
                }
                None => {
                    world.reset(world.spawn);
                    input.reset(world.aircraft.controls);
                }
            }
            fc.reset(&world.aircraft);
            aim = Aim::new(if last_arrival.is_some() { world.aircraft.forward() } else { flight_path(&world.aircraft) });
            fx.clear();
            cam.snap();
            paused = false;
            world.rebased = None;
            prev_eye = None;
        }
        let instructor = fc.mode == ControlMode::Instructor || ship;
        let space_f = skies_core::atmosphere::space_factor(world.aircraft.tele.altitude);

        // ------------------------------------------------------------------ aim
        let crashed = world.aircraft.crashed.is_some();
        if hooks.auto.as_deref() == Some("jump") {
            // scripted: turn the nose to the course marker (then SKIES_JUMP_AT holds J)
            if let Some((d, _)) = nav.course_dir {
                aim = Aim::new(d);
            }
        } else if let Some(kind) = hooks.auto.as_deref() {
            if !crashed {
                aim = Aim::new(auto_pilot(kind, &world, &mut input, &mut auto_state, dt));
            }
        } else if !paused && !map.open {
            aim.turn(act.aim);
            let rolling = ship && space_f > 0.0 && input.pilot.roll.abs() > 0.02;
            if ship {
                // the ship flies the aim: arrow keys pitch it, A / D roll the view in space
                aim.turn(Vec2::new(0.0, input.pilot.pitch * 1.6 * dt));
                if rolling {
                    aim.rot = (aim.rot * Quat::from_rotation_z(-input.pilot.roll * 2.2 * dt)).normalize();
                }
            }
            // the aim follows the flight path while the stick flies (or nobody does)
            if !instructor || (!ship && (fc.overriding || act.stick_active)) || crashed {
                aim.follow(flight_path(&world.aircraft), 5.0, dt);
            }
            // no horizon to level to in space
            if space_f < 0.5 && !rolling {
                aim.level(dt);
            }
        }
        sc.up_cmd = Some(aim.rot * Vec3::Y);
        let aim_dir = aim.dir();

        // ------------------------------------------------------------------ simulate
        let frozen = paused || map.open || nav.jump.is_some();
        let step_dt = if frozen { 0.0 } else { dt };
        let pilot = input.pilot;
        let alpha = if ship { world.update_with(step_dt, |a, sdt| sc.controls(a, &pilot, aim_dir, sdt)) } else { world.update_with(step_dt, |a, sdt| fc.controls(a, &pilot, aim_dir, sdt)) };
        if let Some(rb) = world.rebased.take() {
            follow_rebase(&rb, &mut aim, &mut cam, &mut fx, &mut prev_eye);
        }
        // space: the orbits move on (not after a crash, so the wreck stays among the rocks)
        if world.aircraft.crashed.is_none() {
            space.clock += step_dt as f64;
        }
        if ship && world.aircraft.crashed.is_none() && space.collides(world.frame.to_planet(world.aircraft.pos), 5.0) {
            world.collide();
        }
        // navigation, activities, the hyperjump
        if !paused && !map.open {
            let a = &world.aircraft;
            let ppos = world.frame.to_planet(a.pos);
            let pvel = world.frame.rot * a.vel.as_dvec3();
            if let Some(arr) = nav.update(&space, &world.frame, ppos, pvel, a.forward(), a.tele.altitude, ship, act.jump, a.crashed.is_some(), dt) {
                arrive(arr.target, &mut space, &mut world, &terrain, &mut gpu, &mut scene, &mut nav);
                last_arrival = Some(arr.target);
                input.reset(world.aircraft.controls);
                input.pilot.assist = true;
                input.pilot.gear_down = false;
                sc = ShipControl::default();
                aim = Aim::new(world.aircraft.forward());
                fx.clear();
                cam.snap();
                prev_eye = None;
            }
        }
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
            eye_local: a.params.eye,
            aim: (instructor && !crashed).then_some(aim.rot),
            look: act.look,
            free_look: act.free_look,
            shake: if paused { 0.0 } else { shake },
            crashed,
            terrain: &world.ground(),
            time: sim_time,
            dt: step_dt.max(if paused { dt } else { 0.0 }),
        });
        let alt = tl.altitude;
        cam.far = (90_000.0 + alt * 2.0).min(600_000.0);

        // ------------------------------------------------------------------ 3D
        // Frames: the aircraft, camera, sky and effects live in the local frame (floating
        // origin); the scenery is modelled in the home frame and placed by `m_home`; the planet
        // sphere is in the planet frame and drawn first with its own deep projection.
        let dpi = screen_dpi_scale();
        let (sw, sh) = (screen_width(), screen_height());
        let aspect = sw / sh;
        let view = cam.view(aspect);
        let (hq, hoff) = world.frame.home_to_local();
        let m_home = Mat4::from_rotation_translation(hq, hoff);
        let scene_view = view.transformed(m_home, planet::RADIUS);
        // the home scenery only while it can be in sight (it is drawn over the planet)
        let eye_alt = planet::altitude(view.eye).max(0.0);
        let horizon = (2.0 * planet::RADIUS * eye_alt).sqrt();
        let near_home = space.at_home() && world.frame.home_distance(view.eye) < 50_000.0 + horizon * 0.8 && eye_alt < 30_000.0;
        if near_home {
            scene.update(&mut gpu, &terrain, dt, scene_view.eye);
        }
        let world_here = space.uni.planet(space.loc);
        surface.update(world_here.relief, world_here.kind, world.frame.to_planet(view.eye), &terrain, &mut gpu);
        // light: the sun is fixed in the planet (= home) frame; daylight where the eye is
        let sun_planet = if space.at_home() { scene.env.sun_dir } else { space.sun_dir() };
        let cloud_seed = cloud_seed(space.loc);
        world_clouds.update(&terrain, &world_here.relief, &space.look, cloud_seed, world.frame.to_planet(view.eye), sun_planet);
        let sun_local = world.frame.dir_to_local(sun_planet);
        let eye_up = planet::up_at(view.eye);
        // daylight: by the sun's height in the air, by the planet's shadow out in space
        let eye_p = world.frame.to_planet(view.eye);
        let sun_p = sun_planet.as_dvec3();
        let along = eye_p.dot(sun_p);
        let off_axis = (eye_p - sun_p * along).length();
        let unshadowed = if along > 0.0 { 1.0 } else { smoothstep(planet::RADIUS, planet::RADIUS * 1.04, off_axis as f32) };
        let day = smoothstep(-0.12, 0.06, sun_local.dot(eye_up)).max(unshadowed);
        let thin = (-eye_alt / 9000.0).exp();
        let mut env = scene.env;
        env.time = sim_time;
        env.fog_density *= thin;
        env.sun_color = env.sun_color.map(|c| c * (0.08 + 0.92 * day));
        // (a little more ambient on the night side in space, so the craft still reads)
        env.ambient = env.ambient.map(|c| c * (0.12 + 0.88 * day).max(0.3 * space_f) * (0.35 + 0.65 * (1.0 - space_f)));
        env.night = env.night.max(1.0 - day);
        if !space.at_home() {
            let t = space.sun_tint();
            env.sun_color = [env.sun_color[0] * t[0], env.sun_color[1] * t[1], env.sun_color[2] * t[2]];
            env.fog_color = space.look.fog;
        }
        let scene_env = env;
        env.sun_dir = sun_local;
        gpu.space = space.look_for(skies_core::atmosphere::space_factor(eye_alt), -(1.0 - (planet::RADIUS / (planet::RADIUS + eye_alt)).powi(2)).max(0.0).sqrt(), world.frame.rot.as_quat());
        gpu.scene_m = m_home;
        let model = Mat4::from_rotation_translation(rot, pos);
        let pose = JetPose::from_aircraft(a, sim_time);
        let ship_pose = ShipPose::from_aircraft(a, sim_time);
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
        let draw_player = |gpu: &mut Gpu, v: &render::gpu::View, e: &render::gpu::Environment, cockpit: bool| {
            if ship {
                ship_model.draw(gpu, v, e, model, &ship_pose, cockpit);
            } else {
                jet.draw(gpu, v, e, model, &pose, cockpit);
            }
        };
        let shadows = gpu.begin_frame(render::quality());
        if shadows && let Some(light) = gpu.begin_shadow(pos, &env) {
            if near_home {
                scene.draw_shadow_casters(&mut gpu, &light.transformed(m_home, planet::RADIUS), &scene_env);
            }
            draw_player(&mut gpu, &light, &env, false);
            for (m, p) in &others {
                jet.draw(&mut gpu, &light, &env, *m, p, false);
            }
            gpu.end_shadow();
        }
        gpu.begin_scene(0, 0, (sw * dpi) as i32, (sh * dpi) as i32);
        scene.draw_sky(&mut gpu, &view, &env);
        // the rest of the system, far out (own depth range), then the planet over it
        {
            let back_view = cam.view_range(aspect, space::BACK_NEAR, space::BACK_FAR);
            let veil = (1.0 - gpu.space.space) * day;
            let sky = render::mesh::mix(scene.sky_horizon, scene.sky_top, 0.5).map(|c| c * (0.1 + 0.9 * day));
            space.draw_backdrop(&mut gpu, &back_view, &env, &world.frame, veil, sky, sim_time);
            gpu.clear_depth();
        }
        // the planet: near plane well out (the scenery covers the near ground)
        let p_near = (eye_alt * 0.3).clamp(20.0, 50_000.0);
        let mut p_far = 3.0 * horizon + 400_000.0;
        if space.ring_extent() > 0.0 {
            p_far = p_far.max((space.ring_extent() + 1.0) * planet::RADIUS + eye_alt);
        }
        let planet_view = cam.view_range(aspect, p_near, p_far);
        let m_planet = Mat4::from_translation(Vec3::new(0.0, -planet::RADIUS, 0.0)) * Mat4::from_quat(world.frame.rot.inverse().as_quat());
        let cam_planet = world.frame.to_planet(view.eye).as_vec3();
        let cloud_layer = render::gpu::CloudLayer { color: space.look.cloud_lit, cover: space.look.cloud_cover, seed: cloud_seed, vis: smoothstep(9_000.0, 22_000.0, eye_alt) };
        gpu.draw_planet(&space.planet.mesh, &planet_view, m_planet, sun_planet, cam_planet, env.fog_color, env.fog_density, gpu.space.space, cloud_layer);
        space.draw_own_rings(&mut gpu, &planet_view, &env, m_planet);
        gpu.clear_depth();
        if near_home {
            scene.draw_opaque(&mut gpu, &scene_view, &scene_env);
        }
        if !space.at_home() && eye_alt < 90_000.0 {
            surface.draw(&mut gpu, &view, &env, &world.frame);
        }
        draw_player(&mut gpu, &view, &env, cockpit);
        for (m, p) in &others {
            jet.draw(&mut gpu, &view, &env, *m, p, false);
        }
        space.draw_pois(&mut gpu, &view, &env, &world.frame, sim_time, |i| nav.next_gate(i));
        // transparent: the clouds (far), then smoke, fire and vapour (near)
        if near_home && eye_alt < 15_000.0 {
            scene.draw_alpha(&mut gpu, &scene_view, &scene_env);
        }
        if !space.at_home() && eye_alt < scene::world_clouds::MAX_ALT {
            world_clouds.draw(&mut gpu, &view, &env, &world.frame);
        }
        // canopy glass and flames
        if ship {
            ship_model.draw_alpha(&mut gpu, &view, &env, model, &ship_pose, cockpit);
        } else {
            jet.draw_alpha(&mut gpu, &view, &env, model, &pose, cockpit);
        }
        for (m, p) in &others {
            jet.draw_alpha(&mut gpu, &view, &env, *m, p, false);
        }
        let cam_rot = camera::look_rot(cam.target - cam.eye, cam.up);
        fx.draw(&mut gpu, &view, &env, cam_rot);
        gpu.end_scene();
        gpu.finish_frame(&scene.grade, sim_time);

        // ------------------------------------------------------------------ 2D
        if !map.open {
        hud::draw(&hud::HudState {
            aircraft: a,
            view_proj: view.view_proj,
            eye: view.eye,
            screen_w: sw,
            screen_h: sh,
            cockpit,
            instructor,
            limiter: if ship { sc.limit } else { fc.lim.enabled },
            aim_dir: instructor.then_some(aim_dir),
            time: sim_time,
            show_help: show_help && !map.open,
            paused: paused && !map.open,
            mouse_captured: input.grabbed || scripted,
            target: world.traffic.first().map(|t| {
                let (p, _) = t.render_pose(alpha);
                hud::TargetInfo { pos: p, vel: t.aircraft.vel }
            }),
        });
        }
        draw_nav(&space, &nav, &world, &view, sim_time, ship, map.open);
        if map.open {
            let ppos = world.frame.to_planet(world.aircraft.pos);
            match map.frame(&space, &nav, ppos, dt) {
                Some(hud::map::MapAction::Close) => {
                    map.open = false;
                    if !scripted {
                        input.grab(true);
                    }
                }
                Some(hud::map::MapAction::SetCourse(t)) => {
                    nav.course = Some(t);
                    nav.toast("COURSE SET", space.uni.target_name(&t));
                    map.open = false;
                    if !scripted {
                        input.grab(true);
                    }
                }
                None => {}
            }
        }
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
            paused: paused || map.open || nav.jump.is_some(),
            dt,
        });

        run_time += dt;
        if shot_i < hooks.shots.len() && run_time >= hooks.shots[shot_i] {
            let img = get_screen_data();
            let path = format!("{}/shot_{:02}_{:.0}s.png", hooks.shot_dir, shot_i, hooks.shots[shot_i]);
            img.export_png(&path);
            println!("saved {path}  ias {:.0} km/h  M {:.2}  alt {:.0} m  agl {:.0}  nz {:.1}  pitch {:.1}  bank {:.1}  crashed {}", tl.ias * 3.6, tl.mach, tl.altitude, tl.radar_alt, tl.nz, tl.pitch, tl.bank, crashed);
            shot_i += 1;
        }
        if hooks.exit_after.is_some_and(|t| run_time >= t) {
            break;
        }
        next_frame().await;
    }
    audio::shutdown();
}

/// The world moved its floating origin: move everything kept outside it along
fn follow_rebase(rb: &Rebase, aim: &mut Aim, cam: &mut FlightCam, fx: &mut fx::Fx, prev_eye: &mut Option<Vec3>) {
    aim.rebase(rb);
    cam.rebase(rb);
    fx.rebase(rb);
    *prev_eye = prev_eye.map(|p| rb.pos(p));
}

/// A fresh world for the jet (on the runway, with a target flying a circuit) or the
/// interceptor (on the apron pad)
fn make_world(terrain: &Arc<Terrain>, jet: &AircraftParams, ship_p: &AircraftParams, ship: bool, hooks: &Hooks) -> World {
    let spawn = if hooks.spawn_set { hooks.spawn } else if ship { Spawn::Pad } else { Spawn::Runway(0) };
    let mut world = World::new(terrain.clone(), if ship { ship_p.clone() } else { jet.clone() }, spawn);
    // spawned in space: coast (the air spawn sets cruise power)
    if world.aircraft.tele.altitude > 60_000.0 || matches!(spawn, Spawn::Air { height, .. } if height > 60_000.0) {
        world.aircraft.controls.throttle = 0.0;
    }
    // a second aircraft flying a loop around the valley, to chase (SKIES_TRAFFIC=0: none)
    if std::env::var("SKIES_TRAFFIC").map_or(true, |v| v != "0") {
        let tr = skies_core::traffic::Traffic::circuit(&world.ground(), jet.clone(), 4500.0, 700.0);
        world.traffic.push(tr);
    }
    world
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

/// The look of the world the ship is on: sky colours for the sky dome
fn apply_look(space: &space::Space, scene: &mut Scene) {
    scene.sky_top = space.look.sky_top;
    scene.sky_horizon = space.look.sky_horizon;
}

/// Hyperjump arrival: switch the world to the target's planet and put the ship where the
/// course ends (coasting in orbit, next to a point of interest, or facing a black hole)
/// Noise seed of a world's clouds (the same for the layer seen from above and the cumulus)
fn cloud_seed(l: skies_core::universe::Loc) -> f32 {
    ((l.galaxy * 131 + l.system * 37 + l.planet * 11) % 89) as f32 * 1.37 + 0.5
}

fn arrive(t: Target, space: &mut space::Space, world: &mut World, terrain: &Arc<Terrain>, gpu: &mut Gpu, scene: &mut Scene, nav: &mut Nav) {
    let loc = space.uni.arrival_loc(&t);
    space.go_to(loc, terrain, gpu);
    apply_look(space, scene);
    world.relief = space.uni.planet(loc).relief;
    let (p, v, f) = skies_core::universe::arrival(&space.uni, &t, space.clock);
    world.place(p, v, f);
    world.rebased = None;
    world.aircraft.controls.assist = true;
    world.aircraft.controls.gear_down = false;
    if !space.at_home() {
        world.traffic.clear();
    }
    nav.arrived(space, t);
}

/// The navigation overlay: course marker, nearby places, jump prompt, toasts, the jump
fn draw_nav(space: &space::Space, nav: &Nav, world: &World, view: &render::gpu::View, time: f32, ship: bool, map_open: bool) {
    use hud::nav::{Marker, NavView};
    let course = nav.course.zip(nav.course_dir).map(|(t, (dir, dist))| Marker { pos: view.eye + dir * 1000.0, name: space.uni.target_name(&t), dist: dist.label() });
    let eye_planet = world.frame.to_planet(view.eye);
    let pois = space
        .pois
        .iter()
        .filter(|v| nav.course != Some(Target { galaxy: space.loc.galaxy, system: space.loc.system, place: Place::Poi(space.loc.planet, v.index) }))
        .filter_map(|v| {
            let (c, _, _) = space.poi_state(v.index);
            let d = (c - eye_planet).length();
            (d < 400_000.0 && d > 1500.0).then(|| Marker { pos: world.frame.to_local(c), name: space.uni.planet(space.loc).pois[v.index].name.clone(), dist: skies_core::universe::Distance::Metres(d).label() })
        })
        .collect();
    let in_space = world.aircraft.tele.altitude > 60_000.0;
    let prompt = match (nav.course, nav.block) {
        (Some(t), None) => Some(format!("HOLD J: HYPERJUMP TO {}", space.uni.target_name(&t))),
        (Some(_), Some(b)) => Some(b.label().to_string()),
        (None, _) if ship && in_space => Some("M: STAR MAP".to_string()),
        _ => None,
    };
    hud::nav::draw(&NavView {
        view_proj: view.view_proj,
        time,
        course,
        aligned: nav.block.is_none(),
        prompt,
        can_jump: nav.course.is_some() && nav.block.is_none(),
        charge: nav.charge,
        status: nav.status.clone(),
        pois,
        gate: nav.gate.map(|(g, i)| Marker { pos: world.frame.to_local(g), name: format!("GATE {}", i + 1), dist: skies_core::universe::Distance::Metres((g - eye_planet).length()).label() }),
        toasts: &nav.toasts,
        jump: nav.jump_fx(),
        hidden: map_open || world.aircraft.crashed.is_some(),
    });
}
