//! The simulation world: terrain, airfield and the player's aircraft advanced with a fixed
//! 240 Hz step from an accumulator (frame-rate independent), plus render interpolation state
//! and an event stream for audio / effects / UI.
use crate::aircraft::{Aircraft, AircraftEvent, ControlInputs};
use crate::params::AircraftParams;
use crate::planet::{Frame, Ground, Rebase};
use crate::terrain::Terrain;
use crate::traffic::Traffic;
use glam::{Quat, Vec3};
use std::sync::Arc;

/// Physics rate (Hz)
pub const SIM_HZ: f32 = 240.0;
pub const DT: f32 = 1.0 / SIM_HZ;
/// Horizontal distance from the local origin at which the world re-bases under the player
pub const REBASE_DIST: f32 = 250.0;
/// Longest frame the accumulator catches up on (avoids a spiral of death after a hitch)
const MAX_FRAME: f32 = 0.1;

/// Where a (re)start puts the aircraft
#[derive(Clone, Copy, Debug, PartialEq)]
pub enum Spawn {
    /// Stopped on the runway threshold (end 0 or 1), engine at idle, brakes on
    Runway(usize),
    /// In the air: distance from the field along the approach (m), height above the field
    /// (m), speed (m/s). Distance 0 = overhead the field flying down runway end 0.
    Air { dist: f32, height: f32, speed: f32 },
    /// Standing on the apron (VTOL craft), facing the runway
    Pad,
}

pub struct World {
    pub terrain: Arc<Terrain>,
    /// Where the local frame sits on the planet (floating origin)
    pub frame: Frame,
    /// Which world's relief the ground has (the home planet by default)
    pub relief: crate::planet::Relief,
    /// Frame change made by the last `update` / `reset`, for state kept outside the world
    /// (camera, effects, aim). Cleared at the start of each update.
    pub rebased: Option<Rebase>,
    pub aircraft: Aircraft,
    /// State at the previous fixed step (render interpolation)
    pub prev_pos: Vec3,
    pub prev_rot: Quat,
    acc: f32,
    pub time: f64,
    /// Events since the last `take_events`
    pub events: Vec<AircraftEvent>,
    pub spawn: Spawn,
    /// Physics steps run in the last `update` (perf / tests)
    pub last_steps: u32,
    /// Other aircraft flying their routes (targets to chase)
    pub traffic: Vec<Traffic>,
}

impl World {
    pub fn new(terrain: Arc<Terrain>, params: AircraftParams, spawn: Spawn) -> World {
        let (aircraft, frame) = Self::spawn_aircraft(&terrain, params, spawn);
        World { frame, relief: crate::planet::Relief::HOME, rebased: None, prev_pos: aircraft.pos, prev_rot: aircraft.rot, aircraft, terrain, acc: 0.0, time: 0.0, events: Vec::new(), spawn, last_steps: 0, traffic: Vec::new() }
    }

    /// The ground in the current local frame
    pub fn ground(&self) -> Ground<'_> {
        Ground::with_relief(&self.terrain, self.frame, self.relief)
    }

    /// Place the aircraft for a spawn (given in home map coordinates): the local frame is
    /// put under it, so it starts at the local origin on the curved ground
    pub fn spawn_aircraft(terrain: &Terrain, params: AircraftParams, spawn: Spawn) -> (Aircraft, Frame) {
        let af = &terrain.airfield;
        let frame_at = |p: Vec3| Frame { rot: glam::DQuat::from_rotation_arc(glam::DVec3::Y, crate::planet::dir_of_map(p.x as f64, p.z as f64)) };
        match spawn {
            Spawn::Runway(end) => {
                let (p, h) = af.takeoff_spot(end);
                let mut a = Aircraft::on_ground(params, Vec3::new(0.0, p.y, 0.0), h);
                a.controls.wheel_brake = 1.0;
                // take-off flaps set
                a.controls.flaps = 1;
                a.surfaces.flap = a.params.flap_detents[1];
                (a, frame_at(p))
            }
            Spawn::Pad => {
                let (lo, hi) = af.apron;
                let p = Vec3::new((lo.x + hi.x) * 0.5 - 60.0, af.elevation, (lo.y + hi.y) * 0.5);
                let mut a = Aircraft::on_ground(params, Vec3::new(0.0, p.y, 0.0), 0.0);
                a.controls.wheel_brake = 1.0;
                a.controls.throttle = 0.0;
                (a, frame_at(p))
            }
            Spawn::Air { dist, height, speed } => {
                let d = af.runway.dir();
                let p = af.runway.threshold(0) - d * dist + Vec3::Y * height;
                (Aircraft::new(params, Vec3::new(0.0, p.y, 0.0), af.runway.heading_deg, speed), frame_at(p))
            }
        }
    }

    /// Restart at `spawn`
    pub fn reset(&mut self, spawn: Spawn) {
        let params = self.aircraft.params.clone();
        let (aircraft, frame) = Self::spawn_aircraft(&self.terrain, params, spawn);
        // move the frame to the spawn (and everything else with it)
        self.rebased = None;
        if self.frame != frame {
            let rb = self.frame.change_to(frame);
            self.apply_rebase(rb);
        }
        self.aircraft = aircraft;
        self.prev_pos = self.aircraft.pos;
        self.prev_rot = self.aircraft.rot;
        self.acc = 0.0;
        self.spawn = spawn;
        self.events.clear();
    }

    /// Put the aircraft in flight at a planet-frame position and velocity (m, m/s), nose
    /// along `forward` (planet frame), gear up, engine idle: hyperspace arrivals. The local
    /// frame moves under it.
    pub fn place(&mut self, pos: glam::DVec3, vel: glam::DVec3, forward: glam::DVec3) {
        let params = self.aircraft.params.clone();
        let frame = Frame { rot: glam::DQuat::from_rotation_arc(glam::DVec3::Y, pos.normalize()) };
        self.rebased = None;
        if self.frame != frame {
            let rb = self.frame.change_to(frame);
            self.apply_rebase(rb);
        }
        let p = self.frame.to_local(pos);
        let mut a = Aircraft::new(params, p, 0.0, 100.0);
        a.vel = self.frame.dir_to_local(vel.as_vec3() / vel.length().max(1e-9) as f32) * vel.length() as f32;
        let f = self.frame.dir_to_local(forward.normalize().as_vec3());
        let up = crate::planet::up_at(p);
        let right = f.cross(up).normalize_or(Vec3::X);
        let up2 = right.cross(f);
        a.rot = Quat::from_mat3(&glam::Mat3::from_cols(right, up2, -f)).normalize();
        a.controls.throttle = 0.0;
        a.engine.throttle = 0.0;
        // coasting near orbital speed: fly relative to that orbit (see `Aircraft::ref_orbit`)
        let r = p - crate::planet::centre();
        let circ = (crate::planet::gravity(p).length() * r.length()).sqrt();
        a.ref_orbit = (a.vel.length() > 0.5 * circ).then(|| r.cross(a.vel).normalize()).filter(|n| n.is_finite());
        a.ref_blend = crate::atmosphere::space_factor(crate::planet::altitude(p));
        self.aircraft = a;
        self.prev_pos = self.aircraft.pos;
        self.prev_rot = self.aircraft.rot;
        self.acc = 0.0;
        self.events.clear();
    }

    /// Run one fixed physics step
    pub fn step(&mut self, input: &ControlInputs) {
        self.prev_pos = self.aircraft.pos;
        self.prev_rot = self.aircraft.rot;
        let ground = Ground::with_relief(&self.terrain, self.frame, self.relief);
        self.aircraft.step(input, &ground, DT, &mut self.events);
        for t in &mut self.traffic {
            t.step(&ground, DT);
        }
        self.time += DT as f64;
    }

    fn apply_rebase(&mut self, rb: Rebase) {
        self.aircraft.rebase(&rb);
        self.prev_pos = rb.pos(self.prev_pos);
        self.prev_rot = rb.rot(self.prev_rot);
        for t in &mut self.traffic {
            t.rebase(&rb);
        }
        self.rebased = Some(match self.rebased {
            Some(old) => old.then(&rb),
            None => rb,
        });
    }

    /// Re-base the local frame under the player once they are `REBASE_DIST` from its origin
    pub fn maybe_rebase(&mut self) {
        let p = self.aircraft.pos;
        if p.x * p.x + p.z * p.z > REBASE_DIST * REBASE_DIST {
            let rb = self.frame.rebase(p);
            self.apply_rebase(rb);
        }
    }

    /// Advance by a frame time; runs as many fixed steps as needed. Returns the render
    /// interpolation factor (0..1) between `prev_*` and the current state.
    pub fn update(&mut self, frame_dt: f32, input: &ControlInputs) -> f32 {
        self.rebased = None;
        self.acc += frame_dt.clamp(0.0, MAX_FRAME);
        let mut n = 0;
        while self.acc >= DT {
            self.step(input);
            self.acc -= DT;
            n += 1;
        }
        self.last_steps = n;
        self.maybe_rebase();
        self.acc / DT
    }

    /// Like `update`, but asks `controls` for the inputs before every physics step (the
    /// instructor and the limiter run at the physics rate)
    pub fn update_with(&mut self, frame_dt: f32, mut controls: impl FnMut(&Aircraft, f32) -> ControlInputs) -> f32 {
        self.rebased = None;
        self.acc += frame_dt.clamp(0.0, MAX_FRAME);
        let mut n = 0;
        while self.acc >= DT {
            let c = controls(&self.aircraft, DT);
            self.step(&c);
            self.acc -= DT;
            n += 1;
        }
        self.last_steps = n;
        self.maybe_rebase();
        self.acc / DT
    }

    /// Interpolated pose for rendering
    pub fn render_pose(&self, alpha: f32) -> (Vec3, Quat) {
        let a = alpha.clamp(0.0, 1.0);
        (self.prev_pos.lerp(self.aircraft.pos, a), self.prev_rot.slerp(self.aircraft.rot, a))
    }

    /// The aircraft hit something that is not the ground (an asteroid, a station)
    pub fn collide(&mut self) {
        let a = &mut self.aircraft;
        if a.crashed.is_some() {
            return;
        }
        let info = crate::aircraft::CrashInfo { kind: crate::aircraft::CrashKind::Collision, pos: a.pos, vel: a.vel };
        a.crashed = Some(info);
        self.events.push(crate::aircraft::AircraftEvent::Crash(info));
        a.vel = Vec3::ZERO;
        a.rates = Vec3::ZERO;
    }

    pub fn take_events(&mut self) -> Vec<AircraftEvent> {
        std::mem::take(&mut self.events)
    }
}
