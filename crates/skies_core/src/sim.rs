//! The simulation world: terrain, airfield and the player's aircraft advanced with a fixed
//! 240 Hz step from an accumulator (frame-rate independent), plus render interpolation state
//! and an event stream for audio / effects / UI.
use crate::aircraft::{Aircraft, AircraftEvent, ControlInputs};
use crate::params::AircraftParams;
use crate::terrain::Terrain;
use crate::traffic::Traffic;
use glam::{Quat, Vec3};
use std::sync::Arc;

/// Physics rate (Hz)
pub const SIM_HZ: f32 = 240.0;
pub const DT: f32 = 1.0 / SIM_HZ;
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
}

pub struct World {
    pub terrain: Arc<Terrain>,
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
        let aircraft = Self::spawn_aircraft(&terrain, params, spawn);
        World { prev_pos: aircraft.pos, prev_rot: aircraft.rot, aircraft, terrain, acc: 0.0, time: 0.0, events: Vec::new(), spawn, last_steps: 0, traffic: Vec::new() }
    }

    pub fn spawn_aircraft(terrain: &Terrain, params: AircraftParams, spawn: Spawn) -> Aircraft {
        let af = &terrain.airfield;
        match spawn {
            Spawn::Runway(end) => {
                let (p, h) = af.takeoff_spot(end);
                let mut a = Aircraft::on_ground(params, p, h);
                a.controls.wheel_brake = 1.0;
                // take-off flaps set
                a.controls.flaps = 1;
                a.surfaces.flap = a.params.flap_detents[1];
                a
            }
            Spawn::Air { dist, height, speed } => {
                let d = af.runway.dir();
                let p = af.runway.threshold(0) - d * dist + Vec3::Y * height;
                Aircraft::new(params, p, af.runway.heading_deg, speed)
            }
        }
    }

    /// Restart at `spawn`
    pub fn reset(&mut self, spawn: Spawn) {
        let params = self.aircraft.params.clone();
        self.aircraft = Self::spawn_aircraft(&self.terrain, params, spawn);
        self.prev_pos = self.aircraft.pos;
        self.prev_rot = self.aircraft.rot;
        self.acc = 0.0;
        self.spawn = spawn;
        self.events.clear();
    }

    /// Run one fixed physics step
    pub fn step(&mut self, input: &ControlInputs) {
        self.prev_pos = self.aircraft.pos;
        self.prev_rot = self.aircraft.rot;
        self.aircraft.step(input, &self.terrain, DT, &mut self.events);
        for t in &mut self.traffic {
            t.step(&self.terrain, DT);
        }
        self.time += DT as f64;
    }

    /// Advance by a frame time; runs as many fixed steps as needed. Returns the render
    /// interpolation factor (0..1) between `prev_*` and the current state.
    pub fn update(&mut self, frame_dt: f32, input: &ControlInputs) -> f32 {
        self.acc += frame_dt.clamp(0.0, MAX_FRAME);
        let mut n = 0;
        while self.acc >= DT {
            self.step(input);
            self.acc -= DT;
            n += 1;
        }
        self.last_steps = n;
        self.acc / DT
    }

    /// Like `update`, but asks `controls` for the inputs before every physics step (the
    /// instructor and the limiter run at the physics rate)
    pub fn update_with(&mut self, frame_dt: f32, mut controls: impl FnMut(&Aircraft, f32) -> ControlInputs) -> f32 {
        self.acc += frame_dt.clamp(0.0, MAX_FRAME);
        let mut n = 0;
        while self.acc >= DT {
            let c = controls(&self.aircraft, DT);
            self.step(&c);
            self.acc -= DT;
            n += 1;
        }
        self.last_steps = n;
        self.acc / DT
    }

    /// Interpolated pose for rendering
    pub fn render_pose(&self, alpha: f32) -> (Vec3, Quat) {
        let a = alpha.clamp(0.0, 1.0);
        (self.prev_pos.lerp(self.aircraft.pos, a), self.prev_rot.slerp(self.aircraft.rot, a))
    }

    pub fn take_events(&mut self) -> Vec<AircraftEvent> {
        std::mem::take(&mut self.events)
    }
}
