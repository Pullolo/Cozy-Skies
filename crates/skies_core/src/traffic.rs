//! A second aircraft to chase (no combat): the same airframe, physics, instructor and
//! limiter as the player's, flying a loop of waypoints around the valley with an
//! autothrottle. Stepped by the world at the physics rate.
use crate::aircraft::{Aircraft, AircraftEvent};
use crate::control::{FlightControl, ControlMode};
use crate::params::AircraftParams;
use crate::planet::{Ground, Rebase};
use glam::{Quat, Vec3};

/// Holds an indicated airspeed with the throttle (no afterburner): PI plus damping on the
/// acceleration, since the engine lags by a second or two
#[derive(Clone, Debug, Default)]
pub struct AutoThrottle {
    thr_i: f32,
    last_ias: f32,
    accel_f: f32,
}

impl AutoThrottle {
    pub fn new(throttle: f32) -> AutoThrottle {
        AutoThrottle { thr_i: throttle, last_ias: 0.0, accel_f: 0.0 }
    }

    /// Throttle for the next step to hold `ias` (m/s)
    pub fn update(&mut self, a: &Aircraft, ias: f32, dt: f32) -> f32 {
        let now = a.tele.ias;
        let accel = if self.last_ias > 0.0 { (now - self.last_ias) / dt } else { 0.0 };
        self.last_ias = now;
        self.accel_f += (accel - self.accel_f) * (1.0 - (-dt * 4.8).exp());
        let err = ias - now;
        self.thr_i = (self.thr_i + err * 0.006 * dt).clamp(0.0, 1.0);
        (self.thr_i + err * 0.03 - self.accel_f * 0.12).clamp(0.0, 1.0)
    }
}

#[derive(Clone, Debug)]
pub struct Traffic {
    pub aircraft: Aircraft,
    /// Previous step's pose (render interpolation)
    pub prev_pos: Vec3,
    pub prev_rot: Quat,
    fc: FlightControl,
    at: AutoThrottle,
    pub route: Vec<Vec3>,
    pub next: usize,
    /// Indicated airspeed to hold (m/s)
    pub ias: f32,
    events: Vec<AircraftEvent>,
}

impl Traffic {
    /// A loop around the airfield: `radius` (m) from the runway centre, `height` (m) above
    /// the field, raised where the terrain below the route comes too close
    pub fn circuit(terrain: &Ground, params: AircraftParams, radius: f32, height: f32) -> Traffic {
        let af = terrain.airfield();
        let c = af.runway.center;
        let n = 8;
        let mut route = Vec::with_capacity(n);
        for i in 0..n {
            let ang = i as f32 / n as f32 * std::f32::consts::TAU;
            // a slightly stretched, wobbly loop so the legs differ
            let r = radius * (1.0 + 0.18 * (ang * 2.0 + 0.6).sin());
            let (x, z) = (c.x + ang.cos() * r * 1.25, c.z + ang.sin() * r);
            route.push(Vec3::new(x, af.elevation + height, z));
        }
        // clear the terrain along each leg by 250 m
        for i in 0..n {
            let (a, b) = (route[i], route[(i + 1) % n]);
            let mut top = f32::MIN;
            for k in 0..=20 {
                let p = a.lerp(b, k as f32 / 20.0);
                top = top.max(terrain.height(p.x, p.z));
            }
            for p in [i, (i + 1) % n] {
                route[p].y = route[p].y.max(top + 250.0);
            }
        }
        let start = route[0];
        let to = route[1] - start;
        let heading = to.x.atan2(-to.z).to_degrees();
        let ias = 170.0;
        let mut aircraft = Aircraft::new(params, start, heading, ias);
        aircraft.controls.gear_down = false;
        aircraft.controls.throttle = 0.6;
        let mut fc = FlightControl { mode: ControlMode::Instructor, ..Default::default() };
        fc.inst.max_g = 4.0;
        fc.reset(&aircraft);
        Traffic { prev_pos: aircraft.pos, prev_rot: aircraft.rot, aircraft, fc, at: AutoThrottle::new(0.55), route, next: 1, ias, events: Vec::new() }
    }

    /// One physics step
    pub fn step(&mut self, terrain: &Ground, dt: f32) {
        self.prev_pos = self.aircraft.pos;
        self.prev_rot = self.aircraft.rot;
        let a = &self.aircraft;
        if a.crashed.is_some() {
            return;
        }
        // next waypoint once it is close or behind
        let wp = self.route[self.next];
        let to = wp - a.pos;
        let flat = Vec3::new(to.x, 0.0, to.z);
        if flat.length() < 900.0 || (flat.dot(a.vel) < 0.0 && flat.length() < 3000.0) {
            self.next = (self.next + 1) % self.route.len();
        }
        let wp = self.route[self.next];
        let to = wp - a.pos;
        let flat = Vec3::new(to.x, 0.0, to.z).normalize_or(a.forward());
        // climb or descend gently towards the waypoint's height, never towards the ground
        let dh = wp.y - a.pos.y;
        let ground = terrain.height(a.pos.x + a.vel.x * 6.0, a.pos.z + a.vel.z * 6.0);
        let low = (ground + 200.0 - a.pos.y).max(0.0);
        let climb = ((dh * 0.003).clamp(-0.12, 0.15) - a.vel.y * 0.002 + low * 0.004).clamp(-0.15, 0.3);
        let aim = (flat * climb.cos() + Vec3::Y * climb.sin()).normalize();
        let mut pilot = a.controls;
        pilot.pitch = 0.0;
        pilot.roll = 0.0;
        pilot.yaw = 0.0;
        pilot.nose_steer = 0.0;
        pilot.afterburner = false;
        pilot.throttle = self.at.update(a, self.ias, dt);
        let c = self.fc.controls(a, &pilot, aim, dt);
        self.events.clear();
        self.aircraft.step(&c, terrain, dt, &mut self.events);
    }

    /// Move into a re-based local frame
    pub fn rebase(&mut self, rb: &Rebase) {
        self.aircraft.rebase(rb);
        self.prev_pos = rb.pos(self.prev_pos);
        self.prev_rot = rb.rot(self.prev_rot);
        for p in &mut self.route {
            *p = rb.pos(*p);
        }
    }

    /// Interpolated pose for rendering
    pub fn render_pose(&self, alpha: f32) -> (Vec3, Quat) {
        let a = alpha.clamp(0.0, 1.0);
        (self.prev_pos.lerp(self.aircraft.pos, a), self.prev_rot.slerp(self.aircraft.rot, a))
    }
}
