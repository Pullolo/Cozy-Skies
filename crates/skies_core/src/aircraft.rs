//! The aircraft: a 6-DOF rigid body (quaternion orientation, body-frame Euler equations)
//! pushed by surface aerodynamics, the engine, the landing gear and gravity.
//!
//! Body frame: +X right, +Y up, -Z forward (see `params`). `rates` are body-frame angular
//! velocities; use `pitch_rate()` / `roll_rate()` / `yaw_rate()` for pilot-sense signs.
use crate::aero::{self, smoothstep, SurfaceForce};
use crate::atmosphere::{self, GRAVITY};
use crate::engine::Engine;
use crate::gear::{self, GearInput, WheelEvent, WheelState};
use crate::params::{AircraftParams, Control};
use crate::planet::{self, Ground};
use glam::{Quat, Vec3};

/// What the pilot (or the instructor) asks of the aircraft. Stick axes are -1..1.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct ControlInputs {
    /// + = stick back (nose up)
    pub pitch: f32,
    /// + = roll right
    pub roll: f32,
    /// + = right pedal (nose right)
    pub yaw: f32,
    /// 0..1
    pub throttle: f32,
    pub afterburner: bool,
    /// 0..1 wheel brakes
    pub wheel_brake: f32,
    pub airbrake: bool,
    /// Flap detent 0..=2
    pub flaps: u8,
    pub gear_down: bool,
    /// -1..1 nose-wheel steering
    pub nose_steer: f32,
    /// Pitch trim added to the stick (-1..1)
    pub pitch_trim: f32,
    /// Thruster craft only: flight assist (kills drift so the craft goes where it points,
    /// holds a hover when slow with the throttle closed)
    pub assist: bool,
    /// Thruster craft only: translation commands -1..1 (+ = up / right)
    pub lift: f32,
    pub strafe: f32,
}

impl Default for ControlInputs {
    fn default() -> Self {
        ControlInputs { pitch: 0.0, roll: 0.0, yaw: 0.0, throttle: 0.0, afterburner: false, wheel_brake: 0.0, airbrake: false, flaps: 0, gear_down: true, nose_steer: 0.0, pitch_trim: 0.0, assist: true, lift: 0.0, strafe: 0.0 }
    }
}

/// Actual positions of the moving parts (after actuator rate limits)
#[derive(Clone, Copy, Debug, Default)]
pub struct SurfaceState {
    /// Roll command deflection (rad, + = roll right)
    pub aileron: f32,
    /// Flaperon trailing-edge deflection per side incl. flap droop (rad, + = TE down)
    pub flaperon_l: f32,
    pub flaperon_r: f32,
    /// Stabilator incidence per side (rad, + = leading edge up = nose-down moment)
    pub stab_l: f32,
    pub stab_r: f32,
    /// Common stabilator pitch deflection (rad, + = leading edge up)
    pub stab_pitch: f32,
    /// Rudder (rad, + = trailing edge right = nose right)
    pub rudder: f32,
    /// Flap droop (rad)
    pub flap: f32,
    /// 0..1
    pub airbrake: f32,
    /// 0 = up .. 1 = down and locked
    pub gear: f32,
}

/// Instruments and derived flight data (updated every step)
#[derive(Clone, Copy, Debug, Default)]
pub struct Telemetry {
    /// Angle of attack / sideslip at the CG (rad)
    pub alpha: f32,
    pub beta: f32,
    /// True airspeed (m/s), equivalent ("indicated") airspeed (m/s), Mach
    pub tas: f32,
    pub ias: f32,
    pub mach: f32,
    /// Dynamic pressure (Pa)
    pub qbar: f32,
    /// Air density (kg/m^3)
    pub rho: f32,
    /// Specific force in body axes, in g (what an accelerometer reads); `nz` = its Y part
    pub accel_g: Vec3,
    /// Load factor (G), raw and smoothed for display
    pub nz: f32,
    pub nz_smooth: f32,
    /// Max G since the last reset
    pub nz_max: f32,
    pub altitude: f32,
    /// Height of the CG above ground or water
    pub agl: f32,
    /// Lowest wheel height above ground (m) (radar altimeter style)
    pub radar_alt: f32,
    pub vertical_speed: f32,
    /// Compass heading of the nose (deg 0..360), pitch and bank (deg)
    pub heading: f32,
    pub pitch: f32,
    pub bank: f32,
    /// Flight-path angle (deg) and track (deg)
    pub fpa: f32,
    pub track: f32,
    pub on_ground: bool,
    /// Any wheel touching
    pub wheels_down: u8,
    /// 0..1 stall warning (approaching critical alpha on the wings)
    pub stall_warning: f32,
    /// 0..1 how much of the wing is stalled
    pub stall: f32,
    /// 0..1 airframe buffet intensity
    pub buffet: f32,
    /// Current thrust (N)
    pub thrust: f32,
    /// Wing lift coefficient (reference area)
    pub cl: f32,
}

/// Pilot physiology: G tolerance (grey-out, G-LOC) and red-out
#[derive(Clone, Copy, Debug)]
pub struct Pilot {
    /// 1 = fully conscious .. 0 = blacked out
    pub reserve: f32,
    /// Remaining G-LOC time (s); controls are released while > 0
    pub gloc: f32,
    /// 0..1 grey-out of the view (1 = black)
    pub grey: f32,
    /// 0..1 red-out
    pub red: f32,
    red_reserve: f32,
}

impl Default for Pilot {
    fn default() -> Self {
        Pilot { reserve: 1.0, gloc: 0.0, grey: 0.0, red: 0.0, red_reserve: 1.0 }
    }
}

impl Pilot {
    pub fn update(&mut self, p: &AircraftParams, g: f32, dt: f32) {
        let onset = p.g_grey_onset;
        if g > onset {
            // ~8 s at 9 G, ~2 s at 13 G to black out
            let rate = (g - onset) / (p.g_loc - onset) * 0.083 * 1.5;
            self.reserve -= rate * dt;
        } else {
            let rec = if g < onset - 1.5 { 0.28 } else { 0.08 };
            self.reserve += rec * dt;
        }
        self.reserve = self.reserve.clamp(-0.2, 1.0);
        if self.gloc > 0.0 {
            self.gloc -= dt;
            self.reserve = self.reserve.min(0.0);
        } else if self.reserve <= 0.0 {
            self.gloc = 3.0;
        }
        let tunnel = smoothstep(onset, p.g_loc + 2.0, g) * 0.45;
        let grey = if self.gloc > 0.0 { 1.0 } else { smoothstep(0.8, 0.0, self.reserve).max(tunnel) };
        self.grey = grey;
        // negative G: red-out
        if g < p.g_red_onset {
            self.red_reserve -= (p.g_red_onset - g) * 0.25 * dt;
        } else {
            self.red_reserve += 0.3 * dt;
        }
        self.red_reserve = self.red_reserve.clamp(0.0, 1.0);
        self.red = smoothstep(0.8, 0.0, self.red_reserve).max(smoothstep(p.g_red_onset + 0.5, p.g_red_onset - 2.5, g) * 0.4);
    }

    pub fn incapacitated(&self) -> bool {
        self.gloc > 0.0
    }
}

#[derive(Clone, Copy, Debug, PartialEq)]
pub enum CrashKind {
    /// Gear collapsed on a hard landing
    HardLanding,
    /// Belly / wing / nose hit the ground
    GroundImpact,
    Water,
    /// Flew into something in space (an asteroid, a station)
    Collision,
}

#[derive(Clone, Copy, Debug, PartialEq)]
pub struct CrashInfo {
    pub kind: CrashKind,
    pub pos: Vec3,
    pub vel: Vec3,
}

/// Events produced by one physics step
#[derive(Clone, Copy, Debug, PartialEq)]
pub enum AircraftEvent {
    Touchdown { wheel: usize, sink: f32, speed: f32 },
    /// Airframe scraping the ground (tail strike): world point
    Scrape { pos: Vec3, speed: f32 },
    Crash(CrashInfo),
    GearMoving { down: bool },
    GearLocked { down: bool },
    AfterburnerLit,
}

#[derive(Clone, Debug)]
pub struct Aircraft {
    pub params: AircraftParams,
    pub pos: Vec3,
    pub vel: Vec3,
    pub rot: Quat,
    /// Body-frame angular velocity (rad/s)
    pub rates: Vec3,
    /// Space flight reference: the normal of the circular orbit the craft flies relative to
    /// (local frame), or none to fly relative to the planet. The thrusters' flight assist
    /// and the vector drive work on the velocity relative to that orbit, so next to a station
    /// or in a gate field "stopped" means coasting along with it.
    pub ref_orbit: Option<Vec3>,
    /// How much of the reference orbit's motion applies (the space factor at the last step):
    /// it fades from the orbit in space to the ground in the air, and the craft's velocity
    /// moves with it, so it comes down from orbit at the speed it flew relative to the orbit
    /// and climbs back into orbit the same way
    pub ref_blend: f32,
    /// 0..1 how hard the entry brake works (in the air, coming in too fast)
    pub entry_brake: f32,
    /// Last applied controls (after G-LOC override)
    pub controls: ControlInputs,
    pub surfaces: SurfaceState,
    pub engine: Engine,
    pub wheels: Vec<WheelState>,
    pub tele: Telemetry,
    pub pilot: Pilot,
    pub crashed: Option<CrashInfo>,
    /// Last aerodynamic evaluation per surface (debug / tuning)
    pub surface_forces: Vec<SurfaceForce>,
    /// Deterministic buffet noise phase
    buffet_phase: u32,
    gear_cmd_prev: bool,
    ab_prev: bool,
    /// Thruster output as a fraction of each axis' maximum (body X/Y/Z, + = pushing the
    /// craft that way), and the attitude torque fraction: for flames and sound
    pub rcs: Vec3,
    pub rcs_torque: Vec3,
    /// Low parts of position and velocity (compensated summation): at orbital speed a step's
    /// change of velocity is below f32 resolution of the velocity itself
    pos_lo: Vec3,
    vel_lo: Vec3,
}

/// a + b as a high part and the rounding error (Knuth two-sum), per component
fn two_sum(a: Vec3, b: Vec3) -> (Vec3, Vec3) {
    let s = a + b;
    let bb = s - a;
    let err = (a - (s - bb)) + (b - bb);
    (s, err)
}

/// Rotate `cur` toward `target` at most `rate * dt`
fn approach(cur: f32, target: f32, rate: f32, dt: f32) -> f32 {
    let d = rate * dt;
    cur + (target - cur).clamp(-d, d)
}

fn hash_noise(i: u32) -> f32 {
    let mut x = i.wrapping_mul(0x9E37_79B9) ^ 0x85EB_CA6B;
    x ^= x >> 15;
    x = x.wrapping_mul(0x2C1B_3C6D);
    x ^= x >> 12;
    (x & 0xFFFF) as f32 / 32767.5 - 1.0
}

impl Aircraft {
    /// Aircraft at rest (or flying with `vel`) at `pos` facing compass `heading` (deg).
    pub fn new(params: AircraftParams, pos: Vec3, heading: f32, speed: f32) -> Aircraft {
        let rot = crate::airfield::heading_rot(heading);
        let vel = rot * Vec3::NEG_Z * speed;
        let n = params.gear.len();
        let engine = Engine::new(&params, if speed > 0.0 { 0.75 } else { 0.0 });
        let airborne = speed > 30.0;
        let mut a = Aircraft {
            pos,
            vel,
            rot,
            rates: Vec3::ZERO,
            controls: ControlInputs { gear_down: !airborne, throttle: engine.throttle, ..Default::default() },
            surfaces: SurfaceState { gear: if airborne { 0.0 } else { 1.0 }, ..Default::default() },
            engine,
            wheels: vec![WheelState::default(); n],
            tele: Telemetry::default(),
            pilot: Pilot::default(),
            crashed: None,
            surface_forces: vec![SurfaceForce::default(); params.surfaces.len()],
            buffet_phase: 0,
            gear_cmd_prev: !airborne,
            ab_prev: false,
            pos_lo: Vec3::ZERO,
            vel_lo: Vec3::ZERO,
            rcs: Vec3::ZERO,
            rcs_torque: Vec3::ZERO,
            ref_orbit: None,
            ref_blend: 0.0,
            entry_brake: 0.0,
            params,
        };
        a.gear_cmd_prev = a.controls.gear_down;
        a
    }

    /// Aircraft standing on the ground at `ground` (point on the surface), facing `heading`.
    pub fn on_ground(params: AircraftParams, ground: Vec3, heading: f32) -> Aircraft {
        let h = gear::rest_height(&params);
        Aircraft::new(params, ground + Vec3::Y * h, heading, 0.0)
    }

    /// Move the state into a re-based local frame (floating origin)
    pub fn rebase(&mut self, rb: &planet::Rebase) {
        let p = rb.pos_f64(self.pos.as_dvec3() + self.pos_lo.as_dvec3());
        self.pos = p.as_vec3();
        self.pos_lo = (p - self.pos.as_dvec3()).as_vec3();
        let v = rb.dir_f64(self.vel.as_dvec3() + self.vel_lo.as_dvec3());
        self.vel = v.as_vec3();
        self.vel_lo = (v - self.vel.as_dvec3()).as_vec3();
        self.rot = rb.rot(self.rot);
        for w in &mut self.wheels {
            w.rebase(rb);
        }
        if let Some(c) = &mut self.crashed {
            c.pos = rb.pos(c.pos);
            c.vel = rb.dir(c.vel);
        }
        if let Some(n) = &mut self.ref_orbit {
            *n = rb.dir(*n).normalize();
        }
    }

    /// Velocity of the space flight reference at the craft's position (zero without one, and
    /// in the air, where the craft flies relative to the ground)
    pub fn ref_vel(&self) -> Vec3 {
        self.orbit_ref_vel() * atmosphere::space_factor(planet::altitude(self.pos))
    }

    /// Velocity of the reference orbit itself at the craft's position
    fn orbit_ref_vel(&self) -> Vec3 {
        match self.ref_orbit {
            Some(n) => {
                let r = self.pos - planet::centre();
                let v = (planet::gravity(self.pos).length() * r.length()).sqrt();
                n.cross(r).normalize_or_zero() * v
            }
            None => Vec3::ZERO,
        }
    }

    /// Velocity relative to the space flight reference
    pub fn rel_vel(&self) -> Vec3 {
        self.vel - self.ref_vel()
    }

    pub fn forward(&self) -> Vec3 {
        self.rot * Vec3::NEG_Z
    }
    pub fn up(&self) -> Vec3 {
        self.rot * Vec3::Y
    }
    pub fn right(&self) -> Vec3 {
        self.rot * Vec3::X
    }
    /// Pilot-sense rates (rad/s): + = nose up / right wing down / nose right
    pub fn pitch_rate(&self) -> f32 {
        self.rates.x
    }
    pub fn roll_rate(&self) -> f32 {
        -self.rates.z
    }
    pub fn yaw_rate(&self) -> f32 {
        -self.rates.y
    }
    pub fn speed_kmh(&self) -> f32 {
        self.vel.length() * 3.6
    }
    pub fn gear_locked_down(&self) -> bool {
        self.surfaces.gear >= 0.999
    }

    /// Quasi-static aerodynamics at body angle of attack `alpha` (no sideslip, no rotation,
    /// out of ground effect) with both stabilators at incidence `stab` and the current flaps:
    /// (lift, pitching moment about the CG, + = nose up), per pascal of dynamic pressure.
    /// The same surface model as `step`, so the alpha limiter and the instructor can work out
    /// the stick for an angle of attack like a fly-by-wire computer would.
    pub fn static_aero(&self, alpha: f32, stab: f32) -> (f32, f32) {
        let p = &self.params;
        // 1 Pa of dynamic pressure: rho = 0.02, |v| = 10
        let dir = Vec3::new(0.0, -alpha.sin(), -alpha.cos());
        let v = dir * 10.0;
        let lift_dir = Vec3::new(0.0, alpha.cos(), -alpha.sin());
        let (mut wing_cl, mut wing_area, mut sep, mut lift, mut moment) = (0.0, 0.0, 0.0, 0.0, 0.0);
        let flap = self.surfaces.flap;
        for pass in 0..2 {
            for d in &p.surfaces {
                if d.downwash != (pass == 1) || d.normal.y.abs() < 0.5 {
                    continue;
                }
                let mut alpha_off = d.incidence;
                let mut shift = 0.0;
                match d.control {
                    Control::Flaperon { .. } => shift = p.flap_tau * flap,
                    Control::Stabilator { .. } => alpha_off += stab,
                    _ => {}
                }
                if d.downwash && wing_area > 0.0 {
                    alpha_off -= p.downwash_gradient * (wing_cl / wing_area) / p.surfaces[0].cl_alpha;
                }
                let mut sf = aero::surface_force(d, v, 0.02, alpha_off, shift, 1.0);
                if d.downwash && wing_area > 0.0 {
                    sf.force *= 1.0 - p.tail_wake * sep / wing_area;
                }
                if let Control::Flaperon { .. } = d.control {
                    wing_cl += sf.coeffs.cl * d.area;
                    wing_area += d.area;
                    sep += sf.coeffs.separation * d.area;
                }
                lift += sf.force.dot(lift_dir);
                let cp = d.pos + Vec3::Z * (d.cp_shift * sf.coeffs.separation);
                moment += cp.cross(sf.force).x;
            }
        }
        (lift, moment)
    }

    /// Stabilator incidence that balances the pitching moment at `alpha` (quasi-static);
    /// clamped to the stabilator travel
    pub fn trim_stab(&self, alpha: f32) -> f32 {
        let p = &self.params;
        // more leading-edge-up incidence = more nose-down moment
        let (mut lo, mut hi) = (-p.stab_max_up, p.stab_max_down);
        if self.static_aero(alpha, lo).1 <= 0.0 {
            return lo;
        }
        if self.static_aero(alpha, hi).1 >= 0.0 {
            return hi;
        }
        for _ in 0..14 {
            let mid = 0.5 * (lo + hi);
            if self.static_aero(alpha, mid).1 > 0.0 {
                lo = mid;
            } else {
                hi = mid;
            }
        }
        0.5 * (lo + hi)
    }

    /// Pitch stick (including trim) that sets the stabilators to `stab`
    pub fn stick_for_stab(&self, stab: f32) -> f32 {
        let p = &self.params;
        if stab < 0.0 { -stab / p.stab_max_up } else { -stab / p.stab_max_down }
    }

    /// Angle of attack at which the quasi-static lift carries `n` g at dynamic pressure
    /// `qbar`; limited to the angle of maximum lift (`None` alpha cap = that angle)
    pub fn alpha_for_load(&self, n: f32, qbar: f32) -> f32 {
        let p = &self.params;
        let a_max = p.surfaces[0].alpha_crit;
        let need = n * p.mass * crate::atmosphere::GRAVITY / qbar.max(1.0);
        let sign = if need < 0.0 { -1.0 } else { 1.0 };
        let need = need.abs();
        // lift with the stabilators roughly trimmed (their share is small)
        let lift = |a: f32| (self.static_aero(a * sign, -0.25 * a * sign).0) * sign;
        if lift(a_max) <= need {
            return a_max * sign;
        }
        let (mut lo, mut hi) = (if sign > 0.0 { -0.1 } else { 0.0 }, a_max);
        for _ in 0..14 {
            let mid = 0.5 * (lo + hi);
            if lift(mid) < need {
                lo = mid;
            } else {
                hi = mid;
            }
        }
        0.5 * (lo + hi) * sign
    }

    /// Thruster forces and torques (body frame). With the assist on, translation thrusters
    /// steer the velocity onto the nose (and onto the strafe / climb speed asked for), with a
    /// feed-forward of every other force (`f_other`, body frame, gravity included unless the
    /// velocity is relative to a free-falling reference orbit), so the
    /// craft flies where it points within the thrusters' strength; slow with the throttle
    /// closed it holds a hover. Off: the inputs fire the thrusters directly (Newtonian).
    #[allow(clippy::too_many_arguments)]
    fn thrusters(th: &crate::params::ThrusterParams, c: &ControlInputs, vel: Vec3, inv: Quat, f_other: Vec3, m: f32, on_ground: bool, agl: f32, gear: f32) -> (Vec3, Vec3, Vec3, Vec3) {
        let torque_cmd = Vec3::new(c.pitch.clamp(-1.0, 1.0), -c.yaw.clamp(-1.0, 1.0), -c.roll.clamp(-1.0, 1.0));
        let torque = torque_cmd * th.torque;
        let v = inv * vel;
        let max_pos = Vec3::new(th.side, th.lift_up, th.retro);
        let max_neg = Vec3::new(th.side, th.lift_down, th.retro);
        let mut want = Vec3::new(c.strafe * th.side, if c.lift >= 0.0 { c.lift * th.lift_up } else { c.lift * th.lift_down }, 0.0);
        if c.airbrake {
            // retro thrusters against the motion along the nose
            want.z = th.retro * (v.z / 5.0).clamp(-1.0, 1.0) * -1.0;
        }
        if c.assist && !on_ground {
            let mut target = Vec3::new(c.strafe * th.strafe_speed, c.lift * th.climb_speed, v.z);
            // gear down near the ground: the descent slows for a soft touchdown
            if gear > 0.5 {
                target.y = target.y.max(-(1.2 + agl * 0.5));
            }
            let mut a = (target - v) / th.assist_tau - f_other / m;
            let hover = c.throttle < 0.02 && v.length() < th.hover_speed;
            a.z = if hover && !c.airbrake {
                (0.0 - v.z) / th.assist_tau - f_other.z / m
            } else {
                want.z / m
            };
            want = a * m;
        } else if c.assist && c.lift > 0.0 {
            // lift off: climb at the asked speed
            want.y = ((c.lift * th.climb_speed - v.y) / th.assist_tau * m - f_other.y).max(0.0);
        }
        let f = want.clamp(-max_neg, max_pos);
        let frac = Vec3::new(f.x / th.side, if f.y >= 0.0 { f.y / th.lift_up } else { f.y / th.lift_down }, f.z / th.retro);
        (f, torque, frac, torque_cmd)
    }

    /// Advance the simulation by `dt` seconds.
    pub fn step(&mut self, input: &ControlInputs, terrain: &Ground, dt: f32, events: &mut Vec<AircraftEvent>) {
        if self.crashed.is_some() {
            return;
        }
        let p = &self.params;
        let mut ctl = *input;
        // a blacked-out pilot lets go of the stick
        if self.pilot.incapacitated() {
            ctl.pitch = 0.0;
            ctl.roll = 0.0;
            ctl.yaw = 0.0;
        }
        let on_ground = self.wheels.iter().any(|w| w.contact);
        // the gear handle is locked down while weight is on the wheels
        if on_ground && self.surfaces.gear > 0.5 {
            ctl.gear_down = true;
        }
        self.controls = ctl;

        // ------------------------------------------------------------- actuators
        let s = &mut self.surfaces;
        let ail_t = ctl.roll.clamp(-1.0, 1.0) * p.aileron_max;
        s.aileron = approach(s.aileron, ail_t, p.aileron_rate, dt);
        let stick = (ctl.pitch + ctl.pitch_trim).clamp(-1.0, 1.0);
        let stab_t = if stick > 0.0 { -stick * p.stab_max_up } else { -stick * p.stab_max_down };
        s.stab_pitch = approach(s.stab_pitch, stab_t, p.stab_rate, dt);
        let flap_t = p.flap_detents[(ctl.flaps as usize).min(2)];
        s.flap = approach(s.flap, flap_t, p.flap_rate, dt);
        let rud_t = ctl.yaw.clamp(-1.0, 1.0) * p.rudder_max;
        s.rudder = approach(s.rudder, rud_t, p.rudder_rate, dt);
        s.airbrake = approach(s.airbrake, if ctl.airbrake { 1.0 } else { 0.0 }, 1.0 / p.airbrake_time, dt);
        let gear_before = s.gear;
        s.gear = approach(s.gear, if ctl.gear_down { 1.0 } else { 0.0 }, 1.0 / p.gear_time, dt);
        if ctl.gear_down != self.gear_cmd_prev {
            events.push(AircraftEvent::GearMoving { down: ctl.gear_down });
            self.gear_cmd_prev = ctl.gear_down;
        }
        if (gear_before < 1.0 && s.gear >= 1.0) || (gear_before > 0.0 && s.gear <= 0.0) {
            events.push(AircraftEvent::GearLocked { down: s.gear >= 1.0 });
        }
        let roll_in = s.aileron / p.aileron_max;
        s.flaperon_l = (s.flap + s.aileron).clamp(-0.45, 0.55);
        s.flaperon_r = (s.flap - s.aileron).clamp(-0.45, 0.55);
        s.stab_l = s.stab_pitch + roll_in * p.stab_roll;
        s.stab_r = s.stab_pitch - roll_in * p.stab_roll;
        let surfaces = *s;

        // ------------------------------------------------------------- air data
        let alt = planet::altitude(self.pos);
        let local_up = planet::up_at(self.pos);
        let rho = atmosphere::density(alt);
        let a_sound = atmosphere::speed_of_sound(alt);
        let inv = self.rot.inverse();
        let v_body = inv * self.vel;
        let tas = v_body.length();
        let mach = tas / a_sound;
        let qbar = 0.5 * rho * tas * tas;

        // ------------------------------------------------------------- engine
        self.engine.update(p, ctl.throttle, ctl.afterburner, rho, mach, dt);
        if self.engine.ab > 0.0 && !self.ab_prev {
            events.push(AircraftEvent::AfterburnerLit);
        }
        self.ab_prev = self.engine.ab > 0.0;

        // ------------------------------------------------------------- aerodynamics (body frame)
        let mut f_body = Vec3::ZERO;
        let mut t_body = Vec3::ZERO;
        let omega = self.rates;
        // ground effect on induced drag (wing height above ground / span)
        // terrain never reaches this high: skip the ground queries (orbit, high flight)
        let near_ground = alt < 12_000.0;
        let ground_h = if near_ground { (self.pos.y - terrain.surface_height(self.pos.x, self.pos.z)).max(0.5) } else { 1.0e4 };
        let ge = {
            let r = 16.0 * ground_h / p.wingspan;
            r * r / (1.0 + r * r)
        };
        let mut wing_cl = 0.0;
        let mut wing_area = 0.0;
        let mut stall_ratio_max: f32 = 0.0;
        let mut separation = 0.0;
        let mut sep_area = 0.0;
        // wings first (their lift sets the downwash at the tail)
        self.buffet_phase = self.buffet_phase.wrapping_add(1);
        let order: Vec<usize> = (0..p.surfaces.len()).filter(|&i| !p.surfaces[i].downwash).chain((0..p.surfaces.len()).filter(|&i| p.surfaces[i].downwash)).collect();
        for &i in &order {
            let d = &p.surfaces[i];
            let v_local = v_body + omega.cross(d.pos);
            let mut alpha_off = d.incidence;
            let mut shift = 0.0;
            match d.control {
                Control::Flaperon { side } => {
                    let defl = if side < 0.0 { surfaces.flaperon_l } else { surfaces.flaperon_r };
                    let flap_part = surfaces.flap;
                    shift = p.flap_tau * flap_part + p.aileron_tau * (defl - flap_part);
                }
                Control::Stabilator { side } => {
                    alpha_off += if side < 0.0 { surfaces.stab_l } else { surfaces.stab_r };
                }
                Control::Rudder => {
                    shift = -p.rudder_tau * surfaces.rudder;
                }
                Control::None => {}
            }
            if d.downwash && wing_area > 0.0 {
                let cl_w = wing_cl / wing_area;
                alpha_off -= p.downwash_gradient * cl_w / p.surfaces[0].cl_alpha;
            }
            let induced = if matches!(d.control, Control::Flaperon { .. }) { ge } else { 1.0 };
            let mut sf = aero::surface_force(d, v_local, rho, alpha_off, shift, induced);
            if d.downwash && sep_area > 0.0 {
                // the tail sits in the stalled wing's wake: it loses effectiveness
                let k = 1.0 - p.tail_wake * separation / sep_area;
                sf.force *= k;
                sf.q *= k;
            }
            if let Control::Flaperon { .. } = d.control {
                wing_cl += sf.coeffs.cl * d.area;
                wing_area += d.area;
                stall_ratio_max = stall_ratio_max.max(sf.coeffs.stall_ratio);
                separation += sf.coeffs.separation * d.area;
                sep_area += d.area;
                // buffet: separated flow shakes the panel (also breaks a perfectly symmetric stall)
                let sep = sf.coeffs.separation;
                if sep > 0.01 {
                    // mostly the same on both wings (pitch / heave), a little per panel (roll)
                    let k = (self.buffet_phase / 12) * 7;
                    let n = hash_noise(k) * 0.65 + hash_noise(k / 3 + 977) * 0.2 + hash_noise(k + i as u32 * 131) * 0.15;
                    sf.force.y += n * sep * p.buffet_force * sf.q * d.area;
                }
            }
            f_body += sf.force;
            let cp = d.pos + Vec3::Z * (d.cp_shift * sf.coeffs.separation);
            t_body += cp.cross(sf.force);
            self.surface_forces[i] = sf;
        }
        // fuselage drag (parasite + gear + flaps + airbrake + transonic wave drag)
        if tas > 0.5 {
            let vh = v_body / tas;
            let wave = {
                let m0 = p.mach_crit;
                let m1 = p.mach_peak;
                if mach <= m0 {
                    0.0
                } else if mach <= m1 {
                    smoothstep(m0, m1, mach)
                } else {
                    // slowly falls off supersonic
                    (1.0 - (mach - m1) * 0.35).max(0.55)
                }
            };
            let flap_frac = surfaces.flap / p.flap_detents[2].max(1e-3);
            let area = p.fuselage_drag_area + p.wave_drag_area * wave + p.gear_drag_area * surfaces.gear + p.flap_drag_area * flap_frac + p.airbrake_drag_area * surfaces.airbrake;
            let drag = -vh * qbar * area;
            f_body += drag;
            // airbrake sits behind the CG and a little above: slight pitch moment
            t_body += Vec3::new(0.0, 0.3, 5.5).cross(-vh * qbar * p.airbrake_drag_area * surfaces.airbrake);
            // fuselage side force (destabilising, ahead of the CG) incl. cross-flow
            let sb = (v_body.x / tas).clamp(-1.0, 1.0);
            let cb = (1.0 - sb * sb).sqrt();
            let side = Vec3::new(-(sb * cb + 0.8 * sb * sb.abs()) * qbar * p.fuselage_side_area, 0.0, 0.0);
            f_body += side;
            t_body += p.fuselage_side_pos.cross(side);
            // extra rotational damping: M = -k rho V omega
            t_body -= p.extra_damping * omega * (rho * tas);
        }
        // thrust along the nose, applied at the nozzle
        let thrust = Vec3::NEG_Z * self.engine.thrust;
        f_body += thrust;
        t_body += p.nozzle.cross(thrust);

        // ------------------------------------------------------------- landing gear (world frame)
        let omega_world = self.rot * omega;
        let mut wheel_events = Vec::new();
        let ginput = GearInput { brake: ctl.wheel_brake, steer: ctl.nose_steer, locked: surfaces.gear >= 0.999 };
        let ginput = if near_ground { ginput } else { GearInput { locked: false, ..ginput } };
        let (fg, tg) = gear::step(p, &mut self.wheels, self.pos, self.rot, self.vel, omega_world, terrain, &ginput, dt, &mut wheel_events);
        f_body += inv * fg;
        t_body += inv * tg;
        let mut crash: Option<CrashKind> = None;
        for e in wheel_events {
            match e {
                WheelEvent::Touchdown { wheel, sink, speed } => events.push(AircraftEvent::Touchdown { wheel, sink, speed }),
                WheelEvent::Collapse { .. } => crash = Some(CrashKind::HardLanding),
            }
        }

        // ------------------------------------------------------------- airframe vs ground
        for h in p.hull.iter().filter(|_| near_ground) {
            let wp = self.pos + self.rot * h.pos;
            let (surf, water) = terrain.contact(wp.x, wp.z);
            let pen = surf - wp.y;
            if pen <= 0.0 {
                continue;
            }
            let r = wp - self.pos;
            let vp = self.vel + omega_world.cross(r);
            let sink = -vp.y;
            let speed = vp.length();
            if water && speed > 4.0 {
                crash = Some(CrashKind::Water);
                continue;
            }
            if sink > p.hull_scrape_sink || (!h.scrape_ok && speed > 3.0) || pen > 0.6 {
                crash.get_or_insert(CrashKind::GroundImpact);
                continue;
            }
            // survivable scrape: stiff contact + friction
            let n = planet::up_at(wp);
            let fn_ = (2.0e6 * pen + 1.5e5 * sink.max(0.0)).max(0.0);
            let vh = vp - n * vp.dot(n);
            let fr = if vh.length() > 0.05 { -vh.normalize() * fn_ * 0.5 } else { -vh * fn_ * 10.0 };
            let fw = n * fn_ + fr;
            f_body += inv * fw;
            t_body += inv * r.cross(fw);
            if speed > 2.0 {
                events.push(AircraftEvent::Scrape { pos: wp, speed });
            }
        }
        if let Some(kind) = crash {
            let info = CrashInfo { kind, pos: self.pos, vel: self.vel };
            self.crashed = Some(info);
            events.push(AircraftEvent::Crash(info));
            self.vel = Vec3::ZERO;
            self.rates = Vec3::ZERO;
            return;
        }

        // ------------------------------------------------------------- thrusters
        let m = p.mass;
        let gravity_world = planet::gravity(self.pos) * m;
        // the reference orbit falls with the craft: relative to it, gravity is no force. It
        // fades into the ground frame through the upper air, and carries the craft along
        let blend = if self.ref_orbit.is_some() { atmosphere::space_factor(alt) } else { 0.0 };
        if self.ref_orbit.is_some() && blend != self.ref_blend {
            self.vel += self.orbit_ref_vel() * (blend - self.ref_blend);
            self.ref_blend = blend;
        }
        let v_ref = self.ref_vel();
        let f_ref = gravity_world * blend;
        if let Some(th) = &p.thrusters {
            let (f, t, frac, tfrac) = Self::thrusters(th, &ctl, self.vel - v_ref, inv, f_body + inv * (gravity_world - f_ref), m, on_ground, self.tele.radar_alt, surfaces.gear);
            f_body += f;
            t_body += t;
            self.rcs = frac;
            self.rcs_torque = tfrac;
        }

        // ------------------------------------------------------------- integrate
        let f_world = self.rot * f_body + gravity_world;
        let (v, e) = two_sum(self.vel, f_world / m * dt + self.vel_lo);
        self.vel = v;
        self.vel_lo = e;
        // vector drive (space, assist on): the velocity relative to the reference swings onto
        // the nose, keeping its speed, so the craft goes where it points; slow translation
        // (hover, strafe) is left to the thrusters
        if let Some(th) = &p.thrusters {
            let space = atmosphere::space_factor(alt);
            if ctl.assist && !on_ground && space > 0.0 && th.vector_tau > 0.0 {
                let rel = self.vel - v_ref;
                let speed = rel.length();
                let w = space * ((speed - 0.5 * th.hover_speed) / th.hover_speed).clamp(0.0, 1.0);
                if w > 0.0 {
                    let fwd = self.rot * Vec3::NEG_Z;
                    let d = rel / speed;
                    // flying backwards stays backwards (it was braked or pushed there)
                    let to = if d.dot(fwd) >= -0.5 { fwd } else { -fwd };
                    let ang = d.dot(to).clamp(-1.0, 1.0).acos();
                    if ang > 1e-4 {
                        let turn = ang * (1.0 - (-dt / th.vector_tau).exp()) * w;
                        let axis = d.cross(to).normalize_or(self.rot * Vec3::X);
                        self.vel = v_ref + Quat::from_axis_angle(axis, turn) * rel;
                        self.vel_lo = Vec3::ZERO;
                    }
                }
            }
        }
        // entry brake (in the air, assist on): coming in from space too fast for the height,
        // the speed through the air (the planet frame) bleeds off towards a safe speed, so a
        // dive from orbit slows by itself before the thick air and the ground
        self.entry_brake = 0.0;
        if let Some(th) = &p.thrusters
            && ctl.assist
            && !on_ground
            && th.entry_decel > 0.0
        {
            let air = 1.0 - atmosphere::space_factor(alt);
            let speed = self.vel.length();
            let safe = th.entry_speed + th.entry_slope * alt.max(0.0);
            if air > 0.0 && speed > safe {
                let decel = ((speed - safe) / 2.0).min(th.entry_decel) * air;
                self.vel *= (speed - decel * dt).max(safe) / speed;
                self.vel_lo = Vec3::ZERO;
                self.entry_brake = (decel / th.entry_decel).clamp(0.0, 1.0);
            }
        }
        let (q, e) = two_sum(self.pos, (self.vel + self.vel_lo) * dt + self.pos_lo);
        self.pos = q;
        self.pos_lo = e;
        let inertia = p.inertia;
        let gyro = omega.cross(inertia * omega);
        let domega = (t_body - gyro) / inertia;
        self.rates += domega * dt;
        let w = self.rot * self.rates;
        let dq = Quat::from_xyzw(w.x, w.y, w.z, 0.0) * self.rot * (0.5 * dt);
        self.rot = Quat::from_xyzw(self.rot.x + dq.x, self.rot.y + dq.y, self.rot.z + dq.z, self.rot.w + dq.w).normalize();

        // ------------------------------------------------------------- telemetry
        let accel_g = f_body / (m * GRAVITY);
        let (fwd, right, up) = (self.forward(), self.right(), self.up());
        let t = &mut self.tele;
        t.rho = rho;
        t.tas = tas;
        t.ias = tas * (rho / atmosphere::RHO0).sqrt();
        t.mach = mach;
        t.qbar = qbar;
        t.alpha = if tas > 1.0 { (-v_body.y).atan2(-v_body.z) } else { 0.0 };
        t.beta = if tas > 1.0 { (v_body.x / tas).clamp(-1.0, 1.0).asin() } else { 0.0 };
        t.accel_g = accel_g;
        t.nz = accel_g.y;
        t.nz_smooth += (t.nz - t.nz_smooth) * (1.0 - (-dt * 8.0).exp());
        t.nz_max = t.nz_max.max(t.nz_smooth);
        t.altitude = alt;
        let surf_y = terrain.surface_height(self.pos.x, self.pos.z);
        t.agl = self.pos.y - surf_y;
        let lowest = p.gear.iter().map(|g| (self.pos + self.rot * (g.attach - Vec3::Y * (g.length + g.wheel_radius))).y).fold(f32::MAX, f32::min);
        t.radar_alt = (lowest - surf_y).max(0.0);
        let lu = local_up;
        t.vertical_speed = self.vel.dot(lu);
        t.heading = fwd.x.atan2(-fwd.z).to_degrees().rem_euclid(360.0);
        t.pitch = fwd.dot(lu).clamp(-1.0, 1.0).asin().to_degrees();
        // bank: angle of the right wing below the horizon, with inverted flight handled
        t.bank = (-right.dot(lu)).atan2(up.dot(lu)).to_degrees();
        let sp = self.vel.length();
        t.fpa = if sp > 1.0 { (self.vel.dot(lu) / sp).clamp(-1.0, 1.0).asin().to_degrees() } else { 0.0 };
        t.track = if sp > 1.0 { self.vel.x.atan2(-self.vel.z).to_degrees().rem_euclid(360.0) } else { t.heading };
        t.wheels_down = self.wheels.iter().filter(|w| w.contact).count() as u8;
        t.on_ground = t.wheels_down > 0;
        t.stall_warning = if t.on_ground || tas < 20.0 { 0.0 } else { smoothstep(0.78, 0.95, stall_ratio_max) };
        t.stall = if sep_area > 0.0 { separation / sep_area } else { 0.0 };
        t.buffet = (t.stall * 1.4 + smoothstep(0.85, 1.0, stall_ratio_max) * 0.3).min(1.0) * smoothstep(20.0, 60.0, tas);
        t.thrust = self.engine.thrust;
        t.cl = if qbar > 1.0 { wing_cl / p.wing_area } else { 0.0 };
        let nz = t.nz_smooth;
        self.pilot.update(p, nz, dt);
    }
}
