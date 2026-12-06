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
use crate::terrain::Terrain;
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
}

impl Default for ControlInputs {
    fn default() -> Self {
        ControlInputs { pitch: 0.0, roll: 0.0, yaw: 0.0, throttle: 0.0, afterburner: false, wheel_brake: 0.0, airbrake: false, flaps: 0, gear_down: true, nose_steer: 0.0, pitch_trim: 0.0 }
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

    /// Advance the simulation by `dt` seconds.
    pub fn step(&mut self, input: &ControlInputs, terrain: &Terrain, dt: f32, events: &mut Vec<AircraftEvent>) {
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
        let rho = atmosphere::density(self.pos.y);
        let a_sound = atmosphere::speed_of_sound(self.pos.y);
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
        let ground_h = (self.pos.y - terrain.surface_height(self.pos.x, self.pos.z)).max(0.5);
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
            if let Control::Flaperon { .. } = d.control {
                wing_cl += sf.coeffs.cl * d.area;
                wing_area += d.area;
                stall_ratio_max = stall_ratio_max.max(sf.coeffs.stall_ratio);
                separation += sf.coeffs.separation * d.area;
                sep_area += d.area;
                // buffet: separated flow shakes the panel (also breaks a perfectly symmetric stall)
                let sep = sf.coeffs.separation;
                if sep > 0.01 {
                    let k = (self.buffet_phase / 12) as u32 * 7 + i as u32 * 131;
                    let n = hash_noise(k) * 0.6 + hash_noise(k / 3 + 977) * 0.4;
                    sf.force.y += n * sep * 0.12 * sf.q * d.area;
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
        for h in &p.hull {
            let wp = self.pos + self.rot * h.pos;
            let ground = terrain.height(wp.x, wp.z);
            let water = ground < terrain.water_level;
            let surf = ground.max(terrain.water_level);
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
            let n = Vec3::Y;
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

        // ------------------------------------------------------------- integrate
        let m = p.mass;
        let gravity_world = Vec3::new(0.0, -GRAVITY * m, 0.0);
        let f_world = self.rot * f_body + gravity_world;
        self.vel += f_world / m * dt;
        self.pos += self.vel * dt;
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
        t.altitude = self.pos.y;
        t.agl = self.pos.y - terrain.surface_height(self.pos.x, self.pos.z);
        let lowest = p.gear.iter().map(|g| (self.pos + self.rot * (g.attach - Vec3::Y * (g.length + g.wheel_radius))).y).fold(f32::MAX, f32::min);
        t.radar_alt = (lowest - terrain.surface_height(self.pos.x, self.pos.z)).max(0.0);
        t.vertical_speed = self.vel.y;
        t.heading = fwd.x.atan2(-fwd.z).to_degrees().rem_euclid(360.0);
        t.pitch = fwd.y.clamp(-1.0, 1.0).asin().to_degrees();
        // bank: angle of the right wing below the horizon, with inverted flight handled
        t.bank = (-right.y).atan2(up.y).to_degrees();
        let sp = self.vel.length();
        t.fpa = if sp > 1.0 { (self.vel.y / sp).clamp(-1.0, 1.0).asin().to_degrees() } else { 0.0 };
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
