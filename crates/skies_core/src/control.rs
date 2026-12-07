//! Pilot aids that only move the stick: the "instructor" (mouse aim: fly towards a point on the
//! screen) and the alpha / G limiter. Neither touches the physics: they compute
//! `ControlInputs` from the aircraft state exactly as a (very good) human would, so control
//! surface rates, stall, energy loss and G-LOC all still happen.
use crate::aero::smoothstep;
use crate::aircraft::{Aircraft, ControlInputs};
use crate::atmosphere::GRAVITY;
use glam::Vec3;

/// Dynamic pressure the gains are tuned at (Pa): ~150 m/s at sea level
const Q_REF: f32 = 13_800.0;
/// Speed the roll gains are tuned at (m/s)
const V_REF: f32 = 150.0;
/// Fly-by-wire roll: full-stick roll rate (rad/s), the airframe's steady roll rate per unit
/// deflection and per m/s of indicated airspeed (flight lab: about 1.15 deg/s per m/s), and
/// the proportional gain on the roll-rate error
const ROLL_RATE_MAX: f32 = 200.0 * std::f32::consts::PI / 180.0;
const ROLL_GAIN: f32 = 0.020;
const ROLL_P: f32 = 1.5;

/// The aircraft's quasi-static pitch map (lift and trim stick against angle of attack) for
/// the current flap setting, tabulated from `Aircraft::static_aero` and rebuilt when the flaps
/// move. Lets the limiter and the instructor find "the stick for this alpha" and "the alpha
/// for this load factor" cheaply every physics step.
#[derive(Clone, Debug, Default)]
pub struct StaticMap {
    flap: f32,
    /// alpha (rad) at index i = A0 + i * STEP
    lift: Vec<f32>,
    stick: Vec<f32>,
    /// Index of maximum lift (positive / negative side)
    i_max: usize,
    i_min: usize,
}

impl StaticMap {
    const A0: f32 = -0.42;
    const STEP: f32 = 0.0087;
    const N: usize = 145;

    fn alpha(i: usize) -> f32 {
        Self::A0 + i as f32 * Self::STEP
    }

    /// Rebuild if the flaps moved
    pub fn update(&mut self, a: &Aircraft) {
        if !self.lift.is_empty() && (a.surfaces.flap - self.flap).abs() < 0.004 {
            return;
        }
        self.flap = a.surfaces.flap;
        self.lift.clear();
        self.stick.clear();
        for i in 0..Self::N {
            let al = Self::alpha(i);
            let st = a.trim_stab(al);
            self.lift.push(a.static_aero(al, st).0);
            self.stick.push(a.stick_for_stab(st));
        }
        let zero = ((0.0 - Self::A0) / Self::STEP) as usize;
        self.i_max = (zero..Self::N).max_by(|&x, &y| self.lift[x].total_cmp(&self.lift[y])).unwrap_or(Self::N - 1);
        self.i_min = (0..=zero).min_by(|&x, &y| self.lift[x].total_cmp(&self.lift[y])).unwrap_or(0);
    }

    /// Angle of attack of maximum lift
    pub fn alpha_max_lift(&self) -> f32 {
        Self::alpha(self.i_max)
    }

    /// Angle of attack where the lift carries `n` g at dynamic pressure `qbar` (limited to the
    /// angles of maximum / minimum lift)
    pub fn alpha_for_load(&self, a: &Aircraft, n: f32, qbar: f32) -> f32 {
        let need = n * a.params.mass * GRAVITY / qbar.max(1.0);
        let (lo, hi) = (self.i_min, self.i_max);
        if need >= self.lift[hi] {
            return Self::alpha(hi);
        }
        if need <= self.lift[lo] {
            return Self::alpha(lo);
        }
        // the lift rises monotonically between the two extremes
        let mut i = lo;
        while i + 1 < hi && self.lift[i + 1] < need {
            i += 1;
        }
        let (l0, l1) = (self.lift[i], self.lift[i + 1]);
        let f = if (l1 - l0).abs() > 1e-6 { ((need - l0) / (l1 - l0)).clamp(0.0, 1.0) } else { 0.0 };
        Self::alpha(i) + f * Self::STEP
    }

    /// Pitch stick (including trim) that trims the aircraft at `alpha`
    pub fn stick_for_alpha(&self, alpha: f32) -> f32 {
        let x = ((alpha - Self::A0) / Self::STEP).clamp(0.0, (Self::N - 1) as f32 - 1e-3);
        let i = x as usize;
        let f = x - i as f32;
        self.stick[i] * (1.0 - f) + self.stick[i + 1] * f
    }
}

/// Alpha / G limiter, fly-by-wire style: from the aircraft's own quasi-static aerodynamics it
/// works out the angle of attack where the load factor would reach the G limit at the current
/// dynamic pressure (or the alpha limit, whichever comes first) and the stick that trims the
/// aircraft there, and never lets the pitch stick go past that. While the angle of attack is
/// still rising quickly the ceiling is lowered a little, to catch the short-period overshoot.
/// The aircraft still bleeds energy, and with the limiter off it stalls and over-stresses.
#[derive(Clone, Debug)]
pub struct Limiter {
    pub enabled: bool,
    /// How hard the limiter is working (0..1), for the HUD
    pub active: f32,
    prev_alpha: f32,
    alpha_rate: f32,
    /// Slow corrections of the stick limits for what the static model misses (pitch-rate
    /// damping in a sustained turn, thrust): integrate the remaining alpha / G margin while
    /// the limit holds the stick
    corr_hi: f32,
    corr_lo: f32,
    map: StaticMap,
}

impl Default for Limiter {
    fn default() -> Self {
        Limiter { enabled: true, active: 0.0, prev_alpha: 0.0, alpha_rate: 0.0, corr_hi: 0.0, corr_lo: 0.0, map: StaticMap::default() }
    }
}

impl Limiter {
    pub fn reset(&mut self) {
        self.active = 0.0;
        self.alpha_rate = 0.0;
        self.corr_hi = 0.0;
        self.corr_lo = 0.0;
    }

    /// Fly-by-wire roll: the stick commands a roll rate (full stick = `ROLL_RATE_MAX`) at any
    /// speed, and a centred stick holds the bank. Feed-forward from the airframe's roll
    /// response (steady roll rate per unit deflection grows with airspeed) plus a proportional
    /// correction. Direct below flying speed and on the ground, and when the limiter is off.
    pub fn roll(&self, a: &Aircraft, stick: f32) -> f32 {
        if !self.enabled {
            return stick;
        }
        let ias = a.tele.ias;
        let fbw = if a.tele.on_ground { 0.0 } else { smoothstep(35.0, 60.0, ias) };
        if fbw <= 0.0 {
            return stick;
        }
        let p_cmd = stick.clamp(-1.0, 1.0) * ROLL_RATE_MAX;
        let d = (p_cmd + ROLL_P * (p_cmd - a.roll_rate())) / (ROLL_GAIN * ias.max(20.0));
        stick + (d.clamp(-1.0, 1.0) - stick) * fbw
    }

    /// Limit a pitch stick command (+ = nose up, including trim)
    pub fn apply(&mut self, a: &Aircraft, stick: f32, dt: f32) -> f32 {
        let t = &a.tele;
        let rate = (t.alpha - self.prev_alpha) / dt.max(1e-4);
        self.prev_alpha = t.alpha;
        self.alpha_rate += (rate - self.alpha_rate) * (1.0 - (-dt * 30.0).exp());
        if !self.enabled || t.on_ground || t.tas < 25.0 {
            self.active = 0.0;
            self.corr_hi = 0.0;
            self.corr_lo = 0.0;
            return stick;
        }
        let p = &a.params;
        let qbar = t.qbar.max(300.0);
        self.map.update(a);
        let a_hi = self.map.alpha_for_load(a, p.limit_g, qbar).min(p.limit_alpha);
        let a_lo = self.map.alpha_for_load(a, p.limit_g_neg, qbar).max(-p.limit_alpha * 0.6);
        let lead = 0.18;
        let s_hi0 = self.map.stick_for_alpha(a_hi) + self.corr_hi;
        let s_lo0 = self.map.stick_for_alpha(a_lo) + self.corr_lo;
        let s_hi = s_hi0 - lead * self.alpha_rate.max(0.0);
        let s_lo = s_lo0 - lead * self.alpha_rate.min(0.0);
        let out = if s_lo < s_hi { stick.clamp(s_lo, s_hi) } else { stick };
        // margins to the limits (rad of alpha; the G margin counts as alpha at ~1 deg per g)
        let k_g = 1f32.to_radians();
        let m_hi = (a_hi - t.alpha).min((p.limit_g - t.nz) * k_g);
        let m_lo = (t.alpha - a_lo).min((t.nz - p.limit_g_neg) * k_g);
        let decay = 1.0 - (-dt * 0.7).exp();
        if stick >= s_hi0 - 0.02 && t.alpha > a_hi - 6f32.to_radians() {
            self.corr_hi = (self.corr_hi + m_hi * 1.2 * dt).clamp(-0.15, 0.35);
        } else {
            self.corr_hi -= self.corr_hi * decay;
        }
        if stick <= s_lo0 + 0.02 && t.alpha < a_lo + 6f32.to_radians() {
            self.corr_lo = (self.corr_lo - m_lo * 1.2 * dt).clamp(-0.35, 0.15);
        } else {
            self.corr_lo -= self.corr_lo * decay;
        }
        let target = if (out - stick).abs() > 0.01 { 1.0 } else { 0.0 };
        self.active += (target - self.active) * (1.0 - (-dt * 6.0).exp());
        out
    }
}

/// Which part of the aircraft the instructor points at the target
#[derive(Clone, Copy, Debug, PartialEq)]
pub enum AimPoint {
    /// The nose (gun line)
    Nose,
    /// The velocity vector (where the aircraft actually goes)
    FlightPath,
}

/// Mouse-aim flight instructor: flies the aircraft towards a world direction using only the
/// stick and rudder. Rolls to put the target above the canopy and pulls (or pushes gently for
/// small corrections below the nose), levels the wings when the target is close to the nose,
/// coordinates with the rudder. On the ground it steers with the rudder / nose wheel and lifts
/// the nose when the target is above the horizon.
#[derive(Clone, Debug)]
pub struct Instructor {
    pub aim: AimPoint,
    /// Pitch integrator (stick)
    pub pitch_i: f32,
    /// Pushing over (target below the nose, close): aim negative lift at it
    push: bool,
    /// Smoothed airborne factor (0 = on wheels)
    air: f32,
    /// Last commanded load factor (telemetry / tests)
    pub n_cmd: f32,
    /// Rotation integrator on the ground
    ground_i: f32,
    map: StaticMap,
}

impl Default for Instructor {
    fn default() -> Self {
        Instructor { aim: AimPoint::FlightPath, pitch_i: 0.0, push: false, air: 0.0, n_cmd: 1.0, ground_i: 0.0, map: StaticMap::default() }
    }
}

impl Instructor {
    pub fn reset(&mut self, a: &Aircraft) {
        self.pitch_i = 0.0;
        self.ground_i = 0.0;
        self.push = false;
        self.air = if a.tele.on_ground || a.wheels.iter().any(|w| w.contact) { 0.0 } else { 1.0 };
        self.n_cmd = 1.0;
    }

    /// Write pitch / roll / yaw / nose steering into `c` to fly towards `target` (world unit
    /// direction). Throttle, gear, flaps and brakes are left to the player. The limiter (if
    /// any) is applied by the caller afterwards.
    pub fn update(&mut self, a: &Aircraft, target: Vec3, c: &mut ControlInputs, dt: f32) {
        let t = &a.tele;
        let on_ground = a.wheels.iter().any(|w| w.contact);
        let air_t = if on_ground { 0.0 } else { 1.0 };
        self.air += (air_t - self.air) * (1.0 - (-dt / if on_ground { 0.15 } else { 1.0 }).exp());
        let v = t.tas;
        let qbar = t.qbar.max(1500.0);
        let sched = (Q_REF / qbar).clamp(0.3, 4.0);

        // ---------------------------------------------------------------- ground handling
        // heading error (horizontal) and target elevation above the horizon
        let fwd = a.forward();
        let flat_f = Vec3::new(fwd.x, 0.0, fwd.z).normalize_or(Vec3::NEG_Z);
        let flat_t = Vec3::new(target.x, 0.0, target.z).normalize_or(flat_f);
        let hdg_err = flat_f.cross(flat_t).y.atan2(flat_f.dot(flat_t)); // + = target to the left
        let tgt_elev = target.y.clamp(-1.0, 1.0).asin();
        let nose_elev = fwd.y.clamp(-1.0, 1.0).asin();
        let yaw_rate = a.yaw_rate();
        let g_yaw = (-hdg_err * 2.5 - yaw_rate * 0.8).clamp(-1.0, 1.0);
        // rotation: hold the nose at the target elevation (never pushing the nose wheel down,
        // never past the tail-strike attitude)
        let rot_target = tgt_elev.clamp(0.0, 12f32.to_radians());
        let rot_err = (rot_target - nose_elev).clamp(-0.3, 0.3);
        if on_ground && rot_target > 0.03 {
            self.ground_i = (self.ground_i + rot_err * 2.5 * dt).clamp(-0.3, 1.0);
        } else {
            self.ground_i *= 1.0 - (dt * 2.0).min(1.0);
        }
        let g_pitch = (rot_err * 8.0 - a.pitch_rate() * 2.5 + self.ground_i).clamp(-0.3, 1.0);
        let g_roll = (-t.bank.to_radians() * 2.0 + a.roll_rate() * -0.3).clamp(-1.0, 1.0);

        // ---------------------------------------------------------------- flight
        // Acceleration command: turn the aim axis (velocity vector or nose) towards the target
        // at a rate proportional to the angle, add what gravity needs, and fly the resulting
        // lift vector: roll it into place, then pull it as a load factor. Level turns come out
        // coordinated, and near the target the wings level by themselves.
        let p = &a.params;
        let u = match self.aim {
            AimPoint::FlightPath if v > 20.0 => a.vel.normalize_or(fwd),
            _ => fwd,
        };
        let cosang = u.dot(target);
        // (atan2 keeps small angles accurate; acos near 1 does not)
        let ang = u.cross(target).length().atan2(cosang);
        let e = target - u * cosang;
        let e_hat = if e.length() > 1e-5 {
            e.normalize()
        } else {
            // target straight behind: turn the way the lift already points
            a.up()
        };
        // path-turn gain: brisk at speed, gentler when slow (the flight path answers slower)
        let k_path = 0.9 + 0.7 * smoothstep(90.0, 200.0, v);
        let w_des = (ang * k_path).min(0.75);
        let vv = v.max(40.0);
        let a_des = e_hat * (w_des * vv);
        let lift = a_des + Vec3::Y * GRAVITY;
        let lift_perp = lift - u * u.dot(lift);
        let n_mag = lift_perp.length() / GRAVITY;
        let up_cur = a.up() - u * u.dot(a.up());
        let up_cur = up_cur.normalize_or(Vec3::Y);
        let mut des_up = if n_mag > 0.05 { lift_perp / (n_mag * GRAVITY) } else { up_cur };
        let mut n_des = n_mag;
        // signed roll angle from the current lift direction to the desired one
        let roll_to = |d: Vec3| up_cur.cross(d).dot(u).atan2(up_cur.dot(d));
        let mut phi_err = roll_to(des_up);
        // pushing over instead of rolling inverted: small corrections below the nose
        let push_ok = des_up.dot(Vec3::Y) < 0.0 && ang < 25f32.to_radians();
        if self.push {
            if !push_ok || n_mag > 2.5 {
                self.push = false;
            }
        } else if push_ok && phi_err.abs() > 100f32.to_radians() && n_mag < 1.8 {
            self.push = true;
        }
        if self.push {
            des_up = -des_up;
            n_des = -n_mag;
            phi_err = roll_to(des_up);
        }
        // while the lift vector is far from where it should be, don't pull hard
        let align = smoothstep(-0.2, 0.8, phi_err.cos());
        let n_base = up_cur.dot(Vec3::Y).clamp(-1.0, 1.0);
        n_des = n_base + (n_des - n_base) * align;
        n_des = n_des.clamp(p.limit_g_neg - 0.5, p.limit_g + 2.5);
        self.n_cmd = n_des;
        let p_max = 4.0;
        let p_des = (phi_err * 3.0).clamp(-p_max, p_max);
        let roll_sched = (V_REF / v.max(40.0)).clamp(0.5, 3.0);
        let f_roll = ((p_des - a.roll_rate()) * 0.55 * roll_sched).clamp(-1.0, 1.0);
        // pitch: model-based feed-forward (the angle of attack that carries the commanded
        // load, and the stick that trims the aircraft there, from the aircraft's own
        // quasi-static aerodynamics) plus a small PI on the load factor for what that model
        // misses (pitch rate, thrust, transients) and pitch-rate damping
        let n_err = n_des - t.nz;
        let q_des = (n_des - n_base) * GRAVITY / vv;
        self.map.update(a);
        let alpha_des = self.map.alpha_for_load(a, n_des, t.qbar.max(300.0));
        let stick_ff = self.map.stick_for_alpha(alpha_des);
        self.pitch_i = (self.pitch_i + n_err * 0.05 * sched.min(2.0) * dt).clamp(-0.5, 0.5);
        let q_corr = q_des - a.pitch_rate();
        let f_pitch = (stick_ff + self.pitch_i + n_err * 0.01 * sched.min(2.0) + q_corr * 0.3 * sched.clamp(0.5, 2.0)).clamp(-1.0, 1.0);
        // rudder: coordinate (kill sideslip) and damp yaw
        let f_yaw = (t.beta * 3.0 * sched.min(2.0) - yaw_rate * 0.6 * sched.min(2.0)).clamp(-1.0, 1.0);

        // ---------------------------------------------------------------- blend ground / air
        // (stick values above are totals including trim)
        let k = self.air;
        if k < 0.999 {
            self.pitch_i *= k;
        }
        c.pitch = ((g_pitch * (1.0 - k) + f_pitch * k) - c.pitch_trim).clamp(-1.0, 1.0);
        c.roll = (g_roll * (1.0 - k) + f_roll * k).clamp(-1.0, 1.0);
        c.yaw = (g_yaw * (1.0 - k) + f_yaw * k).clamp(-1.0, 1.0);
        c.nose_steer = if on_ground { g_yaw } else { 0.0 };
    }
}

impl Instructor {
    /// Tell the instructor the limiter changed its pitch command by `delta` (stick units), so
    /// its integrator doesn't wind up against the limit (back-calculation)
    pub fn limited(&mut self, delta: f32) {
        if delta.abs() > 1e-4 {
            self.pitch_i = (self.pitch_i + delta * 0.5).clamp(-1.0, 1.0);
        }
    }
}

/// Who moves the control surfaces
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum ControlMode {
    /// The instructor flies towards the player's aim direction
    Instructor,
    /// Stick and pedals go straight to the surfaces
    Manual,
}

/// The player's flight controls for one physics step. In instructor mode the instructor flies
/// towards the aim direction; stick input on the pitch or roll axis takes that axis over (the
/// aim should then follow the flight path, see `overriding`), and the pedals add to the
/// instructor's rudder. In manual mode the stick goes straight to the surfaces. The alpha / G
/// limiter, if enabled, filters the pitch in both modes.
#[derive(Clone, Debug)]
pub struct FlightControl {
    pub mode: ControlMode,
    pub inst: Instructor,
    pub lim: Limiter,
    /// The stick is overriding the instructor (pitch or roll)
    pub overriding: bool,
}

impl Default for FlightControl {
    fn default() -> Self {
        FlightControl { mode: ControlMode::Instructor, inst: Instructor::default(), lim: Limiter::default(), overriding: false }
    }
}

impl FlightControl {
    pub fn reset(&mut self, a: &Aircraft) {
        self.inst.reset(a);
        self.lim.reset();
        self.overriding = false;
    }

    /// Controls for the next step from the player's `pilot` inputs (throttle, gear, brakes...
    /// and stick / pedals) and the aim direction (world, unit; instructor mode only)
    pub fn controls(&mut self, a: &Aircraft, pilot: &ControlInputs, aim: Vec3, dt: f32) -> ControlInputs {
        let mut c = *pilot;
        let instructor = self.mode == ControlMode::Instructor && a.crashed.is_none();
        let mut pitch_override = false;
        if instructor {
            let pitch_i = self.inst.pitch_i;
            self.inst.update(a, aim, &mut c, dt);
            pitch_override = pilot.pitch.abs() > 0.02;
            let roll_override = pilot.roll.abs() > 0.02;
            if pitch_override {
                c.pitch = pilot.pitch;
                self.inst.pitch_i = pitch_i;
            }
            if roll_override {
                c.roll = self.lim.roll(a, pilot.roll);
            }
            c.yaw = (c.yaw + pilot.yaw).clamp(-1.0, 1.0);
            c.nose_steer = (c.nose_steer + pilot.nose_steer).clamp(-1.0, 1.0);
            self.overriding = pitch_override || roll_override;
        } else {
            self.overriding = false;
            if a.crashed.is_none() {
                c.roll = self.lim.roll(a, pilot.roll);
            }
        }
        let want = c.pitch + c.pitch_trim;
        let got = self.lim.apply(a, want, dt);
        if instructor && !pitch_override {
            self.inst.limited(got - want);
        }
        c.pitch = got - c.pitch_trim;
        c
    }
}

/// Simple flight director for scripted flying (tests, the flight lab, a second aircraft):
/// holds an altitude / heading through the instructor by aiming the flight path.
pub fn direction_for(a: &Aircraft, heading_deg: f32, altitude: f32) -> Vec3 {
    let err = altitude - a.pos.y;
    let climb = (err * 0.004).clamp(-0.25, 0.25) - a.vel.y.clamp(-50.0, 50.0) * 0.002;
    let h = heading_deg.to_radians();
    let flat = Vec3::new(h.sin(), 0.0, -h.cos());
    (flat * climb.cos() + Vec3::Y * climb.sin()).normalize()
}
