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

/// Alpha / G limiter: lowers (or raises) the pitch stick in proportion to how far the
/// predicted angle of attack / load factor would go past the limits. The prediction leads with
/// the pitch rate, so the limiter catches a fast pull before it overshoots much; being
/// proportional it never winds up. Like a real FBW limiter it can overshoot a little on a
/// violent pull at high speed.
#[derive(Clone, Debug)]
pub struct Limiter {
    pub enabled: bool,
    /// How hard the limiter is working (0..1), for the HUD
    pub active: f32,
    /// Smoothed correction (stick units)
    corr: f32,
}

impl Default for Limiter {
    fn default() -> Self {
        Limiter { enabled: true, active: 0.0, corr: 0.0 }
    }
}

impl Limiter {
    pub fn reset(&mut self) {
        self.active = 0.0;
        self.corr = 0.0;
    }

    /// Limit a pitch stick command (+ = nose up, including trim)
    pub fn apply(&mut self, a: &Aircraft, stick: f32, dt: f32) -> f32 {
        if !self.enabled || a.tele.on_ground || a.tele.tas < 25.0 {
            self.reset();
            return stick;
        }
        let p = &a.params;
        let t = &a.tele;
        let v = t.tas.max(30.0);
        let q = a.pitch_rate();
        // predicted alpha / load factor a moment ahead
        let a_pred = t.alpha + q * 0.12;
        let n_pred = t.nz + q * v / GRAVITY * 0.10;
        let over_a = (a_pred - p.limit_alpha).to_degrees() * 0.22;
        let over_g = (n_pred - p.limit_g) * 0.30;
        let under_g = (p.limit_g_neg - n_pred) * 0.45;
        let mut corr = 0.0f32;
        if stick > -0.2 {
            corr -= over_a.max(over_g).max(0.0);
        }
        if stick < 0.2 {
            corr += under_g.max(0.0);
        }
        // a touch of smoothing against sensor jitter (buffet)
        self.corr += (corr - self.corr) * (1.0 - (-dt * 40.0).exp());
        let mut out = stick + self.corr;
        // never push (pull) harder than needed to come back inside
        out = out.clamp(stick.min(-0.3), stick.max(0.3));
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
}

impl Default for Instructor {
    fn default() -> Self {
        Instructor { aim: AimPoint::FlightPath, pitch_i: 0.0, push: false, air: 0.0, n_cmd: 1.0, ground_i: 0.0 }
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
        let w_des = (ang * 1.6).min(0.75);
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
        // PI on load factor with a lead from the pitch rate, scheduled by dynamic pressure
        let n_err = n_des - t.nz;
        let q_des = (n_des - n_base) * GRAVITY / vv;
        self.pitch_i = (self.pitch_i + n_err * 0.10 * sched * dt).clamp(-1.0, 1.0);
        let q_corr = q_des - a.pitch_rate();
        let f_pitch = (self.pitch_i + n_err * 0.035 * sched + q_corr * 0.35 * sched).clamp(-1.0, 1.0);
        // rudder: coordinate (kill sideslip) and damp yaw
        let f_yaw = (t.beta * 3.0 * sched.min(2.0) - yaw_rate * 0.6 * sched.min(2.0)).clamp(-1.0, 1.0);

        // ---------------------------------------------------------------- blend ground / air
        let k = self.air;
        if k < 0.999 {
            // keep the integrator in step with what the ground mode is doing
            self.pitch_i = self.pitch_i * k + g_pitch * (1.0 - k);
        }
        c.pitch = (g_pitch * (1.0 - k) + f_pitch * k).clamp(-1.0, 1.0);
        c.roll = (g_roll * (1.0 - k) + f_roll * k).clamp(-1.0, 1.0);
        c.yaw = (g_yaw * (1.0 - k) + f_yaw * k).clamp(-1.0, 1.0);
        c.nose_steer = if on_ground { g_yaw } else { 0.0 };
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
