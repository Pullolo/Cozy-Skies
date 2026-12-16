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
const ROLL_GAIN: f32 = 0.028;
const ROLL_P: f32 = 1.5;
/// Most negative load factor the arcade instructor pushes to (a target below the nose)
const ARCADE_PUSH_G: f32 = -2.2;
/// Instructor pitch anticipation (s): of the flight path's turn rate and of the alpha rate
const TAU_PATH: f32 = 0.4;
const TAU_ALPHA: f32 = 0.15;
/// Aim motion feed-forward: filter time constant (s) and largest rate used (rad/s)
const AIM_RATE_TAU: f32 = 0.08;
const AIM_RATE_MAX: f32 = 0.5;
/// Below about this angle off (rad) the instructor steers by small corrections (sideways
/// error -> bank, vertical -> load), above twice it by the lift direction
const SMALL_ANG: f32 = 0.21;
/// Small corrections: path turn rate per rad of sideways error (1/s)
const K_LAT: f32 = 1.8;
/// ... and anticipation of the path's sideways swing (s)
const TAU_LAT: f32 = 0.3;
/// ... and at most this much bank per unit of sideways error
const LAT_BANK: f32 = 12.0;
/// Roll-rate command per rad of bank error (1/s)
const ROLL_K: f32 = 4.0;
/// ... and anticipation of the roll still to come (s)
const TAU_ROLL: f32 = 0.14;
/// Fastest change of the instructor's load-factor command (g/s)
const G_ONSET: f32 = 10.0;
/// ... and back towards 1 g
const G_RELEASE: f32 = 12.0;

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

    /// Most load factor the lift can carry at dynamic pressure `qbar` without going past
    /// `alpha_lim`
    pub fn max_load(&self, a: &Aircraft, alpha_lim: f32, qbar: f32) -> f32 {
        let x = ((alpha_lim - Self::A0) / Self::STEP).clamp(0.0, self.i_max as f32);
        let i = (x as usize).min(Self::N - 2);
        let f = x - i as f32;
        let lift = self.lift[i] * (1.0 - f) + self.lift[i + 1] * f;
        lift * qbar / (a.params.mass * GRAVITY)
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
/// stick and rudder, arcade style: banks only as far as the turn needs (rudder for small
/// sideways offsets), rolls then pulls for big turns, pushes over with the wings level for a
/// target below the nose from level flight (but pulls through a roll the player is already
/// in), and shapes the load so nothing porpoises. On the ground it steers with the rudder /
/// nose wheel and lifts the nose when the target is above the horizon.
#[derive(Clone, Debug)]
pub struct Instructor {
    pub aim: AimPoint,
    /// Pitch integrator (stick)
    pub pitch_i: f32,
    /// Way round for a half-turn roll (0 = none chosen), so it doesn't dither
    roll_dir: f32,
    /// Pushing over (target below the nose): negative lift at it instead of rolling over
    push: bool,
    /// Small corrections flown upside down (pulling towards a target below while inverted)
    inv: bool,
    /// Last target and its filtered angular velocity (rad/s, world): the mouse's motion,
    /// fed forward so a moving aim is led rather than chased
    prev_target: Vec3,
    aim_w: Vec3,
    /// Smoothed airborne factor (0 = on wheels)
    air: f32,
    /// Last commanded load factor (telemetry / tests)
    pub n_cmd: f32,
    /// Most load factor the instructor asks for (AI traffic flies gently; the player gets the
    /// airframe's limit)
    pub max_g: f32,
    /// The fly-by-wire limits are on: ask for no more load than they allow (with them off
    /// the instructor pulls past the limits, and the aircraft can over-G and stall)
    pub limits: bool,
    /// Rotation integrator on the ground
    ground_i: f32,
    map: StaticMap,
}

impl Default for Instructor {
    fn default() -> Self {
        Instructor { aim: AimPoint::FlightPath, pitch_i: 0.0, roll_dir: 0.0, push: false, inv: false, prev_target: Vec3::ZERO, aim_w: Vec3::ZERO, air: 0.0, n_cmd: 1.0, max_g: f32::INFINITY, limits: true, ground_i: 0.0, map: StaticMap::default() }
    }
}

impl Instructor {
    pub fn reset(&mut self, a: &Aircraft) {
        self.pitch_i = 0.0;
        self.ground_i = 0.0;
        self.roll_dir = 0.0;
        self.push = false;
        self.inv = false;
        self.prev_target = Vec3::ZERO;
        self.aim_w = Vec3::ZERO;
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
        // Arcade mouse aim (War Thunder style): bank to point the lift where the turn towards
        // the target wants it (pushing over instead of rolling inverted for a target below),
        // and point the nose at the target with a pitch-rate command. Small offsets are flown
        // like an autopilot (sideways error -> bank, vertical -> load), and the aim's own
        // motion is fed forward so a moving aim is led rather than chased.
        // low-speed protection (arcade): the slower the jet, the less steeply the instructor
        // lets it climb (from any angle at 450 km/h to 5 deg down at 230 km/h), so it never
        // hangs on the edge of a stall, and doesn't over-rotate after takeoff
        let max_el = (-5f32 + 95.0 * smoothstep(230.0, 450.0, t.ias * 3.6)).to_radians();
        let el = target.y.clamp(-1.0, 1.0).asin();
        let target = if el > max_el && self.air > 0.5 {
            let flat = Vec3::new(target.x, 0.0, target.z).normalize_or(flat_f);
            flat * max_el.cos() + Vec3::Y * max_el.sin()
        } else {
            target
        };
        // how fast the aim moves (the mouse updates once a frame and the instructor runs at
        // the physics rate: filtered; a jump, like a reset, is not a rate)
        if self.prev_target != Vec3::ZERO && dt > 0.0 {
            let cr = self.prev_target.cross(target);
            let step = cr.length().atan2(self.prev_target.dot(target));
            let w_inst = if step < 0.15 { cr.normalize_or_zero() * (step / dt) } else { Vec3::ZERO };
            self.aim_w += (w_inst - self.aim_w) * (1.0 - (-dt / AIM_RATE_TAU).exp());
        }
        self.prev_target = target;
        let aim_w = self.aim_w.clamp_length_max(AIM_RATE_MAX) * self.air;
        let p = &a.params;
        let vv = v.max(40.0);
        let u = match self.aim {
            AimPoint::FlightPath if v > 20.0 => a.vel.normalize_or(fwd),
            _ => fwd,
        };
        let cosang = u.dot(target);
        // (atan2 keeps small angles accurate; acos near 1 does not)
        let ang = u.cross(target).length().atan2(cosang);
        let e = target - u * cosang;
        let e_hat = if e.length() > 1e-5 { e.normalize() } else { (a.up() - u * u.dot(a.up())).normalize_or(Vec3::Y) };
        // the lift the turn towards the target wants (turning the path at a rate proportional
        // to the angle, plus holding up the weight), in the path frame: `side` horizontal to
        // the right of the path, `path_up` above it
        // The bank comes from the lift the aircraft can actually make (G limit, alpha limit
        // at this speed): asking for more than that would bank past the angle where the lift
        // still holds the weight, and a "level" hard turn would sink.
        self.map.update(a);
        let n_avail = self.map.max_load(a, p.limit_alpha, t.qbar).min(p.limit_g).min(self.max_g).max(1.05);
        let ey = e_hat.y * GRAVITY;
        let a_max = -ey + (ey * ey + (n_avail * n_avail - 1.0) * GRAVITY * GRAVITY).max(0.0).sqrt();
        let side = u.cross(Vec3::Y).normalize_or(a.right());
        let path_up = side.cross(u);
        // the path's turn: towards the target, plus the aim's own motion (feed-forward)
        let w_ff = aim_w.cross(target);
        let w_ff = w_ff - u * u.dot(w_ff);
        let w_des = (ang * 1.4).min(0.7);
        let turn = (e_hat * w_des + w_ff) * vv;
        let lift = turn.clamp_length_max(a_max) + Vec3::Y * GRAVITY;
        let lift_perp = lift - u * u.dot(lift);
        let up_cur = (a.up() - u * u.dot(a.up())).normalize_or(path_up);
        let l_dir = lift_perp.dot(side).atan2(lift_perp.dot(path_up));
        // Bank to point the lift that way, turning through the roll the aircraft is already
        // in: of pulling (lift at the turn, up to 9 g) and pushing (lift away from it, wings
        // level-ish), take the one that needs the least rolling, pulling unless pushing saves
        // a lot. So from about wings level a target below is pushed to (no half roll to pull
        // down inverted), but banked or inverted the turn pulls through the current roll (a
        // split-S when upside down). Only a little bank for a small sideways offset from the
        // vertical (the rudder trims those out), and not past 135 deg unless already there.
        use std::f32::consts::{FRAC_PI_2, PI, TAU};
        let wrap = |x: f32| if x > PI { x - TAU } else if x < -PI { x + TAU } else { x };
        let phi = up_cur.dot(side).atan2(up_cur.dot(path_up));
        let pull_roll = wrap(l_dir - phi).abs();
        let push_roll = wrap(l_dir + PI - phi).abs();
        // (pushing is for a target below: the lift the turn wants points down; a sideways
        // reversal - banked one way, the aim flicked to the other side - rolls and pulls,
        // never pushes on negative G)
        let (margin, max_ang, max_phi, min_ldir) = if self.push { (70f32, 80f32, 110f32, 110f32) } else { (100.0, 70.0, 90.0, 135.0) };
        self.push = ang < max_ang.to_radians()
            && phi.abs() < max_phi.to_radians()
            && l_dir.abs() > min_ldir.to_radians()
            && push_roll + margin.to_radians() < pull_roll;
        let lat = target.dot(side).atan2(target.dot(u).max(1e-3)).abs();
        let lat_cap = (lat * 7.0).min(FRAC_PI_2);
        let raw = if self.push { wrap(l_dir + PI) } else { l_dir };
        // (deviation from the nearer of wings level / upside down)
        let dev = if raw.abs() <= FRAC_PI_2 { raw.clamp(-lat_cap, lat_cap) } else { raw.signum() * (PI - (PI - raw.abs()).min(lat_cap)) };
        let cap = if self.push { 135f32.to_radians() } else { 135f32.to_radians().max(phi.abs()) };
        let phi_big = dev.clamp(-cap, cap);
        // Small corrections (precise flying): steer like an autopilot instead, the sideways
        // error and the aim's sideways motion setting a bank (lateral acceleration against
        // gravity) and the pitch loop below taking the vertical part, so a few degrees off
        // never asks for a lift direction far from straight up. Upside down with the target
        // below (pulling, as into a split-S), the same about the inverted attitude.
        let lat_e = target.dot(side).atan2(target.dot(u));
        let ver_e = target.dot(path_up).atan2(target.dot(u));
        let a_side_max = GRAVITY * (n_avail * n_avail - 1.0).max(0.0).sqrt();
        // (anticipating the path's sideways swing beyond the aim's, as in pitch)
        let lat_rate = t.nz * GRAVITY * up_cur.dot(side) / vv;
        let lat_e_ant = lat_e - (lat_rate - w_ff.dot(side)) * TAU_LAT;
        // (the error alone banks a few degrees per degree off, so small corrections stay
        // calm; the aim's motion may bank as far as following it takes)
        let a_err_max = GRAVITY * (lat_e.abs() * LAT_BANK).min(1.4).tan();
        let a_err = (vv * lat_e_ant * K_LAT).clamp(-a_err_max, a_err_max);
        let a_side = (a_err + vv * w_ff.dot(side)).clamp(-a_side_max, a_side_max);
        // (only while still pulling down towards it: on the aim it rolls upright, as flying
        // straight inverted would need negative G, which reverses the sideways steering)
        if self.inv {
            if phi.abs() < 70f32.to_radians() || ver_e > -0.2f32.to_radians() {
                self.inv = false;
            }
        } else if phi.abs() > 110f32.to_radians() && ver_e < -1f32.to_radians() {
            self.inv = true;
        }
        let b = a_side.atan2(GRAVITY).clamp(-80f32.to_radians(), 80f32.to_radians());
        let phi_small = if self.inv { wrap(PI - b) } else { b };
        let big = smoothstep(SMALL_ANG, 2.0 * SMALL_ANG, ang);
        let phi_d = wrap(phi_small + big * wrap(phi_big - phi_small));
        let mut phi_err = wrap(phi_d - phi);
        // half a turn away (upside down after a loop): pick a way round and keep it
        if phi_err.abs() > 2.6 {
            if self.roll_dir == 0.0 {
                self.roll_dir = phi_err.signum();
            }
            phi_err = self.roll_dir * phi_err.abs();
        } else {
            self.roll_dir = 0.0;
        }
        // near the vertical the bank is undefined: hold the roll (loops go over the top)
        let vertical = smoothstep(0.85, 0.97, u.y.abs());
        phi_err *= 1.0 - vertical;
        let p_max = 3.5;
        // (aiming off what the current roll rate will still carry it, so a quick bank stops
        // where it should instead of overshooting)
        let p_des = ((phi_err - a.roll_rate() * TAU_ROLL) * ROLL_K).clamp(-p_max, p_max);
        // roll-rate loop with the same feed-forward as the fly-by-wire roll (the airframe's
        // roll response grows with airspeed), so the instructor rolls as briskly as the
        // player's stick does; plain rate feedback below flying speed
        let roll_sched = (V_REF / v.max(40.0)).clamp(0.5, 3.0);
        let f_roll_slow = (p_des - a.roll_rate()) * 0.55 * roll_sched;
        let f_roll_ff = (p_des + ROLL_P * (p_des - a.roll_rate())) / (ROLL_GAIN * t.ias.max(20.0));
        let fbw_k = smoothstep(35.0, 60.0, t.ias);
        let f_roll = (f_roll_slow + (f_roll_ff - f_roll_slow) * fbw_k).clamp(-1.0, 1.0);
        // pitch: turn the flight path towards the target in the aircraft's own pitch plane (the
        // same whether pulling or pushing). A path-rate command proportional to the angle
        // becomes a load factor; the nose leads the path as the angle of attack builds, so it
        // answers at once.
        self.map.update(a);
        // the load that holds the weight, plus (small corrections) the load the commanded
        // sideways turn needs in the current bank, fed forward
        let small = 1.0 - big;
        let n_base = up_cur.dot(Vec3::Y).clamp(-1.0, 1.0) + small * a_side * side.dot(up_cur) / GRAVITY;
        let tb = a.rot.inverse() * target;
        let vb = a.rot.inverse() * a.vel.normalize_or(fwd);
        let mut theta = tb.y.atan2(-tb.z) - vb.y.atan2(-vb.z);
        if theta > std::f32::consts::PI {
            theta -= std::f32::consts::TAU;
        } else if theta < -std::f32::consts::PI {
            theta += std::f32::consts::TAU;
        }
        // straight behind: keep pulling over the top rather than pushing
        let theta = if tb.z > 0.0 && theta < -std::f32::consts::FRAC_PI_2 { theta + std::f32::consts::TAU } else { theta };
        // small corrections: only the vertical error, as seen in the pitch plane (the
        // sideways part is the bank's job, its load already fed forward)
        let theta = small * ver_e * up_cur.dot(path_up) + big * theta;
        // anticipation: the path keeps swinging for a moment after the command eases (the
        // load factor lags the stick, and alpha still building adds more): aim off what it
        // will still turn by, so it settles without bouncing
        // (the aim's own pitch-plane motion is fed forward, and the anticipation only counts
        // the path rate beyond it)
        let q_ff = aim_w.dot(a.right());
        let gamma_dot = (t.nz - n_base) * GRAVITY / vv;
        let alpha_dot = a.pitch_rate() - gamma_dot;
        let theta = theta - (gamma_dot - q_ff) * TAU_PATH - alpha_dot * TAU_ALPHA;
        let k_q = 1.6 + 0.6 * smoothstep(90.0, 200.0, v);
        // roll, then pull: while the wings are still far from the bank they're rolling to, the
        // pitch command fades to the 1 g line (no push into a turn about to become a pull)
        // (by how far the lift already points the right way, so a reversal starts pulling
        // as soon as the wings are past level, not only once the roll is done)
        let align = phi_err.cos().max(0.0).powf(1.5);
        let q_cmd = (theta * k_q + q_ff).clamp(-0.8, 0.8) * align;
        let mut n_des = n_base + q_cmd * vv / GRAVITY;
        // (no more than the aircraft can pull now: asking past the G / alpha limit only fights
        // the limiter, winds up the integrator and delays the unload when the aim moves on)
        let n_cap = if self.limits { n_avail + 0.3 } else { p.limit_g + 2.5 };
        n_des = n_des.clamp(ARCADE_PUSH_G, n_cap.min(self.max_g));
        // G onset shaping: away from the 1 g line the command moves at most G_ONSET g/s, so a
        // big aim step ramps the load in instead of kicking the short period (which overshoots
        // by a third); unloading back towards it is quick, so the path doesn't sail past
        if self.air < 0.5 {
            self.n_cmd = t.nz;
        }
        let step = n_des - self.n_cmd;
        let rate = if step * (n_base - self.n_cmd) > 0.0 {
            G_RELEASE
        } else if step < 0.0 {
            // pushes come on more gently (negative G is unpleasant and overshoots more)
            G_ONSET * 0.5
        } else {
            G_ONSET
        };
        self.n_cmd += step.clamp(-rate * dt, rate * dt);
        let n_des = self.n_cmd;
        // stick: model-based feed-forward (the angle of attack that carries the commanded
        // load, and the stick that trims the aircraft there, from the aircraft's own
        // quasi-static aerodynamics) plus a small PI on the load factor for what that model
        // misses (pitch rate, thrust, transients) and pitch-rate damping
        let n_err = n_des - t.nz;
        let q_des = (n_des - n_base) * GRAVITY / vv;
        let alpha_des = self.map.alpha_for_load(a, n_des, t.qbar.max(300.0));
        let stick_ff = self.map.stick_for_alpha(alpha_des);
        // (leaks slowly, so a bias wound in by a limiter episode doesn't linger into the
        // next manoeuvre; the feed-forward carries the steady state)
        self.pitch_i = (self.pitch_i * (1.0 - 0.5 * dt) + n_err * 0.05 * sched.min(2.0) * dt).clamp(-0.5, 0.5);
        let q_corr = q_des - a.pitch_rate();
        let f_pitch = (stick_ff + self.pitch_i + n_err * 0.01 * sched.min(2.0) + q_corr * 0.8 * sched.clamp(0.5, 2.0)).clamp(-1.0, 1.0);
        // rudder: coordinate (kill sideslip) and damp yaw; small sideways offsets are yawed
        // out with the rudder instead of banking for them
        let yaw_err = tb.x.atan2(-tb.z);
        let fine = 1.0 - smoothstep(4f32.to_radians(), 12f32.to_radians(), yaw_err.abs());
        let r_des = (yaw_err * 2.5).clamp(-0.15, 0.15) * fine;
        let f_yaw = (t.beta * 3.0 * (1.0 - 0.7 * fine) * sched.min(2.0) - (yaw_rate - r_des) * 0.6 * sched.min(2.0)).clamp(-1.0, 1.0);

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
    /// Drop the aim-motion estimate (the aim is following the aircraft, not the player)
    pub fn forget_aim_motion(&mut self) {
        self.prev_target = Vec3::ZERO;
        self.aim_w = Vec3::ZERO;
    }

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
            pitch_override = pilot.pitch.abs() > 0.02;
            let roll_override = pilot.roll.abs() > 0.02;
            if pitch_override || roll_override {
                // the aim then follows the flight path: its motion is the aircraft's own,
                // not the player's, and must not be fed forward
                self.inst.forget_aim_motion();
            }
            self.inst.limits = self.lim.enabled;
            self.inst.update(a, aim, &mut c, dt);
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
    let err = altitude - a.tele.altitude;
    let climb = (err * 0.004).clamp(-0.25, 0.25) - a.tele.vertical_speed.clamp(-50.0, 50.0) * 0.002;
    let h = heading_deg.to_radians();
    let flat = Vec3::new(h.sin(), 0.0, -h.cos());
    (flat * climb.cos() + Vec3::Y * climb.sin()).normalize()
}
