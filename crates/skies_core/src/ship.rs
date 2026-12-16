//! The space interceptor: a light VTOL craft that flies in the air on small wings and in
//! space on its drive, with reaction thrusters for hovering, translation and attitude.
//!
//! Control is meant to be simple and immediate: the mouse points the nose (the `ShipControl`
//! turns the craft at its full rotation rate, without overshoot), the throttle drives the
//! main engine, and the flight assist (in the physics step, see `Aircraft::thrusters`)
//! kills drift so the craft goes where it points and holds a hover when slow. In space the
//! vector drive swings the velocity onto the nose outright, relative to the orbit the craft
//! arrived in (`Aircraft::ref_orbit`), so a station or a gate field stays put around it.
use crate::aircraft::{Aircraft, ControlInputs};
use crate::atmosphere;
use crate::params::{deg, wing_normal, AircraftParams, Control, GearDef, HullPoint, SurfaceDef, ThrusterParams};
use crate::planet;
use glam::Vec3;

/// The "Shrike" interceptor's constants
pub fn interceptor() -> AircraftParams {
    let mut p = AircraftParams::default();
    let surf = |name, pos: Vec3, normal: Vec3, area: f32, aspect: f32, cl_alpha: f32| SurfaceDef {
        name,
        pos,
        normal,
        area,
        aspect,
        oswald: 0.8,
        cl_alpha,
        alpha_lin: deg(18.0),
        alpha_crit: deg(26.0),
        cl_max: 1.4,
        alpha_post: deg(42.0),
        cl_flat: 0.9,
        cd0: 0.006,
        cd_flat: 1.2,
        incidence: 0.0,
        control: Control::None,
        downwash: false,
        eta: 1.0,
        cp_shift: 0.4,
    };
    let fin = |name, side: f32| {
        let cant = deg(35.0);
        surf(name, Vec3::new(side * 1.5, 0.9, 4.6), Vec3::new(cant.cos(), -side * cant.sin(), 0.0), 1.8, 1.3, 2.2)
    };
    p.name = "Shrike interceptor";
    p.mass = 8_000.0;
    p.inertia = Vec3::new(30_000.0, 36_000.0, 9_000.0);
    p.wingspan = 9.2;
    p.length = 13.5;
    p.wing_area = 22.0;
    p.mac = 3.2;
    p.eye = Vec3::new(0.0, 0.95, -3.4);
    p.nozzle = Vec3::new(0.0, 0.05, 6.2);
    p.nozzle_radius = 0.55;
    p.surfaces = vec![
        surf("wing_l", Vec3::new(-2.6, -0.1, 0.3), wing_normal(-1.0, deg(-4.0)), 8.5, 2.2, 3.4),
        surf("wing_r", Vec3::new(2.6, -0.1, 0.3), wing_normal(1.0, deg(-4.0)), 8.5, 2.2, 3.4),
        surf("body", Vec3::new(0.0, 0.0, -1.0), Vec3::Y, 9.0, 1.1, 1.8),
        fin("fin_l", -1.0),
        fin("fin_r", 1.0),
    ];
    p.fuselage_drag_area = 0.32;
    p.fuselage_side_area = 4.0;
    p.fuselage_side_pos = Vec3::new(0.0, 0.0, -1.5);
    p.wave_drag_area = 0.75;
    p.mach_crit = 0.9;
    p.mach_peak = 1.1;
    p.tail_wake = 0.0;
    p.buffet_force = 0.03;
    p.downwash_gradient = 0.0;
    p.extra_damping = Vec3::new(3.0, 3.0, 1.0);
    p.gear_drag_area = 0.2;
    p.flap_drag_area = 0.0;
    p.airbrake_drag_area = 0.0;
    p.flap_detents = [0.0; 3];
    // main drive: works the same in air and vacuum (no lapse, no ram), quick to spool
    p.thrust_dry = 150_000.0;
    p.thrust_ab = 260_000.0;
    p.idle_spool = 0.5;
    p.idle_thrust = 0.0;
    p.spool_up_slow = 0.45;
    p.spool_up_fast = 0.25;
    p.spool_down = 0.3;
    p.ab_delay = 0.1;
    p.ab_ramp = 0.35;
    p.thrust_density_exp = 0.0;
    p.thrust_ram_dip = 0.0;
    p.thrust_ram = 0.0;
    // three short landing legs with skid pads
    let leg = |name, attach: Vec3| GearDef {
        name,
        attach,
        length: 0.9,
        travel: 0.35,
        wheel_radius: 0.2,
        wheel_width: 0.5,
        spring: 160_000.0,
        progressive: 3.0,
        damp_bump: 24_000.0,
        damp_rebound: 30_000.0,
        steerable: false,
        brakes: true,
    };
    p.gear = vec![leg("leg_front", Vec3::new(0.0, -0.55, -3.6)), leg("leg_l", Vec3::new(-1.7, -0.5, 2.2)), leg("leg_r", Vec3::new(1.7, -0.5, 2.2))];
    p.gear_time = 1.6;
    p.brake_friction = 0.8;
    p.tyre_friction = 0.8;
    p.gear_crash_sink = 6.0;
    p.hull = vec![
        HullPoint { pos: Vec3::new(0.0, -0.1, -7.2), scrape_ok: false },
        HullPoint { pos: Vec3::new(0.0, -0.6, -2.5), scrape_ok: false },
        HullPoint { pos: Vec3::new(0.0, -0.6, 2.5), scrape_ok: false },
        HullPoint { pos: Vec3::new(0.0, -0.4, 6.0), scrape_ok: true },
        HullPoint { pos: Vec3::new(4.6, -0.4, 2.6), scrape_ok: false },
        HullPoint { pos: Vec3::new(-4.6, -0.4, 2.6), scrape_ok: false },
        HullPoint { pos: Vec3::new(2.4, 2.0, 5.4), scrape_ok: false },
        HullPoint { pos: Vec3::new(-2.4, 2.0, 5.4), scrape_ok: false },
    ];
    p.hull_scrape_sink = 2.5;
    p.limit_g = 9.0;
    p.limit_alpha = deg(24.0);
    let w = p.mass * atmosphere::GRAVITY;
    p.thrusters = Some(ThrusterParams {
        lift_up: w * 1.9,
        lift_down: w * 0.8,
        side: w * 1.2,
        retro: w * 2.5,
        torque: Vec3::new(180_000.0, 160_000.0, 110_000.0),
        assist_tau: 0.45,
        strafe_speed: 25.0,
        climb_speed: 22.0,
        hover_speed: 30.0,
        vector_tau: 0.22,
        entry_speed: 550.0,
        entry_slope: 0.045,
        entry_decel: 5.0 * atmosphere::GRAVITY,
    });
    p
}

/// Turns the nose to the aim and keeps the wings where they belong: banked into the turn in
/// the air, left alone in space (A/D roll). Rotation rates are commanded with a braking
/// curve, so big turns go at full rate and stop on the aim without overshoot.
#[derive(Clone, Debug)]
pub struct ShipControl {
    /// Max body rates (rad/s): pitch, yaw, roll
    pub max_rate: Vec3,
    /// Fraction of the angular acceleration used for the braking curve
    pub brake: f32,
    /// Proportional gain near the aim (1/s)
    pub gain: f32,
    /// Rate-loop gain (1/s)
    pub rate_gain: f32,
    /// Alpha / G protection in the air
    pub limit: bool,
    /// The nose direction actually commanded (after the G protection), for the HUD
    pub nose_cmd: Vec3,
    /// In space: the "up" the wings line up with (the aim frame's, which A/D roll), so the
    /// craft takes the whole attitude of the view. None: A/D command a roll rate directly.
    pub up_cmd: Option<Vec3>,
}

impl Default for ShipControl {
    fn default() -> Self {
        ShipControl { max_rate: Vec3::new(2.4, 1.8, 4.5), brake: 0.7, gain: 6.0, rate_gain: 14.0, limit: true, nose_cmd: Vec3::NEG_Z, up_cmd: None }
    }
}

impl ShipControl {
    /// Controls for the next physics step: the pilot's levers and translation, plus attitude
    /// commands to fly the nose to `aim` (world direction). A/D roll input in `pilot.roll`
    /// commands a roll rate directly.
    pub fn controls(&mut self, a: &Aircraft, pilot: &ControlInputs, aim: Vec3, _dt: f32) -> ControlInputs {
        let p = &a.params;
        let Some(th) = &p.thrusters else { return *pilot };
        let mut c = *pilot;
        let fwd = a.forward();
        let up = a.up();
        let world_up = planet::up_at(a.pos);
        let speed = a.vel.length();
        let space = atmosphere::space_factor(a.tele.altitude);
        let mut target = aim.normalize_or(fwd);
        // G / alpha protection: keep the nose within the angle of attack that makes the G
        // limit at this dynamic pressure (a linear-lift estimate)
        let qs = a.tele.qbar * p.wing_area;
        if self.limit && speed > 40.0 && qs > 1.0 && !a.tele.on_ground {
            let cla = 3.4;
            let a_lim = (p.limit_g * p.mass * atmosphere::GRAVITY / (qs * cla)).clamp(deg(3.0), p.limit_alpha);
            let vdir = a.vel / speed;
            let ang = target.dot(vdir).clamp(-1.0, 1.0).acos();
            if ang > a_lim {
                let axis = vdir.cross(target).normalize_or(up);
                target = glam::Quat::from_axis_angle(axis, a_lim) * vdir;
            }
        }
        self.nose_cmd = target;
        // attitude error as a rotation vector (world)
        let axis = fwd.cross(target);
        let ang = fwd.dot(target).clamp(-1.0, 1.0).acos();
        let mut rot_err = axis.normalize_or_zero() * ang;
        // roll: in the air, bank so the lift points where the turn needs it (plus holding the
        // weight), pulling, or pushing over with the wings level when that needs much less
        // roll (targets below, as the jet's instructor does); nothing in space
        let roll_input = pilot.roll.clamp(-1.0, 1.0);
        let in_air = 1.0 - space;
        let fast = ((speed - 40.0) / 80.0).clamp(0.0, 1.0);
        let g = atmosphere::GRAVITY;
        let mut pushing = false;
        if roll_input.abs() < 0.05 && in_air > 0.0 && !a.tele.on_ground {
            let raw = aim.normalize_or(fwd);
            let side = raw - fwd * fwd.dot(raw);
            let ang_raw = fwd.dot(raw).clamp(-1.0, 1.0).acos();
            let a_turn = (speed * (ang_raw * 1.5).min(1.5)).min(p.limit_g * g) * fast;
            let acc = side.normalize_or_zero() * a_turn + world_up * g;
            let acc = acc - fwd * fwd.dot(acc);
            let up_t = if acc.length() > 0.5 && fast > 0.0 {
                let pull = acc.normalize();
                let roll_to = |u: Vec3| up.dot(u).clamp(-1.0, 1.0).acos();
                if roll_to(-pull) + 1.75 < roll_to(pull) && a_turn < 4.0 * g {
                    pushing = true;
                    -pull
                } else {
                    pull
                }
            } else {
                let wu = world_up - fwd * fwd.dot(world_up);
                wu.normalize_or(up)
            };
            let roll_err = up.cross(up_t).dot(fwd).atan2(up.dot(up_t));
            // straight up or down there is no horizon to roll to
            let k = (1.0 - fwd.dot(world_up).abs()).clamp(0.0, 1.0).sqrt();
            rot_err += fwd * roll_err * k * in_air;
        }
        // space: the wings follow the aim frame's roll
        let up_cmd = self.up_cmd.filter(|_| space > 0.0 && !a.tele.on_ground).map(|u| u - fwd * fwd.dot(u)).filter(|u| u.length() > 0.2).map(|u| u.normalize());
        if let Some(u) = up_cmd {
            let roll_err = up.cross(u).dot(fwd).atan2(up.dot(u));
            rot_err += fwd * roll_err * space;
        }
        let inv = a.rot.inverse();
        let mut e = inv * rot_err;
        // in dense air the nose doesn't skid round: yaw only trims small offsets, the bank
        // does the turning; pushes stay within the negative G limit
        let dense = ((a.tele.qbar - 3_000.0) / 12_000.0).clamp(0.0, 1.0) * fast;
        if dense > 0.0 {
            let ylim = 0.06 + (1.0 - dense) * 3.0;
            e.y = e.y.clamp(-ylim, ylim);
            if pushing || e.x < 0.0 {
                e.x = e.x.max(-(0.05 + (1.0 - dense) * 3.0));
            }
        }
        let alpha_max = th.torque / p.inertia;
        let mut w_cmd = Vec3::ZERO;
        for i in 0..3 {
            let (err, amax, wmax) = (e[i], alpha_max[i] * self.brake, self.max_rate[i]);
            let braking = (2.0 * amax * err.abs()).sqrt();
            w_cmd[i] = err.signum() * (err.abs() * self.gain).min(braking).min(wmax);
        }
        if roll_input.abs() >= 0.05 && up_cmd.is_none() {
            // body Z points aft: + roll (right wing down) is a negative Z rotation
            w_cmd.z = -roll_input * self.max_rate.z;
        }
        let tau = (w_cmd - a.rates) * self.rate_gain * p.inertia;
        // body torque -> the step's commands (see `Aircraft::thrusters`)
        c.pitch = (tau.x / th.torque.x).clamp(-1.0, 1.0);
        c.yaw = (-tau.y / th.torque.y).clamp(-1.0, 1.0);
        c.roll = (-tau.z / th.torque.z).clamp(-1.0, 1.0);
        c.pitch_trim = 0.0;
        c.wheel_brake = 1.0;
        c.flaps = 0;
        c
    }
}
