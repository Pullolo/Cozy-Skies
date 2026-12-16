//! Landing gear: three spring-damper struts along the body -Y axis with wheels. Rolling
//! resistance, anti-skid brakes, tyre side force with a slip-angle curve, nose-wheel steering
//! and a static-friction anchor so a braked aircraft stands perfectly still.
use crate::airfield::Surface;
use crate::params::{AircraftParams, GearDef};
use crate::planet::Ground;
use glam::{Quat, Vec3};

#[derive(Clone, Debug, Default)]
pub struct WheelState {
    /// Strut compression (m), 0 = fully extended
    pub compression: f32,
    pub contact: bool,
    /// Normal load (N)
    pub load: f32,
    /// Wheel rotation angle (rad) and speed (rad/s), for the renderer
    pub spin: f32,
    pub omega: f32,
    /// 0..1 tyre sliding (screech / smoke)
    pub skid: f32,
    /// Nose-wheel steering angle (rad, + = right)
    pub steer: f32,
    /// Surface under the wheel
    pub surface: Option<Surface>,
    /// World contact point
    pub contact_point: Vec3,
    /// Static-friction anchor (world)
    anchor: Option<Vec3>,
}

impl WheelState {
    /// Move world-frame state into a re-based local frame
    pub fn rebase(&mut self, rb: &crate::planet::Rebase) {
        self.contact_point = rb.pos(self.contact_point);
        self.anchor = self.anchor.map(|a| rb.pos(a));
    }
}

/// Something notable that happened at a wheel this step
#[derive(Clone, Copy, Debug, PartialEq)]
pub enum WheelEvent {
    Touchdown { wheel: usize, sink: f32, speed: f32 },
    /// Strut bottomed out / overloaded: the gear collapses
    Collapse { wheel: usize, sink: f32 },
}

/// Per-step inputs for the gear model
pub struct GearInput {
    /// 0..1 wheel brakes
    pub brake: f32,
    /// -1..1 nose-wheel steering command
    pub steer: f32,
    /// Gear down and locked
    pub locked: bool,
}

fn strut_force(g: &GearDef, x: f32, xdot: f32) -> f32 {
    let r = (x / g.travel).clamp(0.0, 1.5);
    let k = g.spring * (1.0 + g.progressive * r * r);
    let damp = if xdot > 0.0 { g.damp_bump } else { g.damp_rebound };
    let mut f = k * x + damp * xdot;
    if x > g.travel {
        // bump stop
        f += 4.0e6 * (x - g.travel) + 2.0e5 * xdot.max(0.0);
    }
    f.max(0.0)
}

/// Gear forces for one step. Returns (world force, world torque about `pos`).
#[allow(clippy::too_many_arguments)]
pub fn step(
    p: &AircraftParams,
    wheels: &mut [WheelState],
    pos: Vec3,
    rot: Quat,
    vel: Vec3,
    omega_world: Vec3,
    terrain: &Ground,
    input: &GearInput,
    dt: f32,
    events: &mut Vec<WheelEvent>,
) -> (Vec3, Vec3) {
    let mut force = Vec3::ZERO;
    let mut torque = Vec3::ZERO;
    let up = rot * Vec3::Y;
    let down = -up;
    let speed = vel.length();
    for (i, g) in p.gear.iter().enumerate() {
        let w = &mut wheels[i];
        // nose-wheel steering: full angle when taxiing, fading with speed
        if g.steerable {
            let fade = ((speed - 5.0) / (p.nws_fade_speed - 5.0)).clamp(0.0, 1.0);
            let lim = p.nws_max + (p.nws_high - p.nws_max) * fade;
            let target = input.steer.clamp(-1.0, 1.0) * lim;
            let rate = 1.2 * dt;
            w.steer += (target - w.steer).clamp(-rate, rate);
        }
        if !input.locked {
            w.contact = false;
            w.compression = 0.0;
            w.load = 0.0;
            w.skid = 0.0;
            w.anchor = None;
            w.omega *= (-dt * 0.5).exp();
            w.spin += w.omega * dt;
            continue;
        }
        let attach = pos + rot * g.attach;
        let ext_bottom = attach + down * (g.length + g.wheel_radius);
        let (surf_h, water) = terrain.contact(ext_bottom.x, ext_bottom.z);
        let cosv = (-down.y).max(0.25);
        let x = (surf_h - ext_bottom.y) / cosv;
        let was = w.contact;
        if x <= 0.0 {
            w.contact = false;
            w.compression = 0.0;
            w.load = 0.0;
            w.skid *= (-dt * 6.0).exp();
            w.anchor = None;
            // spinning wheel slows down slowly in the air
            w.omega *= (-dt * 0.3).exp();
            w.spin += w.omega * dt;
            continue;
        }
        let n = if water { crate::planet::up_at(ext_bottom) } else { terrain.normal(ext_bottom.x, ext_bottom.z) };
        let contact = ext_bottom + Vec3::Y * (surf_h - ext_bottom.y);
        let r = contact - pos;
        let vc = vel + omega_world.cross(r);
        let xdot = -vc.dot(n) / cosv;
        if !was {
            let sink = -vc.dot(n);
            let horiz = (vc - n * vc.dot(n)).length();
            events.push(WheelEvent::Touchdown { wheel: i, sink, speed: horiz });
            if sink > p.gear_crash_sink {
                events.push(WheelEvent::Collapse { wheel: i, sink });
            }
        }
        if x > g.travel * 1.05 && xdot > p.gear_crash_sink * 0.6 {
            events.push(WheelEvent::Collapse { wheel: i, sink: xdot });
        }
        let fs = strut_force(g, x, xdot);
        w.contact = true;
        w.compression = x.min(g.travel);
        w.load = fs;
        w.contact_point = contact;
        let surface = if water { Surface::Water } else { terrain.surface(contact.x, contact.z) };
        w.surface = Some(surface);
        let (roll_mul, grip_mul) = surface.friction();
        // wheel axes on the ground plane
        let body_fwd = rot * Vec3::NEG_Z;
        let wheel_fwd = if g.steerable { Quat::from_axis_angle(up, -w.steer) * body_fwd } else { body_fwd };
        let f = (wheel_fwd - n * wheel_fwd.dot(n)).normalize_or_zero();
        let side = f.cross(n);
        let vl = vc.dot(f);
        let vs = vc.dot(side);
        let nload = fs;
        let mu_max = p.tyre_friction * grip_mul;
        // longitudinal: rolling resistance + brakes (anti-skid keeps them just under the limit)
        let brake = if g.brakes { input.brake.clamp(0.0, 1.0) } else { 0.0 };
        let mu_long = (p.rolling_friction * roll_mul + brake * p.brake_friction * grip_mul).min(mu_max * 0.98);
        let mut fl = -mu_long * nload * (vl / 0.4).clamp(-1.0, 1.0);
        // lateral: slip-angle curve, saturating at the friction limit
        let slip = vs.atan2(vl.abs().max(1.5));
        let mut fside = -(p.tyre_cornering * slip).clamp(-mu_max, mu_max) * nload;
        // static anchor: a slow, braked (or sideways-held) wheel sticks to the ground
        let vh = (vc - n * vc.dot(n)).length();
        let holding = vh < 0.25 && brake > 0.3;
        if holding {
            let a = *w.anchor.get_or_insert(contact);
            let e = contact - a;
            let (el, es) = (e.dot(f), e.dot(side));
            let k = mu_max * nload / 0.04;
            let c = 2.0 * (k * 3000.0).sqrt();
            let want_l = -k * el - c * vl;
            let want_s = -k * es - c * vs;
            let lim = mu_long * nload;
            let lim_s = mu_max * nload;
            fl = want_l.clamp(-lim, lim);
            fside = want_s.clamp(-lim_s, lim_s);
            // overpowered (full thrust against the brakes): the tyre slips, re-anchor here
            if want_l.abs() > lim * 1.5 || want_s.abs() > lim_s * 1.5 {
                w.anchor = Some(contact);
            }
        } else {
            w.anchor = None;
        }
        // friction circle
        let total = (fl * fl + fside * fside).sqrt();
        let cap = mu_max * nload;
        let mut skid: f32 = 0.0;
        if total > cap && total > 1.0 {
            let s = cap / total;
            fl *= s;
            fside *= s;
            skid = (1.0 - s).min(1.0);
        }
        // wheel spin-up: a stationary wheel touching a fast runway skids briefly (screech)
        let target = vl / g.wheel_radius;
        let spin_up = if brake > 0.95 && vh < 0.5 { 0.0 } else { target };
        let mismatch = ((w.omega - spin_up) * g.wheel_radius).abs();
        w.omega += (spin_up - w.omega) * (1.0 - (-dt * 25.0).exp());
        w.spin += w.omega * dt;
        let screech = (mismatch / 12.0).clamp(0.0, 1.0);
        let side_skid = ((slip.abs() - 0.12) / 0.3).clamp(0.0, 1.0) * (vh / 8.0).min(1.0);
        w.skid = skid.max(screech).max(side_skid);
        let fw = n * fs + f * fl + side * fside;
        force += fw;
        torque += r.cross(fw);
    }
    (force, torque)
}

/// CG height above flat ground for the aircraft standing at rest (approximate static
/// compression), used to spawn on the runway without a drop.
pub fn rest_height(p: &AircraftParams) -> f32 {
    // static load share by lever arms (nose vs mains)
    let nose = &p.gear[0];
    let mains_z = p.gear[1].attach.z;
    let wb = mains_z - nose.attach.z;
    let nose_share = mains_z / wb;
    let w = p.mass * crate::atmosphere::GRAVITY;
    let mut hs = Vec::new();
    for g in &p.gear {
        let load = if g.steerable { w * nose_share } else { w * (1.0 - nose_share) * 0.5 };
        // solve k (1 + c (x/t)^2) x = load by bisection
        let (mut lo, mut hi) = (0.0f32, g.travel * 1.2);
        for _ in 0..40 {
            let m = 0.5 * (lo + hi);
            if strut_force(g, m, 0.0) > load { hi = m } else { lo = m }
        }
        let x = 0.5 * (lo + hi);
        hs.push(-(g.attach.y - (g.length - x) - g.wheel_radius));
    }
    hs.iter().sum::<f32>() / hs.len() as f32
}
