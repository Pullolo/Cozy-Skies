//! Afterburning turbofan: spool inertia (a few seconds idle -> full), afterburner light-off
//! delay and ramp, thrust lapse with air density and a mild ram effect with Mach.
use crate::atmosphere::RHO0;
use crate::params::AircraftParams;

#[derive(Clone, Debug)]
pub struct Engine {
    /// Throttle lever 0..1 (as commanded)
    pub throttle: f32,
    /// Afterburner requested
    pub ab_cmd: bool,
    /// Core spool speed as a fraction of max (idle ~0.62)
    pub spool: f32,
    /// Afterburner stage 0..1
    pub ab: f32,
    ab_timer: f32,
    /// Current thrust (N)
    pub thrust: f32,
    /// Fuel flow proxy 0..1 (for sound / effects): dry part + afterburner
    pub heat: f32,
}

impl Engine {
    pub fn new(p: &AircraftParams, throttle: f32) -> Engine {
        let spool = p.idle_spool + (1.0 - p.idle_spool) * throttle.clamp(0.0, 1.0);
        Engine { throttle, ab_cmd: false, spool, ab: 0.0, ab_timer: 0.0, thrust: 0.0, heat: 0.0 }
    }

    /// Dry thrust fraction (of `thrust_dry`) for the current spool
    pub fn dry_fraction(&self, p: &AircraftParams) -> f32 {
        let n = ((self.spool - p.idle_spool) / (1.0 - p.idle_spool)).clamp(0.0, 1.0);
        p.idle_thrust + (1.0 - p.idle_thrust) * n.powf(1.7)
    }

    pub fn update(&mut self, p: &AircraftParams, throttle: f32, ab_cmd: bool, rho: f32, mach: f32, dt: f32) {
        self.throttle = throttle.clamp(0.0, 1.0);
        self.ab_cmd = ab_cmd;
        let target = p.idle_spool + (1.0 - p.idle_spool) * self.throttle;
        let n = ((self.spool - p.idle_spool) / (1.0 - p.idle_spool)).clamp(0.0, 1.0);
        let tau = if target > self.spool { p.spool_up_slow + (p.spool_up_fast - p.spool_up_slow) * n } else { p.spool_down };
        self.spool += (target - self.spool) * (1.0 - (-dt / tau).exp());
        // afterburner: only near full spool; lights after a short delay, then ramps
        if ab_cmd && self.throttle > 0.95 && self.spool > 0.97 {
            self.ab_timer += dt;
            if self.ab_timer > p.ab_delay {
                self.ab = (self.ab + dt / p.ab_ramp).min(1.0);
            }
        } else {
            self.ab_timer = 0.0;
            self.ab = (self.ab - dt / 0.35).max(0.0);
        }
        let density = (rho / RHO0).powf(p.thrust_density_exp);
        let m = mach.max(0.0);
        let ram = 1.0 - p.thrust_ram_dip * m + p.thrust_ram * m * m;
        let dry = p.thrust_dry * self.dry_fraction(p);
        let wet = (p.thrust_ab - p.thrust_dry) * self.ab;
        self.thrust = (dry + wet) * density * ram;
        self.heat = (self.dry_fraction(p) * 0.6 + self.ab * 0.4).clamp(0.0, 1.0);
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn spool_takes_seconds_and_ab_adds_thrust() {
        let p = AircraftParams::default();
        let mut e = Engine::new(&p, 0.0);
        let dt = 1.0 / 240.0;
        let mut t = 0.0;
        while e.dry_fraction(&p) < 0.95 {
            e.update(&p, 1.0, false, RHO0, 0.0, dt);
            t += dt;
            assert!(t < 20.0);
        }
        assert!(t > 2.5 && t < 7.0, "idle to 95% thrust took {t:.2} s");
        for _ in 0..(240 * 5) {
            e.update(&p, 1.0, false, RHO0, 0.0, dt);
        }
        let dry = e.thrust;
        for _ in 0..(240 * 3) {
            e.update(&p, 1.0, true, RHO0, 0.0, dt);
        }
        assert!((e.thrust / dry - p.thrust_ab / p.thrust_dry).abs() < 0.05, "{} {}", e.thrust, dry);
        // thinner air: less thrust
        e.update(&p, 1.0, true, RHO0 * 0.3, 0.0, dt);
        assert!(e.thrust < dry);
    }
}
