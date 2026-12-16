//! Flight lab: scripted, headless flight scenarios. The behaviour tests assert on their
//! metrics and the `flightlab` example prints them as text plots / CSV for tuning.
//!
//! Every scenario flies the real simulation through `ControlInputs` only (scripted stick or
//! the instructor), exactly like the game does.
use crate::aircraft::{Aircraft, AircraftEvent, ControlInputs};
use crate::control::{direction_for, Instructor, Limiter};
use crate::params::AircraftParams;
use crate::sim::{Spawn, World, DT};
use crate::terrain::Terrain;
use glam::Vec3;
use std::sync::Arc;

/// One logged instant
#[derive(Clone, Copy, Debug, Default)]
pub struct Sample {
    pub t: f32,
    /// Horizontal distance from the scenario origin (m)
    pub dist: f32,
    pub alt: f32,
    pub agl: f32,
    pub ias_kmh: f32,
    pub mach: f32,
    pub alpha: f32,
    pub beta: f32,
    pub nz: f32,
    pub pitch: f32,
    pub bank: f32,
    pub heading: f32,
    pub vs: f32,
    /// Body rates, pilot sense (deg/s): pitch, roll, yaw
    pub q: f32,
    pub p: f32,
    pub r: f32,
    pub throttle: f32,
    pub thrust_kn: f32,
    pub stick_pitch: f32,
    pub stick_roll: f32,
    pub stick_yaw: f32,
    pub stall: f32,
    pub grey: f32,
    pub phase: u8,
}

impl Sample {
    pub const HEADER: &'static str = "t,dist,alt,agl,ias_kmh,mach,alpha,beta,nz,pitch,bank,heading,vs,q,p,r,throttle,thrust_kn,stick_pitch,stick_roll,stick_yaw,stall,grey,phase";

    pub fn csv(&self) -> String {
        format!(
            "{:.3},{:.1},{:.2},{:.2},{:.1},{:.3},{:.2},{:.2},{:.3},{:.2},{:.2},{:.2},{:.2},{:.2},{:.2},{:.2},{:.3},{:.2},{:.3},{:.3},{:.3},{:.3},{:.3},{}",
            self.t, self.dist, self.alt, self.agl, self.ias_kmh, self.mach, self.alpha, self.beta, self.nz, self.pitch, self.bank, self.heading, self.vs, self.q, self.p, self.r,
            self.throttle, self.thrust_kn, self.stick_pitch, self.stick_roll, self.stick_yaw, self.stall, self.grey, self.phase
        )
    }
}

/// Result of a scenario
#[derive(Clone, Debug, Default)]
pub struct Run {
    pub name: String,
    pub samples: Vec<Sample>,
    pub metrics: Vec<(String, f32)>,
    pub events: Vec<String>,
}

impl Run {
    pub fn set(&mut self, k: &str, v: f32) {
        if let Some(m) = self.metrics.iter_mut().find(|m| m.0 == k) {
            m.1 = v;
        } else {
            self.metrics.push((k.to_string(), v));
        }
    }

    /// Metric by name (NaN when missing)
    pub fn metric(&self, k: &str) -> f32 {
        self.metrics.iter().find(|m| m.0 == k).map(|m| m.1).unwrap_or(f32::NAN)
    }

    pub fn summary(&self) -> String {
        let mut s = format!("== {} ==\n", self.name);
        for (k, v) in &self.metrics {
            s += &format!("  {k:<28} {v:>10.2}\n");
        }
        s
    }
}

/// A running scenario
pub struct Lab {
    pub world: World,
    pub inst: Instructor,
    pub lim: Limiter,
    pub c: ControlInputs,
    pub run: Run,
    /// Scenario time (s)
    pub t: f32,
    pub phase: u8,
    /// Scenario start (planet frame)
    pub origin: glam::DVec3,
    next_log: f32,
    /// Seconds between logged samples (env SKIES_LAB_LOG overrides)
    pub log_interval: f32,
    thr_i: f32,
    last_ias: f32,
    accel_f: f32,
    /// Crash seen (stops the scenario loops)
    pub crashed: bool,
}

/// Flat ground at sea level for the free-flight scenarios (no mountains to hit)
pub fn flat_terrain() -> Arc<Terrain> {
    Arc::new(Terrain::flat(0.0))
}

/// Flat ground at the airfield's elevation: the runway scenarios without the landscape
/// around the airfield (used by the behaviour tests)
pub fn runway_terrain() -> Arc<Terrain> {
    Arc::new(Terrain::flat(crate::airfield::FIELD_ELEVATION))
}

impl Lab {
    fn with_world(name: &str, world: World) -> Lab {
        let c = world.aircraft.controls;
        let origin = world.frame.to_planet(world.aircraft.pos);
        let mut inst = Instructor::default();
        inst.reset(&world.aircraft);
        let mut lab = Lab { world, inst, lim: Limiter::default(), c, run: Run { name: name.to_string(), ..Default::default() }, t: 0.0, phase: 0, origin, next_log: 0.0, log_interval: std::env::var("SKIES_LAB_LOG").ok().and_then(|v| v.parse().ok()).unwrap_or(0.05), thr_i: 0.0, last_ias: 0.0, accel_f: 0.0, crashed: false };
        // one step so the telemetry is valid
        lab.step();
        lab
    }

    /// Stopped on the runway threshold (end 0 = heading east), brakes on, idle
    pub fn on_runway(name: &str, terrain: Arc<Terrain>, end: usize) -> Lab {
        Lab::with_world(name, World::new(terrain, AircraftParams::default(), Spawn::Runway(end)))
    }

    /// In flight at `pos` (world), `heading` (deg), `speed` (km/h, true), level, gear up
    pub fn in_air(name: &str, terrain: Arc<Terrain>, pos: Vec3, heading: f32, speed_kmh: f32) -> Lab {
        let mut world = World::new(terrain, AircraftParams::default(), Spawn::Air { dist: 0.0, height: 500.0, speed: 100.0 });
        world.frame = crate::planet::Frame::default();
        world.aircraft = Aircraft::new(AircraftParams::default(), pos, heading, speed_kmh / 3.6);
        world.prev_pos = world.aircraft.pos;
        world.prev_rot = world.aircraft.rot;
        let mut lab = Lab::with_world(name, world);
        lab.c.throttle = 0.8;
        lab
    }

    /// Position in home map coordinates (x, z along the surface; y = altitude): where the
    /// runway and the scenario targets are defined
    pub fn map_pos(&self, p: Vec3) -> Vec3 {
        let (x, z) = self.world.ground().to_map(p);
        Vec3::new(x, crate::planet::altitude(p), z)
    }

    pub fn ac(&self) -> &Aircraft {
        &self.world.aircraft
    }

    /// One physics step with the current controls
    pub fn step(&mut self) {
        let c = self.c;
        self.world.step(&c);
        self.world.maybe_rebase();
        self.t += DT;
        for e in self.world.take_events() {
            let s = match e {
                AircraftEvent::Touchdown { wheel, sink, speed } => format!("touchdown wheel {wheel} sink {sink:.2} m/s speed {:.0} km/h", speed * 3.6),
                AircraftEvent::Scrape { speed, .. } => format!("scrape {:.0} km/h", speed * 3.6),
                AircraftEvent::Crash(info) => {
                    self.crashed = true;
                    format!("CRASH {:?} at {:.0} km/h, sink {:.1} m/s", info.kind, info.vel.length() * 3.6, -info.vel.y)
                }
                AircraftEvent::GearMoving { down } => format!("gear moving {}", if down { "down" } else { "up" }),
                AircraftEvent::GearLocked { down } => format!("gear locked {}", if down { "down" } else { "up" }),
                AircraftEvent::AfterburnerLit => "afterburner lit".to_string(),
            };
            // touchdown spam from settling wheels isn't interesting after the first few
            if self.run.events.len() < 60 {
                self.run.events.push(format!("{:7.2}s  {s}", self.t));
            }
        }
        if self.t >= self.next_log {
            self.next_log += self.log_interval;
            let a = &self.world.aircraft;
            let tl = &a.tele;
            let now = self.world.frame.to_planet(a.pos);
            let ang = now.normalize().dot(self.origin.normalize()).clamp(-1.0, 1.0).acos();
            self.run.samples.push(Sample {
                t: self.t,
                dist: (ang * crate::planet::RADIUS_F64) as f32,
                alt: tl.altitude,
                agl: tl.agl,
                ias_kmh: tl.ias * 3.6,
                mach: tl.mach,
                alpha: tl.alpha.to_degrees(),
                beta: tl.beta.to_degrees(),
                nz: tl.nz,
                pitch: tl.pitch,
                bank: tl.bank,
                heading: tl.heading,
                vs: tl.vertical_speed,
                q: a.pitch_rate().to_degrees(),
                p: a.roll_rate().to_degrees(),
                r: a.yaw_rate().to_degrees(),
                throttle: a.controls.throttle,
                thrust_kn: a.engine.thrust / 1000.0,
                stick_pitch: a.controls.pitch + a.controls.pitch_trim,
                stick_roll: a.controls.roll,
                stick_yaw: a.controls.yaw,
                stall: tl.stall,
                grey: a.pilot.grey,
                phase: self.phase,
            });
        }
    }

    /// Run `secs` seconds, calling `f` before every step (it may change `c` or stop early by
    /// returning false)
    pub fn run_for(&mut self, secs: f32, mut f: impl FnMut(&mut Lab) -> bool) {
        let end = self.t + secs;
        while self.t < end && !self.crashed {
            if !f(self) {
                break;
            }
            self.step();
        }
    }

    /// Fly towards `target` (world direction) with the instructor and the limiter
    pub fn fly(&mut self, target: Vec3) {
        let mut c = self.c;
        self.inst.limits = self.lim.enabled;
        self.inst.update(&self.world.aircraft, target, &mut c, DT);
        let want = c.pitch + c.pitch_trim;
        let got = self.lim.apply(&self.world.aircraft, want, DT);
        self.inst.limited(got - want);
        c.pitch = got - c.pitch_trim;
        self.c = c;
    }

    /// Hold `heading` / `altitude` with the instructor
    pub fn hold(&mut self, heading: f32, altitude: f32) {
        let d = direction_for(&self.world.aircraft, heading, altitude);
        self.fly(d);
    }

    /// Hold an indicated airspeed with the throttle (no afterburner): PI with a damping term
    /// on the acceleration (the engine lags by a second or two)
    pub fn autothrottle(&mut self, ias_kmh: f32) {
        let ias = self.world.aircraft.tele.ias;
        let accel = if self.last_ias > 0.0 { (ias - self.last_ias) / DT } else { 0.0 };
        self.last_ias = ias;
        self.accel_f += (accel - self.accel_f) * 0.02;
        let err = ias_kmh / 3.6 - ias;
        self.thr_i = (self.thr_i + err * 0.006 * DT).clamp(0.0, 1.0);
        self.c.throttle = (self.thr_i + err * 0.03 - self.accel_f * 0.12).clamp(0.0, 1.0);
    }

    pub fn finish(mut self) -> Run {
        self.run.set("crashed", if self.crashed { 1.0 } else { 0.0 });
        self.run
    }

    /// Samples of a phase
    pub fn phase_samples(&self, phase: u8) -> impl Iterator<Item = &Sample> {
        self.run.samples.iter().filter(move |s| s.phase == phase)
    }
}

fn max_by(it: impl Iterator<Item = f32>) -> f32 {
    it.fold(f32::NAN, |m, v| if m.is_nan() || v > m { v } else { m })
}

fn min_by(it: impl Iterator<Item = f32>) -> f32 {
    it.fold(f32::NAN, |m, v| if m.is_nan() || v < m { v } else { m })
}

/// True airspeed (km/h) for an indicated airspeed at an altitude
pub fn tas_for(ias_kmh: f32, altitude: f32) -> f32 {
    ias_kmh / crate::atmosphere::sigma(altitude).sqrt()
}

// ====================================================================== scenarios

/// Takeoff from the threshold: full dry power on the brakes, release, (light the
/// afterburner), rotate at `vr` km/h, lift off, gear up, climb out.
pub fn takeoff(terrain: Arc<Terrain>, afterburner: bool) -> Run {
    takeoff_from(terrain, afterburner, true)
}

/// Takeoff without the run-up on the brakes: the engine spools up from idle while rolling,
/// the way a player usually starts from the threshold.
pub fn takeoff_rolling(terrain: Arc<Terrain>, afterburner: bool) -> Run {
    takeoff_from(terrain, afterburner, false)
}

fn takeoff_from(terrain: Arc<Terrain>, afterburner: bool, runup: bool) -> Run {
    let name = match (afterburner, runup) {
        (true, true) => "takeoff (afterburner)",
        (false, true) => "takeoff (military power)",
        (true, false) => "rolling takeoff from idle (afterburner)",
        (false, false) => "rolling takeoff from idle (military power)",
    };
    let mut lab = Lab::on_runway(name, terrain, 0);
    let hdg = lab.ac().tele.heading;
    let hdg = if lab.ac().tele.tas < 1.0 { lab.world.terrain.airfield.runway.heading_deg } else { hdg };
    let vr = 250.0;
    // run-up on the brakes: the throttle goes to 85 % and the brake is released while the
    // engine is still spooling (the brakes alone hold ~70 % throttle)
    lab.c.wheel_brake = 1.0;
    if runup {
        lab.c.throttle = 0.85;
        lab.run_for(12.0, |l| l.ac().engine.spool < 0.93 || l.t < 3.0);
        lab.run.set("runup_drift_m", (lab.world.frame.to_planet(lab.ac().pos) - lab.origin).length() as f32);
    }
    // brake release
    lab.phase = 1;
    lab.c.wheel_brake = 0.0;
    lab.c.throttle = 1.0;
    lab.c.afterburner = afterburner;
    let start = lab.map_pos(lab.ac().pos);
    let t0 = lab.t;
    let mut airborne_since: Option<f32> = None;
    let mut liftoff: Option<(f32, f32, f32)> = None;
    let mut max_pitch_ground: f32 = 0.0;
    let mut dist_15m: Option<f32> = None;
    let ground_y = start.y - lab.ac().tele.radar_alt;
    lab.run_for(60.0, |l| {
        let a = l.ac();
        let ias = a.tele.ias * 3.6;
        let elev: f32 = if ias >= vr || !a.tele.on_ground { 11.0 } else { 0.0 };
        let h = hdg.to_radians();
        let dir = Vec3::new(h.sin() * elev.to_radians().cos(), elev.to_radians().sin(), -h.cos() * elev.to_radians().cos());
        if a.tele.on_ground {
            max_pitch_ground = max_pitch_ground.max(a.tele.pitch);
        }
        let any_contact = a.wheels.iter().any(|w| w.contact);
        if dist_15m.is_none() && a.tele.radar_alt > 15.0 {
            let d = l.map_pos(a.pos) - start;
            dist_15m = Some((d.x * d.x + d.z * d.z).sqrt());
        }
        let _ = ground_y;
        if !any_contact {
            let since = *airborne_since.get_or_insert(l.t);
            if liftoff.is_none() && l.t - since > 0.5 {
                let d = l.map_pos(a.pos) - start;
                // distance to the point where the wheels left the ground
                liftoff = Some(((d.x * d.x + d.z * d.z).sqrt() - a.vel.length() * 0.5, ias, since - t0));
            }
        } else {
            airborne_since = None;
        }
        l.fly(dir);
        if liftoff.is_some() && l.ac().tele.radar_alt > 12.0 {
            l.c.gear_down = false;
        }
        // stop once well established in the climb
        !(liftoff.is_some() && l.ac().tele.altitude > start.y + 600.0)
    });
    if let Some((d, v, t)) = liftoff {
        lab.run.set("liftoff_dist_m", d);
        lab.run.set("liftoff_kmh", v);
        lab.run.set("liftoff_time_s", t);
    } else {
        lab.run.set("liftoff_dist_m", f32::INFINITY);
    }
    lab.run.set("dist_to_15m_m", dist_15m.unwrap_or(f32::INFINITY));
    lab.run.set("max_pitch_on_ground", max_pitch_ground);
    lab.run.set("max_alpha", max_by(lab.phase_samples(1).map(|s| s.alpha)));
    lab.run.set("climb_vs_end", lab.ac().tele.vertical_speed);
    lab.run.set("end_ias_kmh", lab.ac().tele.ias * 3.6);
    lab.finish()
}

/// Trim for level flight with the instructor and autothrottle, then let go of everything
/// for `hands_off` seconds with the trim and throttle frozen.
pub fn level_flight(speed_kmh: f32, altitude: f32, hands_off: f32) -> Run {
    let mut lab = Lab::in_air("trimmed level flight, hands off", flat_terrain(), Vec3::new(-8000.0, altitude, 0.0), 90.0, tas_for(speed_kmh, altitude));
    lab.thr_i = 0.45;
    let mut stick_acc = Vec::new();
    let mut thr_acc = Vec::new();
    lab.run_for(60.0, |l| {
        l.hold(90.0, altitude);
        l.autothrottle(speed_kmh);
        if l.t > 55.0 {
            stick_acc.push(l.c.pitch + l.c.pitch_trim);
            thr_acc.push(l.c.throttle);
        }
        true
    });
    let trim = stick_acc.iter().sum::<f32>() / stick_acc.len().max(1) as f32;
    let thr = thr_acc.iter().sum::<f32>() / thr_acc.len().max(1) as f32;
    lab.run.set("trim_stick", trim);
    lab.run.set("trim_throttle", thr);
    lab.run.set("trim_alpha", lab.ac().tele.alpha.to_degrees());
    lab.phase = 1;
    lab.c = ControlInputs { throttle: thr, pitch_trim: trim, gear_down: false, ..Default::default() };
    let (h0, alt0, v0) = (lab.ac().tele.heading, lab.ac().tele.altitude, lab.ac().tele.ias * 3.6);
    lab.run_for(hands_off, |_| true);
    let ph: Vec<Sample> = lab.phase_samples(1).copied().collect();
    let rate = max_by(ph.iter().map(|s| s.p.abs().max(s.q.abs()).max(s.r.abs())));
    lab.run.set("max_rate_degs", rate);
    lab.run.set("max_bank", max_by(ph.iter().map(|s| s.bank.abs())));
    let hd = (lab.ac().tele.heading - h0 + 540.0).rem_euclid(360.0) - 180.0;
    lab.run.set("heading_drift", hd);
    lab.run.set("alt_change", lab.ac().tele.altitude - alt0);
    lab.run.set("max_alt_dev", max_by(ph.iter().map(|s| (s.alt - alt0).abs())));
    lab.run.set("speed_change_kmh", lab.ac().tele.ias * 3.6 - v0);
    lab.finish()
}

/// Hands-off dynamic stability: pitch doublet, roll pulse and rudder doublet from trim
pub fn perturbations(speed_kmh: f32, altitude: f32) -> Run {
    let mut lab = Lab::in_air("hands-off stability (doublets)", flat_terrain(), Vec3::new(-8000.0, altitude, 0.0), 90.0, tas_for(speed_kmh, altitude));
    lab.thr_i = 0.45;
    let mut stick_acc = Vec::new();
    let mut thr_acc = Vec::new();
    lab.run_for(40.0, |l| {
        l.hold(90.0, altitude);
        l.autothrottle(speed_kmh);
        if l.t > 30.0 {
            stick_acc.push(l.c.pitch + l.c.pitch_trim);
            thr_acc.push(l.c.throttle);
        }
        true
    });
    let trim = stick_acc.iter().sum::<f32>() / stick_acc.len().max(1) as f32;
    let thr = thr_acc.iter().sum::<f32>() / thr_acc.len().max(1) as f32;
    let base = ControlInputs { throttle: thr, pitch_trim: trim, gear_down: false, ..Default::default() };
    // (phase, axis, input) : pitch doublet, roll pulse, rudder doublet
    let tests: [(u8, usize, f32); 3] = [(1, 0, 0.35), (2, 1, 0.5), (3, 2, 0.6)];
    for (phase, axis, amp) in tests {
        lab.phase = phase;
        let t0 = lab.t;
        lab.run_for(25.0, |l| {
            let dt = l.t - t0;
            let mut c = base;
            let v = if dt < 0.5 { amp } else if dt < 1.0 && axis != 1 { -amp } else { 0.0 };
            match axis {
                0 => c.pitch = v,
                1 => c.roll = v,
                _ => c.yaw = v,
            }
            l.c = c;
            true
        });
        let ph: Vec<Sample> = lab.phase_samples(phase).copied().collect();
        let rate = |s: &Sample| match axis {
            0 => s.q.abs(),
            1 => s.p.abs().max(s.r.abs()),
            _ => s.r.abs().max(s.p.abs()),
        };
        let early = max_by(ph.iter().filter(|s| s.t - t0 < 4.0).map(rate));
        let late = max_by(ph.iter().filter(|s| s.t - t0 > 15.0).map(rate));
        let key = ["pitch", "roll", "yaw"][axis];
        lab.run.set(&format!("{key}_early_peak_degs"), early);
        lab.run.set(&format!("{key}_late_peak_degs"), late);
        lab.run.set(&format!("{key}_decay_ratio"), late / early.max(1e-3));
        if axis == 1 {
            lab.run.set("roll_bank_after_25s", lab.ac().tele.bank);
        }
        // re-trim between the tests
        lab.phase = 9;
        lab.run_for(20.0, |l| {
            l.hold(90.0, altitude);
            l.autothrottle(speed_kmh);
            true
        });
    }
    lab.finish()
}

/// Sustained maximum-G turn at military power: watch the speed bleed off
pub fn hard_turn(speed_kmh: f32, altitude: f32, limiter: bool) -> Run {
    let mut lab = Lab::in_air(if limiter { "hard turn (limiter on)" } else { "hard turn (limiter off)" }, flat_terrain(), Vec3::new(0.0, altitude, 0.0), 90.0, speed_kmh);
    lab.c.throttle = 1.0;
    lab.lim.enabled = limiter;
    lab.run_for(4.0, |l| {
        l.hold(90.0, altitude);
        true
    });
    lab.phase = 1;
    let v0 = lab.ac().tele.ias * 3.6;
    let alt0 = lab.ac().tele.altitude;
    let h0 = lab.ac().tele.heading;
    let mut turned = 0.0f32;
    let mut prev_h = h0;
    lab.run_for(20.0, |l| {
        let h = l.ac().tele.heading;
        turned += (h - prev_h + 540.0).rem_euclid(360.0) - 180.0;
        prev_h = h;
        // a level target far behind the right wing: maximum performance turn
        let d = direction_for(l.ac(), h + 110.0, alt0);
        l.fly(d);
        true
    });
    let ph: Vec<Sample> = lab.phase_samples(1).copied().collect();
    lab.run.set("ias_start_kmh", v0);
    lab.run.set("ias_end_kmh", lab.ac().tele.ias * 3.6);
    lab.run.set("speed_loss_pct", (1.0 - lab.ac().tele.ias * 3.6 / v0) * 100.0);
    lab.run.set("max_nz", max_by(ph.iter().map(|s| s.nz)));
    lab.run.set("mean_nz", ph.iter().map(|s| s.nz).sum::<f32>() / ph.len().max(1) as f32);
    lab.run.set("max_alpha", max_by(ph.iter().map(|s| s.alpha)));
    lab.run.set("turned_deg", turned);
    lab.run.set("alt_change", lab.ac().tele.altitude - alt0);
    lab.run.set("max_grey", max_by(ph.iter().map(|s| s.grey)));
    lab.finish()
}

/// 1 G stall: at idle, keep the altitude by easing the stick back as the speed decays (as a
/// pilot does), keep pulling to full aft stick and hold it: the wing stalls, the aircraft
/// sinks and the nose drops. Then recover: stick forward, full power, wings level, ease out of
/// the dive with the limiter on.
pub fn stall(altitude: f32) -> Run {
    let mut lab = Lab::in_air("stall and recovery", flat_terrain(), Vec3::new(-6000.0, altitude, 0.0), 90.0, tas_for(330.0, altitude));
    lab.c.throttle = 0.0;
    lab.lim.enabled = false;
    // slow down holding altitude with the instructor until the stick is well back
    lab.run_for(60.0, |l| {
        l.hold(90.0, altitude);
        l.c.throttle = 0.0;
        l.ac().tele.ias * 3.6 > 250.0
    });
    lab.run.set("entry_ias_kmh", lab.ac().tele.ias * 3.6);
    lab.phase = 1;
    let t0 = lab.t;
    let alt0 = lab.ac().tele.altitude;
    let s0 = lab.c.pitch + lab.c.pitch_trim;
    let crit = lab.ac().params.surfaces[0].alpha_crit.to_degrees();
    let mut stalled_at: Option<f32> = None;
    let mut stall_ias = 0.0;
    let mut max_pitch_after: f32 = -90.0;
    let mut min_pitch_after: f32 = 90.0;
    let mut drop: f32 = 0.0;
    // keep easing back (0.12 per second) to full aft stick, then hold it 8 s
    lab.run_for(30.0, |l| {
        let dt = l.t - t0;
        l.c.pitch = (s0 + dt * 0.12).min(1.0);
        l.c.pitch_trim = 0.0;
        // wings held level with the ailerons, gently
        l.c.roll = (-l.ac().tele.bank * 0.02 - l.ac().roll_rate() * 0.1).clamp(-0.3, 0.3);
        l.c.yaw = (l.ac().tele.beta * 2.0).clamp(-0.5, 0.5);
        l.c.throttle = 0.0;
        let a = l.ac();
        if stalled_at.is_none() && a.tele.alpha.to_degrees() > crit + 1.0 {
            stalled_at = Some(l.t);
            stall_ias = a.tele.ias * 3.6;
        }
        if stalled_at.is_some() {
            max_pitch_after = max_pitch_after.max(a.tele.pitch);
            min_pitch_after = min_pitch_after.min(a.tele.pitch);
            drop = drop.max(max_pitch_after - a.tele.pitch);
        }
        // hold full aft stick for 8 s after it reached the stop
        !(l.c.pitch >= 1.0 && stalled_at.is_some_and(|t| l.t - t > 8.0))
    });
    let ph: Vec<Sample> = lab.phase_samples(1).copied().collect();
    lab.run.set("stalled", if stalled_at.is_some() { 1.0 } else { 0.0 });
    lab.run.set("stall_ias_kmh", stall_ias);
    lab.run.set("max_alpha", max_by(ph.iter().map(|s| s.alpha)));
    lab.run.set("max_stall_frac", max_by(ph.iter().map(|s| s.stall)));
    lab.run.set("nose_drop_deg", drop);
    lab.run.set("min_pitch_in_stall", min_pitch_after);
    lab.run.set("max_bank_in_stall", max_by(ph.iter().map(|s| s.bank.abs())));
    lab.run.set("min_vs_in_stall", min_by(ph.iter().map(|s| s.vs)));
    // recovery
    lab.phase = 2;
    let t1 = lab.t;
    lab.lim.enabled = true;
    lab.inst.reset(&lab.world.aircraft);
    let mut recovered: Option<f32> = None;
    // (a fixed heading: an aim that turns with the aircraft would feed its own yaw back)
    let h = lab.ac().tele.heading;
    lab.run_for(30.0, |l| {
        let dt = l.t - t1;
        l.c.throttle = 1.0;
        if dt < 1.5 {
            // unload: stick forward
            l.c.pitch = -0.2;
            l.c.roll = (-l.ac().tele.bank * 0.03).clamp(-1.0, 1.0);
        } else {
            let d = direction_for(l.ac(), h, l.ac().tele.altitude + 2000.0);
            l.fly(d);
        }
        let a = l.ac();
        if recovered.is_none() && dt > 1.5 && a.tele.alpha.to_degrees() < 15.0 && a.tele.vertical_speed > 0.0 && a.tele.stall < 0.05 {
            recovered = Some(l.t - t1);
        }
        recovered.is_none() || l.t - t1 < recovered.unwrap() + 3.0
    });
    let min_alt = min_by(lab.run.samples.iter().filter(|s| s.phase >= 1).map(|s| s.alt));
    lab.run.set("recovery_time_s", recovered.unwrap_or(f32::INFINITY));
    lab.run.set("alt_loss_m", alt0 - min_alt);
    lab.run.set("max_nz_recovery", max_by(lab.phase_samples(2).map(|s| s.nz)));
    lab.finish()
}

/// Brakes on, engine at `throttle`, standing on the runway for `secs`
pub fn brakes(terrain: Arc<Terrain>, throttle: f32, secs: f32) -> Run {
    let mut lab = Lab::on_runway("standing on the brakes", terrain, 0);
    lab.c.wheel_brake = 1.0;
    lab.c.throttle = throttle;
    lab.run_for(1.5, |_| true);
    let p0 = lab.ac().pos;
    let mut max_v: f32 = 0.0;
    let mut max_vy: f32 = 0.0;
    let mut min_y = f32::MAX;
    let mut max_y = f32::MIN;
    lab.phase = 1;
    lab.run_for(secs, |l| {
        let a = l.ac();
        max_v = max_v.max(a.vel.length());
        max_vy = max_vy.max(a.vel.y.abs());
        min_y = min_y.min(a.tele.altitude);
        max_y = max_y.max(a.tele.altitude);
        true
    });
    let d = lab.ac().pos - p0;
    lab.run.set("drift_cm", (d.x * d.x + d.z * d.z).sqrt() * 100.0);
    lab.run.set("max_speed_mms", max_v * 1000.0);
    lab.run.set("max_vy_mms", max_vy * 1000.0);
    lab.run.set("height_range_mm", (max_y - min_y) * 1000.0);
    lab.run.set("max_rate_degs", max_by(lab.phase_samples(1).map(|s| s.p.abs().max(s.q.abs()).max(s.r.abs()))));
    lab.finish()
}

/// Visual approach on a 3 degree glide path to runway 09, flare, touchdown, braking stop
pub fn landing(terrain: Arc<Terrain>) -> Run {
    let rw = terrain.airfield.runway.clone();
    let dir = rw.dir();
    let thr = rw.threshold(0);
    let aim = thr + dir * 320.0;
    let dist = 5000.0;
    let start = aim - dir * dist + Vec3::Y * (dist * 3f32.to_radians().tan());
    let mut lab = Lab::in_air("approach and landing", terrain, start, rw.heading_deg, 290.0);
    lab.world.aircraft.controls.gear_down = true;
    lab.world.aircraft.surfaces.gear = 1.0;
    lab.world.aircraft.controls.flaps = 2;
    lab.world.aircraft.surfaces.flap = lab.world.aircraft.params.flap_detents[2];
    lab.c.gear_down = true;
    lab.c.flaps = 2;
    lab.thr_i = 0.45;
    let approach_kmh = 285.0;
    let mut touchdown: Option<(f32, f32, f32)> = None;
    let mut first_sink: Option<f32> = None;
    let mut nose_down = false;
    lab.run_for(150.0, |l| {
        let a = l.ac().clone();
        let on = a.wheels.iter().any(|w| w.contact);
        if on && touchdown.is_none() {
            let (along, _) = rw.local(l.map_pos(a.pos));
            touchdown = Some((along + rw.length * 0.5, a.tele.ias * 3.6, l.t));
            l.phase = 2;
        }
        if touchdown.is_none() {
            let ra = a.tele.radar_alt;
            let to_aim = aim - l.map_pos(a.pos);
            let mut d = to_aim.normalize();
            if ra < 12.0 {
                // flare: shallow the descent progressively, ease the power off
                l.phase = 1;
                let v = a.vel.length().max(30.0);
                let vs_des = -0.7 - 0.16 * ra;
                let fpa = (vs_des / v).asin();
                let h = rw.heading_deg.to_radians();
                d = Vec3::new(h.sin() * fpa.cos(), fpa.sin(), -h.cos() * fpa.cos());
                l.autothrottle(approach_kmh - 25.0 * (1.0 - ra / 12.0));
                if ra < 2.0 {
                    l.c.throttle = 0.0;
                }
            } else {
                l.autothrottle(approach_kmh);
            }
            // lateral: steer back onto the centre line
            let (_, side) = rw.local(l.map_pos(a.pos));
            d -= rw.right() * (side * 0.004).clamp(-0.05, 0.05);
            l.fly(d.normalize());
        } else {
            if first_sink.is_none()
                && let Some(s) = l.run.events.iter().find(|e| e.contains("touchdown"))
            {
                let sink: f32 = s.split("sink ").nth(1).and_then(|r| r.split(' ').next()).and_then(|v| v.parse().ok()).unwrap_or(0.0);
                first_sink = Some(sink);
            }
            // derotate, then brake; keep straight with the rudder / nose wheel
            l.c.throttle = 0.0;
            l.c.roll = 0.0;
            if a.wheels[0].contact {
                nose_down = true;
            }
            // lower the nose gently (about 3 deg/s), then let it ride
            l.c.pitch = if nose_down { 0.0 } else { ((-3f32.to_radians() - a.pitch_rate()) * 2.0 + 0.25).clamp(-0.3, 0.6) };
            l.c.wheel_brake = if nose_down { 1.0 } else { 0.0 };
            l.c.airbrake = true;
            let (_, side) = rw.local(l.map_pos(a.pos));
            let h = rw.heading_deg.to_radians();
            let flat = Vec3::new(h.sin(), 0.0, -h.cos()) - rw.right() * (side * 0.02).clamp(-0.2, 0.2);
            let fwd = a.forward();
            let err = Vec3::new(fwd.x, 0.0, fwd.z).normalize().cross(flat.normalize()).y;
            l.c.yaw = (-err * 4.0 - a.yaw_rate() * 0.8).clamp(-1.0, 1.0);
            l.c.nose_steer = l.c.yaw;
            if a.vel.length() < 2.0 {
                return false;
            }
        }
        true
    });
    if let Some((x, v, t)) = touchdown {
        lab.run.set("touchdown_from_threshold_m", x);
        lab.run.set("touchdown_kmh", v);
        let stop = rw.local(lab.map_pos(lab.ac().pos)).0 + rw.length * 0.5;
        lab.run.set("rollout_m", stop - x);
        lab.run.set("rollout_time_s", lab.t - t);
        lab.run.set("stopped_from_threshold_m", stop);
    }
    lab.run.set("touchdown_sink", first_sink.unwrap_or(f32::NAN));
    lab.finish()
}

/// Drop onto the runway with a given sink rate (m/s) and gear state; reports crash or not
pub fn touchdown_drop(terrain: Arc<Terrain>, sink: f32, gear_down: bool) -> Run {
    let rw = terrain.airfield.runway.clone();
    let p = rw.threshold(0) + rw.dir() * 600.0 + Vec3::Y * 2.6;
    let mut lab = Lab::in_air(&format!("drop at {sink:.1} m/s, gear {}", if gear_down { "down" } else { "up" }), terrain, p, rw.heading_deg, 270.0);
    {
        let a = &mut lab.world.aircraft;
        a.controls.gear_down = gear_down;
        a.surfaces.gear = if gear_down { 1.0 } else { 0.0 };
        a.vel.y = -sink;
        // landing attitude: nose up 7 degrees
        a.rot = crate::airfield::heading_rot(rw.heading_deg) * glam::Quat::from_rotation_x(7f32.to_radians());
    }
    lab.c.gear_down = gear_down;
    lab.c.throttle = 0.0;
    lab.run_for(4.0, |l| {
        // keep the attitude like a pilot holding the flare
        l.c.pitch = 0.2;
        true
    });
    let crashed = lab.crashed;
    let mut run = lab.finish();
    run.set("crashed", if crashed { 1.0 } else { 0.0 });
    run
}

/// Full afterburner, low level: the top speed reached after `secs`
pub fn top_speed(altitude: f32, secs: f32) -> Run {
    let mut lab = Lab::in_air("top speed, full afterburner", flat_terrain(), Vec3::new(-20000.0, altitude, 0.0), 90.0, 900.0);
    lab.c.throttle = 1.0;
    lab.c.afterburner = true;
    lab.run_for(secs, |l| {
        l.hold(90.0, altitude);
        true
    });
    lab.run.set("ias_kmh", lab.ac().tele.ias * 3.6);
    lab.run.set("tas_kmh", lab.ac().tele.tas * 3.6);
    lab.run.set("mach", lab.ac().tele.mach);
    let n = lab.run.samples.len();
    let last = &lab.run.samples[n.saturating_sub(21)..];
    let accel = (last.last().map(|s| s.ias_kmh).unwrap_or(0.0) - last.first().map(|s| s.ias_kmh).unwrap_or(0.0)) / 3.6;
    lab.run.set("accel_last_1s_ms2", accel);
    lab.finish()
}

/// Full roll stick for 3 s: roll rate
pub fn roll_rate(speed_kmh: f32, altitude: f32) -> Run {
    let mut lab = Lab::in_air(&format!("full roll at {speed_kmh:.0} km/h"), flat_terrain(), Vec3::new(0.0, altitude, 0.0), 90.0, speed_kmh);
    lab.c.throttle = 0.9;
    lab.run_for(3.0, |l| {
        l.hold(90.0, altitude);
        true
    });
    lab.phase = 1;
    let trim = lab.c.pitch;
    lab.run_for(3.0, |l| {
        l.c.pitch = trim;
        l.c.roll = 1.0;
        l.c.yaw = 0.0;
        true
    });
    lab.run.set("max_roll_rate_degs", max_by(lab.phase_samples(1).map(|s| s.p)));
    lab.run.set("max_yaw_rate_degs", max_by(lab.phase_samples(1).map(|s| s.r.abs())));
    lab.finish()
}

/// 1 G stall speed: hold altitude at idle and slow down until the altitude can't be held
pub fn stall_speed(flaps: u8, gear_down: bool) -> Run {
    let alt = 2000.0;
    let mut lab = Lab::in_air(&format!("1G stall speed (flaps {flaps}, gear {})", if gear_down { "down" } else { "up" }), flat_terrain(), Vec3::new(0.0, alt, 0.0), 90.0, 380.0);
    {
        let a = &mut lab.world.aircraft;
        a.controls.flaps = flaps;
        a.controls.gear_down = gear_down;
        a.surfaces.flap = a.params.flap_detents[flaps as usize];
        a.surfaces.gear = if gear_down { 1.0 } else { 0.0 };
    }
    lab.c.flaps = flaps;
    lab.c.gear_down = gear_down;
    lab.lim.enabled = false;
    let mut min_ias = f32::MAX;
    let mut alpha_at_min = 0.0;
    // angle of maximum quasi-static lift in this configuration
    let a_cl_max = {
        let a = lab.ac();
        (0..60).map(|i| (i as f32 * 0.5).to_radians()).fold((0.0f32, f32::MIN), |best, al| {
            let l = a.static_aero(al, a.trim_stab(al)).0;
            if l > best.1 { (al, l) } else { best }
        }).0
    };
    lab.run_for(120.0, |l| {
        l.hold(90.0, alt);
        // low power: a slow, quasi-steady deceleration
        l.c.throttle = 0.15;
        let a = l.ac();
        let ias = a.tele.ias * 3.6;
        // the 1 G stall: the angle of attack reaches that of maximum lift
        if a.tele.alpha > a_cl_max {
            min_ias = ias;
            alpha_at_min = a.tele.alpha.to_degrees();
            return false;
        }
        // stop when the altitude is clearly lost
        a.tele.altitude > alt - 120.0
    });
    lab.run.set("stall_ias_kmh", min_ias);
    lab.run.set("alpha_at_min_speed", alpha_at_min);
    lab.finish()
}

/// Run every scenario (used by the flight lab's `all`)
pub fn all(terrain: Arc<Terrain>) -> Vec<Run> {
    vec![
        takeoff(terrain.clone(), true),
        takeoff(terrain.clone(), false),
        level_flight(600.0, 3000.0, 60.0),
        perturbations(550.0, 3000.0),
        hard_turn(750.0, 3000.0, true),
        stall(3000.0),
        brakes(terrain.clone(), 0.0, 20.0),
        landing(terrain.clone()),
        touchdown_drop(terrain.clone(), 2.0, true),
        touchdown_drop(terrain.clone(), 6.0, true),
        touchdown_drop(terrain.clone(), 1.0, false),
        top_speed(300.0, 120.0),
        roll_rate(600.0, 3000.0),
        stall_speed(0, false),
        stall_speed(2, true),
    ]
}
