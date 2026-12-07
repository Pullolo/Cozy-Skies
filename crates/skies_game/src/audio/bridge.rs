//! Game -> synth translation: maps the aircraft state and the camera onto `JetParams` and
//! the aircraft events onto one-shots. The only part of the audio code that knows
//! `skies_core` types, so the offline renderer (tests) drives it exactly like the game.
use super::synth::{Cmd, JetParams, ShotKind, SPEED_OF_SOUND};
use super::AudioInput;
use skies_core::aircraft::AircraftEvent;
use skies_core::airfield::Surface;

/// Same curve as `Engine::dry_fraction`, from the normalised spool
fn dry_fraction(idle_thrust: f32, power: f32) -> f32 {
    idle_thrust + (1.0 - idle_thrust) * power.powf(1.7)
}

fn smoothstep(e0: f32, e1: f32, x: f32) -> f32 {
    let t = ((x - e0) / (e1 - e0)).clamp(0.0, 1.0);
    t * t * (3.0 - 2.0 * t)
}

/// Max wheels tracked for touchdown rate limiting
const MAX_WHEELS: usize = 8;

#[derive(Default)]
pub struct Bridge {
    gear_prev: Option<f32>,
    gear_down: bool,
    /// Seconds the gear motor keeps running (bridges frames where the position didn't move)
    motor_hold: f32,
    scrape: f32,
    /// Per-wheel touchdown cooldown (s): bounces don't machine-gun chirps
    td_cool: [f32; MAX_WHEELS],
    /// Above Mach 1 (re-armed below Mach 0.97, so hovering at the barrier booms once)
    supersonic: bool,
}

impl Bridge {
    pub fn new() -> Bridge {
        Bridge { gear_down: true, ..Default::default() }
    }

    /// Translate one game frame. Sends one `Cmd::Frame` followed by any one-shots.
    pub fn frame(&mut self, inp: &AudioInput, send: &mut dyn FnMut(Cmd)) {
        let a = inp.aircraft;
        let p = &a.params;
        let dt = inp.dt.clamp(0.0, 0.25);
        let alive = a.crashed.is_none();

        // ---------------------------------------------------------------- engine
        let idle = p.idle_spool.clamp(0.0, 0.95);
        let power = ((a.engine.spool - idle) / (1.0 - idle)).clamp(0.0, 1.0);
        // the fan idles far lower than the core and catches up at the top
        let n1 = 0.22 + 0.78 * power.powf(0.85);
        let tr = if p.thrust_dry > 0.0 { a.engine.thrust / p.thrust_dry } else { 0.0 };
        // thrust (lapses with altitude), never below a fraction of what the spool implies
        let thrust = tr.clamp(0.0, 1.0).max(0.4 * dry_fraction(p.idle_thrust, power));

        // ---------------------------------------------------------------- ground
        let mut roll: f32 = 0.0;
        let mut load = 0.0;
        let mut on = 0usize;
        let mut rough = 0usize;
        let mut skid: f32 = 0.0;
        for (i, w) in a.wheels.iter().enumerate() {
            if !w.contact {
                continue;
            }
            let r = p.gear.get(i).map(|g| g.wheel_radius).unwrap_or(0.35);
            roll = roll.max(w.omega.abs() * r);
            load += w.load.max(0.0);
            on += 1;
            if matches!(w.surface, Some(Surface::Grass | Surface::Rock)) {
                rough += 1;
            }
            skid = skid.max(w.skid);
        }
        let weight = (p.mass * 9.81).max(1.0);

        // gear actuators run while the gear position changes
        let gear = a.surfaces.gear;
        if let Some(prev) = self.gear_prev
            && (gear - prev).abs() > 1e-6
        {
            self.motor_hold = 0.15;
            self.gear_down = gear > prev;
        }
        self.gear_prev = Some(gear);
        self.motor_hold = (self.motor_hold - dt).max(0.0);
        for c in self.td_cool.iter_mut() {
            *c = (*c - dt).max(0.0);
        }

        // ---------------------------------------------------------------- events
        let mut shots: [Option<ShotKind>; 16] = [None; 16];
        let mut ns = 0;
        let mut push = |k: ShotKind| {
            if ns < shots.len() {
                shots[ns] = Some(k);
                ns += 1;
            }
        };
        let mut scrape_peak: f32 = 0.0;
        for e in inp.events {
            match *e {
                AircraftEvent::Touchdown { wheel, sink, speed } => {
                    let cool = self.td_cool.get_mut(wheel.min(MAX_WHEELS - 1));
                    if (speed > 3.0 || sink > 0.3) && cool.as_ref().is_none_or(|c| **c <= 0.0) {
                        if let Some(c) = cool {
                            *c = 0.15;
                        }
                        let nose = p.gear.get(wheel).is_some_and(|g| g.steerable);
                        push(ShotKind::Touchdown { sink: sink.max(0.0), speed: speed.max(0.0), nose });
                    }
                }
                AircraftEvent::Scrape { speed, .. } => scrape_peak = scrape_peak.max(smoothstep(2.0, 40.0, speed)),
                AircraftEvent::Crash(info) => push(ShotKind::Crash { speed: info.vel.length() }),
                AircraftEvent::GearMoving { down } => {
                    self.gear_down = down;
                    self.motor_hold = self.motor_hold.max(0.25);
                    push(ShotKind::GearUnlock { down });
                }
                AircraftEvent::GearLocked { down } => {
                    self.motor_hold = 0.0;
                    push(ShotKind::GearLock { down });
                }
                AircraftEvent::AfterburnerLit => push(ShotKind::AbLight),
            }
        }
        // sonic boom going through Mach 1
        let mach = a.tele.mach;
        if alive && !self.supersonic && mach >= 1.0 {
            self.supersonic = true;
            push(ShotKind::SonicBoom);
        } else if self.supersonic && (mach < 0.97 || !alive) {
            self.supersonic = false;
        }
        // scraping arrives as a stream of events: hold the level briefly between them
        self.scrape = scrape_peak.max(self.scrape * (-dt / 0.08).exp());

        // ---------------------------------------------------------------- listener
        let cockpit = inp.cockpit;
        let distance = if cockpit { 0.0 } else { inp.cam_distance.max(0.0) };
        let v = inp.closing_speed.clamp(-0.8 * SPEED_OF_SOUND, 0.8 * SPEED_OF_SOUND);
        let doppler = if cockpit { 1.0 } else { (SPEED_OF_SOUND / (SPEED_OF_SOUND - v)).clamp(0.5, 2.0) };
        // approaching: you hear the inlet (whine); going away: the jet (roar). Only for a
        // camera that is not riding along with the aircraft.
        let aspect = if cockpit { 0.0 } else { (v / 80.0).clamp(-1.0, 1.0) * smoothstep(20.0, 60.0, distance) };

        let t = &a.tele;
        let jp = JetParams {
            power,
            n1,
            n2: a.engine.spool.clamp(0.0, 1.1),
            thrust,
            ab: a.engine.ab.clamp(0.0, 1.0),
            running: if alive { 1.0 } else { 0.0 },
            wind: if alive { (t.qbar.max(0.0) / 40_000.0).powf(0.6) } else { 0.0 },
            tas: if alive { t.tas.max(0.0) } else { 0.0 },
            buffet: if alive { t.buffet.clamp(0.0, 1.0) } else { 0.0 },
            airbrake: a.surfaces.airbrake.clamp(0.0, 1.0),
            gear: gear.clamp(0.0, 1.0),
            airborne: if on == 0 { 1.0 } else { 0.0 },
            stall_warning: if alive { t.stall_warning.clamp(0.0, 1.0) } else { 0.0 },
            over_g: if alive && !t.on_ground { smoothstep(p.limit_g - 0.2, p.limit_g + 0.6, t.nz_smooth) } else { 0.0 },
            grey: a.pilot.grey.clamp(0.0, 1.0),
            roll_speed: if alive { roll } else { 0.0 },
            load: if alive { (load / weight).min(1.5) } else { 0.0 },
            rough: if on > 0 { rough as f32 / on as f32 } else { 0.0 },
            skid: if alive { skid.clamp(0.0, 1.0) } else { 0.0 },
            gear_motor: if alive && self.motor_hold > 0.0 { 1.0 } else { 0.0 },
            gear_down: self.gear_down,
            scrape: if alive { self.scrape } else { 0.0 },
            cockpit,
            distance,
            doppler,
            aspect,
            paused: inp.paused,
        };
        send(Cmd::Frame(jp));
        for k in shots.iter().take(ns).flatten() {
            send(Cmd::Shot(*k));
        }
    }
}
