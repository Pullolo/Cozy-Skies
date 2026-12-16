//! The space interceptor: VTOL hover, takeoff, responsive pointing, and a climb to orbit
//! with the flight assist (the way a player would fly it).
use glam::Vec3;
use skies_core::aircraft::{Aircraft, ControlInputs};
use skies_core::planet;
use skies_core::ship::{interceptor, ShipControl};
use skies_core::sim::{Spawn, World, DT};
use skies_core::terrain::Terrain;
use std::sync::Arc;

struct Run {
    world: World,
    sc: ShipControl,
    pilot: ControlInputs,
    t: f32,
}

impl Run {
    fn pad() -> Run {
        let world = World::new(Arc::new(Terrain::generate(7)), interceptor(), Spawn::Pad);
        let pilot = world.aircraft.controls;
        Run { world, sc: ShipControl::default(), pilot, t: 0.0 }
    }

    fn air(alt: f32, speed: f32) -> Run {
        let mut r = Run::pad();
        r.world.frame = planet::Frame::default();
        r.world.aircraft = Aircraft::new(interceptor(), Vec3::new(0.0, alt, 0.0), 90.0, speed);
        r.world.aircraft.controls.gear_down = false;
        r.pilot = r.world.aircraft.controls;
        r.pilot.gear_down = false;
        r
    }

    fn a(&self) -> &Aircraft {
        &self.world.aircraft
    }

    /// Fly `secs` towards the aim `f` gives (called every step)
    fn fly(&mut self, secs: f32, mut f: impl FnMut(&Aircraft, &mut ControlInputs) -> Vec3) {
        let end = self.t + secs;
        while self.t < end {
            let aim = f(&self.world.aircraft, &mut self.pilot);
            let c = self.sc.controls(&self.world.aircraft, &self.pilot, aim, DT);
            self.world.update(DT, &c);
            self.t += DT;
            assert!(self.world.aircraft.crashed.is_none(), "crashed at {:.1} s", self.t);
        }
    }
}

fn level(a: &Aircraft) -> Vec3 {
    let up = planet::up_at(a.pos);
    let f = a.forward();
    (f - up * f.dot(up)).normalize()
}

#[test]
fn vertical_takeoff_and_hover() {
    let mut r = Run::pad();
    // stands still on its legs
    r.fly(3.0, |a, _| level(a));
    let alt0 = r.a().tele.altitude;
    assert!(r.a().tele.on_ground, "not on the ground");
    assert!(r.a().vel.length() < 0.05, "creeps: {}", r.a().vel.length());
    // hold "up" for 4 s, then let go: climbs, then holds the height
    r.fly(4.0, |a, p| {
        p.lift = 1.0;
        level(a)
    });
    let climbed = r.a().tele.altitude - alt0;
    assert!(climbed > 40.0 && climbed < 110.0, "climbed {climbed:.1} m");
    r.pilot.gear_down = false;
    r.fly(3.0, |a, p| {
        p.lift = 0.0;
        level(a)
    });
    let h0 = r.a().tele.altitude;
    let p0 = r.world.frame.to_planet(r.a().pos);
    r.fly(20.0, |a, _| level(a));
    let dh = r.a().tele.altitude - h0;
    let drift = (r.world.frame.to_planet(r.a().pos) - p0).length();
    println!("hover: climbed {climbed:.1} m, then height change {dh:.2} m, drift {drift:.2} m in 20 s");
    assert!(dh.abs() < 1.0, "hover lost {dh:.2} m");
    assert!(drift < 2.0, "hover drifted {drift:.2} m");
    // and lands softly again
    r.pilot.gear_down = true;
    r.fly(14.0, |a, p| {
        p.lift = -0.5;
        level(a)
    });
    assert!(r.a().tele.on_ground, "did not land (agl {:.1})", r.a().tele.radar_alt);
}

#[test]
fn points_quickly_and_turns_hard_in_the_air() {
    // nose to an aim 90 degrees to the side: time until the nose is within 2 degrees
    let mut r = Run::air(3000.0, 220.0);
    r.pilot.throttle = 0.8;
    let start = r.a().forward();
    let aim = Vec3::Y.cross(start).normalize();
    let mut t_nose = None;
    let mut t_path = None;
    let mut max_g: f32 = 0.0;
    let mut overshoot: f32 = 0.0;
    for i in 0..(240 * 12) {
        r.fly(DT, |_, _| aim);
        let a = r.a();
        let off = a.forward().dot(aim).clamp(-1.0, 1.0).acos().to_degrees();
        let path = a.vel.normalize().dot(aim).clamp(-1.0, 1.0).acos().to_degrees();
        max_g = max_g.max(a.tele.nz);
        if t_nose.is_none() && off < 2.0 {
            t_nose = Some(i as f32 * DT);
        }
        if t_nose.is_some() {
            // past the aim = the nose swings beyond it on the far side
            let side = a.forward().dot(-start);
            overshoot = overshoot.max(side.asin().to_degrees().max(0.0));
        }
        if t_path.is_none() && path < 5.0 {
            t_path = Some(i as f32 * DT);
        }
    }
    println!("90 deg turn at 790 km/h: nose {t_nose:?} s, flight path {t_path:?} s, max {max_g:.1} g, overshoot {overshoot:.1} deg");
    // the G limiter keeps the nose near the flight path at this speed, so the nose and the
    // path turn together, at about the 9 g the pilot can take
    assert!(t_path.is_some_and(|t| t < 6.0), "path took {t_path:?}");
    assert!(max_g < 10.0, "pulled {max_g:.1} g");
    assert!(overshoot < 3.0);

    // in space the nose snaps round: 90 degrees in well under 2 s, no overshoot
    let mut r = Run::air(150_000.0, 200.0);
    let start = r.a().forward();
    let aim = Vec3::Y.cross(start).normalize();
    let mut t_nose = None;
    let mut overshoot: f32 = 0.0;
    for i in 0..(240 * 4) {
        r.fly(DT, |_, _| aim);
        let a = r.a();
        let off = a.forward().dot(aim).clamp(-1.0, 1.0).acos().to_degrees();
        if t_nose.is_none() && off < 2.0 {
            t_nose = Some(i as f32 * DT);
        }
        overshoot = overshoot.max(a.forward().dot(-start).asin().to_degrees().max(0.0));
    }
    println!("90 deg nose turn in space: {t_nose:?} s, overshoot {overshoot:.1} deg");
    assert!(t_nose.is_some_and(|t| t < 1.6), "nose took {t_nose:?}");
    assert!(overshoot < 2.0, "overshoot {overshoot:.1}");
}

#[test]
fn climbs_to_orbit_by_pointing_and_boosting() {
    // the player's way: take off, point 35 degrees up and boost; once the HUD's apoapsis
    // reads 100 km, let go and coast along the flight path to the top; there point at the
    // horizon and boost until orbit speed, then let go
    let mut r = Run::pad();
    r.fly(3.0, |a, p| {
        p.lift = 1.0;
        level(a)
    });
    r.pilot.lift = 0.0;
    r.pilot.gear_down = false;
    let mut phase = 0;
    let mut t_orbit = 0.0;
    r.fly(600.0, |a, p| {
        let up = planet::up_at(a.pos);
        let h = level(a);
        let alt = a.tele.altitude;
        if phase == 0 {
            p.throttle = 1.0;
            p.afterburner = true;
            if planet::orbit(a.pos, a.vel).apoapsis > 100_000.0 {
                phase = 1;
            }
            return (h * 35f32.to_radians().cos() + up * 35f32.to_radians().sin()).normalize();
        }
        if phase == 1 {
            // coast to the top along the flight path, assist off (with it on the craft would
            // fly straight on where it points)
            p.assist = false;
            p.throttle = 0.0;
            p.afterburner = false;
            if a.tele.vertical_speed < 30.0 {
                phase = 2;
            }
            return a.vel.normalize();
        }
        if phase == 2 {
            p.assist = true;
            p.throttle = 1.0;
            p.afterburner = true;
            if a.vel.length() >= planet::orbit_speed(alt) {
                phase = 3;
            }
        }
        if phase == 3 {
            p.throttle = 0.0;
            p.afterburner = false;
        }
        // horizon, in the direction of travel
        let v = a.vel - up * a.vel.dot(up);
        v.normalize_or(h)
    });
    if phase == 3 {
        t_orbit = r.t;
    }
    let a = r.a();
    let o = planet::orbit(a.pos, a.vel);
    println!("orbit after {:.0} s (phase {phase}): ap {:.1} km pe {:.1} km, period {:.0} s, alt {:.1} km", t_orbit, o.apoapsis / 1000.0, o.periapsis / 1000.0, o.period, a.tele.altitude / 1000.0);
    assert_eq!(phase, 3, "never reached orbit speed");
    assert!(o.periapsis > 85_000.0, "periapsis {:.0}", o.periapsis);
    assert!(o.apoapsis < 140_000.0, "apoapsis {:.0}", o.apoapsis);
}

#[test]
fn hyperspace_arrivals_coast_next_to_their_target() {
    use skies_core::universe::{arrival, Place, Target, Universe};
    let u = Universe::generate(7);
    for place in [Place::Planet(1), Place::Poi(0, 0), Place::Poi(0, 1)] {
        let target = Target { galaxy: 0, system: 0, place };
        let t0 = 500.0;
        let (pos, vel, fwd) = arrival(&u, &target, t0);
        let mut r = Run::pad();
        let loc = u.arrival_loc(&target);
        r.world.relief = u.planet(loc).relief;
        r.world.traffic.clear();
        r.world.place(pos, vel, fwd);
        r.pilot = r.world.aircraft.controls;
        r.pilot.assist = true;
        r.pilot.gear_down = false;
        let a = r.world.aircraft.forward();
        assert!(a.dot(r.world.frame.dir_to_local(fwd.as_vec3())) > 0.999, "faces its course");
        r.fly(60.0, |a, _| a.forward());
        let a = r.a();
        assert!(a.crashed.is_none());
        let p = r.world.frame.to_planet(a.pos);
        if let Place::Poi(pl, i) = place {
            let (pp, _) = u.planet(loc).pois[i].orbit.state(t0 + r.t as f64);
            let d = (p - pp).length();
            println!("{place:?} on planet {pl}: {d:.0} m from the point of interest after 60 s");
            assert!(d > 2500.0 && d < 4500.0, "drifted to {d:.0} m");
        } else {
            let o = planet::orbit(a.pos, a.vel);
            println!("{place:?}: orbit {:.1} x {:.1} km", o.periapsis / 1000.0, o.apoapsis / 1000.0);
            assert!(o.periapsis > 140_000.0 && o.apoapsis < 160_000.0);
        }
    }
}

#[test]
fn goes_where_it_points_in_space_relative_to_its_orbit() {
    // next to a point of interest: boost to ~150 m/s relative, then swing the nose round;
    // the flight path follows within a second, and braking stops it next to the field
    use skies_core::universe::{arrival, Place, Target, Universe};
    let u = Universe::generate(7);
    let target = Target { galaxy: 0, system: 0, place: Place::Poi(0, 0) };
    let (pos, vel, fwd) = arrival(&u, &target, 500.0);
    let mut r = Run::pad();
    r.world.relief = u.planet(u.arrival_loc(&target)).relief;
    r.world.traffic.clear();
    r.world.place(pos, vel, fwd);
    assert!(r.a().ref_orbit.is_some(), "no reference orbit");
    r.pilot = r.world.aircraft.controls;
    r.pilot.gear_down = false;
    assert!(r.pilot.assist);
    let start = r.a().forward();
    r.pilot.throttle = 1.0;
    r.fly(8.0, |_, _| start);
    r.pilot.throttle = 0.0;
    let rel = r.a().rel_vel();
    println!("relative speed after the boost: {:.0} m/s", rel.length());
    assert!(rel.length() > 80.0, "slow boost: {:.0} m/s", rel.length());
    assert!(rel.normalize().dot(start) > 0.999, "boost not along the nose");
    // turn 90 degrees to the side (about the local up)
    let side = planet::up_at(r.a().pos).cross(start).normalize();
    let mut t_path = None;
    for i in 0..(240 * 4) {
        r.fly(DT, |_, _| side);
        let v = r.a().rel_vel();
        if t_path.is_none() && v.normalize().dot(side) > 5f32.to_radians().cos() {
            t_path = Some(i as f32 * DT);
        }
    }
    let speed = r.a().rel_vel().length();
    println!("90 deg turn in space: flight path within 5 deg after {t_path:?} s, speed {speed:.0} m/s");
    assert!(t_path.is_some_and(|t| t < 1.8), "path took {t_path:?}");
    assert!((speed - rel.length()).abs() < 0.1 * rel.length(), "lost speed: {speed:.0}");
    // brake: stops relative to the field and holds there
    r.pilot.airbrake = true;
    r.fly(20.0, |_, _| side);
    r.pilot.airbrake = false;
    let p0 = r.world.frame.to_planet(r.a().pos);
    let (c0, _) = u.planet(u.arrival_loc(&target)).pois[0].orbit.state(500.0 + r.t as f64);
    let t0 = r.t;
    r.fly(30.0, |_, _| side);
    let p1 = r.world.frame.to_planet(r.a().pos);
    let (c1, _) = u.planet(u.arrival_loc(&target)).pois[0].orbit.state(500.0 + r.t as f64);
    let drift = ((p1 - c1).length() - (p0 - c0).length()).abs();
    println!("after braking: {:.1} m/s relative, {:.0} m from the field, distance change {drift:.0} m in {:.0} s", r.a().rel_vel().length(), (p1 - c1).length(), r.t - t0);
    assert!(r.a().rel_vel().length() < 3.0);
    assert!(drift < 60.0, "drifted {drift:.0} m");
}

#[test]
fn comes_down_from_orbit_and_lands_on_another_world() {
    // after a hyperjump to a planet: point 35 degrees down and boost, coast down through the
    // air (the reference fades from the orbit to the ground, so the speed stays what it was
    // relative to the orbit), level off low, slow to a hover and land on the legs
    use skies_core::universe::{arrival, Place, Target, Universe, WorldKind};
    let u = Universe::generate(7);
    let mut checked = 0;
    for p in 0..u.galaxies[0].systems[0].planets.len() {
        let target = Target { galaxy: 0, system: 0, place: Place::Planet(p) };
        let loc = u.arrival_loc(&target);
        if u.planet(loc).relief.home || u.planet(loc).kind == WorldKind::Ocean {
            continue;
        }
        let (pos, vel, fwd) = arrival(&u, &target, 500.0);
        let mut r = Run::pad();
        r.world.relief = u.planet(loc).relief;
        r.world.traffic.clear();
        r.world.place(pos, vel, fwd);
        r.pilot = r.world.aircraft.controls;
        r.pilot.gear_down = false;
        let mut phase = 0;
        let mut max_air_speed: f32 = 0.0;
        r.fly(1500.0, |a, c| {
            let up = planet::up_at(a.pos);
            let h = level(a);
            let agl = a.tele.radar_alt;
            let alt = planet::altitude(a.pos);
            if alt < 30_000.0 {
                max_air_speed = max_air_speed.max(a.vel.length());
            }
            match phase {
                0 => {
                    // dive: boost to ~600 m/s relative to the orbit, then coast
                    c.throttle = if a.rel_vel().length() < 600.0 { 1.0 } else { 0.0 };
                    if alt < 25_000.0 {
                        phase = 1;
                    }
                    (h * 35f32.to_radians().cos() - up * 35f32.to_radians().sin()).normalize()
                }
                1 => {
                    // ease the dive out above the ground
                    c.throttle = 0.3;
                    let dive = if agl > 3000.0 { 15f32 } else { 0.0 };
                    if agl < 2500.0 {
                        phase = 2;
                    }
                    (h * dive.to_radians().cos() - up * dive.to_radians().sin()).normalize()
                }
                2 => {
                    // brake to a hover
                    c.throttle = 0.0;
                    c.airbrake = a.tele.tas > 15.0;
                    if a.tele.tas < 20.0 {
                        phase = 3;
                    }
                    h
                }
                _ => {
                    c.airbrake = false;
                    c.gear_down = true;
                    c.lift = if agl > 60.0 { -1.0 } else { -0.4 };
                    if a.tele.on_ground {
                        phase = 4;
                    }
                    h
                }
            }
        });
        let a = r.a();
        println!("{:?} {}: landed {} after phase {phase}, max speed in the air {:.0} m/s, at {:.0} m elevation", u.planet(loc).kind, u.planet(loc).name, a.tele.on_ground, max_air_speed, a.tele.altitude);
        assert!(a.tele.on_ground, "never landed (phase {phase}, agl {:.0})", a.tele.radar_alt);
        assert!(max_air_speed < 1200.0, "came into the air at {max_air_speed:.0} m/s (orbital speed is ~2200)");
        checked += 1;
    }
    assert!(checked > 0);
}

#[test]
fn other_worlds_have_a_small_scale_surface() {
    // the relief varies over hundreds of metres (not only the continents), smoothly
    use skies_core::universe::{Place, Target, Universe};
    let u = Universe::generate(7);
    let t = Terrain::generate(7);
    for p in 0..u.galaxies[0].systems[0].planets.len() {
        let loc = u.arrival_loc(&Target { galaxy: 0, system: 0, place: Place::Planet(p) });
        let rel = u.planet(loc).relief;
        if rel.home {
            continue;
        }
        let mut lo = f32::MAX;
        let mut hi = f32::MIN;
        let mut max_step: f32 = 0.0;
        let start = std::time::Instant::now();
        let base = glam::DVec3::new(0.3, 0.8, 0.5).normalize();
        let east = base.cross(glam::DVec3::Y).normalize();
        let mut prev = None;
        for i in 0..2000 {
            let u = (base * planet::RADIUS_F64 + east * (i as f64 * 5.0)).normalize();
            let e = planet::relief_at(&t, &rel, u);
            let g = e.water.map_or(e.ground, |w| w.max(e.ground));
            assert!(g.is_finite());
            lo = lo.min(g);
            hi = hi.max(g);
            if let Some(p) = prev {
                max_step = max_step.max((g - p as f32).abs());
            }
            prev = Some(g);
        }
        let us = start.elapsed().as_secs_f64() * 1e6 / 2000.0;
        println!("{:?}: {:.0} m of relief over 10 km, steepest 5 m step {max_step:.1} m, {us:.1} us per sample", u.planet(loc).kind, hi - lo);
        assert!(hi - lo > 20.0 || rel.seas, "flat: {:.1}", hi - lo);
        assert!(max_step < 8.0, "cliff: {max_step:.1} m in 5 m");
    }
}

#[test]
fn a_fast_dive_from_orbit_slows_in_the_air_and_brakes_in_time() {
    // after a hyperjump: point 40 degrees down and boost until 40 km, then coast; the entry
    // brake bleeds the speed through the air, and B (held from 3 km above the ground, nose
    // level) stops the ship well above the ground
    use skies_core::universe::{arrival, Place, Target, Universe};
    let u = Universe::generate(7);
    let target = Target { galaxy: 0, system: 0, place: Place::Planet(1) };
    let loc = u.arrival_loc(&target);
    let (pos, vel, fwd) = arrival(&u, &target, 500.0);
    let mut r = Run::pad();
    r.world.relief = u.planet(loc).relief;
    r.world.traffic.clear();
    r.world.place(pos, vel, fwd);
    r.pilot = r.world.aircraft.controls;
    r.pilot.gear_down = false;
    let mut braking = false;
    let mut at_10km = None;
    let mut entry_max: f32 = 0.0;
    r.fly(260.0, |a, c| {
        let alt = planet::altitude(a.pos);
        if alt < 10_000.0 && at_10km.is_none() {
            at_10km = Some(a.vel.length());
        }
        entry_max = entry_max.max(a.entry_brake);
        braking |= a.tele.radar_alt < 3000.0 && alt < 20_000.0;
        c.throttle = if alt > 40_000.0 && !braking { 1.0 } else { 0.0 };
        c.airbrake = braking;
        let ang = if braking { 0f32 } else { 40.0 };
        let up = planet::up_at(a.pos);
        (level(a) * ang.to_radians().cos() - up * ang.to_radians().sin()).normalize()
    });
    let a = r.a();
    let v10 = at_10km.expect("never got down to 10 km");
    println!("speed at 10 km {v10:.0} m/s, entry brake up to {entry_max:.2}, stopped at {:.0} m above the ground ({:.1} m/s)", a.tele.radar_alt, a.vel.length());
    assert!(entry_max > 0.5, "the entry brake never worked hard: {entry_max:.2}");
    assert!(v10 < 1200.0, "too fast at 10 km: {v10:.0} m/s");
    assert!(a.vel.length() < 5.0 && a.tele.radar_alt > 800.0, "not stopped in time: {:.0} m/s at {:.0} m", a.vel.length(), a.tele.radar_alt);
}
