//! Behaviour goals of the flight model, checked headless through the flight lab scenarios
//! (the same ones `cargo run --release -p skies_core --example flightlab` prints and plots).
//!
//! Runway scenarios use a flat terrain at the airfield elevation so the results don't depend
//! on the procedural landscape around the airfield.
use skies_core::lab::{self, Run};

fn check(run: &Run, key: &str, lo: f32, hi: f32) -> f32 {
    let v = run.metric(key);
    assert!(v.is_finite() && v >= lo && v <= hi, "{}: {key} = {v:.3}, expected {lo} ..= {hi}\n{}", run.name, run.summary());
    v
}

fn not_crashed(run: &Run) {
    assert!(run.metric("crashed") < 0.5, "{} crashed\n{}", run.name, run.summary());
}

/// Full power from a standstill on the threshold: lifts off at a sensible speed and clears
/// 15 m after roughly 600 m with the afterburner, later without it.
#[test]
fn takeoff_distance_afterburner_and_dry() {
    let ab = lab::takeoff_rolling(lab::runway_terrain(), true);
    not_crashed(&ab);
    check(&ab, "liftoff_kmh", 260.0, 310.0);
    let d_ab = check(&ab, "dist_to_15m_m", 500.0, 1000.0);

    let dry = lab::takeoff_rolling(lab::runway_terrain(), false);
    not_crashed(&dry);
    check(&dry, "liftoff_kmh", 250.0, 310.0);
    let d_dry = check(&dry, "dist_to_15m_m", 600.0, 1400.0);
    assert!(d_dry > d_ab + 100.0, "dry takeoff ({d_dry:.0} m) should be clearly longer than with afterburner ({d_ab:.0} m)");
}

/// Trimmed level flight at constant thrust stays put for a minute with hands off.
#[test]
fn trimmed_level_flight_holds_for_a_minute() {
    let run = lab::level_flight(600.0, 3000.0, 60.0);
    not_crashed(&run);
    check(&run, "max_rate_degs", 0.0, 0.5);
    check(&run, "max_alt_dev", 0.0, 30.0);
    check(&run, "heading_drift", -2.0, 2.0);
    check(&run, "speed_change_kmh", -15.0, 15.0);
}

/// A hard, sustained turn at high load factor bleeds speed.
#[test]
fn hard_turn_bleeds_speed() {
    let run = lab::hard_turn(750.0, 3000.0, true);
    not_crashed(&run);
    check(&run, "max_nz", 5.5, 9.4);
    check(&run, "speed_loss_pct", 10.0, 70.0);
}

/// Too slow with the stick pulled back: the wing stalls, the nose drops, and the aircraft
/// recovers once the stick is released.
#[test]
fn stall_drops_the_nose_and_recovers() {
    let run = lab::stall(3000.0);
    not_crashed(&run);
    check(&run, "stalled", 0.5, 1.5);
    check(&run, "stall_ias_kmh", 180.0, 260.0);
    check(&run, "nose_drop_deg", 4.0, 90.0);
    check(&run, "recovery_time_s", 0.0, 25.0);
    check(&run, "alt_loss_m", 0.0, 900.0);
}

/// Clean 1 g stall speed near 220 km/h; flaps and gear down lower it.
#[test]
fn stall_speed_near_220() {
    let clean = lab::stall_speed(0, false);
    let v = check(&clean, "stall_ias_kmh", 195.0, 245.0);
    let dirty = lab::stall_speed(2, true);
    let vd = check(&dirty, "stall_ias_kmh", 170.0, 240.0);
    assert!(vd < v, "landing configuration should stall slower ({vd:.0} vs {v:.0} km/h)");
}

/// Let go of the controls after pitch, roll and yaw doublets: the motions die out.
#[test]
fn hands_off_oscillations_decay() {
    let run = lab::perturbations(550.0, 3000.0);
    not_crashed(&run);
    check(&run, "pitch_decay_ratio", 0.0, 0.5);
    check(&run, "roll_decay_ratio", 0.0, 0.5);
    check(&run, "yaw_decay_ratio", 0.0, 0.5);
}

/// Standing on the brakes on the runway: no creep, no bouncing, no jitter.
#[test]
fn braked_on_runway_stands_still() {
    let idle = lab::brakes(lab::runway_terrain(), 0.0, 20.0);
    not_crashed(&idle);
    check(&idle, "drift_cm", 0.0, 2.0);
    check(&idle, "height_range_mm", 0.0, 5.0);
    check(&idle, "max_rate_degs", 0.0, 0.2);
    // the brakes also hold a run-up to 70 % throttle (more slides the tyres, as it should)
    let runup = lab::brakes(lab::runway_terrain(), 0.7, 15.0);
    not_crashed(&runup);
    check(&runup, "drift_cm", 0.0, 20.0);
    check(&runup, "height_range_mm", 0.0, 40.0);
}

/// A normal approach ends in a firm touchdown on the gear and a full stop on the runway.
#[test]
fn approach_and_landing() {
    let run = lab::landing(lab::runway_terrain());
    not_crashed(&run);
    check(&run, "touchdown_sink", 0.0, 3.0);
    check(&run, "touchdown_kmh", 220.0, 320.0);
    check(&run, "rollout_m", 300.0, 2000.0);
}

/// Gentle touchdowns are fine; a hard one or one without the gear is a crash.
#[test]
fn hard_or_gear_up_landing_crashes() {
    not_crashed(&lab::touchdown_drop(lab::runway_terrain(), 2.0, true));
    let hard = lab::touchdown_drop(lab::runway_terrain(), 6.0, true);
    assert!(hard.metric("crashed") > 0.5, "6 m/s drop should crash\n{}", hard.summary());
    let belly = lab::touchdown_drop(lab::runway_terrain(), 1.0, false);
    assert!(belly.metric("crashed") > 0.5, "gear-up landing should crash\n{}", belly.summary());
}

/// Full afterburner at low level tops out around 1300 km/h.
#[test]
fn top_speed_at_sea_level() {
    let run = lab::top_speed(300.0, 120.0);
    check(&run, "ias_kmh", 1200.0, 1400.0);
}

/// The game's control path (instructor at the physics rate through `World::update_with`):
/// an aim direction 90 degrees to the right and 10 degrees up is reached and then held, and
/// stick input takes the pitch axis over.
#[test]
fn instructor_turns_to_the_aim_and_stick_overrides() {
    use skies_core::control::FlightControl;
    use skies_core::glam::Vec3;
    use skies_core::params::AircraftParams;
    use skies_core::sim::{Spawn, World};

    let mut world = World::new(lab::flat_terrain(), AircraftParams::default(), Spawn::Air { dist: 0.0, height: 2000.0, speed: 160.0 });
    world.aircraft.controls.gear_down = false;
    let mut pilot = world.aircraft.controls;
    pilot.gear_down = false;
    pilot.throttle = 0.85;
    let mut fc = FlightControl::default();
    fc.reset(&world.aircraft);
    let fwd = world.aircraft.forward();
    let right = fwd.cross(Vec3::Y).normalize();
    let el = 10f32.to_radians();
    let aim = (right * el.cos() + Vec3::Y * el.sin()).normalize();
    let mut max_nz: f32 = 0.0;
    for _ in 0..(20 * 60) {
        world.update_with(1.0 / 60.0, |a, dt| fc.controls(a, &pilot, aim, dt));
        max_nz = max_nz.max(world.aircraft.tele.nz);
    }
    let a = &world.aircraft;
    let off = a.vel.normalize().angle_between(aim).to_degrees();
    assert!(a.crashed.is_none(), "crashed");
    assert!(off < 3.0, "flight path {off:.1} deg off the aim after 20 s");
    assert!(max_nz < 9.5, "limiter let {max_nz:.1} g through");
    assert!(a.tele.bank.abs() < 10.0, "wings not level on the aim: bank {:.1}", a.tele.bank);

    // pull with the stick: the instructor lets go of the pitch axis
    pilot.pitch = 0.6;
    let mut nz_pull: f32 = 0.0;
    for _ in 0..60 {
        world.update_with(1.0 / 60.0, |a, dt| fc.controls(a, &pilot, aim, dt));
        nz_pull = nz_pull.max(world.aircraft.tele.nz);
    }
    assert!(fc.overriding);
    assert!(nz_pull > 3.0, "stick pull ignored: {nz_pull:.1} g");
}

/// Fast and low, the limiter lets the pilot reach the G limit but not beyond; without it the
/// same pull goes well past 9 g.
#[test]
fn limiter_holds_nine_g_at_high_speed() {
    let run = lab::hard_turn(950.0, 1500.0, true);
    not_crashed(&run);
    check(&run, "max_nz", 8.0, 9.6);
    let free = lab::hard_turn(950.0, 1500.0, false);
    assert!(free.metric("max_nz") > 9.8, "without the limiter the pull should over-G\n{}", free.summary());
}

/// The target aircraft flies its loop around the valley for minutes without help.
#[test]
fn traffic_flies_its_circuit() {
    use skies_core::params::AircraftParams;
    use skies_core::sim::{Spawn, World};
    use skies_core::terrain::Terrain;
    use skies_core::traffic::Traffic;
    use std::sync::Arc;

    let terrain = Arc::new(Terrain::generate(7));
    let mut world = World::new(terrain.clone(), AircraftParams::default(), Spawn::Runway(0));
    let tr = Traffic::circuit(&world.ground(), AircraftParams::default(), 4500.0, 700.0);
    world.traffic.push(tr);
    let mut visited = 0;
    let mut last = world.traffic[0].next;
    let mut min_agl = f32::MAX;
    let mut max_nz: f32 = 0.0;
    for _ in 0..(240 * 60 * 4) {
        world.step(&world.aircraft.controls.clone());
        let t = &world.traffic[0];
        if t.next != last {
            visited += 1;
            last = t.next;
        }
        let a = &t.aircraft;
        if a.tele.tas > 0.0 {
            min_agl = min_agl.min(a.pos.y - world.ground().height(a.pos.x, a.pos.z));
            max_nz = max_nz.max(a.tele.nz);
        }
        assert!(a.crashed.is_none(), "traffic crashed");
    }
    let ias = world.traffic[0].aircraft.tele.ias * 3.6;
    assert!(visited >= 8, "only {visited} waypoints in 4 minutes");
    assert!(min_agl > 120.0, "came within {min_agl:.0} m of the ground");
    assert!((ias - 612.0).abs() < 60.0, "speed {ias:.0} km/h");
    assert!(max_nz < 6.0, "pulled {max_nz:.1} g");
}

/// Fly-by-wire roll: full stick gives about the same roll rate from medium to high speed (the
/// raw surfaces roll about 260 deg/s at 600 km/h and over 450 at 1200), all the airframe has
/// when slow, and a centred stick holds the bank.
#[test]
fn fly_by_wire_roll_is_even_and_holds_the_bank() {
    use skies_core::control::{ControlMode, FlightControl};
    use skies_core::glam::Vec3;
    use skies_core::params::AircraftParams;
    use skies_core::sim::{Spawn, World};

    for kmh in [450.0f32, 650.0, 1100.0] {
        let mut world = World::new(lab::flat_terrain(), AircraftParams::default(), Spawn::Air { dist: 0.0, height: 3000.0, speed: kmh / 3.6 });
        world.aircraft.controls.gear_down = false;
        let mut pilot = world.aircraft.controls;
        pilot.gear_down = false;
        pilot.throttle = if kmh > 800.0 { 1.0 } else { 0.7 };
        let mut fc = FlightControl::default();
        fc.reset(&world.aircraft);
        let f = world.aircraft.forward();
        let aim = Vec3::new(f.x, 0.0, f.z).normalize();
        let run = |world: &mut World, fc: &mut FlightControl, pilot: &skies_core::aircraft::ControlInputs, secs: f32| {
            for _ in 0..(secs * 60.0) as usize {
                world.update_with(1.0 / 60.0, |a, dt| fc.controls(a, pilot, aim, dt));
            }
        };
        // settle level on the instructor, then fly manual with the stick trimmed there
        run(&mut world, &mut fc, &pilot, 5.0);
        fc.mode = ControlMode::Manual;
        pilot.pitch_trim = (world.aircraft.controls.pitch + world.aircraft.controls.pitch_trim).clamp(-1.0, 1.0);
        pilot.roll = 1.0;
        let mut p_max: f32 = 0.0;
        for _ in 0..45 {
            run(&mut world, &mut fc, &pilot, 1.0 / 60.0);
            p_max = p_max.max(world.aircraft.roll_rate().to_degrees());
        }
        pilot.roll = 0.0;
        run(&mut world, &mut fc, &pilot, 0.5);
        let bank0 = world.aircraft.tele.bank;
        run(&mut world, &mut fc, &pilot, 2.0);
        let drift = world.aircraft.tele.bank - bank0;
        let p_after = world.aircraft.roll_rate().to_degrees();
        println!("{kmh} km/h: p_max {p_max:.0} deg/s, bank {bank0:.0} -> drift {drift:.1} deg, rate after {p_after:.1}");
        assert!(world.aircraft.crashed.is_none());
        let range = if kmh < 600.0 { 110.0..=235.0 } else { 170.0..=235.0 };
        assert!(range.contains(&p_max), "{kmh} km/h: full stick rolls at {p_max:.0} deg/s");
        assert!(drift.abs() < 8.0, "{kmh} km/h: bank drifted {drift:.1} deg with the stick centred");
    }
}

/// Mouse aim from level flight at 650 km/h, 4000 m: an aim `right_deg` / `up_deg` off the
/// flight path, held for `secs`. Returns (max |bank| deg, roll-rate reversals above 8 deg/s,
/// min nz, max nz, final flight-path error deg).
fn aim_step(right_deg: f32, up_deg: f32, secs: f32) -> (f32, usize, f32, f32, f32) {
    let o = aim_from_bank(0.0, right_deg, up_deg, secs);
    (o.0, o.1, o.2, o.3, o.4)
}

/// As `aim_step`, but first rolled to `bank0` deg with the stick (as with A/D) and let go.
/// Also returns the least |bank| while the flight path was still over 5 deg off the aim.
fn aim_from_bank(bank0: f32, right_deg: f32, up_deg: f32, secs: f32) -> (f32, usize, f32, f32, f32, f32) {
    use skies_core::control::FlightControl;
    use skies_core::glam::{Quat, Vec3};
    use skies_core::params::AircraftParams;
    use skies_core::sim::{Spawn, World};

    let mut world = World::new(lab::flat_terrain(), AircraftParams::default(), Spawn::Air { dist: 0.0, height: 4000.0, speed: 650.0 / 3.6 });
    world.aircraft.controls.gear_down = false;
    let mut pilot = world.aircraft.controls;
    pilot.gear_down = false;
    pilot.throttle = 0.85;
    let mut fc = FlightControl::default();
    fc.reset(&world.aircraft);
    let fwd = world.aircraft.forward();
    let level = Vec3::new(fwd.x, 0.0, fwd.z).normalize();
    for _ in 0..120 {
        world.update_with(1.0 / 60.0, |a, dt| fc.controls(a, &pilot, level, dt));
    }
    if bank0 != 0.0 {
        let mut stick = pilot;
        stick.roll = bank0.signum();
        while world.aircraft.tele.bank.abs() < bank0.abs() - 8.0 && world.time < 30.0 {
            let path = world.aircraft.vel.normalize();
            world.update_with(1.0 / 60.0, |a, dt| fc.controls(a, &stick, path, dt));
        }
    }
    let side = level.cross(Vec3::Y).normalize();
    let aim = (Quat::from_rotation_y(-right_deg.to_radians()) * (Quat::from_axis_angle(side, up_deg.to_radians()) * level)).normalize();
    let (mut max_bank, mut wobble, mut min_nz, mut max_nz, mut last) = (0f32, 0, 9f32, -9f32, 0f32);
    let mut min_bank_far: f32 = 180.0;
    for _ in 0..(secs * 60.0) as usize {
        world.update_with(1.0 / 60.0, |a, dt| fc.controls(a, &pilot, aim, dt));
        let a = &world.aircraft;
        assert!(a.crashed.is_none(), "crashed");
        max_bank = max_bank.max(a.tele.bank.abs());
        if a.vel.normalize().angle_between(aim).to_degrees() > 5.0 {
            min_bank_far = min_bank_far.min(a.tele.bank.abs());
        }
        min_nz = min_nz.min(a.tele.nz);
        max_nz = max_nz.max(a.tele.nz);
        let p = a.roll_rate().to_degrees();
        if p.abs() > 8.0 {
            if last != 0.0 && p.signum() != last {
                wobble += 1;
            }
            last = p.signum();
        }
    }
    let err = world.aircraft.vel.normalize().angle_between(aim).to_degrees();
    (max_bank, wobble, min_nz, max_nz, err, min_bank_far)
}

/// Arcade mouse aim: a target below the nose is reached by pushing over with the wings level
/// (no half roll to pull down inverted), within the push limit.
#[test]
fn instructor_dives_without_flipping() {
    for down in [10.0, 30.0, 60.0] {
        let (bank, _, min_nz, _, err) = aim_step(0.0, -down, 12.0);
        assert!(bank < 15.0, "{down} deg down: banked {bank:.0} deg");
        assert!(min_nz > -3.0, "{down} deg down: pushed {min_nz:.1} g");
        assert!(err < 2.0, "{down} deg down: flight path {err:.1} deg off after 12 s");
    }
}

/// Small corrections are quick and calm: a few degrees sideways is one smooth bank and back
/// (no rocking) and on the aim within about 2 s; pitch corrections don't porpoise.
#[test]
fn instructor_small_corrections_are_quick_and_calm() {
    let (bank, wobble, _, _, err) = aim_step(3.0, 0.0, 3.0);
    assert!(bank < 40.0 && wobble <= 1, "3 deg right: bank {bank:.0}, {wobble} reversals");
    assert!(err < 0.6, "3 deg right: {err:.2} deg off after 3 s");
    let (_, _, _, _, err) = aim_step(-1.0, 0.0, 1.5);
    assert!(err < 0.6, "1 deg left: {err:.2} deg off after 1.5 s");
    let (bank, wobble, min_nz, max_nz, err) = aim_step(0.0, 3.0, 3.0);
    assert!(bank < 5.0 && wobble <= 1, "3 deg up: bank {bank:.0}, {wobble} reversals");
    assert!(min_nz > 0.5 && max_nz < 2.5, "3 deg up: G {min_nz:.1}..{max_nz:.1}");
    assert!(err < 0.6, "3 deg up: {err:.2} deg off after 3 s");
}

/// Already rolled (or upside down) when the aim goes below the nose: the turn goes through
/// the current roll and pulls, instead of rolling back upright to push over.
#[test]
fn instructor_turns_through_the_current_roll() {
    for bank0 in [90.0, 175.0] {
        let (_, _, _, max_nz, err, min_bank) = aim_from_bank(bank0, 0.0, -45.0, 12.0);
        assert!(min_bank > 60.0, "banked {bank0}: rolled back to {min_bank:.0} deg before reaching the aim");
        assert!(max_nz > 4.0, "banked {bank0}: didn't pull ({max_nz:.1} g)");
        assert!(err < 2.0, "banked {bank0}: {err:.1} deg off after 12 s");
    }
}

/// A steadily moving aim (the mouse dragged at 5 deg/s) is followed closely: the aim's motion
/// is fed forward, so the flight path leads it instead of trailing far behind.
#[test]
fn instructor_follows_a_moving_aim() {
    use skies_core::control::FlightControl;
    use skies_core::glam::{Quat, Vec3};
    use skies_core::params::AircraftParams;
    use skies_core::sim::{Spawn, World};

    for (right, up, max_lag) in [(5.0f32, 0.0f32, 4.0f32), (0.0, 5.0, 1.5)] {
        let mut world = World::new(lab::flat_terrain(), AircraftParams::default(), Spawn::Air { dist: 0.0, height: 4000.0, speed: 650.0 / 3.6 });
        world.aircraft.controls.gear_down = false;
        let mut pilot = world.aircraft.controls;
        pilot.gear_down = false;
        pilot.throttle = 0.85;
        let mut fc = FlightControl::default();
        fc.reset(&world.aircraft);
        let fwd = world.aircraft.forward();
        let level = Vec3::new(fwd.x, 0.0, fwd.z).normalize();
        for _ in 0..120 {
            world.update_with(1.0 / 60.0, |a, dt| fc.controls(a, &pilot, level, dt));
        }
        let side = level.cross(Vec3::Y).normalize();
        let mut worst: f32 = 0.0;
        for i in 0..(5 * 60) {
            let t = i as f32 / 60.0;
            let aim = (Quat::from_rotation_y(-(right * t).to_radians()) * (Quat::from_axis_angle(side, (up * t).to_radians()) * level)).normalize();
            world.update_with(1.0 / 60.0, |a, dt| fc.controls(a, &pilot, aim, dt));
            if t > 2.0 {
                worst = worst.max(world.aircraft.vel.normalize().angle_between(aim).to_degrees());
            }
        }
        assert!(worst < max_lag, "aim moving {right} right / {up} up deg/s: path up to {worst:.1} deg behind");
    }
}

/// Turns chain together: flicked hard right, then hard left while the first turn is still
/// pulling, the jet unloads, rolls and starts the new turn within about a second, without
/// pushing negative G (a reversal rolls and pulls; it doesn't push on the old bank).
#[test]
fn instructor_reverses_a_turn_quickly() {
    use skies_core::control::FlightControl;
    use skies_core::glam::{Quat, Vec3};
    use skies_core::params::AircraftParams;
    use skies_core::sim::{Spawn, World};

    let mut world = World::new(lab::flat_terrain(), AircraftParams::default(), Spawn::Air { dist: 0.0, height: 4000.0, speed: 650.0 / 3.6 });
    world.aircraft.controls.gear_down = false;
    let mut pilot = world.aircraft.controls;
    pilot.gear_down = false;
    pilot.throttle = 0.85;
    let mut fc = FlightControl::default();
    fc.reset(&world.aircraft);
    let fwd = world.aircraft.forward();
    let level = Vec3::new(fwd.x, 0.0, fwd.z).normalize();
    for _ in 0..120 {
        world.update_with(1.0 / 60.0, |a, dt| fc.controls(a, &pilot, level, dt));
    }
    let heading = |deg: f32| Quat::from_rotation_y(-deg.to_radians()) * level;
    let mut min_nz: f32 = 9.0;
    let mut prev = world.aircraft.vel.normalize();
    let mut bite = f32::NAN;
    for i in 0..(5 * 60) {
        let t = i as f32 / 60.0;
        let aim = if t < 1.5 { heading(60.0) } else { heading(-60.0) };
        world.update_with(1.0 / 60.0, |a, dt| fc.controls(a, &pilot, aim, dt));
        let a = &world.aircraft;
        let u = a.vel.normalize();
        // turning left (towards the new aim) at 3 deg/s or more
        let left_rate = (u - prev).dot(Vec3::Y.cross(u).normalize()) * 60.0;
        prev = u;
        if t >= 1.5 {
            min_nz = min_nz.min(a.tele.nz);
            if bite.is_nan() && left_rate > 3f32.to_radians() {
                bite = t - 1.5;
            }
        }
    }
    assert!(bite < 1.3, "the new turn took {bite:.2} s to bite");
    assert!(min_nz > -2.0, "pushed {min_nz:.1} g in the reversal");
}

/// Above the atmosphere, coasting at circular orbit speed stays in orbit for a whole period,
/// through dozens of floating-origin re-bases, and comes back over the same spot.
#[test]
fn coasting_orbit_stays_circular() {
    use skies_core::aircraft::Aircraft;
    use skies_core::lab::flat_terrain;
    use skies_core::params::AircraftParams;
    use skies_core::planet;
    use skies_core::sim::{Spawn, World};

    let alt = 120_000.0;
    let mut world = World::new(flat_terrain(), AircraftParams::default(), Spawn::Air { dist: 0.0, height: 500.0, speed: 100.0 });
    world.frame = planet::Frame::default();
    let v = planet::orbit_speed(alt);
    world.aircraft = Aircraft::new(AircraftParams::default(), glam::Vec3::new(0.0, alt, 0.0), 90.0, v);
    world.aircraft.controls.throttle = 0.0;
    let start = world.frame.to_planet(world.aircraft.pos);
    let o = planet::orbit(world.aircraft.pos, world.aircraft.vel);
    let period = o.period;
    assert!((period - 2020.0).abs() < 60.0, "period {period}");
    let steps = (period * 240.0) as usize;
    let (mut lo, mut hi) = (f32::MAX, f32::MIN);
    let mut c = world.aircraft.controls;
    c.throttle = 0.0;
    for i in 0..steps {
        world.update(1.0 / 240.0, &c);
        if i % 240 == 0 {
            let a = planet::altitude(world.aircraft.pos);
            lo = lo.min(a);
            hi = hi.max(a);
        }
    }
    assert!(world.aircraft.crashed.is_none());
    assert!(lo > alt - 300.0 && hi < alt + 300.0, "altitude {lo} .. {hi}");
    let end = world.frame.to_planet(world.aircraft.pos);
    let miss = (end - start).length();
    assert!(miss < 2_000.0, "after one period {miss:.0} m from the start");
}
