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
    world.traffic.push(Traffic::circuit(&terrain, AircraftParams::default(), 4500.0, 700.0));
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
            min_agl = min_agl.min(a.pos.y - terrain.height(a.pos.x, a.pos.z));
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
