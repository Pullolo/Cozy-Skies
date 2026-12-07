//! Mouse-aim feel, headless: the game's control path (instructor at the physics rate through
//! `World::update_with`) against aim steps and sweeps like a player's mouse. Prints how far
//! the wings bank, whether they wobble, how fast the flight path gets there and how much it
//! overshoots.
//!
//! `cargo run --release -p skies_core --example aimlab [-- speed_kmh]`
use skies_core::control::FlightControl;
use skies_core::glam::{Quat, Vec3};
use skies_core::lab;
use skies_core::params::AircraftParams;
use skies_core::sim::{Spawn, World};

/// Aim in the frame of the starting flight path: right / up angles (deg)
fn dir(fwd: Vec3, right_deg: f32, up_deg: f32) -> Vec3 {
    let yaw = Quat::from_rotation_y(-right_deg.to_radians());
    let flat = Vec3::new(fwd.x, 0.0, fwd.z).normalize();
    let r = flat.cross(Vec3::Y).normalize();
    (yaw * (Quat::from_axis_angle(r, up_deg.to_radians()) * flat)).normalize()
}

struct Out {
    max_bank: f32,
    /// least |bank| once the aim moved (did it roll back upright?)
    min_bank: f32,
    wobble: usize,
    t_within2: f32,
    /// from `still`: first time the path turns towards the aim at 3 deg/s or more, and the
    /// first time it is within 10 deg
    t_bite: f32,
    t10: f32,
    /// first time within 0.5 deg (from `still`), and the worst error after that
    t_fine: f32,
    fine_drift: f32,
    /// RMS / worst path error from 1 s on (tracking a moving aim)
    rms: f32,
    max_track: f32,
    t_nose2: f32,
    overshoot: f32,
    final_err: f32,
    min_nz: f32,
    max_nz: f32,
    speed_end: f32,
    crashed: bool,
}

/// `still`: when the aim stops moving (reach time and overshoot are measured from then).
/// `bank0`: first roll to this bank with the stick (as with A/D), then let go
fn run(kmh: f32, secs: f32, still: f32, bank0: f32, aim_at: impl Fn(f32, Vec3) -> Vec3) -> Out {
    let mut world = World::new(lab::flat_terrain(), AircraftParams::default(), Spawn::Air { dist: 0.0, height: 4000.0, speed: kmh / 3.6 });
    world.aircraft.controls.gear_down = false;
    let mut pilot = world.aircraft.controls;
    pilot.gear_down = false;
    pilot.throttle = 0.85;
    let mut fc = FlightControl::default();
    fc.reset(&world.aircraft);
    let fwd0 = world.aircraft.forward();
    let level = Vec3::new(fwd0.x, 0.0, fwd0.z).normalize();
    // settle level first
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
    let mut o = Out { max_bank: 0.0, min_bank: 180.0, wobble: 0, t_within2: f32::NAN, t_bite: f32::NAN, t10: f32::NAN, t_fine: f32::NAN, fine_drift: 0.0, rms: 0.0, max_track: 0.0, t_nose2: f32::NAN, overshoot: 0.0, final_err: 0.0, min_nz: 9.0, max_nz: -9.0, speed_end: 0.0, crashed: false };
    let mut last_sign = 0.0f32;
    let mut reached = false;
    let mut prev_u = world.aircraft.vel.normalize();
    let mut fine = false;
    let (mut sq, mut cnt) = (0.0f32, 0usize);
    let mut nose_reached = false;
    let n = (secs * 60.0) as usize;
    for i in 0..n {
        let t = i as f32 / 60.0;
        let aim = aim_at(t, level);
        world.update_with(1.0 / 60.0, |a, dt| fc.controls(a, &pilot, aim, dt));
        let a = &world.aircraft;
        if a.crashed.is_some() {
            o.crashed = true;
            break;
        }
        o.max_bank = o.max_bank.max(a.tele.bank.abs());
        o.min_bank = o.min_bank.min(a.tele.bank.abs());
        if std::env::var("AIMLAB_TRACE").is_ok() && i % 3 == 0 {
            println!("  t {t:.1} bank {:+.0} p {:+.0} ail {:+.2} pitch {:+.0} nz {:+.1} ncmd {:+.1} err {:.1}", a.tele.bank, a.roll_rate().to_degrees(), a.controls.roll, a.tele.pitch, a.tele.nz, fc.inst.n_cmd, a.vel.normalize().angle_between(aim).to_degrees());
        }
        o.min_nz = o.min_nz.min(a.tele.nz);
        o.max_nz = o.max_nz.max(a.tele.nz);
        // roll-rate reversals above 8 deg/s: wobble
        let p = a.roll_rate().to_degrees();
        if p.abs() > 8.0 {
            let s = p.signum();
            if last_sign != 0.0 && s != last_sign {
                o.wobble += 1;
            }
            last_sign = s;
        }
        let err = a.vel.normalize().angle_between(aim).to_degrees();
        let u = a.vel.normalize();
        let e_dir = (aim - u * u.dot(aim)).normalize_or_zero();
        let toward = (u - prev_u).dot(e_dir) * 60.0;
        prev_u = u;
        if o.t_bite.is_nan() && t >= still && toward > 3f32.to_radians() {
            o.t_bite = t - still;
        }
        if o.t10.is_nan() && t >= still && err < 10.0 {
            o.t10 = t - still;
        }
        // the nose, less its 1 g angle of attack (where the gun points in steady flight)
        let nose = a.forward().angle_between(aim).to_degrees();
        if !nose_reached && t >= still && (nose - a.tele.alpha.to_degrees()).abs() < 2.0 {
            nose_reached = true;
            o.t_nose2 = t - still;
        }
        if !reached && t >= still && err < 2.0 {
            reached = true;
            o.t_within2 = t - still;
        }
        if !fine && t >= still && err < 0.5 {
            fine = true;
            o.t_fine = t - still;
        }
        if fine {
            o.fine_drift = o.fine_drift.max(err);
        }
        if t >= 1.0 {
            sq += err * err;
            cnt += 1;
            o.max_track = o.max_track.max(err);
        }
        if reached {
            o.overshoot = o.overshoot.max(err);
        }
        o.final_err = err;
    }
    o.speed_end = world.aircraft.tele.ias * 3.6;
    o.rms = (sq / cnt.max(1) as f32).sqrt();
    o
}

fn main() {
    let kmh: f32 = std::env::args().nth(1).and_then(|s| s.parse().ok()).unwrap_or(650.0);
    println!("start {kmh} km/h at 4000 m, throttle 85 %");
    println!("{:<26} {:>8} {:>7} {:>6} {:>7} {:>8} {:>9} {:>8} {:>6} {:>6} {:>6}", "scenario", "maxbank", "minbank", "wobble", "nose<2", "path<2", "overshoot", "final", "minG", "maxG", "km/h");
    let steps: &[(&str, f32, f32, f32)] = &[
        ("3 deg right", 3.0, 0.0, 8.0),
        ("3 deg up", 0.0, 3.0, 8.0),
        ("10 deg right", 10.0, 0.0, 10.0),
        ("10 deg down", 0.0, -10.0, 10.0),
        ("30 deg down", 0.0, -30.0, 12.0),
        ("60 deg down", 0.0, -60.0, 15.0),
        ("30 down 30 right", 30.0, -30.0, 15.0),
        ("90 right", 90.0, 0.0, 20.0),
        ("170 right", 170.0, 0.0, 25.0),
        ("45 up 120 left", -120.0, 45.0, 25.0),
        ("80 up", 0.0, 80.0, 15.0),
    ];
    let pr = |name: &str, o: &Out| {
        println!(
            "{:<26} {:>8.0} {:>7.0} {:>6} {:>7.1} {:>8.1} {:>9.1} {:>8.1} {:>6.1} {:>6.1} {:>6.0}{}",
            name, o.max_bank, o.min_bank, o.wobble, o.t_nose2, o.t_within2, o.overshoot, o.final_err, o.min_nz, o.max_nz, o.speed_end,
            if o.crashed { "  CRASHED" } else { "" }
        )
    };
    for &(name, r, u, secs) in steps {
        let o = run(kmh, secs, 0.0, 0.0, |_, f| dir(f, r, u));
        pr(name, &o);
    }
    // mouse sweeps: the aim moves at a steady rate for a while, then stops
    for (name, rate_r, rate_u, dur) in [("sweep right 20/s 2s", 20.0, 0.0, 2.0), ("sweep down 15/s 2s", 0.0, -15.0, 2.0), ("sweep right 60/s 1.5s", 60.0, 0.0, 1.5), ("sweep up+right", 25.0, 15.0, 2.0)] {
        let o = run(kmh, dur + 8.0, dur, 0.0, move |t, f| {
            let k = t.min(dur);
            dir(f, rate_r * k, rate_u * k)
        });
        pr(name, &o);
    }
    // rolled first (stick), then the aim goes below: the turn should go through the roll
    for (name, bank0, r, u) in [("bank 60R, 45 down", 60.0, 0.0, -45.0), ("bank 90R, 45 down", 90.0, 0.0, -45.0), ("bank 90R, 30dn 30L", 90.0, -30.0, -30.0), ("inverted, 45 down", 175.0, 0.0, -45.0), ("inverted, 10 down", 175.0, 0.0, -10.0), ("inverted, level", 175.0, 0.0, 0.0), ("bank 20R, 45 down", 20.0, 0.0, -45.0)] {
        let o = run(kmh, 15.0, 0.0, bank0, move |_, f| dir(f, r, u));
        pr(name, &o);
    }
    // precision: small steps (time to within 0.5 deg, worst drift after) and tracking a
    // moving aim (RMS and worst path error from 1 s on)
    println!();
    println!("{:<26} {:>8} {:>7} {:>7} {:>7} {:>8} {:>6} {:>6} {:>6}", "precision", "t<0.5", "drift", "rms", "maxerr", "maxbank", "wobble", "minG", "maxG");
    let pp = |name: &str, o: &Out| {
        println!(
            "{:<26} {:>8.2} {:>7.2} {:>7.2} {:>7.2} {:>8.0} {:>6} {:>6.1} {:>6.1}",
            name, o.t_fine, o.fine_drift, o.rms, o.max_track, o.max_bank, o.wobble, o.min_nz, o.max_nz
        )
    };
    for (name, r, u) in [("1 right", 1.0, 0.0), ("2 right", 2.0, 0.0), ("5 right", 5.0, 0.0), ("1 up", 0.0, 1.0), ("2 down", 0.0, -2.0), ("2 right 2 up", 2.0, 2.0), ("5 left 3 down", -5.0, -3.0)] {
        let o = run(kmh, 6.0, 0.0, 0.0, move |_, f| dir(f, r, u));
        pp(name, &o);
    }
    for (name, ar, au, hz) in [("weave L/R 4deg 0.25Hz", 4.0, 0.0, 0.25), ("weave U/D 3deg 0.25Hz", 0.0, 3.0, 0.25), ("circle 3deg 0.2Hz", 3.0, 3.0, 0.2), ("weave L/R 10deg 0.15Hz", 10.0, 0.0, 0.15)] {
        let o = run(kmh, 12.0, 0.0, 0.0, move |t, f| {
            let w = std::f32::consts::TAU * hz * t;
            dir(f, ar * w.sin(), au * (if ar != 0.0 && au != 0.0 { w.cos() - 1.0 } else { w.sin() }))
        });
        pp(name, &o);
    }
    for (name, rr, ru) in [("ramp right 5/s", 5.0, 0.0), ("ramp right 15/s", 15.0, 0.0), ("ramp up 5/s", 0.0, 5.0)] {
        let o = run(kmh, 6.0, 0.0, 0.0, move |t, f| dir(f, rr * t, ru * t));
        pp(name, &o);
    }
    // chained turns: the aim flicked (over 0.15 s, like a fast mouse) one way, then the
    // other way while the first turn is still going. Times from the second flick.
    println!();
    println!("{:<30} {:>6} {:>6} {:>7} {:>8} {:>6} {:>6} {:>6} {:>6}", "chain (from 2nd flick)", "bite", "t<10", "path<2", "maxbank", "wobble", "minG", "maxG", "km/h");
    let pc = |name: &str, o: &Out| {
        println!(
            "{:<30} {:>6.2} {:>6.2} {:>7.2} {:>8.0} {:>6} {:>6.1} {:>6.1} {:>6.0}{}",
            name, o.t_bite, o.t10, o.t_within2, o.max_bank, o.wobble, o.min_nz, o.max_nz, o.speed_end,
            if o.crashed { "  CRASHED" } else { "" }
        )
    };
    // heading / elevation (deg, from the start) through a list of (time, right, up) flicks
    fn path_of(t: f32, steps: &[(f32, f32, f32)]) -> (f32, f32) {
        let (mut r, mut u) = (0.0, 0.0);
        for &(t0, r1, u1) in steps {
            let k = ((t - t0) / 0.15).clamp(0.0, 1.0);
            r += (r1 - r) * k;
            u += (u1 - u) * k;
        }
        (r, u)
    }
    type Chain<'a> = (&'a str, &'a [(f32, f32, f32)], f32);
    let chains: &[Chain] = &[
        ("R60, then L60 at 1.5 s", &[(0.0, 60.0, 0.0), (1.5, -60.0, 0.0)], 1.5),
        ("R60, then L60 at 3 s", &[(0.0, 60.0, 0.0), (3.0, -60.0, 0.0)], 3.0),
        ("R30, then L30 at 1 s", &[(0.0, 30.0, 0.0), (1.0, -30.0, 0.0)], 1.0),
        ("R90, then up 45 at 2 s", &[(0.0, 90.0, 0.0), (2.0, 40.0, 45.0)], 2.0),
        ("R45, then down 30 at 2 s", &[(0.0, 45.0, 0.0), (2.0, 30.0, -30.0)], 2.0),
        ("L45 then R45 then L45 (2 s)", &[(0.0, -45.0, 0.0), (2.0, 45.0, 0.0), (4.0, -45.0, 0.0)], 4.0),
    ];
    for &(name, steps, still) in chains {
        let steps = steps.to_vec();
        let o = run(kmh, still + 10.0, still + 0.15, 0.0, move |t, f| {
            let (r, u) = path_of(t, &steps);
            dir(f, r, u)
        });
        pc(name, &o);
    }
}
