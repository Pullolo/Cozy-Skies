//! Audio tests: nobody can listen on a build machine, so the sound is checked by analysis
//! (levels, spectra, transients, clicks). `render_timeline` (ignored, run on demand) writes
//! WAVs of a scripted flight for spectrograms:
//! `SKIES_AUDIO_OUT=<dir> cargo test --release -p skies_game render_timeline -- --ignored`
use super::bridge::Bridge;
use super::synth::*;
use super::AudioInput;
use skies_core::aircraft::{Aircraft, AircraftEvent, CrashInfo, CrashKind};
use skies_core::airfield::Surface;
use skies_core::glam::Vec3;
use skies_core::params::AircraftParams;

const SR: f32 = 48_000.0;

// -------------------------------------------------------------------- analysis helpers

/// Render `secs` of audio, re-sending `p` every 1/60 s like the game does
fn run(s: &mut Synth, p: &JetParams, secs: f32) -> (Vec<f32>, Vec<f32>) {
    let total = (secs * SR) as usize;
    let per_frame = (SR / 60.0) as usize;
    let (mut l, mut r) = (Vec::with_capacity(total), Vec::with_capacity(total));
    let mut since = per_frame;
    while l.len() < total {
        if since >= per_frame {
            s.handle(Cmd::Frame(*p));
            since = 0;
        }
        let n = (total - l.len()).min(BLOCK).min(per_frame - since);
        s.render_block(n);
        l.extend_from_slice(&s.out_l[..n]);
        r.extend_from_slice(&s.out_r[..n]);
        since += n;
    }
    (l, r)
}

fn synth(layers: u32) -> Synth {
    let mut s = Synth::new(SR);
    s.layers = layers;
    s
}

fn mono(l: &[f32], r: &[f32]) -> Vec<f32> {
    l.iter().zip(r).map(|(a, b)| 0.5 * (a + b)).collect()
}

fn rms(x: &[f32]) -> f32 {
    (x.iter().map(|v| v * v).sum::<f32>() / x.len().max(1) as f32).sqrt()
}

fn peak(x: &[f32]) -> f32 {
    x.iter().fold(0.0f32, |m, v| m.max(v.abs()))
}

/// In-place iterative radix-2 FFT (re, im)
fn fft(re: &mut [f32], im: &mut [f32]) {
    let n = re.len();
    let mut j = 0;
    for i in 1..n {
        let mut bit = n >> 1;
        while j & bit != 0 {
            j ^= bit;
            bit >>= 1;
        }
        j |= bit;
        if i < j {
            re.swap(i, j);
            im.swap(i, j);
        }
    }
    let mut len = 2;
    while len <= n {
        let ang = -2.0 * std::f64::consts::PI / len as f64;
        for start in (0..n).step_by(len) {
            for k in 0..len / 2 {
                let (s, c) = (ang * k as f64).sin_cos();
                let (c, s) = (c as f32, s as f32);
                let (a, b) = (start + k, start + k + len / 2);
                let tr = re[b] * c - im[b] * s;
                let ti = re[b] * s + im[b] * c;
                re[b] = re[a] - tr;
                im[b] = im[a] - ti;
                re[a] += tr;
                im[a] += ti;
            }
        }
        len <<= 1;
    }
}

/// Averaged power spectrum (Hann windows of `n`, half overlap); bin k = k * SR / n Hz
fn spectrum(x: &[f32], n: usize) -> Vec<f32> {
    let mut acc = vec![0.0f32; n / 2];
    let mut count = 0;
    let win: Vec<f32> = (0..n).map(|i| 0.5 - 0.5 * (std::f32::consts::TAU * i as f32 / n as f32).cos()).collect();
    let mut start = 0;
    while start + n <= x.len() {
        let mut re: Vec<f32> = x[start..start + n].iter().zip(&win).map(|(a, w)| a * w).collect();
        let mut im = vec![0.0f32; n];
        fft(&mut re, &mut im);
        for k in 0..n / 2 {
            acc[k] += re[k] * re[k] + im[k] * im[k];
        }
        count += 1;
        start += n / 2;
    }
    for v in acc.iter_mut() {
        *v /= count.max(1) as f32;
    }
    acc
}

fn band(spec: &[f32], n: usize, lo: f32, hi: f32) -> f32 {
    let bin = SR / n as f32;
    spec.iter().enumerate().filter(|(k, _)| (*k as f32 * bin) >= lo && (*k as f32 * bin) < hi).map(|(_, v)| *v).sum()
}

fn dominant(spec: &[f32], n: usize, lo: f32, hi: f32) -> f32 {
    let bin = SR / n as f32;
    let mut best = (0.0, 0.0);
    for (k, v) in spec.iter().enumerate() {
        let f = k as f32 * bin;
        if f >= lo && f < hi && *v > best.1 {
            best = (f, *v);
        }
    }
    best.0
}

/// Worst ratio of high-frequency energy in 2 ms windows to its median: a click or zipper
/// step shows up as a short broadband burst
fn click_score(x: &[f32]) -> f32 {
    // 3rd difference: strongly weights the top octaves where clicks live
    let d: Vec<f32> = x.windows(4).map(|w| w[3] - 3.0 * w[2] + 3.0 * w[1] - w[0]).collect();
    let win = (SR * 0.002) as usize;
    let mut e: Vec<f32> = d.chunks(win).map(|c| c.iter().map(|v| v * v).sum::<f32>()).collect();
    let max = e.iter().cloned().fold(0.0, f32::max);
    e.sort_by(|a, b| a.total_cmp(b));
    let med = e[e.len() / 2].max(1e-12);
    max / med
}

fn ground_idle() -> JetParams {
    JetParams { power: 0.0, n1: 0.22, n2: 0.62, thrust: 0.05, ..JetParams::default() }
}

fn mil_power() -> JetParams {
    JetParams { power: 1.0, n1: 1.0, n2: 1.0, thrust: 1.0, ..JetParams::default() }
}

// -------------------------------------------------------------------- tests

#[test]
fn everything_at_once_stays_finite_and_limited() {
    let mut s = synth(L_ALL);
    let p = JetParams {
        ab: 1.0,
        wind: 2.5,
        tas: 420.0,
        buffet: 1.0,
        airbrake: 1.0,
        gear: 1.0,
        airborne: 1.0,
        stall_warning: 1.0,
        over_g: 1.0,
        grey: 0.3,
        roll_speed: 90.0,
        load: 1.0,
        rough: 0.5,
        skid: 1.0,
        gear_motor: 1.0,
        scrape: 1.0,
        distance: 5.0,
        ..mil_power()
    };
    let mut all: Vec<f32> = Vec::new();
    for k in 0..6 {
        let (l, r) = run(&mut s, &p, 0.3);
        all.extend(l.iter().chain(&r));
        s.handle(Cmd::Shot(ShotKind::Crash { speed: 150.0 }));
        s.handle(Cmd::Shot(ShotKind::AbLight));
        s.handle(Cmd::Shot(ShotKind::Touchdown { sink: 6.0, speed: 120.0, nose: k % 2 == 0 }));
        s.handle(Cmd::Shot(ShotKind::GearLock { down: true }));
    }
    // garbage in (a simulation that blew up) must not poison the output
    let bad = JetParams { power: f32::NAN, wind: f32::INFINITY, distance: f32::NAN, doppler: f32::NEG_INFINITY, ..p };
    let (l, r) = run(&mut s, &bad, 0.5);
    all.extend(l.iter().chain(&r));
    s.handle(Cmd::Shot(ShotKind::Crash { speed: f32::NAN }));
    let (l, r) = run(&mut s, &p, 1.0);
    all.extend(l.iter().chain(&r));
    assert!(all.iter().all(|v| v.is_finite()), "non-finite sample");
    let pk = peak(&all);
    assert!(pk < 1.0, "peak {pk}");
    assert!(s.pre_peak > 0.8, "the stress test should drive the limiter (pre-limiter peak {})", s.pre_peak);
    // and it still makes sound afterwards
    assert!(rms(&l) > 0.01);
}

#[test]
fn whine_pitch_rises_with_spool() {
    let n = 16384;
    let mut last = 0.0;
    for power in [0.0f32, 0.35, 0.7, 1.0] {
        let mut s = synth(L_JET);
        let n1 = 0.22 + 0.78 * power.powf(0.85);
        // roar quiet so the tones dominate the spectrum
        let p = JetParams { power, n1, n2: 0.62 + 0.38 * power, thrust: 0.05, ..JetParams::default() };
        let (l, r) = run(&mut s, &p, 1.6);
        let x = mono(&l[SR as usize / 2..], &r[SR as usize / 2..]);
        let spec = spectrum(&x, n);
        let f = dominant(&spec, n, 300.0, 4000.0);
        let expect = n1 * 118.0 * 24.0;
        assert!((f - expect).abs() < expect * 0.03, "power {power}: dominant {f} Hz, fan blade-pass {expect} Hz");
        assert!(f > last * 1.2, "whine must rise with spool: {f} after {last}");
        last = f;
    }
}

#[test]
fn whine_is_not_a_pure_sine() {
    // shaft-order sidebands around the blade-pass tone
    let n = 32768;
    let mut s = synth(L_JET);
    let p = JetParams { thrust: 0.05, ..mil_power() };
    let (l, r) = run(&mut s, &p, 2.0);
    let x = mono(&l[SR as usize / 2..], &r[SR as usize / 2..]);
    let spec = spectrum(&x, n);
    let bin = SR / n as f32;
    let shaft = 118.0;
    let bpf = shaft * 24.0;
    let at = |f: f32| {
        let k = (f / bin).round() as usize;
        spec[k - 2..=k + 2].iter().cloned().fold(0.0, f32::max)
    };
    let floor = |f: f32| band(&spec, n, f + 25.0, f + 45.0) / (20.0 / bin);
    let main = at(bpf);
    for k in [1.0, 2.0, 3.0] {
        let sb = at(bpf + k * shaft).max(at(bpf - k * shaft));
        assert!(sb > main * 1e-4, "sideband {k}: {sb} vs main {main}");
        assert!(sb > 4.0 * floor(bpf + k * shaft), "sideband {k} should stand out of the noise");
    }
}

#[test]
fn afterburner_raises_low_frequency_energy() {
    let n = 8192;
    let mut lo = [0.0; 2];
    for (i, ab) in [0.0, 1.0].into_iter().enumerate() {
        let mut s = synth(L_JET);
        let (l, r) = run(&mut s, &JetParams { ab, ..mil_power() }, 2.0);
        let spec = spectrum(&mono(&l[SR as usize / 2..], &r[SR as usize / 2..]), n);
        lo[i] = band(&spec, n, 20.0, 200.0);
    }
    assert!(lo[1] > lo[0] * 2.5, "AB low-end energy {:.3e} vs dry {:.3e}", lo[1], lo[0]);
}

#[test]
fn roar_grows_with_thrust_and_brightens_with_spool() {
    let n = 8192;
    let measure = |p: JetParams| {
        let mut s = synth(L_JET);
        let (l, r) = run(&mut s, &p, 1.5);
        let spec = spectrum(&mono(&l[SR as usize / 2..], &r[SR as usize / 2..]), n);
        (band(&spec, n, 20.0, 400.0), band(&spec, n, 3000.0, 8000.0), band(&spec, n, 20.0, 20000.0))
    };
    let idle = measure(ground_idle());
    let mil = measure(mil_power());
    assert!(mil.0 > idle.0 * 20.0, "low roar should grow a lot with thrust: {:.3e} vs {:.3e}", mil.0, idle.0);
    assert!(mil.2 > idle.2 * 4.0);
}

#[test]
fn wind_rises_with_speed() {
    let mut level = Vec::new();
    for tas in [60.0f32, 150.0, 300.0] {
        let mut s = synth(L_AIR);
        let qbar = 0.5 * 1.225 * tas * tas;
        let p = JetParams { tas, wind: (qbar / 40_000.0).powf(0.6), airborne: 1.0, gear: 0.0, cockpit: true, ..JetParams::default() };
        let (l, r) = run(&mut s, &p, 1.0);
        level.push(rms(&mono(&l[SR as usize / 2..], &r[SR as usize / 2..])));
    }
    assert!(level[1] > level[0] * 2.0 && level[2] > level[1] * 2.0, "wind levels {level:?}");
}

#[test]
fn events_produce_transients() {
    let kinds = [
        ShotKind::Touchdown { sink: 1.5, speed: 70.0, nose: false },
        ShotKind::Touchdown { sink: 0.4, speed: 70.0, nose: true },
        ShotKind::GearLock { down: true },
        ShotKind::GearLock { down: false },
        ShotKind::GearUnlock { down: true },
        ShotKind::AbLight,
        ShotKind::Crash { speed: 60.0 },
        ShotKind::SonicBoom,
    ];
    for k in kinds {
        for cockpit in [false, true] {
            if matches!(k, ShotKind::GearUnlock { .. }) && !cockpit {
                // a small latch click inside the wheel well: by design lost under the
                // engine outside
                continue;
            }
            let mut s = synth(L_ALL);
            let p = JetParams { cockpit, ..ground_idle() };
            let (l, _) = run(&mut s, &p, 1.0);
            s.handle(Cmd::Shot(k));
            let (l2, _) = run(&mut s, &p, 0.3);
            // loudest 20 ms before vs after the event
            let w20 = |x: &[f32]| x.chunks((SR * 0.02) as usize).map(rms).fold(0.0, f32::max);
            let (before, after) = (w20(&l[l.len() / 2..]), w20(&l2));
            assert!(after > before * 1.5, "{k:?} cockpit {cockpit}: loudest 20 ms {after:.4} vs {before:.4}");
        }
    }
}

#[test]
fn crash_silences_the_engine() {
    let mut s = synth(L_ALL);
    let p = mil_power();
    run(&mut s, &p, 1.0);
    s.handle(Cmd::Shot(ShotKind::Crash { speed: 80.0 }));
    let dead = JetParams { running: 0.0, ..p };
    let (l, r) = run(&mut s, &dead, 9.0);
    let tail = mono(&l[(SR * 8.0) as usize..], &r[(SR * 8.0) as usize..]);
    assert!(rms(&tail) < 0.003, "engine should be silent after the crash: {}", rms(&tail));
}

#[test]
fn cockpit_and_gloc_muffle_high_frequencies() {
    let n = 8192;
    let measure = |p: JetParams| {
        let mut s = synth(L_JET);
        let (l, r) = run(&mut s, &p, 1.5);
        let spec = spectrum(&mono(&l[SR as usize / 2..], &r[SR as usize / 2..]), n);
        (band(&spec, n, 2000.0, 16000.0), band(&spec, n, 20.0, 300.0))
    };
    let out = measure(mil_power());
    let ck = measure(JetParams { cockpit: true, ..mil_power() });
    let grey = measure(JetParams { grey: 1.0, ..mil_power() });
    assert!(ck.0 < out.0 * 0.05, "cockpit HF {:.3e} vs outside {:.3e}", ck.0, out.0);
    assert!(grey.0 < out.0 * 0.02, "G-LOC HF {:.3e} vs {:.3e}", grey.0, out.0);
    // the low rumble survives the cockpit walls far better than the highs
    assert!(ck.1 / out.1 > 5.0 * ck.0 / out.0);
}

#[test]
fn distance_attenuates_and_absorbs() {
    let n = 8192;
    let measure = |distance: f32| {
        let mut s = synth(L_JET);
        let (l, r) = run(&mut s, &JetParams { distance, ..mil_power() }, 1.5);
        let spec = spectrum(&mono(&l[SR as usize / 2..], &r[SR as usize / 2..]), n);
        (band(&spec, n, 20.0, 20000.0), band(&spec, n, 4000.0, 20000.0) / band(&spec, n, 20.0, 1000.0))
    };
    let near = measure(20.0);
    let far = measure(800.0);
    assert!(far.0 < near.0 * 0.01, "level {:.3e} vs {:.3e}", far.0, near.0);
    assert!(far.1 < near.1 * 0.2, "far sound should be duller: {:.3e} vs {:.3e}", far.1, near.1);
}

#[test]
fn doppler_shifts_the_whine() {
    let n = 16384;
    let measure = |doppler: f32| {
        let mut s = synth(L_JET);
        let p = JetParams { doppler, thrust: 0.05, ..ground_idle() };
        let (l, r) = run(&mut s, &p, 1.5);
        dominant(&spectrum(&mono(&l[SR as usize / 2..], &r[SR as usize / 2..]), n), n, 200.0, 3000.0)
    };
    let (a, b) = (measure(1.0), measure(1.3));
    assert!((b / a - 1.3).abs() < 0.03, "{a} -> {b}");
}

#[test]
fn stall_warning_beeps_and_pause_fades() {
    let n = 8192;
    let mut s = synth(L_WARN);
    let quiet = JetParams { cockpit: true, ..ground_idle() };
    let (l0, _) = run(&mut s, &quiet, 0.5);
    let (l, r) = run(&mut s, &JetParams { stall_warning: 0.9, ..quiet }, 1.5);
    let x = mono(&l[SR as usize / 2..], &r[SR as usize / 2..]);
    assert!(rms(&l0) < 1e-4);
    assert!(rms(&x) > 0.02, "warning level {}", rms(&x));
    let f = dominant(&spectrum(&x, n), n, 300.0, 3000.0);
    assert!((800.0..1000.0).contains(&f), "warning tone {f} Hz");
    // beeping: the 10 ms envelope swings between loud and near silent
    let env: Vec<f32> = x.chunks(480).map(rms).collect();
    let (mn, mx) = (env.iter().cloned().fold(1.0, f32::min), env.iter().cloned().fold(0.0, f32::max));
    assert!(mn < mx * 0.1, "beeps should gate: {mn} .. {mx}");
    // pause fades everything out
    let (l, _) = run(&mut s, &JetParams { stall_warning: 0.9, paused: true, ..quiet }, 1.0);
    assert!(rms(&l[(SR * 0.8) as usize..]) < 1e-4);
}

#[test]
fn listener_changes_do_not_click() {
    // camera cuts, pause, warnings switching and parameter jumps on a steady (dry) engine
    let mut s = synth(L_JET | L_AIR | L_WARN);
    // (below full thrust: the crackle's shocklets are deliberate clicks)
    let base = JetParams { tas: 200.0, wind: 0.8, airborne: 1.0, gear: 0.0, thrust: 0.8, ..mil_power() };
    let mut x = Vec::new();
    let steps: [JetParams; 10] = [
        base,
        JetParams { cockpit: true, ..base },
        base,
        JetParams { distance: 400.0, ..base },
        JetParams { distance: 15.0, doppler: 1.4, ..base },
        JetParams { paused: true, ..base },
        JetParams { stall_warning: 0.9, cockpit: true, ..base },
        JetParams { stall_warning: 0.0, cockpit: true, grey: 0.8, ..base },
        JetParams { power: 0.2, n1: 0.4, n2: 0.7, thrust: 0.2, ..base },
        base,
    ];
    for p in steps {
        let (l, r) = run(&mut s, &p, 0.6);
        x.extend(mono(&l, &r));
    }
    let score = click_score(&x[(SR * 0.3) as usize..]);
    assert!(score < 12.0, "click score {score:.1}");
}

#[test]
fn bridge_maps_the_aircraft() {
    let mut a = Aircraft::on_ground(AircraftParams::default(), Vec3::ZERO, 90.0);
    let mut b = Bridge::new();
    let mut got = Vec::new();
    let step = |a: &Aircraft, b: &mut Bridge, events: &[AircraftEvent], cockpit: bool| {
        let mut out = Vec::new();
        b.frame(&AudioInput { aircraft: a, events, cockpit, cam_distance: 18.0, closing_speed: 0.0, paused: false, dt: 1.0 / 60.0 }, &mut |c| out.push(c));
        out
    };
    let frame = |cmds: &[Cmd]| match cmds[0] {
        Cmd::Frame(p) => p,
        _ => panic!("first command must be the frame"),
    };
    let idle = frame(&step(&a, &mut b, &[], false));
    assert!(idle.power < 0.01 && idle.running == 1.0 && !idle.cockpit);
    a.engine.spool = 1.0;
    a.engine.thrust = a.params.thrust_dry;
    let full = frame(&step(&a, &mut b, &[], true));
    assert!(full.power > 0.99 && full.n1 > 0.99 && full.thrust > 0.99 && full.cockpit && full.distance == 0.0);
    // touchdown on the nose wheel, gear clunk and AB light become one-shots
    let ev = [AircraftEvent::Touchdown { wheel: 0, sink: 1.0, speed: 70.0 }, AircraftEvent::GearLocked { down: true }, AircraftEvent::AfterburnerLit];
    let cmds = step(&a, &mut b, &ev, false);
    got.extend(cmds.iter().skip(1).cloned());
    assert_eq!(got.len(), 3);
    assert!(matches!(got[0], Cmd::Shot(ShotKind::Touchdown { nose: true, .. })));
    // through Mach 1: one boom, no second one while hovering at the barrier, again after
    // slowing down and speeding up
    let booms = |cmds: &[Cmd]| cmds.iter().filter(|c| matches!(c, Cmd::Shot(ShotKind::SonicBoom))).count();
    let mut n = 0;
    for m in [0.95, 1.01, 0.99, 1.02, 0.98, 1.0, 0.9, 1.05] {
        a.tele.mach = m;
        n += booms(&step(&a, &mut b, &[], false));
    }
    assert_eq!(n, 2, "sonic booms");
    // a crashed aircraft: engine, wind and wheels go quiet
    a.tele.qbar = 30_000.0;
    a.crashed = Some(CrashInfo { kind: CrashKind::GroundImpact, pos: Vec3::ZERO, vel: Vec3::new(50.0, -10.0, 0.0) });
    let dead = frame(&step(&a, &mut b, &[], false));
    assert!(dead.running == 0.0 && dead.wind == 0.0 && dead.roll_speed == 0.0);
}

// -------------------------------------------------------------------- offline render

/// One moment of the scripted flight
struct Script {
    throttle: f32,
    ab_cmd: bool,
    speed: f32,
    alt: f32,
    gear_cmd: bool,
    stall: f32,
    buffet: f32,
    nz: f32,
    grey: f32,
    brake_skid: f32,
    rough: bool,
    airbrake: f32,
}

fn script(t: f32) -> Script {
    let lerp = |a: f32, b: f32, x: f32| a + (b - a) * x.clamp(0.0, 1.0);
    let ss = |a: f32, b: f32, x: f32| {
        let u = ((x - a) / (b - a)).clamp(0.0, 1.0);
        u * u * (3.0 - 2.0 * u)
    };
    let mut s = Script { throttle: 0.0, ab_cmd: false, speed: 0.0, alt: 0.0, gear_cmd: true, stall: 0.0, buffet: 0.0, nz: 1.0, grey: 0.0, brake_skid: 0.0, rough: false, airbrake: 0.0 };
    // 0-3 idle, 3-9 spool up on the brakes, 9-13 burner lit on the brakes
    if t >= 3.0 {
        s.throttle = 1.0;
    }
    if (9.0..25.0).contains(&t) {
        s.ab_cmd = true;
    }
    // 13: brakes off, take-off roll (~9 m/s^2), lift-off at 82 m/s (~22.1 s)
    if t >= 13.0 {
        s.speed = (9.0 * (t - 13.0)).min(82.0);
    }
    if t >= 22.1 {
        // climb out, accelerating; gear up at 23.5; burner out at 25
        s.speed = 82.0 + 12.0 * (t - 22.1);
        s.alt = 3.0 * (t - 22.1) * (t - 22.1);
    }
    if t >= 23.5 {
        s.gear_cmd = false;
    }
    if t >= 30.0 {
        // fast pass at 280 m/s
        s.speed = lerp(176.0, 280.0, (t - 30.0) / 2.0);
        s.alt = 60.0;
    }
    if t >= 38.0 {
        // hard pull: over-G, greying out; then throttle back and slow down
        s.nz = 1.0 + 8.8 * ss(38.0, 39.0, t) * (1.0 - ss(40.5, 41.5, t));
        s.grey = 0.85 * ss(38.6, 40.3, t) * (1.0 - ss(41.0, 42.5, t));
        s.throttle = lerp(1.0, 0.25, (t - 40.0) / 1.0);
        s.speed = lerp(280.0, 95.0, (t - 38.0) / 6.0);
        s.airbrake = ss(40.5, 41.0, t) * (1.0 - ss(43.0, 43.5, t));
        s.alt = 300.0;
    }
    if t >= 44.0 {
        // gear down, slow and nose-high: stall warning and buffet
        s.gear_cmd = true;
        s.speed = lerp(95.0, 72.0, (t - 44.0) / 3.0);
        s.stall = ss(44.0, 45.5, t) * (1.0 - ss(47.5, 48.3, t));
        s.buffet = 0.6 * ss(45.0, 46.0, t) * (1.0 - ss(47.0, 47.8, t));
        s.throttle = 0.45;
        s.alt = lerp(300.0, 0.0, (t - 44.0) / 6.0);
    }
    if t >= 50.0 {
        // touchdown at 50 s, rollout with braking, onto the grass at 56 s
        s.throttle = 0.0;
        s.alt = 0.0;
        s.speed = (72.0 - 9.0 * (t - 50.0)).max(14.0);
        s.brake_skid = if (53.0..54.0).contains(&t) { 0.7 } else { 0.0 };
        s.rough = t >= 56.0;
    }
    s
}

/// Scripted flight driving the real bridge + synth (game data path). Returns the WAV
/// samples and labelled markers.
fn render_script(cockpit: bool) -> (Vec<f32>, Vec<(f32, &'static str)>) {
    let (out, marks, _) = render_script_stats(cockpit);
    (out, marks)
}

/// Same, plus the fraction of samples where the master limiter pulled more than 1 dB
fn render_script_stats(cockpit: bool) -> (Vec<f32>, Vec<(f32, &'static str)>, f32) {
    let params = AircraftParams::default();
    let mut a = Aircraft::on_ground(params.clone(), Vec3::ZERO, 90.0);
    let mut bridge = Bridge::new();
    let mut synth = Synth::new(SR);
    // debugging: solo layers (bits of `L_*`)
    if let Some(m) = std::env::var("SKIES_AUDIO_LAYERS").ok().and_then(|v| v.parse().ok()) {
        synth.layers = m;
    }
    let fps = 60.0;
    let dt = 1.0 / fps;
    let end = 67.0;
    let mut out = Vec::new();
    let mut t = 0.0f32;
    let mut pending = 0.0f32;
    let mut crashed = false;
    let mut touched = [false; 3];
    let mut marks: Vec<(f32, &'static str)> = vec![
        (0.0, "idle"),
        (3.0, "spool up"),
        (13.0, "brakes off"),
        (38.0, "pull / G"),
        (44.0, "gear down, slow"),
        (56.0, "grass"),
    ];
    while t < end {
        let s = script(t);
        let mut events: Vec<AircraftEvent> = Vec::new();
        // engine with the real spool / afterburner dynamics (sub-stepped like the sim)
        let mach = s.speed / 340.0;
        for _ in 0..4 {
            let ab_before = a.engine.ab;
            a.engine.update(&params, s.throttle, s.ab_cmd, 1.225, mach, dt / 4.0);
            if a.engine.ab > 0.0 && ab_before == 0.0 {
                events.push(AircraftEvent::AfterburnerLit);
                marks.push((t, "AB lit"));
            }
        }
        a.controls.throttle = s.throttle;
        // air data
        let tl = &mut a.tele;
        tl.tas = s.speed;
        tl.ias = s.speed;
        tl.mach = mach;
        tl.qbar = 0.5 * 1.225 * s.speed * s.speed;
        tl.stall_warning = s.stall;
        tl.buffet = s.buffet;
        tl.nz = s.nz;
        tl.nz_smooth = s.nz;
        a.pilot.grey = s.grey;
        a.surfaces.airbrake = s.airbrake;
        // gear
        let gear_t = if s.gear_cmd { 1.0 } else { 0.0 };
        if s.gear_cmd != a.controls.gear_down {
            a.controls.gear_down = s.gear_cmd;
            events.push(AircraftEvent::GearMoving { down: s.gear_cmd });
            marks.push((t, if s.gear_cmd { "gear down" } else { "gear up" }));
        }
        let g0 = a.surfaces.gear;
        a.surfaces.gear += (gear_t - g0).clamp(-dt / params.gear_time, dt / params.gear_time);
        if g0 != a.surfaces.gear && (a.surfaces.gear == 0.0 || a.surfaces.gear == 1.0) {
            events.push(AircraftEvent::GearLocked { down: a.surfaces.gear == 1.0 });
            marks.push((t, "gear locked"));
        }
        // wheels
        let on_ground = s.alt <= 0.0 && !crashed;
        let lift = (s.speed / 85.0).powi(2).min(1.0);
        for (i, w) in a.wheels.iter_mut().enumerate() {
            let r = params.gear[i].wheel_radius;
            let nose = params.gear[i].steerable;
            // touchdown: mains at 50.0 / 50.04, nose at 51.2
            let contact = on_ground && (t < 22.1 || t >= if nose { 51.2 } else if i == 1 { 50.0 } else { 50.04 });
            if contact && !w.contact && t > 1.0 {
                events.push(AircraftEvent::Touchdown { wheel: i, sink: if nose { 0.6 } else { 1.6 }, speed: s.speed });
                if !touched[i] {
                    touched[i] = true;
                    marks.push((t, if nose { "nose down" } else { "touchdown" }));
                }
                w.skid = 1.0;
            }
            w.contact = contact;
            if contact {
                let share = if nose { 0.12 } else { 0.44 };
                w.load = params.mass * 9.81 * share * (1.0 - lift).max(0.05);
                // spin-up after touchdown (~40 ms)
                w.omega += (s.speed / r - w.omega) * (1.0 - (-dt * 25.0).exp());
                w.skid = (w.skid * (-dt * 12.0).exp()).max(if nose { 0.0 } else { s.brake_skid });
                w.surface = Some(if s.rough { Surface::Grass } else { Surface::Runway });
            } else {
                w.load = 0.0;
                w.skid = 0.0;
                w.omega *= (-dt * 0.3).exp();
            }
        }
        a.tele.on_ground = a.wheels.iter().any(|w| w.contact);
        if t >= 22.1 && t < 22.1 + dt {
            marks.push((t, "lift-off"));
        }
        // crash into the grass at 60 s
        if t >= 60.0 && !crashed {
            crashed = true;
            let info = CrashInfo { kind: CrashKind::GroundImpact, pos: a.pos, vel: Vec3::new(35.0, -8.0, 0.0) };
            a.crashed = Some(info);
            events.push(AircraftEvent::Crash(info));
            marks.push((t, "CRASH"));
            for w in a.wheels.iter_mut() {
                w.contact = false;
                w.load = 0.0;
            }
        }
        // camera: chase (18 m) or cockpit; a fly-by from a fixed camera 30-38 s
        let (dist, closing) = if cockpit {
            (0.0, 0.0)
        } else if (30.0..38.0).contains(&t) {
            let x = 280.0 * (t - 34.0);
            let d = (x * x + 70.0 * 70.0f32).sqrt();
            (d, -280.0 * x / d)
        } else {
            (18.0, 0.0)
        };
        if !cockpit && (30.0..30.0 + dt).contains(&t) {
            marks.push((t, "fly-by cam"));
        }
        let input = AudioInput { aircraft: &a, events: &events, cockpit, cam_distance: dist, closing_speed: closing, paused: false, dt };
        bridge.frame(&input, &mut |c| synth.handle(c));
        pending += dt * SR;
        let mut todo = pending as usize;
        pending -= todo as f32;
        while todo > 0 {
            let n = todo.min(BLOCK);
            synth.render_block(n);
            for i in 0..n {
                out.push(synth.out_l[i]);
                out.push(synth.out_r[i]);
            }
            todo -= n;
        }
        t += dt;
    }
    marks.sort_by(|a, b| a.0.total_cmp(&b.0));
    let limited = synth.limited as f32 / synth.samples.max(1) as f32;
    (out, marks, limited)
}

fn write_wav(path: &std::path::Path, data: &[f32]) {
    let mut bytes = Vec::with_capacity(44 + data.len() * 2);
    bytes.extend_from_slice(&super::wav::header(SR as u32, (data.len() * 2) as u32));
    for v in data {
        bytes.extend_from_slice(&((v.clamp(-1.0, 1.0) * 32767.0) as i16).to_le_bytes());
    }
    std::fs::write(path, bytes).expect("write wav");
}

#[test]
fn scripted_flight_is_clean() {
    // the whole timeline through the game path: finite, limited, and loud where expected
    let (out, markers) = render_script(false);
    assert!(out.iter().all(|v| v.is_finite()));
    assert!(peak(&out) < 1.0);
    let seg = |a: f32, b: f32| rms(&out[(a * SR) as usize * 2..(b * SR) as usize * 2]);
    let idle = seg(1.0, 3.0);
    let mil = seg(7.5, 9.0);
    let ab = seg(11.0, 13.0);
    let after = seg(65.5, 67.0);
    assert!(mil > idle * 2.0 && ab > mil * 1.15, "idle {idle:.4} mil {mil:.4} ab {ab:.4}");
    assert!(after < 0.01, "after the crash {after:.4}");
    assert!(markers.iter().any(|m| m.1 == "AB lit") && markers.iter().any(|m| m.1 == "CRASH"));
}

#[test]
#[ignore]
fn render_timeline() {
    let dir = std::path::PathBuf::from(std::env::var("SKIES_AUDIO_OUT").unwrap_or_else(|_| "target/audio".into()));
    std::fs::create_dir_all(&dir).expect("output dir");
    for (name, cockpit) in [("outside", false), ("cockpit", true)] {
        let (out, markers, limited) = render_script_stats(cockpit);
        write_wav(&dir.join(format!("timeline_{name}.wav")), &out);
        let txt: String = markers.iter().map(|(t, l)| format!("{t:.2}\t{l}\n")).collect();
        std::fs::write(dir.join(format!("timeline_{name}.txt")), txt).expect("markers");
        println!("wrote {}/timeline_{name}.wav ({:.1} s, peak {:.3}, limiter >1 dB {:.1} % of the time)", dir.display(), out.len() as f32 / 2.0 / SR, peak(&out), limited * 100.0);
    }
}

/// Kurtosis of the 2-8 kHz band of `x` (3 = Gaussian noise; impulsive crackle is higher)
fn hf_kurtosis(x: &[f32]) -> f32 {
    let n = 1 << 16;
    let mut re: Vec<f32> = x[..n].to_vec();
    let mut im = vec![0.0f32; n];
    fft(&mut re, &mut im);
    let bin = SR / n as f32;
    for k in 0..n {
        let f = (if k <= n / 2 { k } else { n - k }) as f32 * bin;
        if !(2000.0..8000.0).contains(&f) {
            re[k] = 0.0;
            im[k] = 0.0;
        }
    }
    // inverse via conj-fft-conj
    for v in im.iter_mut() {
        *v = -*v;
    }
    fft(&mut re, &mut im);
    let y: Vec<f32> = re.iter().map(|v| v / n as f32).collect();
    let m2 = y.iter().map(|v| v * v).sum::<f32>() / n as f32;
    let m4 = y.iter().map(|v| v * v * v * v).sum::<f32>() / n as f32;
    m4 / (m2 * m2)
}

/// Skewness of the waveform's slope: crackle is steep positive shocklets (rise fast, decay
/// slowly), which is what the ear picks out of the roar; Gaussian noise gives 0
fn slope_skewness(x: &[f32]) -> f32 {
    let d: Vec<f32> = x.windows(2).map(|w| w[1] - w[0]).collect();
    let n = d.len() as f32;
    let m = d.iter().sum::<f32>() / n;
    let m2 = d.iter().map(|v| (v - m).powi(2)).sum::<f32>() / n;
    let m3 = d.iter().map(|v| (v - m).powi(3)).sum::<f32>() / n;
    m3 / m2.powf(1.5)
}

#[test]
fn afterburner_crackles() {
    let mut k = [0.0; 2];
    let mut sk = [0.0; 2];
    for (i, ab) in [0.0, 1.0].into_iter().enumerate() {
        let mut s = synth(L_JET);
        let (l, _) = run(&mut s, &JetParams { ab, thrust: 0.8, ..mil_power() }, 2.0);
        k[i] = hf_kurtosis(&l[SR as usize / 2..]);
        sk[i] = slope_skewness(&l[SR as usize / 2..]);
    }
    assert!(k[1] > 3.5 && k[1] > k[0] * 1.4, "crackle should make the highs impulsive: kurtosis dry {:.2} AB {:.2}", k[0], k[1]);
    assert!(sk[1] > 1.0 && sk[0].abs() < 0.5, "slope skewness dry {:.2} AB {:.2}", sk[0], sk[1]);
}
