//! One-shot effects from a fixed pool of generic voices. Each shot is a recipe of up to six
//! layers: a pitched "thump" (decaying sine sweeping down), a noise burst through a filter
//! whose cutoff sweeps, a long low rumble, up to three ringing modes (metal), a tyre squeal
//! and sparse debris crackle.
use super::dsp::*;
use super::{Bus, Mix, ShotKind};

const POOL: usize = 12;

#[derive(Clone, Copy, Debug, Default)]
struct Layers {
    // thump
    th_amp: f32,
    th_f0: f32,
    th_f1: f32,
    th_sweep: f32,
    th_dec: f32,
    // noise burst
    nz_amp: f32,
    nz_att: f32,
    nz_dec: f32,
    nz_f0: f32,
    nz_f1: f32,
    nz_sweep: f32,
    nz_q: f32,
    nz_bp: bool,
    // rumble tail
    ru_amp: f32,
    ru_att: f32,
    ru_dec: f32,
    ru_fc: f32,
    // modes (freq, decay, amp)
    md: [(f32, f32, f32); 3],
    // squeal
    sq_amp: f32,
    sq_f0: f32,
    sq_f1: f32,
    sq_dur: f32,
    // debris crackle
    cr_amp: f32,
    cr_rate: f32,
    cr_dec: f32,
    /// Exterior gain outside (before distance) and in the cockpit
    out_gain: f32,
    ck_gain: f32,
    rev: f32,
    delay: f32,
}

#[derive(Clone, Copy, Debug, Default)]
struct Shot {
    active: bool,
    l: Layers,
    t: f32,
    len: f32,
    // envelope states and their per-sample decay factors
    th_e: f32,
    th_k: f32,
    th_sw: f32,
    th_swk: f32,
    nz_e: f32,
    nz_k: f32,
    ru_e: f32,
    ru_k: f32,
    md_e: [f32; 3],
    md_k: [f32; 3],
    th_ph: f32,
    nz: [Svf; 2],
    ru: [[Svf; 2]; 2],
    md_ph: [f32; 3],
    sq_ph: f32,
    sq_f: Svf,
    cr_env: f32,
    cr_fade: f32,
    cr_fk: f32,
    cr_f: Svf,
    cr_c: SvfCoef,
    gain: Smooth,
}

pub struct ShotPool {
    sr: f32,
    rng: Rng,
    shots: [Shot; POOL],
}

impl ShotPool {
    pub fn new(sr: f32, seed: u32) -> ShotPool {
        ShotPool { sr, rng: Rng::new(seed), shots: [Shot::default(); POOL] }
    }

    fn start(&mut self, l: Layers) {
        // free slot, else steal the one that has played longest
        let slot = self.shots.iter().position(|s| !s.active).unwrap_or_else(|| {
            let mut best = 0;
            for (i, s) in self.shots.iter().enumerate() {
                if s.t / s.len.max(1e-3) > self.shots[best].t / self.shots[best].len.max(1e-3) {
                    best = i;
                }
            }
            best
        });
        // length: until every layer has decayed by ~60 dB
        let len = (l.th_dec * 7.0).max(l.nz_att + l.nz_dec * 7.0).max(l.ru_att + l.ru_dec * 7.0).max(l.md.iter().map(|m| m.1 * 7.0).fold(0.0, f32::max)).max(l.sq_dur).max(if l.cr_amp > 0.0 { l.cr_dec * 6.0 } else { 0.0 });
        let sr = self.sr;
        let k = |tau: f32| decay_coef(tau.max(1e-4), sr);
        self.shots[slot] = Shot {
            active: true,
            l,
            t: -l.delay,
            len: len + l.delay,
            th_e: 1.0,
            th_k: k(l.th_dec),
            th_sw: 1.0,
            th_swk: k(l.th_sweep),
            nz_e: 1.0,
            nz_k: k(l.nz_dec),
            ru_e: 1.0,
            ru_k: k(l.ru_dec),
            md_e: [1.0; 3],
            md_k: [k(l.md[0].1), k(l.md[1].1), k(l.md[2].1)],
            cr_fade: 1.0,
            cr_fk: k(l.cr_dec),
            cr_c: SvfCoef::new(2000.0, 3.0, sr),
            // negative = "take the mix gain at the first sample" (no fade-in on a transient)
            gain: Smooth { v: -1.0 },
            ..Default::default()
        };
    }

    pub fn play(&mut self, kind: ShotKind) {
        let r = &mut self.rng;
        let fin = |x: f32| if x.is_finite() { x.max(0.0) } else { 0.0 };
        let kind = match kind {
            ShotKind::Touchdown { sink, speed, nose } => ShotKind::Touchdown { sink: fin(sink), speed: fin(speed), nose },
            ShotKind::Crash { speed } => ShotKind::Crash { speed: fin(speed) },
            k => k,
        };
        match kind {
            ShotKind::Touchdown { sink, speed, nose } => {
                let sink_n = smoothstep(0.2, 2.5, sink);
                let sp_n = smoothstep(20.0, 80.0, speed);
                let k = if nose { 0.75 } else { 1.0 };
                let pitch = if nose { 1.22 } else { 1.0 } * r.range(0.95, 1.05);
                // tyre chirp: a squeal sliding down as the wheel spins up, a puff of smoke
                // hiss and the tyre's own small thump
                self.start_touchdown(Layers {
                    sq_amp: 0.22 * k * (0.35 + 0.65 * sp_n) * (0.6 + 0.4 * sink_n),
                    sq_f0: 1080.0 * pitch,
                    sq_f1: 700.0 * pitch,
                    sq_dur: 0.07 + 0.24 * sp_n * (0.6 + 0.4 * sink_n),
                    nz_amp: 0.06 * k * (0.4 + 0.6 * sp_n),
                    nz_att: 0.002,
                    nz_dec: 0.07,
                    nz_f0: 2600.0,
                    nz_f1: 1800.0,
                    nz_sweep: 0.1,
                    nz_q: 0.8,
                    nz_bp: true,
                    th_amp: 0.16 * k * (0.45 + 0.55 * sink_n),
                    th_f0: 75.0,
                    th_f1: 50.0,
                    th_sweep: 0.05,
                    th_dec: 0.06,
                    out_gain: 1.0,
                    ck_gain: 1.25,
                    rev: 0.05,
                    ..Default::default()
                });
                // hard landing: the strut bottoms out with a metallic thunk
                if sink > 0.9 {
                    let s = smoothstep(0.9, 3.5, sink) * k;
                    self.start(Layers {
                        th_amp: 0.5 * s,
                        th_f0: 62.0,
                        th_f1: 34.0,
                        th_sweep: 0.06,
                        th_dec: 0.14,
                        nz_amp: 0.25 * s,
                        nz_att: 0.001,
                        nz_dec: 0.07,
                        nz_f0: 500.0,
                        nz_f1: 250.0,
                        nz_sweep: 0.05,
                        nz_q: 0.7,
                        md: [(240.0, 0.05, 0.12 * s), (610.0, 0.03, 0.07 * s), (1370.0, 0.015, 0.04 * s)],
                        out_gain: 0.8,
                        ck_gain: 1.1,
                        rev: 0.08,
                        delay: 0.004,
                        ..Default::default()
                    });
                }
            }
            ShotKind::GearUnlock { down } => {
                let s = if down { 0.45 } else { 0.35 };
                self.start(Layers {
                    md: [(210.0, 0.05, 0.12 * s), (520.0, 0.03, 0.08 * s), (1300.0, 0.015, 0.05 * s)],
                    th_amp: 0.18 * s,
                    th_f0: 80.0,
                    th_f1: 60.0,
                    th_sweep: 0.04,
                    th_dec: 0.04,
                    nz_amp: 0.10 * s,
                    nz_att: 0.0005,
                    nz_dec: 0.01,
                    nz_f0: 1800.0,
                    nz_f1: 1500.0,
                    nz_sweep: 0.02,
                    nz_q: 1.0,
                    nz_bp: true,
                    out_gain: 0.45,
                    ck_gain: 1.0,
                    rev: 0.03,
                    ..Default::default()
                });
            }
            ShotKind::GearLock { down } => {
                // down: the leg slams into its lock; up: a duller thud into the well
                let (s, f) = if down { (1.0, 1.0) } else { (0.7, 0.85) };
                self.start(Layers {
                    md: [(165.0 * f, 0.10, 0.22 * s), (420.0 * f, 0.06, 0.15 * s), (1080.0 * f, 0.03, 0.08 * s)],
                    th_amp: 0.28 * s,
                    th_f0: 78.0 * f,
                    th_f1: 52.0 * f,
                    th_sweep: 0.04,
                    th_dec: if down { 0.05 } else { 0.07 },
                    nz_amp: 0.14 * s,
                    nz_att: 0.0005,
                    nz_dec: 0.012,
                    nz_f0: 2000.0 * f,
                    nz_f1: 1600.0 * f,
                    nz_sweep: 0.02,
                    nz_q: 1.0,
                    nz_bp: true,
                    out_gain: 0.45,
                    ck_gain: 1.0,
                    rev: 0.04,
                    ..Default::default()
                });
            }
            ShotKind::AbLight => {
                self.start(Layers {
                    th_amp: 0.55,
                    th_f0: 110.0,
                    th_f1: 40.0,
                    th_sweep: 0.12,
                    th_dec: 0.28,
                    nz_amp: 0.75,
                    nz_att: 0.008,
                    nz_dec: 0.3,
                    nz_f0: 1600.0,
                    nz_f1: 180.0,
                    nz_sweep: 0.15,
                    nz_q: 0.7,
                    out_gain: 1.0,
                    ck_gain: 0.55,
                    rev: 0.25,
                    ..Default::default()
                });
            }
            ShotKind::SonicBoom => {
                // the N-wave's two shocks (bow, then tail) ~0.1 s apart: each a sharp
                // broadband crack over a deep thump, then a long rolling echo off the valley.
                // Loud enough to swamp the engine through the master limiter for a moment. In the
                // cockpit the shock trails behind: only a dull double thud comes through.
                let crack = |amp: f32, delay: f32, rumble: f32| Layers {
                    th_amp: 2.0 * amp,
                    th_f0: 75.0,
                    th_f1: 26.0,
                    th_sweep: 0.09,
                    th_dec: 0.16,
                    nz_amp: 3.6 * amp,
                    nz_att: 0.0004,
                    nz_dec: 0.05,
                    nz_f0: 11000.0,
                    nz_f1: 260.0,
                    nz_sweep: 0.06,
                    nz_q: 0.6,
                    ru_amp: 1.3 * rumble,
                    ru_att: 0.05,
                    ru_dec: 1.8,
                    ru_fc: 95.0,
                    out_gain: 1.3,
                    ck_gain: 0.35,
                    rev: 0.5,
                    delay,
                    ..Default::default()
                };
                let gap = r.range(0.09, 0.12);
                self.start(crack(1.0, 0.0, 1.0));
                self.start(crack(0.85, gap, 0.0));
            }
            ShotKind::Crash { speed } => {
                let s = 0.55 + 0.45 * smoothstep(5.0, 90.0, speed);
                let d = r.range(0.92, 1.08);
                self.start(Layers {
                    th_amp: 0.55 * s,
                    th_f0: 65.0,
                    th_f1: 28.0,
                    th_sweep: 0.25,
                    th_dec: 0.8,
                    nz_amp: 1.6 * s,
                    nz_att: 0.002,
                    nz_dec: 0.6,
                    nz_f0: 12000.0,
                    nz_f1: 700.0,
                    nz_sweep: 0.4,
                    nz_q: 0.6,
                    ru_amp: 0.55 * s,
                    ru_att: 0.06,
                    ru_dec: 2.2,
                    ru_fc: 140.0,
                    md: [(320.0 * d, 0.12, 0.15 * s), (770.0 * d, 0.09, 0.12 * s), (1650.0 * d, 0.06, 0.08 * s)],
                    cr_amp: 0.5 * s,
                    cr_rate: 90.0,
                    cr_dec: 1.0,
                    out_gain: 1.0,
                    ck_gain: 1.0,
                    rev: 0.35,
                    ..Default::default()
                });
            }
        }
    }

    fn start_touchdown(&mut self, l: Layers) {
        if l.sq_amp > 1e-4 || l.th_amp > 1e-4 {
            self.start(l);
        }
    }

    pub fn render(&mut self, n: usize, mix: &Mix, bus: &mut Bus) {
        let sr = self.sr;
        let dt = 1.0 / sr;
        let ga = tau_coef(0.02, sr);
        for s in self.shots.iter_mut() {
            if !s.active {
                continue;
            }
            let l = s.l;
            let gain_t = mix.gain(l.out_gain, l.ck_gain);
            let rev = l.rev * (1.0 - 0.7 * mix.ck);
            // per-block filter sweeps (exponential glide f0 -> f1)
            let tb = s.t.max(0.0);
            let nz_f = l.nz_f1 + (l.nz_f0 - l.nz_f1) * (-tb / l.nz_sweep.max(1e-3)).exp();
            let nz_c = SvfCoef::new(nz_f, l.nz_q.max(0.3), sr);
            let ru_c = SvfCoef::new(l.ru_fc.max(20.0), 0.7, sr);
            let sq_c = SvfCoef::new(l.sq_f0 * 1.7, 1.4, sr);
            let cr_rate = l.cr_rate * dt;
            for i in 0..n {
                let t = s.t;
                s.t += dt;
                if t < 0.0 {
                    continue;
                }
                if s.gain.v < 0.0 {
                    s.gain.v = gain_t;
                }
                let g = s.gain.step(gain_t, ga);
                let w0 = self.rng.bi();
                let w1 = self.rng.bi();
                let mut y = 0.0;
                let mut side = [0.0f32; 2];
                if l.th_amp > 0.0 {
                    let f = l.th_f1 + (l.th_f0 - l.th_f1) * s.th_sw;
                    s.th_sw *= s.th_swk;
                    advance(&mut s.th_ph, f * mix.doppler * dt);
                    // 1.5 ms attack keeps the start soft enough not to click
                    let env = (t / 0.0015).min(1.0) * s.th_e;
                    s.th_e = flush(s.th_e * s.th_k);
                    y += sin_turns(s.th_ph) * env * l.th_amp;
                }
                if l.nz_amp > 0.0 {
                    let env = if t < l.nz_att {
                        t / l.nz_att.max(1e-4)
                    } else {
                        s.nz_e = flush(s.nz_e * s.nz_k);
                        s.nz_e
                    } * l.nz_amp;
                    for (ch, w) in [w0, w1].into_iter().enumerate() {
                        let o = s.nz[ch].process(w, &nz_c);
                        side[ch] += if l.nz_bp { o.bp / l.nz_q.max(0.3) } else { o.lp } * env;
                    }
                }
                if l.ru_amp > 0.0 {
                    let env = if t < l.ru_att {
                        t / l.ru_att.max(1e-4)
                    } else {
                        s.ru_e = flush(s.ru_e * s.ru_k);
                        s.ru_e
                    } * l.ru_amp * 2.5;
                    for (ch, w) in [w0, w1].into_iter().enumerate() {
                        let a = s.ru[ch][0].lp(w, &ru_c);
                        side[ch] += s.ru[ch][1].lp(a, &ru_c) * env;
                    }
                }
                for (j, &(f, _, amp)) in l.md.iter().enumerate() {
                    if amp > 0.0 {
                        advance(&mut s.md_ph[j], f * mix.doppler * dt);
                        y += sin_turns(s.md_ph[j]) * amp * (t / 0.0008).min(1.0) * s.md_e[j];
                        s.md_e[j] = flush(s.md_e[j] * s.md_k[j]);
                    }
                }
                if l.sq_amp > 0.0 && t < l.sq_dur {
                    let u = t / l.sq_dur;
                    let f = l.sq_f0 + (l.sq_f1 - l.sq_f0) * u.sqrt();
                    advance(&mut s.sq_ph, f * mix.doppler * dt);
                    let ph = s.sq_ph;
                    let tone = sin_turns(ph) + 0.3 * sin_turns(2.0 * ph) + 0.12 * sin_turns(3.0 * ph);
                    // quick attack, raised-cosine release over the last 60 %
                    let rel = if u < 0.4 { 1.0 } else { 0.5 + 0.5 * cos_turns((u - 0.4) / 0.6 * 0.5) };
                    let env = (t / 0.003).min(1.0) * rel * (1.0 - 0.3 * u);
                    y += (tone + s.sq_f.bp(w0, &sq_c) * 0.6) * env * l.sq_amp;
                }
                if l.cr_amp > 0.0 {
                    let fade = s.cr_fade;
                    s.cr_fade *= s.cr_fk;
                    if self.rng.chance(cr_rate * fade) {
                        s.cr_env = self.rng.range(0.3, 1.0);
                        let f = self.rng.range(1200.0, 4200.0);
                        s.cr_c = SvfCoef::new(f, 3.0, sr);
                    }
                    if s.cr_env > 1e-4 {
                        y += s.cr_f.bp(w1, &s.cr_c) * s.cr_env * fade * l.cr_amp;
                        s.cr_env = flush(s.cr_env * 0.996);
                    }
                }
                let ol = (y + side[0]) * g;
                let or = (y + side[1]) * g;
                bus.ext_l[i] += ol;
                bus.ext_r[i] += or;
                bus.rev_l[i] += ol * rev;
                bus.rev_r[i] += or * rev;
            }
            if s.t >= s.len {
                s.active = false;
            }
        }
    }
}
