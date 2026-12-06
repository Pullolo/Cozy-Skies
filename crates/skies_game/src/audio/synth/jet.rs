//! Afterburning turbofan voice.
//!
//! * Fan (N1) blade-pass whine: a pulse train with one sine lobe per blade and slightly
//!   unequal blades, so the blade-pass tone carries shaft-order sidebands instead of being a
//!   pure sine; a second, slowly beating stage tone; and a "buzz-saw" (irregular shock teeth
//!   at the shaft rate, band-limited with polyBLEP) that grows as the fan tips go supersonic.
//! * Compressor (N2) whine: two high, slightly wandering tones with narrow-band "haystack"
//!   noise around them (real rotor tones are smeared by turbulence).
//! * Jet-mixing roar: pink noise in three turbulent bands, low-mid heavy, louder with thrust
//!   and brighter with spool.
//! * Afterburner: a deep flickering rumble plus crackle (sparse random impulses ringing
//!   resonators).
//!
//! All pitches follow the spools smoothly and scale with the doppler factor.
use super::dsp::*;
use super::{Bus, JetParams, Mix};

/// Fan blades (blade-pass frequency = shaft rate * BLADES)
const BLADES: usize = 24;
/// Fan shaft rate at 100 % N1 (Hz): blade-pass ~2.8 kHz at full power, ~620 Hz at idle
const SHAFT_MAX_HZ: f32 = 118.0;
/// First compressor tone at 100 % N2 (Hz)
const COMP_MAX_HZ: f32 = 6300.0;
/// Second compressor stage tone relative to the first
const COMP2_RATIO: f32 = 1.38;
/// Haystack noise levels relative to the tone amplitudes (narrow band-passes pass little
/// of the white noise, so these are large)
const HAY_FAN: f32 = 4.0;
const HAY_COMP: f32 = 5.0;

pub struct JetVoice {
    sr: f32,
    rng: Rng,
    // control state (per block)
    n1: f32,
    n2: f32,
    power: f32,
    thrust: f32,
    ab: f32,
    run: f32,
    accel: f32,
    // oscillators
    shaft_ph: f32,
    shaft_inc: f32,
    beat_ph: f32,
    beat_inc: f32,
    comp_ph: [f32; 2],
    comp_inc: [f32; 2],
    /// Fixed per-blade deviations (-1..1) of the fan lobes and of their 2nd harmonic
    blade: [f32; BLADES],
    blade2: [f32; BLADES],
    /// Buzz-saw tooth heights and offsets per blade
    tooth_h: [f32; BLADES],
    tooth_o: [f32; BLADES],
    beat_w: Wander,
    comp_w: Wander,
    hay: [Svf; 3],
    buzz_lp: Svf,
    // roar
    pink: [Pink; 2],
    roar: [[Svf; 3]; 2],
    roar_w: [Wander; 3],
    // afterburner
    ab_lo: [[Svf; 2]; 2],
    ab_mid: [Svf; 2],
    ab_w: [Wander; 2],
    crk_env: f32,
    crk_amp: f32,
    crk_res: [Svf; 3],
    crk_sel: usize,
    crk_pan: (f32, f32),
    crk_hp: OnePole,
    // per-sample gains
    g_fan: Smooth,
    g_comp: Smooth,
    g_buzz: Smooth,
    g_roar: Smooth,
    g_ab: Smooth,
    g_crk: Smooth,
    g_leak: Smooth,
    g_wmix: Smooth,
    leak: Svf,
}

impl JetVoice {
    pub fn new(sr: f32, seed: u32) -> JetVoice {
        let mut rng = Rng::new(seed);
        let mut blade = [0.0; BLADES];
        let mut blade2 = [0.0; BLADES];
        let mut tooth_h = [0.0; BLADES];
        let mut tooth_o = [0.0; BLADES];
        // blade irregularity: random plus a low-order pattern (stagger / imbalance), which
        // puts sidebands at the first shaft orders around the blade-pass tone
        let (p1, p2) = (rng.f(), rng.f());
        for k in 0..BLADES {
            let u = k as f32 / BLADES as f32;
            blade[k] = 0.5 * rng.bi() + 0.45 * sin_turns(u + p1) + 0.35 * sin_turns(2.0 * u + p2);
            blade2[k] = rng.bi();
            tooth_h[k] = 1.0 + 0.4 * rng.bi();
            tooth_o[k] = 0.45 * rng.bi();
        }
        JetVoice {
            sr,
            rng,
            n1: 0.22,
            n2: 0.62,
            power: 0.0,
            thrust: 0.05,
            ab: 0.0,
            run: 0.0,
            accel: 0.0,
            shaft_ph: 0.0,
            shaft_inc: 0.0,
            beat_ph: 0.0,
            beat_inc: 0.0,
            comp_ph: [0.0, 0.37],
            comp_inc: [0.0; 2],
            blade,
            blade2,
            tooth_h,
            tooth_o,
            beat_w: Wander::default(),
            comp_w: Wander::default(),
            hay: [Svf::default(); 3],
            buzz_lp: Svf::default(),
            pink: [Pink::default(); 2],
            roar: [[Svf::default(); 3]; 2],
            roar_w: [Wander::default(); 3],
            ab_lo: [[Svf::default(); 2]; 2],
            ab_mid: [Svf::default(); 2],
            ab_w: [Wander::default(); 2],
            crk_env: 0.0,
            crk_amp: 0.0,
            crk_res: [Svf::default(); 3],
            crk_sel: 0,
            crk_pan: (1.0, 1.0),
            crk_hp: OnePole::default(),
            g_fan: Smooth::default(),
            g_comp: Smooth::default(),
            g_buzz: Smooth::default(),
            g_roar: Smooth::default(),
            g_ab: Smooth::default(),
            g_crk: Smooth::default(),
            g_leak: Smooth::default(),
            g_wmix: Smooth::default(),
            leak: Svf::default(),
        }
    }

    /// Jump to the given state (first frame) instead of gliding into it
    pub fn snap(&mut self, p: &JetParams) {
        self.n1 = p.n1;
        self.n2 = p.n2;
        self.power = p.power;
        self.thrust = p.thrust;
        self.ab = p.ab;
        self.run = p.running;
    }

    pub fn render(&mut self, n: usize, p: &JetParams, mix: &Mix, bus: &mut Bus) {
        let sr = self.sr;
        let kr = sr / n as f32;

        // ---------------------------------------------------------------- control rate
        let a = tau_coef(0.04, kr);
        let prev_power = self.power;
        self.n1 += (p.n1 - self.n1) * a;
        self.n2 += (p.n2 - self.n2) * a;
        self.power += (p.power - self.power) * a;
        self.thrust += (p.thrust - self.thrust) * a;
        self.ab += (p.ab - self.ab) * tau_coef(0.05, kr);
        // a dead engine stops at once (the crash boom covers it); a restart fades in
        let run_tau = if p.running < self.run { 0.05 } else { 0.6 };
        self.run += (p.running - self.run) * tau_coef(run_tau, kr);
        self.run = flush(self.run);
        // spooling up loads the compressor: the whine gets a little louder and edgier
        let dpower = (self.power - prev_power) * kr;
        self.accel += ((dpower * 2.5).clamp(0.0, 1.0) - self.accel) * tau_coef(0.25, kr);

        let (n1, pw, thrust, ab, run) = (self.n1, clamp01(self.power), clamp01(self.thrust), clamp01(self.ab), self.run);
        let dop = mix.doppler;
        let asp = mix.aspect;
        // inlet tones radiate forward, the jet roar backward
        let front = 1.0 + 0.6 * asp.max(0.0) - 0.45 * (-asp).max(0.0);
        let rear = 1.0 + 0.35 * (-asp).max(0.0) - 0.3 * asp.max(0.0);

        let shaft = n1.max(0.05) * SHAFT_MAX_HZ * dop;
        let bpf = shaft * BLADES as f32;
        let shaft_inc_t = shaft / sr;
        let detune = 1.0045 + 0.0025 * self.beat_w.step(&mut self.rng, 0.35, kr);
        let beat_inc_t = bpf * detune / sr;
        let wob = 1.0 + 0.0015 * self.comp_w.step(&mut self.rng, 1.3, kr);
        let c1 = COMP_MAX_HZ * self.n2.max(0.1).powf(1.6) * dop * wob;
        let comp_inc_t = [c1 / sr, c1 * COMP2_RATIO / sr];
        let hay_c = [SvfCoef::new(bpf, 14.0, sr), SvfCoef::new(c1, 28.0, sr), SvfCoef::new(c1 * COMP2_RATIO, 28.0, sr)];
        let buzz_c = SvfCoef::new((bpf * 1.4).min(7000.0), 0.7, sr);
        // blade irregularity grows when the fan tips go supersonic
        let irr = 0.10 + 0.22 * smoothstep(0.6, 1.0, n1);

        let roar_c = [
            SvfCoef::new((45.0 + 75.0 * pw + 20.0 * ab) * dop, 0.75, sr),
            SvfCoef::new((170.0 + 400.0 * pw) * dop, 0.6, sr),
            SvfCoef::new((1000.0 + 2600.0 * pw) * dop, 0.5, sr),
        ];
        let roar_hi = 0.22 * (0.25 + 0.75 * pw);
        let ab_lo_c = SvfCoef::new((105.0 + 55.0 * ab) * dop, 0.6, sr);
        let ab_mid_c = SvfCoef::new(340.0 * dop, 0.55, sr);
        let crk_c = [SvfCoef::new(950.0 * dop, 4.0, sr), SvfCoef::new(1750.0 * dop, 5.0, sr), SvfCoef::new(3100.0 * dop, 4.0, sr)];
        let hot = smoothstep(0.85, 1.0, thrust);
        let crk_rate = (ab * (30.0 + 45.0 * thrust) + 12.0 * hot) / sr;
        // shocklets: a sharp positive spike (~0.2 ms) whose high-pass leaves a small
        // negative tail, plus some resonant body
        let crk_dec = decay_coef(0.0003, sr);
        let crk_hp_a = onepole_coef(700.0, sr);
        let leak_c = SvfCoef::new(3200.0, 0.5, sr);

        // levels (exterior ones go through the listener mix)
        let g_wmix_t = mix.gain(1.0, 0.35);
        let g_fan_t = run * (0.042 + 0.022 * pw) * (1.0 + 0.4 * self.accel) * front;
        let g_comp_t = run * 0.017 * (1.0 + 0.6 * self.accel) * front;
        let g_buzz_t = run * 0.035 * smoothstep(0.55, 0.95, n1) * front;
        let g_roar_t = run * (0.025 + 0.29 * thrust.powf(0.75)) * rear * mix.gain(1.0, 0.7);
        let g_ab_t = run * 0.5 * ab.powf(0.8) * rear * mix.gain(1.0, 0.7);
        let g_crk_t = run * 0.9 * (ab + 0.35 * hot).min(1.0) * (1.0 - 0.4 * asp.max(0.0)) * mix.gain(1.0, 0.3);
        // a little whine leaks into the cockpit through the intake ducts (dry bus)
        let g_leak_t = mix.ck * 0.12;
        let rev_send = 0.03 * (1.0 - mix.ck);

        // ---------------------------------------------------------------- per sample
        let inc_a = tau_coef(0.008, sr);
        let ga = tau_coef(0.03, sr);
        let du_scale = BLADES as f32;
        for i in 0..n {
            self.shaft_inc += (shaft_inc_t - self.shaft_inc) * inc_a;
            self.beat_inc += (beat_inc_t - self.beat_inc) * inc_a;
            self.comp_inc[0] += (comp_inc_t[0] - self.comp_inc[0]) * inc_a;
            self.comp_inc[1] += (comp_inc_t[1] - self.comp_inc[1]) * inc_a;
            let g_fan = self.g_fan.step(g_fan_t, ga);
            let g_comp = self.g_comp.step(g_comp_t, ga);
            let g_buzz = self.g_buzz.step(g_buzz_t, ga);
            let g_roar = self.g_roar.step(g_roar_t, ga);
            let g_ab = self.g_ab.step(g_ab_t, ga);
            let g_crk = self.g_crk.step(g_crk_t, ga);
            let g_leak = self.g_leak.step(g_leak_t, ga);
            let g_wmix = self.g_wmix.step(g_wmix_t, ga);

            // ---- fan: one sine lobe per blade; amplitude changes land on zero crossings
            advance(&mut self.shaft_ph, self.shaft_inc);
            let x = self.shaft_ph * du_scale;
            let k = (x as usize).min(BLADES - 1);
            let u = x - k as f32;
            let a1 = 1.0 + irr * self.blade[k];
            let a2 = 1.0 + 1.5 * irr * self.blade2[k];
            let mut fan = a1 * sin_turns(u) + 0.32 * a2 * sin_turns(2.0 * u);
            advance(&mut self.beat_ph, self.beat_inc);
            fan += 0.35 * sin_turns(self.beat_ph);

            // ---- buzz-saw: irregular falling teeth, polyBLEP at the tooth edges
            let du = self.shaft_inc * du_scale;
            let kp = (k + BLADES - 1) % BLADES;
            let kn = (k + 1) % BLADES;
            let (h, o) = (self.tooth_h[k], self.tooth_o[k]);
            let mut bz = h * (1.0 - 2.0 * u) + o;
            if u < du {
                let jump = (h + o) - (self.tooth_o[kp] - self.tooth_h[kp]);
                bz += 0.5 * jump * poly_blep(u, du);
            } else if u > 1.0 - du {
                let jump = (self.tooth_h[kn] + self.tooth_o[kn]) - (o - h);
                bz += 0.5 * jump * poly_blep(u, du);
            }
            let bz = self.buzz_lp.lp(bz, &buzz_c);

            // ---- compressor tones + haystacks
            advance(&mut self.comp_ph[0], self.comp_inc[0]);
            advance(&mut self.comp_ph[1], self.comp_inc[1]);
            let comp = sin_turns(self.comp_ph[0]) + 0.4 * sin_turns(self.comp_ph[1]);
            let w = self.rng.bi();
            let hay_fan = self.hay[0].bp(w, &hay_c[0]) * HAY_FAN;
            let hay_comp = (self.hay[1].bp(w, &hay_c[1]) + 0.4 * self.hay[2].bp(w, &hay_c[2])) * HAY_COMP;
            let whine = (fan + hay_fan) * g_fan + (comp + hay_comp) * g_comp + bz * g_buzz;

            // ---- roar: turbulent bands (shared modulation, decorrelated noise per side)
            let m0 = 1.0 + 0.30 * self.roar_w[0].step(&mut self.rng, 6.0, sr);
            let m1 = 1.0 + 0.25 * self.roar_w[1].step(&mut self.rng, 11.0, sr);
            let m2 = 1.0 + 0.20 * self.roar_w[2].step(&mut self.rng, 19.0, sr);
            let flick = 1.0 + 0.45 * self.ab_w[0].step(&mut self.rng, 13.0, sr) + 0.25 * self.ab_w[1].step(&mut self.rng, 29.0, sr);
            let mut side = [0.0f32; 2];
            for (ch, out) in side.iter_mut().enumerate() {
                let pk = self.pink[ch].next(self.rng.bi());
                let r = &mut self.roar[ch];
                let roar = r[0].bp(pk, &roar_c[0]) * m0 + r[1].bp(pk, &roar_c[1]) * 0.9 * m1 + r[2].bp(pk, &roar_c[2]) * roar_hi * m2;
                let lo = self.ab_lo[ch][0].lp(pk, &ab_lo_c);
                let lo = self.ab_lo[ch][1].lp(lo, &ab_lo_c);
                let abr = lo * 1.6 * flick + self.ab_mid[ch].bp(pk, &ab_mid_c) * 1.3 * (0.75 + 0.25 * flick);
                *out = roar * g_roar + abr * g_ab;
            }

            // ---- afterburner crackle: sparse impulses ringing one of three resonators
            if self.rng.chance(crk_rate) {
                let f = self.rng.f();
                self.crk_amp = 0.15 + 0.85 * f * f * f;
                self.crk_env = 1.0;
                self.crk_sel = (self.rng.next_u32() % 3) as usize;
                let pan = self.rng.bi() * 0.4;
                self.crk_pan = (1.0 - pan.max(0.0), 1.0 + pan.min(0.0));
            }
            let mut crk = 0.0;
            if self.crk_env > 1e-4 || g_crk > 1e-5 {
                let exc = self.crk_env * self.crk_amp;
                self.crk_env = flush(self.crk_env * crk_dec);
                let snap = exc - self.crk_hp.lp(exc, crk_hp_a);
                for (j, res) in self.crk_res.iter_mut().enumerate() {
                    let input = if j == self.crk_sel { exc } else { 0.0 };
                    crk += res.process(input, &crk_c[j]).bp;
                }
                crk = (snap * 2.0 + crk * 0.2) * g_crk;
            }

            let lk = self.leak.bp(whine, &leak_c) * g_leak;
            let whine = whine * g_wmix;
            bus.ext_l[i] += whine + side[0] + crk * self.crk_pan.0;
            bus.ext_r[i] += whine + side[1] + crk * self.crk_pan.1;
            bus.dry_l[i] += lk;
            bus.dry_r[i] += lk;
            bus.rev_l[i] += side[0] * rev_send;
            bus.rev_r[i] += side[1] * rev_send;
        }
    }
}
