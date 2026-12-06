//! Ground voice: wheels rolling (paved: tyre hum, low rumble and the rhythmic thump of the
//! concrete slab joints, nose wheel first; grass / rock: random bumps, a heavier rumble and
//! swishing), tyre screech while skidding (scuffing off the pavement), the hydraulic gear
//! motor and the metallic grind of the airframe scraping the ground.
use super::dsp::*;
use super::{Bus, JetParams, Mix};

/// Concrete slab length (m) and nose-to-main wheel distance (m)
const SLAB: f32 = 6.0;
const WHEELBASE: f32 = 5.0;

pub struct GroundVoice {
    sr: f32,
    rng: Rng,
    // control state
    speed: f32,
    load: f32,
    rough: f32,
    skid: f32,
    motor: f32,
    scrape: f32,
    // rolling
    pink: Pink,
    hum: Svf,
    rumble: [Svf; 2],
    swish: Svf,
    swish_w: Wander,
    joint_ph: f32,
    main_due: f32,
    // thumps (joints and bumps): decaying low sine + a short click
    th_env: f32,
    th_ph: f32,
    th_inc: f32,
    th_amp: f32,
    click_env: f32,
    click: Svf,
    // screech
    sq_ph: f32,
    sq_vib: f32,
    sq_w: Wander,
    sq_rough: OnePole,
    sq_f: Svf,
    scuff: Svf,
    // gear motor
    mot_ph: f32,
    mot_w: Wander,
    mot_hiss: Svf,
    // scrape
    scr_f: [Svf; 3],
    scr_lo: Svf,
    spark: f32,
    // gains
    g_hum: Smooth,
    g_rumble: Smooth,
    g_swish: Smooth,
    g_thump: Smooth,
    g_sq: Smooth,
    g_scuff: Smooth,
    g_mot: Smooth,
    g_scr: Smooth,
}

impl GroundVoice {
    pub fn new(sr: f32, seed: u32) -> GroundVoice {
        GroundVoice {
            sr,
            rng: Rng::new(seed),
            speed: 0.0,
            load: 0.0,
            rough: 0.0,
            skid: 0.0,
            motor: 0.0,
            scrape: 0.0,
            pink: Pink::default(),
            hum: Svf::default(),
            rumble: [Svf::default(); 2],
            swish: Svf::default(),
            swish_w: Wander::default(),
            joint_ph: 0.0,
            main_due: -1.0,
            th_env: 0.0,
            th_ph: 0.0,
            th_inc: 0.0,
            th_amp: 0.0,
            click_env: 0.0,
            click: Svf::default(),
            sq_ph: 0.0,
            sq_vib: 0.0,
            sq_w: Wander::default(),
            sq_rough: OnePole::default(),
            sq_f: Svf::default(),
            scuff: Svf::default(),
            mot_ph: 0.0,
            mot_w: Wander::default(),
            mot_hiss: Svf::default(),
            scr_f: [Svf::default(); 3],
            scr_lo: Svf::default(),
            spark: 0.0,
            g_hum: Smooth::default(),
            g_rumble: Smooth::default(),
            g_swish: Smooth::default(),
            g_thump: Smooth::default(),
            g_sq: Smooth::default(),
            g_scuff: Smooth::default(),
            g_mot: Smooth::default(),
            g_scr: Smooth::default(),
        }
    }

    pub fn snap(&mut self, p: &JetParams) {
        self.speed = p.roll_speed;
        self.load = p.load;
        self.rough = p.rough;
    }

    fn thump(&mut self, amp: f32, f: f32) {
        self.th_amp = amp;
        self.th_inc = f / self.sr;
        self.th_env = 1.0;
        self.th_ph = 0.0;
        self.click_env = self.click_env.max(amp * 0.6);
    }

    pub fn render(&mut self, n: usize, p: &JetParams, mix: &Mix, bus: &mut Bus) {
        let sr = self.sr;
        let kr = sr / n as f32;
        let bs = n as f32 / sr;
        let a = tau_coef(0.04, kr);
        self.speed += (p.roll_speed.max(0.0) - self.speed) * a;
        self.load += (p.load.clamp(0.0, 1.5) - self.load) * tau_coef(0.03, kr);
        self.rough += (clamp01(p.rough) - self.rough) * tau_coef(0.1, kr);
        self.skid += (clamp01(p.skid) - self.skid) * tau_coef(0.02, kr);
        let mot_tau = if p.gear_motor > self.motor { 0.08 } else { 0.2 };
        self.motor += (clamp01(p.gear_motor) - self.motor) * tau_coef(mot_tau, kr);
        let scr_tau = if p.scrape > self.scrape { 0.01 } else { 0.12 };
        self.scrape += (clamp01(p.scrape) - self.scrape) * tau_coef(scr_tau, kr);
        let (v, ld, rough) = (self.speed, self.load.min(1.0), self.rough);
        let on = smoothstep(0.02, 0.15, self.load);
        let paved = 1.0 - rough;
        let dop = mix.doppler;
        let sp = smoothstep(0.0, 75.0, v);

        // ---- rolling ----
        let roll = on * smoothstep(0.3, 4.0, v);
        let hum_c = SvfCoef::new((110.0 + 4.5 * v) * dop, 0.9, sr);
        let rumble_c = SvfCoef::new((55.0 + 40.0 * sp + 30.0 * rough) * dop, 0.7, sr);
        let swish_c = SvfCoef::new(3000.0 * dop, 0.5, sr);
        let g_hum_t = roll * ld.sqrt() * paved * 0.16 * sp.powf(0.7) * mix.gain(1.0, 0.7);
        let g_rumble_t = roll * ld.sqrt() * (0.10 + 0.25 * sp) * (1.0 + 1.6 * rough) * mix.gain(1.0, 1.1);
        let g_swish_t = roll * rough * 0.05 * sp.sqrt() * mix.gain(1.0, 0.25);
        let g_thump_t = roll * ld.sqrt() * mix.gain(0.9, 1.3);
        // slab joints (paved): nose wheel, then the mains a wheelbase later
        if v > 0.3 && on > 0.5 {
            let joint_amp = paved * 0.5 * smoothstep(0.5, 12.0, v) * (1.0 - 0.55 * smoothstep(35.0, 85.0, v));
            self.joint_ph += v / SLAB * bs;
            if self.joint_ph >= 1.0 {
                self.joint_ph -= 1.0;
                if joint_amp > 0.01 {
                    let f = self.rng.range(55.0, 70.0);
                    self.thump(joint_amp * 0.45, f);
                    self.main_due = WHEELBASE / v.max(0.5);
                }
            }
            if self.main_due >= 0.0 {
                self.main_due -= bs;
                if self.main_due < 0.0 && joint_amp > 0.01 {
                    let f = self.rng.range(42.0, 55.0);
                    self.thump(joint_amp, f);
                }
            }
            // rough ground: random bumps
            let bump_rate = rough * (2.0 + 0.6 * v) * bs;
            if self.rng.chance(bump_rate) {
                let r = self.rng.f();
                let f = self.rng.range(28.0, 60.0);
                self.thump(rough * (0.2 + 0.8 * r * r) * (0.4 + 0.6 * sp), f);
            }
        }
        let th_dec = decay_coef(0.035, sr);
        let click_dec = decay_coef(0.004, sr);
        let click_c = SvfCoef::new(850.0 * dop, 1.2, sr);

        // ---- screech (paved) / scuffing (rough) ----
        let slide = smoothstep(0.04, 0.8, self.skid) * on * smoothstep(1.0, 8.0, v);
        let sq_freq = (690.0 + 1.6 * v.min(90.0)) * dop;
        let sq_c = SvfCoef::new(sq_freq * 1.7, 1.4, sr);
        let scuff_c = SvfCoef::new(800.0 * dop, 0.8, sr);
        let g_sq_t = slide * paved * 0.14 * mix.gain(1.0, 0.5);
        let g_scuff_t = slide * rough * 0.18 * mix.gain(1.0, 0.6);

        // ---- gear motor: hydraulic pump whine (slightly higher pitch going up) ----
        let mot_f = if p.gear_down { 370.0 } else { 410.0 };
        let mot_c = SvfCoef::new(1400.0, 2.0, sr);
        let g_mot_t = self.motor * 0.05 * mix.gain(0.45, 1.0);

        // ---- scrape ----
        let scr = self.scrape;
        let scr_c = [SvfCoef::new(1180.0 * dop, 14.0, sr), SvfCoef::new(2710.0 * dop, 18.0, sr), SvfCoef::new(4330.0 * dop, 20.0, sr)];
        let scr_lo_c = SvfCoef::new(420.0 * dop, 0.8, sr);
        let g_scr_t = scr * 0.35 * mix.gain(1.0, 0.8);
        let spark_rate = 450.0 * scr / sr;
        let spark_dec = decay_coef(0.0025, sr);

        let ga = tau_coef(0.03, sr);
        for i in 0..n {
            let g_hum = self.g_hum.step(g_hum_t, ga);
            let g_rumble = self.g_rumble.step(g_rumble_t, ga);
            let g_swish = self.g_swish.step(g_swish_t, ga);
            let g_thump = self.g_thump.step(g_thump_t, ga);
            let g_sq = self.g_sq.step(g_sq_t, ga);
            let g_scuff = self.g_scuff.step(g_scuff_t, ga);
            let g_mot = self.g_mot.step(g_mot_t, ga);
            let g_scr = self.g_scr.step(g_scr_t, ga);
            let white = self.rng.bi();
            let pk = self.pink.next(white);
            let mut y = 0.0;
            if g_hum + g_rumble + g_swish > 1e-6 {
                let r = self.rumble[0].lp(pk, &rumble_c);
                let r = self.rumble[1].lp(r, &rumble_c);
                y += self.hum.bp(pk, &hum_c) * g_hum + r * 2.2 * g_rumble;
                let sw = 0.6 + 0.4 * self.swish_w.step(&mut self.rng, 4.0, sr);
                y += self.swish.bp(white, &swish_c) * sw * g_swish;
            }
            if self.th_env > 1e-4 || self.click_env > 1e-4 {
                advance(&mut self.th_ph, self.th_inc * dop);
                let th = sin_turns(self.th_ph) * self.th_env * self.th_amp;
                let cl = self.click.bp(white, &click_c) * self.click_env;
                y += (th + cl * 0.5) * g_thump;
                self.th_env = flush(self.th_env * th_dec);
                self.click_env = flush(self.click_env * click_dec);
            }
            if g_sq > 1e-5 {
                advance(&mut self.sq_vib, 6.5 / sr);
                let wob = self.sq_w.step(&mut self.rng, 5.0, sr);
                let f = sq_freq * (1.0 + 0.012 * sin_turns(self.sq_vib) + 0.03 * wob);
                advance(&mut self.sq_ph, f / sr);
                let tone = sin_turns(self.sq_ph) + 0.28 * sin_turns(2.0 * self.sq_ph) + 0.1 * sin_turns(3.0 * self.sq_ph);
                let rough_am = 0.75 + 0.5 * self.sq_rough.lp(white, 0.02);
                y += (tone * rough_am + self.sq_f.bp(white, &sq_c) * 0.5) * g_sq;
            }
            if g_scuff > 1e-5 {
                y += self.scuff.bp(pk, &scuff_c) * g_scuff;
            }
            if g_mot > 1e-5 {
                let sag = 1.0 + 0.02 * self.mot_w.step(&mut self.rng, 1.5, sr);
                advance(&mut self.mot_ph, mot_f * sag / sr);
                let ph = self.mot_ph;
                let tone = sin_turns(ph) + 0.45 * sin_turns(2.0 * ph) + 0.25 * sin_turns(3.0 * ph) + 0.12 * sin_turns(5.0 * ph);
                y += (tone + self.mot_hiss.bp(white, &mot_c) * 1.2) * g_mot;
            }
            if g_scr > 1e-5 || self.spark > 1e-4 {
                if self.rng.chance(spark_rate) {
                    self.spark = self.spark.max(self.rng.range(0.4, 1.0));
                }
                let ex = white * (0.35 + self.spark);
                // un-normalised band-pass (peak gain = Q): narrow ringing modes need the resonance gain
                let metal = (self.scr_f[0].process(ex, &scr_c[0]).bp + 0.7 * self.scr_f[1].process(ex, &scr_c[1]).bp + 0.4 * self.scr_f[2].process(ex, &scr_c[2]).bp) * 0.3;
                y += (metal * 1.15 + self.scr_lo.bp(pk, &scr_lo_c) * 0.45) * g_scr;
                self.spark = flush(self.spark * spark_dec);
            }
            bus.ext_l[i] += y;
            bus.ext_r[i] += y;
        }
    }
}
