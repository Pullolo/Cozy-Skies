//! Airflow voice: wind noise rising with dynamic pressure (brighter with speed), turbulence
//! from the airbrake and the gear in the airflow, buffet rumble and thumps near the stall,
//! and in the cockpit a canopy hiss plus the quiet air-conditioning (ECS) hiss.
use super::dsp::*;
use super::{Bus, JetParams, Mix};

pub struct AirVoice {
    sr: f32,
    rng: Rng,
    // control state
    wind: f32,
    bright: f32,
    buffet: f32,
    drag: f32,
    // wind (stereo)
    pink: [Pink; 2],
    lo: [Svf; 2],
    hi: [Svf; 2],
    hiss: [[Svf; 2]; 2],
    gust: [Wander; 2],
    // drag turbulence (airbrake / gear)
    drag_f: [Svf; 2],
    drag_w: Wander,
    // ECS
    ecs: Svf,
    ecs_pink: Pink,
    // buffet
    buf_lp: [Svf; 2],
    th_env: f32,
    th_ph: f32,
    th_inc: f32,
    th_amp: f32,
    // gains
    g_wind_ext: Smooth,
    g_wind_dry: Smooth,
    g_hiss: Smooth,
    g_drag: Smooth,
    g_ecs: Smooth,
    g_buf_ext: Smooth,
    g_buf_dry: Smooth,
}

impl AirVoice {
    pub fn new(sr: f32, seed: u32) -> AirVoice {
        AirVoice {
            sr,
            rng: Rng::new(seed),
            wind: 0.0,
            bright: 0.0,
            buffet: 0.0,
            drag: 0.0,
            pink: [Pink::default(); 2],
            lo: [Svf::default(); 2],
            hi: [Svf::default(); 2],
            hiss: [[Svf::default(); 2]; 2],
            gust: [Wander::default(); 2],
            drag_f: [Svf::default(); 2],
            drag_w: Wander::default(),
            ecs: Svf::default(),
            ecs_pink: Pink::default(),
            buf_lp: [Svf::default(); 2],
            th_env: 0.0,
            th_ph: 0.0,
            th_inc: 0.0,
            th_amp: 0.0,
            g_wind_ext: Smooth::default(),
            g_wind_dry: Smooth::default(),
            g_hiss: Smooth::default(),
            g_drag: Smooth::default(),
            g_ecs: Smooth::default(),
            g_buf_ext: Smooth::default(),
            g_buf_dry: Smooth::default(),
        }
    }

    pub fn snap(&mut self, p: &JetParams) {
        self.wind = p.wind;
        self.bright = smoothstep(30.0, 340.0, p.tas);
    }

    pub fn render(&mut self, n: usize, p: &JetParams, mix: &Mix, bus: &mut Bus) {
        let sr = self.sr;
        let kr = sr / n as f32;
        let a = tau_coef(0.06, kr);
        self.wind += (p.wind.clamp(0.0, 2.5) - self.wind) * a;
        self.bright += (smoothstep(30.0, 340.0, p.tas) - self.bright) * a;
        self.buffet += (clamp01(p.buffet) - self.buffet) * tau_coef(0.05, kr);
        let drag_t = self.wind.min(1.6) * (0.65 * clamp01(p.airbrake) + 0.3 * clamp01(p.gear) * p.airborne);
        self.drag += (drag_t - self.drag) * a;
        let (w, b, buf) = (self.wind, self.bright, self.buffet);

        let lo_c = SvfCoef::new(170.0 + 520.0 * b, 0.6, sr);
        let hi_c = SvfCoef::new(1100.0 + 3200.0 * b, 0.7, sr);
        let hiss_c = SvfCoef::new(5200.0 + 1500.0 * b, 0.6, sr);
        let drag_c = SvfCoef::new(150.0 + 120.0 * b, 0.8, sr);
        let ecs_c = SvfCoef::new(1900.0, 0.45, sr);
        let buf_c = SvfCoef::new(60.0, 0.7, sr);
        let hi_amt = 0.55 * (0.3 + 0.7 * b);

        // the wind is the cockpit's loudest sound at speed; outside it is the airframe noise
        let level = w.powf(1.1) * 0.11;
        let g_wind_ext_t = level * (1.0 - mix.ck) * 0.55 * mix.dist_gain;
        let g_wind_dry_t = level * mix.ck * 2.4;
        let g_hiss_t = mix.ck * w.powf(0.9) * 0.05;
        let g_drag_t = self.drag * 0.20 * mix.gain(0.6, 1.0);
        let g_ecs_t = mix.ck * 0.010 * (p.running > 0.5) as u8 as f32;
        let g_buf_ext_t = buf * (1.0 - mix.ck) * 0.18 * mix.dist_gain;
        let g_buf_dry_t = buf * mix.ck * 0.45;
        // buffet thumps
        let th_rate = if buf > 0.02 { (4.0 + 22.0 * buf) / sr } else { 0.0 };
        let th_dec = decay_coef(0.05, sr);

        let ga = tau_coef(0.04, sr);
        for i in 0..n {
            let g_we = self.g_wind_ext.step(g_wind_ext_t, ga);
            let g_wd = self.g_wind_dry.step(g_wind_dry_t, ga);
            let g_hiss = self.g_hiss.step(g_hiss_t, ga);
            let g_drag = self.g_drag.step(g_drag_t, ga);
            let g_ecs = self.g_ecs.step(g_ecs_t, ga);
            let g_be = self.g_buf_ext.step(g_buf_ext_t, ga);
            let g_bd = self.g_buf_dry.step(g_buf_dry_t, ga);
            let gust = 1.0 + 0.16 * self.gust[0].step(&mut self.rng, 0.6, sr) + 0.07 * self.gust[1].step(&mut self.rng, 3.1, sr);
            let dm = 1.0 + 0.35 * self.drag_w.step(&mut self.rng, 9.0, sr);

            // buffet thump: a decaying low sine with a random pitch
            if self.rng.chance(th_rate) {
                let f = self.rng.range(26.0, 58.0);
                self.th_inc = f / sr;
                self.th_amp = (0.4 + 0.6 * self.rng.f()) * (0.5 + 0.5 * buf);
                self.th_env = 1.0;
                self.th_ph = 0.0;
            }
            let mut thump = 0.0;
            if self.th_env > 1e-4 {
                advance(&mut self.th_ph, self.th_inc);
                thump = sin_turns(self.th_ph) * self.th_env * self.th_amp;
                self.th_env = flush(self.th_env * th_dec);
            }

            let mut out = [0.0f32; 2];
            let mut dry = [0.0f32; 2];
            for ch in 0..2 {
                let white = self.rng.bi();
                let pk = self.pink[ch].next(white);
                let wind = (self.lo[ch].bp(pk, &lo_c) + self.hi[ch].bp(pk, &hi_c) * hi_amt) * gust;
                let h = self.hiss[ch][0].hp(white, &hiss_c);
                let h = self.hiss[ch][1].hp(h, &hiss_c);
                let drag = self.drag_f[ch].bp(pk, &drag_c) * dm;
                let rumble = self.buf_lp[ch].lp(white, &buf_c) * 3.0;
                let buffet = rumble + thump * 1.6;
                out[ch] = wind * g_we + drag * g_drag + buffet * g_be;
                dry[ch] = wind * g_wd + h * g_hiss + buffet * g_bd;
            }
            let ecs = self.ecs.bp(self.ecs_pink.next(self.rng.bi()), &ecs_c) * g_ecs;
            bus.ext_l[i] += out[0];
            bus.ext_r[i] += out[1];
            bus.dry_l[i] += dry[0] + ecs;
            bus.dry_r[i] += dry[1] + ecs;
        }
    }
}
