//! Cockpit warnings through a small "speaker" band-pass: the stall warning (a soft slow
//! pre-stall pulse that turns into a fast ~900 Hz beeping above ~0.5), an over-G warble and,
//! while greying out, the pilot's heartbeat. Gates are smoothed so beeps never click.
use super::dsp::*;
use super::{Bus, JetParams, Mix};

pub struct WarnVoice {
    sr: f32,
    stall: f32,
    over_g: f32,
    grey: f32,
    // stall beeper
    st_gate_ph: f32,
    st_gate: f32,
    st_ph: f32,
    st_freq: f32,
    // over-G warble
    og_gate_ph: f32,
    og_mix: f32,
    og_ph: f32,
    speaker: [Svf; 2],
    // heartbeat
    hb_ph: f32,
    hb_env: f32,
    hb_tone: f32,
    hb_lp: Svf,
    g_st: Smooth,
    g_og: Smooth,
    g_hb: Smooth,
}

impl WarnVoice {
    pub fn new(sr: f32) -> WarnVoice {
        WarnVoice {
            sr,
            stall: 0.0,
            over_g: 0.0,
            grey: 0.0,
            st_gate_ph: 0.0,
            st_gate: 0.0,
            st_ph: 0.0,
            st_freq: 750.0,
            og_gate_ph: 0.0,
            og_mix: 0.0,
            og_ph: 0.0,
            speaker: [Svf::default(); 2],
            hb_ph: 0.0,
            hb_env: 0.0,
            hb_tone: 0.0,
            hb_lp: Svf::default(),
            g_st: Smooth::default(),
            g_og: Smooth::default(),
            g_hb: Smooth::default(),
        }
    }

    pub fn render(&mut self, n: usize, p: &JetParams, mix: &Mix, bus: &mut Bus) {
        let sr = self.sr;
        let kr = sr / n as f32;
        let a = tau_coef(0.05, kr);
        self.stall += (clamp01(p.stall_warning) - self.stall) * a;
        self.over_g += (clamp01(p.over_g) - self.over_g) * a;
        self.grey += (clamp01(p.grey) - self.grey) * tau_coef(0.2, kr);
        let s = self.stall;
        // warnings are loudest in the cockpit but stay audible outside (gameplay feedback)
        let wmix = lerp(0.55, 1.0, mix.ck);
        let pre = 0.3 * smoothstep(0.18, 0.45, s);
        let full = smoothstep(0.45, 0.6, s);
        let g_st_t = 0.075 * pre.max(full) * wmix;
        if g_st_t < 1e-4 && self.g_st.v < 1e-4 {
            // start the next warning with a beep, not a gap
            self.st_gate_ph = 0.0;
        }
        let st_rate = lerp(3.5, 9.0, smoothstep(0.35, 0.65, s));
        let st_freq_t = lerp(720.0, 920.0, smoothstep(0.3, 0.6, s));
        let g_og_t = 0.06 * self.over_g * wmix;
        if g_og_t < 1e-4 && self.g_og.v < 1e-4 {
            self.og_gate_ph = 0.0;
        }
        let g_hb_t = 0.35 * smoothstep(0.3, 0.85, self.grey);
        let hb_rate = lerp(1.5, 2.2, self.grey) / sr;
        let speaker_c = SvfCoef::new(1500.0, 0.6, sr);
        let hb_c = SvfCoef::new(90.0, 0.7, sr);
        let gate_a = tau_coef(0.004, sr);
        let ga = tau_coef(0.03, sr);
        let hb_dec = decay_coef(0.06, sr);
        for i in 0..n {
            let g_st = self.g_st.step(g_st_t, ga);
            let g_og = self.g_og.step(g_og_t, ga);
            let g_hb = self.g_hb.step(g_hb_t, ga);
            let mut spk = 0.0;
            if g_st > 1e-5 {
                advance(&mut self.st_gate_ph, st_rate / sr);
                let gate_t = if self.st_gate_ph < 0.5 { 1.0 } else { 0.0 };
                self.st_gate += (gate_t - self.st_gate) * gate_a;
                self.st_freq += (st_freq_t - self.st_freq) * 0.001;
                advance(&mut self.st_ph, self.st_freq / sr);
                let ph = self.st_ph;
                // soft square: odd harmonics
                let tone = sin_turns(ph) + 0.3 * sin_turns(3.0 * ph) + 0.12 * sin_turns(5.0 * ph);
                spk += tone * self.st_gate * g_st;
            } else {
                self.st_gate = 0.0;
            }
            if g_og > 1e-5 {
                // two-tone warble
                advance(&mut self.og_gate_ph, 4.0 / sr);
                let hi_t = if self.og_gate_ph < 0.5 { 1.0 } else { 0.0 };
                self.og_mix += (hi_t - self.og_mix) * gate_a;
                let f = lerp(980.0, 1320.0, self.og_mix);
                advance(&mut self.og_ph, f / sr);
                spk += (sin_turns(self.og_ph) + 0.2 * sin_turns(3.0 * self.og_ph)) * g_og;
            }
            let mut hb = 0.0;
            if g_hb > 1e-5 || self.hb_env > 1e-4 {
                // lub-dub: two soft low thumps per beat
                let prev = self.hb_ph;
                advance(&mut self.hb_ph, hb_rate);
                let wrapped = self.hb_ph < prev;
                if wrapped || (prev < 0.28 && self.hb_ph >= 0.28) {
                    self.hb_env = if wrapped { 1.0 } else { 0.7 };
                    self.hb_tone = 0.0;
                }
                advance(&mut self.hb_tone, 52.0 / sr);
                let x = sin_turns(self.hb_tone) * self.hb_env;
                self.hb_env = flush(self.hb_env * hb_dec);
                hb = self.hb_lp.lp(x, &hb_c) * g_hb;
            }
            let l = self.speaker[0].bp(spk, &speaker_c);
            let r = self.speaker[1].bp(spk, &speaker_c);
            // a little of the raw tone keeps the speaker from sounding too thin
            bus.dry_l[i] += (l * 0.8 + spk * 0.35) + hb;
            bus.dry_r[i] += (r * 0.8 + spk * 0.35) + hb;
        }
    }
}
