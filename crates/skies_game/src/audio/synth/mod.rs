//! The jet synthesizer: turbofan, afterburner, air, ground, warnings and one-shot effects,
//! mixed through a listener model (cockpit / outside with distance, air absorption and
//! doppler, G-LOC muffling, pause fade) into a limited stereo master.
//!
//! Pure std, no game types and no audio backend: the real-time callback and the offline
//! renderer (tests) drive exactly the same code. The synth is driven by plain `Copy` `Cmd`s
//! and pulled with `render_block`; nothing allocates after `Synth::new`.
pub mod air;
pub mod dsp;
pub mod ground;
pub mod jet;
pub mod reverb;
pub mod shots;
pub mod warn;

use air::AirVoice;
use dsp::*;
use ground::GroundVoice;
use jet::JetVoice;
use reverb::Reverb;
use shots::ShotPool;
use warn::WarnVoice;

/// Internal processing block (frames)
pub const BLOCK: usize = 64;

/// Everything continuous the synth needs, in sound terms (see `bridge.rs` for how the
/// aircraft state maps onto it). Sent once per game frame.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct JetParams {
    // ---------------------------------------------------------------- engine
    /// Power setting from the spool: 0 = idle .. 1 = full dry power
    pub power: f32,
    /// Fan (low-pressure spool) speed fraction 0..1
    pub n1: f32,
    /// Core (high-pressure spool) speed fraction (~0.62 idle .. 1)
    pub n2: f32,
    /// Dry thrust fraction 0..1 (jet roar level)
    pub thrust: f32,
    /// Afterburner stage 0..1
    pub ab: f32,
    /// 1 = engine running, 0 = dead (crashed)
    pub running: f32,
    // ---------------------------------------------------------------- air
    /// Normalised dynamic pressure (~1 at 250 m/s near sea level)
    pub wind: f32,
    /// True airspeed (m/s)
    pub tas: f32,
    /// Airframe buffet 0..1
    pub buffet: f32,
    /// Airbrake 0..1 and gear 0 (up) .. 1 (down): extra turbulence in the airflow
    pub airbrake: f32,
    pub gear: f32,
    /// 1 when no wheel touches the ground
    pub airborne: f32,
    // ---------------------------------------------------------------- warnings / pilot
    /// Stall warning 0..1 (horn above ~0.5)
    pub stall_warning: f32,
    /// Over-G warning 0..1
    pub over_g: f32,
    /// G-LOC grey-out 0..1
    pub grey: f32,
    // ---------------------------------------------------------------- ground
    /// Wheel rolling speed (m/s) of the wheels on the ground
    pub roll_speed: f32,
    /// Weight on the wheels as a fraction of the aircraft weight
    pub load: f32,
    /// Fraction of the touching wheels on rough ground (grass / rock)
    pub rough: f32,
    /// Tyre sliding 0..1 (paved: screech, rough: scuffing)
    pub skid: f32,
    /// Gear actuators running: 0 off .. 1 on
    pub gear_motor: f32,
    /// Gear travelling down (else up)
    pub gear_down: bool,
    /// Airframe scraping the ground 0..1
    pub scrape: f32,
    // ---------------------------------------------------------------- listener
    /// Camera inside the cockpit
    pub cockpit: bool,
    /// Camera distance (m)
    pub distance: f32,
    /// Pitch factor of the exterior sound (1 = none)
    pub doppler: f32,
    /// -1 = behind the aircraft (roar) .. 1 = ahead of it (whine)
    pub aspect: f32,
    pub paused: bool,
}

impl Default for JetParams {
    fn default() -> Self {
        JetParams {
            power: 0.0,
            n1: 0.22,
            n2: 0.62,
            thrust: 0.05,
            ab: 0.0,
            running: 1.0,
            wind: 0.0,
            tas: 0.0,
            buffet: 0.0,
            airbrake: 0.0,
            gear: 1.0,
            airborne: 0.0,
            stall_warning: 0.0,
            over_g: 0.0,
            grey: 0.0,
            roll_speed: 0.0,
            load: 1.0,
            rough: 0.0,
            skid: 0.0,
            gear_motor: 0.0,
            gear_down: true,
            scrape: 0.0,
            cockpit: false,
            distance: 20.0,
            doppler: 1.0,
            aspect: 0.0,
            paused: false,
        }
    }
}

impl JetParams {
    /// Replace non-finite values (a simulation that blew up) with safe defaults, so one bad
    /// frame can't poison the filters
    pub fn sanitized(mut self) -> JetParams {
        let d = JetParams::default();
        let fin = |x: f32, def: f32| if x.is_finite() { x } else { def };
        self.power = fin(self.power, d.power);
        self.n1 = fin(self.n1, d.n1);
        self.n2 = fin(self.n2, d.n2);
        self.thrust = fin(self.thrust, d.thrust);
        self.ab = fin(self.ab, d.ab);
        self.running = fin(self.running, d.running);
        self.wind = fin(self.wind, d.wind);
        self.tas = fin(self.tas, d.tas);
        self.buffet = fin(self.buffet, d.buffet);
        self.airbrake = fin(self.airbrake, d.airbrake);
        self.gear = fin(self.gear, d.gear);
        self.airborne = fin(self.airborne, d.airborne);
        self.stall_warning = fin(self.stall_warning, d.stall_warning);
        self.over_g = fin(self.over_g, d.over_g);
        self.grey = fin(self.grey, d.grey);
        self.roll_speed = fin(self.roll_speed, d.roll_speed);
        self.load = fin(self.load, d.load);
        self.rough = fin(self.rough, d.rough);
        self.skid = fin(self.skid, d.skid);
        self.gear_motor = fin(self.gear_motor, d.gear_motor);
        self.scrape = fin(self.scrape, d.scrape);
        self.distance = fin(self.distance, d.distance);
        self.doppler = fin(self.doppler, d.doppler);
        self.aspect = fin(self.aspect, d.aspect);
        self
    }
}

/// One-shot effects
#[derive(Clone, Copy, Debug, PartialEq)]
pub enum ShotKind {
    /// A wheel touching down: tyre chirp (+ strut thunk when hard). sink / horizontal speed m/s
    Touchdown { sink: f32, speed: f32, nose: bool },
    /// Gear uplock released / door opening as the gear starts moving
    GearUnlock { down: bool },
    /// Gear reached its lock
    GearLock { down: bool },
    /// Afterburner light-off "whoomp"
    AbLight,
    /// Impact boom; speed m/s
    Crash { speed: f32 },
    /// Sonic boom as the aircraft goes through Mach 1: the N-wave's double crack
    SonicBoom,
}

#[derive(Clone, Copy, Debug, PartialEq)]
pub enum Cmd {
    Frame(JetParams),
    Shot(ShotKind),
    /// Fade everything out (before the stream stops)
    Shutdown,
}

/// Listener / mix state shared with the voices for one block
#[derive(Clone, Copy, Debug, Default)]
pub struct Mix {
    /// Cockpit crossfade 0 = outside .. 1 = inside
    pub ck: f32,
    /// Outside distance attenuation
    pub dist_gain: f32,
    /// Exterior pitch factor
    pub doppler: f32,
    /// -1 behind .. 1 ahead
    pub aspect: f32,
}

impl Mix {
    /// Gain of a source that is `outside` loud outside (before distance) and `inside` loud
    /// in the cockpit
    #[inline]
    pub fn gain(&self, outside: f32, inside: f32) -> f32 {
        lerp(outside * self.dist_gain, inside, self.ck)
    }
}

/// Output buses of one block. `ext` = exterior sound (muffled by the cockpit or by air
/// absorption with distance), `dry` = cockpit / pilot sounds, `rev` = reverb send.
pub struct Bus {
    pub ext_l: [f32; BLOCK],
    pub ext_r: [f32; BLOCK],
    pub dry_l: [f32; BLOCK],
    pub dry_r: [f32; BLOCK],
    pub rev_l: [f32; BLOCK],
    pub rev_r: [f32; BLOCK],
}

impl Bus {
    fn new() -> Bus {
        Bus { ext_l: [0.0; BLOCK], ext_r: [0.0; BLOCK], dry_l: [0.0; BLOCK], dry_r: [0.0; BLOCK], rev_l: [0.0; BLOCK], rev_r: [0.0; BLOCK] }
    }
    fn clear(&mut self, n: usize) {
        for b in [&mut self.ext_l, &mut self.ext_r, &mut self.dry_l, &mut self.dry_r, &mut self.rev_l, &mut self.rev_r] {
            b[..n].fill(0.0);
        }
    }
}

/// Layer mask bits (tests / debugging: solo one part of the sound)
pub const L_JET: u32 = 1;
pub const L_AIR: u32 = 2;
pub const L_GROUND: u32 = 4;
pub const L_WARN: u32 = 8;
pub const L_SHOTS: u32 = 16;
pub const L_ALL: u32 = 31;

/// Speed of sound for the outside distance model (m/s)
pub const SPEED_OF_SOUND: f32 = 340.0;
/// Below this camera distance (m) the outside sound is at full level
const REF_DIST: f32 = 25.0;
/// Cockpit wall lowpass (Hz)
const COCKPIT_FC: f32 = 1100.0;

pub struct Synth {
    pub sr: f32,
    jet: JetVoice,
    air: AirVoice,
    ground: GroundVoice,
    warn: WarnVoice,
    shots: ShotPool,
    reverb: Reverb,
    p: JetParams,
    have_params: bool,
    /// Samples since the last Frame and the estimated update interval (samples)
    age: u64,
    interval: f32,
    // smoothed listener state (per block)
    ck: f32,
    dist: f32,
    dop: f32,
    aspect: f32,
    grey: f32,
    fade: f32,
    shutdown: bool,
    // exterior bus filter (12 dB SVF + 6 dB one-pole) and G-LOC master filter
    ext_svf: [Svf; 2],
    ext_op: [OnePole; 2],
    ext_fc: f32,
    grey_svf: [Svf; 2],
    master_gain: Smooth,
    /// Master high-pass: sub-sonic rumble only eats limiter headroom
    hp: [Svf; 2],
    hp_c: SvfCoef,
    lim_env: f32,
    bus: Bus,
    pub out_l: [f32; BLOCK],
    pub out_r: [f32; BLOCK],
    /// Peak of the master bus before the limiter (diagnostics / tests)
    pub pre_peak: f32,
    /// Samples rendered and samples with the limiter pulling more than 1 dB (diagnostics)
    pub samples: u64,
    pub limited: u64,
    /// Which layers render (`L_*` bits)
    pub layers: u32,
}

impl Synth {
    pub fn new(sr: f32) -> Synth {
        let sr = sr.clamp(8000.0, 384_000.0);
        Synth {
            sr,
            jet: JetVoice::new(sr, 0x1e7),
            air: AirVoice::new(sr, 0xa1e),
            ground: GroundVoice::new(sr, 0x6e0),
            warn: WarnVoice::new(sr),
            shots: ShotPool::new(sr, 0x5407),
            reverb: Reverb::new(sr),
            p: JetParams::default(),
            have_params: false,
            age: 0,
            interval: sr / 60.0,
            ck: 0.0,
            dist: REF_DIST,
            dop: 1.0,
            aspect: 0.0,
            grey: 0.0,
            fade: 0.0,
            shutdown: false,
            ext_svf: [Svf::default(); 2],
            ext_op: [OnePole::default(); 2],
            ext_fc: 16000.0,
            grey_svf: [Svf::default(); 2],
            master_gain: Smooth { v: 1.0 },
            hp: [Svf::default(); 2],
            hp_c: SvfCoef::new(28.0, 0.7, sr),
            lim_env: 0.0,
            bus: Bus::new(),
            out_l: [0.0; BLOCK],
            out_r: [0.0; BLOCK],
            pre_peak: 0.0,
            samples: 0,
            limited: 0,
            layers: L_ALL,
        }
    }

    pub fn handle(&mut self, cmd: Cmd) {
        match cmd {
            Cmd::Frame(p) => {
                let p = p.sanitized();
                if self.have_params && self.age < self.sr as u64 {
                    self.interval += (self.age as f32 - self.interval) * 0.2;
                }
                if !self.have_params {
                    // first frame: start from the actual state instead of gliding into it
                    self.ck = if p.cockpit { 1.0 } else { 0.0 };
                    self.dist = p.distance.max(1.0);
                    self.dop = p.doppler;
                    self.jet.snap(&p);
                    self.air.snap(&p);
                    self.ground.snap(&p);
                }
                self.age = 0;
                self.p = p;
                self.have_params = true;
            }
            Cmd::Shot(kind) => {
                if self.have_params {
                    self.shots.play(kind);
                }
            }
            Cmd::Shutdown => self.shutdown = true,
        }
    }

    fn mix(&self) -> Mix {
        Mix { ck: self.ck, dist_gain: dist_gain(self.dist), doppler: self.dop, aspect: self.aspect }
    }

    /// Render `n <= BLOCK` frames into `out_l` / `out_r`.
    pub fn render_block(&mut self, n: usize) {
        denormals_off();
        let n = n.min(BLOCK);
        if n == 0 {
            return;
        }
        let sr = self.sr;
        let kr = sr / n as f32;
        self.bus.clear(n);

        // stale updates (game hitch, menu) fade out like a pause
        self.age = self.age.saturating_add(n as u64);
        let stale = self.age as f32 > (sr * 0.35).max(self.interval * 3.0);
        let p = self.p;
        let silent = !self.have_params || p.paused || stale || self.shutdown;
        let fade_t = if silent { 0.0 } else { 1.0 };
        let fade_tau = if self.shutdown { 0.03 } else if silent { 0.15 } else { 0.25 };
        let fade_a = tau_coef(fade_tau, sr);

        // ---- listener (control rate) ----
        let ck_t = if p.cockpit { 1.0 } else { 0.0 };
        self.ck += (ck_t - self.ck) * tau_coef(0.04, kr);
        self.ck = clamp01(self.ck);
        // distance in the log domain so camera cuts glide evenly
        let d_t = p.distance.clamp(1.0, 20_000.0);
        self.dist = (self.dist.ln() + (d_t.ln() - self.dist.ln()) * tau_coef(0.08, kr)).exp();
        self.dop += (p.doppler.clamp(0.5, 2.0) - self.dop) * tau_coef(0.06, kr);
        self.aspect += (p.aspect.clamp(-1.0, 1.0) - self.aspect) * tau_coef(0.15, kr);
        self.grey += (p.grey.clamp(0.0, 1.0) - self.grey) * tau_coef(0.12, kr);
        let mix = self.mix();
        // exterior bus: air absorption outside, cockpit walls inside (log interpolation)
        let fc_out = air_absorption_fc(self.dist);
        let fc_t = (fc_out.ln() + (COCKPIT_FC.ln() - fc_out.ln()) * self.ck).exp();
        self.ext_fc += (fc_t - self.ext_fc) * tau_coef(0.03, kr);
        let ext_c = SvfCoef::new(self.ext_fc, 0.65, sr);
        let ext_a = onepole_coef(self.ext_fc * 1.4, sr);
        // G-LOC: everything muffles and dims
        let g = self.grey;
        let grey_fc = 18000.0 * (1.0 - g).powf(2.5) + 280.0;
        let grey_c = SvfCoef::new(grey_fc, 0.6, sr);
        let master_t = 1.0 - 0.72 * g.powf(1.5);

        // ---- voices ----
        // while fully faded out (paused) the voices freeze instead of running on
        let frozen = silent && self.fade < 1e-4;
        if !frozen {
            if self.layers & L_JET != 0 {
                self.jet.render(n, &p, &mix, &mut self.bus);
            }
            if self.layers & L_AIR != 0 {
                self.air.render(n, &p, &mix, &mut self.bus);
            }
            if self.layers & L_GROUND != 0 {
                self.ground.render(n, &p, &mix, &mut self.bus);
            }
            if self.layers & L_WARN != 0 {
                self.warn.render(n, &p, &mix, &mut self.bus);
            }
            if self.layers & L_SHOTS != 0 {
                self.shots.render(n, &mix, &mut self.bus);
            }
            self.reverb.process(n, &mut self.bus.rev_l, &mut self.bus.rev_r);
        }

        // ---- master ----
        let rel = tau_coef(0.3, sr);
        let att = tau_coef(0.001, sr);
        let gain_a = tau_coef(0.05, sr);
        let b = &self.bus;
        let mut peak = self.pre_peak;
        for i in 0..n {
            self.fade += (fade_t - self.fade) * fade_a;
            let mut l = 0.0;
            let mut r = 0.0;
            if !frozen {
                let el = self.ext_svf[0].lp(b.ext_l[i], &ext_c);
                let er = self.ext_svf[1].lp(b.ext_r[i], &ext_c);
                let el = self.ext_op[0].lp(el, ext_a);
                let er = self.ext_op[1].lp(er, ext_a);
                l = el + b.dry_l[i] + b.rev_l[i];
                r = er + b.dry_r[i] + b.rev_r[i];
                l = self.grey_svf[0].lp(l, &grey_c);
                r = self.grey_svf[1].lp(r, &grey_c);
            }
            let mg = self.master_gain.step(master_t, gain_a) * self.fade;
            l = self.hp[0].hp(l * mg, &self.hp_c);
            r = self.hp[1].hp(r * mg, &self.hp_c);
            if !(l.is_finite() && r.is_finite()) {
                l = 0.0;
                r = 0.0;
                self.hp = [Svf::default(); 2];
            }
            let pk = l.abs().max(r.abs());
            peak = peak.max(pk);
            // peak limiter (fast attack, slow release) towards 0.8 ...
            let c = if pk > self.lim_env { att } else { rel };
            self.lim_env += (pk - self.lim_env) * c;
            let lg = if self.lim_env > 0.8 { 0.8 / self.lim_env } else { 1.0 };
            self.limited += (lg < 0.89) as u64;
            // ... then a soft clipper that never exceeds 0.99
            self.out_l[i] = soft_clip(l * lg);
            self.out_r[i] = soft_clip(r * lg);
        }
        self.pre_peak = peak;
        self.samples += n as u64;
        self.lim_env = flush(self.lim_env);
        self.fade = flush(self.fade);
    }
}

/// Outside level vs camera distance (inverse-distance law, a little softer)
pub fn dist_gain(d: f32) -> f32 {
    (REF_DIST / d.max(REF_DIST)).powf(0.9)
}

/// Lowpass cutoff (Hz) standing in for air absorption over `d` metres
pub fn air_absorption_fc(d: f32) -> f32 {
    (18000.0 / (1.0 + d.max(0.0) / 250.0).powf(1.3)).max(250.0)
}

/// Transparent below 0.7, smoothly saturating to at most 0.99 above.
#[inline]
pub fn soft_clip(x: f32) -> f32 {
    const K: f32 = 0.7;
    const H: f32 = 0.29;
    let a = x.abs();
    if a <= K {
        x
    } else {
        let t = (a - K) / H;
        // rational tanh approximation (monotonic, < 1)
        let s = t * (27.0 + t * t) / (27.0 + 9.0 * t * t);
        x.signum() * (K + H * s.min(1.0))
    }
}
