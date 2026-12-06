//! Procedural jet audio: everything is synthesised in real time (see `synth/`), nothing is
//! loaded from files.
//!
//! API used by the game:
//! * `init()` once at startup (never panics; without a device everything is a silent no-op
//!   after one log line)
//! * `frame(&AudioInput)` every frame (also while paused: `paused` fades the sound out)
//! * `shutdown()` after the main loop (fades out, stops the stream, finalises a WAV capture)
//!
//! Threading: `frame` runs the bridge on the game thread (aircraft state -> plain `Copy`
//! commands) and hands the commands to the audio callback through a bounded, preallocated
//! channel (`try_send`, never blocks; the callback drains it with `try_recv`). The callback
//! owns the `Synth` outright: no shared lock with the real-time thread and no allocation in
//! the callback.
//!
//! Debug hook: `SKIES_AUDIO_WAV=/path/out.wav` renders the game audio into a 48 kHz WAV
//! file instead of opening a device, advancing by each frame's `dt` (the sim clock), so a
//! headless run with `SKIES_FIXED_DT` produces exactly the audio of the simulated flight.
mod bridge;
mod synth;
#[cfg(test)]
mod tests;

use skies_core::aircraft::{Aircraft, AircraftEvent};
use std::sync::atomic::{AtomicBool, Ordering};
use std::sync::mpsc::{sync_channel, Receiver, SyncSender, TrySendError};
use std::sync::{Mutex, OnceLock};
use synth::{Cmd, Synth, BLOCK};

/// Everything the sound needs for one frame
pub struct AudioInput<'a> {
    pub aircraft: &'a Aircraft,
    /// Events since the last frame (touchdowns, gear, afterburner light, crash ...)
    pub events: &'a [AircraftEvent],
    /// Camera inside the cockpit (muffled outside noise, more cockpit sounds)
    pub cockpit: bool,
    /// Camera distance from the aircraft (m)
    pub cam_distance: f32,
    /// Camera velocity relative to the aircraft along the line of sight (m/s, + = closing),
    /// for doppler on fly-bys
    pub closing_speed: f32,
    pub paused: bool,
    /// Frame time (s)
    pub dt: f32,
}

enum Backend {
    Device(SyncSender<Cmd>),
    Wav(Box<wav::WavOut>),
}

struct State {
    bridge: bridge::Bridge,
    backend: Backend,
}

static STATE: Mutex<Option<State>> = Mutex::new(None);
static STOP: AtomicBool = AtomicBool::new(false);
static DEVICE_THREAD: OnceLock<std::thread::Thread> = OnceLock::new();

/// Start the audio output. Never panics; without a usable device the game runs silent.
pub fn init() {
    let Ok(mut st) = STATE.lock() else {
        return;
    };
    if st.is_some() {
        return;
    }
    let backend = if let Some(path) = std::env::var("SKIES_AUDIO_WAV").ok().filter(|s| !s.is_empty()) {
        match wav::WavOut::create(&path, 48_000) {
            Ok(w) => {
                eprintln!("audio: rendering to {path} (sim clock)");
                Backend::Wav(Box::new(w))
            }
            Err(e) => {
                eprintln!("audio: cannot write {path} ({e}), sound disabled");
                return;
            }
        }
    } else {
        // ~4 s of frames at 60 Hz plus events; full = the callback is stuck, drop updates
        let (tx, rx) = sync_channel::<Cmd>(256);
        let spawned = std::thread::Builder::new().name("skies-audio".into()).spawn(move || device::run(rx));
        if spawned.is_err() {
            eprintln!("audio: could not start the audio thread, sound disabled");
            return;
        }
        Backend::Device(tx)
    };
    *st = Some(State { bridge: bridge::Bridge::new(), backend });
}

/// Feed one game frame to the sound.
pub fn frame(input: &AudioInput) {
    let Ok(mut guard) = STATE.lock() else {
        return;
    };
    let Some(st) = guard.as_mut() else {
        return;
    };
    let State { bridge, backend } = st;
    match backend {
        Backend::Device(tx) => {
            let mut dead = false;
            bridge.frame(input, &mut |c| {
                if let Err(TrySendError::Disconnected(_)) = tx.try_send(c) {
                    dead = true;
                }
            });
            if dead {
                // the device thread gave up (no device): stop doing any audio work
                *guard = None;
            }
        }
        Backend::Wav(w) => {
            bridge.frame(input, &mut |c| w.synth.handle(c));
            w.advance(input.dt);
        }
    }
}

/// Fade out and stop the sound (call once after the main loop).
pub fn shutdown() {
    let st = match STATE.lock() {
        Ok(mut g) => g.take(),
        Err(_) => return,
    };
    let Some(st) = st else {
        return;
    };
    match st.backend {
        Backend::Device(tx) => {
            let _ = tx.try_send(Cmd::Shutdown);
            // let the 30 ms fade play before the stream goes away (no click at exit)
            std::thread::sleep(std::time::Duration::from_millis(80));
            STOP.store(true, Ordering::Relaxed);
            if let Some(t) = DEVICE_THREAD.get() {
                t.unpark();
            }
        }
        Backend::Wav(mut w) => {
            w.synth.handle(Cmd::Shutdown);
            w.advance(0.1);
            w.finish();
        }
    }
}

fn drain(rx: &Receiver<Cmd>, synth: &mut Synth) {
    for _ in 0..512 {
        match rx.try_recv() {
            Ok(c) => synth.handle(c),
            Err(_) => break,
        }
    }
}

mod wav {
    use super::{Synth, BLOCK};
    use std::fs::File;
    use std::io::{BufWriter, Seek, SeekFrom, Write};

    /// Offline capture: renders `dt` worth of audio per game frame
    pub struct WavOut {
        pub synth: Synth,
        file: BufWriter<File>,
        sr: u32,
        frames: u64,
        pending: f64,
        last_header: u64,
    }

    impl WavOut {
        pub fn create(path: &str, sr: u32) -> std::io::Result<WavOut> {
            let mut file = BufWriter::new(File::create(path)?);
            file.write_all(&header(sr, 0))?;
            Ok(WavOut { synth: Synth::new(sr as f32), file, sr, frames: 0, pending: 0.0, last_header: 0 })
        }

        pub fn advance(&mut self, dt: f32) {
            self.pending += dt.clamp(0.0, 1.0) as f64 * self.sr as f64;
            let mut todo = self.pending as usize;
            self.pending -= todo as f64;
            let mut bytes = [0u8; BLOCK * 4];
            while todo > 0 {
                let n = todo.min(BLOCK);
                self.synth.render_block(n);
                for i in 0..n {
                    let l = (self.synth.out_l[i].clamp(-1.0, 1.0) * 32767.0) as i16;
                    let r = (self.synth.out_r[i].clamp(-1.0, 1.0) * 32767.0) as i16;
                    bytes[i * 4..i * 4 + 2].copy_from_slice(&l.to_le_bytes());
                    bytes[i * 4 + 2..i * 4 + 4].copy_from_slice(&r.to_le_bytes());
                }
                if self.file.write_all(&bytes[..n * 4]).is_err() {
                    return;
                }
                self.frames += n as u64;
                todo -= n;
            }
            // keep the header valid even if the game is killed
            if self.frames - self.last_header > self.sr as u64 {
                self.last_header = self.frames;
                self.write_header();
            }
        }

        fn write_header(&mut self) {
            let data = (self.frames * 4).min(u32::MAX as u64 - 64) as u32;
            let _ = self.file.flush();
            let f = self.file.get_mut();
            let _ = f.seek(SeekFrom::Start(0));
            let _ = f.write_all(&header(self.sr, data));
            let _ = f.seek(SeekFrom::End(0));
        }

        pub fn finish(&mut self) {
            self.write_header();
            let _ = self.file.flush();
        }
    }

    /// 16-bit stereo PCM WAV header
    pub fn header(sr: u32, data_bytes: u32) -> [u8; 44] {
        let mut h = [0u8; 44];
        h[0..4].copy_from_slice(b"RIFF");
        h[4..8].copy_from_slice(&(36 + data_bytes).to_le_bytes());
        h[8..12].copy_from_slice(b"WAVE");
        h[12..16].copy_from_slice(b"fmt ");
        h[16..20].copy_from_slice(&16u32.to_le_bytes());
        h[20..22].copy_from_slice(&1u16.to_le_bytes());
        h[22..24].copy_from_slice(&2u16.to_le_bytes());
        h[24..28].copy_from_slice(&sr.to_le_bytes());
        h[28..32].copy_from_slice(&(sr * 4).to_le_bytes());
        h[32..34].copy_from_slice(&4u16.to_le_bytes());
        h[34..36].copy_from_slice(&16u16.to_le_bytes());
        h[36..40].copy_from_slice(b"data");
        h[40..44].copy_from_slice(&data_bytes.to_le_bytes());
        h
    }
}

mod device {
    use super::{drain, Cmd, Synth, BLOCK, DEVICE_THREAD, STOP};
    use cpal::traits::{DeviceTrait, HostTrait, StreamTrait};
    use cpal::{FromSample, SampleFormat, SizedSample, StreamConfig};
    use std::sync::atomic::Ordering;
    use std::sync::mpsc::Receiver;
    use std::time::Duration;

    /// Open the default output device and keep the stream alive on this thread until
    /// `shutdown`. Logs one line and returns if there is no usable device.
    pub fn run(rx: Receiver<Cmd>) {
        let Some(stream) = open(rx) else {
            return;
        };
        let _ = DEVICE_THREAD.set(std::thread::current());
        while !STOP.load(Ordering::Relaxed) {
            std::thread::park_timeout(Duration::from_millis(250));
        }
        let _ = stream.pause();
        drop(stream);
    }

    fn open(rx: Receiver<Cmd>) -> Option<cpal::Stream> {
        // Linux: skip the ALSA probe entirely when the machine has no sound card and no
        // sound server (avoids ALSA's error spam on headless boxes / CI)
        #[cfg(target_os = "linux")]
        if !linux_has_audio() {
            eprintln!("audio: no sound device, running silent");
            return None;
        }
        let host = cpal::default_host();
        let Some(dev) = host.default_output_device() else {
            eprintln!("audio: no output device, running silent");
            return None;
        };
        let Ok(supported) = dev.default_output_config() else {
            eprintln!("audio: output device has no usable config, running silent");
            return None;
        };
        let format = supported.sample_format();
        let config: StreamConfig = supported.into();
        let stream = match format {
            SampleFormat::F32 => build::<f32>(&dev, &config, rx),
            SampleFormat::I16 => build::<i16>(&dev, &config, rx),
            SampleFormat::U16 => build::<u16>(&dev, &config, rx),
            SampleFormat::I32 => build::<i32>(&dev, &config, rx),
            SampleFormat::F64 => build::<f64>(&dev, &config, rx),
            _ => None,
        };
        let Some(stream) = stream else {
            eprintln!("audio: could not open an output stream ({format:?}), running silent");
            return None;
        };
        if stream.play().is_err() {
            eprintln!("audio: could not start the output stream, running silent");
            return None;
        }
        Some(stream)
    }

    fn build<T>(dev: &cpal::Device, config: &StreamConfig, rx: Receiver<Cmd>) -> Option<cpal::Stream>
    where
        T: SizedSample + FromSample<f32>,
    {
        let channels = config.channels.max(1) as usize;
        let mut synth = Synth::new(config.sample_rate.0 as f32);
        let data = move |out: &mut [T], _: &cpal::OutputCallbackInfo| {
            drain(&rx, &mut synth);
            let frames = out.len() / channels;
            let mut done = 0;
            while done < frames {
                let n = (frames - done).min(BLOCK);
                synth.render_block(n);
                for i in 0..n {
                    let base = (done + i) * channels;
                    let (l, r) = (synth.out_l[i], synth.out_r[i]);
                    if channels == 1 {
                        out[base] = T::from_sample((l + r) * 0.5);
                    } else {
                        out[base] = T::from_sample(l);
                        out[base + 1] = T::from_sample(r);
                        for c in 2..channels {
                            out[base + c] = T::from_sample(0.0f32);
                        }
                    }
                }
                done += n;
            }
        };
        dev.build_output_stream(config, data, |_err| {}, None).ok()
    }

    #[cfg(target_os = "linux")]
    fn linux_has_audio() -> bool {
        let cards = std::fs::read_to_string("/proc/asound/cards").unwrap_or_default();
        let has_card = !cards.trim().is_empty() && !cards.contains("no soundcards");
        let has_server = std::env::var_os("PULSE_SERVER").is_some()
            || std::env::var_os("PIPEWIRE_REMOTE").is_some()
            || std::env::var_os("XDG_RUNTIME_DIR").is_some_and(|d| {
                let d = std::path::Path::new(&d);
                d.join("pulse/native").exists() || d.join("pipewire-0").exists()
            });
        has_card || has_server
    }
}
