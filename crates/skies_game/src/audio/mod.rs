//! Procedural audio. PLACEHOLDER (silent) until the synthesizer lands.
//!
//! API used by the game:
//! * `init()` once at startup (never panics; without a device everything is a silent no-op)
//! * `frame(&AudioInput)` every frame
use skies_core::aircraft::{Aircraft, AircraftEvent};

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

pub fn init() {}

pub fn frame(_input: &AudioInput) {}
