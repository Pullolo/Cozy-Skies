//! Player input: keyboard (digital keys smoothed into analogue-feeling stick and pedals),
//! mouse (aim direction for the instructor, free look) and gamepads (gilrs).
//!
//! Keyboard: W/S throttle (keep holding W at 100 % for the afterburner), A/D = roll, Q/E =
//! rudder and nose-wheel steering, arrows = stick (Up = nose down, Left/Right = roll), G gear,
//! F flaps, B airbrake + wheel brakes, C camera, R reset, V instructor / manual, L alpha/G
//! limiter and fly-by-wire roll, T trim to the current stick (manual), H help, P pause, right
//! mouse button or Left Ctrl held = free look, Esc releases the mouse.
//!
//! Gamepad (Xbox names): left stick = aim (instructor) or stick (manual), right stick X =
//! rudder, RT / LT = throttle up / down (keep RT pulled at 100 % or hold RB: afterburner), LB + right stick = free look,
//! A gear, X flaps, B airbrake + brakes, Y camera, Back = instructor / manual, Start = reset,
//! d-pad up = limiter, d-pad down = help.
//!
//! Gamepads are compiled in on Windows/macOS by default, and on Linux with the `gamepad-linux`
//! cargo feature (needs libudev headers). Without a backend every pad query reads "nothing
//! pressed".
use macroquad::prelude::*;
use skies_core::aircraft::ControlInputs;

/// One frame's worth of one-shot actions and pointer motion
#[derive(Clone, Copy, Debug, Default)]
pub struct Actions {
    pub reset: bool,
    pub camera: bool,
    pub toggle_mode: bool,
    pub toggle_limiter: bool,
    pub toggle_help: bool,
    pub toggle_pause: bool,
    pub trim: bool,
    /// Free look held
    pub free_look: bool,
    /// Aim rotation this frame (rad): x = right, y = up
    pub aim: Vec2,
    /// Free-look rotation this frame (rad): x = right, y = up
    pub look: Vec2,
    /// Any stick / pedal input from a device this frame (pitch or roll)
    pub stick_active: bool,
    /// Switch between the jet and the space interceptor
    pub switch_craft: bool,
    /// Open the star map
    pub map: bool,
    /// Hyperjump key held
    pub jump: bool,
}

#[derive(Clone, Copy, Debug, Default)]
struct PadState {
    lx: f32,
    ly: f32,
    rx: f32,
    ry: f32,
    lt: f32,
    rt: f32,
    buttons: u32,
}

#[derive(Clone, Copy)]
#[repr(u32)]
enum PadButton {
    A = 1,
    B = 2,
    X = 4,
    Y = 8,
    Start = 16,
    Back = 32,
    Lb = 64,
    Rb = 128,
    Up = 256,
    Down = 512,
}

impl PadState {
    fn down(&self, b: PadButton) -> bool {
        self.buttons & b as u32 != 0
    }
}

pub struct Input {
    /// Lever positions and the stick, as the player sets them
    pub pilot: ControlInputs,
    /// Smoothed keyboard stick / pedals
    key_pitch: f32,
    key_roll: f32,
    key_yaw: f32,
    pad: PadState,
    pad_prev: PadState,
    last_mouse: Option<Vec2>,
    pub grabbed: bool,
    /// Parking brake from a (re)start on the runway, released by the first throttle or brake
    /// input
    parking: bool,
    /// Mouse sensitivity (rad per pixel)
    pub sensitivity: f32,
    #[cfg(any(windows, target_os = "macos", feature = "gamepad-linux"))]
    backend: Option<pad::Backend>,
}

/// Keyboard stick feel: how fast a held key moves the stick (full in 0.4 s, so a tap is a
/// small correction), and how fast it centres
const KEY_RATE: f32 = 2.5;
const KEY_RETURN: f32 = 7.0;
const DEADZONE: f32 = 0.12;

fn dead(v: f32) -> f32 {
    if v.abs() < DEADZONE { 0.0 } else { v.signum() * (v.abs() - DEADZONE) / (1.0 - DEADZONE) }
}

/// Stick curve for the pad in manual mode: fine near the centre, full at the stop
fn expo(v: f32) -> f32 {
    v * (0.35 + 0.65 * v * v)
}

/// Move `v` towards the key target: quick to deflect, quicker to centre
fn ramp(v: f32, target: f32, dt: f32) -> f32 {
    let rate = if target == 0.0 || target.signum() != v.signum() { KEY_RETURN } else { KEY_RATE };
    let d = target - v;
    v + d.clamp(-rate * dt, rate * dt)
}

impl Input {
    pub fn new(pilot: ControlInputs) -> Input {
        Input {
            pilot,
            key_pitch: 0.0,
            key_roll: 0.0,
            key_yaw: 0.0,
            pad: PadState::default(),
            pad_prev: PadState::default(),
            last_mouse: None,
            grabbed: false,
            parking: pilot.wheel_brake > 0.5,
            sensitivity: 0.0022,
            #[cfg(any(windows, target_os = "macos", feature = "gamepad-linux"))]
            backend: pad::Backend::new(),
        }
    }

    /// After a reset: take the levers from the new aircraft, centre the stick
    pub fn reset(&mut self, pilot: ControlInputs) {
        self.pilot = pilot;
        self.parking = pilot.wheel_brake > 0.5;
        self.key_pitch = 0.0;
        self.key_roll = 0.0;
        self.key_yaw = 0.0;
    }

    pub fn grab(&mut self, on: bool) {
        if self.grabbed != on {
            set_cursor_grab(on);
            show_mouse(!on);
            self.grabbed = on;
            self.last_mouse = None;
        }
    }

    /// Read the devices for this frame. `instructor`: the left pad stick aims instead of
    /// flying the surfaces directly.
    /// `ship`: the space interceptor's key map (Space / Shift up and down, Q / E strafe, F
    /// flight assist) instead of the jet's (Q / E rudder, F flaps)
    pub fn update(&mut self, dt: f32, instructor: bool, ship: bool) -> Actions {
        self.poll_pad();
        let pad = self.pad;
        let prev = self.pad_prev;
        let pressed = |b: PadButton| pad.down(b) && !prev.down(b);
        let mut act = Actions::default();
        let key = |k: KeyCode| is_key_down(k);

        // ------------------------------------------------------------------ mouse
        if is_mouse_button_pressed(MouseButton::Left) && !self.grabbed {
            self.grab(true);
        }
        if is_key_pressed(KeyCode::Escape) {
            self.grab(false);
        }
        let m = Vec2::from(mouse_position());
        let delta = match self.last_mouse {
            Some(l) if self.grabbed => m - l,
            _ => Vec2::ZERO,
        };
        self.last_mouse = Some(m);
        // (screen y grows downwards: moving the mouse up aims up)
        let mouse = Vec2::new(delta.x, -delta.y) * self.sensitivity;
        act.free_look = is_mouse_button_down(MouseButton::Right) || key(KeyCode::LeftControl) || pad.down(PadButton::Lb);
        if act.free_look {
            act.look += mouse;
        } else {
            act.aim += mouse;
        }
        // pad: right stick looks around while LB is held; left stick aims in instructor mode
        let (rx, ry) = (dead(pad.rx), dead(pad.ry));
        if pad.down(PadButton::Lb) {
            act.look += Vec2::new(rx, ry) * 2.5 * dt;
        }
        let (lx, ly) = (dead(pad.lx), dead(pad.ly));
        if instructor {
            // rate aim, faster towards full deflection
            let v = Vec2::new(lx, ly);
            act.aim += v * v.length() * 1.6 * dt;
        }

        // ------------------------------------------------------------------ stick, pedals
        let axis = |neg: KeyCode, pos: KeyCode| (key(pos) as i32 - key(neg) as i32) as f32;
        // Down arrow = stick back (nose up), like a joystick
        self.key_pitch = ramp(self.key_pitch, axis(KeyCode::Up, KeyCode::Down), dt);
        let roll_keys = (axis(KeyCode::Left, KeyCode::Right) + axis(KeyCode::A, KeyCode::D)).clamp(-1.0, 1.0);
        self.key_roll = ramp(self.key_roll, roll_keys, dt);
        self.key_yaw = ramp(self.key_yaw, axis(KeyCode::Q, KeyCode::E), dt);
        let (pad_pitch, pad_roll) = if instructor { (0.0, 0.0) } else { (expo(-ly), expo(lx)) };
        let pad_yaw = if pad.down(PadButton::Lb) { 0.0 } else { rx };
        let c = &mut self.pilot;
        c.pitch = (self.key_pitch + pad_pitch).clamp(-1.0, 1.0);
        c.roll = (self.key_roll + pad_roll).clamp(-1.0, 1.0);
        c.yaw = (self.key_yaw + pad_yaw).clamp(-1.0, 1.0);
        c.nose_steer = c.yaw;
        if ship {
            // Q / E strafe instead of the rudder; Space / Shift (pad: X / Y held... the
            // right stick's vertical when not looking) climb and descend
            c.strafe = c.yaw;
            c.yaw = 0.0;
            c.nose_steer = 0.0;
            let vert = axis(KeyCode::LeftShift, KeyCode::Space) + if pad.down(PadButton::Lb) { 0.0 } else { dead(pad.ry) };
            c.lift = vert.clamp(-1.0, 1.0);
        }
        act.stick_active = c.pitch.abs() > 0.02 || c.roll.abs() > 0.02;

        // ------------------------------------------------------------------ levers
        let up = key(KeyCode::W) || pad.rt > 0.5;
        let thr = key(KeyCode::W) as i32 as f32 - key(KeyCode::S) as i32 as f32 + pad.rt - pad.lt;
        let was_full = c.throttle >= 0.999;
        c.throttle = (c.throttle + thr * 0.55 * dt).clamp(0.0, 1.0);
        // afterburner: keep pushing the throttle at the stop (W or RT), or hold RB, which
        // pushes it there
        if pad.down(PadButton::Rb) {
            c.throttle = (c.throttle + dt * 1.5).min(1.0);
        }
        c.afterburner = c.throttle >= 0.999 && ((up && was_full) || pad.down(PadButton::Rb));
        if is_key_pressed(KeyCode::G) || pressed(PadButton::A) {
            c.gear_down = !c.gear_down;
        }
        if is_key_pressed(KeyCode::F) || pressed(PadButton::X) {
            if ship {
                c.assist = !c.assist;
            } else {
                c.flaps = (c.flaps + 1) % 3;
            }
        }
        let brake = key(KeyCode::B) || pad.down(PadButton::B);
        if self.parking && (c.throttle > 0.02 || brake) {
            self.parking = false;
        }
        c.wheel_brake = if brake || self.parking { 1.0 } else { 0.0 };
        c.airbrake = brake;

        act.reset = is_key_pressed(KeyCode::R) || pressed(PadButton::Start);
        act.camera = is_key_pressed(KeyCode::C) || pressed(PadButton::Y);
        act.toggle_mode = is_key_pressed(KeyCode::V) || pressed(PadButton::Back);
        act.toggle_limiter = is_key_pressed(KeyCode::L) || pressed(PadButton::Up);
        act.toggle_help = is_key_pressed(KeyCode::H) || is_key_pressed(KeyCode::F1) || pressed(PadButton::Down);
        act.toggle_pause = is_key_pressed(KeyCode::P);
        act.trim = is_key_pressed(KeyCode::T);
        act.switch_craft = is_key_pressed(KeyCode::Tab);
        act.map = is_key_pressed(KeyCode::M);
        act.jump = key(KeyCode::J);
        self.pad_prev = pad;
        act
    }

    fn poll_pad(&mut self) {
        #[cfg(any(windows, target_os = "macos", feature = "gamepad-linux"))]
        if let Some(b) = self.backend.as_mut() {
            self.pad = b.poll();
            return;
        }
        self.pad = PadState::default();
    }
}

#[cfg(any(windows, target_os = "macos", feature = "gamepad-linux"))]
mod pad {
    use super::{PadButton, PadState};
    use gilrs::{Axis, Button, Gilrs};

    pub struct Backend {
        gilrs: Gilrs,
    }

    impl Backend {
        pub fn new() -> Option<Backend> {
            match Gilrs::new() {
                Ok(g) => Some(Backend { gilrs: g }),
                Err(gilrs::Error::NotImplemented(g)) => Some(Backend { gilrs: g }),
                Err(_) => None,
            }
        }

        /// The first connected pad (all-zero if none)
        pub fn poll(&mut self) -> PadState {
            while self.gilrs.next_event().is_some() {}
            let Some((_, gp)) = self.gilrs.gamepads().find(|(_, g)| g.is_connected()) else {
                return PadState::default();
            };
            let btn = |b: Button| gp.button_data(b).map(|d| d.value()).unwrap_or(0.0);
            let ax = |a: Axis| gp.axis_data(a).map(|d| d.value()).unwrap_or(0.0);
            let fin = |v: f32| if v.is_finite() { v } else { 0.0 };
            let mut s = PadState {
                lx: fin(ax(Axis::LeftStickX)),
                ly: fin(ax(Axis::LeftStickY)),
                rx: fin(ax(Axis::RightStickX)),
                ry: fin(ax(Axis::RightStickY)),
                // triggers are analogue buttons on mapped pads; some drivers expose them as Z axes
                lt: fin(btn(Button::LeftTrigger2).max(ax(Axis::LeftZ).max(0.0))),
                rt: fin(btn(Button::RightTrigger2).max(ax(Axis::RightZ).max(0.0))),
                buttons: 0,
            };
            let map = [
                (Button::South, PadButton::A),
                (Button::East, PadButton::B),
                (Button::West, PadButton::X),
                (Button::North, PadButton::Y),
                (Button::Start, PadButton::Start),
                (Button::Select, PadButton::Back),
                (Button::LeftTrigger, PadButton::Lb),
                (Button::RightTrigger, PadButton::Rb),
                (Button::DPadUp, PadButton::Up),
                (Button::DPadDown, PadButton::Down),
            ];
            for (b, p) in map {
                if gp.is_pressed(b) {
                    s.buttons |= p as u32;
                }
            }
            s
        }
    }
}
