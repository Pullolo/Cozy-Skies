//! Flight cameras and the instructor's aim.
//!
//! * `Aim`: the direction the player wants to fly (instructor mode). The mouse turns it; it
//!   keeps itself level with the horizon except near the vertical, so loops go over the top.
//! * `FlightCam`: chase (looks along the aim in instructor mode, follows the aircraft with a
//!   slight lag in manual mode, plus a little positional lag under acceleration), cockpit,
//!   free look (mouse with a held key), shake at high G / stall buffet / crash, and a fixed
//!   orbit or world camera for screenshots.
use crate::render::gpu::View;
use macroquad::math::{Mat3, Mat4, Quat, Vec2, Vec3};
use skies_core::planet::{Ground, Rebase};

/// Orientation looking along `dir` with the world's up as near "up" as possible
pub fn look_rot(dir: Vec3, up_hint: Vec3) -> Quat {
    let f = dir.normalize_or(Vec3::NEG_Z);
    let mut right = f.cross(up_hint);
    if right.length_squared() < 1e-6 {
        right = f.cross(Vec3::Z);
    }
    let right = right.normalize();
    let up = right.cross(f);
    Quat::from_mat3(&Mat3::from_cols(right, up, -f)).normalize()
}

/// The instructor's aim: a frame whose -Z is the direction to fly
#[derive(Clone, Copy, Debug)]
pub struct Aim {
    pub rot: Quat,
}

impl Aim {
    pub fn new(dir: Vec3) -> Aim {
        Aim { rot: look_rot(dir, Vec3::Y) }
    }

    pub fn dir(&self) -> Vec3 {
        self.rot * Vec3::NEG_Z
    }

    pub fn rebase(&mut self, rb: &Rebase) {
        self.rot = rb.rot(self.rot);
    }

    /// Turn by `d` (rad): x = right, y = up, about the aim frame's own axes
    pub fn turn(&mut self, d: Vec2) {
        if d != Vec2::ZERO {
            self.rot = (self.rot * Quat::from_rotation_y(-d.x) * Quat::from_rotation_x(d.y)).normalize();
        }
    }

    /// Roll the frame back towards the horizon (not near the vertical, so loops keep going)
    pub fn level(&mut self, dt: f32) {
        let f = self.dir();
        if f.y.abs() > 0.96 {
            return;
        }
        let want = f.cross(Vec3::Y).normalize();
        let right = self.rot * Vec3::X;
        let ang = right.cross(want).dot(f).atan2(right.dot(want));
        // upright quickly, but turn over gently after going over the top
        let rate = if ang.abs() > 1.6 { 1.4 } else { 3.0 };
        self.rot = (Quat::from_axis_angle(f, ang * (1.0 - (-dt * rate).exp())) * self.rot).normalize();
    }

    /// Swing towards `dir` (used while the stick overrides the instructor and in manual mode)
    pub fn follow(&mut self, dir: Vec3, rate: f32, dt: f32) {
        let target = look_rot(dir, self.rot * Vec3::Y);
        self.rot = self.rot.slerp(target, 1.0 - (-dt * rate).exp()).normalize();
    }
}

#[derive(Clone, Copy, Debug, PartialEq)]
pub enum CamMode {
    Chase,
    Cockpit,
    /// Fixed orbit around the aircraft: yaw (deg, 0 = behind), pitch (deg), distance (m)
    Orbit { yaw: f32, pitch: f32, dist: f32 },
    /// Fixed world camera (screenshots of the scenery)
    Fixed { eye: Vec3, target: Vec3 },
}

/// What the camera follows this frame
pub struct CamInput<'a> {
    /// Interpolated aircraft pose and velocity
    pub pos: Vec3,
    pub rot: Quat,
    pub vel: Vec3,
    /// Pilot eye (body frame)
    pub eye_local: Vec3,
    /// Instructor aim: the chase camera looks along it
    pub aim: Option<Quat>,
    /// Free-look rotation this frame (rad) and whether free look is held
    pub look: Vec2,
    pub free_look: bool,
    /// 0..1 shake intensity (G, buffet, impacts)
    pub shake: f32,
    pub crashed: bool,
    pub terrain: &'a Ground<'a>,
    pub time: f32,
    pub dt: f32,
}

pub struct FlightCam {
    pub mode: CamMode,
    pub eye: Vec3,
    pub target: Vec3,
    pub up: Vec3,
    pub fov: f32,
    /// Far plane of the scenery view (m); grows with altitude
    pub far: f32,
    /// Overrides the field of view (deg) for screenshots
    pub fov_override: Option<f32>,
    /// smoothed orientation the chase camera follows
    follow_rot: Quat,
    /// smoothed velocity (positional lag under acceleration)
    vel_s: Vec3,
    look_yaw: f32,
    look_pitch: f32,
    shake_s: f32,
    initialized: bool,
}

impl FlightCam {
    pub fn new() -> FlightCam {
        FlightCam {
            mode: CamMode::Chase,
            eye: Vec3::ZERO,
            target: Vec3::NEG_Z,
            up: Vec3::Y,
            fov: 60f32.to_radians(),
            far: 90_000.0,
            fov_override: std::env::var("SKIES_FOV").ok().and_then(|v| v.parse().ok()),
            follow_rot: Quat::IDENTITY,
            vel_s: Vec3::ZERO,
            look_yaw: 0.0,
            look_pitch: 0.0,
            shake_s: 0.0,
            initialized: false,
        }
    }

    /// Follow the world's floating origin
    pub fn rebase(&mut self, rb: &Rebase) {
        self.eye = rb.pos(self.eye);
        self.target = rb.pos(self.target);
        self.up = rb.dir(self.up);
        self.follow_rot = rb.rot(self.follow_rot);
        self.vel_s = rb.dir(self.vel_s);
        if let CamMode::Fixed { eye, target } = self.mode {
            self.mode = CamMode::Fixed { eye: rb.pos(eye), target: rb.pos(target) };
        }
    }

    pub fn snap(&mut self) {
        self.initialized = false;
    }

    /// Next camera: chase <-> cockpit
    pub fn cycle(&mut self) {
        self.mode = match self.mode {
            CamMode::Chase => CamMode::Cockpit,
            _ => CamMode::Chase,
        };
        self.look_yaw = 0.0;
        self.look_pitch = 0.0;
    }

    pub fn update(&mut self, inp: &CamInput) {
        let dt = inp.dt;
        let base = if inp.crashed {
            // the wreck lies at any angle: look at it from a level frame
            let f = inp.rot * Vec3::NEG_Z;
            look_rot(Vec3::new(f.x, 0.0, f.z).normalize_or(Vec3::NEG_Z), Vec3::Y)
        } else {
            inp.aim.unwrap_or(inp.rot)
        };
        if !self.initialized {
            self.follow_rot = base;
            self.vel_s = inp.vel;
            self.look_yaw = 0.0;
            self.look_pitch = 0.0;
            self.initialized = true;
        }
        // follow: tight on the aim (it is already smooth), lagging on the aircraft
        let k = 1.0 - (-dt * if inp.aim.is_some() { 14.0 } else { 5.0 }).exp();
        self.follow_rot = self.follow_rot.slerp(base, k).normalize();
        self.vel_s += (inp.vel - self.vel_s) * (1.0 - (-dt * 2.5).exp());

        // free look: mouse while held, then ease back; the wreck gets a slow orbit
        if inp.free_look {
            self.look_yaw += inp.look.x;
            self.look_pitch += inp.look.y;
        } else if inp.crashed {
            self.look_yaw += dt * 0.12;
            self.look_pitch += (-0.2 - self.look_pitch) * (1.0 - (-dt * 1.0).exp());
        } else {
            let r = 1.0 - (-dt * 4.0).exp();
            self.look_yaw -= self.look_yaw * r;
            self.look_pitch -= self.look_pitch * r;
        }
        self.look_pitch = self.look_pitch.clamp(-1.3, 1.3);
        if self.mode == CamMode::Cockpit {
            self.look_yaw = self.look_yaw.clamp(-2.6, 2.6);
            self.look_pitch = self.look_pitch.clamp(-0.6, 1.4);
        }
        let look = Quat::from_rotation_y(-self.look_yaw) * Quat::from_rotation_x(self.look_pitch);

        // shake: a few incommensurate sines, smoothed intensity
        self.shake_s += (inp.shake.clamp(0.0, 1.0) - self.shake_s) * (1.0 - (-dt * 8.0).exp());
        let t = inp.time;
        let s = self.shake_s * self.shake_s;
        let shake = Quat::from_rotation_x(s * 0.011 * ((t * 31.0).sin() + 0.6 * (t * 47.3 + 1.3).sin()))
            * Quat::from_rotation_y(s * 0.008 * ((t * 27.1 + 0.4).sin() + 0.5 * (t * 53.7).sin()))
            * Quat::from_rotation_z(s * 0.006 * (t * 39.9 + 2.0).sin());

        match self.mode {
            CamMode::Chase => {
                let r = self.follow_rot * look;
                // positional lag: the aircraft surges ahead under thrust, sinks back when braking
                let lag = ((inp.vel - self.vel_s) * 0.06).clamp_length_max(4.0);
                let (h, d) = if inp.crashed { (6.0, 34.0) } else { (3.6, 21.0) };
                self.eye = inp.pos + r * Vec3::new(0.0, h, d) - lag;
                let fwd = (r * shake) * Vec3::NEG_Z;
                // in manual mode aim a little above the aircraft; along the aim otherwise
                let tilt = if inp.aim.is_some() { 0.0 } else { 0.06 };
                self.target = self.eye + (fwd + r * Vec3::Y * -tilt) * 50.0;
                self.up = r * Vec3::Y;
                self.fov = 62f32.to_radians();
            }
            CamMode::Cockpit => {
                let r = inp.rot * look * shake;
                self.eye = inp.pos + inp.rot * inp.eye_local;
                self.target = self.eye + r * Vec3::NEG_Z * 10.0;
                self.up = r * Vec3::Y;
                self.fov = 74f32.to_radians();
            }
            CamMode::Orbit { yaw, pitch, dist } => {
                let fwd = inp.rot * Vec3::NEG_Z;
                let flat = Vec3::new(fwd.x, 0.0, fwd.z).normalize_or(Vec3::NEG_Z);
                let dir = Quat::from_rotation_y(-yaw.to_radians()) * -flat;
                let right = dir.cross(Vec3::Y).normalize_or(Vec3::X);
                let d = Quat::from_axis_angle(right, pitch.to_radians()) * dir;
                self.eye = inp.pos + d * dist;
                self.target = inp.pos;
                self.up = Vec3::Y;
                self.fov = 50f32.to_radians();
            }
            CamMode::Fixed { eye, target } => {
                self.eye = eye;
                self.target = target;
                self.up = Vec3::Y;
                self.fov = 55f32.to_radians();
            }
        }
        if let Some(f) = self.fov_override {
            self.fov = f.to_radians();
        }
        // never below the ground
        let g = inp.terrain.surface_height(self.eye.x, self.eye.z) + 0.6;
        if self.eye.y < g && matches!(self.mode, CamMode::Chase | CamMode::Orbit { .. }) {
            let dy = g - self.eye.y;
            self.eye.y = g;
            if self.mode == CamMode::Chase {
                self.target.y += dy * 0.5;
            }
        }
    }

    /// View with another depth range (the planet, drawn with its own projection)
    pub fn view_range(&self, aspect: f32, near: f32, far: f32) -> View {
        let proj = Mat4::perspective_rh_gl(self.fov, aspect, near, far);
        let v = Mat4::look_at_rh(self.eye, self.target, self.up);
        View::new(v, proj, self.eye)
    }

    pub fn view(&self, aspect: f32) -> View {
        let near = if self.mode == CamMode::Cockpit { 0.12 } else { 0.5 };
        let proj = Mat4::perspective_rh_gl(self.fov, aspect, near, self.far);
        let v = Mat4::look_at_rh(self.eye, self.target, self.up);
        View::new(v, proj, self.eye)
    }
}
