//! Flight cameras: chase (smooth, slightly lagging follow), cockpit, and a fixed orbit for
//! screenshots / debugging.
use crate::render::gpu::View;
use macroquad::math::{Mat4, Quat, Vec3};
use skies_core::terrain::Terrain;

#[derive(Clone, Copy, Debug, PartialEq)]
pub enum CamMode {
    Chase,
    Cockpit,
    /// Fixed orbit around the aircraft: yaw (deg, 0 = behind), pitch (deg), distance (m)
    Orbit { yaw: f32, pitch: f32, dist: f32 },
    /// Fixed world camera (screenshots of the scenery)
    Fixed { eye: Vec3, target: Vec3 },
}

pub struct FlightCam {
    pub mode: CamMode,
    pub eye: Vec3,
    pub target: Vec3,
    pub up: Vec3,
    pub fov: f32,
    /// smoothed orientation the chase camera follows
    follow_rot: Quat,
    initialized: bool,
}

impl FlightCam {
    pub fn new() -> FlightCam {
        FlightCam { mode: CamMode::Chase, eye: Vec3::ZERO, target: Vec3::NEG_Z, up: Vec3::Y, fov: 60f32.to_radians(), follow_rot: Quat::IDENTITY, initialized: false }
    }

    pub fn snap(&mut self) {
        self.initialized = false;
    }

    /// `pos`/`rot`: interpolated aircraft pose; `eye_local`: pilot eye (body frame)
    pub fn update(&mut self, pos: Vec3, rot: Quat, eye_local: Vec3, terrain: &Terrain, dt: f32) {
        if !self.initialized {
            self.follow_rot = rot;
            self.initialized = true;
        }
        let k = 1.0 - (-dt * 6.0).exp();
        self.follow_rot = self.follow_rot.slerp(rot, k).normalize();
        match self.mode {
            CamMode::Chase => {
                let back = self.follow_rot * Vec3::new(0.0, 4.2, 19.0);
                self.eye = pos + back;
                self.target = pos + self.follow_rot * Vec3::new(0.0, 1.5, -10.0);
                self.up = self.follow_rot * Vec3::Y;
                self.fov = 62f32.to_radians();
            }
            CamMode::Cockpit => {
                self.eye = pos + rot * eye_local;
                self.target = self.eye + rot * Vec3::NEG_Z * 10.0;
                self.up = rot * Vec3::Y;
                self.fov = 72f32.to_radians();
            }
            CamMode::Orbit { yaw, pitch, dist } => {
                let fwd = rot * Vec3::NEG_Z;
                let flat = Vec3::new(fwd.x, 0.0, fwd.z).normalize_or(Vec3::NEG_Z);
                let dir = Quat::from_rotation_y(-yaw.to_radians()) * -flat;
                let right = dir.cross(Vec3::Y).normalize_or(Vec3::X);
                let d = Quat::from_axis_angle(right, pitch.to_radians()) * dir;
                self.eye = pos + d * dist;
                self.target = pos;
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
        // reference shots: a narrow field of view for near-orthographic views
        static FOV: std::sync::OnceLock<Option<f32>> = std::sync::OnceLock::new();
        if let Some(fov) = *FOV.get_or_init(|| std::env::var("SKIES_FOV").ok().and_then(|v| v.parse::<f32>().ok())) {
            self.fov = fov.clamp(0.5, 120.0).to_radians();
        }
        // never below the ground
        let g = terrain.surface_height(self.eye.x, self.eye.z) + 0.6;
        if self.eye.y < g && matches!(self.mode, CamMode::Chase | CamMode::Orbit { .. }) {
            self.eye.y = g;
        }
    }

    pub fn view(&self, aspect: f32) -> View {
        let near = if self.mode == CamMode::Cockpit { 0.12 } else { 0.5 };
        let proj = Mat4::perspective_rh_gl(self.fov, aspect, near, 90_000.0);
        let v = Mat4::look_at_rh(self.eye, self.target, self.up);
        View::new(v, proj, self.eye)
    }
}
