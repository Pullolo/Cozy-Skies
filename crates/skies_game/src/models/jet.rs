//! Procedural fighter jet. PLACEHOLDER: simple boxes until the real model lands.
//! Body frame matches `skies_core::params`: +X right, +Y up, -Z forward, origin at the CG.
use crate::render::gpu::{DrawParams, Environment, Gpu, GpuMesh, View};
use crate::render::mesh::{rgb, MeshBuilder};
use macroquad::math::{Mat4, Quat, Vec3};
use skies_core::aircraft::{Aircraft, SurfaceState};
use skies_core::params::AircraftParams;

/// Everything about the aircraft's moving parts the renderer needs for one frame
#[derive(Clone, Debug, Default)]
pub struct JetPose {
    pub surfaces: SurfaceState,
    /// Per gear leg (nose, left main, right main): strut compression (m), wheel spin angle
    /// (rad), steering angle (rad)
    pub wheels: Vec<(f32, f32, f32)>,
    /// Engine spool 0..1 and afterburner 0..1 (nozzle glow / flame)
    pub spool: f32,
    pub afterburner: f32,
    /// Seconds (flame flicker)
    pub time: f32,
}

impl JetPose {
    pub fn from_aircraft(a: &Aircraft, time: f32) -> JetPose {
        JetPose {
            surfaces: a.surfaces,
            wheels: a.wheels.iter().map(|w| (w.compression, w.spin, w.steer)).collect(),
            spool: a.engine.spool,
            afterburner: a.engine.ab,
            time,
        }
    }
}

pub struct JetModel {
    body: GpuMesh,
    params: AircraftParams,
}

impl JetModel {
    pub fn new(gpu: &mut Gpu, params: &AircraftParams) -> JetModel {
        let mut m = MeshBuilder::new();
        let grey = rgb([0.62, 0.66, 0.70]);
        m.cube(Mat4::from_translation(Vec3::new(0.0, 0.0, -0.5)), Vec3::new(0.6, 0.6, 7.0), grey);
        m.cube(Mat4::from_translation(Vec3::new(0.0, 0.0, 0.5)), Vec3::new(4.9, 0.08, 1.4), grey);
        m.cube(Mat4::from_translation(Vec3::new(0.0, 0.0, 5.2)), Vec3::new(2.8, 0.06, 0.9), grey);
        m.cube(Mat4::from_translation(Vec3::new(0.0, 1.8, 5.0)), Vec3::new(0.06, 1.3, 1.2), grey);
        m.cube(Mat4::from_rotation_translation(Quat::IDENTITY, Vec3::new(0.0, 0.75, -4.4)), Vec3::new(0.4, 0.3, 1.2), rgb([0.3, 0.4, 0.5]));
        for g in &params.gear {
            let c = g.attach - Vec3::Y * g.length;
            m.cube(Mat4::from_translation(c), Vec3::new(g.wheel_width * 0.5, g.wheel_radius, g.wheel_radius), rgb([0.15, 0.15, 0.15]));
        }
        JetModel { body: gpu.upload(&m), params: params.clone() }
    }

    /// Draw at `model` (body -> world). `cockpit`: camera is inside (skip the canopy).
    pub fn draw(&self, gpu: &mut Gpu, view: &View, env: &Environment, model: Mat4, pose: &JetPose, cockpit: bool) {
        let _ = (pose, cockpit, &self.params);
        gpu.draw(&self.body, view, env, model, &DrawParams { gloss: 0.4, rim: 0.4, ..Default::default() }, false);
    }
}
