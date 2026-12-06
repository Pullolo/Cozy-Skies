//! Procedural F-35A Lightning II (generic low-visibility finish, no markings) with moving
//! control surfaces, landing gear, nozzle and afterburner.
//! Body frame matches `skies_core::params`: +X right, +Y up, -Z forward, origin at the CG.
//!
//! Every rigid part is one static mesh built in `new`, placed per frame with a Mat4 about its
//! hinge. Left-hand parts are mirrored meshes; their transforms are the right-hand transform
//! conjugated by the X mirror (`mirror_m`).
use super::{f35_body as body, f35_parts as parts, loft};
use crate::render::gpu::{DrawParams, Environment, Gpu, GpuMesh, View};
use crate::render::mesh::MeshBuilder;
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

/// A mesh plus the hinge it turns about (right-hand side)
struct Hinged {
    mesh: GpuMesh,
    left: GpuMesh,
    origin: Vec3,
    axis: Vec3,
}

impl Hinged {
    fn new(gpu: &mut Gpu, m: &MeshBuilder, origin: Vec3, axis: Vec3) -> Hinged {
        Hinged { mesh: gpu.upload(m), left: gpu.upload(&loft::mirrored(m)), origin, axis }
    }

    /// Right-hand transform for a rotation by `angle` about the hinge
    fn xf(&self, angle: f32) -> Mat4 {
        Mat4::from_translation(self.origin) * Mat4::from_quat(Quat::from_axis_angle(self.axis, angle)) * Mat4::from_translation(-self.origin)
    }
}

/// Mirror a right-hand part transform onto the left side
fn mirror_m(m: Mat4) -> Mat4 {
    let s = Mat4::from_scale(Vec3::new(-1.0, 1.0, 1.0));
    s * m * s
}

pub struct JetModel {
    body: GpuMesh,
    glass: GpuMesh,
    lef: Hinged,
    flaperon: Hinged,
    stab: Hinged,
    rudder: Hinged,
    params: AircraftParams,
}

const SKIN: DrawParams = DrawParams {
    tint: [1.0; 4],
    unlit: 0.0,
    rim: 0.35,
    fog: true,
    gloss: 0.22,
    ao_y: [0.0, 0.0],
    depth_bias: 0.0,
    cast_shadow: true,
    receive_shadow: true,
    cull_dist: 0.0,
    vertex_gloss: false,
    fog_max: 0.0,
};

impl JetModel {
    pub fn new(gpu: &mut Gpu, params: &AircraftParams) -> JetModel {
        if let Ok(p) = std::env::var("SKIES_DUMP_SECTIONS") {
            body::dump_sections(&p);
        }
        // ---------------------------------------------------------- airframe (rigid)
        let mut m = MeshBuilder::new();
        body::build_fuselage(&mut m);
        let canopy = body::canopy_rings();
        body::build_canopy_frame(&mut m, &canopy);
        let mut right = MeshBuilder::new();
        body::build_boom(&mut right);
        parts::build_wing_fixed(&mut right);
        parts::build_fin(&mut right);
        m.append(&right);
        m.append(&loft::mirrored(&right));
        parts::build_nozzle_shroud(&mut m, params.nozzle, params.nozzle_radius);
        let mut petals = MeshBuilder::new();
        parts::build_petals(&mut petals, params.nozzle, params.nozzle_radius, 0.0);
        m.append(&petals);
        let mut glass = MeshBuilder::new();
        body::build_glass(&mut glass, &canopy);

        // ---------------------------------------------------------- control surfaces
        let mut lef = MeshBuilder::new();
        let (lo, la) = parts::build_lef(&mut lef);
        let mut flp = MeshBuilder::new();
        let (fo, fa) = parts::build_flaperon(&mut flp);
        let mut stab = MeshBuilder::new();
        parts::build_stab(&mut stab);
        let mut rud = MeshBuilder::new();
        let (ro, ra) = parts::build_rudder(&mut rud);

        let n_tris: usize = [&m, &glass, &lef, &flp, &stab, &rud].iter().map(|b| b.chunks.iter().map(|c| c.indices.len() / 3).sum::<usize>()).sum();
        if std::env::var("SKIES_MODEL_STATS").is_ok() {
            println!("jet model: {n_tris} triangles (one side of mirrored parts)");
        }
        JetModel {
            body: gpu.upload(&m),
            glass: gpu.upload(&glass),
            lef: Hinged::new(gpu, &lef, lo, la),
            flaperon: Hinged::new(gpu, &flp, fo, fa),
            stab: Hinged::new(gpu, &stab, parts::STAB_PIVOT, Vec3::X),
            rudder: Hinged::new(gpu, &rud, ro, ra),
            params: params.clone(),
        }
    }

    fn draw_pair(gpu: &mut Gpu, view: &View, env: &Environment, model: Mat4, h: &Hinged, right: f32, left: f32, p: &DrawParams) {
        gpu.draw(&h.mesh, view, env, model * h.xf(right), p, false);
        gpu.draw(&h.left, view, env, model * mirror_m(h.xf(left)), p, false);
    }

    /// Opaque parts at `model` (body -> world). `cockpit`: the camera is at the pilot's eye.
    pub fn draw(&self, gpu: &mut Gpu, view: &View, env: &Environment, model: Mat4, pose: &JetPose, cockpit: bool) {
        let _ = (cockpit, &self.params);
        let s = &pose.surfaces;
        gpu.draw(&self.body, view, env, model, &SKIN, false);
        // leading-edge flaps droop with the flaps (rotation about the outboard axis: - = down)
        let lef = -s.flap * 0.75;
        Self::draw_pair(gpu, view, env, model, &self.lef, lef, lef, &SKIN);
        Self::draw_pair(gpu, view, env, model, &self.flaperon, s.flaperon_r, s.flaperon_l, &SKIN);
        Self::draw_pair(gpu, view, env, model, &self.stab, s.stab_r, s.stab_l, &SKIN);
        // rudders: + = trailing edges right; the airbrake toes them out (split rudders)
        let split = s.airbrake * 0.45;
        Self::draw_pair(gpu, view, env, model, &self.rudder, s.rudder + split, -s.rudder + split, &SKIN);
    }

    /// Translucent parts (canopy glass, afterburner flame); call after the opaque scene
    pub fn draw_alpha(&self, gpu: &mut Gpu, view: &View, env: &Environment, model: Mat4, pose: &JetPose, cockpit: bool) {
        let _ = pose;
        if !cockpit {
            gpu.draw(&self.glass, view, env, model, &DrawParams { rim: 0.9, gloss: 0.9, ..Default::default() }, true);
        }
    }
}
