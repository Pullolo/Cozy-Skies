//! Procedural F-35A Lightning II (generic low-visibility finish, no markings) with moving
//! control surfaces, landing gear, nozzle and afterburner.
//! Body frame matches `skies_core::params`: +X right, +Y up, -Z forward, origin at the CG.
//!
//! Every rigid part is one static mesh built in `new`, placed per frame with a Mat4 about its
//! hinge. Left-hand parts are mirrored meshes; their transforms are the right-hand transform
//! conjugated by the X mirror (`mirror_m`).
use super::{f35_body as body, f35_cockpit as pit, f35_details as details, f35_gear as gear, f35_parts as parts, loft};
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
        let pose = JetPose {
            surfaces: a.surfaces,
            wheels: a.wheels.iter().map(|w| (w.compression, w.spin, w.steer)).collect(),
            spool: a.engine.spool,
            afterburner: a.engine.ab,
            time,
        };
        match pose_test() {
            Some(t0) => pose.synthetic(time + t0),
            None => pose,
        }
    }

    /// `SKIES_POSE_TEST=1`: replace the live pose with a 12 s cycle exercising every moving
    /// part (gear down -> up -> down, all surfaces, airbrake, spool and afterburner, wheel
    /// spin / steer / compression). `SKIES_POSE_T=<s>` shifts the cycle (for screenshots).
    fn synthetic(mut self, t: f32) -> JetPose {
        use std::f32::consts::TAU;
        let w = |period: f32| (TAU * t / period).sin();
        let s = &mut self.surfaces;
        s.gear = 0.5 + 0.5 * (TAU * t / 12.0).cos();
        s.flap = 0.35 * (0.5 + 0.5 * w(7.0));
        s.aileron = 0.3 * w(3.0);
        s.flaperon_r = s.flap + s.aileron;
        s.flaperon_l = s.flap - s.aileron;
        s.stab_pitch = 0.3 * w(4.0);
        s.stab_r = s.stab_pitch - 0.12 * w(3.0);
        s.stab_l = s.stab_pitch + 0.12 * w(3.0);
        s.rudder = 0.45 * w(5.0);
        s.airbrake = w(9.0).max(0.0);
        self.spool = 0.55 + 0.45 * w(6.0);
        self.afterburner = (w(6.0) * 1.6 - 0.6).clamp(0.0, 1.0);
        let n = self.wheels.len().max(3);
        self.wheels = (0..n).map(|i| (0.12 + 0.08 * w(1.5 + i as f32 * 0.3), t * 6.0, if i == 0 { 0.5 * w(4.0) } else { 0.0 })).collect();
        self.time = t;
        self
    }
}

/// `SKIES_POSE_TEST` set: the synthetic pose's time offset (`SKIES_POSE_T`, default 0)
fn pose_test() -> Option<f32> {
    static TEST: std::sync::OnceLock<Option<f32>> = std::sync::OnceLock::new();
    *TEST.get_or_init(|| {
        std::env::var("SKIES_POSE_TEST").ok().filter(|v| v != "0")?;
        Some(std::env::var("SKIES_POSE_T").ok().and_then(|v| v.parse().ok()).unwrap_or(0.0))
    })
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

/// A right-hand mesh and its mirror image for the left side
struct Pair {
    right: GpuMesh,
    left: GpuMesh,
}

impl Pair {
    fn new(gpu: &mut Gpu, m: &MeshBuilder) -> Pair {
        Pair { right: gpu.upload(m), left: gpu.upload(&loft::mirrored(m)) }
    }

    fn side(&self, left: bool) -> &GpuMesh {
        if left {
            &self.left
        } else {
            &self.right
        }
    }
}

/// Landing gear meshes and their rig (indices into `JetPose::wheels`)
struct GearRig {
    nose_upper: GpuMesh,
    nose_lower: GpuMesh,
    nose_wheel: GpuMesh,
    main_upper: Pair,
    main_lower: Pair,
    main_wheel: Pair,
    nose_door: Hinged,
    main_door: Hinged,
    side_door: Hinged,
    /// Trunnion -> axle length of the nose leg, fully extended
    nose_len: f32,
    /// Main leg: unit direction trunnion -> axle hub and its length, fully extended
    main_dir: Vec3,
    main_len: f32,
    idx: [usize; 3],
}

fn smoothstep(e0: f32, e1: f32, x: f32) -> f32 {
    body::smoothstep(e0, e1, x)
}

/// Nozzle petal meshes from closed to fully open
const PETAL_STEPS: usize = 9;

pub struct JetModel {
    body: GpuMesh,
    gear: GearRig,
    petals: Vec<GpuMesh>,
    glow: GpuMesh,
    pit: GpuMesh,
    screens: GpuMesh,
    /// position lights red / green / white, formation strips
    lights: [GpuMesh; 4],
    pilot: GpuMesh,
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
    pull: 0.0,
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
        // nozzle petals at a few openings (picked per frame) and the hot section behind them
        let petals: Vec<GpuMesh> = (0..PETAL_STEPS)
            .map(|k| {
                let mut b = MeshBuilder::new();
                parts::build_petals(&mut b, params.nozzle, params.nozzle_radius, k as f32 / (PETAL_STEPS - 1) as f32);
                gpu.upload(&b)
            })
            .collect();
        let mut glow = MeshBuilder::new();
        parts::build_nozzle_glow(&mut glow, params.nozzle, params.nozzle_radius);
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

        details::build_details(&mut m);
        let lights = details::build_lights();

        // ---------------------------------------------------------- cockpit
        let mut pit_m = MeshBuilder::new();
        pit::build_cockpit(&mut pit_m);
        let mut screens = MeshBuilder::new();
        pit::build_screens(&mut screens);
        let mut pilot = MeshBuilder::new();
        pit::build_pilot(&mut pilot);

        // ---------------------------------------------------------- landing gear
        gear::build_bays(&mut m);
        let gear = Self::build_gear(gpu, params);

        let n_tris: usize = [&m, &glass, &lef, &flp, &stab, &rud].iter().map(|b| b.chunks.iter().map(|c| c.indices.len() / 3).sum::<usize>()).sum();
        if std::env::var("SKIES_MODEL_STATS").is_ok() {
            println!("jet model: {n_tris} triangles (one side of mirrored parts)");
        }
        JetModel {
            body: gpu.upload(&m),
            gear,
            petals,
            glow: gpu.upload(&glow),
            pit: gpu.upload(&pit_m),
            lights: [gpu.upload(&lights.red), gpu.upload(&lights.green), gpu.upload(&lights.white), gpu.upload(&lights.strips)],
            screens: gpu.upload(&screens),
            pilot: gpu.upload(&pilot),
            glass: gpu.upload(&glass),
            lef: Hinged::new(gpu, &lef, lo, la),
            flaperon: Hinged::new(gpu, &flp, fo, fa),
            stab: Hinged::new(gpu, &stab, parts::STAB_PIVOT, Vec3::X),
            rudder: Hinged::new(gpu, &rud, ro, ra),
            params: params.clone(),
        }
    }

    fn build_gear(gpu: &mut Gpu, params: &AircraftParams) -> GearRig {
        // physics legs: nose (x ~ 0), right main (x > 0), left main (x < 0)
        let find = |f: &dyn Fn(f32) -> bool| params.gear.iter().position(|g| f(g.attach.x));
        let ni = find(&|x| x.abs() < 0.1);
        let ri = find(&|x| x > 0.1);
        let li = find(&|x| x < -0.1);
        let nose_def = ni.map(|i| &params.gear[i]);
        let main_def = ri.map(|i| &params.gear[i]);
        let (nose_r, nose_w, nose_axle) = nose_def.map(|g| (g.wheel_radius, g.wheel_width, g.attach - Vec3::Y * g.length)).unwrap_or((0.30, 0.17, Vec3::new(0.0, -1.64, -5.4)));
        let (main_r, main_w, main_axle) = main_def.map(|g| (g.wheel_radius, g.wheel_width, g.attach - Vec3::Y * g.length)).unwrap_or((0.38, 0.24, Vec3::new(1.6, -1.55, 0.55)));
        let hub = main_axle - Vec3::X * gear::MAIN_HUB_OFFSET;
        let main_vec = hub - gear::MAIN_TRUNNION;

        let mut b = MeshBuilder::new();
        gear::build_wheel(&mut b, nose_r, nose_w, false);
        let nose_wheel = gpu.upload(&b);
        let mut b = MeshBuilder::new();
        gear::build_wheel(&mut b, main_r, main_w, true);
        let main_wheel = Pair::new(gpu, &b);
        let mut b = MeshBuilder::new();
        gear::build_nose_upper(&mut b);
        let nose_upper = gpu.upload(&b);
        let mut b = MeshBuilder::new();
        gear::build_nose_lower(&mut b, nose_w);
        let nose_lower = gpu.upload(&b);
        let mut b = MeshBuilder::new();
        gear::build_main_upper(&mut b);
        let main_upper = Pair::new(gpu, &b);
        let mut b = MeshBuilder::new();
        gear::build_main_lower(&mut b);
        let main_lower = Pair::new(gpu, &b);
        let mut b = MeshBuilder::new();
        let (o, a) = gear::build_nose_door(&mut b);
        let nose_door = Hinged::new(gpu, &b, o, a);
        let mut b = MeshBuilder::new();
        let (o, a) = gear::build_main_door(&mut b);
        let main_door = Hinged::new(gpu, &b, o, a);
        let mut b = MeshBuilder::new();
        let (o, a) = gear::build_side_door(&mut b);
        let side_door = Hinged::new(gpu, &b, o, a);
        GearRig {
            nose_upper,
            nose_lower,
            nose_wheel,
            main_upper,
            main_lower,
            main_wheel,
            nose_door,
            main_door,
            side_door,
            nose_len: gear::NOSE_TRUNNION.y - nose_axle.y,
            main_dir: main_vec.normalize(),
            main_len: main_vec.length(),
            idx: [ni.unwrap_or(0), ri.unwrap_or(2), li.unwrap_or(1)],
        }
    }

    /// Landing gear: doors (always; they close the bays), legs and wheels while not stowed.
    /// Sequence over `gear` 0 (up) .. 1 (down): doors open in the first fifth, the legs swing
    /// in the middle, the main wheel doors close again in the last fifth.
    fn draw_gear(&self, gpu: &mut Gpu, view: &View, env: &Environment, model: Mat4, pose: &JetPose, shadow: bool) {
        let r = &self.gear;
        let g = pose.surfaces.gear.clamp(0.0, 1.0);
        let doors = smoothstep(0.0, 0.2, g);
        let wheel_doors = doors * (1.0 - smoothstep(0.8, 1.0, g));
        let leg = smoothstep(0.2, 0.8, g);
        let p = &SKIN;
        let nd = gear::NOSE_DOOR_OPEN * doors;
        Self::draw_pair(gpu, view, env, model, &r.nose_door, nd, nd, p);
        let md = gear::MAIN_DOOR_OPEN * wheel_doors;
        Self::draw_pair(gpu, view, env, model, &r.main_door, md, md, p);
        let sd = gear::SIDE_DOOR_OPEN * doors;
        Self::draw_pair(gpu, view, env, model, &r.side_door, sd, sd, p);
        if g <= 0.0 {
            return;
        }
        let wheel = |i: usize| pose.wheels.get(i).copied().unwrap_or((0.0, 0.0, 0.0));
        let gp = DrawParams { gloss: 0.45, rim: 0.2, ..SKIN };
        // nose: forward retraction about X at the trunnion; the lower leg slides (compression,
        // shortening while stowed) and steers about the leg axis
        let (c, spin, steer) = wheel(r.idx[0]);
        let ret = Mat4::from_translation(gear::NOSE_TRUNNION) * Mat4::from_rotation_x(gear::NOSE_RETRACT * (1.0 - leg));
        let lower = ret * Mat4::from_translation(Vec3::NEG_Y * (r.nose_len - c.max(0.0) - gear::NOSE_SHORTEN * (1.0 - leg))) * Mat4::from_rotation_y(-steer);
        gpu.draw(&r.nose_upper, view, env, model * ret, &gp, false);
        gpu.draw(&r.nose_wheel, view, env, model * lower * Mat4::from_rotation_x(-spin), &gp, false);
        if !shadow {
            gpu.draw(&r.nose_lower, view, env, model * lower, &gp, false);
        }
        // mains: inward retraction about Z at the trunnion; the splayed leg slides along its
        // axis so the (upright) wheel's height matches the physics compression
        let q = Mat4::from_quat(gear::down_to(r.main_dir));
        let cos = (-r.main_dir.y).max(0.3);
        for (k, left) in [(1usize, false), (2usize, true)] {
            let (c, spin, _) = wheel(r.idx[k]);
            let ret = Mat4::from_translation(gear::MAIN_TRUNNION) * Mat4::from_rotation_z(gear::MAIN_RETRACT * (1.0 - leg));
            let hub = r.main_dir * (r.main_len - c.max(0.0) / cos - gear::MAIN_SHORTEN * (1.0 - leg));
            let upper = ret * q;
            let lower = ret * Mat4::from_translation(hub) * q;
            let wheel = ret * Mat4::from_translation(hub + Vec3::X * gear::MAIN_HUB_OFFSET) * Mat4::from_rotation_x(-spin);
            let mirror = |m: Mat4| if left { mirror_m(m) } else { m };
            gpu.draw(r.main_upper.side(left), view, env, model * mirror(upper), &gp, false);
            gpu.draw(r.main_wheel.side(left), view, env, model * mirror(wheel), &gp, false);
            if !shadow {
                gpu.draw(r.main_lower.side(left), view, env, model * mirror(lower), &gp, false);
            }
        }
    }

    #[allow(clippy::too_many_arguments)]
    fn draw_pair(gpu: &mut Gpu, view: &View, env: &Environment, model: Mat4, h: &Hinged, right: f32, left: f32, p: &DrawParams) {
        gpu.draw(&h.mesh, view, env, model * h.xf(right), p, false);
        gpu.draw(&h.left, view, env, model * mirror_m(h.xf(left)), p, false);
    }

    /// Opaque parts at `model` (body -> world). `cockpit`: the camera is at the pilot's eye.
    pub fn draw(&self, gpu: &mut Gpu, view: &View, env: &Environment, model: Mat4, pose: &JetPose, cockpit: bool) {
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
        let shadow = gpu.in_shadow_pass();
        self.draw_gear(gpu, view, env, model, pose, shadow);
        if !shadow {
            // cockpit (seen through the glass from outside too); the pilot only from outside
            let pit_p = DrawParams { gloss: 0.1, cast_shadow: false, ..Default::default() };
            gpu.draw(&self.pit, view, env, model, &pit_p, false);
            let glow = 0.8 + 0.5 * env.night;
            gpu.draw(&self.screens, view, env, model, &DrawParams { tint: [glow, glow, glow, 1.0], unlit: 1.0, cast_shadow: false, ..Default::default() }, false);
            if !cockpit {
                gpu.draw(&self.pilot, view, env, model, &pit_p, false);
            }
            // dim position lights and formation strips (brighter at night)
            let k = 0.9 + 1.2 * env.night;
            let cols = [[1.4 * k, 0.15 * k, 0.12 * k], [0.15 * k, 1.3 * k, 0.5 * k], [1.2 * k, 1.2 * k, 1.15 * k], [0.3 * k, 0.45 * k, 0.25 * k]];
            for (mesh, c) in self.lights.iter().zip(cols) {
                gpu.draw(mesh, view, env, model, &DrawParams { tint: [c[0], c[1], c[2], 1.0], unlit: 1.0, cast_shadow: false, ..Default::default() }, false);
            }
        }
        // nozzle: the petals close as thrust rises to military power and open again in
        // afterburner; the hot section glows with spool and afterburner
        let ab = pose.afterburner.clamp(0.0, 1.0);
        let open = (ab + (1.0 - pose.spool.clamp(0.0, 1.0)) * 0.55).clamp(0.0, 1.0);
        let k = (open * (PETAL_STEPS - 1) as f32).round() as usize;
        gpu.draw(&self.petals[k.min(PETAL_STEPS - 1)], view, env, model, &SKIN, false);
        if !shadow {
            // a dull red heat glow deep inside (visible mostly at night), bright in afterburner
            let spool = pose.spool.clamp(0.0, 1.0);
            let flick = 1.0 + 0.08 * ab * (pose.time * 41.0).sin();
            let e = ((0.05 + 0.2 * spool * spool) * (1.0 + 3.0 * env.night) + 2.2 * ab) * flick;
            let tint = [e, e * (0.3 + 0.35 * ab), e * (0.1 + 0.3 * ab), 1.0];
            gpu.draw(&self.glow, view, env, model, &DrawParams { tint, unlit: 1.0, cast_shadow: false, ..Default::default() }, false);
        }
    }

    /// Translucent parts (canopy glass, afterburner flame); call after the opaque scene
    pub fn draw_alpha(&self, gpu: &mut Gpu, view: &View, env: &Environment, model: Mat4, pose: &JetPose, cockpit: bool) {
        let mut flame = MeshBuilder::new();
        parts::build_flame(&mut flame, self.params.nozzle, self.params.nozzle_radius, pose.afterburner, pose.time);
        let flame_p = DrawParams { tint: [1.7, 1.55, 1.45, 1.0], unlit: 1.0, cast_shadow: false, receive_shadow: false, ..Default::default() };
        let glass_p = DrawParams { rim: 0.9, gloss: 0.9, ..Default::default() };
        // farther first (no depth writes in the alpha pass)
        let d_glass = (model.transform_point3(Vec3::new(0.0, 1.0, -4.8)) - view.eye).length();
        let d_flame = (model.transform_point3(self.params.nozzle + Vec3::Z * 2.0) - view.eye).length();
        // from inside only a faint tint of the gold coating
        let glass_p = if cockpit { DrawParams { tint: [1.0, 1.0, 1.0, 0.16], rim: 0.0, gloss: 0.3, ..glass_p } } else { glass_p };
        if d_flame > d_glass {
            gpu.draw_builder(&flame, view, env, model, &flame_p, 1);
        }
        gpu.draw(&self.glass, view, env, model, &glass_p, true);
        if d_flame <= d_glass {
            gpu.draw_builder(&flame, view, env, model, &flame_p, 1);
        }
    }
}
