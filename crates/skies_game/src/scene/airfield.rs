//! The military airfield: paved surfaces (runway with paving lanes and rubber deposits in the
//! touchdown zones, blast pads, taxiways with fillets, concrete apron, shelter stubs, service
//! roads), ICAO-style paint, the lighting system (edge, threshold / end, approach with
//! sequenced flashers, PAPI, taxiway, stop-bar guard lights, obstacle lights), buildings from
//! the airfield list plus hardened shelters, radars, vehicles, fences and the windsock.
use super::buildings::{self as b, Frame};
use super::land::{smoothstep, yaw_facing};
use super::lights::{self, Light, LightKind};
use super::paint::Painter;
use super::terrain::decal_height;
use super::Stats;
use crate::render::gpu::{DrawParams, Environment, Gpu, GpuMesh, View};
use crate::render::mesh::{rgb, shade, MeshBuilder};
use macroquad::math::{Mat4, Quat, Vec2, Vec3};
use skies_core::airfield::{Airfield, BuildingKind};
use skies_core::noise::value2;
use skies_core::rng::{hash2, Rng};
use skies_core::terrain::Terrain;

const WHITE_PAINT: [f32; 3] = [0.90, 0.90, 0.87];
const YELLOW_PAINT: [f32; 3] = [0.92, 0.71, 0.15];
const TAXI_ASPHALT: [f32; 3] = [0.335, 0.335, 0.345];
const ROAD_ASPHALT: [f32; 3] = [0.31, 0.31, 0.32];
/// Fillet radius where taxiways meet
const FILLET: f32 = 22.0;
/// Lead-on / turn radius of taxiway centrelines
const TURN_R: f32 = 30.0;
/// Hardened shelter row (x of each), door line and size
const HAS_X: [f32; 4] = [560.0, 680.0, 800.0, 920.0];
const HAS_DOOR_Z: f32 = 272.0;
const HAS_SIZE: Vec3 = Vec3::new(12.5, 9.5, 17.0);
/// Perimeter fence and its gate
const FENCE: (Vec2, Vec2) = (Vec2::new(-1800.0, -330.0), Vec2::new(1800.0, 500.0));
const GATE_X: (f32, f32) = (61.0, 79.0);

pub struct AirfieldLayer {
    paved: GpuMesh,
    paint: GpuMesh,
    joints: GpuMesh,
    structures: GpuMesh,
    glass: GpuMesh,
    props: GpuMesh,
    sleeve: GpuMesh,
    sleeve_pivot: Vec3,
    antenna: GpuMesh,
    antenna_pivot: Vec3,
    pub lights: Vec<Light>,
}

/// Runway end frame: threshold point, unit vector into the runway, unit vector to the right
fn end_frame(af: &Airfield, end: usize) -> (Vec2, Vec2, Vec2) {
    let t = af.runway.threshold(end);
    let d = af.runway.dir();
    let u = if end == 0 { Vec2::new(d.x, d.z) } else { -Vec2::new(d.x, d.z) };
    (Vec2::new(t.x, t.z), u, Vec2::new(-u.y, u.x))
}

/// The taxiway links that join the runway (strips starting on its centreline)
fn links(af: &Airfield) -> Vec<(f32, f32)> {
    af.taxiways.iter().filter(|s| s.a.y.abs() < 1.0 && (s.a.x - s.b.x).abs() < 1.0).map(|s| (s.a.x, s.width)).collect()
}

fn parallel(af: &Airfield) -> Option<skies_core::airfield::Strip> {
    af.taxiways.iter().copied().filter(|s| (s.a.y - s.b.y).abs() < 1.0).max_by(|a, b| a.a.distance(a.b).total_cmp(&b.a.distance(b.b)))
}

/// Asphalt colour on the runway at along-track `a` (from the centre) and cross-track `c`
fn runway_color(af: &Airfield, a: f32, c: f32) -> [f32; 3] {
    let half = af.runway.length * 0.5;
    let base = [0.285, 0.29, 0.305];
    // paving lanes 7.5 m wide and 50 m bays, faint
    let lane = ((c + af.runway.width * 0.5) / 7.5).floor() as i32;
    let bay = ((a + half) / 50.0).floor() as i32;
    let mut f = 1.0 + (hash2(lane, 3, 77) - 0.5) * 0.06 + (hash2(lane, bay, 78) - 0.5) * 0.035;
    f += value2(a / 120.0, c / 30.0, 79) * 0.03;
    // less traffic towards the edges: lighter, weathered
    f += smoothstep(12.0, 21.0, c.abs()) * 0.07;
    let mut col = [base[0] * f, base[1] * f, base[2] * f];
    // rubber in both touchdown zones, concentrated in the main-gear tracks
    let r = rubber(af, a, c);
    col = super::land::mix3(col, [0.11, 0.11, 0.12], r);
    col
}

fn rubber(af: &Airfield, a: f32, c: f32) -> f32 {
    let half = af.runway.length * 0.5;
    let mut r = 0.0f32;
    for u in [a + half, half - a] {
        let prof = smoothstep(90.0, 260.0, u) * (1.0 - smoothstep(650.0, 1150.0, u)) * (0.75 + 0.25 * (1.0 - smoothstep(300.0, 700.0, u)));
        r = r.max(prof);
    }
    let track = (-((c.abs() - 4.5) / 2.6).powi(2)).exp() + 0.55 * (-(c / 1.6).powi(2)).exp();
    let streak = value2(a / 26.0, c / 0.9, 91) * 0.5 + 0.5;
    (r * track * (0.45 + 0.75 * streak)).clamp(0.0, 1.0) * 0.8
}

impl AirfieldLayer {
    pub fn build(t: &Terrain, gpu: &mut Gpu) -> AirfieldLayer {
        let af = &t.airfield;
        let elev = af.elevation;
        let ground = |x: f32, z: f32| if af.paved_distance(x, z) < 60.0 { elev } else { decal_height(t, x, z) };
        let mut lights = Vec::new();
        let paved = paved_mesh(t, &ground);
        let (paint, joints) = paint_mesh(t, &ground);
        let mut structures = MeshBuilder::new();
        let mut glass = MeshBuilder::new();
        let mut props = MeshBuilder::new();
        buildings(t, &mut structures, &mut glass, &mut props, &mut lights);
        light_system(t, &mut props, &mut lights);
        fences(t, &mut props);
        let pole_h = 6.5;
        let wp = af.windsock;
        let wy = t.height(wp.x, wp.z);
        props.begin_chunk();
        b::windsock_pole(&mut props, &Frame::new(Vec3::new(wp.x, wy, wp.z), 0.0), pole_h);
        let mut sleeve = MeshBuilder::new();
        b::windsock_sleeve(&mut sleeve);
        let mut antenna = MeshBuilder::new();
        b::radar_antenna(&mut antenna);
        let ap = Vec3::new(-385.0, 0.0, 285.0);
        let ah = 11.0;
        let ay = t.height(ap.x, ap.z);
        structures.begin_chunk();
        b::lattice_tower(&mut structures, &Frame::new(Vec3::new(ap.x, ay, ap.z), 0.3), ah);
        let antenna_pivot = Vec3::new(ap.x, ay + ah + 0.3, ap.z);
        lights.push(Light::new(antenna_pivot + Vec3::Y * 4.0, lights::RED, LightKind::Steady, 0.25, 7000.0));
        AirfieldLayer {
            paved: gpu.upload(&paved),
            paint: gpu.upload(&paint),
            joints: gpu.upload(&joints),
            structures: gpu.upload(&structures),
            glass: gpu.upload(&glass),
            props: gpu.upload(&props),
            sleeve: gpu.upload(&sleeve),
            sleeve_pivot: Vec3::new(wp.x, wy + pole_h, wp.z),
            antenna: gpu.upload(&antenna),
            antenna_pivot,
            lights,
        }
    }

    fn sleeve_model(&self, time: f32) -> Mat4 {
        // wind from about 070: the sock streams towards ~250, swinging and fluttering a bit
        let to = 250.0 + 9.0 * (time * 0.21).sin() + 4.0 * (time * 0.83).sin();
        let theta = (90.0 - to).to_radians();
        let droop = (14.0 + 5.0 * (time * 0.6).sin() + 2.0 * (time * 2.3).sin()).to_radians();
        Mat4::from_translation(self.sleeve_pivot) * Mat4::from_rotation_y(theta) * Mat4::from_rotation_z(-droop)
    }

    fn antenna_model(&self, time: f32) -> Mat4 {
        Mat4::from_translation(self.antenna_pivot) * Mat4::from_rotation_y(time * std::f32::consts::TAU / 4.5)
    }

    pub fn draw_shadow_casters(&self, gpu: &mut Gpu, light: &View, env: &Environment, time: f32) {
        let p = DrawParams::default();
        gpu.draw(&self.structures, light, env, Mat4::IDENTITY, &p, false);
        gpu.draw(&self.glass, light, env, Mat4::IDENTITY, &p, false);
        gpu.draw(&self.props, light, env, Mat4::IDENTITY, &p, false);
        gpu.draw(&self.sleeve, light, env, self.sleeve_model(time), &p, false);
        gpu.draw(&self.antenna, light, env, self.antenna_model(time), &p, false);
    }

    /// Paved surfaces and paint (decals with polygon offset)
    pub fn draw_ground(&self, gpu: &mut Gpu, view: &View, env: &Environment, st: &mut Stats) {
        // pulled towards the eye as well as offset: polygon offset alone is left to the
        // driver, and some keep the runway under the (equally flat) ground beneath it
        let flat = DrawParams { cast_shadow: false, pull: 0.002, ..Default::default() };
        gpu.set_polygon_offset(Some((-1.0, -4.0)));
        st.draw_mesh(gpu, &self.paved, view, env, &flat);
        let paint = DrawParams { pull: 0.003, ..flat };
        gpu.set_polygon_offset(Some((-2.0, -8.0)));
        st.draw_mesh(gpu, &self.paint, view, env, &paint);
        st.draw_mesh(gpu, &self.joints, view, env, &DrawParams { cull_dist: 900.0, ..paint });
        gpu.set_polygon_offset(None);
    }

    pub fn draw_objects(&self, gpu: &mut Gpu, view: &View, env: &Environment, time: f32, st: &mut Stats) {
        let solid = DrawParams { cull_dist: 16_000.0, ..Default::default() };
        st.draw_mesh(gpu, &self.structures, view, env, &solid);
        st.draw_mesh(gpu, &self.glass, view, env, &DrawParams { gloss: 0.9, cull_dist: 8000.0, ..Default::default() });
        st.draw_mesh(gpu, &self.props, view, env, &DrawParams { cull_dist: 2600.0, ..Default::default() });
        let near = DrawParams { cull_dist: 2500.0, ..Default::default() };
        st.draw_mesh_at(gpu, &self.sleeve, view, env, self.sleeve_model(time), &near, false);
        st.draw_mesh_at(gpu, &self.antenna, view, env, self.antenna_model(time), &DrawParams { cull_dist: 6000.0, ..Default::default() }, false);
    }

    pub fn draw_lights(&self, gpu: &mut Gpu, view: &View, env: &Environment, time: f32, st: &mut Stats) {
        lights::draw(gpu, view, env, &self.lights, time, st);
    }
}

/// Everything paved: runway, blast pads, taxiways + fillets, apron slabs, shelter stubs,
/// service roads, car park
fn paved_mesh(t: &Terrain, ground: &dyn Fn(f32, f32) -> f32) -> MeshBuilder {
    let af = &t.airfield;
    let mut p = Painter::new(ground);
    let rw = &af.runway;
    let half = rw.length * 0.5;
    let hw = rw.width * 0.5;
    let rc = Vec2::new(rw.center.x, rw.center.z);
    let (d, r) = (Vec2::new(rw.dir().x, rw.dir().z), Vec2::new(rw.right().x, rw.right().z));
    // runway: 10 m x 2.5 m grid, smooth colours (lanes, weathering, rubber)
    let na = (rw.length / 10.0).round() as usize;
    let nc = (rw.width / 2.5).round() as usize;
    let pt = |i: usize, j: usize| {
        let a = -half + rw.length * i as f32 / na as f32;
        let c = -hw + rw.width * j as f32 / nc as f32;
        (rc + d * a + r * c, rgb(runway_color(af, a, c)))
    };
    for i in 0..na {
        for j in 0..nc {
            let (p00, c00) = pt(i, j);
            let (p10, c10) = pt(i + 1, j);
            let (p11, c11) = pt(i + 1, j + 1);
            let (p01, c01) = pt(i, j + 1);
            p.tri3([p00, p10, p11], [c00, c10, c11]);
            p.tri3([p00, p11, p01], [c00, c11, c01]);
        }
    }
    // blast pads / overruns beyond both ends
    p.m.begin_chunk();
    for end in 0..2 {
        let (th, u, v) = end_frame(af, end);
        let pad = [0.33, 0.325, 0.315];
        for k in 0..6 {
            let (a0, a1) = (-60.0 + k as f32 * 10.0, -50.0 + k as f32 * 10.0);
            let tone = 1.0 + (hash2(k, end as i32, 5) - 0.5) * 0.06;
            p.quad([th + u * a0 - v * hw, th + u * a0 + v * hw, th + u * a1 + v * hw, th + u * a1 - v * hw], rgb(shade(pad, tone)));
        }
    }
    // taxiways: capsules, clipped where they enter the runway or the apron
    let taxi = rgb(TAXI_ASPHALT);
    let (alo, ahi) = af.apron;
    for s in &af.taxiways {
        let (mut a, mut bb) = (s.a, s.b);
        let dir = (bb - a).normalize_or_zero();
        let side = Vec2::new(-dir.y, dir.x) * s.width * 0.5;
        let in_runway = |q: Vec2| rw.contains(Vec3::new(q.x, 0.0, q.y));
        let in_apron = |q: Vec2| q.x >= alo.x && q.x <= ahi.x && q.y >= alo.y && q.y <= ahi.y;
        let mut caps = [true, true];
        if in_runway(a) {
            // slide the start out to the runway edge
            while in_runway(a) {
                a += dir * 0.5;
            }
            a = Vec2::new(a.x, (a.y / (hw)).signum() * hw);
            caps[0] = false;
        }
        if in_apron(bb) {
            bb = Vec2::new(bb.x, alo.y);
            caps[1] = false;
        }
        p.quad([a - side, a + side, bb + side, bb - side], taxi);
        for (k, c) in [a, bb].iter().enumerate() {
            if !caps[k] {
                continue;
            }
            let n = 10;
            let base = if k == 0 { -dir } else { dir };
            let bs = Vec2::new(-base.y, base.x);
            for q in 0..n {
                let (t0, t1) = (q as f32 / n as f32 * std::f32::consts::PI, (q + 1) as f32 / n as f32 * std::f32::consts::PI);
                let e0 = bs * t0.cos() + base * t0.sin();
                let e1 = bs * t1.cos() + base * t1.sin();
                p.tri(*c, *c + e0 * s.width * 0.5, *c + e1 * s.width * 0.5, taxi);
            }
        }
    }
    // fillets where links meet the runway and the parallel taxiway, and at the apron link
    let par = parallel(af);
    for (x, w) in links(af) {
        let e = w * 0.5;
        for sx in [-1.0f32, 1.0] {
            p.fillet(Vec2::new(x + sx * e, hw), Vec2::new(sx, 0.0), Vec2::new(0.0, 1.0), FILLET, taxi);
            if let Some(pt) = par {
                let z = pt.a.y - pt.width * 0.5;
                let inner = x + sx * (e + FILLET) > pt.a.x.min(pt.b.x) && x + sx * (e + FILLET) < pt.a.x.max(pt.b.x);
                if inner {
                    p.fillet(Vec2::new(x + sx * e, z), Vec2::new(sx, 0.0), Vec2::new(0.0, -1.0), FILLET, taxi);
                }
            }
        }
    }
    if let Some(pt) = par {
        let zs = pt.a.y + pt.width * 0.5;
        for s in &af.taxiways {
            // the apron link leaves the parallel taxiway southwards
            if (s.a.x - s.b.x).abs() < 1.0 && s.a.y > 1.0 {
                let e = s.width * 0.5;
                for sx in [-1.0f32, 1.0] {
                    p.fillet(Vec2::new(s.a.x + sx * e, zs), Vec2::new(sx, 0.0), Vec2::new(0.0, 1.0), FILLET, taxi);
                    p.fillet(Vec2::new(s.a.x + sx * e, alo.y), Vec2::new(sx, 0.0), Vec2::new(0.0, -1.0), FILLET * 0.8, taxi);
                }
            }
        }
        // shelter stubs with pads in front of the doors
        for &x in &HAS_X {
            p.area(Vec2::new(x - 9.0, pt.a.y), Vec2::new(x + 9.0, HAS_DOOR_Z - 18.0), 20.0, taxi);
            p.area(Vec2::new(x - 15.0, HAS_DOOR_Z - 18.0), Vec2::new(x + 15.0, HAS_DOOR_Z + 1.5), 10.0, rgb(shade(super::buildings::CONCRETE, 0.92)));
            for sx in [-1.0f32, 1.0] {
                p.fillet(Vec2::new(x + sx * 9.0, zs), Vec2::new(sx, 0.0), Vec2::new(0.0, 1.0), 14.0, taxi);
            }
        }
    }
    // apron: 10 m concrete slabs on a 5 m grid with smooth oil stains
    p.m.begin_chunk();
    let (nx, nz) = (((ahi.x - alo.x) / 5.0).round() as usize, ((ahi.y - alo.y) / 5.0).round() as usize);
    let stain = |q: Vec2| {
        let s = value2(q.x / 9.0, q.y / 9.0, 31) * 0.5 + 0.5;
        // most wear around the stands (the back half)
        let stands = smoothstep(alo.y + 30.0, alo.y + 70.0, q.y);
        1.0 - smoothstep(0.55, 0.95, s) * 0.16 * stands
    };
    for j in 0..nz {
        for i in 0..nx {
            let slab = hash2(i as i32 / 2, j as i32 / 2, 211);
            let base = shade([0.60, 0.595, 0.57], 0.95 + slab * 0.09);
            let q = |di: usize, dj: usize| Vec2::new(alo.x + (i + di) as f32 * 5.0, alo.y + (j + dj) as f32 * 5.0);
            let c = |di: usize, dj: usize| rgb(shade(base, stain(q(di, dj))));
            p.tri3([q(0, 0), q(1, 0), q(1, 1)], [c(0, 0), c(1, 0), c(1, 1)]);
            p.tri3([q(0, 0), q(1, 1), q(0, 1)], [c(0, 0), c(1, 1), c(0, 1)]);
        }
    }
    // service roads, building pads, car park (asphalt)
    p.m.begin_chunk();
    let road = rgb(ROAD_ASPHALT);
    p.area(Vec2::new(-335.0, 436.0), Vec2::new(345.0, 444.0), 20.0, road);
    p.area(Vec2::new(66.0, 444.0), Vec2::new(74.0, 500.0), 12.0, road);
    p.area(Vec2::new(246.0, 360.0), Vec2::new(254.0, 436.0), 12.0, road);
    p.area(Vec2::new(-335.0, 300.0), Vec2::new(-327.0, 436.0), 12.0, road);
    p.area(Vec2::new(-327.0, 300.0), Vec2::new(-260.0, 308.0), 12.0, road);
    p.area(Vec2::new(172.0, 386.0), Vec2::new(232.0, 420.0), 10.0, road);
    p.area(Vec2::new(-400.0, 265.0), Vec2::new(-370.0, 305.0), 10.0, rgb(shade(super::buildings::CONCRETE, 0.9)));
    p.m
}

/// Runway / taxiway / apron paint, plus the apron slab joints (separate, culled near)
fn paint_mesh(t: &Terrain, ground: &dyn Fn(f32, f32) -> f32) -> (MeshBuilder, MeshBuilder) {
    let af = &t.airfield;
    let rw = &af.runway;
    let half = rw.length * 0.5;
    let hw = rw.width * 0.5;
    let mut p = Painter::new(ground);
    // white paint, darkened where the rubber is
    let white_at = |q: Vec2| {
        let (a, c) = rw.local(Vec3::new(q.x, 0.0, q.y));
        rgb(super::land::mix3(WHITE_PAINT, [0.25, 0.25, 0.25], rubber(af, a, c) * 0.8))
    };
    let yellow = rgb(YELLOW_PAINT);
    for end in 0..2 {
        let (th, u, v) = end_frame(af, end);
        let at = |a: f32, l: f32| th + u * a + v * l;
        // threshold "piano keys"
        for k in 0..6 {
            let l0 = 1.8 + 3.2 * k as f32;
            for s in [-1.0f32, 1.0] {
                let c = at(21.0, s * (l0 + 0.8));
                p.rect(c, u, 30.0, 1.6, white_at(c));
            }
        }
        // designator, read by an aircraft landing in direction u
        p.text(rw.names[end], at(52.5, 0.0), u, v, 3.0, 9.0, 2.0, 0.9, rgb(WHITE_PAINT));
        // aiming point
        for s in [-1.0f32, 1.0] {
            let c = at(430.0, s * 14.0);
            p.rect(c, u, 60.0, 8.0, white_at(c));
        }
        // touchdown zone stripes
        for (a0, n) in [(150.0f32, 3), (300.0, 3), (600.0, 2), (750.0, 2), (900.0, 1), (1050.0, 1)] {
            for k in 0..n {
                let l = 10.9 + 3.3 * k as f32;
                for s in [-1.0f32, 1.0] {
                    let c = at(a0 + 11.25, s * l);
                    p.rect(c, u, 22.5, 1.8, white_at(c));
                }
            }
        }
        // blast pad chevrons (yellow, pointing at the threshold)
        for apex in [-6.0f32, -32.0] {
            for s in [-1.0f32, 1.0] {
                let a = at(apex, 0.0);
                let b2 = at(apex - 20.5, s * 20.5);
                p.seg(a, b2, 0.9, true, yellow);
            }
        }
    }
    // centreline dashes, 30 m paint / 20 m gap
    let rc = Vec2::new(rw.center.x, rw.center.z);
    let d = Vec2::new(rw.dir().x, rw.dir().z);
    let r = Vec2::new(rw.right().x, rw.right().z);
    let nd = ((half - 85.0) / 50.0).floor() as i32;
    for k in -nd..=nd {
        let c = rc + d * (k as f32 * 50.0);
        p.rect(c, d, 30.0, 0.9, white_at(c));
    }
    // side stripes, broken where taxiways join
    let lk = links(af);
    for s in [-1.0f32, 1.0] {
        let mut cuts: Vec<(f32, f32)> = if s > 0.0 { lk.iter().map(|&(x, w)| (x - w * 0.5 - FILLET, x + w * 0.5 + FILLET)).collect() } else { Vec::new() };
        cuts.sort_by(|a, b| a.0.total_cmp(&b.0));
        let mut a0 = -half;
        let l = s * (hw - 0.45);
        for (c0, c1) in cuts.iter().copied().chain(std::iter::once((half, half))) {
            if c0 > a0 {
                p.seg(rc + d * a0 + r * l, rc + d * c0 + r * l, 0.9, false, rgb(WHITE_PAINT));
            }
            a0 = c1;
        }
    }
    // taxiway centrelines with lead-on curves onto the runway centreline
    let par = parallel(af);
    let tz = par.map_or(180.0, |s| s.a.y);
    let xmin = par.map_or(-1360.0, |s| s.a.x.min(s.b.x));
    let xmax = par.map_or(1360.0, |s| s.a.x.max(s.b.x));
    let cw = 0.35;
    for &(x, _) in &lk {
        let west_end = (x - xmin).abs() < 1.0;
        let east_end = (x - xmax).abs() < 1.0;
        let top = if west_end || east_end { tz - TURN_R } else { tz };
        p.seg(Vec2::new(x, TURN_R), Vec2::new(x, top), cw, true, yellow);
        // onto the runway: towards the far end from the end links, both ways from the middle
        for dir in [-1.0f32, 1.0] {
            if (west_end && dir < 0.0) || (east_end && dir > 0.0) {
                continue;
            }
            let c = Vec2::new(x + dir * TURN_R, TURN_R);
            let (a0, a1) = if dir > 0.0 { (std::f32::consts::PI, 1.5 * std::f32::consts::PI) } else { (0.0, -0.5 * std::f32::consts::PI) };
            p.arc(c, TURN_R, a0, a1, cw, yellow);
            p.seg(Vec2::new(x + dir * TURN_R, 0.0), Vec2::new(x + dir * (TURN_R + 14.0), 0.0), cw, false, yellow);
        }
        // turns into the parallel taxiway
        for dir in [-1.0f32, 1.0] {
            if (west_end && dir < 0.0) || (east_end && dir > 0.0) {
                continue;
            }
            let c = Vec2::new(x + dir * TURN_R, tz - TURN_R);
            let (a0, a1) = if dir > 0.0 { (std::f32::consts::PI, 0.5 * std::f32::consts::PI) } else { (0.0, 0.5 * std::f32::consts::PI) };
            p.arc(c, TURN_R, a0, a1, cw, yellow);
        }
        // holding position (pattern A): solid lines on the taxiway side, dashed towards the runway
        let hz = 80.0;
        let w = 23.0 * 0.5 - 0.4;
        for (k, zoff) in [-1.35f32, -0.45, 0.45, 1.35].iter().enumerate() {
            let (a, b2) = (Vec2::new(x - w, hz + zoff), Vec2::new(x + w, hz + zoff));
            if k < 2 {
                p.dashed(a, b2, 0.45, 1.0, 0.9, yellow);
            } else {
                p.seg(a, b2, 0.45, false, yellow);
            }
        }
        // double edge lines between the fillets
        for s in [-1.0f32, 1.0] {
            for off in [11.5 - 0.35, 11.5 - 0.85] {
                p.seg(Vec2::new(x + s * off, hw + FILLET), Vec2::new(x + s * off, tz - 11.5 - FILLET), 0.22, false, yellow);
            }
        }
    }
    p.seg(Vec2::new(xmin + TURN_R, tz), Vec2::new(xmax - TURN_R, tz), cw, true, yellow);
    // parallel taxiway edge lines, broken at the junctions
    let mut north_cuts: Vec<(f32, f32)> = lk.iter().map(|&(x, w)| (x - w * 0.5 - FILLET, x + w * 0.5 + FILLET)).collect();
    let mut south_cuts: Vec<(f32, f32)> = HAS_X.iter().map(|&x| (x - 9.0 - 14.0, x + 9.0 + 14.0)).collect();
    south_cuts.push((-11.5 - FILLET, 11.5 + FILLET));
    north_cuts.sort_by(|a, b| a.0.total_cmp(&b.0));
    south_cuts.sort_by(|a, b| a.0.total_cmp(&b.0));
    for (side, cuts) in [(-1.0f32, north_cuts), (1.0, south_cuts)] {
        let mut x0 = xmin;
        for (c0, c1) in cuts.iter().copied().chain(std::iter::once((xmax, xmax))) {
            if c0 > x0 + 1.0 {
                for off in [11.5 - 0.35, 11.5 - 0.85] {
                    p.seg(Vec2::new(x0, tz + side * off), Vec2::new(c0, tz + side * off), 0.22, false, yellow);
                }
            }
            x0 = x0.max(c1);
        }
    }
    // apron link, taxilane and stands
    let (alo, ahi) = af.apron;
    let lane_z = alo.y + 22.0;
    p.seg(Vec2::new(0.0, tz + TURN_R), Vec2::new(0.0, lane_z), cw, true, yellow);
    for dir in [-1.0f32, 1.0] {
        p.arc(Vec2::new(dir * TURN_R, tz + TURN_R), TURN_R, if dir > 0.0 { std::f32::consts::PI } else { 0.0 }, if dir > 0.0 { 1.5 * std::f32::consts::PI } else { -0.5 * std::f32::consts::PI }, cw, yellow);
    }
    p.seg(Vec2::new(alo.x + 25.0, lane_z), Vec2::new(ahi.x - 25.0, lane_z), cw, true, yellow);
    let stands = [-200.0f32, -120.0, -40.0, 60.0];
    for (k, &x) in stands.iter().enumerate() {
        p.seg(Vec2::new(x, lane_z), Vec2::new(x, ahi.y - 26.0), cw, true, yellow);
        p.rect(Vec2::new(x, ahi.y - 26.0), Vec2::new(1.0, 0.0), 5.0, 0.6, yellow);
        // stand number, read from the cockpit of an aircraft taxiing in (facing +Z)
        p.text(&(k + 1).to_string(), Vec2::new(x - 7.0, lane_z + 14.0), Vec2::new(0.0, 1.0), Vec2::new(-1.0, 0.0), 1.8, 3.0, 0.6, 0.4, yellow);
        // wingtip clearance box (red/white)
        let red = rgb([0.75, 0.15, 0.12]);
        p.dashed(Vec2::new(x - 17.0, lane_z + 8.0), Vec2::new(x - 17.0, ahi.y - 4.0), 0.25, 2.0, 2.0, red);
        p.dashed(Vec2::new(x + 17.0, lane_z + 8.0), Vec2::new(x + 17.0, ahi.y - 4.0), 0.25, 2.0, 2.0, red);
    }
    // shelter lead-in lines
    for &x in &HAS_X {
        p.seg(Vec2::new(x, tz), Vec2::new(x, HAS_DOOR_Z - 3.0), cw, true, yellow);
    }
    // car park bays
    for k in 0..9 {
        let x = 174.0 + k as f32 * 6.5;
        p.seg(Vec2::new(x, 386.5), Vec2::new(x, 392.5), 0.15, false, rgb(WHITE_PAINT));
        p.seg(Vec2::new(x, 413.5), Vec2::new(x, 419.5), 0.15, false, rgb(WHITE_PAINT));
    }
    // apron slab joints
    let mut j = Painter::new(ground);
    let joint = rgb([0.42, 0.42, 0.41]);
    let mut x = alo.x + 10.0;
    while x < ahi.x - 1.0 {
        j.seg(Vec2::new(x, alo.y), Vec2::new(x, ahi.y), 0.12, false, joint);
        x += 10.0;
    }
    let mut z = alo.y + 10.0;
    while z < ahi.y - 1.0 {
        j.seg(Vec2::new(alo.x, z), Vec2::new(ahi.x, z), 0.12, false, joint);
        z += 10.0;
    }
    (p.m, j.m)
}

/// Buildings from the airfield list plus shelters, floodlight masts, vehicles, signs
fn buildings(t: &Terrain, s: &mut MeshBuilder, g: &mut MeshBuilder, props: &mut MeshBuilder, lights: &mut Vec<Light>) {
    let af = &t.airfield;
    let mut hangar_no = 0;
    let mut office_no = 0;
    for bl in &af.buildings {
        s.begin_chunk();
        g.begin_chunk();
        let base = Vec3::new(bl.pos.x, t.height(bl.pos.x, bl.pos.z), bl.pos.z);
        let f = Frame::new(base, bl.yaw);
        match bl.kind {
            BuildingKind::Hangar => {
                hangar_no += 1;
                let tint = 0.96 + 0.08 * hash2(hangar_no, 1, 9);
                b::hangar(s, &f, bl.size.x, bl.size.z, bl.size.y, &hangar_no.to_string(), tint);
                for z in [-bl.size.z, bl.size.z] {
                    lights.push(Light::new(f.p(0.0, bl.size.y + 0.4, z), lights::RED, LightKind::Steady, 0.22, 6000.0));
                }
            }
            BuildingKind::Tower => {
                let top = b::tower(s, g, &f, bl.size.y);
                lights.push(Light::new(top, lights::RED, LightKind::Steady, 0.3, 8000.0));
            }
            BuildingKind::Office => {
                let wall = [[0.83, 0.81, 0.74], [0.78, 0.79, 0.76], [0.84, 0.80, 0.68]][office_no % 3];
                b::office(s, g, &f, bl.size.x, bl.size.z, bl.size.y, wall, office_no == 0);
                office_no += 1;
            }
            BuildingKind::FuelTank => b::fuel_tank(s, &f, bl.size.x, bl.size.y),
            BuildingKind::Radar => {
                let top = b::radome(s, &f, bl.size.x, bl.size.y);
                lights.push(Light::new(top, lights::RED, LightKind::Steady, 0.25, 7000.0));
            }
        }
    }
    for &x in &HAS_X {
        s.begin_chunk();
        let z = HAS_DOOR_Z + HAS_SIZE.z + 1.2;
        let f = Frame::new(Vec3::new(x, t.height(x, z), z), 0.0);
        b::shelter(s, &f, HAS_SIZE.x, HAS_SIZE.z, HAS_SIZE.y);
    }
    // apron floodlight masts
    let (alo, ahi) = af.apron;
    props.begin_chunk();
    for p in [Vec2::new(alo.x - 8.0, alo.y + 4.0), Vec2::new(ahi.x + 8.0, alo.y + 4.0), Vec2::new(alo.x - 8.0, ahi.y - 6.0), Vec2::new(ahi.x + 8.0, alo.y + 50.0)] {
        let y = t.height(p.x, p.y);
        let f = Frame::new(Vec3::new(p.x, y, p.y), yaw_facing(Vec2::new(0.0, 305.0) - p));
        props.frustum(f.at(0.0, 11.0, 0.0), 0.35, 0.18, 11.0, 6, rgb([0.62, 0.63, 0.64]), rgb([0.6; 3]));
        f.bx(props, Vec3::new(-1.6, 21.6, -0.6), Vec3::new(1.6, 22.8, 0.2), [0.35, 0.36, 0.38]);
        f.bx(props, Vec3::new(-1.5, 21.7, -0.66), Vec3::new(1.5, 22.7, -0.6), [0.92, 0.92, 0.86]);
        lights.push(Light::new(f.p(0.0, 23.1, 0.0), lights::RED, LightKind::Steady, 0.2, 5000.0));
    }
    // vehicles
    props.begin_chunk();
    let mut rng = Rng::new(af.buildings.len() as u64 * 977 + 5);
    b::tanker(props, &Frame::new(Vec3::new(115.0, af.elevation, 318.0), 0.0));
    b::tanker(props, &Frame::new(Vec3::new(332.0, af.elevation, 445.0), std::f32::consts::FRAC_PI_2));
    b::fire_truck(props, &Frame::new(Vec3::new(203.0, af.elevation, 322.0), 0.0));
    b::fire_truck(props, &Frame::new(Vec3::new(222.0, af.elevation, 321.0), 0.05));
    b::tug(props, &Frame::new(Vec3::new(-126.0, af.elevation, 318.0), 2.9), [0.90, 0.72, 0.12]);
    b::tug(props, &Frame::new(Vec3::new(-30.0, af.elevation, 300.0), 1.2), [0.90, 0.72, 0.12]);
    b::car(props, &Frame::new(Vec3::new(236.0, af.elevation, 292.0), 0.4), [0.92, 0.76, 0.10]);
    let car_cols = [[0.75, 0.75, 0.76], [0.15, 0.17, 0.20], [0.55, 0.10, 0.10], [0.20, 0.30, 0.50], [0.85, 0.85, 0.83], [0.30, 0.32, 0.30], [0.42, 0.45, 0.48]];
    for k in 0..9 {
        for row in 0..2 {
            if !rng.chance(0.65) {
                continue;
            }
            let x = 177.25 + k as f32 * 6.5;
            let (z, yaw) = if row == 0 { (391.0, std::f32::consts::PI) } else { (415.0, 0.0) };
            let c = *rng.pick(&car_cols);
            b::car(props, &Frame::new(Vec3::new(x, af.elevation, z), yaw + rng.range(-0.05, 0.05)), c);
        }
    }
    // holding position signs (red, white text panel) beside each link
    props.begin_chunk();
    for (x, w) in links(af) {
        for s in [-1.0f32, 1.0] {
            let p = Vec3::new(x + s * (w * 0.5 + 6.0), af.elevation, 80.0);
            let f = Frame::new(p, std::f32::consts::PI);
            f.bx(props, Vec3::new(-1.6, 0.0, -0.08), Vec3::new(-1.45, 0.6, 0.08), [0.5, 0.5, 0.5]);
            f.bx(props, Vec3::new(1.45, 0.0, -0.08), Vec3::new(1.6, 0.6, 0.08), [0.5, 0.5, 0.5]);
            f.bx(props, Vec3::new(-1.7, 0.6, -0.15), Vec3::new(1.7, 1.55, 0.15), [0.72, 0.10, 0.08]);
            f.bx(props, Vec3::new(-1.3, 0.85, -0.17), Vec3::new(1.3, 1.3, 0.17), [0.92, 0.92, 0.9]);
        }
    }
    // glide slope antenna for runway 09 (north side, abeam the touchdown zone)
    props.begin_chunk();
    let gs = Vec3::new(af.runway.threshold(0).x + 300.0, 0.0, -125.0);
    let gy = t.height(gs.x, gs.z);
    let f = Frame::new(Vec3::new(gs.x, gy, gs.z), 0.0);
    props.cylinder(f.at(0.0, 8.0, 0.0), 0.18, 8.0, 6, rgb([0.85, 0.85, 0.84]), rgb([0.8; 3]));
    for y in [5.0f32, 9.5, 14.0] {
        f.bx(props, Vec3::new(-0.6, y, -0.9), Vec3::new(0.6, y + 0.9, -0.2), [0.92, 0.92, 0.9]);
    }
    f.bx(props, Vec3::new(2.0, -0.3, -2.0), Vec3::new(5.5, 2.6, 1.5), [0.80, 0.80, 0.74]);
    lights.push(Light::new(f.p(0.0, 16.3, 0.0), lights::RED, LightKind::Steady, 0.2, 5000.0));
}

/// Runway, approach and taxiway lights (glow list) with their physical fixtures
fn light_system(t: &Terrain, props: &mut MeshBuilder, lights: &mut Vec<Light>) {
    let af = &t.airfield;
    let rw = &af.runway;
    let half = rw.length * 0.5;
    let hw = rw.width * 0.5;
    let e = af.elevation;
    let on_pavement = |x: f32, z: f32| af.paved_distance(x, z) < 0.8 || links(af).iter().any(|&(lx, w)| (x - lx).abs() < w * 0.5 + FILLET && z > 0.0 && z < hw + FILLET);
    let v3 = |q: Vec2, y: f32| Vec3::new(q.x, y, q.y);
    // runway edge lights
    props.begin_chunk();
    let n = 48;
    for k in 0..n {
        let a = -half + rw.length * k as f32 / (n - 1) as f32;
        for s in [-1.0f32, 1.0] {
            let c = hw + 1.0;
            let p = rw.center + rw.dir() * a + rw.right() * (s * c);
            if !on_pavement(p.x, p.z) {
                b::light_fixture(props, Vec3::new(p.x, e, p.z), [0.95, 0.95, 0.9]);
            }
            lights.push(Light::new(Vec3::new(p.x, e + 0.4, p.z), lights::WHITE, LightKind::Steady, 0.2, 9000.0));
        }
    }
    for end in 0..2 {
        props.begin_chunk();
        let (th, u, v) = end_frame(af, end);
        let at = |a: f32, l: f32| th + u * a + v * l;
        // threshold / end bar across the runway (inset), wing bars outside
        let mut l = -hw + 1.5;
        while l <= hw - 1.4 {
            lights.push(Light::new(v3(at(-0.6, l), e + 0.12), lights::GREEN, LightKind::Threshold { out: -v3(u, 0.0) }, 0.22, 9000.0));
            l += 3.0;
        }
        for s in [-1.0f32, 1.0] {
            for k in 0..5 {
                let q = at(-0.6, s * (hw + 2.5 + k as f32 * 2.5));
                b::light_fixture(props, v3(q, e), [0.5, 0.95, 0.6]);
                lights.push(Light::new(v3(q, e + 0.4), lights::GREEN, LightKind::Directional { out: -v3(u, 0.0) }, 0.22, 9000.0));
            }
        }
        // approach lighting: centreline barrettes every 30 m out to 900 m, crossbar at 300 m,
        // sequenced flashers running in towards the threshold
        let stations: Vec<f32> = (2..=30).map(|k| k as f32 * 30.0).collect();
        let flashers = stations.iter().filter(|&&a| a >= 330.0).count();
        let mut fk = 0;
        for &dist in stations.iter().rev() {
            let c = at(-dist, 0.0);
            let gy = t.height(c.x, c.y).max(e - 2.0);
            let ly = gy.max(e) + 1.0 + dist / 900.0 * 1.2;
            let out = -v3(u, 0.0);
            // pole + crossbar
            props.cube(Mat4::from_translation(Vec3::new(c.x, (gy - 0.5 + ly) * 0.5, c.y)), Vec3::new(0.09, (ly - gy + 0.5) * 0.5, 0.09), rgb([0.85, 0.55, 0.15]));
            let bar_w = if (dist - 300.0).abs() < 1.0 { 15.5 } else { 2.4 };
            let rot = Quat::from_rotation_y(yaw_facing(u));
            props.cube(Mat4::from_rotation_translation(rot, Vec3::new(c.x, ly - 0.12, c.y)), Vec3::new(bar_w, 0.06, 0.06), rgb([0.85, 0.55, 0.15]));
            if bar_w > 3.0 {
                for s in [-1.0f32, 1.0] {
                    let q = at(-dist, s * 13.0);
                    props.cube(Mat4::from_translation(Vec3::new(q.x, (gy - 0.5 + ly) * 0.5, q.y)), Vec3::new(0.07, (ly - gy + 0.5) * 0.5, 0.07), rgb([0.85, 0.55, 0.15]));
                }
            }
            for k in -2..=2 {
                let q = at(-dist, k as f32 * 1.0);
                props.cube(Mat4::from_rotation_translation(rot, Vec3::new(q.x, ly, q.y)), Vec3::new(0.14, 0.1, 0.12), rgb([0.25, 0.25, 0.26]));
                lights.push(Light::new(v3(q, ly + 0.05), lights::WHITE, LightKind::Directional { out }, 0.2, 9000.0));
            }
            if bar_w > 3.0 {
                let mut l = 4.0;
                while l <= 15.0 {
                    for s in [-1.0f32, 1.0] {
                        let q = at(-dist, s * l);
                        lights.push(Light::new(v3(q, ly + 0.05), lights::WHITE, LightKind::Directional { out }, 0.2, 9000.0));
                    }
                    l += 1.5;
                }
            }
            if dist >= 330.0 {
                let period = 0.5;
                let step = period / (flashers as f32 + 4.0);
                let q = at(-dist, 0.0);
                props.cube(Mat4::from_translation(Vec3::new(q.x, ly + 0.35, q.y)), Vec3::new(0.12, 0.12, 0.12), rgb([0.3, 0.3, 0.32]));
                lights.push(Light::new(v3(q, ly + 0.5), [1.0, 1.0, 1.0], LightKind::Flash { period, phase: -(fk as f32) * step, on: step * 1.2 }, 0.45, 9000.0));
                fk += 1;
            }
        }
        // PAPI: four units on the left of the landing aircraft, abeam the aiming point
        let angles = [3.5f32, 3.1667, 2.8333, 2.5];
        for (k, ang) in angles.iter().enumerate() {
            let q = at(380.0, -(hw + 15.0 + 9.0 * k as f32));
            let f = Frame::new(v3(q, e), yaw_facing(-u));
            f.bx(props, Vec3::new(-1.3, -0.3, -0.9), Vec3::new(1.3, 0.05, 0.9), b::CONCRETE);
            f.bx(props, Vec3::new(-0.7, 0.3, -0.45), Vec3::new(0.7, 0.85, 0.45), [0.86, 0.86, 0.84]);
            for x in [-0.55f32, 0.55] {
                f.bx(props, Vec3::new(x - 0.06, 0.0, -0.2), Vec3::new(x + 0.06, 0.3, 0.2), [0.4, 0.4, 0.4]);
            }
            for x in [-0.35f32, 0.35] {
                f.bx(props, Vec3::new(x - 0.18, 0.42, -0.47), Vec3::new(x + 0.18, 0.72, -0.45), [0.2, 0.2, 0.22]);
            }
            lights.push(Light::new(f.p(0.0, 0.6, -0.5), lights::WHITE, LightKind::Papi { out: -v3(u, 0.0), angle: *ang }, 0.42, 9000.0));
        }
    }
    // taxiway edge lights (blue) along straight edges, off the pavement
    props.begin_chunk();
    let blue = |props: &mut MeshBuilder, lights: &mut Vec<Light>, p: Vec2| {
        if on_pavement(p.x, p.y) {
            return;
        }
        let y = t.height(p.x, p.y);
        b::light_fixture(props, Vec3::new(p.x, y, p.y), [0.3, 0.45, 0.95]);
        lights.push(Light::new(Vec3::new(p.x, y + 0.4, p.y), lights::BLUE, LightKind::Steady, 0.15, 3000.0));
    };
    for s in &af.taxiways {
        let (a, bb) = (s.a, s.b);
        let len = a.distance(bb);
        let dir = (bb - a) / len;
        let side = Vec2::new(-dir.y, dir.x) * (s.width * 0.5 + 1.2);
        let n = (len / 45.0).ceil().max(1.0) as usize;
        for k in 0..=n {
            let c = a + dir * (len * k as f32 / n as f32);
            for sd in [-1.0f32, 1.0] {
                let p = c + side * sd;
                // keep clear of junction mouths
                let near_mouth = af.taxiways.iter().any(|o| o.sd(p) < 0.5) || (p.y > 0.0 && p.y < hw + FILLET + 2.0) || HAS_X.iter().any(|&hx| (p.x - hx).abs() < 25.0 && p.y > 185.0);
                if !near_mouth {
                    blue(props, lights, p);
                }
            }
        }
    }
    let (alo, ahi) = af.apron;
    let mut x = alo.x;
    while x <= ahi.x + 0.1 {
        if x.abs() > 32.0 {
            blue(props, lights, Vec2::new(x, alo.y - 1.2));
        }
        x += 40.0;
    }
    for z in [alo.y + 20.0, alo.y + 60.0, ahi.y - 10.0] {
        blue(props, lights, Vec2::new(alo.x - 1.2, z));
        blue(props, lights, Vec2::new(ahi.x + 1.2, z));
    }
    // runway guard lights (wig-wag) at every holding point
    for (x, w) in links(af) {
        for s in [-1.0f32, 1.0] {
            let p = Vec3::new(x + s * (w * 0.5 + 2.5), e, 80.0 + 1.5);
            let f = Frame::new(p, 0.0);
            f.bx(props, Vec3::new(-0.05, 0.0, -0.05), Vec3::new(0.05, 0.7, 0.05), [0.4, 0.4, 0.4]);
            f.bx(props, Vec3::new(-0.55, 0.7, -0.2), Vec3::new(0.55, 1.05, 0.2), [0.9, 0.72, 0.1]);
            for (k, lx) in [-0.3f32, 0.3].iter().enumerate() {
                lights.push(Light::new(f.p(*lx, 0.88, -0.25), lights::YELLOW, LightKind::Flash { period: 1.0, phase: k as f32 * 0.5, on: 0.5 }, 0.17, 2500.0));
            }
        }
    }
}

/// Perimeter fence (posts + wires) with a gate on the south side
fn fences(t: &Terrain, props: &mut MeshBuilder) {
    let (lo, hi) = FENCE;
    let corners = [Vec2::new(lo.x, lo.y), Vec2::new(hi.x, lo.y), Vec2::new(hi.x, hi.y), Vec2::new(lo.x, hi.y)];
    let post = rgb([0.52, 0.53, 0.52]);
    let wire = rgb([0.40, 0.41, 0.42]);
    for k in 0..4 {
        let (a, bb) = (corners[k], corners[(k + 1) % 4]);
        let len = a.distance(bb);
        let dir = (bb - a) / len;
        let n = (len / 4.0).round() as usize;
        let mut prev: Option<Vec3> = None;
        for i in 0..=n {
            if i % 100 == 0 {
                props.begin_chunk();
            }
            let q = a + dir * (len * i as f32 / n as f32);
            let gate = k == 2 && q.x > GATE_X.0 && q.x < GATE_X.1;
            if gate {
                prev = None;
                continue;
            }
            let y = t.height(q.x, q.y);
            let p = Vec3::new(q.x, y, q.y);
            props.cube(Mat4::from_translation(p + Vec3::Y * 1.1), Vec3::new(0.05, 1.4, 0.05), post);
            if let Some(pp) = prev {
                for h in [0.3f32, 1.25, 2.2, 2.42] {
                    let (a3, b3) = (pp + Vec3::Y * h, p + Vec3::Y * h);
                    props.quad(a3, b3, b3 + Vec3::Y * 0.04, a3 + Vec3::Y * 0.04, wire);
                }
            }
            prev = Some(p);
        }
    }
}
