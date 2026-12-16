//! The whole planet as one coarse mesh (a subdivided cube pushed onto the sphere), coloured
//! from the same relief the physics uses (`skies_core::planet::elevation`): oceans, coasts,
//! lowlands, mountains with snow, ice towards the poles. Drawn before the detailed scenery
//! with its own deep projection; the home valley's scenery covers it where it exists.
use crate::render::gpu::{Gpu, GpuMesh};
use crate::render::mesh::{mix, MeshBuilder, MeshChunk, Vertex};
use macroquad::math::Vec3;
use skies_core::glam::DVec3;
use skies_core::planet::{self, RADIUS_F64};
use skies_core::terrain::Terrain;

/// Grid cells along a cube face edge
const N: usize = 160;

fn face_dir(face: usize, a: f64, b: f64) -> DVec3 {
    // a, b in -1..1; a mild warp evens out the cells
    let (a, b) = ((a * std::f64::consts::FRAC_PI_4).tan(), (b * std::f64::consts::FRAC_PI_4).tan());
    let v = match face {
        0 => DVec3::new(1.0, b, -a),
        1 => DVec3::new(-1.0, b, a),
        2 => DVec3::new(a, 1.0, -b),
        3 => DVec3::new(a, -1.0, b),
        4 => DVec3::new(a, b, 1.0),
        _ => DVec3::new(-a, b, -1.0),
    };
    v.normalize()
}

fn ground_color(u: DVec3, e: f32, slope: f32) -> [f32; 3] {
    // ice caps around the planet's X axis (home sits on its "equator" belt)
    let lat = u.x.abs() as f32;
    let ice = ((lat - 0.88) / 0.06).clamp(0.0, 1.0);
    let n = (planet_noise(u * 37.0) * 0.5 + 0.5) as f32;
    let lowland = mix([0.24, 0.38, 0.17], [0.36, 0.42, 0.20], n);
    let dry = mix([0.55, 0.48, 0.32], [0.45, 0.40, 0.28], n);
    // a dry belt across the middle latitudes on one side
    let desert = (((u.z as f32) * 1.6 - 0.2).clamp(0.0, 1.0) * (1.0 - lat * 1.2).clamp(0.0, 1.0)).powf(1.5);
    let mut c = mix(lowland, dry, desert);
    c = mix(c, [0.40, 0.37, 0.33], ((e - 1300.0) / 1100.0).clamp(0.0, 1.0));
    c = mix(c, [0.34, 0.32, 0.30], (slope * 4.0).clamp(0.0, 0.6));
    let snow = ((e - 2600.0) / 600.0).clamp(0.0, 1.0).max(ice);
    c = mix(c, [0.92, 0.94, 0.97], snow);
    // sand along the coast
    mix(c, [0.76, 0.70, 0.52], (1.0 - e / 25.0).clamp(0.0, 1.0) * (1.0 - snow))
}

fn ocean_color(u: DVec3, depth: f32) -> [f32; 3] {
    let lat = u.x.abs() as f32;
    let ice = ((lat - 0.9) / 0.05).clamp(0.0, 1.0);
    let c = mix([0.10, 0.36, 0.46], [0.03, 0.12, 0.30], (depth / 1500.0).clamp(0.0, 1.0).sqrt());
    mix(c, [0.86, 0.90, 0.95], ice)
}

fn planet_noise(p: DVec3) -> f64 {
    // cheap smooth variation for colours
    (p.x * 1.3 + (p.y * 0.7).sin() * 2.0).sin() * (p.z * 1.1 + (p.x * 0.9).cos()).cos()
}

fn build_face(t: &Terrain, face: usize) -> MeshChunk {
    let n1 = N + 1;
    let mut pos = Vec::with_capacity(n1 * n1);
    let mut info = Vec::with_capacity(n1 * n1);
    for j in 0..n1 {
        for i in 0..n1 {
            let u = face_dir(face, i as f64 / N as f64 * 2.0 - 1.0, j as f64 / N as f64 * 2.0 - 1.0);
            let e = planet::elevation(t, u);
            let water = e.water.is_some_and(|w| w > e.ground);
            let h = if water { e.water.unwrap() } else { e.ground };
            pos.push(u * (RADIUS_F64 + h as f64));
            info.push((u, e.ground, water));
        }
    }
    let mut chunk = MeshChunk { min: Vec3::splat(f32::MAX), max: Vec3::splat(f32::MIN), ..Default::default() };
    let at = |i: usize, j: usize| pos[j.min(N) * n1 + i.min(N)];
    for j in 0..n1 {
        for i in 0..n1 {
            let (u, g, water) = info[j * n1 + i];
            let p = pos[j * n1 + i];
            let du = at(i + 1, j) - at(i.saturating_sub(1), j);
            let dv = at(i, j + 1) - at(i, j.saturating_sub(1));
            let mut nrm = dv.cross(du).normalize();
            if nrm.dot(u) < 0.0 {
                nrm = -nrm;
            }
            let slope = (1.0 - nrm.dot(u)) as f32;
            let (col, a) = if water { (ocean_color(u, -g), 255u8) } else { (ground_color(u, g, slope), 0u8) };
            let c = [(col[0] * 255.0) as u8, (col[1] * 255.0) as u8, (col[2] * 255.0) as u8, a];
            let n = if water { u.as_vec3() } else { nrm.as_vec3() };
            let pf = p.as_vec3();
            chunk.min = chunk.min.min(pf);
            chunk.max = chunk.max.max(pf);
            chunk.vertices.push(Vertex { pos: pf.to_array(), normal: n.to_array(), color: c });
        }
    }
    // counter-clockwise seen from outside (back faces are culled)
    let (p0, p1, p2) = (pos[0], pos[1], pos[n1]);
    let flip = (p1 - p0).cross(p2 - p0).dot(p0) < 0.0;
    for j in 0..N {
        for i in 0..N {
            let a = (j * n1 + i) as u16;
            let b = a + 1;
            let c = a + n1 as u16;
            let d = c + 1;
            if flip {
                chunk.indices.extend_from_slice(&[a, c, b, b, c, d]);
            } else {
                chunk.indices.extend_from_slice(&[a, b, c, b, d, c]);
            }
        }
    }
    chunk
}

pub struct PlanetMesh {
    pub mesh: GpuMesh,
}

impl PlanetMesh {
    pub fn build(t: &Terrain, gpu: &mut Gpu) -> PlanetMesh {
        let t0 = std::time::Instant::now();
        let faces: Vec<MeshChunk> = std::thread::scope(|s| {
            let hs: Vec<_> = (0..6).map(|f| s.spawn(move || build_face(t, f))).collect();
            hs.into_iter().map(|h| h.join().expect("planet face")).collect()
        });
        let mb = MeshBuilder { chunks: faces };
        let mesh = gpu.upload(&mb);
        if std::env::var("SKIES_SCENE_STATS").is_ok() {
            println!("planet mesh: {} verts in {:.0} ms", mb.vertex_count(), t0.elapsed().as_secs_f32() * 1000.0);
        }
        PlanetMesh { mesh }
    }
}
