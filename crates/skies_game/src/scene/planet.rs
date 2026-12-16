//! The whole planet as one coarse mesh (a subdivided cube pushed onto the sphere), coloured
//! from the same relief the physics uses (`skies_core::planet::elevation`): oceans, coasts,
//! lowlands, mountains with snow, ice towards the poles. Drawn before the detailed scenery
//! with its own deep projection; the home valley's scenery covers it where it exists.
use crate::render::gpu::{Gpu, GpuMesh};
use crate::render::mesh::{mix, MeshBuilder, MeshChunk, Vertex};
use macroquad::math::Vec3;
use skies_core::glam::DVec3;
use skies_core::planet::{self, Relief, RADIUS_F64};
use skies_core::universe::WorldKind;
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

/// Colours of a world: ground by height, seas, caps, and its sky
#[derive(Clone, Copy, Debug)]
pub struct PlanetLook {
    pub low: [[f32; 3]; 2],
    pub dry: [[f32; 3]; 2],
    pub rock: [f32; 3],
    pub snow: [f32; 3],
    pub rock_line: f32,
    pub snow_line: f32,
    pub coast: [f32; 3],
    pub shallow: [f32; 3],
    pub deep: [f32; 3],
    /// Dry basins below sea level (salt flats, ice, lava lakes)
    pub basin: [f32; 3],
    /// Ice caps from this |planet X| (above 1: none)
    pub ice_lat: f32,
    /// Strength of the dry belt
    pub desert: f32,
    pub sky_top: [f32; 3],
    pub sky_horizon: [f32; 3],
    pub fog: [f32; 3],
    pub air: [f32; 3],
    /// Clouds: sunlit and shadowed colour, how much of the sky they cover (0..1) and the
    /// height of their base above the ground (m)
    pub cloud_lit: [f32; 3],
    pub cloud_shadow: [f32; 3],
    pub cloud_cover: f32,
    pub cloud_base: f32,
}

impl PlanetLook {
    pub fn of(kind: WorldKind) -> PlanetLook {
        let home = PlanetLook {
            low: [[0.24, 0.38, 0.17], [0.36, 0.42, 0.20]],
            dry: [[0.55, 0.48, 0.32], [0.45, 0.40, 0.28]],
            rock: [0.40, 0.37, 0.33],
            snow: [0.92, 0.94, 0.97],
            rock_line: 1300.0,
            snow_line: 2600.0,
            coast: [0.76, 0.70, 0.52],
            shallow: [0.10, 0.36, 0.46],
            deep: [0.03, 0.12, 0.30],
            basin: [0.70, 0.66, 0.58],
            ice_lat: 0.88,
            desert: 1.0,
            sky_top: [0.27, 0.50, 0.88],
            sky_horizon: [0.76, 0.85, 0.95],
            fog: [0.74, 0.82, 0.92],
            air: [0.30, 0.55, 1.0],
            cloud_lit: [1.0, 0.985, 0.95],
            cloud_shadow: [0.52, 0.57, 0.67],
            cloud_cover: 0.5,
            cloud_base: 1500.0,
        };
        match kind {
            WorldKind::Verdant => home,
            WorldKind::Ocean => PlanetLook {
                low: [[0.20, 0.46, 0.22], [0.30, 0.52, 0.26]],
                shallow: [0.08, 0.48, 0.56],
                deep: [0.02, 0.14, 0.38],
                coast: [0.88, 0.82, 0.62],
                desert: 0.0,
                ice_lat: 0.93,
                sky_top: [0.22, 0.52, 0.92],
                sky_horizon: [0.72, 0.88, 0.97],
                fog: [0.70, 0.84, 0.94],
                air: [0.25, 0.62, 1.0],
                cloud_cover: 0.62,
                cloud_base: 1100.0,
                ..home
            },
            WorldKind::Desert => PlanetLook {
                low: [[0.80, 0.56, 0.32], [0.74, 0.48, 0.28]],
                dry: [[0.88, 0.66, 0.40], [0.70, 0.44, 0.26]],
                rock: [0.56, 0.36, 0.24],
                snow: [0.90, 0.80, 0.66],
                rock_line: 900.0,
                snow_line: 4500.0,
                basin: [0.93, 0.88, 0.78],
                desert: 1.0,
                ice_lat: 0.97,
                sky_top: [0.62, 0.52, 0.66],
                sky_horizon: [0.98, 0.80, 0.62],
                fog: [0.95, 0.80, 0.64],
                air: [1.0, 0.62, 0.38],
                cloud_lit: [1.0, 0.92, 0.80],
                cloud_shadow: [0.70, 0.56, 0.50],
                cloud_cover: 0.2,
                cloud_base: 3200.0,
                ..home
            },
            WorldKind::Ice => PlanetLook {
                low: [[0.86, 0.90, 0.95], [0.78, 0.84, 0.92]],
                dry: [[0.70, 0.78, 0.88], [0.80, 0.86, 0.93]],
                rock: [0.50, 0.55, 0.62],
                snow: [0.97, 0.98, 1.0],
                rock_line: 1600.0,
                snow_line: 1800.0,
                basin: [0.55, 0.75, 0.90],
                coast: [0.80, 0.88, 0.96],
                desert: 0.0,
                ice_lat: 0.0,
                sky_top: [0.42, 0.62, 0.90],
                sky_horizon: [0.84, 0.92, 0.98],
                fog: [0.86, 0.92, 0.98],
                air: [0.50, 0.75, 1.0],
                cloud_lit: [0.97, 0.99, 1.0],
                cloud_shadow: [0.58, 0.66, 0.80],
                cloud_cover: 0.5,
                cloud_base: 900.0,
                ..home
            },
            WorldKind::Lava => PlanetLook {
                low: [[0.16, 0.14, 0.14], [0.22, 0.17, 0.15]],
                dry: [[0.28, 0.22, 0.20], [0.20, 0.16, 0.15]],
                rock: [0.30, 0.28, 0.28],
                snow: [0.55, 0.52, 0.50],
                rock_line: 1000.0,
                snow_line: 3600.0,
                basin: [1.0, 0.38, 0.08],
                coast: [0.95, 0.45, 0.12],
                desert: 0.0,
                ice_lat: 2.0,
                sky_top: [0.30, 0.18, 0.20],
                sky_horizon: [0.80, 0.45, 0.32],
                fog: [0.62, 0.38, 0.30],
                air: [1.0, 0.42, 0.25],
                cloud_lit: [0.58, 0.52, 0.50],
                cloud_shadow: [0.24, 0.19, 0.19],
                cloud_cover: 0.45,
                cloud_base: 2600.0,
                ..home
            },
            WorldKind::Toxic => PlanetLook {
                low: [[0.62, 0.52, 0.22], [0.52, 0.40, 0.30]],
                dry: [[0.55, 0.38, 0.48], [0.62, 0.45, 0.36]],
                rock: [0.40, 0.30, 0.38],
                snow: [0.86, 0.84, 0.62],
                shallow: [0.55, 0.62, 0.18],
                deep: [0.22, 0.30, 0.10],
                coast: [0.80, 0.72, 0.32],
                desert: 0.6,
                ice_lat: 2.0,
                sky_top: [0.62, 0.58, 0.30],
                sky_horizon: [0.92, 0.86, 0.52],
                fog: [0.88, 0.82, 0.50],
                air: [0.95, 0.85, 0.35],
                cloud_lit: [0.94, 0.96, 0.62],
                cloud_shadow: [0.50, 0.57, 0.30],
                cloud_cover: 0.58,
                cloud_base: 1800.0,
                ..home
            },
        }
    }
}

/// Colour of the ground or sea at direction `u` (planet frame) with elevation `e`
pub fn surface_color(u: DVec3, e: f32, water: bool, slope: f32, l: &PlanetLook) -> [f32; 3] {
    if water {
        ocean_color(u, -e, l)
    } else {
        ground_color(u, e, slope, l)
    }
}

fn ground_color(u: DVec3, e: f32, slope: f32, l: &PlanetLook) -> [f32; 3] {
    // ice caps around the planet's X axis (home sits on its "equator" belt)
    let lat = u.x.abs() as f32;
    let ice = ((lat - l.ice_lat) / 0.06).clamp(0.0, 1.0);
    let n = (planet_noise(u * 37.0) * 0.5 + 0.5) as f32;
    let lowland = mix(l.low[0], l.low[1], n);
    let dry = mix(l.dry[0], l.dry[1], n);
    // a dry belt across the middle latitudes on one side
    let desert = (((u.z as f32) * 1.6 - 0.2).clamp(0.0, 1.0) * (1.0 - lat * 1.2).clamp(0.0, 1.0)).powf(1.5) * l.desert;
    let mut c = mix(lowland, dry, desert.min(1.0));
    c = mix(c, l.rock, ((e - l.rock_line) / 1100.0).clamp(0.0, 1.0));
    c = mix(c, l.rock, (slope * 4.0).clamp(0.0, 0.6));
    let snow = ((e - l.snow_line) / 600.0).clamp(0.0, 1.0).max(ice);
    c = mix(c, l.snow, snow);
    // dry basins below sea level
    c = mix(c, l.basin, (-e / 250.0).clamp(0.0, 1.0));
    // sand along the coast
    mix(c, l.coast, (1.0 - e.abs() / 25.0).clamp(0.0, 1.0) * (1.0 - snow))
}

fn ocean_color(u: DVec3, depth: f32, l: &PlanetLook) -> [f32; 3] {
    let lat = u.x.abs() as f32;
    let ice = ((lat - l.ice_lat - 0.02) / 0.05).clamp(0.0, 1.0);
    let c = mix(l.shallow, l.deep, (depth / 1500.0).clamp(0.0, 1.0).sqrt());
    mix(c, [0.86, 0.90, 0.95], ice)
}

/// Cloud cover at direction `u` (planet frame) on a world: 0 clear .. 1 overcast. The same
/// value noise as the planet shader's cloud layer (`PLANET_FS`), so the cumulus near the
/// ground sit where the layer seen from above has its clouds
pub fn cloud_density(u: DVec3, seed: f32, cover: f32) -> f32 {
    let p = u.as_vec3() * CLOUD_SCALE + Vec3::splat(seed);
    let n = (cloud_noise(p) * 0.5 + cloud_noise(p * 2.03) * 0.25 + cloud_noise(p * 4.01) * 0.125 + cloud_noise(p * 8.0) * 0.0625) / 0.9375;
    let th = 0.72 - 0.42 * cover;
    let x = ((n - th + 0.08) / 0.16).clamp(0.0, 1.0);
    x * x * (3.0 - 2.0 * x)
}

/// Scale of the cloud noise on the unit sphere (one cell about 70 km)
pub const CLOUD_SCALE: f32 = 9.0;

fn cloud_hash(p: Vec3) -> f32 {
    let mut q = Vec3::new(fract(p.x * 0.1031), fract(p.y * 0.1031), fract(p.z * 0.1031));
    let d = q.dot(Vec3::new(q.z, q.y, q.x) + Vec3::splat(31.32));
    q += Vec3::splat(d);
    fract((q.x + q.y) * q.z)
}

fn fract(x: f32) -> f32 {
    x - x.floor()
}

fn cloud_noise(p: Vec3) -> f32 {
    let i = p.floor();
    let f = p - i;
    let u = f * f * (Vec3::splat(3.0) - 2.0 * f);
    let h = |x: f32, y: f32, z: f32| cloud_hash(i + Vec3::new(x, y, z));
    let lerp = |a: f32, b: f32, t: f32| a + (b - a) * t;
    let x00 = lerp(h(0.0, 0.0, 0.0), h(1.0, 0.0, 0.0), u.x);
    let x10 = lerp(h(0.0, 1.0, 0.0), h(1.0, 1.0, 0.0), u.x);
    let x01 = lerp(h(0.0, 0.0, 1.0), h(1.0, 0.0, 1.0), u.x);
    let x11 = lerp(h(0.0, 1.0, 1.0), h(1.0, 1.0, 1.0), u.x);
    lerp(lerp(x00, x10, u.y), lerp(x01, x11, u.y), u.z)
}

fn planet_noise(p: DVec3) -> f64 {
    // cheap smooth variation for colours
    (p.x * 1.3 + (p.y * 0.7).sin() * 2.0).sin() * (p.z * 1.1 + (p.x * 0.9).cos()).cos()
}

fn build_face(t: &Terrain, relief: &Relief, look: &PlanetLook, face: usize) -> MeshChunk {
    let n1 = N + 1;
    let mut pos = Vec::with_capacity(n1 * n1);
    let mut info = Vec::with_capacity(n1 * n1);
    for j in 0..n1 {
        for i in 0..n1 {
            let u = face_dir(face, i as f64 / N as f64 * 2.0 - 1.0, j as f64 / N as f64 * 2.0 - 1.0);
            let e = planet::relief_at_coarse(t, relief, u);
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
            let (col, a) = (surface_color(u, g, water, slope, look), if water { 255u8 } else { 0u8 });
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
    pub fn build(t: &Terrain, relief: &Relief, look: &PlanetLook, gpu: &mut Gpu) -> PlanetMesh {
        let t0 = std::time::Instant::now();
        let faces: Vec<MeshChunk> = std::thread::scope(|s| {
            let hs: Vec<_> = (0..6).map(|f| s.spawn(move || build_face(t, relief, look, f))).collect();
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
