//! Procedural terrain: a flat valley with the airfield, rolling hills around it, a lake to the
//! north-east and a ring of mountains further out. Sampled once into a regular height grid
//! that both the physics (gear / crash contact) and the renderer (meshes) use, so wheels sit
//! exactly on what you see.
//!
//! Grid triangulation (renderer must match): cell (i, j) spans vertices (i, j)..(i+1, j+1)
//! and is split along the diagonal (i, j)-(i+1, j+1); `i` runs along +X, `j` along +Z.
use crate::airfield::{Airfield, Surface, FIELD_ELEVATION};
use crate::noise::{fbm, ridged, value2};
use glam::{Vec2, Vec3};

/// Half extent of the height grid (m): the grid covers [-HALF, HALF] on X and Z
pub const HALF: f32 = 12_000.0;
/// Grid spacing (m)
pub const CELL: f32 = 25.0;
/// Lake surface elevation (m)
pub const WATER_LEVEL: f32 = 171.0;

pub struct Terrain {
    /// World XZ of vertex (0, 0)
    pub origin: Vec2,
    pub cell: f32,
    /// Vertices per side
    pub n: usize,
    pub heights: Vec<f32>,
    pub water_level: f32,
    pub airfield: Airfield,
    pub lake_center: Vec2,
    /// Lake ellipse radii (X, Z)
    pub lake_radius: Vec2,
    pub seed: u32,
    /// Perfectly flat everywhere (flight-lab ground)
    pub flat: bool,
}

fn smoothstep(e0: f32, e1: f32, x: f32) -> f32 {
    let t = ((x - e0) / (e1 - e0)).clamp(0.0, 1.0);
    t * t * (3.0 - 2.0 * t)
}

impl Terrain {
    pub fn generate(seed: u32) -> Terrain {
        let airfield = Airfield::new();
        let n = (2.0 * HALF / CELL) as usize + 1;
        let origin = Vec2::splat(-HALF);
        let mut t = Terrain {
            origin,
            cell: CELL,
            n,
            heights: Vec::new(),
            water_level: WATER_LEVEL,
            airfield,
            lake_center: Vec2::new(3300.0, -2700.0),
            lake_radius: Vec2::new(1500.0, 950.0),
            seed,
            flat: false,
        };
        let mut h = vec![0.0f32; n * n];
        for j in 0..n {
            for i in 0..n {
                let x = origin.x + i as f32 * CELL;
                let z = origin.y + j as f32 * CELL;
                h[j * n + i] = t.natural(x, z);
            }
        }
        t.heights = h;
        t
    }

    /// Perfectly flat ground at `elevation` everywhere and no lake (flight-lab scenarios that
    /// must not hit mountains)
    pub fn flat(elevation: f32) -> Terrain {
        let n = 3;
        Terrain {
            origin: Vec2::splat(-HALF),
            cell: HALF,
            n,
            heights: vec![elevation; n * n],
            water_level: elevation - 1000.0,
            airfield: Airfield::new(),
            lake_center: Vec2::new(1e7, 1e7),
            lake_radius: Vec2::ONE,
            seed: 0,
            flat: true,
        }
    }

    /// 0..1 how deep inside the lake ellipse a point is (0 = shore line or outside)
    pub fn lake_factor(&self, x: f32, z: f32) -> f32 {
        let d = (Vec2::new(x, z) - self.lake_center) / self.lake_radius;
        // wobbly shore line
        let ang = d.y.atan2(d.x);
        let wob = 1.0 + 0.12 * (ang * 3.0 + 0.7).sin() + 0.07 * (ang * 7.0 + 2.1).sin();
        (1.0 - d.length() / wob).max(-1.0)
    }

    /// The analytic height function (before gridding). Defined everywhere, so the renderer
    /// can also use it for the distant scenery beyond the grid.
    pub fn natural(&self, x: f32, z: f32) -> f32 {
        if self.flat {
            return self.heights[0];
        }
        let s = self.seed;
        let base = FIELD_ELEVATION;
        // valley elongated along the runway (east-west)
        let rv = ((x / 1.7).powi(2) + z * z).sqrt();
        let r = (x * x + z * z).sqrt();
        // gentle undulation of the valley floor
        let mut h = base + fbm(x / 900.0, z / 900.0, 3, s ^ 0x51) * 5.0;
        // rolling hills grow away from the valley
        let hills_amp = smoothstep(1500.0, 5200.0, rv);
        let hills = (fbm(x / 2400.0, z / 2400.0, 5, s ^ 0x77) * 0.5 + 0.5).powf(1.3);
        h += hills * hills_amp * 420.0 + hills_amp * 40.0;
        // mountains: ridged noise in a ring, highest to the north and west
        let dir_w = if r > 1.0 { ((-z * 0.75 - x * 0.45) / r).max(-0.3) } else { 0.0 };
        let ring = smoothstep(4800.0, 9000.0, r) * (1.0 - smoothstep(11_500.0, 14_000.0, r) * 0.6);
        let ridges = ridged(x / 5200.0, z / 5200.0, 6, s ^ 0x1234);
        let peaks = (ridges - 0.25).max(0.0) / 0.75;
        h += ring * (0.55 + 0.45 * dir_w) * (peaks.powf(1.6) * 2400.0 + 120.0);
        // small-scale roughness on high ground
        h += smoothstep(400.0, 1500.0, h) * value2(x / 180.0, z / 180.0, s ^ 0x99) * 18.0;
        // lake basin (with a shelving shore)
        let lf = self.lake_factor(x, z);
        if lf > -0.6 {
            let shore = smoothstep(-0.6, 0.0, lf);
            let bed = self.water_level - 2.0 - smoothstep(0.0, 0.6, lf) * 24.0;
            h = h + (bed.min(h) - h) * shore;
        }
        // the airfield is perfectly flat; blend to the landscape around it
        let d = self.airfield.paved_distance(x, z);
        let k = smoothstep(70.0, 650.0, d);
        h = base + (h - base) * k;
        h
    }

    pub fn size(&self) -> f32 {
        (self.n - 1) as f32 * self.cell
    }

    /// Grid vertex height (indices clamped to the grid)
    pub fn grid(&self, i: isize, j: isize) -> f32 {
        let n = self.n as isize;
        let i = i.clamp(0, n - 1) as usize;
        let j = j.clamp(0, n - 1) as usize;
        self.heights[j * self.n + i]
    }

    /// Ground height at a world XZ point (triangle interpolation matching the mesh)
    pub fn height(&self, x: f32, z: f32) -> f32 {
        let gx = ((x - self.origin.x) / self.cell).clamp(0.0, (self.n - 1) as f32 - 1e-3);
        let gz = ((z - self.origin.y) / self.cell).clamp(0.0, (self.n - 1) as f32 - 1e-3);
        let i = gx.floor();
        let j = gz.floor();
        let (fx, fz) = (gx - i, gz - j);
        let (i, j) = (i as isize, j as isize);
        let h00 = self.grid(i, j);
        let h10 = self.grid(i + 1, j);
        let h01 = self.grid(i, j + 1);
        let h11 = self.grid(i + 1, j + 1);
        if fx >= fz {
            h00 + (h10 - h00) * fx + (h11 - h10) * fz
        } else {
            h00 + (h11 - h01) * fx + (h01 - h00) * fz
        }
    }

    /// Ground normal (of the triangle under the point)
    pub fn normal(&self, x: f32, z: f32) -> Vec3 {
        let gx = ((x - self.origin.x) / self.cell).clamp(0.0, (self.n - 1) as f32 - 1e-3);
        let gz = ((z - self.origin.y) / self.cell).clamp(0.0, (self.n - 1) as f32 - 1e-3);
        let i = gx.floor();
        let j = gz.floor();
        let (fx, fz) = (gx - i, gz - j);
        let (i, j) = (i as isize, j as isize);
        let c = self.cell;
        let h00 = self.grid(i, j);
        let h10 = self.grid(i + 1, j);
        let h01 = self.grid(i, j + 1);
        let h11 = self.grid(i + 1, j + 1);
        let (dhdx, dhdz) = if fx >= fz { ((h10 - h00) / c, (h11 - h10) / c) } else { ((h11 - h01) / c, (h01 - h00) / c) };
        Vec3::new(-dhdx, 1.0, -dhdz).normalize()
    }

    /// Ground or water surface height (what an aircraft would hit)
    pub fn surface_height(&self, x: f32, z: f32) -> f32 {
        self.height(x, z).max(self.water_level)
    }

    /// Surface type under a point
    pub fn surface(&self, x: f32, z: f32) -> Surface {
        if let Some(s) = self.airfield.paved_at(x, z) {
            return s;
        }
        let h = self.height(x, z);
        if h < self.water_level {
            return Surface::Water;
        }
        let n = self.normal(x, z);
        if n.y < 0.8 || h > 1500.0 { Surface::Rock } else { Surface::Grass }
    }

    /// March a ray against the ground; returns the hit distance
    pub fn raycast(&self, origin: Vec3, dir: Vec3, max_dist: f32) -> Option<f32> {
        let step = (self.cell * 0.5).max(1.0);
        let mut t = 0.0;
        let mut prev = origin.y - self.surface_height(origin.x, origin.z);
        if prev <= 0.0 {
            return Some(0.0);
        }
        while t < max_dist {
            let nt = (t + step).min(max_dist);
            let p = origin + dir * nt;
            let d = p.y - self.surface_height(p.x, p.z);
            if d <= 0.0 {
                // linear refine
                let f = prev / (prev - d);
                return Some(t + (nt - t) * f);
            }
            prev = d;
            t = nt;
        }
        None
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn airfield_is_flat_and_mountains_exist() {
        let t = Terrain::generate(7);
        let e = t.airfield.elevation;
        let mut pts = Vec::new();
        for x in [-1400.0, -500.0, 0.0, 700.0, 1390.0] {
            for z in [-60.0, -20.0, 0.0, 20.0, 60.0, 180.0] {
                pts.push((x, z));
            }
        }
        pts.extend([(0.0, 300.0), (-250.0, 255.0), (250.0, 355.0)]);
        for (x, z) in pts {
            assert!((t.height(x, z) - e).abs() < 0.01, "not flat at {x},{z}: {}", t.height(x, z));
        }
        let max = t.heights.iter().cloned().fold(f32::MIN, f32::max);
        assert!(max > 1500.0, "highest peak {max}");
        let lc = t.lake_center;
        assert!(t.height(lc.x, lc.y) < t.water_level - 5.0);
        assert_eq!(t.surface(lc.x, lc.y), Surface::Water);
        assert!((t.normal(0.0, 0.0) - Vec3::Y).length() < 1e-4);
    }

    #[test]
    fn interpolation_matches_grid() {
        let t = Terrain::generate(3);
        let (x, z) = (t.origin.x + 100.0 * t.cell, t.origin.y + 200.0 * t.cell);
        assert!((t.height(x, z) - t.grid(100, 200)).abs() < 1e-3);
    }
}
