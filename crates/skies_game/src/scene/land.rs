//! Land use: what grows or stands where. Farmland field patchwork in the valley, forests on
//! the hills, the airfield's obstacle-free zones, villages and the roads between them. Pure
//! functions of the terrain (plus a few small tables), shared by the ground colours, the
//! trees and the settlements so they always agree (trees stand on dark forest ground, never
//! on a road, a field path or the runway's approach).
use macroquad::math::{Vec2, Vec3};
use skies_core::airfield::FIELD_ELEVATION;
use skies_core::noise::{fbm, value2};
use skies_core::rng::{hash2, Rng};
use skies_core::terrain::Terrain;

pub fn smoothstep(e0: f32, e1: f32, x: f32) -> f32 {
    let t = ((x - e0) / (e1 - e0)).clamp(0.0, 1.0);
    t * t * (3.0 - 2.0 * t)
}

/// Crop / field kinds of the valley patchwork
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Crop {
    Meadow,
    Wheat,
    Barley,
    Rapeseed,
    Ploughed,
    Green,
    Young,
    Fallow,
}

impl Crop {
    pub fn color(self, v: f32) -> [f32; 3] {
        let c = match self {
            Crop::Meadow => [0.36, 0.47, 0.24],
            Crop::Wheat => [0.64, 0.58, 0.39],
            Crop::Barley => [0.60, 0.58, 0.41],
            Crop::Rapeseed => [0.66, 0.62, 0.31],
            Crop::Ploughed => [0.43, 0.37, 0.30],
            Crop::Green => [0.30, 0.42, 0.21],
            Crop::Young => [0.42, 0.49, 0.29],
            Crop::Fallow => [0.51, 0.50, 0.37],
        };
        let f = 0.93 + 0.14 * v;
        [c[0] * f, c[1] * f, c[2] * f]
    }
}

/// Field patchwork on the terrain cell grid: rows of bands, each split into fields of random
/// width, so field edges follow cell edges (straight, no saw-tooth).
pub struct Fields {
    n: usize,
    /// band index of every cell row
    row_band: Vec<u32>,
    /// per band: field column index of every cell column
    band_cols: Vec<Vec<u16>>,
    /// per band: first and end cell row
    band_rows: Vec<(u32, u32)>,
    /// per band, per field: first and end cell column
    spans: Vec<Vec<(u32, u32)>>,
    seed: u32,
}

impl Fields {
    fn new(n: usize, seed: u32) -> Fields {
        let mut rng = Rng::new(seed as u64 ^ 0xF1E1D5);
        let mut row_band = vec![0u32; n];
        let mut band_rows = Vec::new();
        let mut band = 0u32;
        let mut j = 0usize;
        while j < n {
            let h = rng.range_i(4, 10) as usize;
            for r in row_band.iter_mut().skip(j).take(h) {
                *r = band;
            }
            band_rows.push((j as u32, (j + h).min(n) as u32));
            j += h;
            band += 1;
        }
        let mut band_cols = Vec::with_capacity(band as usize);
        let mut spans = Vec::with_capacity(band as usize);
        for _ in 0..band {
            let mut cols = vec![0u16; n];
            let mut sp = Vec::new();
            let mut i = 0usize;
            let mut c = 0u16;
            // first field starts at a random offset so bands don't line up
            let mut w = rng.range_i(1, 9) as usize;
            while i < n {
                for col in cols.iter_mut().skip(i).take(w) {
                    *col = c;
                }
                sp.push((i as u32, (i + w).min(n) as u32));
                i += w;
                c = c.wrapping_add(1);
                w = rng.range_i(4, 15) as usize;
            }
            band_cols.push(cols);
            spans.push(sp);
        }
        Fields { n, row_band, band_cols, band_rows, spans, seed }
    }

    /// Field id of cell (i, j)
    pub fn id(&self, i: usize, j: usize) -> (u32, u32) {
        let (i, j) = (i.min(self.n - 1), j.min(self.n - 1));
        let b = self.row_band[j];
        (b, self.band_cols[b as usize][i] as u32)
    }

    pub fn crop(&self, i: usize, j: usize) -> Crop {
        let (b, c) = self.id(i, j);
        let h = hash2(b as i32, c as i32, self.seed ^ 0xC40B);
        match (h * 100.0) as u32 {
            0..=14 => Crop::Wheat,
            15..=24 => Crop::Barley,
            25..=27 => Crop::Rapeseed,
            28..=39 => Crop::Ploughed,
            40..=57 => Crop::Green,
            58..=69 => Crop::Young,
            70..=77 => Crop::Fallow,
            _ => Crop::Meadow,
        }
    }

    /// Centre of field `id` in cell units
    pub fn center(&self, id: (u32, u32)) -> Vec2 {
        let (r0, r1) = self.band_rows[id.0 as usize];
        let (c0, c1) = self.spans[id.0 as usize][id.1 as usize];
        Vec2::new((c0 + c1) as f32 * 0.5, (r0 + r1) as f32 * 0.5)
    }

    /// Per-field shade variation 0..1
    pub fn shade(&self, i: usize, j: usize) -> f32 {
        let (b, c) = self.id(i, j);
        hash2(b as i32 * 7 + 3, c as i32 * 13 + 1, self.seed ^ 0x5EED)
    }

    /// A hedgerow (line of trees) runs along this field edge
    pub fn hedge(&self, a: (u32, u32), b: (u32, u32)) -> bool {
        let (lo, hi) = if a < b { (a, b) } else { (b, a) };
        hash2((lo.0 * 977 + lo.1) as i32, (hi.0 * 733 + hi.1) as i32, self.seed ^ 0x4ED6) < 0.3
    }
}

#[derive(Clone, Debug)]
pub struct Village {
    pub center: Vec2,
    pub radius: f32,
    pub seed: u32,
}

/// A road as a dense polyline (points every ~12 m on the ground)
#[derive(Clone, Debug)]
pub struct Road {
    pub pts: Vec<Vec2>,
    pub width: f32,
}

/// Road segments (a, b, width) per 200 m grid cell
type SegMap = std::collections::HashMap<(i32, i32), Vec<(Vec2, Vec2, f32)>>;

/// Coarse spatial hash of road segments (for clearance queries)
struct RoadIndex {
    cell: f32,
    map: SegMap,
}

impl RoadIndex {
    fn new(roads: &[Road]) -> RoadIndex {
        let cell = 200.0;
        let mut map = SegMap::new();
        for r in roads {
            for w in r.pts.windows(2) {
                let (a, b) = (w[0], w[1]);
                let lo = a.min(b) - Vec2::splat(30.0);
                let hi = a.max(b) + Vec2::splat(30.0);
                for cz in (lo.y / cell).floor() as i32..=(hi.y / cell).floor() as i32 {
                    for cx in (lo.x / cell).floor() as i32..=(hi.x / cell).floor() as i32 {
                        map.entry((cx, cz)).or_default().push((a, b, r.width));
                    }
                }
            }
        }
        RoadIndex { cell, map }
    }

    /// Distance from p to the nearest road edge (negative on the road); large if none near
    fn clearance(&self, p: Vec2) -> f32 {
        let k = ((p.x / self.cell).floor() as i32, (p.y / self.cell).floor() as i32);
        let Some(segs) = self.map.get(&k) else { return 1e9 };
        let mut best = 1e9f32;
        for (a, b, w) in segs {
            let ab = *b - *a;
            let t = ((p - *a).dot(ab) / ab.length_squared().max(1e-6)).clamp(0.0, 1.0);
            best = best.min((p - (*a + ab * t)).length() - w * 0.5);
        }
        best
    }
}

/// A house / barn / church footprint placed by the village planner
#[derive(Clone, Copy, Debug)]
pub struct House {
    pub pos: Vec2,
    /// direction the front faces
    pub yaw: f32,
    /// 0 house, 1 barn, 2 church
    pub kind: u8,
    pub size: Vec2,
    pub seed: u32,
}

pub struct Land {
    pub fields: Fields,
    pub villages: Vec<Village>,
    pub roads: Vec<Road>,
    pub houses: Vec<House>,
    road_index: RoadIndex,
    house_index: std::collections::HashMap<(i32, i32), Vec<usize>>,
    /// per band, per field: farmed or left as grass
    farmed_tab: Vec<Vec<bool>>,
    pub seed: u32,
}

/// Where the airfield's access road leaves the fenced technical area
pub const GATE: Vec2 = Vec2::new(70.0, 560.0);

impl Land {
    pub fn plan(t: &Terrain) -> Land {
        let fields = Fields::new(t.n - 1, t.seed);
        let villages = plan_villages(t);
        let roads = plan_roads(t, &villages);
        let road_index = RoadIndex::new(&roads);
        let mut land = Land { fields, villages, roads, houses: Vec::new(), road_index, house_index: Default::default(), farmed_tab: Vec::new(), seed: t.seed };
        land.farmed_tab = (0..land.fields.spans.len()).map(|b| (0..land.fields.spans[b].len()).map(|c| land.compute_farmed(t, (b as u32, c as u32))).collect()).collect();
        land.houses = plan_houses(t, &land);
        for (k, h) in land.houses.iter().enumerate() {
            land.house_index.entry(((h.pos.x / 100.0).floor() as i32, (h.pos.y / 100.0).floor() as i32)).or_default().push(k);
        }
        land
    }

    /// 0..1: inside the airfield's obstacle clearance (runway strip, approach funnels, the
    /// field itself). 1 = nothing taller than grass.
    pub fn clear_zone(&self, t: &Terrain, x: f32, z: f32) -> f32 {
        let af = &t.airfield;
        let pd = af.paved_distance(x, z);
        let mut c = 1.0 - smoothstep(230.0, 300.0, pd);
        let (a, l) = af.runway.local(Vec3::new(x, 0.0, z));
        let half_len = af.runway.length * 0.5;
        if a.abs() < half_len + 4300.0 {
            let beyond = (a.abs() - half_len).max(0.0);
            let half = 260.0 + beyond * 0.15;
            let along = 1.0 - smoothstep(half_len + 3800.0, half_len + 4300.0, a.abs());
            c = c.max((1.0 - smoothstep(half, half + 90.0, l.abs())) * along);
        }
        c
    }

    /// Distance to the nearest road edge (m)
    pub fn road_clearance(&self, x: f32, z: f32) -> f32 {
        self.road_index.clearance(Vec2::new(x, z))
    }

    /// 0..1 how much a point is inside a village (1 at the centre)
    pub fn village(&self, x: f32, z: f32) -> f32 {
        let p = Vec2::new(x, z);
        self.villages.iter().map(|v| 1.0 - smoothstep(v.radius * 0.6, v.radius * 1.1, p.distance(v.center))).fold(0.0, f32::max)
    }

    /// Distance to the nearest house wall (rough, m)
    pub fn house_clearance(&self, x: f32, z: f32) -> f32 {
        let (cx, cz) = ((x / 100.0).floor() as i32, (z / 100.0).floor() as i32);
        let mut best = 1e9f32;
        for dz in -1..=1 {
            for dx in -1..=1 {
                if let Some(v) = self.house_index.get(&(cx + dx, cz + dz)) {
                    for &k in v {
                        let h = &self.houses[k];
                        best = best.min(Vec2::new(x, z).distance(h.pos) - h.size.length() * 0.5);
                    }
                }
            }
        }
        best
    }

    /// 0..1 farmland share (valley floor and gentle lower slopes)
    pub fn farm(&self, t: &Terrain, x: f32, z: f32, h: f32, ny: f32) -> f32 {
        let fe = FIELD_ELEVATION;
        let valley = 1.0 - smoothstep(fe + 40.0, fe + 120.0, h);
        let gentle = smoothstep(0.93, 0.985, ny);
        let patch = smoothstep(-0.5, -0.2, fbm(x / 1700.0 + 4.0, z / 1700.0, 2, self.seed ^ 0x61));
        let dry = (h > t.water_level + 4.0) as i32 as f32;
        valley * gentle * patch * dry
    }

    /// Cell (i, j) lies in a farmed field
    pub fn farmed(&self, i: usize, j: usize) -> bool {
        let id = self.fields.id(i, j);
        self.farmed_tab[id.0 as usize][id.1 as usize]
    }

    fn compute_farmed(&self, t: &Terrain, id: (u32, u32)) -> bool {
        let c = self.fields.center(id);
        let (x, z) = (t.origin.x + c.x * t.cell, t.origin.y + c.y * t.cell);
        let pick = hash2(id.0 as i32 * 5 + 11, id.1 as i32 * 3 + 7, self.seed ^ 0xFA53);
        t.airfield.paved_distance(x, z) > 480.0 && self.farm(t, x, z, t.height(x, z), t.normal(x, z).y) > 0.2 + 0.6 * pick
    }

    /// 0..1 forest density (what fraction of the ground is under trees)
    pub fn forest(&self, t: &Terrain, x: f32, z: f32, h: f32, ny: f32) -> f32 {
        let fe = FIELD_ELEVATION;
        let f = fbm(x / 700.0 + 9.0, z / 700.0, 4, 23);
        let hills = smoothstep(fe + 10.0, fe + 70.0, h);
        let big = smoothstep(0.02, 0.1, f) * hills;
        // small woods and copses among the fields
        let woods = smoothstep(0.30, 0.35, f) * 0.95;
        let mut d = big.max(woods);
        d *= 1.0 - smoothstep(1150.0, 1380.0, h + value2(x / 260.0, z / 260.0, 5) * 90.0);
        d *= smoothstep(0.74, 0.86, ny);
        d *= smoothstep(t.water_level + 1.5, t.water_level + 5.0, h);
        d *= 1.0 - self.clear_zone(t, x, z);
        d *= 1.0 - self.village(x, z);
        d
    }

    /// Ground colour of a cell centred at (x, z) with mean height h and normal y `ny`, and
    /// whether the cell is plain field (drawn flat so field edges stay crisp)
    #[allow(clippy::too_many_arguments)]
    pub fn ground_color(&self, t: &Terrain, i: usize, j: usize, x: f32, z: f32, h: f32, ny: f32) -> ([f32; 3], bool) {
        let fe = FIELD_ELEVATION;
        let grass_a = [0.33, 0.45, 0.22];
        let grass_b = [0.41, 0.50, 0.26];
        let grass_dry = [0.54, 0.54, 0.34];
        let alpine = [0.50, 0.53, 0.33];
        let canopy_a = [0.12, 0.22, 0.10];
        let canopy_b = [0.17, 0.27, 0.12];
        let rock_a = [0.47, 0.45, 0.43];
        let rock_b = [0.58, 0.55, 0.51];
        let snow = [0.93, 0.95, 0.98];
        let sand = [0.78, 0.72, 0.56];
        let n1 = fbm(x / 520.0, z / 520.0, 3, 11) * 0.5 + 0.5;
        let n2 = value2(x / 90.0, z / 90.0, 41) * 0.5 + 0.5;
        let mut c = mix3(grass_a, grass_b, n1);
        c = mix3(c, grass_dry, smoothstep(0.6, 0.95, n2) * 0.35);
        c = mix3(c, alpine, smoothstep(750.0, 1250.0, h));
        // farmland patchwork
        // whole fields are farmed or not, decided at the field's centre, so the farmland's
        // outline follows field edges instead of smudging into the grass
        let farmed = self.farmed(i, j) && self.farm(t, x, z, h, ny) > 0.02;
        let mut hard = farmed;
        if farmed {
            let crop = self.fields.crop(i, j);
            c = crop.color(self.fields.shade(i, j));
        }
        // mown airfield grass with mowing stripes along the runway
        let pd = t.airfield.paved_distance(x, z);
        if pd < 420.0 && !farmed {
            let stripe = if (j / 2).is_multiple_of(2) { 1.0 } else { 0.95 };
            let patchy = value2(x / 160.0, z / 160.0, 53) * 0.5 + 0.5;
            let mown = mix3([0.38 * stripe, 0.49 * stripe, 0.26 * stripe], [0.47, 0.50, 0.30], smoothstep(0.55, 0.9, patchy) * 0.6);
            c = mix3(c, mown, 1.0 - smoothstep(260.0, 420.0, pd));
        }
        // village greens and yards
        let v = self.village(x, z);
        if v > 0.0 {
            c = mix3(c, [0.42, 0.48, 0.29], v * 0.5);
            hard &= v < 0.05;
        }
        let f = self.forest(t, x, z, h, ny);
        if f > 0.0 {
            hard &= f < 0.02;
            let cv = value2(x / 140.0, z / 140.0, 87) * 0.5 + 0.5;
            c = mix3(c, mix3(canopy_a, canopy_b, cv), smoothstep(0.05, 0.4, f) * 0.95);
        }
        // rock on steep slopes and high up, scree lighter
        let steep = 1.0 - smoothstep(0.66, 0.84, ny);
        let high = smoothstep(1200.0, 1550.0, h + value2(x / 200.0, z / 200.0, 9) * 80.0);
        let rv = value2(x / 70.0, z / 70.0, 19) * 0.5 + 0.5;
        let rock = mix3(rock_a, rock_b, rv);
        c = mix3(c, rock, steep.max(high * 0.85));
        // snow on the highest peaks (not on cliffs)
        let sn = smoothstep(1600.0, 1800.0, h + value2(x / 300.0, z / 300.0, 3) * 140.0) * smoothstep(0.42, 0.7, ny);
        c = mix3(c, snow, sn);
        // shoreline
        if h < t.water_level + 3.5 {
            c = mix3(c, sand, smoothstep(t.water_level + 3.5, t.water_level + 1.0, h));
        }
        hard &= steep.max(high) < 0.02 && sn < 0.02;
        let speck = if hard { 0.0 } else { value2(x / 33.0, z / 33.0, 77) * 0.035 };
        let _ = fe;
        ([c[0] * (1.0 + speck), c[1] * (1.0 + speck), c[2] * (1.0 + speck)], hard)
    }
}

/// Yaw (about +Y) that turns a model's local -Z (front) towards the XZ direction `dir`
pub fn yaw_facing(dir: Vec2) -> f32 {
    (-dir.x).atan2(-dir.y)
}

pub fn mix3(a: [f32; 3], b: [f32; 3], t: f32) -> [f32; 3] {
    [a[0] + (b[0] - a[0]) * t, a[1] + (b[1] - a[1]) * t, a[2] + (b[2] - a[2]) * t]
}

fn plan_villages(t: &Terrain) -> Vec<Village> {
    let mut rng = Rng::new(t.seed as u64 ^ 0x711A6E);
    let fe = FIELD_ELEVATION;
    let mut cands: Vec<(f32, Vec2, bool)> = Vec::new();
    let mut z = -7000.0f32;
    while z <= 7000.0 {
        let mut x = -9500.0f32;
        while x <= 9500.0 {
            let p = Vec2::new(x + rng.range(-60.0, 60.0), z + rng.range(-60.0, 60.0));
            let r = p.length();
            let h = t.height(p.x, p.y);
            let ok_r = r > 1800.0 && r < 8500.0;
            let lf = t.lake_factor(p.x, p.y);
            if ok_r && h < fe + 150.0 && h > t.water_level + 4.0 && lf < -0.22 {
                let mut hmin = h;
                let mut hmax = h;
                for (dx, dz) in [(170.0, 0.0), (-170.0, 0.0), (0.0, 170.0), (0.0, -170.0), (120.0, 120.0), (-120.0, -120.0), (120.0, -120.0), (-120.0, 120.0)] {
                    let hh = t.height(p.x + dx, p.y + dz);
                    hmin = hmin.min(hh);
                    hmax = hmax.max(hh);
                }
                // keep clear of the runway, its approaches and the field
                let af = &t.airfield;
                let (a, l) = af.runway.local(Vec3::new(p.x, 0.0, p.y));
                let clear = !(a.abs() < af.runway.length * 0.5 + 4800.0 && l.abs() < 700.0 + (a.abs() - 1400.0).max(0.0) * 0.15) && af.paved_distance(p.x, p.y) > 900.0;
                if hmax - hmin < 22.0 && clear {
                    let lakeside = lf > -0.6;
                    let score = (hmax - hmin) * 0.05 + rng.range(0.0, 1.0) - if lakeside { 0.8 } else { 0.0 } + (r / 6000.0 - 0.5).abs() * 0.6;
                    cands.push((score, p, lakeside));
                }
            }
            x += 260.0;
        }
        z += 260.0;
    }
    cands.sort_by(|a, b| a.0.total_cmp(&b.0));
    let mut out: Vec<Village> = Vec::new();
    for (_, p, _) in cands {
        if out.len() >= 7 {
            break;
        }
        if out.iter().all(|v| v.center.distance(p) > 2300.0) {
            let radius = rng.range(150.0, 240.0);
            out.push(Village { center: p, radius, seed: rng.next_u64() as u32 });
        }
    }
    out
}

/// Catmull-Rom through control points, sampled every ~`step` metres
fn spline(ctrl: &[Vec2], step: f32) -> Vec<Vec2> {
    let mut out = Vec::new();
    if ctrl.len() < 2 {
        return ctrl.to_vec();
    }
    for k in 0..ctrl.len() - 1 {
        let p0 = ctrl[k.saturating_sub(1)];
        let p1 = ctrl[k];
        let p2 = ctrl[k + 1];
        let p3 = ctrl[(k + 2).min(ctrl.len() - 1)];
        let n = ((p2 - p1).length() / step).ceil().max(1.0) as usize;
        for s in 0..n {
            let u = s as f32 / n as f32;
            let u2 = u * u;
            let u3 = u2 * u;
            let p = 0.5 * ((2.0 * p1) + (-p0 + p2) * u + (2.0 * p0 - 5.0 * p1 + 4.0 * p2 - p3) * u2 + (-p0 + 3.0 * p1 - 3.0 * p2 + p3) * u3);
            out.push(p);
        }
    }
    out.push(*ctrl.last().unwrap());
    out
}

/// Waypoints from a to b that keep clear of the runway rectangle (going round its ends)
fn route(t: &Terrain, a: Vec2, b: Vec2) -> Vec<Vec2> {
    let af = &t.airfield;
    let loc = |p: Vec2| af.runway.local(Vec3::new(p.x, 0.0, p.y));
    let (aa, al) = loc(a);
    let (ba, bl) = loc(b);
    let half = af.runway.length * 0.5 + 1300.0;
    let blocked = |p: Vec2, q: Vec2| {
        (0..=40).any(|k| {
            let s = p.lerp(q, k as f32 / 40.0);
            let (sa, sl) = loc(s);
            sa.abs() < half && sl.abs() < 320.0 || af.paved_distance(s.x, s.y) < 150.0
        })
    };
    if al.signum() == bl.signum() || !blocked(a, b) {
        return vec![a, b];
    }
    // cross the extended centreline beyond the runway end nearer to the midpoint
    let end = if aa + ba >= 0.0 { 1.0 } else { -1.0 };
    let d = af.runway.dir();
    let r = af.runway.right();
    let w = |along: f32, lat: f32| {
        let p = af.runway.center + d * along + r * lat;
        Vec2::new(p.x, p.z)
    };
    vec![a, w(end * half * 0.92, al.signum() * 420.0), w(end * (half + 150.0), 0.0), w(end * half * 0.92, bl.signum() * 420.0), b]
}

fn plan_roads(t: &Terrain, villages: &[Village]) -> Vec<Road> {
    let mut rng = Rng::new(t.seed as u64 ^ 0x40AD5);
    let mut roads = Vec::new();
    // minimum spanning tree from the gate over the villages
    let mut nodes = vec![GATE];
    nodes.extend(villages.iter().map(|v| v.center));
    let n = nodes.len();
    let mut in_tree = vec![false; n];
    in_tree[0] = true;
    let cost = |a: Vec2, b: Vec2| {
        let mut c = a.distance(b);
        // roads around the lake are fine, through it are not
        for k in 0..=20 {
            let s = a.lerp(b, k as f32 / 20.0);
            if t.lake_factor(s.x, s.y) > -0.15 {
                c += 4000.0;
            }
        }
        c
    };
    let mut edges = Vec::new();
    for _ in 1..n {
        let mut best = (f32::MAX, 0, 0);
        for i in 0..n {
            if !in_tree[i] {
                continue;
            }
            for j in 0..n {
                if in_tree[j] {
                    continue;
                }
                let c = cost(nodes[i], nodes[j]);
                if c < best.0 {
                    best = (c, i, j);
                }
            }
        }
        in_tree[best.2] = true;
        edges.push((best.1, best.2));
    }
    for (i, j) in edges {
        let wps = route(t, nodes[i], nodes[j]);
        let mut ctrl = Vec::new();
        for w in wps.windows(2) {
            let (a, b) = (w[0], w[1]);
            let len = a.distance(b);
            let segs = (len / 450.0).ceil().max(1.0) as usize;
            let side = Vec2::new(-(b - a).y, (b - a).x).normalize_or_zero();
            for s in 0..segs {
                let u = s as f32 / segs as f32;
                let wob = if s == 0 { 0.0 } else { rng.range(-55.0, 55.0) };
                ctrl.push(a.lerp(b, u) + side * wob);
            }
        }
        ctrl.push(*wps.last().unwrap());
        roads.push(Road { pts: spline(&ctrl, 12.0), width: 6.5 });
    }
    // through roads leaving the valley to the west and east
    if let (Some(w), Some(e)) = (
        villages.iter().min_by(|a, b| a.center.x.total_cmp(&b.center.x)),
        villages.iter().max_by(|a, b| a.center.x.total_cmp(&b.center.x)),
    ) {
        for (from, to_x) in [(w.center, -11_800.0f32), (e.center, 11_800.0)] {
            let mut ctrl = vec![from];
            let steps = ((to_x - from.x).abs() / 500.0).ceil() as usize;
            let mut z = from.y;
            for s in 1..=steps {
                let x = from.x + (to_x - from.x) * s as f32 / steps as f32;
                // drift towards the valley axis, wander a little
                z += (-z * 0.08) + rng.range(-70.0, 70.0);
                ctrl.push(Vec2::new(x, z));
            }
            roads.push(Road { pts: spline(&ctrl, 12.0), width: 6.5 });
        }
    }
    // the airfield access road: gate to the apron's service road
    roads.push(Road { pts: spline(&[GATE, Vec2::new(GATE.x, 470.0)], 12.0), width: 7.0 });
    roads
}

fn plan_houses(t: &Terrain, land: &Land) -> Vec<House> {
    let mut houses: Vec<House> = Vec::new();
    for v in &land.villages {
        let mut rng = Rng::new(v.seed as u64);
        let start = houses.len();
        let fits = |houses: &[House], p: Vec2, s: Vec2| {
            let r = s.length() * 0.5;
            land.road_index.clearance(p) > r + 3.0
                && houses[start..].iter().all(|h| h.pos.distance(p) > (h.size.length() * 0.5 + r) * 1.05)
                && t.lake_factor(p.x, p.y) < -0.05
                && t.height(p.x, p.y) > t.water_level + 2.0
        };
        // houses along every road that passes through the village
        for road in &land.roads {
            let mut acc = 0.0f32;
            for w in road.pts.windows(2) {
                let (a, b) = (w[0], w[1]);
                acc += a.distance(b);
                if acc < rng.range(16.0, 26.0) {
                    continue;
                }
                acc = 0.0;
                let d = a.distance(v.center);
                if d > v.radius {
                    continue;
                }
                let dir = (b - a).normalize_or_zero();
                let side = Vec2::new(-dir.y, dir.x);
                for s in [-1.0f32, 1.0] {
                    if !rng.chance(0.85 - d / v.radius * 0.35) {
                        continue;
                    }
                    let barn = rng.chance(0.12 + d / v.radius * 0.15);
                    let size = if barn { Vec2::new(rng.range(11.0, 15.0), rng.range(18.0, 26.0)) } else { Vec2::new(rng.range(8.0, 11.0), rng.range(9.0, 13.0)) };
                    let off = road.width * 0.5 + 5.0 + size.y * 0.5 + rng.range(0.0, 5.0);
                    let p = a + side * s * off + dir * rng.range(-3.0, 3.0);
                    // front faces the road
                    let yaw = yaw_facing(-side * s);
                    if fits(&houses, p, size) {
                        houses.push(House { pos: p, yaw, kind: barn as u8, size, seed: rng.next_u64() as u32 });
                    }
                    // a second row behind some houses
                    if !barn && rng.chance(0.35) {
                        let p2 = p + side * s * rng.range(22.0, 30.0) + dir * rng.range(-6.0, 6.0);
                        let size2 = Vec2::new(rng.range(8.0, 10.0), rng.range(9.0, 12.0));
                        if fits(&houses, p2, size2) {
                            houses.push(House { pos: p2, yaw: yaw + rng.range(-0.15, 0.15), kind: 0, size: size2, seed: rng.next_u64() as u32 });
                        }
                    }
                }
            }
        }
        // the church near the middle, on the first free spot
        for k in 0..24 {
            let a = k as f32 * 2.4;
            let p = v.center + Vec2::new(a.cos(), a.sin()) * (25.0 + k as f32 * 4.0);
            let size = Vec2::new(11.0, 26.0);
            if fits(&houses, p, size) {
                houses.push(House { pos: p, yaw: rng.range(0.0, std::f32::consts::TAU), kind: 2, size, seed: rng.next_u64() as u32 });
                break;
            }
        }
    }
    houses
}
