//! The universe: a small, hand-sized procedural catalogue of galaxies, star systems, planets,
//! gas giants, moons, black holes, nebulae and points of interest, generated from a seed.
//!
//! Only one planet is simulated at a time: every world has the same size and gravity as the
//! home planet (so the flight model is the same everywhere) but its own relief and look.
//! Everything else in a system is placed in **system space** (units of `SYSTEM_UNIT` metres,
//! axes = the planet frame's axes, the star at the origin) and drawn around it. Star systems
//! sit in **galaxy space** (light years) and galaxies in **universe space** (millions of
//! light years); those only give directions in the sky and distances for the map.
//!
//! Points of interest (asteroid fields with a gate run, derelict stations, beacons) ride on
//! circular orbits around their planet, so a ship arriving on the same orbit floats next to
//! them.
use crate::planet::{MU, RADIUS_F64, Relief};
use crate::rng::Rng;
use glam::{DMat3, DVec3};

/// One system-space unit (m). Distances inside a system are compressed (cozy, not to scale):
/// neighbouring planets are a few hundred thousand km apart, so they show as discs in the sky.
pub const SYSTEM_UNIT: f64 = 2.0e7;

/// Where the home planet's sun is in its sky (planet frame), as the scenery was lit before
pub const HOME_SUN: DVec3 = DVec3::new(-0.42, 0.62, 0.52);

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum WorldKind {
    /// Green continents and blue seas (the home planet)
    Verdant,
    /// Mostly ocean, scattered islands
    Ocean,
    /// Dunes and canyons, dry basins
    Desert,
    /// Frozen seas, glaciers
    Ice,
    /// Black basalt, glowing lava plains
    Lava,
    /// Ochre and violet, acid seas under a yellow haze
    Toxic,
}

impl WorldKind {
    pub fn label(self) -> &'static str {
        match self {
            WorldKind::Verdant => "VERDANT WORLD",
            WorldKind::Ocean => "OCEAN WORLD",
            WorldKind::Desert => "DESERT WORLD",
            WorldKind::Ice => "ICE WORLD",
            WorldKind::Lava => "LAVA WORLD",
            WorldKind::Toxic => "TOXIC WORLD",
        }
    }
}

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum PoiKind {
    /// Tumbling rocks with a ring of gates to race through
    AsteroidField,
    /// A drifting, abandoned station to salvage (match its speed close to the dock)
    Derelict,
    /// A signal beacon to scan
    Beacon,
}

impl PoiKind {
    pub fn label(self) -> &'static str {
        match self {
            PoiKind::AsteroidField => "ASTEROID FIELD",
            PoiKind::Derelict => "DERELICT STATION",
            PoiKind::Beacon => "SIGNAL BEACON",
        }
    }
    pub fn activity(self) -> &'static str {
        match self {
            PoiKind::AsteroidField => "RUN THE GATES",
            PoiKind::Derelict => "SALVAGE: HOLD STILL AT THE DOCK",
            PoiKind::Beacon => "SCAN: FLY CLOSE",
        }
    }
}

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum GalaxyKind {
    Spiral,
    Barred,
    Elliptical,
    Ring,
}

impl GalaxyKind {
    pub fn label(self) -> &'static str {
        match self {
            GalaxyKind::Spiral => "SPIRAL GALAXY",
            GalaxyKind::Barred => "BARRED SPIRAL",
            GalaxyKind::Elliptical => "ELLIPTICAL GALAXY",
            GalaxyKind::Ring => "RING GALAXY",
        }
    }
}

/// A circular orbit around the planet (planet frame)
#[derive(Clone, Copy, Debug)]
pub struct CircularOrbit {
    /// From the planet centre (m)
    pub radius: f64,
    /// Orbit normal (unit)
    pub normal: DVec3,
    /// Angle at time 0 (rad)
    pub phase: f64,
}

impl CircularOrbit {
    fn basis(&self) -> (DVec3, DVec3) {
        let helper = if self.normal.y.abs() < 0.9 { DVec3::Y } else { DVec3::X };
        let e1 = helper.cross(self.normal).normalize();
        let e2 = self.normal.cross(e1);
        (e1, e2)
    }

    /// Angular rate (rad/s)
    pub fn rate(&self) -> f64 {
        (MU / self.radius.powi(3)).sqrt()
    }

    /// Position and velocity (planet frame) at time `t` (s)
    pub fn state(&self, t: f64) -> (DVec3, DVec3) {
        let (e1, e2) = self.basis();
        let a = self.phase + self.rate() * t;
        let (s, c) = a.sin_cos();
        let p = (e1 * c + e2 * s) * self.radius;
        let v = (-e1 * s + e2 * c) * self.radius * self.rate();
        (p, v)
    }

    /// Orbit-following axes at time `t`: columns prograde, radial out, orbit normal
    pub fn axes(&self, t: f64) -> DMat3 {
        let (p, v) = self.state(t);
        let radial = p.normalize();
        let pro = v.normalize();
        DMat3::from_cols(pro, radial, pro.cross(radial))
    }
}

/// A point of interest near a planet
#[derive(Clone, Debug)]
pub struct Poi {
    pub name: String,
    pub kind: PoiKind,
    pub orbit: CircularOrbit,
    pub seed: u32,
}

/// One rock of an asteroid field: offset from the field centre in the orbit-following axes
/// (prograde, radial, normal; m), radius (m) and a shape seed
#[derive(Clone, Copy, Debug)]
pub struct Rock {
    pub offset: DVec3,
    pub radius: f32,
    pub seed: u32,
}

/// A gate of a field's race course: centre (orbit-following axes, m), facing, radius (m)
#[derive(Clone, Copy, Debug)]
pub struct Gate {
    pub centre: DVec3,
    pub normal: DVec3,
    pub radius: f64,
}

impl Gate {
    /// Did a move from `a` to `b` (same axes) pass through the gate, in its facing direction
    /// or against it?
    pub fn crossed(&self, a: DVec3, b: DVec3) -> bool {
        let da = (a - self.centre).dot(self.normal);
        let db = (b - self.centre).dot(self.normal);
        if da.signum() == db.signum() || (da - db).abs() < 1e-9 {
            return false;
        }
        let f = da / (da - db);
        let p = a + (b - a) * f;
        (p - self.centre).length() < self.radius
    }
}

impl Poi {
    /// Rocks of an asteroid field (empty for other kinds). The gate course is kept clear.
    pub fn rocks(&self) -> Vec<Rock> {
        if self.kind != PoiKind::AsteroidField {
            return Vec::new();
        }
        let mut r = Rng::new(self.seed as u64 * 31 + 7);
        let gates = self.gates();
        let mut out = Vec::new();
        let mut tries = 0;
        while out.len() < 260 && tries < 4000 {
            tries += 1;
            // a flattened lens, denser in the middle
            let a = r.range(0.0, std::f32::consts::TAU) as f64;
            let d = (r.f32().powf(0.7) * 7000.0) as f64;
            let off = DVec3::new(a.cos() * d, r.range(-700.0, 700.0) as f64 * (1.0 - d / 9000.0), a.sin() * d);
            let big = r.chance(0.08);
            let radius = if big { r.range(150.0, 420.0) } else { r.range(12.0, 110.0) };
            let clear = gates.iter().all(|g| (off - g.centre).length() > g.radius * 2.2 + radius as f64);
            // keep the arrival point (3.5 km behind the centre) clear too
            let arrival = (off - DVec3::new(-3500.0, 0.0, 0.0)).length() > 700.0 + radius as f64;
            if clear && arrival {
                out.push(Rock { offset: off, radius, seed: r.next_u64() as u32 });
            }
        }
        out
    }

    /// The gate course of an asteroid field: a loop of gates through the rocks
    pub fn gates(&self) -> Vec<Gate> {
        if self.kind != PoiKind::AsteroidField {
            return Vec::new();
        }
        let mut r = Rng::new(self.seed as u64 * 17 + 3);
        let n = 8;
        // a loop inside the arrival point (3.5 km behind the centre): the first gate is ahead
        let base = 2000.0 + r.range(0.0, 500.0) as f64;
        let pts: Vec<DVec3> = (0..n)
            .map(|i| {
                // the first gate is off to the side ahead of the arrival point (3.5 km behind
                // the centre) and faces prograde, the way the ship arrives
                let a = -std::f64::consts::FRAC_PI_2 + i as f64 / n as f64 * std::f64::consts::TAU;
                let rr = base * (1.0 + 0.25 * (a * 2.0 + self.seed as f64).sin());
                DVec3::new(a.cos() * rr, r.range(-350.0, 350.0) as f64, a.sin() * rr)
            })
            .collect();
        (0..n)
            .map(|i| {
                let prev = pts[(i + n - 1) % n];
                let next = pts[(i + 1) % n];
                Gate { centre: pts[i], normal: (next - prev).normalize(), radius: 120.0 }
            })
            .collect()
    }
}

#[derive(Clone, Copy, Debug)]
pub struct Rings {
    /// Inner and outer radius (planet radii)
    pub inner: f64,
    pub outer: f64,
    /// Ring plane normal (planet frame)
    pub normal: DVec3,
    pub tint: [f32; 3],
}

#[derive(Clone, Debug)]
pub struct Moon {
    pub name: String,
    /// Position relative to its planet (planet frame, m)
    pub offset: DVec3,
    pub radius: f64,
    pub tint: [f32; 3],
    pub seed: u32,
}

#[derive(Clone, Debug)]
pub struct Planet {
    pub name: String,
    pub kind: WorldKind,
    pub relief: Relief,
    /// Distance from the star (system units) and angle in the system plane (rad)
    pub orbit: f64,
    pub angle: f64,
    pub rings: Option<Rings>,
    pub moons: Vec<Moon>,
    pub pois: Vec<Poi>,
    pub blurb: String,
}

#[derive(Clone, Debug)]
pub struct Giant {
    pub name: String,
    pub orbit: f64,
    pub angle: f64,
    /// Radius (m)
    pub radius: f64,
    /// Cloud band colours
    pub bands: [[f32; 3]; 3],
    pub rings: Option<Rings>,
    pub seed: u32,
}

#[derive(Clone, Debug)]
pub struct BlackHole {
    pub name: String,
    /// System-space position
    pub pos: DVec3,
    /// Event horizon and accretion disk outer radius (m)
    pub horizon: f64,
    pub disk: f64,
    /// Disk normal
    pub normal: DVec3,
}

#[derive(Clone, Debug)]
pub struct Nebula {
    pub name: String,
    /// Direction of its heart in the sky (planet frame) and angular radius (rad)
    pub dir: DVec3,
    pub size: f32,
    pub colors: [[f32; 3]; 2],
}

#[derive(Clone, Copy, Debug)]
pub struct Star {
    /// Spectral class letter
    pub class: char,
    pub color: [f32; 3],
}

#[derive(Clone, Debug)]
pub struct StarSystem {
    pub name: String,
    pub star: Star,
    /// Galaxy-space position (light years)
    pub pos: DVec3,
    /// Map position inside the galaxy (-1..1)
    pub map: [f32; 2],
    /// System plane axes
    pub plane: (DVec3, DVec3),
    pub planets: Vec<Planet>,
    pub giants: Vec<Giant>,
    pub black_hole: Option<BlackHole>,
    pub nebula: Option<Nebula>,
}

impl StarSystem {
    /// System-space position of a body on the plane
    pub fn at(&self, orbit: f64, angle: f64) -> DVec3 {
        (self.plane.0 * angle.cos() + self.plane.1 * angle.sin()) * orbit
    }

    pub fn planet_pos(&self, i: usize) -> DVec3 {
        let p = &self.planets[i];
        self.at(p.orbit, p.angle)
    }

    /// Direction to the star from planet `i` (planet frame)
    pub fn sun_dir(&self, i: usize) -> DVec3 {
        (-self.planet_pos(i)).normalize()
    }
}

#[derive(Clone, Debug)]
pub struct Galaxy {
    pub name: String,
    pub kind: GalaxyKind,
    pub tint: [f32; 3],
    /// Universe-space position (millions of light years)
    pub pos: DVec3,
    /// Map position (-1..1)
    pub map: [f32; 2],
    /// Disc normal (as seen in other galaxies' skies)
    pub normal: DVec3,
    /// Direction of the galaxy's own band in its systems' skies
    pub band: DVec3,
    pub systems: Vec<StarSystem>,
}

/// Where the player is: which planet's physics is running
#[derive(Clone, Copy, Debug, PartialEq, Eq, Default)]
pub struct Loc {
    pub galaxy: usize,
    pub system: usize,
    pub planet: usize,
}

/// What a course is set to
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Place {
    /// The galaxy's first system
    Galaxy,
    /// The system's first planet
    System,
    Planet(usize),
    /// Planet, point of interest
    Poi(usize, usize),
    BlackHole,
}

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Target {
    pub galaxy: usize,
    pub system: usize,
    pub place: Place,
}

/// How far a target is
#[derive(Clone, Copy, Debug)]
pub enum Distance {
    Metres(f64),
    LightYears(f64),
    MegaLightYears(f64),
}

impl Distance {
    pub fn label(self) -> String {
        match self {
            Distance::Metres(m) if m < 10_000.0 => format!("{:.2} KM", m / 1000.0),
            Distance::Metres(m) if m < 1.0e6 => format!("{:.0} KM", m / 1000.0),
            Distance::Metres(m) if m < 1.0e9 => format!("{:.1} K KM", m / 1.0e6),
            Distance::Metres(m) => format!("{:.2} M KM", m / 1.0e9),
            Distance::LightYears(l) => format!("{l:.1} LY"),
            Distance::MegaLightYears(l) => format!("{l:.1} MLY"),
        }
    }
}

pub struct Universe {
    pub galaxies: Vec<Galaxy>,
}

// --------------------------------------------------------------------------- names

const SYL_A: [&str; 24] = ["AL", "BRI", "CAE", "DOR", "EL", "FEN", "GAL", "HAL", "IR", "JUN", "KES", "LYR", "MOR", "NAV", "OR", "PEL", "QUI", "RAV", "SOL", "TAL", "UMB", "VEL", "WYN", "ZEPH"];
const SYL_B: [&str; 20] = ["A", "E", "I", "O", "U", "AE", "IO", "Y", "EA", "OR", "AN", "EL", "IS", "ON", "AR", "EN", "IL", "UN", "OS", "IN"];
const SYL_C: [&str; 18] = ["DRA", "MIS", "TH", "NE", "RIS", "VAN", "LOS", "KA", "RA", "TIS", "MA", "NIX", "DUN", "BEL", "ROS", "WEN", "TOR", "LIA"];
const COZY: [&str; 24] = [
    "HEARTH", "LANTERN", "THISTLE", "KETTLE", "MAPLE", "QUILT", "EMBER", "WILLOW", "BRAMBLE", "MOSS", "CINDER", "HONEY", "PEBBLE", "FERN", "TEACUP", "ACORN", "MITTEN", "CLOVER", "BISCUIT", "PINE", "SAFFRON", "JUNIPER", "COCOA", "FOXGLOVE",
];
const FIELD_WORDS: [&str; 8] = ["DRIFT", "SHOAL", "SCATTER", "REEF", "CLUSTER", "SWARM", "TUMBLE", "SHELF"];
const WRECK_WORDS: [&str; 8] = ["OUTPOST", "WAYSTATION", "DEPOT", "RELAY", "HAVEN", "DOCK", "ARK", "LODGE"];
const BEACON_WORDS: [&str; 6] = ["BEACON", "LIGHTHOUSE", "WHISPER", "ECHO", "CHIME", "SIGNAL"];

fn name(r: &mut Rng) -> String {
    let mut s = r.pick(&SYL_A).to_string();
    s += r.pick(&SYL_B);
    if r.chance(0.7) {
        s += r.pick(&SYL_C);
    }
    s
}

fn mix3(a: [f32; 3], b: [f32; 3], t: f32) -> [f32; 3] {
    [a[0] + (b[0] - a[0]) * t, a[1] + (b[1] - a[1]) * t, a[2] + (b[2] - a[2]) * t]
}

fn rand_dir(r: &mut Rng) -> DVec3 {
    loop {
        let v = DVec3::new(r.range(-1.0, 1.0) as f64, r.range(-1.0, 1.0) as f64, r.range(-1.0, 1.0) as f64);
        let l = v.length();
        if l > 0.1 && l <= 1.0 {
            return v / l;
        }
    }
}

fn tilt(r: &mut Rng, base: DVec3, max: f64) -> DVec3 {
    (base + rand_dir(r) * (r.f32() as f64 * max)).normalize()
}

const STARS: [(char, [f32; 3]); 6] = [('M', [1.0, 0.62, 0.42]), ('K', [1.0, 0.80, 0.60]), ('G', [1.0, 0.95, 0.85]), ('F', [0.97, 0.97, 1.0]), ('A', [0.82, 0.88, 1.0]), ('B', [0.66, 0.76, 1.0])];

fn world_relief(kind: WorldKind, seed: u32) -> Relief {
    // (continents, mountains, seas), then the small-scale surface: hills, rough, dunes, terraces
    let ((land, mountains, seas), (hills, rough, dunes, terrace)) = match kind {
        WorldKind::Verdant => ((0.07, 1.0, true), (240.0, 22.0, 0.0, 0.0)),
        WorldKind::Ocean => ((-0.12, 0.7, true), (170.0, 18.0, 6.0, 0.0)),
        WorldKind::Desert => ((0.05, 1.3, false), (150.0, 14.0, 22.0, 70.0)),
        WorldKind::Ice => ((0.0, 1.1, false), (210.0, 30.0, 8.0, 0.0)),
        WorldKind::Lava => ((0.04, 1.5, false), (260.0, 38.0, 0.0, 45.0)),
        WorldKind::Toxic => ((-0.02, 0.9, true), (180.0, 26.0, 10.0, 35.0)),
    };
    Relief { seed, home: false, land, mountains, seas, hills, rough, dunes, terrace }
}

fn blurb(kind: WorldKind, r: &mut Rng) -> String {
    let lines: &[&str] = match kind {
        WorldKind::Verdant => &["SOFT GREEN HILLS AND WARM SEAS.", "MEADOWS AS FAR AS THE EYE CAN SEE.", "A GENTLE WORLD WITH LONG SUMMERS."],
        WorldKind::Ocean => &["ONE ENDLESS SEA, DOTTED WITH ISLANDS.", "WAVES THAT NEVER MEET A COAST.", "TURQUOISE SHALLOWS, DEEP BLUE TRENCHES."],
        WorldKind::Desert => &["AMBER DUNES AND QUIET CANYONS.", "DRY BASINS UNDER A PEACH SKY.", "WIND-CARVED MESAS, WARM NIGHTS."],
        WorldKind::Ice => &["FROZEN SEAS UNDER A PALE SUN.", "GLACIERS THAT GLOW AT DUSK.", "SNOWFIELDS AND BLUE ICE CLIFFS."],
        WorldKind::Lava => &["BASALT PLAINS AND RIVERS OF FIRE.", "A YOUNG WORLD, STILL COOLING.", "EMBER-LIT VALLEYS, ASH-GREY PEAKS."],
        WorldKind::Toxic => &["SAFFRON HAZE OVER VIOLET SEAS.", "ACID LAKES, STRANGE BLOOMS.", "A GOLDEN SKY YOU SHOULDN'T BREATHE."],
    };
    r.pick(lines).to_string()
}

impl Universe {
    /// The universe for a seed. Galaxy 0, system 0, planet 0 is the home planet.
    pub fn generate(seed: u64) -> Universe {
        let mut r = Rng::new(seed);
        let n_gal = 4;
        let gal_kinds = [GalaxyKind::Spiral, GalaxyKind::Barred, GalaxyKind::Elliptical, GalaxyKind::Ring];
        let gal_tints = [[0.95, 0.85, 0.75], [0.70, 0.80, 1.0], [1.0, 0.75, 0.62], [0.78, 0.92, 0.88]];
        let gal_names = ["HEARTHLIGHT", "LANTERN REACH", "THE AMBER VEIL", "WILLOW RING"];
        let gal_map = [[-0.45f32, 0.15f32], [0.38, -0.35], [0.5, 0.42], [-0.15, -0.55]];
        let mut galaxies = Vec::new();
        for g in 0..n_gal {
            let pos = if g == 0 { DVec3::ZERO } else { DVec3::new(gal_map[g][0] as f64 * 6.0, r.range(-0.8, 0.8) as f64, gal_map[g][1] as f64 * 6.0) };
            let n_sys = 7 + r.range_i(0, 3) as usize;
            let mut systems = Vec::new();
            let arms = 2.0 + (g % 2) as f32;
            for s in 0..n_sys {
                // along spiral arms on the map
                let arm = (s % arms as usize) as f32;
                let t = (s as f32 + 1.0) / (n_sys as f32 + 1.0);
                let a = arm / arms * std::f32::consts::TAU + t * 4.2 + r.range(-0.25, 0.25);
                let rad = 0.18 + t * 0.72;
                let map = if g == 0 && s == 0 { [0.33, 0.22] } else { [a.cos() * rad, a.sin() * rad * 0.82] };
                let spos = DVec3::new(map[0] as f64 * 900.0, r.range(-40.0, 40.0) as f64, map[1] as f64 * 900.0);
                systems.push(Self::gen_system(&mut r, g, s, spos, map));
            }
            galaxies.push(Galaxy {
                name: gal_names[g].to_string(),
                kind: gal_kinds[g],
                tint: gal_tints[g],
                pos,
                map: gal_map[g],
                normal: rand_dir(&mut r),
                band: if g == 0 { DVec3::new(0.3, 0.55, -0.78).normalize() } else { rand_dir(&mut r) },
                systems,
            });
        }
        Universe { galaxies }
    }

    fn gen_system(r: &mut Rng, g: usize, s: usize, pos: DVec3, map: [f32; 2]) -> StarSystem {
        let home = g == 0 && s == 0;
        let star_i = if home { 2 } else { r.range_i(0, STARS.len() as i32) as usize };
        let star = Star { class: STARS[star_i].0, color: STARS[star_i].1 };
        // system plane: home's contains the direction from the star to home
        let (e1, e2) = if home {
            let e1 = -HOME_SUN.normalize();
            let e2 = e1.cross(DVec3::Y).normalize();
            (e1, e2)
        } else {
            let n = tilt(r, DVec3::Y, 0.6);
            let e1 = n.cross(DVec3::X).normalize();
            (e1, n.cross(e1))
        };
        let sys_name = if home { "EMBERHOLD".to_string() } else { format!("{} {}", r.pick(&COZY), name(r)) };
        let n_planets = if home { 3 } else { 2 + r.range_i(0, 3) as usize };
        let kinds = [WorldKind::Ocean, WorldKind::Desert, WorldKind::Ice, WorldKind::Lava, WorldKind::Toxic, WorldKind::Verdant];
        let mut planets = Vec::new();
        let mut orbit = 4.0 + r.range(0.0, 3.0) as f64;
        for p in 0..n_planets {
            let kind = if home && p == 0 {
                WorldKind::Verdant
            } else if home && p == 1 {
                WorldKind::Ice
            } else if home && p == 2 {
                WorldKind::Desert
            } else {
                *r.pick(&kinds)
            };
            let pseed = (g * 1000 + s * 50 + p + 1) as u32;
            let relief = if home && p == 0 { Relief::HOME } else { world_relief(kind, pseed) };
            let angle = if home && p == 0 { 0.0 } else { r.range(0.0, std::f32::consts::TAU) as f64 };
            let pname = if home && p == 0 { "MEADOWMERE".to_string() } else { name(r) };
            let rings = r.chance(if home && p == 0 { 1.0 } else { 0.3 }).then(|| Rings {
                inner: 1.38 + r.range(0.0, 0.15) as f64,
                outer: 2.0 + r.range(0.0, 0.6) as f64,
                normal: tilt(r, DVec3::new(0.25, 1.0, 0.15).normalize(), 0.4),
                tint: mix3([0.86, 0.80, 0.70], [0.75, 0.80, 0.88], r.f32()),
            });
            let n_moons = r.range_i(0, 3) as usize + if home && p == 0 { 1 } else { 0 };
            let moons = (0..n_moons)
                .map(|m| Moon {
                    name: format!("{} {}", pname, ["I", "II", "III", "IV"][m.min(3)]),
                    offset: rand_dir(r) * (2.6e7 + r.range(0.0, 3.5e7) as f64),
                    radius: 1.1e5 + r.range(0.0, 2.2e5) as f64,
                    tint: mix3([0.62, 0.60, 0.58], [0.72, 0.66, 0.58], r.f32()),
                    seed: r.next_u64() as u32,
                })
                .collect();
            // points of interest: always an asteroid field and a beacon at home
            let mut pois = Vec::new();
            let poi_kinds = if home && p == 0 {
                vec![PoiKind::AsteroidField, PoiKind::Beacon, PoiKind::Derelict]
            } else {
                let mut v = Vec::new();
                if r.chance(0.55) {
                    v.push(PoiKind::AsteroidField);
                }
                if r.chance(0.45) {
                    v.push(PoiKind::Derelict);
                }
                if r.chance(0.6) || v.is_empty() {
                    v.push(PoiKind::Beacon);
                }
                v
            };
            for (k, pk) in poi_kinds.into_iter().enumerate() {
                let word = match pk {
                    PoiKind::AsteroidField => r.pick(&FIELD_WORDS),
                    PoiKind::Derelict => r.pick(&WRECK_WORDS),
                    PoiKind::Beacon => r.pick(&BEACON_WORDS),
                };
                let alt = 140_000.0 + k as f64 * 25_000.0 + r.range(0.0, 15_000.0) as f64;
                pois.push(Poi {
                    name: format!("{} {}", r.pick(&COZY), word),
                    kind: pk,
                    orbit: CircularOrbit { radius: RADIUS_F64 + alt, normal: tilt(r, DVec3::Y, 0.5), phase: r.range(0.0, std::f32::consts::TAU) as f64 },
                    seed: r.next_u64() as u32,
                });
            }
            let blurb = blurb(kind, r);
            planets.push(Planet { name: pname, kind, relief, orbit, angle, rings, moons, pois, blurb });
            orbit += 3.5 + r.range(0.0, 5.0) as f64;
        }
        let n_giants = if home { 1 } else { r.range_i(0, 3) as usize };
        let palettes = [
            [[0.86, 0.72, 0.55], [0.72, 0.52, 0.38], [0.95, 0.88, 0.76]],
            [[0.55, 0.70, 0.88], [0.40, 0.52, 0.75], [0.82, 0.90, 0.97]],
            [[0.80, 0.62, 0.78], [0.58, 0.42, 0.62], [0.93, 0.84, 0.92]],
            [[0.62, 0.82, 0.72], [0.42, 0.62, 0.56], [0.86, 0.95, 0.88]],
        ];
        let giants = (0..n_giants)
            .map(|_| {
                let o = orbit;
                orbit += 6.0 + r.range(0.0, 8.0) as f64;
                Giant {
                    name: name(r),
                    orbit: o,
                    angle: if home { 0.32 } else { r.range(0.0, std::f32::consts::TAU) as f64 },
                    radius: 4.5e6 + r.range(0.0, 4.0e6) as f64,
                    bands: *r.pick(&palettes),
                    rings: r.chance(0.5).then(|| Rings { inner: 1.4, outer: 2.3, normal: tilt(r, DVec3::Y, 0.5), tint: [0.85, 0.80, 0.72] }),
                    seed: r.next_u64() as u32,
                }
            })
            .collect();
        let black_hole = (!home && r.chance(0.3) || (g == 0 && s == 1)).then(|| {
            let a = r.range(0.0, std::f32::consts::TAU) as f64;
            let d = orbit + 6.0;
            BlackHole {
                name: format!("THE {}", ["HUSH", "DEEP", "MAW", "QUIET", "LULL", "SPINDLE"][r.range_i(0, 6) as usize]),
                pos: (e1 * a.cos() + e2 * a.sin()) * d + e1.cross(e2) * r.range(-3.0, 3.0) as f64,
                horizon: 2.0e6,
                disk: 2.4e7,
                normal: tilt(r, e1.cross(e2), 0.5),
            }
        });
        let nebula = (home || r.chance(0.5)).then(|| {
            let palettes = [
                [[0.85, 0.35, 0.55], [0.35, 0.45, 0.95]],
                [[0.30, 0.75, 0.85], [0.55, 0.30, 0.85]],
                [[0.95, 0.55, 0.30], [0.80, 0.25, 0.45]],
                [[0.40, 0.85, 0.55], [0.25, 0.45, 0.80]],
            ];
            Nebula {
                name: format!("{} NEBULA", name(r)),
                dir: if home { DVec3::new(0.65, 0.35, -0.67).normalize() } else { rand_dir(r) },
                size: r.range(0.35, 0.6),
                colors: *r.pick(&palettes),
            }
        });
        StarSystem { name: sys_name, star, pos, map, plane: (e1, e2), planets, giants, black_hole, nebula }
    }

    pub fn system(&self, l: Loc) -> &StarSystem {
        &self.galaxies[l.galaxy].systems[l.system]
    }

    pub fn planet(&self, l: Loc) -> &Planet {
        &self.system(l).planets[l.planet]
    }

    /// Where a course ends: the planet whose physics runs there
    pub fn arrival_loc(&self, t: &Target) -> Loc {
        let sys = &self.galaxies[t.galaxy].systems[t.system];
        let planet = match t.place {
            Place::Galaxy | Place::System => 0,
            Place::Planet(p) | Place::Poi(p, _) => p,
            Place::BlackHole => {
                // the planet nearest to the black hole
                let bh = sys.black_hole.as_ref().map_or(DVec3::ZERO, |b| b.pos);
                (0..sys.planets.len()).min_by(|&a, &b| (sys.planet_pos(a) - bh).length().total_cmp(&(sys.planet_pos(b) - bh).length())).unwrap_or(0)
            }
        };
        Loc { galaxy: t.galaxy, system: if t.place == Place::Galaxy { 0 } else { t.system }, planet }
    }

    /// Display name of a target
    pub fn target_name(&self, t: &Target) -> String {
        let g = &self.galaxies[t.galaxy];
        let s = &g.systems[t.system];
        match t.place {
            Place::Galaxy => g.name.clone(),
            Place::System => s.name.clone(),
            Place::Planet(p) => s.planets[p].name.clone(),
            Place::Poi(p, i) => s.planets[p].pois[i].name.clone(),
            Place::BlackHole => s.black_hole.as_ref().map_or("BLACK HOLE".into(), |b| b.name.clone()),
        }
    }

    /// Direction (planet frame of `from`) and distance from a ship at planet-frame position
    /// `pos` (m) on planet `from`, at time `t`, to a target. `None` when the target is where
    /// the ship already is (same planet for a planet / system target).
    pub fn course(&self, from: Loc, pos: DVec3, t: f64, target: &Target) -> Option<(DVec3, Distance)> {
        if target.galaxy != from.galaxy {
            let d = self.galaxies[target.galaxy].pos - self.galaxies[from.galaxy].pos;
            return Some((d.normalize(), Distance::MegaLightYears(d.length())));
        }
        if target.system != from.system {
            let g = &self.galaxies[from.galaxy];
            let d = g.systems[target.system].pos - g.systems[from.system].pos;
            return Some((d.normalize(), Distance::LightYears(d.length())));
        }
        let sys = self.system(from);
        let here = sys.planet_pos(from.planet) * SYSTEM_UNIT + pos;
        let to = |p: DVec3| -> Option<(DVec3, Distance)> {
            let d = p - here;
            Some((d.normalize(), Distance::Metres(d.length())))
        };
        match target.place {
            Place::Galaxy | Place::System => (from.planet != 0).then(|| to(sys.planet_pos(0) * SYSTEM_UNIT)).flatten(),
            Place::Planet(p) => (from.planet != p).then(|| to(sys.planet_pos(p) * SYSTEM_UNIT)).flatten(),
            Place::Poi(p, i) => {
                let poi = &sys.planets[p].pois[i];
                to(sys.planet_pos(p) * SYSTEM_UNIT + poi.orbit.state(t).0)
            }
            Place::BlackHole => sys.black_hole.as_ref().and_then(|b| to(b.pos * SYSTEM_UNIT)),
        }
    }

    /// Every discoverable thing: (target, label) in catalogue order
    pub fn discoverables(&self) -> Vec<Target> {
        let mut v = Vec::new();
        for (g, gal) in self.galaxies.iter().enumerate() {
            for (s, sys) in gal.systems.iter().enumerate() {
                v.push(Target { galaxy: g, system: s, place: Place::System });
                for (p, pl) in sys.planets.iter().enumerate() {
                    v.push(Target { galaxy: g, system: s, place: Place::Planet(p) });
                    for i in 0..pl.pois.len() {
                        v.push(Target { galaxy: g, system: s, place: Place::Poi(p, i) });
                    }
                }
                if sys.black_hole.is_some() {
                    v.push(Target { galaxy: g, system: s, place: Place::BlackHole });
                }
            }
        }
        v
    }
}

/// Arrival state for a course (planet-frame position, velocity, nose direction) on the
/// arrival planet at time `t`: a circular orbit at 150 km for planets, 3.5 km behind a point
/// of interest on its orbit, or far out facing a black hole
pub fn arrival(u: &Universe, target: &Target, t: f64) -> (DVec3, DVec3, DVec3) {
    let loc = u.arrival_loc(target);
    let sys = u.system(loc);
    match target.place {
        Place::Poi(p, i) => {
            let poi = &sys.planets[p].pois[i];
            let (pos, vel) = poi.orbit.state(t);
            let ax = poi.orbit.axes(t);
            let back = ax.x_axis * -3500.0;
            (pos + back, vel, ax.x_axis)
        }
        Place::BlackHole => {
            let bh = sys.black_hole.as_ref().expect("black hole");
            let planet = sys.planet_pos(loc.planet) * SYSTEM_UNIT;
            let to_bh = bh.pos * SYSTEM_UNIT - planet;
            // stand off a few disk radii, on the planet's side and above the disk plane so
            // it shows as a tilted ring, coasting
            let dir = to_bh.normalize();
            let n = if bh.normal.dot(-dir) >= 0.0 { bh.normal } else { -bh.normal };
            let out = (-dir * 0.75 + n * 0.55).normalize();
            let pos = to_bh + out * bh.disk * 3.4;
            (pos, DVec3::ZERO, -out)
        }
        _ => {
            // a circular orbit on the day side, in the system plane
            let sun = sys.sun_dir(loc.planet);
            let n = sys.plane.0.cross(sys.plane.1).normalize();
            let r = RADIUS_F64 + 150_000.0;
            let p = (sun * 0.8 + n.cross(sun) * 0.6).normalize() * r;
            let v = n.cross(p).normalize() * (MU / r).sqrt();
            // nose a little down: the new world fills the lower part of the view
            let fwd = (v.normalize() * 0.93 - p.normalize() * 0.36).normalize();
            (p, v, fwd)
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn deterministic_with_home() {
        let a = Universe::generate(7);
        let b = Universe::generate(7);
        assert_eq!(a.galaxies.len(), b.galaxies.len());
        assert_eq!(a.galaxies[1].systems[2].name, b.galaxies[1].systems[2].name);
        let home = a.planet(Loc::default());
        assert_eq!(home.relief, Relief::HOME);
        assert_eq!(home.kind, WorldKind::Verdant);
        // the home sun is where the scenery's light comes from
        let sun = a.system(Loc::default()).sun_dir(0);
        assert!((sun - HOME_SUN.normalize()).length() < 1e-9, "{sun}");
        for g in &a.galaxies {
            assert!(g.systems.len() >= 7);
            for s in &g.systems {
                assert!(!s.planets.is_empty());
                for p in &s.planets {
                    assert!(!p.pois.is_empty());
                }
            }
        }
        assert!(a.galaxies[0].systems[1].black_hole.is_some());
    }

    #[test]
    fn poi_orbits_and_arrivals() {
        let u = Universe::generate(7);
        let poi = &u.planet(Loc::default()).pois[0];
        let (p0, v0) = poi.orbit.state(0.0);
        let (p1, _) = poi.orbit.state(1.0);
        assert!((p1 - p0 - v0).length() < 5.0, "velocity matches the motion");
        assert!(((v0.length() - (MU / poi.orbit.radius).sqrt()) / v0.length()).abs() < 1e-9);
        let t = Target { galaxy: 0, system: 0, place: Place::Poi(0, 0) };
        let (pos, vel, fwd) = arrival(&u, &t, 100.0);
        let (pp, pv) = poi.orbit.state(100.0);
        assert!(((pos - pp).length() - 3500.0).abs() < 1.0);
        assert!((vel - pv).length() < 1e-6);
        assert!(fwd.dot((pp - pos).normalize()) > 0.99, "faces the field");
        // a planet arrival is a circular orbit above the air
        let (pos, vel, _) = arrival(&u, &Target { galaxy: 0, system: 0, place: Place::Planet(1) }, 0.0);
        let o = crate::planet::orbit((pos - DVec3::Y * RADIUS_F64).as_vec3(), vel.as_vec3());
        assert!(o.periapsis > 140_000.0 && o.apoapsis < 160_000.0, "{o:?}");
    }

    #[test]
    fn gates_and_rocks() {
        let u = Universe::generate(7);
        let poi = u.planet(Loc::default()).pois.iter().find(|p| p.kind == PoiKind::AsteroidField).unwrap();
        let gates = poi.gates();
        assert_eq!(gates.len(), 8);
        let rocks = poi.rocks();
        assert!(rocks.len() > 150, "{}", rocks.len());
        for g in &gates {
            for r in &rocks {
                assert!((r.offset - g.centre).length() > g.radius + r.radius as f64);
            }
        }
        let g = gates[0];
        assert!(g.crossed(g.centre - g.normal * 5.0, g.centre + g.normal * 5.0));
        // the first gate is ahead of the arrival point, facing the way the ship comes in
        let first = gates[0];
        assert!(first.centre.x > -3000.0 && first.normal.x > 0.9, "{first:?}");
        assert!(!g.crossed(g.centre - g.normal * 5.0 + DVec3::Y * 200.0, g.centre + g.normal * 5.0 + DVec3::Y * 200.0));
        assert!(!g.crossed(g.centre + g.normal * 5.0, g.centre + g.normal * 9.0));
    }

    #[test]
    fn courses() {
        let u = Universe::generate(7);
        let here = Loc::default();
        let pos = DVec3::Y * (RADIUS_F64 + 150_000.0);
        let (d, dist) = u.course(here, pos, 0.0, &Target { galaxy: 0, system: 0, place: Place::Planet(1) }).unwrap();
        assert!((d.length() - 1.0).abs() < 1e-9);
        assert!(matches!(dist, Distance::Metres(m) if m > 1e7));
        assert!(u.course(here, pos, 0.0, &Target { galaxy: 0, system: 0, place: Place::Planet(0) }).is_none());
        assert!(matches!(u.course(here, pos, 0.0, &Target { galaxy: 0, system: 3, place: Place::System }), Some((_, Distance::LightYears(_)))));
        assert!(matches!(u.course(here, pos, 0.0, &Target { galaxy: 2, system: 0, place: Place::Galaxy }), Some((_, Distance::MegaLightYears(_)))));
    }
}
