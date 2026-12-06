//! Airfield layout: runway, taxiways, apron and buildings. Plain data shared by the
//! simulation (surfaces, spawn point) and the renderer (meshes).
//!
//! World frame: +X east, +Y up, -Z north. Heading 0 deg = north, 90 deg = east.
use glam::{Quat, Vec2, Vec3};

/// Ground surface under a point (friction, sound, colour)
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Surface {
    Runway,
    Taxiway,
    Apron,
    Grass,
    Rock,
    Water,
}

impl Surface {
    pub fn is_paved(self) -> bool {
        matches!(self, Surface::Runway | Surface::Taxiway | Surface::Apron)
    }

    /// Rolling resistance multiplier and max friction multiplier
    pub fn friction(self) -> (f32, f32) {
        match self {
            Surface::Runway | Surface::Taxiway | Surface::Apron => (1.0, 1.0),
            Surface::Grass => (4.0, 0.55),
            Surface::Rock => (3.0, 0.7),
            Surface::Water => (30.0, 0.2),
        }
    }
}

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum BuildingKind {
    /// Arched hangar, doors facing `yaw` direction
    Hangar,
    /// Control tower with glass cab
    Tower,
    /// Small flat-roofed building (fire station, offices)
    Office,
    /// Fuel tanks
    FuelTank,
    /// Radar dome on a tower
    Radar,
}

#[derive(Clone, Copy, Debug)]
pub struct Building {
    pub kind: BuildingKind,
    /// Centre of the footprint at ground level
    pub pos: Vec3,
    /// Rotation about +Y (rad); the building's local -Z (front) faces this way
    pub yaw: f32,
    /// Footprint half-size X/Z and height (m)
    pub size: Vec3,
}

/// Straight paved strip (taxiway, runway) on the XZ plane
#[derive(Clone, Copy, Debug)]
pub struct Strip {
    pub a: Vec2,
    pub b: Vec2,
    pub width: f32,
}

impl Strip {
    /// Distance outside the strip (<= 0 inside)
    pub fn sd(&self, p: Vec2) -> f32 {
        let ab = self.b - self.a;
        let t = ((p - self.a).dot(ab) / ab.length_squared()).clamp(0.0, 1.0);
        (p - (self.a + ab * t)).length() - self.width * 0.5
    }
}

#[derive(Clone, Debug)]
pub struct Runway {
    /// Centre of the runway surface
    pub center: Vec3,
    /// Heading of the "low" direction (runway 09 => 90 deg), degrees
    pub heading_deg: f32,
    pub length: f32,
    pub width: f32,
    /// Runway designators for the two ends ("09", "27")
    pub names: [&'static str; 2],
}

impl Runway {
    /// Unit vector along the runway in the `heading_deg` direction
    pub fn dir(&self) -> Vec3 {
        heading_vec(self.heading_deg)
    }

    /// Unit vector to the right of `dir`
    pub fn right(&self) -> Vec3 {
        let d = self.dir();
        Vec3::new(-d.z, 0.0, d.x)
    }

    /// Threshold point of end 0 (aircraft takes off towards `dir`)
    pub fn threshold(&self, end: usize) -> Vec3 {
        let s = if end == 0 { -1.0 } else { 1.0 };
        self.center + self.dir() * (s * self.length * 0.5)
    }

    /// Along-track / cross-track coordinates of a world point
    pub fn local(&self, p: Vec3) -> (f32, f32) {
        let d = p - self.center;
        (d.dot(self.dir()), d.dot(self.right()))
    }

    pub fn contains(&self, p: Vec3) -> bool {
        let (a, c) = self.local(p);
        a.abs() <= self.length * 0.5 && c.abs() <= self.width * 0.5
    }
}

/// Direction for a compass heading (deg): 0 north (-Z), 90 east (+X)
pub fn heading_vec(deg: f32) -> Vec3 {
    let h = deg.to_radians();
    Vec3::new(h.sin(), 0.0, -h.cos())
}

/// Rotation that turns body -Z (nose) to the compass heading `deg`, wings level
pub fn heading_rot(deg: f32) -> Quat {
    Quat::from_rotation_y(-deg.to_radians())
}

#[derive(Clone, Debug)]
pub struct Airfield {
    /// Elevation of the airfield surface (m above sea level)
    pub elevation: f32,
    pub runway: Runway,
    pub taxiways: Vec<Strip>,
    /// Apron: axis-aligned rectangle (min, max) on XZ
    pub apron: (Vec2, Vec2),
    pub buildings: Vec<Building>,
    /// Windsock position
    pub windsock: Vec3,
}

/// Airfield elevation (valley floor)
pub const FIELD_ELEVATION: f32 = 180.0;

impl Airfield {
    pub fn new() -> Airfield {
        let e = FIELD_ELEVATION;
        let runway = Runway { center: Vec3::new(0.0, e, 0.0), heading_deg: 90.0, length: 2800.0, width: 45.0, names: ["09", "27"] };
        // parallel taxiway 180 m south (+Z) of the centreline with links at both ends and middle
        let tz = 180.0;
        let half = runway.length * 0.5;
        let w = 23.0;
        let taxiways = vec![
            Strip { a: Vec2::new(-half + 40.0, tz), b: Vec2::new(half - 40.0, tz), width: w },
            Strip { a: Vec2::new(-half + 40.0, 0.0), b: Vec2::new(-half + 40.0, tz), width: w },
            Strip { a: Vec2::new(half - 40.0, 0.0), b: Vec2::new(half - 40.0, tz), width: w },
            Strip { a: Vec2::new(-350.0, 0.0), b: Vec2::new(-350.0, tz), width: w },
            Strip { a: Vec2::new(350.0, 0.0), b: Vec2::new(350.0, tz), width: w },
            // apron link
            Strip { a: Vec2::new(0.0, tz), b: Vec2::new(0.0, 260.0), width: w },
        ];
        let apron = (Vec2::new(-260.0, 250.0), Vec2::new(260.0, 360.0));
        let s = std::f32::consts::PI;
        let mut buildings = Vec::new();
        // hangars along the back of the apron, doors facing the runway (north, -Z)
        for (i, x) in [-200.0f32, -120.0, -40.0, 60.0].iter().enumerate() {
            let big = i == 3;
            let size = if big { Vec3::new(36.0, 0.0, 30.0) } else { Vec3::new(26.0, 0.0, 24.0) };
            let h = if big { 20.0 } else { 15.0 };
            buildings.push(Building { kind: BuildingKind::Hangar, pos: Vec3::new(*x, e, 360.0 + size.z), yaw: 0.0, size: Vec3::new(size.x, h, size.z) });
        }
        buildings.push(Building { kind: BuildingKind::Tower, pos: Vec3::new(170.0, e, 330.0), yaw: 0.0, size: Vec3::new(6.0, 32.0, 6.0) });
        buildings.push(Building { kind: BuildingKind::Office, pos: Vec3::new(215.0, e, 345.0), yaw: 0.0, size: Vec3::new(22.0, 7.0, 10.0) });
        buildings.push(Building { kind: BuildingKind::Office, pos: Vec3::new(150.0, e, 400.0), yaw: s * 0.5, size: Vec3::new(14.0, 6.0, 9.0) });
        buildings.push(Building { kind: BuildingKind::FuelTank, pos: Vec3::new(300.0, e, 420.0), yaw: 0.0, size: Vec3::new(7.0, 9.0, 7.0) });
        buildings.push(Building { kind: BuildingKind::FuelTank, pos: Vec3::new(320.0, e, 420.0), yaw: 0.0, size: Vec3::new(7.0, 9.0, 7.0) });
        buildings.push(Building { kind: BuildingKind::Radar, pos: Vec3::new(-320.0, e, 330.0), yaw: 0.0, size: Vec3::new(5.0, 14.0, 5.0) });
        Airfield { elevation: e, runway, taxiways, apron, buildings, windsock: Vec3::new(-half + 260.0, e, -80.0) }
    }

    /// Paved surface under the XZ point, if any
    pub fn paved_at(&self, x: f32, z: f32) -> Option<Surface> {
        let p = Vec3::new(x, self.elevation, z);
        if self.runway.contains(p) {
            return Some(Surface::Runway);
        }
        let q = Vec2::new(x, z);
        if self.taxiways.iter().any(|t| t.sd(q) <= 0.0) {
            return Some(Surface::Taxiway);
        }
        let (a, b) = self.apron;
        if q.x >= a.x && q.x <= b.x && q.y >= a.y && q.y <= b.y {
            return Some(Surface::Apron);
        }
        None
    }

    /// Distance (m) from the XZ point to the nearest paved area (<= 0 inside)
    pub fn paved_distance(&self, x: f32, z: f32) -> f32 {
        let q = Vec2::new(x, z);
        let (a, c) = self.runway.local(Vec3::new(x, 0.0, z));
        let rw = {
            let dx = (a.abs() - self.runway.length * 0.5).max(0.0);
            let dz = (c.abs() - self.runway.width * 0.5).max(0.0);
            let outside = (dx * dx + dz * dz).sqrt();
            if outside > 0.0 { outside } else { (a.abs() - self.runway.length * 0.5).max(c.abs() - self.runway.width * 0.5) }
        };
        let tw = self.taxiways.iter().map(|t| t.sd(q)).fold(f32::MAX, f32::min);
        let (lo, hi) = self.apron;
        let dx = (lo.x - q.x).max(q.x - hi.x);
        let dz = (lo.y - q.y).max(q.y - hi.y);
        let ap = if dx > 0.0 || dz > 0.0 { Vec2::new(dx.max(0.0), dz.max(0.0)).length() } else { dx.max(dz) };
        rw.min(tw).min(ap)
    }

    /// Start position on the threshold of runway end `end` (0 = "09"), facing down the runway:
    /// returns (point on the runway surface, heading in degrees)
    pub fn takeoff_spot(&self, end: usize) -> (Vec3, f32) {
        let d = self.runway.dir();
        let (p, h) = if end == 0 {
            (self.runway.threshold(0) + d * 60.0, self.runway.heading_deg)
        } else {
            (self.runway.threshold(1) - d * 60.0, (self.runway.heading_deg + 180.0) % 360.0)
        };
        (p, h)
    }
}

impl Default for Airfield {
    fn default() -> Self {
        Airfield::new()
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn runway_geometry() {
        let a = Airfield::new();
        assert_eq!(a.paved_at(0.0, 0.0), Some(Surface::Runway));
        assert_eq!(a.paved_at(0.0, 180.0), Some(Surface::Taxiway));
        assert_eq!(a.paved_at(0.0, -400.0), None);
        let (p, h) = a.takeoff_spot(0);
        assert!(a.runway.contains(p));
        assert_eq!(h, 90.0);
        assert!((heading_vec(90.0) - Vec3::X).length() < 1e-6);
        let fwd = heading_rot(90.0) * Vec3::NEG_Z;
        assert!((fwd - Vec3::X).length() < 1e-5, "{fwd}");
    }
}
