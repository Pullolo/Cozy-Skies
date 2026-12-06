//! Flat painted decals on the ground (runway / taxiway markings, pavement patches): strokes,
//! dashes, arcs, filled polygons and a stroke font for runway designators and stand numbers.
//! Everything is emitted with an up normal at a height given by a ground function, and is
//! drawn with polygon offset (never raised: plain lifts z-fight at distance).
use crate::render::mesh::MeshBuilder;
use macroquad::math::{Vec2, Vec3};

pub struct Painter<'a> {
    pub m: MeshBuilder,
    ground: &'a dyn Fn(f32, f32) -> f32,
}

impl<'a> Painter<'a> {
    pub fn new(ground: &'a dyn Fn(f32, f32) -> f32) -> Painter<'a> {
        Painter { m: MeshBuilder::new(), ground }
    }

    fn v(&self, p: Vec2) -> Vec3 {
        Vec3::new(p.x, (self.ground)(p.x, p.y), p.y)
    }

    pub fn tri(&mut self, a: Vec2, b: Vec2, c: Vec2, col: [u8; 4]) {
        let (a, b, c) = (self.v(a), self.v(b), self.v(c));
        self.m.tri_n(a, b, c, Vec3::Y, col);
    }

    /// Triangle with a colour per corner
    pub fn tri3(&mut self, p: [Vec2; 3], col: [[u8; 4]; 3]) {
        let v = [self.v(p[0]), self.v(p[1]), self.v(p[2])];
        self.m.tri_smooth([(v[0], Vec3::Y, col[0]), (v[1], Vec3::Y, col[1]), (v[2], Vec3::Y, col[2])]);
    }

    pub fn quad(&mut self, p: [Vec2; 4], col: [u8; 4]) {
        self.tri(p[0], p[1], p[2], col);
        self.tri(p[0], p[2], p[3], col);
    }

    /// Rectangle centred at `c`, `len` along `dir`, `width` across
    pub fn rect(&mut self, c: Vec2, dir: Vec2, len: f32, width: f32, col: [u8; 4]) {
        let d = dir.normalize_or_zero() * len * 0.5;
        let r = Vec2::new(-dir.y, dir.x).normalize_or_zero() * width * 0.5;
        self.quad([c - d - r, c - d + r, c + d + r, c + d - r], col);
    }

    /// Axis-aligned rectangle (min, max), split into pieces of at most `piece` metres so
    /// it can follow gently sloping ground
    pub fn area(&mut self, lo: Vec2, hi: Vec2, piece: f32, col: [u8; 4]) {
        let nx = ((hi.x - lo.x) / piece).ceil().max(1.0) as usize;
        let nz = ((hi.y - lo.y) / piece).ceil().max(1.0) as usize;
        for j in 0..nz {
            for i in 0..nx {
                let a = Vec2::new(lo.x + (hi.x - lo.x) * i as f32 / nx as f32, lo.y + (hi.y - lo.y) * j as f32 / nz as f32);
                let b = Vec2::new(lo.x + (hi.x - lo.x) * (i + 1) as f32 / nx as f32, lo.y + (hi.y - lo.y) * (j + 1) as f32 / nz as f32);
                self.quad([a, Vec2::new(a.x, b.y), b, Vec2::new(b.x, a.y)], col);
            }
        }
    }

    /// Straight stroke from a to b, `w` wide; `cap` extends both ends by w/2
    pub fn seg(&mut self, a: Vec2, b: Vec2, w: f32, cap: bool, col: [u8; 4]) {
        let len = a.distance(b);
        if len < 1e-4 {
            return;
        }
        let d = (b - a) / len;
        let e = if cap { w * 0.5 } else { 0.0 };
        self.rect((a + b) * 0.5, d, len + 2.0 * e, w, col);
    }

    pub fn polyline(&mut self, pts: &[Vec2], w: f32, col: [u8; 4]) {
        for s in pts.windows(2) {
            self.seg(s[0], s[1], w, true, col);
        }
    }

    /// Dashed line: `dash` painted, `gap` blank, starting with paint at a
    pub fn dashed(&mut self, a: Vec2, b: Vec2, w: f32, dash: f32, gap: f32, col: [u8; 4]) {
        let len = a.distance(b);
        let d = (b - a) / len.max(1e-4);
        let mut s = 0.0;
        while s < len {
            let e = (s + dash).min(len);
            self.seg(a + d * s, a + d * e, w, false, col);
            s += dash + gap;
        }
    }

    /// Arc stroke around `c` with radius r from angle a0 to a1 (radians, in the XZ plane:
    /// angle 0 = +X, pi/2 = +Z)
    pub fn arc(&mut self, c: Vec2, r: f32, a0: f32, a1: f32, w: f32, col: [u8; 4]) {
        let n = ((a1 - a0).abs() * r / 3.0).ceil().max(3.0) as usize;
        for k in 0..n {
            let (t0, t1) = (a0 + (a1 - a0) * k as f32 / n as f32, a0 + (a1 - a0) * (k + 1) as f32 / n as f32);
            let (d0, d1) = (Vec2::new(t0.cos(), t0.sin()), Vec2::new(t1.cos(), t1.sin()));
            let (ri, ro) = (r - w * 0.5, r + w * 0.5);
            self.quad([c + d0 * ri, c + d0 * ro, c + d1 * ro, c + d1 * ri], col);
        }
    }

    /// Concave fillet between two pavement edges meeting at corner `c` (edges run along
    /// unit vectors e1, e2 away from the corner): fills the corner with a quarter-round
    pub fn fillet(&mut self, c: Vec2, e1: Vec2, e2: Vec2, r: f32, col: [u8; 4]) {
        let center = c + (e1 + e2) * r;
        let n = 8;
        let mut prev = c + e1 * r;
        for k in 1..=n {
            let phi = k as f32 / n as f32 * std::f32::consts::FRAC_PI_2;
            let p = center - e2 * r * phi.cos() - e1 * r * phi.sin();
            self.tri(c, prev, p, col);
            prev = p;
        }
    }

    /// One glyph of the stroke font in a `w` x `h` box whose lower-left corner is `origin`,
    /// glyph up along `up`, right along `right` (unit vectors on the ground)
    #[allow(clippy::too_many_arguments)]
    pub fn glyph(&mut self, ch: char, origin: Vec2, up: Vec2, right: Vec2, w: f32, h: f32, stroke: f32, col: [u8; 4]) {
        let (sx, sy) = ((w - stroke) / 3.0, (h - stroke) / 5.0);
        let at = |x: f32, y: f32| origin + right * (stroke * 0.5 + x * sx) + up * (stroke * 0.5 + y * sy);
        for line in glyph_strokes(ch) {
            let pts: Vec<Vec2> = line.iter().map(|&(x, y)| at(x, y)).collect();
            self.polyline(&pts, stroke, col);
        }
    }

    /// A string centred on `center` (glyph boxes `w` x `h`, `gap` between them)
    #[allow(clippy::too_many_arguments)]
    pub fn text(&mut self, s: &str, center: Vec2, up: Vec2, right: Vec2, w: f32, h: f32, gap: f32, stroke: f32, col: [u8; 4]) {
        let n = s.chars().count() as f32;
        let total = n * w + (n - 1.0) * gap;
        let mut o = center - right * total * 0.5 - up * h * 0.5;
        for ch in s.chars() {
            self.glyph(ch, o, up, right, w, h, stroke, col);
            o += right * (w + gap);
        }
    }
}

/// Stroke centre-lines of the digits in a 3 x 5 box (x right, y up)
pub fn glyph_strokes(ch: char) -> Vec<Vec<(f32, f32)>> {
    match ch {
        '0' => vec![vec![(0.75, 0.0), (2.25, 0.0), (3.0, 0.8), (3.0, 4.2), (2.25, 5.0), (0.75, 5.0), (0.0, 4.2), (0.0, 0.8), (0.75, 0.0)]],
        '1' => vec![vec![(0.5, 4.0), (1.7, 5.0), (1.7, 0.0)], vec![(0.5, 0.0), (2.9, 0.0)]],
        '2' => vec![vec![(0.0, 4.1), (0.8, 5.0), (2.2, 5.0), (3.0, 4.2), (3.0, 3.2), (0.0, 0.0), (3.0, 0.0)]],
        '3' => vec![
            vec![(0.0, 4.3), (0.7, 5.0), (2.3, 5.0), (3.0, 4.3), (3.0, 3.2), (2.3, 2.5), (1.1, 2.5)],
            vec![(2.3, 2.5), (3.0, 1.8), (3.0, 0.7), (2.3, 0.0), (0.7, 0.0), (0.0, 0.7)],
        ],
        '4' => vec![vec![(2.2, 0.0), (2.2, 5.0), (0.0, 1.6), (3.0, 1.6)]],
        '5' => vec![vec![(3.0, 5.0), (0.2, 5.0), (0.0, 2.8), (2.2, 2.9), (3.0, 2.2), (3.0, 0.7), (2.3, 0.0), (0.7, 0.0), (0.0, 0.7)]],
        '6' => vec![vec![(2.6, 5.0), (1.3, 5.0), (0.0, 3.4), (0.0, 0.7), (0.7, 0.0), (2.3, 0.0), (3.0, 0.7), (3.0, 2.2), (2.3, 2.9), (0.7, 2.9), (0.0, 2.2)]],
        '7' => vec![vec![(0.0, 5.0), (3.0, 5.0), (1.2, 0.0)]],
        '8' => vec![vec![
            (0.7, 2.6),
            (0.15, 3.2),
            (0.15, 4.4),
            (0.8, 5.0),
            (2.2, 5.0),
            (2.85, 4.4),
            (2.85, 3.2),
            (2.3, 2.6),
            (0.7, 2.6),
            (0.0, 1.9),
            (0.0, 0.7),
            (0.7, 0.0),
            (2.3, 0.0),
            (3.0, 0.7),
            (3.0, 1.9),
            (2.3, 2.6),
        ]],
        '9' => vec![vec![(0.4, 0.0), (1.7, 0.0), (3.0, 1.6), (3.0, 4.3), (2.3, 5.0), (0.7, 5.0), (0.0, 4.3), (0.0, 2.8), (0.7, 2.1), (2.3, 2.1), (3.0, 2.8)]],
        'A' => vec![vec![(0.0, 0.0), (0.0, 3.6), (1.5, 5.0), (3.0, 3.6), (3.0, 0.0)], vec![(0.0, 2.2), (3.0, 2.2)]],
        'B' => vec![vec![(0.0, 0.0), (0.0, 5.0), (2.2, 5.0), (3.0, 4.3), (3.0, 3.3), (2.3, 2.6), (0.0, 2.6)], vec![(2.3, 2.6), (3.0, 1.9), (3.0, 0.7), (2.3, 0.0), (0.0, 0.0)]],
        'C' => vec![vec![(3.0, 0.7), (2.3, 0.0), (0.7, 0.0), (0.0, 0.8), (0.0, 4.2), (0.7, 5.0), (2.3, 5.0), (3.0, 4.3)]],
        'D' => vec![vec![(0.0, 0.0), (0.0, 5.0), (2.0, 5.0), (3.0, 4.0), (3.0, 1.0), (2.0, 0.0), (0.0, 0.0)]],
        _ => Vec::new(),
    }
}
