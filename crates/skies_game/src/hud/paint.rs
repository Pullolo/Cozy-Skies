//! Glowing vector strokes for the HUD.
//!
//! Polylines are tessellated into triangle strips with miter joins and per-vertex alpha
//! profiles: a thin core with a one-pixel feather on both sides (anti-aliased without MSAA)
//! and a dark halo (outline) that keeps the symbology readable against bright sky and terrain,
//! over a wide, soft glow whose alpha falls off linearly to the edges. Each layer is batched
//! into a few `draw_mesh` calls (fills, glows, halos, cores), so overlapping strokes never
//! cover each other's core. Strokes can be clipped to a rectangle (tape windows, the ladder
//! field) before tessellation.
use super::font;
use macroquad::models::{Mesh, Vertex, draw_mesh};
use macroquad::prelude::*;

/// macroquad's per-draw-call capacity is 10000 vertices / 5000 indices
const MAX_VTX: usize = 8000;
const MAX_IDX: usize = 4800;

/// How a stroke looks
#[derive(Clone, Copy, Debug)]
pub struct Ink {
    /// Core colour (alpha = intensity)
    pub core: Color,
    /// Glow colour (alpha = peak glow alpha at the centre of the stroke)
    pub glow: Color,
    /// Full core width (logical px)
    pub width: f32,
    /// Glow half width (logical px)
    pub glow_w: f32,
    /// Dark halo alpha (0 = none) and half width (logical px)
    pub halo: f32,
    pub halo_w: f32,
}

impl Ink {
    pub fn width(self, w: f32) -> Ink {
        Ink { width: w, ..self }
    }
    /// Scale all alphas (blinking, dimming)
    pub fn fade(self, f: f32) -> Ink {
        let f = f.clamp(0.0, 1.0);
        Ink { core: with_alpha(self.core, self.core.a * f), glow: with_alpha(self.glow, self.glow.a * f), halo: self.halo * f, ..self }
    }
    /// Stroke width matching text of cap height `size`
    pub fn for_text(self, size: f32) -> Ink {
        let w = (size * 0.1).max(1.1);
        Ink { width: w, glow_w: (self.glow_w * 0.8).max(w * 1.6), halo_w: self.halo_w - self.width * 0.5 + w * 0.5, ..self }
    }
}

pub fn with_alpha(c: Color, a: f32) -> Color {
    Color::new(c.r, c.g, c.b, a)
}

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Align {
    Left,
    Center,
    Right,
}

#[derive(Default)]
struct Buf {
    chunks: Vec<(Vec<Vertex>, Vec<u16>)>,
}

impl Buf {
    /// Make room for a primitive; returns the chunk and the index of its first new vertex
    fn room(&mut self, nv: usize, ni: usize) -> (&mut Vec<Vertex>, &mut Vec<u16>, u16) {
        let fits = self.chunks.last().is_some_and(|(v, i)| v.len() + nv <= MAX_VTX && i.len() + ni <= MAX_IDX);
        if !fits {
            self.chunks.push((Vec::with_capacity(nv.max(1024)), Vec::with_capacity(ni.max(2048))));
        }
        let (v, i) = self.chunks.last_mut().unwrap();
        let base = v.len() as u16;
        (v, i, base)
    }

    fn flush(&mut self) {
        for (vertices, indices) in self.chunks.drain(..) {
            if !indices.is_empty() {
                draw_mesh(&Mesh { vertices, indices, texture: None });
            }
        }
    }
}

/// Collects one frame's HUD geometry and draws it in layers
pub struct Painter {
    fill: Buf,
    halo: Buf,
    glow: Buf,
    core: Buf,
    clip: Option<Rect>,
    /// One physical pixel in logical units (feather width)
    px: f32,
}

fn vtx(p: Vec2, c: Color) -> Vertex {
    Vertex::new(p.x, p.y, 0.0, 0.0, 0.0, c)
}

impl Painter {
    pub fn new() -> Painter {
        Painter { fill: Buf::default(), halo: Buf::default(), glow: Buf::default(), core: Buf::default(), clip: None, px: 1.0 / screen_dpi_scale().max(0.5) }
    }

    /// Draw everything collected so far (fills, glows, halos, cores) and start a new layer.
    /// The halo goes over the glow: on a bright sky the dark outline keeps the contrast,
    /// on dark ground the glow fringe outside it still shows.
    pub fn flush(&mut self) {
        self.fill.flush();
        self.glow.flush();
        self.halo.flush();
        self.core.flush();
    }

    /// Clip following strokes to `r` (None = no clipping). Fills are not clipped.
    pub fn set_clip(&mut self, r: Option<Rect>) {
        self.clip = r;
    }

    // ------------------------------------------------------------------ strokes

    pub fn line(&mut self, a: Vec2, b: Vec2, ink: Ink) {
        self.polyline(&[a, b], false, ink);
    }

    pub fn polyline(&mut self, pts: &[Vec2], closed: bool, ink: Ink) {
        if pts.len() < 2 || pts.iter().any(|p| !p.is_finite()) {
            return;
        }
        match self.clip {
            None => self.stroke(pts, closed, ink),
            Some(r) => {
                let (runs, whole) = clip_polyline(pts, closed, r);
                if whole {
                    self.stroke(pts, closed, ink);
                } else {
                    for run in runs {
                        self.stroke(&run, false, ink);
                    }
                }
            }
        }
    }

    pub fn circle(&mut self, c: Vec2, r: f32, ink: Ink) {
        let n = ((r / self.px).sqrt() * 3.2).clamp(12.0, 64.0) as usize;
        let pts: Vec<Vec2> = (0..n).map(|i| c + Vec2::from_angle(i as f32 / n as f32 * std::f32::consts::TAU) * r).collect();
        self.polyline(&pts, true, ink);
    }

    /// Arc from angle a0 to a1 (radians, screen space: 0 = +x, positive = clockwise on screen)
    pub fn arc(&mut self, c: Vec2, r: f32, a0: f32, a1: f32, ink: Ink) {
        let span = (a1 - a0).abs();
        let n = ((r / self.px).sqrt() * 3.2 * span / std::f32::consts::TAU).clamp(3.0, 64.0) as usize;
        let pts: Vec<Vec2> = (0..=n).map(|i| c + Vec2::from_angle(a0 + (a1 - a0) * i as f32 / n as f32) * r).collect();
        self.polyline(&pts, false, ink);
    }

    /// Dashed line a->b with dashes of about `dash` px separated by `gap`, stretched so that
    /// both ends are full dashes
    pub fn dashed(&mut self, a: Vec2, b: Vec2, dash: f32, gap: f32, ink: Ink) {
        let len = a.distance(b);
        if len < 1e-3 {
            return;
        }
        let n = ((len + gap) / (dash + gap)).round().max(1.0);
        let dash = (len - (n - 1.0) * gap) / n;
        let d = (b - a) / len;
        for i in 0..n as usize {
            let s = i as f32 * (dash + gap);
            self.line(a + d * s, a + d * (s + dash), ink);
        }
    }

    /// Text in the HUD stroke font. `pos` is the anchor (left / centre / right of the text
    /// per `align`, vertically the middle of the cap height); `angle` rotates about it.
    pub fn text(&mut self, s: &str, pos: Vec2, size: f32, align: Align, angle: f32, ink: Ink) {
        let w = font::text_width(s, size);
        let x0 = match align {
            Align::Left => 0.0,
            Align::Center => -w * 0.5,
            Align::Right => -w,
        };
        let rot = Vec2::from_angle(angle);
        let ink = ink.for_text(size);
        let mut pts: Vec<Vec2> = Vec::with_capacity(16);
        font::for_each_stroke(s, size, |stroke, closed| {
            pts.clear();
            pts.extend(stroke.iter().map(|&(x, y)| pos + rot.rotate(vec2(x0 + x, y - size * 0.5))));
            self.polyline(&pts, closed, ink);
        });
    }

    // ------------------------------------------------------------------ fills

    pub fn fill_rect(&mut self, r: Rect, c: Color) {
        self.fill_poly(&[vec2(r.x, r.y), vec2(r.x + r.w, r.y), vec2(r.x + r.w, r.y + r.h), vec2(r.x, r.y + r.h)], c);
    }

    /// Convex polygon
    pub fn fill_poly(&mut self, pts: &[Vec2], c: Color) {
        if pts.len() < 3 {
            return;
        }
        let n = pts.len();
        let (v, i, base) = self.fill.room(n, (n - 2) * 3);
        v.extend(pts.iter().map(|&p| vtx(p, c)));
        for k in 1..n as u16 - 1 {
            i.extend_from_slice(&[base, base + k, base + k + 1]);
        }
    }

    /// Rectangle with rounded corners and a soft (feathered) edge of `soft` px
    pub fn fill_round_rect(&mut self, r: Rect, rad: f32, c: Color, soft: f32) {
        let rad = rad.min(r.w * 0.5).min(r.h * 0.5).max(0.0);
        let seg = 5;
        let mut ring: Vec<Vec2> = Vec::with_capacity(4 * (seg + 1));
        let corners = [(r.x + r.w - rad, r.y + rad, -0.25), (r.x + r.w - rad, r.y + r.h - rad, 0.0), (r.x + rad, r.y + r.h - rad, 0.25), (r.x + rad, r.y + rad, 0.5)];
        for (cx, cy, a0) in corners {
            for k in 0..=seg {
                let a = (a0 + 0.25 * k as f32 / seg as f32) * std::f32::consts::TAU;
                ring.push(vec2(cx, cy) + Vec2::from_angle(a) * rad);
            }
        }
        let n = ring.len();
        let centre = r.center();
        let outer: Vec<Vec2> = ring.iter().map(|&p| p + (p - centre).normalize_or_zero() * soft).collect();
        let (v, idx, base) = self.fill.room(1 + n * 2, n * 3 + n * 6);
        v.push(vtx(centre, c));
        v.extend(ring.iter().map(|&p| vtx(p, c)));
        let c0 = with_alpha(c, 0.0);
        v.extend(outer.iter().map(|&p| vtx(p, c0)));
        let n16 = n as u16;
        for k in 0..n16 {
            let a = base + 1 + k;
            let b = base + 1 + (k + 1) % n16;
            idx.extend_from_slice(&[base, a, b]);
            idx.extend_from_slice(&[a, a + n16, b, b, a + n16, b + n16]);
        }
    }

    /// Arbitrary pre-built coloured triangles (gradients, vignettes)
    pub fn fill_mesh(&mut self, verts: &[(Vec2, Color)], indices: &[u16]) {
        let (v, i, base) = self.fill.room(verts.len(), indices.len());
        v.extend(verts.iter().map(|&(p, c)| vtx(p, c)));
        i.extend(indices.iter().map(|&k| base + k));
    }

    // ------------------------------------------------------------------ tessellation

    fn stroke(&mut self, pts: &[Vec2], closed: bool, ink: Ink) {
        // drop repeated points (zero-length segments have no direction)
        let mut p: Vec<Vec2> = Vec::with_capacity(pts.len());
        for &q in pts {
            if p.last().is_none_or(|l: &Vec2| l.distance_squared(q) > 1e-6) {
                p.push(q);
            }
        }
        let mut closed = closed;
        if closed && p.len() > 2 && p[0].distance_squared(p[p.len() - 1]) < 1e-6 {
            p.pop();
        }
        if p.len() < 3 {
            closed = false;
        }
        if p.len() == 1 {
            // a dot: a tiny segment, the square caps make it a square
            let q = p[0];
            p = vec![q - vec2(0.01, 0.0), q + vec2(0.01, 0.0)];
        }
        let hw = (ink.width * 0.5).max(0.3 * self.px);
        let f = self.px;
        // thin lines: keep the coverage right by fading instead of shrinking further
        let core_a = (ink.width / (2.0 * hw)).min(1.0);
        if ink.halo > 0.0 {
            // solid dark outline just outside the core, fading over the rest of the width
            let w = ink.halo_w.max(hw + 1.5 * f);
            let solid = hw + (w - hw) * 0.5;
            strip(&mut self.halo, &p, closed, &[(-w, 0.0), (-solid, 1.0), (solid, 1.0), (w, 0.0)], Color::new(0.0, 0.07, 0.03, ink.halo), solid, w - solid);
        }
        if ink.glow.a > 0.0 {
            let g = ink.glow_w;
            strip(&mut self.glow, &p, closed, &[(-g, 0.0), (0.0, 1.0), (g, 0.0)], ink.glow, hw * 0.5, g);
        }
        let c = with_alpha(ink.core, ink.core.a * core_a);
        strip(&mut self.core, &p, closed, &[(-hw - f, 0.0), (-hw, 1.0), (hw, 1.0), (hw + f, 0.0)], c, hw, f);
    }
}

/// Tessellate a polyline with a cross-section profile `(offset, alpha)` (offsets ascending).
/// Open ends are extended by `ext` at full profile, then fade to zero over `fade`.
#[allow(clippy::too_many_arguments)]
fn strip(buf: &mut Buf, p: &[Vec2], closed: bool, prof: &[(f32, f32)], color: Color, ext: f32, fade: f32) {
    let n = p.len();
    let nseg = if closed { n } else { n - 1 };
    let seg_dir = |i: usize| (p[(i + 1) % n] - p[i]).normalize_or(Vec2::X);
    let perp = |d: Vec2| vec2(-d.y, d.x);
    // rows: (position, unit normal * miter scale, alpha multiplier)
    let mut rows: Vec<(Vec2, Vec2, f32)> = Vec::with_capacity(n + 4);
    if !closed {
        let d = seg_dir(0);
        let nn = perp(d);
        rows.push((p[0] - d * (ext + fade), nn, 0.0));
        rows.push((p[0] - d * ext, nn, 1.0));
    }
    for i in 0..n {
        let has_prev = closed || i > 0;
        let has_next = closed || i + 1 < n;
        let n_prev = if has_prev { perp(seg_dir((i + n - 1) % n)) } else { Vec2::ZERO };
        let n_next = if has_next { perp(seg_dir(i % nseg.max(1))) } else { Vec2::ZERO };
        let normal = if has_prev && has_next {
            let m = (n_prev + n_next).normalize_or(n_next);
            let s = 1.0 / m.dot(n_next).max(0.4);
            m * s
        } else if has_prev {
            n_prev
        } else {
            n_next
        };
        rows.push((p[i], normal, 1.0));
    }
    if !closed {
        let d = seg_dir(n - 2);
        let nn = perp(d);
        rows.push((p[n - 1] + d * ext, nn, 1.0));
        rows.push((p[n - 1] + d * (ext + fade), nn, 0.0));
    }
    let np = prof.len();
    let nr = rows.len();
    let nquads = if closed { nr } else { nr - 1 };
    let nv = nr * np;
    let ni = nquads * (np - 1) * 6;
    if nv > MAX_VTX || ni > MAX_IDX {
        return;
    }
    let (v, idx, base) = buf.room(nv, ni);
    for &(pos, nrm, am) in &rows {
        for &(off, a) in prof {
            v.push(vtx(pos + nrm * off, with_alpha(color, color.a * a * am)));
        }
    }
    for r in 0..nquads {
        let r0 = base + (r * np) as u16;
        let r1 = base + (((r + 1) % nr) * np) as u16;
        for j in 0..np as u16 - 1 {
            idx.extend_from_slice(&[r0 + j, r0 + j + 1, r1 + j, r1 + j, r0 + j + 1, r1 + j + 1]);
        }
    }
}

/// Liang-Barsky: parameter range of a->b inside `r`
fn clip_segment(a: Vec2, b: Vec2, r: Rect) -> Option<(f32, f32)> {
    let d = b - a;
    let mut t0: f32 = 0.0;
    let mut t1: f32 = 1.0;
    for (p, q) in [(-d.x, a.x - r.x), (d.x, r.x + r.w - a.x), (-d.y, a.y - r.y), (d.y, r.y + r.h - a.y)] {
        if p.abs() < 1e-9 {
            if q < 0.0 {
                return None;
            }
        } else {
            let t = q / p;
            if p < 0.0 {
                t0 = t0.max(t);
            } else {
                t1 = t1.min(t);
            }
        }
    }
    (t0 < t1).then_some((t0, t1))
}

/// Clip a polyline to a rectangle: the visible runs, and whether it is entirely inside
fn clip_polyline(pts: &[Vec2], closed: bool, r: Rect) -> (Vec<Vec<Vec2>>, bool) {
    let n = pts.len();
    let nseg = if closed { n } else { n - 1 };
    let mut runs: Vec<Vec<Vec2>> = Vec::new();
    let mut whole = true;
    let mut open_run = false;
    for i in 0..nseg {
        let a = pts[i];
        let b = pts[(i + 1) % n];
        match clip_segment(a, b, r) {
            None => {
                whole = false;
                open_run = false;
            }
            Some((t0, t1)) => {
                if t0 > 0.0 || t1 < 1.0 {
                    whole = false;
                }
                let pa = a + (b - a) * t0;
                let pb = a + (b - a) * t1;
                if open_run && t0 <= 0.0 {
                    runs.last_mut().unwrap().push(pb);
                } else {
                    runs.push(vec![pa, pb]);
                }
                open_run = t1 >= 1.0;
            }
        }
    }
    (runs, whole)
}
