//! The star map: universe -> galaxy -> star system, with a side panel for the selection
//! (what it is, how far, things to do) and a logbook of discoveries. Picking a target and
//! pressing SET COURSE (or T) puts a marker in the flight view to hyperjump to.
//!
//! Keys: arrows choose, Enter zooms in, Backspace zooms out, T sets the course, L the
//! logbook, M or Esc closes. The mouse works too (hover, click, double-click to zoom in,
//! right click to zoom out). The look: dark navy glass panels with soft corners, warm amber
//! for the selection and course, a calm teal for "you are here".
use super::font;
use super::paint::{with_alpha, Align, Ink, Painter};
use crate::scene::planet::PlanetLook;
use crate::space::activity::{clock, Nav};
use crate::space::Space;
use macroquad::prelude::*;
use skies_core::glam::DVec3;
use skies_core::universe::{GalaxyKind, Place, PoiKind, Target};

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Level {
    Universe,
    Galaxy(usize),
    System(usize, usize),
}

pub struct MapState {
    pub open: bool,
    pub level: Level,
    pub sel: usize,
    pub log: bool,
    /// Seconds since the level changed (fade-in)
    anim: f32,
    last_click: f32,
    time: f32,
    /// Opened this frame: the M press that opened it must not close it again
    fresh: bool,
}

pub enum MapAction {
    Close,
    SetCourse(Target),
}

/// Palette
const NAVY: Color = Color::new(0.03, 0.05, 0.1, 0.92);
const NAVY_SOFT: Color = Color::new(0.05, 0.075, 0.13, 0.85);
const AMBER: Color = Color::new(1.0, 0.74, 0.38, 1.0);
const TEAL: Color = Color::new(0.45, 0.93, 0.88, 1.0);
const CREAM: Color = Color::new(0.96, 0.93, 0.86, 1.0);

fn ink(c: Color, k: f32) -> Ink {
    Ink { core: c, glow: with_alpha(c, 0.1), width: 1.2 * k, glow_w: 3.0 * k, halo: 0.0, halo_w: 0.0 }
}

fn disc(p: &mut Painter, c: Vec2, r: f32, col: Color) {
    let n = ((r * 0.8) as usize).clamp(10, 40);
    let pts: Vec<Vec2> = (0..n).map(|i| c + Vec2::from_angle(i as f32 / n as f32 * std::f32::consts::TAU) * r).collect();
    p.fill_poly(&pts, col);
}

/// Soft radial glow (centre colour -> transparent)
fn glow(p: &mut Painter, c: Vec2, r: f32, col: Color) {
    let n = 28;
    let mut v = vec![(c, col)];
    for i in 0..n {
        v.push((c + Vec2::from_angle(i as f32 / n as f32 * std::f32::consts::TAU) * r, with_alpha(col, 0.0)));
    }
    let mut idx = Vec::new();
    for i in 0..n as u16 {
        idx.extend_from_slice(&[0, 1 + i, 1 + (i + 1) % n as u16]);
    }
    p.fill_mesh(&v, &idx);
}

fn diamond(p: &mut Painter, c: Vec2, r: f32, ink: Ink) {
    p.polyline(&[c + vec2(0.0, -r), c + vec2(r, 0.0), c + vec2(0.0, r), c + vec2(-r, 0.0)], true, ink);
}

fn rgb(c: [f32; 3], a: f32) -> Color {
    Color::new(c[0], c[1], c[2], a)
}

fn place_label(space: &Space, t: &Target) -> &'static str {
    let s = &space.uni.galaxies[t.galaxy].systems[t.system];
    match t.place {
        Place::Galaxy => space.uni.galaxies[t.galaxy].kind.label(),
        Place::System => "STAR SYSTEM",
        Place::Planet(p) => s.planets[p].kind.label(),
        Place::Poi(p, i) => s.planets[p].pois[i].kind.label(),
        Place::BlackHole => "BLACK HOLE",
    }
}

impl MapState {
    pub fn new() -> MapState {
        MapState { open: false, level: Level::Universe, sel: 0, log: false, anim: 0.0, last_click: -1.0, time: 0.0, fresh: false }
    }

    /// Open on the system the ship is in, with the course (or this planet) selected
    pub fn open_at(&mut self, space: &Space, nav: &Nav) {
        self.open = true;
        self.log = false;
        let l = space.loc;
        let (g, s) = nav.course.map_or((l.galaxy, l.system), |c| (c.galaxy, c.system));
        self.level = Level::System(g, s);
        let items = self.items(space);
        self.sel = nav.course.and_then(|c| items.iter().position(|t| *t == c)).or_else(|| items.iter().position(|t| t.place == Place::Planet(l.planet) && g == l.galaxy && s == l.system)).unwrap_or(0);
        self.anim = 0.0;
        self.fresh = true;
    }

    fn go(&mut self, level: Level, sel: usize) {
        self.level = level;
        self.sel = sel;
        self.anim = 0.0;
    }

    /// Selectable targets of the current level
    fn items(&self, space: &Space) -> Vec<Target> {
        match self.level {
            Level::Universe => (0..space.uni.galaxies.len()).map(|g| Target { galaxy: g, system: 0, place: Place::Galaxy }).collect(),
            Level::Galaxy(g) => (0..space.uni.galaxies[g].systems.len()).map(|s| Target { galaxy: g, system: s, place: Place::System }).collect(),
            Level::System(g, s) => {
                let sys = &space.uni.galaxies[g].systems[s];
                let mut v = Vec::new();
                for (p, pl) in sys.planets.iter().enumerate() {
                    v.push(Target { galaxy: g, system: s, place: Place::Planet(p) });
                    for i in 0..pl.pois.len() {
                        v.push(Target { galaxy: g, system: s, place: Place::Poi(p, i) });
                    }
                }
                if sys.black_hole.is_some() {
                    v.push(Target { galaxy: g, system: s, place: Place::BlackHole });
                }
                v
            }
        }
    }

    fn zoom_in(&mut self, space: &Space, t: Target) {
        match self.level {
            Level::Universe => {
                let l = space.loc;
                self.go(Level::Galaxy(t.galaxy), if t.galaxy == l.galaxy { l.system } else { 0 });
            }
            Level::Galaxy(g) => self.go(Level::System(g, t.system), 0),
            Level::System(..) => {}
        }
    }

    fn zoom_out(&mut self) -> bool {
        match self.level {
            Level::Universe => return false,
            Level::Galaxy(g) => self.go(Level::Universe, g),
            Level::System(g, s) => self.go(Level::Galaxy(g), s),
        }
        true
    }

    /// Draw the map and handle its input. `pos`: the ship (planet frame).
    pub fn frame(&mut self, space: &Space, nav: &Nav, pos: DVec3, dt: f32) -> Option<MapAction> {
        self.time += dt;
        self.anim += dt;
        let fresh = std::mem::take(&mut self.fresh);
        let (sw, sh) = (screen_width(), screen_height());
        let k = (sw.min(sh) / 720.0).min(sw / 1100.0);
        let mut p = Painter::new();
        let items = self.items(space);
        self.sel = self.sel.min(items.len().saturating_sub(1));
        let mut action = None;

        // ------------------------------------------------------------ layout
        p.fill_rect(Rect::new(0.0, 0.0, sw, sh), Color::new(0.015, 0.03, 0.07, 0.92));
        let m = 18.0 * k;
        let head_h = 52.0 * k;
        let panel_w = (340.0 * k).min(sw * 0.36);
        let canvas = Rect::new(m, m + head_h + 8.0 * k, sw - panel_w - m * 3.0, sh - head_h - m * 2.0 - 8.0 * k - 30.0 * k);
        let panel = Rect::new(sw - panel_w - m, canvas.y, panel_w, canvas.h);
        let head = Rect::new(m, m, sw - m * 2.0, head_h);
        p.fill_round_rect(head, 12.0 * k, NAVY, 10.0 * k);
        p.fill_round_rect(canvas, 14.0 * k, Color::new(0.04, 0.07, 0.14, 0.85), 10.0 * k);
        p.fill_round_rect(panel, 14.0 * k, NAVY, 10.0 * k);
        p.flush();
        let cream = ink(CREAM, k);
        let amber = ink(AMBER, k);
        let fade_in = (self.anim / 0.25).min(1.0);

        // ------------------------------------------------------------ header
        p.text("STAR MAP", vec2(head.x + 20.0 * k, head.y + head.h * 0.5), 16.0 * k, Align::Left, 0.0, amber.width(1.8 * k));
        let crumbs = self.crumbs(space);
        let mut x = head.x + 150.0 * k;
        for (i, c) in crumbs.iter().enumerate() {
            let last = i + 1 == crumbs.len();
            p.text(c, vec2(x, head.y + head.h * 0.5), 11.0 * k, Align::Left, 0.0, if last { cream } else { cream.fade(0.5) });
            x += font::text_width(c, 11.0 * k) + 10.0 * k;
            if !last {
                p.text(">", vec2(x, head.y + head.h * 0.5), 10.0 * k, Align::Left, 0.0, cream.fade(0.35));
                x += 18.0 * k;
            }
        }
        // tabs
        let tab_w = 92.0 * k;
        let tabs = [("MAP", !self.log), ("LOG", self.log)];
        let mouse = Vec2::from(mouse_position());
        let clicked = is_mouse_button_pressed(MouseButton::Left);
        for (i, (name, on)) in tabs.iter().enumerate() {
            let r = Rect::new(head.x + head.w - (2 - i) as f32 * (tab_w + 8.0 * k) - 8.0 * k, head.y + 10.0 * k, tab_w, head.h - 20.0 * k);
            let hover = r.contains(mouse);
            p.fill_round_rect(r, r.h * 0.5, if *on { with_alpha(AMBER, 0.22) } else if hover { NAVY_SOFT } else { Color::new(0.0, 0.0, 0.0, 0.0) }, 2.0 * k);
            p.text(name, r.center(), 11.0 * k, Align::Center, 0.0, if *on { amber } else { cream.fade(0.6) });
            if hover && clicked {
                self.log = i == 1;
            }
        }

        // ------------------------------------------------------------ keys
        let n = items.len().max(1);
        if is_key_pressed(KeyCode::M) && !fresh {
            action = Some(MapAction::Close);
        } else if is_key_pressed(KeyCode::Escape) {
            if self.log {
                self.log = false;
            } else if !self.zoom_out() {
                action = Some(MapAction::Close);
            }
        } else if is_key_pressed(KeyCode::Backspace) || is_mouse_button_pressed(MouseButton::Right) {
            self.zoom_out();
        }
        if is_key_pressed(KeyCode::L) {
            self.log = !self.log;
        }
        if !self.log {
            if is_key_pressed(KeyCode::Right) || is_key_pressed(KeyCode::Down) {
                self.sel = (self.sel + 1) % n;
            }
            if is_key_pressed(KeyCode::Left) || is_key_pressed(KeyCode::Up) {
                self.sel = (self.sel + n - 1) % n;
            }
            if (is_key_pressed(KeyCode::Enter) || is_key_pressed(KeyCode::KpEnter)) && !items.is_empty() {
                self.zoom_in(space, items[self.sel]);
            }
            if is_key_pressed(KeyCode::T) && !items.is_empty() {
                action = Some(MapAction::SetCourse(items[self.sel]));
            }
        }
        let items = self.items(space);
        self.sel = self.sel.min(items.len().saturating_sub(1));

        // ------------------------------------------------------------ canvas
        if self.log {
            self.draw_log(&mut p, space, nav, canvas, k);
        } else {
            let spots = self.spots(space, canvas, k);
            // mouse: hover picks the nearest spot, click selects, double-click zooms
            let mut hovered = spots.iter().enumerate().filter(|(_, s)| s.0.distance(mouse) < s.1 + 12.0 * k).min_by(|a, b| a.1.0.distance(mouse).total_cmp(&b.1.0.distance(mouse))).map(|(i, _)| i);
            if let Some(i) = hovered
                && clicked
                && canvas.contains(mouse)
            {
                let double = self.time - self.last_click < 0.35 && self.sel == i;
                self.sel = i;
                self.last_click = self.time;
                if double {
                    self.zoom_in(space, items[i]);
                    // the spots belong to the old level
                    hovered = None;
                }
            }
            let items = self.items(space);
            self.sel = self.sel.min(items.len().saturating_sub(1));
            let spots = self.spots(space, canvas, k);
            self.draw_canvas(&mut p, space, nav, canvas, &spots, hovered, k, fade_in);
        }
        p.flush();

        // ------------------------------------------------------------ side panel
        let items = self.items(space);
        if let Some(&t) = items.get(self.sel)
            && let Some(a) = self.draw_panel(&mut p, space, nav, pos, panel, t, k, mouse, clicked)
        {
            action = Some(a);
        }

        // ------------------------------------------------------------ footer
        let hint = if self.log { "L: BACK TO THE MAP    M: CLOSE" } else { "ARROWS: CHOOSE    ENTER: ZOOM IN    BACKSPACE: ZOOM OUT    T: SET COURSE    L: LOG    M: CLOSE" };
        p.text(hint, vec2(sw * 0.5, sh - m - 8.0 * k), 9.5 * k, Align::Center, 0.0, cream.fade(0.55));
        p.flush();
        action
    }

    fn crumbs(&self, space: &Space) -> Vec<String> {
        let mut v = vec!["UNIVERSE".to_string()];
        match self.level {
            Level::Universe => {}
            Level::Galaxy(g) => v.push(space.uni.galaxies[g].name.clone()),
            Level::System(g, s) => {
                v.push(space.uni.galaxies[g].name.clone());
                v.push(space.uni.galaxies[g].systems[s].name.clone());
            }
        }
        v
    }

    /// Screen spot (centre, radius) of each item
    fn spots(&self, space: &Space, c: Rect, k: f32) -> Vec<(Vec2, f32)> {
        let mid = c.center();
        let half = c.w.min(c.h) * 0.42;
        match self.level {
            Level::Universe => space.uni.galaxies.iter().map(|g| (mid + vec2(g.map[0], g.map[1]) * vec2(c.w * 0.4, c.h * 0.4), 30.0 * k)).collect(),
            Level::Galaxy(g) => space.uni.galaxies[g].systems.iter().map(|s| (mid + vec2(s.map[0], s.map[1]) * half * 1.05, 9.0 * k)).collect(),
            Level::System(g, s) => {
                let sys = &space.uni.galaxies[g].systems[s];
                let max = self.max_orbit(space, g, s);
                let at = |orbit: f64, angle: f64| mid + vec2(angle.cos() as f32, -angle.sin() as f32 * 0.62) * half * 1.08 * ((orbit / max) as f32).powf(0.65);
                let mut v = Vec::new();
                for pl in &sys.planets {
                    let pp = at(pl.orbit, pl.angle);
                    v.push((pp, 11.0 * k));
                    let n = pl.pois.len();
                    for i in 0..n {
                        let a = -std::f32::consts::FRAC_PI_2 + (i as f32 - (n as f32 - 1.0) * 0.5) * 0.62;
                        v.push((pp + Vec2::from_angle(a) * 34.0 * k, 6.0 * k));
                    }
                }
                if let Some(bh) = &sys.black_hole {
                    let (x, y) = (bh.pos.dot(sys.plane.0), bh.pos.dot(sys.plane.1));
                    v.push((at((x * x + y * y).sqrt(), y.atan2(x)), 12.0 * k));
                }
                v
            }
        }
    }

    fn max_orbit(&self, space: &Space, g: usize, s: usize) -> f64 {
        let sys = &space.uni.galaxies[g].systems[s];
        let mut m: f64 = sys.planets.iter().map(|p| p.orbit).fold(1.0, f64::max);
        m = sys.giants.iter().map(|p| p.orbit).fold(m, f64::max);
        if let Some(bh) = &sys.black_hole {
            m = m.max(bh.pos.length());
        }
        m * 1.05
    }

    #[allow(clippy::too_many_arguments)]
    fn draw_canvas(&self, p: &mut Painter, space: &Space, nav: &Nav, c: Rect, spots: &[(Vec2, f32)], hovered: Option<usize>, k: f32, fade: f32) {
        let cream = ink(CREAM, k).fade(fade);
        let amber = ink(AMBER, k).fade(fade);
        let teal = ink(TEAL, k).fade(fade);
        let mid = c.center();
        let here = space.loc;
        let items = self.items(space);
        let pulse = 0.6 + 0.4 * (self.time * 3.0).sin();
        p.set_clip(Some(c));
        // a soft star dust background (fixed pattern)
        for i in 0..90u32 {
            let h = hash01;
            let pt = vec2(c.x + h(i * 3 + 1) * c.w, c.y + h(i * 3 + 2) * c.h);
            disc(p, pt, (0.6 + h(i * 3 + 3) * 1.1) * k, Color::new(0.8, 0.85, 1.0, 0.25 * fade));
        }
        match self.level {
            Level::Universe => {
                for (gi, g) in space.uni.galaxies.iter().enumerate() {
                    let (at, _) = spots[gi];
                    let tint = rgb(g.tint, 0.5 * fade);
                    glow(p, at, 46.0 * k, rgb(g.tint, 0.28 * fade));
                    galaxy_glyph(p, at, 30.0 * k, g.kind, gi as f32, ink(tint, k).width(1.1 * k));
                    p.text(&g.name, at + vec2(0.0, 48.0 * k), 11.0 * k, Align::Center, 0.0, cream);
                    p.text(g.kind.label(), at + vec2(0.0, 63.0 * k), 8.0 * k, Align::Center, 0.0, cream.fade(0.5));
                    if gi == here.galaxy {
                        p.text("YOU ARE HERE", at + vec2(0.0, -46.0 * k), 8.5 * k, Align::Center, 0.0, teal);
                    }
                }
            }
            Level::Galaxy(g) => {
                let gal = &space.uni.galaxies[g];
                let half = c.w.min(c.h) * 0.42;
                glow(p, mid, half * 0.5, rgb(gal.tint, 0.16 * fade));
                // arms
                let arms = match gal.kind {
                    GalaxyKind::Elliptical => 0,
                    GalaxyKind::Ring => 0,
                    _ => 2 + g % 2,
                };
                for a in 0..arms {
                    let pts: Vec<Vec2> = (0..60).map(|i| {
                        let t = i as f32 / 59.0;
                        let ang = a as f32 / arms as f32 * std::f32::consts::TAU + t * 4.2;
                        mid + vec2(ang.cos(), ang.sin() * 0.82) * (0.18 + t * 0.72) * half * 1.05
                    }).collect();
                    p.polyline(&pts, false, ink(rgb(gal.tint, 0.18 * fade), k).width(10.0 * k));
                }
                if gal.kind == GalaxyKind::Ring {
                    p.circle(mid, half * 0.7, ink(rgb(gal.tint, 0.18 * fade), k).width(14.0 * k));
                }
                for (si, s) in gal.systems.iter().enumerate() {
                    let (at, _) = spots[si];
                    let known = nav.log.contains(&Target { galaxy: g, system: si, place: Place::System });
                    glow(p, at, 10.0 * k, rgb(s.star.color, 0.6 * fade));
                    disc(p, at, 3.0 * k, rgb(s.star.color, fade));
                    let label_a = if self.sel == si || hovered == Some(si) { 1.0 } else if known { 0.75 } else { 0.45 };
                    p.text(&s.name, at + vec2(0.0, 16.0 * k), 8.5 * k, Align::Center, 0.0, cream.fade(label_a));
                    if s.black_hole.is_some() {
                        p.circle(at, 6.5 * k, ink(Color::new(0.85, 0.5, 1.0, 0.7 * fade), k).width(1.0 * k));
                    }
                    if g == here.galaxy && si == here.system {
                        p.circle(at, 13.0 * k, teal.fade(pulse));
                    }
                }
            }
            Level::System(g, s) => {
                let sys = &space.uni.galaxies[g].systems[s];
                let half = c.w.min(c.h) * 0.42;
                let max = self.max_orbit(space, g, s);
                let ring = |orbit: f64| half * 1.08 * ((orbit / max) as f32).powf(0.65);
                // star
                glow(p, mid, 60.0 * k, rgb(sys.star.color, 0.45 * fade));
                disc(p, mid, 12.0 * k, rgb(sys.star.color, fade));
                p.text(&format!("{} CLASS STAR", sys.star.class), mid + vec2(0.0, -24.0 * k), 8.0 * k, Align::Center, 0.0, cream.fade(0.55));
                // orbits
                let orbit_ink = ink(Color::new(0.7, 0.8, 1.0, 0.16 * fade), k).width(1.0 * k);
                for pl in &sys.planets {
                    ellipse(p, mid, ring(pl.orbit), 0.62, orbit_ink);
                }
                for gi in &sys.giants {
                    ellipse(p, mid, ring(gi.orbit), 0.62, orbit_ink);
                }
                // giants (not targets)
                for gi in &sys.giants {
                    let at = mid + vec2(gi.angle.cos() as f32, -gi.angle.sin() as f32 * 0.62) * ring(gi.orbit);
                    disc(p, at, 9.0 * k, rgb(gi.bands[0], fade));
                    p.line(at - vec2(8.0 * k, 2.0 * k), at + vec2(8.0 * k, -2.0 * k), ink(rgb(gi.bands[1], 0.8 * fade), k).width(2.0 * k));
                    if gi.rings.is_some() {
                        ellipse(p, at, 15.0 * k, 0.3, ink(Color::new(0.9, 0.85, 0.75, 0.6 * fade), k).width(1.0 * k));
                    }
                    p.text(&gi.name, at + vec2(0.0, 18.0 * k), 8.0 * k, Align::Center, 0.0, cream.fade(0.45));
                }
                // planets and their points of interest
                for (i, t) in items.iter().enumerate() {
                    let (at, r) = spots[i];
                    let sel = self.sel == i;
                    let hov = hovered == Some(i);
                    match t.place {
                        Place::Planet(pi) => {
                            let pl = &sys.planets[pi];
                            let look = PlanetLook::of(pl.kind);
                            glow(p, at, r * 2.2, rgb(look.air, 0.35 * fade));
                            disc(p, at, r, rgb(look.deep, fade));
                            disc(p, at + vec2(-r * 0.25, -r * 0.2), r * 0.62, rgb(look.low[0], fade));
                            disc(p, at + vec2(r * 0.35, r * 0.25), r * 0.38, rgb(look.dry[0], fade));
                            if pl.rings.is_some() {
                                ellipse(p, at, r * 1.8, 0.3, ink(Color::new(0.92, 0.86, 0.75, 0.7 * fade), k).width(1.2 * k));
                            }
                            let a = if sel || hov { 1.0 } else { 0.75 };
                            p.text(&pl.name, at + vec2(0.0, r + 13.0 * k), 9.5 * k, Align::Center, 0.0, cream.fade(a));
                            if g == here.galaxy && s == here.system && pi == here.planet {
                                p.circle(at, r + 7.0 * k, teal.fade(pulse));
                                p.text("YOU", at + vec2(-r - 12.0 * k, 0.0), 7.5 * k, Align::Right, 0.0, teal);
                            }
                        }
                        Place::Poi(pi, ii) => {
                            let poi = &sys.planets[pi].pois[ii];
                            let col = match poi.kind {
                                PoiKind::AsteroidField => Color::new(0.85, 0.75, 0.6, fade),
                                PoiKind::Derelict => Color::new(0.8, 0.85, 0.95, fade),
                                PoiKind::Beacon => Color::new(0.45, 1.0, 0.9, fade),
                            };
                            p.line(spots[items.iter().position(|x| x.place == Place::Planet(pi)).unwrap_or(0)].0, at, ink(with_alpha(col, 0.18 * fade), k).width(1.0 * k));
                            poi_glyph(p, at, r, poi.kind, ink(col, k).width(1.1 * k));
                            if nav.done.contains(t) {
                                check(p, at + vec2(r + 4.0 * k, 0.0), 7.0 * k, teal);
                            }
                        }
                        Place::BlackHole => {
                            let bh = sys.black_hole.as_ref().unwrap();
                            ellipse(p, at, r * 1.9, 0.35, ink(Color::new(1.0, 0.62, 0.3, 0.9 * fade), k).width(2.5 * k));
                            disc(p, at, r * 0.75, Color::new(0.0, 0.0, 0.0, fade));
                            p.circle(at, r * 0.8, ink(Color::new(1.0, 0.85, 0.6, 0.8 * fade), k).width(1.0 * k));
                            p.text(&bh.name, at + vec2(0.0, r + 14.0 * k), 9.0 * k, Align::Center, 0.0, cream.fade(0.8));
                        }
                        _ => {}
                    }
                }
                if let Some(n) = &sys.nebula {
                    p.text(&format!("IN THE SKY: {}", n.name), vec2(c.x + 16.0 * k, c.y + c.h - 18.0 * k), 8.5 * k, Align::Left, 0.0, ink(rgb(n.colors[0], 0.8 * fade), k));
                }
            }
        }
        // selection, hover and course markers
        for (i, t) in items.iter().enumerate() {
            let Some(&(at, r)) = spots.get(i) else { continue };
            if nav.is_course(t) {
                diamond(p, at, r + 11.0 * k, amber.fade(0.6 + 0.4 * pulse).width(1.6 * k));
            }
            if self.sel == i {
                corners(p, at, r + 7.0 * k, amber.width(1.6 * k));
            } else if hovered == Some(i) {
                corners(p, at, r + 7.0 * k, cream.fade(0.5));
            }
        }
        // the course lies inside: say where
        if let Some(cs) = nav.course {
            let inside = match self.level {
                Level::Universe => true,
                Level::Galaxy(g) => cs.galaxy == g,
                Level::System(g, s) => cs.galaxy == g && cs.system == s,
            };
            if inside && !items.contains(&cs) {
                let idx = match self.level {
                    Level::Universe => Some(cs.galaxy),
                    Level::Galaxy(_) => Some(cs.system),
                    _ => None,
                };
                if let Some((at, r)) = idx.and_then(|i| spots.get(i)) {
                    diamond(p, *at, r + 11.0 * k, amber.fade(0.6 + 0.4 * pulse).width(1.6 * k));
                }
            }
        }
        p.set_clip(None);
    }

    #[allow(clippy::too_many_arguments)]
    fn draw_panel(&self, p: &mut Painter, space: &Space, nav: &Nav, pos: DVec3, r: Rect, t: Target, k: f32, mouse: Vec2, clicked: bool) -> Option<MapAction> {
        let cream = ink(CREAM, k);
        let amber = ink(AMBER, k);
        let teal = ink(TEAL, k);
        let pad = 20.0 * k;
        let x = r.x + pad;
        let w = r.w - pad * 2.0;
        let mut y = r.y + 30.0 * k;
        let name = space.uni.target_name(&t);
        p.text(place_label(space, &t), vec2(x, y), 9.0 * k, Align::Left, 0.0, teal);
        y += 26.0 * k;
        let size = (18.0 * k).min(w / (font::text_width(&name, 1.0).max(1.0)));
        p.text(&name, vec2(x, y), size, Align::Left, 0.0, cream.width(1.7 * k));
        y += 22.0 * k;
        p.line(vec2(x, y), vec2(x + w, y), cream.fade(0.15).width(1.0 * k));
        y += 22.0 * k;
        let gal = &space.uni.galaxies[t.galaxy];
        let sys = &gal.systems[t.system];
        let mut rows: Vec<(String, String)> = Vec::new();
        let mut blurb: Option<String> = None;
        let mut todo: Option<&str> = None;
        match t.place {
            Place::Galaxy => {
                rows.push(("SYSTEMS".into(), gal.systems.len().to_string()));
                rows.push(("CHARTED".into(), gal.systems.iter().enumerate().filter(|(i, _)| nav.log.contains(&Target { galaxy: t.galaxy, system: *i, place: Place::System })).count().to_string()));
                blurb = Some(match gal.kind {
                    GalaxyKind::Spiral => "LONG LAZY ARMS OF WARM STARS.",
                    GalaxyKind::Barred => "A BRIGHT BAR WITH TWO BLUE ARMS.",
                    GalaxyKind::Elliptical => "AN OLD GOLDEN SWARM OF SUNS.",
                    GalaxyKind::Ring => "A HALO OF YOUNG STARS AROUND A QUIET CORE.",
                }.into());
            }
            Place::System => {
                rows.push(("STAR".into(), format!("CLASS {}", sys.star.class)));
                rows.push(("WORLDS".into(), sys.planets.len().to_string()));
                rows.push(("GAS GIANTS".into(), sys.giants.len().to_string()));
                if let Some(b) = &sys.black_hole {
                    rows.push(("BLACK HOLE".into(), b.name.clone()));
                }
                if let Some(n) = &sys.nebula {
                    rows.push(("NEBULA".into(), n.name.clone()));
                }
            }
            Place::Planet(pi) => {
                let pl = &sys.planets[pi];
                rows.push(("MOONS".into(), pl.moons.len().to_string()));
                rows.push(("RINGS".into(), if pl.rings.is_some() { "YES".into() } else { "NO".into() }));
                rows.push(("PLACES".into(), pl.pois.len().to_string()));
                blurb = Some(pl.blurb.clone());
            }
            Place::Poi(pi, ii) => {
                let poi = &sys.planets[pi].pois[ii];
                rows.push(("ORBITING".into(), sys.planets[pi].name.clone()));
                rows.push(("ALTITUDE".into(), format!("{:.0} KM", (poi.orbit.radius - skies_core::planet::RADIUS_F64) / 1000.0)));
                if let Some(b) = nav.best.iter().find(|b| b.0 == t) {
                    rows.push(("BEST RUN".into(), clock(b.1)));
                }
                todo = Some(poi.kind.activity());
            }
            Place::BlackHole => {
                rows.push(("DISK".into(), format!("{:.0} K KM", sys.black_hole.as_ref().map_or(0.0, |b| b.disk / 1.0e6))));
                todo = Some("OBSERVE: POINT THE NOSE AT IT");
            }
        }
        // distance from here
        let dist = match space.uni.course(space.loc, pos, space.clock, &t) {
            Some((_, d)) => d.label(),
            None => "YOU ARE HERE".into(),
        };
        rows.insert(0, ("DISTANCE".into(), dist));
        for (a, b) in &rows {
            p.text(a, vec2(x, y), 9.0 * k, Align::Left, 0.0, cream.fade(0.5));
            p.text(b, vec2(x + w, y), 9.5 * k, Align::Right, 0.0, cream);
            y += 21.0 * k;
        }
        if let Some(b) = blurb {
            y += 8.0 * k;
            for line in wrap(&b, w, 9.0 * k) {
                p.text(&line, vec2(x, y), 9.0 * k, Align::Left, 0.0, cream.fade(0.75));
                y += 16.0 * k;
            }
        }
        if let Some(td) = todo {
            y += 10.0 * k;
            let done = nav.done.contains(&t);
            let box_r = Rect::new(x - 6.0 * k, y - 14.0 * k, w + 12.0 * k, 46.0 * k);
            p.fill_round_rect(box_r, 10.0 * k, if done { with_alpha(TEAL, 0.1) } else { NAVY_SOFT }, 2.0 * k);
            p.text(if done { "DONE" } else { "TO DO" }, vec2(x + 4.0 * k, y), 8.0 * k, Align::Left, 0.0, if done { teal } else { amber });
            y += 17.0 * k;
            p.text(td, vec2(x + 4.0 * k, y), 8.5 * k, Align::Left, 0.0, cream);
        }
        // planet: list its places
        if let Place::Planet(pi) = t.place {
            y += 14.0 * k;
            for poi in &sys.planets[pi].pois {
                p.text(&format!("· {}", poi.name), vec2(x, y), 8.5 * k, Align::Left, 0.0, cream.fade(0.7));
                y += 15.0 * k;
            }
        }
        // the button
        let here = space.uni.course(space.loc, pos, space.clock, &t).is_none();
        let is_course = nav.is_course(&t);
        let b = Rect::new(r.x + pad, r.y + r.h - 64.0 * k, w, 42.0 * k);
        let hover = b.contains(mouse);
        let (label, col) = if here {
            ("YOU ARE HERE", TEAL)
        } else if is_course {
            ("COURSE SET", AMBER)
        } else {
            ("SET COURSE  (T)", AMBER)
        };
        p.fill_round_rect(b, b.h * 0.5, with_alpha(col, if hover && !here { 0.34 } else { 0.18 }), 3.0 * k);
        p.text(label, b.center(), 12.0 * k, Align::Center, 0.0, ink(col, k).width(1.5 * k));
        if hover && clicked && !here {
            return Some(MapAction::SetCourse(t));
        }
        None
    }

    fn draw_log(&self, p: &mut Painter, space: &Space, nav: &Nav, c: Rect, k: f32) {
        let cream = ink(CREAM, k);
        let amber = ink(AMBER, k);
        let teal = ink(TEAL, k);
        let x = c.x + 26.0 * k;
        let mut y = c.y + 34.0 * k;
        let total = space.uni.discoverables().len();
        p.text("LOGBOOK", vec2(x, y), 14.0 * k, Align::Left, 0.0, amber.width(1.6 * k));
        p.text(&format!("{} OF {} DISCOVERED    {} THINGS DONE", nav.log.len(), total, nav.done.len()), vec2(c.x + c.w - 26.0 * k, y), 9.5 * k, Align::Right, 0.0, cream.fade(0.7));
        y += 30.0 * k;
        let row = 19.0 * k;
        let rows = ((c.y + c.h - y - 10.0 * k) / row).max(1.0) as usize;
        let start = nav.log.len().saturating_sub(rows);
        for t in &nav.log[start..] {
            let gal = &space.uni.galaxies[t.galaxy];
            let sys = &gal.systems[t.system];
            let wher = match t.place {
                Place::Galaxy => String::new(),
                Place::System => gal.name.clone(),
                _ => format!("{}  ·  {}", sys.name, gal.name),
            };
            let done = nav.done.contains(t);
            if done {
                check(p, vec2(x, y), 9.0 * k, teal);
            } else {
                p.text("·", vec2(x, y), 9.0 * k, Align::Left, 0.0, cream.fade(0.5));
            }
            p.text(&space.uni.target_name(t), vec2(x + 18.0 * k, y), 9.5 * k, Align::Left, 0.0, cream);
            p.text(place_label(space, t), vec2(x + c.w * 0.42, y), 8.5 * k, Align::Left, 0.0, teal.fade(0.8));
            p.text(&wher, vec2(c.x + c.w - 26.0 * k, y), 8.5 * k, Align::Right, 0.0, cream.fade(0.5));
            y += row;
        }
    }
}

/// A small tick mark (left edge at `at`, vertically centred)
pub(super) fn check(p: &mut Painter, at: Vec2, size: f32, ink: Ink) {
    p.polyline(&[at + vec2(0.0, 0.0), at + vec2(size * 0.35, size * 0.4), at + vec2(size, -size * 0.5)], false, ink);
}

fn ellipse(p: &mut Painter, c: Vec2, r: f32, squash: f32, ink: Ink) {
    let n = 72;
    let pts: Vec<Vec2> = (0..n).map(|i| {
        let a = i as f32 / n as f32 * std::f32::consts::TAU;
        c + vec2(a.cos(), a.sin() * squash) * r
    }).collect();
    p.polyline(&pts, true, ink);
}

/// Selection brackets around a spot
fn corners(p: &mut Painter, c: Vec2, r: f32, ink: Ink) {
    let l = r * 0.45;
    for (sx, sy) in [(-1.0, -1.0), (1.0, -1.0), (1.0, 1.0), (-1.0, 1.0)] {
        let o = c + vec2(sx * r, sy * r);
        p.polyline(&[o - vec2(sx * l, 0.0), o, o - vec2(0.0, sy * l)], false, ink);
    }
}

fn galaxy_glyph(p: &mut Painter, c: Vec2, r: f32, kind: GalaxyKind, seed: f32, ink: Ink) {
    match kind {
        GalaxyKind::Spiral | GalaxyKind::Barred => {
            for a in 0..2 {
                let pts: Vec<Vec2> = (0..40).map(|i| {
                    let t = i as f32 / 39.0;
                    let ang = a as f32 * std::f32::consts::PI + t * 3.6 + seed;
                    c + vec2(ang.cos(), ang.sin() * 0.55) * (0.15 + t * 0.85) * r
                }).collect();
                p.polyline(&pts, false, ink);
            }
            if kind == GalaxyKind::Barred {
                p.line(c - vec2(r * 0.3, 0.0), c + vec2(r * 0.3, 0.0), ink.width(ink.width * 2.0));
            }
        }
        GalaxyKind::Elliptical => {
            ellipse(p, c, r * 0.8, 0.6, ink);
            ellipse(p, c, r * 0.45, 0.6, ink.fade(0.7));
        }
        GalaxyKind::Ring => {
            ellipse(p, c, r * 0.9, 0.5, ink.width(ink.width * 1.8));
        }
    }
    p.circle(c, r * 0.1, ink);
}

fn poi_glyph(p: &mut Painter, c: Vec2, r: f32, kind: PoiKind, ink: Ink) {
    match kind {
        PoiKind::AsteroidField => {
            for (dx, dy, s) in [(-0.6, -0.2, 0.5), (0.5, -0.5, 0.4), (0.2, 0.55, 0.6), (-0.4, 0.6, 0.3)] {
                p.circle(c + vec2(dx, dy) * r, s * r, ink);
            }
        }
        PoiKind::Derelict => {
            p.circle(c, r, ink);
            p.line(c - vec2(r * 1.5, 0.0), c + vec2(r * 1.5, 0.0), ink);
        }
        PoiKind::Beacon => {
            p.polyline(&[c + vec2(0.0, -r * 1.3), c + vec2(r * 0.6, 0.0), c + vec2(0.0, r * 1.3), c + vec2(-r * 0.6, 0.0)], true, ink);
            p.circle(c, r * 1.8, ink.fade(0.4));
        }
    }
}

/// Greedy word wrap for the stroke font
fn wrap(s: &str, w: f32, size: f32) -> Vec<String> {
    let mut out = Vec::new();
    let mut line = String::new();
    for word in s.split_whitespace() {
        let cand = if line.is_empty() { word.to_string() } else { format!("{line} {word}") };
        if font::text_width(&cand, size) > w && !line.is_empty() {
            out.push(std::mem::take(&mut line));
            line = word.to_string();
        } else {
            line = cand;
        }
    }
    if !line.is_empty() {
        out.push(line);
    }
    out
}

/// Well-mixed hash of an integer to 0..1 (fixed star dust, streaks)
pub(super) fn hash01(n: u32) -> f32 {
    let mut h = n.wrapping_mul(0x9E37_79B1) ^ 0x85EB_CA6B;
    h ^= h >> 16;
    h = h.wrapping_mul(0x7FEB_352D);
    h ^= h >> 15;
    h = h.wrapping_mul(0x846C_A68B);
    h ^= h >> 16;
    (h & 0xffffff) as f32 / 16_777_215.0
}
