//! Navigation and things to do: the course (a target picked on the star map), the hyperjump
//! (line the nose up with the target marker, hold J), discoveries for the logbook, and the
//! activities at points of interest:
//! - asteroid fields: fly the ring of gates in order against the clock,
//! - signal beacons: fly close and let the scanner decode the signal,
//! - derelict stations: hold still (relative speed < 4 m/s) by the docking port to salvage,
//! - black holes and nebulae: point the nose at them for a few seconds to observe / chart.
use super::Space;
use skies_core::glam::DVec3;
use skies_core::planet::Frame;
use skies_core::universe::{Distance, Place, PoiKind, Target};

/// Hyperjump needs this much altitude (m): out of the air
pub const JUMP_ALT: f32 = 70_000.0;
/// ... the nose within this angle of the target marker (rad)
pub const JUMP_ALIGN: f32 = 0.10;
/// ... and J held this long (s)
pub const JUMP_CHARGE: f32 = 2.0;
/// The jump itself (s): spool, tunnel, arrival
pub const JUMP_TIME: f32 = 3.0;
/// The world is swapped at this point of the jump (the screen is all tunnel)
pub const JUMP_SWAP: f32 = 1.5;
/// How long a toast shows (s)
pub const TOAST_TIME: f32 = 4.5;
/// Targets on the same planet closer than this can't be jumped to (m)
pub const JUMP_MIN: f64 = 30_000.0;

#[derive(Clone, Debug)]
pub struct Toast {
    pub title: String,
    pub text: String,
    pub age: f32,
}

/// A run through a field's gates
#[derive(Clone, Copy, Debug)]
pub struct GateRun {
    pub poi: usize,
    pub next: usize,
    pub time: f32,
    pub started: bool,
}

/// Why the jump can't start yet
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum JumpBlock {
    NoCourse,
    Here,
    TooClose,
    Ship,
    Altitude,
    Align,
}

impl JumpBlock {
    pub fn label(self) -> &'static str {
        match self {
            JumpBlock::NoCourse => "M: STAR MAP, PICK A TARGET",
            JumpBlock::Here => "YOU ARE HERE",
            JumpBlock::TooClose => "TARGET NEARBY: FLY THERE",
            JumpBlock::Ship => "HYPERJUMP NEEDS THE INTERCEPTOR (TAB)",
            JumpBlock::Altitude => "CLIMB ABOVE 70 KM TO JUMP",
            JumpBlock::Align => "ALIGN THE NOSE WITH THE MARKER",
        }
    }
}

#[derive(Default)]
pub struct Nav {
    pub course: Option<Target>,
    /// Direction (local frame) and distance to the course target this frame
    pub course_dir: Option<(macroquad::math::Vec3, Distance)>,
    pub block: Option<JumpBlock>,
    /// J held: 0..1
    pub charge: f32,
    /// Jump running: seconds since it started
    pub jump: Option<f32>,
    /// The target of the running jump
    jumping_to: Option<Target>,
    swapped: bool,
    /// Discovered targets, in order
    pub log: Vec<Target>,
    /// Finished activities
    pub done: Vec<Target>,
    pub toasts: Vec<Toast>,
    pub run: Option<GateRun>,
    /// Best gate times per field
    pub best: Vec<(Target, f32)>,
    /// Beacon / observation progress (s) and what it is for
    pub scan: f32,
    scan_of: Option<Target>,
    /// Salvage: seconds held at the dock
    pub dock: f32,
    /// What to show under the target marker (activity progress)
    pub status: Option<String>,
    /// The next gate of a run (planet frame) and its number
    pub gate: Option<(DVec3, usize)>,
    /// Field positions of the ship last frame (gate crossings), per field
    prev_field: Option<(usize, DVec3)>,
}

/// The jump wants the world swapped now
pub struct Arrive {
    pub target: Target,
}

impl Nav {
    pub fn toast(&mut self, title: impl Into<String>, text: impl Into<String>) {
        self.toasts.push(Toast { title: title.into(), text: text.into(), age: 0.0 });
    }

    fn discover(&mut self, space: &Space, t: Target) {
        if !self.log.contains(&t) {
            self.log.push(t);
            let kind = match t.place {
                Place::Galaxy => "GALAXY",
                Place::System => "STAR SYSTEM",
                Place::Planet(p) => space.uni.galaxies[t.galaxy].systems[t.system].planets[p].kind.label(),
                Place::Poi(p, i) => space.uni.galaxies[t.galaxy].systems[t.system].planets[p].pois[i].kind.label(),
                Place::BlackHole => "BLACK HOLE",
            };
            self.toast(format!("DISCOVERED: {}", space.uni.target_name(&t)), kind);
        }
    }

    fn finish(&mut self, t: Target, title: &str, text: String) {
        if !self.done.contains(&t) {
            self.done.push(t);
        }
        self.toast(title, text);
    }

    /// Everything known at the start: home
    pub fn start(&mut self, space: &Space) {
        let l = space.loc;
        for place in [Place::System, Place::Planet(l.planet)] {
            let t = Target { galaxy: l.galaxy, system: l.system, place };
            if !self.log.contains(&t) {
                self.log.push(t);
            }
        }
    }

    /// Arrived somewhere new (after a jump)
    pub fn arrived(&mut self, space: &Space, t: Target) {
        let l = space.loc;
        self.discover(space, Target { galaxy: l.galaxy, system: l.system, place: Place::System });
        self.discover(space, Target { galaxy: l.galaxy, system: l.system, place: Place::Planet(l.planet) });
        if matches!(t.place, Place::BlackHole | Place::Poi(..)) {
            self.discover(space, t);
        }
        self.run = None;
        self.prev_field = None;
        self.scan = 0.0;
        self.dock = 0.0;
        self.course_dir = None;
        self.status = None;
        self.gate = None;
        // a course to where we are now is done
        if self.course.is_some_and(|c| space.uni.arrival_loc(&c) == l && matches!(c.place, Place::Galaxy | Place::System | Place::Planet(_))) {
            self.course = None;
        }
    }

    /// Per frame (flying). `pos`/`vel`: ship in the planet frame; `nose`: local forward;
    /// `alt`: altitude (m); `ship`: flying the interceptor; `jump_key`: J held.
    /// Returns a target when the jump reaches the swap point.
    #[allow(clippy::too_many_arguments)]
    pub fn update(&mut self, space: &Space, frame: &Frame, pos: DVec3, vel: DVec3, nose: macroquad::math::Vec3, alt: f32, ship: bool, jump_key: bool, crashed: bool, dt: f32) -> Option<Arrive> {
        // one toast at a time, the others wait their turn
        if let Some(t) = self.toasts.first_mut() {
            t.age += dt;
        }
        self.toasts.retain(|t| t.age < TOAST_TIME);
        while self.toasts.len() > 6 {
            self.toasts.remove(1);
        }
        // a running jump
        if let Some(t) = self.jump.as_mut() {
            *t += dt;
            let t = *t;
            if t >= JUMP_SWAP && !self.swapped {
                self.swapped = true;
                return self.jumping_to.map(|target| Arrive { target });
            }
            if t >= JUMP_TIME {
                self.jump = None;
                self.jumping_to = None;
            }
            return None;
        }
        let loc = space.loc;
        self.status = None;
        // ------------------------------------------------------------ course
        self.course_dir = None;
        self.block = None;
        match self.course {
            None => self.block = Some(JumpBlock::NoCourse),
            Some(c) => {
                match space.uni.course(loc, pos, space.clock, &c) {
                    None => self.block = Some(JumpBlock::Here),
                    Some((d, dist)) => {
                        self.course_dir = Some((frame.dir_to_local(d.as_vec3()), dist));
                        let near = matches!(dist, Distance::Metres(m) if m < JUMP_MIN) && matches!(c.place, Place::Poi(..)) && space.uni.arrival_loc(&c) == loc;
                        if near {
                            self.block = Some(JumpBlock::TooClose);
                        } else if !ship {
                            self.block = Some(JumpBlock::Ship);
                        } else if alt < JUMP_ALT {
                            self.block = Some(JumpBlock::Altitude);
                        } else if nose.dot(frame.dir_to_local(d.as_vec3())) < JUMP_ALIGN.cos() {
                            self.block = Some(JumpBlock::Align);
                        }
                    }
                }
            }
        }
        if self.block.is_none() && jump_key && !crashed {
            self.charge = (self.charge + dt / JUMP_CHARGE).min(1.0);
            if self.charge >= 1.0 {
                self.charge = 0.0;
                self.jump = Some(0.0);
                self.swapped = false;
                self.jumping_to = self.course;
                return None;
            }
        } else {
            self.charge = (self.charge - dt * 2.0).max(0.0);
        }
        if crashed {
            return None;
        }

        // ------------------------------------------------------------ points of interest
        let planet = &space.uni.planet(loc);
        let mut near_field = None;
        self.gate = None;
        for v in &space.pois {
            let i = v.index;
            let poi = &planet.pois[i];
            let t = Target { galaxy: loc.galaxy, system: loc.system, place: Place::Poi(loc.planet, i) };
            let (c, pv, ax) = space.poi_state(i);
            let rel = ax.transpose() * (pos - c);
            let d = rel.length();
            if d < 20_000.0 {
                self.discover(space, t);
            }
            match poi.kind {
                PoiKind::Beacon => {
                    if d < 2500.0 && !self.done.contains(&t) {
                        if self.scan_of != Some(t) {
                            self.scan_of = Some(t);
                            self.scan = 0.0;
                        }
                        self.scan += dt;
                        self.status = Some(format!("SCANNING {:.0}%", (self.scan / 4.0 * 100.0).min(100.0)));
                        if self.scan >= 4.0 {
                            let lore = BEACON_LORE[(poi.seed as usize) % BEACON_LORE.len()];
                            self.finish(t, "SIGNAL DECODED", lore.to_string());
                            self.scan = 0.0;
                        }
                    } else if d < 2500.0 {
                        self.status = Some("SIGNAL DECODED".into());
                    }
                }
                PoiKind::Derelict => {
                    // the dock is at the hub's -X end
                    let dock = DVec3::new(-175.0, 0.0, 0.0);
                    let dd = (rel - dock).length();
                    if dd < 600.0 && !self.done.contains(&t) {
                        let rv = (vel - pv).length();
                        let ok = dd < 120.0 && rv < 4.0;
                        self.dock = if ok { self.dock + dt } else { (self.dock - dt).max(0.0) };
                        self.status = Some(if ok { format!("SALVAGING {:.0}%", (self.dock / 4.0 * 100.0).min(100.0)) } else { format!("DOCK {:.0} M  REL {:.1} M/S", dd, rv) });
                        if self.dock >= 4.0 {
                            let find = SALVAGE[(poi.seed as usize) % SALVAGE.len()];
                            self.finish(t, "SALVAGE RECOVERED", find.to_string());
                            self.dock = 0.0;
                        }
                    }
                }
                PoiKind::AsteroidField => {
                    if d < 12_000.0 {
                        near_field = Some((i, rel, t));
                    }
                }
            }
        }
        // gate run
        match near_field {
            Some((i, rel, t)) => {
                let gates = planet.pois[i].gates();
                let run = self.run.get_or_insert(GateRun { poi: i, next: 0, time: 0.0, started: false });
                if run.poi != i {
                    *run = GateRun { poi: i, next: 0, time: 0.0, started: false };
                }
                if run.started {
                    run.time += dt;
                }
                if let Some((pi, prev)) = self.prev_field
                    && pi == i
                    && gates[run.next].crossed(prev, rel)
                {
                    run.started = true;
                    run.next += 1;
                    if run.next == gates.len() {
                        let time = run.time;
                        self.run = None;
                        let best = self.best.iter_mut().find(|b| b.0 == t);
                        let text = match best {
                            Some(b) if time < b.1 => {
                                b.1 = time;
                                format!("{}  NEW BEST", clock(time))
                            }
                            Some(b) => format!("{}  BEST {}", clock(time), clock(b.1)),
                            None => {
                                self.best.push((t, time));
                                clock(time)
                            }
                        };
                        self.finish(t, "GATE RUN COMPLETE", text);
                    }
                }
                if let Some(run) = &self.run {
                    let (c, _, ax) = space.poi_state(i);
                    self.gate = Some((c + ax * gates[run.next].centre, run.next));
                    self.status = Some(if run.started { format!("GATE {}/{}  {}", run.next + 1, gates.len(), clock(run.time)) } else { "FLY THROUGH THE LIT GATE".into() });
                }
                self.prev_field = Some((i, rel));
            }
            None => {
                self.run = None;
                self.prev_field = None;
            }
        }
        // observing: a black hole in this system, the nebula
        let sys = space.uni.system(loc);
        let here = sys.planet_pos(loc.planet) * skies_core::universe::SYSTEM_UNIT + pos;
        let mut looking = None;
        if let Some(bh) = &sys.black_hole {
            let d = (bh.pos * skies_core::universe::SYSTEM_UNIT - here).normalize();
            let t = Target { galaxy: loc.galaxy, system: loc.system, place: Place::BlackHole };
            if nose.dot(frame.dir_to_local(d.as_vec3())) > 0.995 && !self.done.contains(&t) {
                looking = Some((t, "BLACK HOLE OBSERVED", "THE DISK TURNS ONCE EVERY FEW MINUTES".to_string()));
            }
        }
        if let Some(n) = &sys.nebula {
            let t = Target { galaxy: loc.galaxy, system: loc.system, place: Place::System };
            let charted = self.done.contains(&t);
            if !charted && nose.dot(frame.dir_to_local(n.dir.as_vec3())) > (n.size * 0.5).cos() && alt > 60_000.0 {
                looking = Some((t, "NEBULA CHARTED", n.name.clone()));
            }
        }
        if let Some((t, title, text)) = looking {
            if self.scan_of != Some(t) {
                self.scan_of = Some(t);
                self.scan = 0.0;
            }
            self.scan += dt;
            self.status = Some(format!("OBSERVING {:.0}%", (self.scan / 3.0 * 100.0).min(100.0)));
            if self.scan >= 3.0 {
                self.scan = 0.0;
                if t.place == Place::BlackHole {
                    self.discover(space, t);
                }
                self.finish(t, title, text);
            }
        }
        None
    }

    /// Seconds into a running jump (the screen effect), if one is running
    pub fn jump_fx(&self) -> Option<f32> {
        self.jump
    }

    /// The next gate to fly through in a field
    pub fn next_gate(&self, poi: usize) -> Option<usize> {
        self.run.filter(|r| r.poi == poi).map(|r| r.next).or(Some(0))
    }

    /// Is the target where the course points (for the map)
    pub fn is_course(&self, t: &Target) -> bool {
        self.course == Some(*t)
    }
}

pub fn clock(t: f32) -> String {
    format!("{}:{:04.1}", (t / 60.0) as u32, t % 60.0)
}

const BEACON_LORE: [&str; 8] = [
    "A LULLABY, LOOPED FOR A THOUSAND YEARS",
    "COORDINATES OF A PICNIC SPOT. NICE.",
    "'WE WENT AHEAD. THE KETTLE IS ON.'",
    "A STAR CHART DRAWN BY HAND",
    "WEATHER REPORT: CLEAR SKIES, FOREVER",
    "SOMEONE COUNTING SHEEP IN 40 LANGUAGES",
    "'IF YOU HEAR THIS, WAVE.'",
    "A RECIPE FOR STAR-FRUIT JAM",
];

const SALVAGE: [&str; 8] = [
    "A CRATE OF WARM WOOLLEN BLANKETS",
    "AN OLD NAV CORE, STILL TICKING",
    "A POTTED FERN. IT'S ALIVE.",
    "THE CAPTAIN'S LOGBOOK",
    "A BOX OF VINTAGE TEA",
    "SPARE PARTS AND A FRIENDLY ROBOT CAT",
    "A MUSIC BOX THAT PLAYS A SEA SHANTY",
    "A JAR OF HONEY FROM ANOTHER WORLD",
];
