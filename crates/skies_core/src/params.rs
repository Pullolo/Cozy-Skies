//! Every physical constant of the aircraft in one place, so tuning happens here.
//!
//! Body frame (also used by the renderer and the procedural model): origin at the centre of
//! gravity, **+X right, +Y up, -Z forward** (nose at -Z). Angles in radians unless noted.
//! The default values describe a light single-engine fighter in the F-16 class.
use glam::Vec3;

/// Which control a surface responds to.
#[derive(Clone, Copy, Debug, PartialEq)]
pub enum Control {
    None,
    /// Wing panel with a flaperon (aileron + flap droop). `side` = -1 left, +1 right.
    Flaperon { side: f32 },
    /// All-moving horizontal tail (pitch + a little differential roll). `side` = -1 / +1.
    Stabilator { side: f32 },
    /// Vertical tail with rudder
    Rudder,
}

/// One aerodynamic lifting surface. The force is applied at `pos` (its aerodynamic centre),
/// so stability, damping and asymmetric stall come from where the surfaces sit.
#[derive(Clone, Debug)]
pub struct SurfaceDef {
    pub name: &'static str,
    /// Aerodynamic centre relative to the CG (body frame, m)
    pub pos: Vec3,
    /// Lift normal (unit): +Y for wings (tilted by dihedral), +X for the fin
    pub normal: Vec3,
    /// Planform area (m^2)
    pub area: f32,
    /// Aspect ratio (induced drag)
    pub aspect: f32,
    /// Oswald efficiency (induced drag)
    pub oswald: f32,
    /// Lift-curve slope (per rad), 3D
    pub cl_alpha: f32,
    /// End of the linear lift range
    pub alpha_lin: f32,
    /// Angle of maximum lift (stall)
    pub alpha_crit: f32,
    /// Maximum lift coefficient (clean)
    pub cl_max: f32,
    /// Angle where the flow is fully separated (flat-plate behaviour beyond)
    pub alpha_post: f32,
    /// Flat-plate lift scale: CL = cl_flat * sin(2 alpha) when separated
    pub cl_flat: f32,
    /// Profile drag
    pub cd0: f32,
    /// Normal-force coefficient of a fully stalled plate (separated drag ~ cd_flat sin^2)
    pub cd_flat: f32,
    /// Fixed incidence relative to the body (wing washout on outer panels)
    pub incidence: f32,
    pub control: Control,
    /// Sees the wing downwash (horizontal tail)
    pub downwash: bool,
    /// Effective dynamic-pressure ratio at the surface (tail behind the wing ~0.9)
    pub eta: f32,
}

/// Landing gear leg: a spring-damper strut along the body -Y axis ending in a wheel.
#[derive(Clone, Debug)]
pub struct GearDef {
    pub name: &'static str,
    /// Strut top (body frame, m)
    pub attach: Vec3,
    /// Strut length from attach to wheel centre, fully extended (m)
    pub length: f32,
    /// Usable stroke (m); beyond it the strut bottoms out
    pub travel: f32,
    pub wheel_radius: f32,
    pub wheel_width: f32,
    /// Spring rate at zero compression (N/m); oleo struts stiffen progressively
    pub spring: f32,
    /// Extra stiffening: k(x) = spring * (1 + progressive * (x / travel)^2)
    pub progressive: f32,
    /// Damping on compression / extension (N s/m)
    pub damp_bump: f32,
    pub damp_rebound: f32,
    /// Steerable (nose wheel)
    pub steerable: bool,
    /// Carries wheel brakes
    pub brakes: bool,
}

/// A point on the airframe that must not touch the ground (belly, nozzle, wingtips...).
#[derive(Clone, Copy, Debug)]
pub struct HullPoint {
    pub pos: Vec3,
    /// Scrapes are survivable here at low sink rate (tail / nozzle on over-rotation)
    pub scrape_ok: bool,
}

/// All aircraft constants.
#[derive(Clone, Debug)]
pub struct AircraftParams {
    pub name: &'static str,
    // ------------------------------------------------------------------ mass
    /// kg
    pub mass: f32,
    /// Principal moments of inertia about body X (pitch), Y (yaw), Z (roll), kg m^2
    pub inertia: Vec3,
    // ------------------------------------------------------------------ geometry (render hints)
    pub wingspan: f32,
    pub length: f32,
    /// Reference wing area (m^2), for coefficients reported in telemetry
    pub wing_area: f32,
    /// Mean aerodynamic chord (m)
    pub mac: f32,
    /// Pilot eye point (body frame)
    pub eye: Vec3,
    /// Nozzle exit centre (body frame) and radius
    pub nozzle: Vec3,
    pub nozzle_radius: f32,
    // ------------------------------------------------------------------ aerodynamics
    pub surfaces: Vec<SurfaceDef>,
    /// Fuselage parasite drag area CD0*S (m^2), excluding the lifting surfaces' own cd0
    pub fuselage_drag_area: f32,
    /// Fuselage side-force: area * slope (m^2 / rad), applied at `fuselage_side_pos`
    pub fuselage_side_area: f32,
    pub fuselage_side_pos: Vec3,
    /// Transonic wave drag: peak extra drag area (m^2) and the Mach numbers of its rise
    pub wave_drag_area: f32,
    pub mach_crit: f32,
    pub mach_peak: f32,
    /// Downwash gradient at the tail: eps = k * CL_wing / CL_alpha_wing
    pub downwash_gradient: f32,
    /// Extra rotational damping, body X/Y/Z: moment = -k * rho * V * omega.
    /// Covers what lumped surfaces under-represent (fuselage, distributed span).
    pub extra_damping: Vec3,
    /// Gear-down drag area (m^2)
    pub gear_drag_area: f32,
    /// Flap profile drag area at full deflection (m^2)
    pub flap_drag_area: f32,
    /// Airbrake drag area fully open (m^2)
    pub airbrake_drag_area: f32,
    /// Flaperon effectiveness as aileron / as flap (fraction of deflection added to alpha)
    pub aileron_tau: f32,
    pub flap_tau: f32,
    /// Rudder effectiveness
    pub rudder_tau: f32,
    // ------------------------------------------------------------------ controls
    pub aileron_max: f32,
    /// Stabilator travel nose-up / nose-down
    pub stab_max_up: f32,
    pub stab_max_down: f32,
    /// Differential stabilator for roll (each side, at full roll input)
    pub stab_roll: f32,
    pub rudder_max: f32,
    /// Flap deflection per detent (0 = up)
    pub flap_detents: [f32; 3],
    /// Actuator rates (rad/s)
    pub aileron_rate: f32,
    pub stab_rate: f32,
    pub rudder_rate: f32,
    pub flap_rate: f32,
    /// Gear cycle time (s) and airbrake travel time (s)
    pub gear_time: f32,
    pub airbrake_time: f32,
    /// Nose-wheel steering: max angle at taxi speed, and at the fade-out speed
    pub nws_max: f32,
    pub nws_high: f32,
    pub nws_fade_speed: f32,
    // ------------------------------------------------------------------ engine
    /// Static sea-level thrust (N): military (dry) and full afterburner
    pub thrust_dry: f32,
    pub thrust_ab: f32,
    /// Idle spool fraction (N2 at idle) and thrust at idle as a fraction of dry
    pub idle_spool: f32,
    pub idle_thrust: f32,
    /// Spool time constants (s) near idle / near full power
    pub spool_up_slow: f32,
    pub spool_up_fast: f32,
    pub spool_down: f32,
    /// Afterburner light-off delay and ramp time (s)
    pub ab_delay: f32,
    pub ab_ramp: f32,
    /// Thrust lapse with density: (rho/rho0)^exp
    pub thrust_density_exp: f32,
    /// Ram effect: thrust * (1 + k * Mach)
    pub thrust_ram: f32,
    // ------------------------------------------------------------------ landing gear
    pub gear: Vec<GearDef>,
    /// Rolling resistance coefficient
    pub rolling_friction: f32,
    /// Max braking friction coefficient (anti-skid) and tyre side friction
    pub brake_friction: f32,
    pub tyre_friction: f32,
    /// Lateral tyre stiffness (per rad of slip, times load)
    pub tyre_cornering: f32,
    /// Strut bottoming / sink rate beyond which the gear collapses (m/s)
    pub gear_crash_sink: f32,
    pub hull: Vec<HullPoint>,
    /// Hull contact: max sink rate that is a scrape, not a crash (m/s)
    pub hull_scrape_sink: f32,
    // ------------------------------------------------------------------ pilot
    /// G where greying out starts to build / where it builds fast
    pub g_grey_onset: f32,
    pub g_loc: f32,
    /// Negative G red-out onset
    pub g_red_onset: f32,
    // ------------------------------------------------------------------ flight control limits
    /// Instructor/limiter: max load factor, min load factor, max alpha (rad)
    pub limit_g: f32,
    pub limit_g_neg: f32,
    pub limit_alpha: f32,
}

fn deg(d: f32) -> f32 {
    d.to_radians()
}

/// Wing normal for a panel on `side` with dihedral `dih`
fn wing_normal(side: f32, dih: f32) -> Vec3 {
    // dihedral tilts each panel's normal inwards (towards the centre line)
    Vec3::new(-side * dih.sin(), dih.cos(), 0.0)
}

impl Default for AircraftParams {
    fn default() -> Self {
        let wing = |name, side: f32, x: f32, z: f32, area: f32, incidence: f32| SurfaceDef {
            name,
            pos: Vec3::new(side * x, 0.0, z),
            normal: wing_normal(side, deg(3.0)),
            area,
            aspect: 3.2,
            oswald: 0.82,
            cl_alpha: 4.0,
            alpha_lin: deg(17.0),
            alpha_crit: deg(24.0),
            cl_max: 1.6,
            alpha_post: deg(40.0),
            cl_flat: 0.95,
            cd0: 0.0065,
            cd_flat: 1.25,
            incidence,
            control: Control::Flaperon { side },
            downwash: false,
            eta: 1.0,
        };
        let stab = |name, side: f32| SurfaceDef {
            name,
            pos: Vec3::new(side * 1.8, -0.05, 4.9),
            normal: Vec3::Y,
            area: 2.96,
            aspect: 2.1,
            oswald: 0.8,
            cl_alpha: 2.7,
            alpha_lin: deg(16.0),
            alpha_crit: deg(22.0),
            cl_max: 1.0,
            alpha_post: deg(38.0),
            cl_flat: 0.9,
            cd0: 0.007,
            cd_flat: 1.2,
            incidence: 0.0,
            control: Control::Stabilator { side },
            downwash: true,
            eta: 0.9,
        };
        let surfaces = vec![
            wing("wing_l_in", -1.0, 1.7, -0.60, 8.5, 0.0),
            wing("wing_r_in", 1.0, 1.7, -0.60, 8.5, 0.0),
            // outer panels: slight washout so the root stalls first (gentler stall)
            wing("wing_l_out", -1.0, 3.6, 0.57, 5.45, deg(-1.5)),
            wing("wing_r_out", 1.0, 3.6, 0.57, 5.45, deg(-1.5)),
            stab("stab_l", -1.0),
            stab("stab_r", 1.0),
            SurfaceDef {
                name: "fin",
                pos: Vec3::new(0.0, 1.9, 4.6),
                // lift along +X: positive "alpha" = air coming from the left
                normal: Vec3::X,
                area: 5.1,
                aspect: 1.3,
                oswald: 0.75,
                cl_alpha: 2.4,
                alpha_lin: deg(18.0),
                alpha_crit: deg(26.0),
                cl_max: 1.0,
                alpha_post: deg(40.0),
                cl_flat: 0.9,
                cd0: 0.007,
                cd_flat: 1.2,
                incidence: 0.0,
                control: Control::Rudder,
                downwash: false,
                eta: 0.95,
            },
            // fuselage + leading-edge extensions: some body lift ahead of the CG (destabilising,
            // like the real thing) that keeps working to high alpha
            SurfaceDef {
                name: "body",
                pos: Vec3::new(0.0, 0.0, -2.0),
                normal: Vec3::Y,
                area: 6.0,
                aspect: 1.0,
                oswald: 0.6,
                cl_alpha: 0.8,
                alpha_lin: deg(30.0),
                alpha_crit: deg(40.0),
                cl_max: 0.55,
                alpha_post: deg(55.0),
                cl_flat: 0.5,
                cd0: 0.0,
                cd_flat: 1.0,
                incidence: 0.0,
                control: Control::None,
                downwash: false,
                eta: 1.0,
            },
        ];
        let main = |name, side: f32| GearDef {
            name,
            attach: Vec3::new(side * 1.18, -0.55, 0.8),
            length: 1.05,
            travel: 0.30,
            wheel_radius: 0.36,
            wheel_width: 0.22,
            spring: 330_000.0,
            progressive: 3.0,
            damp_bump: 38_000.0,
            damp_rebound: 52_000.0,
            steerable: false,
            brakes: true,
        };
        AircraftParams {
            name: "Kestrel",
            mass: 12_000.0,
            inertia: Vec3::new(75_674.0, 85_552.0, 12_875.0),
            wingspan: 9.96,
            length: 15.0,
            wing_area: 27.9,
            mac: 3.2,
            eye: Vec3::new(0.0, 1.05, -4.6),
            nozzle: Vec3::new(0.0, 0.05, 7.1),
            nozzle_radius: 0.55,
            surfaces,
            fuselage_drag_area: 0.30,
            fuselage_side_area: 6.0,
            fuselage_side_pos: Vec3::new(0.0, 0.1, -2.0),
            wave_drag_area: 0.85,
            mach_crit: 0.86,
            mach_peak: 1.08,
            downwash_gradient: 0.35,
            extra_damping: Vec3::new(30.0, 25.0, 8.0),
            gear_drag_area: 0.45,
            flap_drag_area: 0.35,
            airbrake_drag_area: 1.6,
            aileron_tau: 0.16,
            flap_tau: 0.32,
            rudder_tau: 0.42,
            aileron_max: deg(21.5),
            stab_max_up: deg(25.0),
            stab_max_down: deg(25.0),
            stab_roll: deg(5.0),
            rudder_max: deg(30.0),
            flap_detents: [0.0, deg(12.0), deg(20.0)],
            aileron_rate: deg(80.0),
            stab_rate: deg(60.0),
            rudder_rate: deg(120.0),
            flap_rate: deg(6.0),
            gear_time: 5.0,
            airbrake_time: 1.5,
            nws_max: deg(32.0),
            nws_high: deg(6.0),
            nws_fade_speed: 40.0,
            thrust_dry: 76_000.0,
            thrust_ab: 129_500.0,
            idle_spool: 0.62,
            idle_thrust: 0.045,
            spool_up_slow: 1.6,
            spool_up_fast: 0.45,
            spool_down: 0.9,
            ab_delay: 0.35,
            ab_ramp: 0.9,
            thrust_density_exp: 0.75,
            thrust_ram: 0.18,
            gear: vec![
                GearDef {
                    name: "nose",
                    attach: Vec3::new(0.0, -0.70, -4.2),
                    length: 0.92,
                    travel: 0.28,
                    wheel_radius: 0.28,
                    wheel_width: 0.16,
                    spring: 140_000.0,
                    progressive: 3.0,
                    damp_bump: 16_000.0,
                    damp_rebound: 24_000.0,
                    steerable: true,
                    brakes: false,
                },
                main("main_l", -1.0),
                main("main_r", 1.0),
            ],
            rolling_friction: 0.02,
            brake_friction: 0.55,
            tyre_friction: 0.8,
            tyre_cornering: 9.0,
            gear_crash_sink: 4.2,
            hull: vec![
                HullPoint { pos: Vec3::new(0.0, 0.10, -8.0), scrape_ok: false },
                HullPoint { pos: Vec3::new(0.0, -1.05, -3.0), scrape_ok: false },
                HullPoint { pos: Vec3::new(0.0, -0.95, 0.5), scrape_ok: false },
                HullPoint { pos: Vec3::new(0.7, -0.95, 4.3), scrape_ok: true },
                HullPoint { pos: Vec3::new(-0.7, -0.95, 4.3), scrape_ok: true },
                HullPoint { pos: Vec3::new(0.0, -0.45, 7.1), scrape_ok: true },
                HullPoint { pos: Vec3::new(4.98, 0.0, 2.2), scrape_ok: false },
                HullPoint { pos: Vec3::new(-4.98, 0.0, 2.2), scrape_ok: false },
                HullPoint { pos: Vec3::new(2.8, -0.1, 6.0), scrape_ok: false },
                HullPoint { pos: Vec3::new(-2.8, -0.1, 6.0), scrape_ok: false },
                HullPoint { pos: Vec3::new(0.0, 3.1, 6.6), scrape_ok: false },
            ],
            hull_scrape_sink: 2.5,
            g_grey_onset: 7.5,
            g_loc: 9.0,
            g_red_onset: -3.0,
            limit_g: 9.0,
            limit_g_neg: -3.0,
            limit_alpha: deg(20.0),
        }
    }
}

impl AircraftParams {
    /// Height of the CG above the ground when standing on fully extended gear (m)
    pub fn ground_height_extended(&self) -> f32 {
        self.gear.iter().map(|g| -(g.attach.y - g.length - g.wheel_radius)).fold(0.0, f32::max)
    }
}
