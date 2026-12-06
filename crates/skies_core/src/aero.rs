//! Surface aerodynamics: lift / drag coefficient curves and the force on one lifting surface.
//!
//! Lift curve per surface (symmetric for negative angles):
//! * linear `cl_alpha * alpha` up to `alpha_lin`,
//! * a smooth rounding to `cl_max` at `alpha_crit` (the stall),
//! * a gentle loss of lift to the separated, flat-plate value at `alpha_post`,
//! * flat-plate behaviour beyond (CL = cl_flat * 2 sin a |cos a|), valid through reversed flow.
//!
//! Flaps / flaperons / rudders shift the effective angle of attack (`shift`) and raise the
//! maximum lift a little, so the stall comes slightly earlier in geometric alpha with flaps.
use crate::params::SurfaceDef;
use glam::Vec3;

fn hermite(p0: f32, m0: f32, p1: f32, m1: f32, h: f32, t: f32) -> f32 {
    let t2 = t * t;
    let t3 = t2 * t;
    (2.0 * t3 - 3.0 * t2 + 1.0) * p0 + (t3 - 2.0 * t2 + t) * h * m0 + (-2.0 * t3 + 3.0 * t2) * p1 + (t3 - t2) * h * m1
}

pub fn smoothstep(e0: f32, e1: f32, x: f32) -> f32 {
    let t = ((x - e0) / (e1 - e0)).clamp(0.0, 1.0);
    t * t * (3.0 - 2.0 * t)
}

/// Result of a coefficient lookup
#[derive(Clone, Copy, Debug, Default)]
pub struct Coeffs {
    pub cl: f32,
    pub cd: f32,
    /// 0 = attached flow .. 1 = fully separated (buffet, stall warning)
    pub separation: f32,
    /// |alpha_eff| / alpha_crit of the branch in use (stall margin indicator)
    pub stall_ratio: f32,
}

/// Lift and drag coefficients for angle of attack `alpha` (rad, any value) with a control /
/// flap shift `shift` (rad of effective alpha). `induced_scale` multiplies induced drag
/// (ground effect).
pub fn coefficients(d: &SurfaceDef, alpha: f32, shift: f32, induced_scale: f32) -> Coeffs {
    use std::f32::consts::PI;
    // wrap to (-pi, pi]
    let mut a = alpha + shift;
    while a > PI {
        a -= 2.0 * PI;
    }
    while a <= -PI {
        a += 2.0 * PI;
    }
    let sign = if a >= 0.0 { 1.0 } else { -1.0 };
    let x = a.abs();
    // the branch in use sees the shift with its own sign (flaps help positive lift only)
    let p = shift * sign;
    let a_lin = (d.alpha_lin + 0.6 * p).max(0.02);
    let a_crit = (d.alpha_crit + 0.6 * p).max(a_lin + 0.02);
    let cl_max = (d.cl_max + 0.5 * d.cl_alpha * p).max(d.cl_alpha * a_lin * 1.02);
    let a_post = d.alpha_post.max(a_crit + 0.05);
    let flat = |x: f32| d.cl_flat * 2.0 * x.sin() * x.cos().abs();
    let cl_abs = if x <= a_lin {
        d.cl_alpha * x
    } else if x <= a_crit {
        let h = a_crit - a_lin;
        hermite(d.cl_alpha * a_lin, d.cl_alpha, cl_max, 0.0, h, (x - a_lin) / h)
    } else if x <= a_post {
        let h = a_post - a_crit;
        // slope of the flat-plate curve at a_post
        let e = 1e-3;
        let m1 = (flat(a_post + e) - flat(a_post - e)) / (2.0 * e);
        hermite(cl_max, 0.0, flat(a_post), m1, h, (x - a_crit) / h)
    } else {
        flat(x)
    };
    let cl = cl_abs * sign;
    let separation = smoothstep(a_crit - 0.035, a_post, x);
    // attached: profile + induced; separated: flat-plate pressure drag
    let attached_cl = cl * (1.0 - separation);
    let k = 1.0 / (PI * d.oswald * d.aspect);
    let cd_sep = d.cd_flat * x.sin().powi(2);
    let sep_drag = smoothstep(a_crit - 0.07, a_post, x);
    let cd = d.cd0 + k * attached_cl * attached_cl * induced_scale + cd_sep * sep_drag;
    Coeffs { cl, cd, separation, stall_ratio: x / a_crit }
}

/// Output of one surface evaluation (body frame)
#[derive(Clone, Copy, Debug, Default)]
pub struct SurfaceForce {
    pub force: Vec3,
    pub alpha: f32,
    pub coeffs: Coeffs,
    pub q: f32,
}

/// Aerodynamic force on a surface whose aerodynamic centre moves through still air with body
/// velocity `v` (body frame, includes rotation). `alpha_offset` adds incidence / downwash /
/// all-moving deflection; `shift` is the flap/control shift (see `coefficients`).
pub fn surface_force(d: &SurfaceDef, v: Vec3, rho: f32, alpha_offset: f32, shift: f32, induced_scale: f32) -> SurfaceForce {
    let chord = Vec3::NEG_Z;
    let n = d.normal;
    let span = n.cross(chord).normalize_or_zero();
    let vp = v - span * v.dot(span);
    let sp2 = vp.length_squared();
    if sp2 < 0.25 {
        return SurfaceForce::default();
    }
    let sp = sp2.sqrt();
    let vh = vp / sp;
    let alpha = (-vp.dot(n)).atan2(vp.dot(chord)) + alpha_offset;
    let c = coefficients(d, alpha, shift, induced_scale);
    let q = 0.5 * rho * sp2 * d.eta;
    let lift_dir = (n - vh * n.dot(vh)).normalize_or_zero();
    let force = (lift_dir * c.cl - vh * c.cd) * (q * d.area);
    SurfaceForce { force, alpha, coeffs: c, q }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::params::AircraftParams;

    #[test]
    fn lift_curve_shape() {
        let p = AircraftParams::default();
        let w = &p.surfaces[0];
        let cl = |deg: f32| coefficients(w, deg.to_radians(), 0.0, 1.0).cl;
        // linear region
        assert!((cl(5.0) - w.cl_alpha * 5f32.to_radians()).abs() < 1e-4);
        // symmetric
        assert!((cl(-12.0) + cl(12.0)).abs() < 1e-5);
        // max near alpha_crit
        let crit = w.alpha_crit.to_degrees();
        assert!((cl(crit) - w.cl_max).abs() < 1e-3);
        assert!(cl(crit) > cl(crit - 3.0) && cl(crit) > cl(crit + 3.0));
        // gentle stall: lift drops but not to nothing
        assert!(cl(32.0) < cl(crit) * 0.85 && cl(32.0) > 0.7);
        // continuous everywhere
        let mut prev = cl(-180.0);
        let mut a = -180.0;
        while a < 180.0 {
            a += 0.05;
            let c = cl(a);
            assert!((c - prev).abs() < 0.02, "jump at {a}: {prev} -> {c}");
            prev = c;
        }
        // reversed flow: air hitting the bottom still pushes towards +normal
        assert!(cl(150.0) > 0.0 && cl(-150.0) < 0.0);
    }

    #[test]
    fn flaps_raise_lift_and_stall_earlier() {
        let p = AircraftParams::default();
        let w = &p.surfaces[0];
        let shift = p.flap_tau * p.flap_detents[2];
        let max_clean = (0..400).map(|i| coefficients(w, (i as f32 * 0.1).to_radians(), 0.0, 1.0).cl).fold(0.0, f32::max);
        let (mut best, mut at) = (0.0, 0.0);
        for i in 0..400 {
            let a = i as f32 * 0.1;
            let c = coefficients(w, a.to_radians(), shift, 1.0).cl;
            if c > best {
                best = c;
                at = a;
            }
        }
        assert!(best > max_clean + 0.1, "flap max {best} clean {max_clean}");
        assert!(at < w.alpha_crit.to_degrees() - 1.0, "flap stall at {at}");
    }

    #[test]
    fn drag_rises_with_lift_and_stall() {
        let p = AircraftParams::default();
        let w = &p.surfaces[0];
        let cd = |deg: f32| coefficients(w, deg.to_radians(), 0.0, 1.0).cd;
        assert!(cd(0.0) < cd(8.0) && cd(8.0) < cd(16.0) && cd(16.0) < cd(30.0) && cd(30.0) < cd(60.0));
    }
}
