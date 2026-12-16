//! Earth atmosphere: exponential density model plus an ISA temperature lapse for the speed
//! of sound (Mach number drives the transonic drag rise and engine ram effect).

/// Standard gravity (m/s^2)
pub const GRAVITY: f32 = 9.81;
/// Sea-level air density (kg/m^3)
pub const RHO0: f32 = 1.225;
/// Density scale height of the exponential model (m)
pub const SCALE_HEIGHT: f32 = 8500.0;
/// Sea-level temperature (K)
pub const T0: f32 = 288.15;

/// Altitude where the air starts to fade out completely (m)
pub const FADE_START: f32 = 60_000.0;
/// Edge of space: no air at all above it (m)
pub const SPACE: f32 = 85_000.0;

/// Air density at altitude `h` metres above sea level (exponential model, faded to a hard
/// vacuum between `FADE_START` and `SPACE`).
pub fn density(h: f32) -> f32 {
    let fade = ((SPACE - h) / (SPACE - FADE_START)).clamp(0.0, 1.0);
    RHO0 * (-h.max(-500.0) / SCALE_HEIGHT).exp() * fade * fade * (3.0 - 2.0 * fade)
}

/// Density ratio sigma = rho / rho0
pub fn sigma(h: f32) -> f32 {
    density(h) / RHO0
}

/// ISA temperature (K): -6.5 K/km up to the tropopause at 11 km, constant above.
pub fn temperature(h: f32) -> f32 {
    T0 - 0.0065 * h.clamp(-500.0, 11_000.0)
}

/// Speed of sound (m/s)
pub fn speed_of_sound(h: f32) -> f32 {
    (1.4 * 287.05 * temperature(h)).sqrt()
}

/// 0 in the air .. 1 in space (for visuals and instruments)
pub fn space_factor(h: f32) -> f32 {
    ((h - 30_000.0) / (SPACE - 30_000.0)).clamp(0.0, 1.0)
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn sea_level_values() {
        assert!((density(0.0) - 1.225).abs() < 1e-6);
        assert!((speed_of_sound(0.0) - 340.3).abs() < 0.5);
    }

    #[test]
    fn density_falls_with_altitude() {
        let r10 = density(10_000.0) / RHO0;
        // real ISA: 0.337, exponential model: 0.308
        assert!(r10 > 0.28 && r10 < 0.36, "{r10}");
    }
}
