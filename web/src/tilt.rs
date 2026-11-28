//! The phone as a tilt remote: its accelerometer reading in the micro:bit's axes, so the
//! micro:bit's own grip and tilt code (`balance_core::remote`) can run on it unchanged.
//!
//! The browser's `devicemotion` event gives `accelerationIncludingGravity`, in m/s², in
//! the phone's axes: +x to the right of the screen, +y up the screen, +z out of the
//! screen, towards you. Like the micro:bit's accelerometer it reads +1 g on the axis
//! pointing *up* (lying flat, screen up: z ≈ +9.8).
//!
//! Hold the phone upright in portrait, screen facing you, the way the micro:bit is held
//! (LEDs facing you, USB edge up). The micro:bit's axes then point +X left, +Y down,
//! +Z away from you: each the exact opposite of the phone's. So the reading in micro:bit
//! axes is the phone's reading negated, and everything from there on (filter, grip,
//! dead zone, full scale) is the code that runs on the micro:bit.
//!
//! The raw vector is used rather than the `deviceorientation` angles: those have a gimbal
//! lock at exactly this pose (`beta` = 90°, upright), where `gamma` (the left/right tilt)
//! jumps around.

/// The phone's `accelerationIncludingGravity` (`x`, `y`, `z`) in the micro:bit's sensor
/// axes. Only the direction matters to [`balance_core::remote::Attitude::from_accel`], so
/// the unit stays m/s².
#[allow(
    clippy::cast_possible_truncation,
    reason = "a few m/s², far inside f32's range and precision"
)]
pub fn microbit_axes(x: f64, y: f64, z: f64) -> [f32; 3] {
    [-x as f32, -y as f32, -z as f32]
}

#[cfg(test)]
mod tests {
    use balance_core::remote::{Attitude, Config, TiltRemote};

    use super::*;

    const G: f64 = 9.81;

    /// The phone's reading after tipping its top away from you by `pitch_deg` (from
    /// upright) and lowering its right side by `roll_deg`, both small.
    fn phone_reading(pitch_deg: f64, roll_deg: f64) -> (f64, f64, f64) {
        let (p, r) = (pitch_deg.to_radians(), roll_deg.to_radians());
        // Upright, up is +y. Tipping the top away turns up towards +z (the screen faces
        // the sky more); lowering the right side turns up towards −x.
        (-G * r.sin(), G * p.cos() * r.cos(), G * p.sin() * r.cos())
    }

    fn attitude(pitch_deg: f64, roll_deg: f64) -> Attitude {
        let (x, y, z) = phone_reading(pitch_deg, roll_deg);
        Attitude::from_accel(microbit_axes(x, y, z))
    }

    #[test]
    fn upright_phone_is_an_upright_microbit() {
        let a = attitude(0.0, 0.0);
        assert!(a.pitch_deg.abs() < 0.01 && a.roll_deg.abs() < 0.01, "{a:?}");
    }

    #[test]
    fn tipping_the_top_away_is_positive_pitch() {
        let a = attitude(20.0, 0.0);
        assert!((a.pitch_deg - 20.0).abs() < 0.01, "{a:?}");
        assert!(a.roll_deg.abs() < 0.01, "{a:?}");
    }

    #[test]
    fn lowering_the_right_side_is_positive_roll() {
        let a = attitude(0.0, 15.0);
        assert!((a.roll_deg - 15.0).abs() < 0.01, "{a:?}");
        assert!(a.pitch_deg.abs() < 0.01, "{a:?}");
    }

    #[test]
    fn lying_flat_screen_up_is_90_degrees_pitch() {
        let a = Attitude::from_accel(microbit_axes(0.0, 0.0, G));
        assert!((a.pitch_deg - 90.0).abs() < 0.01, "{a:?}");
    }

    /// The whole chain as the page runs it: grip at a comfortable 40°, tip 20° further
    /// and lower the right side 10°, through the micro:bit's settings (5° dead zone, full
    /// scale at 30°).
    #[test]
    fn grip_and_tilt_give_the_microbits_command() {
        let mut remote = TiltRemote::new(Config::MICROBIT);
        let (x, y, z) = phone_reading(40.0, 0.0);
        remote.step(microbit_axes(x, y, z), 0.016, true);
        let (x, y, z) = phone_reading(60.0, 10.0);
        // Long enough for the 0.1 s filter to settle.
        let mut update = remote.step(microbit_axes(x, y, z), 0.016, true);
        for _ in 0..100 {
            update = remote.step(microbit_axes(x, y, z), 0.016, true);
        }
        let (speed, turn) = (update.command.speed, update.command.turn);
        assert!((speed - 15.0 / 25.0).abs() < 0.02, "speed {speed}");
        // Roll measured at 60° pitch is still the roll: 10° → (10 − 5) / 25.
        assert!((turn - 5.0 / 25.0).abs() < 0.02, "turn {turn}");
        // Letting go: 0 at once.
        let update = remote.step(microbit_axes(x, y, z), 0.016, false);
        assert_eq!(update.command, balance_core::remote::Command::default());
    }
}
