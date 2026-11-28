//! Taps and drags on the canvas → a push on the simulated robot.
//!
//! - **Drag** (press, move sideways, release): pushes in the drag's direction, harder the
//!   longer the drag, measured in metres in the drawn world so it feels the same on a phone
//!   and a monitor. A 10 cm drag is about the hardest push the robot can catch.
//! - **Tap** (no real drag): a fixed, catchable push away from where you tapped, as if you
//!   poked it from that side.
//!
//! Strength is a jump in pitch rate (see `sim::closed_loop::Sim::push`). In the simulation
//! the prototype catches up to about 160 °/s forward and 190 °/s backward; beyond that its
//! wheels can't drive fast enough to get back under it.

/// Push per metre of drag, in °/s per m.
pub const PUSH_PER_DRAG_M: f64 = 1500.0;
/// Hardest push, in °/s.
pub const MAX_PUSH_DEG_S: f64 = 400.0;
/// Push of a tap, in °/s: easy to catch.
pub const TAP_PUSH_DEG_S: f64 = 80.0;
/// A press that moves less than this (in CSS pixels) counts as a tap.
pub const TAP_MAX_PX: f64 = 10.0;

/// The push for a press at `down_x_m` released at `up_x_m`, both measured from the robot's
/// axle on the ground, in metres (forward = positive). `moved_px` is how far the pointer moved
/// on screen.
pub fn push_deg_s(down_x_m: f64, up_x_m: f64, moved_px: f64) -> f64 {
    if moved_px < TAP_MAX_PX {
        // Tapping behind the robot (left of it) pushes it forward, and vice versa.
        if down_x_m < 0.0 {
            TAP_PUSH_DEG_S
        } else {
            -TAP_PUSH_DEG_S
        }
    } else {
        ((up_x_m - down_x_m) * PUSH_PER_DRAG_M).clamp(-MAX_PUSH_DEG_S, MAX_PUSH_DEG_S)
    }
}

#[cfg(test)]
#[allow(
    clippy::float_cmp,
    reason = "taps and capped drags return the constants themselves, no arithmetic"
)]
mod tests {
    use super::*;

    #[test]
    fn a_tap_pushes_away_from_where_you_tapped() {
        assert_eq!(push_deg_s(-0.05, -0.05, 0.0), TAP_PUSH_DEG_S);
        assert_eq!(push_deg_s(0.05, 0.05, 3.0), -TAP_PUSH_DEG_S);
    }

    #[test]
    fn a_drag_pushes_its_way_harder_the_longer_it_is() {
        assert!((push_deg_s(0.0, 0.1, 150.0) - 150.0).abs() < 1e-9);
        assert!((push_deg_s(0.1, 0.05, 75.0) + 75.0).abs() < 1e-9);
    }

    #[test]
    fn a_long_drag_is_capped() {
        assert_eq!(push_deg_s(-1.0, 1.0, 3000.0), MAX_PUSH_DEG_S);
        assert_eq!(push_deg_s(1.0, -1.0, 3000.0), -MAX_PUSH_DEG_S);
    }
}
