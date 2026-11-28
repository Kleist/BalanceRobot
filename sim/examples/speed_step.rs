//! Steps the controller's target speed 0 → 0.2 → 0 and prints how the
//! simulated robot follows (step E: speed setpoint, simulation first).
//!
//! `cargo run -p sim --example speed_step -- [TARGET] [--ideal]`
//!
//! The prototype as on the floor (deadband motor + `Drive::PROTOTYPE`, unless
//! `--ideal`): standing for 2 s, the target (fraction of full speed, default
//! 0.2 ≈ 8 cm/s) from 2 s to 8 s, then 0 until 14 s. Prints CSV every 100 ms:
//! time, target in effect, axle speed (and the target in m/s), pitch,
//! command, position.

use balance_core::{control::Config, drive::Drive};
use sim::{closed_loop::Sim, motor::Motor};

/// Full speed in m/s (the `v_max` of `Motor::prototype`).
const FULL_SPEED_M_S: f64 = 0.41;

fn main() {
    let ideal = std::env::args().any(|a| a == "--ideal");
    let target: f32 = std::env::args()
        .skip(1)
        .find_map(|a| a.parse().ok())
        .unwrap_or(0.2);
    let motor = if ideal {
        Motor::ideal()
    } else {
        Motor::prototype()
    };
    let Ok(sim) = Sim::with_motor(motor, Config::PROTOTYPE.gains, 0.0) else {
        eprintln!("gyro calibration failed");
        std::process::exit(1);
    };
    let mut sim = if ideal {
        sim
    } else {
        sim.with_drive(Drive::PROTOTYPE)
    };
    println!("# target {target} of full speed from 2 s to 8 s");
    println!("t_s,target,target_m_s,speed_m_s,pitch_deg,motor_cmd,pos_m");
    let mut fell = None;
    let mut ticks = 0_u32;
    for (until_s, request) in [(2.0, 0.0), (8.0, target), (14.0, 0.0)] {
        sim.set_target_speed(request);
        loop {
            let t = sim.tick();
            ticks += 1;
            // Every 50 ticks of 2 ms = 100 ms.
            if ticks.is_multiple_of(50) {
                println!(
                    "{:.1},{:.3},{:.3},{:.3},{:.2},{:.3},{:.3}",
                    t.t_s,
                    t.target_speed,
                    f64::from(t.target_speed) * FULL_SPEED_M_S,
                    t.axle_vel_m_s,
                    t.pitch_deg,
                    t.motor_cmd,
                    t.axle_pos_m
                );
            }
            if t.pitch_deg.abs() > sim::closed_loop::FALLEN_DEG {
                fell = Some(t.t_s);
            }
            if fell.is_some() || t.t_s >= until_s {
                break;
            }
        }
        if fell.is_some() {
            break;
        }
    }
    match fell {
        Some(t) => println!("# fell after {t:.2} s"),
        None => println!("# still up after 14 s"),
    }
}
