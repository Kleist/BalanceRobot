//! Phone remote and browser simulator for the balance robot (group I in `PLAN.md`).
//!
//! Built with `trunk` into a static page (`index.html` + JS glue + `.wasm`), which GitHub
//! Pages serves. Rust does the work: [`App`] runs the same simulation as
//! `cargo run -p sim --example balance` (physics, IMU and motor models, and the firmware's
//! own controller from `balance-core`) at real time and draws it on a canvas. Tap or drag
//! on the canvas to push the robot; Reset stands it up again. Hold the drive button and
//! tilt the phone to drive it, through the micro:bit's own grip and tilt code (see
//! [`tilt`]). The page's JavaScript only forwards the browser's events: [`App::frame`]
//! once per screen refresh, the pointer presses, the phone's motion sensor and the
//! buttons.

mod clock;
mod input;
mod tilt;
mod view;

use balance_core::{
    control::Config,
    drive::Drive,
    gyro::CalibrationError,
    remote::{self, Command, TiltRemote},
};
use sim::{
    closed_loop::{FALLEN_DEG, Sim, Tick},
    log::DT_S,
    motor::Motor,
    pendulum::Body,
};
use wasm_bindgen::{JsCast, JsValue, prelude::wasm_bindgen};
use web_sys::{CanvasRenderingContext2d, HtmlCanvasElement};

use crate::{
    clock::Clock,
    view::{Layout, Remote, Robot},
};

/// Longest gap between two motion readings the tilt filter takes as it is, in s. After a
/// longer one (the tab was in the background, the sensor paused) the next reading counts
/// as this far from the last.
const MAX_MOTION_DT_S: f64 = 0.1;

/// Pitch the simulated robot is let go at, in degrees (as in step I2's check).
const START_PITCH_DEG: f64 = 5.0;

/// The simulator page: one simulated robot and the canvas it is drawn on.
///
/// `#[wasm_bindgen]` exports the type to JavaScript as a class: `new App("robot")` calls
/// [`App::new`], `app.frame(t)` calls [`App::frame`]. The Rust value lives in the wasm
/// memory; JavaScript only holds a handle to it.
#[wasm_bindgen]
pub struct App {
    sim: Sim,
    clock: Clock,
    /// The latest controller tick: what is drawn.
    last: Option<Tick>,
    fell_at_s: Option<f64>,
    last_push_deg_s: Option<f64>,
    /// Where the last frame drew the world (for turning pointer positions into metres).
    layout: Option<Layout>,
    /// Where the current press started: x in CSS pixels, from the canvas's left edge.
    press_x_px: Option<f64>,
    /// The phone as a tilt remote: the micro:bit's filter, grip and command shaping.
    remote: TiltRemote,
    /// Whether the drive button is held (the phone's A+B).
    held: bool,
    /// The latest motion reading: browser timestamp in ms, and the reading in micro:bit
    /// axes. `None` until the first one (desktop browsers have no sensor).
    last_motion: Option<(f64, [f32; 3])>,
    /// The remote's latest command, for the readout.
    command: Command,
    canvas: HtmlCanvasElement,
    ctx: CanvasRenderingContext2d,
    robot: Robot,
}

#[wasm_bindgen]
impl App {
    /// Sets up the simulation and finds the canvas with the id `canvas_id`.
    ///
    /// # Errors
    ///
    /// If there is no such canvas, or the simulated gyro calibration fails (it can't with
    /// the prototype's IMU noise). JavaScript sees the error as an exception.
    #[wasm_bindgen(constructor)]
    pub fn new(canvas_id: &str) -> Result<App, JsValue> {
        let canvas: HtmlCanvasElement = web_sys::window()
            .and_then(|w| w.document())
            .and_then(|d| d.get_element_by_id(canvas_id))
            .ok_or_else(|| JsValue::from_str("canvas not found"))?
            .dyn_into()?;
        let ctx: CanvasRenderingContext2d = canvas
            .get_context("2d")?
            .ok_or_else(|| JsValue::from_str("no 2d context"))?
            .dyn_into()?;
        let sim = robot_sim()
            .map_err(|e| JsValue::from_str(&format!("gyro calibration failed: {e:?}")))?;
        let body = Body::prototype();
        Ok(App {
            sim,
            clock: Clock::new(f64::from(DT_S) * 1000.0),
            last: None,
            fell_at_s: None,
            last_push_deg_s: None,
            layout: None,
            press_x_px: None,
            remote: TiltRemote::new(remote::Config::MICROBIT),
            held: false,
            last_motion: None,
            command: Command::default(),
            canvas,
            ctx,
            robot: Robot {
                wheel_radius_m: body.wheel_radius_m,
                com_height_m: body.com_height_m,
                battery_v: Motor::prototype().battery_v,
            },
        })
    }

    /// Advances the simulation to `now_ms` (the timestamp `requestAnimationFrame` passes)
    /// and draws it.
    pub fn frame(&mut self, now_ms: f64) {
        for _ in 0..self.clock.ticks_due(now_ms) {
            if self.fell_at_s.is_some() {
                break;
            }
            let tick = self.sim.tick();
            if tick.pitch_deg.abs() > FALLEN_DEG {
                self.fell_at_s = Some(tick.t_s);
            }
            self.last = Some(tick);
        }
        if let Some(tick) = &self.last {
            self.layout = Some(view::draw(
                &self.canvas,
                &self.ctx,
                &self.robot,
                tick,
                self.fell_at_s,
                self.last_push_deg_s,
                &Remote {
                    held: self.held,
                    has_sensor: self.last_motion.is_some(),
                    command: self.command,
                },
            ));
        }
    }

    /// A finger or mouse button went down at `x_px` (CSS pixels from the canvas's left).
    pub fn pointer_down(&mut self, x_px: f64) {
        self.press_x_px = Some(x_px);
    }

    /// It came up again at `x_px`: push the robot (see [`input`]). Does nothing once the
    /// robot has fallen, or without a matching [`App::pointer_down`].
    pub fn pointer_up(&mut self, x_px: f64) {
        let (Some(down_px), Some(layout)) = (self.press_x_px.take(), self.layout) else {
            return;
        };
        if self.fell_at_s.is_some() {
            return;
        }
        let push = input::push_deg_s(
            layout.x_m(down_px),
            layout.x_m(x_px),
            (x_px - down_px).abs(),
        );
        self.sim.push(push);
        self.last_push_deg_s = Some(push);
    }

    /// The phone's motion sensor: `accelerationIncludingGravity` (`x`, `y`, `z`, m/s²) of a
    /// `devicemotion` event at `t_ms` (its `timeStamp`). Runs the tilt remote and sets
    /// the robot's target speed from it.
    pub fn motion(&mut self, x: f64, y: f64, z: f64, t_ms: f64) {
        // Some browsers fire the event with null values when there is no sensor; JS turns
        // them into NaN.
        if !(x.is_finite() && y.is_finite() && z.is_finite()) {
            return;
        }
        let accel = tilt::microbit_axes(x, y, z);
        let dt_s = self.last_motion.map_or(0.0, |(t0, _)| {
            ((t_ms - t0) / 1000.0).clamp(0.0, MAX_MOTION_DT_S)
        });
        self.last_motion = Some((t_ms, accel));
        self.step_remote(accel, dt_s);
    }

    /// The drive button went down (`true`) or up (`false`). Letting go stops the robot at
    /// once, without waiting for the next motion reading.
    pub fn set_held(&mut self, held: bool) {
        self.held = held;
        if let Some((_, accel)) = self.last_motion {
            // No time has passed: the filter stays where it is, only the grip changes.
            self.step_remote(accel, 0.0);
        }
    }

    /// Stands the robot up again: a fresh simulation, let go at the start tilt.
    ///
    /// # Errors
    ///
    /// As [`App::new`].
    pub fn reset(&mut self) -> Result<(), JsValue> {
        self.sim = robot_sim()
            .map_err(|e| JsValue::from_str(&format!("gyro calibration failed: {e:?}")))?;
        self.last = None;
        self.fell_at_s = None;
        self.last_push_deg_s = None;
        // The fresh controller starts at target 0; give it the remote's command again.
        self.sim
            .set_target_speed(self.command.speed * Config::PROTOTYPE.max_target_speed);
        Ok(())
    }
}

impl App {
    /// One reading through the tilt remote, and its speed command into the simulation:
    /// ±1 = the controller's top target speed. The simulation is side-on only, so the
    /// turn is shown but not simulated.
    #[allow(clippy::cast_possible_truncation, reason = "dt is at most 0.1 s")]
    fn step_remote(&mut self, accel: [f32; 3], dt_s: f64) {
        let update = self.remote.step(accel, dt_s as f32, self.held);
        self.command = update.command;
        self.sim
            .set_target_speed(update.command.speed * Config::PROTOTYPE.max_target_speed);
    }
}

/// The prototype robot as on the floor: deadband motor, the firmware's gains, and the
/// firmware's deadband compensation and battery scaling between them, let go at
/// [`START_PITCH_DEG`].
fn robot_sim() -> Result<Sim, CalibrationError> {
    Ok(Sim::prototype(Config::PROTOTYPE.gains, START_PITCH_DEG)?.with_drive(Drive::PROTOTYPE))
}

/// wasm-bindgen runs a binary's `main` as soon as the module has loaded. All the work
/// happens in [`App`], which the page creates.
fn main() {}

#[cfg(test)]
mod tests {
    use super::*;

    /// Step I2's check, on the host: the robot the page shows stands up from the start
    /// tilt and stays up.
    #[test]
    fn the_page_robot_stands_up_from_the_start_tilt() {
        let run = robot_sim().unwrap().run(10.0);
        assert_eq!(run.fell_at_s, None);
        let wobble = run.max_abs_pitch_deg(5.0);
        assert!(wobble < 3.0, "wobbles ±{wobble:.1}° in the last 5 s");
    }
}
