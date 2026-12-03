use arduino_hal::{
    hal::port::{PB3, PD3, PD5, PD6},
    port::{Pin, mode::PwmOutput},
    simple_pwm::{Timer0Pwm, Timer2Pwm},
};
use embedded_hal::pwm::SetDutyCycle;

use crate::{
    eyes::{Degrees, Direction, EYE_FOV},
    serial_println,
    time::{Duration, Instant},
};

const KICKSTART_SPEED: u8 = (u8::MAX as u16 * 3 / 4) as u8;

const KICKSTART_TIME: Duration = Duration::from_millis(0);

pub(crate) struct Wheels {
    pub(crate) started: Instant,
    pub(crate) left_needs_kick: bool,
    pub(crate) right_needs_kick: bool,
    pub(crate) duties: WheelDuties,
    pub(crate) pivot_dir: Option<Direction>,
    pub(crate) in1: Pin<PwmOutput<Timer0Pwm>, PD5>,
    pub(crate) in2: Pin<PwmOutput<Timer0Pwm>, PD6>,
    pub(crate) in3: Pin<PwmOutput<Timer2Pwm>, PD3>,
    pub(crate) in4: Pin<PwmOutput<Timer2Pwm>, PB3>,
}

impl Wheels {
    pub(crate) fn drive(&mut self, duties: WheelDuties, now: Instant) {
        // TODO: Make these constants
        if self.duties.left < 13 && duties.left >= 13 {
            self.left_needs_kick = true;
        }
        if self.duties.right < 13 && duties.right >= 13 {
            self.right_needs_kick = true;
        }

        if self.left_needs_kick || self.right_needs_kick {
            self.started = now;
        }

        self.pivot_dir = None;

        serial_println!("left {} right {}", duties.left, duties.right);

        self.duties = duties;
    }

    pub(crate) fn pivot(&mut self, duties: WheelDuties, now: Instant, dir: Direction) {
        self.drive(duties, now);

        self.pivot_dir = Some(dir);
    }

    pub(crate) fn stop(&mut self) {
        self.duties.left = 0;
        self.duties.right = 0;
    }

    pub(crate) fn tick(&mut self, now: Instant) -> Result<(), ()> {
        if self.right_needs_kick {
            match self.pivot_dir {
                None | Some(Direction::Counterclockwise) => {
                    self.in2.set_duty(KICKSTART_SPEED);
                    self.in1.set_duty_cycle_fully_off().map_err(|_| ())?;
                }
                Some(Direction::Clockwise) => {
                    self.in1.set_duty(KICKSTART_SPEED);
                    self.in2.set_duty_cycle_fully_off().map_err(|_| ())?;
                }
            }

            if now.duration_since(self.started) > KICKSTART_TIME {
                self.right_needs_kick = false;
            }
        } else {
            match self.pivot_dir {
                None | Some(Direction::Counterclockwise) => {
                    self.in2.set_duty(self.duties.right);
                    self.in1.set_duty_cycle_fully_off().map_err(|_| ())?;
                }
                Some(Direction::Clockwise) => {
                    self.in1.set_duty(self.duties.right);
                    self.in2.set_duty_cycle_fully_off().map_err(|_| ())?;
                }
            }
        }

        if self.left_needs_kick {
            match self.pivot_dir {
                None | Some(Direction::Clockwise) => {
                    self.in4.set_duty(KICKSTART_SPEED);
                    self.in3.set_duty_cycle_fully_off().map_err(|_| ())?;
                }
                Some(Direction::Counterclockwise) => {
                    self.in3.set_duty(KICKSTART_SPEED);
                    self.in4.set_duty_cycle_fully_off().map_err(|_| ())?;
                }
            }

            if now.duration_since(self.started) > KICKSTART_TIME {
                self.left_needs_kick = false;
            }
        } else {
            match self.pivot_dir {
                None | Some(Direction::Clockwise) => {
                    self.in4.set_duty(self.duties.left);
                    self.in3.set_duty_cycle_fully_off().map_err(|_| ())?;
                }
                Some(Direction::Counterclockwise) => {
                    self.in3.set_duty(self.duties.left);
                    self.in4.set_duty_cycle_fully_off().map_err(|_| ())?;
                }
            }
        }

        Ok(())
    }
}

#[derive(Clone, Copy)]
pub(crate) struct WheelDuties {
    pub(crate) left: u8,
    pub(crate) right: u8,
}

const RIGHT_BIAS: i32 = 25;

const MIN_SPEED: i32 = 300;
const MID_SPEED: i32 = 300;
const MAX_SPEED: i32 = 900;

pub(crate) const LEFT_MIN: u8 = (u8::MAX as i32 * MIN_SPEED / 1000) as u8;
pub(crate) const RIGHT_MIN: u8 = (u8::MAX as i32 * (MIN_SPEED + RIGHT_BIAS) / 1000) as u8;

pub(crate) const LEFT_MID: u8 = (u8::MAX as i32 * MID_SPEED / 1000) as u8;
pub(crate) const RIGHT_MID: u8 = (u8::MAX as i32 * (MID_SPEED + RIGHT_BIAS) / 1000) as u8;

pub(crate) const LEFT_MAX: u8 = (u8::MAX as i32 * MAX_SPEED / 1000) as u8;
pub(crate) const RIGHT_MAX: u8 = (u8::MAX as i32 * (MAX_SPEED + RIGHT_BIAS) / 1000) as u8;

pub(crate) fn calculate_wheel_duties(angle_to_object: Degrees) -> WheelDuties {
    // Keeps the inner wheel at its min speed and scales the outer wheel linearly
    // from its min speed to its max speed depending on how sharp the angle is toward that side

    // clockwise angles (rightward movement) are negative
    // Counterclockwise angles (leftward movement) are positive

    let (mut left_wheel_duty, mut right_wheel_duty) = (0, 0);

    if angle_to_object.0.is_negative() {
        // need to turn to the right, so the left wheel needs to spin faster
        left_wheel_duty = (((LEFT_MAX - LEFT_MIN) as u16 * angle_to_object.0.unsigned_abs())
            / (EYE_FOV.0.unsigned_abs() / 2)) as u8
            + LEFT_MIN;
        right_wheel_duty = RIGHT_MIN;
    } else {
        // need to turn to the left, so the right wheel needs to spin faster
        left_wheel_duty = LEFT_MIN;
        right_wheel_duty = (((RIGHT_MAX - RIGHT_MIN) as u16 * angle_to_object.0.unsigned_abs())
            / (EYE_FOV.0.unsigned_abs() / 2)) as u8
            + RIGHT_MIN;
    }

    // For the h-bridge,
    //
    // in1 LOW
    // in2 HIGH
    //
    // makes the right motor go forward
    //
    // in3 LOW
    // in4 HIGH
    //
    // makes the left motor go forward

    WheelDuties {
        left: left_wheel_duty,
        right: right_wheel_duty,
    }
}
