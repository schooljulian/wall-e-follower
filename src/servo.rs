use crate::TC1;
use crate::eyes::Degrees;
use crate::time::{self, Duration, Instant, TIMER1_TICKS_PER_US};

pub(crate) const SERVO_PULSE_RANGE_START: Duration = Duration::from_micros(500);
pub(crate) const SERVO_PULSE_RANGE_END: Duration = Duration::from_micros(2550);

pub(crate) const SERVO_PULSE_ANGLE_START: Degrees = Degrees(-65);
pub(crate) const SERVO_PULSE_ANGLE_END: Degrees = Degrees(100);

pub(crate) const SERVO_PULSE_ANGLE_FOV: Degrees =
    Degrees(SERVO_PULSE_ANGLE_START.0.abs_diff(SERVO_PULSE_ANGLE_END.0) as i16);

pub(crate) struct Servo {
    pub(crate) tc1: TC1,
    pub(crate) current_angle: Option<Degrees>,
    pub(crate) started_current: Instant,
    pub(crate) turn_time: Duration,
}

impl Servo {
    pub(crate) fn set_angle(&mut self, angle: Degrees, now: Instant) {
        if Some(angle) == self.current_angle {
            return;
        }

        // 0.1s per 60 deg (or 1666 us per deg)
        // up to 20 ms for the PWM to even start changing
        // up to 40 ms for jitter to die down
        self.turn_time = Duration::from_micros(1700)
            * self
                .current_angle
                .map(|current_angle| current_angle.0 - angle.0)
                .unwrap_or(SERVO_PULSE_ANGLE_FOV.0)
                .unsigned_abs() as u32
            + Duration::from_millis(20)
            + Duration::from_millis(40);

        self.current_angle = Some(angle);
        self.started_current = now;

        // Timer 1 was set to have a lap of 40k ticks at a gearing of 8.
        // This means one full PWM cycle goes out at a period of 20 ms.
        //
        // We then set the duty to be exactly what will produce the exact pulse length we need
        //
        // And so the desired servo pulse length repeats every 20 ms.
        // This is the proper way to set a servo at a particular angle
        time::set_pin_d9_duty(
            &self.tc1,
            degrees_to_servo_pulse_len(angle).micros() as u16 * TIMER1_TICKS_PER_US,
        );
    }

    pub(crate) fn is_done_turning(&self, now: Instant) -> bool {
        now.duration_since(self.started_current) > self.turn_time
    }
}

fn degrees_to_servo_pulse_len(angle: Degrees) -> Duration {
    const SERVO_FOV: i32 = SERVO_PULSE_ANGLE_END.0.abs_diff(SERVO_PULSE_ANGLE_START.0) as i32;
    const SERVO_START_END_MEAN: i32 =
        (SERVO_PULSE_ANGLE_START.0 + SERVO_PULSE_ANGLE_END.0) as i32 / 2;
    const SERVO_PULSE_RANGE_US: u32 =
        SERVO_PULSE_RANGE_END.micros() - SERVO_PULSE_RANGE_START.micros();

    if angle > SERVO_PULSE_ANGLE_END {
        panic!(
            "angle {} above maximum servo angle {}",
            angle.0, SERVO_PULSE_ANGLE_END.0
        );
    } else if angle < SERVO_PULSE_ANGLE_START {
        panic!(
            "angle {} below minimum servo angle {}",
            angle.0, SERVO_PULSE_ANGLE_START.0
        );
    }

    // The algebra involved in getting the servo pulse length needed
    //
    // servo_angle = servo_fov * (delta - 0.5) + start_end_mean;
    // servo_angle - start_end_mean = servo_fov * (delta - 0.5);
    // (servo_angle - start_end_mean)/servo_fov = delta - 0.5;
    // (servo_angle - start_end_mean)/servo_fov + 0.5 = delta;
    //
    // delta * pulse_range_us = pulse_us
    // 1000 * delta * pulse_range_us = 1000 * pulse_us
    // 1000 * ((servo_angle - start_end_mean)/servo_fov + 0.5) * pulse_range_us = 1000 * pulse_us
    // ((((servo_angle - start_end_mean) * 1000)/servo_fov + 0.5) * pulse_range_us ) / 1000 = pulse_us

    SERVO_PULSE_RANGE_START
        + Duration::from_micros(
            (((angle.0 as i32 - SERVO_START_END_MEAN) * 1000) / SERVO_FOV + 500) as u32
                * SERVO_PULSE_RANGE_US
                / 1000,
        )
}
