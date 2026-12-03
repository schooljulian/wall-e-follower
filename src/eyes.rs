use arduino_hal::{
    avr_device::interrupt::{self},
    hal::port::PB0,
    port::{Pin, mode::Output},
};
use ufmt::uDisplay;

use crate::{
    FOCAL_PLANE, INNER_CUTOFF, serial_print, serial_println,
    servo::Servo,
    time::{Duration, Instant},
    ultrasonic::{ECHO_LENGTH_US, ECHO_START_US},
};

/// The maximum distance that can be returned from the ultrasonic sensor is 400 cm
///
/// Beyond this it returns nothing.
///
/// Therefore if we receive no echo after the time it would have taken for 450 cm,
/// we can assume we're not gonna receive anything and we might as well default to something
pub(crate) const READING_MAX_WAIT: Duration = Distance::from_centimeters(450).into_duration();

// Every sweep of the eyes, it will stop at this number of angles and take a reading with the
// ultrasonic sensor
pub(crate) const MAX_EYE_READINGS: u16 = 8;

pub(crate) const EYE_FOV: Degrees = Degrees(110);

/// We create a new type for degrees.
///
/// This is standard practice in Rust.
///
/// It allows us to separate integers that represent ordinary numbers from
/// integers that specifically represent degrees, and stops us from making
/// accidental mistakes where we forget the units
#[derive(Clone, Copy, PartialEq, Eq, PartialOrd, Ord)]
pub(crate) struct Degrees(pub(crate) i16);

impl Degrees {
    pub(crate) const ZERO: Degrees = Degrees(0);
}

impl uDisplay for Degrees {
    fn fmt<W>(&self, formatter: &mut ufmt::Formatter<'_, W>) -> Result<(), W::Error>
    where
        W: arduino_hal::prelude::_ufmt_uWrite + ?Sized,
    {
        self.0.fmt(formatter)?;
        formatter.write_str(" deg")?;

        Ok(())
    }
}

/// This is used so the eye manager can remember which direction it should be turning the eyes
/// If you watch the robot closely you can see how the eyes sometimes go from left->right and
/// sometimes from right->left.
///
/// This is intentional.
///
/// It minimizes the amount of time we have to wait for the servo to move
#[derive(Clone, Copy, PartialEq, Eq)]
pub(crate) enum Direction {
    Clockwise,
    Counterclockwise,
}

/// The eyes are managed via this finite state machine.
///
/// It starts in the Turning state, and moves through various states as it
/// waits for servos to move, or ultrasonic sensors to return signals, etc.
#[derive(Clone, Copy)]
pub(crate) enum EyeState {
    /// sets the servo PWM to the proper value for the angle,
    /// waits until the servo has stopped moving before moving on
    /// to the send pulse phase
    Turning {
        started: Instant,
        angle_idx: u16,
        dir: Direction,
    },
    /// sends a trigger pulse to the ultrasonic sensor
    /// and goes to the reading phase once this is done
    SendPulse {
        started: Instant,
        angle_idx: u16,
        dir: Direction,
    },
    /// in this phase it waits until `Some()` appears in
    /// ECHO_LENGTH_US and records the resulting distance
    ///
    /// If a `Some()` was recorded, goes to the turning phase with either an
    /// increased or decreased angle_idx depending on `Direction`
    ///
    /// OR, if all readings have been done for this sweep (`MAX_EYE_READINGS`) it
    /// goes to `Hold`, and returns a `true`
    ///
    /// If READING_MAX_WAIT passes, it just defaults to the max distance possible from the
    /// sensor. This kind of thing can happen if the sensor is disconnected, or the wall is more
    /// than 4m away and the sound wave can't get back to the sensor
    Reading {
        started: Instant,
        angle_idx: u16,
        dir: Direction,
    },
    /// After all `MAX_EYE_READINGS` have been done for this sweep. The eyes stay in a holding
    /// pattern until the outer logic says to take the next sweep.
    Hold {
        started: Instant,
        angle_idx: u16,
        dir: Direction,
    },
}

impl EyeState {
    pub(crate) fn destruct(&self) -> (Instant, u16, Direction) {
        match self {
            EyeState::Hold {
                started,
                angle_idx,
                dir,
            } => (*started, *angle_idx, *dir),
            EyeState::Turning {
                started,
                angle_idx,
                dir,
            } => (*started, *angle_idx, *dir),
            EyeState::SendPulse {
                started,
                angle_idx,
                dir,
            } => (*started, *angle_idx, *dir),
            EyeState::Reading {
                started,
                angle_idx,
                dir,
            } => (*started, *angle_idx, *dir),
        }
    }
}

const fn angle_idx_to_degrees(angle_idx: u16) -> Degrees {
    Degrees(
        (EYE_FOV.0 / (MAX_EYE_READINGS - 1) as i16) / 2
            * (2 * angle_idx as i16 - (MAX_EYE_READINGS as i16 - 1)),
    )
}

/// I define a type for Distances
///
/// Internally it's just the Duration that the ultrasonic sensor would return for such a distance
///
/// This allows us to very easily and naturally convert between durations and distances and back
/// again without having to do the math conversions themselves
#[derive(Clone, Copy, PartialEq, Eq, PartialOrd, Ord)]
pub(crate) struct Distance(Duration);

impl Distance {
    pub(crate) const ZERO: Distance = Distance(Duration::ZERO);

    pub(crate) const fn from_duration(dur: Duration) -> Self {
        Distance(dur)
    }

    pub(crate) const fn from_inches(inches: u32) -> Self {
        Distance(Duration::from_micros(inches * 148))
    }

    pub(crate) const fn from_centimeters(centimeters: u32) -> Self {
        Distance(Duration::from_micros(centimeters * 58))
    }

    pub(crate) const fn into_duration(self) -> Duration {
        self.0
    }

    pub(crate) const fn inches(self) -> u32 {
        self.0.micros() / 148
    }

    pub(crate) const fn centimeters(self) -> u32 {
        self.0.micros() / 58
    }
}

impl uDisplay for Distance {
    fn fmt<W>(&self, formatter: &mut ufmt::Formatter<'_, W>) -> Result<(), W::Error>
    where
        W: arduino_hal::prelude::_ufmt_uWrite + ?Sized,
    {
        self.centimeters().fmt(formatter)?;
        formatter.write_str(" cm (")?;
        self.inches().fmt(formatter)?;
        formatter.write_str(" in)")?;

        Ok(())
    }
}

impl core::ops::Add for Distance {
    type Output = Distance;

    fn add(self, rhs: Self) -> Self::Output {
        Distance(self.0 + rhs.0)
    }
}

impl core::ops::Sub for Distance {
    type Output = Distance;

    fn sub(self, rhs: Self) -> Self::Output {
        Distance(self.0 - rhs.0)
    }
}

impl core::ops::Mul for Distance {
    type Output = Distance;

    fn mul(self, rhs: Self) -> Self::Output {
        Distance(self.0 * rhs.0)
    }
}

impl core::ops::Div for Distance {
    type Output = Distance;

    fn div(self, rhs: Self) -> Self::Output {
        Distance(self.0 / rhs.0)
    }
}

impl core::ops::Div<u32> for Distance {
    type Output = Distance;

    fn div(self, rhs: u32) -> Self::Output {
        Distance(Duration::from_micros(self.0.micros() / rhs))
    }
}

pub(crate) fn run_eye_tick(
    servo: &mut Servo,
    eye_state: &mut EyeState,
    eye_readings: &mut [Distance; MAX_EYE_READINGS as usize],
    uss_trig: &mut Pin<Output, PB0>,
    forced_eye_angle: Option<Degrees>,
    now: Instant,
) -> bool {
    let (started, angle_idx, dir) = eye_state.destruct();

    let degrees = angle_idx_to_degrees(angle_idx);

    servo.set_angle(forced_eye_angle.unwrap_or(degrees), now);

    match eye_state {
        EyeState::Hold { .. } => {
            // only the external loop will pull us out of the hold state
        }
        EyeState::Turning { .. } => {
            const HC_SR04_MIN_TIME_BETWEEN_TRIGGERS: Duration = Duration::from_millis(60);

            if servo.is_done_turning(now)
                && now.duration_since(started) > HC_SR04_MIN_TIME_BETWEEN_TRIGGERS
            {
                serial_println!("EYES: turn complete");
                *eye_state = EyeState::SendPulse {
                    started: now,
                    angle_idx,
                    dir,
                };
            }
        }
        EyeState::SendPulse { .. } => {
            serial_println!("EYES: sending pulse");

            interrupt::free(|cs| {
                ECHO_LENGTH_US.borrow(cs).set(None);
                ECHO_START_US.borrow(cs).set(Instant::ZERO);
            });

            uss_trig.set_high();
            // minimum amount of time needed by the HC-SR04 to read the high signal
            // an empty loop in Arduino C++ usually takes 5 us so this block probably won't
            // cause any significant issues
            arduino_hal::delay_us(10);
            // as soon as the HC-SR04 sees this it will send out the sound burst
            uss_trig.set_low();

            *eye_state = EyeState::Reading {
                started: now,
                angle_idx,
                dir,
            }
        }
        EyeState::Reading { .. } => {
            let echo_len = interrupt::free(|cs| ECHO_LENGTH_US.borrow(cs).take());

            const HC_SR04_MAX_DISTANCE: Distance = Distance::from_centimeters(400);

            // this basically keeps polling echo_len over and over until it has a value
            // the instant it has a value that means an echo has finished sending and we know its
            // exact length
            let dist = match echo_len {
                Some(echo_len) => Distance::from_duration(echo_len).min(HC_SR04_MAX_DISTANCE),
                None if now.duration_since(started) >= READING_MAX_WAIT => {
                    serial_println!("EYES: no echo");
                    HC_SR04_MAX_DISTANCE
                }
                None => return false,
            };

            serial_println!("EYES: echo received {}", dist);

            eye_readings[angle_idx as usize] = dist;

            let new_dir = match dir {
                Direction::Clockwise if angle_idx == 0 => Direction::Counterclockwise,
                Direction::Counterclockwise if angle_idx == MAX_EYE_READINGS - 1 => {
                    Direction::Clockwise
                }
                dir => dir,
            };

            if dir == new_dir {
                // we are just moving from one head angle to the next head angle along the same
                // direction
                let new_angle_idx = match new_dir {
                    Direction::Clockwise => angle_idx - 1,
                    Direction::Counterclockwise => angle_idx + 1,
                };

                serial_println!("EYES: turning to {}", angle_idx_to_degrees(new_angle_idx));
                *eye_state = EyeState::Turning {
                    started: now,
                    angle_idx: new_angle_idx,
                    dir: new_dir,
                };
            } else {
                // we just got a reading for the last angle in the list and we are switching
                // directions

                serial_println!("EYES: SWITCHING DIRECTIONS");
                *eye_state = EyeState::Hold {
                    started: now,
                    angle_idx,
                    dir: new_dir,
                };

                // we return true if all readings are done and we're now in a hold state
                return true;
            }
        }
    }

    false
}

pub(crate) fn dir_to_object(
    eye_readings: &[Distance; MAX_EYE_READINGS as usize],
) -> (Degrees, Distance) {
    let Some((min_idx, min_dist)) = eye_readings
        .iter()
        .enumerate()
        .map(|(idx, dist)| (idx, *dist))
        .min_by_key(|(_, dist)| *dist)
    else {
        return (Degrees::ZERO, Distance::ZERO);
    };

    let Some(max_dist) = eye_readings.iter().max().copied() else {
        return (Degrees::ZERO, Distance::ZERO);
    };
    let max_dist = max_dist.min(min_dist + FOCAL_PLANE);

    let true_delta = max_dist - min_dist;

    if max_dist == Distance::ZERO || true_delta == Distance::ZERO {
        return (Degrees::ZERO, min_dist);
    }

    // (p / focal_plane) * true_delta + min_cm = eye
    // (p / focal_plane) * true_delta = eye - min_cm
    // (p / focal_plane) = (eye - min_cm) / true_delta
    // p = (eye - min_cm) * focal_plane / true_delta

    let mut inv_dists = eye_readings
        .iter()
        .map(|dist| (*dist - min_dist).min(FOCAL_PLANE) * FOCAL_PLANE / true_delta)
        .map(|p| FOCAL_PLANE - p)
        .map(|inv| inv * inv / FOCAL_PLANE * inv / FOCAL_PLANE * inv / FOCAL_PLANE);
    let mut inv_dists: [u32; MAX_EYE_READINGS as usize] =
        core::array::try_from_fn(|_| inv_dists.next().map(|dist| dist.centimeters())).unwrap();

    let first_after_idx = eye_readings
        .iter()
        .copied()
        .enumerate()
        .skip(min_idx + 1)
        .find(|(_, dist)| (*dist - min_dist) > INNER_CUTOFF)
        .map(|(idx, _)| idx);
    let first_before_idx = eye_readings
        .iter()
        .copied()
        .enumerate()
        .rev()
        .skip(MAX_EYE_READINGS as usize - min_idx - 1)
        .find(|(_, dist)| (*dist - min_dist) > INNER_CUTOFF)
        .map(|(idx, _)| idx);

    for dist in eye_readings {
        serial_print!("{} in ", dist.inches());
    }
    serial_println!("");
    for dist in inv_dists {
        serial_print!("{} ", dist);
    }
    serial_println!("");

    const BLOCKS: &str = "▁▂▃▄▅▆▇█";
    for eye in inv_dists {
        let ratio = eye * 7 / FOCAL_PLANE.centimeters();
        serial_print!("{}", BLOCKS.chars().nth(ratio as usize).unwrap_or('?'));
    }
    serial_println!("");

    for (idx, inv_dist) in inv_dists.iter_mut().enumerate() {
        if first_before_idx.is_some_and(|first_before_idx| idx <= first_before_idx)
            || first_after_idx.is_some_and(|first_after_idx| idx >= first_after_idx)
        {
            *inv_dist = 0;
        }
    }

    for eye in inv_dists {
        let ratio = eye * 7 / FOCAL_PLANE.centimeters();
        serial_print!("{}", BLOCKS.chars().nth(ratio as usize).unwrap_or('?'));
    }
    serial_println!("");

    let total_inv_dists = inv_dists.iter().sum::<u32>() as i32;

    let total_inv_dists_by_angle: i32 = inv_dists
        .iter()
        .copied()
        .enumerate()
        .map(|(idx, inv_dist)| angle_idx_to_degrees(idx as u16).0 as i32 * inv_dist as i32)
        .sum();

    let angle = Degrees((total_inv_dists_by_angle / total_inv_dists) as i16);

    if let Some(closest_idx) =
        (0..MAX_EYE_READINGS).min_by_key(|idx| angle.0.abs_diff(angle_idx_to_degrees(*idx).0))
    {
        for _ in 0..closest_idx {
            serial_print!(" ");
        }
    }
    serial_println!("^\r\n======================== ANGLE {}\r\n", angle);

    (angle, min_dist)
}
