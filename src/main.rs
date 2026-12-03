#![no_std]
#![no_main]
#![feature(abi_avr_interrupt)]
#![feature(array_try_from_fn)]
#![deny(clippy::float_arithmetic, clippy::float_cmp)]

use arduino_hal::{
    avr_device::{self},
    default_serial,
    simple_pwm::{IntoPwmPin, Prescaler, Timer0Pwm, Timer2Pwm},
};
use ufmt::uWrite;

mod eyes;
mod serial;
mod servo;
mod time;
mod ultrasonic;
mod wheels;

use crate::{
    eyes::{Degrees, Direction, Distance, EyeState, MAX_EYE_READINGS, dir_to_object, run_eye_tick},
    servo::Servo,
    time::{Duration, Instant, TC1},
    wheels::{
        LEFT_MAX, LEFT_MID, RIGHT_MAX, RIGHT_MID, WheelDuties, Wheels, calculate_wheel_duties,
    },
};

const TOO_CLOSE: Distance = Distance::from_inches(6);
const TOO_FAR: Distance = Distance::from_inches(42);

const FOCAL_PLANE: Distance = Distance::from_inches(10);

const INNER_CUTOFF: Distance = Distance::from_inches(5);

#[arduino_hal::entry]
fn main() -> ! {
    let dp = arduino_hal::Peripherals::take().unwrap();
    let pins = arduino_hal::pins!(dp);

    let serial = default_serial!(dp, pins, 57600);

    serial::init(serial);

    serial_println!("Initializing Pins");

    // Timer 0 controls PWM for pins 5 and 6
    // Timer 2 controls PWM for pins 3 and 11
    //
    // They are 8-bit, meaning they can have at most 256 ticks per lap
    //
    // This initializes them with a gearing of 1024
    //
    // Timer 1 controls PWM for pins 9 and 10
    //
    // It is 16-bit, meaning it can have up to 65k ticks per lap
    //
    // We use Timer 1 for servo control, since we need a lot of resolution (a lot of ticks).
    // And because we need to control the gearing and ticks per lap very precisely we set it up
    // separately.
    let timer0 = Timer0Pwm::new(dp.TC0, Prescaler::Prescale1024);
    let timer2 = Timer2Pwm::new(dp.TC2, Prescaler::Prescale1024);

    // Set high if the top left of the right H-bridge should be active
    // Set low if the bottom left of the right H-bridge should be active
    let mut h_bridge_in1 = pins.d5.into_output().into_pwm(&timer0);
    h_bridge_in1.enable();

    // Set high if the top right of the right H-bridge should be active
    // Set low if the bottom right of the right H-bridge should be active
    let mut h_bridge_in2 = pins.d6.into_output().into_pwm(&timer0);
    h_bridge_in2.enable();

    // Set high if the top left of the left H-bridge should be active
    // Set low if the bottom left of the left H-bridge should be active
    let mut h_bridge_in3 = pins.d3.into_output().into_pwm(&timer2);
    h_bridge_in3.enable();

    // Set high if the top right of the left H-bridge should be active
    // Set low if the bottom right of the left H-bridge should be active
    let mut h_bridge_in4 = pins.d11.into_output().into_pwm(&timer2);
    h_bridge_in4.enable();

    let mut wheels = Wheels {
        started: Instant::ZERO,
        left_needs_kick: false,
        right_needs_kick: false,
        duties: WheelDuties { left: 0, right: 0 },
        pivot_dir: None,
        in1: h_bridge_in1,
        in2: h_bridge_in2,
        in3: h_bridge_in3,
        in4: h_bridge_in4,
    };

    // ultrasonic sensor trigger pin
    let mut uss_trig = pins.d8.into_output();
    // ultrasonic sensor echo pin
    // this needs to be a floating input and not a pull up input as the sensor
    // will give strong 0V and 5V itself
    //
    // note that we need to initialize it as an input even though only the interrupt handler will
    // ever read it.
    let _uss_echo = pins.d2.into_floating_input();

    // servo signal pin
    let _servo_sig = pins.d9.into_output();

    time::init_timer1(&dp.TC1, dp.EXINT);

    let mut servo = Servo {
        tc1: dp.TC1,
        current_angle: None,
        started_current: Instant::ZERO,
        turn_time: Duration::ZERO,
    };

    let mut eye_state = EyeState::Turning {
        started: Instant::ZERO,
        angle_idx: 0,
        dir: Direction::Counterclockwise,
    };

    let mut eye_readings = [Distance::ZERO; MAX_EYE_READINGS as usize];

    serial_println!("Initialized");

    let mut angle_to_object = Degrees::ZERO;
    let mut distance_to_object = Distance::ZERO;

    const IDLE_TIMEOUT: Duration = Duration::from_seconds(60);

    enum Mode {
        Idle,
        IdleWait {
            started: Instant,
            last_second: Option<u32>,
        },
        Scanning {
            force_dir_if_lost: Option<Direction>,
        },
        Driving {
            started: Instant,
        },
        LostPivot {
            started: Instant,
            dir: Direction,
        },
    }

    let mut mode = Mode::Idle;

    const TUNING_MODE: bool = false;

    serial_println!("Idling");

    if TUNING_MODE {
        wheels.drive(
            WheelDuties {
                left: LEFT_MID,
                right: RIGHT_MID,
            },
            Instant::ZERO,
        );
        loop {
            let now = Instant::now();

            if now.duration_since(Instant::ZERO) > Duration::from_seconds(10) {
                let _ = wheels.tick(now);
            }
        }
    }

    loop {
        let now = Instant::now();

        match mode {
            Mode::Idle => {
                mode = Mode::IdleWait {
                    started: now,
                    last_second: None,
                };
            }
            Mode::IdleWait {
                started,
                last_second,
            } => {
                let seconds = now.duration_since(started).seconds();
                if last_second.is_none_or(|last_second| seconds != last_second) {
                    serial_println!("T - {} seconds", IDLE_TIMEOUT.seconds() - seconds);

                    mode = Mode::IdleWait {
                        started,
                        last_second: Some(seconds),
                    }
                }

                if now.duration_since(started) > IDLE_TIMEOUT {
                    mode = Mode::Scanning {
                        force_dir_if_lost: None,
                    };
                }
            }
            Mode::Scanning { force_dir_if_lost } => {
                let reading_done = run_eye_tick(
                    &mut servo,
                    &mut eye_state,
                    &mut eye_readings,
                    &mut uss_trig,
                    None,
                    now,
                );

                if reading_done {
                    (angle_to_object, distance_to_object) = dir_to_object(&eye_readings);

                    if distance_to_object < TOO_CLOSE {
                        serial_println!("STAY STILL");
                        let (_, angle_idx, dir) = eye_state.destruct();
                        eye_state = EyeState::Turning {
                            started: now,
                            angle_idx,
                            dir,
                        };

                        wheels.stop();

                        mode = Mode::Scanning {
                            force_dir_if_lost: None,
                        };
                    } else if distance_to_object > TOO_FAR {
                        serial_println!("NEED TO PIVOT");

                        let pivot_dir = if let Some(forced_dir) = force_dir_if_lost {
                            forced_dir
                        } else if angle_to_object.0.is_negative() {
                            Direction::Clockwise
                        } else {
                            Direction::Counterclockwise
                        };

                        wheels.pivot(
                            WheelDuties {
                                left: LEFT_MAX,
                                right: RIGHT_MAX,
                            },
                            now,
                            pivot_dir,
                        );

                        mode = Mode::LostPivot {
                            started: now,
                            dir: pivot_dir,
                        };
                    } else {
                        serial_println!("DRIVING (TURNING) TOWARD OBJECT");

                        wheels.drive(calculate_wheel_duties(angle_to_object), now);

                        mode = Mode::Driving { started: now };
                    }

                    let _ = wheels.tick(now);
                }
            }
            Mode::Driving { started } => {
                const DRIVING_TIME: Duration = Duration::from_millis(400);

                assert!(matches!(eye_state, EyeState::Hold { .. }));
                // Some(angle_to_object) to debug force direction
                let _ = run_eye_tick(
                    &mut servo,
                    &mut eye_state,
                    &mut eye_readings,
                    &mut uss_trig,
                    None,
                    now,
                );

                if now.duration_since(started) > DRIVING_TIME {
                    serial_println!("GOING FORWARD AND SCANNING");

                    wheels.drive(
                        WheelDuties {
                            left: LEFT_MID,
                            right: RIGHT_MID,
                        },
                        now,
                    );

                    mode = Mode::Scanning {
                        force_dir_if_lost: None,
                    };

                    let (_, angle_idx, dir) = eye_state.destruct();
                    eye_state = EyeState::Turning {
                        started: now,
                        angle_idx,
                        dir,
                    };
                }

                let _ = wheels.tick(now);
            }
            Mode::LostPivot { started, dir } => {
                let _ = run_eye_tick(
                    &mut servo,
                    &mut eye_state,
                    &mut eye_readings,
                    &mut uss_trig,
                    None,
                    now,
                );

                const LOST_PIVOT_WAIT: Duration = Duration::from_millis(200);

                if now.duration_since(started) > LOST_PIVOT_WAIT {
                    wheels.stop();

                    mode = Mode::Scanning {
                        force_dir_if_lost: Some(dir),
                    };

                    let (_, angle_idx, eye_dir) = eye_state.destruct();
                    eye_state = EyeState::Turning {
                        started: now,
                        angle_idx,
                        dir: eye_dir,
                    };
                }

                let _ = wheels.tick(now);
            }
        }
    }
}

struct uWriteWrapper<'a, W: uWrite>(&'a mut W);

impl<'a, W: uWrite> core::fmt::Write for uWriteWrapper<'a, W> {
    fn write_str(&mut self, s: &str) -> core::fmt::Result {
        self.0.write_str(s).map_err(|_| core::fmt::Error)
    }
}

#[panic_handler]
fn panic(info: &core::panic::PanicInfo) -> ! {
    avr_device::interrupt::disable();

    arduino_hal::delay_ms(2);

    let dp = unsafe { arduino_hal::Peripherals::steal() };
    let pins = arduino_hal::pins!(dp);

    let mut serial = default_serial!(dp, pins, 57600);

    ufmt::uwrite!(&mut serial, "PANIC!");

    if let Some(loc) = info.location() {
        ufmt::uwrite!(
            &mut serial,
            " at {}:{}:{}",
            loc.file(),
            loc.line(),
            loc.column()
        );
    }

    ufmt::uwriteln!(&mut serial, "\r");

    // use core::fmt::Write;
    //
    // let _ = write!(&mut uWriteWrapper(&mut serial), "{}\r", info.message());

    if let Some(message) = info.message().as_str() {
        ufmt::uwriteln!(&mut serial, "{}\r", message);
    }

    let mut led = pins.d13.into_output();

    loop {
        led.toggle();
        arduino_hal::delay_ms(75);
    }
}

// This function was written by Claude.
//
// Some of my variables were randomly becoming zero, and Claude went down into the assembly and the
// code of the compiler and figured out that this particular function had a bug in it where it
// treats `int` as having 4 bytes, but on the Arduino `int` only has 2 bytes.
//
// Honestly insane debugging work, it would have taken me a month to debug the issue and even then
// I'm not sure I'd find it.
//
// By including this and using no_mangle we actually replace the internal buggy compiler
// function
#[unsafe(no_mangle)]
pub extern "C" fn __mulosi4(a: i32, b: i32, overflow: &mut core::ffi::c_int) -> i32 {
    let wide = (a as i64).wrapping_mul(b as i64);
    *overflow = (wide != wide as i32 as i64) as core::ffi::c_int;
    wide as i32
}
