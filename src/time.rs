//! This file handles a lot of the time aspects of this project, there's a bunch of basic stuff I
//! have to implement before the actual logic of the robot can even be started.
//!
//! This file is responsible for:
//!
//! (1) Handling custom initialization for timer 1 (See the explanation of timer 1 above `TIMER1_LAPS`)
//! (2) Defines the `Instant` and `Duration` types
//! (3) Defines the software interrupt for timer 1 (See the explanation of timer 1 above `TIMER1_LAPS`)

use core::cell::Cell;

use arduino_hal::{
    avr_device::{self, interrupt},
    pac::{exint, tc1},
};
use avr_device::{generic::Periph, interrupt::Mutex};
use ufmt::uDisplay;

/// The Arduino has three timers: 0, 1, and 2
///
/// They have different capabilities.
/// The code uses Timer 1 on the Arduino for two things:
///
/// (1) A very precise clock for which the inner logic loop can track time.
/// (2) A very precise PWM signal for controlling the servo
///
/// Basically the Arduino UNO runs at 16 MHz.
/// at every n clock beats, (n is called the *gearing*) the timer ticks by 1
/// at every M clock ticks, the clock resets (one full *lap*)
///
/// Timer1 may have gearing values of 1, 8, 64, 256, or 1024
/// Timer1 may have lap sizes of anything from 1-65k ticks
///
/// Every time the clock rolls over, we can tell the Arduino to stop everything,
/// and immediately call a function we define. This is called an interrupt.
///
/// Within this interrupt function, we can increase the number stored within `TIMER1_LAPS`
/// which allows us to track the exact number of laps made by timer 1 since startup.
///
/// The interrupt function is at the bottom of this file, named `TIMER1_OVF`
static TIMER1_LAPS: Mutex<Cell<u32>> = Mutex::new(Cell::new(0));

const fn timer_tick_length_us(gearing: u16) -> f64 {
    // 16 Mhz (16 million clock beats per second) is
    // equivalent to 16 clock beats per microsecond
    let clock_beats_per_micro_second = 16.0;
    #[allow(clippy::float_arithmetic)]
    let micro_seconds_per_clock_beat = 1.0 / clock_beats_per_micro_second; // us

    #[allow(clippy::float_arithmetic)]
    let micro_seconds_per_timer_tick = micro_seconds_per_clock_beat * gearing as f64;

    micro_seconds_per_timer_tick
}

/// the first tick will be 0 and the last tick will be 39,999
/// and then the lap will restart
///
/// We pick this because it perfectly gives a lap length of 20ms,
/// which is needed for the PWM we send to the servo
const TIMER1_TICKS_PER_LAP: u16 = 40_000;

const TIMER1_GEARING: u16 = 8;

pub(crate) const TIMER1_TICKS_PER_US: u16 = {
    let tick_us = timer_tick_length_us(TIMER1_GEARING);

    // 0.5 us per tick of timer 1
    #[allow(clippy::float_cmp)]
    {
        assert!(tick_us == 0.5);
    }

    let ticks_per_us = (1.0 / tick_us) as u16;

    // 2 ticks per microsecond
    assert!(ticks_per_us == 2);

    ticks_per_us
};

pub(crate) const TIMER1_LAP_LENGTH_US: u16 = {
    let tick_us = timer_tick_length_us(TIMER1_GEARING);

    let lap_us = (tick_us * TIMER1_TICKS_PER_LAP as f64) as u16;

    // 20,000 us or 20 ms per lap of timer 1
    assert!(lap_us == 20_000);

    // 50 laps per second
    assert!((1.0 / (lap_us as f64 / 1_000_000.0)) as u16 == 50);

    lap_us
};

// Type aliases so we don't have to write the full types
pub(crate) type TC1 = Periph<tc1::RegisterBlock, 54>;
pub(crate) type EXINT = Periph<exint::RegisterBlock, 59>;

/// This sets up timer1 and all the various interrupts
pub(crate) fn init_timer1(tc1: &TC1, exint: EXINT) {
    // Note: `write` sets certain bits, and sets the ones you didn't name to their defaults
    // `modify` sets certain bits, and leaves the other ones at the value they were already at

    // ICR1 means "Input Capture Register 1"
    //
    // It's a 16-bit value
    //
    // The name is weird. Normally it records the exact stopwatch time at certain events (see
    // "ICIE1" which I talk about later)
    //
    // But in this mode we're using it to record the maximum tick value before a lap reset
    tc1.icr1().write(|w| w.set(TIMER1_TICKS_PER_LAP - 1));

    // TCCR1A means "Timer/Counter Control Register 1A" and is a byte that configures aspects of
    // timer 1
    //
    // WGM means "Waveform Generation Mode"
    //
    // There are two WGM bits in TCCR1A and two WGM bits in TCCR1B
    //
    // TCCR1B holds the MSB and when the two sets of bits are concatenated they give a 4 bit mode
    // number
    //
    // We want mode 14, which allows us to have Fast PWM, with the ICR1 register setting the ticks
    // per lap
    //
    // com1a is another pair of bits in TCCR1A and means "Compare Output Mode, channel A" and
    // controls how the timer affects "channel A" which is pin 9 for timer 1
    //
    // "match clear" corresponds to 10 and means pin 9 will be high at the start of the lap, and
    // then when the timer reaches a certain "duty" number, the pinn will switch to low.
    //
    // the "duty" number is any number 0-max ticks per lap
    //
    // If the duty number was set to 16k, that means pin 9 will be high for 25% of its lap.
    tc1.tccr1a()
        .write(|w| w.wgm1().set(0b10).com1a().match_clear());

    // Timer/Counter Control Register 1B is a second byte that configures aspects of timer 1
    //
    // We set 0b11 here to complete the 1110 in WGM (mode 14)
    //
    // cs1 means "Clock Select 1" and is composed of 3 bits. It controls the gearing mode of
    // timer 1 (gearing is explained in `timer_tick_length_us`).
    //
    // prescale_8 corresponds to 010 and is a gearing of 8.
    //
    // also when we choose a gearing that instantly starts the timer.
    tc1.tccr1b()
        .write(|w| w.wgm1().set(0b11).cs1().prescale_8());

    // TIMSK1 means "Timer Interrupt MaSK 1"
    //
    // It is a full byte with 8 bit flags (although a few are unused)
    //
    // It controls what kinds of interrupts you want to be active
    //
    // Bit 0 (TOIE1) will call the TIMER1_OVF interrupt handler when the lap completes
    // Bit 1 (OCIE1A) will call the TIMER1_COMPA interrupt handler when the lap tick counter reaches pin
    // 9's duty number
    // Bit 2 (OCIE1B) will call the TIMER1_COMPB interrupt handler when the lap tick counter reaches pin
    // 10's duty number
    // Bit 4 (ICIE1) will call the TIMER1_CAPT interrupt handler when the voltage changes in pin 8.
    // It does this in a special way such that the *exact* tick counter is copied with zero delay.
    //
    // We use the TIMER1_OVF interrupt handler in this project, so we need to enable TOIE1
    tc1.timsk1().write(|w| w.toie1().bit(true));

    // EXINT means "EXternal INTerrupt"
    //
    // it's a section of registers that controls interrupts
    //
    // EICRA means "External Interrupt Control Register A"
    // Note there is no register B
    //
    // It controls what kind of change in the voltage of pin 2 should call the INT0 interrupt
    // handler (isc0 bits, which means "Interrupt Sense Control 0"),
    //
    // and what kind of change in the voltage of pin 3 should call the INT1 interrupt
    // handler (isc1 bits, which means "Interrupt Sense Control 1")
    //
    // 00 => interrupt constantly while the pin is low
    // 01 => interrupt for any change in the pin (this is what we want)
    // 10 => interupt when the pin is falling
    // 11 => interrupt when the pin rises
    //
    // We use modify because we leave isc1 as it is
    exint.eicra().modify(|_, w| w.isc0().set(0b01));

    // EIMSK means "External Interrupt MaSK" and is the same concept as TIMSK1
    //
    // Bit 0 (INT0) will call the INT0 interrupt handler when ISC0 in EICRA determines an interrupt
    // is needed
    // Bit 1 (INT1) will call the INT1 interrupt handler when ISC1 in EICRA determines an interrupt
    // is needed
    //
    // All other pins are unused
    exint.eimsk().modify(|_, w| w.int0().bit(true));

    // This is the master switch for all interrupts. It's the last step
    unsafe {
        interrupt::enable();
    }
}

pub(crate) fn set_pin_d9_duty(tc1: &Periph<tc1::RegisterBlock, 54>, duty: u16) {
    // OCR1A means "Output Compare Register 1A" and controls the "duty" number for channel A of
    // Timer 1 (pin d9)
    tc1.ocr1a().write(|w| w.set(duty));
}

/// A type for taking snapshots of time.
///
/// This utilizes timer 1 to get the exact number of microseconds since the Arduino started.
///
/// Instants cannot be read or analyzed directly. You can only compare two instants to get a
/// `Duration`
///
/// This is how time is usually done in standard Rust, but here I reimplement the `Instant` and
/// `Duration` types from scratch for an Arduino, since the standard library implementations assume
/// a normal operating system.
///
/// Example:
/// ```rust
/// let start_time = Instant::now();
///
/// // assume 15 seconds has passed...
///
/// let end_time = Instant::now();
///
/// let delta_time: Duration = end_time.duration_since(start_time);
///
/// let microseconds_since_startup = delta_time.micros();
/// let milliseconds_since_startup = delta_time.millis();
/// let seconds_since_startup = delta_time.seconds();
/// ```
#[derive(Clone, Copy)]
pub(crate) struct Instant(u32);

impl Instant {
    pub(crate) const ZERO: Instant = Instant(0);

    pub(crate) fn now() -> Instant {
        // During an interrupt::free, interrupts are paused and can only run after the function ends
        // It means we have exclusive control over the board at the moment.
        interrupt::free(|cs| {
            // the number of times timer1 has reset since the beginning of the program
            let mut timer1_laps = TIMER1_LAPS.borrow(cs).get();

            // in the current lap, how many "ticks" has timer 1 counted.
            // timer0 ticks up to 256 times per lap, timer1 65k times, timer2 256 times.
            // Since we're using timer1, that makes this a 16 bit number.
            //
            // All the timer 1 variables are at the TC1::ptr() memory address, and TCNT1 is just
            // one of the variables.
            let timer_counter_1 = unsafe { &*avr_device::atmega328p::TC1::ptr() };
            let current_lap_ticks = timer_counter_1.tcnt1().read().bits();

            // even though we're in an interrupt::free, the timer is still going to count.
            // TIFR1 is a byte that has bit flags related to interrupts that timer1 can start.
            // TOV1 is a bit flag in that byte that represents "the timer has overflown, the TIMER1_OVF
            // interrupt needs to be run"
            //
            // So basically if this variable is true, that means in the small amount of time between
            // the start of Instant::now and here, the timer has overflown (gone from 40k back to 0), and
            // we're in a new lap.
            //
            // This tells us either one of two things has occurred:
            //
            // (a) The current lap ticks was near 40k at the start of Instant::now, and then we took the
            //     timer1_laps number, and then the current lap ticks overflew to 0 (meaning our lap
            //     number is 1 too small) and then we read current_lap_ticks which should now be around
            //     0
            // (b) The current lap ticks was near 40k at the start of Instant::now, and then we took the
            //     timer1_laps number, and then we read current_lap_ticks which should still be around
            //     40k, and then the current lap ticks overflew to 0.
            //
            // In other words, the current lap ticks either restarted before the current_lap_ticks
            // read, or after that read.
            //
            // If it's the second, (option b), then it doesn't matter. But if it's the first (option a)
            // it does matter because the real time is laps = 4, ticks = 0, but we're reading laps = 3
            // ticks = 0
            //
            // So what we do is very simple, if this flag is true (the timer overflow sometime in
            // Instant::now), and the ticks looks pretty small (near 0), then the lap number should be
            // increased by one.
            let timer_overflow_occurred = timer_counter_1.tifr1().read().tov1().bit();

            // I decided not to check that it's "near 0", but instead to check that it's <50% of a
            // full lap
            if timer_overflow_occurred && current_lap_ticks < TIMER1_TICKS_PER_LAP / 2 {
                timer1_laps += 1;
            }

            // 4 billion microseconds is about 72 minutes. `wrapping_mul` allows Instant::now to wrap
            // around infinitely. We can compare the distance between two infinitely wrapping
            // u32's by using wrapping_sub, which is what `duration_since` does.
            Instant(
                timer1_laps
                    .wrapping_mul(TIMER1_LAP_LENGTH_US as u32)
                    .wrapping_add(current_lap_ticks as u32 / TIMER1_TICKS_PER_US as u32),
            )
        })
    }

    // Since the u32 infinitely wraps at 4 billion (every 72 minutes) this function
    // only works if the two instants are within 72 minutes of each other.
    pub(crate) fn duration_since(self, earlier: Instant) -> Duration {
        Duration(self.0.wrapping_sub(earlier.0))
    }
}

/// See the comment above `Instant`
#[derive(Clone, Copy, PartialEq, Eq, PartialOrd, Ord)]
pub(crate) struct Duration(u32);

impl Duration {
    pub(crate) const ZERO: Duration = Duration(0);

    pub(crate) const fn from_micros(micros: u32) -> Self {
        Self(micros)
    }

    pub(crate) const fn from_millis(millis: u32) -> Self {
        Self(millis * 1_000)
    }

    pub(crate) const fn from_seconds(seconds: u32) -> Self {
        Self(seconds * 1_000_000)
    }

    #[inline(always)]
    pub(crate) const fn micros(self) -> u32 {
        self.0
    }

    #[inline(always)]
    pub(crate) const fn millis(self) -> u32 {
        self.0 / 1000
    }

    #[inline(always)]
    pub(crate) const fn seconds(self) -> u32 {
        self.0 / 1000000
    }
}

// Here I implement math for durations
// So you can do (delta_time_1 + delta_time_2) and get a new Duration as a result

impl core::ops::Add for Duration {
    type Output = Duration;

    fn add(self, rhs: Self) -> Self::Output {
        Duration(self.0 + rhs.0)
    }
}

impl core::ops::Sub for Duration {
    type Output = Duration;

    fn sub(self, rhs: Self) -> Self::Output {
        Duration(self.0 - rhs.0)
    }
}

impl core::ops::Mul for Duration {
    type Output = Duration;

    fn mul(self, rhs: Self) -> Self::Output {
        Duration(self.0 * rhs.0)
    }
}

impl core::ops::Mul<u32> for Duration {
    type Output = Duration;

    fn mul(self, rhs: u32) -> Self::Output {
        Duration(self.0 * rhs)
    }
}

impl core::ops::Div for Duration {
    type Output = Duration;

    fn div(self, rhs: Self) -> Self::Output {
        Duration(self.0 / rhs.0)
    }
}

// This allows me to print durations better

impl uDisplay for Duration {
    fn fmt<W>(&self, formatter: &mut ufmt::Formatter<'_, W>) -> Result<(), W::Error>
    where
        W: arduino_hal::prelude::_ufmt_uWrite + ?Sized,
    {
        self.0.fmt(formatter)?;
        formatter.write_str(" us (")?;
        (self.0 / 1000).fmt(formatter)?;
        formatter.write_str(" ms)")?;

        Ok(())
    }
}

// ATmega328P is the name of the Arduino UNO's chip
//
// `TIMER1_OVF` is the internal code for Timer 1's counter overflowing to 0
//
// We have to count every one of these "laps" so we can know exactly how many laps have occurred
// since the start of the program. This powers Instant::now
#[avr_device::interrupt(atmega328p)]
fn TIMER1_OVF() {
    // During an interrupt::free, interrupts are paused and can only run after the function ends.
    // It means we have exclusive control over the board at the moment.
    interrupt::free(|cs| {
        let timer1_laps = TIMER1_LAPS.borrow(cs);

        timer1_laps.update(|laps| laps + 1);
    })
}
