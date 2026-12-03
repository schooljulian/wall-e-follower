use core::cell::Cell;

use avr_device::interrupt::{self, Mutex};

use crate::time::{Duration, Instant};

// the echo pin (pin 2) interrupt handler sets this to Instant::now
// when the echo pin changes to a value of 1
pub(crate) static ECHO_START_US: Mutex<Cell<Instant>> = Mutex::new(Cell::new(Instant::ZERO));

// the echo pin (pin 2) interrupt handler sets this to Some(Instant::now - ECHO_START_US)
// when the echo pin changes to a value of 0.
//
// The code then takes it as soon as its available, setting it back to a None
pub(crate) static ECHO_LENGTH_US: Mutex<Cell<Option<Duration>>> = Mutex::new(Cell::new(None));

// `INT0` is the internal code for pin 2 changing voltage
//
// We wire pin 2 to the ultrasonic sensor's echo, so this interrupt allows
// us to to record the exact time pin 2 became 1, and the time elapsed when it becomes 0
//
// This matters because the duration that the echo pin is active determines the distance
// measured by the ultrasonic sensor
#[avr_device::interrupt(atmega328p)]
fn INT0() {
    // "port d" holds pins 0-7
    let portd = unsafe { &*avr_device::atmega328p::PORTD::ptr() };

    // PIND is a byte that holds bit flags for the input value of each pin.
    // 0b00000100 selects the value at pin 2.
    // != 0 turns it into a boolean.
    let pin_2_high = portd.pind().read().bits() & 0b00000100 != 0;

    let now = Instant::now();

    // serial_println!("d2 now at {}", if pin_2_high { 1 } else { 0 });

    // During an interrupt::free, interrupts are paused and can only run after the function ends.
    // It means we have exclusive control over the board at the moment.
    interrupt::free(|cs| {
        if pin_2_high {
            // if pin 2 is high, by nature of the interrupt we know pin 2 has just changed from 0

            ECHO_START_US.borrow(cs).set(now);
        } else {
            // if pin 2 is low, by nature of the interrupt we know pin 2 has just changed from 1,
            // and the echo signal has ended

            let start = ECHO_START_US.borrow(cs).get();

            ECHO_LENGTH_US
                .borrow(cs)
                .set(Some(now.duration_since(start)));
        }
    })
}
