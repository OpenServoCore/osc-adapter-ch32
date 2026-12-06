//! Digital-output provider: binds `DigitalOut` to one GPIO pin.

use ch32_metapac::gpio::Gpio;
use osc_adapter_core::traits::{self, Level};

use crate::hal::gpio;

/// Output bound to one pin. Construction writes nothing: `Pins::init` sets
/// every pin's mode and boot level, rails first, so `set` is one ODR write.
pub struct DigitalOut {
    port: Gpio,
    pin: usize,
}

impl DigitalOut {
    pub const fn new(port: Gpio, pin: usize) -> Self {
        Self { port, pin }
    }
}

impl traits::DigitalOut for DigitalOut {
    #[inline(always)]
    fn set(&mut self, level: Level) {
        gpio::set_level(self.port, self.pin, level == Level::High);
    }
}
