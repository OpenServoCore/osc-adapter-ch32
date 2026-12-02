//! GPIO v3 primitives: per-pin mode/cnf writes and level access. Callers
//! name concrete port+pin; the board pin map (and its rules) lives in
//! `providers::pins`.

use ch32_metapac::gpio::Gpio;
use ch32_metapac::gpio::regs::{Bcr, Bshr};
use ch32_metapac::gpio::vals::{Cnf, Mode};

#[derive(Copy, Clone)]
pub struct PinMode {
    mode: Mode,
    cnf: Cnf,
}

impl PinMode {
    /// Pull direction comes from ODR: 1 = up, 0 = down.
    pub const INPUT_PULL: Self = Self {
        mode: Mode::INPUT,
        cnf: Cnf::PULL_IN__AF_PUSH_PULL_OUT,
    };
    pub const OUTPUT_2MHZ: Self = Self {
        mode: Mode::OUTPUT_2MHZ,
        cnf: Cnf::ANALOG_IN__PUSH_PULL_OUT,
    };
    pub const OUTPUT_OD_50MHZ: Self = Self {
        mode: Mode::OUTPUT_50MHZ,
        cnf: Cnf::FLOATING_IN__OPEN_DRAIN_OUT,
    };
    pub const AF_OPEN_DRAIN_50MHZ: Self = Self {
        mode: Mode::OUTPUT_50MHZ,
        cnf: Cnf::AF_OPEN_DRAIN_OUT,
    };
}

pub fn configure(port: Gpio, pin: usize, m: PinMode) {
    if pin < 8 {
        port.cfglr().modify(|w| {
            w.set_mode(pin, m.mode);
            w.set_cnf(pin, m.cnf);
        });
    } else {
        port.cfghr().modify(|w| {
            w.set_mode(pin - 8, m.mode);
            w.set_cnf(pin - 8, m.cnf);
        });
    }
}

/// Sets or clears the pin's OUTDR bit with one store to BSHR or BCR and no
/// read, so a main-loop write and a vector's write to other pins of the
/// port cannot undo each other. In input pull mode the bit picks the pull
/// direction.
#[inline(always)]
pub fn set_level(port: Gpio, pin: usize, high: bool) {
    let bit = 1 << pin;
    if high {
        port.bshr().write_value(Bshr(bit));
    } else {
        port.bcr().write_value(Bcr(bit));
    }
}
