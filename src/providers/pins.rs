//! System provider: the WCH-LinkE R0-1v3 pin map. One board, so the values
//! live here with their rules rather than behind a wiring schema.
//!
//! PIN RULES (all datasheet- or bench-pinned):
//! - PA13/PA14 (SWD) are NEVER configured - the stock-probe one-clip
//!   attach depends on it.
//! - PB6/PB7 belong to the USBHS PHY; no GPIO config touches them.
//! - PA5 = 3V3 header rail enable, ACTIVE LOW (CH217K U4), driven low at
//!   boot so the DUT side has power. PA5 shares package pin 2 with PA1
//!   (double bond): PA1 stays an input.
//! - PB12 = 5V rail enable, ACTIVE LOW (CH217K U3), driven low at boot -
//!   both rails default ON so a bare adapter powers its bus; `RAILS.boot`
//!   must match.
//! - PB2 = unbonded die pad (datasheet Note 5): input pull-down to stop
//!   input-buffer leakage.
//! - PC9 = blue LED, active low. PA8 is its package-pin-12 twin (double
//!   bond, one output max): PA8 stays an input.
//! - PC7 = IAP button, input (board 10k pull-up); read-only for us, the
//!   loader's own cold-boot sampler is the brick-recovery path.
//! - PB10 (USART3 TX) and PB11 (USART3 RX) are both tied to DATA by the
//!   bus pigtail: the bus is full duplex, always. The receiver, the break
//!   detector and the own-TX mute (RE off while claimed) all rely on PB11
//!   hearing the wire, so a front end without that tie is not supported.
//! - PB10: AF open-drain from bringup on, after the USART is enabled. AF
//!   modes have no internal pull, so the bus pull-up at the adapter end
//!   (680 ohm to 3V3) is required: nothing here drives a
//!   rising edge. The rescue pulse is a GPIO open-drain low.
//! - PB11: input pull-up, so an unplugged pigtail idles RX at mark instead
//!   of floating into false breaks.

use ch32_metapac::{GPIOA, GPIOB, GPIOC};

use osc_adapter_core::server::Rails;
use osc_adapter_core::traits::Level;

use crate::hal::gpio::{self, PinMode};
use crate::providers::digital_out::DigitalOut;

pub const BUS_PIN: usize = 10; // PB10
const BUS_RX_PIN: usize = 11; // PB11

pub struct Pins;

impl Pins {
    pub fn init() {
        // Rails first: LOW = on, before anything else so the DUTs boot.
        gpio::set_level(GPIOA, 5, false);
        gpio::configure(GPIOA, 5, PinMode::OUTPUT_2MHZ);
        gpio::set_level(GPIOB, 12, false);
        gpio::configure(GPIOB, 12, PinMode::OUTPUT_2MHZ);

        gpio::set_level(GPIOB, BUS_PIN, true); // pull-up select until bus_attach
        gpio::configure(GPIOB, BUS_PIN, PinMode::INPUT_PULL);
        gpio::set_level(GPIOB, BUS_RX_PIN, true); // pull-up select
        gpio::configure(GPIOB, BUS_RX_PIN, PinMode::INPUT_PULL);
        gpio::set_level(GPIOB, 2, false); // pull-down select
        gpio::configure(GPIOB, 2, PinMode::INPUT_PULL);

        gpio::set_level(GPIOC, 9, true); // LED off (active low)
        gpio::configure(GPIOC, 9, PinMode::OUTPUT_2MHZ);
    }
}

/// PC9, the blue LED, lit at [`LED_ON`].
pub const fn led() -> DigitalOut {
    DigitalOut::new(GPIOC, 9)
}

pub const LED_ON: Level = Level::Low;

/// PA5, the DUT 3V3 rail (CH217K U4 EN, bench-measured), on at [`RAIL_ON`].
pub const fn rail_3v3() -> DigitalOut {
    DigitalOut::new(GPIOA, 5)
}

/// PB12, the 5V header rail (CH217K U3 EN), on at [`RAIL_ON`]. Bench-verified
/// by fleet power-cycle: off = ping timeout, on = ping complete.
pub const fn rail_5v() -> DigitalOut {
    DigitalOut::new(GPIOB, 12)
}

/// Both rail enables are active low.
pub const RAIL_ON: Level = Level::Low;

/// The board's rails for the protocol server: 3V3 and 5V, both turned on by
/// [`Pins::init`].
pub const RAILS: Rails = Rails {
    present: 0b11,
    boot: 0b11,
};
