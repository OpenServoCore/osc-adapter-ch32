//! Bringup: hardware powered + configured -> engine installed -> IRQs hot
//! (driver-pattern sec 9.4 contract). The adapter boots its wire at the
//! fleet's 1M default; the client moves both ends when it wants more.

use osc_adapter_core::pipe::FLUSH_BOUND_US;
use osc_servo_abi::baud::BaudRate;

use crate::hal::{iwdg, pfic, systick, usbhs};
use crate::providers::clocks::Clocks;
use crate::providers::edges::Edges;
use crate::providers::endpoints::Endpoints;
use crate::providers::pins::Pins;
use crate::providers::ring::RxRing;
use crate::providers::tx_wire::TxWire;
use crate::providers::usart_baud::UsartBaud;
use crate::runtime::{Drivers, crash, isr};

pub const BOOT_RATE: BaudRate = BaudRate::B1000000;

/// Watchdog period: 20x the longest bounded main-loop stall (the pipe
/// flush ahead of the bootloader reset). Covers the LSI RC spread and the
/// bringup crystal wait with room, yet a hung adapter is back on the bus
/// in seconds. Started before the crystal wait so bringup itself is
/// covered; the IWDG is off after any reset (RM sec 7.2.1), so the loader's
/// IAP mode is never watchdogged.
const WATCHDOG_PERIOD_US: u32 = 20 * FLUSH_BOUND_US;
const WATCHDOG_PRESCALER: iwdg::Prescaler = iwdg::Prescaler::Div64;
const WATCHDOG_RELOAD: u16 = (WATCHDOG_PERIOD_US as u64 * iwdg::LSI_HZ as u64
    / WATCHDOG_PRESCALER.divisor() as u64
    / 1_000_000
    - 1) as u16;
const _: () = assert!(WATCHDOG_RELOAD <= 0x0FFF);

/// False = the crystal never came ready; the caller owns the retry policy.
/// No USB attempt on an unreferenced PHY: USBHS needs the crystal (HSI's
/// RC accuracy is far outside the high-speed budget).
pub fn bringup() -> bool {
    // First, always: the loader's jump is not a reset; anything it left
    // pended before this line was retired by the trap backstop.
    pfic::scrub_loader_state();
    crash::boot();
    iwdg::start(WATCHDOG_PRESCALER, WATCHDOG_RELOAD);

    let clocks_ok = Clocks::init();
    Pins::init();
    systick::init();
    if !clocks_ok {
        return false;
    }

    UsartBaud::init(BOOT_RATE);
    TxWire::init();
    RxRing::init();
    Edges::arm();

    Endpoints::init();

    // SAFETY: bringup-only, pre-IRQ; sole writer.
    unsafe { Drivers::install(BOOT_RATE) };
    isr::install_irqs();

    // Attach last: by the time the host enumerates, the whole stack is up.
    usbhs::attach();
    true
}
