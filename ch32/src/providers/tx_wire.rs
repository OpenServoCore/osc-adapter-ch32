//! TX-wire provider: the open-drain bus end (PB10 never leaves AF
//! open-drain but for the rescue pulse), the law break, one DMA1_CH2 arm
//! at a time. Arm completion is the USART3 TC (shifter empty), never a CH2
//! flag, so release can never garble in-flight bits.
//!
//! Echo discipline: the RX pin hears own TX (full duplex), so `claim`
//! gates RE off and `release` restores it - the ring and the break marks
//! never see our bytes, our breaks or a rescue pulse, no retire dance
//! needed (with RE off nothing latches, and the receiver resyncs cleanly on
//! an idle wire at re-enable).

use ch32_metapac::{GPIOB, USART3};
use osc_host::traits;

use crate::hal::gpio::{self, PinMode};
use crate::hal::{dma, usart};
use crate::providers::pins::BUS_PIN;

/// Production binding to PB10 drive + USART3 break/TCIE + DMA1_CH2.
pub struct TxWire;

impl TxWire {
    /// Attaches the bus pin. Call only after the USART is enabled
    /// (`UsartBaud::init`).
    pub fn init() {
        bus_attach();
    }
}

impl traits::TxWire for TxWire {
    fn claim(&mut self) {
        usart::set_re(USART3, false);
    }

    fn send_break(&mut self) {
        // Blocks through the stop bit (hal contract): the shifter is empty
        // when the following send() arms, and TCIE stays off across the
        // gap so the latched TC can't read as arm-drained.
        usart::send_break(USART3);
    }

    fn send(&mut self, span: &[u8]) {
        dma::disable(dma::Channel::CH2);
        dma::configure(
            dma::Channel::CH2,
            &dma::Config {
                dir: dma::Dir::FROMMEMORY,
                circ: false,
                minc: true,
                pl: dma::Pl::HIGH,
                size: dma::Size::BITS8,
            },
            usart::data_addr(USART3),
            span.as_ptr() as u32,
            span.len() as u16,
        );
        dma::enable(dma::Channel::CH2);
        // Byte 0 is in DR within a couple of AHB cycles of the enable.
        // Clear the TC that latched while the shifter sat empty, THEN arm
        // the real arm-drained interrupt: the shortest arm holds the
        // shifter >= 10 bit-times, orders past these two writes.
        usart::clear_tc(USART3);
        usart::set_tc_irq(USART3, true);
    }

    fn hold_low(&mut self) {
        bus_hold_low();
    }

    fn release(&mut self) {
        bus_attach();
        usart::set_tc_irq(USART3, false);
        dma::disable(dma::Channel::CH2);
        usart::set_re(USART3, true);
    }
}

/// The bus pin joins the USART for good: AF open-drain (RM sec 18.5), the
/// pull-up at the bus root sets every rising edge. Call only after the
/// USART is enabled: an AF pin follows the USART's TX output, which idles
/// at mark only once UE and TE are set.
#[inline]
fn bus_attach() {
    gpio::set_level(GPIOB, BUS_PIN, true);
    gpio::configure(GPIOB, BUS_PIN, PinMode::AF_OPEN_DRAIN_50MHZ);
}

/// Rescue pulse: the pin leaves the USART and sinks the line directly;
/// [`bus_attach`] ends it.
#[inline]
fn bus_hold_low() {
    gpio::set_level(GPIOB, BUS_PIN, false);
    gpio::configure(GPIOB, BUS_PIN, PinMode::OUTPUT_OD_50MHZ);
}
