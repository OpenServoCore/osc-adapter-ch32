//! Vector bodies + IRQ bring-up. Two preemption levels: the USART3 vector at
//! the top, where it marks breaks within a byte-time of their end (the mark is
//! the DMA count at entry, so lateness would misplace it), turns the receiver
//! back on at the end of a span sent with `AfterSend::Release` and hands TX
//! completion down. The DMA1_CH3 vector shares the top level below USART3's
//! priority: it folds the RX ring's count at the half and the end of the ring,
//! whatever the main loop is doing, and holds a break mark back by at most its
//! own body. SysTick and the core software interrupt share the engine level,
//! never preempt each other, and are the only vectors that touch the engine.
//! The main loop holds the engine level off by PFIC threshold
//! (`Drivers::with_bus`), never by masking USART3, so the receiver is on one
//! vector entry after TC whatever the main loop is doing (the 12 us reply gap,
//! protocol sec 6, is the budget). SysTick entry latency bounds CAL ruler-mark
//! jitter. The USB stack stays polled - it has no timing coupling.

use ch32_metapac::USART3;

use crate::hal::{dma, pfic, systick, usart};
use crate::providers::ring::RxRing;
use crate::providers::tx_wire::TxWire;
use crate::runtime::Drivers;

/// Break marking preempts everything else.
const BREAK_LEVEL: u8 = 0x00;
/// The RX ring fold: the top preemption level, so the engine threshold
/// never holds it, and a lower priority than USART3's, which goes first
/// when both are pending (IPRIOR bits 6:5).
const RING_LEVEL: u8 = 0x20;
/// The engine's level: the IPRIOR preemption bit set.
pub(crate) const ENGINE_LEVEL: u8 = 0x80;

/// Unmask the transport IRQs. Called once during bringup, after
/// `Drivers::install`.
pub(crate) fn install_irqs() {
    pfic::enable_preemption();
    pfic::set_priority(pfic::Interrupt::USART3 as usize, BREAK_LEVEL);
    pfic::set_priority(pfic::Interrupt::DMA1_CHANNEL3 as usize, RING_LEVEL);
    pfic::set_priority(pfic::SYSTICK_IRQ, ENGINE_LEVEL);
    pfic::set_priority(pfic::SOFTWARE_IRQ, ENGINE_LEVEL);
    pfic::enable(pfic::Interrupt::USART3);
    pfic::enable(pfic::Interrupt::DMA1_CHANNEL3);
    pfic::enable_core(pfic::SYSTICK_IRQ);
    pfic::enable_core(pfic::SOFTWARE_IRQ);
}

/// USART3 vector - a break detected, or the TX arm drained. Never touches
/// the engine: it preempts engine bodies.
pub fn on_usart3() {
    let s = usart::statr(USART3);
    if s.lbd() {
        RxRing::mark_break();
        usart::clear_lbd(USART3);
    }
    // TCIE gates arbitration: TC idles latched, so a break entry (or a
    // spurious one) must not complete an arm that does not exist. TCIE
    // drops here so the latched TC cannot re-enter before the engine runs,
    // and the receiver comes on here, before the engine level can run.
    if s.tc() && usart::is_tcie(USART3) {
        TxWire::on_tc();
        pfic::pend_software();
    }
}

/// DMA1_CH3 vector - the RX ring reached its half or its end. The flags
/// clear first, so a flag raised during the fold pends the vector again.
pub fn on_dma1_ch3() {
    dma::clear_flags(dma::Channel::CH3);
    RxRing::poll_accumulate();
}

/// Core software interrupt - the TX arm drained (pended by `on_usart3`).
pub fn on_software() {
    // The engine re-arms (TCIE back on) or releases inside.
    // SAFETY: the bus is installed before this vector unmasks. The vector
    // shares the engine level with SysTick, so no concurrent `&mut` exists.
    unsafe { Drivers::bus() }.on_tx_complete();
}

/// SysTick compare - an engine deadline is due (train pacing, rescue
/// hold, pacing gap) or a `pend_systick` late-arm wake. CNTIF is cleared
/// first: a body that returns without re-arming must not re-fire on the
/// stale latch.
pub fn on_systick() {
    systick::clear_match();
    // SAFETY: the bus is installed before this vector unmasks. The vector
    // shares the engine level with the software interrupt, so no concurrent
    // `&mut` exists.
    unsafe { Drivers::bus() }.on_deadline();
}

/// Wires the osc-adapter-ch32 ISR bodies into the vector table via the stock
/// `#[qingke_rt::interrupt]` trampolines.
#[macro_export]
macro_rules! install_isrs {
    () => {
        #[::qingke_rt::interrupt]
        fn USART3() {
            $crate::runtime::isr::on_usart3();
        }

        #[::qingke_rt::interrupt]
        fn DMA1_CHANNEL3() {
            $crate::runtime::isr::on_dma1_ch3();
        }

        #[::qingke_rt::interrupt(core)]
        fn SysTick() {
            $crate::runtime::isr::on_systick();
        }

        #[::qingke_rt::interrupt(core)]
        fn Software() {
            $crate::runtime::isr::on_software();
        }
    };
}
