//! Driver registry - one cell, one accessor: the `BusController` engine
//! instance. The protocol server, the pipe and the LED are main-loop locals
//! in `runtime::run` (nothing else reaches them); only the bus is shared
//! between the transport ISRs and the main loop.

use core::cell::SyncUnsafeCell;

use osc_bus_controller::engine::BusController;
use osc_bus_controller::traits::Providers;
use osc_servo_abi::baud::BaudRate;

use crate::hal::pfic;
use crate::providers::deadline::Deadline;
use crate::providers::frame_store::FrameStore;
use crate::providers::ring::RxRing;
use crate::providers::tx_wire::TxWire;
use crate::providers::usart_baud::UsartBaud;

/// Bundle of the chip-side providers the engine consumes (driver-pattern
/// sec 5.4).
pub struct LinkEProviders;

impl Providers for LinkEProviders {
    type Ring = RxRing;
    type Deadline = Deadline;
    type Tx = TxWire;
    type Baud = UsartBaud;
    type Store = FrameStore;
}

#[cfg(feature = "instrument")]
impl osc_bus_controller::traits::InstrumentProviders for LinkEProviders {
    type Edges = crate::providers::edges::Edges;
}

pub type Bus = BusController<LinkEProviders>;

/// All `&mut` access to the engine is serialized: only the SysTick and
/// software-interrupt vectors reach in, at one PFIC level (never preempt
/// each other), and the main loop only inside [`Drivers::with_bus`], which
/// holds that level off. The USART3 and DMA1_CH3 vectors above it never
/// touch the engine. This wrapper asserts that discipline so the cell can
/// live in a `static`.
struct BusCell(SyncUnsafeCell<Option<Bus>>);
// SAFETY: see `BusCell` doc - access is serialized by PFIC level + threshold.
unsafe impl Sync for BusCell {}

static BUS: BusCell = BusCell(SyncUnsafeCell::new(None));

pub struct Drivers;

impl Drivers {
    /// Installs the bus engine.
    ///
    /// # Safety
    ///
    /// The caller is bringup, before any IRQ unmasks, and calls this
    /// exactly once, after USART3 and the CH3 ring are live. The engine
    /// assumes a receiving wire from its first poll.
    pub unsafe fn install(boot_rate: BaudRate) {
        // SAFETY: bringup runs before any IRQ unmasks, so nothing else
        // holds the cell.
        let bus = unsafe { &mut *BUS.0.get() };
        debug_assert!(bus.is_none(), "Drivers: bus already installed");
        *bus = Some(BusController::new(
            RxRing, Deadline, TxWire, UsartBaud, FrameStore, boot_rate,
        ));
    }

    /// Returns the installed bus engine.
    ///
    /// # Safety
    ///
    /// The bus is installed (bringup does it before any IRQ unmasks). The
    /// caller is an engine-level vector or `with_bus`, so no other `&mut`
    /// to the bus is live (see `BusCell`).
    #[inline(always)]
    pub unsafe fn bus() -> &'static mut Bus {
        // SAFETY: the caller is an engine-level vector or `with_bus` (see
        // `BusCell`), so this is the only live `&mut`.
        let cell = unsafe { &mut *BUS.0.get() };
        debug_assert!(cell.is_some(), "Drivers::bus() before install");
        // SAFETY: bringup ensures Some before any IRQ fires.
        unsafe { cell.as_mut().unwrap_unchecked() }
    }

    /// Main-loop access to the engine: the engine-level vectors are held
    /// off by PFIC threshold for `f`, the USART3 break marks keep landing.
    #[inline(always)]
    pub fn with_bus<R>(f: impl FnOnce(&mut Bus) -> R) -> R {
        pfic::set_threshold(crate::runtime::isr::ENGINE_LEVEL);
        // SAFETY: the engine-level vectors are masked until the threshold
        // drops; the main loop never nests `with_bus`.
        let r = f(unsafe { Self::bus() });
        pfic::set_threshold(0);
        r
    }
}
