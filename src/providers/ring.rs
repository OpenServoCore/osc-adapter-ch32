//! RX ring provider - binds the engine's `RxRing` to DMA1_CH3, the USART3
//! RX byte ring armed once at bringup and read as a running byte count,
//! plus the break marks the USART3 vector publishes. The "never contains
//! own TX" contract is enforced upstream: RE is off for the whole claim
//! window (`tx_wire`), so the RX pin's echo reaches neither DMA nor the
//! break detector.

use core::cell::SyncUnsafeCell;
use core::sync::atomic::{AtomicU32, Ordering};

use ch32_metapac::USART3;
use dma_buffers::ring::{Ring, WriteCount};
use osc_bus_controller::traits;
use osc_protocol::wire;

use crate::hal::{dma, usart};

/// Power of two exceeding the 258 B max frame with polling margin
/// (trait contract) - and past a full ENUM collect burst.
const RING_LEN: usize = 1024;

type Bytes = [u8; RING_LEN];

static RING: SyncUnsafeCell<Bytes> = SyncUnsafeCell::new([0; RING_LEN]);

/// Holds the marks of a whole unread ring of the shortest legal frames, so
/// only junk breaks can lap it before the byte ring laps.
const MARKS_LEN: usize = (RING_LEN / wire::footprint(wire::len_for(0))).next_power_of_two();

type Marks = [u32; MARKS_LEN];

static MARKS: SyncUnsafeCell<Marks> = SyncUnsafeCell::new([0; MARKS_LEN]);
static MARKED: AtomicU32 = AtomicU32::new(0);

/// The running count of bytes the DMA has written into the ring.
static WRITTEN: SyncUnsafeCell<WriteCount<Bytes>> = SyncUnsafeCell::new(WriteCount::new());

/// Production binding to DMA1_CH3 (USART3 RX -> the circular ring).
pub struct RxRing;

impl RxRing {
    /// Arms CH3 once, circular over the ring. Call after `UsartBaud::init`.
    pub fn init() {
        dma::configure(
            dma::Channel::CH3,
            &dma::Config {
                dir: dma::Dir::FROMPERIPHERAL,
                circ: true,
                minc: true,
                // RX outranks the TX arm so an inbound byte's drain is never
                // deferred behind a TX burst (the arbiter preempts per-beat).
                pl: dma::Pl::VERYHIGH,
                size: dma::Size::BITS8,
            },
            usart::data_addr(USART3),
            Self::base_addr(),
            RING_LEN as u16,
        );
        dma::enable(dma::Channel::CH3);
    }

    fn base_addr() -> u32 {
        // SAFETY: address-of a `'static` cell; stable for the whole program
        // and only handed to the DMA controller.
        unsafe { (*RING.get()).as_ptr() as u32 }
    }

    /// Fold DMA progress into the running count. The main loop calls this
    /// every pass, so the count stays exact while under one ring lands
    /// between passes (3.4 ms at 3M) even when nothing walks the ring.
    pub fn poll_accumulate() -> u32 {
        critical_section::with(|_| {
            // SAFETY: every access runs inside this critical section (main
            // loop and the USART3 TC path alike).
            let count = unsafe { &mut *WRITTEN.get() };
            count.update(RING_LEN - dma::remaining(dma::Channel::CH3) as usize)
        })
    }

    /// The break detector fired: the break's `0x00` is the last byte in.
    /// Exact while the caller runs within a byte-time of the break's end
    /// (the USART3 vector preempts every engine body to hold that).
    #[inline(always)]
    pub fn mark_break() {
        let at = Self::poll_accumulate().wrapping_sub(1);
        let n = MARKED.load(Ordering::Relaxed);
        // SAFETY: the USART3 vector is the only writer and never nests in
        // itself; readers hold the slot only until the published count
        // laps it (trait contract).
        unsafe { (*MARKS.get())[n as usize & (MARKS_LEN - 1)] = at };
        MARKED.store(n.wrapping_add(1), Ordering::Release);
    }
}

impl traits::RxRing for RxRing {
    type Bytes = Bytes;
    type Marks = Marks;

    #[inline(always)]
    fn bytes(&self) -> Ring<Bytes> {
        // SAFETY: a `'static` cell that only the DMA writes, and no reference
        // to the ring exists anywhere (the engine only reads through this
        // view). The engine reads bytes below the `written` count only, and
        // the DMA does not reach them again before the reader's overrun
        // check sees the lap.
        unsafe { Ring::from_ptr(RING.get()) }
    }

    #[inline(always)]
    fn written(&self) -> u32 {
        Self::poll_accumulate()
    }

    #[inline(always)]
    fn marks(&self) -> Ring<Marks> {
        // SAFETY: as `bytes`: read in place, the vector writes only slots
        // past the published count, with no reference to the buffer.
        unsafe { Ring::from_ptr(MARKS.get()) }
    }

    #[inline(always)]
    fn marked(&self) -> u32 {
        MARKED.load(Ordering::Acquire)
    }
}
