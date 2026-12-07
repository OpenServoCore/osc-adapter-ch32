//! Edge-capture provider - binds the engine's `EdgeCapture` to the TIM2
//! capture rings (DMA1_CH1 falls / DMA1_CH7 rises, armed once by `arm`).
//! Drains are consumer-paced; `poll_accumulate` (main loop) keeps the
//! written totals honest between drains so a full ring lap can never
//! masquerade as fresh data.
//!
//! Access discipline: every method here runs in MAIN-loop context only
//! (the protocol server's dispatch and the run loop) - no ISR touches the
//! capture state, so the plain statics need no synchronization beyond the
//! single-context contract.

use core::cell::SyncUnsafeCell;

use dma_buffers::ring::{Reader, Ring, WriteCount};
use osc_bus_controller::traits::{self, DRAIN_MAX};

use crate::hal::{dma, tim2cap};

/// Entries per ring (2 KB each). Each ring takes one polarity, so at the
/// worst-case sustained edge rate (alternating bits at 3M = one edge per
/// bit, 1.5 per us per ring) a ring holds about 683 us of traffic.
const CAP_LEN: usize = 1024;

type Cap = [u16; CAP_LEN];

static FALLS: SyncUnsafeCell<Cap> = SyncUnsafeCell::new([0; CAP_LEN]);
static RISES: SyncUnsafeCell<Cap> = SyncUnsafeCell::new([0; CAP_LEN]);

struct Side {
    /// Entries ever written, folded from the DMA position.
    count: WriteCount<Cap>,
    /// Entries handed out.
    reader: Reader<Cap>,
}

impl Side {
    const fn new() -> Self {
        Self {
            count: WriteCount::new(),
            reader: Reader::new(0),
        }
    }
}

struct State {
    falls: Side,
    rises: Side,
    overflow: bool,
}

impl State {
    /// Folds the DMA write index of each side, falls then rises, into the
    /// running counts. A side one full ring or more behind sets the sticky
    /// overflow flag: its oldest unread entry is the next one the DMA
    /// overwrites.
    fn accumulate(&mut self, index: [usize; 2]) {
        for (side, index) in [(&mut self.falls, index[0]), (&mut self.rises, index[1])] {
            let written = side.count.update(index);
            if side.reader.unread(written).is_err() {
                self.overflow = true;
            }
        }
    }
}

static STATE: SyncUnsafeCell<State> = SyncUnsafeCell::new(State {
    falls: Side::new(),
    rises: Side::new(),
    overflow: false,
});

/// Production binding to the TIM2 capture rings.
#[derive(Default)]
pub struct Edges;

impl Edges {
    pub const LEN: usize = CAP_LEN;

    pub fn falls_addr() -> u32 {
        // SAFETY: address-of a `'static` cell, handed to the DMA controller.
        unsafe { (*FALLS.get()).as_ptr() as u32 }
    }

    pub fn rises_addr() -> u32 {
        // SAFETY: as above.
        unsafe { (*RISES.get()).as_ptr() as u32 }
    }

    /// Arm the capture rings, bringup-only (pre-IRQ, after DMA clocks).
    pub fn arm() {
        // The instrument's edge stopwatch: TIM2 IC on the bus pin, both
        // polarities into circular rings, armed once here and never re-armed
        // (re-arming mangles captures).
        for (ch, paddr, maddr) in [
            (
                dma::Channel::CH1,
                tim2cap::fall_capture_addr(),
                Edges::falls_addr(),
            ),
            (
                dma::Channel::CH7,
                tim2cap::rise_capture_addr(),
                Edges::rises_addr(),
            ),
        ] {
            dma::configure(
                ch,
                &dma::Config {
                    dir: dma::Dir::FROMPERIPHERAL,
                    circ: true,
                    minc: true,
                    // Below the RX ring, above nothing that matters: capture
                    // beats are sparse (>= 2 bit-times apart per polarity).
                    pl: dma::Pl::MEDIUM,
                    size: dma::Size::BITS16,
                },
                paddr,
                maddr,
                Edges::LEN as u16,
            );
            dma::enable(ch);
        }
        tim2cap::init();
    }

    /// Fold ring progress into the running totals; the main loop calls this
    /// every iteration (no self, no CS: the capture state is main-loop-only
    /// by the module contract, never ISR-shared). Sound while under one
    /// full lap lands between calls (about 683 us at the worst-case edge
    /// rate, see `CAP_LEN`).
    pub fn poll_accumulate() {
        let index =
            [dma::Channel::CH1, dma::Channel::CH7].map(|ch| CAP_LEN - dma::remaining(ch) as usize);
        // SAFETY: main-loop-only access (module contract).
        unsafe { &mut *STATE.get() }.accumulate(index);
    }
}

/// Appends at most `max` unread entries of `side` to `out`, in capture
/// order, and stops early when `out` is full.
fn drain<const N: usize>(
    side: &mut Side,
    ring: Ring<Cap>,
    out: &mut heapless::Vec<u16, N>,
    max: usize,
) {
    let written = side.count.count();
    // Lapped (overflow already flagged): the newest window, in order.
    side.reader.keep_newest(written);
    let len = out.len();
    // SAFETY: a heapless::Vec never holds more than its capacity.
    unsafe { core::hint::assert_unchecked(len <= N) };
    if let Ok(entries) = side.reader.take(ring, written, max.min(N - len)) {
        let n = entries.copy_to_uninit(out.spare_capacity_mut()).len();
        // SAFETY: `copy_to_uninit` initialized the `n` slots past `len`.
        unsafe { out.set_len(len + n) };
    }
}

/// The view of a capture ring.
fn ring(cell: &'static SyncUnsafeCell<Cap>) -> Ring<Cap> {
    // SAFETY: a `'static` cell that only its DMA channel writes, and no
    // reference to it exists. A drain reads entries below the write count
    // only, and an entry the DMA could reach again is one ring behind,
    // which the reader drops first (`keep_newest`). The controller
    // finishes each 16-bit beat whole.
    unsafe { Ring::from_ptr(cell.get()) }
}

impl traits::EdgeCapture for Edges {
    fn drain_falls(&mut self, out: &mut heapless::Vec<u16, DRAIN_MAX>, max: usize) {
        Self::poll_accumulate();
        // SAFETY: main-loop-only access (module contract).
        let s = unsafe { &mut *STATE.get() };
        drain(&mut s.falls, ring(&FALLS), out, max)
    }

    fn drain_rises(&mut self, out: &mut heapless::Vec<u16, DRAIN_MAX>, max: usize) {
        Self::poll_accumulate();
        // SAFETY: as above.
        let s = unsafe { &mut *STATE.get() };
        drain(&mut s.rises, ring(&RISES), out, max)
    }

    fn overflow(&self) -> bool {
        // SAFETY: as above.
        unsafe { &*STATE.get() }.overflow
    }

    fn reset(&mut self) {
        Self::poll_accumulate();
        // SAFETY: as above.
        let s = unsafe { &mut *STATE.get() };
        for side in [&mut s.falls, &mut s.rises] {
            side.reader.set_pos(side.count.count());
        }
        s.overflow = false;
    }
}

#[cfg(test)]
mod tests {
    extern crate std;

    use std::boxed::Box;

    use super::*;

    /// A capture ring that holds its own index at every entry. The test
    /// leaks its storage, because a ring view needs `'static` storage.
    fn numbered() -> Ring<Cap> {
        let cell: &'static SyncUnsafeCell<Cap> =
            Box::leak(Box::new(SyncUnsafeCell::new(core::array::from_fn(|i| {
                i as u16
            }))));
        ring(cell)
    }

    /// A side with `written` entries in and `drained` out.
    fn side(written: u32, drained: u32) -> Side {
        let mut count = WriteCount::new();
        let mut folded = 0;
        while folded < written {
            folded += (written - folded).min(CAP_LEN as u32 - 1);
            count.update(folded as usize);
        }
        Side {
            count,
            reader: Reader::new(drained),
        }
    }

    #[test]
    fn a_drain_across_the_ring_end_keeps_the_order() {
        let ring = numbered();
        let mut side = side(CAP_LEN as u32 + 3, CAP_LEN as u32 - 2);
        let mut out = heapless::Vec::<u16, 8>::new();
        drain(&mut side, ring, &mut out, 4);
        assert_eq!(out, [CAP_LEN as u16 - 2, CAP_LEN as u16 - 1, 0, 1]);
        drain(&mut side, ring, &mut out, 4);
        assert_eq!(out, [CAP_LEN as u16 - 2, CAP_LEN as u16 - 1, 0, 1, 2]);
    }

    #[test]
    fn a_drain_stops_at_the_capacity_and_keeps_the_rest() {
        let ring = numbered();
        let mut side = side(8, 0);
        let mut out = heapless::Vec::<u16, 4>::from_slice(&[9, 9]).unwrap();
        drain(&mut side, ring, &mut out, 4);
        assert_eq!(out, [9, 9, 0, 1]);
        assert_eq!(side.reader.pos(), 2);
    }

    /// Whether the falls side overflows once `writes` entries land undrained,
    /// folded every 1000 entries.
    fn edge_overflow_after(writes: u32) -> bool {
        let mut s = State {
            falls: Side::new(),
            rises: Side::new(),
            overflow: false,
        };
        let mut done = 0;
        while done < writes {
            done += (writes - done).min(1000);
            s.accumulate([done as usize % CAP_LEN, 0]);
        }
        s.overflow
    }

    #[test]
    fn edge_overflow_at_exactly_one_ring() {
        assert!(!edge_overflow_after(1023), "1023 unread is not a lap");
        assert!(
            edge_overflow_after(1024),
            "1024 unread: the oldest entry is the next DMA write"
        );
    }

    #[test]
    fn a_lapped_side_drains_the_newest_entries_but_one_ring() {
        let ring = numbered();
        let mut side = side(CAP_LEN as u32 + 10, 0);
        let mut out = heapless::Vec::<u16, 4>::new();
        drain(&mut side, ring, &mut out, 4);
        assert_eq!(out, [11, 12, 13, 14], "the oldest intact entry first");
    }
}
