//! The request buffer: the controller writes each bulk OUT packet into it,
//! and the link server parses the requests where they were written. A
//! request that a packet ends inside stays in place, and the next packet is
//! written right behind it, so the request is whole without a copy.

use super::control::BULK_MPS_HS;
use crate::link::MAX_REQUEST;

/// Bytes of request buffer the [`Endpoints`](crate::traits::Endpoints)
/// provider owns.
pub const REQUEST_BUFFER_LEN: usize = 2048;

const CAP: usize = REQUEST_BUFFER_LEN;

// The start of a request (shorter than a whole one), the word pad ahead of
// it and one high-speed packet fit from the base.
const _: () = assert!(MAX_REQUEST - 1 + 3 + BULK_MPS_HS <= CAP);

/// Where the requests stand in the request buffer. The bytes in use are
/// `parsed..tail`. The endpoint accepts a packet only once the server has
/// taken every whole request, so at that moment the bytes in use are the
/// start of one request at most.
pub(super) struct OutBuffer {
    /// First byte the server has not taken.
    parsed: usize,
    /// End of the bytes received. The next packet is written here, and it is
    /// a multiple of 4 whenever the endpoint may accept (RM sec 22.2.2.6).
    tail: usize,
    /// A packet was written and the server has not yet taken every whole
    /// request behind `parsed`.
    pending: bool,
}

impl OutBuffer {
    pub(super) const fn new() -> Self {
        Self {
            parsed: 0,
            tail: 0,
            pending: false,
        }
    }

    /// Forgets every byte. The endpoint then accepts at the base.
    pub(super) fn clear(&mut self) {
        *self = Self::new();
    }

    pub(super) fn pending(&self) -> bool {
        self.pending
    }

    /// The bytes the server has not taken.
    pub(super) fn unparsed(&self) -> core::ops::Range<usize> {
        self.parsed..self.tail
    }

    pub(super) fn take(&mut self, n: usize) {
        debug_assert!(n <= self.tail - self.parsed);
        self.parsed += n;
    }

    pub(super) fn drained(&self) -> bool {
        self.parsed == self.tail
    }

    /// A packet of `len` bytes was written at `tail`. Returns where the
    /// parked endpoint points meanwhile: room for one packet of `mps` bytes
    /// that holds no byte in use, so a packet the endpoint refuses changes
    /// nothing even if the controller writes it.
    pub(super) fn on_packet(&mut self, len: usize, mps: usize) -> usize {
        self.tail += len;
        self.pending = true;
        let next = self.tail.next_multiple_of(4);
        if next + mps <= CAP {
            return next;
        }
        // In use is one request start and one packet, both behind `next`.
        debug_assert!(self.parsed >= mps, "the base holds bytes in use");
        0
    }

    /// Readies the buffer for the next packet once the server has taken
    /// every whole request, and returns where that packet is written. The
    /// start of a request left in `buf` ends on a word so the packet
    /// continues it, and moves to the base when less than a packet of room
    /// is left behind it.
    pub(super) fn settle(&mut self, buf: &mut [u8], mps: usize) -> usize {
        self.pending = false;
        if self.parsed == self.tail {
            self.parsed = 0;
            self.tail = 0;
            return 0;
        }
        let len = self.tail - self.parsed;
        let pad = self.tail.next_multiple_of(4) - self.tail;
        let start = if self.tail + pad + mps <= CAP {
            self.parsed + pad
        } else {
            len.next_multiple_of(4) - len
        };
        if start != self.parsed {
            buf.copy_within(self.parsed..self.tail, start);
            self.parsed = start;
            self.tail = start + len;
        }
        self.tail
    }
}

#[cfg(test)]
mod tests {
    use std::vec;

    use super::*;

    #[test]
    fn a_packet_that_ends_on_a_request_returns_to_the_base() {
        let mut b = OutBuffer::new();
        let mut buf = vec![0; CAP];
        assert_eq!(b.on_packet(37, 512), 40);
        b.take(37);
        assert_eq!(b.settle(&mut buf, 512), 0);
    }

    #[test]
    fn a_full_packet_continues_a_request_in_place() {
        let mut b = OutBuffer::new();
        let mut buf = vec![0; CAP];
        b.on_packet(64, 64);
        b.take(50);
        assert_eq!(b.settle(&mut buf, 64), 64, "no byte moved");
        assert_eq!(b.unparsed(), 50..64);
    }

    #[test]
    fn a_short_packet_moves_the_request_start_up_to_a_word() {
        let mut b = OutBuffer::new();
        let mut buf = vec![0; CAP];
        buf[..7].copy_from_slice(&[1, 2, 3, 4, 5, 6, 7]);
        b.on_packet(7, 512);
        b.take(2);
        assert_eq!(b.settle(&mut buf, 512), 8);
        assert_eq!(b.unparsed(), 3..8);
        assert_eq!(buf[3..8], [3, 4, 5, 6, 7]);
    }

    #[test]
    fn a_request_start_with_no_packet_of_room_behind_it_moves_to_the_base() {
        for mps in [64, 512] {
            let mut b = OutBuffer::new();
            let mut buf = vec![0; CAP];
            for _ in 0..CAP / mps - 1 {
                b.on_packet(mps, mps);
                b.take(mps - 1);
                b.settle(&mut buf, mps);
                b.take(1);
            }
            assert_eq!(b.tail, CAP - mps);
            buf[CAP - 5..].copy_from_slice(&[9, 8, 7, 6, 5]);
            assert_eq!(b.on_packet(mps, mps), 0, "parked at the base");
            b.take(mps - 5);
            assert_eq!(b.settle(&mut buf, mps), 8);
            assert_eq!(buf[3..8], [9, 8, 7, 6, 5], "mps {mps}");
        }
    }
}
