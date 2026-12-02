//! The IN queue: response records staged in the IN storage between the
//! link server and the bulk IN packets. The server builds each record in a
//! slot of the storage, and the controller sends each packet straight from
//! it.

use crate::records::{MAX_RESPONSE, RecordSink};

/// Bytes of IN storage the [`Endpoints`](crate::traits::Endpoints)
/// provider owns. Sized so a whole RX ring of statuses fits.
pub const IN_QUEUE_LEN: usize = 4096;

const CAP: usize = IN_QUEUE_LEN;
const SLOT: usize = MAX_RESPONSE;

// Positions are byte counts that wrap. `% CAP` gives the storage offset,
// and stays exact across the counter's wrap because CAP is a power of two.
const _: () = assert!(CAP.is_power_of_two() && SLOT <= CAP);

/// Where the records stand in the IN storage. A record is never split
/// across the end of the storage: a slot that does not fit before the end
/// starts at the base, and the bytes ahead of that wrap end at a mark.
pub(super) struct InQueue {
    /// First byte still in use: the packet in flight, else the first unsent
    /// byte. The controller may read an armed packet until its IN completes.
    head: usize,
    /// First byte not yet armed.
    sent: usize,
    /// End of the committed records.
    tail: usize,
    /// End of the bytes ahead of a wrap, until `sent` passes it.
    mark: Option<usize>,
    /// Start of the slot last handed out.
    slot: usize,
}

impl InQueue {
    pub(super) const fn new() -> Self {
        Self {
            head: 0,
            sent: 0,
            tail: 0,
            mark: None,
            slot: 0,
        }
    }

    /// Forgets every record. Called only with the IN endpoint parked on
    /// NAK, so the controller reads no byte of the storage.
    pub(super) fn clear(&mut self) {
        *self = Self::new();
    }

    pub(super) fn has_unsent(&self) -> bool {
        self.sent != self.tail
    }

    /// Returns true when [`slot`](Self::slot) has room to give.
    pub(super) fn has_slot(&self) -> bool {
        self.next_slot().is_some()
    }

    /// Start of the room for the next record, unless it would reach bytes
    /// still in use.
    fn next_slot(&self) -> Option<usize> {
        let t = self.tail;
        let left = CAP - t % CAP;
        let at = if left >= SLOT {
            t
        } else {
            t.wrapping_add(left)
        };
        (at.wrapping_add(SLOT).wrapping_sub(self.head) <= CAP).then_some(at)
    }

    /// Returns the storage room for the next record, or `None` while that
    /// room would reach bytes still in use.
    fn slot<'a>(&mut self, storage: &'a mut [u8]) -> Option<&'a mut [u8]> {
        let at = self.next_slot()?;
        self.slot = at;
        let p = at % CAP;
        Some(&mut storage[p..p + SLOT])
    }

    /// Queues the first `len` bytes of the last slot.
    fn commit(&mut self, len: usize) {
        debug_assert!(len <= SLOT, "a record past its slot");
        if self.slot != self.tail {
            debug_assert!(self.mark.is_none(), "a second wrap in flight");
            self.mark = Some(self.tail);
            self.pass_mark();
        }
        self.tail = self.slot.wrapping_add(len);
        self.slot = self.tail;
    }

    /// Arms the next packet of at most `mps` bytes: returns its storage
    /// offset, a multiple of `align`, and its length. A packet stops at the
    /// mark, so it may be short with records still queued behind it.
    pub(super) fn take_packet(&mut self, mps: usize, align: usize) -> (usize, usize) {
        let end = self.mark.unwrap_or(self.tail);
        let n = end.wrapping_sub(self.sent).min(mps);
        let at = self.sent % CAP;
        self.sent = self.sent.wrapping_add(n);
        if n < mps && self.sent == self.tail {
            // The next packet starts aligned. Full packets keep that, and a
            // short one drained the queue.
            self.tail = self.tail.next_multiple_of(align);
            self.sent = self.tail;
        }
        self.pass_mark();
        (at, n)
    }

    /// The armed packet went out: its bytes are free.
    pub(super) fn on_sent(&mut self) {
        self.head = self.sent;
        if self.head == self.tail {
            self.clear();
        }
    }

    fn pass_mark(&mut self) {
        if self.mark == Some(self.sent) {
            self.sent = self.sent.wrapping_add(CAP - self.sent % CAP);
            self.mark = None;
        }
    }
}

/// The IN queue as the link server's [`RecordSink`]: slots in the IN
/// storage.
pub struct InSink<'a> {
    pub(super) queue: &'a mut InQueue,
    pub(super) storage: &'a mut [u8],
}

impl RecordSink for InSink<'_> {
    fn slot(&mut self) -> Option<&mut [u8]> {
        self.queue.slot(self.storage)
    }

    fn commit(&mut self, len: usize) {
        self.queue.commit(len);
    }
}

/// Every burst ends in a short packet (link sec 8.1). A host read completes
/// only on one, so a burst that ends on a full packet sits unread until the
/// next record arrives unless a zero-length packet follows.
pub(super) fn owes_zlp(sent: usize, mps: usize, drained: bool) -> bool {
    sent == mps && drained
}

#[cfg(test)]
mod tests {
    use std::vec;
    use std::vec::Vec;

    use super::*;

    const ALIGN: usize = 4;

    struct Q {
        q: InQueue,
        storage: Vec<u8>,
    }

    impl Q {
        fn new() -> Self {
            Self {
                q: InQueue::new(),
                storage: vec![0; CAP],
            }
        }

        fn record(&mut self, bytes: &[u8]) -> bool {
            let Some(slot) = self.q.slot(&mut self.storage) else {
                return false;
            };
            slot[..bytes.len()].copy_from_slice(bytes);
            self.q.commit(bytes.len());
            true
        }

        /// Arms one packet, the host takes it at once.
        fn packet(&mut self, mps: usize) -> Vec<u8> {
            let (at, n) = self.q.take_packet(mps, ALIGN);
            let bytes = self.storage[at..at + n].to_vec();
            self.q.on_sent();
            bytes
        }
    }

    #[test]
    fn only_a_burst_ending_on_a_full_packet_owes_a_zlp() {
        for mps in [64, 512] {
            assert!(owes_zlp(mps, mps, true));
            assert!(!owes_zlp(mps, mps, false), "the burst goes on");
            assert!(!owes_zlp(mps - 1, mps, true), "already short");
            assert!(!owes_zlp(0, mps, true), "the zlp itself");
        }
    }

    #[test]
    fn a_cleared_queue_starts_at_the_base() {
        let mut q = Q::new();
        assert!(q.record(&[0xAA; 100]));
        q.q.take_packet(64, ALIGN);
        q.q.clear();
        assert!(!q.q.has_unsent());
        assert!(q.record(&[1, 2, 3]));
        assert_eq!(q.packet(64), [1, 2, 3]);
    }

    #[test]
    fn a_short_packet_moves_the_write_position_to_a_word() {
        let mut q = Q::new();
        q.record(&[1; 7]);
        let (at, n) = q.q.take_packet(64, ALIGN);
        assert_eq!((at, n), (0, 7));
        q.record(&[2; 5]);
        assert_eq!(q.q.take_packet(64, ALIGN), (8, 5), "one byte skipped");
    }

    #[test]
    fn an_idle_queue_returns_to_the_base() {
        let mut q = Q::new();
        q.record(&[1; 70]);
        q.packet(64);
        q.packet(64);
        assert_eq!(
            q.q.take_packet(64, ALIGN),
            (0, 0),
            "nothing queued, at the base"
        );
    }
}
