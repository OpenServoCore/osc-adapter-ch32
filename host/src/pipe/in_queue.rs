//! The IN queue: response records staged between the link server and the
//! bulk IN packets.

use crate::link::{MAX_RESPONSE, RecordSink};

/// Sized so a whole RX ring of statuses fits.
pub(super) const CAP: usize = 4096;

/// A byte ring of whole records. Records are a byte stream, so a packet
/// boundary may fall anywhere in one.
pub struct InQueue {
    buf: [u8; CAP],
    read: usize,
    len: usize,
    /// The record being built, queued at its commit.
    slot: [u8; MAX_RESPONSE],
}

impl InQueue {
    pub(super) fn new() -> Self {
        Self {
            buf: [0; CAP],
            read: 0,
            len: 0,
            slot: [0; MAX_RESPONSE],
        }
    }

    pub(super) fn free(&self) -> usize {
        CAP - self.len
    }

    pub(super) fn is_empty(&self) -> bool {
        self.len == 0
    }

    pub(super) fn clear(&mut self) {
        self.read = 0;
        self.len = 0;
    }

    /// Dequeues up to `dst.len()` bytes.
    pub(super) fn pop_into(&mut self, dst: &mut [u8]) -> usize {
        let n = dst.len().min(self.len);
        let head = n.min(CAP - self.read);
        tinyslice::copy_from_split(
            &mut dst[..n],
            &self.buf[self.read..self.read + head],
            &self.buf[..n - head],
        );
        self.read = (self.read + n) % CAP;
        self.len -= n;
        n
    }
}

impl RecordSink for InQueue {
    /// A slot only while a whole response fits, so no record is dropped.
    fn slot(&mut self) -> Option<&mut [u8]> {
        (self.free() >= MAX_RESPONSE).then_some(&mut self.slot[..])
    }

    // Out of line: the server commits from every response site, and an
    // inlined copy repeats at each.
    #[inline(never)]
    fn commit(&mut self, len: usize) {
        let write = (self.read + self.len) % CAP;
        let head = len.min(CAP - write);
        let (wrapped, from_write) = self.buf.split_at_mut(write);
        tinyslice::copy_to_split(
            &mut from_write[..head],
            &mut wrapped[..len - head],
            &self.slot[..len],
        );
        self.len += len;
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
    use std::vec::Vec;

    use super::*;

    fn record(q: &mut InQueue, record: &[u8]) {
        q.slot().expect("room")[..record.len()].copy_from_slice(record);
        q.commit(record.len());
    }

    fn drain(q: &mut InQueue) -> Vec<u8> {
        let mut out = Vec::new();
        let mut pkt = [0u8; 64];
        while !q.is_empty() {
            let n = q.pop_into(&mut pkt);
            out.extend_from_slice(&pkt[..n]);
        }
        out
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
    fn a_record_half_sent_before_a_new_session_never_reaches_it() {
        let mut q = InQueue::new();
        record(&mut q, &[0xAA; 100]);
        let mut pkt = [0u8; 64];
        q.pop_into(&mut pkt);
        q.clear();
        record(&mut q, &[1, 2, 3]);
        assert_eq!(drain(&mut q), [1, 2, 3]);
        assert_eq!(q.free(), CAP);
    }

    #[test]
    fn records_and_pops_wrap_the_ring_in_order() {
        let mut q = InQueue::new();
        let mut big = [0u8; CAP];
        for _ in 0..13 {
            record(&mut q, &[0; MAX_RESPONSE]);
            assert_eq!(q.pop_into(&mut big), MAX_RESPONSE);
        }
        record(&mut q, &[0; CAP - 13 * MAX_RESPONSE - 3]);
        assert_eq!(q.pop_into(&mut big), CAP - 13 * MAX_RESPONSE - 3);
        let rec: Vec<u8> = (1..=200).collect();
        record(&mut q, &rec);
        assert_eq!(q.free(), CAP - 200);
        let mut pkt = [0u8; 2];
        assert_eq!(q.pop_into(&mut pkt), 2);
        assert_eq!(pkt, [1, 2]);
        let mut pkt = [0u8; 2];
        assert_eq!(q.pop_into(&mut pkt), 2, "a pop across the wrap");
        assert_eq!(pkt, [3, 4]);
        assert_eq!(drain(&mut q), rec[4..]);
    }
}
