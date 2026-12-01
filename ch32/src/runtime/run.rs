//! The main loop: USB pump -> pipe bytes into the link server -> engine
//! events out as records -> USB IN. The transport ISRs run underneath;
//! every main-loop touch of the bus sits inside `Drivers::with_bus`.

use osc_adapter_link::record::{
    FEATURE_ADAPTER_IAP, FEATURE_RAILS, FEATURE_TINYBOOT, PHASE_ADAPTER_REQ, PHASE_PIPE,
    PHASE_PUMP, PHASE_USB_POLL, PHASE_USB_TX,
};
use osc_host::link::{AdapterRequest, LinkServer, RecordSink};
use osc_host::pipe::{Identity, Pipe};
use osc_host::traits::{DigitalOut as _, Level, tick_reached};

use crate::hal::{iwdg, pfic, systick};
use crate::providers::digital_out::DigitalOut;
use crate::providers::edges::Edges;
use crate::providers::endpoints::Endpoints;
use crate::providers::loader::Loader;
use crate::providers::pins::{self, LED_ON, RAIL_ON};
use crate::providers::ring::RxRing;
use crate::runtime::{Drivers, crash, init};

/// Outbound record staging between the sans-io server and USB IN packets.
/// Sized so a whole RX ring of statuses fits; the pump gate below keeps
/// `record` from ever hitting a full queue (a reliable pipe must not drop).
const TXQ_CAP: usize = 4096;

/// Free space required before letting the server produce more records:
/// bounds one `pump`/`on_pipe` call's worst-case output.
const PUMP_HEADROOM: usize = 2048;

/// Pipe flush bound before the bootloader reset: a host that stops reading
/// after requesting the bootloader forfeits its DONE. The longest bounded
/// stall on the main loop; the watchdog period derives from it.
pub(crate) const FLUSH_BOUND_US: u32 = 100_000;

/// LED pulse stretch per pipe-activity event: long enough to see, short
/// enough that a busy pipe reads as flicker. Dark at idle.
const LED_PULSE_US: u32 = 30_000;

struct TxQueue {
    buf: [u8; TXQ_CAP],
    read: usize,
    len: usize,
}

impl TxQueue {
    fn new() -> Self {
        Self {
            buf: [0; TXQ_CAP],
            read: 0,
            len: 0,
        }
    }

    fn free(&self) -> usize {
        TXQ_CAP - self.len
    }

    fn is_empty(&self) -> bool {
        self.len == 0
    }

    fn clear(&mut self) {
        self.read = 0;
        self.len = 0;
    }

    /// Dequeue up to `dst.len()` bytes (records are a byte stream; USB
    /// packet boundaries carry no meaning).
    fn pop_into(&mut self, dst: &mut [u8]) -> usize {
        let n = dst.len().min(self.len);
        let head = n.min(TXQ_CAP - self.read);
        tinyslice::copy_from_split(
            &mut dst[..n],
            &self.buf[self.read..self.read + head],
            &self.buf[..n - head],
        );
        self.read = (self.read + n) % TXQ_CAP;
        self.len -= n;
        n
    }
}

impl RecordSink for TxQueue {
    // Out of line: the server records from every response site, and an
    // inlined copy repeats at each (about 1.8 KB of text).
    #[inline(never)]
    fn record(&mut self, record: &[u8]) {
        // SAFETY-net, not flow control: the PUMP_HEADROOM gate makes a
        // full queue unreachable; a breach would corrupt record framing,
        // so the whole record drops instead (and asserts in dev builds).
        debug_assert!(record.len() <= self.free(), "txq overrun");
        if record.len() > self.free() {
            return;
        }
        let write = (self.read + self.len) % TXQ_CAP;
        let head = record.len().min(TXQ_CAP - write);
        let (wrapped, from_write) = self.buf.split_at_mut(write);
        tinyslice::copy_to_split(
            &mut from_write[..head],
            &mut wrapped[..record.len() - head],
            record,
        );
        self.len += record.len();
    }
}

/// Bring the adapter up and serve forever.
pub fn run() -> ! {
    let mut led = pins::led();
    let mut rail_3v3 = pins::rail_3v3();
    let mut rail_5v = pins::rail_5v();

    if !init::bringup() {
        crash::note_hse_fail();
        fail_blink(&mut led);
    }

    let identity = Identity {
        product: "osc-adapter-wchlinke",
        uid: Endpoints::uid(),
    };
    let mut usb = Pipe::new(Endpoints, &identity);
    let mut server = LinkServer::new(FEATURE_RAILS | FEATURE_ADAPTER_IAP | FEATURE_TINYBOOT);
    server.set_diag(crash::diag());
    let mut txq = TxQueue::new();
    let mut zlp_owed = false;
    // Latched out once reached: a bare tick comparison would re-fire every
    // half wrap (~119 s) of the tick domain and strobe the idle LED.
    let mut led_until: Option<u32> = None;

    loop {
        iwdg::kick();
        crash::phase(PHASE_USB_POLL);
        usb.poll();
        // Queued bytes belong to a host that is gone; a partly sent record
        // would lead the new session's stream with a hole.
        if usb.take_new_session() {
            txq.clear();
            zlp_owed = false;
            Drivers::with_bus(|bus| server.reset_session(bus));
        }
        // Keep the edge-capture and RX-ring lap accounting honest (main-loop
        // cadence is their sampling clock; the pump gate below may keep the
        // engine off the ring for many passes).
        Edges::poll_accumulate();
        RxRing::poll_accumulate();

        // Inbound pipe bytes -> server -> engine. Held NAK-parked until
        // the queue can absorb the worst-case reply burst.
        if txq.free() >= PUMP_HEADROOM
            && let Some(bytes) = usb.rx()
        {
            crash::phase(PHASE_PIPE);
            server.set_uptime_ticks(systick::ticks64());
            Drivers::with_bus(|bus| server.on_pipe(bytes, bus, &mut txq));
            usb.rx_consume();
            led_until = Some(systick::ticks().wrapping_add(LED_PULSE_US * systick::TICKS_PER_US));
        }

        match server.take_adapter_request() {
            Some(AdapterRequest::EnterBootloader) => {
                crash::phase(PHASE_ADAPTER_REQ);
                flush_pipe(&mut usb, &mut txq, zlp_owed);
                Loader::enter();
            }
            Some(AdapterRequest::SetRails { v3v3, v5 }) => {
                rail_3v3.set(level(v3v3, RAIL_ON));
                rail_5v.set(level(v5, RAIL_ON));
            }
            None => {}
        }

        // Engine events -> records, same headroom gate.
        if txq.free() >= PUMP_HEADROOM {
            crash::phase(PHASE_PUMP);
            Drivers::with_bus(|bus| server.pump(bus, &mut txq));
        }

        if usb.tx_ready() && (!txq.is_empty() || zlp_owed) {
            crash::phase(PHASE_USB_TX);
            zlp_owed = send_packet(&mut usb, &mut txq);
            led_until = Some(systick::ticks().wrapping_add(LED_PULSE_US * systick::TICKS_PER_US));
        }

        if let Some(until) = led_until
            && tick_reached(systick::ticks(), until)
        {
            led_until = None;
        }
        led.set(level(led_until.is_some(), LED_ON));
    }
}

/// Returns the level that drives an output active at `active` to `on`.
fn level(on: bool, active: Level) -> Level {
    if on { active } else { active.inverted() }
}

/// One IN packet off the queue; returns whether the burst still owes a
/// zero-length packet.
fn send_packet(usb: &mut Pipe<Endpoints>, txq: &mut TxQueue) -> bool {
    let mut pkt = [0u8; 512];
    let mps = usb.mps().min(pkt.len());
    let n = txq.pop_into(&mut pkt[..mps]);
    usb.tx(&pkt[..n]);
    owes_zlp(n, mps, txq.is_empty())
}

/// Every burst ends in a short packet (link sec 8.1): a host read only
/// completes on one, so a burst that ends on a full packet sits unread
/// until the next record arrives unless a zero-length packet follows.
fn owes_zlp(sent: usize, mps: usize, drained: bool) -> bool {
    sent == mps && drained
}

/// Drain the queued records (the ADAPTER_IAP DONE among them) out the IN
/// endpoint, bounded - then the port is allowed to die.
fn flush_pipe(usb: &mut Pipe<Endpoints>, txq: &mut TxQueue, mut zlp_owed: bool) {
    let start = systick::ticks();
    let bound = FLUSH_BOUND_US.saturating_mul(systick::TICKS_PER_US);
    while systick::ticks().wrapping_sub(start) < bound {
        usb.poll();
        if usb.tx_ready() {
            if txq.is_empty() && !zlp_owed {
                return;
            }
            zlp_owed = send_packet(usb, txq);
        }
    }
}

/// Dead crystal: one triple pulse, then reset and try again: a marginal
/// crystal recovers on its own, and the pattern keeps repeating across
/// resets if it never does (the record counts the attempts). Timing runs
/// off whatever clock the loader left (visibly wrong scale is fine, the
/// pattern is the signal); the watchdog, already running, backstops it.
fn fail_blink(led: &mut DigitalOut) -> ! {
    for _ in 0..3 {
        blink_delay(120_000);
        led.set(LED_ON);
        blink_delay(120_000);
        led.set(LED_ON.inverted());
    }
    blink_delay(800_000);
    pfic::software_reset()
}

fn blink_delay(us: u32) {
    let start = systick::ticks();
    let ticks = us.saturating_mul(systick::TICKS_PER_US);
    while systick::ticks().wrapping_sub(start) < ticks {
        core::hint::spin_loop();
    }
}

#[cfg(test)]
mod tests {
    extern crate std;

    use std::vec::Vec;

    use super::*;

    fn drain(q: &mut TxQueue) -> Vec<u8> {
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
        assert!(owes_zlp(512, 512, true));
        assert!(!owes_zlp(512, 512, false), "the burst goes on");
        assert!(!owes_zlp(511, 512, true), "already short");
        assert!(!owes_zlp(0, 512, true), "the zlp itself");
    }

    #[test]
    fn a_record_half_sent_before_a_new_session_never_reaches_it() {
        let mut q = TxQueue::new();
        q.record(&[0xAA; 100]);
        let mut pkt = [0u8; 64];
        q.pop_into(&mut pkt);
        q.clear();
        q.record(&[1, 2, 3]);
        assert_eq!(drain(&mut q), [1, 2, 3]);
        assert_eq!(q.free(), TXQ_CAP);
    }

    #[test]
    fn records_and_pops_wrap_the_ring_in_order() {
        let mut q = TxQueue::new();
        q.record(&[0; TXQ_CAP - 3]);
        let mut big = [0u8; TXQ_CAP];
        assert_eq!(q.pop_into(&mut big), TXQ_CAP - 3);
        let rec: Vec<u8> = (1..=200).collect();
        q.record(&rec);
        assert_eq!(q.free(), TXQ_CAP - 200);
        let mut pkt = [0u8; 2];
        assert_eq!(q.pop_into(&mut pkt), 2);
        assert_eq!(pkt, [1, 2]);
        let mut pkt = [0u8; 2];
        assert_eq!(q.pop_into(&mut pkt), 2, "a pop across the wrap");
        assert_eq!(pkt, [3, 4]);
        assert_eq!(drain(&mut q), rec[4..]);
    }
}
