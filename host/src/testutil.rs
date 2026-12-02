//! Recording fake providers shared by the engine, link and pipe test suites
//! (the drivers-crate mock spirit: cloneable `Rc` state companions, one
//! clone moved into the engine).

use std::cell::{Cell, RefCell, UnsafeCell};
use std::collections::VecDeque;
use std::rc::Rc;
use std::vec::Vec;

use osc_protocol::buf::FrameBuf;
use osc_protocol::wire::{Id, Inst, ResultCode};
use osc_servo_abi::baud::BaudRate;

use osc_adapter_link::record::HEADER;
use osc_adapter_link::usb::USB_REQ_OPEN_SESSION;

use crate::link::MAX_REQUEST;
use crate::pipe::{IN_QUEUE_LEN, REQUEST_BUFFER_LEN};
use crate::traits::{self, UsbEvent};

pub const RING_LEN: usize = 512;
pub const MARKS_LEN: usize = 64;

struct RingState {
    buf: UnsafeCell<[u8; RING_LEN]>,
    written: Cell<u32>,
    marks: UnsafeCell<[u32; MARKS_LEN]>,
    marked: Cell<u32>,
}

/// Counted RX ring the test feeds like the wire would.
#[derive(Clone)]
pub struct FakeRing(Rc<RingState>);

impl FakeRing {
    pub fn new() -> Self {
        FakeRing(Rc::new(RingState {
            buf: UnsafeCell::new([0xFF; RING_LEN]),
            written: Cell::new(0),
            marks: UnsafeCell::new([0; MARKS_LEN]),
            marked: Cell::new(0),
        }))
    }

    /// A break plus the bytes behind it: `bytes[0]` is the break's ring
    /// byte and gets the detector's mark.
    pub fn frame(&self, bytes: &[u8]) {
        let at = self.0.written.get();
        self.feed(bytes);
        // SAFETY: as `feed`.
        let marks = unsafe { &mut *self.0.marks.get() };
        let n = self.0.marked.get();
        marks[n as usize % MARKS_LEN] = at;
        self.0.marked.set(n.wrapping_add(1));
    }

    /// Ring bytes no break heads, in at the cursor - one wire arrival.
    pub fn feed(&self, bytes: &[u8]) {
        // SAFETY: test-only, single-threaded; never called while a
        // `bytes()` slice is live.
        let buf = unsafe { &mut *self.0.buf.get() };
        let mut w = self.0.written.get();
        for &b in bytes {
            buf[w as usize % RING_LEN] = b;
            w = w.wrapping_add(1);
        }
        self.0.written.set(w);
    }
}

impl traits::RxRing for FakeRing {
    fn bytes(&self) -> &[u8] {
        // SAFETY: test-only aliasing; the buffer is never fed while a
        // returned slice is live (see `feed`).
        let arr: &[u8; RING_LEN] = unsafe { &*self.0.buf.get() };
        &arr[..]
    }

    fn written(&self) -> u32 {
        self.0.written.get()
    }

    fn marks(&self) -> &[u32] {
        // SAFETY: as `bytes`.
        let arr: &[u32; MARKS_LEN] = unsafe { &*self.0.marks.get() };
        &arr[..]
    }

    fn marked(&self) -> u32 {
        self.0.marked.get()
    }
}

struct ClockState {
    now: Cell<u32>,
    armed: Cell<Option<u32>>,
}

/// Settable clock + a record of the armed compare.
#[derive(Clone)]
pub struct FakeDeadline(Rc<ClockState>);

impl FakeDeadline {
    pub fn new() -> Self {
        FakeDeadline(Rc::new(ClockState {
            now: Cell::new(0),
            armed: Cell::new(None),
        }))
    }

    pub fn advance(&self, ticks: u32) {
        self.0.now.set(self.0.now.get().wrapping_add(ticks));
    }

    pub fn armed(&self) -> Option<u32> {
        self.0.armed.get()
    }
}

impl traits::Deadline for FakeDeadline {
    const TICKS_PER_US: u32 = 1;

    fn now(&self) -> u32 {
        self.0.now.get()
    }

    fn set(&mut self, at: u32) {
        self.0.armed.set(Some(at));
    }

    fn cancel(&mut self) {
        self.0.armed.set(None);
    }
}

#[derive(Debug, Clone, PartialEq, Eq)]
pub enum WireOp {
    Claim,
    Break,
    Send(Vec<u8>),
    HoldLow,
    Release,
}

#[derive(Clone, Default)]
pub struct FakeWire(Rc<RefCell<Vec<WireOp>>>);

impl FakeWire {
    pub fn log(&self) -> Vec<WireOp> {
        self.0.borrow().clone()
    }

    pub fn clear(&self) {
        self.0.borrow_mut().clear();
    }
}

impl traits::TxWire for FakeWire {
    fn claim(&mut self) {
        self.0.borrow_mut().push(WireOp::Claim);
    }
    fn send_break(&mut self) {
        self.0.borrow_mut().push(WireOp::Break);
    }
    fn send(&mut self, span: &[u8]) {
        self.0.borrow_mut().push(WireOp::Send(span.to_vec()));
    }
    fn hold_low(&mut self) {
        self.0.borrow_mut().push(WireOp::HoldLow);
    }
    fn release(&mut self) {
        self.0.borrow_mut().push(WireOp::Release);
    }
}

#[derive(Clone, Default)]
pub struct FakeBaud {
    applied: Rc<RefCell<Vec<BaudRate>>>,
    raw: Rc<RefCell<Vec<u32>>>,
}

impl FakeBaud {
    pub fn applied(&self) -> Vec<BaudRate> {
        self.applied.borrow().clone()
    }

    pub fn applied_raw(&self) -> Vec<u32> {
        self.raw.borrow().clone()
    }
}

impl traits::UsartBaud for FakeBaud {
    fn apply(&mut self, baud: BaudRate) {
        self.applied.borrow_mut().push(baud);
    }

    fn apply_raw(&mut self, bps: u32) {
        self.raw.borrow_mut().push(bps);
    }
}

pub struct TestProviders;
impl traits::Providers for TestProviders {
    type Ring = FakeRing;
    type Deadline = FakeDeadline;
    type Tx = FakeWire;
    type Baud = FakeBaud;
    #[cfg(feature = "bench")]
    type Edges = bench::FakeEdges;
}

/// One call the pipe made on its endpoints.
#[derive(Debug, Clone, PartialEq, Eq)]
pub enum EpOp {
    Finish(UsbEvent),
    SetAddress(u8),
    Ep0Reset,
    Ep0Send {
        bytes: Vec<u8>,
        data1: bool,
    },
    Ep0InNak,
    Ep0OutNak,
    Ep0ExpectStatus,
    Ep0Stall,
    OpenBulk(usize),
    CloseBulk,
    InSend {
        offset: usize,
        bytes: Vec<u8>,
        data1: bool,
    },
    InNak,
    OutAccept {
        offset: usize,
    },
    OutPark {
        offset: usize,
        data1: bool,
    },
}

/// The IN storage, word-aligned as the controller's DMA requires.
#[repr(align(4))]
struct InStorage([u8; IN_QUEUE_LEN]);

/// The request buffer, word-aligned as the controller's DMA requires.
#[repr(align(4))]
struct RequestBuffer([u8; REQUEST_BUFFER_LEN]);

/// The bulk OUT endpoint as the host sees it, and the host's own ledger of
/// the request stream it sent.
#[derive(Default)]
struct OutState {
    /// Where the controller writes the next packet.
    at: usize,
    /// The endpoint takes a packet.
    accepting: bool,
    /// The bytes of the requests the server may not have taken, as a span
    /// of the request buffer.
    in_use: (usize, usize),
    /// The start of the request the stream ends inside.
    partial: Vec<u8>,
    /// The stream broke its framing: the server ignores the rest.
    breached: bool,
}

impl OutState {
    /// Follows the stream past `bytes` the way the server frames it.
    fn extend(&mut self, bytes: &[u8]) {
        if self.breached {
            return;
        }
        self.partial.extend_from_slice(bytes);
        loop {
            let Some(len) = self.partial.get(..2) else {
                return;
            };
            let len = u16::from_le_bytes([len[0], len[1]]) as usize;
            if len < HEADER - 2 || 2 + len > MAX_REQUEST {
                self.breached = true;
                self.partial.clear();
                return;
            }
            if self.partial.len() < 2 + len {
                return;
            }
            self.partial.drain(..2 + len);
        }
    }

    fn new_session(&mut self) {
        self.partial.clear();
        self.breached = false;
        self.in_use = (0, 0);
    }
}

fn overlaps(a: (usize, usize), b: (usize, usize)) -> bool {
    a.0 < b.1 && b.0 < a.1
}

struct EpState {
    events: RefCell<VecDeque<UsbEvent>>,
    log: RefCell<Vec<EpOp>>,
    high_speed: Cell<bool>,
    /// A host that takes every IN packet: each `in_send` queues its
    /// `InComplete`.
    host_reads: Cell<bool>,
    in_storage: UnsafeCell<InStorage>,
    requests: UnsafeCell<RequestBuffer>,
    out: RefCell<OutState>,
    /// The armed IN packet: its storage offset and its bytes when armed.
    armed: RefCell<Option<(usize, Vec<u8>)>>,
    /// Every IN packet the host took, as it read it at the IN's completion.
    host_in: RefCell<Vec<Vec<u8>>>,
}

/// USB controller the test plays the host on: it queues the events, the
/// pipe's calls land in a log.
#[derive(Clone)]
pub struct FakeEndpoints(Rc<EpState>);

impl FakeEndpoints {
    pub fn new(high_speed: bool) -> Self {
        FakeEndpoints(Rc::new(EpState {
            events: RefCell::new(VecDeque::new()),
            log: RefCell::new(Vec::new()),
            high_speed: Cell::new(high_speed),
            host_reads: Cell::new(false),
            in_storage: UnsafeCell::new(InStorage([0; IN_QUEUE_LEN])),
            requests: UnsafeCell::new(RequestBuffer([0; REQUEST_BUFFER_LEN])),
            out: RefCell::new(OutState::default()),
            armed: RefCell::new(None),
            host_in: RefCell::new(Vec::new()),
        }))
    }

    pub fn event(&self, event: UsbEvent) {
        let opens = match event {
            UsbEvent::BusReset => true,
            UsbEvent::Setup(p) => p[..2] == [0x41, USB_REQ_OPEN_SESSION],
            _ => false,
        };
        if opens {
            self.0.out.borrow_mut().new_session();
        }
        self.0.events.borrow_mut().push_back(event);
    }

    fn mps(&self) -> usize {
        if self.0.high_speed.get() { 512 } else { 64 }
    }

    /// Writes `bytes` where the OUT endpoint points, as the controller
    /// does.
    fn write_out(&self, at: usize, bytes: &[u8]) {
        assert!(bytes.len() <= self.mps(), "a packet past the endpoint size");
        // SAFETY: test-only, single-threaded; never called while a
        // `storage()` slice is live.
        let buf = unsafe { &mut (*self.0.requests.get()).0 };
        buf[at..at + bytes.len()].copy_from_slice(bytes);
    }

    /// The host sends `bytes` on the bulk OUT endpoint, which must accept.
    /// A packet on the wrong toggle (`toggle_ok` false) is a retry of one
    /// already taken: the controller writes it, and it is no new request.
    pub fn host_out(&self, bytes: &[u8], toggle_ok: bool) {
        let at = {
            let mut out = self.0.out.borrow_mut();
            assert!(out.accepting, "the host sends to an endpoint on NAK");
            if toggle_ok {
                out.accepting = false;
                out.in_use = (out.at - out.partial.len(), out.at + bytes.len());
                out.extend(bytes);
            }
            out.at
        };
        self.write_out(at, bytes);
        self.event(UsbEvent::OutComplete {
            ep: 1,
            len: bytes.len(),
            toggle_ok,
        });
    }

    /// The host sends `bytes` while the OUT endpoint answers NAK, and the
    /// controller writes them where the endpoint points all the same. No
    /// event follows.
    pub fn host_out_refused(&self, bytes: &[u8]) {
        let at = {
            let out = self.0.out.borrow();
            assert!(!out.accepting, "the endpoint would take the packet");
            out.at
        };
        self.write_out(at, bytes);
    }

    /// Returns true while the OUT endpoint takes a packet.
    pub fn out_accepting(&self) -> bool {
        self.0.out.borrow().accepting
    }

    /// An OUT address is a word (RM sec 22.2.2.6) with a packet of room
    /// behind it inside the buffer.
    fn check_out_offset(&self, offset: usize) {
        assert_eq!(offset % 4, 0, "an OUT address off a word: {offset}");
        assert!(
            offset + self.mps() <= REQUEST_BUFFER_LEN,
            "no packet of room at {offset}"
        );
    }

    pub fn set_host_reads(&self, on: bool) {
        self.0.host_reads.set(on);
    }

    pub fn log(&self) -> Vec<EpOp> {
        self.0.log.borrow().clone()
    }

    pub fn clear(&self) {
        self.0.log.borrow_mut().clear();
    }

    /// The bulk IN packets the host took, in order, as read when each IN
    /// completed.
    pub fn host_in(&self) -> Vec<Vec<u8>> {
        self.0.host_in.borrow().clone()
    }

    /// Returns true while an IN packet is armed.
    pub fn in_armed(&self) -> bool {
        self.0.armed.borrow().is_some()
    }

    fn in_storage(&self) -> &[u8; IN_QUEUE_LEN] {
        // SAFETY: test-only, single-threaded; no `storage()` slice is live
        // while the fake itself reads the storage.
        unsafe { &(*self.0.in_storage.get()).0 }
    }

    /// The storage offset and length of each bulk IN packet armed since
    /// the last clear.
    pub fn in_spans(&self) -> Vec<(usize, usize)> {
        self.log()
            .into_iter()
            .filter_map(|op| match op {
                EpOp::InSend { offset, bytes, .. } => Some((offset, bytes.len())),
                _ => None,
            })
            .collect()
    }

    /// The bulk IN packets armed since the last clear.
    pub fn in_packets(&self) -> Vec<(Vec<u8>, bool)> {
        self.log()
            .into_iter()
            .filter_map(|op| match op {
                EpOp::InSend { bytes, data1, .. } => Some((bytes, data1)),
                _ => None,
            })
            .collect()
    }

    fn push(&self, op: EpOp) {
        self.0.log.borrow_mut().push(op);
    }
}

impl traits::Endpoints for FakeEndpoints {
    fn next_event(&mut self) -> Option<UsbEvent> {
        let event = self.0.events.borrow_mut().pop_front();
        if event == Some(UsbEvent::InComplete { ep: 1 })
            && let Some((at, bytes)) = self.0.armed.borrow_mut().take()
        {
            assert_eq!(
                self.in_storage()[at..at + bytes.len()],
                bytes[..],
                "the bytes of the packet in flight changed"
            );
            self.0.host_in.borrow_mut().push(bytes);
        }
        event
    }
    fn finish(&mut self, event: UsbEvent) {
        self.push(EpOp::Finish(event));
    }
    fn high_speed(&self) -> bool {
        self.0.high_speed.get()
    }
    fn set_address(&mut self, addr: u8) {
        self.push(EpOp::SetAddress(addr));
    }
    fn ep0_reset(&mut self) {
        self.push(EpOp::Ep0Reset);
    }
    fn ep0_send(&mut self, bytes: &[u8], data1: bool) {
        assert!(bytes.len() <= 64, "one endpoint 0 packet");
        self.push(EpOp::Ep0Send {
            bytes: bytes.to_vec(),
            data1,
        });
    }
    fn ep0_in_nak(&mut self) {
        self.push(EpOp::Ep0InNak);
    }
    fn ep0_out_nak(&mut self) {
        self.push(EpOp::Ep0OutNak);
    }
    fn ep0_expect_status(&mut self) {
        self.push(EpOp::Ep0ExpectStatus);
    }
    fn ep0_stall(&mut self) {
        self.push(EpOp::Ep0Stall);
    }
    fn open_bulk(&mut self, mps: usize) {
        self.0.armed.borrow_mut().take();
        let mut out = self.0.out.borrow_mut();
        out.new_session();
        out.at = 0;
        out.accepting = true;
        drop(out);
        self.push(EpOp::OpenBulk(mps));
    }
    fn close_bulk(&mut self) {
        self.0.armed.borrow_mut().take();
        self.0.out.borrow_mut().accepting = false;
        self.push(EpOp::CloseBulk);
    }
    fn storage(&mut self) -> (&mut [u8], &mut [u8]) {
        // SAFETY: test-only aliasing; the fake reads the storages and
        // `host_out` writes the request buffer only while no returned slice
        // is live.
        let requests = unsafe { &mut (*self.0.requests.get()).0 };
        let storage = unsafe { &mut (*self.0.in_storage.get()).0 };
        (&mut requests[..], &mut storage[..])
    }
    fn in_send(&mut self, offset: usize, len: usize, data1: bool) {
        let mps = if self.0.high_speed.get() { 512 } else { 64 };
        assert!(len <= mps, "a packet of {len} bytes at {mps}");
        assert_eq!(offset % 4, 0, "a packet starts on a word (RM sec 22.2.2.5)");
        assert!(
            self.0.armed.borrow().is_none(),
            "a packet already in flight"
        );
        let bytes = self.in_storage()[offset..offset + len].to_vec();
        *self.0.armed.borrow_mut() = Some((offset, bytes.clone()));
        self.push(EpOp::InSend {
            offset,
            bytes,
            data1,
        });
        if self.0.host_reads.get() {
            self.event(UsbEvent::InComplete { ep: 1 });
        }
    }
    fn in_nak(&mut self) {
        // A parked endpoint sends nothing: the host never sees the packet.
        self.0.armed.borrow_mut().take();
        self.push(EpOp::InNak);
    }
    fn out_accept(&mut self, offset: usize) {
        self.check_out_offset(offset);
        let mut out = self.0.out.borrow_mut();
        // The start of a request the stream ends inside sits right ahead
        // of the packet that continues it.
        let n = out.partial.len();
        assert!(offset >= n, "no room ahead of {offset} for {n} bytes");
        // SAFETY: as `write_out`.
        let buf = unsafe { &(*self.0.requests.get()).0 };
        assert_eq!(
            buf[offset - n..offset],
            out.partial[..],
            "the request start is not right ahead of {offset}"
        );
        out.in_use = (offset - n, offset);
        out.at = offset;
        out.accepting = true;
        drop(out);
        self.push(EpOp::OutAccept { offset });
    }
    fn out_park(&mut self, offset: usize, data1: bool) {
        self.check_out_offset(offset);
        let mut out = self.0.out.borrow_mut();
        let room = (offset, offset + self.mps());
        assert!(
            !overlaps(room, out.in_use),
            "parked at {room:?} over the requests at {:?}",
            out.in_use
        );
        out.at = offset;
        out.accepting = false;
        drop(out);
        self.push(EpOp::OutPark { offset, data1 });
    }
}

pub fn sealed_status(id: u8, result: ResultCode, payload: &[u8]) -> Vec<u8> {
    let mut b = FrameBuf::<264>::new();
    b.start(Id::new(id), Inst::status(result, false));
    b.payload_mut()[..payload.len()].copy_from_slice(payload);
    b.finish(payload.len()).unwrap().seal().to_vec()
}

/// The instrument side of the fakes.
#[cfg(feature = "bench")]
pub mod bench {
    use std::vec::Vec;

    use super::traits;

    /// Preloadable edge-capture fake, reached through `HostBus::edges`:
    /// tests stage ticks, drains pop in order.
    #[derive(Default)]
    pub struct FakeEdges {
        falls: Vec<u16>,
        rises: Vec<u16>,
        overflow: bool,
        resets: u32,
    }

    impl FakeEdges {
        pub fn stage(&mut self, falls: &[u16], rises: &[u16]) {
            self.falls.extend_from_slice(falls);
            self.rises.extend_from_slice(rises);
        }

        pub fn set_overflow(&mut self) {
            self.overflow = true;
        }

        pub fn resets(&self) -> u32 {
            self.resets
        }
    }

    impl traits::EdgeCapture for FakeEdges {
        fn drain_falls(&mut self, buf: &mut [u16]) -> usize {
            let n = buf.len().min(self.falls.len());
            buf[..n].copy_from_slice(&self.falls[..n]);
            self.falls.drain(..n);
            n
        }

        fn drain_rises(&mut self, buf: &mut [u16]) -> usize {
            let n = buf.len().min(self.rises.len());
            buf[..n].copy_from_slice(&self.rises[..n]);
            self.rises.drain(..n);
            n
        }

        fn overflow(&self) -> bool {
            self.overflow
        }

        fn reset(&mut self) {
            self.falls.clear();
            self.rises.clear();
            self.overflow = false;
            self.resets += 1;
        }
    }
}

/// Link-server rig: the production server over the engine on the fakes.
pub mod link {
    use std::vec;
    use std::vec::Vec;

    use osc_protocol::build;
    use osc_protocol::wire::{Inst, Opcode};
    use osc_servo_abi::baud::BaudRate;

    use crate::engine::HostBus;
    use crate::link::{LinkServer, MAX_RESPONSE, RecordSink};
    use osc_adapter_link::record::{
        DONE, ERROR, EXCHANGE_STREAM, FEATURE_ADAPTER_IAP, FEATURE_RAILS, FRAME, OSC_EXCHANGE,
    };

    use super::{FakeBaud, FakeDeadline, FakeRing, FakeWire, TestProviders};

    /// A sink that always has a slot: every record in a list.
    #[derive(Default)]
    pub struct Sink {
        pub records: Vec<Vec<u8>>,
        slot: Vec<u8>,
    }

    impl RecordSink for Sink {
        fn slot(&mut self) -> Option<&mut [u8]> {
            // Stale bytes in every slot: a builder must write what it sends.
            self.slot.clear();
            self.slot.resize(MAX_RESPONSE, 0xA5);
            Some(&mut self.slot)
        }

        fn commit(&mut self, len: usize) {
            self.records.push(self.slot[..len].to_vec());
        }
    }

    /// One response record, decoded for assertions.
    #[derive(Debug, Clone, PartialEq, Eq)]
    pub enum Resp {
        Frame { seq: u16, slot: u8, bytes: Vec<u8> },
        Done { seq: u16, kind: u8, result: Vec<u8> },
        Error { seq: u16, kind: u8, code: u8 },
    }

    impl Resp {
        /// Panics unless `r` is exactly one well-formed response.
        pub fn parse(r: &[u8]) -> Self {
            let len = u16::from_le_bytes([r[0], r[1]]) as usize;
            assert_eq!(len + 2, r.len(), "len covers the record");
            let seq = u16::from_le_bytes([r[3], r[4]]);
            match r[2] {
                FRAME => Resp::Frame {
                    seq,
                    slot: r[5],
                    bytes: r[6..].to_vec(),
                },
                DONE => Resp::Done {
                    seq,
                    kind: r[5],
                    result: r[6..].to_vec(),
                },
                ERROR => {
                    assert_eq!(r.len(), 7, "ERROR is kind + code");
                    Resp::Error {
                        seq,
                        kind: r[5],
                        code: r[6],
                    }
                }
                other => panic!("response kind {other:#04x}"),
            }
        }
    }

    pub struct Rig {
        pub server: LinkServer,
        /// Bytes sent and not yet taken: the start of a request.
        pub pending: Vec<u8>,
        pub bus: HostBus<TestProviders>,
        pub ring: FakeRing,
        pub clock: FakeDeadline,
        pub wire: FakeWire,
        pub baud: FakeBaud,
        pub sink: Sink,
    }

    impl Rig {
        /// Sends `bytes` behind the ones still held, as the pipe does.
        pub fn send(&mut self, bytes: &[u8]) {
            self.pending.extend_from_slice(bytes);
            let taken = self
                .server
                .on_pipe(&self.pending, &mut self.bus, &mut self.sink);
            self.pending.drain(..taken);
        }

        /// A new session: the server's and the held bytes' both.
        pub fn reset_session(&mut self) {
            self.pending.clear();
            self.server.reset_session(&mut self.bus);
        }

        pub fn pump(&mut self) {
            self.server.pump(&mut self.bus, &mut self.sink);
        }

        /// Every response recorded since the last take.
        pub fn take(&mut self) -> Vec<Resp> {
            self.sink
                .records
                .drain(..)
                .map(|r| Resp::parse(&r))
                .collect()
        }
    }

    /// A server with the chip adapter's features (rails, adapter IAP).
    pub fn rig() -> Rig {
        let ring = FakeRing::new();
        let clock = FakeDeadline::new();
        let wire = FakeWire::default();
        let baud = FakeBaud::default();
        let bus = HostBus::new(
            ring.clone(),
            clock.clone(),
            wire.clone(),
            baud.clone(),
            BaudRate::B1000000,
        );
        Rig {
            server: LinkServer::new(FEATURE_RAILS | FEATURE_ADAPTER_IAP),
            pending: Vec::new(),
            bus,
            ring,
            clock,
            wire,
            baud,
            sink: Sink::default(),
        }
    }

    /// One request record: `len(2) kind(1) seq(2) body`.
    pub fn req(kind: u8, seq: u16, body: &[u8]) -> Vec<u8> {
        let len = 3 + body.len() as u16;
        let mut v = len.to_le_bytes().to_vec();
        v.push(kind);
        v.extend_from_slice(&seq.to_le_bytes());
        v.extend_from_slice(body);
        v
    }

    pub fn ping(seq: u16, id: u8) -> Vec<u8> {
        let inst = Inst::instruction(Opcode::Ping, 0);
        req(OSC_EXCHANGE, seq, &[0, id, inst.as_byte(), 0, 0, 0, 0])
    }

    /// A STREAM exchange to servo 5 arming a burst with a WRITE.
    pub fn stream_arm(seq: u16, window_us: u32) -> Vec<u8> {
        let mut p = [0u8; 8];
        let n = build::write(&mut p, 0x0192, &[2, 0]).unwrap();
        let mut body = vec![
            EXCHANGE_STREAM,
            5,
            Inst::instruction(Opcode::Write, 0).as_byte(),
        ];
        body.extend_from_slice(&window_us.to_le_bytes());
        body.extend_from_slice(&p[..n]);
        req(OSC_EXCHANGE, seq, &body)
    }
}
