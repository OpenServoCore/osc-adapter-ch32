//! Recording fake providers shared by the engine, link and pipe test suites
//! (the drivers-crate mock spirit: cloneable `Rc` state companions, one
//! clone moved into the engine).

use std::boxed::Box;
use std::cell::{Cell, RefCell, UnsafeCell};
use std::collections::VecDeque;
use std::ops::Range;
use std::rc::Rc;
use std::vec::Vec;

use dma_buffers::ring::Ring;

use osc_protocol::buf::FrameBuf;
use osc_protocol::wire::{Id, Inst, ResultCode};
use osc_servo_abi::baud::BaudRate;

use osc_adapter_link::record::HEADER;
use osc_adapter_link::usb::USB_REQ_OPEN_SESSION;

use osc_adapter_link::request::Command;

#[cfg(feature = "bench")]
use crate::engine::Span;
use crate::engine::{HostBus, SubmitError, stage};
use crate::link::MAX_REQUEST;
use crate::pipe::{IN_QUEUE_LEN, REQUEST_BUFFER_LEN};
use crate::traits::{self, UsbEvent};

pub const RING_LEN: usize = 512;
pub const MARKS_LEN: usize = 64;

type RingBytes = [u8; RING_LEN];
type RingMarks = [u32; MARKS_LEN];

struct RingState {
    /// Freed when the last clone drops, after the engine that reads it.
    buf: *mut RingBytes,
    written: Cell<u32>,
    marks: *mut RingMarks,
    marked: Cell<u32>,
    /// The receiver is on. A [`FakeWire`] built over the ring switches it.
    receiving: Cell<bool>,
}

/// Counted RX ring the test feeds like the wire would. Bytes and breaks
/// that arrive while the wire's receiver is off are lost.
#[derive(Clone)]
pub struct FakeRing(Rc<RingState>);

impl FakeRing {
    pub fn new() -> Self {
        FakeRing(Rc::new(RingState {
            buf: Box::into_raw(Box::new([0xFF; RING_LEN])),
            written: Cell::new(0),
            marks: Box::into_raw(Box::new([0; MARKS_LEN])),
            marked: Cell::new(0),
            receiving: Cell::new(true),
        }))
    }

    /// A break plus the bytes behind it: `bytes[0]` is the break's ring
    /// byte and gets the detector's mark.
    pub fn frame(&self, bytes: &[u8]) {
        if !self.0.receiving.get() {
            return;
        }
        let at = self.0.written.get();
        self.feed(bytes);
        let n = self.0.marked.get();
        // SAFETY: as `feed`.
        unsafe { (*self.0.marks)[n as usize % MARKS_LEN] = at };
        self.0.marked.set(n.wrapping_add(1));
    }

    /// Ring bytes no break heads, in at the cursor - one wire arrival.
    pub fn feed(&self, bytes: &[u8]) {
        if !self.0.receiving.get() {
            return;
        }
        let mut w = self.0.written.get();
        for &b in bytes {
            // SAFETY: test-only, single-threaded; the storage lives as long
            // as the state, and the engine never reads it while a test feeds
            // it.
            unsafe { (*self.0.buf)[w as usize % RING_LEN] = b };
            w = w.wrapping_add(1);
        }
        self.0.written.set(w);
    }
}

impl Drop for RingState {
    fn drop(&mut self) {
        // SAFETY: both from `Box::into_raw` in `FakeRing::new`, freed once.
        drop(unsafe { (Box::from_raw(self.buf), Box::from_raw(self.marks)) });
    }
}

impl traits::RxRing for FakeRing {
    type Bytes = RingBytes;
    type Marks = RingMarks;

    fn bytes(&self) -> Ring<RingBytes> {
        // SAFETY: the storage lives as long as the engine's clone, and a test
        // feeds it only while the
        // engine does not read it (see `feed`).
        unsafe { Ring::from_ptr(self.0.buf) }
    }

    fn written(&self) -> u32 {
        self.0.written.get()
    }

    fn marks(&self) -> Ring<RingMarks> {
        // SAFETY: as `bytes`.
        unsafe { Ring::from_ptr(self.0.marks) }
    }

    fn marked(&self) -> u32 {
        self.0.marked.get()
    }
}

struct ClockState {
    now: Cell<u32>,
    armed: Cell<Option<u32>>,
}

/// Settable clock + a record of the armed compare, at `T` ticks per us
/// (the chip's SysTick runs at 18).
#[derive(Clone)]
pub struct FakeDeadline<const T: u32 = 1>(Rc<ClockState>);

impl<const T: u32> FakeDeadline<T> {
    pub fn new() -> Self {
        FakeDeadline(Rc::new(ClockState {
            now: Cell::new(0),
            armed: Cell::new(None),
        }))
    }

    pub fn advance(&self, ticks: u32) {
        self.0.now.set(self.0.now.get().wrapping_add(ticks));
    }

    pub fn advance_us(&self, us: u32) {
        self.advance(us * T);
    }

    pub fn armed(&self) -> Option<u32> {
        self.0.armed.get()
    }
}

impl<const T: u32> traits::Deadline for FakeDeadline<T> {
    const TICKS_PER_US: u32 = T;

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

/// The request buffer, word-aligned as the controller's DMA requires.
#[repr(align(4))]
struct RequestBuffer([u8; REQUEST_BUFFER_LEN]);

struct StoreState {
    bytes: UnsafeCell<RequestBuffer>,
    /// The span the wire reads, as a store offset, and its bytes when it
    /// was sent.
    in_flight: RefCell<Option<(usize, Vec<u8>)>>,
    /// The bytes the engine still sends from, as last reported to the pipe.
    held: RefCell<Option<Range<usize>>>,
}

/// The request buffer the fake endpoints write OUT packets into, the
/// engine's frame store and what the fake wire sends from: one memory, as
/// on the chip.
#[derive(Clone)]
pub struct FakeStore(Rc<StoreState>);

impl FakeStore {
    pub fn new() -> Self {
        FakeStore(Rc::new(StoreState {
            bytes: UnsafeCell::new(RequestBuffer([0; REQUEST_BUFFER_LEN])),
            in_flight: RefCell::new(None),
            held: RefCell::new(None),
        }))
    }

    fn base(&self) -> *mut u8 {
        // SAFETY: the cell's pointer is valid while `self` is, and `&raw`
        // makes no reference.
        unsafe { (&raw mut (*self.0.bytes.get()).0).cast() }
    }

    /// The bytes at `range`, built from the raw pointer as the chip's
    /// provider builds them, so a slice covers only the bytes asked for.
    #[allow(clippy::mut_from_ref)]
    fn slice(&self, range: Range<usize>) -> &mut [u8] {
        assert!(range.start <= range.end && range.end <= REQUEST_BUFFER_LEN);
        // SAFETY: in bounds by the assert. Test-only, single-threaded: each
        // caller asks for bytes no other live slice covers.
        unsafe { std::slice::from_raw_parts_mut(self.base().add(range.start), range.len()) }
    }

    /// A copy of the bytes at `range`.
    pub fn read(&self, range: Range<usize>) -> Vec<u8> {
        self.slice(range).to_vec()
    }

    /// Writes `bytes` at `at`, as the controller or a test does.
    pub fn write(&self, at: usize, bytes: &[u8]) {
        self.slice(at..at + bytes.len()).copy_from_slice(bytes);
    }

    /// The store span the wire still reads, if any.
    pub fn in_flight(&self) -> Option<Range<usize>> {
        self.0
            .in_flight
            .borrow()
            .as_ref()
            .map(|(at, b)| *at..at + b.len())
    }

    /// The bytes the engine still sends from, as the test reported them to
    /// the pipe last ([`HostBus::held`]). A frame sealed and still pacing
    /// is held before the wire reads it, and a burst holds its whole stream.
    pub fn report_held(&self, held: Option<Range<usize>>) {
        *self.0.held.borrow_mut() = held;
    }

    /// Panics if `span` reaches the frame on the wire or the bytes last
    /// reported held.
    fn check_clear(&self, span: Range<usize>, what: &str) {
        let wire = self.in_flight();
        let held = self.0.held.borrow().clone();
        for (name, busy) in [("on the wire", wire), ("held", held)] {
            if let Some(busy) = busy {
                assert!(
                    !overlaps(span.clone(), busy.clone()),
                    "{what} {span:?} over the frame {name} at {busy:?}"
                );
            }
        }
    }

    /// The wire has read its span to the end: its bytes are as they were
    /// when it was sent, and they are free.
    pub fn check_in_flight(&self) {
        if let Some((at, bytes)) = self.0.in_flight.borrow_mut().take() {
            assert_eq!(
                self.read(at..at + bytes.len()),
                bytes,
                "the bytes of the frame on the wire changed"
            );
        }
    }
}

impl traits::FrameStore for FakeStore {
    fn bytes(&mut self, range: Range<usize>) -> &mut [u8] {
        self.slice(range)
    }
}

/// The TX wire: a log of the calls, and the span it reads checked unchanged
/// from its send until the wire is done with it (the next span, a break,
/// a release, or a test's [`complete`](Self::complete)). It switches the
/// receiver of its ring as a chip does: off at a claim, on at a release
/// and at the completion of a send that asked for it.
#[derive(Clone)]
pub struct FakeWire {
    log: Rc<RefCell<Vec<WireOp>>>,
    store: FakeStore,
    ring: FakeRing,
    /// What the span in flight asked for at its end.
    after: Rc<Cell<Option<traits::AfterSend>>>,
}

impl FakeWire {
    pub fn new(store: &FakeStore, ring: &FakeRing) -> Self {
        Self {
            log: Rc::default(),
            store: store.clone(),
            ring: ring.clone(),
            after: Rc::default(),
        }
    }

    /// The receiver is on.
    pub fn receiving(&self) -> bool {
        self.ring.0.receiving.get()
    }

    fn set_receiving(&self, on: bool) {
        self.ring.0.receiving.set(on);
    }

    pub fn log(&self) -> Vec<WireOp> {
        self.log.borrow().clone()
    }

    pub fn clear(&self) {
        self.log.borrow_mut().clear();
    }

    /// The last byte of the span in flight left: TC, before the engine
    /// hears of it. The receiver comes on here if the send asked for it.
    pub fn complete(&self) {
        self.store.check_in_flight();
        if self.after.take() == Some(traits::AfterSend::Release) {
            self.set_receiving(true);
        }
    }
}

impl traits::TxWire for FakeWire {
    fn claim(&mut self) {
        self.set_receiving(false);
        self.log.borrow_mut().push(WireOp::Claim);
    }
    fn send_break(&mut self) {
        self.store.check_in_flight();
        self.log.borrow_mut().push(WireOp::Break);
    }
    fn send(&mut self, span: &[u8], after: traits::AfterSend) {
        self.store.check_in_flight();
        self.after.set(Some(after));
        let at = (span.as_ptr() as usize).wrapping_sub(self.store.base() as usize);
        assert!(
            at + span.len() <= REQUEST_BUFFER_LEN,
            "a span outside the frame store"
        );
        *self.store.0.in_flight.borrow_mut() = Some((at, span.to_vec()));
        self.log.borrow_mut().push(WireOp::Send(span.to_vec()));
    }
    fn hold_low(&mut self) {
        self.store.check_in_flight();
        self.log.borrow_mut().push(WireOp::HoldLow);
    }
    fn release(&mut self) {
        self.store.check_in_flight();
        self.after.set(None);
        self.set_receiving(true);
        self.log.borrow_mut().push(WireOp::Release);
    }
}

#[derive(Clone, Default)]
pub struct FakeBaud {
    applied: Rc<RefCell<Vec<BaudRate>>>,
    raw: Rc<RefCell<Vec<u32>>>,
    refuse_raw: Rc<Cell<bool>>,
}

impl FakeBaud {
    /// Refuses every raw rate from now on, as a divider that cannot reach
    /// them.
    pub fn refuse_raw(&self) {
        self.refuse_raw.set(true);
    }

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

    fn apply_raw(&mut self, bps: u32) -> Result<(), traits::RateRefused> {
        if self.refuse_raw.get() {
            return Err(traits::RateRefused);
        }
        self.raw.borrow_mut().push(bps);
        Ok(())
    }
}

/// The fakes, the clock at `T` ticks per us.
pub struct TestProviders<const T: u32 = 1>;
impl<const T: u32> traits::Providers for TestProviders<T> {
    type Ring = FakeRing;
    type Deadline = FakeDeadline<T>;
    type Tx = FakeWire;
    type Baud = FakeBaud;
    type Store = FakeStore;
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
    InResetToggle,
    OutAccept {
        offset: usize,
    },
    OutPark {
        offset: usize,
        data1: bool,
    },
    OutResetToggle,
}

/// The IN storage, word-aligned as the controller's DMA requires.
#[repr(align(4))]
struct InStorage([u8; IN_QUEUE_LEN]);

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
    in_use: Range<usize>,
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
        self.in_use = 0..0;
    }
}

fn overlaps(a: Range<usize>, b: Range<usize>) -> bool {
    a.start < b.end && b.start < a.end
}

struct EpState {
    events: RefCell<VecDeque<UsbEvent>>,
    log: RefCell<Vec<EpOp>>,
    high_speed: Cell<bool>,
    /// A host that takes every IN packet: each `in_send` queues its
    /// `InComplete`.
    host_reads: Cell<bool>,
    /// The address of the IN storage the pipe took, 0 before.
    in_base: Cell<usize>,
    /// The IN storage the pipe took, null before.
    in_storage: Cell<*mut InStorage>,
    store: FakeStore,
    out: RefCell<OutState>,
    /// The armed IN packet: its address, its bytes when armed and the
    /// toggle in the endpoint's register (DATA1 true).
    armed: RefCell<Option<(*const u8, Vec<u8>, bool)>>,
    /// Every IN packet the host took, as it read it at the IN's completion,
    /// and the toggle it came on.
    host_in: RefCell<Vec<(Vec<u8>, bool)>>,
    /// The toggle the OUT endpoint's register expects (DATA1 true).
    rx_expect: Cell<bool>,
    /// A refused packet is written at the parked address right before each
    /// accept: the retry in flight while the address moves.
    refuse_before_accept: Cell<bool>,
    /// Accepts whose parked room overlapped the request start right ahead
    /// of the new address.
    park_over_partial: Cell<usize>,
    /// A transfer flag set together with the flag of the event at the front
    /// of the queue.
    latched: Cell<Option<UsbEvent>>,
    /// The next transfer latches its flag with the event that follows.
    latch_next: Cell<bool>,
    /// The bulk pair is enabled: between `open_bulk` and `close_bulk`.
    bulk_open: Cell<bool>,
    /// The device address the controller answers on.
    address: Cell<u8>,
    /// The address of a SET_ADDRESS whose status stage is still to come.
    address_held: Cell<Option<u8>>,
}

impl Drop for EpState {
    fn drop(&mut self) {
        let storage = self.in_storage.get();
        if !storage.is_null() {
            // SAFETY: from `Box::into_raw` in `in_storage`, freed once, after
            // the pipe that holds it is gone with the last clone.
            drop(unsafe { Box::from_raw(storage) });
        }
    }
}

/// USB controller the test plays the host on: it queues the events, the
/// pipe's calls land in a log. `HS` is its
/// [`HIGH_SPEED_CAPABLE`](traits::Endpoints::HIGH_SPEED_CAPABLE).
#[derive(Clone)]
pub struct FakeEndpoints<const HS: bool = true>(Rc<EpState>);

impl<const HS: bool> FakeEndpoints<HS> {
    pub fn new(high_speed: bool) -> Self {
        FakeEndpoints(Rc::new(EpState {
            events: RefCell::new(VecDeque::new()),
            log: RefCell::new(Vec::new()),
            high_speed: Cell::new(high_speed),
            host_reads: Cell::new(false),
            in_base: Cell::new(0),
            in_storage: Cell::new(core::ptr::null_mut()),
            store: FakeStore::new(),
            out: RefCell::new(OutState::default()),
            armed: RefCell::new(None),
            host_in: RefCell::new(Vec::new()),
            rx_expect: Cell::new(false),
            refuse_before_accept: Cell::new(false),
            park_over_partial: Cell::new(0),
            latched: Cell::new(None),
            latch_next: Cell::new(false),
            bulk_open: Cell::new(false),
            address: Cell::new(0),
            address_held: Cell::new(None),
        }))
    }

    pub fn event(&self, event: UsbEvent) {
        if matches!(
            event,
            UsbEvent::InComplete { .. } | UsbEvent::OutComplete { .. }
        ) {
            assert!(
                self.0.latched.get().is_none(),
                "a transfer while a transfer flag is pending: the controller answers NAK"
            );
            if self.0.latch_next.take() {
                if event == (UsbEvent::InComplete { ep: 1 }) {
                    self.host_takes_armed();
                }
                self.0.latched.set(Some(event));
                return;
            }
        }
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

    /// The next transfer event sets its flag together with the event that
    /// follows it, as when the host completes a transfer and then sends a
    /// SETUP or resets the bus before the driver polls. A bus reset is
    /// served first. Otherwise the transfer is served first, and the SETUP
    /// on the next poll once [`finish`](traits::Endpoints::finish) cleared
    /// the transfer flag alone.
    pub fn latch_with_next_event(&self) {
        self.0.latch_next.set(true);
    }

    /// The host takes the armed IN packet, if any.
    fn host_takes_armed(&self) {
        if let Some((at, bytes, data1)) = self.0.armed.borrow_mut().take() {
            // SAFETY: the pipe armed these bytes of its IN storage, which
            // lives for the rest of the program, and writes them only after
            // the IN completes.
            let now = unsafe { core::slice::from_raw_parts(at, bytes.len()) };
            assert_eq!(now, &bytes[..], "the bytes of the packet in flight changed");
            self.0.host_in.borrow_mut().push((bytes, data1));
        }
    }

    fn mps(&self) -> usize {
        if self.0.high_speed.get() { 512 } else { 64 }
    }

    /// Writes `bytes` where the OUT endpoint points, as the controller
    /// does.
    fn write_out(&self, at: usize, bytes: &[u8]) {
        assert!(bytes.len() <= self.mps(), "a packet past the endpoint size");
        self.0.store.write(at, bytes);
    }

    /// The request buffer, which is also the engine's frame store.
    pub fn store(&self) -> &FakeStore {
        &self.0.store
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
                out.in_use = out.at - out.partial.len()..out.at + bytes.len();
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

    /// The host sends `bytes` on the toggle `data1`, and the endpoint's
    /// register decides whether it is a new packet or a retry. Returns true
    /// for a new packet.
    pub fn host_out_on(&self, bytes: &[u8], data1: bool) -> bool {
        let ok = data1 == self.0.rx_expect.get();
        self.host_out(bytes, ok);
        ok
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

    /// A refused packet of 0xFF is written where the parked endpoint points
    /// right before each accept, as when the controller writes the host's
    /// retry while the driver moves the address. Off by default.
    pub fn set_refuse_before_accept(&self, on: bool) {
        self.0.refuse_before_accept.set(on);
    }

    /// The accepts so far whose parked room overlapped the request start
    /// that sits right ahead of the new address.
    pub fn park_over_partial(&self) -> usize {
        self.0.park_over_partial.get()
    }

    /// The device address the controller answers on.
    pub fn address(&self) -> u8 {
        self.0.address.get()
    }

    /// Returns true while the bulk pair is enabled.
    pub fn bulk_open(&self) -> bool {
        self.0.bulk_open.get()
    }

    /// Returns true while the OUT endpoint takes a packet.
    pub fn out_accepting(&self) -> bool {
        self.0.out.borrow().accepting
    }

    /// An OUT address is aligned with a packet of room
    /// behind it inside the buffer, clear of the frame on the wire and of
    /// the bytes last reported held.
    fn check_out_offset(&self, offset: usize) {
        let align = <Self as traits::Endpoints>::PACKET_ALIGN;
        assert_eq!(offset % align, 0, "an OUT address off alignment: {offset}");
        let room = offset..offset + self.mps();
        assert!(
            room.end <= REQUEST_BUFFER_LEN,
            "no packet of room at {offset}"
        );
        self.0.store.check_clear(room, "OUT room");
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
        self.0
            .host_in
            .borrow()
            .iter()
            .map(|(b, _)| b.clone())
            .collect()
    }

    /// The toggle of each bulk IN packet the host took, in order.
    pub fn host_in_toggles(&self) -> Vec<bool> {
        self.0.host_in.borrow().iter().map(|&(_, t)| t).collect()
    }

    /// Returns true while an IN packet is armed.
    pub fn in_armed(&self) -> bool {
        self.0.armed.borrow().is_some()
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

impl<const HS: bool> traits::Endpoints for FakeEndpoints<HS> {
    const HIGH_SPEED_CAPABLE: bool = HS;
    const PACKET_ALIGN: usize = 4;

    fn next_event(&mut self) -> Option<UsbEvent> {
        // A transfer flag set beside another is served first, unless the
        // other is a bus reset, and stays set until its own finish.
        let front = self.0.events.borrow().front().copied();
        if let Some(t) = self.0.latched.get()
            && front != Some(UsbEvent::BusReset)
        {
            let ep0 = matches!(
                t,
                UsbEvent::InComplete { ep: 0 } | UsbEvent::OutComplete { ep: 0, .. }
            );
            if !(ep0 && matches!(front, Some(UsbEvent::Setup(_)))) {
                return Some(t);
            }
            // An endpoint 0 transfer beside a SETUP is retired unserved, as
            // the provider does.
            self.0.latched.set(None);
        }
        let event = self.0.events.borrow_mut().pop_front();
        match event {
            Some(UsbEvent::InComplete { ep: 1 }) => self.host_takes_armed(),
            Some(UsbEvent::Setup(_)) => self.0.address_held.set(None),
            _ => {}
        }
        event
    }
    fn finish(&mut self, event: UsbEvent) {
        if self.0.latched.get() == Some(event) {
            self.0.latched.set(None);
        }
        // A controller that takes a new address at once, whose provider
        // holds it until the status stage.
        match event {
            UsbEvent::BusReset => {
                self.0.address_held.set(None);
                self.0.address.set(0);
            }
            UsbEvent::InComplete { ep: 0 } => {
                if let Some(addr) = self.0.address_held.take() {
                    self.0.address.set(addr);
                }
            }
            _ => {}
        }
        self.push(EpOp::Finish(event));
    }
    fn high_speed(&self) -> bool {
        self.0.high_speed.get()
    }
    fn set_address(&mut self, addr: u8) {
        self.0.address_held.set(Some(addr));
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
        out.accepting = false;
        drop(out);
        self.0.rx_expect.set(false);
        self.0.bulk_open.set(true);
        self.push(EpOp::OpenBulk(mps));
    }
    fn close_bulk(&mut self) {
        self.0.armed.borrow_mut().take();
        self.0.out.borrow_mut().accepting = false;
        self.0.bulk_open.set(false);
        self.push(EpOp::CloseBulk);
    }
    unsafe fn in_storage(&mut self) -> &'static mut [u8; IN_QUEUE_LEN] {
        assert_eq!(
            self.0.in_base.get(),
            0,
            "the pipe takes the IN storage once"
        );
        let storage = Box::into_raw(Box::new(InStorage([0; IN_QUEUE_LEN])));
        self.0.in_storage.set(storage);
        // SAFETY: fresh from `Box::into_raw`, freed only when the last clone
        // of this state drops, after the pipe.
        let storage = unsafe { &mut (*storage).0 };
        self.0.in_base.set(storage.as_ptr().addr());
        storage
    }
    fn move_request(&mut self, from: Range<usize>, to: usize) {
        assert!(
            !self.0.out.borrow().accepting,
            "a move while the OUT endpoint accepts"
        );
        let dest = to..to + from.len();
        self.0.store.check_clear(from.clone(), "a move from");
        self.0.store.check_clear(dest, "a move to");
        let bytes = self.0.store.read(from);
        self.0.store.write(to, &bytes);
    }
    fn in_send(&mut self, packet: *const u8, len: usize, data1: bool) {
        let offset = packet.addr().wrapping_sub(self.0.in_base.get());
        assert!(
            offset + len <= IN_QUEUE_LEN,
            "an IN packet past the storage"
        );
        let mps = if self.0.high_speed.get() { 512 } else { 64 };
        assert!(self.0.bulk_open.get(), "an IN packet on a closed bulk pair");
        assert!(len <= mps, "a packet of {len} bytes at {mps}");
        assert_eq!(offset % Self::PACKET_ALIGN, 0, "an IN packet off alignment");
        assert!(
            self.0.armed.borrow().is_none(),
            "a packet already in flight"
        );
        // SAFETY: the packet lies in the IN storage, checked above, which
        // lives for the rest of the program.
        let bytes = unsafe { core::slice::from_raw_parts(packet, len) }.to_vec();
        *self.0.armed.borrow_mut() = Some((packet, bytes.clone(), data1));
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
    fn in_reset_toggle(&mut self) {
        if let Some((_, _, data1)) = self.0.armed.borrow_mut().as_mut() {
            *data1 = false;
        }
        self.push(EpOp::InResetToggle);
    }
    fn out_accept(&mut self, offset: usize) {
        let (accepting, parked_at, n) = {
            let out = self.0.out.borrow();
            (out.accepting, out.at, out.partial.len())
        };
        assert!(!accepting, "an accept while the OUT endpoint accepts");
        assert!(self.0.bulk_open.get(), "an accept on a closed bulk pair");
        let park = parked_at..parked_at + self.mps();
        if n > 0 && overlaps(park.clone(), offset.saturating_sub(n)..offset) {
            self.0
                .park_over_partial
                .set(self.0.park_over_partial.get() + 1);
        }
        if self.0.refuse_before_accept.get() && park.end <= REQUEST_BUFFER_LEN {
            self.write_out(parked_at, &std::vec![0xFF; self.mps()]);
        }
        self.check_out_offset(offset);
        let mut out = self.0.out.borrow_mut();
        // The start of a request the stream ends inside sits right ahead
        // of the packet that continues it.
        let n = out.partial.len();
        assert!(offset >= n, "no room ahead of {offset} for {n} bytes");
        assert_eq!(
            self.0.store.read(offset - n..offset),
            out.partial[..],
            "the request start is not right ahead of {offset}"
        );
        out.in_use = offset - n..offset;
        out.at = offset;
        out.accepting = true;
        drop(out);
        self.push(EpOp::OutAccept { offset });
    }
    fn out_park(&mut self, offset: usize, data1: bool) {
        self.check_out_offset(offset);
        let mut out = self.0.out.borrow_mut();
        let room = offset..offset + self.mps();
        assert!(
            !overlaps(room.clone(), out.in_use.clone()),
            "parked at {room:?} over the requests at {:?}",
            out.in_use
        );
        out.at = offset;
        out.accepting = false;
        drop(out);
        self.0.rx_expect.set(data1);
        self.push(EpOp::OutPark { offset, data1 });
    }
    fn out_reset_toggle(&mut self) {
        self.0.rx_expect.set(false);
        self.push(EpOp::OutResetToggle);
    }
}

/// Where a test stages bytes in the store: clear of the frame the engine
/// still sends from, so a submit the engine refuses as busy changes no byte
/// on the wire.
fn stage_at<const T: u32>(bus: &HostBus<TestProviders<T>>) -> usize {
    const AT: usize = 16;
    match bus.held() {
        Some(h) if h.at < REQUEST_BUFFER_LEN / 2 => REQUEST_BUFFER_LEN / 2 + AT,
        _ => AT,
    }
}

impl<const T: u32> HostBus<TestProviders<T>> {
    /// Submits a client command, its payload staged in the store first.
    pub fn submit_cmd(&mut self, cmd: Command<'_>) -> Result<(), SubmitError> {
        let at = stage_at(self);
        let req = stage(cmd, self, at);
        self.submit(req)
    }

    /// Puts `bytes` in the store and returns where.
    #[cfg(feature = "bench")]
    fn put(&mut self, bytes: &[u8]) -> Span {
        let at = stage_at(self);
        self.store(at..at + bytes.len()).copy_from_slice(bytes);
        Span {
            at,
            len: bytes.len(),
        }
    }

    #[cfg(feature = "bench")]
    pub fn wire_send_bytes(&mut self, bytes: &[u8]) -> Result<(), SubmitError> {
        let span = self.put(bytes);
        self.wire_send(span)
    }

    #[cfg(feature = "bench")]
    pub fn wire_burst_bytes(&mut self, stream: &[u8]) -> Result<(), SubmitError> {
        let span = self.put(stream);
        self.wire_burst(span)
    }

    #[cfg(feature = "bench")]
    pub fn wire_train_bytes(
        &mut self,
        announce: &[u8],
        gap_us: u16,
        breaks: u8,
    ) -> Result<(), SubmitError> {
        let span = self.put(announce);
        self.wire_train(span, gap_us, breaks)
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
    use crate::link::DRAIN_MAX;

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

    fn pop(staged: &mut Vec<u16>, out: &mut heapless::Vec<u16, DRAIN_MAX>, max: usize) {
        let n = max.min(out.capacity() - out.len()).min(staged.len());
        if out.extend_from_slice(&staged[..n]).is_ok() {
            staged.drain(..n);
        }
    }

    impl traits::EdgeCapture for FakeEdges {
        fn drain_falls(&mut self, out: &mut heapless::Vec<u16, DRAIN_MAX>, max: usize) {
            pop(&mut self.falls, out, max);
        }

        fn drain_rises(&mut self, out: &mut heapless::Vec<u16, DRAIN_MAX>, max: usize) {
            pop(&mut self.rises, out, max);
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
    use std::ops::Range;
    use std::vec;
    use std::vec::Vec;

    use osc_protocol::build;
    use osc_protocol::wire::{Inst, Opcode};
    use osc_servo_abi::baud::BaudRate;

    use crate::engine::HostBus;
    use crate::link::{LinkServer, MAX_RESPONSE, Rails, RecordSink};
    use osc_adapter_link::record::{
        DONE, ERROR, EXCHANGE_STREAM, FEATURE_ADAPTER_IAP, FEATURE_RAILS, FRAME, OSC_EXCHANGE,
    };

    use super::{FakeBaud, FakeDeadline, FakeRing, FakeStore, FakeWire, TestProviders};

    /// The rails of the WCH-LinkE: 3V3 and 5V, both on at boot.
    pub const BOARD_RAILS: Rails = Rails {
        present: 0b11,
        boot: 0b11,
    };
    use crate::pipe::REQUEST_BUFFER_LEN;

    /// A sink that always has room: every record in a list.
    #[derive(Default)]
    pub struct Sink {
        pub records: Vec<Vec<u8>>,
    }

    impl RecordSink for Sink {
        fn record(&mut self, build: impl FnOnce(&mut [u8]) -> usize) -> bool {
            // Stale bytes in the room: a builder must write what it sends.
            let mut room = [0xA5; MAX_RESPONSE];
            let n = build(&mut room);
            if n > 0 {
                self.records.push(room[..n].to_vec());
            }
            true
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
        /// Where the bytes sent and not yet taken are in the store: the
        /// start of a request.
        pub pending: Range<usize>,
        pub store: FakeStore,
        pub bus: HostBus<TestProviders>,
        pub ring: FakeRing,
        pub clock: FakeDeadline,
        pub wire: FakeWire,
        pub baud: FakeBaud,
        pub sink: Sink,
    }

    impl Rig {
        /// Sends `bytes` into the store behind the start of a request still
        /// there, clear of the frame the bus sends from, as the pipe does.
        pub fn send(&mut self, bytes: &[u8]) {
            let held = self.bus.held().map(|h| h.end());
            let Range { mut start, mut end } = self.pending.clone();
            if start == end {
                end = held.map_or(0, |h| h.max(end));
                start = end;
            }
            if end + bytes.len() + 2 > REQUEST_BUFFER_LEN {
                let partial = self.store.read(start..end);
                assert!(
                    self.bus
                        .held()
                        .is_none_or(|h| h.at > partial.len() + bytes.len() + 2),
                    "no room in the store"
                );
                self.store.write(0, &partial);
                (start, end) = (0, partial.len());
            }
            self.store.write(end, bytes);
            end += bytes.len();
            let taken = self
                .server
                .on_pipe(start..end, &mut self.bus, &mut self.sink);
            self.pending = start + taken..end;
        }

        /// A new session: the server's and the held bytes' both.
        pub fn reset_session(&mut self) {
            self.pending = self.pending.end..self.pending.end;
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
        rig_on(&FakeStore::new())
    }

    /// [`rig`] over `store`, the fake endpoints' request buffer.
    pub fn rig_on(store: &FakeStore) -> Rig {
        let store = store.clone();
        let ring = FakeRing::new();
        let clock = FakeDeadline::new();
        let wire = FakeWire::new(&store, &ring);
        let baud = FakeBaud::default();
        let bus = HostBus::new(
            ring.clone(),
            clock.clone(),
            wire.clone(),
            baud.clone(),
            store.clone(),
            BaudRate::B1000000,
        );
        Rig {
            server: LinkServer::new(FEATURE_RAILS | FEATURE_ADAPTER_IAP, BOARD_RAILS),
            pending: 0..0,
            store,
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
