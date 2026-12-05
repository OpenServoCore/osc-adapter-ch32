//! Host transport interfaces, engine-owned (driver-pattern sec 5.1), plus
//! the USB endpoints the pipe runs on and the digital output the board's
//! LED and rails are driven through; chip providers implement them over
//! real peripherals, tests over recording fakes. Deliberately absent (see
//! the crate doc for the grid rationale): a break wake (all host RX is
//! solicited; breaks reach the framer as ring marks, never as an event), a
//! CRC engine (software CRC from osc-protocol: the host has cycles to
//! spare), and a separate monotonic (`Deadline::now` covers it, and the
//! main-loop drivers take the tick count as an argument).

use core::ops::Range;

use dma_buffers::ring::{Ring, RingArray};
use osc_servo_abi::baud::BaudRate;

use crate::pipe::IN_QUEUE_LEN;

#[cfg(feature = "bench")]
use crate::link::DRAIN_MAX;

/// Counted circular RX DMA ring, armed once, plus the break marks: every
/// received break, at the `written` count of its `0x00` ring byte, in a
/// second counted circular buffer. Contract: neither ever contains the
/// host's own TX (the provider mutes its receiver, the framer assumes it);
/// a mark is published only after its byte has landed, so a reader that
/// loads `marked` before `written` never sees a mark past `written`. Both
/// lengths are powers of two, which [`RingArray`] checks at build time. The
/// byte ring exceeds the largest legal frame (258) with polling margin.
///
/// A port places every received break in the byte stream exactly, to the
/// byte (protocol sec 3.4, sec 7). A receiver that reports a break only as
/// an event, with no position in the stream, cannot provide this trait.
pub trait RxRing {
    /// The byte ring's storage type, such as `[u8; 1024]`.
    type Bytes: RingArray<Item = u8>;
    /// The mark ring's storage type, such as `[u32; 256]`.
    type Marks: RingArray<Item = u32>;
    fn bytes(&self) -> Ring<Self::Bytes>;
    /// Bytes ever received, wrapping; the low bits index where the next
    /// one lands. A running count, so a consumer that falls a whole ring
    /// behind sees a lap instead of an empty ring. A provider whose DMA
    /// writes the ring folds the DMA position with
    /// [`WriteCount::update`](dma_buffers::ring::WriteCount::update), so no
    /// read of the bytes moves ahead of the read of the position.
    fn written(&self) -> u32;
    fn marks(&self) -> Ring<Self::Marks>;
    /// Marks ever published, wrapping, indexed like [`written`](Self::written).
    fn marked(&self) -> u32;
}

/// One-shot compare on the host tick domain. The host is crystal-clocked -
/// it is the bus's syntonization root (protocol sec 8.3) - so there is no
/// trim-step constant here. `set` arms the compare; the chip ISR it fires
/// calls back into the engine's `on_deadline`.
///
/// A port supplies two things:
///
/// - A whole number of ticks per microsecond, `TICKS_PER_US`. The engine
///   turns every time it keeps in microseconds into ticks by multiplying
///   by it.
/// - A free-running `u32` count over the full range, wrapping from
///   `u32::MAX` to 0. Ticks are compared by wrapping difference
///   ([`tick_reached`]), so a narrower hardware counter is extended to 32
///   bits in software.
pub trait Deadline {
    const TICKS_PER_US: u32;
    fn now(&self) -> u32;
    fn set(&mut self, at: u32);
    fn cancel(&mut self);
}

/// What the wire does when the span of a [`TxWire::send`] has left.
#[derive(Copy, Clone, PartialEq, Eq, Debug)]
pub enum AfterSend {
    /// The receiver comes back on when the last stop bit is out.
    Release,
    /// The wire stays claimed, because a break or another span follows.
    Keep,
}

/// TX side of the wire: drive discipline + law break + byte streaming.
/// Send completion surfaces as the chip calling the engine's
/// `on_tx_complete`. The provider owns break/M-bit sequencing internally -
/// a `send` queued behind a break is legal, and blocking a character time
/// inside the provider is acceptable.
pub trait TxWire {
    /// Claim the wire for own TX. An echoing receiver is gated off here;
    /// an open-drain bus end has no drive to switch.
    fn claim(&mut self);
    /// One law break: a 10-bit `0x00` character (protocol sec 3). Wire
    /// claimed. Never the off-law hardware SBK (~14 bits).
    fn send_break(&mut self);
    /// Stream one span (DMA arm or PIO - provider's choice). The span's
    /// bytes stay unchanged until the wire is released or the next span is
    /// sent, so a DMA arm may read them in place.
    ///
    /// With [`AfterSend::Release`] the provider turns its receiver back on
    /// as soon as the last stop bit is out, from the earliest context it
    /// has (on a chip, the vector of the transmit-complete flag), whatever
    /// the main loop masks at that moment. A servo may reply 12 us after
    /// the frame ends (protocol sec 6), and `on_tx_complete` can run later
    /// than that. The engine still calls [`release`](Self::release) from
    /// `on_tx_complete`, and that later call is harmless.
    fn send(&mut self, span: &[u8], after: AfterSend);
    /// Drive the line dominant and hold it (rescue pulse, protocol sec 8.1);
    /// ends at [`release`](Self::release). The engine times the pulse.
    fn hold_low(&mut self);
    /// Release the wire: TX off, receiver back on, a held low ended. Legal
    /// mid-span: the span is cut short, though the characters already in
    /// the UART still leave.
    fn release(&mut self);
}

/// The bytes a frame is sent from: the request buffer the pipe receives
/// into, word-aligned, [`REQUEST_BUFFER_LEN`](crate::pipe::REQUEST_BUFFER_LEN)
/// bytes. The engine writes a frame's header and CRC around a payload that
/// is already in place and hands the frame to [`TxWire::send`], so the
/// provider binds the same memory the [`Endpoints`] provider writes OUT
/// packets into.
pub trait FrameStore {
    /// Returns the store's bytes at `range`, and no byte outside it. The
    /// engine asks only for bytes it owns: a request the server handed it,
    /// or the frame it still sends from. A slice the engine holds in an
    /// interrupt and one the pipe holds in the main loop thus never share a
    /// byte.
    ///
    /// # Panics
    ///
    /// Panics if `range` reaches past the store.
    fn bytes(&mut self, range: Range<usize>) -> &mut [u8];
}

/// Host-side UART rate: the four operational rates; `BaudRate::RESCUE` is
/// the protocol sec 8.1 floor the rescue verb drops to.
pub trait UsartBaud {
    fn apply(&mut self, baud: BaudRate);
    /// Any rate from [`MIN_BPS`](crate::engine::MIN_BPS) up. The provider
    /// rounds its divisor. Carries the tinyboot catalog rates and the
    /// instrument's off-catalog detunes alike. A rate the divider cannot
    /// produce is refused and the rate in force stays. The link answers the
    /// request that asked for it with `BAD_RATE` (link sec 3.2).
    fn apply_raw(&mut self, bps: u32) -> Result<(), RateRefused>;
}

/// A UART rate the provider's divider cannot produce.
#[derive(Copy, Clone, PartialEq, Eq, Debug)]
pub struct RateRefused;

/// Timestamped wire-edge capture, the adapter-as-instrument organ: both
/// polarities of every wire transition, hardware-stamped on the `Deadline`
/// tick domain's low 16 bits, captured continuously from boot (never
/// re-armed - re-arming mangles captures). Drains
/// are consumer-paced like the rest of the instrument surface; a ring lap
/// between drains sets the sticky overflow flag rather than lying.
///
/// A port stamps each edge in the [`Deadline`] tick domain. The capture
/// counter runs at `Deadline::TICKS_PER_US` and is aligned to
/// [`Deadline::now`], so a stamp is the low 16 bits of `now` at the edge,
/// give or take a constant offset. A client unwraps the stamps against a
/// 32-bit `now`.
///
/// Capture-fidelity contract the PC decoder must honor (measured on silicon):
/// data-region edges are exact; break edges are not captured faithfully
/// (phantoms inside the break span, break fall never present), so frames
/// anchor on their byte-0 start fall and break geometry is law-derived.
#[cfg(feature = "bench")]
pub trait EdgeCapture {
    /// Pop up to `max` falling-edge ticks in capture order and append them
    /// to `out`. The drain stops early when `out` is full.
    fn drain_falls(&mut self, out: &mut heapless::Vec<u16, DRAIN_MAX>, max: usize);
    /// Pop up to `max` rising-edge ticks in capture order and append them
    /// to `out`. The drain stops early when `out` is full.
    fn drain_rises(&mut self, out: &mut heapless::Vec<u16, DRAIN_MAX>, max: usize);
    /// A ring lapped undrained captures since the last reset - sticky.
    fn overflow(&self) -> bool;
    /// Drop unread captures and the overflow flag.
    fn reset(&mut self);
}

/// Role bundle for the `HostBus` composite (driver-pattern sec 5.4).
pub trait Providers {
    type Ring: RxRing;
    type Deadline: Deadline;
    type Tx: TxWire;
    type Baud: UsartBaud;
    type Store: FrameStore;
    /// `Default`: the capture organ is a handle to armed-at-boot rings,
    /// so the engine constructs it rather than threading it through `new`.
    #[cfg(feature = "bench")]
    type Edges: EdgeCapture + Default;
}

/// One event of the USB device controller, as the [`Endpoints`] provider
/// reads it off the controller's flags. Each serviced flag gives one event.
#[derive(Copy, Clone, PartialEq, Eq, Debug)]
pub enum UsbEvent {
    /// The host reset the bus.
    BusReset,
    /// A SETUP packet arrived on endpoint 0. It carries the packet's 8 bytes.
    Setup([u8; 8]),
    /// The IN packet armed on endpoint `ep` went out.
    InComplete { ep: u8 },
    /// An OUT packet of `len` bytes arrived on endpoint `ep`. `toggle_ok` is
    /// false for a packet on the wrong data toggle, which is a host retry of
    /// a packet already taken.
    OutComplete { ep: u8, len: usize, toggle_ok: bool },
}

/// The USB device controller as the pipe driver uses it: endpoint 0 for
/// control transfers and one bulk pair on endpoint 1.
///
/// The driver is written for a controller that moves packets to and from
/// RAM by DMA and leaves the data toggles and the NAK timing to software.
/// A port meets these requirements:
///
/// - Data toggles. The driver keeps the toggle of every endpoint. Each
///   packet goes out on the toggle the driver passes (`data1`), and a
///   received packet on the wrong toggle is given with `toggle_ok` false. A
///   controller that keeps its toggles in hardware sets them to the toggle
///   passed, and [`in_reset_toggle`](Endpoints::in_reset_toggle),
///   [`out_reset_toggle`](Endpoints::out_reset_toggle) and
///   [`open_bulk`](Endpoints::open_bulk) put them back to DATA0.
/// - Events taken and finished. While a transfer event is taken and not
///   yet finished, the host gets NAK on that endpoint, so the driver arms
///   its answer before the host can see the endpoint again. A controller
///   that does not hold the host off by itself is held off by its provider
///   from [`next_event`](Endpoints::next_event) to
///   [`finish`](Endpoints::finish).
/// - Buffers. The provider owns every buffer the controller reads or
///   writes: endpoint 0's, the IN storage and the request buffer. The
///   driver names a bulk IN packet by its address in the IN storage and an
///   OUT packet by its offset in the request buffer, each a multiple of
///   [`PACKET_ALIGN`](Endpoints::PACKET_ALIGN).
/// - Packet memory. A controller that sends and receives only from memory
///   of its own still works on the driver's buffers in RAM, so its provider
///   copies each way. It copies an OUT packet into the request buffer at
///   the accepted offset before it gives the `OutComplete`, and an IN
///   packet out of the IN storage in [`in_send`](Endpoints::in_send). A
///   packet the controller refuses then never reaches the request buffer,
///   which is what [`out_park`](Endpoints::out_park) asks for.
/// - The device address, as [`set_address`](Endpoints::set_address) says.
/// - The speed, as [`HIGH_SPEED_CAPABLE`](Endpoints::HIGH_SPEED_CAPABLE)
///   and [`high_speed`](Endpoints::high_speed) say.
pub trait Endpoints {
    /// True for a controller that can run at high speed, also when the link
    /// runs at full speed. A controller that cannot has DEVICE_QUALIFIER
    /// stalled (USB 2.0 sec 9.6.2).
    const HIGH_SPEED_CAPABLE: bool;
    /// The alignment, a power of two, of every bulk packet the driver
    /// passes ([`in_send`](Self::in_send),
    /// [`out_accept`](Self::out_accept), [`out_park`](Self::out_park)) and
    /// of the buffers they lie in. It divides
    /// [`IN_ALIGN`](crate::pipe::IN_ALIGN).
    const PACKET_ALIGN: usize;

    /// Takes the next controller event. A flag that needs no driver action
    /// (a suspend, a token the device does not use) is cleared here and
    /// gives `None`. A transfer flag set beside a SETUP's flag is given
    /// first: its transaction ended before the SETUP's, so it belongs to the
    /// session the SETUP may close.
    fn next_event(&mut self) -> Option<UsbEvent>;
    /// Clears the flag behind `event`, and no other. Called once the driver
    /// has armed its answer to it. A SETUP's flag set beside a transfer flag
    /// stays set, and [`next_event`](Self::next_event) gives it once the
    /// transfer is finished. A finished bus reset leaves the device at
    /// address 0.
    fn finish(&mut self, event: UsbEvent);
    /// Returns true when the link runs at high speed.
    fn high_speed(&self) -> bool;
    /// Takes the address a SET_ADDRESS request assigns. Called while the
    /// driver handles the request's SETUP, before its status stage. The
    /// device keeps its old address until that status stage completes, and
    /// takes the new one after it (USB 2.0 sec 9.4.6). The provider of a
    /// controller that times the change itself hands the address over here.
    /// The provider of one that takes a new address at once holds it until
    /// the IN completion of the status stage is finished. A held address is
    /// dropped by the next SETUP or bus reset.
    fn set_address(&mut self, addr: u8);

    /// Points endpoint 0 at its buffer and parks both directions on NAK.
    fn ep0_reset(&mut self);
    /// Sends `bytes` (at most one endpoint 0 packet) on the given toggle.
    fn ep0_send(&mut self, bytes: &[u8], data1: bool);
    /// Parks endpoint 0 IN on NAK.
    fn ep0_in_nak(&mut self);
    /// Parks endpoint 0 OUT on NAK.
    fn ep0_out_nak(&mut self);
    /// Parks endpoint 0 IN on NAK and accepts the zero-length status OUT on
    /// DATA1.
    fn ep0_expect_status(&mut self);
    /// Stalls both directions of endpoint 0 until the next SETUP.
    fn ep0_stall(&mut self);

    /// Enables the bulk pair with `mps`-byte packets: both directions wait
    /// on NAK with DATA0.
    fn open_bulk(&mut self, mps: usize);
    /// Disables the bulk pair and parks both directions on NAK.
    fn close_bulk(&mut self);
    /// Returns the IN storage of [`IN_QUEUE_LEN`] bytes, aligned to
    /// [`PACKET_ALIGN`](Self::PACKET_ALIGN). The pipe calls it once, when
    /// it is made, and keeps the storage for the rest of the program. The
    /// bytes of an armed IN packet are not written until its IN completes
    /// or the endpoint is parked.
    ///
    /// # Safety
    ///
    /// The caller calls it at most once on a provider. A second call gives
    /// a second `&mut` to the same storage. A provider whose storage is a
    /// static makes its constructor `unsafe`, so a program holds one
    /// provider.
    unsafe fn in_storage(&mut self) -> &'static mut [u8; IN_QUEUE_LEN];
    /// Copies the bytes at `from` of the request buffer to `to`, as
    /// `slice::copy_within` does, and makes no reference to the buffer. The
    /// buffer is [`REQUEST_BUFFER_LEN`](crate::pipe::REQUEST_BUFFER_LEN)
    /// bytes, aligned to [`PACKET_ALIGN`](Self::PACKET_ALIGN), the same
    /// memory the bus's [`FrameStore`] sends
    /// frames from. The driver moves only bytes it owns, while the OUT
    /// endpoint is parked, and never over a frame the bus sends from.
    ///
    /// # Panics
    ///
    /// Panics if either span reaches past the buffer.
    fn move_request(&mut self, from: Range<usize>, to: usize);
    /// Arms the `len` bytes of the IN storage at `packet` on the given
    /// toggle: the endpoint's DMA address, then the length, then ACK.
    /// `packet` points into the IN storage and is a multiple of
    /// [`PACKET_ALIGN`](Self::PACKET_ALIGN).
    fn in_send(&mut self, packet: *const u8, len: usize, data1: bool);
    /// Parks the bulk IN endpoint on NAK.
    fn in_nak(&mut self);
    /// Sets the bulk IN endpoint's toggle to DATA0 and leaves its response
    /// as it is, so an armed packet goes out on DATA0.
    fn in_reset_toggle(&mut self);
    /// Points the bulk OUT endpoint at `offset` of the request buffer, then
    /// lets it accept the next packet there. `offset` is a multiple of
    /// [`PACKET_ALIGN`](Self::PACKET_ALIGN) with room for one packet behind
    /// it. The endpoint
    /// is parked when this is called. The address is written from the main
    /// loop with no flag pending, so a packet the endpoint refuses may be on
    /// its way meanwhile (see [`out_park`](Self::out_park)).
    fn out_accept(&mut self, offset: usize);
    /// Parks the bulk OUT endpoint on NAK, points it at `offset` of the
    /// request buffer and sets the toggle the next packet must carry.
    /// `offset` is as for [`out_accept`](Self::out_accept), and the room
    /// behind it holds no byte in use, so a packet the endpoint refuses
    /// changes nothing even if the controller writes it.
    ///
    /// Three windows rely on the controller not writing a packet it refuses
    /// with NAK at all, and on it taking a new address at once. The manual
    /// states neither. A CH32V305 was seen to keep to both: a host wrote
    /// transfers of 40 KB without reading until the endpoint parked for
    /// good, 600 times at full speed and 600 at high speed, which opens
    /// all three windows, and every request was answered whole. A port to
    /// another controller has to show the same of it, or keep every byte
    /// in use out of the parked room in these windows too.
    ///
    /// - Between an OUT completion and its service the endpoint still
    ///   points at the packet just received, so a refused packet lands on
    ///   that packet.
    /// - With the buffer run to its end the endpoint parks at the base, and
    ///   the driver may move the start of a request to the base before the
    ///   accept. The moved bytes then lie under the parked address until
    ///   [`out_accept`](Self::out_accept) rewrites it, and a refused packet
    ///   written in between overwrites the request start.
    /// - [`out_accept`](Self::out_accept) rewrites the address with no flag
    ///   pending. A refused packet in flight at that moment may be written
    ///   at the old address, the new one or across both.
    fn out_park(&mut self, offset: usize, data1: bool);
    /// Sets the toggle the bulk OUT endpoint expects to DATA0 and leaves its
    /// response and address as they are.
    fn out_reset_toggle(&mut self);
}

/// Two-state level of a digital line.
#[derive(Copy, Clone, PartialEq, Eq, Debug)]
pub enum Level {
    Low,
    High,
}

impl Level {
    /// Returns the other level.
    pub const fn inverted(self) -> Self {
        match self {
            Level::Low => Level::High,
            Level::High => Level::Low,
        }
    }
}

/// Drives one digital output. The provider binds one instance to one pin,
/// and the caller knows which level is active.
pub trait DigitalOut {
    fn set(&mut self, level: Level);
}

/// Wrap-aware "`a` is at or after `b`" on the u32 tick domain.
#[inline]
pub const fn tick_reached(a: u32, b: u32) -> bool {
    a.wrapping_sub(b) < u32::MAX / 2
}
