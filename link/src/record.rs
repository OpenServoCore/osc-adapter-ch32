//! The records of the link (link sec 3), with their kinds, codes and bit
//! values, and the builders and parsers of records and results.
//!
//! Every record, either direction, is `len(2 LE) kind(1) seq(2 LE) body`,
//! `len` counting every byte after itself, so carrier transfer boundaries
//! carry no meaning. Requests use kinds `0x00..=0x7F`, responses
//! `0x80..=0xFF`. Every request draws exactly one DONE or one ERROR on its
//! `seq`, and a bus exchange streams FRAMEs first. The adapter builds what
//! a client parses, and the other way round, from one definition.

use core::ops::RangeInclusive;

use dma_buffers::ring::Region;

use crate::request::Outcome;

/// GET_INFO: the adapter's features, limits, bus state and health (link
/// sec 4.1). An immediate request.
pub const GET_INFO: u8 = 0x00;
/// RAILS: drives or reads the adapter's target power rails (link sec 4.2).
/// An immediate request.
pub const RAILS: u8 = 0x01;
/// ADAPTER_IAP: hands the adapter to its resident loader (link sec 4.3).
pub const ADAPTER_IAP: u8 = 0x02;
/// SET_BUS: sets the bus mode and rate together (link sec 5).
pub const SET_BUS: u8 = 0x10;
/// OSC_EXCHANGE: one OSC protocol instruction and the replies it owes (link
/// sec 6.1).
pub const OSC_EXCHANGE: u8 = 0x20;
/// OSC_RESCUE: the rescue pulse, then the bus at 500000 (link sec 6.3).
pub const OSC_RESCUE: u8 = 0x21;
/// OSC_DEADLINE: sets the response deadline the reply windows are sized
/// from (link sec 6.4).
pub const OSC_DEADLINE: u8 = 0x22;
/// TB_EXCHANGE: one tinyboot frame and the replies it draws (link sec 7).
pub const TB_EXCHANGE: u8 = 0x30;
/// WIRE_SEND: one break, then raw bytes (link sec 9).
pub const WIRE_SEND: u8 = 0x60;
/// WIRE_BURST: frames back to back, each after its own break (link sec 9).
pub const WIRE_BURST: u8 = 0x61;
/// WIRE_PULSE: the wire held low for a given width (link sec 9).
pub const WIRE_PULSE: u8 = 0x62;
/// WIRE_TRAIN: an announce frame, then bare breaks on a grid (link sec 9).
pub const WIRE_TRAIN: u8 = 0x63;
/// WIRE_BAUD: the adapter's UART at any rate (link sec 9).
pub const WIRE_BAUD: u8 = 0x64;
/// EDGE_DRAIN: the captured wire edges (link sec 9). An immediate request.
pub const EDGE_DRAIN: u8 = 0x65;
/// CAPTURE_RESET: clears the edge capture and its overflow flag (link sec
/// 9). An immediate request.
pub const CAPTURE_RESET: u8 = 0x66;
/// ADAPTER_PANIC: makes the adapter panic, and the panic resets it (link
/// sec 9). No response answers it.
pub const ADAPTER_PANIC: u8 = 0x67;

/// The kinds of the osc requests, valid in osc mode only (link sec 5).
pub const OSC_KINDS: RangeInclusive<u8> = 0x20..=0x2F;
/// The kinds of the wire ops, valid in osc mode only (link sec 5).
pub const WIRE_OPS: RangeInclusive<u8> = WIRE_SEND..=WIRE_BAUD;

/// FRAME: one clean frame received from the bus (link sec 3.2).
pub const FRAME: u8 = 0x80;
/// DONE: the request's kind and its result, the last record for a request
/// (link sec 3.2).
pub const DONE: u8 = 0x81;
/// ERROR: the request's kind and an `ERR_*` code, the last record for a
/// request (link sec 3.2).
pub const ERROR: u8 = 0x82;

/// The body does not parse (link sec 3.2).
pub const ERR_MALFORMED: u8 = 0x00;
/// No such request kind (link sec 3.2).
pub const ERR_UNKNOWN_KIND: u8 = 0x01;
/// The adapter lacks the feature the kind needs (link sec 3.2).
pub const ERR_UNSUPPORTED: u8 = 0x02;
/// The kind is not valid in the bus's current mode (link sec 3.2).
pub const ERR_WRONG_MODE: u8 = 0x03;
/// A bus request of this session is outstanding (link sec 3.2).
pub const ERR_BUSY: u8 = 0x04;
/// The mode does not define the rate, or the adapter cannot produce it
/// (link sec 3.2).
pub const ERR_BAD_RATE: u8 = 0x05;
/// osc: the id is not legal for the instruction (link sec 3.2).
pub const ERR_BAD_ID: u8 = 0x06;
/// osc: the instruction byte is not legal (link sec 3.2).
pub const ERR_BAD_INST: u8 = 0x07;
/// osc: the payload does not fit the instruction's shape (link sec 3.2).
pub const ERR_BAD_PAYLOAD: u8 = 0x08;
/// The frame would exceed the protocol's or the adapter's limit (link sec
/// 3.2).
pub const ERR_TOO_LONG: u8 = 0x09;
/// A record's `len` broke the limits (link sec 3.3).
pub const ERR_FRAMING: u8 = 0x0A;

/// The `seq` of a response no request owns (link sec 3.3).
pub const SEQ_NONE: u16 = 0xFFFF;
/// The echoed kind of a response no request owns (link sec 3.3).
pub const KIND_NONE: u8 = 0xFF;

/// INFO `features` bit 0: the instrument requests (link sec 9).
pub const FEATURE_INSTRUMENT: u16 = 1 << 0;
/// INFO `features` bit 1: the RAILS request (link sec 4.2).
pub const FEATURE_RAILS: u16 = 1 << 1;
/// INFO `features` bit 2: the ADAPTER_IAP request (link sec 4.3).
pub const FEATURE_ADAPTER_IAP: u16 = 1 << 2;
/// INFO `features` bit 3: tinyboot mode and TB_EXCHANGE (link sec 7).
pub const FEATURE_TINYBOOT: u16 = 1 << 3;

/// Bus mode 0, osc (link sec 5).
pub const MODE_OSC: u8 = 0;
/// Bus mode 1, tinyboot (link sec 5).
pub const MODE_TINYBOOT: u8 = 1;

/// tinyboot-protocol's rate catalog, the rates tinyboot mode may name
/// (link sec 5).
pub const TB_RATES: [u32; 14] = [
    9600, 19200, 38400, 57600, 115200, 230400, 460800, 500000, 921600, 1_000_000, 1_500_000,
    2_000_000, 2_500_000, 3_000_000,
];

/// OSC_EXCHANGE `flags` bit 0, `STREAM`: the exchange arms a servo
/// telemetry burst (link sec 6.1).
pub const EXCHANGE_STREAM: u8 = 1 << 0;

/// TB_EXCHANGE `expect` 0: no reply (link sec 7).
pub const EXPECT_NONE: u8 = 0;
/// TB_EXCHANGE `expect` 1: the first clean reply (link sec 7).
pub const EXPECT_ONE: u8 = 1;
/// TB_EXCHANGE `expect` 2: every clean reply until the window ends (link
/// sec 7).
pub const EXPECT_COLLECT: u8 = 2;

/// The record header, `len(2) kind(1) seq(2)`, in bytes.
pub const HEADER: usize = 5;

/// Exchange result `outcome` 0, `SENT` (link sec 6.2).
pub const OUTCOME_SENT: u8 = 0x00;
/// Exchange result `outcome` 1, `COMPLETE` (link sec 6.2).
pub const OUTCOME_COMPLETE: u8 = 0x01;
/// Exchange result `outcome` 2, `TIMEOUT` (link sec 6.2).
pub const OUTCOME_TIMEOUT: u8 = 0x02;

/// Exchange result `flags` bit 0: garble arrived after the last clean frame
/// (link sec 6.2).
pub const FLAG_GARBLE_AFTER_LAST_FRAME: u8 = 1 << 0;

/// INFO `reset` bit 0: pin reset (link sec 4.1).
///
/// The `RESET_*` bits are the reset causes the adapter's chip records. A
/// chip that does not record a cause leaves its bit 0.
pub const RESET_PIN: u8 = 1 << 0;
/// INFO `reset` bit 1: power-on reset (link sec 4.1).
pub const RESET_POR: u8 = 1 << 1;
/// INFO `reset` bit 2: software reset (link sec 4.1).
pub const RESET_SFT: u8 = 1 << 2;
/// INFO `reset` bit 3: independent watchdog reset (link sec 4.1).
pub const RESET_IWDG: u8 = 1 << 3;
/// INFO `reset` bit 4: window watchdog reset (link sec 4.1).
pub const RESET_WWDG: u8 = 1 << 4;
/// INFO `reset` bit 5: low-power reset (link sec 4.1).
pub const RESET_LPWR: u8 = 1 << 5;

/// INFO `phase`: no phase on record (link sec 4.1).
///
/// The other `PHASE_*` values name the steps of this adapter's main loop.
/// Another adapter reports the steps of its own loop.
pub const PHASE_NONE: u8 = 0;
/// INFO `phase`: the reset hit during bring-up.
pub const PHASE_BRINGUP: u8 = 1;
/// INFO `phase`: the reset hit while the main loop serviced the USB device.
pub const PHASE_USB_POLL: u8 = 2;
/// INFO `phase`: the reset hit while the main loop fed received pipe bytes
/// to the link server.
pub const PHASE_PIPE: u8 = 3;
/// INFO `phase`: the reset hit after ADAPTER_IAP, while the adapter flushed
/// its pipe and entered its loader.
pub const PHASE_ADAPTER_REQ: u8 = 4;
/// INFO `phase`: the reset hit while the main loop turned bus events into
/// records.
pub const PHASE_PUMP: u8 = 5;
/// INFO `phase`: the reset hit while the main loop sent a packet of records
/// to the USB host.
pub const PHASE_USB_TX: u8 = 6;
/// INFO `phase`: the crystal failed to start.
pub const PHASE_HSE_FAIL: u8 = 7;

/// INFO `cause` of a panic (link sec 4.1). The adapter records a panic in
/// the crash fields as it records a trapped exception. `pc` then holds the
/// return address in the code that panicked, and `addr` the return address
/// in the core panic function it called, which names the kind of panic.
/// Either is 0 when the adapter could not read it. A RISC-V chip's code for
/// an exception has bit 31 clear, so it never equals this value.
pub const CAUSE_PANIC: u32 = 0xFFFF_FFFF;

/// Adapter diagnostics, the INFO tail (link sec 4.1): `reset(1) phase(1)
/// crash_seq(4) cause(4) pc(4) addr(4) hse_fail(4) resets(4)
/// uptime_ms(4)`.
///
/// The crash fields describe the last synchronous exception the adapter
/// trapped, or its last panic. They persist across resets until the next
/// exception or panic overwrites them. A chip-less server, such as a
/// simulation, reports all zeros. For a trap on a RISC-V chip, `cause`,
/// `pc` and `addr` are the trap's `mcause`, `mepc` and `mtval`. For a
/// panic, `cause` is [`CAUSE_PANIC`] and `pc` and `addr` are two return
/// addresses.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Default)]
pub struct Diag {
    /// The reset-cause flags read at the adapter's boot (`RESET_*`). Each
    /// boot reports only the resets since the one before.
    pub reset: u8,
    /// Where the adapter's main loop stood when that reset hit (`PHASE_*`).
    pub phase: u8,
    /// The number of exceptions trapped and panics. 0 means none on record.
    pub crash_seq: u32,
    /// The cause of the last trapped exception, as the chip codes it, or
    /// [`CAUSE_PANIC`].
    pub cause: u32,
    /// The address of the instruction that trapped. For a panic, the return
    /// address in the code that panicked, 0 when unknown.
    pub pc: u32,
    /// The faulting address or other value the trap reports, 0 when it
    /// reports none. For a panic, the return address in the core panic
    /// function, 0 when unknown.
    pub addr: u32,
    /// Crystal start failures.
    pub hse_fail: u32,
    /// Resets since the last power-on.
    pub resets: u32,
    /// Time since boot, stamped per INFO. It wraps at about 49 days. A value
    /// shorter than the time since the client last saw the adapter means
    /// the adapter restarted.
    pub uptime_ms: u32,
}

/// Byte length of the INFO tail.
pub const DIAG_LEN: usize = 30;

/// GET_INFO's result (link sec 4.1).
#[derive(Debug, Clone, Copy, PartialEq, Eq, Default)]
pub struct Info {
    /// The features the adapter has (`FEATURE_*`).
    pub features: u16,
    /// Adapter ticks per microsecond, the unit of every tick in a result
    /// (link sec 3.4).
    pub ticks_per_us: u32,
    /// The largest request the adapter accepts, `len` included.
    pub max_request: u16,
    /// The largest response the adapter sends, `len` included.
    pub max_response: u16,
    /// The largest tinyboot data in one frame, either direction. 0 without
    /// `FEATURE_TINYBOOT`.
    pub max_tb_payload: u16,
    /// The bus mode (`MODE_*`).
    pub mode: u8,
    /// The bus rate in bits per second.
    pub bps: u32,
    /// The response deadline the reply windows are sized from (link sec
    /// 6.4).
    pub deadline_us: u16,
    /// Adapter health.
    pub diag: Diag,
}

/// Byte length of the INFO result.
pub const INFO_LEN: usize = 19 + DIAG_LEN;

impl Info {
    /// Writes the INFO result to the front of `dst` and returns its length,
    /// [`INFO_LEN`].
    ///
    /// # Errors
    ///
    /// [`Error::DoesNotFit`] when `dst` is shorter than [`INFO_LEN`].
    pub fn write(&self, dst: &mut [u8]) -> Result<usize, Error> {
        let dst = dst.first_chunk_mut::<INFO_LEN>().ok_or(Error::DoesNotFit)?;
        let mut w = Writer(dst, 0);
        w.u16(self.features);
        w.u32(self.ticks_per_us);
        w.u16(self.max_request);
        w.u16(self.max_response);
        w.u16(self.max_tb_payload);
        w.u8(self.mode);
        w.u32(self.bps);
        w.u16(self.deadline_us);
        let d = &self.diag;
        w.u8(d.reset);
        w.u8(d.phase);
        for v in [
            d.crash_seq,
            d.cause,
            d.pc,
            d.addr,
            d.hse_fail,
            d.resets,
            d.uptime_ms,
        ] {
            w.u32(v);
        }
        Ok(w.1)
    }

    /// Reads an INFO result. Returns `None` unless `src` is exactly one.
    pub fn parse(src: &[u8]) -> Option<Self> {
        let mut r = Reader(<&[u8; INFO_LEN]>::try_from(src).ok()?, 0);
        Some(Self {
            features: r.u16(),
            ticks_per_us: r.u32(),
            max_request: r.u16(),
            max_response: r.u16(),
            max_tb_payload: r.u16(),
            mode: r.u8(),
            bps: r.u32(),
            deadline_us: r.u16(),
            diag: Diag {
                reset: r.u8(),
                phase: r.u8(),
                crash_seq: r.u32(),
                cause: r.u32(),
                pc: r.u32(),
                addr: r.u32(),
                hse_fail: r.u32(),
                resets: r.u32(),
                uptime_ms: r.u32(),
            },
        })
    }
}

/// An exchange's result (link sec 6.2): `outcome(1) slot(1) tick(4)
/// frames(2) garble(2) flags(1) laps(2)`. OSC_EXCHANGE, OSC_RESCUE and
/// TB_EXCHANGE answer with it.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct ExchangeResult {
    /// How the exchange ended. `TIMEOUT` carries the slot of the reply that
    /// never came.
    pub outcome: Outcome,
    /// The adapter tick at which the exchange finished.
    pub tick: u32,
    /// Clean frames delivered.
    pub frames: u16,
    /// Received bytes that formed no clean frame.
    pub garble: u16,
    /// Garble arrived after the last clean frame.
    pub trailing: bool,
    /// Whole receive buffers lost before the adapter read them.
    pub laps: u16,
}

/// Byte length of an exchange result.
pub const EXCHANGE_LEN: usize = 13;

impl ExchangeResult {
    /// Writes the exchange result to the front of `dst` and returns its
    /// length, [`EXCHANGE_LEN`].
    ///
    /// # Errors
    ///
    /// [`Error::DoesNotFit`] when `dst` is shorter than [`EXCHANGE_LEN`].
    pub fn write(&self, dst: &mut [u8]) -> Result<usize, Error> {
        let dst = dst
            .first_chunk_mut::<EXCHANGE_LEN>()
            .ok_or(Error::DoesNotFit)?;
        let (outcome, slot) = match self.outcome {
            Outcome::Sent => (OUTCOME_SENT, 0),
            Outcome::Complete => (OUTCOME_COMPLETE, 0),
            Outcome::Timeout { slot } => (OUTCOME_TIMEOUT, slot),
        };
        let mut w = Writer(dst, 0);
        w.u8(outcome);
        w.u8(slot);
        w.u32(self.tick);
        w.u16(self.frames);
        w.u16(self.garble);
        w.u8(if self.trailing {
            FLAG_GARBLE_AFTER_LAST_FRAME
        } else {
            0
        });
        w.u16(self.laps);
        Ok(w.1)
    }

    /// Reads an exchange result. Returns `None` unless `src` is exactly one
    /// with a defined outcome.
    pub fn parse(src: &[u8]) -> Option<Self> {
        let mut r = Reader(<&[u8; EXCHANGE_LEN]>::try_from(src).ok()?, 0);
        let outcome = r.u8();
        let slot = r.u8();
        let outcome = match outcome {
            OUTCOME_SENT => Outcome::Sent,
            OUTCOME_COMPLETE => Outcome::Complete,
            OUTCOME_TIMEOUT => Outcome::Timeout { slot },
            _ => return None,
        };
        Some(Self {
            outcome,
            tick: r.u32(),
            frames: r.u16(),
            garble: r.u16(),
            trailing: r.u8() & FLAG_GARBLE_AFTER_LAST_FRAME != 0,
            laps: r.u16(),
        })
    }
}

/// A record or a result that does not fit in the room it is built in.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum Error {
    /// The record or the result is longer than its room.
    DoesNotFit,
}

impl core::fmt::Display for Error {
    fn fmt(&self, f: &mut core::fmt::Formatter<'_>) -> core::fmt::Result {
        match self {
            Error::DoesNotFit => f.write_str("the record does not fit in its room"),
        }
    }
}

impl core::error::Error for Error {}

/// Writes the header of a record whose body (after the header) is
/// `body_len` bytes.
#[inline(always)]
fn seal(head: &mut [u8; HEADER], kind: u8, seq: u16, body_len: usize) {
    let [l0, l1] = ((HEADER - 2 + body_len) as u16).to_le_bytes();
    let [s0, s1] = seq.to_le_bytes();
    *head = [l0, l1, kind, s0, s1];
}

/// Builds a request record of `kind` on `seq` with `body` (link sec 3) at
/// the front of `dst` and returns it, `len` included.
///
/// The body's layout per kind is in link sec 4 to 9.
///
/// # Errors
///
/// [`Error::DoesNotFit`] when `dst` is shorter than `HEADER + body.len()`.
pub fn request<'a>(dst: &'a mut [u8], kind: u8, seq: u16, body: &[u8]) -> Result<&'a [u8], Error> {
    let rec = dst
        .get_mut(..HEADER + body.len())
        .ok_or(Error::DoesNotFit)?;
    let (head, tail) = rec
        .split_first_chunk_mut::<HEADER>()
        .ok_or(Error::DoesNotFit)?;
    tail.copy_from_slice(body);
    seal(head, kind, seq, body.len());
    Ok(rec)
}

/// Builds a DONE record on `seq` that echoes the request kind `req` (link
/// sec 3.2) and returns it, `len` included.
///
/// `result` writes the kind's result into the slice it is handed and
/// returns the result's length.
///
/// # Errors
///
/// [`Error::DoesNotFit`] when `dst` is too short for the record, when
/// `result` fails, or when it returns a length past its slice.
pub fn done(
    dst: &mut [u8],
    seq: u16,
    req: u8,
    result: impl FnOnce(&mut [u8]) -> Result<usize, Error>,
) -> Result<&[u8], Error> {
    let (head, rest) = dst
        .split_first_chunk_mut::<{ HEADER + 1 }>()
        .ok_or(Error::DoesNotFit)?;
    let n = result(rest)?;
    if n > rest.len() {
        return Err(Error::DoesNotFit);
    }
    let (h, k) = head
        .split_first_chunk_mut::<HEADER>()
        .ok_or(Error::DoesNotFit)?;
    k[0] = req;
    seal(h, DONE, seq, 1 + n);
    dst.get(..HEADER + 1 + n).ok_or(Error::DoesNotFit)
}

/// Builds an ERROR record on `seq` that echoes the request kind `req` with
/// `code` (link sec 3.2) and returns it, `len` included.
///
/// # Errors
///
/// [`Error::DoesNotFit`] when `dst` is shorter than 7 bytes.
pub fn error(dst: &mut [u8], seq: u16, req: u8, code: u8) -> Result<&[u8], Error> {
    let rec = dst
        .first_chunk_mut::<{ HEADER + 2 }>()
        .ok_or(Error::DoesNotFit)?;
    let (h, body) = rec
        .split_first_chunk_mut::<HEADER>()
        .ok_or(Error::DoesNotFit)?;
    *body.first_chunk_mut::<2>().ok_or(Error::DoesNotFit)? = [req, code];
    seal(h, ERROR, seq, 2);
    Ok(&rec[..])
}

/// Builds a FRAME record of `F` fixed body bytes followed by `tail`.
#[inline(always)]
fn frame_of<'a, const F: usize>(
    dst: &'a mut [u8],
    seq: u16,
    fields: [u8; F],
    tail: Region<'_, u8>,
) -> Result<&'a [u8], Error> {
    let n = tail.len();
    let rec = dst.get_mut(..HEADER + F + n).ok_or(Error::DoesNotFit)?;
    let (head, body) = rec
        .split_first_chunk_mut::<HEADER>()
        .ok_or(Error::DoesNotFit)?;
    let (f, rest) = body.split_first_chunk_mut::<F>().ok_or(Error::DoesNotFit)?;
    *f = fields;
    if tail.copy_to(rest) != n {
        return Err(Error::DoesNotFit);
    }
    seal(head, FRAME, seq, F + n);
    Ok(rec)
}

/// Builds a FRAME record, `slot(1) frame` (link sec 3.2), and returns it,
/// `len` included.
///
/// The frame arrives as a region, such as a span of a receive ring that
/// wraps its end, or a slice through `Region::from`.
///
/// # Errors
///
/// [`Error::DoesNotFit`] when `dst` is too short for the record.
pub fn frame<'a>(
    dst: &'a mut [u8],
    seq: u16,
    slot: u8,
    frame: Region<'_, u8>,
) -> Result<&'a [u8], Error> {
    frame_of(dst, seq, [slot], frame)
}

/// Builds an osc FRAME record, `slot(1) id(1) inst(1) payload` (link sec
/// 6.1), and returns it, `len` included.
///
/// The payload arrives as a region, as in [`frame`].
///
/// # Errors
///
/// [`Error::DoesNotFit`] when `dst` is too short for the record.
pub fn osc_frame<'a>(
    dst: &'a mut [u8],
    seq: u16,
    slot: u8,
    id: u8,
    inst: u8,
    payload: Region<'_, u8>,
) -> Result<&'a [u8], Error> {
    frame_of(dst, seq, [slot, id, inst], payload)
}

/// Builds a tinyboot FRAME record, `slot(1) cmd(1) status(1) addr(3 LE)
/// flags(1) data` (link sec 7.1), and returns it, `len` included.
///
/// The data arrives as a region, as in [`frame`]. Only the low 24 bits of
/// `addr` are sent.
///
/// # Errors
///
/// [`Error::DoesNotFit`] when `dst` is too short for the record.
#[allow(clippy::too_many_arguments)]
pub fn tb_frame<'a>(
    dst: &'a mut [u8],
    seq: u16,
    slot: u8,
    cmd: u8,
    status: u8,
    addr: u32,
    flags: u8,
    data: Region<'_, u8>,
) -> Result<&'a [u8], Error> {
    let [a0, a1, a2, _] = addr.to_le_bytes();
    frame_of(dst, seq, [slot, cmd, status, a0, a1, a2, flags], data)
}

/// Writes EDGE_DRAIN's result, `flags(1) now(4) fall_n(1) rise_n(1)
/// falls(fall_n x 2) rises(rise_n x 2)` (link sec 9), to the front of `dst`
/// and returns its length.
///
/// Edge ticks are the low 16 bits of the adapter tick, each list in capture
/// order. `now` is the drain's 32-bit tick. `flags` bit 0 is `overflow`.
///
/// # Errors
///
/// [`Error::DoesNotFit`] when `dst` is too short for the result.
pub fn write_edges(
    dst: &mut [u8],
    overflow: bool,
    now: u32,
    falls: &[u16],
    rises: &[u16],
) -> Result<usize, Error> {
    let n = 7 + 2 * (falls.len() + rises.len());
    let dst = dst.get_mut(..n).ok_or(Error::DoesNotFit)?;
    let (head, ticks) = dst.split_first_chunk_mut::<7>().ok_or(Error::DoesNotFit)?;
    let [n0, n1, n2, n3] = now.to_le_bytes();
    *head = [
        overflow as u8,
        n0,
        n1,
        n2,
        n3,
        falls.len() as u8,
        rises.len() as u8,
    ];
    let (pairs, _) = ticks.as_chunks_mut::<2>();
    for (d, t) in pairs.iter_mut().zip(falls.iter().chain(rises)) {
        *d = t.to_le_bytes();
    }
    Ok(n)
}

/// One record split at its envelope, either direction (link sec 3).
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct Record<'a> {
    /// The record kind. Requests use `0x00..=0x7F`, responses
    /// `0x80..=0xFF`.
    pub kind: u8,
    /// The request's sequence number, echoed by every response to it.
    pub seq: u16,
    /// Everything after the header.
    pub body: &'a [u8],
}

/// A record's `len` counts fewer than the 3 bytes of `kind` and `seq`
/// (link sec 3.3).
///
/// A length-prefixed stream has no resync point after it. A client opens a
/// new session (link sec 2).
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct Malformed;

impl<'a> Record<'a> {
    /// Splits the first record off the front of `src`.
    ///
    /// Returns the record and the number of bytes it takes in `src`, `len`
    /// included, or `None` while `src` holds less than one whole record.
    ///
    /// # Errors
    ///
    /// Returns [`Malformed`] when the `len` field is below 3.
    pub fn parse(src: &'a [u8]) -> Result<Option<(Self, usize)>, Malformed> {
        if src.len() < 2 {
            return Ok(None);
        }
        let len = u16::from_le_bytes([src[0], src[1]]) as usize;
        if len < HEADER - 2 {
            return Err(Malformed);
        }
        if src.len() < 2 + len {
            return Ok(None);
        }
        let record = Self {
            kind: src[2],
            seq: u16::from_le_bytes([src[3], src[4]]),
            body: &src[HEADER..2 + len],
        };
        Ok(Some((record, 2 + len)))
    }
}

/// A response record's body, by kind (link sec 3.2).
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum Response<'a> {
    /// One clean frame received from the bus. Its layout depends on the
    /// protocol: `id(1) inst(1) payload` for osc (link sec 6.1), `cmd(1)
    /// status(1) addr(3) flags(1) data` for tinyboot (link sec 7.1).
    Frame {
        /// The reply's position: 0 for a single reply, the list position in
        /// a group read chain, the arrival order under collect, a wrapping
        /// arrival index in a telemetry stream.
        slot: u8,
        /// The frame, CRC checked and framing stripped.
        bytes: &'a [u8],
    },
    /// The last record for a request: the request's kind and its result.
    Done {
        /// The request kind it answers.
        kind: u8,
        /// The kind's result (link sec 4 to 9).
        result: &'a [u8],
    },
    /// The last record for a request that failed.
    Error {
        /// The request kind it answers, or [`KIND_NONE`].
        kind: u8,
        /// The `ERR_*` code.
        code: u8,
    },
}

impl<'a> Response<'a> {
    /// Reads a response record's body.
    ///
    /// Returns `None` for a request kind, an undefined response kind or a
    /// body that does not fit the kind.
    pub fn parse(record: &Record<'a>) -> Option<Self> {
        Some(match (record.kind, record.body) {
            (FRAME, [slot, bytes @ ..]) => Self::Frame { slot: *slot, bytes },
            (DONE, [kind, result @ ..]) => Self::Done {
                kind: *kind,
                result,
            },
            (ERROR, &[kind, code]) => Self::Error { kind, code },
            _ => return None,
        })
    }
}

/// Writes fields into a fixed array. Every field's offset is a constant
/// once the calls are inlined, so no index is checked at run time.
struct Writer<'a, const N: usize>(&'a mut [u8; N], usize);

impl<const N: usize> Writer<'_, N> {
    #[inline(always)]
    fn put<const K: usize>(&mut self, v: [u8; K]) {
        self.0[self.1..self.1 + K].copy_from_slice(&v);
        self.1 += K;
    }
    #[inline(always)]
    fn u8(&mut self, v: u8) {
        self.put([v]);
    }
    #[inline(always)]
    fn u16(&mut self, v: u16) {
        self.put(v.to_le_bytes());
    }
    #[inline(always)]
    fn u32(&mut self, v: u32) {
        self.put(v.to_le_bytes());
    }
}

/// Reads fields from a fixed array, as [`Writer`] writes them.
struct Reader<'a, const N: usize>(&'a [u8; N], usize);

impl<const N: usize> Reader<'_, N> {
    #[inline(always)]
    fn get<const K: usize>(&mut self) -> [u8; K] {
        let mut v = [0; K];
        v.copy_from_slice(&self.0[self.1..self.1 + K]);
        self.1 += K;
        v
    }
    #[inline(always)]
    fn u8(&mut self) -> u8 {
        let [v] = self.get();
        v
    }
    #[inline(always)]
    fn u16(&mut self) -> u16 {
        u16::from_le_bytes(self.get())
    }
    #[inline(always)]
    fn u32(&mut self) -> u32 {
        u32::from_le_bytes(self.get())
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    fn region(bytes: &[u8]) -> Region<'_, u8> {
        Region::from(bytes)
    }

    #[test]
    fn the_osc_mode_ranges_hold_the_osc_requests_and_the_wire_ops() {
        for kind in [OSC_EXCHANGE, OSC_RESCUE, OSC_DEADLINE] {
            assert!(OSC_KINDS.contains(&kind));
        }
        for kind in [WIRE_SEND, WIRE_BURST, WIRE_PULSE, WIRE_TRAIN, WIRE_BAUD] {
            assert!(WIRE_OPS.contains(&kind));
        }
        for kind in [
            GET_INFO,
            RAILS,
            ADAPTER_IAP,
            SET_BUS,
            TB_EXCHANGE,
            EDGE_DRAIN,
        ] {
            assert!(!OSC_KINDS.contains(&kind) && !WIRE_OPS.contains(&kind));
        }
    }

    #[test]
    fn info_round_trips() {
        let info = Info {
            features: FEATURE_RAILS | FEATURE_INSTRUMENT,
            ticks_per_us: 18,
            max_request: 512,
            max_response: 300,
            max_tb_payload: 240,
            mode: MODE_TINYBOOT,
            bps: 500_000,
            deadline_us: 1000,
            diag: Diag {
                reset: RESET_IWDG,
                phase: PHASE_PUMP,
                crash_seq: 3,
                cause: 5,
                pc: 0x2a1c,
                addr: 0x2000_4000,
                hse_fail: 1,
                resets: 4,
                uptime_ms: 3_733_000,
            },
        };
        let mut buf = [0u8; INFO_LEN];
        assert_eq!(info.write(&mut buf), Ok(INFO_LEN));
        assert_eq!(Info::parse(&buf), Some(info));
        assert_eq!(Info::parse(&buf[1..]), None);
    }

    #[test]
    fn exchange_result_round_trips() {
        let r = ExchangeResult {
            outcome: Outcome::Timeout { slot: 2 },
            tick: 7,
            frames: 12,
            garble: 188,
            trailing: true,
            laps: 2,
        };
        let mut buf = [0u8; EXCHANGE_LEN];
        assert_eq!(r.write(&mut buf), Ok(EXCHANGE_LEN));
        assert_eq!(buf[..2], [OUTCOME_TIMEOUT, 2]);
        assert_eq!(ExchangeResult::parse(&buf), Some(r));
    }

    #[test]
    fn responses_carry_the_envelope() {
        let mut buf = [0u8; 32];
        assert_eq!(
            error(&mut buf, 0x1234, OSC_EXCHANGE, ERR_BUSY).unwrap(),
            [5, 0, ERROR, 0x34, 0x12, OSC_EXCHANGE, ERR_BUSY]
        );
        assert_eq!(
            done(&mut buf, 7, RAILS, |r| {
                r[0] = 0b01;
                Ok(1)
            })
            .unwrap(),
            [5, 0, DONE, 7, 0, RAILS, 0b01]
        );
        assert_eq!(
            osc_frame(&mut buf, 7, 0, 5, 0x80, region(&[1, 2, 3])).unwrap(),
            [9, 0, FRAME, 7, 0, 0, 5, 0x80, 1, 2, 3]
        );
    }

    #[test]
    fn tb_frame_lays_out_the_tinyboot_body() {
        let mut buf = [0u8; 32];
        assert_eq!(
            tb_frame(
                &mut buf,
                7,
                1,
                3,
                2,
                0x0008_0400,
                0x80,
                region(&[0xDE, 0xAD])
            )
            .unwrap(),
            [
                12, 0, FRAME, 7, 0, 1, 3, 2, 0x00, 0x04, 0x08, 0x80, 0xDE, 0xAD
            ]
        );
    }

    /// Splits `bytes` as exactly one record.
    fn one(bytes: &[u8]) -> Record<'_> {
        let (r, n) = Record::parse(bytes).unwrap().unwrap();
        assert_eq!(n, bytes.len());
        r
    }

    #[test]
    fn every_request_kind_round_trips() {
        let kinds: [(u8, &[u8]); 16] = [
            (GET_INFO, &[]),
            (RAILS, &[0b01, 0b11]),
            (ADAPTER_IAP, &[]),
            (SET_BUS, &[MODE_OSC, 0x80, 0x84, 0x1E, 0x00]),
            (
                OSC_EXCHANGE,
                &[EXCHANGE_STREAM, 1, 2, 0x10, 0x27, 0, 0, 9, 8],
            ),
            (OSC_RESCUE, &[]),
            (OSC_DEADLINE, &[0xE8, 0x03]),
            (
                TB_EXCHANGE,
                &[EXPECT_ONE, 0x88, 0x13, 0, 0, 3, 0, 4, 8, 0, 0xAB],
            ),
            (WIRE_SEND, &[0xFF, 0x01]),
            (WIRE_BURST, &[2, 0xFF, 0x01, 1, 0x7E]),
            (WIRE_PULSE, &[0xE8, 0x03]),
            (WIRE_TRAIN, &[0x64, 0x00, 4, 0xFF, 0x01]),
            (WIRE_BAUD, &[0x40, 0x42, 0x0F, 0x00]),
            (EDGE_DRAIN, &[64]),
            (CAPTURE_RESET, &[]),
            (ADAPTER_PANIC, &[]),
        ];
        let mut buf = [0u8; 32];
        for (i, (kind, body)) in kinds.into_iter().enumerate() {
            let seq = 0x0100 + i as u16;
            let bytes = request(&mut buf, kind, seq, body).unwrap();
            assert_eq!(bytes.len(), HEADER + body.len());
            assert_eq!(
                bytes[..HEADER],
                [3 + body.len() as u8, 0, kind, i as u8, 0x01]
            );
            assert_eq!(one(bytes), Record { kind, seq, body });
            assert_eq!(
                Response::parse(&one(bytes)),
                None,
                "a request is no response"
            );
        }
    }

    #[test]
    fn every_response_kind_round_trips() {
        let mut buf = [0u8; 32];
        let r = one(frame(&mut buf, 3, 4, region(&[1, 2, 3])).unwrap());
        assert_eq!((r.kind, r.seq), (FRAME, 3));
        assert_eq!(
            Response::parse(&r),
            Some(Response::Frame {
                slot: 4,
                bytes: &[1, 2, 3]
            })
        );

        let r = one(osc_frame(&mut buf, 3, 0, 5, 0x80, region(&[9])).unwrap());
        assert_eq!(
            Response::parse(&r),
            Some(Response::Frame {
                slot: 0,
                bytes: &[5, 0x80, 9]
            })
        );

        let r = one(tb_frame(&mut buf, 3, 1, 0x02, 0x01, 0x0012_3456, 0, region(&[7])).unwrap());
        assert_eq!(
            Response::parse(&r),
            Some(Response::Frame {
                slot: 1,
                bytes: &[0x02, 0x01, 0x56, 0x34, 0x12, 0, 7]
            })
        );

        let x = ExchangeResult {
            outcome: Outcome::Complete,
            tick: 0xDEAD_BEEF,
            frames: 1,
            garble: 0,
            trailing: false,
            laps: 0,
        };
        let r = one(done(&mut buf, 3, OSC_EXCHANGE, |dst| x.write(dst)).unwrap());
        let Some(Response::Done { kind, result }) = Response::parse(&r) else {
            panic!("not a DONE: {r:?}");
        };
        assert_eq!(kind, OSC_EXCHANGE);
        assert_eq!(ExchangeResult::parse(result), Some(x));

        let r = one(done(&mut buf, 3, ADAPTER_IAP, |_| Ok(0)).unwrap());
        assert_eq!(
            Response::parse(&r),
            Some(Response::Done {
                kind: ADAPTER_IAP,
                result: &[]
            })
        );

        let r = one(error(&mut buf, SEQ_NONE, KIND_NONE, ERR_FRAMING).unwrap());
        assert_eq!(r.seq, SEQ_NONE);
        assert_eq!(
            Response::parse(&r),
            Some(Response::Error {
                kind: KIND_NONE,
                code: ERR_FRAMING
            })
        );
    }

    #[test]
    fn edges_lay_out_both_polarities() {
        let mut buf = [0u8; 16];
        let n = write_edges(&mut buf, true, 0x0403_0201, &[0x1234], &[0x5678, 0x9ABC]).unwrap();
        assert_eq!(
            buf[..n],
            [
                1, 0x01, 0x02, 0x03, 0x04, 1, 2, 0x34, 0x12, 0x78, 0x56, 0xBC, 0x9A
            ]
        );
    }

    #[test]
    fn a_frame_across_the_ring_end_keeps_the_order() {
        static mut RING: [u8; 8] = [0, 1, 2, 3, 4, 5, 6, 7];
        // SAFETY: nothing writes `RING`.
        let ring = unsafe { dma_buffers::ring::Ring::from_ptr(&raw const RING) };
        let mut buf = [0u8; 16];
        assert_eq!(
            osc_frame(&mut buf, 7, 0, 5, 0x80, ring.region(6, 4)).unwrap(),
            [10, 0, FRAME, 7, 0, 0, 5, 0x80, 6, 7, 0, 1]
        );
    }

    #[test]
    fn a_record_past_its_room_does_not_fit() {
        let mut buf = [0u8; 12];
        let fits = Err(Error::DoesNotFit);
        assert_eq!(error(&mut buf[..6], 1, RAILS, ERR_BUSY), fits);
        assert_eq!(done(&mut buf[..5], 1, RAILS, |_| Ok(0)), fits);
        assert_eq!(done(&mut buf, 1, RAILS, |r| Ok(r.len() + 1)), fits);
        assert_eq!(
            done(&mut buf, 1, GET_INFO, |r| Info::default().write(r)),
            fits
        );
        assert_eq!(request(&mut buf, GET_INFO, 1, &[0; 8]), fits);
        let payload = region(&[1, 2, 3, 4, 5]);
        assert_eq!(osc_frame(&mut buf, 1, 0, 5, 0x80, payload), fits);
        let payload = region(&[1, 2, 3, 4]);
        assert_eq!(
            osc_frame(&mut buf, 1, 0, 5, 0x80, payload).map(<[u8]>::len),
            Ok(12)
        );
        assert_eq!(
            write_edges(&mut buf, false, 0, &[1, 2], &[3]),
            Err(Error::DoesNotFit)
        );
        assert_eq!(write_edges(&mut buf, false, 0, &[1], &[2]), Ok(11));
    }

    #[test]
    fn a_record_splits_off_a_stream_only_when_whole() {
        let mut buf = [0u8; 32];
        let mut stream = [0u8; 32];
        let a = error(&mut buf, 1, RAILS, ERR_UNSUPPORTED).unwrap().len();
        stream[..a].copy_from_slice(&buf[..a]);
        let b = done(&mut buf, 2, GET_INFO, |_| Ok(0)).unwrap().len();
        stream[a..a + b].copy_from_slice(&buf[..b]);

        assert_eq!(Record::parse(&stream[..1]), Ok(None));
        assert_eq!(Record::parse(&stream[..a - 1]), Ok(None));
        let (first, n) = Record::parse(&stream[..a + b]).unwrap().unwrap();
        assert_eq!((first.kind, first.seq, n), (ERROR, 1, a));
        let (second, m) = Record::parse(&stream[n..a + b]).unwrap().unwrap();
        assert_eq!((second.kind, second.seq, m), (DONE, 2, b));
    }

    #[test]
    fn a_len_below_kind_and_seq_is_malformed() {
        assert_eq!(Record::parse(&[2, 0, DONE, 0]), Err(Malformed));
        assert_eq!(Record::parse(&[0, 0]), Err(Malformed));
    }

    #[test]
    fn a_body_that_does_not_fit_its_kind_is_no_response() {
        for (kind, body) in [
            (FRAME, &[][..]),
            (DONE, &[]),
            (ERROR, &[1]),
            (ERROR, &[1, 2, 3]),
        ] {
            let r = Record { kind, seq: 0, body };
            assert_eq!(Response::parse(&r), None, "{kind:#04x} {body:?}");
        }
        let r = Record {
            kind: 0x83,
            seq: 0,
            body: &[0, 0],
        };
        assert_eq!(Response::parse(&r), None);
    }
}
