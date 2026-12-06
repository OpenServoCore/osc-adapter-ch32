//! Endpoints provider: binds `Endpoints` to the USBHS device controller,
//! endpoint 0 and the bulk pair on endpoint 1, and owns the three buffers
//! the controller reads and writes: endpoint 0's, the request buffer every
//! bulk OUT packet is written into and the IN storage every bulk IN packet
//! is sent from. No interrupt vector: the
//! main loop polls the flags, and the controller's `int_busy` auto-NAK
//! holds the host off while a transfer flag waits for service (RM sec
//! 22.2.1.1). The manual does not say whether the controller also answers
//! NAK on endpoint 1 while only a SETUP's flag is set. On a CH32V305, 200
//! streamed bursts all arrived whole with control requests sent in a loop
//! beside them.

use core::cell::SyncUnsafeCell;
use core::ops::Range;

use ch32_metapac::usbhs::regs::EpConfig;
use ch32_metapac::usbhs::vals::{EpRxResponse, EpTog, EpTxResponse, SpeedType, UsbToken};
use osc_adapter_core::pipe::{EP0_MPS, IN_QUEUE_LEN, REQUEST_BUFFER_LEN};
use osc_adapter_core::traits::{self, UsbEvent};

use crate::hal::usbhs::{self, dregs, regs};

/// Endpoint 1 in the pac's per-endpoint fields that start at endpoint 1
/// (the DMA addresses and the enables). The control and length registers
/// start at endpoint 0 and take the endpoint number.
const EP1_IDX: usize = 0;

/// ESIG 96-bit UID (RM: 0x1FFFF7E8), the serial string source.
const UID_BASE: *const u32 = 0x1FFF_F7E8 as *const u32;

// Endpoint DMA addresses must be word-aligned (RM sec 22.2.2.5).
//
// The statics end below the crash record, which the adapter image places
// 16 KB into RAM (`osc-crash.x` asserts `_ebss <= ORIGIN(CRASH)`). The
// request buffer and the IN queue take 6 KB of the 16.
#[repr(align(4))]
struct DmaBuf<const N: usize>([u8; N]);

/// One buffer serves both directions of endpoint 0. Control transfers are
/// strictly sequential, so the reuse is safe.
static EP0_BUF: SyncUnsafeCell<DmaBuf<EP0_MPS>> = SyncUnsafeCell::new(DmaBuf([0; EP0_MPS]));
/// The pipe's request buffer: the endpoint's RX DMA address points into it
/// for every packet, and the USART TX DMA sends each frame from it.
static EP1_REQUESTS: SyncUnsafeCell<DmaBuf<REQUEST_BUFFER_LEN>> =
    SyncUnsafeCell::new(DmaBuf([0; REQUEST_BUFFER_LEN]));

/// The first byte of the request buffer. No reference to the whole buffer
/// is ever made: the main loop and the engine's vectors hold slices of it
/// at once.
fn requests_base() -> *mut u8 {
    // SAFETY: the static's pointer is always valid, and `&raw` makes no
    // reference.
    unsafe { (&raw mut (*EP1_REQUESTS.get()).0).cast() }
}

/// The request buffer's bytes at `range`, for the bus's frame store.
pub(crate) fn requests(range: Range<usize>) -> &'static mut [u8] {
    assert!(range.start <= range.end && range.end <= REQUEST_BUFFER_LEN);
    // SAFETY: in bounds by the assert. The slice covers `range` only, and
    // each caller asks only for bytes it owns at that moment, so no two
    // live slices share a byte whichever context holds them. The server
    // owns the requests the pipe hands it, from the hand-over until it
    // reports what it took. The engine owns a request's frame, up to the
    // CRC 2 bytes behind the request, from its submit until the wire lets
    // go of it, and its vectors touch no other byte. The pipe moves only
    // bytes outside both (`move_request`) and makes no slice. The
    // controller writes only the packet of room behind the RX address,
    // which no owner holds while the endpoint accepts, and nothing while
    // the endpoint is parked, provided a refused packet is not written
    // (`out_park`).
    unsafe { core::slice::from_raw_parts_mut(requests_base().add(range.start), range.len()) }
}

/// The pipe's IN queue: the endpoint's TX DMA address points into it for
/// every packet.
static EP1_IN_QUEUE: SyncUnsafeCell<DmaBuf<IN_QUEUE_LEN>> =
    SyncUnsafeCell::new(DmaBuf([0; IN_QUEUE_LEN]));

/// The UID's three words as bytes, each word most significant byte first,
/// so the serial string reads each word as one hex number.
fn uid_bytes(words: [u32; 3]) -> [u8; 12] {
    core::array::from_fn(|i| words[i / 4].to_be_bytes()[i % 4])
}

fn tog(data1: bool) -> EpTog {
    if data1 { EpTog::DATA1 } else { EpTog::DATA0 }
}

/// Production binding to the USBHS device controller.
pub struct Endpoints {
    /// The address of a SET_ADDRESS whose status stage is still to come.
    /// The controller takes a new address at once, so it is written after
    /// the status stage.
    address: Option<u8>,
}

impl Endpoints {
    /// The binding, with no address held.
    ///
    /// # Safety
    ///
    /// A program makes at most one. The binding hands out the static
    /// endpoint 0 buffer, request buffer and IN storage, so a second one
    /// aliases them.
    pub const unsafe fn new() -> Self {
        Self { address: None }
    }

    /// Brings the controller up in device mode, polled, with auto-NAK. The
    /// USBHS PHY clock (`Clocks::init`) must be running.
    pub fn init() {
        usbhs::init_device();
    }

    /// Returns the chip's 96-bit unique ID, the serial number the
    /// descriptors report.
    pub fn uid() -> [u8; 12] {
        // SAFETY: ESIG is a read-only factory region, always mapped.
        uid_bytes(core::array::from_fn(|w| unsafe {
            UID_BASE.add(w).read_volatile()
        }))
    }

    fn ep0_buf() -> &'static mut [u8; EP0_MPS] {
        // SAFETY: main-loop-only access (the controller has no vector), and
        // the controller touches the buffer only for an armed transfer or a
        // SETUP, which the driver never overlaps with a write here.
        let buf: &'static mut DmaBuf<EP0_MPS> = unsafe { &mut *EP0_BUF.get() };
        &mut buf.0
    }
}

impl traits::Endpoints for Endpoints {
    const HIGH_SPEED_CAPABLE: bool = true;
    /// The endpoint DMA addresses are word-aligned (RM sec 22.2.2.5 for IN,
    /// sec 22.2.2.6 for OUT).
    const PACKET_ALIGN: usize = 4;

    fn next_event(&mut self) -> Option<UsbEvent> {
        let r = regs();
        let flag = r.int_fg().read();
        if flag.bus_rst() {
            return Some(UsbEvent::BusReset);
        }
        // A transfer flag set beside the SETUP flag is served first: its
        // transaction ended on the bus before the SETUP's, so it belongs to
        // the session the SETUP may close.
        if flag.transfer() {
            let st = r.int_st().read();
            let ep = st.endp();
            // An endpoint 0 transfer beside a SETUP ends the control
            // transfer that SETUP aborts, so it is retired unserved.
            let aborted = ep == 0 && flag.setup_act();
            match st.token() {
                UsbToken::IN if !aborted => return Some(UsbEvent::InComplete { ep }),
                UsbToken::OUT if !aborted => {
                    return Some(UsbEvent::OutComplete {
                        ep,
                        len: r.rx_len().read() as usize,
                        toggle_ok: st.tog_ok(),
                    });
                }
                _ => r.int_fg().write(|w| w.set_transfer(true)),
            }
            return None;
        }
        if flag.setup_act() {
            self.address = None;
            let mut setup = [0u8; 8];
            setup.copy_from_slice(&Self::ep0_buf()[..8]);
            return Some(UsbEvent::Setup(setup));
        }
        if flag.suspend() {
            r.int_fg().write(|w| w.set_suspend(true));
        }
        None
    }

    fn finish(&mut self, event: UsbEvent) {
        let r = regs();
        // Each flag alone: another set beside it is served on a later poll.
        match event {
            UsbEvent::BusReset => {
                self.address = None;
                r.dev_ad().write(|w| w.set_addr(0));
                r.int_fg().write(|w| w.set_bus_rst(true))
            }
            UsbEvent::Setup(_) => r.int_fg().write(|w| w.set_setup_act(true)),
            UsbEvent::InComplete { ep } => {
                // With an address held, this is the status stage's IN.
                if ep == 0
                    && let Some(addr) = self.address.take()
                {
                    r.dev_ad().write(|w| w.set_addr(addr));
                }
                r.int_fg().write(|w| w.set_transfer(true))
            }
            UsbEvent::OutComplete { .. } => r.int_fg().write(|w| w.set_transfer(true)),
        }
    }

    fn high_speed(&self) -> bool {
        regs().speed_type().read().speed_type() == SpeedType::HIGHSPEED
    }

    fn set_address(&mut self, addr: u8) {
        self.address = Some(addr);
    }

    fn ep0_reset(&mut self) {
        let d = dregs();
        d.ep0_dma().write_value(Self::ep0_buf().as_ptr() as u32);
        d.ep_max_len(0).write(|w| w.set_len(EP0_MPS as u16));
        d.ep_rx_ctrl(0)
            .write(|w| w.set_mask_uep_r_res(EpRxResponse::NAK));
        d.ep_tx_ctrl(0)
            .write(|w| w.set_mask_uep_t_res(EpTxResponse::NAK));
    }

    fn ep0_send(&mut self, bytes: &[u8], data1: bool) {
        Self::ep0_buf()[..bytes.len()].copy_from_slice(bytes);
        let d = dregs();
        d.ep_t_len(0).write(|w| w.set_len(bytes.len() as u16));
        d.ep_tx_ctrl(0).write(|w| {
            w.set_mask_uep_t_tog(tog(data1));
            w.set_mask_uep_t_res(EpTxResponse::ACK);
        });
    }

    fn ep0_in_nak(&mut self) {
        dregs()
            .ep_tx_ctrl(0)
            .write(|w| w.set_mask_uep_t_res(EpTxResponse::NAK));
    }

    fn ep0_out_nak(&mut self) {
        dregs()
            .ep_rx_ctrl(0)
            .write(|w| w.set_mask_uep_r_res(EpRxResponse::NAK));
    }

    fn ep0_expect_status(&mut self) {
        let d = dregs();
        d.ep_tx_ctrl(0)
            .write(|w| w.set_mask_uep_t_res(EpTxResponse::NAK));
        d.ep_rx_ctrl(0).write(|w| {
            w.set_mask_uep_r_tog(EpTog::DATA1);
            w.set_mask_uep_r_res(EpRxResponse::ACK);
        });
    }

    fn ep0_stall(&mut self) {
        let d = dregs();
        d.ep_tx_ctrl(0)
            .write(|w| w.set_mask_uep_t_res(EpTxResponse::STALL));
        d.ep_rx_ctrl(0)
            .write(|w| w.set_mask_uep_r_res(EpRxResponse::STALL));
    }

    fn open_bulk(&mut self, mps: usize) {
        let d = dregs();
        // The DMA addresses are written with each packet (`in_send`,
        // `out_accept`).
        d.ep_max_len(1).write(|w| w.set_len(mps as u16));
        // Bulk is EpType reset default; buf_mod stays single-buffer.
        d.ep_config().modify(|w| {
            w.set_t_en(EP1_IDX, true);
            w.set_r_en(EP1_IDX, true);
        });
        d.ep_rx_ctrl(1).write(|w| {
            w.set_mask_uep_r_tog(EpTog::DATA0);
            w.set_mask_uep_r_res(EpRxResponse::NAK);
        });
        d.ep_tx_ctrl(1).write(|w| {
            w.set_mask_uep_t_tog(EpTog::DATA0);
            w.set_mask_uep_t_res(EpTxResponse::NAK);
        });
    }

    fn close_bulk(&mut self) {
        let d = dregs();
        d.ep_config().write_value(EpConfig::default());
        d.ep_tx_ctrl(1)
            .write(|w| w.set_mask_uep_t_res(EpTxResponse::NAK));
        d.ep_rx_ctrl(1)
            .write(|w| w.set_mask_uep_r_res(EpRxResponse::NAK));
    }

    unsafe fn in_storage(&mut self) -> &'static mut [u8; IN_QUEUE_LEN] {
        // SAFETY: the caller takes the IN storage at most once on this
        // provider (trait contract), and the program holds one provider
        // (`Endpoints::new`), so the caller is its one software owner from
        // then on: no vector touches it. The controller only reads, and
        // only the bytes of an armed IN packet, which the pipe does not
        // write until its IN completes or the endpoint is parked (trait
        // contract).
        unsafe { &mut (*EP1_IN_QUEUE.get()).0 }
    }

    fn move_request(&mut self, from: Range<usize>, to: usize) {
        assert!(
            from.start <= from.end
                && from.end <= REQUEST_BUFFER_LEN
                && to + from.len() <= REQUEST_BUFFER_LEN
        );
        // SAFETY: both spans in bounds by the asserts, and `copy` takes
        // overlapping spans. No reference is made, so no slice another
        // context holds is aliased. The pipe owns both spans: the start of
        // a request the server has not taken, and the room `settle` chose
        // for it clear of the bus's frame. The endpoint is parked, so the
        // controller writes neither span unless it writes a refused packet
        // (`out_park`).
        unsafe {
            let base = requests_base();
            core::ptr::copy(base.add(from.start), base.add(to), from.len());
        }
    }

    fn in_send(&mut self, packet: *const u8, len: usize, data1: bool) {
        let d = dregs();
        d.ep_tx_dma(EP1_IDX).write_value(packet as u32);
        d.ep_t_len(1).write(|w| w.set_len(len as u16));
        d.ep_tx_ctrl(1).modify(|w| {
            w.set_mask_uep_t_tog(tog(data1));
            w.set_mask_uep_t_res(EpTxResponse::ACK);
        });
    }

    fn in_nak(&mut self) {
        dregs()
            .ep_tx_ctrl(1)
            .modify(|w| w.set_mask_uep_t_res(EpTxResponse::NAK));
    }

    fn in_reset_toggle(&mut self) {
        dregs()
            .ep_tx_ctrl(1)
            .modify(|w| w.set_mask_uep_t_tog(EpTog::DATA0));
    }

    fn out_accept(&mut self, offset: usize) {
        let d = dregs();
        d.ep_rx_dma(EP1_IDX)
            .write_value(requests_base() as u32 + offset as u32);
        d.ep_rx_ctrl(1)
            .modify(|w| w.set_mask_uep_r_res(EpRxResponse::ACK));
    }

    fn out_park(&mut self, offset: usize, data1: bool) {
        let d = dregs();
        d.ep_rx_ctrl(1).modify(|w| {
            w.set_mask_uep_r_tog(tog(data1));
            w.set_mask_uep_r_res(EpRxResponse::NAK);
        });
        d.ep_rx_dma(EP1_IDX)
            .write_value(requests_base() as u32 + offset as u32);
    }

    fn out_reset_toggle(&mut self) {
        dregs()
            .ep_rx_ctrl(1)
            .modify(|w| w.set_mask_uep_r_tog(EpTog::DATA0));
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn the_uid_reads_word_by_word_most_significant_byte_first() {
        assert_eq!(
            uid_bytes([0x0123_4567, 0x89AB_CDEF, 0xDEAD_BEEF]),
            [
                0x01, 0x23, 0x45, 0x67, 0x89, 0xAB, 0xCD, 0xEF, 0xDE, 0xAD, 0xBE, 0xEF
            ]
        );
    }
}
