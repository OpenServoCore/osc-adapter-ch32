//! Endpoints provider: binds `Endpoints` to the USBHS device controller,
//! endpoint 0 and the bulk pair on endpoint 1, and owns the three buffers
//! the controller reads and writes: endpoint 0's, the request buffer every
//! bulk OUT packet is written into and the IN storage every bulk IN packet
//! is sent from. No interrupt vector: the
//! main loop polls the flags, and the controller's `int_busy` auto-NAK
//! holds the host off while a flag waits for service.

use core::cell::SyncUnsafeCell;

use ch32_metapac::usbhs::regs::EpConfig;
use ch32_metapac::usbhs::vals::{EpRxResponse, EpTog, EpTxResponse, SpeedType, UsbToken};
use osc_host::pipe::{IN_QUEUE_LEN, REQUEST_BUFFER_LEN};
use osc_host::traits::{self, UsbEvent};

use crate::hal::usbhs::{self, dregs, regs};

const EP0_MPS: usize = 64;

/// ESIG 96-bit UID (RM: 0x1FFFF7E8), the serial string source.
const UID_BASE: *const u32 = 0x1FFF_F7E8 as *const u32;

// Endpoint DMA addresses must be word-aligned (RM sec 22.2.2.5).
#[repr(align(4))]
struct DmaBuf<const N: usize>([u8; N]);

/// One buffer serves both directions of endpoint 0. Control transfers are
/// strictly sequential, so the reuse is safe.
static EP0_BUF: SyncUnsafeCell<DmaBuf<EP0_MPS>> = SyncUnsafeCell::new(DmaBuf([0; EP0_MPS]));
/// The pipe's request buffer: the endpoint's RX DMA address points into it
/// for every packet, and the USART TX DMA sends each frame from it.
static EP1_REQUESTS: SyncUnsafeCell<DmaBuf<REQUEST_BUFFER_LEN>> =
    SyncUnsafeCell::new(DmaBuf([0; REQUEST_BUFFER_LEN]));

/// The request buffer, for the pipe in the main loop and for the bus.
pub(crate) fn requests() -> &'static mut [u8] {
    // SAFETY: no reference outlives the call that takes it, and the users
    // touch disjoint bytes. The pipe touches no byte behind the OUT
    // endpoint's address while it may accept, and no byte of the frame the
    // bus still sends from (the server tells it which). The bus writes a
    // frame's header and CRC only inside `Drivers::with_bus`, around a
    // request the server has handed over, and its engine-level vector reads
    // only the bytes of that frame.
    unsafe { &mut (*EP1_REQUESTS.get()).0 }
}
/// The pipe's IN queue: the endpoint's TX DMA address points into it for
/// every packet.
static EP1_IN_QUEUE: SyncUnsafeCell<DmaBuf<IN_QUEUE_LEN>> =
    SyncUnsafeCell::new(DmaBuf([0; IN_QUEUE_LEN]));

fn tog(data1: bool) -> EpTog {
    if data1 { EpTog::DATA1 } else { EpTog::DATA0 }
}

/// Production binding to the USBHS device controller.
pub struct Endpoints;

impl Endpoints {
    /// Brings the controller up in device mode, polled, with auto-NAK. The
    /// USBHS PHY clock (`Clocks::init`) must be running.
    pub fn init() {
        usbhs::init_device();
    }

    /// Returns the chip's 96-bit unique ID, the serial number the
    /// descriptors report.
    pub fn uid() -> [u32; 3] {
        // SAFETY: ESIG is a read-only factory region, always mapped.
        core::array::from_fn(|w| unsafe { UID_BASE.add(w).read_volatile() })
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
    fn next_event(&mut self) -> Option<UsbEvent> {
        let r = regs();
        let flag = r.int_fg().read();
        if flag.bus_rst() {
            return Some(UsbEvent::BusReset);
        }
        if flag.setup_act() {
            let mut setup = [0u8; 8];
            setup.copy_from_slice(&Self::ep0_buf()[..8]);
            return Some(UsbEvent::Setup(setup));
        }
        if flag.transfer() {
            let st = r.int_st().read();
            let ep = st.endp();
            match st.token() {
                UsbToken::IN => return Some(UsbEvent::InComplete { ep }),
                UsbToken::OUT => {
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
        if flag.suspend() {
            r.int_fg().write(|w| w.set_suspend(true));
        }
        None
    }

    fn finish(&mut self, event: UsbEvent) {
        let r = regs();
        match event {
            UsbEvent::BusReset => r.int_fg().write(|w| w.set_bus_rst(true)),
            UsbEvent::Setup(_) => r.int_fg().write(|w| {
                w.set_setup_act(true);
                w.set_transfer(true);
            }),
            UsbEvent::InComplete { .. } | UsbEvent::OutComplete { .. } => {
                r.int_fg().write(|w| w.set_transfer(true))
            }
        }
    }

    fn high_speed(&self) -> bool {
        regs().speed_type().read().speed_type() == SpeedType::HIGHSPEED
    }

    fn set_address(&mut self, addr: u8) {
        regs().dev_ad().write(|w| w.set_addr(addr));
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
            w.set_t_en(0, true);
            w.set_r_en(0, true);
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

    fn in_storage(&mut self) -> &mut [u8] {
        // SAFETY: the driver writes no byte of an armed IN packet (trait
        // contract), so no write overlaps a DMA access. Main-loop-only
        // access: the controller has no vector.
        unsafe { &mut (*EP1_IN_QUEUE.get()).0 }
    }

    fn requests(&mut self) -> &mut [u8] {
        requests()
    }

    fn in_send(&mut self, offset: usize, len: usize, data1: bool) {
        let d = dregs();
        d.ep_tx_dma(0)
            .write_value(EP1_IN_QUEUE.get() as u32 + offset as u32);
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

    fn out_accept(&mut self, offset: usize) {
        let d = dregs();
        d.ep_rx_dma(0)
            .write_value(EP1_REQUESTS.get() as u32 + offset as u32);
        d.ep_rx_ctrl(1)
            .modify(|w| w.set_mask_uep_r_res(EpRxResponse::ACK));
    }

    fn out_park(&mut self, offset: usize, data1: bool) {
        let d = dregs();
        d.ep_rx_ctrl(1).modify(|w| {
            w.set_mask_uep_r_tog(tog(data1));
            w.set_mask_uep_r_res(EpRxResponse::NAK);
        });
        d.ep_rx_dma(0)
            .write_value(EP1_REQUESTS.get() as u32 + offset as u32);
    }
}
