//! The pipe against the fake endpoints: the test plays the host.

use std::vec;
use std::vec::Vec;

use osc_adapter_link::usb::{PID, USB_REQ_OPEN_SESSION, VID};

use super::*;
use crate::testutil::{EpOp, FakeEndpoints};
use crate::traits::UsbEvent;

const UID: [u32; 3] = [0x0123_4567, 0x89AB_CDEF, 0xDEAD_BEEF];

/// The two bulk packet sizes, as (high speed, packet size).
const SPEEDS: [(bool, usize); 2] = [(true, 512), (false, 64)];

fn pipe(high_speed: bool) -> (Pipe<FakeEndpoints>, FakeEndpoints) {
    let ep = FakeEndpoints::new(high_speed);
    let identity = Identity {
        product: "osc-test",
        uid: UID,
    };
    (Pipe::new(ep.clone(), &identity), ep)
}

fn setup(req_type: u8, request: u8, value: u16, index: u16, length: u16) -> UsbEvent {
    let mut p = [req_type, request, 0, 0, 0, 0, 0, 0];
    p[2..4].copy_from_slice(&value.to_le_bytes());
    p[4..6].copy_from_slice(&index.to_le_bytes());
    p[6..8].copy_from_slice(&length.to_le_bytes());
    UsbEvent::Setup(p)
}

fn get_descriptor(kind: u8, idx: u8, length: u16) -> UsbEvent {
    setup(0x80, 6, (kind as u16) << 8 | idx as u16, 0, length)
}

const EP0_IN: UsbEvent = UsbEvent::InComplete { ep: 0 };
const EP0_OUT: UsbEvent = UsbEvent::OutComplete {
    ep: 0,
    len: 0,
    toggle_ok: true,
};
const EP1_IN: UsbEvent = UsbEvent::InComplete { ep: 1 };

/// Feeds `event` and returns the calls the pipe made for it.
fn step(p: &mut Pipe<FakeEndpoints>, ep: &FakeEndpoints, event: UsbEvent) -> Vec<EpOp> {
    ep.clear();
    ep.event(event);
    p.poll();
    ep.log()
}

/// A whole control read: the SETUP, then an IN per chunk, then the status
/// OUT. Returns the data stage as the host reassembles it.
fn control_read(p: &mut Pipe<FakeEndpoints>, ep: &FakeEndpoints, setup: UsbEvent) -> Vec<u8> {
    let mut data = Vec::new();
    let mut ops = step(p, ep, setup);
    loop {
        let mut sent = None;
        for op in &ops {
            match op {
                EpOp::Ep0Send { bytes, .. } => sent = Some(bytes.clone()),
                EpOp::Ep0ExpectStatus => {
                    let ops = step(p, ep, EP0_OUT);
                    assert_eq!(ops, [EpOp::Ep0OutNak, EpOp::Finish(EP0_OUT)]);
                    return data;
                }
                EpOp::Ep0Stall => panic!("stalled"),
                _ => {}
            }
        }
        data.extend_from_slice(&sent.expect("a chunk or the status stage"));
        ops = step(p, ep, EP0_IN);
    }
}

/// A no-data control request through its status stage.
fn control_write(p: &mut Pipe<FakeEndpoints>, ep: &FakeEndpoints, setup: UsbEvent) -> Vec<EpOp> {
    let mut ops = step(p, ep, setup);
    assert!(
        ops.contains(&EpOp::Ep0Send {
            bytes: vec![],
            data1: true
        }),
        "a zero-length status IN on DATA1: {ops:?}"
    );
    ops.extend(step(p, ep, EP0_IN));
    ops
}

/// Bus reset, address, configuration, and the session they opened taken.
fn enumerated(high_speed: bool) -> (Pipe<FakeEndpoints>, FakeEndpoints) {
    let (mut p, ep) = pipe(high_speed);
    step(&mut p, &ep, UsbEvent::BusReset);
    control_write(&mut p, &ep, setup(0x00, 5, 9, 0, 0));
    control_write(&mut p, &ep, setup(0x00, 9, 1, 0, 0));
    assert!(p.take_new_session());
    ep.clear();
    (p, ep)
}

/// One IN packet of `bytes`, the host taking it. Returns the packets.
fn send(p: &mut Pipe<FakeEndpoints>, ep: &FakeEndpoints, bytes: &[u8]) -> Vec<(Vec<u8>, bool)> {
    ep.clear();
    p.tx(bytes);
    ep.event(EP1_IN);
    p.poll();
    ep.in_packets()
}

/// Arms an IN packet of `bytes` that the host does not take.
fn arm(p: &mut Pipe<FakeEndpoints>, bytes: &[u8]) {
    p.tx(bytes);
}

/// The bytes of the OUT packet waiting, if any, and the endpoint let go.
fn take_out(p: &mut Pipe<FakeEndpoints>) -> Option<Vec<u8>> {
    let got = p.rx().map(|bytes| bytes.to_vec());
    p.rx_consume();
    got
}

// --- endpoint 0 --------------------------------------------------------------

#[test]
fn a_descriptor_longer_than_a_packet_goes_out_in_chunks_on_alternating_toggles() {
    let (mut p, ep) = enumerated(true);
    ep.event(setup(0xC0, 0x20, 0, 7, 0xFFFF));
    let mut sends = Vec::new();
    p.poll();
    loop {
        let ops = ep.log();
        ep.clear();
        if ops.contains(&EpOp::Ep0ExpectStatus) {
            break;
        }
        for op in ops {
            if let EpOp::Ep0Send { bytes, data1 } = op {
                sends.push((bytes.len(), data1));
            }
        }
        ep.event(EP0_IN);
        p.poll();
    }
    assert_eq!(sends, [(64, true), (64, false), (34, true)]);
}

#[test]
fn a_descriptor_is_cut_to_the_requested_length() {
    let (mut p, ep) = enumerated(true);
    let whole = control_read(&mut p, &ep, setup(0xC0, 0x20, 0, 7, 0xFFFF));
    assert_eq!(whole.len(), 162);
    let cut = control_read(&mut p, &ep, setup(0xC0, 0x20, 0, 7, 100));
    assert_eq!(cut, whole[..100]);
    let one = control_read(&mut p, &ep, setup(0xC0, 0x20, 0, 7, 64));
    assert_eq!(one, whole[..64], "a cut on a packet edge sends no zlp");
}

#[test]
fn the_descriptors_name_the_device_and_its_bulk_packet_size() {
    for (hs, mps) in SPEEDS {
        let (mut p, ep) = pipe(hs);
        step(&mut p, &ep, UsbEvent::BusReset);
        let dev = control_read(&mut p, &ep, get_descriptor(1, 0, 18));
        assert_eq!(dev.len(), 18);
        assert_eq!(u16::from_le_bytes([dev[8], dev[9]]), VID);
        assert_eq!(u16::from_le_bytes([dev[10], dev[11]]), PID);
        let config = control_read(&mut p, &ep, get_descriptor(2, 0, 255));
        assert_eq!(config.len(), 32);
        for ep_desc in [&config[18..25], &config[25..32]] {
            assert_eq!(u16::from_le_bytes([ep_desc[4], ep_desc[5]]) as usize, mps);
        }
        let serial = control_read(&mut p, &ep, get_descriptor(3, 3, 255));
        let text: Vec<u8> = serial[2..].iter().step_by(2).copied().collect();
        assert_eq!(text, b"0123456789abcdefdeadbeef");
        let product = control_read(&mut p, &ep, get_descriptor(3, 2, 255));
        assert_eq!(product[0] as usize, product.len());
        assert_eq!(&product[2..6], [b'o', 0, b's', 0]);
    }
}

#[test]
fn set_address_takes_effect_after_the_status_stage() {
    let (mut p, ep) = pipe(true);
    step(&mut p, &ep, UsbEvent::BusReset);
    let ops = step(&mut p, &ep, setup(0x00, 5, 0x2A, 0, 0));
    let set = setup(0x00, 5, 0x2A, 0, 0);
    assert_eq!(
        ops,
        [
            EpOp::Ep0OutNak,
            EpOp::Ep0InNak,
            EpOp::Ep0Send {
                bytes: vec![],
                data1: true
            },
            EpOp::Finish(set),
        ],
        "the old address answers the status stage"
    );
    let ops = step(&mut p, &ep, EP0_IN);
    assert_eq!(
        ops,
        [EpOp::Ep0InNak, EpOp::SetAddress(0x2A), EpOp::Finish(EP0_IN)]
    );
    let ops = control_write(&mut p, &ep, setup(0x00, 9, 1, 0, 0));
    assert!(!ops.iter().any(|op| matches!(op, EpOp::SetAddress(_))));
}

#[test]
fn a_bus_reset_returns_to_address_0_and_parks_the_bulk_pair() {
    let (mut p, ep) = enumerated(true);
    let ops = step(&mut p, &ep, UsbEvent::BusReset);
    assert_eq!(
        ops,
        [
            EpOp::SetAddress(0),
            EpOp::Ep0Reset,
            EpOp::CloseBulk,
            EpOp::Finish(UsbEvent::BusReset),
        ]
    );
}

#[test]
fn an_unknown_request_stalls_endpoint_0() {
    let (mut p, ep) = enumerated(true);
    let odd = setup(0x40, 0x55, 0, 0, 0);
    let ops = step(&mut p, &ep, odd);
    assert_eq!(
        ops,
        [
            EpOp::Ep0OutNak,
            EpOp::Ep0InNak,
            EpOp::Ep0Stall,
            EpOp::Finish(odd)
        ]
    );
    for unknown in [
        get_descriptor(7, 0, 64),
        get_descriptor(3, 5, 64),
        setup(0x00, 9, 2, 0, 0),
    ] {
        assert!(step(&mut p, &ep, unknown).contains(&EpOp::Ep0Stall));
    }
    let next = control_read(&mut p, &ep, setup(0x80, 0, 0, 0, 2));
    assert_eq!(next, [0, 0], "the next SETUP is answered");
}

#[test]
fn open_session_stalls_before_the_device_is_configured() {
    let (mut p, ep) = pipe(true);
    step(&mut p, &ep, UsbEvent::BusReset);
    assert!(p.take_new_session());
    let ops = step(&mut p, &ep, setup(0x41, USB_REQ_OPEN_SESSION, 0, 0, 0));
    assert!(ops.contains(&EpOp::Ep0Stall));
    assert!(!p.take_new_session());
}

#[test]
fn a_setup_in_the_middle_of_a_transfer_starts_over() {
    let (mut p, ep) = enumerated(true);
    step(&mut p, &ep, setup(0xC0, 0x20, 0, 7, 0xFFFF));
    step(&mut p, &ep, EP0_IN);
    let status = control_read(&mut p, &ep, setup(0x80, 0, 0, 0, 2));
    assert_eq!(status, [0, 0], "one chunk on DATA1, then the status stage");
    let ops = step(&mut p, &ep, EP0_IN);
    assert_eq!(ops, [EpOp::Finish(EP0_IN)], "the old transfer is gone");
}

#[test]
fn get_configuration_reports_the_configuration() {
    let (mut p, ep) = pipe(true);
    step(&mut p, &ep, UsbEvent::BusReset);
    assert_eq!(control_read(&mut p, &ep, setup(0x80, 8, 0, 0, 1)), [0]);
    control_write(&mut p, &ep, setup(0x00, 9, 1, 0, 0));
    assert_eq!(control_read(&mut p, &ep, setup(0x80, 8, 0, 0, 1)), [1]);
    control_write(&mut p, &ep, setup(0x00, 9, 0, 0, 0));
    assert_eq!(control_read(&mut p, &ep, setup(0x80, 8, 0, 0, 1)), [0]);
}

// --- sessions and toggles ------------------------------------------------------

/// Moves both bulk toggles to DATA1: one OUT packet received, one IN
/// packet sent.
fn toggles_at_data1(p: &mut Pipe<FakeEndpoints>, ep: &FakeEndpoints) {
    ep.host_out(&[0xAB], true);
    p.poll();
    assert_eq!(take_out(p), Some(vec![0xAB]));
    assert_eq!(send(p, ep, &[1]), [(vec![1], false)]);
}

#[test]
fn a_bus_reset_opens_a_session() {
    let (mut p, ep) = enumerated(true);
    assert!(!p.take_new_session());
    step(&mut p, &ep, UsbEvent::BusReset);
    assert!(p.take_new_session());
    assert!(!p.take_new_session(), "once");
}

#[test]
fn set_configuration_opens_a_session_and_resets_both_toggles() {
    for (hs, mps) in SPEEDS {
        let (mut p, ep) = enumerated(hs);
        toggles_at_data1(&mut p, &ep);
        let ops = control_write(&mut p, &ep, setup(0x00, 9, 1, 0, 0));
        assert!(ops.contains(&EpOp::OpenBulk(mps)));
        assert!(p.take_new_session());
        assert_eq!(send(&mut p, &ep, &[2]), [(vec![2], false)], "IN on DATA0");
        ep.clear();
        ep.host_out(&[0xCD], true);
        p.poll();
        assert!(
            ep.log().contains(&EpOp::OutPark { data1: true }),
            "OUT took DATA0"
        );
    }
}

#[test]
fn open_session_opens_a_session_and_keeps_both_toggles() {
    let (mut p, ep) = enumerated(true);
    toggles_at_data1(&mut p, &ep);
    ep.host_out(&[0xDD], true);
    p.poll();
    take_out(&mut p);
    // An IN packet armed on DATA1 and never taken, an OUT packet taken on
    // DATA0 and never read.
    arm(&mut p, &[3; 20]);
    ep.host_out(&[0xEE], true);
    p.poll();
    let ops = control_write(&mut p, &ep, setup(0x41, USB_REQ_OPEN_SESSION, 0, 0, 0));
    assert_eq!(
        ops[..3],
        [EpOp::Ep0OutNak, EpOp::Ep0InNak, EpOp::InNak],
        "the IN packet in flight is dropped"
    );
    assert!(
        ops.contains(&EpOp::OutAccept),
        "the unread OUT packet is dropped"
    );
    assert!(!ops.iter().any(|op| matches!(op, EpOp::OpenBulk(_))));
    assert!(p.take_new_session());
    assert_eq!(take_out(&mut p), None, "the old packet is gone");
    assert_eq!(
        send(&mut p, &ep, &[4]),
        [(vec![4], true)],
        "the unacked IN never advanced the toggle"
    );
    ep.clear();
    ep.host_out(&[0xCD], true);
    p.poll();
    assert!(
        ep.log().contains(&EpOp::OutPark { data1: false }),
        "OUT took DATA1, the toggle after the dropped packet's"
    );
}

#[test]
fn a_duplicate_out_packet_is_ignored() {
    let (mut p, ep) = enumerated(true);
    let dup = UsbEvent::OutComplete {
        ep: 1,
        len: 1,
        toggle_ok: false,
    };
    ep.host_out(&[0x11], false);
    p.poll();
    assert_eq!(
        ep.log(),
        [EpOp::Finish(dup)],
        "stays ACK-armed on its toggle"
    );
    assert_eq!(take_out(&mut p), None, "a duplicate delivered");
    ep.clear();
    ep.host_out(&[0x22], true);
    p.poll();
    assert_eq!(ep.log()[0], EpOp::OutPark { data1: true });
    assert_eq!(take_out(&mut p), Some(vec![0x22]));
}

#[test]
fn clear_feature_resets_the_named_toggle() {
    let (mut p, ep) = enumerated(true);
    toggles_at_data1(&mut p, &ep);
    control_write(&mut p, &ep, setup(0x02, 1, 0, 0x81, 0));
    assert_eq!(
        send(&mut p, &ep, &[5]),
        [(vec![5], false)],
        "IN back on DATA0"
    );
    ep.clear();
    ep.host_out(&[0x33], true);
    p.poll();
    assert!(
        ep.log().contains(&EpOp::OutPark { data1: false }),
        "OUT untouched, it took DATA1"
    );
    take_out(&mut p);

    control_write(&mut p, &ep, setup(0x02, 1, 0, 0x01, 0));
    ep.clear();
    ep.host_out(&[0x44], true);
    p.poll();
    assert!(
        ep.log().contains(&EpOp::OutPark { data1: true }),
        "OUT back on DATA0"
    );
    assert_eq!(send(&mut p, &ep, &[6]), [(vec![6], true)], "IN untouched");
}
