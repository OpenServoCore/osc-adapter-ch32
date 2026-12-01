//! The pipe against the fake endpoints: the test plays the host.

use std::cell::Cell;
use std::vec;
use std::vec::Vec;

use osc_adapter_link::record::{self as rec, ADAPTER_IAP};
use osc_adapter_link::usb::{PID, USB_REQ_OPEN_SESSION, VID};

use super::*;
use crate::link::{AdapterRequest, MAX_RESPONSE, RecordSink};
use crate::testutil::link::{Resp, req, rig};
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

/// Queues `bytes` through the sink the server writes to, as records of at
/// most one slot each.
fn queue(p: &mut Pipe<FakeEndpoints>, bytes: &[u8]) {
    let mut sink = p.sink();
    for record in bytes.chunks(MAX_RESPONSE) {
        sink.slot().expect("room")[..record.len()].copy_from_slice(record);
        sink.commit(record.len());
    }
}

/// Queues one record if the sink has a slot for it.
fn try_queue(p: &mut Pipe<FakeEndpoints>, record: &[u8]) -> bool {
    let mut sink = p.sink();
    let Some(slot) = sink.slot() else {
        return false;
    };
    slot[..record.len()].copy_from_slice(record);
    sink.commit(record.len());
    true
}

/// The host takes the armed IN packet.
fn host_takes(p: &mut Pipe<FakeEndpoints>, ep: &FakeEndpoints) {
    ep.event(EP1_IN);
    p.poll();
}

/// Sends until the queue is drained and the burst closed, the host taking
/// every packet. Returns the packets.
fn drain(p: &mut Pipe<FakeEndpoints>, ep: &FakeEndpoints) -> Vec<(Vec<u8>, bool)> {
    ep.clear();
    while p.can_send() {
        p.send_packet();
        ep.event(EP1_IN);
        p.poll();
    }
    ep.in_packets()
}

/// One burst of `bytes`, the host taking every packet. Returns the packets.
fn send(p: &mut Pipe<FakeEndpoints>, ep: &FakeEndpoints, bytes: &[u8]) -> Vec<(Vec<u8>, bool)> {
    queue(p, bytes);
    drain(p, ep)
}

/// Arms an IN packet of `bytes` that the host does not take.
fn arm(p: &mut Pipe<FakeEndpoints>, bytes: &[u8]) {
    queue(p, bytes);
    p.send_packet();
}

/// The bytes of the OUT packet waiting, if any, and the endpoint let go.
fn take_out(p: &mut Pipe<FakeEndpoints>) -> Option<Vec<u8>> {
    let mut got = None;
    p.receive(|bytes, _| {
        got = Some(bytes.to_vec());
        bytes.len()
    });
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

// --- the IN queue ----------------------------------------------------------

#[test]
fn a_burst_ending_on_a_full_packet_is_closed_by_a_zlp() {
    for (hs, mps) in SPEEDS {
        let (mut p, ep) = enumerated(hs);
        queue(&mut p, &vec![9; mps - 5]);
        queue(&mut p, &[8; 5]);
        let packets = drain(&mut p, &ep);
        assert_eq!(packets.len(), 2, "mps {mps}");
        assert_eq!(packets[0].0.len(), mps);
        assert_eq!(packets[1], (vec![], true), "the zlp, on the next toggle");

        queue(&mut p, &vec![7; 2 * mps + 1]);
        let lens: Vec<usize> = drain(&mut p, &ep).iter().map(|(b, _)| b.len()).collect();
        assert_eq!(lens, [mps, mps, 1], "a short end owes no zlp");
    }
}

#[test]
fn a_zlp_is_owed_only_once_the_queue_is_drained() {
    for (hs, mps) in SPEEDS {
        let (mut p, ep) = enumerated(hs);
        queue(&mut p, &vec![1; mps]);
        p.send_packet();
        queue(&mut p, &[2; 3]);
        ep.event(EP1_IN);
        p.poll();
        let packets = drain(&mut p, &ep);
        assert_eq!(packets, [(vec![2; 3], true)], "mps {mps}");
    }
}

#[test]
fn records_leave_in_order_across_the_queue_wrap() {
    for (hs, mps) in SPEEDS {
        let (mut p, ep) = enumerated(hs);
        let mut sent = Vec::new();
        let mut got = Vec::new();
        let mut toggle = false;
        for i in 0..60u32 {
            let len = 37 + (i as usize * 53) % 290;
            let record: Vec<u8> = (0..len).map(|j| (i as usize * 7 + j) as u8).collect();
            queue(&mut p, &record);
            sent.extend_from_slice(&record);
            if i % 3 == 2 {
                for (bytes, data1) in drain(&mut p, &ep) {
                    assert!(bytes.len() <= mps);
                    assert_eq!(data1, toggle, "the toggles alternate");
                    toggle = !toggle;
                    got.extend_from_slice(&bytes);
                }
            }
        }
        for (bytes, _) in drain(&mut p, &ep) {
            got.extend_from_slice(&bytes);
        }
        assert!(sent.len() > 2 * IN_QUEUE_LEN, "the ring wraps");
        assert_eq!(got, sent, "mps {mps}");
    }
}

#[test]
fn an_out_packet_stays_parked_until_every_byte_is_taken() {
    let (mut p, ep) = enumerated(true);
    ep.host_out(&[0x55; 9], true);
    p.poll();
    ep.clear();
    assert!(!p.receive(|_, _| 0), "nothing taken");
    let mut got = Vec::new();
    assert!(p.receive(|bytes, _| {
        got.extend_from_slice(&bytes[..4]);
        4
    }));
    assert!(ep.log().is_empty(), "the endpoint stays parked");
    assert!(p.receive(|bytes, _| {
        got.extend_from_slice(bytes);
        bytes.len()
    }));
    assert_eq!(got, [0x55; 9], "the rest offered again");
    assert_eq!(ep.log(), [EpOp::OutAccept]);
    assert!(!p.receive(|_, _| panic!("no packet waits")));
}

/// The three ways a session opens, from an enumerated pipe.
fn open_a_session(p: &mut Pipe<FakeEndpoints>, ep: &FakeEndpoints, how: usize) {
    if how == 0 {
        step(p, ep, UsbEvent::BusReset);
    }
    if how < 2 {
        control_write(p, ep, setup(0x00, 9, 1, 0, 0));
    } else {
        control_write(p, ep, setup(0x41, USB_REQ_OPEN_SESSION, 0, 0, 0));
    }
}

#[test]
fn a_new_session_never_sends_an_old_byte() {
    for (hs, _) in SPEEDS {
        for how in 0..3 {
            let (mut p, ep) = enumerated(hs);
            queue(&mut p, &[0xAA; 1000]);
            arm(&mut p, &[0xAB; 10]);
            assert!(ep.in_armed());
            open_a_session(&mut p, &ep, how);
            assert!(!ep.in_armed(), "the packet in flight parked");
            assert!(p.take_new_session());
            assert!(!p.can_send(), "the old records are gone");
            queue(&mut p, &[0x55; 700]);
            drain(&mut p, &ep);
            let got: Vec<u8> = ep.host_in().concat();
            assert_eq!(got, [0x55; 700], "session opener {how}");
        }
    }
}

#[test]
fn a_new_session_inside_the_loader_flush_sends_no_old_byte() {
    for (hs, _) in SPEEDS {
        let (mut p, ep) = enumerated(hs);
        queue(&mut p, &[0xAA; 3000]);
        ep.set_host_reads(true);
        let calls = Cell::new(0u32);
        let host = ep.clone();
        p.flush(
            || {
                calls.set(calls.get() + 1);
                if calls.get() == 4 {
                    // The host resets the bus and configures the device
                    // again before the queue is out.
                    host.event(UsbEvent::BusReset);
                    host.event(setup(0x00, 9, 1, 0, 0));
                    host.event(EP0_IN);
                }
                calls.get()
            },
            1,
        );
        let log = ep.log();
        let reset = log
            .iter()
            .position(|op| *op == EpOp::Finish(UsbEvent::BusReset))
            .expect("the reset was serviced");
        assert!(reset > 0, "a packet left before the reset");
        assert!(
            !log[reset..]
                .iter()
                .any(|op| matches!(op, EpOp::InSend { .. })),
            "no packet after the reset"
        );
        assert!(p.take_new_session());
        assert!(!p.can_send());
    }
}

/// Thirteen whole slots, then two 256-byte records that wrap to the base as
/// soon as the host has read past their room. Returns the bytes queued, in
/// order, with everything drained.
fn wrap_scene(p: &mut Pipe<FakeEndpoints>, ep: &FakeEndpoints) -> Vec<u8> {
    let mut queued = Vec::new();
    for i in 0..13u8 {
        let record: Vec<u8> = (0..MAX_RESPONSE).map(|j| i ^ j as u8).collect();
        queue(p, &record);
        queued.extend_from_slice(&record);
    }
    ep.clear();
    for i in 0..2u8 {
        let record = [0xC0 | i; 256];
        while !try_queue(p, &record) {
            p.send_packet();
            host_takes(p, ep);
        }
        queued.extend_from_slice(&record);
    }
    while p.can_send() {
        p.send_packet();
        host_takes(p, ep);
    }
    queued
}

#[test]
fn a_record_that_does_not_fit_starts_at_the_base() {
    for (hs, _) in SPEEDS {
        let (mut p, ep) = enumerated(hs);
        let queued = wrap_scene(&mut p, &ep);
        let spans = ep.in_spans();
        let base = spans[1..].iter().position(|&(at, _)| at == 0).unwrap() + 1;
        let first = &ep.in_packets()[base].0;
        assert!(!first.is_empty() && first.iter().take(256).all(|&b| b == 0xC0));
        assert_eq!(ep.host_in().concat(), queued, "whole and in order");
    }
}

#[test]
fn a_packet_ends_at_the_mark() {
    for (hs, mps) in SPEEDS {
        let (mut p, ep) = enumerated(hs);
        wrap_scene(&mut p, &ep);
        let spans = ep.in_spans();
        let base = spans[1..].iter().position(|&(at, _)| at == 0).unwrap() + 1;
        let (at, n) = spans[base - 1];
        assert_eq!(at + n, 13 * MAX_RESPONSE, "mps {mps}");
        assert!(n < mps, "short where the queue wraps");
    }
}

#[test]
fn a_short_packet_at_the_mark_owes_no_zlp() {
    for (hs, mps) in SPEEDS {
        let (mut p, ep) = enumerated(hs);
        wrap_scene(&mut p, &ep);
        let lens: Vec<usize> = ep.in_spans().iter().map(|&(_, n)| n).collect();
        let base = ep.in_spans()[1..]
            .iter()
            .position(|&(at, _)| at == 0)
            .unwrap()
            + 1;
        assert!(lens[base] > 0, "the burst goes on after the short packet");
        assert_eq!(
            lens[lens.len() - 2..],
            [mps, 0],
            "512 bytes past the base end on a full packet and owe the zlp"
        );
        assert_eq!(lens.iter().filter(|&&n| n == 0).count(), 1);
    }
}

#[test]
fn every_packet_starts_on_a_word() {
    for (hs, _) in SPEEDS {
        let (mut p, ep) = enumerated(hs);
        let mut queued = Vec::new();
        // Each record leaves while the next one is queued behind it, so
        // the queue never idles back to its base.
        for len in 1..=40u8 {
            let record = vec![len; len as usize];
            queue(&mut p, &record);
            queued.extend_from_slice(&record);
            if ep.in_armed() {
                host_takes(&mut p, &ep);
            }
            p.send_packet();
        }
        host_takes(&mut p, &ep);
        let spans = ep.in_spans();
        assert!(spans.iter().all(|&(at, _)| at % 4 == 0), "{spans:?}");
        assert!(spans.windows(2).all(|w| w[1].0 - (w[0].0 + w[0].1) < 4));
        assert!(spans.last().unwrap().0 > 0, "never back at the base");
        assert_eq!(ep.host_in().concat(), queued);
    }
}

#[test]
fn a_slot_never_overlaps_the_packet_in_flight() {
    for (hs, mps) in SPEEDS {
        let (mut p, ep) = enumerated(hs);
        let mut queued = Vec::new();
        for i in 0..13u8 {
            let record = vec![i; MAX_RESPONSE];
            queue(&mut p, &record);
            queued.extend_from_slice(&record);
        }
        p.send_packet();
        assert!(
            !try_queue(&mut p, &[0xEE; 1]),
            "the next slot wraps onto the packet in flight"
        );
        let mut extra = 0;
        while ep.in_armed() {
            // Every slot handed out is written whole: a slot over the
            // packet in flight changes its bytes before the host reads
            // them, which the fake refuses.
            while extra < 20 {
                let mut sink = p.sink();
                let Some(slot) = sink.slot() else {
                    break;
                };
                slot.fill(0xE0 | (extra as u8 % 16));
                sink.commit(MAX_RESPONSE);
                queued.extend_from_slice(&[0xE0 | (extra as u8 % 16); MAX_RESPONSE]);
                extra += 1;
            }
            host_takes(&mut p, &ep);
            if p.can_send() {
                p.send_packet();
            }
        }
        assert_eq!(extra, 20, "mps {mps}");
        assert_eq!(ep.host_in().concat(), queued, "mps {mps}");
    }
}

#[test]
fn a_packet_of_requests_is_answered_in_full_through_the_queue() {
    for (hs, mps) in SPEEDS {
        let (mut p, ep) = enumerated(hs);
        let mut r = rig();
        let packet: Vec<u8> = (0..102)
            .flat_map(|seq| req(rec::GET_INFO, seq, &[]))
            .collect();
        for chunk in packet.chunks(mps) {
            ep.host_out(chunk, true);
            p.poll();
            while take_pending(&mut p, &mut r) {
                if p.can_send() {
                    p.send_packet();
                    host_takes(&mut p, &ep);
                }
            }
        }
        while p.can_send() {
            p.send_packet();
            host_takes(&mut p, &ep);
        }
        let stream = ep.host_in().concat();
        let mut seqs = Vec::new();
        let mut at = 0;
        while at < stream.len() {
            let len = 2 + u16::from_le_bytes([stream[at], stream[at + 1]]) as usize;
            match Resp::parse(&stream[at..at + len]) {
                Resp::Done {
                    seq,
                    kind: rec::GET_INFO,
                    ..
                } => seqs.push(seq),
                other => panic!("{other:?}"),
            }
            at += len;
        }
        assert_eq!(seqs, (0..102).collect::<Vec<u16>>(), "mps {mps}");
    }
}

/// Offers the waiting OUT packet to the server once. Returns true while
/// part of it still waits.
fn take_pending(p: &mut Pipe<FakeEndpoints>, r: &mut crate::testutil::link::Rig) -> bool {
    p.receive(|bytes, sink| r.server.on_pipe(bytes, &mut r.bus, sink));
    p.rx_pending.is_some()
}

/// A small deterministic generator for the walk.
struct XorShift(u32);

impl XorShift {
    fn below(&mut self, n: u32) -> u32 {
        self.0 ^= self.0 << 13;
        self.0 ^= self.0 >> 17;
        self.0 ^= self.0 << 5;
        self.0 % n
    }
}

/// Records of every length a slot takes, packets armed and read in any
/// order, and now and then a new session: the host reads each session's
/// records whole and in order, no packet starts off a word, no slot
/// overlaps a packet in flight (both refused by the fake), and every burst
/// the host reads to its end closes on a short packet.
#[test]
fn the_host_reads_every_record_in_order_whatever_the_lengths() {
    // Under Miri a short walk checks the memory model, and the native run
    // carries the coverage.
    let (steps, session_odds, seeds) = if cfg!(miri) {
        (1_500, 300, &[1u32][..])
    } else {
        (20_000, 500, &[1, 0x9E37_79B9, 0xDEAD_BEEF][..])
    };
    for (hs, mps) in SPEEDS {
        for &seed in seeds {
            let (mut p, ep) = enumerated(hs);
            let mut rng = XorShift(seed);
            let mut fill = 0u8;
            // Each session's records, and where its packets start in the
            // host's log.
            let mut sessions: Vec<(Vec<u8>, usize)> = vec![(Vec::new(), 0)];
            let mut short_at_mark = 0;
            for i in 0..steps {
                // Phases that fill the queue and phases that drain it.
                let (queue_below, send_below) = if i / 300 % 2 == 0 {
                    (600, 800)
                } else {
                    (150, 550)
                };
                if rng.below(session_odds) == 0 {
                    open_a_session(&mut p, &ep, rng.below(3) as usize);
                    assert!(p.take_new_session());
                    sessions.push((Vec::new(), ep.host_in().len()));
                    continue;
                }
                match rng.below(1000) {
                    r if r < queue_below => {
                        let len = 5 + rng.below(MAX_RESPONSE as u32 - 4) as usize;
                        let mut sink = p.sink();
                        if let Some(slot) = sink.slot() {
                            slot.fill(0xEE);
                            for b in &mut slot[..len] {
                                fill = fill.wrapping_add(1);
                                *b = fill;
                            }
                            let record = slot[..len].to_vec();
                            sink.commit(len);
                            sessions.last_mut().unwrap().0.extend_from_slice(&record);
                        }
                    }
                    r if r < send_below => {
                        if p.can_send() {
                            p.send_packet();
                            let &(_, n) = ep.in_spans().last().unwrap();
                            if n < mps && p.queue.has_unsent() {
                                short_at_mark += 1;
                            }
                        }
                    }
                    _ => {
                        if ep.in_armed() {
                            host_takes(&mut p, &ep);
                        }
                    }
                }
            }
            while p.can_send() || ep.in_armed() {
                if ep.in_armed() {
                    host_takes(&mut p, &ep);
                }
                if p.can_send() {
                    p.send_packet();
                }
            }
            let host = ep.host_in();
            assert!(host.last().is_none_or(|last| last.len() < mps));
            let ends: Vec<usize> = sessions[1..]
                .iter()
                .map(|s| s.1)
                .chain([host.len()])
                .collect();
            for (i, ((records, start), end)) in sessions.iter().zip(ends).enumerate() {
                let got = host[*start..end].concat();
                if i + 1 == sessions.len() {
                    assert_eq!(&got, records, "the last session whole");
                } else {
                    assert!(
                        records.starts_with(&got),
                        "session {i}: a prefix of its own records"
                    );
                }
            }
            if !cfg!(miri) {
                assert!(sessions.len() > 30, "sessions: {}", sessions.len());
                assert!(short_at_mark > 20, "wraps: {short_at_mark}");
            }
        }
    }
}

// --- the flush ahead of the loader reset ----------------------------------------

#[test]
fn the_iap_done_and_its_zlp_leave_before_the_reset() {
    for (hs, mps) in SPEEDS {
        let (mut p, ep) = enumerated(hs);
        let mut r = rig();
        let mut done = [0u8; 16];
        let done_len = rec::done(&mut done, 0x31, ADAPTER_IAP, |_| 0).len();
        queue(&mut p, &vec![0xF0; mps - done_len]);
        ep.host_out(&req(ADAPTER_IAP, 0x31, &[]), true);
        p.poll();
        assert!(p.receive(|bytes, sink| r.server.on_pipe(bytes, &mut r.bus, sink)));
        assert_eq!(take_out(&mut p), None, "the request taken whole");
        assert_eq!(
            r.server.take_adapter_request(),
            Some(AdapterRequest::EnterBootloader)
        );

        ep.clear();
        ep.set_host_reads(true);
        let t = Cell::new(0u32);
        p.flush(
            || {
                t.set(t.get() + 1);
                t.get()
            },
            1,
        );
        assert!(t.get() < FLUSH_BOUND_US, "returned once the queue was out");
        let packets = ep.in_packets();
        assert_eq!(packets.len(), 2, "mps {mps}");
        assert_eq!(packets[0].0.len(), mps);
        assert_eq!(
            Resp::parse(&packets[0].0[mps - done_len..]),
            Resp::Done {
                seq: 0x31,
                kind: ADAPTER_IAP,
                result: vec![]
            }
        );
        assert_eq!(packets[1].0, [], "the zlp ends the burst");
    }
}

#[test]
fn a_host_that_stops_reading_holds_the_flush_only_to_its_bound() {
    let (mut p, ep) = enumerated(true);
    queue(&mut p, &vec![0xA5; 1500]);
    let t = Cell::new(0u32);
    let ticks_per_us = 3;
    p.flush(
        || {
            t.set(t.get().wrapping_add(1000));
            t.get()
        },
        ticks_per_us,
    );
    let bound = FLUSH_BOUND_US * ticks_per_us;
    assert!(t.get() >= bound && t.get() <= bound + 2000, "{}", t.get());
    assert_eq!(ep.in_packets().len(), 1, "one packet armed, never read");
}
