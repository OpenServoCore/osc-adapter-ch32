//! The main loop: USB pump -> pipe bytes into the protocol server -> engine
//! events out as records -> USB IN. The transport ISRs run underneath;
//! every main-loop touch of the bus sits inside `Drivers::with_bus`.

use osc_adapter_core::led::Led;
use osc_adapter_core::pipe::{Identity, Pipe};
use osc_adapter_core::server::{AdapterRequest, ProtocolServer};
use osc_adapter_core::traits::{DigitalOut as _, Level};
use osc_adapter_protocol::code::Features;

use crate::hal::{iwdg, pfic, systick};
use crate::providers::digital_out::DigitalOut;
use crate::providers::edges::Edges;
use crate::providers::endpoints::Endpoints;
use crate::providers::loader::Loader;
use crate::providers::pins::{self, LED_ON, RAIL_ON, RAILS};
use crate::providers::ring::RxRing;
use crate::runtime::crash::{
    PHASE_ADAPTER_REQ, PHASE_PIPE, PHASE_PUMP, PHASE_USB_POLL, PHASE_USB_TX,
};
use crate::runtime::{Drivers, crash, init};

/// LED pulse stretch per pipe-activity event: long enough to see, short
/// enough that a busy pipe reads as flicker. Dark at idle.
const LED_PULSE_US: u32 = 30_000;

/// Bring the adapter up and serve forever.
pub fn run() -> ! {
    // The runtime holds the LED pin until bringup passes: a dead crystal
    // blinks it from `fail_blink`, which never returns, before any driver
    // exists. Otherwise the pin moves into the `Led` driver.
    let mut led_pin = pins::led();
    let mut rail_3v3 = pins::rail_3v3();
    let mut rail_5v = pins::rail_5v();

    if !init::bringup() {
        crash::note_hse_fail();
        fail_blink(&mut led_pin);
    }

    let uid = Endpoints::uid();
    let identity = Identity {
        product: "osc-adapter-wchlinke",
        serial: &uid,
        // The adapter feeds its target's 3V3 rail from the bus.
        max_power_ma: 500,
    };
    // SAFETY: the program's one provider: `run` is entered once and never
    // returns.
    let mut pipe = Pipe::new(unsafe { Endpoints::new() }, &identity);
    let mut server = ProtocolServer::new(
        Features::RAILS | Features::ADAPTER_IAP | Features::TINYBOOT,
        RAILS,
    );
    server.set_diag(crash::diag());
    let mut led = Led::new(led_pin, LED_ON, LED_PULSE_US * systick::TICKS_PER_US);

    loop {
        iwdg::kick();
        crash::phase(PHASE_USB_POLL);
        pipe.poll();
        if pipe.take_new_session() {
            Drivers::with_bus(|bus| server.reset_session(bus));
        }
        // Keep the edge-capture and RX-ring lap accounting honest (main-loop
        // cadence is their sampling clock; the pump gate below may keep the
        // engine off the ring for many passes).
        Edges::poll_accumulate();
        RxRing::poll_accumulate();

        // Inbound pipe bytes -> server -> engine, parsed where they were
        // received and sent from there. The OUT endpoint stays NAK-parked
        // until the server has taken every whole request, each only once
        // the queue has a slot for its answer, and until a packet fits
        // clear of the frame the bus still sends from.
        if pipe.receive(|bytes, sink| {
            crash::phase(PHASE_PIPE);
            server.set_uptime_ticks(systick::ticks64());
            Drivers::with_bus(|bus| {
                let taken = server.on_pipe(bytes, bus, sink);
                (taken, bus.held().map(|h| h.at..h.end()))
            })
        }) {
            led.pulse(systick::ticks());
        }

        match server.take_adapter_request() {
            Some(AdapterRequest::EnterBootloader) => {
                crash::phase(PHASE_ADAPTER_REQ);
                pipe.flush(systick::ticks, systick::TICKS_PER_US);
                Loader::enter();
            }
            Some(AdapterRequest::SetRails { v3v3, v5 }) => {
                rail_3v3.set(level(v3v3, RAIL_ON));
                rail_5v.set(level(v5, RAIL_ON));
            }
            None => {}
        }

        // Engine events -> records, while the queue has slots.
        crash::phase(PHASE_PUMP);
        Drivers::with_bus(|bus| server.pump(bus, &mut pipe.sink()));

        if pipe.can_send() {
            crash::phase(PHASE_USB_TX);
            pipe.send_packet();
            led.pulse(systick::ticks());
        }

        led.poll(systick::ticks());
    }
}

/// Returns the level that drives an output active at `active` to `on`.
fn level(on: bool, active: Level) -> Level {
    if on { active } else { active.inverted() }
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
