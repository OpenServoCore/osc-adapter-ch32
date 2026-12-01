//! The main loop: USB pump -> pipe bytes into the link server -> engine
//! events out as records -> USB IN. The transport ISRs run underneath;
//! every main-loop touch of the bus sits inside `Drivers::with_bus`.

use osc_adapter_link::record::{
    FEATURE_ADAPTER_IAP, FEATURE_RAILS, FEATURE_TINYBOOT, PHASE_ADAPTER_REQ, PHASE_PIPE,
    PHASE_PUMP, PHASE_USB_POLL, PHASE_USB_TX,
};
use osc_host::link::{AdapterRequest, LinkServer};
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

/// LED pulse stretch per pipe-activity event: long enough to see, short
/// enough that a busy pipe reads as flicker. Dark at idle.
const LED_PULSE_US: u32 = 30_000;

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
    let mut pipe = Pipe::new(Endpoints, &identity);
    let mut server = LinkServer::new(FEATURE_RAILS | FEATURE_ADAPTER_IAP | FEATURE_TINYBOOT);
    server.set_diag(crash::diag());
    // Latched out once reached: a bare tick comparison would re-fire every
    // half wrap (~119 s) of the tick domain and strobe the idle LED.
    let mut led_until: Option<u32> = None;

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

        // Inbound pipe bytes -> server -> engine. Held NAK-parked until
        // the queue can absorb the worst-case reply burst.
        if pipe.receive(|bytes, sink| {
            crash::phase(PHASE_PIPE);
            server.set_uptime_ticks(systick::ticks64());
            Drivers::with_bus(|bus| server.on_pipe(bytes, bus, sink));
        }) {
            led_until = Some(systick::ticks().wrapping_add(LED_PULSE_US * systick::TICKS_PER_US));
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

        // Engine events -> records, same headroom gate.
        if let Some(sink) = pipe.sink() {
            crash::phase(PHASE_PUMP);
            Drivers::with_bus(|bus| server.pump(bus, sink));
        }

        if pipe.can_send() {
            crash::phase(PHASE_USB_TX);
            pipe.send_packet();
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
