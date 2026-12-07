# Changelog

## 0.1.0 (unreleased)

The first release.

- The repository holds one crate, `osc-adapter-ch32`, the CH32V305 runtime that was `osc-host-ch32`, with the WCH-LinkE image as its bin `osc-adapter-wchlinke` behind the `image` feature (`cargo image`). The bus engine is in `osc-bus-controller`, the protocol server, the USB pipe and the LED are in `osc-adapter-core`, and the records and the specification of the OSC adapter protocol are in `osc-adapter-protocol`, each in its own repository.
- `osc-adapter-ch32`: the CH32V305 HAL and providers, the USBHS endpoints among them, the crash record and the watchdog, and the hand-off to WCH's IAP loader. When a bulk IN or OUT completion is flagged beside a SETUP, the endpoints provider serves the completion first, in the session the SETUP may close. The IN toggle moves and the OUT packet is taken in that session, and a new session then drops the old session's request unanswered. An endpoint 0 completion flagged beside a SETUP is retired unserved, because the SETUP aborts its control transfer.
- `osc-adapter-ch32`: the receiver comes back on in the USART3 vector at transmit-complete, so a reply that starts while the main loop serves other requests is received in full. `TxWire::send` takes an `AfterSend` that asks for this, and a CAL train keeps the receiver off between its breaks.
- `osc-adapter-wchlinke`: the image for the WCH-LinkE, linked under WCH's IAP loader.
- `osc-adapter-ch32`: the adapter speaks version 1 of the OSC adapter protocol. Its INFO starts with the protocol version, and its USB interface is class `FF/4F/00` with the string "OSC adapter protocol". The feature that turns on the instrument requests is `instrument`, on by default.
- `osc-adapter-ch32`: a panic records `CAUSE_PANIC` and two return addresses in the crash record, the code that panicked and the core panic function it called, and resets the adapter at once. INFO's diag carries the record.
- `osc-adapter-ch32`: each GPIO level write is one store to the port's set or clear register, with no read of the output register. A main-loop write and a vector's write to two pins of one port cannot undo each other.
- `osc-adapter-ch32`: an edge capture side overflows when one full ring of 1024 entries is unread, because its oldest unread entry is the next one the DMA writes. A drain after an overflow returns the newest 1023 entries in order.
- `osc-adapter-ch32`: `Endpoints::new` is `unsafe`. A program makes at most one, because the binding hands out the static endpoint 0 buffer, request buffer and IN storage. `Endpoints::in_storage` is called at most once on a provider.
- `osc-adapter-ch32`: the USART provider refuses a rate over PCLK1 / 16, which is 9 Mbit/s at its 144 MHz clock. The endpoints provider gives the 96-bit UID word by word, most significant byte first, as the serial number, asks for a packet alignment of 4, reports a high-speed capable controller also in the full-speed image, and writes a SET_ADDRESS address once the status stage's IN completion is finished, and address 0 when it finishes a bus reset. The WCH-LinkE image draws 500 mA and has both rails on at boot.
