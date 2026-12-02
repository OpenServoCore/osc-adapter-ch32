# Changelog

## 0.1.0 (unreleased)

The first release.

- `osc-adapter-link`: the records of the link for a client: every request and response kind, the error codes, feature bits and bus modes, the builders and parsers of the records, INFO and the exchange result, the bus commands `Command`, `TbExpect` and `Outcome`, and the adapter's USB IDs and session request.
- `osc-host`: the bus engine `HostBus`, which runs one exchange at a time on the servo bus and keeps its reply windows, pacing gaps, rescue pulse and CAL train timing. It frames replies by the break, and tinyboot replies by their sync word.
- `osc-host`: the link server, which parses request records from the USB pipe, drives the engine and writes the response records, with sessions, the osc and tinyboot bus modes and the adapter requests (INFO, rails, the hand-off to the IAP loader).
- `osc-host`: the link server keeps each adapter request it answers until the chip takes it. When RAILS and ADAPTER_IAP come in one delivery, the chip applies the rails and then enters the loader.
- `osc-host`: the USB pipe over an `Endpoints` interface. It is a high-speed vendor device with MS OS 2.0 descriptors, and it keeps the sessions and the IN queue. The link server builds each response record in a slot of the queue. A request is taken only once the queue has a slot for its answer, so a packet of many requests is answered in full. The endpoint sends each IN packet straight from the queue's storage, and it writes each OUT packet into a request buffer where the link server parses the requests. A request that a packet ends inside is completed by the next packet right behind it. The engine sends each frame to the servo bus from the bytes of its request, through a `FrameStore` over the same buffer, and the pipe writes no packet over a frame still on the wire. Each packet after the last request taken goes right behind the frame the bus holds, so immediate requests are answered while a frame waits out a pacing gap or the wire.
- `osc-host`: CLEAR_FEATURE(ENDPOINT_HALT) on a bulk endpoint puts its data toggle back to DATA0 in the endpoint's register as well as in the pipe. The host's next OUT packets are taken as new packets, and an IN packet armed at the time goes out on the toggle the host expects.
- `osc-host`: SET_CONFIGURATION(0) closes the bulk pair and ends the session, as a bus reset does. A later SET_CONFIGURATION(1) opens the pair on DATA0.
- `osc-host`: a host-to-device control request with a nonzero wLength is stalled before it acts, since no request of the pipe has an OUT data stage.
- `osc-host`: the activity LED, which lights for a short stretch on each USB packet in either direction.
- `osc-host`: the `bench` feature, with the instrument requests (raw wire operations and edge capture).
- `osc-host-ch32`: the CH32V305 HAL and providers, the USBHS endpoints among them, the crash record and the watchdog, and the hand-off to WCH's IAP loader. When a bulk IN or OUT completion is flagged beside a SETUP, the endpoints provider serves the completion first, in the session the SETUP may close. The IN toggle moves and the OUT packet is taken in that session, and a new session then drops the old session's request unanswered. An endpoint 0 completion flagged beside a SETUP is retired unserved, because the SETUP aborts its control transfer.
- `osc-host`, `osc-host-ch32`: the receiver comes back on in the USART3 vector at transmit-complete, so a reply that starts while the main loop serves other requests is received in full. `TxWire::send` takes an `AfterSend` that asks for this, and a CAL train keeps the receiver off between its breaks.
- `osc-adapter-wchlinke`: the image for the WCH-LinkE, linked under WCH's IAP loader.
- The link specification and the driver pattern, in the `docs` folder.
- `osc-adapter-link`: the crash fields of `Diag` are named `cause`, `pc` and `addr` in place of `mcause`, `mepc` and `mtval`. Their bytes on the wire and their values are unchanged. `cause` is the chip's code for the last trapped exception, `pc` the address of the instruction that trapped and `addr` the faulting address.
