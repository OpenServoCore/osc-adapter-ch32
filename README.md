# osc-adapter-ch32

osc-adapter-ch32 is the firmware of the osc adapter, a USB adapter for a bus of OSC smart servos. The adapter owns the servo bus. It sends the frames, keeps every reply window and pacing gap of the protocol, and collects the replies. A client on the USB host sends requests and reads records back, and never times anything on the wire. The adapter also speaks tinyboot to servos waiting in their bootloader, and it can serve as bench test equipment for the wire.

It was built for [OpenServoCore](https://github.com/OpenServoCore), an open smart servo project.

## Hardware

The adapter runs on a stock WCH-LinkE debug probe (CH32V305FBP6, board revision R0-1v3). The image is flashed under WCH's own IAP loader, so the same dongle switches between the stock probe and the adapter over USB, in both directions. The servo bus is one wire, DATA, on the probe's header with a pull-up to 3V3. The board README has the wiring and the steps.

## Crates

The adapter is built from four crates. This repository holds the last one.

| Crate | What it is |
|-------|------------|
| [`osc-bus-controller`](https://github.com/OpenServoCore/osc-bus-controller) | The bus engine: one exchange at a time on the servo bus, every protocol deadline kept on the adapter. It also names the bus commands. It is chip-agnostic, `no_std` and sans-io. |
| [`osc-adapter-protocol`](https://github.com/OpenServoCore/osc-adapter-protocol) | The OSC adapter protocol: its specification, the request and response kinds, codes, the builders and parsers of every record and the USB identity. It is `no_std` and does no I/O. A client program depends on this crate only. |
| [`osc-adapter-core`](https://github.com/OpenServoCore/osc-adapter-core) | The protocol server, the USB pipe and the activity LED, over the bus engine. It is chip-agnostic, `no_std` and sans-io. It also states the adapter's own size limits, which INFO reports. |
| `osc-adapter-ch32` | This crate: the CH32V305 runtime. It holds the HAL, the providers that implement the interfaces of the two core crates (the USB endpoints among them), the crash record and the hand-off to the IAP loader, and the image for the WCH-LinkE as the bin `osc-adapter-wchlinke`, with its memory layout and its [README](boards/osc-adapter-wchlinke/README.md) in [`boards/osc-adapter-wchlinke`](boards/osc-adapter-wchlinke). |

`osc-adapter-core` has one feature, `instrument`, which also turns on `instrument` in `osc-bus-controller`. It turns on the instrument requests of the protocol (raw wire operations, edge capture and a request that makes the adapter panic). Without it the crates are the basic adapter. `osc-adapter-ch32` turns `instrument` on by default, together with `tinymem`, which links the [tinymem](https://github.com/OpenServoCore/tinymem) mem routines into the image.

The frames on the bus come from [osc-protocol](https://github.com/OpenServoCore/osc-protocol), and the bus rates from [osc-servo-abi](https://github.com/OpenServoCore/osc-servo-abi). `osc-protocol`, `dma-buffers` and `tinymem` come from crates.io. The other dependencies of the OpenServoCore organization are taken from the `main` branch of their repositories. The tracked `Cargo.lock` pins those revisions.

## The protocol

A client talks to the adapter with the OSC adapter protocol: length-prefixed records over a pair of USB bulk endpoints. Every request draws exactly one final record, except the instrument request that makes the adapter panic. The protocol is specified in [`docs/specification.md`](https://github.com/OpenServoCore/osc-adapter-protocol/blob/main/docs/specification.md) of `osc-adapter-protocol`, the crate a client written in Rust takes the records from.

## Building

The crate needs nightly Rust. Its `rust-toolchain.toml` selects a dated nightly, `nightly-2026-11-19`, so every checkout builds with the same compiler. The library and its unit tests build for the computer they run on. The image is built for `riscv32imc-unknown-none-elf` with the `image` feature, which the `cargo image` alias of `.cargo/config.toml` turns on:

```sh
rustup target add --toolchain nightly-2026-11-19 riscv32imc-unknown-none-elf
rustup component add --toolchain nightly-2026-11-19 llvm-tools
cargo image
```

The board README describes how to turn the ELF into a binary and flash it with `wlink-iap`, and how to go back to the stock probe firmware.

## Contributing

Bug reports and pull requests are welcome on [GitHub](https://github.com/OpenServoCore/osc-adapter-ch32). CI runs these on every pull request, and they can be run locally first:

```sh
cargo fmt --all -- --check
cargo clippy --tests -- -D warnings
cargo test --lib
cargo check --no-default-features
cargo clippy --features image --bin osc-adapter-wchlinke --target riscv32imc-unknown-none-elf -- -D warnings
cargo image
bash ci/check-iap-header.sh
cargo image --features full-speed
```

- `ci/check-iap-header.sh` checks that the image carries the IAP loader's validity words. Without them the loader does not start the program.
- Source comments cite documents by section: `adapter-protocol sec N` is the [OSC adapter protocol specification](https://github.com/OpenServoCore/osc-adapter-protocol/blob/main/docs/specification.md), `driver-pattern sec N` is [`docs/driver-pattern.md`](docs/driver-pattern.md), `protocol sec N` is the [OSC protocol specification](https://github.com/OpenServoCore/osc-protocol/blob/main/docs/specification.md), and `RM sec N` is WCH's CH32FV2x_V3x reference manual.
- Docs are written in the third person and the present tense.
- A commit subject is `area: lowercase imperative`, like `usb: serve a request`.

## License

Licensed under either of [Apache License, Version 2.0](LICENSE-APACHE) or [MIT license](LICENSE-MIT) at your option.

Unless stated otherwise, any contribution submitted for inclusion in this work is licensed as above, without any additional terms or conditions.
