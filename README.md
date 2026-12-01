# osc-host-ch32

osc-host-ch32 is the firmware of the osc adapter, a USB adapter for a bus of osc-native smart servos. The adapter owns the servo bus. It sends the frames, keeps every reply window and pacing gap of the protocol, and collects the replies. A client on the USB host sends requests and reads records back, and never times anything on the wire. The adapter also speaks tinyboot to servos waiting in their bootloader, and it can serve as bench test equipment for the wire.

It was built for [OpenServoCore](https://github.com/OpenServoCore), an open smart servo project.

## Hardware

The adapter runs on a stock WCH-LinkE debug probe (CH32V305FBP6, board revision R0-1v3). The image is flashed under WCH's own IAP loader, so the same dongle switches between the stock probe and the adapter over USB, in both directions. The servo bus is one wire, DATA, on the probe's header with a pull-up to 3V3. The board README has the wiring and the steps.

## Crates

| Crate | Folder | What it is |
|-------|--------|------------|
| `osc-adapter-link` | [`link`](link) | The records of the link: request and response kinds, codes, the builders and parsers of every record, the bus commands and the USB identity. It is `no_std` and does no I/O. A client program depends on this crate only. |
| `osc-host` | [`host`](host) | The bus engine, the link server, the USB pipe and the activity LED, built on `osc-adapter-link`. It is chip-agnostic, `no_std` and sans-io, and its tests run on a desktop computer. It also states the adapter's own size limits, which INFO reports. |
| `osc-host-ch32` | [`ch32`](ch32) | The CH32V305 runtime. It holds the HAL, the providers that implement `osc-host`'s interfaces (the USB endpoints among them), the crash record and the hand-off to the IAP loader. |
| `osc-adapter-wchlinke` | [`boards/osc-adapter-wchlinke`](boards/osc-adapter-wchlinke) | The image for the WCH-LinkE, with its memory layout and its [README](boards/osc-adapter-wchlinke/README.md). |

`osc-host` has one feature, `bench`. It turns on the instrument requests of the link (raw wire operations and edge capture). Without it the crate is the basic adapter. `osc-host-ch32` turns `bench` on by default, together with `tinymem`, which links the [tinymem](https://github.com/OpenServoCore/tinymem) mem routines into the image.

The frames on the bus come from [osc-protocol](https://github.com/OpenServoCore/osc-protocol), and the bus rates from [osc-servo-abi](https://github.com/OpenServoCore/osc-servo-abi). All dependencies of the OpenServoCore organization are taken from the `main` branch of their repositories. The chip crate and the image have tracked `Cargo.lock` files that pin those revisions.

## The link

A client talks to the adapter over USB bulk endpoints with length-prefixed records. Every request draws exactly one final record. The link is specified in [`docs/osc-adapter-link.md`](docs/osc-adapter-link.md). It covers sessions, the record envelope, the requests of each bus mode, the tinyboot exchange, the USB carrier and the instrument requests.

A client written in Rust takes the records from `osc-adapter-link`:

```toml
[dependencies]
osc-adapter-link = { git = "https://github.com/OpenServoCore/osc-host-ch32", branch = "main" }
```

The crate builds and parses records in the caller's buffers and leaves the USB transfers to the client. A session goes like this:

1. Find the adapter by `usb::VID` and `usb::PID`, claim interface 0 and send the vendor control request `usb::USB_REQ_OPEN_SESSION` (link sec 8.2).
2. Send `GET_INFO` first. Its answer is the first record of the session, and `record::Info` holds the adapter's features and limits (link sec 2, sec 4.1).
3. Build each request with `record::request`, under a `seq` of the client's choice, with the body that link sec 4 to 9 give for its kind, and write it to EP1 OUT.
4. Append what EP1 IN delivers to a buffer, split whole records off its front with `record::Record::parse`, and read each one with `record::Response::parse`. FRAMEs come first, then one DONE or ERROR ends the request. The DONE of an exchange carries a `record::ExchangeResult`.

`request::Command` names the bus commands that `OSC_EXCHANGE`, `OSC_RESCUE`, `OSC_DEADLINE`, `SET_BUS` and `TB_EXCHANGE` carry, and `request::Outcome` how an exchange ended. The crate documentation has a worked example.

## Building

`osc-adapter-link` and `osc-host` build on stable Rust 1.92 or newer:

```sh
cargo test
cargo test --features bench
```

The chip crate and the image need nightly Rust, which their `rust-toolchain.toml` files select. The image is built for `riscv32imc-unknown-none-elf`:

```sh
rustup target add --toolchain nightly riscv32imc-unknown-none-elf
rustup component add --toolchain nightly llvm-tools
cd boards/osc-adapter-wchlinke
cargo build --release
```

The board README describes how to turn the ELF into a binary and flash it with `wlink-iap`, and how to go back to the stock probe firmware.

## Status

The project is not released yet. The crates are not on crates.io, and their API can still change. The adapter enumerates as `1209:0001`, the testing product ID of [pid.codes](https://pid.codes), which is meant for development only. A release needs a product ID of its own. [CHANGELOG.md](CHANGELOG.md) lists what each release has.

## Contributing

Bug reports and pull requests are welcome on [GitHub](https://github.com/OpenServoCore/osc-host-ch32). CI runs these on every pull request, and they can be run locally first:

```sh
cargo fmt --all -- --check
cargo clippy --workspace --all-targets --features bench -- -D warnings
cargo test --workspace
cargo test --workspace --features bench
(cd ch32 && cargo clippy --tests -- -D warnings && cargo test --lib)
(cd boards/osc-adapter-wchlinke && cargo build --release)
bash ci/check-iap-header.sh
bash ci/check-mem.sh
```

- `ci/check-iap-header.sh` checks that the image carries the IAP loader's validity words, and `ci/check-mem.sh` checks that the image links tinymem's mem routines and no others.
- CI also runs the `osc-adapter-link` and `osc-host` tests on Rust 1.92 and under Miri.
- Source comments cite documents by section: `link sec N` is the link document, `driver-pattern sec N` is [`docs/driver-pattern.md`](docs/driver-pattern.md), `protocol sec N` is the [osc-native specification](https://github.com/OpenServoCore/osc-protocol/blob/main/docs/specification.md), and `RM sec N` is WCH's CH32FV2x_V3x reference manual.
- Docs are written in the third person and the present tense.
- A commit subject is `area: lowercase imperative`, like `link: add a request`.

## License

Licensed under either of [Apache License, Version 2.0](LICENSE-APACHE) or [MIT license](LICENSE-MIT) at your option.

Unless stated otherwise, any contribution submitted for inclusion in this work is licensed as above, without any additional terms or conditions.
