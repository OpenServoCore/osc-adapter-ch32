# osc-adapter-wchlinke

The osc adapter image for a stock WCH-LinkE (CH32V305FBP6, board revision R0-1v3). One dongle has two roles and switches between them over USB alone. Neither direction needs a second probe, a button or a soldering iron.

- **Stock WCH-LinkE probe** (`1a86:8010`, RV mode). It flashes and debugs targets with `wlink`, gives SDI print and powers the target's rails.
- **osc adapter** (`1209:0001`). The image this directory holds, the `osc-adapter-wchlinke` bin of osc-adapter-ch32. It runs the servo bus, switches the rails and serves the instrument requests of the OSC adapter protocol (wire operations, edge capture and a request that makes the adapter panic).

## How the switch works

The CH32V305's factory ISP cannot be reached on this package. WCH's LinkE firmware is an 8 KB IAP loader (flash `0x0000`, USB `4348:55e0`) plus an APP image at `0x2000`. The stock firmware and this adapter are both APP images under that same loader, and neither direction erases the loader.

- The loader jumps to the APP only when the APP validity words sit at image offsets `0x50` and `0x54` (`0x12345678` and `0x39373533`) and its arm flag (byte 5 of the `@WCH` signature at `0x08037F08`) reads `0x5A`. The image places the validity words through vector-table entries 20 and 21 (`main.rs`). `ci/check-iap-header.sh` checks the placement in CI.
- Flashing through the loader arms the flag again, so a freshly flashed APP boots on the next reset with no manual step.

## Tools (one-time setup)

- **wlink-iap**, the IAP flasher by cjacker: <https://github.com/cjacker/wlink-iap> (`make && sudo make install`, or keep the binary on `PATH`).
- **Stock firmware image**, `FIRMWARE_CH32V305.bin`. It is in the install directory of WCH's [WCH-LinkUtility](https://www.wch.cn/downloads/WCH-LinkUtility_ZIP.html), which bundles the firmware of each probe. Version 2.22 is known good. Community mirrors exist, but wch.cn is the authoritative source.
- **Adapter image**, built from the repository root:

  ```sh
  cargo image
  llvm-objcopy -O binary \
      target/riscv32imc-unknown-none-elf/release/osc-adapter-wchlinke \
      osc-adapter.bin
  ```

  `llvm-objcopy` comes with the Rust `llvm-tools` component. The image is linked at `0x2000`, under the loader (see `memory.x`).

  `cargo image --features full-speed` builds a test image that offers full speed only (12 Mbit/s, 64-byte bulk packets), for host behavior at full speed. The release image offers high speed.

## Stock LinkE to adapter

```sh
wlink-iap -i                          # stock probe -> IAP mode (4348:55e0)
wlink-iap -f osc-adapter.bin          # flash the adapter APP
```

`wlink-iap -i` uses the stock probe's own protocol to enter IAP mode. After the flash, the dongle enumerates as `1209:0001`.

## Adapter to stock LinkE

The adapter does not speak the stock probe protocol. A client sends the protocol's `ADAPTER_IAP` request (adapter-protocol sec 5.3) instead. The adapter then disarms the loader's flag and resets, and the dongle comes back as the loader (`4348:55e0`). With the `osc-bus` command-line client this is `osc-bus bootloader`. Then:

```sh
wlink-iap -f FIRMWARE_CH32V305.bin    # flash the stock APP, the loader arms itself
```

The dongle boots into the stock probe (`1a86:8010`), which `wlink list` shows.

- The stock firmware boots with the **5V output off** (3V3 is on for SWD). A target whose motor rail is the LinkE's 5V needs `wlink set-power enable5v`.
- No replug is needed. A replug does no harm if the host's USB stack does not see the change.

## Bus wiring

DATA is the header's TX (PB10) and RX (PB11) pins tied together, plus GND. The adapter is full duplex and needs RX on the wire to hear replies and their breaks. The adapter only ever sinks the line (open drain), so DATA needs a pull-up at the adapter end, 680 ohm to the header's 3V3. The 3V3 rail stays on while a separately powered servo is on the bus. With the rail off, the pull-up becomes a pull-down, and the servo reads the held low as a rescue pulse.

## Diagnostics

The INFO record (adapter-protocol sec 5.1) carries what the adapter recorded about its last reset. That is the reset cause (pin, power-on, software, watchdog), the main-loop phase the reset interrupted, and the last trapped exception (`mcause`, `mepc`, `mtval`, with a running count). The record sits in a block of RAM that survives resets. A synchronous exception records itself and resets, and an independent watchdog (2 s nominal) resets a hung loop. Either way the dongle enumerates again by itself.

INFO also carries the adapter's uptime and its count of resets since the last power-on, kept in the same block and cleared by a power-on reset. After a USB drop, an uptime shorter than the time since the drop means the adapter restarted. A longer one means it kept running and the host lost the USB connection.

## Recovery

A broken or interrupted APP flash leaves the dongle in IAP mode, or bootable into it, so `wlink-iap -f` flashes it again. The loader boots into IAP mode whenever the arm flag is disarmed or the APP validity words are missing. Only a corrupted loader (for example SWD writes below `0x2000`) needs a second probe on the SWD header to restore a full image.
