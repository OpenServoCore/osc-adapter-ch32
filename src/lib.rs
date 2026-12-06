//! osc-adapter-ch32 - the adapter column's orchestration crate
//! (driver-pattern sec 2.4/2.6): CH32V305 providers for the interfaces of
//! `osc_bus_controller` (the engine's) and `osc_adapter_core` (the USBHS
//! endpoints under the pipe, the digital outputs), and the hand-off to the
//! IAP loader. All protocol logic and the USB device's state machines live
//! in those two crates; nothing here decodes a frame.
//!
//! One chip, one board (WCH-LinkE R0-1v3 as `osc-adapter-wchlinke`):
//! layers stay flat files, and the pin map lives in `providers::pins`
//! with its rules instead of behind a wiring schema.
//!
//! `hal::*` access is confined to `providers/` and `runtime/` (grid law 3).

#![no_std]
#![feature(sync_unsafe_cell)]
#![cfg_attr(target_arch = "riscv32", feature(abi_riscv_interrupt))]

#[cfg(feature = "tinymem")]
use tinymem as _;

pub(crate) mod hal;
pub(crate) mod providers;
pub mod runtime;
