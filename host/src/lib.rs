//! osc-host: the host-side (bus-scheduler) core library - engine + link.
//!
//! Grid position (driver-pattern sec 2.6): core-lib row, host column.
//! Depends on the foundation row only; sans-io, alloc-free, no statics -
//! multi-instance by construction. The engine schedules the wire (one
//! outstanding command, every protocol deadline runs here, never
//! client-side); the link server turns the requests and records of
//! `osc-adapter-link` into engine commands and back. The pipe is the USB
//! device that carries those records, and the LED shows the pipe's
//! activity.
//!
//! The modules depend on each other in one direction. A private leaf
//! module holds the sizes of the records and of the request buffer, and
//! the record sink. The engine and the pipe use it and [`traits`] only. The
//! link server uses those and the engine.
//!
//! The provider traits in [`traits`] belong to this crate, their consumer
//! (driver-pattern sec 5.1). No crate is shared with the bus devices,
//! because the two ends of the bus meet only on the wire (driver-pattern
//! sec 2.6, grid law 2).
#![no_std]

#[cfg(test)]
extern crate std;

pub mod engine;
pub mod led;
pub mod link;
pub mod pipe;
mod records;
pub mod traits;

#[cfg(test)]
pub(crate) mod testutil;
