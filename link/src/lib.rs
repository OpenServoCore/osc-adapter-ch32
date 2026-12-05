//! The records a client exchanges with an osc-native USB adapter.
//!
//! An osc adapter owns a servo bus and runs every bus protocol deadline
//! itself. A client is a program on the USB host, and it never touches the
//! wire. It sends request records over a reliable ordered byte pipe, and
//! the adapter answers each request with records on the same `seq`. FRAMEs
//! carry the replies the adapter received, and exactly one DONE or ERROR
//! ends the request. The link is specified in
//! [`docs/osc-adapter-link.md`](https://github.com/OpenServoCore/osc-host-ch32/blob/main/docs/osc-adapter-link.md),
//! cited here as `link sec N`.
//!
//! - [`record`] holds the kinds, codes and bit values, the builders of
//!   every record and the parsers of the envelope and of the results.
//! - [`request`] holds the bus commands and their outcomes.
//! - [`usb`] holds the USB identity and the request that opens a session.
//!
//! The crate is `no_std` and allocation-free. Every builder writes into a
//! caller's buffer and every parser borrows from one.
//!
//! # Example
//!
//! A client asks for INFO and reads the answer. Here the adapter's answer
//! is built in place with the same crate.
//!
//! ```
//! use osc_adapter_link::record::{self, Info, Record, Response};
//!
//! let mut out = [0u8; 16];
//! let req = record::request(&mut out, record::GET_INFO, 7, &[])?;
//! assert_eq!(req, [3, 0, record::GET_INFO, 7, 0]);
//!
//! # let mut pipe = [0u8; 64];
//! # let sent = Info { max_request: 512, max_response: 300, ..Info::default() };
//! # let n = record::done(&mut pipe, 7, record::GET_INFO, |r| sent.write(r))?.len();
//! // `pipe[..n]` holds what the adapter sent back.
//! let (rec, used) = Record::parse(&pipe[..n]).unwrap().expect("one whole record");
//! assert_eq!((rec.seq, used), (7, n));
//! let Some(Response::Done { kind: record::GET_INFO, result }) = Response::parse(&rec) else {
//!     panic!("no DONE for GET_INFO");
//! };
//! let info = Info::parse(result).expect("an INFO result");
//! assert_eq!(info.max_request, 512);
//! # Ok::<(), record::Error>(())
//! ```
#![no_std]
#![warn(missing_docs)]

pub mod record;
pub mod request;
pub mod usb;
