//! The link layer: the chip-agnostic server that bridges pipe records
//! (`osc_adapter_link::record`) to the engine, and the adapter's own size
//! limits, which INFO reports (link sec 4.1).
//! Depends on `engine`; the engine never depends on this.

use osc_adapter_link::record::HEADER;

use crate::engine::MAX_TB_PAYLOAD;

pub mod server;
#[cfg_attr(not(feature = "bench"), path = "wire_stub.rs")]
mod wire;

pub use server::{AdapterRequest, LinkServer, Rails, RecordSink};

/// Largest request the adapter accepts, `len` included: comfortably past
/// an OSC_EXCHANGE with a 252-byte payload.
pub const MAX_REQUEST: usize = 512;
/// Largest response the adapter sends, `len` included: a FRAME carrying a
/// full osc status, an edge drain at its cap.
pub const MAX_RESPONSE: usize = 300;
// A tinyboot FRAME at the largest data fits a response.
const _: () = assert!(HEADER + 1 + 6 + MAX_TB_PAYLOAD <= MAX_RESPONSE);
/// Largest WIRE_BURST frame train: a whole request less its header.
pub const WIRE_BURST_STREAM_MAX: usize = MAX_REQUEST - HEADER;
/// Per-polarity entry cap on one edge drain (keeps the result inside the
/// largest response).
pub const DRAIN_MAX: usize = 64;
