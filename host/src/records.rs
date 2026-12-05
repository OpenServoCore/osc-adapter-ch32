//! The sizes of the link records and of the buffer requests are received
//! into, and the sink responses are built in. The engine, the pipe and the
//! link server share them, and this module depends on none of the three.

/// Largest request the adapter accepts, `len` included: comfortably past
/// an OSC_EXCHANGE with a 252-byte payload.
pub const MAX_REQUEST: usize = 512;
/// Largest response the adapter sends, `len` included: a FRAME carrying a
/// full osc status, an edge drain at its cap.
pub const MAX_RESPONSE: usize = 300;
/// Bytes of request buffer the [`Endpoints`](crate::traits::Endpoints)
/// provider owns.
pub const REQUEST_BUFFER_LEN: usize = 2048;

/// Where outbound records go (the USB IN queue, a test log, a simulated
/// pipe). The server asks for room before it takes a request or an engine
/// event and builds at most one record in it. A full sink holds the server
/// back, so no record is ever dropped.
pub trait RecordSink {
    /// Hands room for one record, at least [`MAX_RESPONSE`] bytes, to
    /// `build` and queues the first bytes of it, as many as `build` returns.
    /// A return of 0 queues nothing. Returns false, without calling
    /// `build`, while the sink is full.
    fn record(&mut self, build: impl FnOnce(&mut [u8]) -> usize) -> bool;
}
