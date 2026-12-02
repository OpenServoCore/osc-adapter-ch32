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
/// pipe). The server asks for a slot before it takes a request or an
/// engine event, builds at most one record in it, and commits the record's
/// length. A sink without a slot holds the server back, so no record is
/// ever dropped.
pub trait RecordSink {
    /// Returns room for one record, at least [`MAX_RESPONSE`] bytes, or
    /// `None` while the sink is full.
    fn slot(&mut self) -> Option<&mut [u8]>;
    /// Queues the first `len` bytes of the slot last returned as one
    /// record.
    fn commit(&mut self, len: usize);
}
