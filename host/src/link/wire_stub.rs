//! `wire` without the `bench` feature: the server never advertises
//! INSTRUMENT, so it answers UNSUPPORTED before reaching here.

use osc_adapter_link::record;

use crate::engine::{HostBus, Span};
use crate::traits::Providers;

pub(super) fn handle<P: Providers>(
    kind: u8,
    seq: u16,
    _body: Span,
    _bus: &mut HostBus<P>,
    out: &mut [u8],
) -> usize {
    record::error(out, seq, kind, record::ERR_UNSUPPORTED).len()
}
