//! Frame-store provider: binds `FrameStore` to the request buffer the
//! endpoints provider owns, so the USART TX DMA sends each frame from the
//! request it came in.

use core::ops::Range;

use osc_adapter_core::pipe::REQUEST_BUFFER_LEN;
use osc_bus_controller::traits;

use crate::providers::endpoints;

/// Production binding to the bulk OUT endpoint's request buffer.
pub struct FrameStore;

impl traits::FrameStore for FrameStore {
    const LEN: usize = REQUEST_BUFFER_LEN;

    fn bytes(&mut self, range: Range<usize>) -> &mut [u8] {
        endpoints::requests(range)
    }
}
