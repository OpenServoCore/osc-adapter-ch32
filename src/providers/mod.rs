//! Provider layer - implements the `osc_bus_controller::traits` and
//! `osc_adapter_core::traits` interfaces over HAL primitives, plus the
//! system providers: clocks and pins, called once from bringup, and the
//! loader, called once to leave for it.

pub mod clocks;
pub mod deadline;
pub mod digital_out;
#[cfg_attr(not(feature = "instrument"), path = "edges_stub.rs")]
pub mod edges;
pub mod endpoints;
pub mod frame_store;
pub mod loader;
pub mod pins;
pub mod ring;
pub mod tx_wire;
pub mod usart_baud;
