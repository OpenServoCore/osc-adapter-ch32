//! Provider layer - implements the `osc_host::traits` interfaces over HAL
//! primitives, plus the two system providers (clocks, pins) called once
//! from bringup.

pub mod clocks;
pub mod deadline;
pub mod digital_out;
#[cfg_attr(not(feature = "bench"), path = "edges_stub.rs")]
pub mod edges;
pub mod pins;
pub mod ring;
pub mod tx_wire;
pub mod usart_baud;
