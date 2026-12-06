//! Orchestration: registry (installed instances), init (bringup order),
//! isr (transport vector bodies), trap (vector-table backstops), crash (the
//! reset-surviving record the backstop and the watchdog leave behind), run
//! (the main loop).

pub(crate) mod crash;
pub(crate) mod init;
pub mod isr;
pub(crate) mod registry;
pub mod run;
pub(crate) mod trap;

pub(crate) use registry::Drivers;
