//! The USB carrier (link sec 8). It holds the device's identity and the
//! control request that opens a session.

/// The adapter's USB vendor ID, pid.codes (link sec 8.1).
pub const VID: u16 = 0x1209;
/// The adapter's USB product ID, pid.codes' test PID before release (link
/// sec 8.1).
pub const PID: u16 = 0x0001;

/// The vendor OUT control request on EP0 that opens a session (link sec
/// 8.2): bmRequestType `0x41` (vendor, interface), wValue 0, wIndex 0, no
/// data.
///
/// It is a carrier signal and not a record, because the bulk pipe may
/// still hold the old session's bytes. SET_CONFIGURATION is no substitute,
/// because WebUSB skips it when the configuration is already active.
pub const USB_REQ_OPEN_SESSION: u8 = 0x01;
