//! IPA v01 AP and modem services over QRTR. This covers embedded
//! service initialization, endpoint reporting, filter provisioning,
//! datapath control, quotas and statistics. Both peers can issue requests.
//! linux: drivers/net/ipa/ipa_qmi_msg.c, downstream ipa_v3/ipa_qmi_service_v01.c.
use crate::service::response;
pub use crate::service::{respond, status};
pub mod control;
pub mod filter;
pub mod init;
pub mod stats;
pub use init::{Bounds, Init, Ready, Registration, Span};
/// Service number shared by AP and modem.
pub const SERVICE: u32 = 0x31;
/// QMI service major version.
pub const VERSION: u8 = 1;
/// Instance advertised by the application processor.
pub const HOST: u32 = 1;
/// Instance advertised by the modem.
pub const MODEM: u32 = 2;
/// Modem indication subscription.
pub const REGISTER: u16 = 0x20;
/// Configure modem driver.
pub const INIT: u16 = 0x21;
/// AP initialization indication.
pub const COMPLETE: u16 = 0x22;
/// Request filter installation.
pub const INSTALL: u16 = 0x23;
/// Confirm installed filters.
pub const NOTIFY: u16 = 0x24;
/// Enable forced datapath clear.
pub const CLEAR: u16 = 0x25;
/// Disable forced datapath clear.
pub const RELEASE: u16 = 0x26;
/// Peripheral link configuration.
pub const CONFIG: u16 = 0x27;
/// Filter and pipe statistics.
pub const STATS: u16 = 0x30;
/// Network statistics by mux ID.
pub const APN: u16 = 0x31;
/// Configure megabyte quotas.
pub const QUOTA: u16 = 0x32;
/// Quota notification.
pub const REACHED: u16 = 0x33;
/// Withdraw quotas.
pub const STOP: u16 = 0x34;
/// Modem driver initialization complete.
pub const LOADED: u16 = 0x35;
/// Extended filter installation.
pub const EXTENDED: u16 = 0x37;
/// Enable per-client statistics.
pub const ENABLE_CLIENTS: u16 = 0x38;
/// Read per-client statistics.
pub const CLIENTS: u16 = 0x39;
/// Uplink firewall provisioning and completion indication.
pub const FIREWALL: u16 = 0x3a;
/// Endpoint description indication.
pub const ENDPOINTS: u16 = 0x3f;
/// Add offload connections.
pub const ADD: u16 = 0x41;
/// Remove offload connections.
pub const REMOVE: u16 = 0x42;
/// Flags are plain bytes that a peer may leave uninitialized. Neither reference
/// driver looks at more than whether they are zero, and refusing a message for
/// one stalls the modem.
fn flag(msg: crate::Message<'_>, tag: u8) -> crate::ServiceResult<Option<bool>> {
    Ok(msg.optional_u8(tag)?.map(|v| v != 0))
}
fn word(b: &[u8], i: usize) -> u32 {
    u32::from_le_bytes([b[i], b[i + 1], b[i + 2], b[i + 3]])
}
fn put(b: &mut [u8], i: usize, v: u32) {
    b[i..i + 4].copy_from_slice(&v.to_le_bytes());
}
