//! Base protocol: who the platform is. linux: base.c.
use crate::front;

/// Protocol number.
pub const PROTOCOL: u8 = 0x10;
/// Vendor name.
pub const DISCOVER_VENDOR: u8 = 3;
/// Name below the vendor. It tells several platforms of a chip apart.
pub const DISCOVER_SUB_VENDOR: u8 = 4;
/// Version of the implementation, one vendor-defined word.
pub const DISCOVER_IMPLEMENTATION: u8 = 5;

/// Protocol attributes.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Attributes {
    /// Protocols without the base protocol.
    pub protocols: u8,
    /// Agents.
    pub agents: u8,
}
impl Attributes {
    /// Decode the reply.
    #[must_use]
    pub fn parse(reply: &[u32]) -> Option<Self> {
        let [v] = front(reply)?;
        Some(Self {
            protocols: v as u8,
            agents: (v >> 8) as u8,
        })
    }
}
