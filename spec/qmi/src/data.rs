//! Data endpoint identifiers shared by modem services.
use crate::{Message, ServiceResult};
/// Physical modem interface, separate from a MAP multiplexing number.
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq)]
pub struct Endpoint {
    /// Transport type, for example [`Self::EMBEDDED`].
    pub kind: u32,
    /// Interface number within that transport.
    pub interface: u32,
}
impl Endpoint {
    /// High-speed inter-chip.
    pub const HSIC: u32 = 1;
    /// USB data interface.
    pub const HSUSB: u32 = 2;
    /// PCI Express data interface.
    pub const PCIE: u32 = 3;
    /// Integrated modem datapath.
    pub const EMBEDDED: u32 = 4;
    /// BAM demultiplexer.
    pub const BAM: u32 = 5;
    /// Ethernet interface.
    pub const ETHERNET: u32 = 6;
    /// Encode the eight-byte endpoint tuple.
    pub fn bytes(self) -> [u8; 8] {
        let mut b = [0; 8];
        b[..4].copy_from_slice(&self.kind.to_le_bytes());
        b[4..].copy_from_slice(&self.interface.to_le_bytes());
        b
    }
    /// Read a transport type and interface number.
    pub fn read(b: [u8; 8]) -> Self {
        Self {
            kind: u32::from_le_bytes([b[0], b[1], b[2], b[3]]),
            interface: u32::from_le_bytes([b[4], b[5], b[6], b[7]]),
        }
    }
    /// Parse an optional endpoint field.
    pub fn optional(msg: Message<'_>, tag: u8) -> ServiceResult<Option<Self>> {
        Ok(msg.optional(tag)?.map(Self::read))
    }
}
