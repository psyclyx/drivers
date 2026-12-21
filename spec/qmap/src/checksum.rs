//! MAP checksum metadata. These fields describe the payload alone.
use crate::{Error, Result, short};
/// v4 uplink insertion request.
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq)]
pub struct Insertion {
    /// Offset from the IP header to the transport header.
    pub start: u16,
    /// Transport-relative offset of the two-byte checksum field.
    pub offset: u16,
    /// Apply UDP zero-checksum encoding.
    pub udp: bool,
    /// Compute and insert the checksum.
    pub enabled: bool,
}
impl Insertion {
    /// A complete packet without hardware assistance.
    pub const NONE: Self = Self {
        start: 0,
        offset: 0,
        udp: false,
        enabled: false,
    };
    /// Verify that an enabled request cannot write outside this packet.
    pub const fn valid(self, length: usize) -> bool {
        self.offset < 0x4000
            && (!self.enabled || self.start as usize + self.offset as usize + 2 <= length)
    }
    /// Pack the network-order offset and flags.
    pub fn bytes(self) -> Result<[u8; 4]> {
        if self.offset >= 0x4000 {
            return Err(Error::Checksum);
        }
        let [a, b] = self.start.to_be_bytes();
        let [c, d] = (self.offset | (u16::from(self.udp) << 14) | (u16::from(self.enabled) << 15))
            .to_be_bytes();
        Ok([a, b, c, d])
    }
    /// Decode without checking the payload length.
    pub fn read(bytes: [u8; 4]) -> Self {
        let flags = short(&bytes, 2);
        Self {
            start: short(&bytes, 0),
            offset: flags & 0x3fff,
            udp: flags & 0x4000 != 0,
            enabled: flags & 0x8000 != 0,
        }
    }
}
/// v4 downlink checksum metadata following the padded payload.
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq)]
pub struct Trailer {
    /// The device supplied a checksum.
    pub valid: bool,
    /// Start of checksum coverage.
    pub start: u16,
    /// Number of covered bytes.
    pub length: u16,
    /// Network-order checksum, as a host integer.
    pub value: u16,
}
impl Trailer {
    /// Wire size in bytes.
    pub const BYTES: usize = 8;
    /// Encode with reserved bits zero.
    pub fn bytes(self) -> [u8; 8] {
        let mut out = [0; 8];
        out[1] = u8::from(self.valid);
        out[2..4].copy_from_slice(&self.start.to_be_bytes());
        out[4..6].copy_from_slice(&self.length.to_be_bytes());
        out[6..].copy_from_slice(&self.value.to_be_bytes());
        out
    }
    /// Read the defined fields.
    pub fn read(bytes: [u8; 8]) -> Self {
        Self {
            valid: bytes[1] & 1 != 0,
            start: short(&bytes, 2),
            length: short(&bytes, 4),
            value: short(&bytes, 6),
        }
    }
}
/// v5 checksum extension for uplink or downlink.
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq)]
pub struct Checksum {
    /// Uplink requests hardware checksum. Downlink reports a valid checksum.
    pub valid: bool,
    /// Prioritize this packet.
    pub priority: bool,
}
impl Checksum {
    /// Header type in bits 7 to 1.
    pub const TYPE: u8 = 2;
    /// Encode a terminal checksum header.
    pub const fn bytes(self) -> [u8; 4] {
        [
            Self::TYPE << 1,
            ((self.valid as u8) << 7) | ((self.priority as u8) << 5),
            0,
            0,
        ]
    }
    /// Read a terminal checksum header and ignore device-reserved bits.
    pub const fn read(bytes: [u8; 4]) -> Result<Self> {
        if bytes[0] != Self::TYPE << 1 {
            return Err(Error::Extension);
        }
        Ok(Self {
            valid: bytes[1] & 0x80 != 0,
            priority: bytes[1] & 0x20 != 0,
        })
    }
}
