//! Client identifiers: the `uuid_le` an ME client is enumerated by
//! (`struct mei_client_properties.protocol_name`).

use core::fmt;

/// A client UUID in Linux's `uuid_le` byte order: the first three fields
/// little-endian, the last eight bytes as written.
#[derive(Clone, Copy, PartialEq, Eq, Hash, PartialOrd, Ord, Default)]
pub struct Uuid(pub [u8; 16]);

impl Uuid {
    /// `NULL_UUID_LE`.
    pub const NULL: Self = Self([0; 16]);

    /// `UUID_LE(a, b, c, d0, .., d7)`.
    #[must_use]
    pub const fn le(a: u32, b: u16, c: u16, d: [u8; 8]) -> Self {
        let a = a.to_le_bytes();
        let b = b.to_le_bytes();
        let c = c.to_le_bytes();
        Self([
            a[0], a[1], a[2], a[3], b[0], b[1], c[0], c[1], d[0], d[1], d[2], d[3], d[4], d[5],
            d[6], d[7],
        ])
    }

    /// From the 16 bytes on the wire.
    #[must_use]
    pub const fn from_bytes(b: [u8; 16]) -> Self {
        Self(b)
    }

    /// `MEI_UUID_MKHIF_FIX` (`bus-fixup.c`): the fixed-address MKHI client
    /// Linux asks for the firmware version.
    pub const MKHIF_FIX: Self = Self::le(
        0x5521_3584,
        0x9a29,
        0x4916,
        [0xba, 0xdf, 0x0f, 0xb7, 0xed, 0x68, 0x2a, 0xeb],
    );
    /// `MEI_UUID_WD` (`bus-fixup.c`): the watchdog client.
    pub const WD: Self = Self::le(
        0x05B7_9A6F,
        0x4628,
        0x4D7F,
        [0x89, 0x9D, 0xA9, 0x15, 0x14, 0xCB, 0x32, 0xAB],
    );
    /// `MEI_UUID_HDCP` (`bus-fixup.c`).
    pub const HDCP: Self = Self::le(
        0xB638_AB7E,
        0x94E2,
        0x4EA2,
        [0xA5, 0x52, 0xD1, 0xC5, 0x4B, 0x62, 0x7F, 0x04],
    );
    /// `MEI_UUID_NFC_INFO` (`bus-fixup.c`).
    pub const NFC_INFO: Self = Self::le(
        0xd2de_1625,
        0x382d,
        0x417d,
        [0x48, 0xa4, 0xef, 0xab, 0xba, 0x8a, 0x12, 0x06],
    );
}

impl fmt::Display for Uuid {
    /// `%pUl`: the canonical text form of a `uuid_le`.
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        let b = &self.0;
        write!(
            f,
            "{:08x}-{:04x}-{:04x}-{:02x}{:02x}-{:02x}{:02x}{:02x}{:02x}{:02x}{:02x}",
            u32::from_le_bytes([b[0], b[1], b[2], b[3]]),
            u16::from_le_bytes([b[4], b[5]]),
            u16::from_le_bytes([b[6], b[7]]),
            b[8],
            b[9],
            b[10],
            b[11],
            b[12],
            b[13],
            b[14],
            b[15]
        )
    }
}

impl fmt::Debug for Uuid {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        fmt::Display::fmt(self, f)
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use std::string::ToString;

    #[test]
    fn text_form_is_pul() {
        assert_eq!(
            Uuid::MKHIF_FIX.to_string(),
            "55213584-9a29-4916-badf-0fb7ed682aeb"
        );
        assert_eq!(Uuid::MKHIF_FIX.0[0], 0x84);
        assert_eq!(Uuid::MKHIF_FIX.0[8], 0xba);
        assert_eq!(
            Uuid::NULL.to_string(),
            "00000000-0000-0000-0000-000000000000"
        );
    }
}
