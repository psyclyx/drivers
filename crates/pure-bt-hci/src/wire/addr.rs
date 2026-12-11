//! `bdaddr_t`: a 48-bit device address, little-endian on the wire.

use core::fmt;

/// A Bluetooth device address as it travels in HCI packets: least
/// significant byte first (`bdaddr_t`). `Display` prints it the usual way,
/// most significant byte first (`%pMR`).
#[derive(Clone, Copy, PartialEq, Eq, Hash, PartialOrd, Ord, Default)]
pub struct BdAddr(pub [u8; 6]);

impl BdAddr {
    /// `BDADDR_ANY`: all zeros.
    pub const ANY: Self = Self([0; 6]);
    /// `BDADDR_NONE`: all ones.
    pub const NONE: Self = Self([0xff; 6]);

    /// From the six wire bytes at `b[0..6]`; `None` if `b` is shorter.
    #[inline]
    #[must_use]
    pub fn from_wire(b: &[u8]) -> Option<Self> {
        let a: [u8; 6] = b.get(..6)?.try_into().ok()?;
        Some(Self(a))
    }

    /// From the printed order (`[0x00, 0x1a, 0x7d, ..]` for
    /// `00:1A:7D:..`).
    #[inline]
    #[must_use]
    pub const fn from_msb(m: [u8; 6]) -> Self {
        Self([m[5], m[4], m[3], m[2], m[1], m[0]])
    }

    /// `!bacmp(addr, BDADDR_ANY)`.
    #[inline]
    #[must_use]
    pub const fn is_any(&self) -> bool {
        u64::from_le_bytes([
            self.0[0], self.0[1], self.0[2], self.0[3], self.0[4], self.0[5], 0, 0,
        ]) == 0
    }

    /// `baswap`: reverse the byte order (for a `local-bd-address`
    /// property stored big-endian, `HCI_QUIRK_BDADDR_PROPERTY_BROKEN`).
    #[inline]
    #[must_use]
    pub const fn swapped(self) -> Self {
        let a = self.0;
        Self([a[5], a[4], a[3], a[2], a[1], a[0]])
    }
}

impl fmt::Display for BdAddr {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        let a = self.0;
        write!(
            f,
            "{:02X}:{:02X}:{:02X}:{:02X}:{:02X}:{:02X}",
            a[5], a[4], a[3], a[2], a[1], a[0]
        )
    }
}

impl fmt::Debug for BdAddr {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        write!(f, "BdAddr({self})")
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use std::format;

    #[test]
    fn printed_msb_first() {
        let a = BdAddr::from_msb([0x00, 0x1a, 0x7d, 0xda, 0x71, 0x13]);
        assert_eq!(a.0, [0x13, 0x71, 0xda, 0x7d, 0x1a, 0x00]);
        assert_eq!(format!("{a}"), "00:1A:7D:DA:71:13");
        assert_eq!(a.swapped().swapped(), a);
        assert!(BdAddr::ANY.is_any() && !a.is_any());
        assert_eq!(BdAddr::from_wire(&a.0), Some(a));
        assert_eq!(BdAddr::from_wire(&[1, 2, 3]), None);
    }
}
