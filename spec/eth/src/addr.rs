//! IEEE 802 MAC addresses (Linux `include/linux/etherdevice.h`).

use core::fmt;

/// A 48-bit IEEE 802 MAC address, in transmission (network) byte order.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Hash, PartialOrd, Ord, Default)]
pub struct MacAddr(pub [u8; 6]);

impl MacAddr {
    /// `ff:ff:ff:ff:ff:ff`.
    pub const BROADCAST: Self = Self([0xff; 6]);
    /// `00:00:00:00:00:00`.
    pub const ZERO: Self = Self([0; 6]);

    /// The six octets.
    #[inline]
    #[must_use]
    pub const fn octets(self) -> [u8; 6] {
        self.0
    }

    /// `is_multicast_ether_addr()`: the I/G bit (bit 0 of the first octet)
    /// is set. Broadcast is multicast.
    #[inline]
    #[must_use]
    pub const fn is_multicast(self) -> bool {
        self.0[0] & 0x01 != 0
    }

    /// `is_broadcast_ether_addr()`.
    #[inline]
    #[must_use]
    pub const fn is_broadcast(self) -> bool {
        let a = self.0;
        a[0] & a[1] & a[2] & a[3] & a[4] & a[5] == 0xff
    }

    /// `is_zero_ether_addr()`.
    #[inline]
    #[must_use]
    pub const fn is_zero(self) -> bool {
        let a = self.0;
        a[0] | a[1] | a[2] | a[3] | a[4] | a[5] == 0
    }

    /// `is_valid_ether_addr()`: neither multicast (hence not broadcast)
    /// nor zero. What a driver demands of the address it read from NVM.
    #[inline]
    #[must_use]
    pub const fn is_valid(self) -> bool {
        !self.is_multicast() && !self.is_zero()
    }

    /// `is_local_ether_addr()`: the U/L bit (bit 1 of the first octet).
    #[inline]
    #[must_use]
    pub const fn is_local(self) -> bool {
        self.0[0] & 0x02 != 0
    }
}

impl From<[u8; 6]> for MacAddr {
    #[inline]
    fn from(a: [u8; 6]) -> Self {
        Self(a)
    }
}

impl From<MacAddr> for [u8; 6] {
    #[inline]
    fn from(a: MacAddr) -> Self {
        a.0
    }
}

impl fmt::Display for MacAddr {
    /// `xx:xx:xx:xx:xx:xx` (Linux `%pM`).
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        let m = self.0;
        write!(
            f,
            "{:02x}:{:02x}:{:02x}:{:02x}:{:02x}:{:02x}",
            m[0], m[1], m[2], m[3], m[4], m[5]
        )
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use proptest::prelude::*;
    use std::string::ToString;

    #[test]
    fn classes() {
        assert!(MacAddr::BROADCAST.is_broadcast() && MacAddr::BROADCAST.is_multicast());
        assert!(!MacAddr::BROADCAST.is_valid() && !MacAddr::ZERO.is_valid());
        let qemu = MacAddr([0x52, 0x54, 0x00, 0x12, 0x34, 0x56]);
        assert!(qemu.is_valid() && qemu.is_local() && !qemu.is_multicast());
        assert!(MacAddr([0x01, 0x00, 0x5e, 0, 0, 1]).is_multicast());
        assert_eq!(qemu.to_string(), "52:54:00:12:34:56");
    }

    proptest! {
        #[test]
        fn predicates_match_linux(a: [u8; 6]) {
            let m = MacAddr(a);
            prop_assert_eq!(m.is_zero(), a == [0; 6]);
            prop_assert_eq!(m.is_broadcast(), a == [0xff; 6]);
            prop_assert_eq!(m.is_valid(), a[0] & 1 == 0 && a != [0; 6]);
            prop_assert_eq!(<[u8; 6]>::from(MacAddr::from(a)), a);
        }
    }
}
