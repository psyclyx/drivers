//! Target addresses.
//!
//! Linux carries an address as a `u16` plus the `I2C_M_TEN` flag; here the
//! flag is part of the value, so a 10-bit address cannot be sent as a 7-bit
//! one by forgetting a flag. The validity rules are Linux's
//! (`i2c_check_addr_validity`, `i2c_check_7bit_addr_validity_strict` in
//! `drivers/i2c/i2c-core-base.c`).

use core::fmt;

/// An I2C target address: 7-bit (`0x00..=0x7f`) or 10-bit (`0x000..=0x3ff`).
#[derive(Clone, Copy, PartialEq, Eq, Hash, PartialOrd, Ord)]
pub struct Addr {
    raw: u16,
    ten: bool,
}

impl Addr {
    /// A 7-bit address, if `a <= 0x7f`.
    #[inline]
    #[must_use]
    pub const fn seven(a: u8) -> Option<Self> {
        if a <= 0x7f {
            Some(Self {
                raw: a as u16,
                ten: false,
            })
        } else {
            None
        }
    }

    /// A 7-bit address; panics (at compile time in a `const`) if `a > 0x7f`.
    #[inline]
    #[must_use]
    pub const fn new(a: u8) -> Self {
        match Self::seven(a) {
            Some(x) => x,
            None => panic!("7-bit I2C address out of range"),
        }
    }

    /// A 10-bit address, if `a <= 0x3ff` (`I2C_M_TEN`).
    #[inline]
    #[must_use]
    pub const fn ten(a: u16) -> Option<Self> {
        if a <= 0x3ff {
            Some(Self { raw: a, ten: true })
        } else {
            None
        }
    }

    /// The address bits (7 or 10 of them).
    #[inline(always)]
    #[must_use]
    pub const fn raw(self) -> u16 {
        self.raw
    }

    /// Is this a 10-bit address?
    #[inline(always)]
    #[must_use]
    pub const fn is_ten_bit(self) -> bool {
        self.ten
    }

    /// The 7-bit address, or `None` for a 10-bit one.
    #[inline(always)]
    #[must_use]
    pub const fn seven_bit(self) -> Option<u8> {
        if self.ten { None } else { Some(self.raw as u8) }
    }

    /// The first byte on the wire for a 7-bit address: address in bits 7:1,
    /// R/W# in bit 0 (`i2c_8bit_addr_from_msg`). For a 10-bit address it is
    /// the `11110xx` prefix byte carrying the top two address bits.
    #[inline]
    #[must_use]
    pub const fn wire_byte(self, read: bool) -> u8 {
        let rw = read as u8;
        if self.ten {
            0xf0 | (((self.raw >> 8) as u8 & 0x3) << 1) | rw
        } else {
            ((self.raw as u8) << 1) | rw
        }
    }

    /// `i2c_check_addr_validity`: 7-bit addresses `0x01..=0x7f` (0 is the
    /// general call), 10-bit `0x000..=0x3ff`.
    #[inline]
    #[must_use]
    pub const fn is_valid(self) -> bool {
        if self.ten {
            self.raw <= 0x3ff
        } else {
            self.raw != 0 && self.raw <= 0x7f
        }
    }

    /// `i2c_check_7bit_addr_validity_strict`: a 7-bit address outside the
    /// reserved ranges (`0x00..=0x07` and `0x78..=0x7f`) that a client may
    /// be bound to. Always true for a 10-bit address.
    #[inline]
    #[must_use]
    pub const fn is_valid_strict(self) -> bool {
        self.ten || (self.raw >= 0x08 && self.raw <= 0x77)
    }
}

impl fmt::Debug for Addr {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        fmt::Display::fmt(self, f)
    }
}

impl fmt::Display for Addr {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        if self.ten {
            write!(f, "{:#05x}(10-bit)", self.raw)
        } else {
            write!(f, "{:#04x}", self.raw)
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn ranges() {
        assert!(Addr::seven(0x80).is_none());
        assert!(Addr::ten(0x400).is_none());
        assert!(!Addr::new(0).is_valid());
        assert!(Addr::new(0x50).is_valid_strict());
        assert!(!Addr::new(0x78).is_valid_strict());
        assert!(!Addr::new(0x07).is_valid_strict());
        assert_eq!(Addr::new(0x50).wire_byte(true), 0xa1);
        assert_eq!(Addr::ten(0x3a5).unwrap().wire_byte(false), 0xf6);
        assert_eq!(Addr::new(0x2c).seven_bit(), Some(0x2c));
        assert_eq!(Addr::ten(0x2c).unwrap().seven_bit(), None);
    }
}
