//! Binary-coded decimal, as `include/linux/bcd.h` defines it.
//!
//! The MC146818 keeps every time and date byte in BCD unless
//! `RTC_DM_BINARY` is set, and on x86 Linux assumes BCD regardless
//! (`RTC_ALWAYS_BCD = 1`); see [`Encoding`](crate::wire::Encoding).

/// `bcd2bin(x)`: `(x & 0x0f) + (x >> 4) * 10`. Defined for every byte;
/// meaningful for valid BCD (see [`bcd_is_valid`]). The largest result is
/// `bcd2bin(0xff) == 165`.
#[inline(always)]
#[must_use]
pub const fn bcd2bin(x: u8) -> u8 {
    (x & 0x0f) + (x >> 4) * 10
}

/// `bin2bcd(x)`: `((x / 10) << 4) + x % 10`. Meaningful for `x < 100`;
/// above that the tens nibble overflows as it does in Linux's `unsigned
/// char` return.
#[inline(always)]
#[must_use]
pub const fn bin2bcd(x: u8) -> u8 {
    ((x / 10) << 4).wrapping_add(x % 10)
}

/// `bcd_is_valid(x)`: both nibbles are decimal digits.
#[inline(always)]
#[must_use]
pub const fn bcd_is_valid(x: u8) -> bool {
    (x & 0x0f) < 10 && (x >> 4) < 10
}

#[cfg(test)]
mod tests {
    use super::*;
    use proptest::prelude::*;

    #[test]
    fn known_values() {
        assert_eq!(bcd2bin(0x59), 59);
        assert_eq!(bin2bcd(59), 0x59);
        assert_eq!(bcd2bin(0x00), 0);
        assert_eq!(bin2bcd(99), 0x99);
        assert_eq!(bcd2bin(0xff), 165);
        assert!(bcd_is_valid(0x99));
        assert!(!bcd_is_valid(0x9a));
        assert!(!bcd_is_valid(0xa0));
    }

    proptest! {
        #[test]
        fn roundtrip_below_100(v in 0u8..100) {
            let b = bin2bcd(v);
            prop_assert!(bcd_is_valid(b));
            prop_assert_eq!(bcd2bin(b), v);
        }

        #[test]
        fn valid_bcd_roundtrips(x: u8) {
            if bcd_is_valid(x) {
                prop_assert!(bcd2bin(x) < 100);
                prop_assert_eq!(bin2bcd(bcd2bin(x)), x);
            }
        }
    }
}
