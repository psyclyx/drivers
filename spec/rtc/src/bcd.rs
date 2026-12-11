//! Binary-coded decimal, as `include/linux/bcd.h` defines it.
//!
//! RTC registers (the MC146818's time bytes, the ST v2 year word, a BMC's
//! SEL timestamps) keep each decimal digit in a nibble.

/// `bcd2bin(x)`: `(x & 0x0f) + (x >> 4) * 10`. Defined for every byte;
/// digits above 9 are taken at face value, as the C code does, so the
/// largest result is `bcd2bin(0xff) == 165`. Meaningful for valid BCD
/// ([`bcd_is_valid`]).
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
        assert_eq!(bin2bcd(0), 0x00);
        assert_eq!(bin2bcd(9), 0x09);
        assert_eq!(bin2bcd(10), 0x10);
        assert_eq!(bin2bcd(99), 0x99);
        assert_eq!(bcd2bin(0x20), 20);
        assert_eq!(bcd2bin(0x0a), 10, "non-decimal digit taken at face value");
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

        /// Against a digit-by-digit model.
        #[test]
        fn matches_digit_model(x: u8) {
            prop_assert_eq!(u32::from(bcd2bin(x)), u32::from(x >> 4) * 10 + u32::from(x & 0xf));
        }
    }
}
