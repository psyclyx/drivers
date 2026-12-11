//! Binary-coded decimal (`include/linux/bcd.h`, `lib/bcd.c`).

/// `bin2bcd`: `0..=99` to two BCD digits. Values above 99 wrap the tens
/// digit the way the C code's `(val / 10) << 4` does.
#[inline]
#[must_use]
pub const fn bin2bcd(val: u8) -> u8 {
    ((val / 10) << 4) | (val % 10)
}

/// `bcd2bin`: two BCD digits to binary. Digits above 9 are taken at face
/// value, as the C code does (`(val & 0x0f) + (val >> 4) * 10`).
#[inline]
#[must_use]
pub const fn bcd2bin(val: u8) -> u8 {
    (val & 0x0f).wrapping_add((val >> 4).wrapping_mul(10))
}

#[cfg(test)]
mod tests {
    use super::*;
    use proptest::prelude::*;

    #[test]
    fn known() {
        assert_eq!(bin2bcd(0), 0x00);
        assert_eq!(bin2bcd(9), 0x09);
        assert_eq!(bin2bcd(10), 0x10);
        assert_eq!(bin2bcd(99), 0x99);
        assert_eq!(bcd2bin(0x99), 99);
        assert_eq!(bcd2bin(0x20), 20);
        assert_eq!(bcd2bin(0x0a), 10, "non-decimal digit taken at face value");
    }

    proptest! {
        #[test]
        fn roundtrip(v in 0u8..100) {
            prop_assert_eq!(bcd2bin(bin2bcd(v)), v);
            prop_assert!(bin2bcd(v) & 0x0f <= 9);
            prop_assert!(bin2bcd(v) >> 4 <= 9);
        }
    }
}
