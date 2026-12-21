//! Reflected CRC-16 using polynomial `0x1021` (reflected `0x8408`).
//!
//! Supply the protocol's initial register. The accumulator is unchanged
//! by an empty slice. Apply any final XOR and wire byte order separately.
//! Useful for MIPI packet checksums, ISO 7816 T=1 blocks and ISO 14443
//! polling frames. A CRC provides error detection without authentication.

/// Advance the reflected register by one byte, least significant bit first.
#[must_use]
#[inline]
pub const fn byte(state: u16, value: u8) -> u16 {
    // Folding the low nibble first reduces eight reflected steps to
    // three taps, all within the remaining 16-bit register.
    let mix = value ^ (state as u8);
    let fold = (mix ^ (mix << 4)) as u16;
    (state >> 8) ^ (fold << 8) ^ (fold << 3) ^ (fold >> 4)
}

/// Append a chunk in transmission order, with no final inversion.
///
/// ```
/// use hw::crc16::extend;
/// let header = extend(0xffff, b"123");
/// assert_eq!(extend(header, b"456789"), 0x6f91);
/// ```
#[must_use]
#[inline]
pub fn extend(mut state: u16, bytes: &[u8]) -> u16 {
    for &value in bytes {
        state = byte(state, value);
    }
    state
}
#[cfg(test)]
mod tests {
    use super::{byte, extend};
    use proptest::prelude::*;
    #[test]
    fn check_string() {
        assert_eq!(extend(0, b"123456789"), 0x2189);
        assert_eq!(extend(0xffff, b"123456789"), 0x6f91);
        assert_eq!(extend(0x6363, b"123456789"), 0xbf05);
    }
    proptest! {
        #[test]
        fn splits(seed in any::<u16>(),data in prop::collection::vec(any::<u8>(),0..256),cut in 0..256usize){
            let (head,tail)=data.split_at(cut.min(data.len()));
            let expected=data.iter().copied().fold(seed,byte);
            prop_assert_eq!(extend(extend(seed,head),tail),expected);
        }
    }
}
#[cfg(kani)]
#[kani::proof]
#[kani::unwind(9)]
fn serial_recurrence() {
    let state: u16 = kani::any();
    let value: u8 = kani::any();
    let mut serial = state ^ u16::from(value);
    for _ in 0..8 {
        serial = if serial & 1 != 0 {
            (serial >> 1) ^ 0x8408
        } else {
            serial >> 1
        };
    }
    assert_eq!(byte(state, value), serial);
}
