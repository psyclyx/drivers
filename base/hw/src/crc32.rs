//! IEEE CRC-32 register updates in either bit order.
//!
//! linux: lib/crc32.c, crc32_le and crc32_be. Provide the protocol's
//! initial register. The functions do not invert the final result, so
//! split buffers can feed the next call directly. CRC detects errors.
//! Authenticate firmware and other trusted input separately.
//!
//! ```
//! use hw::crc32::{be,le};
//! assert_eq!(!le(le(!0,b"123"),b"456789"),0xcbf4_3926);
//! assert_eq!(be(!0,b"123456789"),0x0376_e6e7);
//! ```

/// Polynomial with bit 31 receiving feedback.
pub const POLY_LE: u32 = 0xedb8_8320;
/// Polynomial with bit 0 receiving feedback.
pub const POLY_BE: u32 = 0x04c1_1db7;

/// Reflected register, least significant bit of each byte first.
#[inline]
#[must_use]
pub const fn le(seed: u32, data: &[u8]) -> u32 {
    extend::<true>(seed, data)
}

/// Non-reflected register, most significant bit of each byte first.
#[inline]
#[must_use]
pub const fn be(seed: u32, data: &[u8]) -> u32 {
    extend::<false>(seed, data)
}

#[inline]
const fn extend<const REFLECTED: bool>(mut state: u32, data: &[u8]) -> u32 {
    let mut i = 0;
    while i < data.len() {
        let byte = data[i] as u32;
        state ^= if REFLECTED { byte } else { byte << 24 };
        let mut bit = 0;
        while bit < 8 {
            state = if REFLECTED {
                (state >> 1) ^ if state & 1 != 0 { POLY_LE } else { 0 }
            } else {
                (state << 1) ^ if state >> 31 != 0 { POLY_BE } else { 0 }
            };
            bit += 1;
        }
        i += 1;
    }
    state
}
#[cfg(test)]
mod tests {
    use super::{be, le};
    use proptest::prelude::*;
    #[test]
    fn check_strings() {
        assert_eq!(!le(!0, b"123456789"), 0xcbf4_3926);
        assert_eq!(be(!0, b"123456789"), 0x0376_e6e7);
        assert_eq!(le(0, b"123456789"), 0x2dfd_2d88);
        assert_eq!(be(0, b"123456789"), 0x89a1_897f);
    }
    proptest! {
        #[test]
        fn split(seed in any::<u32>(),data in prop::collection::vec(any::<u8>(),0..128),cut in 0..128usize){
            let (a,b)=data.split_at(cut.min(data.len()));
            prop_assert_eq!(le(le(seed,a),b),le(seed,&data));
            prop_assert_eq!(be(be(seed,a),b),be(seed,&data));
            let reversed:std::vec::Vec<_>=data.iter().map(|v|v.reverse_bits()).collect();
            prop_assert_eq!(le(seed,&data),be(seed.reverse_bits(),&reversed).reverse_bits());
        }
    }
}
#[cfg(kani)]
#[kani::proof]
#[kani::unwind(9)]
fn reflection() {
    let state: u32 = kani::any();
    let byte: u8 = kani::any();
    assert_eq!(
        le(state, &[byte]),
        be(state.reverse_bits(), &[byte.reverse_bits()]).reverse_bits()
    );
}
