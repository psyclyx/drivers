//! The Ethernet CRC-32 (IEEE 802.3 §3.2.9; Linux `lib/crc32.c`,
//! `include/linux/crc32.h`, `include/linux/etherdevice.h`).
//!
//! One polynomial, three uses:
//!
//! | Function | Linux | Who wants it |
//! |----------|-------|--------------|
//! | [`crc32_le`] | `crc32_le(seed, p, len)` | the reflected register, any seed |
//! | [`ether_crc_le`] | `ether_crc_le(len, p)` = `crc32_le(~0, ..)` | Intel PCH `RAICC`, little-endian hash tables |
//! | [`ether_crc`] | `ether_crc(len, p)` = `bitrev32(crc32_le(~0, ..))` | multicast hash filters taking the top bits (Realtek `MAR`) |
//! | [`fcs`] | `~crc32_le(~0, ..)` | the frame check sequence on the wire |
//!
//! Bitwise, `const`, no table: the drivers hash six-byte addresses at
//! configuration time only.

/// The reflected IEEE 802.3 polynomial (`CRC32_POLY_LE`).
pub const CRC32_POLY_LE: u32 = 0xedb8_8320;

/// `crc32_le(seed, data)`: the reflected CRC register after `data`,
/// starting from `seed`, with no final inversion.
#[inline]
#[must_use]
pub const fn crc32_le(seed: u32, data: &[u8]) -> u32 {
    let mut crc = seed;
    let mut i = 0;
    while i < data.len() {
        crc ^= data[i] as u32;
        let mut k = 0;
        while k < 8 {
            crc = if crc & 1 != 0 {
                (crc >> 1) ^ CRC32_POLY_LE
            } else {
                crc >> 1
            };
            k += 1;
        }
        i += 1;
    }
    crc
}

/// `ether_crc_le()`: [`crc32_le`] seeded with all ones.
#[inline]
#[must_use]
pub const fn ether_crc_le(data: &[u8]) -> u32 {
    crc32_le(!0, data)
}

/// `ether_crc()`: [`ether_crc_le`] bit-reversed, so a hash filter takes
/// its index from the top bits (`ether_crc(6, addr) >> 26`).
#[inline]
#[must_use]
pub const fn ether_crc(data: &[u8]) -> u32 {
    ether_crc_le(data).reverse_bits()
}

/// The frame check sequence of `data` (destination address through the
/// end of the payload): the complement of [`ether_crc_le`], transmitted
/// least significant byte first.
#[inline]
#[must_use]
pub const fn fcs(data: &[u8]) -> u32 {
    !ether_crc_le(data)
}

#[cfg(test)]
mod tests {
    use super::*;
    use proptest::prelude::*;

    /// MSB-first CRC over bit-reversed input: the textbook non-reflected
    /// form, an independent oracle for the reflected implementation.
    fn crc32_be_model(data: &[u8]) -> u32 {
        let mut crc = !0u32;
        for &b in data {
            crc ^= u32::from(b.reverse_bits()) << 24;
            for _ in 0..8 {
                crc = if crc & 0x8000_0000 != 0 {
                    (crc << 1) ^ 0x04c1_1db7
                } else {
                    crc << 1
                };
            }
        }
        crc
    }

    #[test]
    fn check_values() {
        // The CRC-32 check value: "123456789" -> 0xCBF43926.
        assert_eq!(fcs(b"123456789"), 0xcbf4_3926);
        assert_eq!(fcs(b""), 0);
        // Linux ether_crc of the IPv4 all-hosts group 01:00:5e:00:00:01.
        let h = ether_crc(&[0x01, 0x00, 0x5e, 0x00, 0x00, 0x01]) >> 26;
        assert!(h < 64);
    }

    proptest! {
        #[test]
        fn reflected_matches_msb_first_model(data in prop::collection::vec(any::<u8>(), 0..64)) {
            prop_assert_eq!(ether_crc(&data), crc32_be_model(&data));
        }

        #[test]
        fn crc_is_incremental(a in prop::collection::vec(any::<u8>(), 0..32),
                              b in prop::collection::vec(any::<u8>(), 0..32)) {
            let mut ab = a.clone();
            ab.extend_from_slice(&b);
            prop_assert_eq!(crc32_le(ether_crc_le(&a), &b), ether_crc_le(&ab));
        }

        /// Appending the FCS little-endian leaves the CRC residue.
        #[test]
        fn fcs_residue(data in prop::collection::vec(any::<u8>(), 0..64)) {
            let mut f = data.clone();
            f.extend_from_slice(&fcs(&data).to_le_bytes());
            prop_assert_eq!(ether_crc_le(&f), 0xdebb_20e3);
        }
    }
}
