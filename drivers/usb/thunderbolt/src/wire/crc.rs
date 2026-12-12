//! The control-channel checksum: CRC-32C (Castagnoli) over the frame as
//! it is on the wire (big-endian dwords), stored big-endian after the last
//! dword.
//!
//! Linux `tb_crc()`: `cpu_to_be32(~crc32c(~0, data, len))`. Linux's
//! `crc32c(seed, ..)` is the reflected CRC with no final inversion, so the
//! value is the standard CRC-32C (initial value and final XOR all ones,
//! reflected polynomial `0x82f63b78`; check value `0xe3069283` for
//! `"123456789"`).

/// The reflected Castagnoli polynomial.
pub const POLY: u32 = 0x82f6_3b78;

/// One table entry: the CRC of byte `i` with no seed, eight shifts.
const fn entry(i: u32) -> u32 {
    let mut c = i;
    let mut k = 0;
    while k < 8 {
        c = if c & 1 != 0 { (c >> 1) ^ POLY } else { c >> 1 };
        k += 1;
    }
    c
}

const fn table() -> [u32; 256] {
    let mut t = [0u32; 256];
    let mut i = 0;
    while i < 256 {
        t[i] = entry(i as u32);
        i += 1;
    }
    t
}

/// The byte-at-a-time table, built at compile time.
static TABLE: [u32; 256] = table();

/// Continue a raw (uninverted) CRC-32C `crc` over `data`: Linux's
/// `crc32c(crc, data, len)`.
#[inline]
#[must_use]
pub fn update(mut crc: u32, data: &[u8]) -> u32 {
    for &b in data {
        crc = TABLE[((crc ^ u32::from(b)) & 0xff) as usize] ^ (crc >> 8);
    }
    crc
}

/// The bit-at-a-time definition [`update`] must equal (the model the
/// proptest and the Kani harness check the table against).
#[must_use]
pub fn update_bitwise(mut crc: u32, data: &[u8]) -> u32 {
    for &b in data {
        crc ^= u32::from(b);
        for _ in 0..8 {
            crc = if crc & 1 != 0 {
                (crc >> 1) ^ POLY
            } else {
                crc >> 1
            };
        }
    }
    crc
}

/// The checksum of a control frame's bytes: `~crc32c(~0, data)`. Its
/// big-endian bytes follow the frame on the wire.
#[inline]
#[must_use]
pub fn tb_crc(data: &[u8]) -> u32 {
    !update(!0, data)
}

#[cfg(test)]
mod tests {
    use super::*;
    use proptest::prelude::*;

    #[test]
    fn standard_check_value() {
        assert_eq!(tb_crc(b"123456789"), 0xe306_9283);
        assert_eq!(tb_crc(b""), 0);
        // RFC 3720 B.4: 32 bytes of zeros, then of ones.
        assert_eq!(tb_crc(&[0u8; 32]), 0x8a91_36aa);
        assert_eq!(tb_crc(&[0xffu8; 32]), 0x62a8_ab43);
    }

    proptest! {
        #[test]
        fn table_equals_bitwise(seed: u32, data in proptest::collection::vec(any::<u8>(), 0..300)) {
            prop_assert_eq!(update(seed, &data), update_bitwise(seed, &data));
        }

        #[test]
        fn crc_is_incremental(a in proptest::collection::vec(any::<u8>(), 0..64),
                              b in proptest::collection::vec(any::<u8>(), 0..64)) {
            let mut all = a.clone();
            all.extend_from_slice(&b);
            prop_assert_eq!(update(update(!0, &a), &b), update(!0, &all));
        }
    }
}
