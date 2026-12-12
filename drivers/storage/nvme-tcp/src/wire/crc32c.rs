//! CRC32C (Castagnoli), the header and data digest of NVMe/TCP (NVMe/TCP
//! transport specification §3.6.2.2; Linux `nvme_tcp_hdgst()`,
//! `nvme_tcp_ddgst_update()`, `nvme_tcp_ddgst_final()` over the kernel's
//! `crc32c()`).
//!
//! A digest is `!update(SEED, bytes)` stored little-endian, with
//! [`SEED`] = `!0` (Linux `NVME_TCP_CRC_SEED`). [`update`] can be fed in
//! pieces, so a data digest accumulates as the payload streams through.
//!
//! [`update`] processes eight bytes per step with eight 256-entry tables
//! ("slicing by 8"), the rest a byte at a time; both are checked against
//! the bitwise definition ([`update_bitwise`]) by proptests and Kani.

/// The initial value of a digest (`NVME_TCP_CRC_SEED`, `~0`).
pub const SEED: u32 = !0;

/// The reflected Castagnoli polynomial (`0x1EDC6F41` bit-reversed).
pub const POLY: u32 = 0x82F6_3B78;

const fn byte_table() -> [u32; 256] {
    let mut t = [0u32; 256];
    let mut i = 0;
    while i < 256 {
        let mut c = i as u32;
        let mut k = 0;
        while k < 8 {
            c = if c & 1 != 0 { (c >> 1) ^ POLY } else { c >> 1 };
            k += 1;
        }
        t[i] = c;
        i += 1;
    }
    t
}

const fn slice_tables() -> [[u32; 256]; 8] {
    let mut t = [[0u32; 256]; 8];
    t[0] = byte_table();
    let mut i = 0;
    while i < 256 {
        let mut k = 1;
        while k < 8 {
            let prev = t[k - 1][i];
            t[k][i] = (prev >> 8) ^ t[0][(prev & 0xff) as usize];
            k += 1;
        }
        i += 1;
    }
    t
}

static TABLES: [[u32; 256]; 8] = slice_tables();

/// Entry `i` of slicing table `k` (0..8): table 0 is the byte table.
#[inline]
#[must_use]
pub fn table(k: usize, i: u8) -> u32 {
    TABLES[k % 8][i as usize]
}

/// Fold one byte into `crc`, by table.
#[inline(always)]
#[must_use]
pub fn update_byte(crc: u32, b: u8) -> u32 {
    TABLES[0][((crc ^ u32::from(b)) & 0xff) as usize] ^ (crc >> 8)
}

/// Fold eight bytes into `crc` at once (slicing by 8).
#[inline(always)]
#[must_use]
pub fn update_8(crc: u32, b: [u8; 8]) -> u32 {
    let lo = crc ^ u32::from_le_bytes([b[0], b[1], b[2], b[3]]);
    let hi = u32::from_le_bytes([b[4], b[5], b[6], b[7]]);
    TABLES[7][(lo & 0xff) as usize]
        ^ TABLES[6][((lo >> 8) & 0xff) as usize]
        ^ TABLES[5][((lo >> 16) & 0xff) as usize]
        ^ TABLES[4][(lo >> 24) as usize]
        ^ TABLES[3][(hi & 0xff) as usize]
        ^ TABLES[2][((hi >> 8) & 0xff) as usize]
        ^ TABLES[1][((hi >> 16) & 0xff) as usize]
        ^ TABLES[0][(hi >> 24) as usize]
}

/// Fold `bytes` into a running `crc` (start from [`SEED`]).
#[inline]
#[must_use]
pub fn update(mut crc: u32, bytes: &[u8]) -> u32 {
    let (chunks, rest) = bytes.as_chunks::<8>();
    for c in chunks {
        crc = update_8(crc, *c);
    }
    for &b in rest {
        crc = update_byte(crc, b);
    }
    crc
}

/// The digest of a running `crc` (Linux `nvme_tcp_ddgst_final()`: `~crc`).
#[inline(always)]
#[must_use]
pub const fn finish(crc: u32) -> u32 {
    !crc
}

/// The CRC32C of `bytes`: `finish(update(SEED, bytes))`.
#[inline]
#[must_use]
pub fn crc32c(bytes: &[u8]) -> u32 {
    finish(update(SEED, bytes))
}

/// One byte by the definition (shift and conditionally xor the
/// polynomial eight times): the model the tables are checked against.
#[must_use]
pub const fn update_bitwise(mut crc: u32, b: u8) -> u32 {
    crc ^= b as u32;
    let mut k = 0;
    while k < 8 {
        crc = if crc & 1 != 0 {
            (crc >> 1) ^ POLY
        } else {
            crc >> 1
        };
        k += 1;
    }
    crc
}

#[cfg(test)]
mod tests {
    use super::*;
    use proptest::prelude::*;

    #[test]
    fn known_vectors() {
        // The CRC-32C check value (RFC 3720 appendix B.4 family).
        assert_eq!(crc32c(b"123456789"), 0xE306_9283);
        assert_eq!(crc32c(&[]), 0);
        // RFC 3720 B.4: 32 bytes of zeros, of ones, incrementing.
        assert_eq!(crc32c(&[0u8; 32]), 0x8A91_36AA);
        assert_eq!(crc32c(&[0xffu8; 32]), 0x62A8_AB43);
        let inc: [u8; 32] = core::array::from_fn(|i| i as u8);
        assert_eq!(crc32c(&inc), 0x46DD_794E);
    }

    proptest! {
        #![proptest_config(ProptestConfig { cases: if cfg!(miri) { 8 } else { 256 }, failure_persistence: None, ..ProptestConfig::default() })]
        #[test]
        fn tables_match_the_definition(crc: u32, bytes in proptest::collection::vec(any::<u8>(), 0..64)) {
            let model = bytes.iter().fold(crc, |c, &b| update_bitwise(c, b));
            prop_assert_eq!(update(crc, &bytes), model);
        }
        #[test]
        fn pieces_compose(bytes in proptest::collection::vec(any::<u8>(), 0..200), cut in 0usize..200) {
            let cut = cut.min(bytes.len());
            let whole = update(SEED, &bytes);
            prop_assert_eq!(update(update(SEED, &bytes[..cut]), &bytes[cut..]), whole);
        }
    }
}
