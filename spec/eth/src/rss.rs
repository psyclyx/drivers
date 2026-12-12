//! Receive-side scaling: the Toeplitz hash (Microsoft "Verifying the RSS
//! Hash Calculation"; Linux `include/linux/ethtool.h`
//! `ethtool_rxfh_indir_default()`), which the NIC computes and a model
//! or test must reproduce.

/// The 40-byte verification key from Microsoft's RSS specification, the
/// one every published test vector uses.
pub const MS_KEY: [u8; 40] = [
    0x6d, 0x5a, 0x56, 0xda, 0x25, 0x5b, 0x0e, 0xc2, 0x41, 0x67, 0x25, 0x3d, 0x43, 0xa3, 0x8f, 0xb0,
    0xd0, 0xca, 0x2b, 0xcb, 0xae, 0x7b, 0x30, 0xb4, 0x77, 0xcb, 0x2d, 0xa3, 0x80, 0x30, 0xf2, 0x0c,
    0x6a, 0x42, 0xb7, 0x3b, 0xbe, 0xac, 0x01, 0xfa,
];

/// The Toeplitz hash of `input` under `key`: for every set bit of the
/// input (most significant first), XOR in the 32-bit window of the key
/// that starts at that bit. Key bits past the end read as zero. For IPv4
/// the input is source address, destination address, then (for L4 hash
/// types) source port and destination port, all big-endian.
#[inline]
#[must_use]
pub fn toeplitz(key: &[u8], input: &[u8]) -> u32 {
    let k = |i: usize| key.get(i).copied().unwrap_or(0);
    let mut result = 0u32;
    let mut window = u32::from_be_bytes([k(0), k(1), k(2), k(3)]);
    for (i, &byte) in input.iter().enumerate() {
        let next = k(i + 4);
        for bit in (0..8).rev() {
            if byte & (1 << bit) != 0 {
                result ^= window;
            }
            window = (window << 1) | u32::from((next >> bit) & 1);
        }
    }
    result
}

/// `ethtool_rxfh_indir_default()`: the default redirection-table entry
/// `index` for `rings` receive queues (round robin); 0 when there are
/// none.
#[inline]
#[must_use]
pub const fn indir_default(index: u32, rings: u32) -> u32 {
    if rings == 0 { 0 } else { index % rings }
}

/// A whole default redirection table of `N` entries for `rings` queues:
/// entry `i` is [`indir_default`]`(i, rings)`, truncated to a byte (what
/// `rtl8169_init_rss()`, `ixgbe_setup_reta()`, `i40e_fill_rss_lut()` and
/// `ice_fill_rss_lut()` build).
#[inline]
#[must_use]
pub const fn indir_table<const N: usize>(rings: u32) -> [u8; N] {
    let mut t = [0u8; N];
    let mut i = 0;
    while i < N {
        t[i] = indir_default(i as u32, rings) as u8;
        i += 1;
    }
    t
}

/// A key of `N` bytes made of `key` repeated: how a NIC with a key longer
/// than the 40-byte Toeplitz key (X710's and E810's 52 bytes: 40 plus a
/// 12-byte extended key) is filled from [`MS_KEY`] so a model or test can
/// reproduce the hash. All zero for an empty `key`.
#[inline]
#[must_use]
pub const fn repeat_key<const N: usize>(key: &[u8]) -> [u8; N] {
    let mut k = [0u8; N];
    if key.is_empty() {
        return k;
    }
    let mut i = 0;
    while i < N {
        k[i] = key[i % key.len()];
        i += 1;
    }
    k
}

/// Little-endian dword `i` of a key or a byte-per-entry table: bytes
/// `4i..4i+4`, byte `4i` in bits 7:0. This is how NICs take both in
/// register files (Intel `RSSRK`/`RETA`/`PFQF_HKEY`/`PFQF_HLUT`, Realtek
/// `RSS_KEY`/the indirection table; Linux reads them as `(u32 *)key`).
/// Bytes past the end read as zero.
#[inline]
#[must_use]
pub const fn le_dword(bytes: &[u8], i: usize) -> u32 {
    let mut d = 0u32;
    let mut k = 4;
    while k > 0 {
        k -= 1;
        let at = 4 * i + k;
        let b = if at < bytes.len() { bytes[at] } else { 0 };
        d = (d << 8) | b as u32;
    }
    d
}

/// The first `W` [`le_dword`]s of `bytes`.
#[inline]
#[must_use]
pub const fn le_dwords<const W: usize>(bytes: &[u8]) -> [u32; W] {
    let mut w = [0u32; W];
    let mut i = 0;
    while i < W {
        w[i] = le_dword(bytes, i);
        i += 1;
    }
    w
}

/// Byte `index` of dwords packed by [`le_dwords`]: the table entry a
/// hash selects, read back from the programmed registers (for models).
/// Dwords past the end read as zero.
#[inline]
#[must_use]
pub const fn dword_byte(words: &[u32], index: usize) -> u8 {
    let w = if index / 4 < words.len() {
        words[index / 4]
    } else {
        0
    };
    (w >> (8 * (index % 4))) as u8
}

#[cfg(test)]
mod tests {
    use super::*;
    use proptest::prelude::*;
    use std::vec::Vec;

    /// Source, source port, destination, destination port, IPv4 hash, IPv4+L4 hash.
    type Row = ([u8; 4], u16, [u8; 4], u16, u32, u32);

    /// The IPv4 rows of Microsoft's verification table.
    #[test]
    fn microsoft_vectors() {
        let rows: [Row; 5] = [
            (
                [66, 9, 149, 187],
                2794,
                [161, 142, 100, 80],
                1766,
                0x323e_8fc2,
                0x51cc_c178,
            ),
            (
                [199, 92, 111, 2],
                14230,
                [65, 69, 140, 83],
                4739,
                0xd718_262a,
                0xc626_b0ea,
            ),
            (
                [24, 19, 198, 95],
                12898,
                [12, 22, 207, 184],
                38024,
                0xd2d0_a5de,
                0x5c2b_394a,
            ),
            (
                [38, 27, 205, 30],
                48228,
                [209, 142, 163, 6],
                2217,
                0x8298_9176,
                0xafc7_327f,
            ),
            (
                [153, 39, 163, 191],
                44251,
                [202, 188, 127, 2],
                1303,
                0x5d18_09c5,
                0x10e8_28a2,
            ),
        ];
        for (src, sport, dst, dport, ip, l4) in rows {
            let mut input = [0u8; 12];
            input[..4].copy_from_slice(&src);
            input[4..8].copy_from_slice(&dst);
            input[8..10].copy_from_slice(&sport.to_be_bytes());
            input[10..12].copy_from_slice(&dport.to_be_bytes());
            assert_eq!(toeplitz(&MS_KEY, &input[..8]), ip);
            assert_eq!(toeplitz(&MS_KEY, &input), l4);
        }
    }

    proptest! {
        /// The hash is linear over GF(2) in its input.
        #[test]
        fn linear(a: [u8; 12], b: [u8; 12]) {
            let x: Vec<u8> = a.iter().zip(&b).map(|(p, q)| p ^ q).collect();
            prop_assert_eq!(toeplitz(&MS_KEY, &x), toeplitz(&MS_KEY, &a) ^ toeplitz(&MS_KEY, &b));
        }

        #[test]
        fn indir_in_range(i: u32, n in 1u32..64) {
            prop_assert!(indir_default(i, n) < n);
        }

        /// The table is round robin, entry by entry.
        #[test]
        fn indir_table_round_robin(n in 0u32..=256) {
            let t = indir_table::<512>(n);
            for (i, e) in t.iter().enumerate() {
                prop_assert_eq!(*e, indir_default(i as u32, n) as u8);
            }
        }

        /// Packing is `u32::from_le_bytes` of each 4-byte chunk, reading
        /// back gives every byte, and bytes past the end are zero.
        #[test]
        fn le_dwords_pack_and_unpack(bytes in proptest::collection::vec(any::<u8>(), 0..64)) {
            let w = le_dwords::<16>(&bytes);
            for (i, d) in w.iter().enumerate() {
                let b = |k: usize| bytes.get(4 * i + k).copied().unwrap_or(0);
                prop_assert_eq!(*d, u32::from_le_bytes([b(0), b(1), b(2), b(3)]));
            }
            for i in 0..64 {
                prop_assert_eq!(dword_byte(&w, i), bytes.get(i).copied().unwrap_or(0));
            }
            prop_assert_eq!(dword_byte(&w, 64), 0);
        }

        #[test]
        fn repeat_key_cycles(key in proptest::collection::vec(any::<u8>(), 1..60)) {
            let k = repeat_key::<52>(&key);
            for (i, b) in k.iter().enumerate() {
                prop_assert_eq!(*b, key[i % key.len()]);
            }
        }
    }

    #[test]
    fn extended_keys() {
        // X710/E810's 52-byte key: the Microsoft key, then its first 12 bytes.
        let k = repeat_key::<52>(&MS_KEY);
        assert_eq!(&k[..40], &MS_KEY);
        assert_eq!(&k[40..], &MS_KEY[..12]);
        assert_eq!(repeat_key::<4>(&[]), [0; 4]);
        assert_eq!(le_dwords::<2>(&MS_KEY)[0], 0xda56_5a6d);
    }
}
