//! Receive side scaling as pure encoders: the hash key, the indirection
//! table and `MRQC` (Linux `igb_ethtool.c` `igb_write_rss_key()`,
//! `igb_write_rss_indir_tbl()`; `igb_main.c` `igb_setup_mrqc()`).

use pure_hw::Mmio;

use crate::quirks::MacType;
use crate::regs::{MRQC, Mrqc, RXCSUM, Rxcsum, reta, rssrk};

/// `IGB_RETA_SIZE`: entries in the indirection table.
pub const RETA_SIZE: usize = 128;
/// `IGB_RSS_KEY_SIZE` in bytes (10 dwords).
pub const KEY_BYTES: usize = 40;

/// `igb_write_rss_key()`: the ten `RSSRK` words of a 40-byte key
/// (`netdev_rss_key_fill` fills `u32`s; byte `i` lands in word `i / 4` at
/// bit `8 * (i % 4)`).
#[inline]
#[must_use]
pub fn key_words(key: &[u8; KEY_BYTES]) -> [u32; 10] {
    let mut w = [0u32; 10];
    for (i, word) in w.iter_mut().enumerate() {
        *word = u32::from_le_bytes([key[4 * i], key[4 * i + 1], key[4 * i + 2], key[4 * i + 3]]);
    }
    w
}

/// `igb_setup_mrqc()`'s default indirection table: entry `j` maps to
/// queue `(j * num_rx_queues) / IGB_RETA_SIZE`.
#[inline]
#[must_use]
pub fn default_indir_table(num_rx_queues: u8) -> [u8; RETA_SIZE] {
    let mut t = [0u8; RETA_SIZE];
    for (j, e) in t.iter_mut().enumerate() {
        *e = ((j * usize::from(num_rx_queues)) / RETA_SIZE) as u8;
    }
    t
}

/// `igb_write_rss_indir_tbl()`: the 32 `RETA` words. The 82575 keeps the
/// queue number in bits 7:6 of each byte (`shift = 6`); every other MAC in
/// bits 2:0.
#[inline]
#[must_use]
pub fn reta_words(table: &[u8; RETA_SIZE], mac: MacType) -> [u32; RETA_SIZE / 4] {
    let shift = if mac == MacType::I82575 { 6 } else { 0 };
    let mut w = [0u32; RETA_SIZE / 4];
    for (i, word) in w.iter_mut().enumerate() {
        let mut val = 0u32;
        for j in (0..4).rev() {
            val <<= 8;
            val |= u32::from(table[4 * i + j]);
        }
        *word = val << shift;
    }
    w
}

/// The queue a `RETA` word set selects for hash `hash` (the inverse, for
/// models: `E1000_RSS_QUEUE` in QEMU).
#[inline]
#[must_use]
pub fn reta_queue(words: &[u32; RETA_SIZE / 4], mac: MacType, hash: u32) -> u8 {
    // The 82575 has four RSS queues: two bits at 7:6 of the byte.
    let (shift, mask) = if mac == MacType::I82575 {
        (6, 0x3)
    } else {
        (0, 0x7)
    };
    let idx = (hash & 0x7F) as usize;
    ((words[idx / 4] >> (8 * (idx % 4))) >> shift) as u8 & mask
}

/// `igb_setup_mrqc()`'s `MRQC`: the hash fields, UDP ones on request,
/// and `ENABLE_RSS_MQ` ("we default to RSS so that an RSS hash is
/// calculated per packet even if we are only using one queue"). With VFs
/// the VMDq modes apply instead.
#[inline]
#[must_use]
pub const fn mrqc_value(ipv4_udp: bool, ipv6_udp: bool, vfs: u8, rss_queues: u8) -> Mrqc {
    let mut m = Mrqc(0)
        .with(Mrqc::RSS_FIELD_IPV4, 1)
        .with(Mrqc::RSS_FIELD_IPV4_TCP, 1)
        .with(Mrqc::RSS_FIELD_IPV6, 1)
        .with(Mrqc::RSS_FIELD_IPV6_TCP, 1)
        .with(Mrqc::RSS_FIELD_IPV6_TCP_EX, 1);
    if ipv4_udp {
        m = m.with(Mrqc::RSS_FIELD_IPV4_UDP, 1);
    }
    if ipv6_udp {
        m = m.with(Mrqc::RSS_FIELD_IPV6_UDP, 1);
    }
    let mode = if vfs != 0 {
        if rss_queues > 1 {
            Mrqc::ENABLE_VMDQ_RSS_MQ
        } else {
            Mrqc::ENABLE_VMDQ
        }
    } else {
        Mrqc::ENABLE_RSS_MQ
    };
    m.with(Mrqc::ENABLE, mode)
}

/// `igb_setup_mrqc()`'s `RXCSUM`: `PCSD` ("Disable raw packet
/// checksumming so that RSS hash is placed in descriptor on writeback")
/// and, from the 82576, `CRCOFL` for SCTP.
#[inline]
#[must_use]
pub const fn rxcsum_value(current: Rxcsum, mac: MacType) -> Rxcsum {
    let r = current.with(Rxcsum::PCSD, 1);
    if mac.at_least(MacType::I82576) {
        r.with(Rxcsum::CRCOFL, 1)
    } else {
        r
    }
}

/// Program the key, the indirection table, `RXCSUM` and `MRQC`
/// (`igb_setup_mrqc()` without VFs).
pub fn setup_mrqc<M: Mmio>(
    mmio: &M,
    mac: MacType,
    key: &[u8; KEY_BYTES],
    table: &[u8; RETA_SIZE],
    ipv4_udp: bool,
    ipv6_udp: bool,
) {
    for (i, w) in key_words(key).iter().enumerate() {
        mmio.write(rssrk(i), *w);
    }
    for (i, w) in reta_words(table, mac).iter().enumerate() {
        mmio.write(reta(i), *w);
    }
    mmio.modify(RXCSUM, |r| rxcsum_value(r, mac));
    mmio.write(MRQC, mrqc_value(ipv4_udp, ipv6_udp, 0, 1));
}

#[cfg(test)]
mod tests {
    use super::*;
    use proptest::prelude::*;

    #[test]
    fn encoders() {
        let mut key = [0u8; 40];
        for (i, b) in key.iter_mut().enumerate() {
            *b = i as u8;
        }
        assert_eq!(key_words(&key)[1], 0x0706_0504);
        let t = default_indir_table(4);
        assert_eq!(t[0], 0);
        assert_eq!(t[31], 0);
        assert_eq!(t[32], 1);
        assert_eq!(t[127], 3);
        let w = reta_words(&t, MacType::I82576);
        assert_eq!(w[8], 0x0101_0101);
        assert_eq!(w[31], 0x0303_0303);
        let w5 = reta_words(&t, MacType::I82575);
        assert_eq!(w5[8], 0x0101_0101 << 6);
        assert_eq!(reta_queue(&w, MacType::I82576, 0x7F), 3);
        assert_eq!(reta_queue(&w5, MacType::I82575, 0x7F), 3);
        assert_eq!(reta_queue(&w, MacType::I82576, 0x180), 0);
        let m = mrqc_value(false, false, 0, 1);
        assert_eq!(m.0, 0x0037_0002);
        assert_eq!(mrqc_value(true, true, 0, 4).0, 0x00F7_0002);
        assert_eq!(mrqc_value(false, false, 2, 4).get(Mrqc::ENABLE), 5);
        assert_eq!(mrqc_value(false, false, 2, 1).get(Mrqc::ENABLE), 3);
        assert_eq!(rxcsum_value(Rxcsum(0x300), MacType::I82576).0, 0x2B00);
        assert_eq!(rxcsum_value(Rxcsum(0x300), MacType::I82575).0, 0x2300);
    }

    proptest! {
        #[test]
        fn reta_roundtrip(table in proptest::collection::vec(0u8..8, RETA_SIZE), hash: u32, m82575: bool) {
            let mac = if m82575 { MacType::I82575 } else { MacType::I350 };
            let t: [u8; RETA_SIZE] = table.try_into().unwrap();
            let t = t.map(|q| q % mac.max_rss_queues());
            let w = reta_words(&t, mac);
            prop_assert_eq!(reta_queue(&w, mac, hash), t[(hash & 0x7F) as usize]);
        }

        #[test]
        fn default_table_in_range(n in 1u8..=8) {
            for e in default_indir_table(n) {
                prop_assert!(e < n);
            }
        }
    }
}
