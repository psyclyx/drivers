//! Receive side scaling as pure encoders: the hash key, the indirection
//! table and `MRQC` (Linux `igc_ethtool.c` `igc_write_rss_key()`,
//! `igc_write_rss_indir_tbl()`; `igc_main.c` `igc_setup_mrqc()`). igb's
//! encoders (`pure_igb::rss`) without the 82575 table shift or the VMDq
//! modes; four queues.

use pure_hw::Mmio;

use crate::regs::{MAX_QUEUES, MRQC, Mrqc, RXCSUM, Rxcsum, reta, rssrk};

/// `IGC_RETA_SIZE`: entries in the indirection table.
pub const RETA_SIZE: usize = 128;
/// `IGC_RSS_KEY_SIZE`.
pub const KEY_BYTES: usize = 40;

/// `igc_write_rss_key()`: ten little-endian words.
#[inline]
#[must_use]
pub fn key_words(key: &[u8; KEY_BYTES]) -> [u32; 10] {
    let mut w = [0u32; 10];
    for (i, word) in w.iter_mut().enumerate() {
        *word = u32::from_le_bytes([key[4 * i], key[4 * i + 1], key[4 * i + 2], key[4 * i + 3]]);
    }
    w
}

/// `igc_setup_mrqc()`'s default table: entry `j` → `(j * queues) / 128`.
#[inline]
#[must_use]
pub fn default_indir_table(num_rx_queues: u8) -> [u8; RETA_SIZE] {
    let mut t = [0u8; RETA_SIZE];
    for (j, e) in t.iter_mut().enumerate() {
        *e = ((j * usize::from(num_rx_queues)) / RETA_SIZE) as u8;
    }
    t
}

/// `igc_write_rss_indir_tbl()`: four entries per word, entry `4i + j` in
/// byte `j`.
#[inline]
#[must_use]
pub fn reta_words(table: &[u8; RETA_SIZE]) -> [u32; RETA_SIZE / 4] {
    let mut w = [0u32; RETA_SIZE / 4];
    for (i, word) in w.iter_mut().enumerate() {
        let mut v = 0u32;
        for j in (0..4).rev() {
            v <<= 8;
            v |= u32::from(table[4 * i + j]);
        }
        *word = v;
    }
    w
}

/// The queue the table sends hash `hash` to (for models: the low seven
/// bits index the table, the entry's low two bits are the queue).
#[inline]
#[must_use]
pub fn reta_queue(words: &[u32; RETA_SIZE / 4], hash: u32) -> u8 {
    let idx = (hash & 0x7F) as usize;
    ((words[idx / 4] >> (8 * (idx % 4))) as u8) & (MAX_QUEUES as u8 - 1)
}

/// `igc_setup_mrqc()`'s `MRQC`: IPv4, IPv4/TCP, IPv6, IPv6/TCP,
/// IPv6/TCP-ex, the UDP fields on request, `ENABLE_RSS_MQ`.
#[inline]
#[must_use]
pub const fn mrqc_value(ipv4_udp: bool, ipv6_udp: bool) -> Mrqc {
    Mrqc(0)
        .with(Mrqc::RSS_FIELD_IPV4, 1)
        .with(Mrqc::RSS_FIELD_IPV4_TCP, 1)
        .with(Mrqc::RSS_FIELD_IPV6, 1)
        .with(Mrqc::RSS_FIELD_IPV6_TCP, 1)
        .with(Mrqc::RSS_FIELD_IPV6_TCP_EX, 1)
        .with(Mrqc::RSS_FIELD_IPV4_UDP, ipv4_udp as u32)
        .with(Mrqc::RSS_FIELD_IPV6_UDP, ipv6_udp as u32)
        .with(Mrqc::ENABLE, Mrqc::ENABLE_RSS_MQ)
}

/// `igc_setup_mrqc()`'s `RXCSUM`: `PCSD` ("so that RSS hash is placed in
/// descriptor on writeback") and `CRCOFL` (SCTP).
#[inline]
#[must_use]
pub const fn rxcsum_value(current: Rxcsum) -> Rxcsum {
    current.with(Rxcsum::PCSD, 1).with(Rxcsum::CRCOFL, 1)
}

/// `igc_setup_mrqc()`: key, table, `RXCSUM`, `MRQC`.
pub fn setup_mrqc<M: Mmio>(
    mmio: &M,
    key: &[u8; KEY_BYTES],
    table: &[u8; RETA_SIZE],
    ipv4_udp: bool,
    ipv6_udp: bool,
) {
    for (i, w) in key_words(key).iter().enumerate() {
        mmio.write(rssrk(i), *w);
    }
    for (i, w) in reta_words(table).iter().enumerate() {
        mmio.write(reta(i), *w);
    }
    mmio.modify(RXCSUM, rxcsum_value);
    mmio.write(MRQC, mrqc_value(ipv4_udp, ipv6_udp));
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
        assert_eq!((t[0], t[31], t[32], t[127]), (0, 0, 1, 3));
        let w = reta_words(&t);
        assert_eq!(w[8], 0x0101_0101);
        assert_eq!(reta_queue(&w, 0x7F), 3);
        assert_eq!(mrqc_value(false, false).0, 0x0037_0002);
        assert_eq!(mrqc_value(true, true).0, 0x00F7_0002);
        assert_eq!(rxcsum_value(Rxcsum(0x300)).0, 0x2B00);
    }

    proptest! {
        #[test]
        fn reta_roundtrip(table in proptest::collection::vec(0u8..4, RETA_SIZE), hash: u32) {
            let t: [u8; RETA_SIZE] = table.try_into().unwrap();
            prop_assert_eq!(reta_queue(&reta_words(&t), hash), t[(hash & 0x7F) as usize]);
        }

        #[test]
        fn default_table_in_range(n in 1u8..=4) {
            for e in default_indir_table(n) {
                prop_assert!(e < n);
            }
        }
    }
}
