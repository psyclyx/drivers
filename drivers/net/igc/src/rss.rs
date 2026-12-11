//! Receive side scaling (Linux `igc_ethtool.c` `igc_write_rss_key()`,
//! `igc_write_rss_indir_tbl()`; `igc_main.c` `igc_setup_mrqc()`). The
//! key, table and `MRQC` encoders are `intel-eth`'s, shared with igb; the
//! I225 has four queues (two queue bits per table entry,
//! [`RetaLayout::LOW2`]) and no VMDq. The Toeplitz hash itself is
//! `eth::rss::toeplitz`.

use hw::Mmio;
use intel_eth::rss::RetaLayout;
pub use intel_eth::rss::{KEY_BYTES, RETA_SIZE, default_indir_table, key_words};

use crate::regs::{MRQC, Mrqc, RXCSUM, Rxcsum};

/// The I225's table layout: queue number in bits 1:0 of each entry.
pub const LAYOUT: RetaLayout = RetaLayout::LOW2;

/// `igc_write_rss_indir_tbl()`: four entries per word, entry `4i + j` in
/// byte `j`.
#[inline]
#[must_use]
pub fn reta_words(table: &[u8; RETA_SIZE]) -> [u32; RETA_SIZE / 4] {
    intel_eth::rss::reta_words(table, LAYOUT)
}

/// The queue the table sends hash `hash` to (for models: the low seven
/// bits index the table, the entry's low two bits are the queue).
#[inline]
#[must_use]
pub fn reta_queue(words: &[u32; RETA_SIZE / 4], hash: u32) -> u8 {
    intel_eth::rss::reta_queue(words, LAYOUT, hash)
}

/// `igc_setup_mrqc()`'s `MRQC`: IPv4, IPv4/TCP, IPv6, IPv6/TCP,
/// IPv6/TCP-ex, the UDP fields on request, `ENABLE_RSS_MQ`.
#[inline]
#[must_use]
pub const fn mrqc_value(ipv4_udp: bool, ipv6_udp: bool) -> Mrqc {
    intel_eth::rss::mrqc_value(ipv4_udp, ipv6_udp, Mrqc::ENABLE_RSS_MQ)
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
    intel_eth::rss::write_key_and_table(mmio, key, table, LAYOUT);
    mmio.modify(RXCSUM, rxcsum_value);
    mmio.write(MRQC, mrqc_value(ipv4_udp, ipv6_udp));
}

#[cfg(test)]
mod tests {
    use super::*;
    use proptest::prelude::*;

    #[test]
    fn igc_encodings() {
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
    }
}
