//! Receive side scaling as igb programs it (Linux `igb_ethtool.c`
//! `igb_write_rss_key()`, `igb_write_rss_indir_tbl()`; `igb_main.c`
//! `igb_setup_mrqc()`): the shared encoders of [`intel_eth::rss`] with
//! igb's table layout per MAC, its VMDq modes and `RXCSUM`.

use hw::Mmio;
use intel_eth::rss::{RetaLayout, write_key_and_table};

pub use intel_eth::rss::{KEY_BYTES, RETA_SIZE, default_indir_table, key_words};

use crate::quirks::MacType;
use crate::regs::{MRQC, Mrqc, RXCSUM, Rxcsum};

/// Where `mac` keeps a table entry's queue: bits 7:6 on the 82575
/// ("shift = 6", four queues), bits 2:0 elsewhere.
#[inline]
#[must_use]
pub const fn reta_layout(mac: MacType) -> RetaLayout {
    if matches!(mac, MacType::I82575) {
        RetaLayout::HIGH2
    } else {
        RetaLayout::LOW3
    }
}

/// `igb_write_rss_indir_tbl()`: the 32 `RETA` words for `mac`.
#[inline]
#[must_use]
pub fn reta_words(table: &[u8; RETA_SIZE], mac: MacType) -> [u32; RETA_SIZE / 4] {
    intel_eth::rss::reta_words(table, reta_layout(mac))
}

/// The queue a `RETA` word set selects for `hash` (for models:
/// `E1000_RSS_QUEUE` in QEMU).
#[inline]
#[must_use]
pub fn reta_queue(words: &[u32; RETA_SIZE / 4], mac: MacType, hash: u32) -> u8 {
    intel_eth::rss::reta_queue(words, reta_layout(mac), hash)
}

/// `igb_setup_mrqc()`'s `MRQC`: the hash fields, UDP ones on request,
/// and `ENABLE_RSS_MQ` ("we default to RSS so that an RSS hash is
/// calculated per packet even if we are only using one queue"). With VFs
/// the VMDq modes apply instead.
#[inline]
#[must_use]
pub const fn mrqc_value(ipv4_udp: bool, ipv6_udp: bool, vfs: u8, rss_queues: u8) -> Mrqc {
    let mode = if vfs != 0 {
        if rss_queues > 1 {
            Mrqc::ENABLE_VMDQ_RSS_MQ
        } else {
            Mrqc::ENABLE_VMDQ
        }
    } else {
        Mrqc::ENABLE_RSS_MQ
    };
    intel_eth::rss::mrqc_value(ipv4_udp, ipv6_udp, mode)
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

/// Program the key, the redirection table, `RXCSUM` and `MRQC`
/// (`igb_setup_mrqc()` without VFs).
pub fn setup_mrqc<M: Mmio>(
    mmio: &M,
    mac: MacType,
    key: &[u8; KEY_BYTES],
    table: &[u8; RETA_SIZE],
    ipv4_udp: bool,
    ipv6_udp: bool,
) {
    write_key_and_table(mmio, key, table, reta_layout(mac));
    mmio.modify(RXCSUM, |r| rxcsum_value(r, mac));
    mmio.write(MRQC, mrqc_value(ipv4_udp, ipv6_udp, 0, 1));
}

#[cfg(test)]
mod tests {
    use super::*;
    use proptest::prelude::*;

    #[test]
    fn encoders() {
        let t = default_indir_table(4);
        let w = reta_words(&t, MacType::I82576);
        assert_eq!(w[31], 0x0303_0303);
        let w5 = reta_words(&t, MacType::I82575);
        assert_eq!(w5[8], 0x0101_0101 << 6);
        assert_eq!(reta_queue(&w, MacType::I82576, 0x7F), 3);
        assert_eq!(reta_queue(&w5, MacType::I82575, 0x7F), 3);
        assert_eq!(reta_queue(&w, MacType::I82576, 0x180), 0);
        assert_eq!(mrqc_value(false, false, 0, 1).0, 0x0037_0002);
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
    }
}
