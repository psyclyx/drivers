//! Receive side scaling encoders: the hash key, the redirection table and
//! `MRQC` (Linux `igb_write_rss_key()`, `igb_write_rss_indir_tbl()`,
//! `igb_setup_mrqc()`; `igc_write_rss_key()`, `igc_write_rss_indir_tbl()`,
//! `igc_setup_mrqc()`; e1000e `e1000_setup_rctl()`'s 82574 RSS block).
//!
//! The Toeplitz hash itself and the Microsoft test key are IEEE/industry
//! generic and live in `eth::rss`.

use hw::Mmio;

use crate::regs::{MRQC, Mrqc, reta, rssrk};

/// `IGB_RETA_SIZE` / `IGC_RETA_SIZE`: entries in the redirection table.
pub const RETA_SIZE: usize = 128;
/// `IGB_RSS_KEY_SIZE`: key bytes (ten `RSSRK` words).
pub const KEY_BYTES: usize = 40;

/// Where a table entry's queue number sits in its byte.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct RetaLayout {
    /// Left shift of the queue number in the byte (6 on the 82575).
    pub shift: u8,
    /// Queue bits after the shift (`0x3` on the 82575 and the I225, `0x7`
    /// on the other igb MACs).
    pub mask: u8,
}

impl RetaLayout {
    /// Queue number in bits 2:0 (82576..I211).
    pub const LOW3: Self = Self { shift: 0, mask: 7 };
    /// Queue number in bits 1:0 (I225/I226: four queues).
    pub const LOW2: Self = Self { shift: 0, mask: 3 };
    /// Queue number in bits 7:6 (82575: "shift = 6").
    pub const HIGH2: Self = Self { shift: 6, mask: 3 };
}

/// The ten `RSSRK` words of a 40-byte key: byte `i` lands in word `i / 4`
/// at bit `8 * (i % 4)`.
#[inline]
#[must_use]
pub fn key_words(key: &[u8; KEY_BYTES]) -> [u32; 10] {
    let mut w = [0u32; 10];
    for (i, word) in w.iter_mut().enumerate() {
        *word = u32::from_le_bytes([key[4 * i], key[4 * i + 1], key[4 * i + 2], key[4 * i + 3]]);
    }
    w
}

/// `*_setup_mrqc()`'s default table: entry `j` maps to queue
/// `(j * queues) / RETA_SIZE`.
#[inline]
#[must_use]
pub fn default_indir_table(queues: u8) -> [u8; RETA_SIZE] {
    let mut t = [0u8; RETA_SIZE];
    for (j, e) in t.iter_mut().enumerate() {
        *e = ((j * usize::from(queues)) / RETA_SIZE) as u8;
    }
    t
}

/// `*_write_rss_indir_tbl()`: the 32 `RETA` words, entry `4i + j` in
/// byte `j` of word `i`, shifted by the layout.
#[inline]
#[must_use]
pub fn reta_words(table: &[u8; RETA_SIZE], layout: RetaLayout) -> [u32; RETA_SIZE / 4] {
    let mut w = [0u32; RETA_SIZE / 4];
    for (i, word) in w.iter_mut().enumerate() {
        let mut v = 0u32;
        for j in (0..4).rev() {
            v <<= 8;
            v |= u32::from(table[4 * i + j]);
        }
        *word = v << layout.shift;
    }
    w
}

/// The queue the table sends `hash` to: its low seven bits index the
/// table (the inverse of [`reta_words`], for models).
#[inline]
#[must_use]
pub fn reta_queue(words: &[u32; RETA_SIZE / 4], layout: RetaLayout, hash: u32) -> u8 {
    let idx = (hash & 0x7F) as usize;
    (((words[idx / 4] >> (8 * (idx % 4))) as u8) >> layout.shift) & layout.mask
}

/// `*_setup_mrqc()`'s `MRQC` hash fields: IPv4, IPv4/TCP, IPv6,
/// IPv6/TCP, IPv6/TCP-ex, and the UDP fields on request, in queue mode
/// `mode` (`Mrqc::ENABLE_*`).
#[inline]
#[must_use]
pub const fn mrqc_value(ipv4_udp: bool, ipv6_udp: bool, mode: u32) -> Mrqc {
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
    m.with(Mrqc::ENABLE, mode)
}

/// Program the key and the redirection table (the register half of
/// `*_setup_mrqc()` before `RXCSUM`/`MRQC`, which are the driver's).
pub fn write_key_and_table<M: Mmio>(
    mmio: &M,
    key: &[u8; KEY_BYTES],
    table: &[u8; RETA_SIZE],
    layout: RetaLayout,
) {
    for (i, w) in key_words(key).iter().enumerate() {
        mmio.write(rssrk(i), *w);
    }
    for (i, w) in reta_words(table, layout).iter().enumerate() {
        mmio.write(reta(i), *w);
    }
}

/// Program key, table and `MRQC` in RSS-only mode.
pub fn setup<M: Mmio>(
    mmio: &M,
    key: &[u8; KEY_BYTES],
    table: &[u8; RETA_SIZE],
    layout: RetaLayout,
    ipv4_udp: bool,
    ipv6_udp: bool,
) {
    write_key_and_table(mmio, key, table, layout);
    mmio.write(MRQC, mrqc_value(ipv4_udp, ipv6_udp, Mrqc::ENABLE_RSS_MQ));
}

#[cfg(test)]
mod tests {
    use super::*;
    use proptest::prelude::*;

    #[test]
    fn encoders() {
        let key: [u8; KEY_BYTES] = core::array::from_fn(|i| i as u8);
        assert_eq!(key_words(&key)[0], 0x0302_0100);
        let t = default_indir_table(4);
        assert_eq!((t[0], t[31], t[32], t[127]), (0, 0, 1, 3));
        let w = reta_words(&t, RetaLayout::LOW3);
        assert_eq!(w[8], 0x0101_0101);
        let w82575 = reta_words(&t, RetaLayout::HIGH2);
        assert_eq!(w82575[8], 0x0101_0101 << 6);
        assert_eq!(
            mrqc_value(false, false, Mrqc::ENABLE_RSS_MQ).0,
            0x0037_0002,
            "IPV4|IPV4_TCP|IPV6|IPV6_TCP|IPV6_TCP_EX|RSS_MQ"
        );
        let m = hw::ArrayMmio::<0x1800>::new();
        setup(&m, &key, &t, RetaLayout::LOW3, true, false);
        assert_eq!(m.word(0x5C80), 0x0302_0100);
        assert_eq!(m.word(0x5818) & 0x0040_0000, 0x0040_0000);
    }

    proptest! {
        #[test]
        fn reta_queue_inverts_reta_words(t in proptest::array::uniform32(0u8..4), hash: u32, hi: bool) {
            let mut table = [0u8; RETA_SIZE];
            for (i, e) in table.iter_mut().enumerate() { *e = t[i % 32]; }
            let layout = if hi { RetaLayout::HIGH2 } else { RetaLayout::LOW2 };
            let w = reta_words(&table, layout);
            prop_assert_eq!(reta_queue(&w, layout, hash), table[(hash & 0x7F) as usize]);
        }

        #[test]
        fn default_table_is_monotone_and_in_range(q in 1u8..=16) {
            let t = default_indir_table(q);
            prop_assert!(t.windows(2).all(|w| w[0] <= w[1]));
            prop_assert!(t.iter().all(|&e| e < q));
        }
    }
}
