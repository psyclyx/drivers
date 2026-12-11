//! Receive side scaling: the hash key, the redirection table (128
//! entries, 512 on X550 and later through `ERETA`) and `MRQC` (Linux
//! `ixgbe_main.c` `ixgbe_rss_indir_tbl_entries()`, `ixgbe_store_key()`,
//! `ixgbe_store_reta()`, `ixgbe_setup_reta()`, `ixgbe_setup_mrqc()`).
//!
//! The key packing and the byte placement of table entries in a `RETA`
//! word are `intel_eth::rss`'s (ixgbe's `RETA` and `RSSRK` even sit at
//! the `e1000` offsets); what differs is the default table (round robin,
//! `ethtool_rxfh_indir_default()`, not igb's blocks), the 512-entry
//! extension, and the `MRQC` encoding (`RSSEN` is mode 1, not 2).

use hw::Mmio;
use intel_eth::rss::{KEY_BYTES, RetaLayout, key_words, reta_words};

use crate::regs::{MRQC, RXCSUM, ereta, reta, rssrk, val};

/// Entries in the largest table (`IXGBE_MAX_RETA_ENTRIES`).
pub const MAX_RETA_ENTRIES: usize = 512;
/// Key bytes (`IXGBE_RSS_KEY_SIZE`).
pub const KEY_SIZE: usize = KEY_BYTES;

/// `MRQC` bits (`IXGBE_MRQC_*`).
pub mod mrqc {
    /// RSS enable, no DCB, no VMDq (`IXGBE_MRQC_RSSEN`).
    pub const RSSEN: u32 = 0x0000_0001;
    /// Hash TCP over IPv4 (`IXGBE_MRQC_RSS_FIELD_IPV4_TCP`).
    pub const RSS_FIELD_IPV4_TCP: u32 = 0x0001_0000;
    /// Hash IPv4.
    pub const RSS_FIELD_IPV4: u32 = 0x0002_0000;
    /// Hash TCP over IPv6 with extensions.
    pub const RSS_FIELD_IPV6_EX_TCP: u32 = 0x0004_0000;
    /// Hash IPv6 with extensions.
    pub const RSS_FIELD_IPV6_EX: u32 = 0x0008_0000;
    /// Hash IPv6.
    pub const RSS_FIELD_IPV6: u32 = 0x0010_0000;
    /// Hash TCP over IPv6.
    pub const RSS_FIELD_IPV6_TCP: u32 = 0x0020_0000;
    /// Hash UDP over IPv4.
    pub const RSS_FIELD_IPV4_UDP: u32 = 0x0040_0000;
    /// Hash UDP over IPv6.
    pub const RSS_FIELD_IPV6_UDP: u32 = 0x0080_0000;
    /// Hash UDP over IPv6 with extensions.
    pub const RSS_FIELD_IPV6_EX_UDP: u32 = 0x0100_0000;
}

/// `ixgbe_setup_mrqc()` without DCB or SR-IOV: RSS on, hashing IPv4,
/// IPv4/TCP, IPv6, IPv6/TCP and the UDP fields on request
/// (`IXGBE_FLAG2_RSS_FIELD_IPV4_UDP`/`_IPV6_UDP`).
#[inline]
#[must_use]
pub const fn mrqc_value(ipv4_udp: bool, ipv6_udp: bool) -> u32 {
    let mut m = mrqc::RSSEN
        | mrqc::RSS_FIELD_IPV4
        | mrqc::RSS_FIELD_IPV4_TCP
        | mrqc::RSS_FIELD_IPV6
        | mrqc::RSS_FIELD_IPV6_TCP;
    if ipv4_udp {
        m |= mrqc::RSS_FIELD_IPV4_UDP;
    }
    if ipv6_udp {
        m |= mrqc::RSS_FIELD_IPV6_UDP;
    }
    m
}

/// `ixgbe_setup_reta()`: entry `i` sends to queue `i % queues`.
#[must_use]
pub fn default_table(queues: u16) -> [u8; MAX_RETA_ENTRIES] {
    let mut t = [0u8; MAX_RETA_ENTRIES];
    for (i, e) in t.iter_mut().enumerate() {
        *e = eth::rss::indir_default(i as u32, u32::from(queues.max(1))) as u8;
    }
    t
}

/// The register words of the first `entries` table entries
/// (`ixgbe_store_reta()`): entry `4w + j` in byte `j` of word `w`; words
/// 0..32 are `RETA`, 32..128 `ERETA`.
#[must_use]
pub fn table_words(table: &[u8; MAX_RETA_ENTRIES], entries: usize) -> [u32; MAX_RETA_ENTRIES / 4] {
    let mut w = [0u32; MAX_RETA_ENTRIES / 4];
    let layout = RetaLayout {
        shift: 0,
        mask: 0xFF,
    };
    for (c, block) in table
        .as_chunks::<128>()
        .0
        .iter()
        .enumerate()
        .take(entries.div_ceil(128))
    {
        let words = reta_words(block, layout);
        w[c * 32..c * 32 + 32].copy_from_slice(&words);
    }
    w
}

/// The register holding table word `w` (`RETA(w)` or `ERETA(w - 32)`).
#[inline]
#[must_use]
pub const fn table_reg(w: usize) -> hw::Reg<u32> {
    if w < 32 { reta(w) } else { ereta(w - 32) }
}

/// The queue the table sends `hash` to (for models): the low 7 bits (9
/// with 512 entries) index the table.
#[inline]
#[must_use]
pub fn queue_for_hash(words: &[u32], entries: usize, hash: u32) -> u8 {
    let idx = (hash as usize) & (entries.max(1).next_power_of_two() - 1);
    let w = words.get(idx / 4).copied().unwrap_or(0);
    (w >> (8 * (idx % 4))) as u8
}

/// `ixgbe_setup_mrqc()` without DCB or SR-IOV: `RXCSUM.PCSD` ("Disable
/// indicating checksum in descriptor, enables RSS hash"), the key, the
/// table, `MRQC`.
pub fn setup<M: Mmio>(
    mmio: &M,
    key: &[u8; KEY_SIZE],
    table: &[u8; MAX_RETA_ENTRIES],
    entries: usize,
    udp: (bool, bool),
) {
    mmio.modify(RXCSUM, |v| v | val::RXCSUM_PCSD);
    for (i, w) in key_words(key).iter().enumerate() {
        mmio.write(rssrk(i), *w);
    }
    let words = table_words(table, entries);
    for (i, w) in words.iter().enumerate().take(entries / 4) {
        mmio.write(table_reg(i), *w);
    }
    mmio.write(MRQC, mrqc_value(udp.0, udp.1));
}

#[cfg(test)]
mod tests {
    use super::*;
    use proptest::prelude::*;

    #[test]
    fn follows_ixgbe_setup_mrqc() {
        assert_eq!(mrqc_value(false, false), 0x0033_0001);
        assert_eq!(mrqc_value(true, true), 0x00F3_0001);
        let t = default_table(4);
        assert_eq!(&t[..6], &[0, 1, 2, 3, 0, 1]);
        let w = table_words(&t, 128);
        assert_eq!(w[0], 0x0302_0100);
        assert_eq!(w[32], 0, "128 entries leave ERETA alone");
        let w = table_words(&default_table(3), 512);
        assert_eq!(
            w[32],
            u32::from_le_bytes([128 % 3, 129 % 3, 130 % 3, 131 % 3].map(|x: u32| x as u8))
        );
        assert_eq!(table_reg(31).offset, 0x05C7C);
        assert_eq!(table_reg(32).offset, 0x0EE80);
        let m = hw::ArrayMmio::<0x4000>::new();
        setup(&m, &eth::rss::MS_KEY, &t, 128, (false, false));
        assert_eq!(m.word(0x5C00), 0x0302_0100);
        assert_eq!(m.word(0x5818), 0x0033_0001);
        assert_eq!(m.word(0x5000) & 0x2000, 0x2000);
    }

    proptest! {
        /// Every entry lands where the model looks it up.
        #[test]
        fn queue_for_hash_inverts_table_words(t in proptest::collection::vec(0u8..64, 512), hash: u32, big: bool) {
            let mut table = [0u8; MAX_RETA_ENTRIES];
            table.copy_from_slice(&t);
            let entries = if big { 512 } else { 128 };
            let w = table_words(&table, entries);
            let idx = hash as usize & (entries - 1);
            prop_assert_eq!(queue_for_hash(&w, entries, hash), table[idx]);
        }
    }
}
