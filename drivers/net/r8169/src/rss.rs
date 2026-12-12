//! Receive side scaling and the multi-vector interrupt layout of RTL8127A
//! (Linux `r8169_main.c`: `rtl_hw_support_rss()`, `rtl_setup_rx_params()`,
//! `rtl8169_set_rx_ring_num()`, `rtl8169_init_rss()`,
//! `rtl8169_set_rss_hash_opt()`, `rtl8169_store_reta()`,
//! `rtl8169_store_rss_key()`, `rtl_set_rss_config()`,
//! `rtl8125_set_rx_q_num()`, `rtl_set_rx_tx_desc_registers()`,
//! `rtl8169_rx_hash()`, `rtl8169_request_irq()`).
//!
//! Linux enables RSS on `RTL_GIGA_MAC_VER_80` only, and only when the
//! function got at least `R8127_MIN_NUM_IRQVEC` (30) MSI-X vectors: then
//! it uses `rounddown_pow_of_two(min(netif_get_num_default_rss_queues(),
//! 8))` Rx rings, the `RX_DESC_TYPE_RSS` descriptor layout (once there are
//! two or more), one vector per Rx ring (vector `i` is ring `i`), vector 8
//! for the one Tx ring and vector 29 for link changes. Everything here is
//! the pure arithmetic of that; the register writes are
//! [`write_config`] and the controller's `hw_start`.

use hw::{Mmio, Reg};

use crate::chip::Chip;
use crate::regs::{
    RDSAR_Q1_LOW, RSS_CTRL_8125, RSS_INDIRECTION_TBL_REG, RSS_KEY_REG, RTL_RX_Q_NUM_MASK, RssCtrl,
};
use crate::wire::rx::rss as bits;

/// `RTL_RSS_KEY_SIZE`: key bytes (ten `RSS_KEY_REG` dwords).
pub const KEY_SIZE: usize = 40;
/// `R8169_MAX_RX_QUEUES`.
pub const MAX_RX_QUEUES: u32 = 8;
/// `RTL_MAX_INDIRECTION_TABLE_ENTRIES` (`hw_supp_indir_tbl_entries` on
/// RTL8127A): one byte each, four per `RSS_INDIRECTION_TBL_REG` dword.
pub const INDIR_ENTRIES: usize = 128;
/// The vector of the Tx ring when vectors are mapped ("RX: 0~7, TX: 8",
/// `rtl8169_request_irq()`; also `ISRIMR_TOK_Q0`'s bit).
pub const TX_VECTOR: u32 = MAX_RX_QUEUES;
/// `MSIX_ID_VEC_MAP_LINKCHG` (also `ISRIMR_LINKCHG`'s bit).
pub const LINK_VECTOR: u32 = 29;
/// The key a caller without a random source can use. Linux fills the key
/// with `netdev_rss_key_fill()` (random bytes per boot); this is the
/// Microsoft verification key every published hash vector uses.
pub const DEFAULT_KEY: [u8; KEY_SIZE] = eth::rss::MS_KEY;

/// `rtl8169_set_rx_ring_num()`: the Rx rings for `chip` given the vectors
/// the caller allocated and the queues it wants
/// (`netif_get_num_default_rss_queues()`, the CPU count's share; 0 reads
/// as 1). One unless the chip has RSS and got its minimum vector count;
/// otherwise the wanted count capped at the chip's queues and rounded down
/// to a power of two.
#[inline]
#[must_use]
pub const fn rx_rings(chip: &Chip, irq_nvecs: u32, wanted: u32) -> u32 {
    if irq_nvecs < chip.min_irq_vectors {
        return 1;
    }
    let wanted = if wanted == 0 { 1 } else { wanted };
    let n = if wanted < chip.rx_queues {
        wanted
    } else {
        chip.rx_queues
    };
    // rounddown_pow_of_two(); `n >= 1` (`rx_queues` is at least 1).
    1 << n.ilog2()
}

/// `rtl8169_init_rss()`'s table: entry `i` is ring
/// `ethtool_rxfh_indir_default(i, rings)` (`i % rings`).
#[inline]
#[must_use]
pub const fn default_indir_table(rings: u32) -> [u8; INDIR_ENTRIES] {
    let mut t = [0u8; INDIR_ENTRIES];
    let mut i = 0;
    while i < INDIR_ENTRIES {
        t[i] = eth::rss::indir_default(i as u32, rings) as u8;
        i += 1;
    }
    t
}

/// `rtl8169_set_rss_hash_opt()`: the queue count and table size as
/// `ilog2`s and every packet type Linux hashes (TCP/UDP over IPv4 and
/// IPv6, IPv6 extension headers). `rings` is a power of two up to
/// [`MAX_RX_QUEUES`].
#[inline]
#[must_use]
pub const fn rss_ctrl(rings: u32) -> RssCtrl {
    let rings = if rings == 0 { 1 } else { rings };
    RssCtrl(0)
        .with(RssCtrl::CPU_NUM, rings.ilog2())
        .with(RssCtrl::TCP_IPV4_SUPP, 1)
        .with(RssCtrl::IPV4_SUPP, 1)
        .with(RssCtrl::IPV6_SUPP, 1)
        .with(RssCtrl::IPV6_EXT_SUPP, 1)
        .with(RssCtrl::TCP_IPV6_SUPP, 1)
        .with(RssCtrl::TCP_IPV6_EXT_SUPP, 1)
        .with(RssCtrl::UDP_IPV4_SUPP, 1)
        .with(RssCtrl::UDP_IPV6_SUPP, 1)
        .with(RssCtrl::HASH, (INDIR_ENTRIES as u32).ilog2())
}

/// `rtl8125_set_rx_q_num()`: `Q_NUM_CTRL_8125` with `RTL_RX_Q_NUM_MASK`
/// set to `ilog2(rings)` and every other bit of `current` kept.
#[inline]
#[must_use]
pub const fn q_num_ctrl(current: u16, rings: u32) -> u16 {
    let rings = if rings == 0 { 1 } else { rings };
    (current & !RTL_RX_Q_NUM_MASK) | (((rings.ilog2() as u16) << 2) & RTL_RX_Q_NUM_MASK)
}

/// `rtl8169_store_rss_key()`: dword `i` is key bytes `4i..4i+4`,
/// little-endian (`get_unaligned_le32()`).
#[inline]
#[must_use]
pub const fn key_words(key: &[u8; KEY_SIZE]) -> [u32; KEY_SIZE / 4] {
    let mut w = [0u32; KEY_SIZE / 4];
    let mut i = 0;
    while i < KEY_SIZE / 4 {
        w[i] = u32::from_le_bytes([key[4 * i], key[4 * i + 1], key[4 * i + 2], key[4 * i + 3]]);
        i += 1;
    }
    w
}

/// `rtl8169_store_reta()`: dword `i` holds entries `4i..4i+4`, entry
/// `4i + j` in byte `j`.
#[inline]
#[must_use]
pub const fn reta_words(table: &[u8; INDIR_ENTRIES]) -> [u32; INDIR_ENTRIES / 4] {
    let mut w = [0u32; INDIR_ENTRIES / 4];
    let mut i = 0;
    while i < INDIR_ENTRIES / 4 {
        w[i] = u32::from_le_bytes([
            table[4 * i],
            table[4 * i + 1],
            table[4 * i + 2],
            table[4 * i + 3],
        ]);
        i += 1;
    }
    w
}

/// The table entry `hash` selects from the programmed dwords: its low
/// `RSS_HASH_MASK` bits index the table (the inverse of [`reta_words`],
/// for models).
#[inline]
#[must_use]
pub const fn reta_entry(words: &[u32; INDIR_ENTRIES / 4], hash: u32) -> u8 {
    let idx = (hash as usize) & (INDIR_ENTRIES - 1);
    (words[idx / 4] >> (8 * (idx % 4))) as u8
}

/// `rtl_set_rx_tx_desc_registers()`: the `RDSAR` low register of Rx ring
/// `queue` (1..[`MAX_RX_QUEUES`]); the high half is 4 bytes above. Ring 0
/// uses `RxDescAddrLow/High`.
#[inline]
#[must_use]
pub const fn rdsar(queue: u32) -> usize {
    RDSAR_Q1_LOW.offset + (queue as usize - 1) * 8
}

/// `rtl_set_rss_config()`: `RSS_CTRL_8125`, then the indirection table,
/// then the key, in Linux's order.
pub fn write_config<M: Mmio>(
    regs: &M,
    rings: u32,
    key: &[u8; KEY_SIZE],
    table: &[u8; INDIR_ENTRIES],
) {
    regs.write(RSS_CTRL_8125, rss_ctrl(rings));
    for (i, w) in reta_words(table).iter().enumerate() {
        regs.write(Reg::<u32>::new(RSS_INDIRECTION_TBL_REG + 4 * i), *w);
    }
    for (i, w) in key_words(key).iter().enumerate() {
        regs.write(Reg::<u32>::new(RSS_KEY_REG + 4 * i), *w);
    }
}

/// What the hash covers (`PKT_HASH_TYPE_L3` / `PKT_HASH_TYPE_L4`).
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum HashType {
    /// Addresses only.
    L3,
    /// Addresses and TCP/UDP ports.
    L4,
}

/// The RSS hash of a received frame.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct RxHash {
    /// `rss_result`.
    pub value: u32,
    /// From `rss_info`'s L4 type bits.
    pub kind: HashType,
}

/// `rtl8169_rx_hash()`: the hash in an RSS-layout write-back, if the
/// device hashed the frame (`RXS_RSS_L3_TYPE_MASK` set in `rss_info`).
#[inline]
#[must_use]
pub const fn rx_hash(info: u32, result: u32) -> Option<RxHash> {
    if info & bits::INFO_L3_MASK == 0 {
        return None;
    }
    Some(RxHash {
        value: result,
        kind: if info & bits::INFO_L4_MASK != 0 {
            HashType::L4
        } else {
            HashType::L3
        },
    })
}

/// What a mapped MSI-X vector serves (`rtl8169_request_irq()` with
/// `irq_nvecs > 1`).
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum VectorRole {
    /// Rx ring `n` (`rtl8169_interrupt_msix()`, `rtl8169_poll_msix_rx()`).
    Rx(u32),
    /// The Tx ring (`rtl8169_interrupt_msix()`, `rtl8169_poll_msix_tx()`).
    Tx,
    /// Link changes (`rtl8169_interrupt_other()`).
    Link,
}

/// The role of `vector` with `rings` Rx rings; `None` for a vector Linux
/// requests no handler on.
#[inline]
#[must_use]
pub const fn vector_role(vector: u32, rings: u32) -> Option<VectorRole> {
    if vector < rings && vector < MAX_RX_QUEUES {
        Some(VectorRole::Rx(vector))
    } else if vector == TX_VECTOR {
        Some(VectorRole::Tx)
    } else if vector == LINK_VECTOR {
        Some(VectorRole::Link)
    } else {
        None
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::quirks::MacVersion;
    use proptest::prelude::*;

    #[test]
    fn linux_values() {
        let c80 = Chip::of(MacVersion::V80);
        let c63 = Chip::of(MacVersion::V63);
        // rtl8169_set_rx_ring_num(): only with >= 30 vectors on VER_80.
        assert_eq!(rx_rings(c80, 32, 16), 8);
        assert_eq!(rx_rings(c80, 30, 6), 4);
        assert_eq!(rx_rings(c80, 30, 0), 1);
        assert_eq!(rx_rings(c80, 1, 8), 1);
        assert_eq!(rx_rings(c80, 29, 8), 1);
        assert_eq!(rx_rings(c63, 1, 8), 1);
        // RSS_CTRL for four rings: CPU_NUM 2, HASH 7, the eight types.
        assert_eq!(rss_ctrl(4).0, (2 << 16) | (7 << 8) | 0x183f);
        assert_eq!(q_num_ctrl(0xffff, 4), 0xffeb);
        assert_eq!(q_num_ctrl(0, 8), 3 << 2);
        let t = default_indir_table(4);
        assert_eq!((t[0], t[1], t[5], t[127]), (0, 1, 1, 3));
        let w = reta_words(&t);
        assert_eq!(w[0], 0x0302_0100);
        assert_eq!(key_words(&DEFAULT_KEY)[0], 0xda56_5a6d);
        assert_eq!((rdsar(1), rdsar(7)), (0x4000, 0x4030));
        assert_eq!(vector_role(3, 4), Some(VectorRole::Rx(3)));
        assert_eq!(vector_role(4, 4), None);
        assert_eq!(vector_role(8, 4), Some(VectorRole::Tx));
        assert_eq!(vector_role(29, 1), Some(VectorRole::Link));
        assert_eq!(rx_hash(0, 5), None);
        assert_eq!(
            rx_hash(bits::INFO_IPV4, 5),
            Some(RxHash {
                value: 5,
                kind: HashType::L3
            })
        );
        assert_eq!(
            rx_hash(bits::INFO_IPV6 | bits::INFO_UDP, 5).map(|h| h.kind),
            Some(HashType::L4)
        );
        // Write order: RSS_CTRL, table, key.
        let m = hw::ArrayMmio::<0x1400>::new();
        write_config(&m, 4, &DEFAULT_KEY, &t);
        assert_eq!(m.read(RSS_CTRL_8125), rss_ctrl(4));
        assert_eq!(m.read(Reg::<u32>::new(RSS_INDIRECTION_TBL_REG + 4)), w[1]);
        assert_eq!(
            m.read(Reg::<u32>::new(RSS_KEY_REG + 36)),
            key_words(&DEFAULT_KEY)[9]
        );
    }

    proptest! {
        #[test]
        fn rings_are_linux_ladder(nvecs in 0u32..40, wanted in 0u32..40, v80: bool) {
            let chip = Chip::of(if v80 { MacVersion::V80 } else { MacVersion::V63 });
            let r = rx_rings(chip, nvecs, wanted);
            prop_assert!(r.is_power_of_two() && r <= chip.rx_queues);
            prop_assert!(r <= wanted.max(1));
            if nvecs < chip.min_irq_vectors {
                prop_assert_eq!(r, 1);
            } else {
                // The largest power of two not above the cap.
                prop_assert!(r * 2 > wanted.max(1).min(chip.rx_queues));
            }
        }

        #[test]
        fn table_roundtrip(table in proptest::collection::vec(any::<u8>(), INDIR_ENTRIES), hash: u32) {
            let t: [u8; INDIR_ENTRIES] = table.try_into().unwrap();
            prop_assert_eq!(reta_entry(&reta_words(&t), hash), t[(hash % 128) as usize]);
        }

        #[test]
        fn default_table_spreads(rings in 1u32..=8, hash: u32) {
            let t = default_indir_table(rings);
            let q = reta_entry(&reta_words(&t), hash);
            prop_assert_eq!(u32::from(q), (hash & 127) % rings);
        }

        #[test]
        fn key_bytes_land_le(key in proptest::collection::vec(any::<u8>(), KEY_SIZE), i in 0usize..KEY_SIZE) {
            let k: [u8; KEY_SIZE] = key.try_into().unwrap();
            prop_assert_eq!((key_words(&k)[i / 4] >> (8 * (i % 4))) as u8, k[i]);
        }

        #[test]
        fn vectors_partition(v in 0u32..64, rings in 1u32..=8) {
            match vector_role(v, rings) {
                Some(VectorRole::Rx(q)) => prop_assert!(q == v && q < rings),
                Some(VectorRole::Tx) => prop_assert_eq!(v, 8),
                Some(VectorRole::Link) => prop_assert_eq!(v, 29),
                None => prop_assert!(v >= rings && v != 8 && v != 29),
            }
        }
    }
}
