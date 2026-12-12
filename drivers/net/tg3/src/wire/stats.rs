//! Statistics. On the 5705 and later the chip keeps no statistics block in
//! host memory: `tg3_periodic_fetch_stats()` reads the MAC and receive
//! list placement counters (32-bit, clear on read) once a second and adds
//! each into a 64-bit total (`TG3_STAT_ADD32`, a `tg3_stat64_t` of two
//! words with a carry). [`FETCH`] is that list; [`Stats`] the totals the
//! caller owns.

/// The totals of `struct tg3_hw_stats` that `tg3_periodic_fetch_stats()` fills.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Default)]
#[allow(missing_docs)]
pub struct Stats {
    pub tx_octets: u64,
    pub tx_collisions: u64,
    pub tx_xon_sent: u64,
    pub tx_xoff_sent: u64,
    pub tx_mac_errors: u64,
    pub tx_single_collisions: u64,
    pub tx_mult_collisions: u64,
    pub tx_deferred: u64,
    pub tx_excessive_collisions: u64,
    pub tx_late_collisions: u64,
    pub tx_ucast_packets: u64,
    pub tx_mcast_packets: u64,
    pub tx_bcast_packets: u64,
    pub rx_octets: u64,
    pub rx_fragments: u64,
    pub rx_ucast_packets: u64,
    pub rx_mcast_packets: u64,
    pub rx_bcast_packets: u64,
    pub rx_fcs_errors: u64,
    pub rx_align_errors: u64,
    pub rx_xon_pause_rcvd: u64,
    pub rx_xoff_pause_rcvd: u64,
    pub rx_mac_ctrl_rcvd: u64,
    pub rx_xoff_entered: u64,
    pub rx_frame_too_long_errors: u64,
    pub rx_jabbers: u64,
    pub rx_undersize_packets: u64,
    /// `RCVLPC_NO_RCV_BD_CNT`.
    pub rxbds_empty: u64,
    /// `RCVLPC_IN_DISCARDS_CNT`, or the `HOSTCC_FLOW_ATTN` MBUF low-water
    /// count on parts with [`Chip::stats_attn`](crate::chip::Chip::stats_attn).
    pub rx_discards: u64,
    /// `RCVLPC_IN_ERRORS_CNT`.
    pub rx_errors: u64,
}

/// `TG3_STAT_ADD32`: add a 32-bit reading to a 64-bit total kept as Linux's
/// `{ high, low }` pair (`low += v; if (low < v) high++`), which is
/// 64-bit wrapping addition.
#[inline]
#[must_use]
pub const fn add32(total: u64, v: u32) -> u64 {
    total.wrapping_add(v as u64)
}

/// Linux's two-word form of [`add32`], for the proof that they agree.
#[inline]
#[must_use]
pub const fn add32_linux(high: u32, low: u32, v: u32) -> (u32, u32) {
    let low2 = low.wrapping_add(v);
    let high2 = if low2 < v { high.wrapping_add(1) } else { high };
    (high2, low2)
}

/// A statistic `tg3_periodic_fetch_stats()` reads: its register and its total.
pub type Field = fn(&mut Stats) -> &mut u64;

/// The registers `tg3_periodic_fetch_stats()` reads on every chip, in
/// Linux's order (`rx_discards` is separate: it depends on the chip).
pub const FETCH: &[(usize, Field)] = &[
    (0x800, |s| &mut s.tx_octets),
    (0x808, |s| &mut s.tx_collisions),
    (0x80c, |s| &mut s.tx_xon_sent),
    (0x810, |s| &mut s.tx_xoff_sent),
    (0x818, |s| &mut s.tx_mac_errors),
    (0x81c, |s| &mut s.tx_single_collisions),
    (0x820, |s| &mut s.tx_mult_collisions),
    (0x824, |s| &mut s.tx_deferred),
    (0x82c, |s| &mut s.tx_excessive_collisions),
    (0x830, |s| &mut s.tx_late_collisions),
    (0x86c, |s| &mut s.tx_ucast_packets),
    (0x870, |s| &mut s.tx_mcast_packets),
    (0x874, |s| &mut s.tx_bcast_packets),
    (0x880, |s| &mut s.rx_octets),
    (0x888, |s| &mut s.rx_fragments),
    (0x88c, |s| &mut s.rx_ucast_packets),
    (0x890, |s| &mut s.rx_mcast_packets),
    (0x894, |s| &mut s.rx_bcast_packets),
    (0x898, |s| &mut s.rx_fcs_errors),
    (0x89c, |s| &mut s.rx_align_errors),
    (0x8a0, |s| &mut s.rx_xon_pause_rcvd),
    (0x8a4, |s| &mut s.rx_xoff_pause_rcvd),
    (0x8a8, |s| &mut s.rx_mac_ctrl_rcvd),
    (0x8ac, |s| &mut s.rx_xoff_entered),
    (0x8b0, |s| &mut s.rx_frame_too_long_errors),
    (0x8b4, |s| &mut s.rx_jabbers),
    (0x8b8, |s| &mut s.rx_undersize_packets),
    (0x224c, |s| &mut s.rxbds_empty),
];

/// Index into [`FETCH`] after which the transmit counters are complete
/// (`tg3_periodic_fetch_stats()` checks the 5719/5720 RDMA workaround there).
pub const TX_DONE: usize = 13;

/// `RCVLPC_IN_DISCARDS_CNT`.
pub const RCVLPC_IN_DISCARDS_CNT: usize = 0x2250;
/// `RCVLPC_IN_ERRORS_CNT`.
pub const RCVLPC_IN_ERRORS_CNT: usize = 0x2254;

/// `sizeof(struct tg3_hw_stats)`: the statistics block parts before the
/// 5705 DMA to the host (`HOSTCC_STATS_BLK_HOST_ADDR`), the image of NIC
/// SRAM from `NIC_SRAM_STATS_BLK` to `NIC_SRAM_STATUS_BLK`.
pub const HW_STATS_SIZE: usize = 0x800;

/// Where each total sits in `struct tg3_hw_stats` (a `tg3_stat64_t`,
/// `{ high, low }`), for the parts that DMA it.
pub const BLOCK: &[(usize, Field)] = &[
    (0x308, |s| &mut s.tx_octets),
    (0x318, |s| &mut s.tx_collisions),
    (0x320, |s| &mut s.tx_xon_sent),
    (0x328, |s| &mut s.tx_xoff_sent),
    (0x338, |s| &mut s.tx_mac_errors),
    (0x340, |s| &mut s.tx_single_collisions),
    (0x348, |s| &mut s.tx_mult_collisions),
    (0x350, |s| &mut s.tx_deferred),
    (0x360, |s| &mut s.tx_excessive_collisions),
    (0x368, |s| &mut s.tx_late_collisions),
    (0x3e0, |s| &mut s.tx_ucast_packets),
    (0x3e8, |s| &mut s.tx_mcast_packets),
    (0x3f0, |s| &mut s.tx_bcast_packets),
    (0x100, |s| &mut s.rx_octets),
    (0x110, |s| &mut s.rx_fragments),
    (0x118, |s| &mut s.rx_ucast_packets),
    (0x120, |s| &mut s.rx_mcast_packets),
    (0x128, |s| &mut s.rx_bcast_packets),
    (0x130, |s| &mut s.rx_fcs_errors),
    (0x138, |s| &mut s.rx_align_errors),
    (0x140, |s| &mut s.rx_xon_pause_rcvd),
    (0x148, |s| &mut s.rx_xoff_pause_rcvd),
    (0x150, |s| &mut s.rx_mac_ctrl_rcvd),
    (0x158, |s| &mut s.rx_xoff_entered),
    (0x160, |s| &mut s.rx_frame_too_long_errors),
    (0x168, |s| &mut s.rx_jabbers),
    (0x170, |s| &mut s.rx_undersize_packets),
    (0x5a0, |s| &mut s.rxbds_empty),
    (0x5a8, |s| &mut s.rx_discards),
    (0x5b0, |s| &mut s.rx_errors),
];

/// `get_stat64()`: a `tg3_stat64_t` from its two dwords.
#[inline]
#[must_use]
pub const fn stat64(high: u32, low: u32) -> u64 {
    ((high as u64) << 32) | low as u64
}

impl Stats {
    /// Frames sent (`tx_ucast + tx_mcast + tx_bcast`).
    #[must_use]
    pub const fn tx_packets(&self) -> u64 {
        self.tx_ucast_packets
            .wrapping_add(self.tx_mcast_packets)
            .wrapping_add(self.tx_bcast_packets)
    }
    /// Frames received.
    #[must_use]
    pub const fn rx_packets(&self) -> u64 {
        self.rx_ucast_packets
            .wrapping_add(self.rx_mcast_packets)
            .wrapping_add(self.rx_bcast_packets)
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    /// Reads one total.
    type Get = fn(&Stats) -> u64;
    use proptest::prelude::*;

    #[test]
    fn table_matches_tg3_h() {
        assert_eq!(FETCH.len(), 28);
        assert_eq!(FETCH[TX_DONE - 1].0, 0x874); // MAC_TX_STATS_BCAST
        assert_eq!(FETCH[TX_DONE].0, 0x880); // MAC_RX_STATS_OCTETS
        let mut s = Stats::default();
        for (i, (_, f)) in FETCH.iter().enumerate() {
            *f(&mut s) = i as u64 + 1;
        }
        // Every row names a distinct total.
        let mut seen = std::collections::BTreeSet::new();
        for (_, f) in FETCH {
            assert!(seen.insert(*f(&mut s)));
        }
    }

    /// The block offsets, recomputed by walking `struct tg3_hw_stats` in
    /// `tg3.h` field by field (8 bytes each).
    #[test]
    fn block_matches_the_struct() {
        // rx: 0x100 rx_octets, then __reserved1, rx_fragments ...
        let rx = 0x100;
        let rx_fields = [
            "rx_octets",
            "res",
            "rx_fragments",
            "rx_ucast",
            "rx_mcast",
            "rx_bcast",
            "rx_fcs",
            "rx_align",
            "rx_xon",
            "rx_xoff",
            "rx_mac_ctrl",
            "rx_xoff_entered",
            "rx_too_long",
            "rx_jabbers",
            "rx_undersize",
            "in_len",
            "out_len",
        ];
        let at = |name: &str, fields: &[&str], base: usize| {
            base + 8 * fields.iter().position(|f| *f == name).expect("field")
        };
        // 17 fields, 11 histogram buckets, 37 unused words.
        let tx = rx + 8 * (17 + 11 + 37);
        let tx_fields = [
            "tx_octets",
            "res2",
            "tx_collisions",
            "tx_xon",
            "tx_xoff",
            "tx_flow",
            "tx_mac_errors",
            "tx_single",
            "tx_mult",
            "tx_deferred",
            "res3",
            "tx_excessive",
            "tx_late",
            "c2",
            "c3",
            "c4",
            "c5",
            "c6",
            "c7",
            "c8",
            "c9",
            "c10",
            "c11",
            "c12",
            "c13",
            "c14",
            "c15",
            "tx_ucast",
            "tx_mcast",
            "tx_bcast",
            "carrier",
            "discards",
            "errors",
        ];
        // 33 fields, 31 unused words, then COS_rx_packets[16] and four more.
        let rlp = tx + 8 * (33 + 31) + 8 * (16 + 3);
        let rlp_fields = ["rxbds_empty", "rx_discards", "rx_errors"];
        let want: [(usize, Get); 8] = [
            (at("tx_octets", &tx_fields, tx), |s| s.tx_octets),
            (at("tx_late", &tx_fields, tx), |s| s.tx_late_collisions),
            (at("tx_ucast", &tx_fields, tx), |s| s.tx_ucast_packets),
            (at("tx_bcast", &tx_fields, tx), |s| s.tx_bcast_packets),
            (at("rx_octets", &rx_fields, rx), |s| s.rx_octets),
            (at("rx_undersize", &rx_fields, rx), |s| {
                s.rx_undersize_packets
            }),
            (at("rxbds_empty", &rlp_fields, rlp), |s| s.rxbds_empty),
            (at("rx_errors", &rlp_fields, rlp), |s| s.rx_errors),
        ];
        for (off, get) in want {
            let row = BLOCK
                .iter()
                .find(|(o, _)| *o == off)
                .expect("offset in BLOCK");
            let mut s = Stats::default();
            *row.1(&mut s) = 0x1234_5678_9abc;
            assert_eq!(get(&s), 0x1234_5678_9abc, "offset {off:#x}");
        }
        assert!(BLOCK.iter().all(|(o, _)| o + 8 <= HW_STATS_SIZE));
    }

    proptest! {
        #[test]
        fn add32_is_the_linux_pair(high: u32, low: u32, v: u32) {
            let (h, l) = add32_linux(high, low, v);
            let total = (u64::from(high) << 32) | u64::from(low);
            prop_assert_eq!(add32(total, v), (u64::from(h) << 32) | u64::from(l));
        }
    }
}
