//! The TX packet descriptor (Linux `tx.h` `struct rtw_tx_desc` and its
//! `RTW_TX_DESC_W*` fields, `rtw_tx_fill_tx_desc()`,
//! `rtw_tx_write_data_h2c_get()`, `rtw_tx_rsvd_page_pkt_info_update()`,
//! `fill_txdesc_checksum_common()`).
//!
//! Every packet the host hands the device (a data frame, an H2C packet, a
//! reserved page) is preceded by one: `chip->tx_pkt_desc_sz` bytes (48 on
//! RTL8822B/C and RTL8821C, 40 on RTL8723D and RTL8814A), of which the ten
//! words here are defined. [`TxDesc`] is the field set as plain data;
//! deciding its values for an 802.11 frame (rate, aggregation, security)
//! is the MAC's, so only the two descriptors the transport sends itself
//! have constructors.

use super::{bits, le32, put};

/// The words Linux defines (`struct rtw_tx_desc`, `w0`..`w9`).
pub const TX_DESC_WORDS: usize = 10;

/// `enum rtw_tx_desc_queue_select`: the TID queues are 0..=15.
pub mod qsel {
    /// `TX_DESC_QSEL_BEACON`.
    pub const BEACON: u8 = 16;
    /// `TX_DESC_QSEL_HIGH`.
    pub const HIGH: u8 = 17;
    /// `TX_DESC_QSEL_MGMT`.
    pub const MGMT: u8 = 18;
    /// `TX_DESC_QSEL_H2C`.
    pub const H2C: u8 = 19;
}

/// `RTW_RATEID_G`.
pub const RATEID_G: u8 = 7;
/// `RTW_RATEID_B_20M`.
pub const RATEID_B_20M: u8 = 8;
/// `DESC_RATE1M`.
pub const DESC_RATE1M: u8 = 0x00;
/// `DESC_RATE6M`.
pub const DESC_RATE6M: u8 = 0x04;

/// The fields of one TX packet descriptor, by Linux name.
#[allow(clippy::struct_excessive_bools)] // the descriptor is a bag of flags
#[derive(Debug, Clone, Copy, PartialEq, Eq, Default)]
pub struct TxDesc {
    /// `W0_TXPKTSIZE`: the payload's length.
    pub tx_pkt_size: u16,
    /// `W0_OFFSET`: where the payload starts (the descriptor's size, or 0).
    pub offset: u8,
    /// `W0_BMC`: broadcast/multicast.
    pub bmc: bool,
    /// `W0_LS`: last segment.
    pub ls: bool,
    /// `W0_DISQSELSEQ`.
    pub dis_qselseq: bool,
    /// `W1_MACID`.
    pub mac_id: u8,
    /// `W1_QSEL` (5 bits): a TID or one of [`qsel`].
    pub qsel: u8,
    /// `W1_RATE_ID` (5 bits).
    pub rate_id: u8,
    /// `W1_SEC_TYPE` (2 bits).
    pub sec_type: u8,
    /// `W1_PKT_OFFSET` (5 bits).
    pub pkt_offset: u8,
    /// `W1_MORE_DATA`.
    pub more_data: bool,
    /// `W2_AGG_EN`.
    pub agg_en: bool,
    /// `W2_SPE_RPT`: ask for a TX report.
    pub spe_rpt: bool,
    /// `W2_AMPDU_DEN` (3 bits).
    pub ampdu_density: u8,
    /// `W2_BT_NULL`.
    pub bt_null: bool,
    /// `W3_HW_SSN_SEL` (2 bits).
    pub hw_ssn_sel: u8,
    /// `W3_USE_RATE`.
    pub use_rate: bool,
    /// `W3_DISDATAFB`.
    pub dis_data_fb: bool,
    /// `W3_USE_RTS`.
    pub use_rts: bool,
    /// `W3_NAVUSEHDR`.
    pub nav_use_hdr: bool,
    /// `W3_MAX_AGG_NUM` (5 bits).
    pub max_agg_num: u8,
    /// `W4_DATARATE` (7 bits).
    pub datarate: u8,
    /// `W4_DATARATE_FB_LIMIT` (5 bits).
    pub datarate_fb_limit: u8,
    /// `W4_RTSRATE` (5 bits).
    pub rts_rate: u8,
    /// `W5_DATA_SHORT`.
    pub data_short: bool,
    /// `W5_DATA_BW` (2 bits).
    pub data_bw: u8,
    /// `W5_DATA_LDPC`.
    pub data_ldpc: bool,
    /// `W5_DATA_STBC` (2 bits).
    pub data_stbc: u8,
    /// `W5_DATA_RTS_SHORT`.
    pub rts_short: bool,
    /// `W6_SW_DEFINE` (12 bits): the sequence number TX reports quote.
    pub sw_define: u16,
    /// `W7_TXDESC_CHECKSUM` (USB and SDIO only).
    pub checksum: u16,
    /// `W7_DMA_TXAGG_NUM`.
    pub dma_txagg_num: u8,
    /// `W8_EN_HWSEQ`.
    pub en_hwseq: bool,
    /// `W9_SW_SEQ` (12 bits).
    pub sw_seq: u16,
    /// `W9_TIM_EN`.
    pub tim_en: bool,
    /// `W9_TIM_OFFSET` (7 bits).
    pub tim_offset: u8,
}

const fn b(v: bool) -> u32 {
    v as u32
}

impl TxDesc {
    /// `rtw_tx_write_data_h2c_get()` + `rtw_pci_tx_write_data()`: an H2C
    /// packet of `size` bytes is described by its size and the H2C queue
    /// select only (Linux leaves the offset 0).
    #[must_use]
    pub const fn h2c(size: u16) -> Self {
        let mut d = Self::zero();
        d.tx_pkt_size = size;
        d.qsel = qsel::H2C;
        d
    }

    /// `rtw_tx_write_data_rsvd_page_get()` (`rtw_tx_rsvd_page_pkt_info_update(..,
    /// RSVD_BEACON)` with the rate ignored) + the beacon queue select: a
    /// reserved page of `size` bytes after a `desc_sz`-byte descriptor.
    /// `bmc` is whether the payload's address 1 is group-addressed (Linux
    /// reads it as an 802.11 header, even for firmware); `band_2g` is
    /// `hal.current_band_type == RTW_BAND_2G` (false before any channel is set).
    #[must_use]
    pub const fn rsvd_page(size: u16, desc_sz: u8, bmc: bool, band_2g: bool) -> Self {
        let mut d = Self::zero();
        d.tx_pkt_size = size;
        d.offset = desc_sz;
        d.bmc = bmc;
        d.ls = true;
        d.dis_qselseq = true;
        d.en_hwseq = true;
        d.qsel = qsel::BEACON;
        d.use_rate = true;
        d.dis_data_fb = true;
        if band_2g {
            d.rate_id = RATEID_B_20M;
            d.datarate = DESC_RATE1M;
        } else {
            d.rate_id = RATEID_G;
            d.datarate = DESC_RATE6M;
        }
        d
    }

    const fn zero() -> Self {
        Self {
            tx_pkt_size: 0,
            offset: 0,
            bmc: false,
            ls: false,
            dis_qselseq: false,
            mac_id: 0,
            qsel: 0,
            rate_id: 0,
            sec_type: 0,
            pkt_offset: 0,
            more_data: false,
            agg_en: false,
            spe_rpt: false,
            ampdu_density: 0,
            bt_null: false,
            hw_ssn_sel: 0,
            use_rate: false,
            dis_data_fb: false,
            use_rts: false,
            nav_use_hdr: false,
            max_agg_num: 0,
            datarate: 0,
            datarate_fb_limit: 0,
            rts_rate: 0,
            data_short: false,
            data_bw: 0,
            data_ldpc: false,
            data_stbc: 0,
            rts_short: false,
            sw_define: 0,
            checksum: 0,
            dma_txagg_num: 0,
            en_hwseq: false,
            sw_seq: 0,
            tim_en: false,
            tim_offset: 0,
        }
    }

    /// The ten words (fields wider than their bits are truncated, as
    /// `le32_encode_bits()` does).
    #[must_use]
    pub const fn words(&self) -> [u32; TX_DESC_WORDS] {
        [
            put(self.tx_pkt_size as u32, 15, 0)
                | put(self.offset as u32, 23, 16)
                | put(b(self.bmc), 24, 24)
                | put(b(self.ls), 26, 26)
                | put(b(self.dis_qselseq), 31, 31),
            put(self.mac_id as u32, 7, 0)
                | put(self.qsel as u32, 12, 8)
                | put(self.rate_id as u32, 20, 16)
                | put(self.sec_type as u32, 23, 22)
                | put(self.pkt_offset as u32, 28, 24)
                | put(b(self.more_data), 29, 29),
            put(b(self.agg_en), 12, 12)
                | put(b(self.spe_rpt), 19, 19)
                | put(self.ampdu_density as u32, 22, 20)
                | put(b(self.bt_null), 23, 23),
            put(self.hw_ssn_sel as u32, 7, 6)
                | put(b(self.use_rate), 8, 8)
                | put(b(self.dis_data_fb), 10, 10)
                | put(b(self.use_rts), 12, 12)
                | put(b(self.nav_use_hdr), 15, 15)
                | put(self.max_agg_num as u32, 21, 17),
            put(self.datarate as u32, 6, 0)
                | put(self.datarate_fb_limit as u32, 12, 8)
                | put(self.rts_rate as u32, 28, 24),
            put(b(self.data_short), 4, 4)
                | put(self.data_bw as u32, 6, 5)
                | put(b(self.data_ldpc), 7, 7)
                | put(self.data_stbc as u32, 9, 8)
                | put(b(self.rts_short), 12, 12),
            put(self.sw_define as u32, 11, 0),
            put(self.checksum as u32, 15, 0) | put(self.dma_txagg_num as u32, 31, 24),
            put(b(self.en_hwseq), 15, 15),
            put(self.sw_seq as u32, 23, 12)
                | put(b(self.tim_en), 7, 7)
                | put(self.tim_offset as u32, 6, 0),
        ]
    }

    /// Write the descriptor into `out` (`memset` of the whole descriptor,
    /// then the ten words). `out` shorter than 40 bytes gets the words that fit.
    pub fn encode_into(&self, out: &mut [u8]) {
        out.fill(0);
        for (i, w) in self.words().iter().enumerate() {
            if let Some(d) = out.get_mut(4 * i..4 * i + 4) {
                d.copy_from_slice(&w.to_le_bytes());
            }
        }
    }

    /// Read a descriptor (as the device does); `None` if `b` is shorter than 40 bytes.
    #[must_use]
    pub fn decode(b: &[u8]) -> Option<Self> {
        if b.len() < 4 * TX_DESC_WORDS {
            return None;
        }
        let w = |i: usize| le32(b, 4 * i);
        Some(Self {
            tx_pkt_size: bits(w(0), 15, 0) as u16,
            offset: bits(w(0), 23, 16) as u8,
            bmc: bits(w(0), 24, 24) != 0,
            ls: bits(w(0), 26, 26) != 0,
            dis_qselseq: bits(w(0), 31, 31) != 0,
            mac_id: bits(w(1), 7, 0) as u8,
            qsel: bits(w(1), 12, 8) as u8,
            rate_id: bits(w(1), 20, 16) as u8,
            sec_type: bits(w(1), 23, 22) as u8,
            pkt_offset: bits(w(1), 28, 24) as u8,
            more_data: bits(w(1), 29, 29) != 0,
            agg_en: bits(w(2), 12, 12) != 0,
            spe_rpt: bits(w(2), 19, 19) != 0,
            ampdu_density: bits(w(2), 22, 20) as u8,
            bt_null: bits(w(2), 23, 23) != 0,
            hw_ssn_sel: bits(w(3), 7, 6) as u8,
            use_rate: bits(w(3), 8, 8) != 0,
            dis_data_fb: bits(w(3), 10, 10) != 0,
            use_rts: bits(w(3), 12, 12) != 0,
            nav_use_hdr: bits(w(3), 15, 15) != 0,
            max_agg_num: bits(w(3), 21, 17) as u8,
            datarate: bits(w(4), 6, 0) as u8,
            datarate_fb_limit: bits(w(4), 12, 8) as u8,
            rts_rate: bits(w(4), 28, 24) as u8,
            data_short: bits(w(5), 4, 4) != 0,
            data_bw: bits(w(5), 6, 5) as u8,
            data_ldpc: bits(w(5), 7, 7) != 0,
            data_stbc: bits(w(5), 9, 8) as u8,
            rts_short: bits(w(5), 12, 12) != 0,
            sw_define: bits(w(6), 11, 0) as u16,
            checksum: bits(w(7), 15, 0) as u16,
            dma_txagg_num: bits(w(7), 31, 24) as u8,
            en_hwseq: bits(w(8), 15, 15) != 0,
            sw_seq: bits(w(9), 23, 12) as u16,
            tim_en: bits(w(9), 7, 7) != 0,
            tim_offset: bits(w(9), 6, 0) as u8,
        })
    }
}

/// `fill_txdesc_checksum_common(txdesc, words)`: the XOR of the first
/// `words` little-endian 16-bit words with the checksum field zeroed, into
/// `W7_TXDESC_CHECKSUM` (the USB and SDIO transports call it with 16 words,
/// RTL8723D's with the descriptor's own size; PCIe does not). Words past
/// the descriptor count as zero.
pub fn fill_checksum(desc: &mut [u8], words: usize) {
    if desc.len() < 30 {
        return;
    }
    desc[28] = 0;
    desc[29] = 0;
    let sum = checksum(desc, words);
    desc[28..30].copy_from_slice(&sum.to_le_bytes());
}

/// The XOR of the first `words` 16-bit words of `desc` (past its end: zero).
#[must_use]
pub fn checksum(desc: &[u8], words: usize) -> u16 {
    let mut sum = 0u16;
    for i in 0..words {
        let lo = desc.get(2 * i).copied().unwrap_or(0);
        let hi = desc.get(2 * i + 1).copied().unwrap_or(0);
        sum ^= u16::from_le_bytes([lo, hi]);
    }
    sum
}

#[cfg(test)]
mod tests {
    use super::*;
    use proptest::prelude::*;

    fn any_desc() -> impl Strategy<Value = TxDesc> {
        (
            (
                any::<u16>(),
                any::<u8>(),
                any::<[bool; 3]>(),
                any::<u8>(),
                0u8..32,
                0u8..32,
                0u8..4,
                0u8..32,
                any::<bool>(),
            ),
            (
                any::<[bool; 7]>(),
                0u8..8,
                0u8..4,
                0u8..32,
                0u8..128,
                0u8..32,
                0u8..32,
                0u8..4,
                0u8..4,
            ),
            (
                0u16..4096,
                any::<u16>(),
                any::<u8>(),
                0u16..4096,
                0u8..128,
                any::<[bool; 3]>(),
            ),
        )
            .prop_map(|(a, c, d)| TxDesc {
                tx_pkt_size: a.0,
                offset: a.1,
                bmc: a.2[0],
                ls: a.2[1],
                dis_qselseq: a.2[2],
                mac_id: a.3,
                qsel: a.4,
                rate_id: a.5,
                sec_type: a.6,
                pkt_offset: a.7,
                more_data: a.8,
                agg_en: c.0[0],
                spe_rpt: c.0[1],
                bt_null: c.0[2],
                use_rate: c.0[3],
                dis_data_fb: c.0[4],
                use_rts: c.0[5],
                nav_use_hdr: c.0[6],
                ampdu_density: c.1,
                hw_ssn_sel: c.2,
                max_agg_num: c.3,
                datarate: c.4,
                datarate_fb_limit: c.5,
                rts_rate: c.6,
                data_bw: c.7,
                data_stbc: c.8,
                sw_define: d.0,
                checksum: d.1,
                dma_txagg_num: d.2,
                sw_seq: d.3,
                tim_offset: d.4,
                data_short: d.5[0],
                data_ldpc: d.5[1],
                rts_short: d.5[2],
                en_hwseq: d.5[0] ^ d.5[1],
                tim_en: d.5[2] ^ d.5[0],
            })
    }

    proptest! {
        #[test]
        fn round_trips(d in any_desc(), sz in prop_oneof![Just(40usize), Just(48usize)]) {
            let mut out = [0xaau8; 48];
            d.encode_into(&mut out[..sz]);
            prop_assert_eq!(TxDesc::decode(&out[..sz]), Some(d));
            prop_assert!(out[40..sz].iter().all(|&b| b == 0));
        }

        #[test]
        fn checksum_is_the_xor_of_words(bytes in proptest::collection::vec(any::<u8>(), 48)) {
            let mut d = bytes.clone();
            fill_checksum(&mut d, 16);
            // Re-summing with the checksum in place gives zero.
            let mut z = d.clone();
            z[28] = 0;
            z[29] = 0;
            prop_assert_eq!(checksum(&z, 16), u16::from_le_bytes([d[28], d[29]]));
            prop_assert_eq!(checksum(&d, 16), 0);
        }
    }

    #[test]
    fn transport_descriptors() {
        let h = TxDesc::h2c(32).words();
        assert_eq!(h[0], 32);
        assert_eq!(h[1], 19 << 8);
        let r = TxDesc::rsvd_page(4096, 48, false, false).words();
        assert_eq!(r[0], 4096 | (48 << 16) | (1 << 26) | (1 << 31));
        assert_eq!(r[1], (16 << 8) | (7 << 16));
        assert_eq!(r[3], (1 << 8) | (1 << 10));
        assert_eq!(r[4], 4);
        assert_eq!(r[8], 1 << 15);
    }
}
