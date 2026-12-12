//! TX descriptors (Linux `txrx.h`, `core.c`): the WD body the 802.11 MAC
//! writes in front of a data frame (`rtw89_core_fill_txdesc()`,
//! `rtw89_core_fill_txdesc_v1()`), and the descriptor the FWCMD channel
//! puts in front of every H2C and firmware download packet
//! (`.fill_txdesc_fwcmd`: the v0 WD body, or `rtw89_core_fill_txdesc_fwcmd_v1/_v2()`
//! which reuse the RX descriptor's first dword).
//!
//! The transport never decides a data frame's queue, MAC id or rate: the
//! caller encodes a [`TxDesc`] (or its own bytes) and the TX ring copies
//! the body into the WD page. The FWCMD descriptor is the transport's own.

/// Which WD body layout a chip uses (`txwd_body_size`).
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum TxwdFormat {
    /// `struct rtw89_txwd_body` (24 bytes): RTL8852A, RTL8852B, RTL8851B.
    V0,
    /// `struct rtw89_txwd_body_v1` (32 bytes): RTL8852C.
    V1,
    /// `struct rtw89_txwd_body_v2` (32 bytes): RTL8922A. Encoding it is
    /// the MAC's; the transport only needs its length.
    V2,
}

impl TxwdFormat {
    /// Bytes of the body.
    #[inline]
    #[must_use]
    pub const fn body_size(self) -> usize {
        match self {
            Self::V0 => 24,
            Self::V1 | Self::V2 => 32,
        }
    }
}

/// Which descriptor precedes an H2C on the FWCMD channel (`h2c_desc_size`).
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum FwcmdFormat {
    /// A v0 WD body (24 bytes, `rtw89_core_fill_txdesc()` with
    /// `ch_dma = RTW89_DMA_H2C`, `wd_page = 0`).
    TxwdBody,
    /// `struct rtw89_rxdesc_short` (16 bytes): `RPKT_LEN` + `RPKT_TYPE`.
    RxdShort,
    /// `struct rtw89_rxdesc_short_v2` (24 bytes): the BE masks.
    RxdShortV2,
}

/// `RTW89_DMA_H2C`: the FWCMD channel's `CHANNEL_DMA` value.
pub const DMA_H2C: u8 = 12;
/// `RTW89_CORE_RX_TYPE_H2C`.
pub const RPKT_TYPE_H2C: u8 = 13;
/// `RTW89_CORE_RX_TYPE_FWDL`.
pub const RPKT_TYPE_FWDL: u8 = 14;

impl FwcmdFormat {
    /// Bytes of the descriptor.
    #[inline]
    #[must_use]
    pub const fn size(self) -> usize {
        match self {
            Self::TxwdBody | Self::RxdShortV2 => 24,
            Self::RxdShort => 16,
        }
    }

    /// The descriptor for a FWCMD packet of `pkt_size` bytes (the H2C
    /// header and payload, or a firmware download part), `fwdl` for a
    /// download packet. Returns the bytes (the first [`size`](Self::size)
    /// are meaningful).
    #[must_use]
    pub const fn encode(self, pkt_size: u16, fwdl: bool) -> [u8; 24] {
        let mut out = [0u8; 24];
        match self {
            Self::TxwdBody => {
                // linux: rtw89_build_txwd_body0(): CHANNEL_DMA | FW_DL; body2: TXPKT_SIZE
                let d0 = ((DMA_H2C as u32) << 16) | if fwdl { 1 << 20 } else { 0 };
                let d2 = pkt_size as u32 & 0x3fff;
                let a = d0.to_le_bytes();
                let c = d2.to_le_bytes();
                out[0] = a[0];
                out[1] = a[1];
                out[2] = a[2];
                out[3] = a[3];
                out[8] = c[0];
                out[9] = c[1];
                out[10] = c[2];
                out[11] = c[3];
            }
            Self::RxdShort | Self::RxdShortV2 => {
                // linux: rtw89_build_txwd_fwcmd0_v1()/_v2(): RPKT_LEN | RPKT_TYPE
                let ty = if fwdl { RPKT_TYPE_FWDL } else { RPKT_TYPE_H2C } as u32;
                let d0 = (pkt_size as u32 & 0x3fff) | (ty << 24);
                let a = d0.to_le_bytes();
                out[0] = a[0];
                out[1] = a[1];
                out[2] = a[2];
                out[3] = a[3];
            }
        }
        out
    }

    /// What a FWCMD descriptor says (what the device decodes): the packet
    /// size and whether it is a download packet.
    #[must_use]
    pub fn decode(self, b: &[u8]) -> (u16, bool) {
        let d0 = u32::from_le_bytes([b[0], b[1], b[2], b[3]]);
        match self {
            Self::TxwdBody => {
                let d2 = u32::from_le_bytes([b[8], b[9], b[10], b[11]]);
                ((d2 & 0x3fff) as u16, d0 & (1 << 20) != 0)
            }
            Self::RxdShort | Self::RxdShortV2 => (
                (d0 & 0x3fff) as u16,
                ((d0 >> 24) & 0x3f) as u8 == RPKT_TYPE_FWDL,
            ),
        }
    }
}

/// The fields of a data frame's WD body that `rtw89_core_fill_txdesc()`
/// (v0) and `rtw89_core_fill_txdesc_v1()` (v1) write. The 802.11 MAC
/// chooses every one of them.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Default)]
pub struct TxDesc {
    /// `WP_OFFSET` (8-byte units of WP info offset; Linux sets 0 for data).
    pub wp_offset: u8,
    /// `CHANNEL_DMA`: the TX channel.
    pub ch_dma: u8,
    /// `HDR_LLC_LEN` (in 2-byte units).
    pub hdr_llc_len: u8,
    /// `WD_PAGE`: set for data channels.
    pub wd_page: bool,
    /// `HW_SSN_SEL`.
    pub hw_ssn_sel: u8,
    /// `HW_SSN_MODE`.
    pub hw_seq_mode: u8,
    /// `QSEL`.
    pub qsel: u8,
    /// `MACID`.
    pub mac_id: u8,
    /// `TID_INDICATE`.
    pub tid_indicate: bool,
    /// `TXPKT_SIZE`: the frame length.
    pub pkt_size: u16,
    /// `SW_SEQ`.
    pub seq: u16,
    /// `AGG_EN`.
    pub agg_en: bool,
    /// `BK`.
    pub bk: bool,
    /// v1 `ADDR_INFO_NUM` (the transport fills it from the address info).
    pub addr_info_nr: u8,
    /// v1 dword 7: `USE_RATE`, `DATA_BW`, `GI_LTF`, `DATA_RATE`, as one raw dword.
    pub dword7: u32,
}

impl TxDesc {
    /// The v0 body (24 bytes).
    #[must_use]
    pub fn encode_v0(&self) -> [u8; 24] {
        let d0 = (u32::from(self.wp_offset) << 24)
            | (u32::from(self.ch_dma & 0xf) << 16)
            | (u32::from(self.hdr_llc_len & 0x1f) << 11)
            | (u32::from(self.wd_page) << 7)
            | (u32::from(self.hw_ssn_sel & 3) << 2)
            | u32::from(self.hw_seq_mode & 3);
        let mut out = [0u8; 24];
        out[0..4].copy_from_slice(&d0.to_le_bytes());
        out[8..12].copy_from_slice(&self.dword2().to_le_bytes());
        out[12..16].copy_from_slice(&self.dword3().to_le_bytes());
        out
    }

    /// The v1 body (32 bytes).
    #[must_use]
    pub fn encode_v1(&self) -> [u8; 32] {
        let d0 = (u32::from(self.wp_offset & 0x1f) << 24)
            | (u32::from(self.ch_dma & 0xf) << 16)
            | (u32::from(self.hdr_llc_len & 0x1f) << 11)
            | (u32::from(self.wd_page) << 7);
        let d1 = u32::from(self.addr_info_nr & 0x3f) << 26;
        let mut out = [0u8; 32];
        out[0..4].copy_from_slice(&d0.to_le_bytes());
        out[4..8].copy_from_slice(&d1.to_le_bytes());
        out[8..12].copy_from_slice(&self.dword2().to_le_bytes());
        out[12..16].copy_from_slice(&self.dword3().to_le_bytes());
        out[28..32].copy_from_slice(&self.dword7.to_le_bytes());
        out
    }

    fn dword2(&self) -> u32 {
        (u32::from(self.tid_indicate) << 23)
            | (u32::from(self.qsel & 0x3f) << 17)
            | u32::from(self.pkt_size & 0x3fff)
            | (u32::from(self.mac_id & 0x7f) << 24)
    }

    fn dword3(&self) -> u32 {
        u32::from(self.seq & 0xfff) | (u32::from(self.agg_en) << 12) | (u32::from(self.bk) << 13)
    }

    /// Decode the fields a v0 or v1 body carries (what the device reads).
    #[must_use]
    pub fn decode(fmt: TxwdFormat, b: &[u8]) -> Self {
        let w = |i: usize| u32::from_le_bytes([b[4 * i], b[4 * i + 1], b[4 * i + 2], b[4 * i + 3]]);
        let (d0, d2, d3) = (w(0), w(2), w(3));
        let v1 = !matches!(fmt, TxwdFormat::V0);
        Self {
            wp_offset: if v1 { (d0 >> 24) & 0x1f } else { d0 >> 24 } as u8,
            ch_dma: ((d0 >> 16) & 0xf) as u8,
            hdr_llc_len: ((d0 >> 11) & 0x1f) as u8,
            wd_page: d0 & (1 << 7) != 0,
            hw_ssn_sel: if v1 { 0 } else { ((d0 >> 2) & 3) as u8 },
            hw_seq_mode: if v1 { 0 } else { (d0 & 3) as u8 },
            qsel: ((d2 >> 17) & 0x3f) as u8,
            mac_id: ((d2 >> 24) & 0x7f) as u8,
            tid_indicate: d2 & (1 << 23) != 0,
            pkt_size: (d2 & 0x3fff) as u16,
            seq: (d3 & 0xfff) as u16,
            agg_en: d3 & (1 << 12) != 0,
            bk: d3 & (1 << 13) != 0,
            addr_info_nr: if v1 { ((w(1) >> 26) & 0x3f) as u8 } else { 0 },
            dword7: if v1 { w(7) } else { 0 },
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use proptest::prelude::*;

    #[test]
    fn fwcmd_descriptors_match_linux() {
        // v0: CHANNEL_DMA=12 (bits 19:16), FW_DL bit 20, TXPKT_SIZE in dword 2.
        let d = FwcmdFormat::TxwdBody.encode(0x30, true);
        assert_eq!(d[0..4], [0, 0, 0x1c, 0]);
        assert_eq!(d[8..10], [0x30, 0]);
        assert_eq!(FwcmdFormat::TxwdBody.decode(&d), (0x30, true));
        // v1: RPKT_LEN | RPKT_TYPE(H2C=13) << 24.
        let d = FwcmdFormat::RxdShort.encode(0x30, false);
        assert_eq!(d[0..4], [0x30, 0, 0, 13]);
        assert_eq!(FwcmdFormat::RxdShort.size(), 16);
        assert_eq!(FwcmdFormat::RxdShortV2.size(), 24);
        assert_eq!(
            FwcmdFormat::RxdShortV2.decode(&FwcmdFormat::RxdShortV2.encode(7, true)),
            (7, true)
        );
    }

    proptest! {
        #[test]
        fn data_body_round_trips(
            ch in 0u8..13, qsel in 0u8..0x40, mac in 0u8..0x80, size in 0u16..0x4000,
            seq in 0u16..0x1000, agg: bool, bk: bool, tid: bool, llc in 0u8..32,
        ) {
            let d = TxDesc {
                ch_dma: ch, qsel, mac_id: mac, pkt_size: size, seq, agg_en: agg, bk,
                tid_indicate: tid, hdr_llc_len: llc, wd_page: true, ..TxDesc::default()
            };
            prop_assert_eq!(TxDesc::decode(TxwdFormat::V0, &d.encode_v0()), d);
            let v1 = TxDesc { addr_info_nr: 3, dword7: 0x8001_0000, ..d };
            prop_assert_eq!(TxDesc::decode(TxwdFormat::V1, &v1.encode_v1()), v1);
        }
    }
}
