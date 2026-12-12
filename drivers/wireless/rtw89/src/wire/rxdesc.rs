//! The RX descriptor at the start of every RX packet (after the PCIe
//! [`RxBdInfo`](super::bd::RxBdInfo) dword): `rtw89_core_query_rxdesc()`
//! (AX: `struct rtw89_rxdesc_short`/`_long`) and
//! `rtw89_core_query_rxdesc_v2()` (BE: `_short_v2`/`_long_v2`).
//!
//! The transport needs three things from it: what kind of packet this is
//! (a frame, a C2H, a release report), its length, and where the payload
//! starts. The radio status fields are decoded too, as plain data for the
//! 802.11 MAC above; interpreting them is not this crate's job.

use hw::ByteSource;

/// `enum rtw89_core_rx_type`: what an RX packet carries.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum RxType {
    /// `RTW89_CORE_RX_TYPE_WIFI`: an 802.11 frame.
    Wifi,
    /// `RTW89_CORE_RX_TYPE_PPDU_STAT`: PHY status of a PPDU.
    PpduStat,
    /// `RTW89_CORE_RX_TYPE_TX_REL_HOST`: release reports (RPQ).
    TxRelHost,
    /// `RTW89_CORE_RX_TYPE_C2H`: a firmware event.
    C2h,
    /// Any other type (`CHAN_INFO`, `BB_SCOPE`, `DFS_REPORT`, `CSI`, ..),
    /// which Linux drops or hands elsewhere.
    Other(u8),
}

impl RxType {
    /// From the `RPKT_TYPE` field.
    #[inline]
    #[must_use]
    pub const fn from_bits(v: u8) -> Self {
        match v {
            0 => Self::Wifi,
            1 => Self::PpduStat,
            7 => Self::TxRelHost,
            10 => Self::C2h,
            o => Self::Other(o),
        }
    }
    /// The `RPKT_TYPE` value.
    #[inline]
    #[must_use]
    pub const fn bits(self) -> u8 {
        match self {
            Self::Wifi => 0,
            Self::PpduStat => 1,
            Self::TxRelHost => 7,
            Self::C2h => 10,
            Self::Other(o) => o,
        }
    }
}

/// Which descriptor layout a chip's RX packets carry.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum RxdFormat {
    /// AX (`rtw89_core_query_rxdesc()`): 16 bytes short, 32 long.
    Ax,
    /// BE (`rtw89_core_query_rxdesc_v2()`): 24 bytes short, 40 long.
    Be,
}

impl RxdFormat {
    /// Bytes of a short descriptor.
    #[inline]
    #[must_use]
    pub const fn short_len(self) -> usize {
        match self {
            Self::Ax => 16,
            Self::Be => 24,
        }
    }
    /// Bytes of a long descriptor.
    #[inline]
    #[must_use]
    pub const fn long_len(self) -> usize {
        match self {
            Self::Ax => 32,
            Self::Be => 40,
        }
    }
}

/// A decoded RX descriptor (`struct rtw89_rx_desc_info`, the parts both
/// generations carry).
#[derive(Debug, Clone, Copy, PartialEq, Eq, Default)]
pub struct RxDesc {
    /// `RPKT_LEN`: payload bytes.
    pub pkt_size: u16,
    /// `RPKT_TYPE`.
    pub pkt_type: u8,
    /// `LONG_RXD`.
    pub long: bool,
    /// `DRV_INFO_SIZE` (8-byte units).
    pub drv_info_size: u8,
    /// `SHIFT` (2-byte units). Read on BE only: Linux's AX decoder never
    /// assigns it, so AX payload offsets ignore it, as here.
    pub shift: u8,
    /// BE `PHY_RPT_SZ` (8-byte units).
    pub phy_rpt_size: u8,
    /// BE `HDR_CNV_SZ` (16-byte units).
    pub hdr_cnv_size: u8,
    /// `MAC_INFO_VLD` (AX) / a PPDU status (BE).
    pub mac_info_valid: bool,
    /// Bytes of the descriptor itself (`rxd_len`).
    pub rxd_len: u16,
    /// Bytes from the descriptor's start to the payload
    /// (`desc_info->offset + rxd_len - data_offset`).
    pub payload_offset: u16,
    /// `CRC32_ERR`.
    pub crc32_err: bool,
    /// `ICV_ERR`.
    pub icv_err: bool,
    /// `HW_DEC`.
    pub hw_dec: bool,
    /// `SW_DEC`.
    pub sw_dec: bool,
    /// `A1_MATCH`.
    pub addr1_match: bool,
    /// `AMPDU`.
    pub ampdu: bool,
    /// `RX_DATARATE`.
    pub data_rate: u16,
    /// `BW`.
    pub bw: u8,
    /// `RX_GI_LTF`.
    pub gi_ltf: u8,
    /// `FREERUN_CNT`.
    pub free_run_cnt: u32,
    /// `MAC_ID` (long AX descriptors and BE).
    pub mac_id: u8,
}

impl RxDesc {
    /// The packet kind.
    #[inline]
    #[must_use]
    pub const fn kind(&self) -> RxType {
        RxType::from_bits(self.pkt_type)
    }

    /// Decode the descriptor at `at` in `src`. `None` if `src` is too short
    /// for the descriptor it announces. `narrow_bw` selects RTL8852C's
    /// 3-bit `BW` field (`AX_RXD_BW_v1_MASK`).
    #[must_use]
    pub fn decode<S: ByteSource + ?Sized>(
        fmt: RxdFormat,
        src: &S,
        at: usize,
        narrow_bw: bool,
    ) -> Option<Self> {
        if src.len() < at + fmt.short_len() {
            return None;
        }
        let w = |i: usize| src.u32_at(at + 4 * i);
        let d0 = w(0);
        let mut d = match fmt {
            RxdFormat::Ax => {
                let (d1, d2, d3) = (w(1), w(2), w(3));
                let long = d0 & (1 << 31) != 0;
                Self {
                    pkt_size: (d0 & 0x3fff) as u16,
                    pkt_type: ((d0 >> 24) & 0xf) as u8,
                    long,
                    drv_info_size: ((d0 >> 28) & 0x7) as u8,
                    mac_info_valid: d0 & (1 << 23) != 0,
                    bw: if narrow_bw {
                        (d1 >> 29) & 7
                    } else {
                        (d1 >> 30) & 3
                    } as u8,
                    data_rate: ((d1 >> 16) & 0x1ff) as u16,
                    gi_ltf: ((d1 >> 25) & 7) as u8,
                    free_run_cnt: d2,
                    icv_err: d3 & (1 << 10) != 0,
                    crc32_err: d3 & (1 << 9) != 0,
                    hw_dec: d3 & (1 << 2) != 0,
                    sw_dec: d3 & (1 << 1) != 0,
                    addr1_match: d3 & 1 != 0,
                    ampdu: d3 & (1 << 3) != 0,
                    rxd_len: if long { 32 } else { 16 },
                    ..Self::default()
                }
            }
            RxdFormat::Be => {
                let (d2, d3, d4, d5) = (w(2), w(3), w(4), w(5));
                let long = d0 & (1 << 31) != 0;
                let pkt_type = ((d0 >> 24) & 0x3f) as u8;
                Self {
                    pkt_size: (d0 & 0x3fff) as u16,
                    shift: ((d0 >> 14) & 3) as u8,
                    drv_info_size: ((d0 >> 18) & 3) as u8,
                    hdr_cnv_size: ((d0 >> 20) & 3) as u8,
                    phy_rpt_size: ((d0 >> 22) & 3) as u8,
                    pkt_type,
                    long,
                    mac_info_valid: pkt_type == RxType::PpduStat.bits(),
                    mac_id: ((d2 >> 16) & 0xff) as u8,
                    icv_err: d3 & (1 << 10) != 0,
                    crc32_err: d3 & (1 << 9) != 0,
                    hw_dec: d3 & (1 << 2) != 0,
                    sw_dec: d3 & (1 << 1) != 0,
                    addr1_match: d3 & 1 != 0,
                    ampdu: d3 & (1 << 3) != 0,
                    bw: ((d4 >> 29) & 7) as u8,
                    data_rate: ((d4 >> 16) & 0x1ff) as u16,
                    gi_ltf: ((d4 >> 25) & 7) as u8,
                    free_run_cnt: d5,
                    rxd_len: if long { 40 } else { 24 },
                    ..Self::default()
                }
            }
        };
        if d.long && src.len() < at + usize::from(d.rxd_len) {
            return None;
        }
        if d.long && fmt == RxdFormat::Ax {
            d.mac_id = ((w(5) >> 16) & 0xff) as u8;
        }
        d.payload_offset = d.rxd_len + d.extra_len();
        Some(d)
    }

    /// The bytes between the descriptor's start and its end that are not
    /// descriptor: shift, driver info, PHY report and header conversion
    /// (`desc_info->offset - data_offset`).
    #[inline]
    #[must_use]
    pub const fn extra_len(&self) -> u16 {
        (self.shift as u16) * 2
            + (self.drv_info_size as u16) * 8
            + (self.phy_rpt_size as u16) * 8
            + (self.hdr_cnv_size as u16) * 16
    }

    /// Encode the fields the transport reads (what the device writes);
    /// `long` and the length are honoured. For models and tests.
    #[must_use]
    pub fn encode(&self, fmt: RxdFormat) -> [u8; 40] {
        let mut out = [0u8; 40];
        let d0 = match fmt {
            RxdFormat::Ax => {
                u32::from(self.pkt_size & 0x3fff)
                    | (u32::from(self.pkt_type & 0xf) << 24)
                    | (u32::from(self.drv_info_size & 7) << 28)
                    | (u32::from(self.long) << 31)
                    | (u32::from(self.mac_info_valid) << 23)
            }
            RxdFormat::Be => {
                u32::from(self.pkt_size & 0x3fff)
                    | (u32::from(self.shift & 3) << 14)
                    | (u32::from(self.drv_info_size & 3) << 18)
                    | (u32::from(self.hdr_cnv_size & 3) << 20)
                    | (u32::from(self.phy_rpt_size & 3) << 22)
                    | (u32::from(self.pkt_type & 0x3f) << 24)
                    | (u32::from(self.long) << 31)
            }
        };
        out[0..4].copy_from_slice(&d0.to_le_bytes());
        let d3 = u32::from(self.addr1_match)
            | (u32::from(self.sw_dec) << 1)
            | (u32::from(self.hw_dec) << 2)
            | (u32::from(self.ampdu) << 3)
            | (u32::from(self.crc32_err) << 9)
            | (u32::from(self.icv_err) << 10);
        out[12..16].copy_from_slice(&d3.to_le_bytes());
        out
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use proptest::prelude::*;

    proptest! {
        #[test]
        fn ax_round_trips(size in 0u16..0x4000, ty in 0u8..16, long: bool, drv in 0u8..8, crc: bool) {
            let d = RxDesc { pkt_size: size, pkt_type: ty, long, drv_info_size: drv, crc32_err: crc, ..RxDesc::default() };
            let b = d.encode(RxdFormat::Ax);
            let got = RxDesc::decode(RxdFormat::Ax, &b[..], 0, false).unwrap();
            prop_assert_eq!((got.pkt_size, got.pkt_type, got.long, got.drv_info_size, got.crc32_err), (size, ty, long, drv, crc));
            prop_assert_eq!(got.payload_offset, if long { 32 } else { 16 } + u16::from(drv) * 8);
        }

        #[test]
        fn be_round_trips(size in 0u16..0x4000, ty in 0u8..64, long: bool, shift in 0u8..4, drv in 0u8..4, phy in 0u8..4, cnv in 0u8..4) {
            let d = RxDesc { pkt_size: size, pkt_type: ty, long, shift, drv_info_size: drv, phy_rpt_size: phy, hdr_cnv_size: cnv, ..RxDesc::default() };
            let b = d.encode(RxdFormat::Be);
            let got = RxDesc::decode(RxdFormat::Be, &b[..], 0, false).unwrap();
            prop_assert_eq!((got.pkt_size, got.pkt_type, got.long), (size, ty, long));
            let extra = u16::from(shift) * 2 + u16::from(drv) * 8 + u16::from(phy) * 8 + u16::from(cnv) * 16;
            prop_assert_eq!(got.payload_offset, if long { 40 } else { 24 } + extra);
        }

        #[test]
        fn decode_never_reads_past_the_source(bytes in proptest::collection::vec(any::<u8>(), 0..48), at in 0usize..48) {
            for fmt in [RxdFormat::Ax, RxdFormat::Be] {
                if let Some(d) = RxDesc::decode(fmt, &bytes[..], at, true) {
                    prop_assert!(at + usize::from(d.rxd_len) <= bytes.len());
                }
            }
        }
    }

    #[test]
    fn kinds() {
        assert_eq!(RxType::from_bits(10), RxType::C2h);
        assert_eq!(RxType::from_bits(7), RxType::TxRelHost);
        assert_eq!(RxType::Other(3).bits(), 3);
    }
}
