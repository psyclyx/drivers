//! The RX packet descriptor (Linux `rx.h` `struct rtw_rx_desc`,
//! `rtw_rx_query_rx_desc()`, the offsets of `rtw_pci_rx_napi()`).
//!
//! Every RX buffer starts with `chip->rx_pkt_desc_sz` (24) bytes of
//! descriptor, then `drv_info_sz` bytes of PHY status, `shift` bytes of
//! padding, and the packet. A C2H event travels the same way with `W2_C2H`
//! set. [`RxDesc::decode`] reads the fields; [`RxDesc::check`] applies
//! Linux's validity rules and computes where the packet starts.

use super::{bits, le32};

/// `chip->rx_pkt_desc_sz` on every rtw88 chip.
pub const RX_DESC_SIZE: usize = 24;
/// `PHY_STATUS_SIZE`: `drv_info_sz` is this or 0 (in 8-byte units).
pub const PHY_STATUS_SIZE: u8 = 4;
/// `DESC_RATE_MAX`.
pub const DESC_RATE_MAX: u8 = 0x54;
/// `IEEE80211_MAX_MPDU_LEN_VHT_11454`.
pub const MAX_MPDU_LEN: u16 = 11454;
/// `FCS_LEN`.
pub const FCS_LEN: u16 = 4;
/// `RTK_PCI_RX_BUF_SIZE`: Linux's RX buffer (11K + the descriptor).
pub const RX_BUF_SIZE: u16 = 11454 + 24;

/// The fields of one RX descriptor.
#[allow(clippy::struct_excessive_bools)]
#[derive(Debug, Clone, Copy, PartialEq, Eq, Default)]
pub struct RxDesc {
    /// `W0_PKT_LEN` (13:0).
    pub pkt_len: u16,
    /// `W0_CRC32`.
    pub crc_err: bool,
    /// `W0_ICV_ERR`.
    pub icv_err: bool,
    /// `W0_DRV_INFO_SIZE` (19:16), in 8-byte units.
    pub drv_info_sz: u8,
    /// `W0_ENC_TYPE` (22:20).
    pub enc_type: u8,
    /// `W0_SHIFT` (25:24).
    pub shift: u8,
    /// `W0_PHYST`.
    pub phy_status: bool,
    /// `W0_SWDEC`.
    pub swdec: bool,
    /// `W1_MACID` (6:0).
    pub mac_id: u8,
    /// `W2_C2H`: a firmware event, not a frame.
    pub c2h: bool,
    /// `W2_PPDU_CNT` (30:29).
    pub ppdu_cnt: u8,
    /// `W3_RX_RATE` (6:0).
    pub rate: u8,
    /// `W4_BW` (5:4).
    pub bw: u8,
    /// `W5_TSFL`.
    pub tsf_low: u32,
}

/// Where a valid packet is (`rtw_pci_rx_napi()`'s `pkt_offset` and `new_len`).
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct RxPacket {
    /// Bytes from the buffer's start to the packet (`pkt_desc_sz +
    /// drv_info_sz + shift`); for a C2H, to the event's id byte.
    pub offset: u16,
    /// The packet's length (`pkt_len`).
    pub len: u16,
    /// A firmware event.
    pub c2h: bool,
    /// `!swdec && enc_type != RX_DESC_ENC_NONE`.
    pub decrypted: bool,
}

/// Why a descriptor is dropped.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum RxDrop {
    /// `rtw_rx_query_rx_desc()` returned `-EINVAL` (rate, driver info or length out of range).
    Invalid,
    /// `new_len > RTK_PCI_RX_BUF_SIZE` ("oversized RX packet").
    Oversized,
}

impl RxDesc {
    /// Decode the first [`RX_DESC_SIZE`] bytes; `None` if `b` is shorter.
    #[must_use]
    pub const fn decode(b: &[u8]) -> Option<Self> {
        if b.len() < RX_DESC_SIZE {
            return None;
        }
        let w0 = le32(b, 0);
        Some(Self {
            pkt_len: bits(w0, 13, 0) as u16,
            crc_err: bits(w0, 14, 14) != 0,
            icv_err: bits(w0, 15, 15) != 0,
            drv_info_sz: bits(w0, 19, 16) as u8,
            enc_type: bits(w0, 22, 20) as u8,
            shift: bits(w0, 25, 24) as u8,
            phy_status: bits(w0, 26, 26) != 0,
            swdec: bits(w0, 27, 27) != 0,
            mac_id: bits(le32(b, 4), 6, 0) as u8,
            c2h: bits(le32(b, 8), 28, 28) != 0,
            ppdu_cnt: bits(le32(b, 8), 30, 29) as u8,
            rate: bits(le32(b, 12), 6, 0) as u8,
            bw: bits(le32(b, 16), 5, 4) as u8,
            tsf_low: le32(b, 20),
        })
    }

    /// The descriptor's bytes (for a model or a test).
    #[must_use]
    pub const fn encode(&self) -> [u8; RX_DESC_SIZE] {
        let w = [
            (self.pkt_len as u32 & 0x3fff)
                | (self.crc_err as u32) << 14
                | (self.icv_err as u32) << 15
                | (self.drv_info_sz as u32 & 0xf) << 16
                | (self.enc_type as u32 & 0x7) << 20
                | (self.shift as u32 & 0x3) << 24
                | (self.phy_status as u32) << 26
                | (self.swdec as u32) << 27,
            self.mac_id as u32 & 0x7f,
            (self.c2h as u32) << 28 | (self.ppdu_cnt as u32 & 0x3) << 29,
            self.rate as u32 & 0x7f,
            (self.bw as u32 & 0x3) << 4,
            self.tsf_low,
        ];
        let mut out = [0u8; RX_DESC_SIZE];
        let mut i = 0;
        while i < 6 {
            let b = w[i].to_le_bytes();
            out[4 * i] = b[0];
            out[4 * i + 1] = b[1];
            out[4 * i + 2] = b[2];
            out[4 * i + 3] = b[3];
            i += 1;
        }
        out
    }

    /// `rtw_rx_query_rx_desc()`'s checks and `rtw_pci_rx_napi()`'s offsets
    /// for a buffer of `buf_size` bytes (Linux: [`RX_BUF_SIZE`]).
    pub const fn check(&self, buf_size: u16) -> Result<RxPacket, RxDrop> {
        if self.rate >= DESC_RATE_MAX
            || (self.drv_info_sz != 0 && self.drv_info_sz != PHY_STATUS_SIZE)
            || (self.phy_status && self.drv_info_sz == 0)
            || self.pkt_len > MAX_MPDU_LEN
            || (!self.c2h && self.pkt_len <= FCS_LEN)
        {
            return Err(RxDrop::Invalid);
        }
        let offset = RX_DESC_SIZE as u16 + self.drv_info_sz as u16 * 8 + self.shift as u16;
        if self.pkt_len as u32 + offset as u32 > buf_size as u32 {
            return Err(RxDrop::Oversized);
        }
        Ok(RxPacket {
            offset,
            len: self.pkt_len,
            c2h: self.c2h,
            decrypted: !self.swdec && self.enc_type != 0,
        })
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use proptest::prelude::*;

    proptest! {
        #[test]
        fn decode_inverts_encode(
            pkt_len in 0u16..0x4000, flags: [bool; 5], drv in 0u8..16, enc in 0u8..8,
            shift in 0u8..4, mac in 0u8..128, ppdu in 0u8..4, rate in 0u8..128, bw in 0u8..4, tsf: u32,
        ) {
            let d = RxDesc {
                pkt_len, crc_err: flags[0], icv_err: flags[1], drv_info_sz: drv, enc_type: enc,
                shift, phy_status: flags[2], swdec: flags[3], mac_id: mac, c2h: flags[4],
                ppdu_cnt: ppdu, rate, bw, tsf_low: tsf,
            };
            prop_assert_eq!(RxDesc::decode(&d.encode()), Some(d));
        }

        #[test]
        fn decode_is_total(bytes in proptest::collection::vec(any::<u8>(), 0..40), size in 0u16..0x3000) {
            if let Some(d) = RxDesc::decode(&bytes) {
                if let Ok(p) = d.check(size) {
                    // A valid packet lies inside the buffer.
                    prop_assert!(u32::from(p.offset) + u32::from(p.len) <= u32::from(size));
                    prop_assert!(p.offset >= RX_DESC_SIZE as u16);
                }
            } else {
                prop_assert!(bytes.len() < RX_DESC_SIZE);
            }
        }
    }

    #[test]
    fn linux_rules() {
        let ok = RxDesc {
            pkt_len: 100,
            drv_info_sz: 4,
            phy_status: true,
            shift: 2,
            ..RxDesc::default()
        };
        assert_eq!(ok.check(RX_BUF_SIZE).map(|p| p.offset), Ok(24 + 32 + 2));
        assert_eq!(
            RxDesc {
                drv_info_sz: 3,
                ..ok
            }
            .check(RX_BUF_SIZE),
            Err(RxDrop::Invalid)
        );
        assert_eq!(
            RxDesc {
                drv_info_sz: 0,
                ..ok
            }
            .check(RX_BUF_SIZE),
            Err(RxDrop::Invalid)
        );
        assert_eq!(
            RxDesc { pkt_len: 4, ..ok }.check(RX_BUF_SIZE),
            Err(RxDrop::Invalid)
        );
        assert!(
            RxDesc {
                pkt_len: 4,
                c2h: true,
                ..ok
            }
            .check(RX_BUF_SIZE)
            .is_ok()
        );
        assert_eq!(
            RxDesc { rate: 0x54, ..ok }.check(RX_BUF_SIZE),
            Err(RxDrop::Invalid)
        );
        assert_eq!(
            RxDesc {
                pkt_len: 11454,
                ..ok
            }
            .check(RX_BUF_SIZE),
            Err(RxDrop::Oversized)
        );
    }
}
