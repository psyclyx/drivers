//! Buffer descriptors (Linux `pci.h`: `struct rtw_pci_tx_buffer_desc`,
//! `struct rtw_pci_rx_buffer_desc`, `rtw_pci_tx_write_data()`,
//! `rtw_pci_reset_rx_desc()`, `rtw_pci_dma_check()`).
//!
//! A TX descriptor slot is two 8-byte entries: the first points at the TX
//! packet descriptor (and carries the whole packet's length in 128-byte
//! units, `psb_len`), the second at the frame. Linux pushes the packet
//! descriptor onto the frame's skb, so both point into one buffer; here the
//! packet descriptor lives in the ring's own memory and the second entry
//! points at the caller's [`Segment`](hw::Segment), which the device reads
//! exactly as it reads the pushed skb. Addresses are 32-bit.
//!
//! An RX descriptor is one 8-byte entry: the buffer size and address the
//! host writes, and `total_pkt_size`, where a device with `RX_TAG_EN` writes
//! the RX tag Linux checks (`rtw_pci_dma_check()`).

/// `chip->tx_buf_desc_sz`: two entries.
pub const TX_BD_SIZE: usize = 16;
/// `chip->rx_buf_desc_sz`.
pub const RX_BD_SIZE: usize = 8;
/// `RTK_PCI_TXBD_OWN_OFFSET`: the beacon descriptor's own bit in `psb_len`.
pub const TXBD_OWN: u16 = 1 << 15;
/// `RX_TAG_MAX`.
pub const RX_TAG_MAX: u16 = 8192;

/// `psb_len = (skb->len - 1) / 128 + 1`: a packet of `total` bytes (packet
/// descriptor included) in 128-byte units; 0 bytes is 0 units.
#[inline]
#[must_use]
pub const fn psb_len(total: u32) -> u16 {
    if total == 0 {
        return 0;
    }
    ((total - 1) / 128 + 1) as u16
}

/// One TX descriptor slot.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Default)]
pub struct TxBd {
    /// `buf_desc[0].buf_size`: the packet descriptor's size.
    pub desc_len: u16,
    /// `buf_desc[0].psb_len`: the packet in 128-byte units, [`TXBD_OWN`] on the beacon queue.
    pub psb_len: u16,
    /// `buf_desc[0].dma`: the packet descriptor.
    pub desc_addr: u32,
    /// `buf_desc[1].buf_size`: the frame's length.
    pub frame_len: u16,
    /// `buf_desc[1].dma`: the frame.
    pub frame_addr: u32,
}

impl TxBd {
    /// The 16 bytes Linux writes (`memset` then the five fields).
    #[inline]
    #[must_use]
    #[allow(clippy::many_single_char_names)]
    pub const fn encode(&self) -> [u8; TX_BD_SIZE] {
        let a = self.desc_len.to_le_bytes();
        let p = self.psb_len.to_le_bytes();
        let d = self.desc_addr.to_le_bytes();
        let f = self.frame_len.to_le_bytes();
        let g = self.frame_addr.to_le_bytes();
        [
            a[0], a[1], p[0], p[1], d[0], d[1], d[2], d[3], f[0], f[1], 0, 0, g[0], g[1], g[2],
            g[3],
        ]
    }

    /// Read a slot back (as the device does).
    #[inline]
    #[must_use]
    pub const fn decode(b: &[u8; TX_BD_SIZE]) -> Self {
        Self {
            desc_len: super::le16(b, 0),
            psb_len: super::le16(b, 2),
            desc_addr: super::le32(b, 4),
            frame_len: super::le16(b, 8),
            frame_addr: super::le32(b, 12),
        }
    }
}

/// One RX descriptor.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Default)]
pub struct RxBd {
    /// `buf_size`: the buffer's size.
    pub buf_size: u16,
    /// `total_pkt_size`: zero as the host writes it; the RX tag once the device filled it.
    pub total_pkt_size: u16,
    /// `dma`: the buffer.
    pub addr: u32,
}

impl RxBd {
    /// The 8 bytes.
    #[inline]
    #[must_use]
    pub const fn encode(&self) -> [u8; RX_BD_SIZE] {
        let s = self.buf_size.to_le_bytes();
        let t = self.total_pkt_size.to_le_bytes();
        let a = self.addr.to_le_bytes();
        [s[0], s[1], t[0], t[1], a[0], a[1], a[2], a[3]]
    }

    /// Read a descriptor back.
    #[inline]
    #[must_use]
    pub const fn decode(b: &[u8; RX_BD_SIZE]) -> Self {
        Self {
            buf_size: super::le16(b, 0),
            total_pkt_size: super::le16(b, 2),
            addr: super::le32(b, 4),
        }
    }
}

/// `rtwpci->rx_tag = (rtwpci->rx_tag + 1) % RX_TAG_MAX`.
#[inline]
#[must_use]
pub const fn next_rx_tag(tag: u16) -> u16 {
    (tag + 1) % RX_TAG_MAX
}

#[cfg(test)]
mod tests {
    use super::*;
    use proptest::prelude::*;

    proptest! {
        #[test]
        fn tx_bd_round_trips(desc_len: u16, psb: u16, da: u32, fl: u16, fa: u32) {
            let bd = TxBd { desc_len, psb_len: psb, desc_addr: da, frame_len: fl, frame_addr: fa };
            let b = bd.encode();
            prop_assert_eq!(TxBd::decode(&b), bd);
            prop_assert_eq!(&b[10..12], &[0, 0]);
        }

        #[test]
        fn rx_bd_round_trips(s: u16, t: u16, a: u32) {
            let bd = RxBd { buf_size: s, total_pkt_size: t, addr: a };
            prop_assert_eq!(RxBd::decode(&bd.encode()), bd);
        }

        #[test]
        fn psb_len_is_linux(total in 1u32..0x2_0000) {
            prop_assert_eq!(u32::from(psb_len(total)), (total - 1) / 128 + 1);
            prop_assert!(u32::from(psb_len(total)) * 128 >= total);
        }

        #[test]
        fn rx_tags_wrap(t in 0u16..RX_TAG_MAX) {
            let n = next_rx_tag(t);
            prop_assert!(n < RX_TAG_MAX);
            prop_assert_eq!(n, if t == RX_TAG_MAX - 1 { 0 } else { t + 1 });
        }
    }

    #[test]
    fn layout_matches_linux() {
        let bd = TxBd {
            desc_len: 48,
            psb_len: 3,
            desc_addr: 0x1000_0000,
            frame_len: 300,
            frame_addr: 0x1000_1000,
        };
        assert_eq!(
            bd.encode(),
            [48, 0, 3, 0, 0, 0, 0, 0x10, 0x2c, 1, 0, 0, 0, 0x10, 0, 0x10]
        );
        assert_eq!(psb_len(48 + 300), 3);
    }
}
