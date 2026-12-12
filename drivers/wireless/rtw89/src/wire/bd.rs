//! The PCIe buffer descriptors and the structures they point at (Linux
//! `pci.h`): `rtw89_pci_tx_bd_32`, `rtw89_pci_rx_bd_32`,
//! `rtw89_pci_rxbd_info`, `rtw89_pci_tx_wp_info`, `rtw89_pci_tx_addr_info_32`
//! (and `_v1`), and the release report formats `rtw89_pci_rpp_fmt` (and `_v1`).
//!
//! All little-endian, all fixed size; encoders return byte arrays, decoders
//! take byte arrays. Nothing here touches memory or registers.

use hw::BusAddr;

/// Bytes of one TX buffer descriptor (`struct rtw89_pci_tx_bd_32`).
pub const TX_BD_SIZE: usize = 8;
/// Bytes of one RX buffer descriptor (`struct rtw89_pci_rx_bd_32`).
pub const RX_BD_SIZE: usize = 8;
/// Bytes of the RX buffer's leading info dword (`struct rtw89_pci_rxbd_info`).
pub const RXBD_INFO_SIZE: usize = 4;
/// Bytes of the WD page's WP info (`struct rtw89_pci_tx_wp_info`).
pub const WP_INFO_SIZE: usize = 8;
/// Bytes of one address info entry (`struct rtw89_pci_tx_addr_info_32`).
pub const ADDR_INFO_SIZE: usize = 8;
/// Bytes of one v1 address info entry (`struct rtw89_pci_tx_addr_info_32_v1`).
pub const ADDR_INFO_V1_SIZE: usize = 6;
/// `RTW89_TXADDR_INFO_NR_V1`: v1 entries per WD page at most.
pub const ADDR_INFO_V1_MAX: usize = 10;
/// `TXADDR_INFO_LENTHG_V1_MAX`: bytes one v1 entry describes at most
/// (`ALIGN_DOWN(BIT(11) - 1, 4)`).
pub const ADDR_INFO_V1_LEN_MAX: u32 = 2044;

/// `RTW89_PCI_TXBD_OPT_LS`.
pub const TXBD_OPT_LS: u16 = 1 << 14;
/// `RTW89_PCI_TXBD_OPT_DMA_HI` / `RTW89_PCI_RXBD_OPT_DMA_HI` shift (bits 13:6).
pub const OPT_DMA_HI_SHIFT: u32 = 6;
/// `RTW89_PCI_TXWP_VALID`.
pub const TXWP_VALID: u16 = 1 << 15;
/// `RTW89_PCI_ADDR_MSDU_LS`.
pub const ADDR_MSDU_LS: u16 = 1 << 15;
/// `RTW89_PCI_ADDR_LS`.
pub const ADDR_LS: u16 = 1 << 14;

/// Bits 39:32 of a bus address in the 8-bit `DMA_HI` field (bits 13:6 of
/// an `opt` word). Linux `le16_encode_bits(upper_32_bits(dma), ..)` keeps
/// the low eight bits of the upper half: the device addresses 40 bits.
#[inline]
#[must_use]
pub const fn dma_hi(addr: u64) -> u16 {
    (((addr >> 32) & 0xff) as u16) << OPT_DMA_HI_SHIFT
}

#[inline]
const fn addr_from(lo: u32, opt: u16) -> u64 {
    ((((opt >> OPT_DMA_HI_SHIFT) & 0xff) as u64) << 32) | lo as u64
}

#[inline]
fn le16(b: &[u8], at: usize) -> u16 {
    u16::from_le_bytes([b[at], b[at + 1]])
}

#[inline]
fn le32(b: &[u8], at: usize) -> u32 {
    u32::from_le_bytes([b[at], b[at + 1], b[at + 2], b[at + 3]])
}

/// A TX buffer descriptor: one buffer the device reads. For a data channel
/// it points at a WD page; for the FWCMD channel at the H2C buffer
/// (`rtw89_pci_txbd_submit()`, `rtw89_pci_fwcmd_submit()`).
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct TxBd {
    /// Bytes to read.
    pub len: u16,
    /// `LS`: the last (Linux: only) buffer of the packet.
    pub ls: bool,
    /// Bus address (40 bits are kept).
    pub addr: u64,
}

impl TxBd {
    /// The descriptor bytes.
    #[inline]
    #[must_use]
    pub const fn encode(&self) -> [u8; TX_BD_SIZE] {
        let opt = if self.ls { TXBD_OPT_LS } else { 0 } | dma_hi(self.addr);
        let l = self.len.to_le_bytes();
        let o = opt.to_le_bytes();
        let d = (self.addr as u32).to_le_bytes();
        [l[0], l[1], o[0], o[1], d[0], d[1], d[2], d[3]]
    }

    /// Decode descriptor bytes (what the device does).
    #[inline]
    #[must_use]
    pub fn decode(b: &[u8; TX_BD_SIZE]) -> Self {
        let opt = le16(b, 2);
        Self {
            len: le16(b, 0),
            ls: opt & TXBD_OPT_LS != 0,
            addr: addr_from(le32(b, 4), opt),
        }
    }
}

/// An RX buffer descriptor: one buffer of `buf_size` bytes the device may
/// fill (`rtw89_pci_init_rx_bd()`).
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct RxBd {
    /// Bytes the buffer holds.
    pub buf_size: u16,
    /// Bus address (40 bits are kept).
    pub addr: u64,
}

impl RxBd {
    /// The descriptor bytes.
    #[inline]
    #[must_use]
    pub const fn encode(&self) -> [u8; RX_BD_SIZE] {
        let l = self.buf_size.to_le_bytes();
        let o = dma_hi(self.addr).to_le_bytes();
        let d = (self.addr as u32).to_le_bytes();
        [l[0], l[1], o[0], o[1], d[0], d[1], d[2], d[3]]
    }

    /// Decode descriptor bytes.
    #[inline]
    #[must_use]
    pub fn decode(b: &[u8; RX_BD_SIZE]) -> Self {
        Self {
            buf_size: le16(b, 0),
            addr: addr_from(le32(b, 4), le16(b, 2)),
        }
    }
}

/// The dword the device writes at the start of every RX buffer
/// (`rtw89_pci_rxbd_info_update()`).
#[derive(Debug, Clone, Copy, PartialEq, Eq, Default)]
pub struct RxBdInfo {
    /// `RTW89_PCI_RXBD_FS`: first segment of a packet.
    pub fs: bool,
    /// `RTW89_PCI_RXBD_LS`: last segment.
    pub ls: bool,
    /// `RTW89_PCI_RXBD_WRITE_SIZE`: bytes written, this dword included.
    pub len: u16,
    /// `RTW89_PCI_RXBD_TAG`: the 13-bit sequence tag (checked on chips
    /// with `check_rx_tag`).
    pub tag: u16,
}

/// `RTW89_RX_TAG_MAX`.
pub const RX_TAG_MAX: u16 = 0x1fff;

impl RxBdInfo {
    /// Decode the leading dword.
    #[inline]
    #[must_use]
    pub const fn decode(w: u32) -> Self {
        Self {
            fs: w & (1 << 15) != 0,
            ls: w & (1 << 14) != 0,
            len: (w & 0x3fff) as u16,
            tag: ((w >> 16) & 0x1fff) as u16,
        }
    }

    /// Encode (what the device writes).
    #[inline]
    #[must_use]
    pub const fn encode(&self) -> u32 {
        (if self.fs { 1 << 15 } else { 0 })
            | (if self.ls { 1 << 14 } else { 0 })
            | (self.len as u32 & 0x3fff)
            | ((self.tag as u32 & 0x1fff) << 16)
    }
}

/// The tag the next RX buffer must carry after one tagged `last`
/// (`rtw89_pci_sync_skb_for_device_and_validate_rx_info()`: `target_rx_tag
/// = rx_info->tag + 1`, a 13-bit field), given the "valid range is 1 ~
/// 0x1FFF" rule of `rtw89_pci_validate_rx_tag()` (a stored 0 means 1).
#[inline]
#[must_use]
pub const fn next_rx_tag(last: u16) -> u16 {
    let t = (last.wrapping_add(1)) & RX_TAG_MAX;
    if t == 0 { 1 } else { t }
}

/// The WD page's WP info: the page's sequence number, valid
/// (`rtw89_pci_txwd_submit()`).
#[inline]
#[must_use]
pub const fn wp_info(seq: u16) -> [u8; WP_INFO_SIZE] {
    let s = (seq | TXWP_VALID).to_le_bytes();
    [s[0], s[1], 0, 0, 0, 0, 0, 0]
}

/// The sequence number in WP info bytes, if marked valid.
#[inline]
#[must_use]
pub fn wp_info_seq(b: &[u8; WP_INFO_SIZE]) -> Option<u16> {
    let s = le16(b, 0);
    (s & TXWP_VALID != 0).then_some(s & !TXWP_VALID)
}

/// One address info entry describing the whole frame
/// (`rtw89_pci_fill_txaddr_info()`: `MSDU_LS`, one entry).
#[inline]
#[must_use]
pub const fn addr_info(len: u16, addr: BusAddr) -> [u8; ADDR_INFO_SIZE] {
    let opt = ADDR_MSDU_LS | 1 | dma_hi(addr.0);
    let l = len.to_le_bytes();
    let o = opt.to_le_bytes();
    let d = (addr.0 as u32).to_le_bytes();
    [l[0], l[1], o[0], o[1], d[0], d[1], d[2], d[3]]
}

/// A decoded address info entry (either format).
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct AddrInfo {
    /// Bytes.
    pub len: u16,
    /// Last entry of the MSDU.
    pub ls: bool,
    /// Bus address.
    pub addr: u64,
}

/// Decode a v0 entry.
#[inline]
#[must_use]
pub fn decode_addr_info(b: &[u8; ADDR_INFO_SIZE]) -> AddrInfo {
    let opt = le16(b, 2);
    AddrInfo {
        len: le16(b, 0),
        ls: opt & ADDR_MSDU_LS != 0,
        addr: addr_from(le32(b, 4), opt),
    }
}

/// How many v1 entries a frame of `total` bytes needs, `None` if more
/// than [`ADDR_INFO_V1_MAX`] (Linux `WARN_ONCE(remain, "length overflow")`).
#[inline]
#[must_use]
pub const fn addr_info_v1_count(total: u32) -> Option<usize> {
    let n = total.div_ceil(ADDR_INFO_V1_LEN_MAX) as usize;
    if n > ADDR_INFO_V1_MAX { None } else { Some(n) }
}

/// The v1 entries for a frame of `total` bytes at `addr`
/// (`rtw89_pci_fill_txaddr_info_v1()`): chunks of at most
/// [`ADDR_INFO_V1_LEN_MAX`] bytes, `LS` on the last, the address advanced
/// by each chunk. Writes `n * ADDR_INFO_V1_SIZE` bytes of `out` and
/// returns `n`; `None` (nothing written) if the frame needs more than
/// [`ADDR_INFO_V1_MAX`] entries.
#[must_use]
pub fn addr_info_v1(
    total: u32,
    addr: BusAddr,
    out: &mut [u8; ADDR_INFO_V1_MAX * ADDR_INFO_V1_SIZE],
) -> Option<usize> {
    let n = addr_info_v1_count(total)?;
    let mut remain = total;
    let mut dma = addr.0;
    let mut i = 0;
    while i < n {
        let len = if remain >= ADDR_INFO_V1_LEN_MAX {
            ADDR_INFO_V1_LEN_MAX
        } else {
            remain
        };
        remain -= len;
        let mut opt = (len as u16) & 0x7ff;
        opt |= (((dma >> 32) & 0xf) as u16) << 11;
        if remain == 0 {
            opt |= 1 << 15;
        }
        let at = i * ADDR_INFO_V1_SIZE;
        out[at..at + 2].copy_from_slice(&opt.to_le_bytes());
        out[at + 2..at + 4].copy_from_slice(&(dma as u16).to_le_bytes());
        out[at + 4..at + 6].copy_from_slice(&((dma >> 16) as u16).to_le_bytes());
        dma = dma.wrapping_add(u64::from(len));
        i += 1;
    }
    Some(n)
}

/// Decode a v1 entry.
#[inline]
#[must_use]
pub fn decode_addr_info_v1(b: &[u8; ADDR_INFO_V1_SIZE]) -> AddrInfo {
    let opt = le16(b, 0);
    let lo = u32::from(le16(b, 2)) | (u32::from(le16(b, 4)) << 16);
    AddrInfo {
        len: opt & 0x7ff,
        ls: opt & (1 << 15) != 0,
        addr: (u64::from((opt >> 11) & 0xf) << 32) | u64::from(lo),
    }
}

/// `RTW89_TX_DONE` and friends: the release report's TX status.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum TxStatus {
    /// `RTW89_TX_DONE`: acknowledged.
    Done,
    /// `RTW89_TX_RETRY_LIMIT`.
    RetryLimit,
    /// `RTW89_TX_LIFE_TIME`.
    LifeTime,
    /// `RTW89_TX_MACID_DROP`.
    MacIdDrop,
    /// Any other value ("invalid TX status").
    Other(u8),
}

impl TxStatus {
    /// From the 3-bit field.
    #[inline]
    #[must_use]
    pub const fn from_bits(v: u8) -> Self {
        match v {
            0 => Self::Done,
            1 => Self::RetryLimit,
            2 => Self::LifeTime,
            3 => Self::MacIdDrop,
            o => Self::Other(o),
        }
    }
    /// The 3-bit field.
    #[inline]
    #[must_use]
    pub const fn bits(self) -> u8 {
        match self {
            Self::Done => 0,
            Self::RetryLimit => 1,
            Self::LifeTime => 2,
            Self::MacIdDrop => 3,
            Self::Other(o) => o & 7,
        }
    }
}

/// Which release report format a chip's RPQ carries (`rpp_fmt_size`).
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum RppFormat {
    /// `struct rtw89_pci_rpp_fmt` (4 bytes, `rtw89_pci_parse_rpp()`).
    V0,
    /// `struct rtw89_pci_rpp_fmt_v1` (8 bytes, `rtw89_pci_parse_rpp_v1()`).
    V1,
}

impl RppFormat {
    /// Bytes per report.
    #[inline]
    #[must_use]
    pub const fn size(self) -> usize {
        match self {
            Self::V0 => 4,
            Self::V1 => 8,
        }
    }
}

/// One release report: the firmware is done with the WD page `seq` of a
/// TX channel (`struct rtw89_pci_rpp_info`).
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct Rpp {
    /// The WD page sequence number (`RTW89_PCI_RPP_SEQ`).
    pub seq: u16,
    /// The queue selector (`RTW89_PCI_RPP_QSEL`).
    pub qsel: u8,
    /// The TX status.
    pub status: TxStatus,
    /// The TX channel: from `qsel` (v0, `rtw89_core_get_ch_dma()`) or the
    /// report itself (v1).
    pub txch: u8,
    /// The MAC id.
    pub mac_id: u16,
}

/// `rtw89_core_get_ch_dma()`: the TX channel a queue selector releases
/// on. Unknown selectors map to ACH0 as Linux's `default: fallthrough`.
#[inline]
#[must_use]
pub const fn qsel_to_txch(qsel: u8) -> u8 {
    match qsel {
        0x00..=0x0f => qsel & 3,
        0x11 => 9,
        0x12 => 8,
        0x19 => 11,
        0x1a => 10,
        _ => 0,
    }
}

impl Rpp {
    /// Decode one report of `fmt` from the start of `b` (which must hold
    /// [`RppFormat::size`] bytes).
    #[inline]
    #[must_use]
    pub fn decode(fmt: RppFormat, b: &[u8]) -> Self {
        let w0 = le32(b, 0);
        match fmt {
            RppFormat::V0 => {
                let qsel = ((w0 >> 8) & 0x1f) as u8;
                Self {
                    seq: ((w0 >> 16) & 0x7fff) as u16,
                    qsel,
                    status: TxStatus::from_bits(((w0 >> 13) & 7) as u8),
                    txch: qsel_to_txch(qsel),
                    mac_id: (w0 & 0xff) as u16,
                }
            }
            RppFormat::V1 => {
                let w1 = le32(b, 4);
                Self {
                    seq: ((w0 >> 17) & 0x7fff) as u16,
                    qsel: (w1 & 0x3f) as u8,
                    status: TxStatus::from_bits(((w0 >> 14) & 7) as u8),
                    txch: ((w0 >> 10) & 0xf) as u8,
                    mac_id: (w0 & 0x3ff) as u16,
                }
            }
        }
    }

    /// Encode (what the device writes); `V0` derives nothing from `txch`.
    #[must_use]
    pub fn encode(&self, fmt: RppFormat) -> [u8; 8] {
        let st = u32::from(self.status.bits());
        match fmt {
            RppFormat::V0 => {
                let w = (u32::from(self.seq & 0x7fff) << 16)
                    | (st << 13)
                    | (u32::from(self.qsel & 0x1f) << 8)
                    | u32::from(self.mac_id & 0xff);
                let b = w.to_le_bytes();
                [b[0], b[1], b[2], b[3], 0, 0, 0, 0]
            }
            RppFormat::V1 => {
                let w0 = (u32::from(self.seq & 0x7fff) << 17)
                    | (st << 14)
                    | (u32::from(self.txch & 0xf) << 10)
                    | u32::from(self.mac_id & 0x3ff);
                let w1 = u32::from(self.qsel & 0x3f);
                let a = w0.to_le_bytes();
                let c = w1.to_le_bytes();
                [a[0], a[1], a[2], a[3], c[0], c[1], c[2], c[3]]
            }
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use proptest::prelude::*;

    proptest! {
        #[test]
        fn tx_bd_round_trips(len: u16, ls: bool, addr in 0u64..(1 << 40)) {
            let bd = TxBd { len, ls, addr };
            prop_assert_eq!(TxBd::decode(&bd.encode()), bd);
        }

        #[test]
        fn rx_bd_round_trips(buf_size: u16, addr in 0u64..(1 << 40)) {
            let bd = RxBd { buf_size, addr };
            prop_assert_eq!(RxBd::decode(&bd.encode()), bd);
        }

        #[test]
        fn rxbd_info_round_trips(fs: bool, ls: bool, len in 0u16..0x4000, tag in 0u16..0x2000) {
            let i = RxBdInfo { fs, ls, len, tag };
            prop_assert_eq!(RxBdInfo::decode(i.encode()), i);
        }

        /// Against a model: the chunks cover the frame exactly, only the last
        /// is LS, each address follows the previous chunk.
        #[test]
        fn addr_info_v1_covers_the_frame(total in 1u32..30000, addr in 0u64..(1 << 36)) {
            let mut out = [0u8; ADDR_INFO_V1_MAX * ADDR_INFO_V1_SIZE];
            match addr_info_v1(total, BusAddr(addr), &mut out) {
                None => prop_assert!(total > ADDR_INFO_V1_LEN_MAX * ADDR_INFO_V1_MAX as u32),
                Some(n) => {
                    let mut sum = 0u64;
                    for i in 0..n {
                        let e: [u8; 6] = out[i * 6..i * 6 + 6].try_into().unwrap();
                        let a = decode_addr_info_v1(&e);
                        prop_assert_eq!(a.addr, (addr + sum) & 0xf_ffff_ffff);
                        prop_assert_eq!(a.ls, i == n - 1);
                        prop_assert!(u32::from(a.len) <= ADDR_INFO_V1_LEN_MAX);
                        sum += u64::from(a.len);
                    }
                    prop_assert_eq!(sum, u64::from(total));
                }
            }
        }

        #[test]
        fn rpp_round_trips(seq in 0u16..0x8000, qsel in 0u8..0x20, st in 0u8..8, txch in 0u8..13, mac in 0u16..0x100) {
            let r = Rpp { seq, qsel, status: TxStatus::from_bits(st), txch, mac_id: mac };
            let v0 = Rpp::decode(RppFormat::V0, &r.encode(RppFormat::V0));
            prop_assert_eq!((v0.seq, v0.qsel, v0.status, v0.mac_id), (seq, qsel, r.status, mac));
            prop_assert_eq!(v0.txch, qsel_to_txch(qsel));
            let v1 = Rpp::decode(RppFormat::V1, &r.encode(RppFormat::V1));
            prop_assert_eq!(v1, Rpp { qsel: qsel & 0x3f, ..r });
        }
    }

    #[test]
    fn layouts_match_linux() {
        // RTW89_PCI_TXBD_OPT_LS | DMA_HI(0x12): bits 14 and 13:6.
        let b = TxBd {
            len: 0x40,
            ls: true,
            addr: 0x12_8000_0000,
        }
        .encode();
        assert_eq!(b, [0x40, 0, 0x80, 0x44, 0, 0, 0, 0x80]);
        assert_eq!(wp_info(5), [5, 0x80, 0, 0, 0, 0, 0, 0]);
        assert_eq!(wp_info_seq(&wp_info(5)), Some(5));
        // MSDU_LS | NUM(1)
        assert_eq!(addr_info(100, BusAddr(0x1000))[2..4], [1, 0x80]);
        assert_eq!(qsel_to_txch(0x06), 2);
        assert_eq!(qsel_to_txch(0x12), 8);
        assert_eq!(next_rx_tag(0x1ffe), 0x1fff);
        assert_eq!(next_rx_tag(0x1fff), 1);
    }
}
