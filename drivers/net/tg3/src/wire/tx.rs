//! The send buffer descriptor (`struct tg3_tx_buffer_desc`) and the pure
//! decisions `tg3_start_xmit()` makes about one: the TSO and checksum
//! flags (`base_flags`, the `mss` word), the DMA hardware-bug tests of
//! `tg3_tx_frag_set()`, and its `tp->dma_limit` splitting.
//!
//! A BD is 16 bytes of little-endian dwords (the driver runs the chip with
//! `GRC_MODE_WSWAP_DATA | BSWAP_DATA | WSWAP_NONFRM_DATA`, Linux's
//! little-endian host setting): `addr_hi`, `addr_lo`, `len << 16 | flags`,
//! `mss << 16 | vlan`.

use super::le32;
use crate::chip::Tso;
use crate::error::Invalid;

/// Bytes per send BD (`TXD_SIZE`).
pub const TXD_SIZE: usize = 16;
/// `log2(TXD_SIZE)`.
pub const TXD_SHIFT: u8 = 4;
/// `TG3_TX_RING_SIZE`: the host send ring is always 512 BDs.
pub const TX_RING_SIZE: u32 = 512;
/// `TG3_DEF_TX_RING_PENDING`.
pub const DEF_TX_PENDING: u32 = TX_RING_SIZE - 1;
/// `MAX_SKB_FRAGS + 1`: Linux stops the queue with this many BDs or fewer free.
pub const STOP_THRESHOLD: u32 = 17 + 1;

/// `TXD_FLAG_*` (the low 16 bits of `len_flags`).
#[allow(missing_docs)]
pub mod flag {
    pub const TCPUDP_CSUM: u32 = 0x0001;
    pub const IP_CSUM: u32 = 0x0002;
    pub const END: u32 = 0x0004;
    pub const IP_FRAG: u32 = 0x0008;
    pub const JMB_PKT: u32 = 0x0008;
    pub const IP_FRAG_END: u32 = 0x0010;
    pub const HWTSTAMP: u32 = 0x0020;
    pub const VLAN: u32 = 0x0040;
    pub const COAL_NOW: u32 = 0x0080;
    pub const CPU_PRE_DMA: u32 = 0x0100;
    pub const CPU_POST_DMA: u32 = 0x0200;
    pub const ADD_SRC_ADDR: u32 = 0x1000;
    pub const CHOOSE_SRC_ADDR: u32 = 0x6000;
    pub const NO_CRC: u32 = 0x8000;
}

/// `TXD_LEN_SHIFT`.
pub const TXD_LEN_SHIFT: u32 = 16;
/// `TXD_MSS_SHIFT`.
pub const TXD_MSS_SHIFT: u32 = 16;
/// `VLAN_ETH_FRAME_LEN`: above this a non-TSO frame is a jumbo frame.
pub const VLAN_ETH_FRAME_LEN: u32 = 1518;
/// `ETH_HLEN`.
pub const ETH_HLEN: u32 = 14;

/// One send BD, decoded.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Default)]
pub struct TxBd {
    /// The segment's bus address.
    pub addr: u64,
    /// Bytes.
    pub len: u16,
    /// `TXD_FLAG_*`.
    pub flags: u16,
    /// The MSS word (`mss`, with the TSO header-length bits).
    pub mss: u16,
    /// The 802.1Q TCI (`TXD_FLAG_VLAN`).
    pub vlan: u16,
}

impl TxBd {
    /// `tg3_tx_set_bd()`.
    #[inline]
    #[must_use]
    pub const fn encode(&self) -> [u8; TXD_SIZE] {
        let mut b = [0u8; TXD_SIZE];
        let hi = ((self.addr >> 32) as u32).to_le_bytes();
        let lo = (self.addr as u32).to_le_bytes();
        let lf = (((self.len as u32) << TXD_LEN_SHIFT) | self.flags as u32).to_le_bytes();
        let vm = (((self.mss as u32) << TXD_MSS_SHIFT) | self.vlan as u32).to_le_bytes();
        let mut i = 0;
        while i < 4 {
            b[i] = hi[i];
            b[4 + i] = lo[i];
            b[8 + i] = lf[i];
            b[12 + i] = vm[i];
            i += 1;
        }
        b
    }

    /// The inverse of [`encode`](Self::encode) (what the chip reads).
    #[inline]
    #[must_use]
    pub const fn decode(b: &[u8; TXD_SIZE]) -> Self {
        let lf = le32(b, 8);
        let vm = le32(b, 12);
        Self {
            addr: ((le32(b, 0) as u64) << 32) | le32(b, 4) as u64,
            len: (lf >> TXD_LEN_SHIFT) as u16,
            flags: lf as u16,
            mss: (vm >> TXD_MSS_SHIFT) as u16,
            vlan: vm as u16,
        }
    }
}

/// What the stack asks the hardware to do to a frame.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Default)]
pub enum TxOffload {
    /// Nothing.
    #[default]
    None,
    /// `CHECKSUM_PARTIAL`: insert the TCP/UDP checksum (the stack has put
    /// the pseudo-header sum in place; `GRC_MODE_NO_TX_PHDR_CSUM`).
    Csum,
    /// TSO (`gso_size`). The caller prepares the headers as
    /// `tg3_start_xmit()` does to the skb: IPv4 `check = 0`, `tot_len =
    /// mss + hdr_len`, and TCP `check = 0` for hardware TSO or, for
    /// firmware TSO ([`Tso::Firmware`]), the pseudo-header sum without
    /// the length (`~csum_tcpudp_magic(saddr, daddr, 0, IPPROTO_TCP, 0)`).
    Tso {
        /// `gso_size`.
        mss: u32,
        /// `skb_tcp_all_headers() - ETH_HLEN`: IP + TCP header bytes.
        hdr_len: u32,
        /// `iph->ihl` (5 for IPv6, which has no IPv4 options).
        ihl: u32,
        /// `tcp_optlen()`: TCP option bytes.
        tcp_opt_len: u32,
        /// `skb_is_gso_v6()`.
        ipv6: bool,
    },
}

/// The per-chip rules a transmit obeys ([`crate::chip::Chip::tx_caps`]).
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct TxCaps {
    /// The TSO flavour.
    pub tso: Tso,
    /// `TG3_FLAG_SHORT_DMA_BUG`.
    pub short_dma_bug: bool,
    /// `tp->dma_limit` (0: none).
    pub dma_limit: u32,
    /// `TG3_FLAG_USE_JUMBO_BDFLAG`.
    pub jumbo_bdflag: bool,
    /// `tg3_4g_tso_overflow_test()` applies (5762).
    pub tso_4g_5762: bool,
}

/// What every BD of one frame carries (`base_flags`, `mss`, `vlan`), the
/// last BD adding `TXD_FLAG_END`.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Default)]
pub struct TxOpts {
    /// `base_flags`.
    pub flags: u16,
    /// The MSS word.
    pub mss: u16,
    /// The VLAN TCI.
    pub vlan: u16,
}

impl TxOpts {
    /// `tg3_start_xmit()`'s flag computation for a frame of `len` bytes.
    ///
    /// * TSO: `CPU_PRE_DMA | CPU_POST_DMA`, and the header length encoded
    ///   per [`Tso`] flavour (`HW_TSO_3`: bits 3:2 into MSS 15:14, bit 4
    ///   into flag 4, bits 9:5 into flags 14:10; `HW_TSO_2`: `hdr_len <<
    ///   9` into MSS; `HW_TSO_1`: IP and TCP option dwords into MSS 15:11).
    ///   `TSO_BUG` parts refuse IPv4 headers over 80 bytes.
    /// * Checksum: `TXD_FLAG_TCPUDP_CSUM`.
    /// * `TXD_FLAG_JMB_PKT` on a non-TSO frame over `VLAN_ETH_FRAME_LEN`
    ///   with `USE_JUMBO_BDFLAG`; `TXD_FLAG_VLAN` with a tag.
    pub fn new(
        caps: &TxCaps,
        offload: TxOffload,
        vlan: Option<u16>,
        len: u32,
    ) -> Result<Self, Invalid> {
        let mut flags = 0u32;
        let mut mss = 0u32;
        match offload {
            TxOffload::None => {}
            TxOffload::Csum => flags |= flag::TCPUDP_CSUM,
            TxOffload::Tso {
                mss: m,
                hdr_len,
                ihl,
                tcp_opt_len,
                ipv6,
            } => {
                if m == 0 || m > 0x3fff {
                    return Err(Invalid::Mss(m));
                }
                if hdr_len > 0x3ff || ihl > 15 || tcp_opt_len > 40 {
                    return Err(Invalid::TsoHeaders(hdr_len));
                }
                let (f, s) = tso_encode(caps.tso, m, hdr_len, ihl, tcp_opt_len, ipv6)?;
                flags |= f;
                mss = s;
            }
        }
        if caps.jumbo_bdflag && mss == 0 && len > VLAN_ETH_FRAME_LEN {
            flags |= flag::JMB_PKT;
        }
        let vlan = match vlan {
            Some(tci) => {
                flags |= flag::VLAN;
                tci
            }
            None => 0,
        };
        Ok(Self {
            flags: flags as u16,
            mss: mss as u16,
            vlan,
        })
    }
}

/// The TSO half of `tg3_start_xmit()`: `(base_flags, mss)` for a TSO frame
/// on a chip of flavour `tso`. Inputs bounded by [`TxOpts::new`]:
/// `1 <= mss <= 0x3fff`, `hdr_len <= 0x3ff`, `ihl <= 15`, `tcp_opt_len <= 40`.
#[inline]
pub const fn tso_encode(
    tso: Tso,
    mss: u32,
    hdr_len: u32,
    ihl: u32,
    tcp_opt_len: u32,
    ipv6: bool,
) -> Result<(u32, u32), Invalid> {
    // Firmware TSO segments IPv4 only (Linux offers it no TSO6).
    if ipv6 && matches!(tso, Tso::Firmware { .. }) {
        return Err(Invalid::NoTso);
    }
    // TSO_BUG: HW_TSO_1 before the 5750 C2, and every FW_TSO part.
    if matches!(tso, Tso::Hw1 { bug: true } | Tso::Firmware { .. })
        && !ipv6
        && ETH_HLEN + hdr_len > 80
    {
        return Err(Invalid::TsoHeaders(hdr_len));
    }
    let mut flags = flag::CPU_PRE_DMA | flag::CPU_POST_DMA;
    let mut mss = mss;
    match tso {
        Tso::Hw3 => {
            mss |= (hdr_len & 0xc) << 12;
            if hdr_len & 0x10 != 0 {
                flags |= 0x0000_0010;
            }
            flags |= (hdr_len & 0x3e0) << 5;
        }
        Tso::Hw2 => mss |= hdr_len << 9,
        Tso::Hw1 { .. } | Tso::Firmware { a5705: true } => {
            if tcp_opt_len != 0 || ihl > 5 {
                let tsflags = ihl.saturating_sub(5) + (tcp_opt_len >> 2);
                mss |= tsflags << 11;
            }
        }
        Tso::Firmware { a5705: false } => {
            // linux: "base_flags |= tsflags << 12" (the BD keeps the low
            // 16 bits, tg3_tx_set_bd()).
            if tcp_opt_len != 0 || ihl > 5 {
                let tsflags = ihl.saturating_sub(5) + (tcp_opt_len >> 2);
                flags |= (tsflags << 12) & 0xffff;
            }
        }
        Tso::None => return Err(Invalid::NoTso),
    }
    Ok((flags, mss))
}

/// The inverse of the `HW_TSO_3` header-length encoding (what the chip
/// recovers): `hdr_len` from the MSS word and the flags.
#[inline]
#[must_use]
pub const fn tso3_hdr_len(flags: u16, mss_word: u16) -> u32 {
    (((mss_word as u32) >> 12) & 0xc) | ((flags as u32) & 0x10) | (((flags as u32) >> 5) & 0x3e0)
}

/// `tg3_tx_frag_set()`'s hardware-bug tests for one segment: a DMA of 8
/// bytes or less on `SHORT_DMA_BUG` parts, a buffer crossing a 4 GiB
/// boundary (`tg3_4g_overflow_test()`, which counts 8 bytes past the
/// end), and on the 5762 a TSO buffer within MSS bytes of one
/// (`tg3_4g_tso_overflow_test()`). The 40-bit test applies only to the
/// 5780 class, which this driver does not bring up.
#[inline]
#[must_use]
pub const fn hits_dma_bug(caps: &TxCaps, addr: u64, len: u32, mss: u32) -> bool {
    if caps.short_dma_bug && len <= 8 {
        return true;
    }
    let base = addr as u32;
    if base as u64 + len as u64 + 8 > u32::MAX as u64 {
        return true;
    }
    if caps.tso_4g_5762
        && mss != 0
        && base as u64 + len as u64 + (mss & 0x3fff) as u64 > u32::MAX as u64
    {
        return true;
    }
    false
}

/// How many BDs `tg3_tx_frag_set()` writes for a segment of `len` bytes
/// under `dma_limit` (0: one). Each chunk is `dma_limit` bytes except that
/// a remainder of 8 bytes or less borrows half a chunk ("Avoid the 8byte
/// DMA problem").
#[inline]
#[must_use]
pub const fn split_count(len: u32, dma_limit: u32) -> u32 {
    if dma_limit == 0 || len <= dma_limit {
        return 1;
    }
    let mut n = 0;
    let mut rest = len;
    while rest > dma_limit {
        rest -= dma_limit;
        n += 1;
        if rest <= 8 {
            // The last full chunk became half a chunk and the remainder
            // grew by the other half; it fits in one more BD.
            rest += dma_limit / 2;
            break;
        }
    }
    if rest > 0 { n + 1 } else { n }
}

/// The length of chunk `i` of a segment of `len` bytes split under
/// `dma_limit` (see [`split_count`]); 0 past the last.
#[inline]
#[must_use]
pub const fn split_len(len: u32, dma_limit: u32, i: u32) -> u32 {
    if dma_limit == 0 || len <= dma_limit {
        return if i == 0 { len } else { 0 };
    }
    let mut k = 0;
    let mut rest = len;
    while rest > dma_limit {
        rest -= dma_limit;
        let mut chunk = dma_limit;
        if rest <= 8 {
            rest += dma_limit / 2;
            chunk = dma_limit / 2;
        }
        if k == i {
            return chunk;
        }
        k += 1;
    }
    if k == i { rest } else { 0 }
}

#[cfg(test)]
mod tests {
    use super::*;
    use proptest::prelude::*;
    use std::vec;
    use std::vec::Vec;

    const HW3: TxCaps = TxCaps {
        tso: Tso::Hw3,
        short_dma_bug: true,
        dma_limit: 0,
        jumbo_bdflag: true,
        tso_4g_5762: false,
    };

    #[test]
    fn bd_layout() {
        let bd = TxBd {
            addr: 0x1_2345_6780,
            len: 60,
            flags: flag::END as u16,
            mss: 0,
            vlan: 5,
        };
        let b = bd.encode();
        assert_eq!(&b[0..4], &1u32.to_le_bytes());
        assert_eq!(&b[4..8], &0x2345_6780u32.to_le_bytes());
        assert_eq!(&b[8..12], &((60 << 16) | 4u32).to_le_bytes());
        assert_eq!(&b[12..16], &5u32.to_le_bytes());
        assert_eq!(TxBd::decode(&b), bd);
    }

    #[test]
    fn linux_examples() {
        // A 54-byte IPv4/TCP header with 12 bytes of options on HW_TSO_3.
        let o = TxOpts::new(
            &HW3,
            TxOffload::Tso {
                mss: 1448,
                hdr_len: 52,
                ihl: 5,
                tcp_opt_len: 12,
                ipv6: false,
            },
            None,
            9000,
        )
        .unwrap();
        assert_eq!(
            o.flags as u32 & (flag::CPU_PRE_DMA | flag::CPU_POST_DMA),
            0x300
        );
        assert_eq!(tso3_hdr_len(o.flags, o.mss), 52);
        assert_eq!(o.mss & 0x3fff, 1448);
        // A jumbo frame without TSO.
        let o = TxOpts::new(&HW3, TxOffload::Csum, Some(0x0123), 4000).unwrap();
        assert_eq!(
            o.flags as u32,
            flag::TCPUDP_CSUM | flag::JMB_PKT | flag::VLAN
        );
        assert_eq!(o.vlan, 0x0123);
        // HW_TSO_2: hdr_len << 9.
        let (_, m) = tso_encode(Tso::Hw2, 1460, 40, 5, 0, false).unwrap();
        assert_eq!(m, 0x05b4 | (0x28 << 9));
        // HW_TSO_1 with options; TSO_BUG refuses long headers.
        let (_, m) = tso_encode(Tso::Hw1 { bug: true }, 1000, 60, 6, 20, false).unwrap();
        assert_eq!(m, 0x3e8 | (0x6 << 11));
        assert_eq!(
            tso_encode(Tso::Hw1 { bug: true }, 1000, 70, 5, 40, false),
            Err(Invalid::TsoHeaders(70))
        );
        assert_eq!(
            tso_encode(Tso::None, 1000, 40, 5, 0, false),
            Err(Invalid::NoTso)
        );
    }

    #[test]
    fn dma_bugs() {
        assert!(hits_dma_bug(&HW3, 0x1000, 8, 0));
        assert!(!hits_dma_bug(&HW3, 0x1000, 9, 0));
        assert!(hits_dma_bug(&HW3, 0xffff_fff0, 9, 0));
        assert!(!hits_dma_bug(&HW3, 0x1_0000_0000, 1500, 0));
        let c5762 = TxCaps {
            tso_4g_5762: true,
            ..HW3
        };
        assert!(hits_dma_bug(&c5762, 0xffff_f000, 1000, 0x3000));
        assert!(!hits_dma_bug(&c5762, 0xffff_f000, 1000, 0));
    }

    #[test]
    fn split_examples() {
        assert_eq!(split_count(4096, 4096), 1);
        assert_eq!(split_count(4100, 4096), 2);
        assert_eq!(
            (split_len(4100, 4096, 0), split_len(4100, 4096, 1)),
            (2048, 2052)
        );
        assert_eq!(split_count(9000, 4096), 3);
        assert_eq!(
            (0..3).map(|i| split_len(9000, 4096, i)).collect::<Vec<_>>(),
            [4096, 4096, 808]
        );
        assert_eq!(split_count(100, 0), 1);
    }

    proptest! {
        #[test]
        fn bd_round_trips(addr: u64, len: u16, flags: u16, mss: u16, vlan: u16) {
            let bd = TxBd { addr, len, flags, mss, vlan };
            prop_assert_eq!(TxBd::decode(&bd.encode()), bd);
        }

        /// The split covers the segment exactly, chunk by chunk within the
        /// limit, and leaves no chunk of 8 bytes or less.
        #[test]
        fn split_covers(len in 9u32..=0xffff, limit in prop::sample::select(vec![0u32, 2048, 4096])) {
            let n = split_count(len, limit);
            let mut sum = 0;
            for i in 0..n {
                let c = split_len(len, limit, i);
                prop_assert!(c > 8);
                if limit != 0 { prop_assert!(c <= limit); }
                sum += c;
            }
            prop_assert_eq!(split_len(len, limit, n), 0);
            prop_assert_eq!(sum, len);
        }

        /// HW_TSO_3 header lengths round-trip through the BD.
        #[test]
        fn tso3_round_trips(mss in 1u32..=0x3fff, hdr in 0u32..=0x3fc) {
            let hdr = hdr & !3;
            let (f, m) = tso_encode(Tso::Hw3, mss, hdr, 5, 0, false).unwrap();
            prop_assert_eq!(tso3_hdr_len(f as u16, m as u16), hdr);
            prop_assert_eq!(m & 0x3fff, mss);
            prop_assert!(f <= 0xffff);
        }
    }
}
