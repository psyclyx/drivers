//! The receive buffer descriptor (`struct tg3_rx_buffer_desc`), in both of
//! its roles: posted by the host on the standard producer ring (address,
//! buffer size, `RXD_FLAG_END`, the opaque cookie), and written back by
//! the chip on the receive return ring (frame length, flags, checksums,
//! errors, VLAN tag, the cookie copied from the producer BD).
//!
//! 32 bytes of little-endian dwords: `addr_hi`, `addr_lo`, `idx_len`,
//! `type_flags`, `ip_tcp_csum`, `err_vlan`, `reserved`, `opaque`.

use super::le32;

/// Bytes per receive BD.
pub const RXD_SIZE: usize = 32;
/// `log2(RXD_SIZE)`.
pub const RXD_SHIFT: u8 = 5;

/// `TG3_RX_STD_DMA_SZ`: the buffer size the standard ring advertises.
pub const RX_STD_DMA_SZ: u32 = 1536;
/// `TG3_DMA_BYTE_ENAB`: the slack Linux maps past the DMA size.
pub const DMA_BYTE_ENAB: u32 = 64;
/// `TG3_RX_STD_MAP_SZ`: bytes of each buffer the caller maps.
pub const RX_STD_MAP_SZ: u32 = RX_STD_DMA_SZ + DMA_BYTE_ENAB;
/// `TG3_DEF_RX_RING_PENDING`: buffers Linux posts.
pub const DEF_RX_PENDING: u32 = 200;
/// `ETH_FCS_LEN`: the return BD's length includes the FCS.
pub const ETH_FCS_LEN: u16 = 4;

/// Field offsets in a BD.
pub mod off {
    /// `addr_hi`.
    pub const ADDR_HI: usize = 0;
    /// `addr_lo`.
    pub const ADDR_LO: usize = 4;
    /// `idx_len`.
    pub const IDX_LEN: usize = 8;
    /// `type_flags`.
    pub const TYPE_FLAGS: usize = 12;
    /// `ip_tcp_csum`.
    pub const IP_TCP_CSUM: usize = 16;
    /// `err_vlan`.
    pub const ERR_VLAN: usize = 20;
    /// `opaque`.
    pub const OPAQUE: usize = 28;
}

/// `RXD_FLAG_*` (low 16 bits of `type_flags`).
#[allow(missing_docs)]
pub mod flag {
    pub const END: u32 = 0x0004;
    pub const JUMBO: u32 = 0x0020;
    pub const VLAN: u32 = 0x0040;
    pub const ERROR: u32 = 0x0400;
    pub const MINI: u32 = 0x0800;
    pub const IP_CSUM: u32 = 0x1000;
    pub const TCPUDP_CSUM: u32 = 0x2000;
    pub const IS_TCP: u32 = 0x4000;
    pub const PTPSTAT_MASK: u32 = 0x0210;
}

/// `RXD_ERR_*` (`err_vlan` bits 31:16).
#[allow(missing_docs)]
pub mod err {
    pub const BAD_CRC: u32 = 0x0001_0000;
    pub const COLLISION: u32 = 0x0002_0000;
    pub const LINK_LOST: u32 = 0x0004_0000;
    pub const PHY_DECODE: u32 = 0x0008_0000;
    pub const ODD_NIBBLE_RCVD_MII: u32 = 0x0010_0000;
    pub const MAC_ABRT: u32 = 0x0020_0000;
    pub const TOO_SMALL: u32 = 0x0040_0000;
    pub const NO_RESOURCES: u32 = 0x0080_0000;
    pub const HUGE_FRAME: u32 = 0x0100_0000;
    /// `RXD_ERR_MASK`: the errors that drop a frame (not the odd nibble).
    pub const MASK: u32 = BAD_CRC
        | COLLISION
        | LINK_LOST
        | PHY_DECODE
        | MAC_ABRT
        | TOO_SMALL
        | NO_RESOURCES
        | HUGE_FRAME;
}

/// `RXD_OPAQUE_*`.
pub mod opaque {
    /// `RXD_OPAQUE_INDEX_MASK`.
    pub const INDEX_MASK: u32 = 0x0000_ffff;
    /// `RXD_OPAQUE_RING_STD`.
    pub const RING_STD: u32 = 0x0001_0000;
    /// `RXD_OPAQUE_RING_JUMBO`.
    pub const RING_JUMBO: u32 = 0x0002_0000;
    /// `RXD_OPAQUE_RING_MINI`.
    pub const RING_MINI: u32 = 0x0004_0000;
    /// `RXD_OPAQUE_RING_MASK`.
    pub const RING_MASK: u32 = 0x0007_0000;
}

/// A BD in the form the host posts on the standard ring
/// (`tg3_rx_prodring_alloc()`'s invariants plus `tg3_alloc_rx_data()`'s
/// address): `idx_len = size`, `type_flags = RXD_FLAG_END`, `opaque =
/// RXD_OPAQUE_RING_STD | index`.
#[inline]
#[must_use]
pub const fn std_bd(addr: u64, size: u16, index: u16) -> [u8; RXD_SIZE] {
    let mut b = [0u8; RXD_SIZE];
    put(&mut b, off::ADDR_HI, (addr >> 32) as u32);
    put(&mut b, off::ADDR_LO, addr as u32);
    put(&mut b, off::IDX_LEN, size as u32);
    put(&mut b, off::TYPE_FLAGS, flag::END);
    put(&mut b, off::OPAQUE, opaque::RING_STD | index as u32);
    b
}

/// `sizeof(struct tg3_ext_rx_buffer_desc)`: the jumbo ring's extended BD
/// (three unused extra address pairs, two length words, then the
/// standard BD).
pub const EXT_RXD_SIZE: usize = 64;
/// `log2(EXT_RXD_SIZE)`.
pub const EXT_RXD_SHIFT: u8 = 6;
/// Where the standard BD sits inside an extended one (`rx_jmb[i].std`).
pub const EXT_RXD_STD: usize = 32;
/// `TG3_RX_JMB_DMA_SZ`: the buffer size the jumbo ring advertises (and
/// the 5780 class's standard ring at a jumbo MTU).
pub const RX_JMB_DMA_SZ: u32 = 9046;
/// `TG3_RX_JMB_MAP_SZ`: bytes of each jumbo buffer the caller maps.
pub const RX_JMB_MAP_SZ: u32 = RX_JMB_DMA_SZ + DMA_BYTE_ENAB;
/// `TG3_DEF_RX_JUMBO_RING_PENDING`: jumbo buffers Linux posts.
pub const DEF_RX_JUMBO_PENDING: u32 = 100;

/// An extended BD in the form the host posts on the jumbo ring
/// (`tg3_rx_prodring_alloc()`: `rx_jmb[i].std.idx_len =
/// TG3_RX_JMB_DMA_SZ`, `type_flags = RXD_FLAG_END | RXD_FLAG_JUMBO`,
/// `opaque = RXD_OPAQUE_RING_JUMBO | i`; the extra address list zero).
#[inline]
#[must_use]
pub const fn jumbo_bd(addr: u64, index: u16) -> [u8; EXT_RXD_SIZE] {
    let mut s = [0u8; RXD_SIZE];
    put(&mut s, off::ADDR_HI, (addr >> 32) as u32);
    put(&mut s, off::ADDR_LO, addr as u32);
    put(&mut s, off::IDX_LEN, RX_JMB_DMA_SZ);
    put(&mut s, off::TYPE_FLAGS, flag::END | flag::JUMBO);
    put(&mut s, off::OPAQUE, opaque::RING_JUMBO | index as u32);
    let mut b = [0u8; EXT_RXD_SIZE];
    let mut i = 0;
    while i < RXD_SIZE {
        b[EXT_RXD_STD + i] = s[i];
        i += 1;
    }
    b
}

/// The standard BD inside an extended one.
#[inline]
#[must_use]
pub const fn ext_std(b: &[u8; EXT_RXD_SIZE]) -> [u8; RXD_SIZE] {
    let mut s = [0u8; RXD_SIZE];
    let mut i = 0;
    while i < RXD_SIZE {
        s[i] = b[EXT_RXD_STD + i];
        i += 1;
    }
    s
}

const fn put(b: &mut [u8; RXD_SIZE], at: usize, v: u32) {
    let v = v.to_le_bytes();
    b[at] = v[0];
    b[at + 1] = v[1];
    b[at + 2] = v[2];
    b[at + 3] = v[3];
}

/// A return-ring BD, as the chip writes it.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Default)]
pub struct RetBd {
    /// The buffer's bus address.
    pub addr: u64,
    /// `idx_len`: the frame length (with FCS) in bits 15:0.
    pub idx_len: u32,
    /// `type_flags`: `RXD_FLAG_*` in bits 15:0.
    pub type_flags: u32,
    /// `ip_tcp_csum`: the IP checksum in 31:16, TCP/UDP in 15:0.
    pub ip_tcp_csum: u32,
    /// `err_vlan`: `RXD_ERR_*` in 31:16, the VLAN tag in 15:0.
    pub err_vlan: u32,
    /// `opaque`: the producer BD's cookie.
    pub opaque: u32,
}

impl RetBd {
    /// Encode (what a device model writes).
    #[must_use]
    pub const fn encode(&self) -> [u8; RXD_SIZE] {
        let mut b = [0u8; RXD_SIZE];
        put(&mut b, off::ADDR_HI, (self.addr >> 32) as u32);
        put(&mut b, off::ADDR_LO, self.addr as u32);
        put(&mut b, off::IDX_LEN, self.idx_len);
        put(&mut b, off::TYPE_FLAGS, self.type_flags);
        put(&mut b, off::IP_TCP_CSUM, self.ip_tcp_csum);
        put(&mut b, off::ERR_VLAN, self.err_vlan);
        put(&mut b, off::OPAQUE, self.opaque);
        b
    }

    /// Decode.
    #[must_use]
    pub const fn decode(b: &[u8; RXD_SIZE]) -> Self {
        Self {
            addr: ((le32(b, off::ADDR_HI) as u64) << 32) | le32(b, off::ADDR_LO) as u64,
            idx_len: le32(b, off::IDX_LEN),
            type_flags: le32(b, off::TYPE_FLAGS),
            ip_tcp_csum: le32(b, off::IP_TCP_CSUM),
            err_vlan: le32(b, off::ERR_VLAN),
            opaque: le32(b, off::OPAQUE),
        }
    }
}

/// Which producer ring a return BD's buffer came from.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum Ring {
    /// `RXD_OPAQUE_RING_STD`, slot `index`.
    Std(u16),
    /// `RXD_OPAQUE_RING_JUMBO`, slot `index`.
    Jumbo(u16),
    /// Anything else: Linux skips the BD without reposting
    /// (`next_pkt_nopost`).
    Unknown(u32),
}

/// `tg3_rx()`'s classification of the cookie.
#[inline]
#[must_use]
pub const fn ring_of(opaque_word: u32) -> Ring {
    let index = (opaque_word & opaque::INDEX_MASK) as u16;
    match opaque_word & opaque::RING_MASK {
        opaque::RING_STD => Ring::Std(index),
        opaque::RING_JUMBO => Ring::Jumbo(index),
        _ => Ring::Unknown(opaque_word),
    }
}

/// What `tg3_rx()` does with a frame.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum RxVerdict {
    /// Hand it up.
    Deliver {
        /// Bytes without the FCS (`idx_len - ETH_FCS_LEN`).
        len: u16,
        /// `CHECKSUM_UNNECESSARY`: `RXD_FLAG_TCPUDP_CSUM` and a TCP/UDP
        /// checksum of `0xffff`.
        csum_ok: bool,
        /// The stripped 802.1Q tag (`RXD_FLAG_VLAN` without
        /// `RX_MODE_KEEP_VLAN_TAG`).
        vlan: Option<u16>,
    },
    /// `err_vlan & RXD_ERR_MASK`: drop and recycle the buffer.
    Drop {
        /// The error bits.
        errors: u32,
    },
}

/// `tg3_rx()`'s per-frame decision for a return BD.
#[inline]
#[must_use]
pub const fn verdict(bd: &RetBd) -> RxVerdict {
    let errors = bd.err_vlan & err::MASK;
    if errors != 0 {
        return RxVerdict::Drop { errors };
    }
    let total = (bd.idx_len & 0xffff) as u16;
    let len = total.saturating_sub(ETH_FCS_LEN);
    let csum_ok = bd.type_flags & flag::TCPUDP_CSUM != 0 && bd.ip_tcp_csum & 0xffff == 0xffff;
    let vlan = if bd.type_flags & flag::VLAN != 0 {
        Some((bd.err_vlan & 0xffff) as u16)
    } else {
        None
    };
    RxVerdict::Deliver { len, csum_ok, vlan }
}

#[cfg(test)]
mod tests {
    use super::*;
    use proptest::prelude::*;

    #[test]
    fn std_bd_matches_linux() {
        let b = std_bd(0x1_0000_2000, 1536, 7);
        let r = RetBd::decode(&b);
        assert_eq!(r.addr, 0x1_0000_2000);
        assert_eq!(r.idx_len, 1536);
        assert_eq!(r.type_flags, flag::END);
        assert_eq!(ring_of(r.opaque), Ring::Std(7));
    }

    #[test]
    fn verdicts() {
        let mut bd = RetBd {
            idx_len: 64,
            type_flags: flag::END | flag::TCPUDP_CSUM | flag::VLAN,
            ip_tcp_csum: 0xffff,
            err_vlan: 0x0005,
            opaque: opaque::RING_STD | 3,
            ..RetBd::default()
        };
        assert_eq!(
            verdict(&bd),
            RxVerdict::Deliver {
                len: 60,
                csum_ok: true,
                vlan: Some(5)
            }
        );
        bd.err_vlan |= err::BAD_CRC;
        assert_eq!(
            verdict(&bd),
            RxVerdict::Drop {
                errors: err::BAD_CRC
            }
        );
        bd.err_vlan = err::ODD_NIBBLE_RCVD_MII;
        assert!(matches!(verdict(&bd), RxVerdict::Deliver { .. }));
        assert_eq!(ring_of(0x0004_0001), Ring::Unknown(0x0004_0001));
        assert_eq!(ring_of(opaque::RING_JUMBO | 9), Ring::Jumbo(9));
    }

    #[test]
    fn jumbo_bd_matches_linux() {
        let b = jumbo_bd(0x2_0000_4000, 255);
        // The extra address list and lengths are zero.
        assert!(b[..EXT_RXD_STD].iter().all(|&x| x == 0));
        let r = RetBd::decode(&ext_std(&b));
        assert_eq!(r.addr, 0x2_0000_4000);
        assert_eq!(r.idx_len, 9046);
        assert_eq!(r.type_flags, flag::END | flag::JUMBO);
        assert_eq!(ring_of(r.opaque), Ring::Jumbo(255));
    }

    proptest! {
        /// The jumbo BD carries its address and names its slot.
        #[test]
        fn jumbo_bd_round_trips(addr: u64, index: u16) {
            let r = RetBd::decode(&ext_std(&jumbo_bd(addr, index)));
            prop_assert_eq!(r.addr, addr);
            prop_assert_eq!(ring_of(r.opaque), Ring::Jumbo(index));
        }

        #[test]
        fn ret_bd_round_trips(addr: u64, idx_len: u32, type_flags: u32, ip_tcp_csum: u32, err_vlan: u32, opaque: u32) {
            let bd = RetBd { addr, idx_len, type_flags, ip_tcp_csum, err_vlan, opaque };
            prop_assert_eq!(RetBd::decode(&bd.encode()), bd);
        }

        /// A frame is delivered iff no `RXD_ERR_MASK` bit is set, and its
        /// length never underflows.
        #[test]
        fn verdict_model(idx_len: u32, type_flags: u32, csum: u32, err_vlan: u32) {
            let bd = RetBd { idx_len, type_flags, ip_tcp_csum: csum, err_vlan, ..RetBd::default() };
            match verdict(&bd) {
                RxVerdict::Drop { errors } => prop_assert!(errors != 0 && errors & !err::MASK == 0),
                RxVerdict::Deliver { len, .. } => {
                    prop_assert_eq!(err_vlan & err::MASK, 0);
                    prop_assert!(u32::from(len) <= idx_len & 0xffff);
                }
            }
        }
    }
}
