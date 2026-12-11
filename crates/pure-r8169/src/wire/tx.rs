//! Transmit descriptors (`struct TxDesc`, `enum rtl_tx_desc_bit`,
//! `enum rtl_tx_desc_bit_0`, `enum rtl_tx_desc_bit_1`; `rtl8169_tso_csum_v1()`,
//! `rtl8169_tso_csum_v2()`, `rtl8169_tx_vlan_tag()`, `rtl8169_tx_map()`).
//!
//! `opts1` is `OWN | EOR | FS | LS | offload bits | length`; `opts2` is the
//! VLAN tag and (on csum-v2 chips) the checksum/MSS bits. Two generations
//! of offload encoding exist: v1 on 8169, 8168b and 810x except 8102e, v2 on
//! 8102e, 8168c and everything later ([`crate::quirks::MacVersion::supports_csum_v2`]).

use super::{DESC_SIZE, desc, le32, le64, put32, put64};
use crate::error::Invalid;

/// `TD_LSO`: Large Send Offload (first dword).
pub const TD_LSO: u32 = 1 << 27;
/// `TD_MSS_MAX`: the 11-bit MSS field.
pub const TD_MSS_MAX: u16 = 0x07ff;
/// `TxVlanTag`: add the VLAN tag in `opts2` bits 15:0 (second dword).
pub const TX_VLAN_TAG: u32 = 1 << 17;
/// The length field of `opts1`: bits 15:0.
pub const LEN_MASK: u32 = 0xffff;

/// `enum rtl_tx_desc_bit_0`: "8169, 8168b and 810x except 8102e."
pub mod v1 {
    /// `TD0_MSS_SHIFT`: MSS position (11 bits) in the first dword.
    pub const MSS_SHIFT: u32 = 16;
    /// `TD0_TCP_CS`: calculate TCP/IP checksum.
    pub const TCP_CS: u32 = 1 << 16;
    /// `TD0_UDP_CS`: calculate UDP/IP checksum.
    pub const UDP_CS: u32 = 1 << 17;
    /// `TD0_IP_CS`: calculate IP checksum.
    pub const IP_CS: u32 = 1 << 18;
}

/// `enum rtl_tx_desc_bit_1`: "8102e, 8168c and beyond."
pub mod v2 {
    /// `TD1_GTSENV4`: Giant Send for IPv4 (first dword).
    pub const GTSENV4: u32 = 1 << 26;
    /// `TD1_GTSENV6`: Giant Send for IPv6 (first dword).
    pub const GTSENV6: u32 = 1 << 25;
    /// `GTTCPHO_SHIFT`: TCP header offset for TSO (first dword).
    pub const GTTCPHO_SHIFT: u32 = 18;
    /// `GTTCPHO_MAX`.
    pub const GTTCPHO_MAX: u16 = 0x7f;
    /// `TCPHO_SHIFT`: transport header offset for checksum (second dword).
    pub const TCPHO_SHIFT: u32 = 18;
    /// `TCPHO_MAX`.
    pub const TCPHO_MAX: u16 = 0x3ff;
    /// `TD1_MSS_SHIFT`: MSS position (11 bits) in the second dword.
    pub const MSS_SHIFT: u32 = 18;
    /// `TD1_IPv6_CS` (second dword).
    pub const IPV6_CS: u32 = 1 << 28;
    /// `TD1_IPv4_CS`.
    pub const IPV4_CS: u32 = 1 << 29;
    /// `TD1_TCP_CS`.
    pub const TCP_CS: u32 = 1 << 30;
    /// `TD1_UDP_CS`.
    pub const UDP_CS: u32 = 1 << 31;
}

/// `RTL_GSO_MAX_SIZE_V1`.
pub const GSO_MAX_SIZE_V1: u32 = 32000;
/// `RTL_GSO_MAX_SEGS_V1`.
pub const GSO_MAX_SEGS_V1: u32 = 24;
/// `RTL_GSO_MAX_SIZE_V2`.
pub const GSO_MAX_SIZE_V2: u32 = 64000;
/// `RTL_GSO_MAX_SEGS_V2`.
pub const GSO_MAX_SEGS_V2: u32 = 64;

/// A transmit descriptor (`struct TxDesc`).
#[derive(Debug, Clone, Copy, PartialEq, Eq, Default)]
pub struct TxDesc {
    /// First dword: `OWN`, `EOR`, `FS`, `LS`, offload bits, length.
    pub opts1: u32,
    /// Second dword: VLAN tag, csum-v2 bits.
    pub opts2: u32,
    /// Buffer bus address.
    pub addr: u64,
}

impl TxDesc {
    /// Encode to 16 bytes.
    #[inline]
    #[must_use]
    pub fn encode(&self) -> [u8; DESC_SIZE] {
        let mut b = [0u8; DESC_SIZE];
        put32(&mut b, 0, self.opts1);
        put32(&mut b, 4, self.opts2);
        put64(&mut b, 8, self.addr);
        b
    }
    /// Decode from 16 bytes.
    #[inline]
    #[must_use]
    pub fn decode(b: &[u8; DESC_SIZE]) -> Self {
        Self {
            opts1: le32(b, 0),
            opts2: le32(b, 4),
            addr: le64(b, 8),
        }
    }
    /// Is the descriptor owned by the NIC?
    #[inline(always)]
    #[must_use]
    pub const fn owned(&self) -> bool {
        self.opts1 & desc::OWN != 0
    }
    /// Is this the last descriptor of the ring?
    #[inline(always)]
    #[must_use]
    pub const fn ring_end(&self) -> bool {
        self.opts1 & desc::EOR != 0
    }
    /// First segment of a frame?
    #[inline(always)]
    #[must_use]
    pub const fn first(&self) -> bool {
        self.opts1 & desc::FS != 0
    }
    /// Last segment of a frame?
    #[inline(always)]
    #[must_use]
    pub const fn last(&self) -> bool {
        self.opts1 & desc::LS != 0
    }
    /// Buffer length.
    #[inline(always)]
    #[must_use]
    pub const fn len(&self) -> u32 {
        self.opts1 & LEN_MASK
    }
    /// Zero-length buffer?
    #[inline(always)]
    #[must_use]
    pub const fn is_empty(&self) -> bool {
        self.len() == 0
    }
    /// The VLAN tag to insert, if `TxVlanTag` is set (byte-swapped back).
    #[inline]
    #[must_use]
    pub const fn vlan(&self) -> Option<u16> {
        if self.opts2 & TX_VLAN_TAG != 0 {
            Some((self.opts2 as u16).swap_bytes())
        } else {
            None
        }
    }
}

/// Network and transport protocol of a frame, for checksum offload.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum L3 {
    /// IPv4 (`ETH_P_IP`).
    Ipv4,
    /// IPv6 (`ETH_P_IPV6`; csum-v2 chips only).
    Ipv6,
}

/// Transport protocol of a frame, for checksum offload.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum L4 {
    /// `IPPROTO_TCP`.
    Tcp,
    /// `IPPROTO_UDP`.
    Udp,
}

/// Hardware offload for one frame (what Linux derives from the `skb`).
#[derive(Debug, Clone, Copy, PartialEq, Eq, Default)]
pub enum TxOffload {
    /// None (`skb->ip_summed != CHECKSUM_PARTIAL`, no GSO).
    #[default]
    None,
    /// Insert the L4 checksum (`CHECKSUM_PARTIAL`). `transport_offset` is
    /// `skb_transport_offset()` and must be at most `TCPHO_MAX` on csum-v2
    /// chips; v1 chips ignore it and support IPv4 only.
    Checksum {
        /// Network protocol.
        l3: L3,
        /// Transport protocol.
        l4: L4,
        /// Offset of the transport header from the start of the frame.
        transport_offset: u16,
    },
    /// TCP segmentation (`gso_size != 0`). `mss` is at most [`TD_MSS_MAX`];
    /// `transport_offset` at most `GTTCPHO_MAX` on csum-v2 chips.
    Tso {
        /// Network protocol (`SKB_GSO_TCPV4`/`SKB_GSO_TCPV6`; v1 chips: IPv4 only).
        l3: L3,
        /// Offset of the TCP header from the start of the frame.
        transport_offset: u16,
        /// Segment size.
        mss: u16,
    },
}

/// The two option dwords every descriptor of a frame shares (`opts[2]` in
/// `rtl8169_start_xmit()`): `opts1` before `len`/`OWN`/`EOR`/`FS`/`LS`
/// are ORed in, `opts2` complete.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Default)]
pub struct TxOpts {
    /// `opts[0]`.
    pub opts1: u32,
    /// `opts[1]`.
    pub opts2: u32,
}

impl TxOpts {
    /// `rtl8169_tx_vlan_tag()` + `rtl8169_tso_csum_v1()`/`v2()`: the option
    /// dwords for `offload` with an optional VLAN tag, in the encoding
    /// `csum_v2` selects.
    pub fn new(offload: TxOffload, vlan: Option<u16>, csum_v2: bool) -> Result<Self, Invalid> {
        let mut o = Self {
            opts1: 0,
            opts2: vlan.map_or(0, |tag| TX_VLAN_TAG | u32::from(tag.swap_bytes())),
        };
        match offload {
            TxOffload::None => {}
            TxOffload::Checksum {
                l3,
                l4,
                transport_offset,
            } => {
                if csum_v2 {
                    if transport_offset > v2::TCPHO_MAX {
                        return Err(Invalid::TransportOffset(transport_offset));
                    }
                    o.opts2 |= match l3 {
                        L3::Ipv4 => v2::IPV4_CS,
                        L3::Ipv6 => v2::IPV6_CS,
                    };
                    o.opts2 |= match l4 {
                        L4::Tcp => v2::TCP_CS,
                        L4::Udp => v2::UDP_CS,
                    };
                    o.opts2 |= u32::from(transport_offset) << v2::TCPHO_SHIFT;
                } else {
                    if l3 == L3::Ipv6 {
                        return Err(Invalid::NotOnThisChip);
                    }
                    o.opts1 |= v1::IP_CS
                        | match l4 {
                            L4::Tcp => v1::TCP_CS,
                            L4::Udp => v1::UDP_CS,
                        };
                }
            }
            TxOffload::Tso {
                l3,
                transport_offset,
                mss,
            } => {
                if mss > TD_MSS_MAX {
                    return Err(Invalid::Mss(mss));
                }
                if csum_v2 {
                    if transport_offset > v2::GTTCPHO_MAX {
                        return Err(Invalid::TransportOffset(transport_offset));
                    }
                    o.opts1 |= match l3 {
                        L3::Ipv4 => v2::GTSENV4,
                        L3::Ipv6 => v2::GTSENV6,
                    };
                    o.opts1 |= u32::from(transport_offset) << v2::GTTCPHO_SHIFT;
                    o.opts2 |= u32::from(mss) << v2::MSS_SHIFT;
                } else {
                    if l3 == L3::Ipv6 {
                        return Err(Invalid::NotOnThisChip);
                    }
                    o.opts1 |= TD_LSO | (u32::from(mss) << v1::MSS_SHIFT);
                }
            }
        }
        Ok(o)
    }
}

/// `rtl8169_tx_map()`'s first dword for one buffer: the shared `opts1`,
/// the length, `RingEnd` on the last slot of the ring and `DescOwn` when
/// the descriptor is handed over immediately (fragments; the first
/// descriptor gets `OWN | FS` last, after the `dma_wmb()`).
#[inline(always)]
#[must_use]
pub const fn tx_opts1(opts1: u32, len: u32, ring_end: bool, own: bool) -> u32 {
    let mut v = opts1 | (len & LEN_MASK);
    if ring_end {
        v |= desc::EOR;
    }
    if own {
        v |= desc::OWN;
    }
    v
}

#[cfg(test)]
#[allow(clippy::decimal_bitwise_operands, clippy::needless_range_loop)]
mod tests {
    use super::*;
    use proptest::prelude::*;

    #[test]
    fn linux_constants() {
        let o = TxOpts::new(
            TxOffload::Checksum {
                l3: L3::Ipv4,
                l4: L4::Tcp,
                transport_offset: 34,
            },
            None,
            true,
        )
        .unwrap();
        assert_eq!(o.opts1, 0);
        assert_eq!(o.opts2, v2::IPV4_CS | v2::TCP_CS | (34 << 18));
        let o = TxOpts::new(
            TxOffload::Checksum {
                l3: L3::Ipv4,
                l4: L4::Udp,
                transport_offset: 34,
            },
            Some(0x0123),
            false,
        )
        .unwrap();
        assert_eq!(o.opts1, v1::IP_CS | v1::UDP_CS);
        assert_eq!(o.opts2, TX_VLAN_TAG | 0x2301);
        let o = TxOpts::new(
            TxOffload::Tso {
                l3: L3::Ipv6,
                transport_offset: 54,
                mss: 1440,
            },
            None,
            true,
        )
        .unwrap();
        assert_eq!(o.opts1, v2::GTSENV6 | (54 << 18));
        assert_eq!(o.opts2, 1440 << 18);
        let o = TxOpts::new(
            TxOffload::Tso {
                l3: L3::Ipv4,
                transport_offset: 34,
                mss: 1448,
            },
            None,
            false,
        )
        .unwrap();
        assert_eq!(o.opts1, TD_LSO | (1448 << 16));
        assert!(matches!(
            TxOpts::new(
                TxOffload::Tso {
                    l3: L3::Ipv4,
                    transport_offset: 0,
                    mss: 0x800
                },
                None,
                true
            ),
            Err(Invalid::Mss(0x800))
        ));
        assert!(matches!(
            TxOpts::new(
                TxOffload::Checksum {
                    l3: L3::Ipv6,
                    l4: L4::Tcp,
                    transport_offset: 0
                },
                None,
                false
            ),
            Err(Invalid::NotOnThisChip)
        ));
        assert_eq!(tx_opts1(0, 60, true, true), desc::OWN | desc::EOR | 60);
        let d = TxDesc {
            opts1: tx_opts1(0, 60, false, true) | desc::FS | desc::LS,
            opts2: TX_VLAN_TAG | 0x2301,
            addr: 0x1000,
        };
        assert!(d.owned() && d.first() && d.last() && !d.ring_end());
        assert_eq!((d.len(), d.vlan()), (60, Some(0x0123)));
    }

    proptest! {
        #[test]
        fn desc_roundtrip(opts1: u32, opts2: u32, addr: u64) {
            let d = TxDesc { opts1, opts2, addr };
            prop_assert_eq!(TxDesc::decode(&d.encode()), d);
        }
        #[test]
        fn opts1_keeps_length_and_flags(opts1 in 0u32..(1 << 12), len: u32, eor: bool, own: bool) {
            let v = tx_opts1(opts1 << 16, len, eor, own);
            prop_assert_eq!(v & LEN_MASK, len & LEN_MASK);
            prop_assert_eq!(v & desc::EOR != 0, eor);
            prop_assert_eq!(v & desc::OWN != 0, own);
        }
    }
}
