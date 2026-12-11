//! Advanced receive descriptors (82599 datasheet §7.1.6; Linux
//! `ixgbe_type.h` `union ixgbe_adv_rx_desc`, `IXGBE_RXD_STAT_*`,
//! `IXGBE_RXDADV_ERR_*`; `ixgbe_main.c` `ixgbe_rx_checksum()`,
//! `ixgbe_rx_hash()`, `ixgbe_cleanup_headers()`).
//!
//! The byte layout (read format: packet and header buffer addresses;
//! write-back: `pkt_info`, `hdr_info`, RSS hash, `status_error`, length,
//! VLAN) is `intel_eth::desc::rx`'s; the status and error bits are not:
//! ixgbe moved the error byte (`TCPE` 30, `IPE` 31, `CE` 24, `LE` 25, `PE`
//! 27, `OSE` 28, `USE` 29) and calls `TCPCS` `L4CS`. Those are
//! [`RxStatErr`] here, and the checksum verdict follows ixgbe's rules.

use hw::bitfield;

pub use intel_eth::desc::rx::{
    LENGTH_OFFSET, RssType, RxChecksum, RxReadDesc, RxWriteback, STATUS_OFFSET, rx_read_desc,
};

bitfield! {
    /// `wb.upper.status_error`: status in bits 19:0 (`IXGBE_RXD_STAT_*`),
    /// errors in 31:20 (`IXGBE_RXDADV_ERR_*`).
    pub struct RxStatErr(u32) {
        /// Descriptor done (`IXGBE_RXD_STAT_DD`).
        DD: [0],
        /// End of packet (`IXGBE_RXD_STAT_EOP`).
        EOP: [1],
        /// Flow director match (`IXGBE_RXD_STAT_FLM`).
        FLM: [2],
        /// VLAN packet: the tag is in `vlan` (`IXGBE_RXD_STAT_VP`).
        VP: [3],
        /// UDP checksum calculated (`IXGBE_RXD_STAT_UDPCS`).
        UDPCS: [4],
        /// L4 checksum calculated (`IXGBE_RXD_STAT_L4CS`).
        L4CS: [5],
        /// IP checksum calculated (`IXGBE_RXD_STAT_IPCS`).
        IPCS: [6],
        /// Passed in-exact filter (`IXGBE_RXD_STAT_PIF`).
        PIF: [7],
        /// Outer IP checksum calculated (`IXGBE_RXD_STAT_OUTERIPCS`).
        OUTERIPCS: [8],
        /// Dynamic / low-latency interrupt (`IXGBE_RXD_STAT_DYNINT`).
        DYNINT: [11],
        /// Timestamp in packet buffer (`IXGBE_RXD_STAT_TSIP`).
        TSIP: [15],
        /// Timestamp taken (`IXGBE_RXD_STAT_TS`).
        TS: [16],
        /// Security processing (`IXGBE_RXD_STAT_SECP`).
        SECP: [17],
        /// Loopback (`IXGBE_RXD_STAT_LB`).
        LB: [18],
        /// Flow director errors (`IXGBE_RXDADV_ERR_FCERR`).
        FDIR_ERR: [20..23],
        /// Header buffer overflow (`IXGBE_RXDADV_ERR_HBO`).
        HBO: [23],
        /// CRC error (`IXGBE_RXDADV_ERR_CE`).
        CE: [24],
        /// Length error (`IXGBE_RXDADV_ERR_LE`).
        LE: [25],
        /// Outer IP header error (`IXGBE_RXDADV_ERR_OUTERIPER`).
        OUTERIPER: [26],
        /// Packet error (`IXGBE_RXDADV_ERR_PE`).
        PE: [27],
        /// Oversize (`IXGBE_RXDADV_ERR_OSE`).
        OSE: [28],
        /// Undersize (`IXGBE_RXDADV_ERR_USE`).
        USE: [29],
        /// TCP/UDP checksum error (`IXGBE_RXDADV_ERR_TCPE`).
        TCPE: [30],
        /// IP checksum error (`IXGBE_RXDADV_ERR_IPE`).
        IPE: [31],
    }
}

impl RxStatErr {
    /// `IXGBE_RXDADV_ERR_FRAME_ERR_MASK`: `CE | LE | PE | OSE | USE` (the
    /// IPsec errors alias `PE`/`OSE`).
    pub const FRAME_ERR_MASK: Self = Self(0)
        .with(Self::CE, 1)
        .with(Self::LE, 1)
        .with(Self::PE, 1)
        .with(Self::OSE, 1)
        .with(Self::USE, 1);

    /// `ixgbe_cleanup_headers()`'s drop test (`IXGBE_RXDADV_ERR_FRAME_ERR_MASK`).
    #[inline(always)]
    #[must_use]
    pub const fn is_frame_error(self) -> bool {
        self.0 & Self::FRAME_ERR_MASK.0 != 0
    }
}

/// `IXGBE_RXDADV_PKTTYPE_*`: bits of `pkt_info` (unshifted, as Linux
/// tests them).
pub mod pkt_type {
    /// IPv4 header (`IXGBE_RXDADV_PKTTYPE_IPV4`).
    pub const IPV4: u16 = 0x0010;
    /// IPv4 with options.
    pub const IPV4_EX: u16 = 0x0020;
    /// IPv6 header.
    pub const IPV6: u16 = 0x0040;
    /// IPv6 with extensions.
    pub const IPV6_EX: u16 = 0x0080;
    /// TCP.
    pub const TCP: u16 = 0x0100;
    /// UDP (`IXGBE_RXDADV_PKTTYPE_UDP`).
    pub const UDP: u16 = 0x0200;
    /// SCTP.
    pub const SCTP: u16 = 0x0400;
    /// VXLAN (`IXGBE_RXDADV_PKTTYPE_VXLAN`, NFS on 82599).
    pub const VXLAN: u16 = 0x0800;
    /// The packet type is an `ETQF` filter index (`IXGBE_RXDADV_PKTTYPE_ETQF`).
    pub const ETQF: u16 = 0x8000;
}

/// `ixgbe_rx_hash()`: is this an L4 hash (`IXGBE_RSS_L4_TYPES_MASK`:
/// TCP and UDP over IPv4 and IPv6, but not the "with extensions" types)?
#[inline]
#[must_use]
pub const fn rss_is_l4(t: RssType) -> bool {
    matches!(
        t,
        RssType::TcpIpv4 | RssType::UdpIpv4 | RssType::TcpIpv6 | RssType::UdpIpv6
    )
}

/// `ixgbe_rx_checksum()` with `NETIF_F_RXCSUM` on:
///
/// 1. `IPCS` and `IPE`: a bad IP header checksum;
/// 2. no `L4CS`: no verdict;
/// 3. `TCPE`: bad, except the 82599 erratum ("UDP frames with a 0
///    checksum can be marked as checksum errors": a UDP frame on a ring
///    with `udp_zero_err` gets no verdict);
/// 4. otherwise verified, unless it is a VXLAN frame whose outer header
///    was checked (`OUTERIPCS`) and found bad (`OUTERIPER`): no verdict.
#[inline]
#[must_use]
pub const fn rx_checksum_verdict(se: RxStatErr, pkt_info: u16, udp_zero_err: bool) -> RxChecksum {
    if se.is_set(RxStatErr::IPCS) && se.is_set(RxStatErr::IPE) {
        return RxChecksum::Bad;
    }
    if !se.is_set(RxStatErr::L4CS) {
        return RxChecksum::None;
    }
    if se.is_set(RxStatErr::TCPE) {
        if pkt_info & pkt_type::UDP != 0 && udp_zero_err {
            return RxChecksum::None;
        }
        return RxChecksum::Bad;
    }
    if pkt_info & pkt_type::VXLAN != 0
        && se.is_set(RxStatErr::OUTERIPCS)
        && se.is_set(RxStatErr::OUTERIPER)
    {
        return RxChecksum::None;
    }
    RxChecksum::Good
}

#[cfg(test)]
mod tests {
    use super::*;
    use proptest::prelude::*;

    #[test]
    fn linux_constants() {
        let b = |f| RxStatErr(0).with(f, 1).0;
        assert_eq!(b(RxStatErr::DD), 0x01);
        assert_eq!(b(RxStatErr::VP), 0x08);
        assert_eq!(b(RxStatErr::L4CS), 0x20);
        assert_eq!(b(RxStatErr::IPCS), 0x40);
        assert_eq!(b(RxStatErr::TS), 0x10000);
        assert_eq!(b(RxStatErr::LB), 0x40000);
        assert_eq!(b(RxStatErr::HBO), 0x0080_0000);
        assert_eq!(b(RxStatErr::CE), 0x0100_0000);
        assert_eq!(b(RxStatErr::LE), 0x0200_0000);
        assert_eq!(b(RxStatErr::OUTERIPER), 0x0400_0000);
        assert_eq!(b(RxStatErr::PE), 0x0800_0000);
        assert_eq!(b(RxStatErr::OSE), 0x1000_0000);
        assert_eq!(b(RxStatErr::USE), 0x2000_0000);
        assert_eq!(b(RxStatErr::TCPE), 0x4000_0000);
        assert_eq!(b(RxStatErr::IPE), 0x8000_0000);
        assert_eq!(RxStatErr::FRAME_ERR_MASK.0, 0x3B00_0000);
        assert!(rss_is_l4(RssType::UdpIpv6));
        assert!(!rss_is_l4(RssType::TcpIpv6Ex));
    }

    #[test]
    fn checksum_verdicts() {
        use RxStatErr as S;
        let se =
            |bits: &[hw::bits::Field<u32>]| bits.iter().fold(RxStatErr(1), |s, f| s.with(*f, 1));
        assert_eq!(
            rx_checksum_verdict(se(&[S::IPCS, S::IPE]), 0, false),
            RxChecksum::Bad
        );
        assert_eq!(
            rx_checksum_verdict(se(&[S::IPCS]), 0, false),
            RxChecksum::None
        );
        assert_eq!(
            rx_checksum_verdict(se(&[S::IPCS, S::L4CS]), 0, false),
            RxChecksum::Good
        );
        assert_eq!(
            rx_checksum_verdict(se(&[S::L4CS, S::TCPE]), pkt_type::TCP, true),
            RxChecksum::Bad
        );
        assert_eq!(
            rx_checksum_verdict(se(&[S::L4CS, S::TCPE]), pkt_type::UDP, true),
            RxChecksum::None
        );
        assert_eq!(
            rx_checksum_verdict(se(&[S::L4CS, S::TCPE]), pkt_type::UDP, false),
            RxChecksum::Bad
        );
        assert_eq!(
            rx_checksum_verdict(
                se(&[S::L4CS, S::OUTERIPCS, S::OUTERIPER]),
                pkt_type::VXLAN,
                false
            ),
            RxChecksum::None
        );
    }

    proptest! {
        /// The verdict is Good only with L4CS and neither error bit (and
        /// never an IP error that was checked).
        #[test]
        fn good_needs_l4cs_and_no_error(raw: u32, pkt: u16, quirk: bool) {
            let se = RxStatErr(raw);
            let v = rx_checksum_verdict(se, pkt, quirk);
            if v == RxChecksum::Good {
                prop_assert!(se.is_set(RxStatErr::L4CS) && !se.is_set(RxStatErr::TCPE));
                prop_assert!(!(se.is_set(RxStatErr::IPCS) && se.is_set(RxStatErr::IPE)));
            }
            if v == RxChecksum::Bad {
                prop_assert!(se.is_set(RxStatErr::TCPE) || se.is_set(RxStatErr::IPE));
            }
        }
    }
}
