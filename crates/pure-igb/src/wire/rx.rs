//! Advanced receive descriptors (82576EB datasheet §7.1.5-7.1.6; Linux
//! `e1000_82575.h` `union e1000_adv_rx_desc`, `igb_main.c`
//! `igb_alloc_rx_buffers()`, `igb_rx_checksum()`, `igb_rx_hash()`,
//! `igb_cleanup_headers()`, `igb_process_skb_fields()`).
//!
//! The driver writes the read format ([`RxReadDesc`]: packet buffer
//! address, header buffer address) and the hardware overwrites it with the
//! write-back format ([`RxWriteback`]). The two share the `DD` bit: bit 0
//! of the third dword is the low bit of `hdr_addr` in the read format, so a
//! descriptor posted with an even header address reads as not done until
//! the hardware writes it back.

use pure_hw::bitfield;

use super::{DESC_SIZE, le16, le32, le64, put16, put32, put64};

/// Byte offset of `wb.upper.status_error`.
pub const STATUS_OFFSET: usize = 8;
/// Byte offset of `wb.upper.length`.
pub const LENGTH_OFFSET: usize = 12;

bitfield! {
    /// `wb.upper.status_error`: status in the low bits (`E1000_RXD_STAT_*`,
    /// `E1000_RXDADV_STAT_*`), errors in the high byte
    /// (`E1000_RXDEXT_STATERR_*`).
    pub struct RxStatErr(u32) {
        /// Descriptor done.
        DD: [0],
        /// End of packet.
        EOP: [1],
        /// Ignore checksum indication (`IXSM`).
        IXSM: [2],
        /// VLAN packet (`VP`): the tag is in `vlan`.
        VP: [3],
        /// UDP checksum calculated (`UDPCS`).
        UDPCS: [4],
        /// TCP checksum calculated (`TCPCS`).
        TCPCS: [5],
        /// IPv4 checksum calculated (`IPCS`).
        IPCS: [6],
        /// Passed in-exact filter (`PIF`).
        PIF: [7],
        /// Dynamic interrupt (`DYNINT`).
        DYNINT: [11],
        /// Timestamp in packet (`E1000_RXDADV_STAT_TSIP`).
        TSIP: [15],
        /// Timestamp taken (`E1000_RXDADV_STAT_TS`).
        TS: [16],
        /// Loopback (`E1000_RXDEXT_STATERR_LB`).
        LB: [18],
        /// Header buffer overflow (`HBO`).
        HBO: [23],
        /// CRC error (`E1000_RXDEXT_STATERR_CE`).
        CE: [24],
        /// Symbol error (`SE`).
        SE: [25],
        /// Sequence error (`SEQ`).
        SEQ: [26],
        /// Carrier extension error (`CXE`).
        CXE: [28],
        /// TCP/UDP checksum error (`TCPE`).
        TCPE: [29],
        /// IP checksum error (`IPE`).
        IPE: [30],
        /// Rx data error (`RXE`).
        RXE: [31],
    }
}

impl RxStatErr {
    /// `E1000_RXDEXT_ERR_FRAME_ERR_MASK`: `CE | SE | SEQ | CXE | RXE`.
    pub const FRAME_ERR_MASK: Self = Self(0)
        .with(Self::CE, 1)
        .with(Self::SE, 1)
        .with(Self::SEQ, 1)
        .with(Self::CXE, 1)
        .with(Self::RXE, 1);

    /// `igb_cleanup_headers()`'s drop test.
    #[inline(always)]
    #[must_use]
    pub const fn is_frame_error(self) -> bool {
        self.0 & Self::FRAME_ERR_MASK.0 != 0
    }
}

/// `igb_rx_checksum()`'s verdict.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum RxChecksum {
    /// No verdict: `IXSM` set, or neither `TCPCS` nor `UDPCS`
    /// (`CHECKSUM_NONE`).
    None,
    /// `TCPE` or `IPE` reported (the frame is still delivered).
    Bad,
    /// The L4 checksum was verified (`CHECKSUM_UNNECESSARY`).
    Good,
}

/// `igb_rx_checksum()`: `IXSM` means no verdict; `TCPE`/`IPE` mean a bad
/// checksum ("let the stack verify checksum errors"), except the 82576
/// erratum (`IGB_RING_FLAG_RX_SCTP_CSUM`: "the TCPE aka L4E bit is set
/// incorrectly on 64 byte (60 byte w/o crc) packets", so a 60-byte frame
/// on such a ring gets no verdict rather than a bad one); otherwise
/// `TCPCS`/`UDPCS` mean verified. Linux checks the errors before the
/// verified bits, and so does this.
#[inline]
#[must_use]
pub const fn rx_checksum_verdict(se: RxStatErr, len: u16, sctp_quirk: bool) -> RxChecksum {
    if se.is_set(RxStatErr::IXSM) {
        return RxChecksum::None;
    }
    if se.is_set(RxStatErr::TCPE) || se.is_set(RxStatErr::IPE) {
        if sctp_quirk && len == 60 {
            return RxChecksum::None;
        }
        return RxChecksum::Bad;
    }
    if se.is_set(RxStatErr::TCPCS) || se.is_set(RxStatErr::UDPCS) {
        return RxChecksum::Good;
    }
    RxChecksum::None
}

/// `E1000_RXDADV_PKTTYPE_*`: bits of `pkt_info >> 4`.
pub mod pkt_type {
    /// IPv4 header.
    pub const IPV4: u16 = 0x0001;
    /// IPv4 with options.
    pub const IPV4_EX: u16 = 0x0002;
    /// IPv6 header.
    pub const IPV6: u16 = 0x0004;
    /// IPv6 with extensions.
    pub const IPV6_EX: u16 = 0x0008;
    /// TCP.
    pub const TCP: u16 = 0x0010;
    /// UDP.
    pub const UDP: u16 = 0x0020;
    /// SCTP.
    pub const SCTP: u16 = 0x0040;
    /// NFS.
    pub const NFS: u16 = 0x0080;
    /// Matched an EType filter (`ETQF`); the filter index is in bits 2:0.
    pub const ETQF_MATCH: u16 = 0x0800;
}

/// `E1000_RSS_TYPE_*`: the hash type in `pkt_info` bits 3:0.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum RssType {
    /// No hash.
    None,
    /// TCP over IPv4 (L4 hash).
    TcpIpv4,
    /// IPv4 (L3 hash).
    Ipv4,
    /// TCP over IPv6 (L4).
    TcpIpv6,
    /// IPv6 with extensions (L3).
    Ipv6Ex,
    /// IPv6 (L3).
    Ipv6,
    /// TCP over IPv6 with extensions (L4).
    TcpIpv6Ex,
    /// UDP over IPv4 (L4).
    UdpIpv4,
    /// UDP over IPv6 (L4).
    UdpIpv6,
    /// UDP over IPv6 with extensions (L4).
    UdpIpv6Ex,
    /// Reserved encodings 10..16.
    Reserved(u8),
}

impl RssType {
    /// From the four `RSSTYPE` bits.
    #[inline]
    #[must_use]
    pub const fn from_bits(b: u16) -> Self {
        match b & 0xF {
            0 => Self::None,
            1 => Self::TcpIpv4,
            2 => Self::Ipv4,
            3 => Self::TcpIpv6,
            4 => Self::Ipv6Ex,
            5 => Self::Ipv6,
            6 => Self::TcpIpv6Ex,
            7 => Self::UdpIpv4,
            8 => Self::UdpIpv6,
            9 => Self::UdpIpv6Ex,
            n => Self::Reserved(n as u8),
        }
    }
    /// The four bits.
    #[inline]
    #[must_use]
    pub const fn bits(self) -> u16 {
        match self {
            Self::None => 0,
            Self::TcpIpv4 => 1,
            Self::Ipv4 => 2,
            Self::TcpIpv6 => 3,
            Self::Ipv6Ex => 4,
            Self::Ipv6 => 5,
            Self::TcpIpv6Ex => 6,
            Self::UdpIpv4 => 7,
            Self::UdpIpv6 => 8,
            Self::UdpIpv6Ex => 9,
            Self::Reserved(n) => n as u16 & 0xF,
        }
    }
    /// `igb_rss_type()`: is this an L4 hash (`E1000_RSS_L4_TYPES_MASK`)
    /// rather than L3?
    #[inline]
    #[must_use]
    pub const fn is_l4(self) -> bool {
        matches!(
            self,
            Self::TcpIpv4
                | Self::TcpIpv6
                | Self::TcpIpv6Ex
                | Self::UdpIpv4
                | Self::UdpIpv6
                | Self::UdpIpv6Ex
        )
    }
}

/// The read format: what the driver posts (`igb_alloc_rx_buffers()`).
#[derive(Debug, Clone, Copy, PartialEq, Eq, Default)]
pub struct RxReadDesc {
    /// Packet buffer address (`read.pkt_addr`).
    pub pkt_addr: u64,
    /// Header buffer address (`read.hdr_addr`), 0 without header split.
    /// Bit 0 doubles as `DD`, so it must be even.
    pub hdr_addr: u64,
}

impl RxReadDesc {
    /// The 16 bytes. `hdr_addr`'s bit 0 is cleared so the descriptor does
    /// not read as done.
    #[inline]
    #[must_use]
    pub fn encode(&self) -> [u8; DESC_SIZE] {
        let mut b = [0u8; DESC_SIZE];
        put64(&mut b, 0, self.pkt_addr);
        put64(&mut b, 8, self.hdr_addr & !1);
        b
    }
    /// From 16 bytes.
    #[inline]
    #[must_use]
    pub fn decode(b: &[u8; DESC_SIZE]) -> Self {
        Self {
            pkt_addr: le64(b, 0),
            hdr_addr: le64(b, 8),
        }
    }
}

/// `igb_alloc_rx_buffers()`: a single-buffer read descriptor.
#[inline]
#[must_use]
pub fn rx_read_desc(pkt_addr: u64) -> [u8; DESC_SIZE] {
    RxReadDesc {
        pkt_addr,
        hdr_addr: 0,
    }
    .encode()
}

/// The write-back format (`union e1000_adv_rx_desc.wb`).
#[derive(Debug, Clone, Copy, PartialEq, Eq, Default)]
pub struct RxWriteback {
    /// `lower.lo_dword.hs_rss.pkt_info`: RSS type in bits 3:0, packet
    /// type (`pkt_type::*`) above.
    pub pkt_info: u16,
    /// `lower.lo_dword.hs_rss.hdr_info`: header length in bits 14:5
    /// (`E1000_RXDADV_HDRBUFLEN_SHIFT`), `SPH` in bit 15.
    pub hdr_info: u16,
    /// `lower.hi_dword`: the RSS hash (`RXCSUM.PCSD` set), or
    /// `ip_id | csum << 16` otherwise.
    pub rss: u32,
    /// `upper.status_error`.
    pub status_error: RxStatErr,
    /// `upper.length`: bytes written to the packet buffer.
    pub length: u16,
    /// `upper.vlan`: the stripped 802.1Q tag when `VP`.
    pub vlan: u16,
}

impl RxWriteback {
    /// The RSS hash type.
    #[inline]
    #[must_use]
    pub const fn rss_type(&self) -> RssType {
        RssType::from_bits(self.pkt_info)
    }
    /// The packet type bits (`pkt_type::*`).
    #[inline]
    #[must_use]
    pub const fn pkt_type(&self) -> u16 {
        self.pkt_info >> 4
    }
    /// Header length from `hdr_info` (`E1000_RXDADV_HDRBUFLEN_MASK`).
    #[inline]
    #[must_use]
    pub const fn hdr_len(&self) -> u16 {
        (self.hdr_info & 0x7FE0) >> 5
    }
    /// Split header present (`E1000_RXDADV_SPH`).
    #[inline]
    #[must_use]
    pub const fn sph(&self) -> bool {
        self.hdr_info & 0x8000 != 0
    }
    /// `ip_id` when the hash is not reported.
    #[inline]
    #[must_use]
    pub const fn ip_id(&self) -> u16 {
        self.rss as u16
    }
    /// `csum` when the hash is not reported.
    #[inline]
    #[must_use]
    pub const fn csum(&self) -> u16 {
        (self.rss >> 16) as u16
    }

    /// The 16 bytes.
    #[inline]
    #[must_use]
    pub fn encode(&self) -> [u8; DESC_SIZE] {
        let mut b = [0u8; DESC_SIZE];
        put16(&mut b, 0, self.pkt_info);
        put16(&mut b, 2, self.hdr_info);
        put32(&mut b, 4, self.rss);
        put32(&mut b, STATUS_OFFSET, self.status_error.0);
        put16(&mut b, LENGTH_OFFSET, self.length);
        put16(&mut b, 14, self.vlan);
        b
    }
    /// From 16 bytes.
    #[inline]
    #[must_use]
    pub fn decode(b: &[u8; DESC_SIZE]) -> Self {
        Self {
            pkt_info: le16(b, 0),
            hdr_info: le16(b, 2),
            rss: le32(b, 4),
            status_error: RxStatErr(le32(b, STATUS_OFFSET)),
            length: le16(b, LENGTH_OFFSET),
            vlan: le16(b, 14),
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use proptest::prelude::*;

    #[test]
    fn linux_constants() {
        assert_eq!(RxStatErr(0).with(RxStatErr::DD, 1).0, 0x01);
        assert_eq!(RxStatErr(0).with(RxStatErr::EOP, 1).0, 0x02);
        assert_eq!(RxStatErr(0).with(RxStatErr::IXSM, 1).0, 0x04);
        assert_eq!(RxStatErr(0).with(RxStatErr::VP, 1).0, 0x08);
        assert_eq!(RxStatErr(0).with(RxStatErr::UDPCS, 1).0, 0x10);
        assert_eq!(RxStatErr(0).with(RxStatErr::TCPCS, 1).0, 0x20);
        assert_eq!(RxStatErr(0).with(RxStatErr::TS, 1).0, 0x10000);
        assert_eq!(RxStatErr(0).with(RxStatErr::TSIP, 1).0, 0x08000);
        assert_eq!(RxStatErr(0).with(RxStatErr::LB, 1).0, 0x0004_0000);
        assert_eq!(RxStatErr(0).with(RxStatErr::CE, 1).0, 0x0100_0000);
        assert_eq!(RxStatErr(0).with(RxStatErr::SE, 1).0, 0x0200_0000);
        assert_eq!(RxStatErr(0).with(RxStatErr::SEQ, 1).0, 0x0400_0000);
        assert_eq!(RxStatErr(0).with(RxStatErr::CXE, 1).0, 0x1000_0000);
        assert_eq!(RxStatErr(0).with(RxStatErr::TCPE, 1).0, 0x2000_0000);
        assert_eq!(RxStatErr(0).with(RxStatErr::IPE, 1).0, 0x4000_0000);
        assert_eq!(RxStatErr(0).with(RxStatErr::RXE, 1).0, 0x8000_0000);
        assert_eq!(RxStatErr::FRAME_ERR_MASK.0, 0x9700_0000);
        // read desc never reads as done
        let d = rx_read_desc(0x1000);
        assert!(!RxStatErr(le32(&d, STATUS_OFFSET)).is_set(RxStatErr::DD));
        assert_eq!(RxReadDesc::decode(&d).pkt_addr, 0x1000);
        assert_eq!(
            RxReadDesc {
                pkt_addr: 1,
                hdr_addr: 0x2001
            }
            .encode()[8],
            0
        );
    }

    #[test]
    fn checksum_verdicts_follow_igb_rx_checksum() {
        let se = |bits: u32| RxStatErr(bits);
        assert_eq!(
            rx_checksum_verdict(se(0x04 | 0x20), 64, false),
            RxChecksum::None
        );
        assert_eq!(rx_checksum_verdict(se(0x03), 64, false), RxChecksum::None);
        assert_eq!(rx_checksum_verdict(se(0x23), 64, false), RxChecksum::Good);
        assert_eq!(rx_checksum_verdict(se(0x13), 64, false), RxChecksum::Good);
        assert_eq!(
            rx_checksum_verdict(se(0x23 | 0x2000_0000), 64, false),
            RxChecksum::Bad
        );
        assert_eq!(
            rx_checksum_verdict(se(0x23 | 0x4000_0000), 64, false),
            RxChecksum::Bad
        );
        // 82576 SCTP erratum: a 60-byte frame's TCPE gives no verdict.
        assert_eq!(
            rx_checksum_verdict(se(0x23 | 0x2000_0000), 60, true),
            RxChecksum::None
        );
        // An error without TCPCS/UDPCS is still an error (Linux order).
        assert_eq!(
            rx_checksum_verdict(se(0x4000_0003), 64, false),
            RxChecksum::Bad
        );
        assert_eq!(
            rx_checksum_verdict(se(0x23 | 0x2000_0000), 61, true),
            RxChecksum::Bad
        );
        assert_eq!(
            rx_checksum_verdict(se(0x23 | 0x2000_0000), 60, false),
            RxChecksum::Bad
        );
        assert!(RssType::TcpIpv4.is_l4());
        assert!(!RssType::Ipv4.is_l4());
        assert_eq!(RssType::from_bits(12), RssType::Reserved(12));
    }

    proptest! {
        #[test]
        fn writeback_roundtrip(pkt_info: u16, hdr_info: u16, rss: u32, se: u32, length: u16, vlan: u16) {
            let w = RxWriteback { pkt_info, hdr_info, rss, status_error: RxStatErr(se), length, vlan };
            prop_assert_eq!(RxWriteback::decode(&w.encode()), w);
            prop_assert_eq!(w.rss_type().bits(), pkt_info & 0xF);
            prop_assert_eq!(w.hdr_len(), (hdr_info & 0x7FE0) >> 5);
        }

        #[test]
        fn read_roundtrip(pkt: u64, hdr: u64) {
            let r = RxReadDesc { pkt_addr: pkt, hdr_addr: hdr & !1 };
            prop_assert_eq!(RxReadDesc::decode(&r.encode()), r);
        }
    }
}
