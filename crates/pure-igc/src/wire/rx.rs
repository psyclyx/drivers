//! Advanced receive descriptors and the inline timestamp header (Linux
//! `igc_base.h` `union igc_adv_rx_desc`; `igc_main.c`
//! `igc_alloc_rx_buffers()`, `igc_clean_rx_irq()`, `igc_rx_checksum()`,
//! `igc_rx_hash()`, `igc_rx_vlan()`, `igc_cleanup_headers()`; `igc.h`
//! `struct igc_inline_rx_tstamps`).
//!
//! The driver writes the read format ([`RxReadDesc`]) and the hardware
//! overwrites it with the write-back format ([`RxWriteback`]). Unlike igb,
//! Linux's igc tells a completed descriptor by a non-zero `wb.upper.length`
//! (bytes 12..14, inside the read format's `hdr_addr`), not by `DD`:
//! posting a buffer with a zero header address leaves the length zero
//! until the hardware writes back.

use pure_hw::bitfield;

use super::{DESC_SIZE, le16, le32, le64, put16, put32, put64};

/// Byte offset of `wb.upper.status_error`.
pub const STATUS_OFFSET: usize = 8;
/// Byte offset of `wb.upper.length`: non-zero means written back.
pub const LENGTH_OFFSET: usize = 12;
/// `IGC_TS_HDR_LEN`: bytes of inline timestamp ahead of the frame when
/// `TSIP` is set.
pub const TS_HDR_LEN: u16 = 16;

bitfield! {
    /// `wb.upper.status_error` (`IGC_RXD_STAT_*`, `IGC_RXDADV_STAT_*`,
    /// `IGC_RXDEXT_STATERR_*`).
    pub struct RxStatErr(u32) {
        /// Descriptor done.
        DD: [0],
        /// End of packet.
        EOP: [1],
        /// Ignore checksum indication.
        IXSM: [2],
        /// VLAN packet: the tag is in `vlan`.
        VP: [3],
        /// UDP checksum calculated.
        UDPCS: [4],
        /// TCP checksum calculated.
        TCPCS: [5],
        /// IPv4 checksum calculated.
        IPCS: [6],
        /// Passed in-exact filter.
        PIF: [7],
        /// Frame-preemption `SMD` type (`IGC_RXDADV_STAT_SMD_TYPE_MASK`).
        SMD_TYPE: [13..15],
        /// Timestamp in packet buffer (`IGC_RXDADV_STAT_TSIP`).
        TSIP: [15],
        /// Loopback (`IGC_RXDEXT_STATERR_LB`).
        LB: [18],
        /// TCP/UDP checksum error (`IGC_RXDEXT_STATERR_L4E`).
        L4E: [29],
        /// IP checksum error (`IGC_RXDEXT_STATERR_IPE`).
        IPE: [30],
        /// Rx data error (`IGC_RXDEXT_STATERR_RXE`), the only frame error
        /// igc drops on.
        RXE: [31],
    }
}

impl RxStatErr {
    /// `igc_cleanup_headers()`'s drop test: `RXE` (igb also drops on
    /// `CE`/`SE`/`SEQ`/`CXE`; the I225 folds them into `RXE`).
    #[inline(always)]
    #[must_use]
    pub const fn is_frame_error(self) -> bool {
        self.is_set(Self::RXE)
    }
}

/// `igc_rx_checksum()`'s verdict.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum RxChecksum {
    /// No verdict: `IXSM`, checksum offload off, or neither `TCPCS` nor
    /// `UDPCS` (`CHECKSUM_NONE`).
    None,
    /// `L4E` or `IPE` reported ("let the stack verify checksum errors";
    /// the frame is still delivered and Linux counts `csum_err`).
    Bad,
    /// The L4 checksum was verified (`CHECKSUM_UNNECESSARY`).
    Good,
}

/// `igc_rx_checksum()`: `IXSM` means no verdict; `L4E`/`IPE` a bad one;
/// otherwise `TCPCS`/`UDPCS` mean verified. Errors are checked before the
/// verified bits, as Linux does. (Linux's SCTP-60-byte exception hangs
/// off `IGC_RING_FLAG_RX_SCTP_CSUM`, which igc never sets, so it is not
/// here; it only affects the `csum_err` count anyway.)
#[inline]
#[must_use]
pub const fn rx_checksum_verdict(se: RxStatErr) -> RxChecksum {
    if se.is_set(RxStatErr::IXSM) {
        return RxChecksum::None;
    }
    if se.is_set(RxStatErr::L4E) || se.is_set(RxStatErr::IPE) {
        return RxChecksum::Bad;
    }
    if se.is_set(RxStatErr::TCPCS) || se.is_set(RxStatErr::UDPCS) {
        return RxChecksum::Good;
    }
    RxChecksum::None
}

/// Packet type bits of `pkt_info >> 4` (same encoding as igb's
/// `E1000_RXDADV_PKTTYPE_*`).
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
    /// Matched an EType filter.
    pub const ETQF_MATCH: u16 = 0x0800;
}

/// `enum igc_rss_type_num`: the hash type in `pkt_info` bits 3:0.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum RssType {
    /// `IGC_RSS_TYPE_NO_HASH`.
    None,
    /// TCP over IPv4 (L4).
    TcpIpv4,
    /// IPv4 (L3).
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
    /// 10..16, "Reserved by HW" (`PKT_HASH_TYPE_NONE`).
    Reserved(u8),
}

impl RssType {
    /// From the four `RSSTYPE` bits (`igc_rss_type()`).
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
    /// `igc_rss_type_table[]`: is this an L4 hash?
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
    /// Does the hardware report a usable hash (`PKT_HASH_TYPE_L2` and up,
    /// not the reserved encodings)?
    #[inline]
    #[must_use]
    pub const fn has_hash(self) -> bool {
        !matches!(self, Self::None | Self::Reserved(_))
    }
}

/// The read format (`igc_alloc_rx_buffers()`).
#[derive(Debug, Clone, Copy, PartialEq, Eq, Default)]
pub struct RxReadDesc {
    /// Packet buffer address (`read.pkt_addr`).
    pub pkt_addr: u64,
    /// Header buffer address (`read.hdr_addr`), 0 without header split.
    /// Its bytes 4..6 are the write-back length, so it must be 0 for the
    /// length test to work.
    pub hdr_addr: u64,
}

impl RxReadDesc {
    /// The 16 bytes.
    #[inline]
    #[must_use]
    pub fn encode(&self) -> [u8; DESC_SIZE] {
        let mut b = [0u8; DESC_SIZE];
        put64(&mut b, 0, self.pkt_addr);
        put64(&mut b, 8, self.hdr_addr);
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

/// `igc_alloc_rx_buffers()`: a single-buffer read descriptor, with the
/// write-back length (and every status bit) zero.
#[inline]
#[must_use]
pub fn rx_read_desc(pkt_addr: u64) -> [u8; DESC_SIZE] {
    RxReadDesc {
        pkt_addr,
        hdr_addr: 0,
    }
    .encode()
}

/// The write-back format (`union igc_adv_rx_desc.wb`).
#[derive(Debug, Clone, Copy, PartialEq, Eq, Default)]
pub struct RxWriteback {
    /// `pkt_info`: RSS type in bits 3:0, packet type above.
    pub pkt_info: u16,
    /// `hdr_info`: split header length, `SPH`.
    pub hdr_info: u16,
    /// The RSS hash (`RXCSUM.PCSD` set), or `ip_id | csum << 16`.
    pub rss: u32,
    /// `upper.status_error`.
    pub status_error: RxStatErr,
    /// `upper.length`: bytes written to the packet buffer (including the
    /// inline timestamp when `TSIP`).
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

/// One `SYSTIM` sample: `SYSTIML` nanoseconds, `SYSTIMH` seconds.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Default)]
pub struct Systim {
    /// Seconds (`SYSTIMH`).
    pub secs: u32,
    /// Nanoseconds (`SYSTIML`).
    pub nsecs: u32,
}

/// `struct igc_inline_rx_tstamps`: the 16 bytes at the head of a packet
/// buffer whose descriptor has `TSIP` ("Timer1 SYSTIML | Timer1 SYSTIMH |
/// Timer0 SYSTIML | Timer0 SYSTIMH", little endian).
#[derive(Debug, Clone, Copy, PartialEq, Eq, Default)]
pub struct RxTimestamps {
    /// Timer 1 (free running).
    pub timer1: Systim,
    /// Timer 0 (the PHC).
    pub timer0: Systim,
}

impl RxTimestamps {
    /// Decode the header bytes.
    #[inline]
    #[must_use]
    pub fn decode(b: &[u8; TS_HDR_LEN as usize]) -> Self {
        Self {
            timer1: Systim {
                nsecs: le32(b, 0),
                secs: le32(b, 4),
            },
            timer0: Systim {
                nsecs: le32(b, 8),
                secs: le32(b, 12),
            },
        }
    }
    /// Encode (for models).
    #[inline]
    #[must_use]
    pub fn encode(&self) -> [u8; TS_HDR_LEN as usize] {
        let mut b = [0u8; TS_HDR_LEN as usize];
        put32(&mut b, 0, self.timer1.nsecs);
        put32(&mut b, 4, self.timer1.secs);
        put32(&mut b, 8, self.timer0.nsecs);
        put32(&mut b, 12, self.timer0.secs);
        b
    }
}

/// `IGC_I225_RX_LATENCY_*`: the receive latency (ns) `igc_ptp_rx_pktstamp()`
/// subtracts from an inline timestamp at each link speed (`None` for an
/// unknown speed: "Imprecise timestamp").
#[inline]
#[must_use]
pub const fn rx_latency_ns(mbps: u32) -> Option<u32> {
    match mbps {
        10 => Some(6450),
        100 => Some(185),
        1000 => Some(300),
        2500 => Some(1485),
        _ => None,
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use proptest::prelude::*;

    #[test]
    fn linux_constants() {
        let b = |f| RxStatErr(0).with(f, 1).0;
        assert_eq!(b(RxStatErr::DD), 0x01);
        assert_eq!(b(RxStatErr::EOP), 0x02);
        assert_eq!(b(RxStatErr::IXSM), 0x04);
        assert_eq!(b(RxStatErr::VP), 0x08);
        assert_eq!(b(RxStatErr::UDPCS), 0x10);
        assert_eq!(b(RxStatErr::TCPCS), 0x20);
        assert_eq!(b(RxStatErr::TSIP), 0x8000);
        assert_eq!(RxStatErr(0).with(RxStatErr::SMD_TYPE, 3).0, 0x6000);
        assert_eq!(b(RxStatErr::LB), 0x0004_0000);
        assert_eq!(b(RxStatErr::L4E), 0x2000_0000);
        assert_eq!(b(RxStatErr::IPE), 0x4000_0000);
        assert_eq!(b(RxStatErr::RXE), 0x8000_0000);
        // A posted descriptor reads as not written back: length 0, no DD.
        let d = rx_read_desc(0x1000);
        assert_eq!(le16(&d, LENGTH_OFFSET), 0);
        assert_eq!(le32(&d, STATUS_OFFSET), 0);
        assert_eq!(RxReadDesc::decode(&d).pkt_addr, 0x1000);
    }

    #[test]
    fn checksum_verdicts_follow_igc_rx_checksum() {
        let v = |x| rx_checksum_verdict(RxStatErr(x));
        assert_eq!(v(0x04 | 0x20), RxChecksum::None);
        assert_eq!(v(0x03), RxChecksum::None);
        assert_eq!(v(0x23), RxChecksum::Good);
        assert_eq!(v(0x13), RxChecksum::Good);
        assert_eq!(v(0x23 | 0x2000_0000), RxChecksum::Bad);
        assert_eq!(v(0x43 | 0x4000_0000), RxChecksum::Bad);
        assert_eq!(v(0x4000_0003), RxChecksum::Bad);
        assert!(RxStatErr(0x8000_0003).is_frame_error());
        assert!(!RxStatErr(0x2000_0003).is_frame_error());
        assert!(RssType::TcpIpv4.is_l4() && !RssType::Ipv4.is_l4());
        assert!(!RssType::from_bits(12).has_hash() && !RssType::None.has_hash());
        assert_eq!(rx_latency_ns(2500), Some(1485));
        assert_eq!(rx_latency_ns(0), None);
    }

    proptest! {
        #[test]
        fn writeback_roundtrip(pkt_info: u16, hdr_info: u16, rss: u32, se: u32, length: u16, vlan: u16) {
            let w = RxWriteback { pkt_info, hdr_info, rss, status_error: RxStatErr(se), length, vlan };
            prop_assert_eq!(RxWriteback::decode(&w.encode()), w);
            prop_assert_eq!(w.rss_type().bits(), pkt_info & 0xF);
        }

        #[test]
        fn read_roundtrip(pkt: u64, hdr: u64) {
            let r = RxReadDesc { pkt_addr: pkt, hdr_addr: hdr };
            prop_assert_eq!(RxReadDesc::decode(&r.encode()), r);
        }

        #[test]
        fn timestamps_roundtrip(a: u32, b: u32, c: u32, d: u32) {
            let t = RxTimestamps { timer1: Systim { secs: a, nsecs: b }, timer0: Systim { secs: c, nsecs: d } };
            prop_assert_eq!(RxTimestamps::decode(&t.encode()), t);
        }
    }
}
