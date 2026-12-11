//! Receive descriptors (`struct RxDesc`, `enum rtl_rx_desc_bit`, the
//! `RxStatusDesc` bits of `enum rtl_register_content`; `rtl_rx()`,
//! `rtl8169_rx_csum()`, `rtl8169_rx_vlan_tag()`, `rtl8169_mark_to_asic()`,
//! `rtl8169_check_rx_desc_error()`).
//!
//! The driver writes the *read* form: `opts1 = OWN | EOR? | RX_BUF_SIZE`,
//! `opts2 = 0`, `addr`. The device writes back `opts1` with `OWN` clear,
//! `FS`/`LS`, the error and protocol bits and the length in bits 13:0, and
//! `opts2` with the VLAN tag. On RTL8127 with RSS the layout is rotated
//! (`RX_DESC_TYPE_RSS`): `rss_info, rss_result, rss_opts2, rss_opts1`.

use pure_hw::bitfield;

use super::{DESC_SIZE, RX_BUF_SIZE, desc, le32, le64, put32, put64};

bitfield! {
    /// The device-written first dword of a default-layout Rx descriptor.
    pub struct RxStatus(u32) {
        /// Frame length in this buffer including the FCS (`GENMASK(13, 0)`).
        LEN: [0..14],
        /// `TCPFail`: TCP/IP checksum failed.
        TCP_FAIL: [14],
        /// `UDPFail`: UDP/IP checksum failed.
        UDP_FAIL: [15],
        /// `IPFail`: IP checksum failed.
        IP_FAIL: [16],
        /// `PID0`: protocol id bit 0.
        PID0: [17],
        /// `PID1`: protocol id bit 1.
        PID1: [18],
        /// `RxCRC`: CRC error.
        CRC: [19],
        /// `RxRUNT`: runt frame.
        RUNT: [20],
        /// `RxRES`: receive error summary.
        RES: [21],
        /// `RxRWT`: receive watchdog timer expired (over-length frame).
        RWT: [22],
        /// `LastFrag`.
        LS: [28],
        /// `FirstFrag`.
        FS: [29],
        /// `RingEnd`.
        EOR: [30],
        /// `DescOwn`.
        OWN: [31],
    }
}

impl RxStatus {
    /// `RxProtoMask`: `PID1 | PID0`.
    pub const PROTO_MASK: u32 = (1 << 18) | (1 << 17);
    /// `RxProtoUDP`: `PID1`.
    pub const PROTO_UDP: u32 = 1 << 18;
    /// `RxProtoTCP`: `PID0`.
    pub const PROTO_TCP: u32 = 1 << 17;
    /// `RxProtoIP`: `PID1 | PID0`.
    pub const PROTO_IP: u32 = (1 << 18) | (1 << 17);
    /// `RxCSFailMask`: `IPFail | UDPFail | TCPFail`.
    pub const CS_FAIL_MASK: u32 = (1 << 16) | (1 << 15) | (1 << 14);
}

/// `RxVlanTag` in `opts2`: a VLAN tag is present in bits 15:0 (byte-swapped).
pub const RX_VLAN_TAG: u32 = 1 << 16;

/// Status bits of the `RX_DESC_TYPE_RSS` layout (RTL8127).
pub mod rss {
    /// `RX_RES_RSS`.
    pub const RES: u32 = 1 << 22;
    /// `RXRUNT_RSS`.
    pub const RUNT: u32 = 1 << 21;
    /// `RXCRC_RSS`.
    pub const CRC: u32 = 1 << 20;
    /// `RX_UDPT_DESC_RSS`: UDP packet.
    pub const UDPT: u32 = 1 << 19;
    /// `RX_TCPT_DESC_RSS`: TCP packet.
    pub const TCPT: u32 = 1 << 18;
    /// `RX_UDPF_DESC_RSS`: UDP/IP checksum failed.
    pub const UDPF: u32 = 1 << 16;
    /// `RX_TCPF_DESC_RSS`: TCP/IP checksum failed.
    pub const TCPF: u32 = 1 << 15;
    /// `RXS_RSS_UDP` in `rss_info`.
    pub const INFO_UDP: u32 = 1 << 27;
    /// `RXS_RSS_IPV4`.
    pub const INFO_IPV4: u32 = 1 << 28;
    /// `RXS_RSS_IPV6`.
    pub const INFO_IPV6: u32 = 1 << 29;
    /// `RXS_RSS_TCP`.
    pub const INFO_TCP: u32 = 1 << 30;
    /// `RXS_RSS_L3_TYPE_MASK`.
    pub const INFO_L3_MASK: u32 = INFO_IPV4 | INFO_IPV6;
    /// `RXS_RSS_L4_TYPE_MASK`.
    pub const INFO_L4_MASK: u32 = INFO_TCP | INFO_UDP;
}

/// A receive descriptor in the default layout (`struct RxDesc`, first
/// union member).
#[derive(Debug, Clone, Copy, PartialEq, Eq, Default)]
pub struct RxDesc {
    /// First dword.
    pub opts1: u32,
    /// Second dword.
    pub opts2: u32,
    /// Buffer bus address.
    pub addr: u64,
}

impl RxDesc {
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
    /// The status view of `opts1`.
    #[inline(always)]
    #[must_use]
    pub const fn status(&self) -> RxStatus {
        RxStatus(self.opts1)
    }
    /// `rtl8169_rx_vlan_tag()`: the tag if `RxVlanTag` is set.
    #[inline]
    #[must_use]
    pub const fn vlan(&self) -> Option<u16> {
        rx_vlan(self.opts2)
    }
}

/// `rtl8169_rx_vlan_tag()` on an `opts2` value: `swab16(opts2 & 0xffff)`
/// when `RxVlanTag` is set.
#[inline]
#[must_use]
pub const fn rx_vlan(opts2: u32) -> Option<u16> {
    if opts2 & RX_VLAN_TAG != 0 {
        Some((opts2 as u16).swap_bytes())
    } else {
        None
    }
}

/// `rtl8169_mark_to_asic()`'s `opts1`: `DescOwn | eor | R8169_RX_BUF_SIZE`.
#[inline(always)]
#[must_use]
pub const fn rx_to_asic_opts1(ring_end: bool) -> u32 {
    desc::OWN | if ring_end { desc::EOR } else { 0 } | RX_BUF_SIZE
}

/// The read-form descriptor the driver posts for `addr`
/// (`rtl8169_alloc_rx_data()` + `rtl8169_mark_to_asic()`).
#[inline]
#[must_use]
pub fn rx_read_desc(addr: u64, ring_end: bool) -> [u8; DESC_SIZE] {
    RxDesc {
        opts1: rx_to_asic_opts1(ring_end),
        opts2: 0,
        addr,
    }
    .encode()
}

/// The RSS-layout read form (`desc->rss_addr = addr; rss_opts2 = 0;
/// rss_opts1 = OWN | eor | size`): address first, `opts2` at 8, `opts1` at 12.
#[inline]
#[must_use]
pub fn rx_read_desc_rss(addr: u64, ring_end: bool) -> [u8; DESC_SIZE] {
    let mut b = [0u8; DESC_SIZE];
    put64(&mut b, 0, addr);
    put32(&mut b, 8, 0);
    put32(&mut b, 12, rx_to_asic_opts1(ring_end));
    b
}

/// Byte offset of `opts1` in the RSS layout (`rss_opts1`).
pub const RSS_OPTS1_OFFSET: usize = 12;
/// Byte offset of `opts2` in the RSS layout (`rss_opts2`).
pub const RSS_OPTS2_OFFSET: usize = 8;
/// Byte offset of `rss_info` in the RSS layout.
pub const RSS_INFO_OFFSET: usize = 0;
/// Byte offset of `rss_result` in the RSS layout.
pub const RSS_RESULT_OFFSET: usize = 4;

/// Checksum verdict Linux derives from the status bits (`rtl8169_rx_csum()`).
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum RxChecksum {
    /// `CHECKSUM_UNNECESSARY`: a TCP or UDP frame whose checksums the
    /// hardware verified.
    Good,
    /// `CHECKSUM_NONE`: the caller's stack must verify.
    None,
}

/// `rtl8169_rx_csum()` for the default layout: good when the protocol is
/// TCP or UDP and no checksum-fail bit is set
/// (`status & (RxProtoMask | RxCSFailMask) == RxProtoTCP || RxProtoUDP`).
#[inline]
#[must_use]
pub const fn rx_checksum(status: u32) -> RxChecksum {
    let s = status & (RxStatus::PROTO_MASK | RxStatus::CS_FAIL_MASK);
    if s == RxStatus::PROTO_TCP || s == RxStatus::PROTO_UDP {
        RxChecksum::Good
    } else {
        RxChecksum::None
    }
}

/// `rtl8169_rx_csum()` for the RSS layout.
#[inline]
#[must_use]
pub const fn rx_checksum_rss(status: u32) -> RxChecksum {
    if (status & rss::TCPT != 0 && status & rss::TCPF == 0)
        || (status & rss::UDPT != 0 && status & rss::UDPF == 0)
    {
        RxChecksum::Good
    } else {
        RxChecksum::None
    }
}

/// `ETH_HLEN + ETH_FCS_LEN`: the smallest frame `rtl_rx()` delivers.
pub const MIN_PKT_SIZE: u32 = 14 + 4;

/// What `rtl_rx()` does with a completed descriptor.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum RxVerdict {
    /// Deliver `len` bytes (the FCS removed unless the caller wants it,
    /// `NETIF_F_RXFCS`) with this checksum verdict.
    Deliver {
        /// Bytes to hand up.
        len: u16,
        /// Checksum verdict.
        checksum: RxChecksum,
    },
    /// `rtl8169_check_rx_desc_error()`: `RxRES` set and either the caller
    /// does not accept errors (`NETIF_F_RXALL`) or the error is not a
    /// runt/CRC one Linux is willing to deliver.
    Error {
        /// `RxRWT | RxRUNT`: counted as `rx_length_errors`.
        length_error: bool,
        /// `RxCRC`: counted as `rx_crc_errors`.
        crc_error: bool,
    },
    /// `pkt_size < ETH_HLEN + ETH_FCS_LEN`.
    TooShort,
    /// `rtl8169_fragmented_frame()`: "The driver does not support incoming
    /// fragmented frames. They are seen as a symptom of over-mtu sized
    /// frames" (`rx_dropped`, `rx_length_errors`).
    Fragmented,
}

/// The decision `rtl_rx()` takes on a default-layout `opts1`, given the
/// caller's `NETIF_F_RXALL` (`rx_all`) and `NETIF_F_RXFCS` (`rx_fcs`).
#[must_use]
pub const fn rx_verdict(status: u32, rx_all: bool, rx_fcs: bool) -> RxVerdict {
    let s = RxStatus(status);
    if s.is_set(RxStatus::RES) {
        let length_error = s.is_set(RxStatus::RWT) || s.is_set(RxStatus::RUNT);
        let crc_error = s.is_set(RxStatus::CRC);
        // With RXALL only runt/CRC frames (and not over-length ones) are
        // delivered.
        if !rx_all || s.is_set(RxStatus::RWT) || !(s.is_set(RxStatus::RUNT) || crc_error) {
            return RxVerdict::Error {
                length_error,
                crc_error,
            };
        }
    }
    let mut pkt_size = s.get(RxStatus::LEN);
    if pkt_size < MIN_PKT_SIZE {
        return RxVerdict::TooShort;
    }
    if !rx_fcs {
        pkt_size -= 4;
    }
    if !(s.is_set(RxStatus::FS) && s.is_set(RxStatus::LS)) {
        return RxVerdict::Fragmented;
    }
    RxVerdict::Deliver {
        len: pkt_size as u16,
        checksum: rx_checksum(status),
    }
}

#[cfg(test)]
#[allow(clippy::decimal_bitwise_operands, clippy::needless_range_loop)]
mod tests {
    use super::*;
    use proptest::prelude::*;

    const FL: u32 = desc::FS | desc::LS;

    #[test]
    fn verdicts_follow_rtl_rx() {
        assert_eq!(
            rx_verdict(FL | 64, false, false),
            RxVerdict::Deliver {
                len: 60,
                checksum: RxChecksum::None
            }
        );
        assert_eq!(
            rx_verdict(FL | RxStatus::PROTO_TCP | 64, false, true),
            RxVerdict::Deliver {
                len: 64,
                checksum: RxChecksum::Good
            }
        );
        // TCP with a checksum failure: delivered, CHECKSUM_NONE.
        assert_eq!(
            rx_verdict(FL | RxStatus::PROTO_TCP | (1 << 14) | 64, false, false),
            RxVerdict::Deliver {
                len: 60,
                checksum: RxChecksum::None
            }
        );
        // IP (not TCP/UDP): CHECKSUM_NONE.
        assert_eq!(rx_checksum(RxStatus::PROTO_IP), RxChecksum::None);
        assert_eq!(rx_checksum(RxStatus::PROTO_UDP), RxChecksum::Good);
        // CRC error without RXALL: dropped.
        let crc = FL | (1 << 21) | (1 << 19) | 64;
        assert_eq!(
            rx_verdict(crc, false, false),
            RxVerdict::Error {
                length_error: false,
                crc_error: true
            }
        );
        // With RXALL a CRC error is delivered.
        assert!(matches!(
            rx_verdict(crc, true, false),
            RxVerdict::Deliver { len: 60, .. }
        ));
        // ... but an over-length (RWT) one is not.
        let rwt = FL | (1 << 21) | (1 << 22) | 64;
        assert!(matches!(
            rx_verdict(rwt, true, false),
            RxVerdict::Error {
                length_error: true,
                ..
            }
        ));
        // RES without a reason bit: dropped even with RXALL.
        assert!(matches!(
            rx_verdict(FL | (1 << 21) | 64, true, false),
            RxVerdict::Error { .. }
        ));
        assert_eq!(rx_verdict(FL | 17, false, false), RxVerdict::TooShort);
        assert_eq!(
            rx_verdict(desc::FS | 64, false, false),
            RxVerdict::Fragmented
        );
        assert_eq!(
            rx_verdict(desc::LS | 64, false, false),
            RxVerdict::Fragmented
        );
        assert_eq!(rx_vlan(RX_VLAN_TAG | 0x2301), Some(0x0123));
        assert_eq!(rx_vlan(0x2301), None);
        assert_eq!(rx_to_asic_opts1(true), 0xc000_3fff);
        assert_eq!(rx_to_asic_opts1(false), 0x8000_3fff);
        assert_eq!(rx_checksum_rss(rss::TCPT), RxChecksum::Good);
        assert_eq!(rx_checksum_rss(rss::TCPT | rss::TCPF), RxChecksum::None);
        assert_eq!(rx_checksum_rss(rss::UDPT | rss::TCPF), RxChecksum::Good);
    }

    proptest! {
        #[test]
        fn desc_roundtrip(opts1: u32, opts2: u32, addr: u64) {
            let d = RxDesc { opts1, opts2, addr };
            prop_assert_eq!(RxDesc::decode(&d.encode()), d);
            let r = rx_read_desc(addr, opts1 & 1 != 0);
            let rd = RxDesc::decode(&r);
            prop_assert!(rd.status().is_set(RxStatus::OWN));
            prop_assert_eq!(rd.status().get(RxStatus::LEN), RX_BUF_SIZE);
            prop_assert_eq!(rd.addr, addr);
            prop_assert_eq!(rd.opts2, 0);
            let rs = rx_read_desc_rss(addr, true);
            prop_assert_eq!(le64(&rs, 0), addr);
            prop_assert_eq!(le32(&rs, 12), rx_to_asic_opts1(true));
        }

        /// A delivered frame is never an error, never short, never
        /// fragmented, and its length is the field minus the FCS.
        #[test]
        fn verdict_consistent(status: u32, rx_all: bool, rx_fcs: bool) {
            let s = RxStatus(status);
            match rx_verdict(status, rx_all, rx_fcs) {
                RxVerdict::Deliver { len, checksum } => {
                    prop_assert!(s.is_set(RxStatus::FS) && s.is_set(RxStatus::LS));
                    prop_assert!(s.get(RxStatus::LEN) >= MIN_PKT_SIZE);
                    prop_assert!(!s.is_set(RxStatus::RES) || rx_all);
                    let want = s.get(RxStatus::LEN) - if rx_fcs { 0 } else { 4 };
                    prop_assert_eq!(u32::from(len), want);
                    prop_assert_eq!(checksum, rx_checksum(status));
                }
                RxVerdict::Error { .. } => prop_assert!(s.is_set(RxStatus::RES)),
                RxVerdict::TooShort => prop_assert!(s.get(RxStatus::LEN) < MIN_PKT_SIZE),
                RxVerdict::Fragmented => prop_assert!(!(s.is_set(RxStatus::FS) && s.is_set(RxStatus::LS))),
            }
        }
    }
}
