//! Advanced receive descriptors and the inline timestamp header (Linux
//! `igc_base.h` `union igc_adv_rx_desc`; `igc_main.c`
//! `igc_alloc_rx_buffers()`, `igc_clean_rx_irq()`, `igc_rx_checksum()`,
//! `igc_rx_hash()`, `igc_rx_vlan()`, `igc_cleanup_headers()`; `igc.h`
//! `struct igc_inline_rx_tstamps`).
//!
//! The descriptor codecs are `intel-eth`'s (igb's advanced descriptors);
//! what is igc's is how the driver reads them. The driver writes the read
//! format ([`RxReadDesc`]) and the hardware overwrites it with the
//! write-back format ([`RxWriteback`]). Unlike igb, Linux's igc tells a
//! completed descriptor by a non-zero `wb.upper.length` (bytes 12..14,
//! inside the read format's `hdr_addr`), not by `DD`: posting a buffer
//! with a zero header address leaves the length zero until the hardware
//! writes back. The I225 folds the frame errors igb reports separately
//! into `RXE` ([`is_frame_error`]), reports frame-preemption `SMD` types in
//! status bits 14:13 ([`smd_type`]), and can put a timestamp at the head
//! of the packet buffer (`TSIP`, [`RxTimestamps`]).

use super::{le32, put32};

pub use intel_eth::desc::rx::{
    LENGTH_OFFSET, RssType, RxChecksum, RxReadDesc, RxStatErr, RxWriteback, STATUS_OFFSET,
    pkt_type, rx_read_desc,
};

/// `IGC_TS_HDR_LEN`: bytes of inline timestamp ahead of the frame when
/// `TSIP` is set.
pub const TS_HDR_LEN: u16 = 16;

/// `IGC_RXDADV_STAT_SMD_TYPE_MASK`: status bits 14:13.
pub const SMD_TYPE_SHIFT: u32 = 13;

/// `igc_cleanup_headers()`'s drop test: `RXE` only (igb also drops on
/// `CE`/`SE`/`SEQ`/`CXE`; the I225 folds them into `RXE`).
#[inline(always)]
#[must_use]
pub const fn is_frame_error(se: RxStatErr) -> bool {
    se.is_set(RxStatErr::RXE)
}

/// The frame-preemption `SMD` type (`IGC_RXDADV_STAT_SMD_TYPE_MASK`).
#[inline]
#[must_use]
pub const fn smd_type(se: RxStatErr) -> u8 {
    ((se.0 >> SMD_TYPE_SHIFT) & 3) as u8
}

/// `igc_rx_checksum()`: `IXSM` means no verdict; `L4E`/`IPE` a bad one;
/// otherwise `TCPCS`/`UDPCS` mean verified. Linux's SCTP-60-byte exception
/// hangs off `IGC_RING_FLAG_RX_SCTP_CSUM`, which igc never sets, so it is
/// off here.
#[inline]
#[must_use]
pub const fn rx_checksum_verdict(se: RxStatErr) -> RxChecksum {
    intel_eth::desc::rx::rx_checksum_verdict(se, 0, false)
}

/// Does the hardware report a usable hash (`PKT_HASH_TYPE_L2` and up, not
/// the reserved encodings)?
#[inline]
#[must_use]
pub const fn has_hash(t: RssType) -> bool {
    !matches!(t, RssType::None | RssType::Reserved(_))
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
    fn igc_status_bits() {
        let b = |f| RxStatErr(0).with(f, 1).0;
        assert_eq!(b(RxStatErr::TSIP), 0x8000);
        assert_eq!(b(RxStatErr::LB), 0x0004_0000);
        assert_eq!(b(RxStatErr::TCPE), 0x2000_0000, "IGC_RXDEXT_STATERR_L4E");
        assert_eq!(smd_type(RxStatErr(0x6000)), 3);
        // A posted descriptor reads as not written back: length 0, no DD.
        let d = rx_read_desc(0x1000);
        assert_eq!(
            u16::from_le_bytes([d[LENGTH_OFFSET], d[LENGTH_OFFSET + 1]]),
            0
        );
        assert_eq!(le32(&d, STATUS_OFFSET), 0);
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
        assert!(is_frame_error(RxStatErr(0x8000_0003)));
        assert!(!is_frame_error(RxStatErr(0x2000_0003)));
        assert!(
            !is_frame_error(RxStatErr(0x0100_0003)),
            "CE alone is not igc's"
        );
        assert!(!has_hash(RssType::from_bits(12)) && !has_hash(RssType::None));
        assert_eq!(rx_latency_ns(2500), Some(1485));
        assert_eq!(rx_latency_ns(0), None);
    }

    proptest! {
        #[test]
        fn timestamps_roundtrip(a: u32, b: u32, c: u32, d: u32) {
            let t = RxTimestamps { timer1: Systim { secs: a, nsecs: b }, timer0: Systim { secs: c, nsecs: d } };
            prop_assert_eq!(RxTimestamps::decode(&t.encode()), t);
        }
    }
}
