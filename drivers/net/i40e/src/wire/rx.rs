//! LAN receive descriptors, 16-byte format (Linux `i40e_type.h`:
//! `union i40e_16byte_rx_desc`, `enum i40e_rx_desc_status_bits`,
//! `enum i40e_rx_desc_error_bits`, the `I40E_RXD_QW1_*` fields;
//! `i40e_txrx.c` `i40e_clean_rx_irq()`, `i40e_rx_checksum()`).
//!
//! ```text
//! read:      qw0 packet buffer address   qw1 header buffer address (0)
//! writeback: qw0 mirroring[15:0] l2tag1[31:16] rss/fd_id[63:32]
//!            qw1 STATUS[18:0] ERROR[26:19] PTYPE[37:30]
//!                LENGTH_PBUF[51:38] LENGTH_HBUF[62:52] SPH[63]
//! ```
//!
//! `hdr_addr` of the read format overlaps `status_error_len`: with no
//! header split it is written zero, so a descriptor the device has not
//! written back never shows `DD`.

use hw::bitfield;

/// Bytes per descriptor (`dsize = 0` in the Rx queue context).
pub const DESC_SIZE: usize = 16;
/// `log2(DESC_SIZE)`.
pub const DESC_SHIFT: u8 = 4;
/// Byte offset of `status_error_len`.
pub const QW1_OFFSET: usize = 8;

bitfield! {
    /// `status_error_len`'s status bits (`enum i40e_rx_desc_status_bits`).
    pub struct RxStatus(u32) {
        /// Descriptor done (`DD`).
        DD: [0],
        /// End of frame (`EOF`).
        EOF: [1],
        /// `l2tag1` holds a stripped tag (`L2TAG1P`).
        L2TAG1P: [2],
        /// The device checked L3/L4 (`L3L4P`).
        L3L4P: [3],
        /// The CRC is present (`CRCP`).
        CRCP: [4],
        /// Timestamp register index (`TSYNINDX`).
        TSYNINDX: [5..7],
        /// Timestamp valid (`TSYNVALID`).
        TSYNVALID: [7],
        /// Unicast/multicast/broadcast (`UMBCAST`).
        UMBCAST: [9..11],
        /// Flow director match (`FLM`).
        FLM: [11],
        /// What `hi_dword` holds (`FLTSTAT`: 3 = RSS hash).
        FLTSTAT: [12..14],
        /// Loopback (`LPBK`).
        LPBK: [14],
        /// IPv6 extension headers (`IPV6EXADD`).
        IPV6EXADD: [15],
        /// Inner UDP checksum is zero (`INT_UDP_0`).
        INT_UDP_0: [18],
    }
}

bitfield! {
    /// `status_error_len`'s error bits (`enum i40e_rx_desc_error_bits`).
    pub struct RxError(u8) {
        /// Receive error: CRC, length, the frame is bad (`RXE`).
        RXE: [0],
        /// Header buffer overflow (`HBO`).
        HBO: [2],
        /// IP checksum error (`IPE`).
        IPE: [3],
        /// L4 checksum error (`L4E`).
        L4E: [4],
        /// Outer IP checksum error (`EIPE`).
        EIPE: [5],
        /// Oversize (`OVERSIZE`).
        OVERSIZE: [6],
    }
}

/// `I40E_RX_DESC_FLTSTAT_RSS_HASH`.
pub const FLTSTAT_RSS_HASH: u32 = 3;

/// A read-format descriptor: post a buffer.
#[inline]
#[must_use]
pub fn read_desc(pkt_addr: u64) -> [u8; DESC_SIZE] {
    let mut b = [0u8; DESC_SIZE];
    b[0..8].copy_from_slice(&pkt_addr.to_le_bytes());
    b
}

/// A written-back descriptor, decoded.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Default)]
pub struct RxWriteback {
    /// `l2tag1`.
    pub l2tag1: u16,
    /// `hi_dword` (RSS hash when `FLTSTAT` says so).
    pub rss: u32,
    /// Status.
    pub status: RxStatus,
    /// Errors.
    pub error: RxError,
    /// `PTYPE`.
    pub ptype: u8,
    /// `LENGTH_PBUF`: bytes in the packet buffer.
    pub length: u16,
}

impl RxWriteback {
    /// The second quadword.
    #[inline]
    #[must_use]
    pub const fn qw1(&self) -> u64 {
        (self.status.0 as u64 & 0x7_FFFF)
            | ((self.error.0 as u64) << 19)
            | ((self.ptype as u64) << 30)
            | ((self.length as u64 & 0x3FFF) << 38)
    }

    /// Encode (models).
    #[inline]
    #[must_use]
    pub fn encode(&self) -> [u8; DESC_SIZE] {
        let mut b = [0u8; DESC_SIZE];
        b[2..4].copy_from_slice(&self.l2tag1.to_le_bytes());
        b[4..8].copy_from_slice(&self.rss.to_le_bytes());
        b[8..16].copy_from_slice(&self.qw1().to_le_bytes());
        b
    }

    /// Decode.
    #[inline]
    #[must_use]
    pub fn decode(b: &[u8; DESC_SIZE]) -> Self {
        let q1 = u64::from_le_bytes([b[8], b[9], b[10], b[11], b[12], b[13], b[14], b[15]]);
        Self {
            l2tag1: u16::from_le_bytes([b[2], b[3]]),
            rss: u32::from_le_bytes([b[4], b[5], b[6], b[7]]),
            status: RxStatus((q1 & 0x7_FFFF) as u32),
            error: RxError(((q1 >> 19) & 0xFF) as u8),
            ptype: ((q1 >> 30) & 0xFF) as u8,
            length: ((q1 >> 38) & 0x3FFF) as u16,
        }
    }

    /// The stripped VLAN tag, if any.
    #[inline]
    #[must_use]
    pub fn vlan(&self) -> Option<u16> {
        self.status.is_set(RxStatus::L2TAG1P).then_some(self.l2tag1)
    }

    /// The RSS hash, if `FLTSTAT` says `hi_dword` holds one.
    #[inline]
    #[must_use]
    pub fn rss_hash(&self) -> Option<u32> {
        (self.status.get(RxStatus::FLTSTAT) == FLTSTAT_RSS_HASH).then_some(self.rss)
    }
}

/// A checksum verdict (`i40e_rx_checksum()` without the packet-type
/// table: the descriptor's own bits).
#[derive(Debug, Clone, Copy, PartialEq, Eq, Default)]
pub enum RxChecksum {
    /// The device did not check (`L3L4P` clear), or receive checksums
    /// are off.
    #[default]
    None,
    /// IP and L4 checksums good (`CHECKSUM_UNNECESSARY`).
    Good,
    /// An IP, outer IP or L4 checksum failed (`hw_csum_rx_error`).
    Bad,
}

/// `i40e_rx_checksum()`'s decision on the status and error bits: no
/// verdict without `L3L4P`; bad on `IPE`, `EIPE` or `L4E`; IPv6 frames
/// with extension headers the device could not walk (`IPV6EXADD`) get
/// none.
#[inline]
#[must_use]
pub fn checksum_verdict(status: RxStatus, error: RxError) -> RxChecksum {
    if !status.is_set(RxStatus::L3L4P) {
        return RxChecksum::None;
    }
    if error.is_set(RxError::IPE) || error.is_set(RxError::EIPE) || error.is_set(RxError::L4E) {
        return RxChecksum::Bad;
    }
    if status.is_set(RxStatus::IPV6EXADD) {
        return RxChecksum::None;
    }
    RxChecksum::Good
}

#[cfg(test)]
mod tests {
    use super::*;
    use proptest::prelude::*;

    #[test]
    fn writeback_fields_sit_at_linuxs_shifts() {
        let w = RxWriteback {
            l2tag1: 7,
            rss: 0xdead_beef,
            status: RxStatus(0).with(RxStatus::DD, 1).with(RxStatus::EOF, 1),
            error: RxError(0).with(RxError::RXE, 1),
            ptype: 0x5A,
            length: 1514,
        };
        let q1 = w.qw1();
        assert_eq!(q1 & 3, 3);
        assert_eq!((q1 >> 19) & 0xFF, 1);
        assert_eq!((q1 >> 30) & 0xFF, 0x5A);
        assert_eq!((q1 >> 38) & 0x3FFF, 1514);
        assert_eq!(RxWriteback::decode(&w.encode()), w);
        assert!(
            !RxWriteback::decode(&read_desc(0x1000))
                .status
                .is_set(RxStatus::DD)
        );
    }

    #[test]
    fn checksum_verdicts() {
        let s = RxStatus(0).with(RxStatus::L3L4P, 1);
        assert_eq!(checksum_verdict(RxStatus(0), RxError(0)), RxChecksum::None);
        assert_eq!(checksum_verdict(s, RxError(0)), RxChecksum::Good);
        assert_eq!(
            checksum_verdict(s, RxError(0).with(RxError::L4E, 1)),
            RxChecksum::Bad
        );
        assert_eq!(
            checksum_verdict(s.with(RxStatus::IPV6EXADD, 1), RxError(0)),
            RxChecksum::None
        );
    }

    proptest! {
        #[test]
        fn writebacks_round_trip(
            tag in any::<u16>(), rss in any::<u32>(), st in 0u32..0x8_0000,
            err in any::<u8>(), pt in any::<u8>(), len in 0u16..0x4000
        ) {
            let w = RxWriteback {
                l2tag1: tag, rss, status: RxStatus(st), error: RxError(err), ptype: pt, length: len,
            };
            prop_assert_eq!(RxWriteback::decode(&w.encode()), w);
        }
    }
}
