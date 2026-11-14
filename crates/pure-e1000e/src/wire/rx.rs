//! Receive descriptors (82574L datasheet §7.1; Linux `hw.h`
//! `union e1000_rx_desc_extended`, `union e1000_rx_desc_packet_split`,
//! `defines.h` `E1000_RXD_STAT_*`, `E1000_RXD_ERR_*`,
//! `E1000_RXDEXT_STATERR_*`).
//!
//! Receive descriptors have a *read* format (what software writes: buffer
//! addresses) and a *write-back* format (what hardware writes: status,
//! length, VLAN, checksum). The driver only ever writes the read format and
//! only ever reads the write-back format; the model does the reverse.
//!
//! * Legacy (16 bytes, `RFCTL.EXTEN` = 0): `addr, length, csum, status,
//!   errors, special`.
//! * Extended (16 bytes, `RFCTL.EXTEN` = 1, `RCTL.DTYP` = 0): read `addr,
//!   reserved`; write-back `mrq, rss | (ip_id, csum), status_error, length,
//!   vlan`.
//! * Packet split (32 bytes, `RCTL.DTYP` = 1): read four buffer addresses;
//!   write-back adds `header_status` and three more lengths.

use pure_hw::bitfield;

use super::{DESC_SIZE, PS_DESC_SIZE, le16, le32, le64, put16, put32, put64};

bitfield! {
    /// Legacy status byte (`E1000_RXD_STAT_*`), also bits 7:0 of the
    /// extended `status_error` dword.
    pub struct RxStatus(u8) {
        /// Descriptor done.
        DD: [0],
        /// End of packet.
        EOP: [1],
        /// Ignore checksum indication.
        IXSM: [2],
        /// 802.1Q VLAN packet.
        VP: [3],
        /// UDP checksum calculated.
        UDPCS: [4],
        /// TCP checksum calculated.
        TCPCS: [5],
        /// IP checksum calculated (legacy only).
        IPCS: [6],
        /// Passed exact filter (legacy only).
        PIF: [7],
    }
}

bitfield! {
    /// Legacy error byte (`E1000_RXD_ERR_*`), also bits 31:24 of the
    /// extended `status_error` dword.
    pub struct RxErrors(u8) {
        /// CRC error.
        CE: [0],
        /// Symbol error.
        SE: [1],
        /// Sequence error.
        SEQ: [2],
        /// Carrier extension error.
        CXE: [4],
        /// TCP/UDP checksum error.
        TCPE: [5],
        /// IP checksum error.
        IPE: [6],
        /// Rx data error.
        RXE: [7],
    }
}

impl RxErrors {
    /// `E1000_RXD_ERR_FRAME_ERR_MASK`: CE | SE | SEQ | CXE | RXE.
    pub const FRAME_ERR_MASK: u8 = 0x01 | 0x02 | 0x04 | 0x10 | 0x80;

    /// Does Linux drop this frame (`staterr & E1000_RXDEXT_ERR_FRAME_ERR_MASK`)?
    #[inline(always)]
    #[must_use]
    pub const fn is_frame_error(self) -> bool {
        self.0 & Self::FRAME_ERR_MASK != 0
    }
}

bitfield! {
    /// Extended write-back `status_error` dword: status in 19:0, errors in
    /// 31:24 (`E1000_RXDEXT_STATERR_*`).
    pub struct RxExtStatus(u32) {
        /// Descriptor done.
        DD: [0],
        /// End of packet.
        EOP: [1],
        /// Ignore checksum.
        IXSM: [2],
        /// VLAN packet.
        VP: [3],
        /// UDP checksum calculated.
        UDPCS: [4],
        /// TCP checksum calculated.
        TCPCS: [5],
        /// Time stamp taken (`E1000_RXDEXT_STATERR_TST`).
        TST: [8],
        /// Error byte (`E1000_RXDEXT_STATERR_CE` is bit 24, etc.).
        ERRORS: [24..32],
    }
}

impl RxExtStatus {
    /// The error byte as [`RxErrors`].
    #[inline(always)]
    #[must_use]
    pub fn errors(self) -> RxErrors {
        RxErrors((self.0 >> 24) as u8)
    }
    /// The low status byte as [`RxStatus`].
    #[inline(always)]
    #[must_use]
    pub fn status(self) -> RxStatus {
        RxStatus(self.0 as u8)
    }
    /// Build from a status byte and an error byte.
    #[inline(always)]
    #[must_use]
    pub fn from_parts(status: RxStatus, errors: RxErrors) -> Self {
        Self(u32::from(status.0) | (u32::from(errors.0) << 24))
    }
}

/// Checksum verdict Linux derives from the status/error bits
/// (`e1000_rx_checksum()`).
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum RxChecksum {
    /// The caller's stack must verify (checksum disabled, `IXSM`, or no
    /// L4 checksum calculated).
    None,
    /// Hardware found a TCP/UDP or IP checksum error (`TCPE` | `IPE`).
    Bad,
    /// A TCP or UDP packet whose checksum hardware verified
    /// (`CHECKSUM_UNNECESSARY`).
    Good,
}

/// Linux `e1000_rx_checksum()` as a pure function of the write-back bits.
#[inline]
#[must_use]
pub fn rx_checksum_verdict(status: RxStatus, errors: RxErrors) -> RxChecksum {
    if status.is_set(RxStatus::IXSM) {
        return RxChecksum::None;
    }
    if errors.is_set(RxErrors::TCPE) || errors.is_set(RxErrors::IPE) {
        return RxChecksum::Bad;
    }
    if !(status.is_set(RxStatus::TCPCS) || status.is_set(RxStatus::UDPCS)) {
        return RxChecksum::None;
    }
    RxChecksum::Good
}

/// Legacy receive descriptor, write-back view (and read view: only
/// `addr` matters when the driver writes it).
#[derive(Debug, Clone, Copy, PartialEq, Eq, Default)]
pub struct RxLegacyWriteback {
    /// Buffer address (preserved by hardware in the legacy format).
    pub addr: u64,
    /// Packet length in this buffer.
    pub length: u16,
    /// Packet checksum.
    pub csum: u16,
    /// Status.
    pub status: RxStatus,
    /// Errors.
    pub errors: RxErrors,
    /// VLAN tag (`special`).
    pub vlan: u16,
}

impl RxLegacyWriteback {
    /// Encode.
    #[inline]
    #[must_use]
    pub fn encode(&self) -> [u8; DESC_SIZE] {
        let mut b = [0u8; DESC_SIZE];
        put64(&mut b, 0, self.addr);
        put16(&mut b, 8, self.length);
        put16(&mut b, 10, self.csum);
        b[12] = self.status.0;
        b[13] = self.errors.0;
        put16(&mut b, 14, self.vlan);
        b
    }
    /// Decode.
    #[inline]
    #[must_use]
    pub fn decode(b: &[u8; DESC_SIZE]) -> Self {
        Self {
            addr: le64(b, 0),
            length: le16(b, 8),
            csum: le16(b, 10),
            status: RxStatus(b[12]),
            errors: RxErrors(b[13]),
            vlan: le16(b, 14),
        }
    }
}

/// The read format of a legacy or extended descriptor: the buffer address
/// and a zero second qword (which clears any stale `DD`).
#[inline]
#[must_use]
pub fn rx_read_desc(addr: u64) -> [u8; DESC_SIZE] {
    let mut b = [0u8; DESC_SIZE];
    put64(&mut b, 0, addr);
    b
}

/// Extended receive descriptor, write-back view (`e1000_rx_desc_extended.wb`).
#[derive(Debug, Clone, Copy, PartialEq, Eq, Default)]
pub struct RxExtWriteback {
    /// Multiple Rx queues / RSS type (`mrq`).
    pub mrq: u32,
    /// RSS hash, or `(ip_id, csum)` when RSS is off (`hi_dword`).
    pub rss: u32,
    /// Status and errors.
    pub status_error: RxExtStatus,
    /// Packet length in this buffer.
    pub length: u16,
    /// VLAN tag.
    pub vlan: u16,
}

impl RxExtWriteback {
    /// Encode.
    #[inline]
    #[must_use]
    pub fn encode(&self) -> [u8; DESC_SIZE] {
        let mut b = [0u8; DESC_SIZE];
        put32(&mut b, 0, self.mrq);
        put32(&mut b, 4, self.rss);
        put32(&mut b, 8, self.status_error.0);
        put16(&mut b, 12, self.length);
        put16(&mut b, 14, self.vlan);
        b
    }
    /// Decode.
    #[inline]
    #[must_use]
    pub fn decode(b: &[u8; DESC_SIZE]) -> Self {
        Self {
            mrq: le32(b, 0),
            rss: le32(b, 4),
            status_error: RxExtStatus(le32(b, 8)),
            length: le16(b, 12),
            vlan: le16(b, 14),
        }
    }
    /// IP identification from the `hi_dword.csum_ip` interpretation.
    #[inline]
    #[must_use]
    pub fn ip_id(&self) -> u16 {
        self.rss as u16
    }
    /// Packet checksum from the `hi_dword.csum_ip` interpretation.
    #[inline]
    #[must_use]
    pub fn csum(&self) -> u16 {
        (self.rss >> 16) as u16
    }
}

/// Byte offset of the `status_error` dword in an extended descriptor (the
/// one dword a receive poll reads first).
pub const EXT_STATUS_OFFSET: usize = 8;
/// Byte offset of the status byte in a legacy descriptor.
pub const LEGACY_STATUS_OFFSET: usize = 12;

/// Packet-split read format: a header buffer and up to three page buffers;
/// unused slots carry all-ones (`~cpu_to_le64(0)`, `e1000_alloc_rx_buffers_ps()`).
#[inline]
#[must_use]
pub fn rx_ps_read_desc(addrs: [u64; 4]) -> [u8; PS_DESC_SIZE] {
    let mut b = [0u8; PS_DESC_SIZE];
    for (i, a) in addrs.iter().enumerate() {
        put64(&mut b, i * 8, *a);
    }
    b
}

/// Packet-split write-back (`e1000_rx_desc_packet_split.wb`).
#[derive(Debug, Clone, Copy, PartialEq, Eq, Default)]
pub struct RxPsWriteback {
    /// `mrq`.
    pub mrq: u32,
    /// RSS hash / `(ip_id, csum)`.
    pub rss: u32,
    /// Status and errors.
    pub status_error: RxExtStatus,
    /// Length of buffer 0 (the header buffer).
    pub length0: u16,
    /// VLAN tag.
    pub vlan: u16,
    /// Header status (`E1000_RXDPS_HDRSTAT_HDRSP` = 0x8000: header split done).
    pub header_status: u16,
    /// Lengths of buffers 1..=3.
    pub length: [u16; 3],
}

/// `E1000_RXDPS_HDRSTAT_HDRSP`.
pub const RXDPS_HDRSTAT_HDRSP: u16 = 0x8000;

impl RxPsWriteback {
    /// Encode.
    #[inline]
    #[must_use]
    pub fn encode(&self) -> [u8; PS_DESC_SIZE] {
        let mut b = [0u8; PS_DESC_SIZE];
        put32(&mut b, 0, self.mrq);
        put32(&mut b, 4, self.rss);
        put32(&mut b, 8, self.status_error.0);
        put16(&mut b, 12, self.length0);
        put16(&mut b, 14, self.vlan);
        put16(&mut b, 16, self.header_status);
        for (i, l) in self.length.iter().enumerate() {
            put16(&mut b, 18 + i * 2, *l);
        }
        b
    }
    /// Decode.
    #[inline]
    #[must_use]
    pub fn decode(b: &[u8; PS_DESC_SIZE]) -> Self {
        Self {
            mrq: le32(b, 0),
            rss: le32(b, 4),
            status_error: RxExtStatus(le32(b, 8)),
            length0: le16(b, 12),
            vlan: le16(b, 14),
            header_status: le16(b, 16),
            length: [le16(b, 18), le16(b, 20), le16(b, 22)],
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use proptest::prelude::*;

    #[test]
    fn linux_constants() {
        assert_eq!(
            RxExtStatus(0).with(RxExtStatus::ERRORS, 0x01).0,
            0x0100_0000
        ); // STATERR_CE
        assert_eq!(
            RxExtStatus(0).with(RxExtStatus::ERRORS, 0x80).0,
            0x8000_0000
        ); // STATERR_RXE
        assert_eq!(RxExtStatus(0).with(RxExtStatus::TST, 1).0, 0x100);
        assert_eq!(RxErrors::FRAME_ERR_MASK, 0x97);
        assert!(RxErrors(0x04).is_frame_error());
        assert!(!RxErrors(0x60).is_frame_error());
    }

    #[test]
    fn checksum_verdict_follows_e1000_rx_checksum() {
        let s = |v: u8| RxStatus(v);
        let e = |v: u8| RxErrors(v);
        assert_eq!(rx_checksum_verdict(s(0x04), e(0)), RxChecksum::None);
        assert_eq!(rx_checksum_verdict(s(0x20), e(0x20)), RxChecksum::Bad);
        assert_eq!(rx_checksum_verdict(s(0x00), e(0)), RxChecksum::None);
        assert_eq!(rx_checksum_verdict(s(0x20), e(0)), RxChecksum::Good);
        assert_eq!(rx_checksum_verdict(s(0x10), e(0)), RxChecksum::Good);
        // IXSM wins over errors.
        assert_eq!(rx_checksum_verdict(s(0x24), e(0x20)), RxChecksum::None);
    }

    proptest! {
        #[test]
        fn legacy_roundtrip(addr: u64, length: u16, csum: u16, status: u8, errors: u8, vlan: u16) {
            let d = RxLegacyWriteback { addr, length, csum, status: RxStatus(status), errors: RxErrors(errors), vlan };
            prop_assert_eq!(RxLegacyWriteback::decode(&d.encode()), d);
        }
        #[test]
        fn extended_roundtrip(mrq: u32, rss: u32, se: u32, length: u16, vlan: u16) {
            let d = RxExtWriteback { mrq, rss, status_error: RxExtStatus(se), length, vlan };
            let b = d.encode();
            prop_assert_eq!(RxExtWriteback::decode(&b), d);
            prop_assert_eq!(RxExtStatus(se).errors().0, (se >> 24) as u8);
            prop_assert_eq!(RxExtStatus(se).status().0, se as u8);
            prop_assert_eq!(RxExtStatus::from_parts(RxStatus(se as u8), RxErrors((se >> 24) as u8)).0, se & 0xFF00_00FF);
        }
        #[test]
        fn ps_roundtrip(mrq: u32, rss: u32, se: u32, l0: u16, vlan: u16, hs: u16, l1: u16, l2: u16, l3: u16) {
            let d = RxPsWriteback { mrq, rss, status_error: RxExtStatus(se), length0: l0, vlan, header_status: hs, length: [l1, l2, l3] };
            prop_assert_eq!(RxPsWriteback::decode(&d.encode()), d);
        }
        #[test]
        fn read_desc_clears_status(addr: u64) {
            let b = rx_read_desc(addr);
            prop_assert_eq!(le64(&b, 0), addr);
            prop_assert_eq!(RxExtWriteback::decode(&b).status_error.0, 0);
            prop_assert_eq!(RxLegacyWriteback::decode(&b).status.0, 0);
        }
    }
}
