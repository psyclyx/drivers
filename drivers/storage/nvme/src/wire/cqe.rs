//! The 16-byte Completion Queue Entry (NVMe base spec §4.6, Figure 124;
//! Linux `struct nvme_completion`).
//!
//! | Bytes | Field |
//! |-------|-------|
//! | 0..4  | DW0: command specific result |
//! | 4..8  | DW1: command specific result (upper half of a 64-bit result) |
//! | 8..10 | SQ Head Pointer: how far the controller has consumed the SQ |
//! | 10..12| SQ Identifier |
//! | 12..14| Command Identifier |
//! | 14..16| Status: phase tag in bit 0, [`Status`] in bits 15:1 |

use super::status::Status;

/// Byte offsets of CQE fields.
pub mod offset {
    /// Result dword 0.
    pub const DW0: usize = 0;
    /// Result dword 1.
    pub const DW1: usize = 4;
    /// SQ head pointer.
    pub const SQ_HEAD: usize = 8;
    /// SQ identifier.
    pub const SQ_ID: usize = 10;
    /// Command identifier.
    pub const CID: usize = 12;
    /// Status field including the phase tag.
    pub const STATUS: usize = 14;
}

/// One completion queue entry.
#[derive(Clone, Copy, PartialEq, Eq, Hash, Default)]
#[repr(transparent)]
pub struct Cqe(pub [u8; Cqe::SIZE]);

const fn get_u16(b: &[u8; Cqe::SIZE], off: usize) -> u16 {
    u16::from_le_bytes([b[off], b[off + 1]])
}
const fn get_u32(b: &[u8; Cqe::SIZE], off: usize) -> u32 {
    u32::from_le_bytes([b[off], b[off + 1], b[off + 2], b[off + 3]])
}
const fn put_u16(b: &mut [u8; Cqe::SIZE], off: usize, v: u16) {
    let x = v.to_le_bytes();
    b[off] = x[0];
    b[off + 1] = x[1];
}
const fn put_u32(b: &mut [u8; Cqe::SIZE], off: usize, v: u32) {
    let x = v.to_le_bytes();
    b[off] = x[0];
    b[off + 1] = x[1];
    b[off + 2] = x[2];
    b[off + 3] = x[3];
}

impl Cqe {
    /// Size of an entry in bytes (`CC.IOCQES = 4`).
    pub const SIZE: usize = 16;

    /// Build an entry (for device models and tests).
    #[must_use]
    pub const fn new(
        cid: u16,
        sq_id: u16,
        sq_head: u16,
        status: Status,
        phase: bool,
        result: u64,
    ) -> Self {
        let mut b = [0; Self::SIZE];
        put_u32(&mut b, offset::DW0, result as u32);
        put_u32(&mut b, offset::DW1, (result >> 32) as u32);
        put_u16(&mut b, offset::SQ_HEAD, sq_head);
        put_u16(&mut b, offset::SQ_ID, sq_id);
        put_u16(&mut b, offset::CID, cid);
        put_u16(&mut b, offset::STATUS, status.to_cqe_word(phase));
        Self(b)
    }

    /// Decode the first 16 bytes of `bytes`; `None` if too short.
    #[must_use]
    pub fn from_bytes(bytes: &[u8]) -> Option<Self> {
        let mut b = [0; Self::SIZE];
        b.copy_from_slice(bytes.get(..Self::SIZE)?);
        Some(Self(b))
    }

    /// The raw bytes.
    #[inline(always)]
    #[must_use]
    pub const fn as_bytes(&self) -> &[u8; Self::SIZE] {
        &self.0
    }
    /// Command specific result, dword 0 (`nvme_result.u32`).
    #[inline(always)]
    #[must_use]
    pub const fn result(&self) -> u32 {
        get_u32(&self.0, offset::DW0)
    }
    /// Command specific result as 64 bits, dwords 0 and 1 (`nvme_result.u64`).
    #[inline]
    #[must_use]
    pub const fn result_u64(&self) -> u64 {
        (get_u32(&self.0, offset::DW0) as u64) | ((get_u32(&self.0, offset::DW1) as u64) << 32)
    }
    /// SQ head pointer: the controller has consumed SQ entries up to (not
    /// including) this index, so the host may reuse them.
    #[inline(always)]
    #[must_use]
    pub const fn sq_head(&self) -> u16 {
        get_u16(&self.0, offset::SQ_HEAD)
    }
    /// The submission queue the command came from.
    #[inline(always)]
    #[must_use]
    pub const fn sq_id(&self) -> u16 {
        get_u16(&self.0, offset::SQ_ID)
    }
    /// Command identifier of the completed command.
    #[inline(always)]
    #[must_use]
    pub const fn cid(&self) -> u16 {
        get_u16(&self.0, offset::CID)
    }
    /// The raw 16-bit status field including the phase tag.
    #[inline(always)]
    #[must_use]
    pub const fn status_word(&self) -> u16 {
        get_u16(&self.0, offset::STATUS)
    }
    /// Phase tag, bit 0 of the status field.
    #[inline(always)]
    #[must_use]
    pub const fn phase(&self) -> bool {
        self.0[offset::STATUS] & 1 != 0
    }
    /// Phase tag of a raw status word.
    #[inline(always)]
    #[must_use]
    pub const fn phase_of(status_word: u16) -> bool {
        status_word & 1 != 0
    }
    /// Completion status.
    #[inline(always)]
    #[must_use]
    pub const fn status(&self) -> Status {
        Status::from_cqe_word(self.status_word())
    }
}

impl core::fmt::Debug for Cqe {
    fn fmt(&self, f: &mut core::fmt::Formatter<'_>) -> core::fmt::Result {
        f.debug_struct("Cqe")
            .field("cid", &self.cid())
            .field("sq_id", &self.sq_id())
            .field("sq_head", &self.sq_head())
            .field("phase", &self.phase())
            .field("status", &self.status())
            .field("result", &format_args!("{:#x}", self.result_u64()))
            .finish()
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use proptest::prelude::*;

    #[test]
    fn layout_matches_spec() {
        let c = Cqe::new(
            0x1234,
            3,
            17,
            Status::LBA_RANGE.with_dnr(),
            true,
            0xaabb_ccdd_0011_2233,
        );
        let b = c.as_bytes();
        assert_eq!(&b[0..4], &0x0011_2233u32.to_le_bytes());
        assert_eq!(&b[4..8], &0xaabb_ccddu32.to_le_bytes());
        assert_eq!(&b[8..10], &17u16.to_le_bytes());
        assert_eq!(&b[10..12], &3u16.to_le_bytes());
        assert_eq!(&b[12..14], &0x1234u16.to_le_bytes());
        assert_eq!(&b[14..16], &((0x4080u16 << 1) | 1).to_le_bytes());
        assert!(c.phase());
        assert_eq!(c.status(), Status::LBA_RANGE.with_dnr());
    }

    proptest! {
        #![proptest_config(ProptestConfig { cases: if cfg!(miri) { 8 } else { 256 }, failure_persistence: None, ..ProptestConfig::default() })]
        #[test]
        fn roundtrip(cid: u16, sqid: u16, head: u16, st in 0u16..0x8000, phase: bool, res: u64) {
            let c = Cqe::new(cid, sqid, head, Status(st), phase, res);
            prop_assert_eq!(c.cid(), cid);
            prop_assert_eq!(c.sq_id(), sqid);
            prop_assert_eq!(c.sq_head(), head);
            prop_assert_eq!(c.status(), Status(st));
            prop_assert_eq!(c.phase(), phase);
            prop_assert_eq!(Cqe::phase_of(c.status_word()), phase);
            prop_assert_eq!(c.result_u64(), res);
            prop_assert_eq!(c.result(), res as u32);
            prop_assert_eq!(Cqe::from_bytes(c.as_bytes()), Some(c));
        }
    }
}
