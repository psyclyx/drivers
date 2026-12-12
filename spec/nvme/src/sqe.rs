//! The 64-byte Submission Queue Entry (NVMe base spec §4.2, Figure 91;
//! Linux `struct nvme_common_command`).
//!
//! An [`Sqe`] is a plain array the driver fills on its stack and copies into
//! the queue in one 64-byte write, which is exactly what Linux's
//! `nvme_sq_copy_cmd()` does with `memcpy`. Every accessor is a `const fn`
//! on fixed byte offsets, so command templates can be constants and a
//! fuzzer can decode captured entries with the same code.
//!
//! Layout (byte offsets):
//!
//! | Bytes | Field |
//! |-------|-------|
//! | 0     | Opcode (OPC) |
//! | 1     | Flags: FUSE bits 1:0, PSDT bits 7:6 |
//! | 2..4  | Command Identifier (CID) |
//! | 4..8  | Namespace Identifier (NSID) |
//! | 8..16 | CDW2, CDW3 (command specific) |
//! | 16..24| Metadata Pointer (MPTR) |
//! | 24..40| Data Pointer (DPTR): PRP1/PRP2 or one SGL descriptor |
//! | 40..64| CDW10..CDW15 |

/// Byte offsets of SQE fields.
pub mod offset {
    /// Opcode.
    pub const OPCODE: usize = 0;
    /// Flags (FUSE, PSDT).
    pub const FLAGS: usize = 1;
    /// Command identifier.
    pub const CID: usize = 2;
    /// Namespace identifier.
    pub const NSID: usize = 4;
    /// Command dword 2.
    pub const CDW2: usize = 8;
    /// Command dword 3.
    pub const CDW3: usize = 12;
    /// Metadata pointer.
    pub const MPTR: usize = 16;
    /// Data pointer (16 bytes).
    pub const DPTR: usize = 24;
    /// PRP entry 1.
    pub const PRP1: usize = 24;
    /// PRP entry 2.
    pub const PRP2: usize = 32;
    /// Command dword 10.
    pub const CDW10: usize = 40;
    /// Command dword 11.
    pub const CDW11: usize = 44;
    /// Command dword 12.
    pub const CDW12: usize = 48;
    /// Command dword 13.
    pub const CDW13: usize = 52;
    /// Command dword 14.
    pub const CDW14: usize = 56;
    /// Command dword 15.
    pub const CDW15: usize = 60;
}

/// Bits of the flags byte (`NVME_CMD_*` in Linux).
pub mod flags {
    /// Fused operation, first command (`NVME_CMD_FUSE_FIRST`).
    pub const FUSE_FIRST: u8 = 1 << 0;
    /// Fused operation, second command (`NVME_CMD_FUSE_SECOND`).
    pub const FUSE_SECOND: u8 = 1 << 1;
    /// PRP/SGL Data Transfer field mask (PSDT, bits 7:6).
    pub const PSDT_MASK: u8 = 0xc0;
    /// PSDT = 00b: PRPs are used for the transfer.
    pub const PSDT_PRP: u8 = 0;
    /// PSDT = 01b: SGL for data; MPTR is a contiguous metadata buffer
    /// (`NVME_CMD_SGL_METABUF`). This is what Linux sets for SGL I/O.
    pub const PSDT_SGL_METABUF: u8 = 1 << 6;
    /// PSDT = 10b: SGL for data and MPTR points to an SGL segment
    /// (`NVME_CMD_SGL_METASEG`).
    pub const PSDT_SGL_METASEG: u8 = 1 << 7;
}

/// One submission queue entry.
#[derive(Clone, Copy, PartialEq, Eq, Hash)]
#[repr(transparent)]
pub struct Sqe(pub [u8; Sqe::SIZE]);

const fn put_u16(b: &mut [u8; Sqe::SIZE], off: usize, v: u16) {
    let x = v.to_le_bytes();
    b[off] = x[0];
    b[off + 1] = x[1];
}
const fn put_u32(b: &mut [u8; Sqe::SIZE], off: usize, v: u32) {
    let x = v.to_le_bytes();
    b[off] = x[0];
    b[off + 1] = x[1];
    b[off + 2] = x[2];
    b[off + 3] = x[3];
}
const fn put_u64(b: &mut [u8; Sqe::SIZE], off: usize, v: u64) {
    put_u32(b, off, v as u32);
    put_u32(b, off + 4, (v >> 32) as u32);
}
const fn get_u16(b: &[u8; Sqe::SIZE], off: usize) -> u16 {
    u16::from_le_bytes([b[off], b[off + 1]])
}
const fn get_u32(b: &[u8; Sqe::SIZE], off: usize) -> u32 {
    u32::from_le_bytes([b[off], b[off + 1], b[off + 2], b[off + 3]])
}
const fn get_u64(b: &[u8; Sqe::SIZE], off: usize) -> u64 {
    (get_u32(b, off) as u64) | ((get_u32(b, off + 4) as u64) << 32)
}

impl Sqe {
    /// Size of an entry in bytes (`CC.IOSQES = 6`).
    pub const SIZE: usize = 64;

    /// An all-zero entry.
    #[must_use]
    pub const fn zeroed() -> Self {
        Self([0; Self::SIZE])
    }

    /// An entry with only the opcode set.
    #[must_use]
    pub const fn new(opcode: u8) -> Self {
        Self::zeroed().with_opcode(opcode)
    }

    /// Decode the first 64 bytes of `bytes`; `None` if too short.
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

    /// Opcode.
    #[inline]
    #[must_use]
    pub const fn opcode(&self) -> u8 {
        self.0[offset::OPCODE]
    }
    /// Flags byte (FUSE and PSDT).
    #[inline]
    #[must_use]
    pub const fn flags(&self) -> u8 {
        self.0[offset::FLAGS]
    }
    /// PSDT field: does this command use SGLs?
    #[inline]
    #[must_use]
    pub const fn uses_sgl(&self) -> bool {
        self.flags() & flags::PSDT_MASK != flags::PSDT_PRP
    }
    /// Command identifier.
    #[inline]
    #[must_use]
    pub const fn cid(&self) -> u16 {
        get_u16(&self.0, offset::CID)
    }
    /// Namespace identifier.
    #[inline]
    #[must_use]
    pub const fn nsid(&self) -> u32 {
        get_u32(&self.0, offset::NSID)
    }
    /// Command dword 2.
    #[inline]
    #[must_use]
    pub const fn cdw2(&self) -> u32 {
        get_u32(&self.0, offset::CDW2)
    }
    /// Command dword 3.
    #[inline]
    #[must_use]
    pub const fn cdw3(&self) -> u32 {
        get_u32(&self.0, offset::CDW3)
    }
    /// Metadata pointer.
    #[inline]
    #[must_use]
    pub const fn mptr(&self) -> u64 {
        get_u64(&self.0, offset::MPTR)
    }
    /// PRP entry 1 (or the low 8 bytes of an SGL descriptor).
    #[inline]
    #[must_use]
    pub const fn prp1(&self) -> u64 {
        get_u64(&self.0, offset::PRP1)
    }
    /// PRP entry 2 (or the high 8 bytes of an SGL descriptor).
    #[inline]
    #[must_use]
    pub const fn prp2(&self) -> u64 {
        get_u64(&self.0, offset::PRP2)
    }
    /// The 16-byte data pointer field.
    #[inline]
    #[must_use]
    pub const fn dptr(&self) -> [u8; 16] {
        let b = &self.0;
        let o = offset::DPTR;
        [
            b[o],
            b[o + 1],
            b[o + 2],
            b[o + 3],
            b[o + 4],
            b[o + 5],
            b[o + 6],
            b[o + 7],
            b[o + 8],
            b[o + 9],
            b[o + 10],
            b[o + 11],
            b[o + 12],
            b[o + 13],
            b[o + 14],
            b[o + 15],
        ]
    }
    /// Command dword `10 + n`, for `n` in `0..6`.
    #[inline]
    #[must_use]
    pub const fn cdw(&self, n: usize) -> u32 {
        assert!(n >= 10 && n <= 15, "cdw index must be 10..=15");
        get_u32(&self.0, offset::CDW10 + (n - 10) * 4)
    }
    /// Command dword 10.
    #[inline]
    #[must_use]
    pub const fn cdw10(&self) -> u32 {
        get_u32(&self.0, offset::CDW10)
    }
    /// Command dword 11.
    #[inline]
    #[must_use]
    pub const fn cdw11(&self) -> u32 {
        get_u32(&self.0, offset::CDW11)
    }
    /// Command dword 12.
    #[inline]
    #[must_use]
    pub const fn cdw12(&self) -> u32 {
        get_u32(&self.0, offset::CDW12)
    }
    /// Command dword 13.
    #[inline]
    #[must_use]
    pub const fn cdw13(&self) -> u32 {
        get_u32(&self.0, offset::CDW13)
    }
    /// Command dword 14.
    #[inline]
    #[must_use]
    pub const fn cdw14(&self) -> u32 {
        get_u32(&self.0, offset::CDW14)
    }
    /// Command dword 15.
    #[inline]
    #[must_use]
    pub const fn cdw15(&self) -> u32 {
        get_u32(&self.0, offset::CDW15)
    }

    /// Set the opcode.
    #[inline]
    #[must_use]
    pub const fn with_opcode(mut self, v: u8) -> Self {
        self.0[offset::OPCODE] = v;
        self
    }
    /// Set the flags byte.
    #[inline]
    #[must_use]
    pub const fn with_flags(mut self, v: u8) -> Self {
        self.0[offset::FLAGS] = v;
        self
    }
    /// Set the command identifier.
    #[inline]
    #[must_use]
    pub const fn with_cid(mut self, v: u16) -> Self {
        put_u16(&mut self.0, offset::CID, v);
        self
    }
    /// Set the command identifier in place (the data path does this last,
    /// on a prebuilt template).
    #[inline(always)]
    pub const fn set_cid(&mut self, v: u16) {
        put_u16(&mut self.0, offset::CID, v);
    }
    /// Set the namespace identifier.
    #[inline]
    #[must_use]
    pub const fn with_nsid(mut self, v: u32) -> Self {
        put_u32(&mut self.0, offset::NSID, v);
        self
    }
    /// Set command dword 2.
    #[inline]
    #[must_use]
    pub const fn with_cdw2(mut self, v: u32) -> Self {
        put_u32(&mut self.0, offset::CDW2, v);
        self
    }
    /// Set command dword 3.
    #[inline]
    #[must_use]
    pub const fn with_cdw3(mut self, v: u32) -> Self {
        put_u32(&mut self.0, offset::CDW3, v);
        self
    }
    /// Set the metadata pointer.
    #[inline]
    #[must_use]
    pub const fn with_mptr(mut self, v: u64) -> Self {
        put_u64(&mut self.0, offset::MPTR, v);
        self
    }
    /// Set PRP1 and PRP2 and mark the transfer as PRP-based (PSDT = 0).
    #[inline]
    #[must_use]
    pub const fn with_prps(mut self, prp1: u64, prp2: u64) -> Self {
        put_u64(&mut self.0, offset::PRP1, prp1);
        put_u64(&mut self.0, offset::PRP2, prp2);
        self.0[offset::FLAGS] &= !flags::PSDT_MASK;
        self
    }
    /// Set the data pointer to an SGL descriptor and PSDT to
    /// [`flags::PSDT_SGL_METABUF`], as Linux `nvme_pci_setup_sgls()` does.
    #[inline]
    #[must_use]
    pub const fn with_sgl(mut self, desc: [u8; 16]) -> Self {
        let mut i = 0;
        while i < 16 {
            self.0[offset::DPTR + i] = desc[i];
            i += 1;
        }
        self.0[offset::FLAGS] =
            (self.0[offset::FLAGS] & !flags::PSDT_MASK) | flags::PSDT_SGL_METABUF;
        self
    }
    /// Set command dword `n` for `n` in `10..=15`.
    #[inline]
    #[must_use]
    pub const fn with_cdw(mut self, n: usize, v: u32) -> Self {
        assert!(n >= 10 && n <= 15, "cdw index must be 10..=15");
        put_u32(&mut self.0, offset::CDW10 + (n - 10) * 4, v);
        self
    }
    /// Set command dword 10.
    #[inline]
    #[must_use]
    pub const fn with_cdw10(self, v: u32) -> Self {
        self.with_cdw(10, v)
    }
    /// Set command dword 11.
    #[inline]
    #[must_use]
    pub const fn with_cdw11(self, v: u32) -> Self {
        self.with_cdw(11, v)
    }
    /// Set command dword 12.
    #[inline]
    #[must_use]
    pub const fn with_cdw12(self, v: u32) -> Self {
        self.with_cdw(12, v)
    }
    /// Set command dword 13.
    #[inline]
    #[must_use]
    pub const fn with_cdw13(self, v: u32) -> Self {
        self.with_cdw(13, v)
    }
    /// Set command dword 14.
    #[inline]
    #[must_use]
    pub const fn with_cdw14(self, v: u32) -> Self {
        self.with_cdw(14, v)
    }
    /// Set command dword 15.
    #[inline]
    #[must_use]
    pub const fn with_cdw15(self, v: u32) -> Self {
        self.with_cdw(15, v)
    }
}

impl Default for Sqe {
    fn default() -> Self {
        Self::zeroed()
    }
}

impl core::fmt::Debug for Sqe {
    fn fmt(&self, f: &mut core::fmt::Formatter<'_>) -> core::fmt::Result {
        f.debug_struct("Sqe")
            .field("opcode", &format_args!("{:#04x}", self.opcode()))
            .field("flags", &format_args!("{:#04x}", self.flags()))
            .field("cid", &self.cid())
            .field("nsid", &self.nsid())
            .field("prp1", &format_args!("{:#x}", self.prp1()))
            .field("prp2", &format_args!("{:#x}", self.prp2()))
            .field("cdw10", &format_args!("{:#x}", self.cdw10()))
            .field("cdw11", &format_args!("{:#x}", self.cdw11()))
            .field("cdw12", &format_args!("{:#x}", self.cdw12()))
            .field("cdw13", &format_args!("{:#x}", self.cdw13()))
            .field("cdw14", &format_args!("{:#x}", self.cdw14()))
            .field("cdw15", &format_args!("{:#x}", self.cdw15()))
            .finish()
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use proptest::prelude::*;

    #[test]
    fn layout_matches_spec() {
        let s = Sqe::new(0x02)
            .with_flags(0x40)
            .with_cid(0xbeef)
            .with_nsid(1)
            .with_cdw2(2)
            .with_cdw3(3)
            .with_mptr(0x1122_3344_5566_7788)
            .with_prps(0x1000, 0x2000)
            .with_cdw10(10)
            .with_cdw15(15);
        let b = s.as_bytes();
        assert_eq!(b[0], 0x02);
        // with_prps clears PSDT
        assert_eq!(b[1], 0x00);
        assert_eq!(&b[2..4], &0xbeefu16.to_le_bytes());
        assert_eq!(&b[4..8], &1u32.to_le_bytes());
        assert_eq!(&b[16..24], &0x1122_3344_5566_7788u64.to_le_bytes());
        assert_eq!(&b[24..32], &0x1000u64.to_le_bytes());
        assert_eq!(&b[32..40], &0x2000u64.to_le_bytes());
        assert_eq!(&b[40..44], &10u32.to_le_bytes());
        assert_eq!(&b[60..64], &15u32.to_le_bytes());
        assert!(!s.uses_sgl());
        let s = s.with_sgl([0xaa; 16]);
        assert!(s.uses_sgl());
        assert_eq!(s.flags(), flags::PSDT_SGL_METABUF);
        assert_eq!(s.dptr(), [0xaa; 16]);
    }

    proptest! {
        #![proptest_config(ProptestConfig { cases: if cfg!(miri) { 8 } else { 256 }, failure_persistence: None, ..ProptestConfig::default() })]
        #[test]
        fn fields_roundtrip(op: u8, fl: u8, cid: u16, nsid: u32, c2: u32, c3: u32, mp: u64, p1: u64, p2: u64,
                            d in prop::array::uniform6(any::<u32>())) {
            let mut s = Sqe::new(op).with_flags(fl).with_cid(cid).with_nsid(nsid).with_cdw2(c2)
                .with_cdw3(c3).with_mptr(mp).with_prps(p1, p2);
            for (i, v) in d.iter().enumerate() {
                s = s.with_cdw(10 + i, *v);
            }
            prop_assert_eq!(s.opcode(), op);
            prop_assert_eq!(s.flags(), fl & !flags::PSDT_MASK);
            prop_assert_eq!(s.cid(), cid);
            prop_assert_eq!(s.nsid(), nsid);
            prop_assert_eq!(s.cdw2(), c2);
            prop_assert_eq!(s.cdw3(), c3);
            prop_assert_eq!(s.mptr(), mp);
            prop_assert_eq!(s.prp1(), p1);
            prop_assert_eq!(s.prp2(), p2);
            prop_assert_eq!([s.cdw10(), s.cdw11(), s.cdw12(), s.cdw13(), s.cdw14(), s.cdw15()], d);
            prop_assert_eq!(Sqe::from_bytes(s.as_bytes()), Some(s));
        }

        #[test]
        fn setters_touch_only_their_bytes(init in prop::array::uniform32(any::<u8>()), cid: u16) {
            let mut raw = [0u8; 64];
            raw[..32].copy_from_slice(&init);
            raw[32..].copy_from_slice(&init);
            let s = Sqe(raw).with_cid(cid);
            for (i, (a, b)) in raw.iter().zip(s.0.iter()).enumerate() {
                if !(2..4).contains(&i) {
                    prop_assert_eq!(a, b);
                }
            }
        }
    }
}
