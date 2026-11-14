//! NVM command set I/O command encoders and decoders (NVM Command Set spec
//! §3; Linux `enum nvme_opcode`, `struct nvme_rw_command`,
//! `nvme_setup_rw()`, `nvme_setup_flush()`, `nvme_setup_write_zeroes()`,
//! `nvme_setup_discard()`).

use super::sqe::Sqe;
use crate::error::Invalid;

/// NVM command set opcodes (`nvme_cmd_*`).
pub mod opcode {
    #![allow(missing_docs)]
    pub const FLUSH: u8 = 0x00;
    pub const WRITE: u8 = 0x01;
    pub const READ: u8 = 0x02;
    pub const WRITE_UNCORRECTABLE: u8 = 0x04;
    pub const COMPARE: u8 = 0x05;
    pub const WRITE_ZEROES: u8 = 0x08;
    pub const DSM: u8 = 0x09;
    pub const VERIFY: u8 = 0x0c;
    pub const RESV_REGISTER: u8 = 0x0d;
    pub const RESV_REPORT: u8 = 0x0e;
    pub const RESV_ACQUIRE: u8 = 0x11;
    pub const IO_MGMT_RECV: u8 = 0x12;
    pub const RESV_RELEASE: u8 = 0x15;
    pub const ZONE_MGMT_SEND: u8 = 0x79;
    pub const ZONE_MGMT_RECV: u8 = 0x7a;
    pub const ZONE_APPEND: u8 = 0x7d;
}

/// Name of an NVM opcode, for diagnostics (Linux `nvme_opcode_name`).
#[must_use]
pub const fn opcode_name(op: u8) -> &'static str {
    match op {
        opcode::FLUSH => "Flush",
        opcode::WRITE => "Write",
        opcode::READ => "Read",
        opcode::WRITE_UNCORRECTABLE => "Write Uncorrectable",
        opcode::COMPARE => "Compare",
        opcode::WRITE_ZEROES => "Write Zeroes",
        opcode::DSM => "Dataset Management",
        opcode::VERIFY => "Verify",
        opcode::RESV_REGISTER => "Reservation Register",
        opcode::RESV_REPORT => "Reservation Report",
        opcode::RESV_ACQUIRE => "Reservation Acquire",
        opcode::IO_MGMT_RECV => "I/O Management Receive",
        opcode::RESV_RELEASE => "Reservation Release",
        opcode::ZONE_MGMT_SEND => "Zone Management Send",
        opcode::ZONE_MGMT_RECV => "Zone Management Receive",
        opcode::ZONE_APPEND => "Zone Append",
        _ => "unknown nvm opcode",
    }
}

/// Bits of the 16-bit `control` field in CDW12 bits 31:16 (`NVME_RW_*`).
pub mod control {
    /// Limited Retry (`NVME_RW_LR`).
    pub const LR: u16 = 1 << 15;
    /// Force Unit Access (`NVME_RW_FUA`).
    pub const FUA: u16 = 1 << 14;
    /// Protection Information Action: strip/insert (`NVME_RW_PRINFO_PRACT`).
    pub const PRINFO_PRACT: u16 = 1 << 13;
    /// Protection Information Check: guard (`NVME_RW_PRINFO_PRCHK_GUARD`).
    pub const PRINFO_PRCHK_GUARD: u16 = 1 << 12;
    /// Protection Information Check: application tag.
    pub const PRINFO_PRCHK_APP: u16 = 1 << 11;
    /// Protection Information Check: reference tag.
    pub const PRINFO_PRCHK_REF: u16 = 1 << 10;
    /// Write Zeroes: Deallocate (`NVME_WZ_DEAC`).
    pub const WZ_DEAC: u16 = 1 << 9;
    /// Directive Type: streams (`NVME_RW_DTYPE_STREAMS`), bits 7:4.
    pub const DTYPE_STREAMS: u16 = 1 << 4;
    /// Directive Type: data placement (`NVME_RW_DTYPE_DPLCMT`).
    pub const DTYPE_DPLCMT: u16 = 2 << 4;
}

/// Dataset Management hints in CDW13 bits 7:0 (`NVME_RW_DSM_*`).
pub mod dsm_hint {
    /// Access Frequency: read-ahead / prefetch (`NVME_RW_DSM_FREQ_PREFETCH`).
    pub const FREQ_PREFETCH: u8 = 7;
    /// Sequential Request (`NVME_RW_DSM_SEQ_REQ`).
    pub const SEQ_REQ: u8 = 1 << 6;
    /// Incompressible (`NVME_RW_DSM_COMPRESSED`).
    pub const COMPRESSED: u8 = 1 << 7;
}

/// Dataset Management CDW11 attributes (`NVME_DSMGMT_*`).
pub mod dsm_attr {
    /// Integral Dataset for Read.
    pub const IDR: u32 = 1 << 0;
    /// Integral Dataset for Write.
    pub const IDW: u32 = 1 << 1;
    /// Attribute - Deallocate. This is "discard".
    pub const AD: u32 = 1 << 2;
}

/// Largest number of ranges in one Dataset Management command
/// (`NVME_DSM_MAX_RANGES`).
pub const DSM_MAX_RANGES: u32 = 256;
/// Largest block count in one Read/Write/Write Zeroes (`NLB` is 16 bits,
/// 0's based).
pub const MAX_BLOCKS_PER_COMMAND: u32 = 1 << 16;

/// Read / Write (NVM Command Set §3.2.4, §3.2.6). Linux `nvme_setup_rw()`.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct ReadWrite {
    /// Namespace identifier.
    pub nsid: u32,
    /// Starting LBA.
    pub slba: u64,
    /// Number of logical blocks, 1..=65536 (encoded 0's based in `NLB`).
    pub nlb: u32,
    /// Control flags; see [`control`].
    pub control: u16,
    /// Dataset Management hints; see [`dsm_hint`].
    pub dsm: u8,
    /// Directive Specific (CDW13 bits 31:16; stream id or placement id).
    pub dspec: u16,
    /// Initial Logical Block Reference Tag (CDW14), PI only.
    pub reftag: u32,
    /// Logical Block Application Tag (CDW15 bits 15:0), PI only.
    pub lbat: u16,
    /// Logical Block Application Tag Mask (CDW15 bits 31:16), PI only.
    pub lbatm: u16,
}

impl ReadWrite {
    /// A plain read or write of `nlb` blocks at `slba`.
    #[must_use]
    pub const fn new(nsid: u32, slba: u64, nlb: u32) -> Self {
        Self {
            nsid,
            slba,
            nlb,
            control: 0,
            dsm: 0,
            dspec: 0,
            reftag: 0,
            lbat: 0,
            lbatm: 0,
        }
    }
    /// Force Unit Access (Linux: `REQ_FUA`).
    #[must_use]
    pub const fn fua(mut self) -> Self {
        self.control |= control::FUA;
        self
    }
    /// Limited Retry (Linux: `REQ_FAILFAST_DEV | REQ_RAHEAD`).
    #[must_use]
    pub const fn limited_retry(mut self) -> Self {
        self.control |= control::LR;
        self
    }
    /// Encode with opcode `op` ([`opcode::READ`], [`opcode::WRITE`],
    /// [`opcode::COMPARE`], ...). Data pointer left for the caller.
    pub const fn encode(self, op: u8) -> Result<Sqe, Invalid> {
        if self.nlb == 0 || self.nlb > MAX_BLOCKS_PER_COMMAND {
            return Err(Invalid::BlockCount(self.nlb));
        }
        Ok(Sqe::new(op)
            .with_nsid(self.nsid)
            .with_cdw10(self.slba as u32)
            .with_cdw11((self.slba >> 32) as u32)
            .with_cdw12((self.nlb - 1) | ((self.control as u32) << 16))
            .with_cdw13(self.dsm as u32 | ((self.dspec as u32) << 16))
            .with_cdw14(self.reftag)
            .with_cdw15(self.lbat as u32 | ((self.lbatm as u32) << 16)))
    }
    /// Encode as a Read.
    pub const fn read(self) -> Result<Sqe, Invalid> {
        self.encode(opcode::READ)
    }
    /// Encode as a Write.
    pub const fn write(self) -> Result<Sqe, Invalid> {
        self.encode(opcode::WRITE)
    }
    /// Decode a Read, Write, Compare, Write Uncorrectable, Verify or Write
    /// Zeroes (they share the layout); `None` for other opcodes.
    #[must_use]
    pub const fn decode(s: &Sqe) -> Option<Self> {
        match s.opcode() {
            opcode::READ
            | opcode::WRITE
            | opcode::COMPARE
            | opcode::WRITE_UNCORRECTABLE
            | opcode::VERIFY
            | opcode::WRITE_ZEROES => {}
            _ => return None,
        }
        Some(Self {
            nsid: s.nsid(),
            slba: s.cdw10() as u64 | ((s.cdw11() as u64) << 32),
            nlb: (s.cdw12() & 0xffff) + 1,
            control: (s.cdw12() >> 16) as u16,
            dsm: s.cdw13() as u8,
            dspec: (s.cdw13() >> 16) as u16,
            reftag: s.cdw14(),
            lbat: s.cdw15() as u16,
            lbatm: (s.cdw15() >> 16) as u16,
        })
    }
    /// Length of the transfer in bytes for a block size of `1 << block_shift`.
    #[must_use]
    pub const fn byte_len(&self, block_shift: u8) -> u64 {
        (self.nlb as u64) << block_shift
    }
}

/// Flush (§3.2.2): commit the volatile write cache for `nsid`
/// (`NSID_ALL` for every namespace, if the controller supports it).
/// Linux `nvme_setup_flush()`.
#[must_use]
pub const fn flush(nsid: u32) -> Sqe {
    Sqe::new(opcode::FLUSH).with_nsid(nsid)
}

/// Write Zeroes (§3.2.8). Linux `nvme_setup_write_zeroes()`. `deac` asks
/// the controller to deallocate the blocks as well (`NVME_WZ_DEAC`), which
/// Linux sets when the namespace reports `NVME_NS_DEAC`.
pub const fn write_zeroes(nsid: u32, slba: u64, nlb: u32, deac: bool) -> Result<Sqe, Invalid> {
    let mut rw = ReadWrite::new(nsid, slba, nlb);
    if deac {
        rw.control |= control::WZ_DEAC;
    }
    rw.encode(opcode::WRITE_ZEROES)
}

/// One Dataset Management range (`struct nvme_dsm_range`, 16 bytes).
#[derive(Debug, Clone, Copy, PartialEq, Eq, Default)]
pub struct DsmRange {
    /// Context Attributes (0 for discard).
    pub cattr: u32,
    /// Number of logical blocks (1-based: the spec's `Length in LBAs`).
    pub nlb: u32,
    /// Starting LBA.
    pub slba: u64,
}

impl DsmRange {
    /// Size of one encoded range.
    pub const SIZE: usize = 16;

    /// Encode.
    #[must_use]
    pub const fn to_bytes(self) -> [u8; Self::SIZE] {
        let c = self.cattr.to_le_bytes();
        let n = self.nlb.to_le_bytes();
        let s = self.slba.to_le_bytes();
        [
            c[0], c[1], c[2], c[3], n[0], n[1], n[2], n[3], s[0], s[1], s[2], s[3], s[4], s[5],
            s[6], s[7],
        ]
    }
    /// Decode.
    #[must_use]
    pub const fn from_bytes(b: [u8; Self::SIZE]) -> Self {
        Self {
            cattr: u32::from_le_bytes([b[0], b[1], b[2], b[3]]),
            nlb: u32::from_le_bytes([b[4], b[5], b[6], b[7]]),
            slba: u64::from_le_bytes([b[8], b[9], b[10], b[11], b[12], b[13], b[14], b[15]]),
        }
    }
}

/// Dataset Management (§3.2.3): `nr_ranges` [`DsmRange`]s are in the data
/// buffer. Linux `nvme_setup_discard()` uses `attributes = NVME_DSMGMT_AD`.
///
/// Linux always allocates a buffer for `DSM_MAX_RANGES` entries because
/// "some devices do not consider the DSM Number of Ranges field when
/// determining how much data to DMA"; callers should do the same.
pub const fn dataset_management(
    nsid: u32,
    nr_ranges: u32,
    attributes: u32,
) -> Result<Sqe, Invalid> {
    if nr_ranges == 0 || nr_ranges > DSM_MAX_RANGES {
        return Err(Invalid::RangeCount(nr_ranges));
    }
    Ok(Sqe::new(opcode::DSM)
        .with_nsid(nsid)
        .with_cdw10(nr_ranges - 1)
        .with_cdw11(attributes))
}

/// Decoded Dataset Management fields.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct DatasetManagement {
    /// Namespace identifier.
    pub nsid: u32,
    /// Number of ranges, 1..=256.
    pub nr_ranges: u32,
    /// Attributes; see [`dsm_attr`].
    pub attributes: u32,
}

impl DatasetManagement {
    /// Decode; `None` if the opcode is not DSM.
    #[must_use]
    pub const fn decode(s: &Sqe) -> Option<Self> {
        if s.opcode() != opcode::DSM {
            return None;
        }
        Some(Self {
            nsid: s.nsid(),
            nr_ranges: (s.cdw10() & 0xff) + 1,
            attributes: s.cdw11(),
        })
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use proptest::prelude::*;

    #[test]
    fn rw_matches_linux_setup_rw() {
        // nvme_setup_rw: slba in cdw10/11, length-1 in low 16 of cdw12,
        // control (FUA = 1<<14) in high 16, dsmgmt in cdw13.
        let s = ReadWrite::new(1, 0x1_0000_0010, 8).fua().write().unwrap();
        assert_eq!(s.opcode(), opcode::WRITE);
        assert_eq!(s.nsid(), 1);
        assert_eq!(s.cdw10(), 0x10);
        assert_eq!(s.cdw11(), 1);
        assert_eq!(s.cdw12(), 7 | ((1u32 << 14) << 16));
        assert_eq!(s.cdw13(), 0);
        assert!(ReadWrite::new(1, 0, 0).read().is_err());
        assert!(ReadWrite::new(1, 0, 65537).read().is_err());
        assert!(ReadWrite::new(1, 0, 65536).read().is_ok());
    }

    #[test]
    fn write_zeroes_deac() {
        let s = write_zeroes(1, 100, 2, true).unwrap();
        assert_eq!(s.opcode(), opcode::WRITE_ZEROES);
        assert_eq!(s.cdw12(), 1 | ((1u32 << 9) << 16));
        let d = ReadWrite::decode(&s).unwrap();
        assert_eq!((d.slba, d.nlb), (100, 2));
    }

    #[test]
    fn dsm_encoding() {
        let s = dataset_management(1, 3, dsm_attr::AD).unwrap();
        assert_eq!(s.cdw10(), 2);
        assert_eq!(s.cdw11(), 4);
        assert_eq!(
            DatasetManagement::decode(&s),
            Some(DatasetManagement {
                nsid: 1,
                nr_ranges: 3,
                attributes: 4
            })
        );
        assert!(dataset_management(1, 0, 0).is_err());
        assert!(dataset_management(1, 257, 0).is_err());
        assert_eq!(flush(5).opcode(), opcode::FLUSH);
        assert_eq!(flush(5).nsid(), 5);
    }

    proptest! {
        #![proptest_config(ProptestConfig { cases: if cfg!(miri) { 8 } else { 256 }, failure_persistence: None, ..ProptestConfig::default() })]
        #[test]
        fn rw_roundtrip(nsid: u32, slba: u64, nlb in 1u32..=65536, control: u16, dsm: u8, dspec: u16,
                        reftag: u32, lbat: u16, lbatm: u16, write: bool) {
            let rw = ReadWrite { nsid, slba, nlb, control, dsm, dspec, reftag, lbat, lbatm };
            let s = if write { rw.write() } else { rw.read() }.unwrap();
            prop_assert_eq!(ReadWrite::decode(&s), Some(rw));
            prop_assert_eq!(s.opcode(), if write { opcode::WRITE } else { opcode::READ });
        }
        #[test]
        fn dsm_range_roundtrip(cattr: u32, nlb: u32, slba: u64) {
            let r = DsmRange { cattr, nlb, slba };
            prop_assert_eq!(DsmRange::from_bytes(r.to_bytes()), r);
        }
    }
}
