//! Primary fault records (VT-d §7.2.1, §11.4.14) and Linux's fault reason
//! table (`dmar.c` `dma_remap_fault_reasons`, `dma_remap_sm_fault_reasons`,
//! `irq_remap_fault_reasons`, `dmar_get_fault_reason()`,
//! `dmar_fault_do_one()`).

use core::fmt;

use super::caps::SourceId;

/// `DMA_FRCD_F` in the record's top dword: the record holds a fault.
pub const DMA_FRCD_F: u32 = 1 << 31;

/// Which kind of request faulted (`dma_frcd_type()`: 1 = read).
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum Access {
    /// A DMA write (`T` = 0).
    Write,
    /// A DMA read (`T` = 1).
    Read,
}

/// Which remapping function a fault reason belongs to.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum FaultClass {
    /// DMA remapping (legacy reasons 0x0..=0xd, scalable-mode 0x30..).
    DmaRemap,
    /// Interrupt remapping (0x20..=0x26).
    IntrRemap,
    /// A reason Linux has no name for.
    Unknown,
}

/// One decoded fault recording register.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct FaultRecord {
    /// Fault reason (`dma_frcd_fault_reason()`).
    pub reason: u8,
    /// The requester (`dma_frcd_source_id()`).
    pub source: SourceId,
    /// The faulting page (`dma_frcd_page_addr()`), or for an
    /// interrupt-remapping fault the interrupt index in bits 63:48.
    pub addr: u64,
    /// Read or write.
    pub access: Access,
    /// The PASID, when the request carried one (`dma_frcd_pasid_present()`).
    pub pasid: Option<u32>,
}

impl FaultRecord {
    /// Decode the four dwords of a record (`dwords[3]` is the top one).
    /// `None` if `F` is clear.
    #[must_use]
    pub const fn decode(dwords: [u32; 4]) -> Option<Self> {
        let top = dwords[3];
        if top & DMA_FRCD_F == 0 {
            return None;
        }
        let sid = dwords[2];
        let lo = (dwords[0] as u64) | ((dwords[1] as u64) << 32);
        Some(Self {
            reason: (top & 0xff) as u8,
            source: SourceId((sid & 0xffff) as u16),
            addr: lo & !0xfff,
            access: if (top >> 30) & 1 != 0 {
                Access::Read
            } else {
                Access::Write
            },
            pasid: if (sid >> 31) & 1 != 0 {
                Some((top >> 8) & 0xf_ffff)
            } else {
                None
            },
        })
    }

    /// The record's four dwords (what a model writes; `F` set).
    #[must_use]
    pub const fn encode(&self) -> [u32; 4] {
        let t = match self.access {
            Access::Read => 1u32 << 30,
            Access::Write => 0,
        };
        let (pv, pp) = match self.pasid {
            Some(p) => ((p & 0xf_ffff) << 8, 1u32 << 31),
            None => (0, 0),
        };
        [
            (self.addr & !0xfff) as u32,
            (self.addr >> 32) as u32,
            self.source.0 as u32 | pp,
            DMA_FRCD_F | t | pv | self.reason as u32,
        ]
    }

    /// Linux's text and class for the reason.
    #[must_use]
    pub fn reason_text(&self) -> (&'static str, FaultClass) {
        fault_reason(self.reason)
    }
}

impl fmt::Display for FaultRecord {
    /// Linux `dmar_fault_do_one()`'s line (without the segment).
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        let (text, class) = self.reason_text();
        if class == FaultClass::IntrRemap {
            return write!(
                f,
                "[INTR-REMAP] Request device [{}] fault index {:#x} [fault reason {:#04x}] {text}",
                self.source,
                self.addr >> 48,
                self.reason
            );
        }
        let kind = match self.access {
            Access::Read => "DMA Read",
            Access::Write => "DMA Write",
        };
        match self.pasid {
            None => write!(f, "[{kind} NO_PASID]")?,
            Some(p) => write!(f, "[{kind} PASID {p:#x}]")?,
        }
        write!(
            f,
            " Request device [{}] fault addr {:#x} [fault reason {:#04x}] {text}",
            self.source, self.addr, self.reason
        )
    }
}

const DMA_REMAP: [&str; 14] = [
    "Software",
    "Present bit in root entry is clear",
    "Present bit in context entry is clear",
    "Invalid context entry",
    "Access beyond MGAW",
    "PTE Write access is not set",
    "PTE Read access is not set",
    "Next page table ptr is invalid",
    "Root table address invalid",
    "Context table ptr is invalid",
    "non-zero reserved fields in RTP",
    "non-zero reserved fields in CTP",
    "non-zero reserved fields in PTE",
    "PCE for translation request specifies blocking",
];

const IRQ_REMAP: [&str; 7] = [
    "Detected reserved fields in the decoded interrupt-remapped request",
    "Interrupt index exceeded the interrupt-remapping table size",
    "Present field in the IRTE entry is clear",
    "Error accessing interrupt-remapping table pointed by IRTA_REG",
    "Detected reserved fields in the IRTE entry",
    "Blocked a compatibility format interrupt request",
    "Blocked an interrupt request due to source-id verification failure",
];

/// Scalable-mode reasons from 0x30, with Linux's "Unknown" gaps.
const SM_REMAP: [&str; 0x61] = {
    let mut t = ["Unknown"; 0x61];
    t[0x00] = "SM: Invalid Root Table Address";
    t[0x01] = "SM: TTM 0 for request with PASID";
    t[0x02] = "SM: TTM 0 for page group request";
    t[0x08] = "SM: Error attempting to access Root Entry";
    t[0x09] = "SM: Present bit in Root Entry is clear";
    t[0x0a] = "SM: Non-zero reserved field set in Root Entry";
    t[0x10] = "SM: Error attempting to access Context Entry";
    t[0x11] = "SM: Present bit in Context Entry is clear";
    t[0x12] = "SM: Non-zero reserved field set in the Context Entry";
    t[0x13] = "SM: Invalid Context Entry";
    t[0x14] = "SM: DTE field in Context Entry is clear";
    t[0x15] = "SM: PASID Enable field in Context Entry is clear";
    t[0x16] = "SM: PASID is larger than the max in Context Entry";
    t[0x17] = "SM: PRE field in Context-Entry is clear";
    t[0x18] = "SM: RID_PASID field error in Context-Entry";
    t[0x20] = "SM: Error attempting to access the PASID Directory Entry";
    t[0x21] = "SM: Present bit in Directory Entry is clear";
    t[0x22] = "SM: Non-zero reserved field set in PASID Directory Entry";
    t[0x28] = "SM: Error attempting to access PASID Table Entry";
    t[0x29] = "SM: Present bit in PASID Table Entry is clear";
    t[0x2a] = "SM: Non-zero reserved field set in PASID Table Entry";
    t[0x2b] = "SM: Invalid Scalable-Mode PASID Table Entry";
    t[0x2c] = "SM: ERE field is clear in PASID Table Entry";
    t[0x2d] = "SM: SRE field is clear in PASID Table Entry";
    t[0x40] = "SM: Error attempting to access first-level paging entry";
    t[0x41] = "SM: Present bit in first-level paging entry is clear";
    t[0x42] = "SM: Non-zero reserved field set in first-level paging entry";
    t[0x43] = "SM: Error attempting to access FL-PML4 entry";
    t[0x44] = "SM: First-level entry address beyond MGAW in Nested translation";
    t[0x45] = "SM: Read permission error in FL-PML4 entry in Nested translation";
    t[0x46] = "SM: Read permission error in first-level paging entry in Nested translation";
    t[0x47] = "SM: Write permission error in first-level paging entry in Nested translation";
    t[0x48] = "SM: Error attempting to access second-level paging entry";
    t[0x49] = "SM: Read/Write permission error in second-level paging entry";
    t[0x4a] = "SM: Non-zero reserved field set in second-level paging entry";
    t[0x4b] = "SM: Invalid second-level page table pointer";
    t[0x4c] = "SM: A/D bit update needed in second-level entry when set up in no snoop";
    t[0x50] = "SM: Address in first-level translation is not canonical";
    t[0x51] = "SM: U/S set 0 for first-level translation with user privilege";
    t[0x52] = "SM: No execute permission for request with PASID and ER=1";
    t[0x53] = "SM: Address beyond the DMA hardware max";
    t[0x54] = "SM: Second-level entry address beyond the max";
    t[0x55] = "SM: No write permission for Write/AtomicOp request";
    t[0x56] = "SM: No read permission for Read/AtomicOp request";
    t[0x57] = "SM: Invalid address-interrupt address";
    t[0x60] = "SM: A/D bit update needed in first-level entry when set up in no snoop";
    t
};

/// Linux `dmar_get_fault_reason()`: the text and class of a reason code.
#[must_use]
pub const fn fault_reason(reason: u8) -> (&'static str, FaultClass) {
    let r = reason as usize;
    if r >= 0x20 && r - 0x20 < IRQ_REMAP.len() {
        (IRQ_REMAP[r - 0x20], FaultClass::IntrRemap)
    } else if r >= 0x30 && r - 0x30 < SM_REMAP.len() {
        (SM_REMAP[r - 0x30], FaultClass::DmaRemap)
    } else if r < DMA_REMAP.len() {
        (DMA_REMAP[r], FaultClass::DmaRemap)
    } else {
        ("Unknown", FaultClass::Unknown)
    }
}

/// Legacy-mode fault reasons the walk reports (the numbers of
/// `dma_remap_fault_reasons`).
pub mod reason {
    /// Root entry not present.
    pub const ROOT_NOT_PRESENT: u8 = 0x1;
    /// Context entry not present.
    pub const CONTEXT_NOT_PRESENT: u8 = 0x2;
    /// Invalid context entry (bad `TT` or `AW`).
    pub const INVALID_CONTEXT: u8 = 0x3;
    /// Address beyond the domain's width.
    pub const BEYOND_MGAW: u8 = 0x4;
    /// A write to an entry without `W` (or not present).
    pub const NO_WRITE: u8 = 0x5;
    /// A read from an entry without `R` (or not present).
    pub const NO_READ: u8 = 0x6;
    /// Non-zero reserved fields in a paging entry.
    pub const RESERVED_PTE: u8 = 0xc;
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn records_roundtrip_and_print_like_linux() {
        let r = FaultRecord {
            reason: reason::NO_READ,
            source: SourceId::new(0, 3, 0),
            addr: 0xdead_b000,
            access: Access::Read,
            pasid: None,
        };
        assert_eq!(FaultRecord::decode(r.encode()), Some(r));
        assert_eq!(FaultRecord::decode([0; 4]), None);
        assert_eq!(
            std::format!("{r}"),
            "[DMA Read NO_PASID] Request device [00:03.0] fault addr 0xdeadb000 [fault reason 0x06] PTE Read access is not set"
        );
        assert_eq!(fault_reason(0x22).1, FaultClass::IntrRemap);
        assert_eq!(
            fault_reason(0x90).0,
            "SM: A/D bit update needed in first-level entry when set up in no snoop"
        );
        assert_eq!(fault_reason(0x91).1, FaultClass::Unknown);
        assert_eq!(fault_reason(0x0e).1, FaultClass::Unknown);
        assert_eq!(fault_reason(0x33).0, "Unknown");
    }
}
