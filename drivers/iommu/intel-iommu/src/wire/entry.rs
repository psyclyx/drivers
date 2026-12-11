//! Legacy-mode root and context entries (VT-d §9.1–9.3; Linux `iommu.h`
//! `struct root_entry`, `struct context_entry` and the `context_set_*`
//! helpers).
//!
//! Both are 128 bits, two little-endian quadwords: `lo` at byte 0, `hi` at
//! byte 8. A root table is 256 root entries (one per bus) in a 4 KiB page;
//! a context table is 256 context entries (one per `devfn`).

use hw::BusAddr;

use super::caps::Agaw;

/// Bytes per root or context entry.
pub const ENTRY_SIZE: usize = 16;
/// Entries per root or context table (one 4 KiB page).
pub const ENTRIES_PER_TABLE: usize = 256;
/// `VTD_PAGE_MASK` over the address bits a 4 KiB-aligned pointer keeps.
pub const PAGE_ADDR_MASK: u64 = !0xfff;

/// A root entry: present bit and the bus's context-table pointer.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Default)]
pub struct RootEntry {
    /// Bits 63:0: `P` (bit 0) and `CTP` (bits 63:12).
    pub lo: u64,
    /// Bits 127:64: reserved in legacy mode (the upper context table in
    /// scalable mode).
    pub hi: u64,
}

impl RootEntry {
    /// A present entry pointing at the context table at `ctp`.
    #[must_use]
    pub const fn present(ctp: BusAddr) -> Self {
        Self {
            lo: (ctp.0 & PAGE_ADDR_MASK) | 1,
            hi: 0,
        }
    }
    /// Is `P` set?
    #[must_use]
    pub const fn is_present(self) -> bool {
        self.lo & 1 != 0
    }
    /// The context-table pointer (`root_entry_lctp()`).
    #[must_use]
    pub const fn context_table(self) -> BusAddr {
        BusAddr(self.lo & PAGE_ADDR_MASK)
    }
}

/// A context entry's translation type (`CONTEXT_TT_*`).
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum TranslationType {
    /// Untranslated requests walk the second-level table
    /// (`CONTEXT_TT_MULTI_LEVEL`).
    MultiLevel,
    /// The same, plus translated requests and ATS (`CONTEXT_TT_DEV_IOTLB`).
    DevIotlb,
    /// Untranslated requests pass through unchanged
    /// (`CONTEXT_TT_PASS_THROUGH`).
    PassThrough,
    /// The reserved encoding 3.
    Reserved,
}

impl TranslationType {
    /// The 2-bit `TT` encoding.
    #[must_use]
    pub const fn bits(self) -> u64 {
        match self {
            Self::MultiLevel => 0,
            Self::DevIotlb => 1,
            Self::PassThrough => 2,
            Self::Reserved => 3,
        }
    }
    /// From the 2-bit encoding.
    #[must_use]
    pub const fn from_bits(b: u64) -> Self {
        match b & 3 {
            0 => Self::MultiLevel,
            1 => Self::DevIotlb,
            2 => Self::PassThrough,
            _ => Self::Reserved,
        }
    }
}

/// A legacy-mode context entry.
///
/// | Bits | Field |
/// |------|-------|
/// | 0 | `P` present |
/// | 1 | `FPD` fault processing disable |
/// | 3:2 | `TT` translation type |
/// | 63:12 | `SLPTPTR` second-level page-table pointer |
/// | 66:64 | `AW` address width (an [`Agaw`]) |
/// | 87:72 | `DID` domain id |
#[derive(Debug, Clone, Copy, PartialEq, Eq, Default)]
pub struct ContextEntry {
    /// Bits 63:0.
    pub lo: u64,
    /// Bits 127:64.
    pub hi: u64,
}

impl ContextEntry {
    /// The entry Linux `domain_context_mapping_one()` writes for a
    /// second-level domain: `DID`, `SLPTPTR`, `AW`, `TT` multi-level, fault
    /// reporting enabled, present.
    #[must_use]
    pub const fn translated(did: u16, agaw: Agaw, table: BusAddr) -> Self {
        Self {
            lo: (table.0 & PAGE_ADDR_MASK) | (TranslationType::MultiLevel.bits() << 2) | 1,
            hi: ((did as u64) << 8) | agaw.aw() as u64,
        }
    }
    /// The entry Linux `context_setup_pass_through()` writes: `DID`
    /// [`FLPT_DEFAULT_DID`](super::caps::FLPT_DEFAULT_DID) by convention,
    /// `AW` the unit's largest supported width ("In pass through mode, AW
    /// must be programmed to indicate the largest AGAW value supported by
    /// hardware. And ASR is ignored by hardware."), `TT` pass-through.
    #[must_use]
    pub const fn pass_through(did: u16, max_agaw: Agaw) -> Self {
        Self {
            lo: (TranslationType::PassThrough.bits() << 2) | 1,
            hi: ((did as u64) << 8) | max_agaw.aw() as u64,
        }
    }
    /// Is `P` set?
    #[must_use]
    pub const fn is_present(self) -> bool {
        self.lo & 1 != 0
    }
    /// This entry with `P` clear (`context_clear_present()`).
    #[must_use]
    pub const fn without_present(self) -> Self {
        Self {
            lo: self.lo & !1,
            hi: self.hi,
        }
    }
    /// Fault processing disabled?
    #[must_use]
    pub const fn fault_processing_disabled(self) -> bool {
        self.lo & 2 != 0
    }
    /// The translation type.
    #[must_use]
    pub const fn translation_type(self) -> TranslationType {
        TranslationType::from_bits(self.lo >> 2)
    }
    /// The second-level page-table pointer.
    #[must_use]
    pub const fn table(self) -> BusAddr {
        BusAddr(self.lo & PAGE_ADDR_MASK)
    }
    /// The raw `AW` field.
    #[must_use]
    pub const fn aw(self) -> u8 {
        (self.hi & 7) as u8
    }
    /// The domain id (`context_domain_id()`).
    #[must_use]
    pub const fn domain_id(self) -> u16 {
        (self.hi >> 8) as u16
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn context_entry_fields_match_linux_helpers() {
        let c = ContextEntry::translated(5, Agaw::L4, BusAddr(0x1234_5000));
        // context_set_address_root | translation_type(0) | present, hi = did << 8 | aw
        assert_eq!(c.lo, 0x1234_5001);
        assert_eq!(c.hi, (5 << 8) | 2);
        assert!(c.is_present());
        assert_eq!(c.translation_type(), TranslationType::MultiLevel);
        assert_eq!(c.domain_id(), 5);
        assert_eq!(c.aw(), 2);
        assert_eq!(c.table(), BusAddr(0x1234_5000));
        assert!(!c.without_present().is_present());

        let p = ContextEntry::pass_through(1, Agaw::L4);
        assert_eq!(p.lo, (2 << 2) | 1);
        assert_eq!(p.translation_type(), TranslationType::PassThrough);
        assert_eq!(p.domain_id(), 1);

        let r = RootEntry::present(BusAddr(0xabc_d000));
        assert_eq!(r.lo, 0xabc_d001);
        assert_eq!(r.context_table(), BusAddr(0xabc_d000));
    }
}
