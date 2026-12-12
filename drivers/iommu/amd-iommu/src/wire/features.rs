//! What the IOMMU says it can do: the extended feature register (`EFR`,
//! MMIO `0x30`, or its copy in an IVHD type 11h/40h block) and the IOMMU's
//! PCI capability block (Linux `iommu_init_pci()`, `late_iommu_features_init()`,
//! `early_amd_iommu_init()`'s `FEATURE_HATS` handling).
//!
//! Pure decoding over integers.

use crate::regs::Efr;

/// The IOMMU's PCI capability id (`AMDVI_CAPAB_ID_SEC`: "secure device").
pub const IOMMU_CAP_ID: u8 = 0x0f;
/// `IOMMU_CAP_IOTLB`: the IOMMU supports device IOTLBs (ATS).
pub const IOMMU_CAP_IOTLB: u32 = 24;
/// `IOMMU_CAP_NPCACHE`: the IOMMU caches not-present entries (a virtual
/// IOMMU, Linux infers): maps must be flushed too.
pub const IOMMU_CAP_NPCACHE: u32 = 26;
/// `IOMMU_CAP_EFR`: the MMIO extended feature register is valid.
pub const IOMMU_CAP_EFR: u32 = 27;
/// `PAGE_MODE_4_LEVEL`: the deepest host table every IOMMU walks.
pub const PAGE_MODE_4_LEVEL: u8 = 4;

/// The extended feature register, decoded.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Default)]
pub struct Features(pub Efr);

impl Features {
    /// From the raw register.
    #[must_use]
    pub const fn new(raw: u64) -> Self {
        Self(Efr(raw))
    }
    /// The raw register.
    #[must_use]
    pub const fn raw(self) -> u64 {
        self.0.0
    }
    /// `INVALIDATE_IOMMU_ALL` is available (`FEATURE_IA`): Linux's
    /// `amd_iommu_flush_all_caches()` uses it instead of per-device and
    /// per-domain loops.
    #[must_use]
    pub const fn invalidate_all(self) -> bool {
        self.0.is_set(Efr::IA)
    }
    /// Peripheral page requests (`FEATURE_PPR`).
    #[must_use]
    pub const fn ppr(self) -> bool {
        self.0.is_set(Efr::PPR)
    }
    /// Guest translation (`FEATURE_GT`).
    #[must_use]
    pub const fn guest_translation(self) -> bool {
        self.0.is_set(Efr::GT)
    }
    /// Guest virtual APIC (`FEATURE_GA`).
    #[must_use]
    pub const fn guest_apic(self) -> bool {
        self.0.is_set(Efr::GA)
    }
    /// x2APIC interrupt remapping (`FEATURE_X2APIC`).
    #[must_use]
    pub const fn x2apic(self) -> bool {
        self.0.is_set(Efr::X2APIC)
    }
    /// Enhanced PPR handling (`FEATURE_EPHSUP`): Linux sets `CONTROL_EPH_EN`.
    #[must_use]
    pub const fn enhanced_ppr(self) -> bool {
        self.0.is_set(Efr::EPHSUP)
    }
    /// SEV-SNP (`FEATURE_SNP`).
    #[must_use]
    pub const fn snp(self) -> bool {
        self.0.is_set(Efr::SNP)
    }
    /// Host dirty-bit tracking (`FEATURE_HDSUP`).
    #[must_use]
    pub const fn dirty_tracking(self) -> bool {
        self.0.is_set(Efr::HDSUP)
    }
    /// The `HATS` field (0..=3).
    #[must_use]
    pub const fn hats(self) -> u8 {
        self.0.get(Efr::HATS) as u8
    }
    /// The deepest host page table the IOMMU walks: `HATS` 0, 1, 2 are 4,
    /// 5 and 6 levels; 3 is reserved and means no host translation (Linux:
    /// "Disable host address translation due to invalid translation
    /// level", `amd_iommu_hatdis`).
    #[must_use]
    pub const fn host_levels(self) -> Option<u8> {
        match self.hats() {
            3 => None,
            h => Some(h + PAGE_MODE_4_LEVEL),
        }
    }
    /// Maximum PASIDs (`(1 << (PASMAX + 1)) - 1`, with guest translation).
    #[must_use]
    pub const fn max_pasids(self) -> u32 {
        (1u32 << (self.0.get(Efr::PASMAX) as u32 + 1)) - 1
    }
    /// The IOVA width a host (v1) table may use (Linux
    /// `amd_iommu_hpt_vasize`): `min(IVinfo VAsize (64 if zero),
    /// (HATS + 3) * 9 + 21)`, at most 64. `None` without host translation.
    #[must_use]
    pub const fn host_va_bits(self, ivinfo_va_size: u8) -> Option<u8> {
        let Some(levels) = self.host_levels() else {
            return None;
        };
        let max = if ivinfo_va_size == 0 {
            64
        } else {
            ivinfo_va_size
        };
        let hw = (levels - 1) * 9 + 21;
        let b = if hw < max { hw } else { max };
        Some(if b > 64 { 64 } else { b })
    }
}

/// The IOMMU's PCI capability header dword (`pci_read_config_dword(cap_ptr
/// + MMIO_CAP_HDR_OFFSET)`, `iommu->cap`).
#[derive(Debug, Clone, Copy, PartialEq, Eq, Default)]
pub struct CapHeader(pub u32);

impl CapHeader {
    /// The capability id (`IOMMU_CAP_ID` for an IOMMU).
    #[must_use]
    pub const fn id(self) -> u8 {
        self.0 as u8
    }
    /// Device IOTLB support (`IOMMU_CAP_IOTLB`).
    #[must_use]
    pub const fn iotlb(self) -> bool {
        self.0 >> IOMMU_CAP_IOTLB & 1 != 0
    }
    /// Not-present entries may be cached (`IOMMU_CAP_NPCACHE`): Linux
    /// `amd_iommu_np_cache` ("Using strict mode due to virtualization").
    #[must_use]
    pub const fn np_cache(self) -> bool {
        self.0 >> IOMMU_CAP_NPCACHE & 1 != 0
    }
    /// The MMIO EFR is valid (`IOMMU_CAP_EFR`).
    #[must_use]
    pub const fn efr(self) -> bool {
        self.0 >> IOMMU_CAP_EFR & 1 != 0
    }
}

/// The capability block's range and miscellaneous dwords
/// (`MMIO_RANGE_OFFSET`, `MMIO_MISC_OFFSET`).
#[derive(Debug, Clone, Copy, PartialEq, Eq, Default)]
pub struct CapMisc(pub u32);

impl CapMisc {
    /// The MSI vector the IOMMU uses for its events.
    #[must_use]
    pub const fn msi_num(self) -> u8 {
        (self.0 & 0x1f) as u8
    }
    /// Physical address bits.
    #[must_use]
    pub const fn pa_size(self) -> u8 {
        (self.0 >> 8 & 0x7f) as u8
    }
    /// Virtual (IOVA) address bits.
    #[must_use]
    pub const fn va_size(self) -> u8 {
        (self.0 >> 15 & 0x7f) as u8
    }
}

/// What the IOMMU's PCI capability block told the driver
/// ([`Controller::init_pci`](crate::ctrl::Controller::init_pci)).
#[derive(Debug, Clone, Copy, PartialEq, Eq, Default)]
pub struct PciCaps {
    /// The header dword.
    pub header: CapHeader,
    /// The range dword.
    pub range: u32,
    /// The miscellaneous dword.
    pub misc: CapMisc,
}

#[cfg(test)]
mod tests {
    use super::*;

    /// QEMU's `AMDVI_DEFAULT_EXT_FEATURES`.
    const QEMU_EFR: u64 = 1 | 2 | (1 << 6) | (1 << 4) | (1 << 8) | (2 << 12) | (2 << 10) | (1 << 7);

    #[test]
    fn qemu_features() {
        let f = Features::new(QEMU_EFR);
        assert!(f.invalidate_all() && f.ppr() && f.guest_translation() && f.guest_apic());
        assert_eq!(f.host_levels(), Some(6));
        assert_eq!(f.host_va_bits(0), Some(64));
        assert_eq!(f.host_va_bits(48), Some(48));
        assert_eq!(Features::new(0).host_va_bits(0), Some(48));
        assert_eq!(Features::new(3 << 10).host_levels(), None);
        // QEMU's capability header and misc dword.
        let h =
            CapHeader((1 << 28) | (1 << 27) | (1 << 26) | (1 << 24) | 0xf | (3 << 16) | (1 << 25));
        assert!(h.np_cache() && h.iotlb() && h.efr());
        assert_eq!(h.id(), IOMMU_CAP_ID);
        let m = CapMisc((40 << 8) | (2 << 5) | (48 << 15));
        assert_eq!((m.pa_size(), m.va_size()), (40, 48));
    }
}
