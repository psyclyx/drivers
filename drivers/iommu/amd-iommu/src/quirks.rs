//! Linux's AMD IOMMU quirks as data (`drivers/iommu/amd/init.c`:
//! `amd_iommu_erratum_746_workaround()`,
//! `amd_iommu_ats_write_check_workaround()`,
//! `amd_iommu_force_max_dev_table()`, `is_rd890_iommu()`).
//!
//! Most of them key on the CPU family and model, which the embedder reads
//! with `cpuid` and passes as a [`Cpu`]; one keys on the IOMMU's own PCI
//! id. [`quirks_for`] resolves them once into [`Config::quirks`](crate::ctrl::Config);
//! nothing changes them afterwards. The DMI-keyed IVRS I/O APIC overrides
//! (`quirks.c`) belong to interrupt remapping, which this driver does not
//! cover.

use hw::PciKey;
use hw::pci::vendor::ATI;

hw::flags! {
    /// IOMMU quirks, named after the Linux function or test each comes from.
    pub struct Quirks(u32) {
        /// Family 15h models 10h-1Fh: set bit 2 of NB indirect register
        /// 0x90 through configuration space 0xf0/0xf4 (erratum 746).
        ERRATUM_746 = 0, "amd_iommu_erratum_746_workaround";
        /// Family 15h models 30h-3Fh: set `L2_DEBUG_3[AtsIgnoreIWDis]`
        /// (the IOMMU mishandles ATS write permission).
        ATS_WRITE_CHECK = 1, "amd_iommu_ats_write_check_workaround";
        /// Families 17h-1Ah before Zen 6: give the device table all 64 Ki
        /// entries whatever IVRS says (CVE-2024-21963).
        FORCE_MAX_DEV_TABLE = 2, "amd_iommu_force_max_dev_table";
        /// The RD890 northbridge IOMMU: its BIOS may not restore its
        /// configuration on resume (Linux saves L1/L2 registers; suspend
        /// and resume are the embedder's here).
        RD890 = 3, "is_rd890_iommu";
    }
}

/// The boot CPU, as Linux's `boot_cpu_data` names it.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Default)]
pub struct Cpu {
    /// `x86` (family, extended family folded in).
    pub family: u8,
    /// `x86_model` (extended model folded in).
    pub model: u8,
    /// `X86_FEATURE_ZEN6`.
    pub zen6: bool,
}

/// `PCI_DEVICE_ID_RD890_IOMMU`.
pub const RD890_IOMMU: u16 = 0x5a23;

/// The quirks of the IOMMU function `key` on `cpu`.
#[must_use]
pub fn quirks_for(key: PciKey, cpu: Cpu) -> Quirks {
    let mut q = Quirks::NONE;
    if cpu.family == 0x15 && (0x10..=0x1f).contains(&cpu.model) {
        q |= Quirks::ERRATUM_746;
    }
    if cpu.family == 0x15 && (0x30..=0x3f).contains(&cpu.model) {
        q |= Quirks::ATS_WRITE_CHECK;
    }
    if (0x17..=0x1a).contains(&cpu.family) && !cpu.zen6 {
        q |= Quirks::FORCE_MAX_DEV_TABLE;
    }
    if key.id.vendor == ATI && key.id.device == RD890_IOMMU {
        q |= Quirks::RD890;
    }
    q
}

#[cfg(test)]
mod tests {
    use super::*;
    use hw::PciId;
    use hw::pci::vendor::AMD;

    #[test]
    fn linux_table() {
        let iommu = PciKey::new(PciId::new(AMD, 0x1481));
        let zen3 = Cpu {
            family: 0x19,
            model: 0x21,
            zen6: false,
        };
        assert_eq!(quirks_for(iommu, zen3), Quirks::FORCE_MAX_DEV_TABLE);
        assert_eq!(quirks_for(iommu, Cpu { zen6: true, ..zen3 }), Quirks::NONE);
        let piledriver = Cpu {
            family: 0x15,
            model: 0x13,
            zen6: false,
        };
        assert_eq!(quirks_for(iommu, piledriver), Quirks::ERRATUM_746);
        let steamroller = Cpu {
            model: 0x30,
            ..piledriver
        };
        assert_eq!(quirks_for(iommu, steamroller), Quirks::ATS_WRITE_CHECK);
        let rd890 = PciKey::new(PciId::new(ATI, RD890_IOMMU));
        assert_eq!(quirks_for(rd890, Cpu::default()), Quirks::RD890);
        // QEMU's emulated IOMMU on a TCG CPU (family 6) is quirk-free.
        let qemu = PciKey::new(PciId::new(AMD, 0x1419));
        assert_eq!(
            quirks_for(
                qemu,
                Cpu {
                    family: 6,
                    model: 6,
                    zen6: false
                }
            ),
            Quirks::NONE
        );
    }
}
