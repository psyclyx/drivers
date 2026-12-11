//! Linux's SMMUv3 workarounds as data: the device-tree options
//! (`arm_smmu_options[]`, `parse_driver_options()`), the ACPI IORT model
//! codes (`acpi_smmu_iort_probe_model()`), the Tegra264 repeat erratum
//! (`arm_smmu_device_dt_probe()`), and the Arm MMU-600/700/L1/S3 errata
//! keyed on `IIDR` (`arm_smmu_device_iidr_probe()`).
//!
//! The SMMU is a platform device, so there is no PCI id: firmware lookups
//! (a node's boolean properties and `compatible`, the IORT model field,
//! `dma-coherent`) are the caller's, handed in as a [`Firmware`]. Options
//! are resolved once ([`options_for`]); the `IIDR` errata adjust the
//! decoded capabilities once at attach ([`apply_iidr_errata`]).

use hw::flags;

use crate::caps::Features;
use crate::regs::Iidr;

flags! {
    /// Driver options in effect (`ARM_SMMU_OPT_*`, bit-compatible).
    pub struct Options(u32) {
        /// Never issue `CMD_PREFETCH_CONFIG` (HiSilicon Hi161x).
        SKIP_PREFETCH = 0, "ARM_SMMU_OPT_SKIP_PREFETCH";
        /// The page-1 registers are in page 0 (Cavium CN99xx).
        PAGE0_REGS_ONLY = 1, "ARM_SMMU_OPT_PAGE0_REGS_ONLY";
        /// Complete `CMD_SYNC` by MSI write-back (not used by this driver,
        /// which always polls `CMDQ_CONS`; see the README).
        MSIPOLL = 2, "ARM_SMMU_OPT_MSIPOLL";
        /// Arm erratum 2812531: force a `CMD_SYNC` into long batches.
        CMDQ_FORCE_SYNC = 3, "ARM_SMMU_OPT_CMDQ_FORCE_SYNC";
        /// NVIDIA Tegra241 command-queue virtualisation (not implemented).
        TEGRA241_CMDQV = 4, "ARM_SMMU_OPT_TEGRA241_CMDQV";
        /// Force data (not instruction) accesses through `STE.INSTCFG`.
        OVR_INSTCFG_DATA = 5, "ARM_SMMU_OPT_OVR_INSTCFG_DATA";
        /// Arm errata 3777127/3673557: range invalidations must cover
        /// whole contiguous groups.
        FULL_CONT_RANGE_INV = 6, "ARM_SMMU_OPT_FULL_CONT_RANGE_INV";
        /// Tegra264: issue every `CFGI_*`/`TLBI_*` batch twice
        /// (`arm_smmu_erratum_repeat_tlbi_cfgi_key`).
        REPEAT_TLBI_CFGI = 16, "arm_smmu_erratum_repeat_tlbi_cfgi_key";
    }
}

/// `arm_smmu_options[]`: device-tree boolean properties and the option
/// each sets.
pub const OPTION_PROPS: &[(&str, Options)] = &[
    ("hisilicon,broken-prefetch-cmd", Options::SKIP_PREFETCH),
    (
        "cavium,cn9900-broken-page1-regspace",
        Options::PAGE0_REGS_ONLY,
    ),
    ("arm,instdata-override", Options::OVR_INSTCFG_DATA),
];

/// `ACPI_IORT_SMMU_V3_HISILICON_HI161X`.
pub const ACPI_IORT_SMMU_V3_HISILICON_HI161X: u32 = 1;
/// `ACPI_IORT_SMMU_V3_CAVIUM_CN99XX`.
pub const ACPI_IORT_SMMU_V3_CAVIUM_CN99XX: u32 = 2;

/// What the caller's firmware says about this SMMU.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Default)]
pub struct Firmware<'a> {
    /// The device-tree node's boolean properties that are present.
    pub properties: &'a [&'a str],
    /// The node's `compatible` strings.
    pub compatible: &'a [&'a str],
    /// The IORT SMMUv3 node's `model` field, when booted with ACPI.
    pub iort_model: Option<u32>,
    /// `dma-coherent` (DT) or `COHACC_OVERRIDE` (IORT):
    /// `ARM_SMMU_FEAT_COHERENCY`. Preferred over `IDR0.COHACC`, as Linux
    /// prefers it.
    pub coherent: bool,
    /// The kernel runs at EL2 with VHE (`ARM64_HAS_VIRT_HOST_EXTN`), so a
    /// hypervisor-capable SMMU uses the EL2-E2H stream world.
    pub host_vhe: bool,
}

/// `parse_driver_options()` + `acpi_smmu_iort_probe_model()` + the
/// Tegra264 compatible check.
#[must_use]
pub fn options_for(fw: &Firmware<'_>) -> Options {
    let mut o = Options::NONE;
    for (prop, opt) in OPTION_PROPS {
        if fw.properties.contains(prop) {
            o = o.with(*opt);
        }
    }
    match fw.iort_model {
        Some(ACPI_IORT_SMMU_V3_CAVIUM_CN99XX) => o = o.with(Options::PAGE0_REGS_ONLY),
        Some(ACPI_IORT_SMMU_V3_HISILICON_HI161X) => o = o.with(Options::SKIP_PREFETCH),
        _ => {}
    }
    if fw.compatible.contains(&"nvidia,tegra264-smmu") {
        o = o.with(Options::REPEAT_TLBI_CFGI);
    }
    o
}

/// `IIDR_IMPLEMENTER_ARM`.
pub const IIDR_IMPLEMENTER_ARM: u32 = 0x43b;
/// `IIDR_PRODUCTID_ARM_MMU_600`.
pub const IIDR_PRODUCTID_ARM_MMU_600: u32 = 0x483;
/// `IIDR_PRODUCTID_ARM_MMU_700`.
pub const IIDR_PRODUCTID_ARM_MMU_700: u32 = 0x487;
/// `IIDR_PRODUCTID_ARM_MMU_L1`.
pub const IIDR_PRODUCTID_ARM_MMU_L1: u32 = 0x48a;
/// `IIDR_PRODUCTID_ARM_MMU_S3`.
pub const IIDR_PRODUCTID_ARM_MMU_S3: u32 = 0x498;

/// Which revisions of a product an erratum applies to.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum Revs {
    /// Every revision.
    All,
    /// `variant == 0 && revision <= n`.
    R0PUpTo(u32),
    /// `variant < n`.
    VariantBelow(u32),
    /// `variant < 1 || revision < 1`.
    BeforeR1P1Loose,
    /// `variant < 1 || (variant == 1 && revision < 1)`: before r1p1.
    BeforeR1P1,
}

impl Revs {
    /// Does a part at `variant`/`revision` have the erratum?
    #[must_use]
    pub const fn matches(self, variant: u32, revision: u32) -> bool {
        match self {
            Self::All => true,
            Self::R0PUpTo(n) => variant == 0 && revision <= n,
            Self::VariantBelow(n) => variant < n,
            Self::BeforeR1P1Loose => variant < 1 || revision < 1,
            Self::BeforeR1P1 => variant < 1 || (variant == 1 && revision < 1),
        }
    }
}

/// One row of `arm_smmu_device_iidr_probe()`.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct Erratum {
    /// Linux's comment.
    pub desc: &'static str,
    /// `IIDR_PRODUCTID` (implementer Arm).
    pub product: u32,
    /// Affected revisions.
    pub revs: Revs,
    /// Features it takes away.
    pub clears: Features,
    /// Options it sets.
    pub sets: Options,
}

/// `arm_smmu_device_iidr_probe()`, in Linux's order.
pub const IIDR_ERRATA: &[Erratum] = &[
    Erratum {
        desc: "Arm erratum 1076982",
        product: IIDR_PRODUCTID_ARM_MMU_600,
        revs: Revs::R0PUpTo(2),
        clears: Features::SEV,
        sets: Options::NONE,
    },
    Erratum {
        desc: "Arm erratum 1209401",
        product: IIDR_PRODUCTID_ARM_MMU_600,
        revs: Revs::VariantBelow(2),
        clears: Features::NESTING,
        sets: Options::NONE,
    },
    Erratum {
        desc: "MMU-700: many errata (no BTM)",
        product: IIDR_PRODUCTID_ARM_MMU_700,
        revs: Revs::All,
        clears: Features::BTM,
        sets: Options::NONE,
    },
    Erratum {
        desc: "Arm errata 2812531, 2268618",
        product: IIDR_PRODUCTID_ARM_MMU_700,
        revs: Revs::BeforeR1P1Loose,
        clears: Features::NESTING,
        sets: Options::CMDQ_FORCE_SYNC,
    },
    Erratum {
        desc: "Arm errata 3777127",
        product: IIDR_PRODUCTID_ARM_MMU_700,
        revs: Revs::All,
        clears: Features::NONE,
        sets: Options::FULL_CONT_RANGE_INV,
    },
    Erratum {
        desc: "Arm errata 3878312",
        product: IIDR_PRODUCTID_ARM_MMU_L1,
        revs: Revs::All,
        clears: Features::BTM,
        sets: Options::NONE,
    },
    Erratum {
        desc: "Arm errata 3995052",
        product: IIDR_PRODUCTID_ARM_MMU_S3,
        revs: Revs::All,
        clears: Features::BTM,
        sets: Options::NONE,
    },
    Erratum {
        desc: "Arm errata 3673557",
        product: IIDR_PRODUCTID_ARM_MMU_S3,
        revs: Revs::BeforeR1P1,
        clears: Features::NONE,
        sets: Options::FULL_CONT_RANGE_INV,
    },
];

/// The errata of [`IIDR_ERRATA`] an SMMU with `iidr` has.
pub fn errata_for(iidr: Iidr) -> impl Iterator<Item = &'static Erratum> {
    let arm = iidr.get(Iidr::IMPLEMENTER) == IIDR_IMPLEMENTER_ARM;
    let (product, variant, revision) = (
        iidr.get(Iidr::PRODUCTID),
        iidr.get(Iidr::VARIANT),
        iidr.get(Iidr::REVISION),
    );
    IIDR_ERRATA
        .iter()
        .filter(move |e| arm && e.product == product && e.revs.matches(variant, revision))
}

/// Apply the `IIDR` errata to decoded features and options.
#[must_use]
pub fn apply_iidr_errata(iidr: Iidr, features: Features, options: Options) -> (Features, Options) {
    errata_for(iidr).fold((features, options), |(f, o), e| {
        (f.without(e.clears), o.with(e.sets))
    })
}

#[cfg(test)]
mod tests {
    use super::*;

    fn iidr(product: u32, variant: u32, revision: u32) -> Iidr {
        Iidr(0)
            .with(Iidr::IMPLEMENTER, IIDR_IMPLEMENTER_ARM)
            .with(Iidr::PRODUCTID, product)
            .with(Iidr::VARIANT, variant)
            .with(Iidr::REVISION, revision)
    }

    #[test]
    fn linux_errata() {
        let all = Features::SEV | Features::NESTING | Features::BTM;
        let (f, o) = apply_iidr_errata(iidr(IIDR_PRODUCTID_ARM_MMU_600, 0, 2), all, Options::NONE);
        assert_eq!((f, o), (Features::BTM, Options::NONE));
        let (f, _) = apply_iidr_errata(iidr(IIDR_PRODUCTID_ARM_MMU_600, 2, 0), all, Options::NONE);
        assert_eq!(f, all);
        let (f, o) = apply_iidr_errata(iidr(IIDR_PRODUCTID_ARM_MMU_700, 0, 1), all, Options::NONE);
        assert_eq!(f, Features::SEV);
        assert_eq!(o, Options::CMDQ_FORCE_SYNC | Options::FULL_CONT_RANGE_INV);
        let (f, o) = apply_iidr_errata(iidr(IIDR_PRODUCTID_ARM_MMU_700, 1, 1), all, Options::NONE);
        assert_eq!(
            (f, o),
            (
                Features::SEV | Features::NESTING,
                Options::FULL_CONT_RANGE_INV
            )
        );
        let (_, o) = apply_iidr_errata(iidr(IIDR_PRODUCTID_ARM_MMU_S3, 1, 0), all, Options::NONE);
        assert_eq!(o, Options::FULL_CONT_RANGE_INV);
        let (_, o) = apply_iidr_errata(iidr(IIDR_PRODUCTID_ARM_MMU_S3, 1, 1), all, Options::NONE);
        assert_eq!(o, Options::NONE);
        // Not Arm: nothing.
        let other = Iidr(0).with(Iidr::PRODUCTID, IIDR_PRODUCTID_ARM_MMU_600);
        assert_eq!(
            apply_iidr_errata(other, all, Options::NONE),
            (all, Options::NONE)
        );
    }

    #[test]
    fn firmware_options() {
        let fw = Firmware {
            properties: &["hisilicon,broken-prefetch-cmd", "dma-coherent"],
            iort_model: Some(ACPI_IORT_SMMU_V3_CAVIUM_CN99XX),
            compatible: &["nvidia,tegra264-smmu", "arm,smmu-v3"],
            ..Firmware::default()
        };
        assert_eq!(
            options_for(&fw),
            Options::SKIP_PREFETCH | Options::PAGE0_REGS_ONLY | Options::REPEAT_TLBI_CFGI
        );
        assert_eq!(options_for(&Firmware::default()), Options::NONE);
    }
}
