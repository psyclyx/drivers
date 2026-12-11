//! Linux's VT-d quirks as data (`drivers/iommu/intel/iommu.c`, the
//! `DECLARE_PCI_FIXUP_HEADER` table at the end).
//!
//! A remapping unit is not a PCI function; its quirks are keyed on *other*
//! functions of the platform (the host bridge, the integrated graphics),
//! which Linux's PCI fixups notice as they enumerate. Here the embedder
//! folds every function it finds through [`quirks_for`] (or
//! [`platform_quirks`]) into [`Config::quirks`](crate::ctrl::Config) before
//! attaching; nothing changes them afterwards.

use hw::PciKey;
use hw::pci::vendor::INTEL;

hw::flags! {
    /// Platform quirks, named after the Linux variable each sets.
    pub struct Quirks(u32) {
        /// The chipset needs write-buffer flushes but does not report
        /// `CAP.RWBF` ("Mobile 4 Series Chipset neglects to set RWBF
        /// capability, but needs it", `quirk_iommu_rwbf()`).
        RWBF = 0, "rwbf_quirk";
        /// Integrated graphics DMA remapping is broken on this chipset;
        /// leave the graphics function untranslated (`quirk_iommu_igfx()`).
        IGFX_PASS_THROUGH = 1, "disable_igfx_iommu";
        /// Disabling translation on the graphics-dedicated unit hangs the
        /// GPU; leave it on (`quirk_igfx_skip_te_disable()`). Applies only to
        /// a unit the embedder marks [`gfx_dedicated`](crate::ctrl::Config::gfx_dedicated).
        SKIP_TE_DISABLE = 2, "iommu_skip_te_disable";
    }
}

/// Intel host bridges of the Mobile/desktop 4 Series (G4x/GM45/Q35-era):
/// `quirk_iommu_rwbf` and `quirk_iommu_igfx` both match these.
const RWBF_BRIDGES: [u16; 7] = [0x2a40, 0x2e00, 0x2e10, 0x2e20, 0x2e30, 0x2e40, 0x2e90];

/// Device ids `quirk_iommu_igfx` matches (Q35 0x29b2, the 4 Series, QM57
/// 0x0044, Broadwell graphics).
const IGFX_BROKEN: [u16; 33] = [
    0x29b2, 0x2a40, 0x2e00, 0x2e10, 0x2e20, 0x2e30, 0x2e40, 0x2e90, 0x0044, 0x1606, 0x160b, 0x160e,
    0x1602, 0x160a, 0x160d, 0x1616, 0x161b, 0x161e, 0x1612, 0x161a, 0x161d, 0x1626, 0x162b, 0x162e,
    0x1622, 0x162a, 0x162d, 0x1636, 0x163b, 0x163e, 0x1632, 0x163a, 0x163d,
];

/// Device-id high bytes of graphics generations `quirk_igfx_skip_te_disable`
/// matches.
const SKIP_TE_GENERATIONS: [u8; 9] = [0x45, 0x46, 0x4c, 0x4e, 0x8a, 0x98, 0x9a, 0xa7, 0x7d];

/// `PCI_BASE_CLASS_DISPLAY << 16 | PCI_CLASS_DISPLAY_VGA << 8`, what
/// `IS_GFX_DEVICE()` tests (`(pdev->class >> 16) == PCI_BASE_CLASS_DISPLAY`
/// in current kernels; the VGA class is what integrated graphics reports).
const fn is_gfx(class: u32) -> bool {
    class >> 16 == 0x03
}

/// The quirks one platform function sets.
#[must_use]
pub fn quirks_for(key: PciKey) -> Quirks {
    if key.id.vendor != INTEL {
        return Quirks::NONE;
    }
    let dev = key.id.device;
    let mut q = Quirks::NONE;
    if RWBF_BRIDGES.contains(&dev) {
        q |= Quirks::RWBF;
    }
    if IGFX_BROKEN.contains(&dev) {
        q |= Quirks::IGFX_PASS_THROUGH;
    }
    if is_gfx(key.class) && SKIP_TE_GENERATIONS.contains(&((dev >> 8) as u8)) {
        q |= Quirks::SKIP_TE_DISABLE;
    }
    q
}

/// [`quirks_for`] folded over every function of the platform.
#[must_use]
pub fn platform_quirks(keys: impl IntoIterator<Item = PciKey>) -> Quirks {
    keys.into_iter()
        .fold(Quirks::NONE, |q, k| q | quirks_for(k))
}

#[cfg(test)]
mod tests {
    use super::*;
    use hw::PciId;

    #[test]
    fn linux_table() {
        let gm45 = PciKey::new(PciId::new(INTEL, 0x2a40));
        assert_eq!(quirks_for(gm45), Quirks::RWBF | Quirks::IGFX_PASS_THROUGH);
        let q35_gfx = PciKey::new(PciId::new(INTEL, 0x29b2));
        assert_eq!(quirks_for(q35_gfx), Quirks::IGFX_PASS_THROUGH);
        // QEMU's q35 host bridge (0x29c0) is quirk-free.
        assert_eq!(
            quirks_for(PciKey::new(PciId::new(INTEL, 0x29c0))),
            Quirks::NONE
        );
        let adl = PciKey {
            class: 0x03_0000,
            ..PciKey::new(PciId::new(INTEL, 0x4680))
        };
        assert_eq!(quirks_for(adl), Quirks::SKIP_TE_DISABLE);
        assert_eq!(
            platform_quirks([gm45, adl]),
            Quirks::RWBF | Quirks::IGFX_PASS_THROUGH | Quirks::SKIP_TE_DISABLE
        );
    }
}
