//! Which GPU this is, from its own registers.
//!
//! Names and errata come from a table. Counts never do: how many cores,
//! slots and address bits there are is read.

use crate::error::{Error, Result, Unsupported};
use crate::regs::{self, GpuFeatures, GpuId, L2Features, MemFeatures, MmuFeatures};
use hw::Mmio;

hw::flags! {
    /// Hardware errata that change what a driver must do. The rest of the
    /// vendor's list concerns user space or has no effect in kernel code.
    pub struct Errata(u32) {
        /// `FLUSH_MEM` can hang while cores change power state. Flush the
        /// load/store caches, wait for the cores, then `FLUSH_PT`.
        FLUSH_MEM_HANGS = 0, "KBASE_HW_ISSUE_GPU2019_3901";
        /// Stop the MCU only once L2 is off.
        MCU_OFF_AFTER_L2 = 1, "KBASE_HW_ISSUE_TITANHW_2922";
        /// Before the MCU wakes from GPU sleep, its address space must be
        /// idle. This driver does not use GPU sleep.
        WAKE_WAITS_FOR_AS = 2, "KBASE_HW_ISSUE_TURSEHW_2716";
        /// A flush issued while L2 powers off, as GPU sleep does, must be
        /// followed by a wait for L2. This driver never issues one.
        FLUSH_WAITS_FOR_L2 = 3, "KBASE_HW_ISSUE_TITANHW_2938";
        /// GPU sleep does not work at all.
        NO_SLEEP = 4, "KBASE_HW_ISSUE_TURSEHW_1997";
    }
}

const ALWAYS: Errata =
    Errata(Errata::FLUSH_MEM_HANGS.0 | Errata::WAKE_WAITS_FOR_AS.0 | Errata::FLUSH_WAITS_FOR_L2.0);

/// Errata from a revision (rN, pM) on.
struct Since {
    revision: (u8, u8),
    errata: Errata,
}

/// linux: kbase `base_hw_issues_tTUx_*` (mali_kbase_hwconfig_issues.h)
const TTUX: &[Since] = &[
    Since {
        revision: (0, 0),
        errata: Errata(ALWAYS.0 | Errata::NO_SLEEP.0),
    },
    Since {
        revision: (0, 1),
        errata: Errata(ALWAYS.0 | Errata::NO_SLEEP.0 | Errata::MCU_OFF_AFTER_L2.0),
    },
    Since {
        revision: (1, 0),
        errata: Errata(ALWAYS.0 | Errata::MCU_OFF_AFTER_L2.0),
    },
];

struct Product {
    major: u32,
    name: &'static str,
    revisions: &'static [Since],
}

/// Architecture 11. LTUx shares tTUx's lists, and never had an r0p1.
const PRODUCTS: &[Product] = &[
    Product {
        major: 2,
        name: "tTUx (Mali-G715)",
        revisions: TTUX,
    },
    Product {
        major: 3,
        name: "lTUx (Mali-G615)",
        revisions: TTUX,
    },
];

/// The architecture this driver knows.
pub(crate) const ARCHITECTURE: u32 = 11;

/// The name and errata of a `GPU_ID`. A revision without a row has the
/// errata of the newest one before it.
///
/// linux: kbase `kbase_hw_get_issues_for_new_id()`
pub(crate) fn lookup(id: GpuId) -> core::result::Result<(&'static str, Errata), Unsupported> {
    let arch = id.get(GpuId::ARCH_MAJOR);
    if arch != ARCHITECTURE {
        return Err(Unsupported::Architecture(arch));
    }
    let major = id.get(GpuId::PROD_MAJOR);
    let product = PRODUCTS
        .iter()
        .find(|p| p.major == major)
        .ok_or(Unsupported::Product(major))?;
    let revision = (
        id.get(GpuId::VER_MAJOR) as u8,
        id.get(GpuId::VER_MINOR) as u8,
    );
    let errata = product
        .revisions
        .iter()
        .rfind(|s| s.revision <= revision)
        .map_or(Errata::NONE, |s| s.errata);
    Ok((product.name, errata))
}

/// An identified GPU.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct Chip {
    /// `GPU_ID`.
    pub id: GpuId,
    /// The product.
    pub name: &'static str,
    /// What to work around.
    pub errata: Errata,
    /// Shader cores, a bit each.
    pub cores: u64,
    /// Tilers, a bit each.
    pub tilers: u64,
    /// L2 groups, a bit each.
    pub l2: u64,
    /// L2 slices.
    pub l2_slices: u32,
    /// Bytes in an L2 line.
    pub l2_line: u32,
    /// Virtual address bits.
    pub va_bits: u8,
    /// Physical address bits.
    pub pa_bits: u8,
    /// Address space slots, a bit each. Slot 0 is the firmware's.
    pub spaces: u32,
    /// Optional units.
    pub features: GpuFeatures,
}

impl Chip {
    /// Read everything. Changes nothing on the device.
    pub(crate) fn read<M: Mmio>(m: &M) -> Result<Self> {
        let id = m.read(regs::GPU_ID);
        if id.is_all_ones() {
            return Err(Error::Gone);
        }
        let (name, errata) = lookup(id)?;
        let l2 = m.read(regs::GPU_L2_FEATURES);
        let mem = m.read(regs::GPU_MEM_FEATURES);
        let mmu = m.read(regs::GPU_MMU_FEATURES);
        let (va, pa) = (mmu.get(MmuFeatures::VA_BITS), mmu.get(MmuFeatures::PA_BITS));
        for bits in [va, pa] {
            if !(32..=48).contains(&bits) {
                return Err(if mmu.is_all_ones() {
                    Error::Gone
                } else {
                    Unsupported::AddressWidth(bits).into()
                });
            }
        }
        Ok(Self {
            id,
            name,
            errata,
            cores: m.read(regs::GPU_SHADER_PRESENT),
            tilers: m.read(regs::GPU_TILER_PRESENT),
            l2: m.read(regs::GPU_L2_PRESENT),
            l2_slices: mem.get(MemFeatures::L2_SLICES) + 1,
            l2_line: 1 << (l2.get(L2Features::LINE_SIZE) & 31),
            va_bits: va as u8,
            pa_bits: pa as u8,
            spaces: m.read(regs::GPU_AS_PRESENT),
            features: m.read(regs::GPU_FEATURES),
        })
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    fn id(arch: u32, product: u32, r: u32, p: u32) -> GpuId {
        GpuId(0)
            .with(GpuId::ARCH_MAJOR, arch)
            .with(GpuId::ARCH_MINOR, 8)
            .with(GpuId::PROD_MAJOR, product)
            .with(GpuId::VER_MAJOR, r)
            .with(GpuId::VER_MINOR, p)
    }

    #[test]
    fn errata_follow_the_revision() {
        let of = |r, p| lookup(id(11, 2, r, p)).unwrap().1;
        assert!(!of(0, 0).contains(Errata::MCU_OFF_AFTER_L2));
        assert!(of(0, 1).contains(Errata::MCU_OFF_AFTER_L2));
        assert!(of(0, 1).contains(Errata::NO_SLEEP));
        for p in 0..=3 {
            assert_eq!(of(1, p), of(1, 0));
            assert!(!of(1, p).contains(Errata::NO_SLEEP));
        }
        // Unknown ones take the row before them.
        assert_eq!(of(0, 7), of(0, 1));
        assert_eq!(of(3, 0), of(1, 3));
        assert!(of(3, 0).contains(Errata::FLUSH_MEM_HANGS));
    }

    #[test]
    fn other_architectures_are_refused() {
        for arch in (0..16).filter(|a| *a != 11) {
            let e = lookup(id(arch, 2, 0, 0)).unwrap_err();
            assert_eq!(e, Unsupported::Architecture(arch));
        }
        let e = lookup(id(11, 0, 0, 0)).unwrap_err();
        assert_eq!(e, Unsupported::Product(0));
    }
}
