//! Optional identity-mapped MMU (`--features mmu`).
//!
//! Milestone 1 runs with the MMU off, where every access is Device memory
//! and DMA is trivially coherent. Enabling the MMU shows the other shape a
//! kernel takes: RAM cacheable, the DMA region mapped Normal Non-cacheable
//! (the `dma_alloc_coherent` pattern, so `CoherentDma`'s no-op `sync_*`
//! hooks stay correct), and the device window mapped Device-nGnRE.
//!
//! Layout: TTBR0 covers 4 GiB (T0SZ = 32) with a 4 KiB granule. The level 1
//! table has one 1 GiB block for `0..1 GiB` (devices) and one level 2 table
//! for `1..2 GiB` (RAM) with 2 MiB blocks. GiB 2 and 3 are unmapped and
//! fault, as does everything above 4 GiB.
//!
//! QEMU's TCG does not model caches, so this proves the mapping and the
//! enable sequence work; it cannot catch a missing cache-maintenance call.
//! The remaining stretch would be a cacheable DMA mapping with `dc civac` /
//! `dc ivac` in a `DmaBuffer` wrapper's `sync_for_device` / `sync_for_cpu`.

use core::arch::asm;

/// Is stage 1 translation on?
pub fn is_enabled() -> bool {
    let sctlr: u64;
    // SAFETY: reading SCTLR_EL1 has no side effects.
    unsafe { asm!("mrs {}, sctlr_el1", out(reg) sctlr, options(nomem, nostack, preserves_flags)) };
    sctlr & SCTLR_M != 0
}

const SCTLR_M: u64 = 1 << 0;

#[cfg(feature = "mmu")]
pub use tables::enable;

#[cfg(feature = "mmu")]
mod tables {
    use core::arch::asm;
    use core::cell::UnsafeCell;

    use super::SCTLR_M;

    #[repr(C, align(4096))]
    struct PageTable([u64; 512]);

    struct Tables(UnsafeCell<[PageTable; 2]>);

    // SAFETY: written once by `enable` on the single running core before the
    // MMU is turned on, then only read by the hardware table walker.
    unsafe impl Sync for Tables {}

    static TABLES: Tables = Tables(UnsafeCell::new([PageTable([0; 512]), PageTable([0; 512])]));

    // Descriptor bits (Arm ARM D8.3 "VMSAv8-64 translation table descriptor formats").
    const DESC_TABLE: u64 = 0b11;
    const DESC_BLOCK: u64 = 0b01;
    const ATTR_INDEX_DEVICE: u64 = 0 << 2;
    const ATTR_INDEX_NORMAL_NC: u64 = 1 << 2;
    const ATTR_INDEX_NORMAL_WB: u64 = 2 << 2;
    const SH_OUTER: u64 = 0b10 << 8;
    const SH_INNER: u64 = 0b11 << 8;
    const AF: u64 = 1 << 10;
    const PXN: u64 = 1 << 53;
    const UXN: u64 = 1 << 54;

    /// MAIR_EL1: index 0 Device-nGnRE, index 1 Normal Non-cacheable, index 2
    /// Normal Write-back read/write-allocate.
    const MAIR: u64 = 0x04 | (0x44 << 8) | (0xff << 16);
    /// TCR_EL1: T0SZ=32, IRGN0/ORGN0 write-back, SH0 inner, TG0 4 KiB,
    /// T1SZ=32, EPD1 (no TTBR1 walks), IPS 40-bit.
    const TCR: u64 =
        32 | (1 << 8) | (1 << 10) | (0b11 << 12) | (32 << 16) | (1 << 23) | (0b010 << 32);

    const SCTLR_C: u64 = 1 << 2;
    const SCTLR_I: u64 = 1 << 12;

    const GIB: u64 = 1 << 30;
    const BLOCK_2M: u64 = 1 << 21;
    const RAM_BASE: u64 = 0x4000_0000;

    /// Build the tables and turn on the MMU, instruction and data caches.
    ///
    /// `dma_start..dma_end` (2 MiB aligned) is mapped Normal Non-cacheable;
    /// the rest of the RAM gigabyte Normal Write-back; the device gigabyte
    /// Device-nGnRE, execute-never.
    pub fn enable(dma_start: usize, dma_end: usize) {
        debug_assert!(dma_start.is_multiple_of(BLOCK_2M as usize));
        debug_assert!(dma_end.is_multiple_of(BLOCK_2M as usize));

        // SAFETY: single core, called once from `rust_entry` before anything
        // else can reach the tables; the hardware walker only reads them after
        // the `dsb` below.
        let tables = unsafe { &mut *TABLES.0.get() };
        let (l1, l2) = tables.split_at_mut(1);
        let l1 = &mut l1[0];
        let l2 = &mut l2[0];

        // GiB 0: the device window (UART, PCIe MMIO, ECAM).
        l1.0[0] = DESC_BLOCK | ATTR_INDEX_DEVICE | SH_OUTER | AF | PXN | UXN;
        // GiB 1: RAM, via the level 2 table.
        l1.0[1] = DESC_TABLE | core::ptr::from_ref(l2) as u64;

        for (i, entry) in l2.0.iter_mut().enumerate() {
            let pa = RAM_BASE + i as u64 * BLOCK_2M;
            let in_dma = (dma_start as u64..dma_end as u64).contains(&pa);
            let attrs = if in_dma {
                ATTR_INDEX_NORMAL_NC | PXN | UXN
            } else {
                ATTR_INDEX_NORMAL_WB
            };
            *entry = DESC_BLOCK | pa | attrs | SH_INNER | AF;
        }
        debug_assert!(RAM_BASE + GIB > dma_end as u64);

        let ttbr0 = core::ptr::from_ref(l1) as u64;
        // SAFETY: the standard enable sequence (Arm ARM D8.1.x / Linux
        // `__cpu_setup` + `__enable_mmu`): tables written and made visible,
        // MAIR/TCR/TTBR0 set, TLB invalidated, then SCTLR.M|C|I. The map is an
        // identity map covering every address the image uses, so execution
        // continues seamlessly on the next instruction.
        unsafe {
            asm!(
                "dsb ishst",
                "msr mair_el1, {mair}",
                "msr tcr_el1, {tcr}",
                "msr ttbr0_el1, {ttbr0}",
                "isb",
                "tlbi vmalle1",
                "dsb ish",
                "isb",
                "mrs {t}, sctlr_el1",
                "orr {t}, {t}, {bits}",
                "msr sctlr_el1, {t}",
                "isb",
                mair = in(reg) MAIR,
                tcr = in(reg) TCR,
                ttbr0 = in(reg) ttbr0,
                bits = in(reg) SCTLR_M | SCTLR_C | SCTLR_I,
                t = out(reg) _,
                options(nostack),
            );
        }
    }
}
