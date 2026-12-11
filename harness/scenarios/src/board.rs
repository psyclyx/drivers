//! The two machines' memory maps: where the boot crates put the ECAM and the
//! PCI MMIO window, and where the platform devices the scenarios touch live.

/// `-M virt,highmem=off` (QEMU `hw/arm/virt.c`, `base_memmap`).
#[cfg(target_arch = "aarch64")]
pub mod virt {
    /// PCIe ECAM (`VIRT_PCIE_ECAM`): 16 MiB, buses 0..16.
    pub const PCIE_ECAM_BASE: usize = 0x3f00_0000;
    /// Size of the ECAM region.
    pub const PCIE_ECAM_SIZE: usize = 0x0100_0000;
    /// Start of the 32-bit PCIe MMIO window (`VIRT_PCIE_MMIO`).
    pub const PCIE_MMIO_BASE: u64 = 0x1000_0000;
    /// End (exclusive) of the PCIe MMIO window.
    pub const PCIE_MMIO_END: u64 = 0x3eff_0000;
}

/// `-M q35` (QEMU `hw/pci-host/q35.c`, `hw/i386/pc_q35.c`).
#[cfg(target_arch = "x86_64")]
pub mod q35 {
    /// Where we put the PCIe ECAM (`PCIEXBAR`); also SeaBIOS's choice.
    pub const PCIE_ECAM_BASE: u64 = 0xb000_0000;
    /// 256 MiB: buses 0..255.
    pub const PCIE_ECAM_SIZE: usize = 0x1000_0000;
    /// Start of the 32-bit PCI MMIO window we assign BARs from (above the
    /// 512 MiB of RAM, below the ECAM).
    pub const PCIE_MMIO_BASE: u64 = 0x8000_0000;
    /// End (exclusive) of the MMIO window.
    pub const PCIE_MMIO_END: u64 = 0xb000_0000;
    /// IOAPIC.
    pub const IOAPIC_BASE: usize = 0xfec0_0000;
    /// Local APIC (xAPIC MMIO page).
    pub const LAPIC_BASE: usize = 0xfee0_0000;
    /// HPET (`HPET_DEFAULT_BASE`, QEMU `hw/timer/hpet.c`).
    pub const HPET_BASE: usize = 0xfed0_0000;
}
