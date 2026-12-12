//! Per-function quirks (`drivers/pci/quirks.c`), as a flag set keyed on
//! [`PciId`]: the `PCI_DEV_FLAGS_*` bits of `enum pci_dev_flags` at
//! Linux's bit numbers, plus the `struct pci_dev` / `pci_bus` fields this
//! crate acts on (`mmio_always_on`, `io_window_1k`, `no_msi`, ...) above
//! them.
//!
//! [`pci_quirks`] is the id table; [`quirks_for`] adds what Linux keys on
//! the class code ([`CLASS_QUIRKS`]); [`function_quirks`] adds the fixups
//! keyed on a configuration register, the revision or the port type, so
//! the enumerator calls it once per function. Two fixups rewrite
//! configuration space before the header is read
//! ([`header_fixups`]: AMD and JMicron SATA controllers into AHCI mode),
//! and the ones that reach beyond one function (MSI disabled below a
//! bridge or everywhere, the SB700 MSI/INTx erratum keyed on the SMBus
//! revision) are [`topology_quirks`], run once at the end of a scan.
//! Every result is fixed at enumeration; nothing changes it afterwards.
//!
//! The audit of `quirks.c` against this crate (what is here, what lives
//! in a driver, what does not apply) is the "Chipset quirks" table in the
//! README.

use hw::{PciConfig, PciId, PciKey};

use crate::bus::Bdf;
use crate::caps::PcieCap;
use crate::regs::{
    PCI_CLASS_BRIDGE_HOST, PCI_CLASS_BRIDGE_PCI, PCI_CLASS_DEVICE, PCI_CLASS_PROG,
    PCI_CLASS_STORAGE_IDE, PCI_EXP_SLTCAP, PCI_EXP_SLTCAP_HPC,
};
use crate::topology::Topology;
use crate::wire::pcie::PortType;

hw::flags! {
    /// What `quirks.c` sets on a function, bit-compatible with Linux's
    /// `enum pci_dev_flags` below bit 16; above it, the `struct pci_dev`
    /// fields and bus flags this crate acts on.
    pub struct Quirks(u64) {
        /// INTx disable does not stop MSI-capable devices raising INTx,
        /// so enabling MSI leaves `PCI_COMMAND_INTX_DISABLE` alone
        /// (`pci_intx_for_msi()`).
        MSI_INTX_DISABLE_BUG = 0, "PCI_DEV_FLAGS_MSI_INTX_DISABLE_BUG";
        /// Never put the function in D3.
        NO_D3 = 1, "PCI_DEV_FLAGS_NO_D3";
        /// A secondary bus reset of the bridge above hangs or breaks the
        /// function (`quirk_no_bus_reset()`).
        NO_BUS_RESET = 6, "PCI_DEV_FLAGS_NO_BUS_RESET";
        /// D3hot→D0 does not reset the function usefully (`quirk_no_pm_reset()`).
        NO_PM_RESET = 7, "PCI_DEV_FLAGS_NO_PM_RESET";
        /// FLR is advertised but broken (`quirk_no_flr()`).
        NO_FLR_RESET = 10, "PCI_DEV_FLAGS_NO_FLR_RESET";
        /// Memory decoding may not be turned off, not even to size BARs
        /// (`quirk_mmio_always_on()`: host bridges).
        MMIO_ALWAYS_ON = 16, "dev->mmio_always_on";
        /// The bridge's I/O window has 1 KiB granularity
        /// (`quirk_p64h2_1k_io()`).
        IO_WINDOW_1K = 17, "dev->io_window_1k";
        /// MSI and MSI-X must not be used on this function
        /// (`quirk_no_msi()`, `quirk_pcie_mch()`, `quirk_pcie_pxh()`, ...;
        /// also set on everything below a [`NO_MSI_BELOW`](Self::NO_MSI_BELOW)
        /// bridge and everywhere after a [`NO_MSI_ALL`](Self::NO_MSI_ALL)
        /// chipset). `msi_enable`/`msix_enable` refuse.
        NO_MSI = 18, "dev->no_msi";
        /// MSI is broken behind this bridge (`quirk_disable_msi()`:
        /// `PCI_BUS_FLAGS_NO_MSI` on its subordinate bus).
        NO_MSI_BELOW = 19, "PCI_BUS_FLAGS_NO_MSI";
        /// The chipset cannot deliver MSI at all (`quirk_disable_all_msi()`:
        /// `pci_no_msi()`).
        NO_MSI_ALL = 20, "pci_no_msi()";
        /// `PCI_COMMAND_INTX_DISABLE` can be set but does not mask
        /// (`quirk_broken_intx_masking()`): `pci_intx_mask_supported()` is
        /// false.
        BROKEN_INTX_MASKING = 21, "dev->broken_intx_masking";
        /// No delay around D3hot (`quirk_remove_d3hot_delay()`:
        /// `d3hot_delay = 0`).
        NO_D3HOT_DELAY = 22, "dev->d3hot_delay = 0";
        /// A longer delay around D3hot (`quirk_ryzen_xhci_d3hot()`:
        /// `d3hot_delay = 20`, [`Timeouts::d3hot_quirk`](crate::Timeouts::d3hot_quirk)).
        D3HOT_DELAY_20MS = 23, "dev->d3hot_delay = 20";
        /// ASPM L0s must not be used on this function's link
        /// (`quirk_disable_aspm_l0s()`: `pcie_aspm_remove_cap(L0S)`).
        ASPM_NO_L0S = 24, "pcie_aspm_remove_cap(L0S)";
        /// ASPM L1 must not be used on this function's link
        /// (`quirk_disable_aspm_l0s_l1()`).
        ASPM_NO_L1 = 25, "pcie_aspm_remove_cap(L1)";
        /// `LNKCTL.RL` must be cleared again after starting a retrain
        /// (`quirk_enable_clear_retrain_link()`).
        CLEAR_RETRAIN_LINK = 26, "dev->clear_retrain_link";
        /// The function also issues DMA as function 0 of its slot
        /// (`quirk_dma_func0_alias()`): see [`Function::dma_alias`](crate::Function::dma_alias).
        DMA_ALIAS_FN0 = 27, "quirk_dma_func0_alias";
        /// The function also issues DMA as function 1 of its slot
        /// (`quirk_dma_func1_alias()`).
        DMA_ALIAS_FN1 = 28, "quirk_dma_func1_alias";
        /// Wait a further [`Timeouts::flr_quirk`](crate::Timeouts::flr_quirk)
        /// after FLR (`delay_250ms_after_flr()`).
        FLR_DELAY_250MS = 29, "delay_250ms_after_flr";
        /// An NVMe controller that must be disabled (`CC.EN` clear,
        /// `CSTS.RDY` clear) before FLR (`nvme_disable_and_flr()`). The
        /// NVMe registers are the NVMe driver's: the caller disables the
        /// controller with it before [`Device::flr`](crate::Device::flr).
        NVME_DISABLE_BEFORE_FLR = 30, "nvme_disable_and_flr";
        /// The ROM BAR decodes over another BAR even while disabled, so it
        /// is programmed even when not enabled (`rom_bar_overlap_defect()`:
        /// `dev->rom_bar_overlap`, Intel I210/I211).
        ROM_BAR_OVERLAP = 32, "dev->rom_bar_overlap";
        /// Max_Read_Request_Size above 2048 bytes is cut to 2048 when the
        /// function is enabled (`quirk_brcm_5719_limit_mrrs()`: BCM5719 A0).
        MRRS_2048 = 33, "quirk_brcm_5719_limit_mrrs";
    }
}

use hw::pci::vendor::{
    AL, AMD, ASMEDIA, ATI, BROADCOM, CAVIUM, CREATIVE, GLENFLY, HUAWEI, INTEL, JMICRON,
    MARVELL_EXT, MELLANOX, NVIDIA, PLX, QCOM, RDC, REALTEK, SAMSUNG, SI, TI, VIA,
};

/// `PCI_VENDOR_ID_ATHEROS` (not in `hw::pci::vendor`).
const ATHEROS: u16 = 0x168c;
/// `PCI_VENDOR_ID_MEDIATEK` (not in `hw::pci::vendor`).
const MEDIATEK: u16 = 0x14c3;
/// `PCI_VENDOR_ID_SERVERWORKS`.
const SERVERWORKS: u16 = 0x1166;
/// `PCI_VENDOR_ID_ATTANSIC` (Atheros/Qualcomm Ethernet).
const ATTANSIC: u16 = 0x1969;
/// `PCI_VENDOR_ID_AMAZON_ANNAPURNA_LABS`.
const ANNAPURNA: u16 = 0x1c36;
/// `PCI_VENDOR_ID_PERICOM`.
const PERICOM: u16 = 0x12d8;
/// `PCI_VENDOR_ID_FREESCALE`.
const FREESCALE: u16 = 0x1957;
/// `PCI_VENDOR_ID_PASEMI`.
const PASEMI: u16 = 0x1959;
/// `PCI_VENDOR_ID_TTI` (HighPoint).
const TTI: u16 = 0x1103;
/// `PCI_VENDOR_ID_RICOH`.
const RICOH: u16 = 0x1180;
/// `PCI_VENDOR_ID_SOLIDIGM`.
const SOLIDIGM: u16 = 0x025e;
/// `PCI_VENDOR_ID_SOLIDRUN`.
const SOLIDRUN: u16 = 0xd063;
/// `PCI_VENDOR_ID_CHELSIO`.
const CHELSIO: u16 = 0x1425;

const fn q(vendor: u16, device: u16, f: Quirks) -> (PciId, Quirks) {
    (PciId::new(vendor, device), f)
}

/// `quirk_no_flr()` + `quirk_no_bus_reset()` (Intel 0x4905 has both).
const NO_FLR_NO_BUS_RESET: Quirks = Quirks::NO_FLR_RESET.with(Quirks::NO_BUS_RESET);
/// `quirk_disable_aspm_l0s_l1()`.
const ASPM_NO_L0S_L1: Quirks = Quirks::ASPM_NO_L0S.with(Quirks::ASPM_NO_L1);

/// The unconditional id-keyed rows of `quirks.c` this crate acts on, one
/// per id (an id with two fixups has both flags), grouped by fixup in
/// `quirks.c`'s order.
pub const PCI_QUIRKS: &[(PciId, Quirks)] = &[
    // quirk_no_flr()
    q(AMD, 0x1487, Quirks::NO_FLR_RESET),
    q(AMD, 0x148c, Quirks::NO_FLR_RESET),
    q(AMD, 0x149c, Quirks::NO_FLR_RESET),
    q(AMD, 0x7901, Quirks::NO_FLR_RESET),
    q(AMD, 0x1502, Quirks::NO_FLR_RESET),
    q(AMD, 0x17f0, Quirks::NO_FLR_RESET),
    q(INTEL, 0x1502, Quirks::NO_FLR_RESET),
    q(INTEL, 0x1503, Quirks::NO_FLR_RESET),
    q(MEDIATEK, 0x0616, Quirks::NO_FLR_RESET),
    q(MEDIATEK, 0x7925, Quirks::NO_FLR_RESET),
    // quirk_no_bus_reset()
    q(INTEL, 0x4905, NO_FLR_NO_BUS_RESET),
    q(NVIDIA, 0x22ce, Quirks::NO_BUS_RESET),
    q(NVIDIA, 0x22d0, Quirks::NO_BUS_RESET),
    q(ATHEROS, 0x0030, Quirks::NO_BUS_RESET),
    q(ATHEROS, 0x0032, Quirks::NO_BUS_RESET),
    q(ATHEROS, 0x003c, Quirks::NO_BUS_RESET),
    q(ATHEROS, 0x0033, Quirks::NO_BUS_RESET),
    q(ATHEROS, 0x0034, Quirks::NO_BUS_RESET),
    q(ATHEROS, 0x003e, Quirks::NO_BUS_RESET),
    q(QCOM, 0x1103, Quirks::NO_BUS_RESET),
    q(QCOM, 0x1107, Quirks::NO_BUS_RESET),
    q(QCOM, 0x0308, Quirks::NO_BUS_RESET),
    q(CAVIUM, 0xa100, Quirks::NO_BUS_RESET),
    q(TI, 0xb005, Quirks::NO_BUS_RESET),
    q(ASMEDIA, 0x1164, Quirks::NO_BUS_RESET),
    // quirk_no_pm_reset()
    q(MELLANOX, 0xcb84, Quirks::NO_PM_RESET),
    q(MELLANOX, 0xcf6c, Quirks::NO_PM_RESET),
    q(MELLANOX, 0xcf70, Quirks::NO_PM_RESET),
    q(MELLANOX, 0xcf80, Quirks::NO_PM_RESET),
    // quirk_no_msi()
    q(ATI, 0x4386, Quirks::NO_MSI),
    q(ATI, 0x4387, Quirks::NO_MSI),
    q(ATI, 0x4388, Quirks::NO_MSI),
    q(ATI, 0x4389, Quirks::NO_MSI),
    q(ATI, 0x438a, Quirks::NO_MSI),
    q(ATI, 0x438b, Quirks::NO_MSI),
    q(AL, 0x5239, Quirks::NO_MSI),
    // quirk_pcie_mch() (E7520/E7320/E7525 MCH)
    q(INTEL, 0x3590, Quirks::NO_MSI),
    q(INTEL, 0x3592, Quirks::NO_MSI),
    q(INTEL, 0x359e, Quirks::NO_MSI),
    // quirk_pcie_pxh() (PXHD_0/1, PXH_0/1, PXHV)
    q(INTEL, 0x0320, Quirks::NO_MSI),
    q(INTEL, 0x0321, Quirks::NO_MSI),
    q(INTEL, 0x0329, Quirks::NO_MSI),
    q(INTEL, 0x032a, Quirks::NO_MSI),
    q(INTEL, 0x032c, Quirks::NO_MSI),
    // quirk_ryzen_xhci_d3hot()
    q(AMD, 0x15e0, Quirks::D3HOT_DELAY_20MS),
    q(AMD, 0x15e1, Quirks::D3HOT_DELAY_20MS),
    q(AMD, 0x1639, Quirks::D3HOT_DELAY_20MS),
    // quirk_disable_aspm_l0s() (82575/82598 family, RTS525A)
    q(INTEL, 0x10a7, Quirks::ASPM_NO_L0S),
    q(INTEL, 0x10a9, Quirks::ASPM_NO_L0S),
    q(INTEL, 0x10b6, Quirks::ASPM_NO_L0S),
    q(INTEL, 0x10c6, Quirks::ASPM_NO_L0S),
    q(INTEL, 0x10c7, Quirks::ASPM_NO_L0S),
    q(INTEL, 0x10c8, Quirks::ASPM_NO_L0S),
    q(INTEL, 0x10d6, Quirks::ASPM_NO_L0S),
    q(INTEL, 0x10db, Quirks::ASPM_NO_L0S),
    q(INTEL, 0x10dd, Quirks::ASPM_NO_L0S),
    q(INTEL, 0x10e1, Quirks::ASPM_NO_L0S),
    q(INTEL, 0x10ec, Quirks::ASPM_NO_L0S),
    q(INTEL, 0x10f1, Quirks::ASPM_NO_L0S),
    q(INTEL, 0x10f4, Quirks::ASPM_NO_L0S),
    q(INTEL, 0x1508, Quirks::ASPM_NO_L0S),
    q(REALTEK, 0x525a, Quirks::ASPM_NO_L0S),
    // quirk_disable_aspm_l0s_l1() (ASM1083/1085 bridge, ...)
    q(ASMEDIA, 0x1080, ASPM_NO_L0S_L1),
    q(FREESCALE, 0x0451, ASPM_NO_L0S_L1),
    q(PASEMI, 0xa002, ASPM_NO_L0S_L1),
    q(HUAWEI, 0x1105, ASPM_NO_L0S_L1),
    // quirk_enable_clear_retrain_link() (PI7C9X110/111SL/130)
    q(PERICOM, 0xe110, Quirks::CLEAR_RETRAIN_LINK),
    q(PERICOM, 0xe111, Quirks::CLEAR_RETRAIN_LINK),
    q(PERICOM, 0xe130, Quirks::CLEAR_RETRAIN_LINK),
    // quirk_disable_all_msi()
    q(SERVERWORKS, 0x0017, Quirks::NO_MSI_ALL),
    q(ATI, 0x5a33, Quirks::NO_MSI_ALL),
    q(ATI, 0x5950, Quirks::NO_MSI_ALL),
    q(VIA, 0x0336, Quirks::NO_MSI_ALL),
    q(VIA, 0x0351, Quirks::NO_MSI_ALL),
    q(VIA, 0x0364, Quirks::NO_MSI_ALL),
    q(VIA, 0x0204, Quirks::NO_MSI_ALL),
    q(SI, 0x0761, Quirks::NO_MSI_ALL),
    q(SAMSUNG, 0xa5e3, Quirks::NO_MSI_ALL),
    // quirk_disable_msi() (AMD 8131 bridge, ...)
    q(AMD, 0x7450, Quirks::NO_MSI_BELOW),
    q(VIA, 0xa238, Quirks::NO_MSI_BELOW),
    q(ATI, 0x5a3f, Quirks::NO_MSI_BELOW),
    q(RDC, 0x1031, Quirks::NO_MSI_BELOW),
    // quirk_msi_intx_disable_bug() (tg3 5780/5714/5715 and S parts,
    // ATI 0x4373..0x4375, Attansic L1/L2)
    q(BROADCOM, 0x166a, Quirks::MSI_INTX_DISABLE_BUG),
    q(BROADCOM, 0x166b, Quirks::MSI_INTX_DISABLE_BUG),
    q(BROADCOM, 0x1668, Quirks::MSI_INTX_DISABLE_BUG),
    q(BROADCOM, 0x1669, Quirks::MSI_INTX_DISABLE_BUG),
    q(BROADCOM, 0x1678, Quirks::MSI_INTX_DISABLE_BUG),
    q(BROADCOM, 0x1679, Quirks::MSI_INTX_DISABLE_BUG),
    q(ATI, 0x4373, Quirks::MSI_INTX_DISABLE_BUG),
    q(ATI, 0x4374, Quirks::MSI_INTX_DISABLE_BUG),
    q(ATI, 0x4375, Quirks::MSI_INTX_DISABLE_BUG),
    q(ATTANSIC, 0x1062, Quirks::MSI_INTX_DISABLE_BUG),
    q(ATTANSIC, 0x1063, Quirks::MSI_INTX_DISABLE_BUG),
    q(ATTANSIC, 0x2060, Quirks::MSI_INTX_DISABLE_BUG),
    q(ATTANSIC, 0x2062, Quirks::MSI_INTX_DISABLE_BUG),
    q(ATTANSIC, 0x1073, Quirks::MSI_INTX_DISABLE_BUG),
    q(ATTANSIC, 0x1083, Quirks::MSI_INTX_DISABLE_BUG),
    // quirk_remove_d3hot_delay() (C600, Lynxpoint-H, Cherrytrail)
    q(INTEL, 0x0412, Quirks::NO_D3HOT_DELAY),
    q(INTEL, 0x0c00, Quirks::NO_D3HOT_DELAY),
    q(INTEL, 0x0c0c, Quirks::NO_D3HOT_DELAY),
    q(INTEL, 0x8c02, Quirks::NO_D3HOT_DELAY),
    q(INTEL, 0x8c18, Quirks::NO_D3HOT_DELAY),
    q(INTEL, 0x8c1c, Quirks::NO_D3HOT_DELAY),
    q(INTEL, 0x8c20, Quirks::NO_D3HOT_DELAY),
    q(INTEL, 0x8c22, Quirks::NO_D3HOT_DELAY),
    q(INTEL, 0x8c26, Quirks::NO_D3HOT_DELAY),
    q(INTEL, 0x8c2d, Quirks::NO_D3HOT_DELAY),
    q(INTEL, 0x8c31, Quirks::NO_D3HOT_DELAY),
    q(INTEL, 0x8c3a, Quirks::NO_D3HOT_DELAY),
    q(INTEL, 0x8c3d, Quirks::NO_D3HOT_DELAY),
    q(INTEL, 0x8c4e, Quirks::NO_D3HOT_DELAY),
    q(INTEL, 0x2280, Quirks::NO_D3HOT_DELAY),
    q(INTEL, 0x2298, Quirks::NO_D3HOT_DELAY),
    q(INTEL, 0x229c, Quirks::NO_D3HOT_DELAY),
    q(INTEL, 0x22b0, Quirks::NO_D3HOT_DELAY),
    q(INTEL, 0x22b5, Quirks::NO_D3HOT_DELAY),
    q(INTEL, 0x22b7, Quirks::NO_D3HOT_DELAY),
    q(INTEL, 0x22b8, Quirks::NO_D3HOT_DELAY),
    q(INTEL, 0x22d8, Quirks::NO_D3HOT_DELAY),
    q(INTEL, 0x22dc, Quirks::NO_D3HOT_DELAY),
    // quirk_broken_intx_masking() (Chelsio, RT2800, Ceton, 20K2, RTL8169,
    // i40e XL710/X710 family)
    q(CHELSIO, 0x0030, Quirks::BROKEN_INTX_MASKING),
    q(0x1814, 0x0601, Quirks::BROKEN_INTX_MASKING),
    q(0x1b7c, 0x0004, Quirks::BROKEN_INTX_MASKING),
    q(CREATIVE, 0x000b, Quirks::BROKEN_INTX_MASKING),
    q(REALTEK, 0x8169, Quirks::BROKEN_INTX_MASKING),
    q(INTEL, 0x1572, Quirks::BROKEN_INTX_MASKING),
    q(INTEL, 0x1574, Quirks::BROKEN_INTX_MASKING),
    q(INTEL, 0x1580, Quirks::BROKEN_INTX_MASKING),
    q(INTEL, 0x1581, Quirks::BROKEN_INTX_MASKING),
    q(INTEL, 0x1583, Quirks::BROKEN_INTX_MASKING),
    q(INTEL, 0x1584, Quirks::BROKEN_INTX_MASKING),
    q(INTEL, 0x1585, Quirks::BROKEN_INTX_MASKING),
    q(INTEL, 0x1586, Quirks::BROKEN_INTX_MASKING),
    q(INTEL, 0x1587, Quirks::BROKEN_INTX_MASKING),
    q(INTEL, 0x1588, Quirks::BROKEN_INTX_MASKING),
    q(INTEL, 0x1589, Quirks::BROKEN_INTX_MASKING),
    q(INTEL, 0x158a, Quirks::BROKEN_INTX_MASKING),
    q(INTEL, 0x158b, Quirks::BROKEN_INTX_MASKING),
    q(INTEL, 0x37d0, Quirks::BROKEN_INTX_MASKING),
    q(INTEL, 0x37d1, Quirks::BROKEN_INTX_MASKING),
    q(INTEL, 0x37d2, Quirks::BROKEN_INTX_MASKING),
    // pci_dev_reset_methods[]: nvme_disable_and_flr(), delay_250ms_after_flr()
    q(SAMSUNG, 0xa804, Quirks::NVME_DISABLE_BEFORE_FLR),
    q(INTEL, 0x0953, Quirks::FLR_DELAY_250MS),
    q(INTEL, 0x0a54, Quirks::FLR_DELAY_250MS),
    q(SOLIDIGM, 0xf1ac, Quirks::FLR_DELAY_250MS),
    // quirk_dma_func0_alias() (Ricoh, Glenfly)
    q(RICOH, 0xe832, Quirks::DMA_ALIAS_FN0),
    q(RICOH, 0xe476, Quirks::DMA_ALIAS_FN0),
    q(GLENFLY, 0x3d40, Quirks::DMA_ALIAS_FN0),
    q(GLENFLY, 0x3d41, Quirks::DMA_ALIAS_FN0),
    // quirk_dma_func1_alias() (Marvell 88SE91xx/92xx SATA, HighPoint,
    // JMB388 ESD, Plextor M6E)
    q(MARVELL_EXT, 0x9120, Quirks::DMA_ALIAS_FN1),
    q(MARVELL_EXT, 0x9123, Quirks::DMA_ALIAS_FN1),
    q(MARVELL_EXT, 0x9125, Quirks::DMA_ALIAS_FN1),
    q(MARVELL_EXT, 0x9128, Quirks::DMA_ALIAS_FN1),
    q(MARVELL_EXT, 0x9130, Quirks::DMA_ALIAS_FN1),
    q(MARVELL_EXT, 0x9170, Quirks::DMA_ALIAS_FN1),
    q(MARVELL_EXT, 0x9172, Quirks::DMA_ALIAS_FN1),
    q(MARVELL_EXT, 0x917a, Quirks::DMA_ALIAS_FN1),
    q(MARVELL_EXT, 0x9182, Quirks::DMA_ALIAS_FN1),
    q(MARVELL_EXT, 0x9183, Quirks::DMA_ALIAS_FN1),
    q(MARVELL_EXT, 0x91a0, Quirks::DMA_ALIAS_FN1),
    q(MARVELL_EXT, 0x9215, Quirks::DMA_ALIAS_FN1),
    q(MARVELL_EXT, 0x9220, Quirks::DMA_ALIAS_FN1),
    q(MARVELL_EXT, 0x9230, Quirks::DMA_ALIAS_FN1),
    q(MARVELL_EXT, 0x9235, Quirks::DMA_ALIAS_FN1),
    q(TTI, 0x0642, Quirks::DMA_ALIAS_FN1),
    q(TTI, 0x0645, Quirks::DMA_ALIAS_FN1),
    q(JMICRON, 0x2392, Quirks::DMA_ALIAS_FN1),
    q(0x1c28, 0x0122, Quirks::DMA_ALIAS_FN1),
    // pci_fixup_no_msi_no_pme() (PI7C9X440SL OHCI/EHCI)
    q(PERICOM, 0x400e, Quirks::NO_MSI),
    q(PERICOM, 0x400f, Quirks::NO_MSI),
    // rom_bar_overlap_defect() (I210, I211)
    q(INTEL, 0x1533, Quirks::ROM_BAR_OVERLAP),
    q(INTEL, 0x1536, Quirks::ROM_BAR_OVERLAP),
    q(INTEL, 0x1537, Quirks::ROM_BAR_OVERLAP),
    q(INTEL, 0x1538, Quirks::ROM_BAR_OVERLAP),
    // quirk_thunderbolt_hotplug_msi() is conditional: see function_quirks().
];

/// The id table's row for `id` ([`Quirks::NONE`] if none).
#[must_use]
pub fn pci_quirks(id: PciId) -> Quirks {
    PCI_QUIRKS
        .iter()
        .find(|(k, _)| *k == id)
        .map_or(Quirks::NONE, |(_, f)| *f)
}

/// `PCI_CLASS_DISPLAY_VGA`.
const PCI_CLASS_DISPLAY_VGA: u16 = 0x0300;

/// One `DECLARE_PCI_FIXUP_CLASS_*` row with an 8-bit class shift: the
/// 16-bit class (base, sub-class) and, optionally, a vendor and device.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct ClassQuirk {
    /// `PCI_ANY_ID` when `None`.
    pub vendor: Option<u16>,
    /// `PCI_ANY_ID` when `None`.
    pub device: Option<u16>,
    /// `dev->class >> 8`.
    pub class16: u16,
    /// What the fixup sets.
    pub quirks: Quirks,
}

const fn cq(vendor: Option<u16>, device: Option<u16>, class16: u16, quirks: Quirks) -> ClassQuirk {
    ClassQuirk {
        vendor,
        device,
        class16,
        quirks,
    }
}

/// `pci_quirk_nvidia_tegra_disable_rp_msi()`: Tegra root ports.
const fn tegra(device: u16) -> ClassQuirk {
    cq(
        Some(NVIDIA),
        Some(device),
        PCI_CLASS_BRIDGE_PCI,
        Quirks::NO_MSI,
    )
}

/// The class-keyed fixups.
pub const CLASS_QUIRKS: &[ClassQuirk] = &[
    // quirk_mmio_always_on(): DECLARE_PCI_FIXUP_CLASS_EARLY(PCI_ANY_ID, ..,
    // PCI_CLASS_BRIDGE_HOST, ..)
    cq(None, None, PCI_CLASS_BRIDGE_HOST, Quirks::MMIO_ALWAYS_ON),
    // quirk_no_pm_reset(): (PCI_VENDOR_ID_ATI, PCI_ANY_ID, PCI_CLASS_DISPLAY_VGA)
    cq(Some(ATI), None, PCI_CLASS_DISPLAY_VGA, Quirks::NO_PM_RESET),
    // quirk_no_ata_d3(): legacy IDE functions of these vendors ("The AHCI
    // ones are ok").
    cq(
        Some(SERVERWORKS),
        None,
        PCI_CLASS_STORAGE_IDE,
        Quirks::NO_D3,
    ),
    cq(Some(ATI), None, PCI_CLASS_STORAGE_IDE, Quirks::NO_D3),
    cq(Some(AL), None, PCI_CLASS_STORAGE_IDE, Quirks::NO_D3),
    cq(Some(VIA), None, PCI_CLASS_STORAGE_IDE, Quirks::NO_D3),
    // quirk_pcie_mch(): HiSilicon 0x1610 root ports.
    cq(
        Some(HUAWEI),
        Some(0x1610),
        PCI_CLASS_BRIDGE_PCI,
        Quirks::NO_MSI,
    ),
    // quirk_al_msi_disable(): Annapurna Labs root ports.
    cq(
        Some(ANNAPURNA),
        Some(0x0031),
        PCI_CLASS_BRIDGE_PCI,
        Quirks::NO_MSI,
    ),
    tegra(0x1ad0),
    tegra(0x1ad1),
    tegra(0x1ad2),
    tegra(0x0bf0),
    tegra(0x0bf1),
    tegra(0x0e1c),
    tegra(0x0e1d),
    tegra(0x0e12),
    tegra(0x0e13),
    tegra(0x0fae),
    tegra(0x0faf),
    tegra(0x10e5),
    tegra(0x10e6),
    tegra(0x229a),
    tegra(0x229c),
    tegra(0x229e),
];

/// What Linux's id- and class-keyed fixups set for `key` (the id
/// table, then [`CLASS_QUIRKS`]).
#[must_use]
pub fn quirks_for(key: PciKey) -> Quirks {
    let class16 = (key.class >> 8) as u16;
    CLASS_QUIRKS
        .iter()
        .filter(|r| {
            r.class16 == class16
                && r.vendor.is_none_or(|v| v == key.id.vendor)
                && r.device.is_none_or(|d| d == key.id.device)
        })
        .fold(pci_quirks(key.id), |q, r| q.with(r.quirks))
}

/// Intel P64H2 (`quirk_p64h2_1k_io()`).
const P64H2: PciId = PciId::new(INTEL, 0x1460);
/// The P64H2 register and bit enabling 1 KiB I/O granularity.
const P64H2_EN1K: (u16, u16) = (0x40, 0x0200);

/// `quirk_msi_intx_disable_qca_bug()`: AR816X/AR817X/E210X, fixed from
/// revision 0x18.
const QCA_INTX_BUG: [u16; 5] = [0x1090, 0x1091, 0x10a0, 0x10a1, 0xe091];
/// `quirk_thunderbolt_hotplug_msi()`: Light Ridge, Eagle Ridge, Light
/// Peak, Cactus Ridge 4C (revision 1 and below), Port Ridge.
const TBT_HOTPLUG_MSI: [u16; 5] = [0x1513, 0x151a, 0x151b, 0x1547, 0x1549];
/// `PCI_DEVICE_ID_INTEL_CACTUS_RIDGE_4C`.
const CACTUS_RIDGE_4C: u16 = 0x1547;
/// `PCI_DEVICE_ID_TIGON3_5719`.
const BCM5719: PciId = PciId::new(BROADCOM, 0x1657);
/// The BCM5719 revision register and its A0 value.
const BCM5719_REV: u16 = 0xf4;
const BCM5719_A0: u32 = 0x0571_9000;
/// `quirk_plx_pex_no_d3()`: PEX 8532/8533/8548 switches.
const PLX_PEX_NO_D3: [u16; 3] = [0x8532, 0x8533, 0x8548];

/// Everything Linux's per-function fixups set for the function behind
/// `cfg`: its [`PciKey`] through [`quirks_for`], plus the fixups keyed on
/// a configuration register, the revision or the port type. The
/// enumerator calls it once per function (after [`header_fixups`]); the
/// result is never changed afterwards except by [`topology_quirks`].
pub fn function_quirks<C: PciConfig + ?Sized>(cfg: &C) -> Quirks {
    let key = PciKey::read_from(cfg);
    let (id, rev) = (key.id, key.revision);
    let mut q = quirks_for(key);
    // linux: quirk_p64h2_1k_io()
    if id == P64H2 && cfg.read16(P64H2_EN1K.0) & P64H2_EN1K.1 != 0 {
        q = q.with(Quirks::IO_WINDOW_1K);
    }
    // linux: quirk_msi_intx_disable_qca_bug()
    if id.vendor == ATTANSIC && QCA_INTX_BUG.contains(&id.device) && rev < 0x18 {
        q = q.with(Quirks::MSI_INTX_DISABLE_BUG);
    }
    // linux: quirk_nvidia_no_bus_reset()
    if id.vendor == NVIDIA && id.device & 0xffc0 == 0x2340 {
        q = q.with(Quirks::NO_BUS_RESET);
    }
    // linux: quirk_brcm_5719_limit_mrrs(): "Only CAP the MRRS if the device
    // is a 5719 A0" (its revision register at 0xf4).
    if id == BCM5719 && cfg.read32(BCM5719_REV) == BCM5719_A0 {
        q = q.with(Quirks::MRRS_2048);
    }
    // linux: quirk_no_flr_snet()
    if id == PciId::new(SOLIDRUN, 0x1000) && rev == 0x1 {
        q = q.with(Quirks::NO_FLR_RESET);
    }
    let port = || PcieCap::find(cfg);
    let port_type = || port().map(|p| p.port_type());
    // linux: quirk_thunderbolt_hotplug_msi(): a pciehp port (SLTCAP.HPC).
    if id.vendor == INTEL
        && TBT_HOTPLUG_MSI.contains(&id.device)
        && (id.device != CACTUS_RIDGE_4C || rev <= 1)
        && port().is_some_and(|p| p.read32(cfg, PCI_EXP_SLTCAP) & PCI_EXP_SLTCAP_HPC != 0)
    {
        q = q.with(Quirks::NO_MSI);
    }
    // linux: quirk_plx_pex_no_d3(): downstream ports only.
    if id.vendor == PLX
        && PLX_PEX_NO_D3.contains(&id.device)
        && port_type() == Some(PortType::Downstream)
    {
        q = q.with(Quirks::NO_D3);
    }
    // linux: quirk_fsl_no_msi(): Freescale root ports.
    if id.vendor == FREESCALE && port_type() == Some(PortType::RootPort) {
        q = q.with(Quirks::NO_MSI);
    }
    q
}

/// The SATA controllers `quirk_amd_ide_mode()` switches from IDE to AHCI
/// mode: IXP600 (SB600), IXP700 (SB700/SB800), Hudson-2, and AMD 0x7900.
const AMD_IDE_MODE: [PciId; 4] = [
    PciId::new(ATI, 0x4380),
    PciId::new(ATI, 0x4390),
    PciId::new(AMD, 0x7800),
    PciId::new(AMD, 0x7900),
];
/// The SB600/SB700 register whose bit 0 unlocks the class code.
const AMD_SATA_CLASS_UNLOCK: u16 = 0x40;
/// `PCI_CLASS_STORAGE_SATA_AHCI` >> 8: base 0x01, sub-class 0x06.
const SATA_SUBCLASS: u8 = 0x06;
/// AHCI 1.0 programming interface.
const AHCI_PROG_IF: u8 = 0x01;

/// The JMicron SATA/PATA combo configuration registers
/// (`quirk_jmicron_ata()`: "conf1" and "conf5").
const JMICRON_CONF1: u16 = 0x40;
const JMICRON_CONF5: u16 = 0x80;

/// `quirk_jmicron_ata()`'s rewrite of `(conf1, conf5)` for `device`: clear
/// bits 1, 8, 9, 12-19, 22, 23 of conf1 and bit 24 of conf5, then select
/// single-function AHCI (JMB360/362/364), dual-function AHCI on fn 0 and
/// IDE on fn 1 (JMB361/363/369, and JMB365/366 with the second PATA port
/// redirected), or single-function IDE (JMB368). `None` for other ids.
#[must_use]
pub const fn jmicron_conf(device: u16, conf1: u32, conf5: u32) -> Option<(u32, u32)> {
    let mut c1 = conf1 & !0x00CF_F302;
    let mut c5 = conf5 & !(1 << 24);
    match device {
        0x2360 | 0x2362 | 0x2364 => c1 |= 0x0002_A100,
        0x2365 | 0x2366 => {
            c5 |= 1 << 24;
            c1 |= 0x00C2_A1B3;
        }
        0x2361 | 0x2363 | 0x2369 => c1 |= 0x00C2_A1B3,
        0x2368 => c1 |= 0x00C0_0000,
        _ => return None,
    }
    Some((c1, c5))
}

/// The fixups that rewrite a function's configuration space before its
/// header is read (`DECLARE_PCI_FIXUP_EARLY`/`_HEADER`), so the class and
/// header type the enumerator records are the new ones:
///
/// * `quirk_amd_ide_mode()`: an SB600/SB700/SB800/Hudson-2 SATA
///   controller left in IDE mode (sub-class 0x01) is switched to AHCI
///   (class 0x010601) through the class-code unlock bit at 0x40.
/// * `quirk_jmicron_ata()`: function 0 of a JMB36x is put in AHCI mode
///   (conf1 at 0x40, conf5 at 0x80), with IDE on function 1 where the
///   part has PATA.
/// * `quirk_nvidia_hda()`: an NVIDIA GPU (GeForce 320M and later) with its
///   HDA function disabled gets it enabled (0x488 bit 25), so the scan
///   finds it as function 1.
///
/// A function reading all ones (gone) is left alone: Linux would write
/// the bits it computed from all ones back. `func` is the function
/// number. Returns whether it wrote.
pub fn header_fixups<C: PciConfig + ?Sized>(cfg: &C, func: u8) -> bool {
    let id = PciId::read_from(cfg);
    // linux: quirk_amd_ide_mode()
    if AMD_IDE_MODE.contains(&id) {
        // `PCI_CLASS_DEVICE` as a byte is the sub-class.
        if cfg.read8(PCI_CLASS_DEVICE) == 0x01 {
            let unlock = cfg.read8(AMD_SATA_CLASS_UNLOCK);
            cfg.write8(AMD_SATA_CLASS_UNLOCK, unlock | 1);
            cfg.write8(PCI_CLASS_PROG, AHCI_PROG_IF);
            cfg.write8(PCI_CLASS_DEVICE, SATA_SUBCLASS);
            cfg.write8(AMD_SATA_CLASS_UNLOCK, unlock);
            return true;
        }
        return false;
    }
    // linux: quirk_jmicron_ata(): "Only poke fn 0".
    if id.vendor == JMICRON && func == 0 {
        let conf1 = cfg.read32(JMICRON_CONF1);
        let conf5 = cfg.read32(JMICRON_CONF5);
        if conf1 == u32::MAX || conf5 == u32::MAX {
            return false;
        }
        if let Some((c1, c5)) = jmicron_conf(id.device, conf1, conf5) {
            cfg.write32(JMICRON_CONF1, c1);
            cfg.write32(JMICRON_CONF5, c5);
            return true;
        }
    }
    // linux: quirk_nvidia_hda(): DECLARE_PCI_FIXUP_CLASS_HEADER(NVIDIA,
    // PCI_ANY_ID, PCI_BASE_CLASS_DISPLAY, 16, ..): the GPU becomes a
    // multi-function device with its HDA controller on function 1.
    if id.vendor == NVIDIA
        && id.device >= NVIDIA_GEFORCE_320M
        && cfg.read8(PCI_CLASS_DEVICE + 1) == PCI_BASE_CLASS_DISPLAY
    {
        let (reg, bit) = NVIDIA_HDA_ENABLE;
        let v = cfg.read32(reg);
        if v != u32::MAX && v & bit == 0 {
            cfg.write32(reg, v | bit);
            return true;
        }
    }
    false
}

/// `PCI_DEVICE_ID_NVIDIA_GEFORCE_320M`: "There was no integrated HDA
/// controller before MCP89".
const NVIDIA_GEFORCE_320M: u16 = 0x08a0;
/// The NVIDIA GPU register whose bit 25 enables the HDA function.
const NVIDIA_HDA_ENABLE: (u16, u32) = (0x488, 1 << 25);
/// `PCI_BASE_CLASS_DISPLAY`.
const PCI_BASE_CLASS_DISPLAY: u8 = 0x03;

/// AMD USB controllers that are DesignWare dual-role, not xHCI hosts
/// (`quirk_amd_dwc_class()`: `PCI_DEVICE_ID_AMD_NL_USB`,
/// `PCI_DEVICE_ID_AMD_VANGOGH_USB`).
const AMD_DWC: [PciId; 2] = [PciId::new(AMD, 0x7912), PciId::new(AMD, 0x163a)];
/// `PCI_CLASS_SERIAL_USB_DEVICE`.
const PCI_CLASS_SERIAL_USB_DEVICE: u32 = 0x0c_03fe;

/// The class the enumerator records for a function whose header says
/// `class`: Linux's software overrides of `dev->class`
/// (`quirk_amd_dwc_class()`: "USB Device (not host controller)", so a
/// DWC3 driver binds it rather than xHCI). Configuration space is not
/// written.
#[must_use]
pub fn class_override(id: PciId, class: u32) -> u32 {
    if AMD_DWC.contains(&id) {
        PCI_CLASS_SERIAL_USB_DEVICE
    } else {
        class
    }
}

/// AMD 780 host bridges whose APC bridge (device 1.0) breaks MSI below
/// it (`quirk_amd_780_apc_msi()`).
const AMD_780_HOST: [u16; 2] = [0x9600, 0x9601];
/// The APC bridge's device id (its vendor id is an OEM's, erratum 18).
const AMD_780_APC: u16 = 0x9602;
/// `PCI_DEVICE_ID_ATI_SBX00_SMBUS`: its revision is the SB700's.
const ATI_SBX00_SMBUS: PciId = PciId::new(ATI, 0x4385);
/// `quirk_msi_intx_disable_ati_bug()`: SB700 SATA/USB functions, buggy
/// before revision A21 (SMBus revision 0x30..0x3a).
const ATI_SB700_INTX_BUG: [u16; 5] = [0x4390, 0x4391, 0x4392, 0x4393, 0x4394];

/// The fixups that reach beyond one function, run once over a scanned
/// `topo` (and again after a rescan; they only add flags):
///
/// * `quirk_disable_all_msi()`: a [`NO_MSI_ALL`](Quirks::NO_MSI_ALL)
///   chipset disables MSI everywhere ([`NO_MSI`](Quirks::NO_MSI) on every
///   function).
/// * `quirk_amd_780_apc_msi()`: an AMD 780 host bridge marks the APC
///   bridge at device 1.0 of its bus [`NO_MSI_BELOW`](Quirks::NO_MSI_BELOW).
/// * `PCI_BUS_FLAGS_NO_MSI` (`quirk_disable_msi()`): every function on a
///   bus below a `NO_MSI_BELOW` bridge gets `NO_MSI`
///   (`pci_msi_supported()` walks every bus up to the root).
/// * `quirk_msi_intx_disable_ati_bug()`: the SB700's SATA and USB
///   functions get [`MSI_INTX_DISABLE_BUG`](Quirks::MSI_INTX_DISABLE_BUG)
///   when the SMBus function's revision is 0x30..0x3a.
pub fn topology_quirks<const N: usize>(topo: &mut Topology<N>) {
    // linux: quirk_amd_780_apc_msi(): the APC bridge at 1.0 beside an AMD
    // 780 host bridge.
    for i in 0..topo.len() {
        let apc = topo.get(i).is_some_and(|f| {
            f.id().device == AMD_780_APC
                && f.bdf.dev == 1
                && f.bdf.func == 0
                && topo
                    .on_bus(f.bdf.bus)
                    .any(|h| h.id().vendor == AMD && AMD_780_HOST.contains(&h.id().device))
        });
        if let Some(f) = topo.get_mut(i).filter(|_| apc) {
            f.quirks = f.quirks.with(Quirks::NO_MSI_BELOW);
        }
    }
    // linux: quirk_disable_all_msi() -> pci_no_msi()
    let all = topo.iter().any(|f| f.quirks.contains(Quirks::NO_MSI_ALL));
    // linux: quirk_msi_intx_disable_ati_bug()
    let sb700_bug = topo
        .find(ATI_SBX00_SMBUS)
        .is_some_and(|f| (0x30..0x3b).contains(&f.header.revision));
    for i in 0..topo.len() {
        // pci_msi_supported(): PCI_BUS_FLAGS_NO_MSI on any bus up to the
        // root, i.e. a NO_MSI_BELOW bridge on the path.
        let (no_msi, intx_bug) = topo.get(i).map_or((false, false), |f| {
            let below = topo
                .iter()
                .filter(|b| b.quirks.contains(Quirks::NO_MSI_BELOW))
                .filter_map(|b| b.bridge)
                .any(|b| (b.buses.secondary..=b.buses.subordinate).contains(&f.bdf.bus));
            let bug =
                sb700_bug && f.id().vendor == ATI && ATI_SB700_INTX_BUG.contains(&f.id().device);
            (all || below, bug)
        });
        if let Some(f) = topo.get_mut(i) {
            if no_msi {
                f.quirks = f.quirks.with(Quirks::NO_MSI);
            }
            if intx_bug {
                f.quirks = f.quirks.with(Quirks::MSI_INTX_DISABLE_BUG);
            }
        }
    }
}

/// The extra requester id a function at `bdf` with `quirks` issues DMA
/// with (`pci_add_dma_alias()` from `quirk_dma_func0_alias()` /
/// `quirk_dma_func1_alias()`): function 0 (or 1) of the same slot, for an
/// IOMMU to map alongside the function's own. `None` when no alias quirk
/// applies or the function is that function itself.
#[must_use]
pub const fn dma_alias(bdf: Bdf, quirks: Quirks) -> Option<Bdf> {
    let Bdf { bus, dev, func } = bdf;
    if quirks.contains(Quirks::DMA_ALIAS_FN0) && func != 0 {
        Some(Bdf::new(bus, dev, 0))
    } else if quirks.contains(Quirks::DMA_ALIAS_FN1) && func != 1 {
        Some(Bdf::new(bus, dev, 1))
    } else {
        None
    }
}

impl crate::topology::Function {
    /// [`dma_alias`] for this function.
    #[must_use]
    pub const fn dma_alias(&self) -> Option<Bdf> {
        dma_alias(self.bdf, self.quirks)
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use hw::ArrayMmio;

    #[test]
    fn table_and_class_quirks() {
        assert_eq!(pci_quirks(PciId::new(0x1022, 0x1487)), Quirks::NO_FLR_RESET);
        assert!(pci_quirks(PciId::new(0x8086, 0x4905)).contains(Quirks::NO_BUS_RESET));
        assert_eq!(pci_quirks(PciId::new(0x1b36, 0x000c)), Quirks::NONE);
        // Ids are unique in the table.
        for (i, (a, _)) in PCI_QUIRKS.iter().enumerate() {
            assert!(PCI_QUIRKS[i + 1..].iter().all(|(b, _)| a != b), "{a:?}");
        }
        let vga = PciKey::new(PciId::new(ATI, 0x6810)).with_class(0x03_0000);
        assert_eq!(quirks_for(vga), Quirks::NO_PM_RESET);
        let c = ArrayMmio::<64>::new();
        PciConfig::write32(&c, 0, 0x29c0_8086);
        PciConfig::write32(&c, 8, 0x0600_0000);
        assert_eq!(function_quirks(&c), Quirks::MMIO_ALWAYS_ON);
        PciConfig::write32(&c, 0, 0x1460_8086);
        PciConfig::write32(&c, 8, 0x0604_0000);
        assert_eq!(function_quirks(&c), Quirks::NONE);
        PciConfig::write16(&c, 0x40, 0x0200);
        assert_eq!(function_quirks(&c), Quirks::IO_WINDOW_1K);
        PciConfig::write32(&c, 0, 0x6810_1002);
        PciConfig::write32(&c, 8, 0x0300_0000);
        assert_eq!(function_quirks(&c), Quirks::NO_PM_RESET);
    }

    #[test]
    fn class_rows_match_vendor_device_and_class() {
        let ide = |v, d| PciKey::new(PciId::new(v, d)).with_class(0x01_018a);
        assert_eq!(quirks_for(ide(VIA, 0x0571)), Quirks::NO_D3);
        assert_eq!(quirks_for(ide(INTEL, 0x7111)), Quirks::NONE);
        // The AHCI functions of the same vendors are fine.
        let ahci = PciKey::new(PciId::new(ATI, 0x4391)).with_class(0x01_0601);
        assert_eq!(quirks_for(ahci), Quirks::NONE);
        let rp = |d| PciKey::new(PciId::new(NVIDIA, d)).with_class(0x06_0400);
        assert_eq!(quirks_for(rp(0x0e1c)), Quirks::NO_MSI);
        assert_eq!(quirks_for(rp(0x0e1e)), Quirks::NONE);
        // Same id, another class: no match.
        let ep = PciKey::new(PciId::new(NVIDIA, 0x0e1c)).with_class(0x03_0000);
        assert_eq!(quirks_for(ep), Quirks::NONE);
    }

    #[test]
    fn revision_keyed_rows() {
        let c = ArrayMmio::<64>::new();
        // QCA E210X before revision 0x18: MSI/INTx bug; from 0x18: fixed.
        PciConfig::write32(&c, 0, 0xe091_1969);
        PciConfig::write32(&c, 8, 0x0200_0017);
        assert_eq!(function_quirks(&c), Quirks::MSI_INTX_DISABLE_BUG);
        PciConfig::write32(&c, 8, 0x0200_0018);
        assert_eq!(function_quirks(&c), Quirks::NONE);
        // NVIDIA 0x2340..0x237f: no bus reset.
        PciConfig::write32(&c, 0, 0x2345_10de);
        assert_eq!(function_quirks(&c), Quirks::NO_BUS_RESET);
        PciConfig::write32(&c, 0, 0x2385_10de);
        assert_eq!(function_quirks(&c), Quirks::NONE);
        // SolidRun SNET revision 1 only.
        PciConfig::write32(&c, 0, 0x1000_d063);
        PciConfig::write32(&c, 8, 0x0200_0001);
        assert_eq!(function_quirks(&c), Quirks::NO_FLR_RESET);
        PciConfig::write32(&c, 8, 0x0200_0002);
        assert_eq!(function_quirks(&c), Quirks::NONE);
    }

    #[test]
    fn jmicron_conf_matches_linux() {
        // Single-function AHCI.
        assert_eq!(
            jmicron_conf(0x2362, u32::MAX >> 8, 0x0100_0000),
            Some((0x0032_ADFD, 0))
        );
        // Dual function, second PATA port redirected.
        assert_eq!(jmicron_conf(0x2366, 0, 0), Some((0x00C2_A1B3, 1 << 24)));
        assert_eq!(jmicron_conf(0x2363, 0x00CF_F302, 0), Some((0x00C2_A1B3, 0)));
        assert_eq!(jmicron_conf(0x2368, 0x0000_0004, 0), Some((0x00C0_0004, 0)));
        assert_eq!(jmicron_conf(0x2392, 0, 0), None);
    }
}
