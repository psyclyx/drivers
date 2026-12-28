//! BAR0 of an ath11k/ath12k PCIe function and the SoC addresses reached
//! through it, with the names of Linux `ath11k/pci.h`, `pcic.h`, `mhi.h`
//! and `hal.h` (and their `ath12k` twins, which keep the same values).
//!
//! The BAR is 2 MiB; the SoC address space behind it is 32 MiB. Offsets
//! below [`WINDOW_START`] (the MHI block, the PCIe glue registers, the
//! shadow registers) are the BAR itself. Everything else is reached
//! through 512 KiB windows: window 1 (`0x80000..0x100000`) is retargeted
//! by writing [`WINDOW_REG_ADDRESS`]; on chips with a static window map
//! (QCN9074, QCN9274) windows 2 and 3 are pinned to the Copy Engine and
//! UMAC blocks once after power-up. [`crate::window`] computes the route.
//!
//! The MHI registers at BAR offset 0 belong to `mhi::regs`; this map names
//! only what ath11k itself touches.

use hw::bitfield;

/// `ATH11K_PCI_WINDOW_START`: first BAR offset that goes through a window.
pub const WINDOW_START: u32 = 0x8_0000;
/// `ATH11K_PCI_WINDOW_RANGE_MASK` (`GENMASK(18, 0)`): offset inside a window.
pub const WINDOW_RANGE_MASK: u32 = 0x7_ffff;
/// `ATH11K_PCI_WINDOW_ENABLE_BIT`.
pub const WINDOW_ENABLE_BIT: u32 = 0x4000_0000;
/// `ATH11K_PCI_ACCESS_ALWAYS_OFF`: offsets at or above this need the
/// device awake (an MHI wake vote) once firmware is up ("for offset beyond
/// BAR + 4K - 32").
pub const ACCESS_ALWAYS_OFF: u32 = 0xfe0;
/// BAR0 length the windows assume (`3 * WINDOW_START + WINDOW_RANGE_MASK`).
pub const BAR_LEN: usize = 0x20_0000;

hw::regs! {
    /// The BAR0 registers ath11k reads and writes directly
    /// (`ath11k/pci.h`, `pcic.h`, `mhi.h`, `hal.h`).
    pub map ATH11K {
        /// `PCIE_TXVECDB`: BHIe TX vector doorbell, cleared before a
        /// reset (`ath11k_mhi_clear_vector()`).
        PCIE_TXVECDB: u32 = 0x360, unordered;
        /// `PCIE_TXVECSTATUS`.
        PCIE_TXVECSTATUS: u32 = 0x368, unordered;
        /// `PCIE_RXVECDB`.
        PCIE_RXVECDB: u32 = 0x394, unordered;
        /// `PCIE_RXVECSTATUS`.
        PCIE_RXVECSTATUS: u32 = 0x39c, unordered;
        /// `TCSR_SOC_HW_VERSION`: major/minor of the SoC.
        TCSR_SOC_HW_VERSION: SocHwVersion = 0x224, unordered;
        /// `PCIE_SHADOW_REG` array: `HAL_SHADOW_REG(x)` at
        /// `hal_shadow_base_addr + 4 * x` (`0x8fc` on every chip that has
        /// them). Writing one moves the head or tail pointer of the ring
        /// it shadows: a doorbell.
        HAL_SHADOW_REG: u32 = 0x8fc, array(36, 4);
        /// `PCIE_SOC_WAKE_PCIE_LOCAL_REG`: `ath11k_pci_force_wake()`.
        PCIE_SOC_WAKE_PCIE_LOCAL_REG: u32 = 0x3004, unordered;
        /// `PCIE_SOC_GLOBAL_RESET`: bit 0 (`PCIE_SOC_GLOBAL_RESET_V`)
        /// holds the SoC in reset.
        PCIE_SOC_GLOBAL_RESET: u32 = 0x3008, unordered;
        /// `ATH11K_PCI_WINDOW_REG_ADDRESS`: which 512 KiB SoC page window
        /// 1 (and, statically, windows 2 and 3) show. Never publishes
        /// memory.
        WINDOW_REG_ADDRESS: WindowReg = 0x310c, unordered;
        /// `WINDOW_REG_ADDRESS_QCC2072` (ath12k QCC2072 moved it).
        WINDOW_REG_ADDRESS_QCC2072: WindowReg = 0x3278, unordered;
        /// `PCIE_SCRATCH_0_SOC_PCIE_REG`.
        PCIE_SCRATCH_0_SOC_PCIE_REG: u32 = 0x4040, unordered;
        /// Window 1: the dynamically selected SoC page.
        WINDOW1: u32 = 0x8_0000, region;
        /// Window 2: the Copy Engine block on static-window chips.
        WINDOW2: u32 = 0x10_0000, region;
        /// Window 3: the UMAC block on static-window chips.
        WINDOW3: u32 = 0x18_0000, region;
    }
}

bitfield! {
    /// `TCSR_SOC_HW_VERSION` (`pci.c`).
    pub struct SocHwVersion(u32) {
        /// `TCSR_SOC_HW_VERSION_MINOR_MASK`.
        MINOR: [0..8],
        /// `TCSR_SOC_HW_VERSION_MAJOR_MASK`.
        MAJOR: [8..12],
    }
}

bitfield! {
    /// The window register: enable bit plus up to three 6-bit SoC page
    /// numbers (window 1 in bits 0..6, the static CE window in 6..12, the
    /// static UMAC window in 12..18).
    pub struct WindowReg(u32) {
        /// Window 1's page (`ATH11K_PCI_WINDOW_VALUE_MASK >> 19`).
        WINDOW1: [0..6],
        /// Window 2's page (static map: the CE block).
        WINDOW2: [6..12],
        /// Window 3's page (static map: the UMAC block).
        WINDOW3: [12..18],
        /// `ATH11K_PCI_WINDOW_ENABLE_BIT`.
        ENABLE: [30],
    }
}

/// SoC addresses (not BAR offsets): every access goes through
/// [`crate::window::Route`].
pub mod soc {
    /// `HAL_SEQ_WCSS_UMAC_OFFSET`.
    pub const HAL_SEQ_WCSS_UMAC_OFFSET: u32 = 0x00a0_0000;
    /// `HAL_SEQ_WCSS_UMAC_REO_REG`.
    pub const HAL_SEQ_WCSS_UMAC_REO_REG: u32 = 0x00a3_8000;
    /// `HAL_SEQ_WCSS_UMAC_TCL_REG`.
    pub const HAL_SEQ_WCSS_UMAC_TCL_REG: u32 = 0x00a4_4000;
    /// `HAL_SEQ_WCSS_UMAC_WBM_REG`.
    pub const HAL_SEQ_WCSS_UMAC_WBM_REG: u32 = 0x00a3_4000;
    /// `HAL_CE_WFSS_CE_REG_BASE`.
    pub const HAL_CE_WFSS_CE_REG_BASE: u32 = 0x01b8_0000;
    /// `HAL_WLAON_REG_BASE`.
    pub const HAL_WLAON_REG_BASE: u32 = 0x01f8_0000;
    /// `PCIE_Q6_COOKIE_ADDR`: what the Q6 left from its last boot.
    pub const PCIE_Q6_COOKIE_ADDR: u32 = 0x01f8_0500;
    /// `PCIE_Q6_COOKIE_DATA`.
    pub const PCIE_Q6_COOKIE_DATA: u32 = 0xc000_0000;
    /// `WLAON_WARM_SW_ENTRY`: the Q6 warm-boot entry, zeroed so it cold
    /// boots.
    pub const WLAON_WARM_SW_ENTRY: u32 = 0x01f8_0504;
    /// `WLAON_SOC_RESET_CAUSE_REG` (read to clear).
    pub const WLAON_SOC_RESET_CAUSE_REG: u32 = 0x01f8_060c;
    /// `WLAON_QFPROM_PWR_CTRL_REG`.
    pub const WLAON_QFPROM_PWR_CTRL_REG: u32 = 0x01f8_031c;
    /// `QFPROM_PWR_CTRL_VDD4BLOW_MASK`.
    pub const QFPROM_PWR_CTRL_VDD4BLOW_MASK: u32 = 0x4;
    /// `PCIE_PCIE_PARF_LTSSM`.
    pub const PCIE_PCIE_PARF_LTSSM: u32 = 0x01e0_81b0;
    /// `PARM_LTSSM_VALUE`.
    pub const PARM_LTSSM_VALUE: u32 = 0x111;
    /// `GCC_GCC_PCIE_HOT_RST`.
    pub const GCC_GCC_PCIE_HOT_RST: u32 = 0x01e4_02bc;
    /// `gcc_gcc_pcie_hot_rst` of `qcc2072_regs`.
    pub const GCC_GCC_PCIE_HOT_RST_QCC2072: u32 = 0x01e6_5304;
    /// `GCC_GCC_PCIE_HOT_RST_VAL`.
    pub const GCC_GCC_PCIE_HOT_RST_VAL: u32 = 0x10;
    /// `PCIE_PCIE_INT_ALL_CLEAR`.
    pub const PCIE_PCIE_INT_ALL_CLEAR: u32 = 0x01e0_8228;
    /// `PCIE_INT_CLEAR_ALL`.
    pub const PCIE_INT_CLEAR_ALL: u32 = 0xffff_ffff;
    /// `PCIE_QSERDES_COM_SYSCLK_EN_SEL_VAL`.
    pub const PCIE_QSERDES_COM_SYSCLK_EN_SEL_VAL: u32 = 0x10;
    /// `PCIE_QSERDES_COM_SYSCLK_EN_SEL_MSK`.
    pub const PCIE_QSERDES_COM_SYSCLK_EN_SEL_MSK: u32 = 0xffff_ffff;
    /// `PCIE_PCS_OSC_DTCT_CONFIG1_VAL`.
    pub const PCIE_PCS_OSC_DTCT_CONFIG1_VAL: u32 = 0x02;
    /// `PCIE_PCS_OSC_DTCT_CONFIG2_VAL`.
    pub const PCIE_PCS_OSC_DTCT_CONFIG2_VAL: u32 = 0x52;
    /// `PCIE_PCS_OSC_DTCT_CONFIG4_VAL`.
    pub const PCIE_PCS_OSC_DTCT_CONFIG4_VAL: u32 = 0xff;
    /// `PCIE_PCS_OSC_DTCT_CONFIG_MSK`.
    pub const PCIE_PCS_OSC_DTCT_CONFIG_MSK: u32 = 0xff;
    /// `TCSR_SOC_HW_SUB_VER`: distinguishes QCA2066/QCA6698AQ from WCN6855
    /// hw2.1.
    pub const TCSR_SOC_HW_SUB_VER: u32 = 0x0191_0010;
    /// `CE_HOST_IE_ADDRESS`: Copy Engine host interrupt enable (pipes 0..).
    pub const CE_HOST_IE_ADDRESS: u32 = 0x00a1_803c;
    /// `CE_HOST_IE_2_ADDRESS`.
    pub const CE_HOST_IE_2_ADDRESS: u32 = 0x00a1_8040;
    /// `CE_HOST_IE_3_SHIFT`.
    pub const CE_HOST_IE_3_SHIFT: u32 = 0xc;
}

/// One SRNG's register block, relative to its group base (`hal.h`; the
/// same offsets on every ath11k and ath12k chip: the `*_OFFSET(ab)` macros
/// subtract equal per-chip bases).
pub mod srng {
    /// Source ring (`HAL_TCL1_RING_*_OFFSET`), group R0.
    pub mod src {
        /// `RING_BASE_LSB`.
        pub const BASE_LSB: u32 = 0x00;
        /// `RING_BASE_MSB`: `RING_BASE_ADDR_MSB` (7..0), `RING_SIZE` (27..8, dwords).
        pub const BASE_MSB: u32 = 0x04;
        /// `RING_ID`: `ENTRY_SIZE` (7..0, dwords).
        pub const ID: u32 = 0x08;
        /// `RING_MISC`.
        pub const MISC: u32 = 0x10;
        /// `RING_TP_ADDR_LSB`: where the device writes its tail pointer.
        pub const TP_ADDR_LSB: u32 = 0x1c;
        /// `RING_TP_ADDR_MSB`.
        pub const TP_ADDR_MSB: u32 = 0x20;
        /// `RING_CONSUMER_INT_SETUP_IX0`.
        pub const CONSR_INT_SETUP_IX0: u32 = 0x30;
        /// `RING_CONSUMER_INT_SETUP_IX1`.
        pub const CONSR_INT_SETUP_IX1: u32 = 0x34;
        /// `RING_MSI1_BASE_LSB`.
        pub const MSI1_BASE_LSB: u32 = 0x48;
        /// `RING_MSI1_BASE_MSB`.
        pub const MSI1_BASE_MSB: u32 = 0x4c;
        /// `RING_MSI1_DATA`.
        pub const MSI1_DATA: u32 = 0x50;
        /// Group R2: `RING_TP` after `RING_HP` (`HAL_TCL1_RING_TP_OFFSET`).
        pub const TP: u32 = 0x04;
    }
    /// Destination ring (`HAL_REO1_RING_*_OFFSET`), group R0.
    pub mod dst {
        /// `RING_BASE_LSB`.
        pub const BASE_LSB: u32 = 0x00;
        /// `RING_BASE_MSB`.
        pub const BASE_MSB: u32 = 0x04;
        /// `RING_ID`: `RING_ID` (15..8), `ENTRY_SIZE` (7..0).
        pub const ID: u32 = 0x08;
        /// `RING_MISC`.
        pub const MISC: u32 = 0x10;
        /// `RING_HP_ADDR_LSB`: where the device writes its head pointer.
        pub const HP_ADDR_LSB: u32 = 0x14;
        /// `RING_HP_ADDR_MSB`.
        pub const HP_ADDR_MSB: u32 = 0x18;
        /// `RING_PRODUCER_INT_SETUP`.
        pub const PRODUCER_INT_SETUP: u32 = 0x24;
        /// `RING_MSI1_BASE_LSB`.
        pub const MSI1_BASE_LSB: u32 = 0x48;
        /// `RING_MSI1_BASE_MSB`.
        pub const MSI1_BASE_MSB: u32 = 0x4c;
        /// `RING_MSI1_DATA`.
        pub const MSI1_DATA: u32 = 0x50;
        /// Group R2: `RING_TP` after `RING_HP` (`HAL_REO1_RING_TP_OFFSET`).
        pub const TP: u32 = 0x04;
    }
    /// `HAL_CE_DST_RING_CTRL`: the CE destination ring's maximum buffer
    /// length (`HAL_CE_DST_R0_DEST_CTRL_MAX_LEN`, 15..0), relative to the
    /// CE's destination block.
    pub const CE_DST_RING_CTRL: u32 = 0xb0;
    /// `HAL_CE_DST_STATUS_RING_BASE_LSB`: the status ring's R0 group
    /// inside the CE destination block.
    pub const CE_DST_STATUS_RING_BASE_LSB: u32 = 0x58;
    /// `HAL_CE_DST_RING_HP`: R2 group of the CE source/destination rings.
    pub const CE_DST_RING_HP: u32 = 0x400;
    /// `HAL_CE_DST_STATUS_RING_HP`.
    pub const CE_DST_STATUS_RING_HP: u32 = 0x408;
    /// `HAL_OFFSET_FROM_HP_TO_TP`.
    pub const HP_TO_TP: u32 = 4;

    /// `RING_MISC` bits (`HAL_TCL1_RING_MISC_*` / `HAL_REO1_RING_MISC_*`).
    pub mod misc {
        /// `MSI_LOOPCNT_DISABLE` (source rings).
        pub const MSI_LOOPCNT_DISABLE: u32 = 1 << 1;
        /// `MSI_SWAP`.
        pub const MSI_SWAP: u32 = 1 << 3;
        /// `HOST_FW_SWAP`.
        pub const HOST_FW_SWAP: u32 = 1 << 4;
        /// `DATA_TLV_SWAP`.
        pub const DATA_TLV_SWAP: u32 = 1 << 5;
        /// `SRNG_ENABLE`.
        pub const SRNG_ENABLE: u32 = 1 << 6;
    }
    /// `RING_MSI1_BASE_MSB_MSI1_ENABLE`.
    pub const MSI1_ENABLE: u32 = 1 << 8;
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn linux_values() {
        assert_eq!(WINDOW_REG_ADDRESS.offset, 0x310c);
        assert_eq!(PCIE_SOC_GLOBAL_RESET.offset, 0x3008);
        assert_eq!(HAL_SHADOW_REG.at(35, 4).offset, 0x8fc + 35 * 4);
        let m = |f: hw::bits::Field<u32>| (((1u64 << f.width) - 1) << f.shift) as u32;
        assert_eq!(m(SocHwVersion::MAJOR), 0xf00);
        assert_eq!(m(SocHwVersion::MINOR), 0xff);
        assert_eq!(m(WindowReg::ENABLE), WINDOW_ENABLE_BIT);
        // ATH11K_PCI_WINDOW_VALUE_MASK is GENMASK(24, 19): six bits.
        assert_eq!(m(WindowReg::WINDOW1), 0x3f);
        assert_eq!(3 * WINDOW_START + WINDOW_RANGE_MASK + 1, BAR_LEN as u32);
    }
}
