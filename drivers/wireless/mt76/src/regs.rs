//! The connac2 client (MT7921/MT7922/MT7920/MT7902) BAR0 register map,
//! with the names of Linux `mt792x_regs.h` and `mt7921/regs.h`, and the
//! chip-space addresses reached through the L1 remap window.
//!
//! BAR0 is a 1 MiB window onto a 32-bit chip address space. Addresses
//! below 1 MiB are BAR offsets already (the WFDMA0 block at `0xd4000`);
//! others go through the per-chip fixed map (`MT_CONN_ON_LPCTL` at chip
//! `0x7c060010` is BAR `0xe0010`) or, for the ranges the fixed map does
//! not cover, the L1 remap window: write the upper half of the chip
//! address into `MT_HIF_REMAP_L1`, read it back, and access
//! `MT_HIF_REMAP_BASE_L1 + (addr & 0xffff)` ([`crate::remap`]). The rows
//! here are BAR offsets after that translation; [`chip`] holds the chip
//! addresses Linux names.
//!
//! The four registers of a ring (`struct mt76_queue_regs`: `desc_base`,
//! `ring_size`, `cpu_idx`, `dma_idx`) repeat every `MT_RING_SIZE` bytes
//! from `MT_TX_RING_BASE` (transmit rings 0..31) and
//! `MT_RX_EVENT_RING_BASE` (receive rings 0..7).

use hw::{Reg, bitfield};

/// `MT_RING_SIZE`: the stride of the per-ring register blocks.
pub const MT_RING_SIZE: usize = 0x10;
/// `MT_WFDMA0_BASE`.
pub const MT_WFDMA0_BASE: usize = 0xd4000;
/// `MT_TX_RING_BASE`: transmit ring 0's register block.
pub const MT_TX_RING_BASE: usize = MT_WFDMA0_BASE + 0x300;
/// `MT_RX_EVENT_RING_BASE`: receive ring 0's register block.
pub const MT_RX_EVENT_RING_BASE: usize = MT_WFDMA0_BASE + 0x500;
/// `MT_RX_DATA_RING_BASE` (`mt7921/regs.h`): receive ring 2.
pub const MT_RX_DATA_RING_BASE: usize = MT_WFDMA0_BASE + 0x520;
/// `MT_HIF_REMAP_BASE_L1` (`mt7921/regs.h`): the L1 window.
pub const MT_HIF_REMAP_BASE_L1: usize = 0x40000;
/// The size of BAR0 (the fixed map's targets all lie below it).
pub const BAR_SIZE: usize = 0x10_0000;

hw::regs! {
    /// BAR0 of an MT7921-family function (`mt792x_regs.h`,
    /// `mt7921/regs.h`). Interrupt masks, acknowledgements, ownership,
    /// remap and power registers never publish memory (`unordered`); the
    /// ring registers and `GLO_CFG`, which hand descriptors to the
    /// engines, do.
    pub map MT76 {
        /// `MT_MCU_WPDMA0(0x120)`, `MT_WFDMA_DUMMY_CR` (chip `0x54000120`):
        /// `MT_WFDMA_NEED_REINIT` survives only while the WFDMA keeps its
        /// configuration.
        MT_WFDMA_DUMMY_CR: u32 = 0x2120, unordered;
        /// `MT_PCIE_MAC_INT_ENABLE`: the PCIe MAC's interrupt gate.
        MT_PCIE_MAC_INT_ENABLE: u32 = 0x10188, unordered;
        /// `MT_PCIE_MAC_PM` (`MT_PCIE_MAC_PM_L0S_DIS`).
        MT_PCIE_MAC_PM: u32 = 0x10194, unordered;
        /// The L1 remap window (`MT_HIF_REMAP_BASE_L1`): 64 KiB of the chip
        /// address space selected by `MT_HIF_REMAP_L1`.
        MT_HIF_REMAP_WINDOW_L1: u32 = 0x40000, region, unordered;
        /// `MT_WFDMA0_RST`.
        MT_WFDMA0_RST: WfdmaRst = 0xd4100;
        /// `MT_WFDMA0_BUSY_ENA`.
        MT_WFDMA0_BUSY_ENA: u32 = 0xd413c, unordered;
        /// `MT_MCU_CMD`: the MCU's software interrupt causes (write one to
        /// acknowledge).
        MT_MCU_CMD: McuCmd = 0xd41f0, unordered;
        /// `MT_MCU2HOST_SW_INT_ENA`.
        MT_MCU2HOST_SW_INT_ENA: McuCmd = 0xd41f4, unordered;
        /// `MT_WFDMA0_HOST_INT_STA` (write one to acknowledge).
        MT_WFDMA0_HOST_INT_STA: u32 = 0xd4200, unordered;
        /// `MT_WFDMA0_HOST_INT_ENA`.
        MT_WFDMA0_HOST_INT_ENA: u32 = 0xd4204, unordered;
        /// `MT_WFDMA0_GLO_CFG`.
        MT_WFDMA0_GLO_CFG: GloCfg = 0xd4208;
        /// `MT_WFDMA0_RST_DTX_PTR`: write ones to zero the transmit rings'
        /// DMA indices.
        MT_WFDMA0_RST_DTX_PTR: u32 = 0xd420c;
        /// `MT_WFDMA0_RST_DRX_PTR`.
        MT_WFDMA0_RST_DRX_PTR: u32 = 0xd4280;
        /// `MT_WFDMA0_GLO_CFG_EXT0`.
        MT_WFDMA0_GLO_CFG_EXT0: u32 = 0xd42b0, unordered;
        /// `MT_WFDMA0_PRI_DLY_INT_CFG0`.
        MT_WFDMA0_PRI_DLY_INT_CFG0: u32 = 0xd42f0, unordered;
        /// `desc_base` of transmit ring `n` (`MT_TX_RING_BASE + n * MT_RING_SIZE`).
        MT_TX_RING_DESC_BASE: u32 = 0xd4300, array(32, 0x10);
        /// `ring_size` of transmit ring `n`.
        MT_TX_RING_SIZE: u32 = 0xd4304, array(32, 0x10);
        /// `cpu_idx` of transmit ring `n`: the host's producer index, the
        /// doorbell.
        MT_TX_RING_CPU_IDX: u32 = 0xd4308, array(32, 0x10);
        /// `dma_idx` of transmit ring `n`: the engine's consumer index.
        MT_TX_RING_DMA_IDX: u32 = 0xd430c, array(32, 0x10);
        /// `desc_base` of receive ring `n` (`MT_RX_EVENT_RING_BASE + n * MT_RING_SIZE`).
        MT_RX_RING_DESC_BASE: u32 = 0xd4500, array(8, 0x10);
        /// `ring_size` of receive ring `n`.
        MT_RX_RING_SIZE: u32 = 0xd4504, array(8, 0x10);
        /// `cpu_idx` of receive ring `n`: one past the last buffer offered.
        MT_RX_RING_CPU_IDX: u32 = 0xd4508, array(8, 0x10);
        /// `dma_idx` of receive ring `n`: the next descriptor the engine fills.
        MT_RX_RING_DMA_IDX: u32 = 0xd450c, array(8, 0x10);
        /// `MT_WFDMA0_TX_RING<n>_EXT_CTRL`: transmit prefetch.
        MT_WFDMA0_TX_RING_EXT_CTRL: u32 = 0xd4600, array(32, 4), unordered;
        /// `MT_WFDMA0_RX_RING<n>_EXT_CTRL`: receive prefetch.
        MT_WFDMA0_RX_RING_EXT_CTRL: u32 = 0xd4680, array(8, 4), unordered;
        /// `MT_DMASHDL_SW_CONTROL` (chip `0x7c026004`).
        MT_DMASHDL_SW_CONTROL: u32 = 0xd6004, unordered;
        /// `MT_CONN_ON_LPCTL` (chip `0x7c060010`): host/firmware ownership.
        MT_CONN_ON_LPCTL: Lpctl = 0xe0010, unordered;
        /// `MT_CONN_ON_MISC` (chip `0x7c0600f0`): the firmware state.
        MT_CONN_ON_MISC: ConnOnMisc = 0xe00f0, unordered;
        /// `MT_HIF_REMAP_L1` (`MT_INFRA(0x24c)`): the L1 window's chip base.
        MT_HIF_REMAP_L1: u32 = 0xfe24c, unordered;
    }
}

/// The four registers of transmit ring `n`.
#[must_use]
pub const fn tx_ring(n: u8) -> RingRegs {
    RingRegs::at(MT_TX_RING_BASE + n as usize * MT_RING_SIZE)
}

/// The four registers of receive ring `n`.
#[must_use]
pub const fn rx_ring(n: u8) -> RingRegs {
    RingRegs::at(MT_RX_EVENT_RING_BASE + n as usize * MT_RING_SIZE)
}

/// `struct mt76_queue_regs`: one ring's register block.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct RingRegs {
    /// `desc_base`: the bus address of descriptor 0 (32 bits).
    pub desc_base: Reg<u32>,
    /// `ring_size`: the number of descriptors.
    pub ring_size: Reg<u32>,
    /// `cpu_idx`: the host's index.
    pub cpu_idx: Reg<u32>,
    /// `dma_idx`: the engine's index.
    pub dma_idx: Reg<u32>,
}

impl RingRegs {
    /// The block at BAR offset `base`.
    #[must_use]
    pub const fn at(base: usize) -> Self {
        Self {
            desc_base: Reg::new(base),
            ring_size: Reg::new(base + 4),
            cpu_idx: Reg::new(base + 8),
            dma_idx: Reg::new(base + 12),
        }
    }
    /// The block's BAR offset.
    #[must_use]
    pub const fn base(&self) -> usize {
        self.desc_base.offset
    }
}

bitfield! {
    /// `MT_WFDMA0_GLO_CFG`.
    pub struct GloCfg(u32) {
        /// `MT_WFDMA0_GLO_CFG_TX_DMA_EN`.
        TX_DMA_EN: [0],
        /// `MT_WFDMA0_GLO_CFG_TX_DMA_BUSY`.
        TX_DMA_BUSY: [1],
        /// `MT_WFDMA0_GLO_CFG_RX_DMA_EN`.
        RX_DMA_EN: [2],
        /// `MT_WFDMA0_GLO_CFG_RX_DMA_BUSY`.
        RX_DMA_BUSY: [3],
        /// `MT_WFDMA0_GLO_CFG_DMA_SIZE`.
        DMA_SIZE: [4..6],
        /// `MT_WFDMA0_GLO_CFG_TX_WB_DDONE`: write `DMA_DONE` back on transmit.
        TX_WB_DDONE: [6],
        /// `MT_WFDMA0_GLO_CFG_FW_DWLD_BYPASS_DMASHDL`.
        FW_DWLD_BYPASS_DMASHDL: [9],
        /// `MT_WFDMA0_GLO_CFG_FIFO_DIS_CHECK`.
        FIFO_DIS_CHECK: [11],
        /// `MT_WFDMA0_GLO_CFG_FIFO_LITTLE_ENDIAN`.
        FIFO_LITTLE_ENDIAN: [12],
        /// `MT_WFDMA0_GLO_CFG_RX_WB_DDONE`.
        RX_WB_DDONE: [13],
        /// `MT_WFDMA0_GLO_CFG_CSR_DISP_BASE_PTR_CHAIN_EN`.
        CSR_DISP_BASE_PTR_CHAIN_EN: [15],
        /// `MT_WFDMA0_GLO_CFG_CSR_LBK_RX_Q_SEL_EN`.
        CSR_LBK_RX_Q_SEL_EN: [20],
        /// `MT_WFDMA0_GLO_CFG_OMIT_RX_INFO_PFET2`.
        OMIT_RX_INFO_PFET2: [21],
        /// `MT_WFDMA0_GLO_CFG_ADDR_EXT_EN`.
        ADDR_EXT_EN: [26],
        /// `MT_WFDMA0_GLO_CFG_OMIT_RX_INFO`.
        OMIT_RX_INFO: [27],
        /// `MT_WFDMA0_GLO_CFG_OMIT_TX_INFO`.
        OMIT_TX_INFO: [28],
        /// `MT_WFDMA0_GLO_CFG_CLK_GAT_DIS`.
        CLK_GAT_DIS: [30],
    }
}

impl GloCfg {
    /// `mt792x_dma_enable()`'s first set (everything but the two enables),
    /// with `DMA_SIZE` 3.
    pub const ENABLE_CONFIG: Self = Self(
        (1 << 6)
            | (1 << 12)
            | (1 << 30)
            | (1 << 28)
            | (3 << 4)
            | (1 << 11)
            | (1 << 13)
            | (1 << 15)
            | (1 << 21),
    );
    /// The two engine enables.
    pub const ENABLES: Self = Self((1 << 0) | (1 << 2));
    /// What `mt792x_dma_disable()` clears.
    pub const DISABLE_CLEAR: Self =
        Self((1 << 0) | (1 << 2) | (1 << 15) | (1 << 28) | (1 << 27) | (1 << 21));
    /// The two busy bits.
    pub const BUSY: Self = Self((1 << 1) | (1 << 3));
}

bitfield! {
    /// `MT_WFDMA0_RST`.
    pub struct WfdmaRst(u32) {
        /// `MT_WFDMA0_RST_LOGIC_RST`.
        LOGIC_RST: [4],
        /// `MT_WFDMA0_RST_DMASHDL_ALL_RST`.
        DMASHDL_ALL_RST: [5],
    }
}

bitfield! {
    /// `MT_MCU_CMD` / `MT_MCU2HOST_SW_INT_ENA`: the MCU-to-host software
    /// interrupt causes (`mt792x_regs.h`; the watchdog bits are
    /// `mt7915/regs.h`'s).
    pub struct McuCmd(u32) {
        /// `MT_MCU_CMD_WAKE_RX_PCIE`: the firmware woke the receive path.
        WAKE_RX_PCIE: [0],
        /// `MT_MCU_CMD_STOP_DMA_FW_RELOAD`.
        STOP_DMA_FW_RELOAD: [1],
        /// `MT_MCU_CMD_STOP_DMA`: SER: stop the DMA.
        STOP_DMA: [2],
        /// `MT_MCU_CMD_RESET_DONE`: SER: the firmware finished its reset.
        RESET_DONE: [3],
        /// `MT_MCU_CMD_RECOVERY_DONE`: SER: recovery finished.
        RECOVERY_DONE: [4],
        /// `MT_MCU_CMD_NORMAL_STATE`: SER: back to normal.
        NORMAL_STATE: [5],
        /// `MT_MCU_CMD_WM_WDT`: the WM firmware's watchdog fired.
        WM_WDT: [30],
        /// `MT_MCU_CMD_WA_WDT`: the WA firmware's watchdog fired.
        WA_WDT: [31],
    }
}

/// `MT_MCU_CMD_ERROR_MASK`.
pub const MT_MCU_CMD_ERROR_MASK: u32 = 0b11_1110;
/// `MT_MCU_CMD_WDT_MASK`.
pub const MT_MCU_CMD_WDT_MASK: u32 = 0b11 << 30;

bitfield! {
    /// `MT_CONN_ON_LPCTL`.
    pub struct Lpctl(u32) {
        /// `PCIE_LPCR_HOST_SET_OWN`: give ownership to the firmware.
        HOST_SET_OWN: [0],
        /// `PCIE_LPCR_HOST_CLR_OWN`: take ownership for the driver.
        HOST_CLR_OWN: [1],
        /// `PCIE_LPCR_HOST_OWN_SYNC`: the firmware owns the device.
        HOST_OWN_SYNC: [2],
    }
}

bitfield! {
    /// `MT_CONN_ON_MISC` (and `MT_TOP_MISC`).
    pub struct ConnOnMisc(u32) {
        /// `MT_TOP_MISC_FW_STATE` (bits 2:0); bit 0 `MT_TOP_MISC2_FW_PWR_ON`,
        /// bits 1:0 both set `MT_TOP_MISC2_FW_N9_RDY`.
        FW_STATE: [0..3],
    }
}

/// `MT_TOP_MISC2_FW_PWR_ON` as a `FW_STATE` value.
pub const MT_TOP_MISC2_FW_PWR_ON: u32 = 1;
/// `MT_TOP_MISC2_FW_N9_RDY`: `GENMASK(1, 0)`.
pub const MT_TOP_MISC2_FW_N9_RDY: u32 = 0b11;
/// `MT_PCIE_MAC_PM_L0S_DIS`.
pub const MT_PCIE_MAC_PM_L0S_DIS: u32 = 1 << 8;
/// `MT_WFDMA_NEED_REINIT`.
pub const MT_WFDMA_NEED_REINIT: u32 = 1 << 1;
/// `MT_DMASHDL_DMASHDL_BYPASS`.
pub const MT_DMASHDL_DMASHDL_BYPASS: u32 = 1 << 28;
/// `MT_WFDMA0_GLO_CFG_EXT0_CSR_TX_DMASHDL_EN`.
pub const MT_WFDMA0_GLO_CFG_EXT0_CSR_TX_DMASHDL_EN: u32 = 1 << 6;
/// `PREFETCH(base, depth)` (`mt792x_dma.c`).
#[must_use]
pub const fn prefetch(base: u32, depth: u32) -> u32 {
    (base << 16) | depth
}

/// `MT_WFDMA0_HOST_INT_ENA`/`_STA` bits (`mt792x_regs.h`,
/// `mt7921/regs.h`).
pub mod int {
    /// `HOST_RX_DONE_INT_ENA0`: receive ring 0 (MCU events before the
    /// firmware runs).
    pub const RX_DONE_0: u32 = 1 << 0;
    /// `HOST_RX_DONE_INT_ENA1`.
    pub const RX_DONE_1: u32 = 1 << 1;
    /// `HOST_RX_DONE_INT_ENA2`: receive ring 2 (data).
    pub const RX_DONE_2: u32 = 1 << 2;
    /// `HOST_RX_DONE_INT_ENA3`.
    pub const RX_DONE_3: u32 = 1 << 3;
    /// `HOST_RX_DONE_INT_ENA4`: receive ring 4 (MCU events after the
    /// firmware runs).
    pub const RX_DONE_4: u32 = 1 << 22;
    /// `HOST_RX_DONE_INT_ENA5`.
    pub const RX_DONE_5: u32 = 1 << 23;
    /// `HOST_TX_DONE_INT_ENA0` .. `ENA14`: transmit rings 0..14 (bits 4..18).
    pub const fn tx_done(ring: u8) -> u32 {
        match ring {
            0..=14 => 1 << (4 + ring),
            16 => 1 << 26,
            17 => 1 << 27,
            18 => 1 << 30,
            _ => 0,
        }
    }
    /// `HOST_TX_DONE_INT_ENA16`: the firmware download ring.
    pub const TX_DONE_16: u32 = 1 << 26;
    /// `HOST_TX_DONE_INT_ENA17`: the MCU (WM) command ring.
    pub const TX_DONE_17: u32 = 1 << 27;
    /// `MCU2HOST_SW_INT_ENA` (`MT_INT_MCU_CMD`): see `MT_MCU_CMD`.
    pub const MCU_CMD: u32 = 1 << 29;
}

/// Chip-space addresses Linux names, reached through [`crate::remap`].
pub mod chip {
    /// `MT_HW_BOUND`: bit 7 marks an MT7920 behind an MT7961 id.
    pub const MT_HW_BOUND: u32 = 0x7001_0020;
    /// `MT_HW_CHIPID`.
    pub const MT_HW_CHIPID: u32 = 0x7001_0200;
    /// `MT_HW_REV`.
    pub const MT_HW_REV: u32 = 0x7001_0204;
    /// `MT_WFSYS_SW_RST_B` on connac2 chips (`mt792x_wfsys_reset_default()`).
    pub const MT_WFSYS_SW_RST_B: u32 = 0x1800_0140;
    /// The same register on other chips.
    pub const MT_WFSYS_SW_RST_B_CONNAC3: u32 = 0x7c00_0140;
    /// `MT_TOP_LPCR_HOST_BAND0` (`MT_TOP(0x10)`).
    pub const MT_TOP_LPCR_HOST_BAND0: u32 = 0x1806_0010;
    /// `MT_TOP_MISC` (`MT_TOP(0xf0)`): `MT_TOP_MISC_FW_STATE`.
    pub const MT_TOP_MISC: u32 = 0x1806_00f0;
    /// `MT_CONN_ON_LPCTL`.
    pub const MT_CONN_ON_LPCTL: u32 = 0x7c06_0010;
    /// `MT_CONN_ON_MISC`.
    pub const MT_CONN_ON_MISC: u32 = 0x7c06_00f0;
    /// `MT_WFDMA_DUMMY_CR`.
    pub const MT_WFDMA_DUMMY_CR: u32 = 0x5400_0120;
    /// `MT_DMASHDL_SW_CONTROL`.
    pub const MT_DMASHDL_SW_CONTROL: u32 = 0x7c02_6004;
}

hw::bitfield! {
    /// `MT_WFSYS_SW_RST_B` (chip space).
    pub struct WfsysRst(u32) {
        /// `WFSYS_SW_RST_B`: low holds the WiFi subsystem in reset.
        SW_RST_B: [0],
        /// `WFSYS_SW_INIT_DONE`.
        SW_INIT_DONE: [4],
    }
}

hw::bitfield! {
    /// `MT_TOP_LPCR_HOST_BAND0` (chip space).
    pub struct TopLpcr(u32) {
        /// `MT_TOP_LPCR_HOST_FW_OWN`: the firmware owns the band.
        FW_OWN: [0],
        /// `MT_TOP_LPCR_HOST_DRV_OWN`: request driver ownership.
        DRV_OWN: [1],
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::remap::{MT7921_FIXED_MAP, translate};

    /// The BAR rows that stand for chip addresses are the fixed map's
    /// translation of them.
    #[test]
    fn fixed_rows_are_the_translation_of_their_chip_addresses() {
        for (chip_addr, reg) in [
            (chip::MT_CONN_ON_LPCTL, MT_CONN_ON_LPCTL.offset),
            (chip::MT_CONN_ON_MISC, MT_CONN_ON_MISC.offset),
            (chip::MT_WFDMA_DUMMY_CR, MT_WFDMA_DUMMY_CR.offset),
            (chip::MT_DMASHDL_SW_CONTROL, MT_DMASHDL_SW_CONTROL.offset),
        ] {
            assert_eq!(
                translate(&MT7921_FIXED_MAP, chip_addr),
                Some(reg as u32),
                "{chip_addr:#x}"
            );
        }
    }

    #[test]
    fn ring_blocks() {
        assert_eq!(tx_ring(17).base(), 0xd4410);
        assert_eq!(
            tx_ring(17).cpu_idx.offset,
            MT_TX_RING_CPU_IDX.at(17, MT_RING_SIZE).offset
        );
        assert_eq!(rx_ring(2).base(), MT_RX_DATA_RING_BASE);
        assert_eq!(rx_ring(4).base(), MT_WFDMA0_BASE + 0x540);
        assert_eq!(int::tx_done(17), int::TX_DONE_17);
        assert_eq!(int::tx_done(16), int::TX_DONE_16);
    }

    #[test]
    fn glo_cfg_sets_match_linux() {
        let set = GloCfg::ENABLE_CONFIG;
        for f in [
            GloCfg::TX_WB_DDONE,
            GloCfg::FIFO_LITTLE_ENDIAN,
            GloCfg::CLK_GAT_DIS,
            GloCfg::OMIT_TX_INFO,
            GloCfg::FIFO_DIS_CHECK,
            GloCfg::RX_WB_DDONE,
            GloCfg::CSR_DISP_BASE_PTR_CHAIN_EN,
            GloCfg::OMIT_RX_INFO_PFET2,
        ] {
            assert!(set.is_set(f));
        }
        assert_eq!(set.get(GloCfg::DMA_SIZE), 3);
        assert!(!set.is_set(GloCfg::TX_DMA_EN) && !set.is_set(GloCfg::RX_DMA_EN));
        assert_eq!(GloCfg::BUSY.0, 0b1010);
        assert_eq!(MT_MCU_CMD_ERROR_MASK, 0x3e);
    }
}
