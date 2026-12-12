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
        /// `MT_WFDMA0_WPDMA_PAUSE_RXQ_TH10` .. `TH76`: the receive queues' pause
        /// thresholds (MT7928).
        MT_WFDMA0_WPDMA_PAUSE_RXQ_TH: u32 = 0xd4260, array(4, 4), unordered;
        /// `MT_WFDMA0_GLO_CFG_EXT0`.
        MT_WFDMA0_GLO_CFG_EXT0: u32 = 0xd42b0, unordered;
        /// `MT_WFDMA0_GLO_CFG_EXT1` (MT7927's `mt7927_wfdma_setup()`).
        MT_WFDMA0_GLO_CFG_EXT1: u32 = 0xd42b4, unordered;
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
        /// `MT_DMASHDL_LITE` (MT7928, chip `0x20026200`): the light transmit
        /// scheduler's control, page sizes, groups, queue mapping and quotas.
        MT_DMASHDL_LITE: u32 = 0xd6200, array(128, 4), unordered;
        /// `MT_WFDMA_PREFETCH_CTRL` (`MT_WFDMA_EXT_CSR(0x30)`, MT7927).
        MT_WFDMA_PREFETCH_CTRL: u32 = 0xd7030, unordered;
        /// `MT_WFDMA_PREFETCH_CFG0` .. `CFG3` (MT7927).
        MT_WFDMA_PREFETCH_CFG: u32 = 0xd70f0, array(4, 4), unordered;
        /// `MT7927_ROMCODE_INDEX`: the ROM's progress after a subsystem reset.
        MT7927_ROMCODE_INDEX: u32 = 0xc1604, unordered;
        /// `MT7927_CBINFRA_MCU_OWN_SET`.
        MT7927_CBINFRA_MCU_OWN_SET: u32 = 0x001f_5034, unordered;
        /// `MT7927_CBINFRA_RGU_WF_RST`: the combo chip's WiFi subsystem reset.
        MT7927_CBINFRA_RGU_WF_RST: u32 = 0x001f_8600, unordered;
        /// `MT7927_PCIE2AP_REMAP_WF_0_54`: the window the semaphore status is
        /// read through.
        MT7927_PCIE2AP_REMAP_WF_0_54: u32 = 0x21008, unordered;
        /// MT7928 `MT_PCIE_MAC_INT_ENABLE` (chip `0x74040188`).
        MT7928_PCIE_MAC_INT_ENABLE: u32 = 0x001d_0188, unordered;
        /// MT7928 `MT_PCIE_MAC_PM` (chip `0x74040194`).
        MT7928_PCIE_MAC_PM: u32 = 0x001d_0194, unordered;
        /// `MT_CONN_ON_LPCTL` (chip `0x7c060010`): host/firmware ownership.
        MT_CONN_ON_LPCTL: Lpctl = 0xe0010, unordered;
        /// `MT_CONN_ON_MISC` (chip `0x7c0600f0`): the firmware state.
        MT_CONN_ON_MISC: ConnOnMisc = 0xe00f0, unordered;
        /// `MT_HIF_REMAP_L1` (`MT_INFRA(0x24c)`): the L1 window's chip base.
        MT_HIF_REMAP_L1: u32 = 0xfe24c, unordered;
        /// `MT_WFDMA0_INT_RX_PRI` (MT7925: `mt7925_wfdma_setup()`).
        MT_WFDMA0_INT_RX_PRI: u32 = 0xd4298, unordered;
        /// `MT_WFDMA0_INT_TX_PRI` (MT7925).
        MT_WFDMA0_INT_TX_PRI: u32 = 0xd429c, unordered;
        /// MT7925 `MT_HIF_REMAP_L2`: the chip address the L2 path reaches.
        MT7925_HIF_REMAP_L2: u32 = 0x120, unordered;
        /// MT7925 `MT_HIF_REMAP_L1` (bits 31:16 select the window).
        MT7925_HIF_REMAP_L1: u32 = 0x0015_5024, unordered;
        /// MT7925 `MT_HIF_REMAP_BASE_L1`: its 64 KiB L1 window.
        MT7925_HIF_REMAP_WINDOW_L1: u32 = 0x0013_0000, region, unordered;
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
        /// `MT_TOP_LPCR_HOST_FW_OWN_STAT` (MT7915): the firmware still owns
        /// the band.
        FW_OWN_STAT: [2],
    }
}

/// MT7915-family chip-space addresses (`mt7915/regs.h`).
pub mod ap_chip {
    /// `MT_TOP_PWR_CTRL` (`MT_TOP_RGU_BASE`): MT7915's subsystem power and
    /// reset.
    pub const MT_TOP_PWR_CTRL: u32 = 0x1800_0000;
    /// `MT_TOP_LPCR_HOST_BAND(band)`.
    #[must_use]
    pub const fn top_lpcr_host_band(band: u8) -> u32 {
        0x1806_0010 + band as u32 * 0x10
    }
    /// `MT_TOP_LPCR_HOST_BAND_IRQ_STAT(band)`.
    #[must_use]
    pub const fn top_lpcr_host_band_irq_stat(band: u8) -> u32 {
        0x1806_0014 + band as u32 * 0x10
    }
    /// `MT_TOP_LPCR_HOST_BAND_STAT`.
    pub const MT_TOP_LPCR_HOST_BAND_STAT: u32 = 1 << 0;
    /// `MT_WF_SUBSYS_RST` (MT7916's subsystem reset).
    pub const MT_WF_SUBSYS_RST: u32 = 0x7000_2600;
    /// `MT_WFDMA_HOST_CONFIG` (`MT_WFDMA_EXT_CSR_PHYS(0x30)`).
    pub const MT_WFDMA_HOST_CONFIG: u32 = 0x1802_7030;
    /// `MT_WFDMA_HOST_CONFIG_PDMA_BAND`: band 1 on the second PCIe function.
    pub const MT_WFDMA_HOST_CONFIG_PDMA_BAND: u32 = 1 << 0;
    /// `MT_WFDMA_HOST_CONFIG_WED`.
    pub const MT_WFDMA_HOST_CONFIG_WED: u32 = 1 << 1;
    /// `MT_WFDMA_EXT_CSR_HIF_MISC` (`MT_WFDMA_EXT_CSR_PHYS(0x44)`).
    pub const MT_WFDMA_EXT_CSR_HIF_MISC: u32 = 0x1802_7044;
    /// `MT_WFDMA_EXT_CSR_HIF_MISC_BUSY`.
    pub const MT_WFDMA_EXT_CSR_HIF_MISC_BUSY: u32 = 1 << 0;
    /// `MT_PCIE_MAC_INT_ENABLE` (`MT_PCIE_MAC(0x188)`).
    pub const MT_PCIE_MAC_INT_ENABLE: u32 = 0x7403_0188;
    /// `MT_PCIE1_MAC_INT_ENABLE` (MT7915).
    pub const MT_PCIE1_MAC_INT_ENABLE: u32 = 0x7402_0188;
    /// `MT_PCIE1_MAC_INT_ENABLE_MT7916`.
    pub const MT_PCIE1_MAC_INT_ENABLE_MT7916: u32 = 0x7409_0188;
    /// `MT_SWDEF_MODE` on MT7915 (`SWDEF_BASE_ADDR` 0x41f200 + 0x3c).
    pub const MT7915_SWDEF_MODE: u32 = 0x0041_f23c;
    /// `MT_SWDEF_MODE` on MT7916 (0x411400 + 0x3c).
    pub const MT7916_SWDEF_MODE: u32 = 0x0041_143c;
    /// `MT_SWDEF_NORMAL_MODE`.
    pub const MT_SWDEF_NORMAL_MODE: u32 = 0;
    /// `MT_HW_BOUND`: bit 5 is DBDC on MT7915 (`mt7915_band_config()`).
    pub const MT_HW_BOUND_DBDC: u32 = 1 << 5;
    /// `MT_MCU_DUMMY_RANDOM` (`mt7915_wfsys_reset()`).
    pub const MT_MCU_DUMMY_RANDOM: u32 = 0xffff;
    /// `MT_MCU_DUMMY_DEFAULT`: the ROM writes it back after a reset.
    pub const MT_MCU_DUMMY_DEFAULT: u32 = 0xffff_0000;
}

/// Connac3 (MT7925) chip-space addresses (`mt792x_regs.h`).
pub mod connac3_chip {
    /// `MT_HW_EMI_CTL`.
    pub const MT_HW_EMI_CTL: u32 = 0x1801_1100;
    /// `MT_HW_EMI_CTL_SLPPROT_EN`.
    pub const MT_HW_EMI_CTL_SLPPROT_EN: u32 = 1 << 1;
    /// `MT_UWFDMA0_GLO_CFG_EXT1`.
    pub const MT_UWFDMA0_GLO_CFG_EXT1: u32 = 0x7c02_42b4;
    /// MT7928 `MT_PCIE_MAC_INT_ENABLE` (`MT7928_PCIE_MAC(0x188)`).
    pub const MT7928_PCIE_MAC_INT_ENABLE: u32 = 0x7404_0188;
    /// MT7928 `MT_PCIE_MAC_PM`.
    pub const MT7928_PCIE_MAC_PM: u32 = 0x7404_0194;
    /// `MT_DMASHDL_LITE_BASE` (MT7928).
    pub const MT_DMASHDL_LITE_BASE: u32 = 0x2002_6200;
}

/// MT7927's combo-chip registers (`mt792x_regs.h`, BAR offsets: an
/// MT7925-family BAR decodes 2 MiB directly).
pub mod mt7927 {
    /// `MT7927_CBINFRA_RGU_WF_RST_WF_SUBSYS`.
    pub const CBINFRA_RGU_WF_RST_WF_SUBSYS: u32 = 1 << 4;
    /// `MT7927_MCU_IDLE_VALUE`: `MT7927_ROMCODE_INDEX` once the ROM idles.
    pub const MCU_IDLE_VALUE: u32 = 0x1d1e;
    /// `MT7927_PCIE2AP_REMAP_WF_0_54_MASK`.
    pub const PCIE2AP_REMAP_WF_0_54_MASK: u32 = 0xffff;
    /// `MT7927_PCIE2AP_REMAP_WF_0_54_VAL`.
    pub const PCIE2AP_REMAP_WF_0_54_VAL: u32 = 0x1807;
    /// `MT7927_SEMA_OWN_STA`: read through the remap before the reset.
    pub const SEMA_OWN_STA: usize = 0x40000;
    /// `MT7927_SEMA_OWN_STA_REP`: read through the remap after it.
    pub const SEMA_OWN_STA_REP: usize = 0x40400;
}

/// MT7928's `MT_WFDMA0_GLO_CFG_EXT0` and `GLO_CFG` values
/// (`mt792x_dma_enable()`'s `is_mt7928()` branch).
pub mod mt7928 {
    use super::GloCfg;

    /// `MT_WFDMA0_GLO_CFG`, written whole: `DMA_SIZE` 1, `ADDR_EXT_EN`,
    /// `CSR_LBK_RX_Q_SEL_EN`, no `OMIT_RX_INFO_PFET2`.
    pub const GLO_CFG: GloCfg = GloCfg(
        (1 << 6)
            | (1 << 12)
            | (1 << 30)
            | (1 << 28)
            | (1 << 4)
            | (1 << 11)
            | (1 << 13)
            | (1 << 15)
            | (1 << 26)
            | (1 << 20),
    );
    /// `MT_WFDMA0_GLO_CFG_EXT0`: `MEM_ARB_LOCK_EN`, `TX_DMASHDL_LITE_EN`,
    /// `RX_WB_KEEP_RSVD`, `BID_CHECK_BYPASS_EN`, `RX_INFO_WB_EN`,
    /// `AXI_AWUSER_LOCK_EN`, `MAX_PREFETCH_CNT` 3, `MEM_BST_SIZE` 3,
    /// `AXI_AW_OUTSTANDING_NUM` 8.
    pub const GLO_CFG_EXT0: u32 = (1 << 4)
        | (1 << 7)
        | (1 << 10)
        | (1 << 22)
        | (1 << 23)
        | (1 << 29)
        | 3
        | (3 << 2)
        | (8 << 24);
    /// `MT_WFDMA0_GLO_CFG_EXT0_CSR_TX_DMASHDL_LITE_EN`.
    pub const TX_DMASHDL_LITE_EN: u32 = 1 << 7;
    /// `MT_WFDMA0_WPDMA_PAUSE_RXQ_THxx`: low and high thresholds 2.
    pub const RXQ_TH: u32 = 2 | (2 << 16);
    /// `mt7928_dma_shdl_lite_init()`'s `q2group[]`.
    pub const Q2GROUP: [u32; 8] = [
        0x0400_0000,
        0x0401_0101,
        0x0402_0202,
        0x0403_0303,
        0x0000_0005,
        0x0000_0005,
        0x0000_0000,
        0x0000_0005,
    ];
    /// `DMASHDL_LITE_GROUP_NUM`.
    pub const GROUP_NUM: usize = 64;
    /// The quota of group `g`: groups 0..=5 `max 0x3f0, min 0x10`, group 15
    /// `max 0x30`, the rest 0.
    #[must_use]
    pub const fn group_quota(g: usize) -> u32 {
        match g {
            0..=5 => (0x3f0 << 16) | 0x10,
            15 => 0x30 << 16,
            _ => 0,
        }
    }
}

bitfield! {
    /// `MT_TOP_PWR_CTRL` (MT7915).
    pub struct TopPwr(u32) {
        /// `MT_TOP_PWR_SW_RST`: low holds the subsystem in reset (software
        /// control).
        SW_RST: [0],
        /// `MT_TOP_PWR_SW_PWR_ON`.
        SW_PWR_ON: [2..4],
        /// `MT_TOP_PWR_HW_CTRL`: back to hardware control.
        HW_CTRL: [4],
        /// `MT_TOP_PWR_PWR_ON`.
        PWR_ON: [7],
        /// `MT_TOP_PWR_KEY`'s field: writes count only with `0x5746` here.
        KEY: [16..32],
    }
}

/// `MT_TOP_PWR_KEY`'s value.
pub const MT_TOP_PWR_KEY: u32 = 0x5746;

bitfield! {
    /// `MT_MCU_INT_EVENT`: the host's side of the SER handshake.
    pub struct McuIntEvent(u32) {
        /// `MT_MCU_INT_EVENT_DMA_STOPPED`.
        DMA_STOPPED: [0],
        /// `MT_MCU_INT_EVENT_DMA_INIT`.
        DMA_INIT: [1],
        /// `MT_MCU_INT_EVENT_SER_TRIGGER`.
        SER_TRIGGER: [2],
        /// `MT_MCU_INT_EVENT_RESET_DONE`.
        RESET_DONE: [3],
    }
}

/// `MT_TOP_MISC_FW_STATE` values (`enum` in `mt76_connac_mcu.h`).
pub mod fw_state {
    /// `FW_STATE_INITIAL`.
    pub const INITIAL: u32 = 0;
    /// `FW_STATE_FW_DOWNLOAD`: the ROM waits for a download.
    pub const FW_DOWNLOAD: u32 = 1;
    /// `FW_STATE_RDY`: WM and WA run.
    pub const RDY: u32 = 7;
}

/// The MT7915-family BAR0 offsets beside the WFDMA0 block they share with
/// [`MT76`] (`mt7915/regs.h`, `mt7915_reg[]`, `mt7916_reg[]`).
pub mod ap {
    hw::regs! {
        /// BAR0 of an MT7915 or MT7916 function: both WFDMA engines and
        /// their PCIe1 copies, the extended CSR block (interrupts,
        /// `MT_PCIE_RECOG_ID`), the MCU's software-interrupt registers
        /// and the remap selectors.
        pub map MT7915 {
            /// `MT_MCU_WFDMA0_DUMMY_CR`: the ROM's reset handshake.
            MT_MCU_WFDMA0_DUMMY_CR: u32 = 0x2120, unordered;
            /// MT7916 `MT_MCU_INT_EVENT` (`INT_MCU_CMD_EVENT`).
            MT7916_MCU_INT_EVENT: u32 = 0x2108, unordered;
            /// MT7915 `MT_MCU_INT_EVENT`.
            MT7915_MCU_INT_EVENT: u32 = 0x3108, unordered;
            /// MT7916 `MT_HIF_REMAP_L2_MT7916`.
            MT7916_HIF_REMAP_L2: u32 = 0x1b8, unordered;
            /// The MT7916 L2 window (`MT_HIF_REMAP_BASE_L2_MT7916`).
            MT7916_HIF_REMAP_WINDOW_L2: u32 = 0x40000, region, unordered;
            /// `MT_WFDMA0_RST`.
            MT_WFDMA0_RST: u32 = 0xd4100;
            /// `MT_WFDMA0_BUSY_ENA`.
            MT_WFDMA0_BUSY_ENA: u32 = 0xd413c, unordered;
            /// MT7916 `MT_MCU_CMD` (`INT_MCU_CMD_SOURCE`).
            MT7916_MCU_CMD: u32 = 0xd41f0, unordered;
            /// `MT_WFDMA0_MCU_HOST_INT_ENA`: the WM/WA watchdog interrupt gate.
            MT_WFDMA0_MCU_HOST_INT_ENA: u32 = 0xd41f4, unordered;
            /// MT7916 `MT_INT_SOURCE_CSR`.
            MT7916_INT_SOURCE_CSR: u32 = 0xd4200, unordered;
            /// MT7916 `MT_INT_MASK_CSR`.
            MT7916_INT_MASK_CSR: u32 = 0xd4204, unordered;
            /// `MT_WFDMA0_GLO_CFG`.
            MT_WFDMA0_GLO_CFG: u32 = 0xd4208;
            /// `MT_WFDMA0_RST_DTX_PTR`.
            MT_WFDMA0_RST_DTX_PTR: u32 = 0xd420c;
            /// `MT_WFDMA0_PRI_DLY_INT_CFG0` .. `CFG2`.
            MT_WFDMA0_PRI_DLY_INT_CFG: u32 = 0xd42f0, array(3, 4), unordered;
            /// WFDMA0 ring blocks (transmit).
            MT_WFDMA0_TX_RING: u32 = 0xd4300, array(128, 4);
            /// WFDMA0 ring blocks (receive).
            MT_WFDMA0_RX_RING: u32 = 0xd4500, array(32, 4);
            /// WFDMA0 prefetch (`MT_TXQ_EXT_CTRL`, `MT_RXQ_BAND1_CTRL`).
            MT_WFDMA0_EXT_CTRL: u32 = 0xd4600, array(48, 4), unordered;
            /// `MT_WFDMA1_RST`.
            MT_WFDMA1_RST: u32 = 0xd5100;
            /// `MT_WFDMA1_BUSY_ENA`.
            MT_WFDMA1_BUSY_ENA: u32 = 0xd513c, unordered;
            /// MT7915 `MT_MCU_CMD` (`INT_MCU_CMD_SOURCE`).
            MT7915_MCU_CMD: u32 = 0xd51f0, unordered;
            /// `MT_WFDMA1_GLO_CFG`.
            MT_WFDMA1_GLO_CFG: u32 = 0xd5208;
            /// `MT_WFDMA1_RST_DTX_PTR`.
            MT_WFDMA1_RST_DTX_PTR: u32 = 0xd520c;
            /// `MT_WFDMA1_PRI_DLY_INT_CFG0`.
            MT_WFDMA1_PRI_DLY_INT_CFG0: u32 = 0xd52f0, unordered;
            /// WFDMA1 ring blocks (transmit).
            MT_WFDMA1_TX_RING: u32 = 0xd5300, array(128, 4);
            /// WFDMA1 ring blocks (receive).
            MT_WFDMA1_RX_RING: u32 = 0xd5500, array(32, 4);
            /// WFDMA1 prefetch.
            MT_WFDMA1_EXT_CTRL: u32 = 0xd5600, array(48, 4), unordered;
            /// MT7915 `MT_INT_SOURCE_CSR`.
            MT7915_INT_SOURCE_CSR: u32 = 0xd7010, unordered;
            /// MT7915 `MT_INT_MASK_CSR`.
            MT7915_INT_MASK_CSR: u32 = 0xd7014, unordered;
            /// MT7915 `MT_INT1_SOURCE_CSR` (the second PCIe function's).
            MT7915_INT1_SOURCE_CSR: u32 = 0xd7088, unordered;
            /// MT7915 `MT_INT1_MASK_CSR`.
            MT7915_INT1_MASK_CSR: u32 = 0xd708c, unordered;
            /// `MT_PCIE_RECOG_ID`: pairs the two PCIe functions.
            MT_PCIE_RECOG_ID: u32 = 0xd7090, unordered;
            /// The PCIe1 copy of WFDMA0 (`MT_WFDMA0_PCIE1_BASE` 0xd8000).
            MT_WFDMA0_PCIE1: u32 = 0xd8000, region;
            /// MT7916 `MT_INT1_SOURCE_CSR`.
            MT7916_INT1_SOURCE_CSR: u32 = 0xd8200, unordered;
            /// MT7916 `MT_INT1_MASK_CSR`.
            MT7916_INT1_MASK_CSR: u32 = 0xd8204, unordered;
            /// The PCIe1 copy of WFDMA1 (`MT_WFDMA1_PCIE1_BASE` 0xd9000).
            MT_WFDMA1_PCIE1: u32 = 0xd9000, region;
            /// The L1 window (`MT_HIF_REMAP_BASE_L1` 0xe0000).
            MT_HIF_REMAP_WINDOW_L1: u32 = 0xe0000, region, unordered;
            /// MT7916 `MT_HIF_REMAP_L1_MT7916`.
            MT7916_HIF_REMAP_L1: u32 = 0xfe260, unordered;
            /// MT7915 `MT_HIF_REMAP_L1`.
            MT7915_HIF_REMAP_L1: u32 = 0xf11ac, unordered;
            /// MT7915 `MT_HIF_REMAP_L2`.
            MT7915_HIF_REMAP_L2: u32 = 0xf11b0, unordered;
        }
    }

    /// `MT_PCIE_RECOG_ID_MASK`.
    pub const MT_PCIE_RECOG_ID_MASK: u32 = 0x7fff_ffff;
    /// `MT_PCIE_RECOG_ID_SEM`.
    pub const MT_PCIE_RECOG_ID_SEM: u32 = 1 << 31;
    /// `MT_WFDMA0_PCIE1(0) - MT_WFDMA0(0)`: where the second function's
    /// copy of a WFDMA register is (`hif1_ofs`).
    pub const HIF1_OFS: usize = 0x4000;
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
