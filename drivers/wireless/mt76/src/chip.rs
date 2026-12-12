//! What Linux knows about each chip, as rows: the DMA layout
//! (`mt7921_dma_init()`'s `struct mt7921_dma_layout`, `mt7925_dma_layout`,
//! `mt7915_dma_config()`), the interrupt map (`struct mt792x_irq_map`,
//! `mt7915/regs.h`), the prefetch table (`mt792x_dma_prefetch()`,
//! `__mt7915_dma_prefetch()`), the firmware names (`mt792x.h`,
//! `mt7915.h`), the remap rules, the subsystem reset, the response parser
//! and the MCU timeout. Code reads the row; it never asks `is_mt7902()`.

use core::time::Duration;

use hw::time::s;

use crate::regs::{self, RingRegs, ap_chip, int, prefetch};
use crate::remap::{MT7915_REMAP, MT7916_REMAP, MT7921_REMAP, MT7925_REMAP, MT7928_REMAP, Remap};
use crate::wire::mcu::Parse;

/// The driver families of this crate.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum Family {
    /// `mt7921e` (`mt792x_*`): connac2 client chips, one WFDMA, the WM
    /// processor.
    Mt792x,
    /// `mt7925e`: the connac3 client (`mt792x_*` with connac3 framing,
    /// remap and DMA layout).
    Mt7925,
    /// `mt7915e`: connac2 AP chips, WM and WA processors, one or two WFDMA
    /// engines, an optional second PCIe function.
    Mt7915,
}

/// One ring: its index, the BAR offset of its register block, its size
/// in descriptors and its interrupt bit.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct RingSpec {
    /// The hardware ring index (`hw_idx`).
    pub ring: u8,
    /// BAR offset of its `struct mt76_queue_regs`.
    pub base: usize,
    /// Linux's descriptor count (`MT7921_TX_RING_SIZE`, ..).
    pub size: u32,
    /// Its done bit in the interrupt status.
    pub int: u32,
}

impl RingSpec {
    /// The ring's registers.
    #[must_use]
    pub const fn regs(&self) -> RingRegs {
        RingRegs::at(self.base)
    }
    /// The same ring on the second PCIe function's copy of its engine
    /// (`+ hif1_ofs`, `MT_WFDMA0_PCIE1(0) - MT_WFDMA0(0)`).
    #[must_use]
    pub const fn on_hif1(self) -> Self {
        Self {
            base: self.base + regs::ap::HIF1_OFS,
            ..self
        }
    }
}

const fn tx(base: usize, ring: u8, size: u32, int: u32) -> RingSpec {
    RingSpec {
        ring,
        base: base + 0x300 + ring as usize * regs::MT_RING_SIZE,
        size,
        int,
    }
}
const fn rx(base: usize, ring: u8, size: u32, int: u32) -> RingSpec {
    RingSpec {
        ring,
        base: base + 0x500 + ring as usize * regs::MT_RING_SIZE,
        size,
        int,
    }
}

/// The rings a chip uses (`MT_TXQ_BE`/`MT_MCUQ_*`/`MT_RXQ_*`).
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct Layout {
    /// Band 0 data (`mt76_connac_init_tx_queues()`).
    pub tx_data: RingSpec,
    /// `MT_MCUQ_WM`: commands to the WM processor.
    pub mcu_wm: RingSpec,
    /// `MT_MCUQ_FWDL`: firmware download.
    pub fwdl: RingSpec,
    /// `MT_MCUQ_WA`: commands to the WA processor (MT7915 family).
    pub mcu_wa: Option<RingSpec>,
    /// `MT_RXQ_MCU`: events from WM ("before firmware download" on
    /// MT7921).
    pub rx_mcu: RingSpec,
    /// `MT_RXQ_MCU_WA`: MT7921's event ring once the firmware runs, the
    /// WA's on MT7915. Absent on MT7902 and MT7925.
    pub rx_mcu_wa: Option<RingSpec>,
    /// `MT_RXQ_MAIN_WA`: the WA's transmit-free events for band 0 (MT7916;
    /// MT7915 shares `MT_RXQ_MCU_WA`).
    pub rx_main_wa: Option<RingSpec>,
    /// `MT_RXQ_MAIN`: band 0 data.
    pub rx_data: RingSpec,
    /// The second band's rings (DBDC: the MT7915 family).
    pub band1: Option<Band1Layout>,
    /// `MT_RX_BUF_SIZE`: the receive buffer Linux posts.
    pub rx_buf: u32,
}

/// Band 1's rings (`mt7915_dma_init()`'s `phy2` transmit queue and the
/// `dbdc_support` receive queues), as the chip row places them for a
/// single PCIe function; with a second function the receive rings are
/// on its copy of their engine ([`RingSpec::on_hif1`]).
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct Band1Layout {
    /// `MT_TXQ_BAND1` (`MT7915_TXQ_BAND1`, ring 19): always the first
    /// function's (`MT_TXQ_RING_BASE(1)` has no `hif1_ofs`). Its done bit
    /// (`MT_INT_TX_DONE_BAND1`) stays masked, as Linux has it: transmit
    /// completions come as WA transmit-free events.
    pub tx: RingSpec,
    /// `MT_RXQ_BAND1`: band 1's received frames.
    pub rx: RingSpec,
    /// `MT_RXQ_BAND1_WA` (`MT7915_RXQ_MCU_WA_EXT`/`MT7916_RXQ_MCU_WA_EXT`):
    /// the WA's transmit-free events for band 1.
    pub rx_wa: RingSpec,
}

impl Band1Layout {
    /// Where the rings are with (`hif2`) or without a second PCIe
    /// function (`mt7915_dma_init()`: `MT_RXQ_RING_BASE(..) + hif1_ofs`
    /// for both receive rings).
    #[must_use]
    pub const fn placed(self, hif2: bool) -> Self {
        if hif2 {
            Self {
                tx: self.tx,
                rx: self.rx.on_hif1(),
                rx_wa: self.rx_wa.on_hif1(),
            }
        } else {
            self
        }
    }
}

/// The interrupt registers and bits (`struct mt792x_irq_map`).
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct IrqMap {
    /// `host_irq_enable` (`MT_WFDMA0_HOST_INT_ENA`, `MT_INT_MASK_CSR`).
    pub enable: usize,
    /// `MT_WFDMA0_HOST_INT_STA` / `MT_INT_SOURCE_CSR`.
    pub status: usize,
    /// `MT_MCU_CMD`.
    pub mcu_cmd: usize,
    /// `tx.all_complete_mask` (the MT7915 family enables only the MCU
    /// rings': data completions arrive as WA events).
    pub tx_all: u32,
    /// `tx.mcu_complete_mask`.
    pub tx_mcu: u32,
    /// `rx.data_complete_mask`.
    pub rx_data: u32,
    /// `rx.wm_complete_mask`.
    pub rx_wm: u32,
    /// `rx.wm2_complete_mask`: the other event rings (0 on MT7902, MT7925).
    pub rx_wm2: u32,
    /// `MT_INT_BAND1_RX_DONE`: band 1's receive rings and the WA's
    /// transmit-free rings, unmasked once band 1 is up (MT7915 family;
    /// 0 elsewhere).
    pub rx_band1: u32,
}

impl IrqMap {
    /// `rx.all_complete_mask`.
    #[must_use]
    pub const fn rx_all(&self) -> u32 {
        self.rx_data | self.rx_wm | self.rx_wm2
    }
    /// What `mt792x_dma_enable()` / `mt7915_dma_start()` enables: every
    /// ring plus `MT_INT_MCU_CMD`.
    #[must_use]
    pub const fn all(&self) -> u32 {
        self.tx_all | self.rx_all() | int::MCU_CMD
    }
    /// [`all`](Self::all) with band 1's receive rings
    /// (`mt7915_dma_start()` when `dev->dbdc_support`).
    #[must_use]
    pub const fn with_band1(&self) -> u32 {
        self.all() | self.rx_band1
    }
}

/// How a chip says its firmware is up.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum FwReady {
    /// `mt792x_load_firmware()`: `MT_CONN_ON_MISC` `FW_PWR_ON` before,
    /// `FW_N9_RDY` after.
    ConnOnMisc,
    /// `mt7915_firmware_state()`: `MT_TOP_MISC.FW_STATE`
    /// `FW_STATE_FW_DOWNLOAD` before, `FW_STATE_RDY` after.
    TopMisc,
}

/// How a chip resets its WiFi subsystem.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum Wfsys {
    /// `mt792x_wfsys_reset_default()`: `WFSYS_SW_RST_B` at this chip
    /// address low for 50 ms, then `WFSYS_SW_INIT_DONE`.
    Default(u32),
    /// `mt7915_wfsys_reset()` on MT7915: `MT_TOP_PWR_CTRL` under software
    /// control through reset and release, back to hardware control, the
    /// ROM's `MT_MCU_DUMMY_DEFAULT` handshake, `MT_TOP_MISC` cleared,
    /// 100 ms.
    TopPwr,
    /// `mt7915_wfsys_reset()` on MT7916: `MT_WF_SUBSYS_RST` set 20 ms,
    /// cleared 20 ms.
    SubsysRst,
    /// `mt7927_wfsys_reset()`: read the semaphore status through
    /// `MT7927_PCIE2AP_REMAP_WF_0_54`, pulse
    /// `MT7927_CBINFRA_RGU_WF_RST_WF_SUBSYS` (1 ms held, 5 ms after),
    /// `MT7927_CBINFRA_MCU_OWN_SET`, wait for the ROM to idle
    /// (`MT7927_ROMCODE_INDEX` reads `MT7927_MCU_IDLE_VALUE`, 200 ms), read
    /// the semaphore status again.
    Mt7927,
}

/// What `mt792x_dma_enable()` does around the engine enables beyond the
/// common steps (the connac3 chips' `*_wfdma_setup()` and MT7928's
/// whole-register writes).
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum WfdmaSetup {
    /// The connac2 clients and the MT7915 family: nothing.
    None,
    /// `mt7925_wfdma_setup()`: `MT_UWFDMA0_GLO_CFG_EXT1` bit 28 and the
    /// interrupt priorities after the engines start.
    Mt7925,
    /// `mt7927_dma_prefetch_setup()`'s `MT_WFDMA_PREFETCH_CTRL` write-back
    /// before the prefetch rows; `mt7927_wfdma_setup()` after the enables:
    /// `ADDR_EXT_EN` and `FW_DWLD_BYPASS_DMASHDL` set, `CSR_LBK_RX_Q_SEL_EN`
    /// cleared, `MT_WFDMA0_GLO_CFG_EXT1` bit 28, the interrupt priorities.
    Mt7927,
    /// `mt792x_dma_enable()`'s `is_mt7928()` branch: `GLO_CFG` written
    /// whole (`regs::mt7928::GLO_CFG`), the receive queues' pause
    /// thresholds, `GLO_CFG_EXT0` written whole; `mt7928_wfdma_setup()`
    /// after the enables: both interrupt priorities zero.
    Mt7928,
}

/// The MT7915 family's second-engine and dual-function rows.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct Ap {
    /// `MT_WFDMA1_BASE`: MT7915's second engine (MCU rings, WA events,
    /// band data transmit); `None` on MT7916, whose rings all sit on
    /// WFDMA0.
    pub wfdma1: Option<usize>,
    /// `MT_INT1_SOURCE_CSR`: the second PCIe function's interrupt status.
    pub int1_status: usize,
    /// `MT_INT1_MASK_CSR`.
    pub int1_mask: usize,
    /// `MT_MCU_INT_EVENT`: the host's SER handshake register.
    pub mcu_int_event: usize,
    /// `MT_SWDEF_MODE`'s chip address.
    pub swdef_mode: u32,
    /// `MT_PCIE1_MAC_INT_ENABLE`'s chip address.
    pub pcie1_mac_int: u32,
    /// The delayed-interrupt registers `mt7915_dma_enable()` zeroes.
    pub dly_int: &'static [usize],
    /// `mt7915_band_config()`: DBDC comes from `MT_HW_BOUND` bit 5
    /// (MT7915) or is always on (MT7916).
    pub dbdc_from_bound: bool,
}

impl Ap {
    /// The engines' register blocks: WFDMA0, and WFDMA1 when present.
    #[must_use]
    pub const fn engines(&self) -> [Option<usize>; 2] {
        [Some(regs::MT_WFDMA0_BASE), self.wfdma1]
    }
}

hw::flags! {
    /// Per-chip behaviours, named after the Linux predicate or flag that
    /// selects them.
    pub struct Caps(u16) {
        /// The chip has a WA processor with its own RAM image and command
        /// ring; once the firmware runs, commands go to WA
        /// (`mt7915_mcu_send_message()`).
        WA = 0, "MT_MCUQ_WA";
        /// `MT_MCU_CMD` error and watchdog bits drive recovery
        /// (`mt7915_irq_tasklet()`).
        MCU_CMD_SER = 1, "MT_MCU_CMD_ERROR_MASK";
        /// `mt792x_dma_enable()` also resets the receive DMA indices
        /// (`is_mt7925()`).
        RST_DRX_PTR = 2, "MT_WFDMA0_RST_DRX_PTR";
        /// The chip id may hide an MT7920 (`MT_HW_BOUND` bit 7).
        HW_BOUND = 3, "MT_HW_BOUND";
        /// `mt7925_pci_probe()`: `MT_HW_EMI_CTL_SLPPROT_EN` before the
        /// subsystem reset.
        EMI_SLPPROT = 4, "MT_HW_EMI_CTL_SLPPROT_EN";
        /// `mt792x_dma_disable()` on MT7927: zero the transmit and receive
        /// DMA indices once the engines are idle (`is_mt7927()`).
        DISABLE_RST_PTR = 5, "MT_WFDMA0_RST_DTX_PTR";
        /// `mt7925e_mcu_init()`: hand the device to the firmware and take it
        /// back (instead of `mt7921e_driver_own()`'s band ownership).
        MCU_INIT_OWN_CYCLE = 6, "mt792xe_mcu_fw_pmctrl";
        /// `dev->skip_wpdma_reinit` (MT7928): `mt792x_wpdma_reinit_cond()`
        /// does nothing.
        NO_REINIT = 7, "skip_wpdma_reinit";
        /// `mt7925_pci_probe()`: "MT7927: ASPM L1 causes unreliable WFDMA
        /// register access", `mt76_pci_disable_aspm()`.
        NO_ASPM = 8, "mt76_pci_disable_aspm";
        /// `mt7928_dma_shdl_lite_init()` before the engines start.
        DMASHDL_LITE = 9, "MT_DMASHDL_LITE";
    }
}

/// One chip's row.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct Chip {
    /// The chip's name.
    pub name: &'static str,
    /// `mt76_chip()`: the id `MT_HW_CHIPID` reads (the PCI device id on
    /// the MT7915 family).
    pub chip_id: u16,
    /// The driver family.
    pub family: Family,
    /// Behaviours.
    pub caps: Caps,
    /// The rings.
    pub layout: Layout,
    /// The interrupt map.
    pub irq: IrqMap,
    /// The prefetch table: `(register, PREFETCH(base, depth))`.
    pub prefetch: &'static [(usize, u32)],
    /// The ROM patch file (`*_ROM_PATCH`).
    pub patch: &'static str,
    /// The WM RAM file (`*_FIRMWARE_WM`).
    pub ram_wm: &'static str,
    /// The WA RAM file (`*_FIRMWARE_WA`).
    pub ram_wa: Option<&'static str>,
    /// Chip address → BAR offset.
    pub remap: Remap,
    /// The WiFi subsystem reset.
    pub wfsys: Wfsys,
    /// `MT_PCIE_MAC_INT_ENABLE` (a chip address; a BAR offset on the
    /// clients).
    pub pcie_mac_int: u32,
    /// `MT_PCIE_MAC_PM` (clients).
    pub pcie_mac_pm: u32,
    /// Download addresses `mt76_connac_mcu_init_download()` sends as
    /// `PATCH_START_REQ` (everything else is `TARGET_ADDRESS_LEN_REQ`).
    pub patch_start: &'static [u32],
    /// `is_connac2() || is_connac3()`: the patch and RAM encryption rules.
    pub connac2: bool,
    /// Framing, classification and response parsing.
    pub parse: Parse,
    /// `mcu.timeout` after `mcu_skb_send_msg`.
    pub mcu_timeout: Duration,
    /// `mcu_ops->max_retry`: resends after a timed-out response.
    pub mcu_retries: u32,
    /// How the firmware reports it is up.
    pub fw_ready: FwReady,
    /// `mt792x_dma_enable()`'s chip-specific setup.
    pub wfdma: WfdmaSetup,
    /// The CBMCU patch file (`mt792x_cb_patch_name()`: MT7928).
    pub cb_patch: Option<&'static str>,
    /// The PHY RAM file (`mt792x_phy_ram_name()`: MT7928).
    pub phy_ram: Option<&'static str>,
    /// The MT7915 family's extra rows.
    pub ap: Option<&'static Ap>,
}

const WFDMA0: usize = regs::MT_WFDMA0_BASE;
const WFDMA1: usize = 0xd5000;

/// `struct mt7921_dma_layout` plus the queue indices of `mt7921_dma_init()`.
const MT7921_LAYOUT: Layout = Layout {
    tx_data: tx(WFDMA0, 0, 2048, int::tx_done(0)),
    mcu_wm: tx(WFDMA0, 17, 256, int::TX_DONE_17),
    fwdl: tx(WFDMA0, 16, 128, int::TX_DONE_16),
    mcu_wa: None,
    rx_mcu: rx(WFDMA0, 0, 8, int::RX_DONE_0),
    rx_mcu_wa: Some(rx(WFDMA0, 4, 512, int::RX_DONE_4)),
    rx_main_wa: None,
    rx_data: rx(WFDMA0, 2, 1536, int::RX_DONE_2),
    rx_buf: 2048,
    band1: None,
};

/// `mt7921/regs.h`'s interrupt map.
const MT7921_IRQ: IrqMap = IrqMap {
    enable: regs::MT_WFDMA0_HOST_INT_ENA.offset,
    status: regs::MT_WFDMA0_HOST_INT_STA.offset,
    mcu_cmd: regs::MT_MCU_CMD.offset,
    // MT_INT_TX_DONE_ALL: MCU_WM | BAND0 | GENMASK(18, 4)
    tx_all: int::TX_DONE_17 | int::tx_done(0) | 0x0007_fff0,
    tx_mcu: int::TX_DONE_17 | int::TX_DONE_16,
    rx_data: int::RX_DONE_2,
    rx_wm: int::RX_DONE_0,
    rx_wm2: int::RX_DONE_4,
    rx_band1: 0,
};

/// `mt792x_dma_prefetch()`'s default branch (MT7921, MT7922, MT7920).
const MT7921_PREFETCH: &[(usize, u32)] = &[
    (rx_ext(0), prefetch(0x0, 0x4)),
    (rx_ext(2), prefetch(0x40, 0x4)),
    (rx_ext(3), prefetch(0x80, 0x4)),
    (rx_ext(4), prefetch(0xc0, 0x4)),
    (rx_ext(5), prefetch(0x100, 0x4)),
    (tx_ext(0), prefetch(0x140, 0x4)),
    (tx_ext(1), prefetch(0x180, 0x4)),
    (tx_ext(2), prefetch(0x1c0, 0x4)),
    (tx_ext(3), prefetch(0x200, 0x4)),
    (tx_ext(4), prefetch(0x240, 0x4)),
    (tx_ext(5), prefetch(0x280, 0x4)),
    (tx_ext(6), prefetch(0x2c0, 0x4)),
    (tx_ext(16), prefetch(0x340, 0x4)),
    (tx_ext(17), prefetch(0x380, 0x4)),
];

/// `mt792x_dma_prefetch()`'s `is_mt7902()` branch.
const MT7902_PREFETCH: &[(usize, u32)] = &[
    (rx_ext(0), prefetch(0x0000, 0x4)),
    (rx_ext(1), prefetch(0x0040, 0x4)),
    (rx_ext(2), prefetch(0x0080, 0x4)),
    (rx_ext(3), prefetch(0x00c0, 0x4)),
    (tx_ext(0), prefetch(0x0100, 0x4)),
    (tx_ext(1), prefetch(0x0140, 0x4)),
    (tx_ext(2), prefetch(0x0180, 0x4)),
    (tx_ext(3), prefetch(0x01c0, 0x4)),
    (tx_ext(4), prefetch(0x0200, 0x4)),
    (tx_ext(5), prefetch(0x0240, 0x4)),
    (tx_ext(6), prefetch(0x0280, 0x4)),
    (tx_ext(15), prefetch(0x02c0, 0x4)),
    (tx_ext(16), prefetch(0x0300, 0x4)),
];

/// `mt7925_dma_prefetch_setup()`.
const MT7925_PREFETCH: &[(usize, u32)] = &[
    (rx_ext(0), prefetch(0x0000, 0x4)),
    (rx_ext(1), prefetch(0x0040, 0x4)),
    (rx_ext(2), prefetch(0x0080, 0x4)),
    (rx_ext(3), prefetch(0x00c0, 0x4)),
    (tx_ext(0), prefetch(0x0100, 0x10)),
    (tx_ext(1), prefetch(0x0200, 0x10)),
    (tx_ext(2), prefetch(0x0300, 0x10)),
    (tx_ext(3), prefetch(0x0400, 0x10)),
    (tx_ext(15), prefetch(0x0500, 0x4)),
    (tx_ext(16), prefetch(0x0540, 0x4)),
];

const fn tx_ext(n: usize) -> usize {
    regs::MT_WFDMA0_TX_RING_EXT_CTRL.offset + 4 * n
}
const fn rx_ext(n: usize) -> usize {
    regs::MT_WFDMA0_RX_RING_EXT_CTRL.offset + 4 * n
}

/// `mt76_connac_mcu_init_download()` for connac2: `MCU_PATCH_ADDRESS` and
/// `0x900000`.
const CONNAC2_PATCH_START: &[u32] = &[0x20_0000, 0x90_0000];

const fn mt792x(
    name: &'static str,
    chip_id: u16,
    patch: &'static str,
    ram_wm: &'static str,
    caps: Caps,
) -> Chip {
    Chip {
        name,
        chip_id,
        family: Family::Mt792x,
        caps,
        layout: MT7921_LAYOUT,
        irq: MT7921_IRQ,
        prefetch: MT7921_PREFETCH,
        patch,
        ram_wm,
        ram_wa: None,
        remap: MT7921_REMAP,
        wfsys: Wfsys::Default(regs::chip::MT_WFSYS_SW_RST_B),
        pcie_mac_int: regs::MT_PCIE_MAC_INT_ENABLE.offset as u32,
        pcie_mac_pm: regs::MT_PCIE_MAC_PM.offset as u32,
        patch_start: CONNAC2_PATCH_START,
        connac2: true,
        parse: Parse::Mt7921,
        // mt7921_mcu_send_message(): `mdev->mcu.timeout = 3 * HZ`.
        mcu_timeout: s(3),
        mcu_retries: 0,
        fw_ready: FwReady::ConnOnMisc,
        wfdma: WfdmaSetup::None,
        cb_patch: None,
        phy_ram: None,
        ap: None,
    }
}

/// MT7921 (`0x7961`).
pub const MT7921: Chip = mt792x(
    "mt7921",
    0x7961,
    "mediatek/WIFI_MT7961_patch_mcu_1_2_hdr.bin",
    "mediatek/WIFI_RAM_CODE_MT7961_1.bin",
    Caps::HW_BOUND,
);

/// MT7920: an MT7961 die with `MT_HW_BOUND` bit 7, or PCI id `0x7920`.
pub const MT7920: Chip = mt792x(
    "mt7920",
    0x7920,
    "mediatek/WIFI_MT7961_patch_mcu_1a_2_hdr.bin",
    "mediatek/WIFI_RAM_CODE_MT7961_1a.bin",
    Caps::NONE,
);

/// MT7922 (`0x7922`).
pub const MT7922: Chip = mt792x(
    "mt7922",
    0x7922,
    "mediatek/WIFI_MT7922_patch_mcu_1_1_hdr.bin",
    "mediatek/WIFI_RAM_CODE_MT7922_1.bin",
    Caps::NONE,
);

/// MT7902: the MCU WM ring is 15, receive ring 0 is larger and carries
/// events and transmit-done alike, and there is no MCU WA ring
/// (`mt7921_dma_init()`'s "MT7902 special case").
pub const MT7902: Chip = Chip {
    layout: Layout {
        mcu_wm: tx(WFDMA0, 15, 256, int::tx_done(15)),
        rx_mcu: rx(WFDMA0, 0, 512, int::RX_DONE_0),
        rx_mcu_wa: None,
        ..MT7921_LAYOUT
    },
    irq: IrqMap {
        rx_wm2: 0,
        ..MT7921_IRQ
    },
    prefetch: MT7902_PREFETCH,
    ..mt792x(
        "mt7902",
        0x7902,
        "mediatek/WIFI_MT7902_patch_mcu_1_1_hdr.bin",
        "mediatek/WIFI_RAM_CODE_MT7902_1.bin",
        Caps::NONE,
    )
};

/// MT7925 `HOST_TX_DONE_INT_ENA15/16/17` (`mt7925/regs.h`).
const MT7925_TX15: u32 = 1 << 25;
const MT7925_TX16: u32 = 1 << 26;
const MT7925_TX17: u32 = 1 << 27;

/// `mt7925_dma_layout`: data on transmit ring 0, WM commands on 15, the
/// download on 16, every event on receive ring 0, data on receive ring 2.
const MT7925_LAYOUT: Layout = Layout {
    tx_data: tx(WFDMA0, 0, 2048, int::tx_done(0)),
    mcu_wm: tx(WFDMA0, 15, 256, MT7925_TX15),
    fwdl: tx(WFDMA0, 16, 128, MT7925_TX16),
    mcu_wa: None,
    rx_mcu: rx(WFDMA0, 0, 512, int::RX_DONE_0),
    rx_mcu_wa: None,
    rx_main_wa: None,
    rx_data: rx(WFDMA0, 2, 1536, int::RX_DONE_2),
    rx_buf: 2048,
    band1: None,
};

/// MT7925 (`0x7925`): connac3 framing, the 2 MiB BAR's remap, the
/// connac3 subsystem reset address, the MT7925 DMA layout.
pub const MT7925: Chip = Chip {
    name: "mt7925",
    chip_id: 0x7925,
    family: Family::Mt7925,
    caps: Caps(Caps::RST_DRX_PTR.0 | Caps::EMI_SLPPROT.0 | Caps::MCU_INIT_OWN_CYCLE.0),
    layout: MT7925_LAYOUT,
    irq: IrqMap {
        enable: regs::MT_WFDMA0_HOST_INT_ENA.offset,
        status: regs::MT_WFDMA0_HOST_INT_STA.offset,
        mcu_cmd: regs::MT_MCU_CMD.offset,
        // MT_INT_TX_DONE_ALL: MCU (15, 17, 16) | BAND0 | GENMASK(18, 4)
        tx_all: MT7925_TX15 | MT7925_TX17 | MT7925_TX16 | int::tx_done(0) | 0x0007_fff0,
        tx_mcu: MT7925_TX15 | MT7925_TX17 | MT7925_TX16,
        rx_data: int::RX_DONE_2,
        rx_wm: int::RX_DONE_0,
        rx_wm2: 0,
        rx_band1: 0,
    },
    prefetch: MT7925_PREFETCH,
    patch: "mediatek/mt7925/WIFI_MT7925_PATCH_MCU_1_1_hdr.bin",
    ram_wm: "mediatek/mt7925/WIFI_RAM_CODE_MT7925_1_1.bin",
    ram_wa: None,
    remap: MT7925_REMAP,
    wfsys: Wfsys::Default(regs::chip::MT_WFSYS_SW_RST_B_CONNAC3),
    // MT7925_PCIE_MAC_INT_ENABLE / _PM (BAR 0x10000 + ..).
    pcie_mac_int: 0x10188,
    pcie_mac_pm: 0x10194,
    // mt76_connac_mcu_init_download(): is_mt7925(): 0x900000, 0xe0002800.
    patch_start: &[0x20_0000, 0x90_0000, 0xe000_2800],
    connac2: true,
    parse: Parse::Mt7925,
    // mt7925_mcu_send_message(): `mdev->mcu.timeout = 3 * HZ`.
    mcu_timeout: s(3),
    mcu_retries: 0,
    fw_ready: FwReady::ConnOnMisc,
    wfdma: WfdmaSetup::Mt7925,
    cb_patch: None,
    phy_ram: None,
    ap: None,
};

/// `mt7927_dma_layout` plus `mt7927_dma_init()`'s extra queue: data on
/// receive ring 4, events on 6, and `MT7927_RXQ_DATA2` (ring 7, as
/// `MT_RXQ_MCU_WA`); transmit as on MT7925.
const MT7927_LAYOUT: Layout = Layout {
    rx_mcu: rx(WFDMA0, 6, 512, 1 << 14),
    rx_mcu_wa: Some(rx(WFDMA0, 7, 512, 1 << 15)),
    rx_data: rx(WFDMA0, 4, 1536, 1 << 12),
    ..MT7925_LAYOUT
};

/// `mt7927_dma_prefetch_setup()`: the four `MT_WFDMA_PREFETCH_CFG`
/// words, then the rings' `EXT_CTRL` (after `MT_WFDMA_PREFETCH_CTRL` is
/// written back, [`WfdmaSetup::Mt7927`]).
const MT7927_PREFETCH: &[(usize, u32)] = &[
    (regs::MT_WFDMA_PREFETCH_CFG.offset, 0x0066_0077),
    (regs::MT_WFDMA_PREFETCH_CFG.offset + 4, 0x0000_1100),
    (regs::MT_WFDMA_PREFETCH_CFG.offset + 8, 0x0030_004f),
    (regs::MT_WFDMA_PREFETCH_CFG.offset + 12, 0x0054_2200),
    (rx_ext(4), prefetch(0x0000, 0x8)),
    (rx_ext(6), prefetch(0x0080, 0x8)),
    (rx_ext(7), prefetch(0x0100, 0x4)),
    (tx_ext(16), prefetch(0x0140, 0x4)),
    (tx_ext(15), prefetch(0x0180, 0x10)),
    (tx_ext(0), prefetch(0x0280, 0x4)),
];

/// MT7927 (`0x7927`, `0x6639`, `0x0738`): MT7925's framing, remap and
/// ownership with its own receive layout and prefetch, the combo chip's
/// semaphore-guarded subsystem reset, ASPM off.
pub const MT7927: Chip = Chip {
    name: "mt7927",
    chip_id: 0x7927,
    caps: Caps(
        Caps::EMI_SLPPROT.0
            | Caps::MCU_INIT_OWN_CYCLE.0
            | Caps::DISABLE_RST_PTR.0
            | Caps::NO_ASPM.0,
    ),
    layout: MT7927_LAYOUT,
    irq: IrqMap {
        // MT7927_INT_RX_DONE_DATA / _WM / _WM2.
        rx_data: 1 << 12,
        rx_wm: 1 << 14,
        rx_wm2: 1 << 15,
        ..MT7925.irq
    },
    prefetch: MT7927_PREFETCH,
    patch: "mediatek/mt7927/WIFI_MT6639_PATCH_MCU_2_1_hdr.bin",
    ram_wm: "mediatek/mt7927/WIFI_RAM_CODE_MT6639_2_1.bin",
    wfsys: Wfsys::Mt7927,
    wfdma: WfdmaSetup::Mt7927,
    ..MT7925
};

/// `mt7928_dma_layout`: data on receive ring 0, transmit-done events on 1
/// (`MT7928_RXQ_MCU_WM2`, as `MT_RXQ_MCU_WA`), MCU events on 3; transmit
/// as on MT7925.
const MT7928_LAYOUT: Layout = Layout {
    rx_mcu: rx(WFDMA0, 3, 512, int::RX_DONE_3),
    rx_mcu_wa: Some(rx(WFDMA0, 1, 512, int::RX_DONE_1)),
    rx_data: rx(WFDMA0, 0, 1536, int::RX_DONE_0),
    ..MT7925_LAYOUT
};

/// `mt7928_dma_prefetch_setup()`.
const MT7928_PREFETCH: &[(usize, u32)] = &[
    (rx_ext(0), prefetch(0x0000, 0x8)),
    (rx_ext(1), prefetch(0x0080, 0x4)),
    (rx_ext(2), prefetch(0x00c0, 0x8)),
    (rx_ext(3), prefetch(0x0140, 0x4)),
    (rx_ext(4), prefetch(0x0180, 0x4)),
    (rx_ext(5), prefetch(0x01c0, 0x4)),
    (rx_ext(6), prefetch(0x0200, 0x4)),
    (tx_ext(0), prefetch(0x0240, 0x10)),
    (tx_ext(1), prefetch(0x0340, 0x10)),
    (tx_ext(2), prefetch(0x0440, 0x10)),
    (tx_ext(3), prefetch(0x0540, 0x10)),
    (tx_ext(4), prefetch(0x0640, 0x10)),
    (tx_ext(5), prefetch(0x0740, 0x10)),
    (tx_ext(15), prefetch(0x0840, 0x4)),
    (tx_ext(16), prefetch(0x0880, 0x4)),
];

/// MT7928 (`0x7928`, `0x7935`): its own fixed map, receive layout,
/// prefetch, `GLO_CFG`/`GLO_CFG_EXT0` and light DMA scheduler, the PCIe
/// MAC at `0x74040000`, no WPDMA re-initialisation, and a firmware of four
/// files: the CBMCU patch, the ROM patch, the PHY RAM and the WM RAM.
pub const MT7928: Chip = Chip {
    name: "mt7928",
    chip_id: 0x7928,
    caps: Caps(
        Caps::RST_DRX_PTR.0
            | Caps::EMI_SLPPROT.0
            | Caps::MCU_INIT_OWN_CYCLE.0
            | Caps::NO_REINIT.0
            | Caps::DMASHDL_LITE.0,
    ),
    layout: MT7928_LAYOUT,
    irq: IrqMap {
        // MT7928_INT_RX_DONE_DATA / _WM, MT_INT_RX_DONE_WM2.
        rx_data: int::RX_DONE_0,
        rx_wm: int::RX_DONE_3,
        rx_wm2: int::RX_DONE_1,
        ..MT7925.irq
    },
    prefetch: MT7928_PREFETCH,
    patch: "mediatek/mt7928/WIFI_MT7935_PATCH_MCU_1_1_hdr.bin",
    ram_wm: "mediatek/mt7928/WIFI_RAM_CODE_MT7935_1_1.bin",
    remap: MT7928_REMAP,
    pcie_mac_int: regs::connac3_chip::MT7928_PCIE_MAC_INT_ENABLE,
    pcie_mac_pm: regs::connac3_chip::MT7928_PCIE_MAC_PM,
    // mt76_connac_mcu_init_download(): is_mt7928(): 0x900000, 0xe0002000.
    patch_start: &[0x20_0000, 0x90_0000, 0xe000_2000],
    parse: Parse::Mt7928,
    wfdma: WfdmaSetup::Mt7928,
    cb_patch: Some("mediatek/mt7928/CBMCU_CODE_MT7935_1_1.bin"),
    phy_ram: Some("mediatek/mt7928/WIFI_MT7935_PHY_RAM_CODE_1_1.bin"),
    ..MT7925
};

/// `mt7915_dma_config()` for MT7915: the MCU rings, band data transmit and
/// the WA receive rings on WFDMA1, band 0 receive on WFDMA0.
const MT7915_LAYOUT: Layout = Layout {
    tx_data: tx(WFDMA1, 18, 2048, 1 << 30),
    mcu_wm: tx(WFDMA1, 17, 256, 1 << 27),
    fwdl: tx(WFDMA1, 16, 128, 1 << 26),
    mcu_wa: Some(tx(WFDMA1, 20, 256, 1 << 15)),
    rx_mcu: rx(WFDMA1, 0, 512, 1 << 0),
    rx_mcu_wa: Some(rx(WFDMA1, 1, 512, 1 << 1)),
    rx_main_wa: None,
    rx_data: rx(WFDMA0, 0, 1536, 1 << 16),
    rx_buf: 2048,
    // MT7915_TXQ_BAND1 on WFDMA1; MT7915_RXQ_BAND1 on WFDMA0;
    // MT7915_RXQ_MCU_WA_EXT on WFDMA1 (MT_INT_RX_DONE_WA_EXT).
    band1: Some(Band1Layout {
        tx: tx(WFDMA1, 19, 2048, 1 << 31),
        rx: rx(WFDMA0, 1, 1536, 1 << 17),
        rx_wa: rx(WFDMA1, 2, 512, 1 << 2),
    }),
};

/// `mt7915_dma_config()` for MT7916: everything on WFDMA0, with the WA's
/// band 0 transmit-free ring (`MT7916_RXQ_MCU_WA_MAIN`).
const MT7916_LAYOUT: Layout = Layout {
    tx_data: tx(WFDMA0, 18, 2048, 1 << 30),
    mcu_wm: tx(WFDMA0, 17, 256, 1 << 27),
    fwdl: tx(WFDMA0, 16, 128, 1 << 26),
    mcu_wa: Some(tx(WFDMA0, 20, 256, 1 << 25)),
    rx_mcu: rx(WFDMA0, 0, 512, 1 << 0),
    rx_mcu_wa: Some(rx(WFDMA0, 1, 512, 1 << 1)),
    rx_main_wa: Some(rx(WFDMA0, 2, 512, 1 << 2)),
    rx_data: rx(WFDMA0, 4, 1536, 1 << 22),
    rx_buf: 2048,
    // MT7916_RXQ_BAND1 (MT_INT_RX_DONE_BAND1_MT7916), MT7916_RXQ_MCU_WA_EXT
    // (MT_INT_RX_DONE_WA_EXT_MT7916).
    band1: Some(Band1Layout {
        tx: tx(WFDMA0, 19, 2048, 1 << 31),
        rx: rx(WFDMA0, 5, 1536, 1 << 23),
        rx_wa: rx(WFDMA0, 3, 512, 1 << 3),
    }),
};

/// `mt7915_dma_start()`'s mask: the MCU rings' completions
/// (`MT_INT_TX_DONE_MCU`, `MT_INT_RX_DONE_MCU`), band 0 receive and its WA
/// ring, `MT_INT_MCU_CMD`.
const fn mt7915_irq(layout: &Layout, enable: usize, status: usize, mcu_cmd: usize) -> IrqMap {
    let wa = match layout.mcu_wa {
        Some(r) => r.int,
        None => 0,
    };
    let tx_mcu = layout.mcu_wm.int | layout.fwdl.int | wa;
    let wa_rx = match layout.rx_mcu_wa {
        Some(r) => r.int,
        None => 0,
    };
    let main_wa = match layout.rx_main_wa {
        Some(r) => r.int,
        None => 0,
    };
    IrqMap {
        enable,
        status,
        mcu_cmd,
        tx_all: tx_mcu,
        tx_mcu,
        rx_data: layout.rx_data.int,
        rx_wm: layout.rx_mcu.int,
        rx_wm2: wa_rx | main_wa,
        rx_band1: match layout.band1 {
            Some(b) => b.rx.int | b.rx_wa.int | main_wa,
            None => 0,
        },
    }
}

/// `__mt7915_dma_prefetch(dev, 0)` for MT7915: `MT_MCUQ_EXT_CTRL`,
/// `MT_TXQ_EXT_CTRL` and `MT_RXQ_BAND1_CTRL` of every queue, and the
/// "ring next to the last used" rows.
const MT7915_PREFETCH: &[(usize, u32)] = &[
    (WFDMA1 + 0x600 + 16 * 4, prefetch(0x0, 0x4)), // MCUQ FWDL
    (WFDMA1 + 0x600 + 17 * 4, prefetch(0x40, 0x4)), // MCUQ WM
    (WFDMA1 + 0x600 + 18 * 4, prefetch(0x80, 0x4)), // TXQ band 0
    (WFDMA1 + 0x600 + 19 * 4, prefetch(0xc0, 0x4)), // TXQ band 1
    (WFDMA1 + 0x600 + 20 * 4, prefetch(0x100, 0x4)), // MCUQ WA
    (WFDMA1 + 0x680, prefetch(0x140, 0x4)),        // RXQ MCU
    (WFDMA1 + 0x680 + 4, prefetch(0x180, 0x4)),    // RXQ MCU_WA
    (WFDMA1 + 0x680 + 8, prefetch(0x1c0, 0x4)),    // RXQ BAND1_WA
    (WFDMA0 + 0x680, prefetch(0x200, 0x4)),        // RXQ MAIN
    (WFDMA0 + 0x680 + 4, prefetch(0x240, 0x4)),    // RXQ BAND1
    (WFDMA1 + 0x600 + 21 * 4, prefetch(0x140, 0x0)), // after MCUQ WA
    (WFDMA1 + 0x680 + 12, prefetch(0x200, 0x0)),   // after BAND1_WA
    (WFDMA0 + 0x680 + 8, prefetch(0x280, 0x0)),    // after BAND1
];

/// `__mt7915_dma_prefetch(dev, 0)` for MT7916 (`base = 0x40`).
const MT7916_PREFETCH: &[(usize, u32)] = &[
    (WFDMA0 + 0x600 + 16 * 4, prefetch(0x0, 0x4)),
    (WFDMA0 + 0x600 + 17 * 4, prefetch(0x40, 0x4)),
    (WFDMA0 + 0x600 + 18 * 4, prefetch(0x80, 0x4)),
    (WFDMA0 + 0x600 + 19 * 4, prefetch(0xc0, 0x4)),
    (WFDMA0 + 0x600 + 20 * 4, prefetch(0x100, 0x4)),
    (WFDMA0 + 0x680, prefetch(0x140, 0x4)),      // RXQ MCU
    (WFDMA0 + 0x680 + 4, prefetch(0x180, 0x4)),  // RXQ MCU_WA
    (WFDMA0 + 0x680 + 8, prefetch(0x1c0, 0x4)),  // RXQ MAIN_WA
    (WFDMA0 + 0x680 + 12, prefetch(0x200, 0x4)), // RXQ BAND1_WA
    (WFDMA0 + 0x680 + 16, prefetch(0x240, 0x4)), // RXQ MAIN
    (WFDMA0 + 0x680 + 20, prefetch(0x280, 0x4)), // RXQ BAND1
];

/// MT7915's second engine and `mt7915_reg[]` rows.
const MT7915_AP: Ap = Ap {
    wfdma1: Some(WFDMA1),
    int1_status: 0xd7088,
    int1_mask: 0xd708c,
    mcu_int_event: 0x3108,
    swdef_mode: ap_chip::MT7915_SWDEF_MODE,
    pcie1_mac_int: ap_chip::MT_PCIE1_MAC_INT_ENABLE,
    dly_int: &[WFDMA0 + 0x2f0, WFDMA1 + 0x2f0],
    dbdc_from_bound: true,
};

/// MT7916's `mt7916_reg[]` rows (one engine).
const MT7916_AP: Ap = Ap {
    wfdma1: None,
    int1_status: 0xd8200,
    int1_mask: 0xd8204,
    mcu_int_event: 0x2108,
    swdef_mode: ap_chip::MT7916_SWDEF_MODE,
    pcie1_mac_int: ap_chip::MT_PCIE1_MAC_INT_ENABLE_MT7916,
    dly_int: &[WFDMA0 + 0x2f0, WFDMA0 + 0x2f4, WFDMA0 + 0x2f8],
    dbdc_from_bound: false,
};

#[allow(clippy::too_many_arguments)]
const fn mt7915_family(
    name: &'static str,
    chip_id: u16,
    layout: &Layout,
    irq: IrqMap,
    prefetch: &'static [(usize, u32)],
    remap: Remap,
    wfsys: Wfsys,
    ap: &'static Ap,
) -> Chip {
    Chip {
        name,
        chip_id,
        family: Family::Mt7915,
        caps: Caps(Caps::WA.0 | Caps::MCU_CMD_SER.0),
        layout: *layout,
        irq,
        prefetch,
        patch: "",
        ram_wm: "",
        ram_wa: None,
        remap,
        wfsys,
        pcie_mac_int: ap_chip::MT_PCIE_MAC_INT_ENABLE,
        pcie_mac_pm: 0,
        patch_start: &[0x20_0000],
        connac2: false,
        parse: Parse::Mt7915,
        // mt7915_mcu_set_timeout(): 5 s by default.
        mcu_timeout: s(5),
        // mt7915_mcu_ops.max_retry.
        mcu_retries: 1,
        fw_ready: FwReady::TopMisc,
        wfdma: WfdmaSetup::None,
        cb_patch: None,
        phy_ram: None,
        ap: Some(ap),
    }
}

/// MT7915 (`0x7915`): `mt7915_reg[]` interrupt registers, two engines.
pub const MT7915: Chip = Chip {
    patch: "mediatek/mt7915_rom_patch.bin",
    ram_wm: "mediatek/mt7915_wm.bin",
    ram_wa: Some("mediatek/mt7915_wa.bin"),
    ..mt7915_family(
        "mt7915",
        0x7915,
        &MT7915_LAYOUT,
        mt7915_irq(&MT7915_LAYOUT, 0xd7014, 0xd7010, 0xd51f0),
        MT7915_PREFETCH,
        MT7915_REMAP,
        Wfsys::TopPwr,
        &MT7915_AP,
    )
};

/// MT7916 (`0x7906`): `mt7916_reg[]` interrupt registers, one engine.
pub const MT7916: Chip = Chip {
    patch: "mediatek/mt7916_rom_patch.bin",
    ram_wm: "mediatek/mt7916_wm.bin",
    ram_wa: Some("mediatek/mt7916_wa.bin"),
    ..mt7915_family(
        "mt7916",
        0x7906,
        &MT7916_LAYOUT,
        mt7915_irq(&MT7916_LAYOUT, 0xd4204, 0xd4200, 0xd41f0),
        MT7916_PREFETCH,
        MT7916_REMAP,
        Wfsys::SubsysRst,
        &MT7916_AP,
    )
};

/// Every row.
pub const ALL: &[&Chip] = &[
    &MT7921, &MT7920, &MT7922, &MT7902, &MT7925, &MT7927, &MT7928, &MT7915, &MT7916,
];

impl Chip {
    /// `mt7921_pci_probe()`: the row for what `MT_HW_CHIPID` and
    /// `MT_HW_BOUND` read on a chip the PCI table bound as `self` (an
    /// MT7961 die with `MT_HW_BOUND` bit 7 is an MT7920; an MT7902 can
    /// only be recognised this way). Other families keep their row.
    #[must_use]
    pub fn identify(&'static self, chip_id: u32, bound: u32) -> &'static Self {
        if self.family != Family::Mt792x {
            return self;
        }
        let id = chip_id as u16;
        if id == 0x7961 && self.caps.contains(Caps::HW_BOUND) && bound & (1 << 7) != 0 {
            return &MT7920;
        }
        match id {
            0x7961 => &MT7921,
            0x7922 => &MT7922,
            0x7902 => &MT7902,
            0x7920 => &MT7920,
            _ => self,
        }
    }

    /// Does `mt76_connac_mcu_init_download()` send `PATCH_START_REQ` for
    /// a download to `addr`?
    #[must_use]
    pub fn is_patch_start(&self, addr: u32) -> bool {
        self.patch_start.contains(&addr)
    }

    /// The BAR0 size the chip decodes.
    #[must_use]
    pub const fn bar_size(&self) -> usize {
        self.remap.bar as usize
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn mt7921_layout_matches_linux() {
        let l = MT7921.layout;
        assert_eq!(l.mcu_wm.base, regs::MT_TX_RING_BASE + 17 * 0x10);
        assert_eq!(l.fwdl.base, regs::MT_TX_RING_BASE + 16 * 0x10);
        assert_eq!(l.rx_mcu_wa.unwrap().base, regs::MT_WFDMA0_BASE + 0x540);
        assert_eq!(l.rx_data.base, regs::MT_RX_DATA_RING_BASE);
        assert_eq!(MT7921.irq.tx_all, (1 << 27) | 0x0007_fff0);
        assert_eq!(
            MT7921.irq.all(),
            (1 << 27) | 0x0007_fff0 | 0b101 | (1 << 22) | (1 << 29)
        );
        assert_eq!(MT7902.layout.mcu_wm.ring, 15);
        assert_eq!(MT7902.irq.rx_all(), 0b101);
        assert!(MT7921.is_patch_start(0x90_0000));
        assert!(!MT7921.is_patch_start(0x10_0000));
    }

    #[test]
    fn mt7915_layouts_match_linux() {
        // MT_MCUQ_RING_BASE(WM) = WFDMA1 + 0x300 + 17 * 0x10.
        assert_eq!(MT7915.layout.mcu_wm.base, 0xd5410);
        assert_eq!(MT7915.layout.mcu_wa.unwrap().base, 0xd5440);
        assert_eq!(MT7915.layout.rx_data.base, 0xd4500);
        assert_eq!(MT7916.layout.rx_data.base, 0xd4540);
        assert_eq!(MT7916.layout.rx_main_wa.unwrap().base, 0xd4520);
        // mt7915_dma_start(): RX_DONE_MCU | TX_DONE_MCU | MCU_CMD | band 0.
        assert_eq!(
            MT7915.irq.all(),
            0b11 | (1 << 27) | (1 << 15) | (1 << 26) | (1 << 29) | (1 << 16)
        );
        assert_eq!(
            MT7916.irq.all(),
            0b111 | (1 << 27) | (1 << 25) | (1 << 26) | (1 << 29) | (1 << 22)
        );
        assert_eq!(MT7925.layout.mcu_wm.base, 0xd43f0);
        assert!(MT7925.is_patch_start(0xe000_2800));
        assert_eq!(MT7925.bar_size(), 0x20_0000);
    }

    #[test]
    fn band1_layouts_match_linux() {
        // MT_TXQ_RING_BASE(1) = WFDMA1 + 0x300 + 19 * 0x10; MT_RXQ_RING_BASE(BAND1)
        // = WFDMA0 + 0x500 + 0x10; BAND1_WA = WFDMA1 + 0x500 + 2 * 0x10.
        let b = MT7915.layout.band1.unwrap();
        assert_eq!(
            (b.tx.base, b.rx.base, b.rx_wa.base),
            (0xd5430, 0xd4510, 0xd5520)
        );
        let h = b.placed(true);
        assert_eq!(
            (h.tx.base, h.rx.base, h.rx_wa.base),
            (0xd5430, 0xd8510, 0xd9520)
        );
        let b = MT7916.layout.band1.unwrap();
        assert_eq!(
            (b.tx.base, b.rx.base, b.rx_wa.base),
            (0xd4430, 0xd4550, 0xd4530)
        );
        // MT_INT_BAND1_RX_DONE: BAND1 | BAND1_WA | MAIN_WA.
        assert_eq!(MT7915.irq.rx_band1, (1 << 17) | (1 << 2));
        assert_eq!(MT7916.irq.rx_band1, (1 << 23) | (1 << 3) | (1 << 2));
        assert_eq!(
            MT7915.irq.with_band1(),
            MT7915.irq.all() | (1 << 17) | (1 << 2)
        );
        assert!(MT7921.layout.band1.is_none() && MT7925.layout.band1.is_none());
        assert_eq!(MT7921.irq.with_band1(), MT7921.irq.all());
    }

    #[test]
    fn connac3_rows_match_linux() {
        // mt7927_dma_layout: data ring 4, events 6, DATA2 7 as MT_RXQ_MCU_WA.
        let l = MT7927.layout;
        assert_eq!((l.rx_data.ring, l.rx_mcu.ring), (4, 6));
        assert_eq!(l.rx_mcu_wa.unwrap().base, 0xd4570);
        assert_eq!(MT7927.irq.rx_all(), (1 << 12) | (1 << 14) | (1 << 15));
        assert_eq!(MT7927.irq.tx_all, MT7925.irq.tx_all);
        // mt7928_dma_layout: data ring 0, WM2 (transmit done) 1, events 3.
        let l = MT7928.layout;
        assert_eq!(
            (l.rx_data.ring, l.rx_mcu_wa.unwrap().ring, l.rx_mcu.ring),
            (0, 1, 3)
        );
        assert_eq!(MT7928.irq.rx_all(), 0b1011);
        assert!(MT7928.is_patch_start(0xe000_2000) && !MT7928.is_patch_start(0xe000_2800));
        assert!(MT7927.is_patch_start(0xe000_2800));
        assert!(MT7928.cb_patch.is_some() && MT7927.cb_patch.is_none());
        // MT7928's PCIe MAC through its fixed map (`CB PCIe`).
        let at = crate::remap::route(&MT7928.remap, MT7928.pcie_mac_int);
        assert_eq!(
            at,
            crate::remap::Route::Bar(regs::MT7928_PCIE_MAC_INT_ENABLE.offset as u32)
        );
        // Its DMASHDL_LITE block lands on the BAR's array.
        let at = crate::remap::route(&MT7928.remap, regs::connac3_chip::MT_DMASHDL_LITE_BASE);
        assert_eq!(
            at,
            crate::remap::Route::Bar(regs::MT_DMASHDL_LITE.offset as u32)
        );
        assert_eq!(MT7927.identify(0x6639, 0).name, "mt7927");
    }

    #[test]
    fn identify() {
        assert_eq!(MT7921.identify(0x7961, 0).name, "mt7921");
        assert_eq!(MT7921.identify(0x7961, 1 << 7).name, "mt7920");
        assert_eq!(MT7921.identify(0x7902, 0).name, "mt7902");
        assert_eq!(MT7922.identify(0x7922, 1 << 7).name, "mt7922");
        assert_eq!(MT7915.identify(0x7915, 0).name, "mt7915");
        assert_eq!(MT7925.identify(0x7961, 0).name, "mt7925");
    }

    #[test]
    fn rings_do_not_collide() {
        for c in ALL {
            let l = c.layout;
            let mut bases = std::vec![
                l.tx_data.base,
                l.mcu_wm.base,
                l.fwdl.base,
                l.rx_mcu.base,
                l.rx_data.base
            ];
            bases.extend(l.mcu_wa.map(|r| r.base));
            bases.extend(l.rx_mcu_wa.map(|r| r.base));
            bases.extend(l.rx_main_wa.map(|r| r.base));
            if let Some(b) = l.band1 {
                bases.extend([b.tx.base, b.rx.base, b.rx_wa.base]);
                let h = b.placed(true);
                assert_eq!(h.tx, b.tx);
                bases.extend([h.rx.base, h.rx_wa.base]);
            }
            let n = bases.len();
            bases.sort_unstable();
            bases.dedup();
            assert_eq!(bases.len(), n, "{}", c.name);
        }
    }

    /// Every prefetch row is an `EXT_CTRL` register of an engine the chip
    /// has (or, on MT7927, one of `MT_WFDMA_PREFETCH_CFG0..3`), and no row is
    /// written twice.
    #[test]
    fn prefetch_rows_are_ext_ctrl_registers() {
        let cfg = regs::MT_WFDMA_PREFETCH_CFG.offset;
        for c in ALL {
            let mut seen = std::vec::Vec::new();
            for &(r, _) in c.prefetch {
                if c.wfdma == WfdmaSetup::Mt7927 && (cfg..cfg + 16).contains(&r) {
                    continue;
                }
                let engine = r & !0xfff;
                assert!(matches!(r & 0xfff, 0x600..=0x6ff), "{} {r:#x}", c.name);
                let ok = engine == WFDMA0 || c.ap.and_then(|a| a.wfdma1) == Some(engine);
                assert!(ok, "{} {r:#x}", c.name);
                assert!(!seen.contains(&r));
                seen.push(r);
            }
        }
    }
}
