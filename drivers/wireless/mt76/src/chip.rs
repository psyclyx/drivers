//! What Linux knows about each chip, as rows: the DMA layout
//! (`mt7921_dma_init()`'s `struct mt7921_dma_layout`, `mt7915_dma_config()`),
//! the interrupt map (`struct mt792x_irq_map`, `mt7915/regs.h`), the
//! prefetch table (`mt792x_dma_prefetch()`), the firmware names
//! (`mt792x.h`, `mt7915.h`), the remap rules, the response parser and the
//! MCU timeout. Code reads the row; it never asks `is_mt7902()`.

use core::time::Duration;

use hw::time::s;

use crate::regs::{self, RingRegs, int, prefetch};
use crate::remap::{MT7921_REMAP, Remap};
use crate::wire::mcu::Parse;

/// The two driver families of this crate.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum Family {
    /// `mt7921e` (`mt792x_*`): connac2 client chips, one WFDMA, the WM
    /// processor.
    Mt792x,
    /// `mt7915e`: connac2 AP chips, WM and WA processors.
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
    /// WA's on MT7915. Absent on MT7902.
    pub rx_mcu_wa: Option<RingSpec>,
    /// `MT_RXQ_MAIN`: band 0 data.
    pub rx_data: RingSpec,
    /// `MT_RX_BUF_SIZE`: the receive buffer Linux posts.
    pub rx_buf: u32,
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
    /// `tx.all_complete_mask`.
    pub tx_all: u32,
    /// `tx.mcu_complete_mask`.
    pub tx_mcu: u32,
    /// `rx.data_complete_mask`.
    pub rx_data: u32,
    /// `rx.wm_complete_mask`.
    pub rx_wm: u32,
    /// `rx.wm2_complete_mask` (0 on MT7902).
    pub rx_wm2: u32,
}

impl IrqMap {
    /// `rx.all_complete_mask`.
    #[must_use]
    pub const fn rx_all(&self) -> u32 {
        self.rx_data | self.rx_wm | self.rx_wm2
    }
    /// What `mt792x_dma_enable()` enables: every ring plus `MT_INT_MCU_CMD`.
    #[must_use]
    pub const fn all(&self) -> u32 {
        self.tx_all | self.rx_all() | int::MCU_CMD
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
    }
}

/// One chip's row.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct Chip {
    /// The chip's name.
    pub name: &'static str,
    /// `mt76_chip()`: the id `MT_HW_CHIPID` reads.
    pub chip_id: u16,
    /// The driver family.
    pub family: Family,
    /// Behaviours.
    pub caps: Caps,
    /// The rings.
    pub layout: Layout,
    /// The interrupt map.
    pub irq: IrqMap,
    /// `mt792x_dma_prefetch()`: `(register, PREFETCH(base, depth))`.
    pub prefetch: &'static [(usize, u32)],
    /// The ROM patch file (`*_ROM_PATCH`).
    pub patch: &'static str,
    /// The WM RAM file (`*_FIRMWARE_WM`).
    pub ram_wm: &'static str,
    /// The WA RAM file (`*_FIRMWARE_WA`).
    pub ram_wa: Option<&'static str>,
    /// Chip address → BAR offset; `None` where not implemented.
    pub remap: Option<Remap>,
    /// `MT_WFSYS_SW_RST_B`'s chip address.
    pub wfsys_rst: u32,
    /// Download addresses `mt76_connac_mcu_init_download()` sends as
    /// `PATCH_START_REQ` (everything else is `TARGET_ADDRESS_LEN_REQ`).
    pub patch_start: &'static [u32],
    /// `is_connac2()`: the patch and RAM encryption rules.
    pub connac2: bool,
    /// The response parser.
    pub parse: Parse,
    /// `mcu.timeout` after `mcu_skb_send_msg`.
    pub mcu_timeout: Duration,
    /// `mcu_ops->max_retry`: resends after a timed-out response.
    pub mcu_retries: u32,
    /// How the firmware reports it is up.
    pub fw_ready: FwReady,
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
    rx_data: rx(WFDMA0, 2, 1536, int::RX_DONE_2),
    rx_buf: 2048,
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
        remap: Some(MT7921_REMAP),
        wfsys_rst: regs::chip::MT_WFSYS_SW_RST_B,
        patch_start: CONNAC2_PATCH_START,
        connac2: true,
        parse: Parse::Mt7921,
        // mt7921_mcu_send_message(): `mdev->mcu.timeout = 3 * HZ`.
        mcu_timeout: s(3),
        mcu_retries: 0,
        fw_ready: FwReady::ConnOnMisc,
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

/// `mt7915_dma_config()` for MT7915: the MCU rings and the WA receive
/// rings on WFDMA1, band 0 receive on WFDMA0.
const MT7915_LAYOUT: Layout = Layout {
    tx_data: tx(WFDMA1, 18, 2048, 1 << 30),
    mcu_wm: tx(WFDMA1, 17, 256, 1 << 27),
    fwdl: tx(WFDMA1, 16, 128, 1 << 26),
    mcu_wa: Some(tx(WFDMA1, 20, 256, 1 << 15)),
    rx_mcu: rx(WFDMA1, 0, 512, 1 << 0),
    rx_mcu_wa: Some(rx(WFDMA1, 1, 512, 1 << 1)),
    rx_data: rx(WFDMA0, 0, 1536, 1 << 16),
    rx_buf: 2048,
};

/// `mt7915_dma_config()` for MT7916: everything on WFDMA0.
const MT7916_LAYOUT: Layout = Layout {
    tx_data: tx(WFDMA0, 18, 2048, 1 << 30),
    mcu_wm: tx(WFDMA0, 17, 256, 1 << 27),
    fwdl: tx(WFDMA0, 16, 128, 1 << 26),
    mcu_wa: Some(tx(WFDMA0, 20, 256, 1 << 25)),
    rx_mcu: rx(WFDMA0, 0, 512, 1 << 0),
    rx_mcu_wa: Some(rx(WFDMA0, 1, 512, 1 << 1)),
    rx_data: rx(WFDMA0, 4, 1536, 1 << 22),
    rx_buf: 2048,
};

const fn mt7915_irq(layout: &Layout, enable: usize, status: usize, mcu_cmd: usize) -> IrqMap {
    let wa = match layout.mcu_wa {
        Some(r) => r.int,
        None => 0,
    };
    IrqMap {
        enable,
        status,
        mcu_cmd,
        tx_all: layout.tx_data.int | layout.mcu_wm.int | layout.fwdl.int | wa,
        tx_mcu: layout.mcu_wm.int | layout.fwdl.int | wa,
        rx_data: layout.rx_data.int,
        rx_wm: layout.rx_mcu.int,
        rx_wm2: match layout.rx_mcu_wa {
            Some(r) => r.int,
            None => 0,
        },
    }
}

const fn mt7915_family(name: &'static str, chip_id: u16, layout: Layout, irq: IrqMap) -> Chip {
    Chip {
        name,
        chip_id,
        family: Family::Mt7915,
        caps: Caps(Caps::WA.0 | Caps::MCU_CMD_SER.0),
        layout,
        irq,
        prefetch: &[],
        patch: "",
        ram_wm: "",
        ram_wa: None,
        remap: None,
        wfsys_rst: regs::chip::MT_WFSYS_SW_RST_B,
        patch_start: &[0x20_0000],
        connac2: false,
        parse: Parse::Mt7915,
        // mt7915_mcu_set_timeout(): 5 s by default.
        mcu_timeout: s(5),
        // mt7915_mcu_ops.max_retry.
        mcu_retries: 1,
        fw_ready: FwReady::TopMisc,
    }
}

/// MT7915 (`0x7915`): `mt7915_reg[]` interrupt registers.
pub const MT7915: Chip = Chip {
    patch: "mediatek/mt7915_rom_patch.bin",
    ram_wm: "mediatek/mt7915_wm.bin",
    ram_wa: Some("mediatek/mt7915_wa.bin"),
    ..mt7915_family(
        "mt7915",
        0x7915,
        MT7915_LAYOUT,
        mt7915_irq(&MT7915_LAYOUT, 0xd7014, 0xd7010, 0xd51f0),
    )
};

/// MT7916 (`0x7906`): `mt7916_reg[]` interrupt registers.
pub const MT7916: Chip = Chip {
    patch: "mediatek/mt7916_rom_patch.bin",
    ram_wm: "mediatek/mt7916_wm.bin",
    ram_wa: Some("mediatek/mt7916_wa.bin"),
    ..mt7915_family(
        "mt7916",
        0x7906,
        MT7916_LAYOUT,
        mt7915_irq(&MT7916_LAYOUT, 0xd4204, 0xd4200, 0xd41f0),
    )
};

/// Every row.
pub const ALL: &[&Chip] = &[&MT7921, &MT7920, &MT7922, &MT7902, &MT7915, &MT7916];

impl Chip {
    /// `mt7921_pci_probe()`: the row for what `MT_HW_CHIPID` and
    /// `MT_HW_BOUND` read on a chip the PCI table bound as `self` (an
    /// MT7961 die with `MT_HW_BOUND` bit 7 is an MT7920; an MT7902 can
    /// only be recognised this way).
    #[must_use]
    pub fn identify(&'static self, chip_id: u32, bound: u32) -> &'static Self {
        let id = chip_id as u16;
        if id == 0x7961 && self.caps.contains(Caps::HW_BOUND) && bound & (1 << 7) != 0 {
            return &MT7920;
        }
        match id {
            0x7961 if self.family == Family::Mt792x => &MT7921,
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
    fn identify() {
        assert_eq!(MT7921.identify(0x7961, 0).name, "mt7921");
        assert_eq!(MT7921.identify(0x7961, 1 << 7).name, "mt7920");
        assert_eq!(MT7921.identify(0x7902, 0).name, "mt7902");
        assert_eq!(MT7922.identify(0x7922, 1 << 7).name, "mt7922");
        assert_eq!(MT7915.identify(0x7915, 0).name, "mt7915");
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
            let n = bases.len();
            bases.sort_unstable();
            bases.dedup();
            assert_eq!(bases.len(), n, "{}", c.name);
        }
    }
}
