//! Chip address → BAR0 offset: the pure half of register access on every
//! family (`__mt7921_reg_addr()`/`mt7921_reg_map_l1()`,
//! `__mt7915_reg_addr()`/`__mt7915_reg_remap_addr()`/`mt7915_reg_map_l1()`
//! /`mt7915_reg_map_l2()`, `__mt7925_reg_addr()`/`mt7925_reg_map_l1()`/
//! `mt7925_reg_map_l2()`).
//!
//! The chip's registers live in a 32-bit address space; BAR0 is a window
//! of it (1 MiB on MT7921/MT7915/MT7916, 2 MiB on MT7925). An address
//! below the chip's `direct` limit is a BAR offset. Otherwise the first row
//! of the chip's fixed map whose window contains it translates it; failing
//! that, an address in one of the L1 ranges goes through the L1 window
//! (the driver writes the upper half to the L1 selector, reads it back "to
//! push the write", and accesses the window plus the lower half); anything
//! else goes through the chip's L2 path (MT7915: a 4 KiB window at BAR 0
//! selected by `MT_HIF_REMAP_L2`; MT7916: a 64 KiB window at `0x40000`;
//! MT7925: the L1 window pointed at `0x18500000` and the address written
//! to `MT_HIF_REMAP_L2`) or, on MT7921, is unreachable.
//!
//! Every path is a [`Route`]: a BAR offset, or "program this selector,
//! then access that offset". The driver performs it; the model decodes
//! the same registers from the device side.
//!
//! MT7921's and MT7925's table check is `ofs > size` (the byte just past a
//! window still matches it); MT7915's is `ofs >= size`. [`SizeRule`] keeps
//! each as Linux wrote it.
//!
//! One consequence Kani found: with the inclusive bound, MT7921's
//! `CONN_INFRA` row (`0x7c000000` → `0xf0000`, 64 KiB) translates
//! `0x7c010000` to BAR offset `0x100000`, one past the 1 MiB BAR. Here a
//! translation outside BAR0 is not a fixed-map hit; that address then
//! takes the L1 window, which covers it.

use crate::regs::{BAR_SIZE, MT_HIF_REMAP_BASE_L1};

/// One `struct mt76_connac_reg_map` row: `size` bytes of chip space at
/// `phys` appear at BAR offset `maps`.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct MapRow {
    /// Chip address of the window.
    pub phys: u32,
    /// BAR offset it appears at.
    pub maps: u32,
    /// Window size.
    pub size: u32,
}

/// How a row's size bounds its window.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum SizeRule {
    /// `ofs > size` rejects (MT7921, MT7925: `size + 1` bytes match).
    Inclusive,
    /// `ofs >= size` rejects (MT7915, MT7916).
    Exclusive,
}

/// A chip's fixed map.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct FixedMap {
    /// The rows, searched in order.
    pub rows: &'static [MapRow],
    /// How their sizes bound them.
    pub rule: SizeRule,
}

const fn row(phys: u32, maps: u32, size: u32) -> MapRow {
    MapRow { phys, maps, size }
}

/// `__mt7921_reg_addr()`'s `fixed_map` (MT7921, MT7922, MT7920, MT7902).
pub const MT7921_FIXED_MAP: FixedMap = FixedMap {
    rule: SizeRule::Inclusive,
    rows: &[
        row(0x820d_0000, 0x30000, 0x10000), // WF_LMAC_TOP (WF_WTBLON)
        row(0x820e_d000, 0x24800, 0x00800), // WF_LMAC_TOP BN0 (WF_MIB)
        row(0x820e_4000, 0x21000, 0x00400), // WF_LMAC_TOP BN0 (WF_TMAC)
        row(0x820e_7000, 0x21e00, 0x00200), // WF_LMAC_TOP BN0 (WF_DMA)
        row(0x820e_b000, 0x24200, 0x00400), // WF_LMAC_TOP BN0 (WF_LPON)
        row(0x820e_2000, 0x20800, 0x00400), // WF_LMAC_TOP BN0 (WF_AGG)
        row(0x820e_3000, 0x20c00, 0x00400), // WF_LMAC_TOP BN0 (WF_ARB)
        row(0x820e_5000, 0x21400, 0x00800), // WF_LMAC_TOP BN0 (WF_RMAC)
        row(0x0040_0000, 0x80000, 0x10000), // WF_MCU_SYSRAM
        row(0x0041_0000, 0x90000, 0x10000), // WF_MCU_SYSRAM (configure register)
        row(0x4000_0000, 0x70000, 0x10000), // WF_UMAC_SYSRAM
        row(0x5400_0000, 0x02000, 0x01000), // WFDMA PCIE0 MCU DMA0
        row(0x5500_0000, 0x03000, 0x01000), // WFDMA PCIE0 MCU DMA1
        row(0x5800_0000, 0x06000, 0x01000), // WFDMA PCIE1 MCU DMA0 (MEM_DMA)
        row(0x5900_0000, 0x07000, 0x01000), // WFDMA PCIE1 MCU DMA1
        row(0x7c00_0000, 0xf0000, 0x10000), // CONN_INFRA
        row(0x7c02_0000, 0xd0000, 0x10000), // CONN_INFRA, WFDMA
        row(0x7c06_0000, 0xe0000, 0x10000), // CONN_INFRA, conn_host_csr_top
        row(0x8002_0000, 0xb0000, 0x10000), // WF_TOP_MISC_OFF
        row(0x8102_0000, 0xc0000, 0x10000), // WF_TOP_MISC_ON
        row(0x820c_0000, 0x08000, 0x04000), // WF_UMAC_TOP (PLE)
        row(0x820c_8000, 0x0c000, 0x02000), // WF_UMAC_TOP (PSE)
        row(0x820c_c000, 0x0e000, 0x01000), // WF_UMAC_TOP (PP)
        row(0x820c_d000, 0x0f000, 0x01000), // WF_MDP_TOP
        row(0x7403_0000, 0x10000, 0x10000), // PCIE_MAC_IREG
        row(0x820c_e000, 0x21c00, 0x00200), // WF_LMAC_TOP (WF_SEC)
        row(0x820c_f000, 0x22000, 0x01000), // WF_LMAC_TOP (WF_PF)
        row(0x820e_0000, 0x20000, 0x00400), // WF_LMAC_TOP BN0 (WF_CFG)
        row(0x820e_1000, 0x20400, 0x00200), // WF_LMAC_TOP BN0 (WF_TRB)
        row(0x820e_9000, 0x23400, 0x00200), // WF_LMAC_TOP BN0 (WF_WTBLOFF)
        row(0x820e_a000, 0x24000, 0x00200), // WF_LMAC_TOP BN0 (WF_ETBF)
        row(0x820e_c000, 0x24600, 0x00200), // WF_LMAC_TOP BN0 (WF_INT)
        row(0x820f_0000, 0xa0000, 0x00400), // WF_LMAC_TOP BN1 (WF_CFG)
        row(0x820f_1000, 0xa0600, 0x00200), // WF_LMAC_TOP BN1 (WF_TRB)
        row(0x820f_2000, 0xa0800, 0x00400), // WF_LMAC_TOP BN1 (WF_AGG)
        row(0x820f_3000, 0xa0c00, 0x00400), // WF_LMAC_TOP BN1 (WF_ARB)
        row(0x820f_4000, 0xa1000, 0x00400), // WF_LMAC_TOP BN1 (WF_TMAC)
        row(0x820f_5000, 0xa1400, 0x00800), // WF_LMAC_TOP BN1 (WF_RMAC)
        row(0x820f_7000, 0xa1e00, 0x00200), // WF_LMAC_TOP BN1 (WF_DMA)
        row(0x820f_9000, 0xa3400, 0x00200), // WF_LMAC_TOP BN1 (WF_WTBLOFF)
        row(0x820f_a000, 0xa4000, 0x00200), // WF_LMAC_TOP BN1 (WF_ETBF)
        row(0x820f_b000, 0xa4200, 0x00400), // WF_LMAC_TOP BN1 (WF_LPON)
        row(0x820f_c000, 0xa4600, 0x00200), // WF_LMAC_TOP BN1 (WF_INT)
        row(0x820f_d000, 0xa4800, 0x00800), // WF_LMAC_TOP BN1 (WF_MIB)
    ],
};

/// `mt7915_reg_map[]` (MT7915).
pub const MT7915_FIXED_MAP: FixedMap = FixedMap {
    rule: SizeRule::Exclusive,
    rows: &[
        row(0x0040_0000, 0x80000, 0x10000), // WF_MCU_SYSRAM
        row(0x0041_0000, 0x90000, 0x10000), // WF_MCU_SYSRAM (configure regs)
        row(0x4000_0000, 0x70000, 0x10000), // WF_UMAC_SYSRAM
        row(0x5400_0000, 0x02000, 0x01000), // WFDMA PCIE0 MCU DMA0
        row(0x5500_0000, 0x03000, 0x01000), // WFDMA PCIE0 MCU DMA1
        row(0x5800_0000, 0x06000, 0x01000), // WFDMA PCIE1 MCU DMA0 (MEM_DMA)
        row(0x5900_0000, 0x07000, 0x01000), // WFDMA PCIE1 MCU DMA1
        row(0x7c00_0000, 0xf0000, 0x10000), // CONN_INFRA
        row(0x7c02_0000, 0xd0000, 0x10000), // CONN_INFRA, WFDMA
        row(0x8002_0000, 0xb0000, 0x10000), // WF_TOP_MISC_OFF
        row(0x8102_0000, 0xc0000, 0x10000), // WF_TOP_MISC_ON
        row(0x820c_0000, 0x08000, 0x04000), // WF_UMAC_TOP (PLE)
        row(0x820c_8000, 0x0c000, 0x02000), // WF_UMAC_TOP (PSE)
        row(0x820c_c000, 0x0e000, 0x02000), // WF_UMAC_TOP (PP)
        row(0x820c_e000, 0x21c00, 0x00200), // WF_LMAC_TOP (WF_SEC)
        row(0x820c_f000, 0x22000, 0x01000), // WF_LMAC_TOP (WF_PF)
        row(0x820d_0000, 0x30000, 0x10000), // WF_LMAC_TOP (WF_WTBLON)
        row(0x820e_0000, 0x20000, 0x00400), // WF_LMAC_TOP BN0 (WF_CFG)
        row(0x820e_1000, 0x20400, 0x00200), // WF_LMAC_TOP BN0 (WF_TRB)
        row(0x820e_2000, 0x20800, 0x00400), // WF_LMAC_TOP BN0 (WF_AGG)
        row(0x820e_3000, 0x20c00, 0x00400), // WF_LMAC_TOP BN0 (WF_ARB)
        row(0x820e_4000, 0x21000, 0x00400), // WF_LMAC_TOP BN0 (WF_TMAC)
        row(0x820e_5000, 0x21400, 0x00800), // WF_LMAC_TOP BN0 (WF_RMAC)
        row(0x820e_7000, 0x21e00, 0x00200), // WF_LMAC_TOP BN0 (WF_DMA)
        row(0x820e_9000, 0x23400, 0x00200), // WF_LMAC_TOP BN0 (WF_WTBLOFF)
        row(0x820e_a000, 0x24000, 0x00200), // WF_LMAC_TOP BN0 (WF_ETBF)
        row(0x820e_b000, 0x24200, 0x00400), // WF_LMAC_TOP BN0 (WF_LPON)
        row(0x820e_c000, 0x24600, 0x00200), // WF_LMAC_TOP BN0 (WF_INT)
        row(0x820e_d000, 0x24800, 0x00800), // WF_LMAC_TOP BN0 (WF_MIB)
        row(0x820f_0000, 0xa0000, 0x00400), // WF_LMAC_TOP BN1 (WF_CFG)
        row(0x820f_1000, 0xa0600, 0x00200), // WF_LMAC_TOP BN1 (WF_TRB)
        row(0x820f_2000, 0xa0800, 0x00400), // WF_LMAC_TOP BN1 (WF_AGG)
        row(0x820f_3000, 0xa0c00, 0x00400), // WF_LMAC_TOP BN1 (WF_ARB)
        row(0x820f_4000, 0xa1000, 0x00400), // WF_LMAC_TOP BN1 (WF_TMAC)
        row(0x820f_5000, 0xa1400, 0x00800), // WF_LMAC_TOP BN1 (WF_RMAC)
        row(0x820f_7000, 0xa1e00, 0x00200), // WF_LMAC_TOP BN1 (WF_DMA)
        row(0x820f_9000, 0xa3400, 0x00200), // WF_LMAC_TOP BN1 (WF_WTBLOFF)
        row(0x820f_a000, 0xa4000, 0x00200), // WF_LMAC_TOP BN1 (WF_ETBF)
        row(0x820f_b000, 0xa4200, 0x00400), // WF_LMAC_TOP BN1 (WF_LPON)
        row(0x820f_c000, 0xa4600, 0x00200), // WF_LMAC_TOP BN1 (WF_INT)
        row(0x820f_d000, 0xa4800, 0x00800), // WF_LMAC_TOP BN1 (WF_MIB)
    ],
};

/// `mt7916_reg_map[]` (MT7916).
pub const MT7916_FIXED_MAP: FixedMap = FixedMap {
    rule: SizeRule::Exclusive,
    rows: &[
        row(0x5400_0000, 0x02000, 0x01000), // WFDMA_0 (PCIE0 MCU DMA0)
        row(0x5500_0000, 0x03000, 0x01000), // WFDMA_1 (PCIE0 MCU DMA1)
        row(0x5600_0000, 0x04000, 0x01000), // WFDMA_2 (Reserved)
        row(0x5700_0000, 0x05000, 0x01000), // WFDMA_3 (MCU wrap CR)
        row(0x5800_0000, 0x06000, 0x01000), // WFDMA_4 (PCIE1 MCU DMA0)
        row(0x5900_0000, 0x07000, 0x01000), // WFDMA_5 (PCIE1 MCU DMA1)
        row(0x820c_0000, 0x08000, 0x04000), // WF_UMAC_TOP (PLE)
        row(0x820c_8000, 0x0c000, 0x02000), // WF_UMAC_TOP (PSE)
        row(0x820c_c000, 0x0e000, 0x02000), // WF_UMAC_TOP (PP)
        row(0x820e_0000, 0x20000, 0x00400), // WF_LMAC_TOP BN0 (WF_CFG)
        row(0x820e_1000, 0x20400, 0x00200), // WF_LMAC_TOP BN0 (WF_TRB)
        row(0x820e_2000, 0x20800, 0x00400), // WF_LMAC_TOP BN0 (WF_AGG)
        row(0x820e_3000, 0x20c00, 0x00400), // WF_LMAC_TOP BN0 (WF_ARB)
        row(0x820e_4000, 0x21000, 0x00400), // WF_LMAC_TOP BN0 (WF_TMAC)
        row(0x820e_5000, 0x21400, 0x00800), // WF_LMAC_TOP BN0 (WF_RMAC)
        row(0x820c_e000, 0x21c00, 0x00200), // WF_LMAC_TOP (WF_SEC)
        row(0x820e_7000, 0x21e00, 0x00200), // WF_LMAC_TOP BN0 (WF_DMA)
        row(0x820c_f000, 0x22000, 0x01000), // WF_LMAC_TOP (WF_PF)
        row(0x820e_9000, 0x23400, 0x00200), // WF_LMAC_TOP BN0 (WF_WTBLOFF)
        row(0x820e_a000, 0x24000, 0x00200), // WF_LMAC_TOP BN0 (WF_ETBF)
        row(0x820e_b000, 0x24200, 0x00400), // WF_LMAC_TOP BN0 (WF_LPON)
        row(0x820e_c000, 0x24600, 0x00200), // WF_LMAC_TOP BN0 (WF_INT)
        row(0x820e_d000, 0x24800, 0x00800), // WF_LMAC_TOP BN0 (WF_MIB)
        row(0x820c_a000, 0x26000, 0x02000), // WF_LMAC_TOP BN0 (WF_MUCOP)
        row(0x820d_0000, 0x30000, 0x10000), // WF_LMAC_TOP (WF_WTBLON)
        row(0x0040_0000, 0x80000, 0x10000), // WF_MCU_SYSRAM
        row(0x0041_0000, 0x90000, 0x10000), // WF_MCU_SYSRAM (configure cr)
        row(0x820f_0000, 0xa0000, 0x00400), // WF_LMAC_TOP BN1 (WF_CFG)
        row(0x820f_1000, 0xa0600, 0x00200), // WF_LMAC_TOP BN1 (WF_TRB)
        row(0x820f_2000, 0xa0800, 0x00400), // WF_LMAC_TOP BN1 (WF_AGG)
        row(0x820f_3000, 0xa0c00, 0x00400), // WF_LMAC_TOP BN1 (WF_ARB)
        row(0x820f_4000, 0xa1000, 0x00400), // WF_LMAC_TOP BN1 (WF_TMAC)
        row(0x820f_5000, 0xa1400, 0x00800), // WF_LMAC_TOP BN1 (WF_RMAC)
        row(0x820f_7000, 0xa1e00, 0x00200), // WF_LMAC_TOP BN1 (WF_DMA)
        row(0x820f_9000, 0xa3400, 0x00200), // WF_LMAC_TOP BN1 (WF_WTBLOFF)
        row(0x820f_a000, 0xa4000, 0x00200), // WF_LMAC_TOP BN1 (WF_ETBF)
        row(0x820f_b000, 0xa4200, 0x00400), // WF_LMAC_TOP BN1 (WF_LPON)
        row(0x820f_c000, 0xa4600, 0x00200), // WF_LMAC_TOP BN1 (WF_INT)
        row(0x820f_d000, 0xa4800, 0x00800), // WF_LMAC_TOP BN1 (WF_MIB)
        row(0x820c_4000, 0xa8000, 0x01000), // WF_LMAC_TOP (WF_UWTBL)
        row(0x820b_0000, 0xae000, 0x01000), // [APB2] WFSYS_ON
        row(0x8002_0000, 0xb0000, 0x10000), // WF_TOP_MISC_OFF
        row(0x8102_0000, 0xc0000, 0x10000), // WF_TOP_MISC_ON
    ],
};

/// `__mt7925_reg_addr()`'s `default_fixed_map` (MT7925).
#[allow(clippy::unreadable_literal)] // Linux's table, digit for digit.
pub const MT7925_FIXED_MAP: FixedMap = FixedMap {
    rule: SizeRule::Inclusive,
    rows: &[
        row(0x830c_0000, 0x000000, 0x0001000), // WF_MCU_BUS_CR_REMAP
        row(0x5400_0000, 0x002000, 0x0001000), // WFDMA PCIE0 MCU DMA0
        row(0x5500_0000, 0x003000, 0x0001000), // WFDMA PCIE0 MCU DMA1
        row(0x5600_0000, 0x004000, 0x0001000), // WFDMA reserved
        row(0x5700_0000, 0x005000, 0x0001000), // WFDMA MCU wrap CR
        row(0x5800_0000, 0x006000, 0x0001000), // WFDMA PCIE1 MCU DMA0 (MEM_DMA)
        row(0x5900_0000, 0x007000, 0x0001000), // WFDMA PCIE1 MCU DMA1
        row(0x820c_0000, 0x008000, 0x0004000), // WF_UMAC_TOP (PLE)
        row(0x820c_8000, 0x00c000, 0x0002000), // WF_UMAC_TOP (PSE)
        row(0x820c_c000, 0x00e000, 0x0002000), // WF_UMAC_TOP (PP)
        row(0x7403_0000, 0x010000, 0x0001000), // PCIe MAC
        row(0x820e_0000, 0x020000, 0x0000400), // WF_LMAC_TOP BN0 (WF_CFG)
        row(0x820e_1000, 0x020400, 0x0000200), // WF_LMAC_TOP BN0 (WF_TRB)
        row(0x820e_2000, 0x020800, 0x0000400), // WF_LMAC_TOP BN0 (WF_AGG)
        row(0x820e_3000, 0x020c00, 0x0000400), // WF_LMAC_TOP BN0 (WF_ARB)
        row(0x820e_4000, 0x021000, 0x0000400), // WF_LMAC_TOP BN0 (WF_TMAC)
        row(0x820e_5000, 0x021400, 0x0000800), // WF_LMAC_TOP BN0 (WF_RMAC)
        row(0x820c_e000, 0x021c00, 0x0000200), // WF_LMAC_TOP (WF_SEC)
        row(0x820e_7000, 0x021e00, 0x0000200), // WF_LMAC_TOP BN0 (WF_DMA)
        row(0x820c_f000, 0x022000, 0x0001000), // WF_LMAC_TOP (WF_PF)
        row(0x820e_9000, 0x023400, 0x0000200), // WF_LMAC_TOP BN0 (WF_WTBLOFF)
        row(0x820e_a000, 0x024000, 0x0000200), // WF_LMAC_TOP BN0 (WF_ETBF)
        row(0x820e_b000, 0x024200, 0x0000400), // WF_LMAC_TOP BN0 (WF_LPON)
        row(0x820e_c000, 0x024600, 0x0000200), // WF_LMAC_TOP BN0 (WF_INT)
        row(0x820e_d000, 0x024800, 0x0000800), // WF_LMAC_TOP BN0 (WF_MIB)
        row(0x820c_a000, 0x026000, 0x0002000), // WF_LMAC_TOP BN0 (WF_MUCOP)
        row(0x820d_0000, 0x030000, 0x0010000), // WF_LMAC_TOP (WF_WTBLON)
        row(0x4000_0000, 0x070000, 0x0010000), // WF_UMAC_SYSRAM
        row(0x0040_0000, 0x080000, 0x0010000), // WF_MCU_SYSRAM
        row(0x0041_0000, 0x090000, 0x0010000), // WF_MCU_SYSRAM (configure register)
        row(0x820f_0000, 0x0a0000, 0x0000400), // WF_LMAC_TOP BN1 (WF_CFG)
        row(0x820f_1000, 0x0a0600, 0x0000200), // WF_LMAC_TOP BN1 (WF_TRB)
        row(0x820f_2000, 0x0a0800, 0x0000400), // WF_LMAC_TOP BN1 (WF_AGG)
        row(0x820f_3000, 0x0a0c00, 0x0000400), // WF_LMAC_TOP BN1 (WF_ARB)
        row(0x820f_4000, 0x0a1000, 0x0000400), // WF_LMAC_TOP BN1 (WF_TMAC)
        row(0x820f_5000, 0x0a1400, 0x0000800), // WF_LMAC_TOP BN1 (WF_RMAC)
        row(0x820f_7000, 0x0a1e00, 0x0000200), // WF_LMAC_TOP BN1 (WF_DMA)
        row(0x820f_9000, 0x0a3400, 0x0000200), // WF_LMAC_TOP BN1 (WF_WTBLOFF)
        row(0x820f_a000, 0x0a4000, 0x0000200), // WF_LMAC_TOP BN1 (WF_ETBF)
        row(0x820f_b000, 0x0a4200, 0x0000400), // WF_LMAC_TOP BN1 (WF_LPON)
        row(0x820f_c000, 0x0a4600, 0x0000200), // WF_LMAC_TOP BN1 (WF_INT)
        row(0x820f_d000, 0x0a4800, 0x0000800), // WF_LMAC_TOP BN1 (WF_MIB)
        row(0x820c_4000, 0x0a8000, 0x0004000), // WF_LMAC_TOP BN1 (WF_MUCOP)
        row(0x820b_0000, 0x0ae000, 0x0001000), // [APB2] WFSYS_ON
        row(0x8002_0000, 0x0b0000, 0x0010000), // WF_TOP_MISC_OFF
        row(0x8102_0000, 0x0c0000, 0x0010000), // WF_TOP_MISC_ON
        row(0x7c02_0000, 0x0d0000, 0x0010000), // CONN_INFRA, wfdma
        row(0x7c06_0000, 0x0e0000, 0x0010000), // CONN_INFRA, conn_host_csr_top
        row(0x7c00_0000, 0x0f0000, 0x0010000), // CONN_INFRA
        row(0x7002_0000, 0x1f0000, 0x0010000), // Reserved for CBTOP, can't switch
        row(0x7c50_0000, 0x060000, 0x0200000), // remap
    ],
};

/// `__mt7925_reg_addr()`'s `mt7928_fixed_map` (MT7928): Linux orders it
/// "from highest to lowest frequency"; searched in that order.
#[allow(clippy::unreadable_literal)] // Linux's table, digit for digit.
pub const MT7928_FIXED_MAP: FixedMap = FixedMap {
    rule: SizeRule::Inclusive,
    rows: &[
        row(0x54000000, 0x002000, 0x01000),  // WFDMA_0 (PCIE0 MCU DMA0)
        row(0x55000000, 0x003000, 0x01000),  // WFDMA_1 (PCIE0 MCU DMA1)
        row(0x57000000, 0x005000, 0x01000),  // WFDMA_3 (MCU wrap CR)
        row(0x58000000, 0x006000, 0x01000),  // WFDMA_4 (PCIE1 MCU DMA0)
        row(0x59000000, 0x007000, 0x01000),  // WFDMA_5 (PCIE1 MCU DMA1)
        row(0x56000000, 0x004000, 0x01000),  // WFDMA_2 (Reserved)
        row(0x820d0000, 0x030000, 0x10000),  // WF_LMAC_TOP (WF_WTBLON)
        row(0x820c4000, 0x0a8000, 0x04000),  // WF_LMAC_TOP (WF_UWTBL)
        row(0x820c0000, 0x008000, 0x04000),  // WF_UMAC_TOP (PLE)
        row(0x820c8000, 0x00c000, 0x02000),  // WF_UMAC_TOP (PSE)
        row(0x820cc000, 0x00e000, 0x02000),  // WF_UMAC_TOP (PP)
        row(0x820f0000, 0x0a0000, 0x00400),  // WF_LMAC_TOP (WF_CFG)
        row(0x820f1000, 0x0a0600, 0x00200),  // WF_LMAC_TOP (WF_TRB)
        row(0x820f2000, 0x0a0800, 0x00400),  // WF_LMAC_TOP (WF_AGG)
        row(0x820f3000, 0x0a0c00, 0x00400),  // WF_LMAC_TOP (WF_ARB)
        row(0x820f4000, 0x0a1000, 0x00400),  // WF_LMAC_TOP (WF_TMAC)
        row(0x820f5000, 0x0a1400, 0x00800),  // WF_LMAC_TOP (WF_RMAC)
        row(0x820f7000, 0x0a1e00, 0x00200),  // WF_LMAC_TOP (WF_DMA)
        row(0x820f9000, 0x0a3400, 0x00200),  // WF_LMAC_TOP (WF_WTBLOFF)
        row(0x820fa000, 0x0a4000, 0x00200),  // WF_LMAC_TOP (WF_ETBF)
        row(0x820fb000, 0x0a4200, 0x00400),  // WF_LMAC_TOP (WF_LPON)
        row(0x820fc000, 0x0a4600, 0x00200),  // WF_LMAC_TOP (WF_INT)
        row(0x820fd000, 0x0a4800, 0x00800),  // WF_LMAC_TOP (WF_MIB)
        row(0x820e0000, 0x020000, 0x00400),  // WF_LMAC_TOP (WF_CFG)
        row(0x820e1000, 0x020400, 0x00200),  // WF_LMAC_TOP (WF_TRB)
        row(0x820e2000, 0x020800, 0x00400),  // WF_LMAC_TOP (WF_AGG)
        row(0x820e3000, 0x020c00, 0x00400),  // WF_LMAC_TOP (WF_ARB)
        row(0x820e4000, 0x021000, 0x00400),  // WF_LMAC_TOP (WF_TMAC)
        row(0x820e5000, 0x021400, 0x00800),  // WF_LMAC_TOP (WF_RMAC)
        row(0x820ce000, 0x021c00, 0x00200),  // WF_LMAC_TOP (WF_SEC)
        row(0x820e7000, 0x021e00, 0x00200),  // WF_LMAC_TOP (WF_DMA)
        row(0x820cf000, 0x022000, 0x01000),  // WF_LMAC_TOP (WF_PF)
        row(0x820e9000, 0x023400, 0x00200),  // WF_LMAC_TOP (WF_WTBLOFF)
        row(0x820ea000, 0x024000, 0x00200),  // WF_LMAC_TOP (WF_ETBF)
        row(0x820eb000, 0x024200, 0x00400),  // WF_LMAC_TOP (WF_LPON)
        row(0x820ec000, 0x024600, 0x00200),  // WF_LMAC_TOP (WF_INT)
        row(0x820ed000, 0x024800, 0x00800),  // WF_LMAC_TOP (WF_MIB)
        row(0x820ca000, 0x026000, 0x02000),  // WF_LMAC_TOP (WF_MUCOP)
        row(0x7c500000, 0x060000, 0x200000), // remap
        row(0x7c000000, 0x0f0000, 0x10000),  // CONN_INFRA (off2on)
        row(0x7c060000, 0x0e0000, 0x10000),  // remap MT_CONN_ON_LPCTL and MT_CONN_ON_MISC
        row(0x20060000, 0x0e0000, 0x10000),  // CONN_INFRA conn_host_csr_top
        row(0x7c010000, 0x100000, 0x10000),  // CONN_INFRA (gpio clkgen cfg)
        row(0x7c050000, 0x1a0000, 0x10000),  // CONN_INFRA SYSRAM
        row(0x7c080000, 0x190000, 0x10000),  // CONN_INFRA (coex, pta)
        row(0x7c070000, 0x180000, 0x10000),  // CONN_INFRA Semaphore
        row(0x7c040000, 0x170000, 0x10000),  // CONN_INFRA (bus, afe)
        row(0x7c026000, 0x0d6000, 0x0019c),  // remap DMASHL TOP
        row(0x20020000, 0x0d0000, 0x0c000),  // CONN_INFRA wf_dma_host_side_cr
        row(0x200b0000, 0x050000, 0x10000),  // CONN_INFRA conn_von_sysram
        row(0x20090000, 0x150000, 0x08000),  // CONN_INFRA von_connsys_s0-s7
        row(0x7c098000, 0x158000, 0x08000),  // CONN_INFRA von_connsys_hclk_s0-s7
        row(0x20030000, 0x160000, 0x10000),  // CONN_INFRA CCIF
        row(0x70000000, 0x1e0000, 0x10000),  // CONN_INFRA CONN2AP
        row(0x830c0000, 0x000000, 0x01000),  // WF_MCU_BUS_CR_REMAP
        row(0x81020000, 0x0c0000, 0x10000),  // WF_TOP_MISC_ON
        row(0x80020000, 0x0b0000, 0x10000),  // WF_TOP_MISC_OFF
        row(0x81040000, 0x120000, 0x01000),  // WF_MCU_CFG_ON
        row(0x00400000, 0x080000, 0x10000),  // WF_MCU_SYSRAM
        row(0x00410000, 0x090000, 0x10000),  // WF_MCU_SYSRAM (Common driver)
        row(0x88000000, 0x140000, 0x10000),  // WF_MCU_CFG_LS
        row(0x80010000, 0x124000, 0x01000),  // WF_AXIDMA
        row(0x81050000, 0x121000, 0x01000),  // WF_MCU_EINT
        row(0x81060000, 0x122000, 0x01000),  // WF_MCU_GPT
        row(0x81070000, 0x123000, 0x01000),  // WF_MCU_WDT
        row(0x830a0000, 0x040000, 0x10000),  // WF_PHY_MAP0
        row(0x83090000, 0x060000, 0x10000),  // WF_PHY_MAP2
        row(0x83000000, 0x110000, 0x10000),  // WF_PHY_MAP3
        row(0x83010000, 0x130000, 0x10000),  // WF_PHY_MAP4
        row(0x81030000, 0x0ae000, 0x00100),  // WFSYS_AON
        row(0x81031000, 0x0ae100, 0x00100),  // WFSYS_AON
        row(0x81032000, 0x0ae200, 0x00100),  // WFSYS_AON
        row(0x81033000, 0x0ae300, 0x00100),  // WFSYS_AON
        row(0x81034000, 0x0ae400, 0x00100),  // WFSYS_AON
        row(0xe0400000, 0x070000, 0x10000),  // WF_UMCA_SYSRAM
        row(0x70010000, 0x1c0000, 0x10000),  // CB Infra1
        row(0x70020000, 0x1f0000, 0x10000),  // Reserved for CBTOP, can't switch
        row(0x74040000, 0x1d0000, 0x10000),  // CB PCIe (cbtop remap)
        row(0x18010000, 0x100000, 0x10000),  // remap MT_HW_EMI_CTRL
    ],
};

/// One L1 range: chip addresses `lo..=last` reach the L1 window as
/// `rebase + (addr - lo)` (`rebase == lo` except MT7915's `CONN_INFRA`
/// alias, `MT_INFRA_MCU_START` → `MT_INFRA_BASE`).
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct L1Range {
    /// First address.
    pub lo: u32,
    /// Last address (inclusive: the top range ends at `u32::MAX`).
    pub last: u32,
    /// The chip address `lo` is reached as.
    pub rebase: u32,
}

const fn l1(lo: u32, last: u32) -> L1Range {
    L1Range {
        lo,
        last,
        rebase: lo,
    }
}

/// A window selector: `FIELD_PREP(mask, base)` written into `reg` with
/// read-modify-write, then read back "to push the write".
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct Sel {
    /// The selector's BAR offset.
    pub reg: u32,
    /// The field holding the base.
    pub mask: u32,
    /// The field's shift.
    pub shift: u32,
}

impl Sel {
    /// `FIELD_PREP(mask, base)`.
    #[must_use]
    pub const fn prep(&self, base: u32) -> u32 {
        (base << self.shift) & self.mask
    }
    /// `FIELD_GET(mask, v)`: the base a selector value holds (model side).
    #[must_use]
    pub const fn get(&self, v: u32) -> u32 {
        (v & self.mask) >> self.shift
    }
}

/// What happens to an address no fixed row nor L1 range covers.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum L2 {
    /// Unreachable (MT7921: "Access currently unsupported address").
    None,
    /// `mt7915_reg_map_l2()`: `sel` takes `addr >> base_shift`, and the
    /// window at `window` shows `addr & offset_mask`.
    Window {
        /// The selector (`MT_HIF_REMAP_L2`, `MT_HIF_REMAP_L2_MT7916`).
        sel: Sel,
        /// Bits of the address below the base.
        base_shift: u32,
        /// `MT_HIF_REMAP_L2_OFFSET`.
        offset_mask: u32,
        /// The window's BAR offset (0 on MT7915, `MT_HIF_REMAP_BASE_L2_MT7916`).
        window: u32,
    },
    /// `mt7925_reg_map_l2()`: point the L1 window at `base`, write the
    /// whole address into `reg`, access the L1 window's start.
    Indirect {
        /// `MT_HIF_REMAP_L2`.
        reg: u32,
        /// The L1 base `MT_HIF_REMAP_BASE_L2` selects (bits 31:16).
        base: u32,
    },
}

/// A chip's remap rules.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct Remap {
    /// Addresses below this are BAR offsets (1 MiB; 2 MiB on MT7925).
    pub direct: u32,
    /// BAR0's size: a fixed-map translation at or past it is no hit.
    pub bar: u32,
    /// The fixed map.
    pub fixed: FixedMap,
    /// The L1 ranges, searched in order.
    pub l1: &'static [L1Range],
    /// The L1 selector (`MT_HIF_REMAP_L1`).
    pub l1_sel: Sel,
    /// `MT_HIF_REMAP_BASE_L1`: the L1 window's BAR offset.
    pub l1_window: u32,
    /// The rest.
    pub l2: L2,
    /// `mt7925_reg_remap_restore()`: the selectors are put back after a
    /// windowed access (Linux puts them back before the next one).
    pub restore: bool,
}

/// MT7921's L1 selector: `MT_HIF_REMAP_L1` (`MT_INFRA(0x24c)`), bits 15:0.
const MT7921_L1_SEL: Sel = Sel {
    reg: 0xfe24c,
    mask: 0xffff,
    shift: 0,
};

/// MT7921's L1 ranges (`__mt7921_reg_addr()`).
pub const MT7921_L1_RANGES: &[L1Range] = &[
    l1(0x1800_0000, 0x18bf_ffff),
    l1(0x7000_0000, 0x77ff_ffff),
    l1(0x7c00_0000, 0x7c3f_ffff),
];

/// MT7921's rules.
pub const MT7921_REMAP: Remap = Remap {
    direct: BAR_SIZE as u32,
    bar: BAR_SIZE as u32,
    fixed: MT7921_FIXED_MAP,
    l1: MT7921_L1_RANGES,
    l1_sel: MT7921_L1_SEL,
    l1_window: MT_HIF_REMAP_BASE_L1 as u32,
    l2: L2::None,
    restore: false,
};

/// `__mt7915_reg_remap_addr()`'s L1 ranges for MT7915: `MT_INFRA_BASE` to
/// `MT_WFSYS1_PHY_END`, `MT_CBTOP1_PHY_START..=0x77ffffff`,
/// `MT_CBTOP2_PHY_START` up, and `MT_INFRA_MCU_START..=0x7c3fffff` as an
/// alias of `MT_INFRA_BASE`.
pub const MT7915_L1_RANGES: &[L1Range] = &[
    l1(0x1800_0000, 0x18bf_ffff),
    l1(0x7000_0000, 0x77ff_ffff),
    l1(0xf000_0000, 0xffff_ffff),
    L1Range {
        lo: 0x7c00_0000,
        last: 0x7c3f_ffff,
        rebase: 0x1800_0000,
    },
];

/// The same for MT7916 (`CBTOP1_PHY_END` 0x7fffffff, `INFRA_MCU_ADDR_END`
/// 0x7c085fff; the CBTOP1 range already covers `CONN_INFRA`).
pub const MT7916_L1_RANGES: &[L1Range] = &[
    l1(0x1800_0000, 0x18bf_ffff),
    l1(0x7000_0000, 0x7fff_ffff),
    l1(0xf000_0000, 0xffff_ffff),
    L1Range {
        lo: 0x7c00_0000,
        last: 0x7c08_5fff,
        rebase: 0x1800_0000,
    },
];

/// MT7915's rules: `MT_HIF_REMAP_L1` at `0xf11ac`, the window at
/// `0xe0000`; `MT_HIF_REMAP_L2` at `0xf11b0` selects a 4 KiB window at
/// BAR offset 0.
pub const MT7915_REMAP: Remap = Remap {
    direct: BAR_SIZE as u32,
    bar: BAR_SIZE as u32,
    fixed: MT7915_FIXED_MAP,
    l1: MT7915_L1_RANGES,
    l1_sel: Sel {
        reg: 0xf11ac,
        mask: 0xffff,
        shift: 0,
    },
    l1_window: 0xe0000,
    l2: L2::Window {
        sel: Sel {
            reg: 0xf11b0,
            mask: 0x000f_ffff,
            shift: 0,
        },
        base_shift: 12,
        offset_mask: 0xfff,
        window: 0,
    },
    restore: false,
};

/// MT7916's rules: `MT_HIF_REMAP_L1_MT7916` at `0xfe260`, the window at
/// `0xe0000`; `MT_HIF_REMAP_L2_MT7916` at `0x1b8` (bits 31:16) selects a
/// 64 KiB window at `0x40000`.
pub const MT7916_REMAP: Remap = Remap {
    direct: BAR_SIZE as u32,
    bar: BAR_SIZE as u32,
    fixed: MT7916_FIXED_MAP,
    l1: MT7916_L1_RANGES,
    l1_sel: Sel {
        reg: 0xfe260,
        mask: 0xffff,
        shift: 0,
    },
    l1_window: 0xe0000,
    l2: L2::Window {
        sel: Sel {
            reg: 0x1b8,
            mask: 0xffff_0000,
            shift: 16,
        },
        base_shift: 16,
        offset_mask: 0xffff,
        window: 0x40000,
    },
    restore: false,
};

/// MT7925's BAR0 size: its fixed map and L1 selector reach past 1 MiB.
pub const MT7925_BAR_SIZE: usize = 0x20_0000;

/// MT7925's rules: direct below 2 MiB; `MT_HIF_REMAP_L1` at `0x0015_5024`
/// (bits 31:16), the window at `0x0013_0000`; L2 through the L1 window at
/// `MT_HIF_REMAP_BASE_L2` (`0x18500000`) and `MT_HIF_REMAP_L2` (`0x120`);
/// selectors restored after use.
pub const MT7925_REMAP: Remap = Remap {
    direct: MT7925_BAR_SIZE as u32,
    bar: MT7925_BAR_SIZE as u32,
    fixed: MT7925_FIXED_MAP,
    l1: MT7921_L1_RANGES,
    l1_sel: Sel {
        reg: 0x0015_5024,
        mask: 0xffff_0000,
        shift: 16,
    },
    l1_window: 0x0013_0000,
    l2: L2::Indirect {
        reg: 0x120,
        base: 0x1850,
    },
    restore: true,
};

/// MT7928's rules: MT7925's with its own fixed map (`is_mt7928()` picks
/// `mt7928_fixed_map`).
pub const MT7928_REMAP: Remap = Remap {
    fixed: MT7928_FIXED_MAP,
    ..MT7925_REMAP
};

/// Where a chip address is.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum Route {
    /// At this BAR offset.
    Bar(u32),
    /// Behind a window: read-modify-write `sel` with `value` in `mask`,
    /// then (MT7925's L2) write `then.1` to BAR offset `then.0`, read
    /// `sel` back, and access `at`.
    Window {
        /// The selector's BAR offset.
        sel: u32,
        /// Its field.
        mask: u32,
        /// The field's new contents.
        value: u32,
        /// A second register write (`MT_HIF_REMAP_L2 = addr` on MT7925).
        then: Option<(u32, u32)>,
        /// The BAR offset to access.
        at: u32,
    },
    /// Not reachable ("Access currently unsupported address").
    Unmapped,
}

/// The fixed-map half: `Some(offset)` for an address below `direct` or
/// in a row's window that lands inside `bar`, `None` otherwise.
#[must_use]
pub const fn translate_in(map: &FixedMap, direct: u32, bar: u32, addr: u32) -> Option<u32> {
    if addr < direct {
        return Some(addr);
    }
    let mut i = 0;
    while i < map.rows.len() {
        let r = map.rows[i];
        i += 1;
        if addr < r.phys {
            continue;
        }
        let ofs = addr - r.phys;
        let outside = match map.rule {
            SizeRule::Inclusive => ofs > r.size,
            SizeRule::Exclusive => ofs >= r.size,
        };
        if outside {
            continue;
        }
        // The inclusive bound lets the byte past a window translate past
        // the BAR (MT7921's CONN_INFRA row: 0x7c010000 → 0x100000); such
        // an address is not a fixed-map hit.
        let o = r.maps as u64 + ofs as u64;
        if o >= bar as u64 {
            return None;
        }
        return Some(o as u32);
    }
    None
}

/// [`translate_in`] with MT7921's 1 MiB limits.
#[must_use]
pub const fn translate(map: &FixedMap, addr: u32) -> Option<u32> {
    translate_in(map, BAR_SIZE as u32, BAR_SIZE as u32, addr)
}

/// `MT_HIF_REMAP_L1_BASE` and `MT_HIF_REMAP_L1_OFFSET` of `addr`.
#[must_use]
pub const fn l1_split(addr: u32) -> (u16, u16) {
    ((addr >> 16) as u16, addr as u16)
}

/// Where `addr` is under `remap` (`__mt7921_reg_addr()`,
/// `mt7915_rr()`'s two halves, `__mt7925_reg_addr()`).
#[must_use]
pub const fn route(remap: &Remap, addr: u32) -> Route {
    if let Some(o) = translate_in(&remap.fixed, remap.direct, remap.bar, addr) {
        return Route::Bar(o);
    }
    let mut i = 0;
    while i < remap.l1.len() {
        let r = remap.l1[i];
        i += 1;
        if addr >= r.lo && addr <= r.last {
            let a = r.rebase.wrapping_add(addr - r.lo);
            let (base, offset) = l1_split(a);
            return Route::Window {
                sel: remap.l1_sel.reg,
                mask: remap.l1_sel.mask,
                value: remap.l1_sel.prep(base as u32),
                then: None,
                at: remap.l1_window + offset as u32,
            };
        }
    }
    match remap.l2 {
        L2::None => Route::Unmapped,
        L2::Window {
            sel,
            base_shift,
            offset_mask,
            window,
        } => Route::Window {
            sel: sel.reg,
            mask: sel.mask,
            value: sel.prep(addr >> base_shift),
            then: None,
            at: window + (addr & offset_mask),
        },
        L2::Indirect { reg, base } => Route::Window {
            sel: remap.l1_sel.reg,
            mask: remap.l1_sel.mask,
            value: remap.l1_sel.prep(base),
            then: Some((reg, addr)),
            at: remap.l1_window,
        },
    }
}

/// The model's half: the chip address an access at BAR `offset` reaches,
/// given what the selectors hold (`l1` and `l2` are the selector
/// registers' contents, `l2_addr` MT7925's `MT_HIF_REMAP_L2`). `None` for
/// an offset in no window.
#[must_use]
pub const fn window_target(
    remap: &Remap,
    offset: u32,
    l1: u32,
    l2: u32,
    l2_addr: u32,
) -> Option<u32> {
    let l1_lo = remap.l1_window;
    if offset >= l1_lo && offset < l1_lo + 0x1_0000 {
        let base = remap.l1_sel.get(l1);
        if let L2::Indirect { base: b2, .. } = remap.l2
            && base == b2
            && offset == l1_lo
        {
            return Some(l2_addr);
        }
        return Some((base << 16) | (offset - l1_lo));
    }
    if let L2::Window {
        sel,
        base_shift,
        offset_mask,
        window,
    } = remap.l2
        && offset >= window
        && offset <= window + offset_mask
    {
        return Some((sel.get(l2) << base_shift) | (offset - window));
    }
    None
}

#[cfg(test)]
mod tests {
    use super::*;
    use proptest::prelude::*;

    fn l1_at(r: &Remap, addr: u32) -> Route {
        let (b, o) = l1_split(addr);
        Route::Window {
            sel: r.l1_sel.reg,
            mask: r.l1_sel.mask,
            value: r.l1_sel.prep(u32::from(b)),
            then: None,
            at: r.l1_window + u32::from(o),
        }
    }

    #[test]
    fn known_addresses() {
        let r = &MT7921_REMAP;
        assert_eq!(route(r, 0xd4208), Route::Bar(0xd4208));
        assert_eq!(route(r, 0x7c06_0010), Route::Bar(0xe0010));
        assert_eq!(route(r, 0x5400_0120), Route::Bar(0x2120));
        assert_eq!(route(r, 0x1800_0140), l1_at(r, 0x1800_0140));
        assert_eq!(route(r, 0x7001_0200), l1_at(r, 0x7001_0200));
        assert_eq!(route(r, 0x9000_0000), Route::Unmapped);
        // Past CONN_INFRA: Linux would compute 0x100000; L1 here.
        assert_eq!(route(r, 0x7c01_0000), l1_at(r, 0x7c01_0000));
        // The inclusive bound: the byte past WF_UMAC_SYSRAM still maps.
        assert_eq!(translate(&MT7921_FIXED_MAP, 0x4001_0000), Some(0x80000));
        let excl = FixedMap {
            rule: SizeRule::Exclusive,
            ..MT7921_FIXED_MAP
        };
        assert_eq!(translate(&excl, 0x4001_0000), None);
    }

    #[test]
    fn mt7915_routes() {
        let r = &MT7915_REMAP;
        // MT_TOP_MISC through L1 at 0xe0000.
        assert_eq!(
            route(r, 0x1806_00f0),
            Route::Window {
                sel: 0xf11ac,
                mask: 0xffff,
                value: 0x1806,
                then: None,
                at: 0xe00f0
            }
        );
        // MT_SWDEF_MODE (0x41f23c) is in WF_MCU_SYSRAM's configure window.
        assert_eq!(route(r, 0x0041_f23c), Route::Bar(0x9f23c));
        // INFRA_MCU aliases MT_INFRA_BASE.
        assert_eq!(route(r, 0x7c10_0004), l1_at(&MT7915_REMAP, 0x1810_0004));
        // Something else: L2, a 4 KiB window at BAR 0.
        assert_eq!(
            route(r, 0x8300_1234),
            Route::Window {
                sel: 0xf11b0,
                mask: 0xf_ffff,
                value: 0x83001,
                then: None,
                at: 0x234
            }
        );
        // MT7916: L2 64 KiB at 0x40000; INFRA_MCU is inside CBTOP1.
        assert_eq!(
            route(&MT7916_REMAP, 0x8300_1234),
            Route::Window {
                sel: 0x1b8,
                mask: 0xffff_0000,
                value: 0x8300_0000,
                then: None,
                at: 0x41234
            }
        );
        assert_eq!(route(&MT7916_REMAP, 0x0041_143c), Route::Bar(0x9143c));
    }

    #[test]
    fn mt7925_routes() {
        let r = &MT7925_REMAP;
        assert_eq!(route(r, 0x0015_5024), Route::Bar(0x0015_5024));
        assert_eq!(route(r, 0x7c00_0140), Route::Bar(0xf0140));
        assert_eq!(
            route(r, 0x7001_0200),
            Route::Window {
                sel: 0x0015_5024,
                mask: 0xffff_0000,
                value: 0x7001_0000,
                then: None,
                at: 0x0013_0200
            }
        );
        assert_eq!(
            route(r, 0x8300_0010),
            Route::Window {
                sel: 0x0015_5024,
                mask: 0xffff_0000,
                value: 0x1850_0000,
                then: Some((0x120, 0x8300_0010)),
                at: 0x0013_0000
            }
        );
    }

    /// The table as a list of windows, checked the slow way.
    fn model(map: &FixedMap, direct: u32, bar: u32, addr: u32) -> Option<u32> {
        if addr < direct {
            return Some(addr);
        }
        let extra = u64::from(map.rule == SizeRule::Inclusive);
        map.rows
            .iter()
            .find(|r| {
                (u64::from(r.phys)..u64::from(r.phys) + u64::from(r.size) + extra)
                    .contains(&u64::from(addr))
            })
            .map(|r| u64::from(r.maps) + u64::from(addr - r.phys))
            .filter(|&o| o < u64::from(bar))
            .map(|o| o as u32)
    }

    const ALL: [&Remap; 5] = [
        &MT7921_REMAP,
        &MT7915_REMAP,
        &MT7916_REMAP,
        &MT7925_REMAP,
        &MT7928_REMAP,
    ];

    proptest! {
        #[test]
        fn translate_matches_the_window_model(addr: u32, i in 0usize..4) {
            let r = ALL[i];
            prop_assert_eq!(translate_in(&r.fixed, r.direct, r.bar, addr), model(&r.fixed, r.direct, r.bar, addr));
        }

        #[test]
        fn row_neighbourhoods(i in 0usize..44, d in 0u32..0x11000) {
            let r = MT7921_FIXED_MAP.rows[i];
            let a = r.phys.wrapping_add(d).wrapping_sub(0x800);
            prop_assert_eq!(translate(&MT7921_FIXED_MAP, a), model(&MT7921_FIXED_MAP, 0x10_0000, 0x10_0000, a));
        }

        /// Every route lands inside the BAR, and the model's decoding of
        /// the selectors the route programs reaches the address again.
        #[test]
        fn every_route_lands_and_decodes_back(addr: u32, i in 0usize..4) {
            let r = ALL[i];
            match route(r, addr) {
                Route::Bar(o) => prop_assert!(o < r.bar),
                Route::Window { sel, mask, value, then, at } => {
                    prop_assert!(at < r.bar && sel < r.bar);
                    prop_assert_eq!(value & !mask, 0);
                    let (l1, l2) = if sel == r.l1_sel.reg { (value, 0) } else { (0, value) };
                    // MT7925: an L1 access to exactly 0x18500000 is
                    // indistinguishable from the L2 path (so is Linux's).
                    prop_assume!(!(r.restore && then.is_none() && addr == 0x1850_0000));
                    let l2_addr = then.map_or(0, |t| t.1);
                    let want = r.l1.iter().find(|x| addr >= x.lo && addr <= x.last)
                        .map_or(addr, |x| x.rebase.wrapping_add(addr - x.lo));
                    prop_assert_eq!(window_target(r, at, l1, l2, l2_addr), Some(want));
                }
                Route::Unmapped => prop_assert!(matches!(r.l2, L2::None)),
            }
        }
    }
}
