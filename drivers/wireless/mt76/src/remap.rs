//! Chip address → BAR0 offset (`__mt7921_reg_addr()`,
//! `mt7921_reg_map_l1()`): the pure half of MT7921's register access.
//!
//! The chip's registers live in a 32-bit address space; BAR0 is 1 MiB of
//! it. An address below 1 MiB is a BAR offset. Otherwise the first row of
//! the chip's fixed map whose window contains it translates it; failing
//! that, an address in one of the L1 ranges goes through the L1 window
//! (the driver writes the upper half to `MT_HIF_REMAP_L1`, reads it back
//! "to push the write", and accesses `MT_HIF_REMAP_BASE_L1` plus the lower
//! half); anything else is unreachable ("Access currently unsupported
//! address").
//!
//! MT7921's table check is `ofs > size` (the byte just past a window still
//! matches it); MT7915's is `ofs >= size`. [`SizeRule`] keeps each as
//! Linux wrote it.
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
    /// `ofs > size` rejects (MT7921: `size + 1` bytes match).
    Inclusive,
    /// `ofs >= size` rejects (MT7915).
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

/// MT7921's L1 ranges (`__mt7921_reg_addr()`): half-open chip ranges
/// reached through the L1 window.
pub const MT7921_L1_RANGES: &[(u32, u32)] = &[
    (0x1800_0000, 0x18c0_0000),
    (0x7000_0000, 0x7800_0000),
    (0x7c00_0000, 0x7c40_0000),
];

/// Where a chip address is.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum Route {
    /// At this BAR offset.
    Bar(u32),
    /// Behind the L1 window: write `base` into `MT_HIF_REMAP_L1`, then
    /// access `MT_HIF_REMAP_BASE_L1 + offset`.
    L1 {
        /// `MT_HIF_REMAP_L1_BASE`: bits 31:16 of the address.
        base: u16,
        /// `MT_HIF_REMAP_L1_OFFSET`: bits 15:0.
        offset: u16,
    },
    /// Not reachable ("Access currently unsupported address").
    Unmapped,
}

/// A chip's remap rules.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct Remap {
    /// The fixed map.
    pub fixed: FixedMap,
    /// The L1 ranges.
    pub l1: &'static [(u32, u32)],
    /// `MT_HIF_REMAP_L1`'s BAR offset.
    pub l1_reg: u32,
    /// `MT_HIF_REMAP_BASE_L1`: the window's BAR offset.
    pub l1_window: u32,
}

/// MT7921's rules.
pub const MT7921_REMAP: Remap = Remap {
    fixed: MT7921_FIXED_MAP,
    l1: MT7921_L1_RANGES,
    l1_reg: 0xfe24c,
    l1_window: MT_HIF_REMAP_BASE_L1 as u32,
};

/// The fixed-map half: `Some(offset)` for an address below 1 MiB or in a
/// row's window, `None` otherwise.
#[must_use]
pub const fn translate(map: &FixedMap, addr: u32) -> Option<u32> {
    if (addr as usize) < BAR_SIZE {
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
        let o = r.maps + ofs;
        // The inclusive bound lets the byte past CONN_INFRA (chip
        // 0x7c010000) translate to 0x100000, one past BAR0; such an
        // address is not a fixed-map hit (it falls through to L1).
        if o as usize >= BAR_SIZE {
            return None;
        }
        return Some(o);
    }
    None
}

/// `MT_HIF_REMAP_L1_BASE` and `MT_HIF_REMAP_L1_OFFSET` of `addr`.
#[must_use]
pub const fn l1_split(addr: u32) -> (u16, u16) {
    ((addr >> 16) as u16, addr as u16)
}

/// `__mt7921_reg_addr()`: where `addr` is under `remap`.
#[must_use]
pub const fn route(remap: &Remap, addr: u32) -> Route {
    if let Some(o) = translate(&remap.fixed, addr) {
        return Route::Bar(o);
    }
    let mut i = 0;
    while i < remap.l1.len() {
        let (lo, hi) = remap.l1[i];
        i += 1;
        if addr >= lo && addr < hi {
            let (base, offset) = l1_split(addr);
            return Route::L1 { base, offset };
        }
    }
    Route::Unmapped
}

#[cfg(test)]
mod tests {
    use super::*;
    use proptest::prelude::*;

    #[test]
    fn known_addresses() {
        let r = &MT7921_REMAP;
        assert_eq!(route(r, 0xd4208), Route::Bar(0xd4208));
        assert_eq!(route(r, 0x7c06_0010), Route::Bar(0xe0010));
        assert_eq!(route(r, 0x5400_0120), Route::Bar(0x2120));
        assert_eq!(
            route(r, 0x1800_0140),
            Route::L1 {
                base: 0x1800,
                offset: 0x140
            }
        );
        assert_eq!(
            route(r, 0x7001_0200),
            Route::L1 {
                base: 0x7001,
                offset: 0x200
            }
        );
        assert_eq!(route(r, 0x9000_0000), Route::Unmapped);
        // Past CONN_INFRA: Linux would compute 0x100000; L1 here.
        assert_eq!(
            route(r, 0x7c01_0000),
            Route::L1 {
                base: 0x7c01,
                offset: 0
            }
        );
        // The inclusive bound: the byte past WF_UMAC_SYSRAM still maps.
        assert_eq!(translate(&MT7921_FIXED_MAP, 0x4001_0000), Some(0x80000));
        let excl = FixedMap {
            rule: SizeRule::Exclusive,
            ..MT7921_FIXED_MAP
        };
        assert_eq!(translate(&excl, 0x4001_0000), None);
    }

    /// The table as a list of windows, checked the slow way.
    fn model(map: &FixedMap, addr: u32) -> Option<u32> {
        if addr < 0x10_0000 {
            return Some(addr);
        }
        let extra = u64::from(map.rule == SizeRule::Inclusive);
        map.rows
            .iter()
            .find(|r| {
                (u64::from(r.phys)..u64::from(r.phys) + u64::from(r.size) + extra)
                    .contains(&u64::from(addr))
            })
            .map(|r| r.maps + (addr - r.phys))
            .filter(|&o| o < 0x10_0000)
    }

    proptest! {
        #[test]
        fn translate_matches_the_window_model(addr: u32) {
            prop_assert_eq!(translate(&MT7921_FIXED_MAP, addr), model(&MT7921_FIXED_MAP, addr));
        }

        #[test]
        fn row_neighbourhoods(i in 0usize..44, d in 0u32..0x11000) {
            let r = MT7921_FIXED_MAP.rows[i];
            let a = r.phys.wrapping_add(d).wrapping_sub(0x800);
            prop_assert_eq!(translate(&MT7921_FIXED_MAP, a), model(&MT7921_FIXED_MAP, a));
        }

        #[test]
        fn every_route_lands_inside_the_bar(addr: u32) {
            match route(&MT7921_REMAP, addr) {
                Route::Bar(o) => prop_assert!((o as usize) < BAR_SIZE),
                Route::L1 { base, offset } => {
                    prop_assert_eq!((u32::from(base) << 16) | u32::from(offset), addr);
                    prop_assert!((MT7921_REMAP.l1_window as usize + usize::from(offset)) < BAR_SIZE);
                }
                Route::Unmapped => {}
            }
        }
    }
}
