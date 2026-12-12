//! SoC address → BAR offset: the register window of `ath11k_pci_window_read32()`
//! / `ath11k_pci_window_write32()` (`pci.c`) and `ath12k_pci_read32()`
//! (`ath12k/pci.c`), as a pure [`Window::route`] plus a [`Bar`] that applies
//! it.
//!
//! * Below [`WINDOW_START`] the SoC address is the BAR offset.
//! * Otherwise the SoC page (`offset` bits 24..19) must be selected in the
//!   window register; window 1 then shows it at `WINDOW_START`.
//! * A static-window chip pins window 2 to the CE block and window 3 to the
//!   UMAC block once after power-up ([`Window::static_value`]), so Copy
//!   Engine and data-path registers never move the window.
//! * ath12k additionally aliases its MHI block at SoC `0x1e0e100` onto BAR
//!   offset 0 ([`WindowMap::mhi_alias`]).
//!
//! Selecting window 1 preserves the static pages (ath12k's
//! `WINDOW_STATIC_MASK`; ath11k's `ath11k_pci_select_window()` overwrote
//! them, which ath12k fixed).

use hw::Mmio;

use crate::regs::{WINDOW_ENABLE_BIT, WINDOW_RANGE_MASK, WINDOW_START};

/// `ATH11K_PCI_WINDOW_VALUE_MASK` shift: the SoC page is bits 24..19.
const PAGE_SHIFT: u32 = 19;
/// Six bits of page.
const PAGE_MASK: u32 = 0x3f;
/// `WINDOW_STATIC_MASK` (`GENMASK(31, 6)`) without the enable bit.
const STATIC_MASK: u32 = !PAGE_MASK & !WINDOW_ENABLE_BIT;
/// ath12k `PCI_MHIREGLEN_REG`.
pub const PCI_MHIREGLEN_REG: u32 = 0x01e0_e100;
/// ath12k `PCI_MHI_REGION_END`.
pub const PCI_MHI_REGION_END: u32 = 0x01e0_effc;

/// The SoC page of `offset` (`FIELD_GET(ATH11K_PCI_WINDOW_VALUE_MASK, offset)`).
#[inline]
#[must_use]
pub const fn page(offset: u32) -> u32 {
    (offset >> PAGE_SHIFT) & PAGE_MASK
}

/// How a chip's windows are laid out (a column of the per-chip table).
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct WindowMap {
    /// `static_window_map`: the CE and UMAC blocks have fixed windows.
    pub static_map: bool,
    /// The UMAC block (`HAL_SEQ_WCSS_UMAC_OFFSET`).
    pub umac_base: u32,
    /// The CE block (`HAL_SEQ_WCSS_UMAC_CE0_SRC_REG` / `HAL_CE_WFSS_CE_REG_BASE`).
    pub ce_base: u32,
    /// ath12k's MHI alias (`ath12k_pci_is_offset_within_mhi_region()`).
    pub mhi_alias: bool,
}

/// Where one access goes.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct Route {
    /// The BAR offset to access.
    pub bar: u32,
    /// `Some(v)`: write `v` to the window register (and read it back to
    /// flush the posted write) first.
    pub select: Option<u32>,
}

/// The window register as the host last wrote it (Linux
/// `ab_pci->register_window`), and the chip's map.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct Window {
    map: WindowMap,
    /// The register value last written, without the enable bit.
    current: u32,
}

impl Window {
    /// After power-up (`ab_pci->register_window = 0`).
    #[must_use]
    pub const fn new(map: WindowMap) -> Self {
        Self { map, current: 0 }
    }

    /// The map.
    #[must_use]
    pub const fn map(&self) -> WindowMap {
        self.map
    }

    /// The register value the host believes is in effect (no enable bit).
    #[must_use]
    pub const fn current(&self) -> u32 {
        self.current
    }

    /// `ath11k_pci_get_window_start()`: which window serves `offset`.
    #[inline]
    #[must_use]
    pub const fn window_start(&self, offset: u32) -> u32 {
        if !self.map.static_map {
            return WINDOW_START;
        }
        if (offset ^ self.map.umac_base) < WINDOW_RANGE_MASK {
            3 * WINDOW_START
        } else if (offset ^ self.map.ce_base) < WINDOW_RANGE_MASK {
            2 * WINDOW_START
        } else {
            WINDOW_START
        }
    }

    /// Where an access to SoC address `offset` goes, and whether the window
    /// register must change first. Pure.
    #[inline]
    #[must_use]
    pub const fn route(&self, offset: u32) -> Route {
        if offset < WINDOW_START {
            return Route {
                bar: offset,
                select: None,
            };
        }
        let start = self.window_start(offset);
        if start != WINDOW_START {
            return Route {
                bar: start + (offset & WINDOW_RANGE_MASK),
                select: None,
            };
        }
        let want = page(offset) | (self.current & STATIC_MASK);
        let select = if want == self.current {
            None
        } else {
            Some(WINDOW_ENABLE_BIT | want)
        };
        let bar =
            if self.map.mhi_alias && offset >= PCI_MHIREGLEN_REG && offset <= PCI_MHI_REGION_END {
                (offset - PCI_MHIREGLEN_REG) & WINDOW_RANGE_MASK
            } else {
                WINDOW_START + (offset & WINDOW_RANGE_MASK)
            };
        Route { bar, select }
    }

    /// Record a route's window selection as done.
    #[inline]
    pub const fn apply(&mut self, r: Route) {
        if let Some(v) = r.select {
            self.current = v & !WINDOW_ENABLE_BIT;
        }
    }

    /// `ath11k_pci_select_static_window()`: the register value that pins
    /// window 2 to the CE block and window 3 to the UMAC block, keeping
    /// window 1's page.
    #[must_use]
    pub const fn static_value(&self) -> u32 {
        (page(self.map.umac_base) << 12)
            | (page(self.map.ce_base) << 6)
            | (self.current & PAGE_MASK)
    }

    /// Record that [`static_value`](Self::static_value) was written.
    pub const fn set_static(&mut self) {
        self.current = self.static_value();
    }

    /// Forget the cache: after a SoC global reset the register reads zero
    /// (`ath11k_pci_restore_window()` re-writes the cached value instead;
    /// see [`Bar::restore`]).
    pub const fn reset(&mut self) {
        self.current = 0;
    }
}

/// BAR0 plus the window state: every SoC-address access of the control
/// path goes through here. The data path never needs it (its doorbells are
/// shadow registers or static windows, resolved to BAR offsets at setup).
#[derive(Debug)]
pub struct Bar<M> {
    mmio: M,
    window: Window,
    /// `window_reg_addr` (`0x310c`, `0x3278` on QCC2072).
    window_reg: usize,
}

impl<M: Mmio> Bar<M> {
    /// Wrap BAR0. Touches nothing.
    pub const fn new(mmio: M, map: WindowMap, window_reg: usize) -> Self {
        Self {
            mmio,
            window: Window::new(map),
            window_reg,
        }
    }

    /// The register handle.
    pub const fn mmio(&self) -> &M {
        &self.mmio
    }

    /// The window state.
    pub const fn window(&self) -> &Window {
        &self.window
    }

    #[inline]
    fn select(&mut self, r: Route) {
        if let Some(v) = r.select {
            self.mmio.write32(self.window_reg, v);
            // Flush the posted write before the access through it.
            let _ = self.mmio.read32(self.window_reg);
            self.window.apply(r);
        }
    }

    /// `ath11k_pcic_read32()` without the wake vote.
    #[inline]
    pub fn read32(&mut self, offset: u32) -> u32 {
        let r = self.window.route(offset);
        self.select(r);
        self.mmio.read32(r.bar as usize)
    }

    /// `ath11k_pcic_write32()` without the wake vote.
    #[inline]
    pub fn write32(&mut self, offset: u32, value: u32) {
        let r = self.window.route(offset);
        self.select(r);
        self.mmio.write32(r.bar as usize, value);
    }

    /// `ath11k_pci_select_static_window()`.
    pub fn select_static(&mut self) {
        if self.window.map.static_map {
            let v = self.window.static_value();
            self.mmio.write32(self.window_reg, WINDOW_ENABLE_BIT | v);
            self.window.set_static();
        }
    }

    /// `ath11k_pci_restore_window()`: after a SoC global reset cleared the
    /// register, write back what the host believes is selected.
    pub fn restore(&mut self) {
        self.mmio
            .write32(self.window_reg, WINDOW_ENABLE_BIT | self.window.current);
        let _ = self.mmio.read32(self.window_reg);
    }

    /// Back to window 0 (`ab_pci->register_window = 0` in power-up).
    pub const fn forget(&mut self) {
        self.window.reset();
    }

    /// Give the register handle back.
    pub fn into_mmio(self) -> M {
        self.mmio
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::regs::soc;
    use proptest::prelude::*;
    #[allow(unused_imports)]
    use std::{vec, vec::Vec};

    const DYNAMIC: WindowMap = WindowMap {
        static_map: false,
        umac_base: soc::HAL_SEQ_WCSS_UMAC_OFFSET,
        ce_base: soc::HAL_SEQ_WCSS_UMAC_OFFSET,
        mhi_alias: false,
    };
    const STATIC: WindowMap = WindowMap {
        static_map: true,
        umac_base: soc::HAL_SEQ_WCSS_UMAC_OFFSET,
        ce_base: soc::HAL_CE_WFSS_CE_REG_BASE,
        mhi_alias: false,
    };

    #[test]
    fn linux_examples() {
        let mut w = Window::new(DYNAMIC);
        let r = w.route(soc::WLAON_WARM_SW_ENTRY);
        assert_eq!(r.select, Some(WINDOW_ENABLE_BIT | 0x3f));
        assert_eq!(r.bar, WINDOW_START + (0x01f8_0504 & WINDOW_RANGE_MASK));
        w.apply(r);
        // Same page again: no reselect.
        assert_eq!(w.route(soc::WLAON_SOC_RESET_CAUSE_REG).select, None);
        // QCN9074: CE registers sit in window 2 without a select.
        let s = Window::new(STATIC);
        let r = s.route(soc::HAL_CE_WFSS_CE_REG_BASE + 0x400);
        assert_eq!(
            r,
            Route {
                bar: 2 * WINDOW_START + 0x400,
                select: None
            }
        );
        let r = s.route(soc::HAL_SEQ_WCSS_UMAC_REO_REG);
        assert_eq!(r.bar, 3 * WINDOW_START + 0x38000);
        assert_eq!(s.static_value(), (0x14 << 12) | (0x37 << 6));
    }

    /// The page bits the window register gets, and the offset inside the
    /// window, put back together, are the SoC address (window 1).
    fn reached(w: &Window, r: Route, offset: u32) -> u32 {
        if offset < WINDOW_START {
            return r.bar;
        }
        let start = w.window_start(offset);
        let page = match start {
            x if x == 2 * WINDOW_START => page(w.map.ce_base),
            x if x == 3 * WINDOW_START => page(w.map.umac_base),
            _ => r.select.map_or(w.current, |v| v & !WINDOW_ENABLE_BIT) & PAGE_MASK,
        };
        (page << PAGE_SHIFT) | (r.bar & WINDOW_RANGE_MASK)
    }

    proptest! {
        #[test]
        fn route_reaches_the_address(offset in 0u32..0x0200_0000, cur in 0u32..0x4_0000, st: bool) {
            let mut w = Window::new(if st { STATIC } else { DYNAMIC });
            w.current = cur;
            let r = w.route(offset);
            prop_assert!((r.bar as usize) < crate::regs::BAR_LEN);
            prop_assert_eq!(reached(&w, r, offset), offset);
            if let Some(v) = r.select {
                // Static pages survive a window-1 selection.
                prop_assert_eq!(v & STATIC_MASK, cur & STATIC_MASK);
            }
            w.apply(r);
            prop_assert_eq!(w.route(offset).select, None);
        }
    }
}
