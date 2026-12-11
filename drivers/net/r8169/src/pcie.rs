//! What `r8169_main.c` does to PCI configuration space, over the caller's
//! [`PciConfig`]: `rtl_disable_clock_request()`/`rtl_enable_clock_request()`
//! (`PCI_EXP_LNKCTL_CLKREQ_EN`), `pcie_set_readrq()` in `rtl_jumbo_config()`,
//! the ECAM writes of `rtl_set_aspm_entry_latency()` and
//! `rtl_disable_zrxdc_timeout()`, the latency timer and cache line size of
//! `rtl8169_init_phy()` on 8169, and `pci_status_get_and_clear_errors()`.
//!
//! The PCI Express capability itself is `hw::pci::pcie`'s ([`ExpCap`],
//! [`Devctl`], [`Lnkctl`], [`readrq_code`]); this module only names the
//! Realtek-specific bytes. Like Linux's `pcie_capability_clear_and_set_word()`,
//! every read-modify-write writes back even when nothing changed.

use hw::PciConfig;
use hw::pci::pcie::{Devctl, ExpCap, Lnkctl, readrq_code};

use hw::pci::{PCI_COMMAND, PCI_STATUS};

/// `PCI_COMMAND_MASTER` (`pci_set_master()`/`pci_clear_master()`).
pub const PCI_COMMAND_MASTER: u16 = 0x0004;
/// `PCI_STATUS_ERROR_BITS`: the write-1-to-clear error bits
/// `pci_status_get_and_clear_errors()` returns.
pub const PCI_STATUS_ERROR_BITS: u16 = 0xf900;
/// `PCI_CACHE_LINE_SIZE`.
pub const PCI_CACHE_LINE_SIZE: u16 = 0x0c;
/// `PCI_LATENCY_TIMER`.
pub const PCI_LATENCY_TIMER: u16 = 0x0d;
/// The configuration-space byte "according to Realtek ... controls the
/// L0s/L1 entrance latency" (`rtl_set_aspm_entry_latency()`).
pub const ASPM_ENTRY_LATENCY_OFFSET: u16 = 0x070f;
/// The CSI dword the latency byte lives in (its top byte).
pub const ASPM_ENTRY_LATENCY_CSI: u16 = 0x070c;
/// `RTL_GEN3_RELATED_OFF` (`rtl_disable_zrxdc_timeout()`).
pub const RTL_GEN3_RELATED_OFF: u16 = 0x0890;
/// `RTL_GEN3_ZRXDC_NONCOMPL`.
pub const RTL_GEN3_ZRXDC_NONCOMPL: u8 = 0x1;
/// `PCI_LATENCY_TIMER` value `rtl8169_init_phy()` writes on 8169.
pub const RTL8169_LATENCY_TIMER: u8 = 0x40;
/// `PCI_CACHE_LINE_SIZE` value `rtl8169_init_phy()` writes on 8169.
pub const RTL8169_CACHE_LINE_SIZE: u8 = 0x08;

/// `pcie_capability_clear_word(pdev, PCI_EXP_LNKCTL, PCI_EXP_LNKCTL_CLKREQ_EN)`
/// (`rtl_disable_clock_request()`). Returns `false` if the function is not
/// PCI Express.
pub fn disable_clock_request<C: PciConfig + ?Sized>(cfg: &C) -> bool {
    set_clkreq(cfg, false)
}

/// `pcie_capability_set_word(pdev, PCI_EXP_LNKCTL, PCI_EXP_LNKCTL_CLKREQ_EN)`
/// (`rtl_enable_clock_request()`).
pub fn enable_clock_request<C: PciConfig + ?Sized>(cfg: &C) -> bool {
    set_clkreq(cfg, true)
}

fn set_clkreq<C: PciConfig + ?Sized>(cfg: &C, on: bool) -> bool {
    let Some(cap) = ExpCap::find(cfg) else {
        return false;
    };
    cap.modify_lnkctl(cfg, |l| l.with(Lnkctl::CLKREQ_EN, u16::from(on)));
    true
}

/// `pcie_set_readrq(pdev, rq)`: program the Max Read Request Size (`rq` a
/// power of two in 128..=4096). Returns `false` if not PCI Express or `rq`
/// is not encodable.
pub fn set_readrq<C: PciConfig + ?Sized>(cfg: &C, rq: u32) -> bool {
    let (Some(code), Some(cap)) = (readrq_code(rq), ExpCap::find(cfg)) else {
        return false;
    };
    cap.modify_devctl(cfg, |d| d.with(Devctl::READRQ, u16::from(code)));
    true
}

/// `pci_status_get_and_clear_errors()`: read `PCI_STATUS`, write back the
/// error bits that were set, return them.
pub fn status_get_and_clear_errors<C: PciConfig + ?Sized>(cfg: &C) -> u16 {
    let status = cfg.read16(PCI_STATUS) & PCI_STATUS_ERROR_BITS;
    if status != 0 {
        cfg.write16(PCI_STATUS, status);
    }
    status
}

/// `rtl8169_init_phy()`'s 8169 fixups: `PCI_LATENCY_TIMER = 0x40`,
/// `PCI_CACHE_LINE_SIZE = 0x08`.
pub fn rtl8169_init_phy_fixups<C: PciConfig + ?Sized>(cfg: &C) {
    cfg.write8(PCI_LATENCY_TIMER, RTL8169_LATENCY_TIMER);
    cfg.write8(PCI_CACHE_LINE_SIZE, RTL8169_CACHE_LINE_SIZE);
}

/// `pci_set_master()` / `pci_clear_master()`.
pub fn set_master<C: PciConfig + ?Sized>(cfg: &C, on: bool) {
    let cmd = cfg.read16(PCI_COMMAND);
    let new = if on {
        cmd | PCI_COMMAND_MASTER
    } else {
        cmd & !PCI_COMMAND_MASTER
    };
    cfg.write16(PCI_COMMAND, new);
}
