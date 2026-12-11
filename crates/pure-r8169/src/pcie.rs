//! What `r8169_main.c` does to PCI configuration space, over the caller's
//! [`PciConfig`]: `rtl_disable_clock_request()`/`rtl_enable_clock_request()`
//! (`PCI_EXP_LNKCTL_CLKREQ_EN`), `pcie_set_readrq()` in `rtl_jumbo_config()`,
//! the ECAM writes of `rtl_set_aspm_entry_latency()` and
//! `rtl_disable_zrxdc_timeout()`, the latency timer and cache line size of
//! `rtl8169_init_phy()` on 8169, and `pci_status_get_and_clear_errors()`.
//!
//! Offsets and names follow `include/uapi/linux/pci_regs.h`.

use pure_hw::PciConfig;
use pure_hw::pci::PCI_CAP_ID_EXP;

/// `PCI_COMMAND`.
pub const PCI_COMMAND: u16 = 0x04;
/// `PCI_STATUS`.
pub const PCI_STATUS: u16 = 0x06;
/// `PCI_STATUS_ERROR_BITS`: the write-1-to-clear error bits
/// `pci_status_get_and_clear_errors()` returns.
pub const PCI_STATUS_ERROR_BITS: u16 = 0xf900;
/// `PCI_CACHE_LINE_SIZE`.
pub const PCI_CACHE_LINE_SIZE: u16 = 0x0c;
/// `PCI_LATENCY_TIMER`.
pub const PCI_LATENCY_TIMER: u16 = 0x0d;
/// `PCI_EXP_DEVCTL` within the PCI Express capability.
pub const PCI_EXP_DEVCTL: u16 = 0x08;
/// `PCI_EXP_DEVCTL_READRQ`: the Max Read Request Size field.
pub const PCI_EXP_DEVCTL_READRQ: u16 = 0x7000;
/// `PCI_EXP_LNKCTL` within the PCI Express capability.
pub const PCI_EXP_LNKCTL: u16 = 0x10;
/// `PCI_EXP_LNKCTL_CLKREQ_EN`.
pub const PCI_EXP_LNKCTL_CLKREQ_EN: u16 = 0x0100;
/// `PCI_EXP_LNKCTL_ASPMC`: the ASPM control field.
pub const PCI_EXP_LNKCTL_ASPMC: u16 = 0x0003;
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

/// Offset of the PCI Express capability, if the function has one.
#[inline]
pub fn pcie_cap<C: PciConfig + ?Sized>(cfg: &C) -> Option<u16> {
    cfg.find_capability(PCI_CAP_ID_EXP)
        .map(|c| u16::from(c.offset))
}

/// `pcie_capability_clear_word(pdev, PCI_EXP_LNKCTL, PCI_EXP_LNKCTL_CLKREQ_EN)`
/// (`rtl_disable_clock_request()`). Returns `false` if the function is not
/// PCI Express.
pub fn disable_clock_request<C: PciConfig + ?Sized>(cfg: &C) -> bool {
    modify_lnkctl(cfg, PCI_EXP_LNKCTL_CLKREQ_EN, 0)
}

/// `pcie_capability_set_word(pdev, PCI_EXP_LNKCTL, PCI_EXP_LNKCTL_CLKREQ_EN)`
/// (`rtl_enable_clock_request()`).
pub fn enable_clock_request<C: PciConfig + ?Sized>(cfg: &C) -> bool {
    modify_lnkctl(cfg, 0, PCI_EXP_LNKCTL_CLKREQ_EN)
}

fn modify_lnkctl<C: PciConfig + ?Sized>(cfg: &C, clear: u16, set: u16) -> bool {
    let Some(cap) = pcie_cap(cfg) else {
        return false;
    };
    let off = cap + PCI_EXP_LNKCTL;
    let v = cfg.read16(off);
    let new = (v & !clear) | set;
    if new != v {
        cfg.write16(off, new);
    }
    true
}

/// `pcie_set_readrq(pdev, rq)`: program the Max Read Request Size (`rq` a
/// power of two in 128..=4096). Returns `false` if not PCI Express or `rq`
/// is not encodable.
pub fn set_readrq<C: PciConfig + ?Sized>(cfg: &C, rq: u32) -> bool {
    let Some(v) = readrq_encoding(rq) else {
        return false;
    };
    let Some(cap) = pcie_cap(cfg) else {
        return false;
    };
    let off = cap + PCI_EXP_DEVCTL;
    let cur = cfg.read16(off);
    let new = (cur & !PCI_EXP_DEVCTL_READRQ) | v;
    if new != cur {
        cfg.write16(off, new);
    }
    true
}

/// The `PCI_EXP_DEVCTL_READRQ` field value for `rq` bytes:
/// `(ffs(rq) - 8) << 12`, for powers of two in 128..=4096.
#[inline]
#[must_use]
pub const fn readrq_encoding(rq: u32) -> Option<u16> {
    if rq < 128 || rq > 4096 || !rq.is_power_of_two() {
        return None;
    }
    Some(((rq.trailing_zeros() - 7) << 12) as u16)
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

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn readrq() {
        assert_eq!(readrq_encoding(128), Some(0));
        assert_eq!(readrq_encoding(512), Some(2 << 12));
        assert_eq!(readrq_encoding(4096), Some(5 << 12));
        assert_eq!(readrq_encoding(4000), None);
        assert_eq!(readrq_encoding(64), None);
        assert_eq!(readrq_encoding(8192), None);
    }
}
