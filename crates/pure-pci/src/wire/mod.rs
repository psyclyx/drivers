//! Pure encode/decode over configuration-space words: usable without the
//! rest of the crate by a model, a fuzzer or a reader of an `lspci -xxxx`
//! dump. Every function here is total over its inputs, allocation-free and
//! `const` where the arithmetic allows; each has a proptest against a
//! model in its module and, where the inputs are bounded, a Kani harness in
//! `src/proofs.rs`.
//!
//! | Module | Linux source |
//! |--------|--------------|
//! | [`bar`] | `probe.c`: `decode_bar()`, `pci_size()`, `__pci_read_base()`; `setup-res.c`: `pci_std_update_resource()` |
//! | [`bridge`] | `probe.c`: `pci_read_bridge_io/mmio/mmio_pref()`; `setup-bus.c`: `pci_setup_bridge_io/mmio/mmio_pref()`; `pci_scan_bridge_extend()`'s bus-number dword |
//! | [`pcie`] | `access.c`: `pcie_capability_reg_implemented()`; `pci.c`: `pcie_get_mps()`, `pcie_set_mps()`, `pcie_get_readrq()`, `pcie_get_supported_speeds()`, `PCIE_SPEED2MBS_ENC`; `probe.c`: `pci_configure_mps()`, `pcie_bus_configure_settings()` |
//! | [`msi`] | `msi/msi.c`: `msi_setup_msi_desc()`, `msi_multi_mask()`, `pci_msi_vec_count()` |
//! | [`pm`] | `pci.c`: `pci_pm_init()`, `pci_set_low_power_state()`, `pci_pme_capable()` |
//! | [`aer`] | `pcie/aer.c`: the error string tables, `AER_GET_AGENT`, `AER_GET_LAYER_ERROR`, `aer_isr_one_error()`, `aer_compute_anfe_status()`, `tlp_header_logged()`, `aer_print_error()` |
//! | [`aspm`] | `pcie/aspm.c`: `calc_l0s/l1_latency()`, `calc_l0s/l1_acceptable()`, `pcie_aspm_check_latency()`, `encode_l12_threshold()`, `calc_l12_pwron()`, `aspm_calc_l12_info()`, `policy_to_aspm_state()`, `pcie_config_aspm_link()`'s register conversion |
//! | [`hotplug`] | `hotplug/pciehp_hpc.c`: `pciehp_isr()`; `pciehp_ctrl.c`: `pciehp_handle_button_press()`, `pciehp_handle_presence_or_link_change()`, `pciehp_handle_disable_request()`, the slot state machine |
//! | [`dpc`] | `pcie/dpc.c`: `dpc_process_error()`'s reason decode, `pci_dpc_init()`'s log size, `rp_pio_error_string[]` |
//! | [`sriov`] | `iov.c`: `pci_iov_virtfn_bus()`, `pci_iov_virtfn_devfn()`, `sriov_init()`'s page-size choice |
//! | [`misc`] | `pcie/ptm.c`: `pci_ptm_init()`'s granularity rule, `__pci_enable_ptm()`'s control word; `pci.c`: `pci_std_enable_acs()`, `pci_acs_flags_enabled()`, `pci_configure_ari()` |

pub mod aer;
pub mod aspm;
pub mod bar;
pub mod bridge;
pub mod dpc;
pub mod hotplug;
pub mod misc;
pub mod msi;
pub mod pcie;
pub mod pm;
pub mod sriov;

/// A bus-address range, inclusive at both ends (Linux `struct resource`
/// and `struct pci_bus_region` keep `end` inclusive; a bridge window's
/// limit register holds the last byte).
#[derive(Debug, Clone, Copy, PartialEq, Eq, Hash)]
pub struct Range {
    /// First byte.
    pub start: u64,
    /// Last byte.
    pub end: u64,
}

impl Range {
    /// `start..=end`.
    #[must_use]
    pub const fn new(start: u64, end: u64) -> Self {
        Self { start, end }
    }
    /// A range of `size` bytes at `start`; `size == 0` yields an empty
    /// range with `end < start`.
    #[must_use]
    pub const fn from_size(start: u64, size: u64) -> Self {
        Self {
            start,
            end: start.wrapping_add(size).wrapping_sub(1),
        }
    }
    /// Bytes covered (`resource_size()`); 0 when `end < start`.
    #[must_use]
    pub const fn size(&self) -> u64 {
        if self.end < self.start {
            0
        } else {
            self.end - self.start + 1
        }
    }
    /// Is the range empty?
    #[must_use]
    pub const fn is_empty(&self) -> bool {
        self.end < self.start
    }
    /// Does `self` contain `other` entirely?
    #[must_use]
    pub const fn contains(&self, other: &Range) -> bool {
        other.start >= self.start && other.end <= self.end && !other.is_empty()
    }
    /// Do the two ranges share any byte?
    #[must_use]
    pub const fn overlaps(&self, other: &Range) -> bool {
        !self.is_empty() && !other.is_empty() && self.start <= other.end && other.start <= self.end
    }
}

/// `ALIGN(x, a)` for a power-of-two `a`, saturating instead of wrapping.
#[inline]
#[must_use]
pub const fn align_up(x: u64, align: u64) -> u64 {
    if align <= 1 {
        return x;
    }
    let m = align - 1;
    match x.checked_add(m) {
        Some(v) => v & !m,
        None => !m,
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use proptest::prelude::*;

    #[test]
    fn range_basics() {
        let r = Range::from_size(0x1000, 0x100);
        assert_eq!(r, Range::new(0x1000, 0x10ff));
        assert_eq!(r.size(), 0x100);
        assert!(r.contains(&Range::new(0x1000, 0x1000)));
        assert!(!r.contains(&Range::new(0x10ff, 0x1100)));
        assert!(r.overlaps(&Range::new(0x10ff, 0x2000)));
        assert!(!r.overlaps(&Range::new(0x1100, 0x2000)));
        let e = Range::from_size(0x1000, 0);
        assert!(e.is_empty());
        assert_eq!(e.size(), 0);
        assert!(!e.overlaps(&r));
        assert_eq!(align_up(0x1001, 0x1000), 0x2000);
        assert_eq!(align_up(0x1000, 0x1000), 0x1000);
        assert_eq!(align_up(7, 1), 7);
        assert_eq!(align_up(u64::MAX - 1, 0x1000), !0xfff);
    }

    proptest! {
        #[test]
        fn align_up_is_aligned_and_minimal(x in 0u64..(1 << 60), shift in 0u32..40) {
            let a = 1u64 << shift;
            let y = align_up(x, a);
            prop_assert_eq!(y % a, 0);
            prop_assert!(y >= x && y - x < a);
        }
    }
}
