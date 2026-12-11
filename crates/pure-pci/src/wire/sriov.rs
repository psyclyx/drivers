//! SR-IOV arithmetic (`iov.c`): the routing id of a virtual function
//! (`pci_iov_virtfn_bus()`, `pci_iov_virtfn_devfn()`) and the system page
//! size `sriov_init()` chooses.

/// `PCI_DEVFN(slot, func)`.
#[inline]
#[must_use]
pub const fn devfn(slot: u8, func: u8) -> u8 {
    ((slot & 0x1f) << 3) | (func & 7)
}
/// `PCI_SLOT(devfn)`.
#[inline]
#[must_use]
pub const fn slot(devfn: u8) -> u8 {
    (devfn >> 3) & 0x1f
}
/// `PCI_FUNC(devfn)`.
#[inline]
#[must_use]
pub const fn func(devfn: u8) -> u8 {
    devfn & 7
}

/// The routing-id arithmetic shared by both functions: the PF's
/// `bus:devfn` plus `offset + stride * vf_id` as a 16-bit routing id.
#[inline]
#[must_use]
const fn vf_rid(bus: u8, pf_devfn: u8, offset: u16, stride: u16, vf_id: u16) -> u32 {
    ((bus as u32) << 8) + pf_devfn as u32 + offset as u32 + stride as u32 * vf_id as u32
}

/// `pci_iov_virtfn_bus()`: the bus number of VF `vf_id` (0-based) of a PF
/// at `bus:pf_devfn` with `PCI_SRIOV_VF_OFFSET` and `PCI_SRIOV_VF_STRIDE`.
/// `None` if it does not fit in 8 bits (`sriov_enable()`: "bus out of
/// range").
#[inline]
#[must_use]
pub const fn vf_bus(bus: u8, pf_devfn: u8, offset: u16, stride: u16, vf_id: u16) -> Option<u8> {
    let rid = vf_rid(bus, pf_devfn, offset, stride, vf_id);
    let b = rid >> 8;
    if b > 0xff { None } else { Some(b as u8) }
}

/// `pci_iov_virtfn_devfn()`.
#[inline]
#[must_use]
pub const fn vf_devfn(pf_devfn: u8, offset: u16, stride: u16, vf_id: u16) -> u8 {
    (pf_devfn as u32 + offset as u32 + stride as u32 * vf_id as u32) as u8
}

/// `sriov_init()`'s page size: the smallest supported size that is at
/// least the system page (`1 << page_shift`), as a `PCI_SRIOV_SYS_PGSIZE`
/// bit (bit n means 4 KiB << n). `None` when nothing fits (`-EIO`).
#[must_use]
pub const fn system_page_size(sup_pgsize: u32, page_shift: u32) -> Option<u32> {
    let i = page_shift.saturating_sub(12);
    if i >= 32 {
        return None;
    }
    let pgsz = sup_pgsize & !((1u32 << i) - 1);
    if pgsz == 0 {
        return None;
    }
    Some(pgsz & pgsz.wrapping_neg())
}

/// `compute_max_vf_buses()`'s per-count check: offset must be non-zero,
/// and stride must be non-zero when more than one VF is enabled.
#[inline]
#[must_use]
pub const fn offsets_valid(nr_virtfn: u16, offset: u16, stride: u16) -> bool {
    offset != 0 && (nr_virtfn <= 1 || stride != 0)
}

#[cfg(test)]
mod tests {
    use super::*;
    use proptest::prelude::*;

    #[test]
    fn routing_ids() {
        assert_eq!(devfn(3, 1), 0x19);
        assert_eq!(slot(0x19), 3);
        assert_eq!(func(0x19), 1);
        // PF at 01:00.0, offset 0x80, stride 2: VF0 = 01:10.0, VF7 = 01:11.6.
        assert_eq!(vf_bus(1, 0, 0x80, 2, 0), Some(1));
        assert_eq!(vf_devfn(0, 0x80, 2, 0), 0x80);
        assert_eq!(vf_devfn(0, 0x80, 2, 7), 0x8e);
        // Spilling into the next bus.
        assert_eq!(vf_bus(1, 0, 0x100, 1, 0), Some(2));
        assert_eq!(vf_devfn(0, 0x100, 1, 0), 0);
        assert_eq!(vf_bus(0xff, 0, 0x100, 1, 0), None);
        assert_eq!(system_page_size(0x553, 12), Some(1));
        assert_eq!(system_page_size(0x553, 14), Some(0x10));
        assert_eq!(system_page_size(0x1, 14), None);
        assert_eq!(system_page_size(0x553, 60), None);
        assert!(offsets_valid(1, 0x80, 0));
        assert!(!offsets_valid(2, 0x80, 0));
        assert!(!offsets_valid(1, 0, 1));
    }

    proptest! {
        #[test]
        fn vf_rid_decomposes(bus: u8, pf: u8, off: u16, stride: u16, id in 0u16..256) {
            let rid = vf_rid(bus, pf, off, stride, id);
            prop_assert_eq!(vf_devfn(pf, off, stride, id), rid as u8);
            if let Some(b) = vf_bus(bus, pf, off, stride, id) {
                prop_assert_eq!(u32::from(b), rid >> 8);
            } else {
                prop_assert!(rid >> 8 > 0xff);
            }
        }

        #[test]
        fn page_size_is_supported_and_minimal(sup: u32, shift in 12u32..40) {
            if let Some(p) = system_page_size(sup, shift) {
                prop_assert_eq!(p.count_ones(), 1);
                prop_assert_ne!(sup & p, 0);
                prop_assert!(p.trailing_zeros() >= shift - 12);
                let smaller = sup & (p - 1) & !((1u32 << (shift - 12)) - 1);
                prop_assert_eq!(smaller, 0);
            }
        }
    }
}
