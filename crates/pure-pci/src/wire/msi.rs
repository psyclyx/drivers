//! MSI capability arithmetic (`msi/msi.c`: `msi_setup_msi_desc()`,
//! `pci_msi_vec_count()`, `msi_multi_mask()`, the `PCI_MSI_*` register
//! positions that depend on the 64-bit flag) and the MSI-X table size.

use crate::regs::{
    MsiFlags, MsixFlags, PCI_MSI_DATA_32, PCI_MSI_DATA_64, PCI_MSI_MASK_32, PCI_MSI_MASK_64,
    PCI_MSI_PENDING_32, PCI_MSI_PENDING_64,
};

/// The MSI message control word decoded (`msi_attrib` in `struct msi_desc`).
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct MsiInfo {
    /// `PCI_MSI_FLAGS_ENABLE`.
    pub enabled: bool,
    /// `PCI_MSI_FLAGS_64BIT`: the address is 64 bits (two registers).
    pub is_64: bool,
    /// `PCI_MSI_FLAGS_MASKBIT`: per-vector masking.
    pub can_mask: bool,
    /// `PCI_MSI_FLAGS_QMASK`: log2 of the vectors the function requests.
    pub multi_cap: u8,
    /// `PCI_MSI_FLAGS_QSIZE`: log2 of the vectors enabled.
    pub multiple: u8,
}

impl MsiInfo {
    /// Decode `PCI_MSI_FLAGS`.
    #[must_use]
    pub fn decode(flags: u16) -> Self {
        let f = MsiFlags(flags);
        Self {
            enabled: f.is_set(MsiFlags::ENABLE),
            is_64: f.is_set(MsiFlags::IS_64),
            can_mask: f.is_set(MsiFlags::MASKBIT),
            multi_cap: f.get(MsiFlags::MULTI_CAP) as u8,
            multiple: f.get(MsiFlags::MULTIPLE) as u8,
        }
    }
    /// `pci_msi_vec_count()`: `1 << multi_cap` (1..=32).
    #[must_use]
    pub const fn vec_count(&self) -> u16 {
        1 << (self.multi_cap & 7)
    }
    /// Offset into the capability of the mask register
    /// (`desc.pci.mask_pos`): `PCI_MSI_MASK_64` or `PCI_MSI_MASK_32`.
    #[must_use]
    pub const fn mask_pos(&self) -> u16 {
        mask_pos(self.is_64)
    }
    /// Offset of the data word.
    #[must_use]
    pub const fn data_pos(&self) -> u16 {
        data_pos(self.is_64)
    }
    /// Offset of the pending register.
    #[must_use]
    pub const fn pending_pos(&self) -> u16 {
        pending_pos(self.is_64)
    }
}

/// `PCI_MSI_MASK_64` or `PCI_MSI_MASK_32`.
#[inline]
#[must_use]
pub const fn mask_pos(is_64: bool) -> u16 {
    if is_64 {
        PCI_MSI_MASK_64
    } else {
        PCI_MSI_MASK_32
    }
}
/// `PCI_MSI_DATA_64` or `PCI_MSI_DATA_32`.
#[inline]
#[must_use]
pub const fn data_pos(is_64: bool) -> u16 {
    if is_64 {
        PCI_MSI_DATA_64
    } else {
        PCI_MSI_DATA_32
    }
}
/// `PCI_MSI_PENDING_64` or `PCI_MSI_PENDING_32`.
#[inline]
#[must_use]
pub const fn pending_pos(is_64: bool) -> u16 {
    if is_64 {
        PCI_MSI_PENDING_64
    } else {
        PCI_MSI_PENDING_32
    }
}

/// `msi_setup_msi_desc()`'s `multiple = ilog2(__roundup_pow_of_two(nvec))`:
/// the log2 vector count to program for `nvec` vectors (1..=32).
#[inline]
#[must_use]
pub const fn multiple_for(nvec: u8) -> u8 {
    let n = if nvec == 0 { 1 } else { nvec as u32 };
    let p = n.next_power_of_two();
    (p.trailing_zeros() as u8) & 7
}

/// `msi_multi_mask()`: the mask-register bits covering `1 << multiple`
/// vectors (all 32 for `multiple >= 5`).
#[inline]
#[must_use]
pub const fn multi_mask(multiple: u8) -> u32 {
    if multiple >= 5 {
        u32::MAX
    } else {
        (1u32 << (1 << multiple)) - 1
    }
}

/// `msix_table_size(flags)`: `(flags & QSIZE) + 1`.
#[inline]
#[must_use]
pub fn msix_table_size(flags: u16) -> u16 {
    MsixFlags(flags).get(MsixFlags::QSIZE) + 1
}

#[cfg(test)]
mod tests {
    use super::*;
    use proptest::prelude::*;

    #[test]
    fn decode_and_positions() {
        // e1000e: 64-bit, per-vector masking, 1 vector.
        let i = MsiInfo::decode(0x0180);
        assert!(i.is_64 && i.can_mask && !i.enabled);
        assert_eq!(i.vec_count(), 1);
        assert_eq!(i.mask_pos(), 0x10);
        assert_eq!(i.data_pos(), 0x0c);
        assert_eq!(i.pending_pos(), 0x14);
        let i = MsiInfo::decode(0x0006);
        assert!(!i.is_64);
        assert_eq!(i.multi_cap, 3);
        assert_eq!(i.vec_count(), 8);
        assert_eq!(i.mask_pos(), 0x0c);
        assert_eq!(i.data_pos(), 0x08);
        assert_eq!(multiple_for(1), 0);
        assert_eq!(multiple_for(2), 1);
        assert_eq!(multiple_for(3), 2);
        assert_eq!(multiple_for(5), 3);
        assert_eq!(multiple_for(32), 5);
        assert_eq!(multiple_for(0), 0);
        assert_eq!(multi_mask(0), 1);
        assert_eq!(multi_mask(1), 3);
        assert_eq!(multi_mask(4), 0xffff);
        assert_eq!(multi_mask(5), u32::MAX);
        assert_eq!(msix_table_size(0x0004), 5);
        assert_eq!(msix_table_size(0x87ff), 2048);
    }

    proptest! {
        #[test]
        fn multiple_covers_nvec(nvec in 1u8..=32) {
            let m = multiple_for(nvec);
            prop_assert!((1u32 << m) >= u32::from(nvec));
            prop_assert!(m == 0 || (1u32 << (m - 1)) < u32::from(nvec));
            prop_assert_eq!(multi_mask(m).count_ones(), 1 << m);
        }
    }
}
