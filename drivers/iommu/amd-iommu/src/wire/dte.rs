//! Device table entries (AMD IOMMU specification §2.2.2 "Device Table
//! Entry Format"; Linux `amd_iommu_types.h` `DTE_*`, `DEV_ENTRY_*`,
//! `iommu.c` `amd_iommu_set_dte_v1()`, `set_dte_passthrough()`,
//! `amd_iommu_make_clear_dte()`, `init.c` `set_dev_entry_from_acpi_range()`).
//!
//! A DTE is 256 bits, four little-endian quadwords, indexed by the
//! requester id. Pure encode/decode.

/// Bytes per entry (`DEV_TABLE_ENTRY_SIZE`).
pub const DTE_SIZE: usize = 32;

/// `DTE_FLAG_V`: the entry is valid. With `V` clear the IOMMU passes the
/// device's DMA through untranslated.
pub const DTE_FLAG_V: u64 = 1 << 0;
/// `DTE_FLAG_TV`: the translation fields are valid.
pub const DTE_FLAG_TV: u64 = 1 << 1;
/// `DTE_FLAG_HAD`: host access/dirty update.
pub const DTE_FLAG_HAD: u64 = 3 << 7;
/// `DTE_MODE_MASK`: the host page-table depth (0 = no translation).
pub const DTE_MODE_SHIFT: u32 = 9;
/// `DTE_HOST_TRP`: the host page-table root, bits 51:12.
pub const DTE_HOST_TRP: u64 = 0x000f_ffff_ffff_f000;
/// `DTE_FLAG_PPR`.
pub const DTE_FLAG_PPR: u64 = 1 << 52;
/// `DTE_FLAG_GV`: guest translation valid.
pub const DTE_FLAG_GV: u64 = 1 << 55;
/// `DTE_FLAG_IR`: reads allowed.
pub const DTE_FLAG_IR: u64 = 1 << 61;
/// `DTE_FLAG_IW`: writes allowed.
pub const DTE_FLAG_IW: u64 = 1 << 62;
/// `DTE_DOMID_MASK` (quadword 1).
pub const DTE_DOMID_MASK: u64 = 0xffff;
/// `DTE_FLAG_IOTLB` (quadword 1): device IOTLB (ATS) enabled.
pub const DTE_FLAG_IOTLB: u64 = 1 << 32;
/// `DEV_ENTRY_SYSMGT1`/`SYSMGT2` (quadword 1, bits 41:40).
pub const DTE_DATA1_SYSMGT_MASK: u64 = 3 << 40;
/// Quadword 2's interrupt remapping fields Linux preserves across DMA
/// updates (`DTE_DATA2_INTR_MASK`: everything but bits 55:52).
pub const DTE_DATA2_INTR_MASK: u64 = !(0xf << 52);
/// `DEV_ENTRY_INIT_PASS`, `EINT_PASS`, `NMI_PASS`, `LINT0_PASS`,
/// `LINT1_PASS` (quadword 2, bits 56, 57, 58, 62, 63).
pub const DTE_DATA2_PASS_MASK: u64 = (1 << 56) | (1 << 57) | (1 << 58) | (1 << 62) | (1 << 63);

/// `ACPI_DEVFLAG_INITPASS`.
pub const ACPI_DEVFLAG_INITPASS: u8 = 0x01;
/// `ACPI_DEVFLAG_EXTINT`.
pub const ACPI_DEVFLAG_EXTINT: u8 = 0x02;
/// `ACPI_DEVFLAG_NMI`.
pub const ACPI_DEVFLAG_NMI: u8 = 0x04;
/// `ACPI_DEVFLAG_SYSMGT1`.
pub const ACPI_DEVFLAG_SYSMGT1: u8 = 0x10;
/// `ACPI_DEVFLAG_SYSMGT2`.
pub const ACPI_DEVFLAG_SYSMGT2: u8 = 0x20;
/// `ACPI_DEVFLAG_LINT0`.
pub const ACPI_DEVFLAG_LINT0: u8 = 0x40;
/// `ACPI_DEVFLAG_LINT1`.
pub const ACPI_DEVFLAG_LINT1: u8 = 0x80;

/// One device table entry.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Default, Hash)]
pub struct Dte(pub [u64; 4]);

impl Dte {
    /// All zero: `V` clear, so the IOMMU does not translate the device
    /// (a fresh table's state).
    pub const NONE: Self = Self([0; 4]);

    /// Linux `amd_iommu_make_clear_dte()` (the blocking domain): `V` set,
    /// `TV` clear: the IOMMU has no translation for the device and blocks
    /// its DMA.
    #[must_use]
    pub const fn blocked() -> Self {
        Self([DTE_FLAG_V, 0, 0, 0])
    }

    /// Linux `init_device_table_dma()`: `V` and `TV` with mode 0 and no
    /// permission, every DMA blocked (what Linux writes for every device
    /// before enabling the IOMMU).
    #[must_use]
    pub const fn no_dma() -> Self {
        Self([DTE_FLAG_V | DTE_FLAG_TV, 0, 0, 0])
    }

    /// Linux `amd_iommu_set_dte_v1()`: translate through the `mode`-level
    /// v1 table at `root` (4 KiB aligned, below 2^52) in domain `domid`,
    /// reads and writes allowed by the DTE (the PTEs decide).
    #[must_use]
    pub const fn translated(domid: u16, mode: u8, root: u64) -> Self {
        Self([
            DTE_FLAG_V
                | DTE_FLAG_TV
                | ((mode as u64 & 7) << DTE_MODE_SHIFT)
                | (root & DTE_HOST_TRP)
                | DTE_FLAG_IR
                | DTE_FLAG_IW,
            domid as u64,
            0,
            0,
        ])
    }

    /// Linux `set_dte_passthrough()` (the identity domain): `V`, `TV`,
    /// mode 0, reads and writes allowed: DMA passes untranslated.
    #[must_use]
    pub const fn pass_through(domid: u16) -> Self {
        Self([
            DTE_FLAG_V | DTE_FLAG_TV | DTE_FLAG_IR | DTE_FLAG_IW,
            domid as u64,
            0,
            0,
        ])
    }

    /// Linux `set_dev_entry_from_acpi_range()`: the IVHD device entry's DTE
    /// setting flags (interrupt pass-through, system management), with
    /// erratum 63 applied (`SysMgt == 01b` also sets `IW`).
    #[must_use]
    pub const fn with_acpi_flags(self, flags: u8) -> Self {
        let mut d = self.0;
        d[2] |= bit_if(flags, ACPI_DEVFLAG_INITPASS, 56)
            | bit_if(flags, ACPI_DEVFLAG_EXTINT, 57)
            | bit_if(flags, ACPI_DEVFLAG_NMI, 58)
            | bit_if(flags, ACPI_DEVFLAG_LINT0, 62)
            | bit_if(flags, ACPI_DEVFLAG_LINT1, 63);
        d[1] |= bit_if(flags, ACPI_DEVFLAG_SYSMGT1, 40) | bit_if(flags, ACPI_DEVFLAG_SYSMGT2, 41);
        if (d[1] & DTE_DATA1_SYSMGT_MASK) >> 40 == 1 {
            d[0] |= DTE_FLAG_IW;
        }
        Self(d)
    }

    /// The bits of `self` a DMA update keeps: the interrupt remapping
    /// fields of quadword 2 (`DTE_DATA2_INTR_MASK`, Linux
    /// `write_dte_upper128()`) and the persistent IVHD flags (Linux
    /// restores them from its `amd_ivhd_dev_flags_list` in
    /// `amd_iommu_make_clear_dte()`).
    #[must_use]
    pub const fn persistent(self) -> Self {
        Self([
            0,
            self.0[1] & DTE_DATA1_SYSMGT_MASK,
            self.0[2] & DTE_DATA2_INTR_MASK,
            0,
        ])
    }

    /// `new` with `self`'s persistent bits carried over ([`persistent`](Self::persistent)),
    /// as a DMA-only update writes it. Erratum 63's `IW` follows `SysMgt`.
    #[must_use]
    pub const fn carry_into(self, new: Self) -> Self {
        let p = self.persistent();
        let mut d = new.0;
        d[1] = (d[1] & !DTE_DATA1_SYSMGT_MASK) | p.0[1];
        d[2] = (d[2] & !DTE_DATA2_INTR_MASK) | p.0[2];
        if d[0] & DTE_FLAG_V != 0 && (d[1] & DTE_DATA1_SYSMGT_MASK) >> 40 == 1 {
            d[0] |= DTE_FLAG_IW;
        }
        Self(d)
    }

    /// `V`.
    #[must_use]
    pub const fn is_valid(self) -> bool {
        self.0[0] & DTE_FLAG_V != 0
    }
    /// `TV`.
    #[must_use]
    pub const fn translation_valid(self) -> bool {
        self.0[0] & DTE_FLAG_TV != 0
    }
    /// The host table depth (0 = no translation; 7 is reserved).
    #[must_use]
    pub const fn mode(self) -> u8 {
        (self.0[0] >> DTE_MODE_SHIFT & 7) as u8
    }
    /// The host table root.
    #[must_use]
    pub const fn root(self) -> u64 {
        self.0[0] & DTE_HOST_TRP
    }
    /// The domain id.
    #[must_use]
    pub const fn domain_id(self) -> u16 {
        (self.0[1] & DTE_DOMID_MASK) as u16
    }
    /// `IR`.
    #[must_use]
    pub const fn read(self) -> bool {
        self.0[0] & DTE_FLAG_IR != 0
    }
    /// `IW`.
    #[must_use]
    pub const fn write(self) -> bool {
        self.0[0] & DTE_FLAG_IW != 0
    }
    /// `GV`.
    #[must_use]
    pub const fn guest_valid(self) -> bool {
        self.0[0] & DTE_FLAG_GV != 0
    }

    /// The low 128 bits (quadwords 0 and 1, holding `V`).
    #[must_use]
    pub const fn lower(self) -> [u64; 2] {
        [self.0[0], self.0[1]]
    }
    /// The high 128 bits.
    #[must_use]
    pub const fn upper(self) -> [u64; 2] {
        [self.0[2], self.0[3]]
    }

    /// The order Linux `update_dte256()` writes a change from `old` to
    /// `self` in (the IOMMU reads the entry in one 256-bit access; the
    /// driver writes two 128-bit halves): `true` = upper half first (`V`
    /// written last, when setting), `false` = lower half first (`V`
    /// cleared first). Neither entry here carries a guest table, so the
    /// GV cases reduce to these.
    #[must_use]
    pub const fn upper_first(self, old: Self) -> bool {
        !old.is_valid() || self.is_valid()
    }

    /// Little-endian bytes.
    #[must_use]
    pub fn to_bytes(self) -> [u8; DTE_SIZE] {
        let mut b = [0u8; DTE_SIZE];
        for (i, q) in self.0.iter().enumerate() {
            b[i * 8..i * 8 + 8].copy_from_slice(&q.to_le_bytes());
        }
        b
    }
    /// From little-endian bytes.
    #[must_use]
    pub fn from_bytes(b: &[u8; DTE_SIZE]) -> Self {
        let mut q = [0u64; 4];
        for (i, v) in q.iter_mut().enumerate() {
            let mut w = [0u8; 8];
            w.copy_from_slice(&b[i * 8..i * 8 + 8]);
            *v = u64::from_le_bytes(w);
        }
        Self(q)
    }
}

/// Bytes Linux gives a device table covering requester ids
/// `0..=last_devid` (`alloc_pci_segment()`): the entries rounded up to a
/// power of two, at least 4 KiB; 2 MiB (every id) when `force_max`
/// ([`Quirks::FORCE_MAX_DEV_TABLE`](crate::quirks::Quirks::FORCE_MAX_DEV_TABLE)).
#[must_use]
pub const fn table_bytes(last_devid: u16, force_max: bool) -> usize {
    if force_max {
        return 0x10000 * DTE_SIZE;
    }
    let need = (last_devid as usize + 1) * DTE_SIZE;
    let p = need.next_power_of_two();
    if p < 4096 { 4096 } else { p }
}

const fn bit_if(flags: u8, mask: u8, bit: u32) -> u64 {
    if flags & mask != 0 { 1 << bit } else { 0 }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn linux_entries() {
        let t = Dte::translated(5, 3, 0x1234_5000);
        assert_eq!(
            t.0[0],
            1 | 2 | (3 << 9) | 0x1234_5000 | (1 << 61) | (1 << 62)
        );
        assert_eq!(t.0[1], 5);
        assert!(t.is_valid() && t.translation_valid() && t.read() && t.write());
        assert_eq!((t.mode(), t.root(), t.domain_id()), (3, 0x1234_5000, 5));
        let p = Dte::pass_through(1);
        assert_eq!(p.mode(), 0);
        assert!(p.read() && p.write());
        assert_eq!(Dte::blocked().0, [1, 0, 0, 0]);
        assert_eq!(Dte::from_bytes(&t.to_bytes()), t);
        // Erratum 63.
        let a = Dte::blocked().with_acpi_flags(ACPI_DEVFLAG_SYSMGT1 | ACPI_DEVFLAG_LINT0);
        assert_eq!(a.0[1], 1 << 40);
        assert_eq!(a.0[2], 1 << 62);
        assert!(a.write());
        let carried = a.carry_into(Dte::translated(2, 3, 0x8000));
        assert_eq!(carried.0[1], 2 | (1 << 40));
        assert_eq!(carried.0[2], 1 << 62);
        assert!(Dte::translated(2, 3, 0).upper_first(Dte::NONE));
        assert!(!Dte::NONE.upper_first(Dte::blocked()));
    }

    #[test]
    fn table_sizes() {
        assert_eq!(table_bytes(0, false), 4096);
        assert_eq!(table_bytes(127, false), 4096);
        assert_eq!(table_bytes(128, false), 8192);
        assert_eq!(table_bytes(0xffff, false), 2 << 20);
        assert_eq!(table_bytes(5, true), 2 << 20);
    }
}
