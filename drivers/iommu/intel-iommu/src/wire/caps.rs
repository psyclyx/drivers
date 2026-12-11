//! `CAP`/`ECAP` decoded into the numbers the driver decides with (VT-d
//! §11.4.2–3, Linux `cap_*`/`ecap_*` and `iommu_calculate_agaw()`).

use crate::regs::{Cap, Ecap, Ver};

/// `VTD_PAGE_SHIFT`: VT-d pages are 4 KiB regardless of the host's.
pub const VTD_PAGE_SHIFT: u32 = 12;
/// `VTD_PAGE_SIZE`.
pub const VTD_PAGE_SIZE: u64 = 1 << VTD_PAGE_SHIFT;
/// `LEVEL_STRIDE`: each page-table level resolves 9 bits.
pub const LEVEL_STRIDE: u32 = 9;
/// Linux `DEFAULT_DOMAIN_ADDRESS_WIDTH` (57): the widest domain it asks
/// for; [`Caps::agaw`] walks down from it to one the unit supports.
pub const DEFAULT_DOMAIN_ADDRESS_WIDTH: u8 = 57;
/// Domain id Linux reserves for pass-through and first-level entries
/// (`FLPT_DEFAULT_DID`); caching-mode units also reserve 0.
pub const FLPT_DEFAULT_DID: u16 = 1;
/// The first domain id Linux hands out (`IDA_START_DID`).
pub const IDA_START_DID: u16 = 2;

/// An adjusted guest address width: the depth of a second-level page
/// table. `agaw` 1 is 39 bits / 3 levels, 2 is 48 / 4, 3 is 57 / 5
/// (Linux `agaw_to_level()`, `agaw_to_width()`). It is also the value of
/// a context entry's `AW` field.
#[derive(Debug, Clone, Copy, PartialEq, Eq, PartialOrd, Ord)]
pub struct Agaw(u8);

impl Agaw {
    /// 3-level, 39-bit.
    pub const L3: Self = Self(1);
    /// 4-level, 48-bit.
    pub const L4: Self = Self(2);
    /// 5-level, 57-bit.
    pub const L5: Self = Self(3);

    /// From the `AW` encoding; `None` outside 1..=3 (the depths this
    /// driver walks; 0, 30 bits / 2 levels, is deprecated and Linux never
    /// picks it for its 57-bit default).
    #[must_use]
    pub const fn from_aw(aw: u8) -> Option<Self> {
        if aw >= 1 && aw <= 3 {
            Some(Self(aw))
        } else {
            None
        }
    }
    /// The `AW` encoding.
    #[must_use]
    pub const fn aw(self) -> u8 {
        self.0
    }
    /// Page-table levels (`agaw_to_level()`).
    #[must_use]
    pub const fn levels(self) -> u8 {
        self.0 + 2
    }
    /// Address bits translated (`agaw_to_width()`: `30 + 9 * agaw`).
    #[must_use]
    pub const fn width(self) -> u8 {
        30 + 9 * self.0
    }
}

/// Linux `width_to_agaw()`: `DIV_ROUND_UP(width - 30, 9)`, the shallowest
/// depth that covers `width` bits (0 for widths of 30 or less).
#[must_use]
pub const fn width_to_agaw(width: u8) -> u8 {
    if width <= 30 {
        0
    } else {
        (width - 30).div_ceil(LEVEL_STRIDE as u8)
    }
}

/// The capability registers of one unit, as read at attach.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct Caps {
    /// `DMAR_VER_REG`.
    pub ver: Ver,
    /// `DMAR_CAP_REG`.
    pub cap: Cap,
    /// `DMAR_ECAP_REG`.
    pub ecap: Ecap,
}

impl Caps {
    /// The three registers.
    #[must_use]
    pub const fn new(ver: Ver, cap: Cap, ecap: Ecap) -> Self {
        Self { ver, cap, ecap }
    }

    /// `(major, minor)` architecture version.
    #[must_use]
    pub fn version(&self) -> (u8, u8) {
        (self.ver.get(Ver::MAX) as u8, self.ver.get(Ver::MIN) as u8)
    }

    /// Number of domain ids, `2^(4 + 2 * ND)` (`cap_ndoms`); `ND` values
    /// above 6 are reserved and read as 6 (65536).
    #[must_use]
    pub fn num_domains(&self) -> u32 {
        let nd = self.cap.get(Cap::ND).min(6) as u32;
        1 << (4 + 2 * nd)
    }

    /// Can `did` name a translated domain? Linux hands out ids from
    /// [`IDA_START_DID`] (0 is reserved under caching mode, where the unit
    /// tags cached not-present entries with it; 1 is pass-through's).
    #[must_use]
    pub fn domain_id_usable(&self, did: u16) -> bool {
        did >= IDA_START_DID && u32::from(did) < self.num_domains()
    }

    /// Maximum guest address width in bits (`cap_mgaw`).
    #[must_use]
    pub fn mgaw(&self) -> u8 {
        self.cap.get(Cap::MGAW) as u8 + 1
    }

    /// The `SAGAW` bit set (`cap_sagaw`).
    #[must_use]
    pub fn sagaw(&self) -> u8 {
        self.cap.get(Cap::SAGAW) as u8
    }

    /// Linux `__iommu_calculate_agaw(iommu, max_gaw)` for legacy
    /// (second-level-only) mode: the deepest supported table no deeper than
    /// `width_to_agaw(max_gaw)`.
    #[must_use]
    pub fn agaw_up_to(&self, max_gaw: u8) -> Option<Agaw> {
        agaw_up_to(self.sagaw(), max_gaw)
    }

    /// `iommu_calculate_agaw()`: [`agaw_up_to`](Self::agaw_up_to) the
    /// 57-bit default.
    #[must_use]
    pub fn agaw(&self) -> Option<Agaw> {
        self.agaw_up_to(DEFAULT_DOMAIN_ADDRESS_WIDTH)
    }

    /// `iommu_calculate_max_sagaw()`: the deepest supported table. A
    /// pass-through context entry carries it in `AW`.
    #[must_use]
    pub fn max_agaw(&self) -> Option<Agaw> {
        self.agaw_up_to(64)
    }

    /// Caching mode (`cap_caching_mode`): not-present entries may be
    /// cached, so making one present needs an invalidation.
    #[must_use]
    pub fn caching_mode(&self) -> bool {
        self.cap.is_set(Cap::CM)
    }
    /// Write-buffer flushing required (`cap_rwbf`).
    #[must_use]
    pub fn rwbf(&self) -> bool {
        self.cap.is_set(Cap::RWBF)
    }
    /// Page-selective IOTLB invalidation (`cap_pgsel_inv`).
    #[must_use]
    pub fn psi(&self) -> bool {
        self.cap.is_set(Cap::PSI)
    }
    /// Largest PSI address mask (`cap_max_amask_val`).
    #[must_use]
    pub fn max_amask(&self) -> u8 {
        self.cap.get(Cap::MAMV) as u8
    }
    /// Read draining (`cap_read_drain`).
    #[must_use]
    pub fn read_drain(&self) -> bool {
        self.cap.is_set(Cap::DRD)
    }
    /// Write draining (`cap_write_drain`).
    #[must_use]
    pub fn write_drain(&self) -> bool {
        self.cap.is_set(Cap::DWD)
    }
    /// SRTP invalidates every cache itself (`cap_esrtps`).
    #[must_use]
    pub fn esrtps(&self) -> bool {
        self.cap.is_set(Cap::ESRTPS)
    }
    /// Protected memory regions exist (`cap_plmr || cap_phmr`).
    #[must_use]
    pub fn has_pmr(&self) -> bool {
        self.cap.is_set(Cap::PLMR) || self.cap.is_set(Cap::PHMR)
    }
    /// Second-level large pages, as a mask of table levels a leaf may sit
    /// at above level 1: bit 0 = level 2 (2 MiB), bit 1 = level 3 (1 GiB)
    /// (`cap_super_page_val`; the reserved 512 GiB and 1 TiB bits are
    /// ignored, as Linux ignores them).
    #[must_use]
    pub fn large_pages(&self) -> u8 {
        self.cap.get(Cap::SLLPS) as u8 & 0b11
    }
    /// Byte offset of the fault recording registers (`cap_fault_reg_offset`).
    #[must_use]
    pub fn fault_reg_offset(&self) -> usize {
        self.cap.get(Cap::FRO) as usize * 16
    }
    /// Number of fault recording registers (`cap_num_fault_regs`).
    #[must_use]
    pub fn num_fault_regs(&self) -> u16 {
        self.cap.get(Cap::NFR) as u16 + 1
    }

    /// Table walks snoop the CPU caches (`ecap_coherent`). When clear, the
    /// embedder's `DmaBuffer::sync_for_device` must flush (Linux
    /// `clflush_cache_range()` in `__iommu_flush_cache()`).
    #[must_use]
    pub fn coherent(&self) -> bool {
        self.ecap.is_set(Ecap::C)
    }
    /// Queued invalidation (`ecap_qis`).
    #[must_use]
    pub fn queued_invalidation(&self) -> bool {
        self.ecap.is_set(Ecap::QI)
    }
    /// Pass-through context entries (`ecap_pass_through`).
    #[must_use]
    pub fn pass_through(&self) -> bool {
        self.ecap.is_set(Ecap::PT)
    }
    /// Scalable-mode translation (`ecap_smts`). This driver programs
    /// legacy mode either way.
    #[must_use]
    pub fn scalable_mode(&self) -> bool {
        self.ecap.is_set(Ecap::SMTS)
    }
    /// Byte offset of the IOTLB register pair (`ecap_iotlb_offset`).
    #[must_use]
    pub fn iotlb_reg_offset(&self) -> usize {
        self.ecap.get(Ecap::IRO) as usize * 16
    }
}

/// [`Caps::agaw_up_to`] over a raw `SAGAW` (pure, for proofs).
#[must_use]
pub const fn agaw_up_to(sagaw: u8, max_gaw: u8) -> Option<Agaw> {
    let mut agaw = width_to_agaw(max_gaw);
    if agaw > 3 {
        agaw = 3;
    }
    loop {
        if agaw >= 1 && sagaw & (1 << agaw) != 0 {
            return Some(Agaw(agaw));
        }
        if agaw <= 1 {
            return None;
        }
        agaw -= 1;
    }
}

/// A PCI requester id as VT-d tables index it: bus in the high byte,
/// device and function (`devfn`) in the low (`PCI_DEVID(bus, devfn)`).
#[derive(Debug, Clone, Copy, PartialEq, Eq, PartialOrd, Ord, Hash)]
pub struct SourceId(pub u16);

impl SourceId {
    /// From bus, device (0..32) and function (0..8).
    #[must_use]
    pub const fn new(bus: u8, dev: u8, func: u8) -> Self {
        Self(((bus as u16) << 8) | (((dev & 0x1f) as u16) << 3) | ((func & 7) as u16))
    }
    /// From bus and `devfn`.
    #[must_use]
    pub const fn from_devfn(bus: u8, devfn: u8) -> Self {
        Self(((bus as u16) << 8) | devfn as u16)
    }
    /// The bus.
    #[must_use]
    pub const fn bus(self) -> u8 {
        (self.0 >> 8) as u8
    }
    /// `devfn` (`PCI_DEVFN(slot, func)`).
    #[must_use]
    pub const fn devfn(self) -> u8 {
        self.0 as u8
    }
    /// The device (slot) number.
    #[must_use]
    pub const fn dev(self) -> u8 {
        (self.0 as u8) >> 3
    }
    /// The function number.
    #[must_use]
    pub const fn func(self) -> u8 {
        self.0 as u8 & 7
    }
}

impl core::fmt::Display for SourceId {
    fn fmt(&self, f: &mut core::fmt::Formatter<'_>) -> core::fmt::Result {
        write!(f, "{:02x}:{:02x}.{}", self.bus(), self.dev(), self.func())
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn agaw_matches_linux() {
        // QEMU aw-bits=48: SAGAW bits 1 and 2 -> 4 levels for the 57-bit default.
        assert_eq!(agaw_up_to(0b0110, 57), Some(Agaw::L4));
        assert_eq!(agaw_up_to(0b0110, 39), Some(Agaw::L3));
        assert_eq!(agaw_up_to(0b1110, 57), Some(Agaw::L5));
        assert_eq!(agaw_up_to(0b0100, 40), Some(Agaw::L4));
        assert_eq!(agaw_up_to(0b0100, 39), None);
        assert_eq!(agaw_up_to(0, 57), None);
        assert_eq!(width_to_agaw(48), 2);
        assert_eq!(width_to_agaw(39), 1);
        assert_eq!(width_to_agaw(57), 3);
        assert_eq!(Agaw::L4.levels(), 4);
        assert_eq!(Agaw::L4.width(), 48);
    }

    #[test]
    fn source_ids() {
        let s = SourceId::new(0, 3, 0);
        assert_eq!(s.0, 0x18);
        assert_eq!((s.bus(), s.dev(), s.func(), s.devfn()), (0, 3, 0, 0x18));
        assert_eq!(std::format!("{}", SourceId::new(0x12, 0x1f, 7)), "12:1f.7");
    }
}
