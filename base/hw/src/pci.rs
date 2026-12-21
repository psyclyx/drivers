//! PCI identity and configuration space, as far as a pure driver needs them.
//!
//! Drivers key their quirk tables on the vendor/device pair the caller read
//! from configuration space (Linux `struct pci_device_id`, `pci_match_id()`).
//! Configuration space itself is impure (ECAM, port `0xCF8`, a hypercall);
//! the caller owns the mechanism and offers it to a driver as a
//! [`PciConfig`] bound to one function, so the driver can walk the
//! capability list ([`Capabilities`], Linux `pci_find_capability()` /
//! `__pci_find_next_cap_ttl()`) and decode vendor-specific capabilities
//! (virtio's `struct virtio_pci_cap`) without knowing how the bytes are
//! fetched. [`ExtCapabilities`] walks the PCI Express extended list at
//! `0x100` the same way (`pci_find_ext_capability()`), and [`pcie`] holds
//! the Device and Link Control codecs a function driver programs.
//!
//! [`PciKey`] is everything an id table can match on, read in one call, and
//! [`vendor`] names the vendor ids of `pci_ids.h`.
//! [`SavedFunction`] retains type 0 BARs, MSI and PCIe controls across
//! a function power cycle.
//!
//! Register offsets and names follow `include/uapi/linux/pci_regs.h`.

use crate::mmio::Mmio;

pub mod pcie;
mod save;
pub mod vendor;
pub use save::{SaveError, SavedFunction, SavedMsi};

/// A PCI vendor/device id pair.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Hash, PartialOrd, Ord)]
pub struct PciId {
    /// Vendor id (`PCI_VENDOR_ID_*`).
    pub vendor: u16,
    /// Device id.
    pub device: u16,
}

impl PciId {
    /// An id pair.
    #[must_use]
    pub const fn new(vendor: u16, device: u16) -> Self {
        Self { vendor, device }
    }

    /// The vendor/device pair at `PCI_VENDOR_ID`/`PCI_DEVICE_ID` of `cfg`.
    #[inline]
    pub fn read_from<C: PciConfig + ?Sized>(cfg: &C) -> Self {
        Self::new(cfg.read16(PCI_VENDOR_ID), cfg.read16(PCI_DEVICE_ID))
    }

    /// The subsystem vendor/device pair (`PCI_SUBSYSTEM_VENDOR_ID` /
    /// `PCI_SUBSYSTEM_ID`) of `cfg`.
    #[inline]
    pub fn read_subsystem_from<C: PciConfig + ?Sized>(cfg: &C) -> Self {
        Self::new(
            cfg.read16(PCI_SUBSYSTEM_VENDOR_ID),
            cfg.read16(PCI_SUBSYSTEM_ID),
        )
    }

    /// `PCI_REVISION_ID` of `cfg`.
    #[inline]
    pub fn read_revision_from<C: PciConfig + ?Sized>(cfg: &C) -> u8 {
        cfg.read8(PCI_REVISION_ID)
    }

    /// The 24-bit class code of `cfg` (base class, sub-class, programming
    /// interface: the top three bytes of `PCI_CLASS_REVISION`, as
    /// `pci_dev.class` holds it).
    #[inline]
    pub fn read_class_from<C: PciConfig + ?Sized>(cfg: &C) -> u32 {
        cfg.read32(PCI_CLASS_REVISION) >> 8
    }
}

impl core::fmt::Display for PciId {
    /// `vvvv:dddd`, as `lspci -n` prints it.
    fn fmt(&self, f: &mut core::fmt::Formatter<'_>) -> core::fmt::Result {
        write!(f, "{:04x}:{:04x}", self.vendor, self.device)
    }
}

/// `PCI_VENDOR_ID`: 16 bits.
pub const PCI_VENDOR_ID: u16 = 0x00;
/// `PCI_DEVICE_ID`: 16 bits.
pub const PCI_DEVICE_ID: u16 = 0x02;
/// `PCI_COMMAND`: 16 bits.
pub const PCI_COMMAND: u16 = 0x04;
/// `PCI_STATUS`: 16 bits.
pub const PCI_STATUS: u16 = 0x06;
/// `PCI_STATUS_CAP_LIST`: the function has a capability list.
pub const PCI_STATUS_CAP_LIST: u16 = 0x10;
/// `PCI_REVISION_ID`: 8 bits.
pub const PCI_REVISION_ID: u16 = 0x08;
/// `PCI_CLASS_REVISION`: the class code in the high 24 bits, the revision
/// in the low 8.
pub const PCI_CLASS_REVISION: u16 = 0x08;
/// `PCI_CLASS_DEVICE`: 16 bits, base class and sub-class.
pub const PCI_CLASS_DEVICE: u16 = 0x0a;
/// `PCI_SUBSYSTEM_VENDOR_ID`: 16 bits (type 0 header).
pub const PCI_SUBSYSTEM_VENDOR_ID: u16 = 0x2c;
/// `PCI_SUBSYSTEM_ID`: 16 bits (type 0 header).
pub const PCI_SUBSYSTEM_ID: u16 = 0x2e;
/// `PCI_CAPABILITY_LIST`: 8-bit offset of the first capability.
pub const PCI_CAPABILITY_LIST: u16 = 0x34;
/// `PCI_CAP_LIST_ID`: byte offset of the id within a capability.
pub const PCI_CAP_LIST_ID: u16 = 0;
/// `PCI_CAP_LIST_NEXT`: byte offset of the next pointer within a capability.
pub const PCI_CAP_LIST_NEXT: u16 = 1;
/// `PCI_CAP_FLAGS`: the 16 bits after the header of most capabilities.
pub const PCI_CAP_FLAGS: u16 = 2;
/// `PCI_CAP_ID_MSI`.
pub const PCI_CAP_ID_MSI: u8 = 0x05;
/// `PCI_CAP_ID_VNDR`: vendor specific.
pub const PCI_CAP_ID_VNDR: u8 = 0x09;
/// `PCI_CAP_ID_EXP`: PCI Express.
pub const PCI_CAP_ID_EXP: u8 = 0x10;
/// `PCI_CAP_ID_MSIX`.
pub const PCI_CAP_ID_MSIX: u8 = 0x11;
/// `PCI_STD_NUM_BARS`.
pub const PCI_STD_NUM_BARS: u8 = 6;
/// `PCI_MSIX_FLAGS`: the 16-bit message control word of an MSI-X
/// capability, at this offset into it.
pub const PCI_MSIX_FLAGS: u16 = 2;
/// `PCI_MSIX_FLAGS_QSIZE`: table size minus one, in `PCI_MSIX_FLAGS`.
pub const PCI_MSIX_FLAGS_QSIZE: u16 = 0x7ff;
/// `PCI_MSIX_TABLE`: the 32-bit table offset/BIR word of an MSI-X
/// capability, at this offset into it.
pub const PCI_MSIX_TABLE: u16 = 4;
/// `PCI_MSIX_TABLE_BIR`: the BAR index in `PCI_MSIX_TABLE`.
pub const PCI_MSIX_TABLE_BIR: u32 = 0x7;
/// First byte offset a capability may live at (the standard header ends at
/// 0x40; `__pci_find_next_cap_ttl()` stops below it).
pub const PCI_CAP_MIN_OFFSET: u8 = 0x40;
/// `PCI_FIND_CAP_TTL`: Linux's bound on capability-list length, so a list
/// that loops still terminates.
pub const PCI_FIND_CAP_TTL: u8 = 48;

/// Configuration space of one PCI function, offered by the caller.
///
/// Offsets are byte offsets into the 256-byte (or 4 KiB extended) space.
/// Accesses are naturally aligned to their width. All methods take `&self`
/// like [`Mmio`]: the device changes behind the driver's
/// back and exclusive access is a caller-level decision.
///
/// Only the 32-bit accessors are required; the narrow defaults are
/// read-modify-write over dwords, correct on every mechanism. A caller
/// with native narrow access (ECAM) overrides them.
pub trait PciConfig {
    /// Read a naturally aligned 32-bit register.
    fn read32(&self, offset: u16) -> u32;
    /// Write a naturally aligned 32-bit register.
    fn write32(&self, offset: u16, value: u32);

    /// Read a 16-bit register.
    #[inline]
    fn read16(&self, offset: u16) -> u16 {
        let shift = (offset & 2) * 8;
        (self.read32(offset & !3) >> shift) as u16
    }
    /// Read an 8-bit register.
    #[inline]
    fn read8(&self, offset: u16) -> u8 {
        let shift = (offset & 3) * 8;
        (self.read32(offset & !3) >> shift) as u8
    }
    /// Write a 16-bit register.
    #[inline]
    fn write16(&self, offset: u16, value: u16) {
        let shift = (offset & 2) * 8;
        let aligned = offset & !3;
        let old = self.read32(aligned);
        let new = (old & !(0xffff << shift)) | (u32::from(value) << shift);
        self.write32(aligned, new);
    }
    /// Write an 8-bit register.
    #[inline]
    fn write8(&self, offset: u16, value: u8) {
        let shift = (offset & 3) * 8;
        let aligned = offset & !3;
        let old = self.read32(aligned);
        let new = (old & !(0xff << shift)) | (u32::from(value) << shift);
        self.write32(aligned, new);
    }

    /// Does the function report a capability list (`PCI_STATUS_CAP_LIST`)?
    #[inline]
    fn has_capabilities(&self) -> bool {
        self.read16(PCI_STATUS) & PCI_STATUS_CAP_LIST != 0
    }
    /// Walk the capability list.
    #[inline]
    fn capabilities(&self) -> Capabilities<'_, Self> {
        Capabilities::new(self)
    }
    /// Offset of the first capability with `id` (Linux
    /// `pci_find_capability()`), or `None`.
    #[inline]
    fn find_capability(&self, id: u8) -> Option<Capability> {
        self.capabilities().find(|c| c.id == id)
    }
}

impl<C: PciConfig + ?Sized> PciConfig for &C {
    #[inline]
    fn read32(&self, offset: u16) -> u32 {
        (**self).read32(offset)
    }
    #[inline]
    fn write32(&self, offset: u16, value: u32) {
        (**self).write32(offset, value);
    }
    #[inline]
    fn read16(&self, offset: u16) -> u16 {
        (**self).read16(offset)
    }
    #[inline]
    fn read8(&self, offset: u16) -> u8 {
        (**self).read8(offset)
    }
    #[inline]
    fn write16(&self, offset: u16, value: u16) {
        (**self).write16(offset, value);
    }
    #[inline]
    fn write8(&self, offset: u16, value: u8) {
        (**self).write8(offset, value);
    }
}

/// A function's configuration space seen as a register block, so the
/// [`Mmio`] tools work on it: typed [`Reg`](crate::Reg)s and
/// [`bitfield!`](crate::bitfield)s, and above all
/// [`wait::field`](crate::wait::field()) / [`wait::bit`](crate::wait::bit()),
/// which report an all-ones read (the function is gone, or answers with
/// an error response) as `Gone` at once.
///
/// Offsets are configuration-space offsets; [`Mmio::window`] at a
/// capability's offset gives capability-relative ones. An access beyond
/// `u16` reads all ones and drops the write, as a master abort would.
/// 64-bit accesses are two dword accesses, low first.
///
/// ```
/// use core::cell::Cell;
/// use hw::pci::{ConfigMmio, PciConfig, pcie::PCI_EXP_LNKSTA};
/// use hw::time::{ms, us};
/// use hw::{Bound, Field, Mmio, Reg, NopHal, hal::block_on, wait};
///
/// pub const DEVICE: &str = "demo";
/// hw::errors! { pub enum Wait { LinkActive => "the link to report DLLLA" } }
///
/// /// `PCI_EXP_LNKSTA_DLLLA`.
/// const DLLLA: Field<u16> = Field::bit(13);
///
/// /// `pcie_wait_for_link_status()`: LNKSTA.DLLLA set within 1 s; a
/// /// removed port reads all ones and fails at once with `Error::Gone`.
/// async fn wait_for_link(hal: &NopHal, cfg: &impl PciConfig, exp: u8) -> Result<()> {
///     let regs = ConfigMmio::new(cfg);
///     let lnksta: Reg<u16> = Reg::new(usize::from(PCI_EXP_LNKSTA));
///     let link = Bound::new(ms(1000), us(1000));
///     wait::bit(hal, Wait::LinkActive, &regs.window(usize::from(exp)), lnksta, DLLLA, true, link).await?;
///     Ok(())
/// }
///
/// /// 256 bytes of configuration space with the PCIe capability at 0x40.
/// struct Space([Cell<u32>; 64]);
/// impl PciConfig for Space {
///     fn read32(&self, o: u16) -> u32 { self.0[usize::from(o / 4)].get() }
///     fn write32(&self, o: u16, v: u32) { self.0[usize::from(o / 4)].set(v) }
/// }
///
/// fn main() {
///     let hal = NopHal::new();
///     let cfg = Space([const { Cell::new(0) }; 64]);
///     cfg.write16(0x40 + PCI_EXP_LNKSTA, 1 << 13);
///     assert_eq!(block_on(wait_for_link(&hal, &cfg, 0x40), || {}), Ok(()));
///     cfg.write16(0x40 + PCI_EXP_LNKSTA, 0xffff); // surprise removal
///     assert_eq!(block_on(wait_for_link(&hal, &cfg, 0x40), || {}), Err(Error::Gone));
/// }
/// ```
#[derive(Debug, Clone, Copy)]
pub struct ConfigMmio<C>(C);

impl<C: PciConfig> ConfigMmio<C> {
    /// View `cfg` (often `&cfg`) as a register block.
    #[inline(always)]
    pub const fn new(cfg: C) -> Self {
        Self(cfg)
    }
    /// The configuration space behind it.
    #[inline(always)]
    pub const fn config(&self) -> &C {
        &self.0
    }
}

impl<C: PciConfig> Mmio for ConfigMmio<C> {
    #[inline]
    fn read32(&self, offset: usize) -> u32 {
        u16::try_from(offset).map_or(u32::MAX, |o| self.0.read32(o))
    }
    #[inline]
    fn write32(&self, offset: usize, value: u32) {
        if let Ok(o) = u16::try_from(offset) {
            self.0.write32(o, value);
        }
    }
    #[inline]
    fn read16(&self, offset: usize) -> u16 {
        u16::try_from(offset).map_or(u16::MAX, |o| self.0.read16(o))
    }
    #[inline]
    fn write16(&self, offset: usize, value: u16) {
        if let Ok(o) = u16::try_from(offset) {
            self.0.write16(o, value);
        }
    }
    #[inline]
    fn read8(&self, offset: usize) -> u8 {
        u16::try_from(offset).map_or(u8::MAX, |o| self.0.read8(o))
    }
    #[inline]
    fn write8(&self, offset: usize, value: u8) {
        if let Ok(o) = u16::try_from(offset) {
            self.0.write8(o, value);
        }
    }
}

/// One entry of a function's capability list.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct Capability {
    /// Byte offset of the capability header in configuration space.
    pub offset: u8,
    /// `PCI_CAP_LIST_ID` (`PCI_CAP_ID_*`).
    pub id: u8,
    /// `PCI_CAP_LIST_NEXT`, with the low two bits already masked.
    pub next: u8,
}

impl Capability {
    /// Byte offset `rel` into this capability.
    #[inline]
    #[must_use]
    pub const fn at(&self, rel: u16) -> u16 {
        self.offset as u16 + rel
    }
    /// The byte at `rel` into this capability. Vendor-specific
    /// capabilities keep their length at `rel == 2` (`cap_len`).
    #[inline]
    pub fn read8<C: PciConfig + ?Sized>(&self, cfg: &C, rel: u16) -> u8 {
        cfg.read8(self.at(rel))
    }
    /// The 16-bit word at `rel` into this capability.
    #[inline]
    pub fn read16<C: PciConfig + ?Sized>(&self, cfg: &C, rel: u16) -> u16 {
        cfg.read16(self.at(rel))
    }
    /// The 32-bit dword at `rel` into this capability.
    #[inline]
    pub fn read32<C: PciConfig + ?Sized>(&self, cfg: &C, rel: u16) -> u32 {
        cfg.read32(self.at(rel))
    }
    /// For a vendor-specific capability (`PCI_CAP_ID_VNDR`): the `cap_len`
    /// byte at offset 2, the whole structure's length.
    #[inline]
    pub fn vendor_len<C: PciConfig + ?Sized>(&self, cfg: &C) -> u8 {
        self.read8(cfg, 2)
    }
}

/// Iterator over a function's capability list (Linux
/// `__pci_find_next_cap_ttl()`): follows `next` pointers from
/// `PCI_CAPABILITY_LIST`, stops at a pointer below
/// [`PCI_CAP_MIN_OFFSET`], at an id of `0xff` (a read of nothing), or
/// after [`PCI_FIND_CAP_TTL`] entries so a corrupt, looping list ends.
///
/// Yields nothing when `PCI_STATUS` does not advertise a list.
#[derive(Debug)]
pub struct Capabilities<'a, C: ?Sized> {
    cfg: &'a C,
    pos: u8,
    ttl: u8,
}

impl<'a, C: PciConfig + ?Sized> Capabilities<'a, C> {
    /// Start walking `cfg`'s capability list.
    pub fn new(cfg: &'a C) -> Self {
        let pos = if cfg.has_capabilities() {
            cfg.read8(PCI_CAPABILITY_LIST) & !3
        } else {
            0
        };
        Self {
            cfg,
            pos,
            ttl: PCI_FIND_CAP_TTL,
        }
    }
}

impl<C: PciConfig + ?Sized> Iterator for Capabilities<'_, C> {
    type Item = Capability;

    fn next(&mut self) -> Option<Capability> {
        if self.pos < PCI_CAP_MIN_OFFSET || self.ttl == 0 {
            return None;
        }
        self.ttl -= 1;
        let offset = self.pos;
        let id = self.cfg.read8(u16::from(offset) + PCI_CAP_LIST_ID);
        if id == 0xff {
            self.pos = 0;
            return None;
        }
        let next = self.cfg.read8(u16::from(offset) + PCI_CAP_LIST_NEXT) & !3;
        self.pos = next;
        Some(Capability { offset, id, next })
    }
}

// ---------------------------------------------------------------------------
// Extended capabilities (`PCI_EXT_CAP_*` in pci_regs.h; Linux
// `pci_find_ext_capability()`, `PCI_FIND_NEXT_EXT_CAP`)
// ---------------------------------------------------------------------------

/// `PCI_CFG_SPACE_SIZE`: a conventional function's configuration space.
pub const PCI_CFG_SPACE_SIZE: u16 = 256;
/// `PCI_CFG_SPACE_EXP_SIZE`: a PCI Express function's.
pub const PCI_CFG_SPACE_EXP_SIZE: u16 = 4096;
/// Linux's bound on the extended list, `(4096 - 256) / 8` = 480 headers,
/// so a corrupt, looping list ends.
pub const PCI_FIND_EXT_CAP_TTL: u16 = (PCI_CFG_SPACE_EXP_SIZE - PCI_CFG_SPACE_SIZE) / 8;

/// `PCI_EXT_CAP_ID(header)`.
#[inline]
#[must_use]
pub const fn ext_cap_id(header: u32) -> u16 {
    (header & 0xffff) as u16
}
/// `PCI_EXT_CAP_VER(header)`.
#[inline]
#[must_use]
pub const fn ext_cap_ver(header: u32) -> u8 {
    ((header >> 16) & 0xf) as u8
}
/// `PCI_EXT_CAP_NEXT(header)`: dword aligned.
#[inline]
#[must_use]
pub const fn ext_cap_next(header: u32) -> u16 {
    ((header >> 20) & 0xffc) as u16
}
/// Build an extended capability header (the inverse of the three above;
/// for models and tests).
#[inline]
#[must_use]
pub const fn ext_cap_header(id: u16, ver: u8, next: u16) -> u32 {
    (id as u32) | ((ver as u32 & 0xf) << 16) | ((next as u32 & 0xffc) << 20)
}

/// One entry of the extended capability list.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct ExtCapability {
    /// Byte offset of the header (`>= 0x100`, dword aligned).
    pub offset: u16,
    /// `PCI_EXT_CAP_ID`.
    pub id: u16,
    /// `PCI_EXT_CAP_VER`.
    pub version: u8,
    /// `PCI_EXT_CAP_NEXT` (0 at the end).
    pub next: u16,
}

impl ExtCapability {
    /// Byte offset `rel` into this capability.
    #[inline]
    #[must_use]
    pub const fn at(&self, rel: u16) -> u16 {
        self.offset + rel
    }
    /// The dword at `rel` into this capability.
    #[inline]
    pub fn read32<C: PciConfig + ?Sized>(&self, cfg: &C, rel: u16) -> u32 {
        cfg.read32(self.at(rel))
    }
    /// The word at `rel`.
    #[inline]
    pub fn read16<C: PciConfig + ?Sized>(&self, cfg: &C, rel: u16) -> u16 {
        cfg.read16(self.at(rel))
    }
    /// Write the dword at `rel`.
    #[inline]
    pub fn write32<C: PciConfig + ?Sized>(&self, cfg: &C, rel: u16, v: u32) {
        cfg.write32(self.at(rel), v);
    }
    /// Write the word at `rel`.
    #[inline]
    pub fn write16<C: PciConfig + ?Sized>(&self, cfg: &C, rel: u16, v: u16) {
        cfg.write16(self.at(rel), v);
    }
    /// `pci_clear_and_set_config_dword()` on the dword at `rel`.
    #[inline]
    pub fn clear_and_set32<C: PciConfig + ?Sized>(&self, cfg: &C, rel: u16, clear: u32, set: u32) {
        let v = (self.read32(cfg, rel) & !clear) | set;
        self.write32(cfg, rel, v);
    }
    /// `pci_clear_and_set_config_word()` on the word at `rel`.
    #[inline]
    pub fn clear_and_set16<C: PciConfig + ?Sized>(&self, cfg: &C, rel: u16, clear: u16, set: u16) {
        let v = (self.read16(cfg, rel) & !clear) | set;
        self.write16(cfg, rel, v);
    }
}

/// Iterator over the extended capability list (`PCI_FIND_NEXT_EXT_CAP`):
/// starts at `0x100`, stops at a zero header (no list), an all-ones
/// header (no extended space), a next pointer below `0x100`, or after
/// [`PCI_FIND_EXT_CAP_TTL`] entries, so it reads at most 480 headers
/// whatever the device returns.
///
/// ```
/// use hw::pci::{PciConfig, ext_cap_header, find_ext_capability};
///
/// /// 4 KiB of configuration space with two extended capabilities.
/// struct Space([u32; 1024]);
/// impl PciConfig for Space {
///     fn read32(&self, o: u16) -> u32 { self.0[usize::from(o / 4)] }
///     fn write32(&self, _: u16, _: u32) {}
/// }
/// let mut s = Space([0; 1024]);
/// s.0[0x100 / 4] = ext_cap_header(0x0001, 2, 0x148); // AER
/// s.0[0x148 / 4] = ext_cap_header(0x001e, 1, 0);     // L1 PM substates
/// let l1ss = find_ext_capability(&s, 0x001e).unwrap();
/// assert_eq!((l1ss.offset, l1ss.version), (0x148, 1));
/// ```
#[derive(Debug)]
pub struct ExtCapabilities<'a, C: ?Sized> {
    cfg: &'a C,
    pos: u16,
    ttl: u16,
}

impl<'a, C: PciConfig + ?Sized> ExtCapabilities<'a, C> {
    /// Start the walk.
    pub const fn new(cfg: &'a C) -> Self {
        Self {
            cfg,
            pos: PCI_CFG_SPACE_SIZE,
            ttl: PCI_FIND_EXT_CAP_TTL,
        }
    }
}

#[cfg(kani)]
impl<'a, C: PciConfig + ?Sized> ExtCapabilities<'a, C> {
    /// A walk in any state, for the termination proof.
    pub(crate) const fn at(cfg: &'a C, pos: u16, ttl: u16) -> Self {
        Self { cfg, pos, ttl }
    }
    /// The remaining budget.
    pub(crate) const fn ttl(&self) -> u16 {
        self.ttl
    }
    /// Where the next header is read.
    pub(crate) const fn pos(&self) -> u16 {
        self.pos
    }
}

impl<C: PciConfig + ?Sized> Iterator for ExtCapabilities<'_, C> {
    type Item = ExtCapability;

    fn next(&mut self) -> Option<ExtCapability> {
        if self.pos < PCI_CFG_SPACE_SIZE || self.ttl == 0 {
            return None;
        }
        self.ttl -= 1;
        let header = self.cfg.read32(self.pos);
        if header == 0 || header == u32::MAX {
            self.pos = 0;
            return None;
        }
        let cap = ExtCapability {
            offset: self.pos,
            id: ext_cap_id(header),
            version: ext_cap_ver(header),
            next: ext_cap_next(header),
        };
        self.pos = cap.next;
        Some(cap)
    }
}

/// Walk the extended capability list of `cfg`.
pub fn ext_capabilities<C: PciConfig + ?Sized>(cfg: &C) -> ExtCapabilities<'_, C> {
    ExtCapabilities::new(cfg)
}

/// `pci_find_ext_capability()`: the first extended capability with `id`.
pub fn find_ext_capability<C: PciConfig + ?Sized>(cfg: &C, id: u16) -> Option<ExtCapability> {
    ext_capabilities(cfg).find(|c| c.id == id)
}

// ---------------------------------------------------------------------------
// The match key of a function
// ---------------------------------------------------------------------------

/// Everything a PCI driver's id table can be keyed on, read from
/// configuration space in one place (the fields of Linux's
/// `struct pci_device_id` that `pci_match_one_device()` compares).
///
/// A driver's `Config::for_pci(key, ..)` takes this and whatever
/// configuration space does not hold (a register read from a BAR, a DMI
/// string):
///
/// ```
/// use hw::pci::{PciKey, vendor};
/// use hw::PciId;
///
/// let key = PciKey::new(PciId::new(vendor::INTEL, 0x10d3)).with_revision(3);
/// assert_eq!(key.id.vendor, vendor::INTEL);
/// assert_eq!(key.to_string(), "8086:10d3 rev 03 (subsystem 0000:0000, class 000000)");
/// ```
#[derive(Debug, Clone, Copy, PartialEq, Eq, Hash)]
pub struct PciKey {
    /// `PCI_VENDOR_ID`/`PCI_DEVICE_ID`.
    pub id: PciId,
    /// `PCI_SUBSYSTEM_VENDOR_ID`/`PCI_SUBSYSTEM_ID`.
    pub subsystem: PciId,
    /// `PCI_REVISION_ID`.
    pub revision: u8,
    /// The 24-bit class code (base class, sub-class, programming
    /// interface), as `pci_dev.class` holds it.
    pub class: u32,
}

impl PciKey {
    /// A key with only the vendor/device pair set (subsystem, revision and
    /// class zero): for tables keyed on the id alone, and for tests.
    #[inline]
    #[must_use]
    pub const fn new(id: PciId) -> Self {
        Self {
            id,
            subsystem: PciId::new(0, 0),
            revision: 0,
            class: 0,
        }
    }
    /// With the subsystem pair set.
    #[inline]
    #[must_use]
    pub const fn with_subsystem(self, subsystem: PciId) -> Self {
        Self { subsystem, ..self }
    }
    /// With the revision set.
    #[inline]
    #[must_use]
    pub const fn with_revision(self, revision: u8) -> Self {
        Self { revision, ..self }
    }
    /// With the class code set.
    #[inline]
    #[must_use]
    pub const fn with_class(self, class: u32) -> Self {
        Self { class, ..self }
    }

    /// Read every field from `cfg` (a type 0 header).
    #[inline]
    pub fn read_from<C: PciConfig + ?Sized>(cfg: &C) -> Self {
        Self {
            id: PciId::read_from(cfg),
            subsystem: PciId::read_subsystem_from(cfg),
            revision: PciId::read_revision_from(cfg),
            class: PciId::read_class_from(cfg),
        }
    }
}

impl From<PciId> for PciKey {
    #[inline]
    fn from(id: PciId) -> Self {
        Self::new(id)
    }
}

impl core::fmt::Display for PciKey {
    /// `vvvv:dddd rev rr (subsystem ssss:ssss, class cccccc)`.
    fn fmt(&self, f: &mut core::fmt::Formatter<'_>) -> core::fmt::Result {
        write!(
            f,
            "{} rev {:02x} (subsystem {}, class {:06x})",
            self.id, self.revision, self.subsystem, self.class
        )
    }
}

// ---------------------------------------------------------------------------
// MSI-X (`PCI_MSIX_*` in pci_regs.h; Linux drivers/pci/msi/msi.c)
// ---------------------------------------------------------------------------

/// `PCI_MSIX_FLAGS_ENABLE`: MSI-X enable, in `PCI_MSIX_FLAGS`.
pub const PCI_MSIX_FLAGS_ENABLE: u16 = 0x8000;
/// `PCI_MSIX_FLAGS_MASKALL`: mask every vector, in `PCI_MSIX_FLAGS`.
pub const PCI_MSIX_FLAGS_MASKALL: u16 = 0x4000;
/// `PCI_MSIX_TABLE_OFFSET`: the table's byte offset into its BAR, in
/// `PCI_MSIX_TABLE` (the low three bits are the BIR).
pub const PCI_MSIX_TABLE_OFFSET: u32 = 0xffff_fff8;
/// `PCI_MSIX_PBA`: the pending-bit-array offset/BIR word of an MSI-X
/// capability, at this offset into it.
pub const PCI_MSIX_PBA: u16 = 8;
/// `PCI_MSIX_PBA_BIR`: the BAR index in `PCI_MSIX_PBA`.
pub const PCI_MSIX_PBA_BIR: u32 = 0x7;
/// `PCI_MSIX_PBA_OFFSET`: the PBA's byte offset into its BAR.
pub const PCI_MSIX_PBA_OFFSET: u32 = 0xffff_fff8;
/// `PCI_MSIX_ENTRY_SIZE`: bytes per table entry.
pub const PCI_MSIX_ENTRY_SIZE: usize = 16;
/// `PCI_MSIX_ENTRY_LOWER_ADDR`: message address bits 31:0, within an entry.
pub const PCI_MSIX_ENTRY_LOWER_ADDR: usize = 0;
/// `PCI_MSIX_ENTRY_UPPER_ADDR`: message address bits 63:32.
pub const PCI_MSIX_ENTRY_UPPER_ADDR: usize = 4;
/// `PCI_MSIX_ENTRY_DATA`: message data.
pub const PCI_MSIX_ENTRY_DATA: usize = 8;
/// `PCI_MSIX_ENTRY_VECTOR_CTRL`: vector control.
pub const PCI_MSIX_ENTRY_VECTOR_CTRL: usize = 12;
/// `PCI_MSIX_ENTRY_CTRL_MASKBIT`: the vector is masked, in vector control.
pub const PCI_MSIX_ENTRY_CTRL_MASKBIT: u32 = 1;

/// A message-signalled interrupt as the device will write it (Linux
/// `struct msi_msg`): the doorbell address the interrupt controller
/// decodes (an ITS `GITS_TRANSLATER`, an x86 LAPIC window) and the data
/// word that names the vector or event.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Default)]
pub struct MsiMsg {
    /// 64-bit message address.
    pub address: u64,
    /// 32-bit message data.
    pub data: u32,
}

/// The MSI-X capability of a function, decoded the way
/// `msix_capability_init()` / `msix_map_region()` read it.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct MsixCap {
    /// Byte offset of the capability header in configuration space.
    pub offset: u8,
    /// Table entries (`PCI_MSIX_FLAGS_QSIZE + 1`, 1..=2048).
    pub table_size: u16,
    /// BAR holding the table.
    pub table_bir: u8,
    /// Byte offset of the table into that BAR.
    pub table_offset: u32,
    /// BAR holding the pending bit array.
    pub pba_bir: u8,
    /// Byte offset of the PBA into that BAR.
    pub pba_offset: u32,
}

impl MsixCap {
    /// Decode the MSI-X capability at `cap` (which must have
    /// `id == PCI_CAP_ID_MSIX`).
    pub fn read_from<C: PciConfig + ?Sized>(cfg: &C, cap: Capability) -> Self {
        let flags = cap.read16(cfg, PCI_MSIX_FLAGS);
        let table = cap.read32(cfg, PCI_MSIX_TABLE);
        let pba = cap.read32(cfg, PCI_MSIX_PBA);
        Self {
            offset: cap.offset,
            table_size: (flags & PCI_MSIX_FLAGS_QSIZE) + 1,
            table_bir: (table & PCI_MSIX_TABLE_BIR) as u8,
            table_offset: table & PCI_MSIX_TABLE_OFFSET,
            pba_bir: (pba & PCI_MSIX_PBA_BIR) as u8,
            pba_offset: pba & PCI_MSIX_PBA_OFFSET,
        }
    }
    /// The function's MSI-X capability, if it has one
    /// (`pci_find_capability(dev, PCI_CAP_ID_MSIX)`).
    pub fn find<C: PciConfig + ?Sized>(cfg: &C) -> Option<Self> {
        cfg.find_capability(PCI_CAP_ID_MSIX)
            .map(|cap| Self::read_from(cfg, cap))
    }
    /// Bytes the table occupies in its BAR.
    #[must_use]
    pub const fn table_bytes(&self) -> usize {
        self.table_size as usize * PCI_MSIX_ENTRY_SIZE
    }
    /// Bytes the pending bit array occupies: one bit per entry, in qwords.
    #[must_use]
    pub const fn pba_bytes(&self) -> usize {
        (self.table_size as usize).div_ceil(64) * 8
    }
    /// The message control word (`PCI_MSIX_FLAGS`).
    pub fn control<C: PciConfig + ?Sized>(&self, cfg: &C) -> u16 {
        cfg.read16(u16::from(self.offset) + PCI_MSIX_FLAGS)
    }
    /// Read-modify-write the message control word (Linux
    /// `pci_msix_clear_and_set_ctrl()`): clear `clear`, then set `set`.
    pub fn set_control<C: PciConfig + ?Sized>(&self, cfg: &C, clear: u16, set: u16) {
        let off = u16::from(self.offset) + PCI_MSIX_FLAGS;
        let v = (cfg.read16(off) & !clear) | set;
        cfg.write16(off, v);
    }
    /// Is MSI-X enabled (`PCI_MSIX_FLAGS_ENABLE`)?
    pub fn is_enabled<C: PciConfig + ?Sized>(&self, cfg: &C) -> bool {
        self.control(cfg) & PCI_MSIX_FLAGS_ENABLE != 0
    }
    /// Set or clear `PCI_MSIX_FLAGS_ENABLE` (`msix_set_enable()`). Linux
    /// enables with `PCI_MSIX_FLAGS_MASKALL` set, programs the table, then
    /// clears the mask (`msix_capability_init()`); see
    /// [`mask_all`](Self::mask_all).
    pub fn set_enabled<C: PciConfig + ?Sized>(&self, cfg: &C, enable: bool) {
        if enable {
            self.set_control(cfg, 0, PCI_MSIX_FLAGS_ENABLE);
        } else {
            self.set_control(cfg, PCI_MSIX_FLAGS_ENABLE, 0);
        }
    }
    /// Set or clear the function-wide mask (`PCI_MSIX_FLAGS_MASKALL`).
    pub fn mask_all<C: PciConfig + ?Sized>(&self, cfg: &C, mask: bool) {
        if mask {
            self.set_control(cfg, 0, PCI_MSIX_FLAGS_MASKALL);
        } else {
            self.set_control(cfg, PCI_MSIX_FLAGS_MASKALL, 0);
        }
    }
}

/// An MSI-X table: `size` 16-byte entries at the start of an [`Mmio`]
/// region (the caller windows the BAR at
/// [`MsixCap::table_offset`](MsixCap)). Every access is the 32-bit load or
/// store `msix.c` performs.
#[derive(Debug, Clone, Copy)]
pub struct MsixTable<M> {
    regs: M,
    size: u16,
}

impl<M: Mmio> MsixTable<M> {
    /// A table of `size` entries over `regs`.
    pub const fn new(regs: M, size: u16) -> Self {
        Self { regs, size }
    }
    /// Entries.
    #[must_use]
    pub const fn len(&self) -> u16 {
        self.size
    }
    /// No entries?
    #[must_use]
    pub const fn is_empty(&self) -> bool {
        self.size == 0
    }
    /// Byte offset of entry `index`.
    #[inline(always)]
    #[must_use]
    pub const fn entry_offset(index: u16) -> usize {
        index as usize * PCI_MSIX_ENTRY_SIZE
    }
    /// The region.
    pub fn regs(&self) -> &M {
        &self.regs
    }
    /// Is `index` masked (`PCI_MSIX_ENTRY_CTRL_MASKBIT`)? `true` for an
    /// out-of-range index.
    pub fn is_masked(&self, index: u16) -> bool {
        if index >= self.size {
            return true;
        }
        self.regs
            .read32(Self::entry_offset(index) + PCI_MSIX_ENTRY_VECTOR_CTRL)
            & PCI_MSIX_ENTRY_CTRL_MASKBIT
            != 0
    }
    /// Mask or unmask `index` (`pci_msix_write_vector_ctrl()`, with the
    /// read-back that flushes the write). `false` if out of range.
    pub fn set_masked(&self, index: u16, masked: bool) -> bool {
        if index >= self.size {
            return false;
        }
        let ctrl = Self::entry_offset(index) + PCI_MSIX_ENTRY_VECTOR_CTRL;
        let v = self.regs.read32(ctrl);
        let v = if masked {
            v | PCI_MSIX_ENTRY_CTRL_MASKBIT
        } else {
            v & !PCI_MSIX_ENTRY_CTRL_MASKBIT
        };
        self.regs.write32(ctrl, v);
        // linux: pci_msix_write_vector_ctrl(): readl(desc_addr + PCI_MSIX_ENTRY_DATA)
        let _ = self
            .regs
            .read32(Self::entry_offset(index) + PCI_MSIX_ENTRY_DATA);
        true
    }
    /// Mask every entry (`msix_mask_all()`), done before enabling so no
    /// vector fires with a stale message.
    pub fn mask_all(&self) {
        for i in 0..self.size {
            self.regs.write32(
                Self::entry_offset(i) + PCI_MSIX_ENTRY_VECTOR_CTRL,
                PCI_MSIX_ENTRY_CTRL_MASKBIT,
            );
        }
    }
    /// Program entry `index` with `msg` (`pci_write_msg_msix()`): an
    /// unmasked entry is masked around the three stores so the device
    /// never sees a half-written message. `false` if out of range.
    pub fn write_message(&self, index: u16, msg: MsiMsg) -> bool {
        if index >= self.size {
            return false;
        }
        let base = Self::entry_offset(index);
        let ctrl = self.regs.read32(base + PCI_MSIX_ENTRY_VECTOR_CTRL);
        let unmasked = ctrl & PCI_MSIX_ENTRY_CTRL_MASKBIT == 0;
        if unmasked {
            self.regs.write32(
                base + PCI_MSIX_ENTRY_VECTOR_CTRL,
                ctrl | PCI_MSIX_ENTRY_CTRL_MASKBIT,
            );
        }
        self.regs
            .write32(base + PCI_MSIX_ENTRY_LOWER_ADDR, msg.address as u32);
        self.regs
            .write32(base + PCI_MSIX_ENTRY_UPPER_ADDR, (msg.address >> 32) as u32);
        self.regs.write32(base + PCI_MSIX_ENTRY_DATA, msg.data);
        if unmasked {
            self.regs.write32(base + PCI_MSIX_ENTRY_VECTOR_CTRL, ctrl);
        }
        true
    }
    /// The message programmed into entry `index`, or `None` if out of range.
    pub fn read_message(&self, index: u16) -> Option<MsiMsg> {
        if index >= self.size {
            return None;
        }
        let base = Self::entry_offset(index);
        let lo = u64::from(self.regs.read32(base + PCI_MSIX_ENTRY_LOWER_ADDR));
        let hi = u64::from(self.regs.read32(base + PCI_MSIX_ENTRY_UPPER_ADDR));
        Some(MsiMsg {
            address: lo | (hi << 32),
            data: self.regs.read32(base + PCI_MSIX_ENTRY_DATA),
        })
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use core::cell::RefCell;

    /// A 256-byte configuration space behind `RefCell` (the trait takes
    /// `&self`).
    struct Bytes(RefCell<[u8; 256]>);

    impl Bytes {
        fn new() -> Self {
            let mut b = [0u8; 256];
            b[0..2].copy_from_slice(&0x1af4u16.to_le_bytes());
            b[2..4].copy_from_slice(&0x1041u16.to_le_bytes());
            b[0x2c..0x2e].copy_from_slice(&0x1af4u16.to_le_bytes());
            b[0x2e..0x30].copy_from_slice(&0x0001u16.to_le_bytes());
            Self(RefCell::new(b))
        }
        fn with_caps(self, caps: &[(u8, u8, u8)]) -> Self {
            {
                let mut b = self.0.borrow_mut();
                b[PCI_STATUS as usize] |= PCI_STATUS_CAP_LIST as u8;
                b[PCI_CAPABILITY_LIST as usize] = caps.first().map_or(0, |c| c.0);
                for (i, (off, id, len)) in caps.iter().enumerate() {
                    let off = *off as usize;
                    b[off] = *id;
                    b[off + 1] = caps.get(i + 1).map_or(0, |c| c.0);
                    b[off + 2] = *len;
                }
            }
            self
        }
    }

    impl PciConfig for Bytes {
        fn read32(&self, offset: u16) -> u32 {
            let b = self.0.borrow();
            let o = offset as usize & !3;
            u32::from_le_bytes([b[o], b[o + 1], b[o + 2], b[o + 3]])
        }
        fn write32(&self, offset: u16, value: u32) {
            let mut b = self.0.borrow_mut();
            let o = offset as usize & !3;
            b[o..o + 4].copy_from_slice(&value.to_le_bytes());
        }
    }

    #[test]
    fn config_mmio_is_the_same_bytes() {
        let cfg = Bytes::new();
        let m = ConfigMmio::new(&cfg);
        assert_eq!(m.read32(0), 0x1041_1af4);
        assert_eq!(m.read16(2), 0x1041);
        assert_eq!(m.read8(0x2e), 0x01);
        m.write16(0x42, 0xbeef);
        m.write8(0x40, 0x5a);
        assert_eq!(cfg.read32(0x40), 0xbeef_005a);
        m.write64(0x48, 0x1122_3344_5566_7788);
        assert_eq!(
            (cfg.read32(0x48), cfg.read32(0x4c)),
            (0x5566_7788, 0x1122_3344)
        );
        assert_eq!(m.window(0x40).read16(2), 0xbeef);
        // Beyond configuration space: all ones, writes dropped.
        assert_eq!(m.read32(0x1_0000), u32::MAX);
        assert_eq!(m.read16(0x1_0000), u16::MAX);
        assert_eq!(m.read8(0x1_0000), u8::MAX);
        m.write32(0x1_0000, 0);
        m.write16(0x1_0000, 0);
        m.write8(0x1_0000, 0);
        assert_eq!(m.config().read16(0), 0x1af4);
    }

    #[test]
    fn display_is_lspci_style() {
        assert_eq!(std::format!("{}", PciId::new(0x8086, 0x0953)), "8086:0953");
        assert_eq!(
            PciId::new(1, 2),
            PciId {
                vendor: 1,
                device: 2
            }
        );
    }

    #[test]
    fn ids_and_narrow_defaults() {
        let c = Bytes::new();
        assert_eq!(PciId::read_from(&c), PciId::new(0x1af4, 0x1041));
        assert_eq!(PciId::read_subsystem_from(&c), PciId::new(0x1af4, 1));
        c.write8(0x09, 0xab);
        c.write16(0x0a, 0xcdef);
        assert_eq!(c.read32(0x08), 0xcdef_ab00);
        assert_eq!(PciId::read_revision_from(&c), 0);
        assert_eq!(PciId::read_class_from(&c), 0x00cd_efab);
        c.write8(0x08, 0x21);
        assert_eq!(PciId::read_revision_from(&c), 0x21);
        assert_eq!(c.read16(PCI_CLASS_DEVICE), 0xcdef);
        assert_eq!(c.read8(0x09), 0xab);
        assert_eq!(c.read16(0x0a), 0xcdef);
        let r: &Bytes = &c;
        assert_eq!(r.read16(0x0a), 0xcdef);
        assert!(!c.has_capabilities());
        assert_eq!(c.capabilities().count(), 0);
    }

    #[test]
    fn walks_the_list_in_order() {
        let c = Bytes::new().with_caps(&[
            (0x40, PCI_CAP_ID_MSIX, 12),
            (0x50, PCI_CAP_ID_VNDR, 16),
            (0x70, PCI_CAP_ID_VNDR, 20),
            (0x90, PCI_CAP_ID_EXP, 0x3c),
        ]);
        let caps: std::vec::Vec<Capability> = c.capabilities().collect();
        assert_eq!(caps.len(), 4);
        assert_eq!(
            caps[0],
            Capability {
                offset: 0x40,
                id: PCI_CAP_ID_MSIX,
                next: 0x50
            }
        );
        assert_eq!(caps[3].next, 0);
        assert_eq!(c.find_capability(PCI_CAP_ID_EXP).unwrap().offset, 0x90);
        assert_eq!(c.find_capability(PCI_CAP_ID_MSI), None);
        let vendor: std::vec::Vec<u8> = c
            .capabilities()
            .filter(|cap| cap.id == PCI_CAP_ID_VNDR)
            .map(|cap| cap.vendor_len(&c))
            .collect();
        assert_eq!(vendor, [16, 20]);
        assert_eq!(caps[1].at(8), 0x58);
        assert_eq!(caps[1].read8(&c, 2), 16);
        assert_eq!(
            caps[1].read16(&c, 0),
            u16::from_le_bytes([PCI_CAP_ID_VNDR, 0x70])
        );
        assert_eq!(caps[1].read32(&c, 0) & 0xff, u32::from(PCI_CAP_ID_VNDR));
    }

    #[test]
    fn msix_capability_and_table() {
        use crate::array_mmio::ArrayMmio;
        // MSI-X at 0x40: 4 entries (QSIZE 3), table in BAR0 at 0x2000, PBA in BAR0 at 0x3000.
        let c = Bytes::new().with_caps(&[(0x40, PCI_CAP_ID_MSIX, 0)]);
        c.write16(0x42, 0x0003);
        c.write32(0x44, 0x2000);
        c.write32(0x48, 0x3000);
        let cap = MsixCap::find(&c).unwrap();
        assert_eq!(
            cap,
            MsixCap {
                offset: 0x40,
                table_size: 4,
                table_bir: 0,
                table_offset: 0x2000,
                pba_bir: 0,
                pba_offset: 0x3000,
            }
        );
        assert_eq!((cap.table_bytes(), cap.pba_bytes()), (64, 8));
        assert!(!cap.is_enabled(&c));
        cap.mask_all(&c, true);
        cap.set_enabled(&c, true);
        assert_eq!(
            cap.control(&c),
            PCI_MSIX_FLAGS_ENABLE | PCI_MSIX_FLAGS_MASKALL | 3
        );
        cap.mask_all(&c, false);
        assert_eq!(cap.control(&c), PCI_MSIX_FLAGS_ENABLE | 3);
        cap.set_enabled(&c, false);
        assert_eq!(cap.control(&c), 3);
        assert!(MsixCap::find(&Bytes::new()).is_none());

        let regs = ArrayMmio::<16>::new();
        let t = MsixTable::new(&regs, 4);
        assert_eq!((t.len(), t.is_empty()), (4, false));
        assert_eq!(MsixTable::<ArrayMmio<16>>::entry_offset(3), 48);
        t.mask_all();
        assert!((0..4).all(|i| t.is_masked(i)));
        assert!(t.is_masked(4));
        let msg = MsiMsg {
            address: 0x0000_0008_0809_0040,
            data: 7,
        };
        assert!(t.write_message(1, msg));
        assert!(!t.write_message(4, msg));
        assert_eq!(t.read_message(1), Some(msg));
        assert_eq!(t.read_message(4), None);
        assert_eq!(regs.word(16), 0x0809_0040);
        assert_eq!(regs.word(20), 8);
        assert_eq!(regs.word(24), 7);
        assert!(t.is_masked(1), "write_message keeps the mask");
        assert!(t.set_masked(1, false));
        assert!(!t.is_masked(1));
        // Rewriting an unmasked entry masks around the stores and restores.
        assert!(t.write_message(
            1,
            MsiMsg {
                address: 1,
                data: 2
            }
        ));
        assert!(!t.is_masked(1));
        assert_eq!(t.read_message(1).unwrap().data, 2);
        assert!(!t.set_masked(9, true));
        assert_eq!(t.regs().word(28), 0);
    }

    #[test]
    fn corrupt_lists_terminate() {
        // A loop: 0x40 -> 0x50 -> 0x40 ...
        let c = Bytes::new().with_caps(&[(0x40, 1, 0), (0x50, 2, 0)]);
        c.write8(0x51, 0x40);
        assert_eq!(c.capabilities().count(), usize::from(PCI_FIND_CAP_TTL));
        // A pointer into the standard header stops the walk.
        c.write8(0x51, 0x3c);
        assert_eq!(c.capabilities().count(), 2);
        // An id of 0xff is "nothing there".
        c.write8(0x51, 0x60);
        c.write8(0x60, 0xff);
        assert_eq!(c.capabilities().count(), 2);
        // The first pointer's low bits are masked (spec: reserved, zero).
        c.write8(PCI_CAPABILITY_LIST, 0x43);
        assert_eq!(c.capabilities().next().unwrap().offset, 0x40);
    }
}
