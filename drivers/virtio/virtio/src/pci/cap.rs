//! Virtio's vendor-specific PCI capabilities (`struct virtio_pci_cap`,
//! VIRTIO 1.2 §4.1.4; Linux `vp_modern_probe()`,
//! `virtio_pci_find_capability()`, `vp_modern_map_capability()`).
//!
//! Each capability names a structure (`cfg_type`), the BAR holding it and
//! the offset and length inside that BAR. [`discover`] walks the list and
//! returns the [`Layout`] a modern transport is built from, with the same
//! validation Linux applies when mapping; the caller then maps each
//! `(bar, offset, length)` as an [`Mmio`](hw::Mmio) window.

use hw::pci::{Capability, PCI_CAP_ID_VNDR, PCI_STD_NUM_BARS, PciConfig};

/// `VIRTIO_PCI_CAP_COMMON_CFG`.
pub const CAP_COMMON_CFG: u8 = 1;
/// `VIRTIO_PCI_CAP_NOTIFY_CFG`.
pub const CAP_NOTIFY_CFG: u8 = 2;
/// `VIRTIO_PCI_CAP_ISR_CFG`.
pub const CAP_ISR_CFG: u8 = 3;
/// `VIRTIO_PCI_CAP_DEVICE_CFG`.
pub const CAP_DEVICE_CFG: u8 = 4;
/// `VIRTIO_PCI_CAP_PCI_CFG`.
pub const CAP_PCI_CFG: u8 = 5;
/// `VIRTIO_PCI_CAP_SHARED_MEMORY_CFG`.
pub const CAP_SHARED_MEMORY_CFG: u8 = 8;
/// `VIRTIO_PCI_CAP_VENDOR_CFG`.
pub const CAP_VENDOR_CFG: u8 = 9;

/// `sizeof(struct virtio_pci_cap)`.
pub const CAP_LEN: u8 = 16;
/// `sizeof(struct virtio_pci_notify_cap)`.
pub const NOTIFY_CAP_LEN: u8 = 20;
/// `sizeof(struct virtio_pci_cfg_cap)`.
pub const CFG_CAP_LEN: u8 = 20;
/// `VIRTIO_PCI_CAP_CFG_TYPE`.
pub const CAP_CFG_TYPE: u16 = 3;
/// `VIRTIO_PCI_CAP_BAR`.
pub const CAP_BAR: u16 = 4;
/// `offsetof(struct virtio_pci_cap, id)`.
pub const CAP_ID: u16 = 5;
/// `VIRTIO_PCI_CAP_OFFSET`.
pub const CAP_OFFSET: u16 = 8;
/// `VIRTIO_PCI_CAP_LENGTH`.
pub const CAP_LENGTH: u16 = 12;
/// `VIRTIO_PCI_NOTIFY_CAP_MULT`.
pub const NOTIFY_CAP_MULT: u16 = 16;
/// `offsetof(struct virtio_pci_cfg_cap, pci_cfg_data)`.
pub const CFG_CAP_DATA: u16 = 16;

/// `sizeof(struct virtio_pci_common_cfg)`: the least a common
/// configuration capability must cover.
pub const COMMON_CFG_MIN_LEN: u32 = 56;

/// What is wrong with a device's virtio capabilities, or with the windows
/// a caller mapped for them (`vp_modern_probe()`,
/// `vp_modern_map_capability()`, `vp_modern_map_vq_notify()`).
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum Malformed {
    /// A reserved BAR number ("bar unexpectedly changed").
    Bar,
    /// A structure of length zero ("bad capability len (zero)").
    ZeroLength,
    /// A structure shorter than its type needs ("bad capability len (<
    /// expected)").
    TooShort,
    /// An offset not aligned for its structure ("offset not aligned").
    Misaligned,
    /// A common configuration without notification and ISR structures.
    Missing,
    /// A notification capability shorter than `struct virtio_pci_notify_cap`.
    NotifyCap,
    /// A mapped common window shorter than `struct virtio_pci_common_cfg`.
    CommonWindow,
    /// A mapped notification window shorter than one 16-bit doorbell.
    NotifyWindow,
    /// `queue_notify_off * notify_off_multiplier` beyond the notification
    /// window ("bad notification offset").
    NotifyOffset,
}

impl core::fmt::Display for Malformed {
    fn fmt(&self, f: &mut core::fmt::Formatter<'_>) -> core::fmt::Result {
        f.write_str(match self {
            Self::Bar => "reserved BAR",
            Self::ZeroLength => "zero length",
            Self::TooShort => "shorter than its structure",
            Self::Misaligned => "offset not aligned",
            Self::Missing => "notification or ISR structure missing",
            Self::NotifyCap => "notification capability too short",
            Self::CommonWindow => "common configuration window too short",
            Self::NotifyWindow => "notification window too short",
            Self::NotifyOffset => "notification offset beyond the window",
        })
    }
}

/// One decoded `struct virtio_pci_cap`.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct VirtioCap {
    /// Where the capability header sits in configuration space.
    pub pos: u8,
    /// `cfg_type` (`VIRTIO_PCI_CAP_*`).
    pub cfg_type: u8,
    /// The BAR holding the structure.
    pub bar: u8,
    /// `id`: distinguishes several capabilities of one type.
    pub id: u8,
    /// Offset within the BAR.
    pub offset: u32,
    /// Length of the structure in bytes.
    pub length: u32,
}

impl VirtioCap {
    /// Decode the vendor capability at `cap`, or `None` if it is not one
    /// or is shorter than `struct virtio_pci_cap`.
    pub fn decode<C: PciConfig + ?Sized>(cfg: &C, cap: Capability) -> Option<Self> {
        if cap.id != PCI_CAP_ID_VNDR || cap.vendor_len(cfg) < CAP_LEN {
            return None;
        }
        Some(Self {
            pos: cap.offset,
            cfg_type: cap.read8(cfg, CAP_CFG_TYPE),
            bar: cap.read8(cfg, CAP_BAR),
            id: cap.read8(cfg, CAP_ID),
            offset: cap.read32(cfg, CAP_OFFSET),
            length: cap.read32(cfg, CAP_LENGTH),
        })
    }

    /// `vp_modern_map_capability()`'s checks before mapping: a standard
    /// BAR, at least `minlen` bytes, `offset` aligned to `align`.
    pub fn check(&self, minlen: u32, align: u32) -> Result<(), Malformed> {
        if self.bar >= PCI_STD_NUM_BARS {
            return Err(Malformed::Bar);
        }
        if self.length == 0 {
            return Err(Malformed::ZeroLength);
        }
        if self.length < minlen {
            return Err(Malformed::TooShort);
        }
        if self.offset & (align - 1) != 0 {
            return Err(Malformed::Misaligned);
        }
        Ok(())
    }

    /// Bus-relative end of the structure, for a caller checking it against
    /// the BAR's size.
    #[must_use]
    pub const fn end(&self) -> u64 {
        self.offset as u64 + self.length as u64
    }
}

/// Where a modern device's structures are (`struct virtio_pci_modern_device`
/// after `vp_modern_probe()`).
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct Layout {
    /// Common configuration (at least 56 bytes, dword aligned).
    pub common: VirtioCap,
    /// Notification area (at least 2 bytes, word aligned).
    pub notify: VirtioCap,
    /// `notify_off_multiplier`.
    pub notify_off_multiplier: u32,
    /// ISR status byte.
    pub isr: VirtioCap,
    /// Device-specific configuration (dword aligned), if the device has any.
    pub device: Option<VirtioCap>,
    /// The PCI configuration access window, if present.
    pub pci_cfg: Option<VirtioCap>,
}

/// `vp_modern_probe()`'s discovery: the first capability of each type
/// with a standard BAR. `Ok(None)` means there is no common configuration
/// capability and the device is legacy-only ("leaving for legacy
/// driver"); `Err` means the capabilities are there but malformed.
pub fn discover<C: PciConfig + ?Sized>(cfg: &C) -> Result<Option<Layout>, Malformed> {
    let mut common = None;
    let mut notify = None;
    let mut isr = None;
    let mut device = None;
    let mut pci_cfg = None;
    for cap in cfg.capabilities() {
        let Some(v) = VirtioCap::decode(cfg, cap) else {
            continue;
        };
        // Ignore structures with reserved BAR values.
        if v.bar >= PCI_STD_NUM_BARS {
            continue;
        }
        let slot = match v.cfg_type {
            CAP_COMMON_CFG => &mut common,
            CAP_NOTIFY_CFG => &mut notify,
            CAP_ISR_CFG => &mut isr,
            CAP_DEVICE_CFG => &mut device,
            CAP_PCI_CFG => &mut pci_cfg,
            _ => continue,
        };
        if slot.is_none() {
            *slot = Some(v);
        }
    }
    let Some(common) = common else {
        return Ok(None);
    };
    // If common is there, these should be too...
    let (Some(notify), Some(isr)) = (notify, isr) else {
        return Err(Malformed::Missing);
    };
    common.check(COMMON_CFG_MIN_LEN, 4)?;
    isr.check(1, 1)?;
    notify.check(2, 2)?;
    if let Some(d) = device {
        d.check(1, 4)?;
    }
    let notify_cap = Capability {
        offset: notify.pos,
        id: PCI_CAP_ID_VNDR,
        next: 0,
    };
    if notify_cap.vendor_len(cfg) < NOTIFY_CAP_LEN {
        return Err(Malformed::NotifyCap);
    }
    let notify_off_multiplier = notify_cap.read32(cfg, NOTIFY_CAP_MULT);
    Ok(Some(Layout {
        common,
        notify,
        notify_off_multiplier,
        isr,
        device,
        pci_cfg,
    }))
}

#[cfg(test)]
mod tests {
    use super::*;
    use hw::pci::{PCI_CAPABILITY_LIST, PCI_STATUS, PCI_STATUS_CAP_LIST};
    use sim::pci::ConfigBytes;

    /// QEMU's virtio-pci modern layout: all in BAR4.
    pub(crate) fn qemu_caps() -> ConfigBytes {
        let mut b = [0u8; 256];
        b[PCI_STATUS as usize] = PCI_STATUS_CAP_LIST as u8;
        b[PCI_CAPABILITY_LIST as usize] = 0x40;
        let mut put = |pos: usize, next: u8, len: u8, ty: u8, bar: u8, off: u32, length: u32| {
            b[pos] = PCI_CAP_ID_VNDR;
            b[pos + 1] = next;
            b[pos + 2] = len;
            b[pos + 3] = ty;
            b[pos + 4] = bar;
            b[pos + 8..pos + 12].copy_from_slice(&off.to_le_bytes());
            b[pos + 12..pos + 16].copy_from_slice(&length.to_le_bytes());
        };
        put(0x40, 0x50, 16, CAP_COMMON_CFG, 4, 0x0000, 0x1000);
        put(0x50, 0x60, 16, CAP_ISR_CFG, 4, 0x1000, 0x1000);
        put(0x60, 0x70, 16, CAP_DEVICE_CFG, 4, 0x2000, 0x1000);
        put(0x70, 0x84, 20, CAP_NOTIFY_CFG, 4, 0x3000, 0x1000);
        put(0x84, 0x00, 20, CAP_PCI_CFG, 0, 0, 0);
        b[0x80..0x84].copy_from_slice(&4u32.to_le_bytes()); // multiplier
        ConfigBytes::from_bytes(b)
    }

    #[test]
    fn discovers_qemu_layout() {
        let c = qemu_caps();
        let l = discover(&c).unwrap().unwrap();
        assert_eq!(
            (l.common.bar, l.common.offset, l.common.length),
            (4, 0, 0x1000)
        );
        assert_eq!(l.isr.offset, 0x1000);
        assert_eq!(l.device.unwrap().offset, 0x2000);
        assert_eq!(l.notify.offset, 0x3000);
        assert_eq!(l.notify_off_multiplier, 4);
        assert_eq!(l.pci_cfg.unwrap().pos, 0x84);
        assert_eq!(l.notify.end(), 0x4000);
    }

    #[test]
    fn legacy_only_and_malformed() {
        // No capabilities at all: legacy.
        let c = ConfigBytes::new();
        assert_eq!(discover(&c), Ok(None));
        // Common present, ISR missing.
        let c = qemu_caps();
        c.write8(0x53, 0xee);
        assert_eq!(discover(&c), Err(Malformed::Missing));
        // Common too short.
        let c = qemu_caps();
        c.write32(0x4c, 40);
        assert_eq!(discover(&c), Err(Malformed::TooShort));
        // Notify misaligned.
        let c = qemu_caps();
        c.write32(0x78, 0x3001);
        assert_eq!(discover(&c), Err(Malformed::Misaligned));
        // Reserved BAR on the first common cap: skipped, no other -> legacy.
        let c = qemu_caps();
        c.write8(0x44, 7);
        assert_eq!(discover(&c), Ok(None));
        // Zero-length device config is an error, as in Linux.
        let c = qemu_caps();
        c.write32(0x6c, 0);
        assert_eq!(discover(&c), Err(Malformed::ZeroLength));
        // Notify capability shorter than virtio_pci_notify_cap.
        let c = qemu_caps();
        c.write8(0x72, 16);
        assert_eq!(discover(&c), Err(Malformed::NotifyCap));
        assert!(
            VirtioCap {
                pos: 0,
                cfg_type: 1,
                bar: 6,
                id: 0,
                offset: 0,
                length: 64
            }
            .check(56, 4)
            .is_err()
        );
    }
}
