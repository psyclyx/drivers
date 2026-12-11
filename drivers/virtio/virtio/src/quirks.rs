//! The PCI id table and the (nearly empty) quirk set.
//!
//! Linux binds `virtio_pci` to every function of vendor `0x1af4`
//! (`virtio_pci_id_table`), then sorts them by device id
//! (`vp_modern_probe()`, `vp_legacy_probe()`): `0x1000..=0x103f` are
//! transitional devices whose virtio device type is the PCI *subsystem*
//! device id, `0x1040..=0x107f` are modern devices whose type is
//! `device - 0x1040`. There is no per-id quirk table in `virtio_pci`; the
//! two decisions that behave like quirks are platform policy
//! (`virtio_check_mem_acc_cb()`, the `force_legacy` module parameter).

use hw::pci::{PciKey, vendor};
use hw::{PciId, flags};

flags! {
    /// Platform policy that changes how the transport is driven.
    pub struct Quirks(u32) {
        /// The platform restricts device memory access (an IOMMU, encrypted
        /// guest memory): the device must offer `VIRTIO_F_VERSION_1` and
        /// `VIRTIO_F_ACCESS_PLATFORM` or it is refused
        /// (`virtio_features_ok()` under `virtio_check_mem_acc_cb()`).
        ACCESS_PLATFORM_REQUIRED = 0, "virtio_check_mem_acc_cb";
        /// Prefer the legacy transport on a transitional device
        /// (`virtio_pci_common.c` module parameter `force_legacy`).
        FORCE_LEGACY = 1, "force_legacy";
    }
}

/// First transitional device id.
pub const DEVICE_ID_TRANSITIONAL_MIN: u16 = 0x1000;
/// Last transitional device id.
pub const DEVICE_ID_TRANSITIONAL_MAX: u16 = 0x103f;
/// First modern device id; the virtio device type is `id - 0x1040`.
pub const DEVICE_ID_MODERN_MIN: u16 = 0x1040;
/// Last device id `virtio_pci` owns.
pub const DEVICE_ID_MODERN_MAX: u16 = 0x107f;
/// `VIRTIO_PCI_ABI_VERSION`: the revision a legacy device must have.
pub const LEGACY_ABI_VERSION: u8 = 0;

/// Virtio device types (`include/uapi/linux/virtio_ids.h`), the ones this
/// crate has code for plus the rest as numbers.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Hash)]
pub enum DeviceType {
    /// `VIRTIO_ID_NET`.
    Net,
    /// `VIRTIO_ID_BLOCK`.
    Block,
    /// `VIRTIO_ID_CONSOLE`.
    Console,
    /// `VIRTIO_ID_RNG`.
    Rng,
    /// `VIRTIO_ID_BALLOON`.
    Balloon,
    /// `VIRTIO_ID_SCSI`.
    Scsi,
    /// `VIRTIO_ID_GPU`.
    Gpu,
    /// `VIRTIO_ID_INPUT`.
    Input,
    /// Any other type, by its id.
    Other(u16),
}

impl DeviceType {
    /// From a virtio device id.
    #[must_use]
    pub const fn from_id(id: u16) -> Self {
        match id {
            1 => Self::Net,
            2 => Self::Block,
            3 => Self::Console,
            4 => Self::Rng,
            5 => Self::Balloon,
            8 => Self::Scsi,
            16 => Self::Gpu,
            18 => Self::Input,
            n => Self::Other(n),
        }
    }
    /// The virtio device id.
    #[must_use]
    pub const fn id(self) -> u16 {
        match self {
            Self::Net => 1,
            Self::Block => 2,
            Self::Console => 3,
            Self::Rng => 4,
            Self::Balloon => 5,
            Self::Scsi => 8,
            Self::Gpu => 16,
            Self::Input => 18,
            Self::Other(n) => n,
        }
    }
}

/// How a PCI function identifies itself as a virtio device.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct VirtioIdentity {
    /// The virtio device type.
    pub device_type: DeviceType,
    /// A transitional device (`0x1000..=0x103f`): may offer the legacy
    /// transport on BAR0 as well as the modern capabilities.
    pub transitional: bool,
}

/// `vp_modern_probe()`'s id arithmetic: is this function a virtio device,
/// and of which type? `subsystem_device` is `PCI_SUBSYSTEM_ID`, which
/// transitional devices use as their type.
#[must_use]
pub const fn identify(id: PciId, subsystem_device: u16) -> Option<VirtioIdentity> {
    if id.vendor != vendor::REDHAT_QUMRANET {
        return None;
    }
    if id.device >= DEVICE_ID_TRANSITIONAL_MIN && id.device <= DEVICE_ID_TRANSITIONAL_MAX {
        Some(VirtioIdentity {
            device_type: DeviceType::from_id(subsystem_device),
            transitional: true,
        })
    } else if id.device >= DEVICE_ID_MODERN_MIN && id.device <= DEVICE_ID_MODERN_MAX {
        Some(VirtioIdentity {
            device_type: DeviceType::from_id(id.device - DEVICE_ID_MODERN_MIN),
            transitional: false,
        })
    } else {
        None
    }
}

/// The quirk set for a PCI function. `virtio_pci` has no per-device table,
/// so this is [`Quirks::NONE`] for every key; it exists so a platform can
/// layer its policy (`ACCESS_PLATFORM_REQUIRED`, `FORCE_LEGACY`) on top in
/// one place, resolved once into `Config::quirks`.
#[must_use]
pub const fn quirks_for(_key: PciKey) -> Quirks {
    Quirks::NONE
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn id_arithmetic_matches_vp_modern_probe() {
        // QEMU virtio-net-pci transitional: 1af4:1000, subsystem 1.
        assert_eq!(
            identify(PciId::new(0x1af4, 0x1000), 1),
            Some(VirtioIdentity {
                device_type: DeviceType::Net,
                transitional: true
            })
        );
        // QEMU virtio-blk-pci with disable-legacy=on: 1af4:1042.
        assert_eq!(
            identify(PciId::new(0x1af4, 0x1042), 0),
            Some(VirtioIdentity {
                device_type: DeviceType::Block,
                transitional: false
            })
        );
        assert_eq!(
            identify(PciId::new(0x1af4, 0x1050), 0).unwrap().device_type,
            DeviceType::Gpu
        );
        assert_eq!(identify(PciId::new(0x1af4, 0x1080), 0), None);
        assert_eq!(identify(PciId::new(0x1af4, 0x0fff), 0), None);
        assert_eq!(identify(PciId::new(0x8086, 0x1041), 0), None);
        assert_eq!(DeviceType::from_id(2).id(), 2);
        assert_eq!(DeviceType::Other(9).id(), 9);
        for (id, t) in [
            (3, DeviceType::Console),
            (4, DeviceType::Rng),
            (5, DeviceType::Balloon),
            (8, DeviceType::Scsi),
            (16, DeviceType::Gpu),
            (18, DeviceType::Input),
        ] {
            assert_eq!(DeviceType::from_id(id), t);
            assert_eq!(t.id(), id);
        }
        assert_eq!(
            quirks_for(PciKey::new(PciId::new(vendor::REDHAT_QUMRANET, 0x1041))),
            Quirks::NONE
        );
        assert_eq!(Quirks::ALL.len(), 2);
    }
}
