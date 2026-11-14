//! The PCI transport (VIRTIO 1.2 §4.1; Linux `virtio_pci_modern.c`,
//! `virtio_pci_modern_dev.c`, `virtio_pci_legacy.c`,
//! `virtio_pci_legacy_dev.c`, `virtio_pci_common.c`).
//!
//! Two register interfaces exist. The **modern** one ([`modern::Modern`])
//! is a set of structures located through vendor-specific PCI capabilities
//! ([`cap`]): common configuration, notification, ISR, device-specific
//! configuration. The **legacy** one ([`legacy::Legacy`]) is a fixed
//! register block in an I/O BAR with 32-bit features and page-frame queue
//! addresses. Both implement [`Transport`], and [`crate::ctrl::Controller`]
//! drives either.
//!
//! Configuration-space access is impure and belongs to the caller: it
//! implements [`pure_hw::PciConfig`] for the function and hands it to
//! [`cap::discover`], then maps the BAR ranges the capabilities name as
//! [`Mmio`] windows and builds the transport from them.

pub mod cap;
pub mod legacy;
pub mod modern;

use pure_hw::{Mmio, bitfield};

use crate::error::Error;
use crate::features::Features;
use crate::ring::{NotifyReg, QueueAddrs};

bitfield! {
    /// `device_status` (`VIRTIO_CONFIG_S_*`).
    pub struct DeviceStatus(u8) {
        /// `VIRTIO_CONFIG_S_ACKNOWLEDGE`: the guest has seen the device.
        ACKNOWLEDGE: [0],
        /// `VIRTIO_CONFIG_S_DRIVER`: a driver has been found.
        DRIVER: [1],
        /// `VIRTIO_CONFIG_S_DRIVER_OK`: the driver is live.
        DRIVER_OK: [2],
        /// `VIRTIO_CONFIG_S_FEATURES_OK`: features are negotiated.
        FEATURES_OK: [3],
        /// `VIRTIO_CONFIG_S_NEEDS_RESET`: the device hit an error.
        NEEDS_RESET: [6],
        /// `VIRTIO_CONFIG_S_FAILED`: the driver gave up.
        FAILED: [7],
    }
}

impl DeviceStatus {
    /// Status zero: what a reset writes.
    pub const RESET: Self = Self(0);
}

bitfield! {
    /// The ISR status byte (read-to-clear).
    pub struct Isr(u8) {
        /// A virtqueue has used buffers.
        QUEUE: [0],
        /// `VIRTIO_PCI_ISR_CONFIG`: the configuration changed.
        CONFIG: [1],
    }
}

/// `VIRTIO_MSI_NO_VECTOR`.
pub const MSI_NO_VECTOR: u16 = 0xffff;

/// Which register interface a transport speaks. The lifecycle in
/// [`crate::ctrl::Controller`] consults it only where the interfaces
/// differ (the status read-back after reset, the 32-bit feature word on
/// legacy); a virtio-mmio or vhost transport would add a variant here and
/// implement [`Transport`] with nothing else changing.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum Kind {
    /// VIRTIO 1.0+ capabilities.
    Modern,
    /// The pre-1.0 I/O register block.
    Legacy,
}

/// What the controller needs from a transport. Every method is a plain
/// register access or a short sequence of them (select then read); the
/// waits and the lifecycle live in [`crate::ctrl::Controller`].
pub trait Transport {
    /// The register region type the transport's windows are.
    type Mmio: Mmio + Clone;

    /// Which interface.
    fn kind(&self) -> Kind;
    /// The primary window (common configuration, or the legacy block).
    fn mmio(&self) -> &Self::Mmio;
    /// Does the device read as absent (registers all ones)?
    fn is_gone(&self) -> bool;

    /// `device_status`.
    fn status(&self) -> DeviceStatus;
    /// Write `device_status`.
    fn set_status(&self, s: DeviceStatus);
    /// The features the device offers (64 bits through the select register
    /// on modern, 32 on legacy).
    fn device_features(&self) -> Features;
    /// The features the driver has written.
    fn driver_features(&self) -> Features;
    /// Write the driver's features.
    fn set_driver_features(&self, f: Features);

    /// `num_queues`; `None` where the transport has no such register
    /// (legacy: probe sizes until one reads zero).
    fn num_queues(&self) -> Option<u16>;
    /// The device's size for queue `index` (`queue_size` after select);
    /// zero means the queue does not exist.
    fn queue_max_size(&self, index: u16) -> u16;
    /// Is queue `index` already enabled (modern `queue_enable`, legacy
    /// `queue_pfn != 0`)?
    fn queue_enabled(&self, index: u16) -> bool;
    /// Program queue `index`'s size and addresses (`vp_active_vq()` /
    /// `vp_legacy_set_queue_address()`).
    fn activate_queue(&self, index: u16, size: u16, addrs: &QueueAddrs) -> Result<(), Error>;
    /// Modern: `queue_enable = 1`. Legacy: nothing (activation enables).
    fn enable_queue(&self, index: u16);
    /// Legacy: `queue_pfn = 0` (`del_vq()`). Modern: nothing (a queue is
    /// only disabled by reset).
    fn deactivate_queue(&self, index: u16);
    /// The notify register for queue `index`.
    fn notifier(&self, index: u16, with_data: bool) -> Result<NotifyReg<Self::Mmio>, Error>;

    /// Write queue `index`'s MSI-X vector and read it back
    /// (`vp_modern_queue_vector()`).
    fn set_queue_vector(&self, index: u16, vector: u16) -> u16;
    /// Write the configuration-change vector and read it back.
    fn set_config_vector(&self, vector: u16) -> u16;
    /// Read (and clear) the ISR byte.
    fn isr(&self) -> Isr;

    /// `config_generation` (0 on legacy, which has none).
    fn config_generation(&self) -> u8;
    /// Bytes of device-specific configuration mapped (`usize::MAX` when
    /// unknown, as on legacy).
    fn config_len(&self) -> usize;
    /// Device configuration byte at `off`.
    fn config_read8(&self, off: usize) -> u8;
    /// Device configuration 16-bit word at `off`.
    fn config_read16(&self, off: usize) -> u16;
    /// Device configuration 32-bit word at `off`.
    fn config_read32(&self, off: usize) -> u32;
    /// Write a device configuration byte.
    fn config_write8(&self, off: usize, v: u8);
    /// Write a device configuration 16-bit word.
    fn config_write16(&self, off: usize, v: u16);
    /// Write a device configuration 32-bit word.
    fn config_write32(&self, off: usize, v: u32);
    /// Device configuration 64-bit word at `off`, as two dwords
    /// (`vp_get()` case 8).
    #[inline]
    fn config_read64(&self, off: usize) -> u64 {
        u64::from(self.config_read32(off)) | (u64::from(self.config_read32(off + 4)) << 32)
    }

    /// Does the common configuration reach `queue_reset`
    /// (`vp_check_common_size()`)?
    fn has_queue_reset(&self) -> bool;
    /// Write `queue_reset = 1` for `index` (`vp_modern_set_queue_reset()`).
    fn queue_reset_start(&self, index: u16) -> Result<(), Error>;
    /// Does `queue_reset` for `index` still read non-zero?
    fn queue_reset_pending(&self, index: u16) -> bool;
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn status_bits_match_virtio_config_h() {
        assert_eq!(DeviceStatus(0).with(DeviceStatus::ACKNOWLEDGE, 1).0, 1);
        assert_eq!(DeviceStatus(0).with(DeviceStatus::DRIVER, 1).0, 2);
        assert_eq!(DeviceStatus(0).with(DeviceStatus::DRIVER_OK, 1).0, 4);
        assert_eq!(DeviceStatus(0).with(DeviceStatus::FEATURES_OK, 1).0, 8);
        assert_eq!(DeviceStatus(0).with(DeviceStatus::NEEDS_RESET, 1).0, 0x40);
        assert_eq!(DeviceStatus(0).with(DeviceStatus::FAILED, 1).0, 0x80);
        assert_eq!(Isr(0).with(Isr::CONFIG, 1).0, 2);
        assert_eq!(DeviceStatus::RESET.0, 0);
    }
}
