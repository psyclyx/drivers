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
//! implements [`hw::PciConfig`] for the function and hands it to
//! [`cap::discover`], then maps the BAR ranges the capabilities name as
//! [`Mmio`] windows and builds the transport from them.

pub mod cap;
pub mod legacy;
pub mod modern;

use hw::{Mmio, Reg, bitfield};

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

/// What one interrupt reported (`vp_interrupt()`, `vm_interrupt()`): the
/// ISR bits, already read and acknowledged by [`IrqHandle::take_irq`].
#[derive(Debug, Clone, Copy, PartialEq, Eq, Default)]
pub struct Irq(pub Isr);

impl Irq {
    /// Some virtqueue may have used buffers: hand it to each queue's
    /// `on_interrupt` (`vp_vring_interrupt()`).
    #[inline]
    #[must_use]
    pub const fn queue(self) -> bool {
        self.0.is_set(Isr::QUEUE)
    }
    /// The configuration changed (`vp_config_changed()`): hand it to the
    /// controller's `on_irq` and the device class's `config_changed`.
    #[inline]
    #[must_use]
    pub const fn config(self) -> bool {
        self.0.is_set(Isr::CONFIG)
    }
    /// Not this device's interrupt (`IRQ_NONE` on a shared line).
    #[inline]
    #[must_use]
    pub const fn is_none(self) -> bool {
        !self.queue() && !self.config()
    }
}

/// How a transport reads and acknowledges its interrupt status.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
enum IsrAccess {
    /// One byte that clears on read (the PCI modern ISR structure, legacy
    /// `VIRTIO_PCI_ISR`).
    ReadToClear(Reg<Isr>),
    /// Read a 32-bit status, write the same bits to an acknowledge
    /// register (virtio-mmio `InterruptStatus`/`InterruptAck`).
    StatusAck { status: Reg<u32>, ack: Reg<u32> },
}

/// The interrupt path of a virtio device: a register handle and nothing
/// else, so it can live in the caller's interrupt context apart from the
/// [`Controller`](crate::ctrl::Controller) and the queues. It takes no
/// `hal`: it cannot sleep, log or format.
#[derive(Debug, Clone)]
pub struct IrqHandle<M> {
    mmio: M,
    access: IsrAccess,
}

impl<M: Mmio> IrqHandle<M> {
    /// A read-to-clear ISR byte at `reg` of `mmio`.
    pub(crate) const fn read_to_clear(mmio: M, reg: Reg<Isr>) -> Self {
        Self {
            mmio,
            access: IsrAccess::ReadToClear(reg),
        }
    }
    /// A status register acknowledged by writing its bits to `ack`.
    pub(crate) const fn status_ack(mmio: M, status: Reg<u32>, ack: Reg<u32>) -> Self {
        Self {
            mmio,
            access: IsrAccess::StatusAck { status, ack },
        }
    }
    /// Read and acknowledge the interrupt status (the `ioread8(isr)` of
    /// `vp_interrupt()`; `vm_interrupt()`'s `readl` then `writel`): one
    /// read on PCI, a read and a write on virtio-mmio.
    #[inline]
    pub fn take_irq(&self) -> Irq {
        match self.access {
            IsrAccess::ReadToClear(reg) => Irq(self.mmio.read(reg)),
            IsrAccess::StatusAck { status, ack } => {
                let s = self.mmio.read(status);
                self.mmio.write(ack, s);
                Irq(Isr(s as u8))
            }
        }
    }
    /// The register window.
    pub fn mmio(&self) -> &M {
        &self.mmio
    }
}

/// Which register interface a transport speaks. The lifecycle in
/// [`crate::ctrl::Controller`] consults it only where the interfaces
/// differ, through the predicates below (the status read-back after
/// reset, `VERSION_1` being mandatory, the 32-bit feature word on legacy,
/// the configuration generation); a new transport adds a variant here,
/// answers the predicates, and implements [`Transport`] with nothing else
/// changing.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum Kind {
    /// VIRTIO 1.0+ PCI capabilities.
    Modern,
    /// The pre-1.0 PCI I/O register block.
    Legacy,
    /// virtio-mmio (VIRTIO 1.2 §4.2, [`crate::mmio`]) with the value of its
    /// `Version` register: 1 is the legacy layout (`QueuePFN`,
    /// `GuestPageSize`), 2 the modern one (`QueueReady`, split addresses),
    /// 3 (VIRTIO 1.3) adds the reset read-back `vm_reset()` waits for.
    Mmio {
        /// `VIRTIO_MMIO_VERSION`.
        version: u32,
    },
}

impl Kind {
    /// Does `reset` wait for `device_status` to read zero
    /// (`vp_modern_reset()`; `vm_reset()` for version >= 3)? The others
    /// do one read-back to flush the write.
    #[must_use]
    pub const fn reset_reads_back(self) -> bool {
        match self {
            Self::Modern => true,
            Self::Legacy => false,
            Self::Mmio { version } => version >= 3,
        }
    }
    /// Must the device offer `VIRTIO_F_VERSION_1` (`vp_finalize_features()`;
    /// `vm_finalize_features()`: "New virtio-mmio devices (version >= 2)
    /// must provide VIRTIO_F_VERSION_1 feature!")?
    #[must_use]
    pub const fn requires_version_1(self) -> bool {
        match self {
            Self::Modern => true,
            Self::Legacy => false,
            Self::Mmio { version } => version >= 2,
        }
    }
    /// Is the driver feature word 32 bits wide (`vp_legacy_set_features()`;
    /// `vm_finalize_features()` writes both halves on every version)?
    #[must_use]
    pub const fn features_32bit(self) -> bool {
        matches!(self, Self::Legacy)
    }
    /// Does the transport have a `config_generation` register
    /// (`vp_generation()`; `vm_generation()` returns 0 for version 1)?
    #[must_use]
    pub const fn has_config_generation(self) -> bool {
        match self {
            Self::Modern => true,
            Self::Legacy => false,
            Self::Mmio { version } => version >= 2,
        }
    }
    /// Pre-1.0 device semantics (the device-type `features_legacy[]`
    /// tables apply: `VIRTIO_F_ANY_LAYOUT`, the 10-byte net header).
    #[must_use]
    pub const fn is_legacy(self) -> bool {
        match self {
            Self::Modern => false,
            Self::Legacy => true,
            Self::Mmio { version } => version == 1,
        }
    }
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
    /// The interrupt-side handle: a clone of the window holding the ISR
    /// byte (or virtio-mmio `InterruptStatus`/`InterruptAck`).
    fn irq_handle(&self) -> IrqHandle<Self::Mmio>;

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

    #[test]
    fn kind_predicates_follow_the_transports() {
        let m1 = Kind::Mmio { version: 1 };
        let m2 = Kind::Mmio { version: 2 };
        let m3 = Kind::Mmio { version: 3 };
        assert!(Kind::Modern.reset_reads_back() && m3.reset_reads_back());
        assert!(
            !Kind::Legacy.reset_reads_back() && !m1.reset_reads_back() && !m2.reset_reads_back()
        );
        assert!(
            Kind::Modern.requires_version_1() && m2.requires_version_1() && m3.requires_version_1()
        );
        assert!(!Kind::Legacy.requires_version_1() && !m1.requires_version_1());
        assert!(Kind::Legacy.features_32bit());
        assert!(!Kind::Modern.features_32bit() && !m1.features_32bit());
        assert!(Kind::Modern.has_config_generation() && m2.has_config_generation());
        assert!(!Kind::Legacy.has_config_generation() && !m1.has_config_generation());
        assert!(Kind::Legacy.is_legacy() && m1.is_legacy());
        assert!(!Kind::Modern.is_legacy() && !m2.is_legacy());
    }
}
