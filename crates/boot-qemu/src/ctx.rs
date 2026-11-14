//! Everything a scenario can reach: the Hal, the PCI devices, DMA memory.

use crate::dma::BumpDma;
use crate::hal::QemuHal;
use crate::pci::Devices;

/// QEMU's PCI vendor ID.
pub const VENDOR_REDHAT_QEMU: u16 = 0x1b36;
/// QEMU's NVMe controller (`-device nvme`).
pub const DEVICE_QEMU_NVME: u16 = 0x0010;
/// QEMU's xHCI controller (`-device qemu-xhci`).
pub const DEVICE_QEMU_XHCI: u16 = 0x000d;

/// Shared state handed to every scenario.
pub struct Ctx {
    /// The Hal drivers run against.
    pub hal: QemuHal,
    /// Enumerated and configured PCI functions.
    pub pci: Devices,
    /// Device-visible memory.
    pub dma: BumpDma,
    /// PCI configuration space (the host bridge's ECAM), for drivers that
    /// walk capability lists.
    pub cfg: crate::pci::Ecam,
}
