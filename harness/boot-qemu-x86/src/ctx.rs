//! Everything a scenario can reach: the Hal, the PCI devices, DMA memory,
//! configuration space and the port space.

use hal_baremetal::X86PortIo;

use crate::dma::BumpDma;
use crate::hal::QemuHal;
use crate::pci::{Devices, Ecam, PortCfg};

/// QEMU's PCI vendor ID.
pub const VENDOR_REDHAT_QEMU: u16 = 0x1b36;
/// QEMU's NVMe controller (`-device nvme`).
pub const DEVICE_QEMU_NVME: u16 = 0x0010;
/// Intel.
pub const VENDOR_INTEL: u16 = 0x8086;
/// Q35 host bridge (`MCH`), 00:00.0.
pub const DEVICE_Q35_MCH: u16 = 0x29c0;
/// ICH9 AHCI, built into q35 at 00:1f.2.
pub const DEVICE_ICH9_AHCI: u16 = 0x2922;
/// 82574L, what `-device e1000e` presents.
pub const DEVICE_82574L: u16 = 0x10d3;
/// ICH6 HD Audio, what `-device intel-hda` presents.
pub const DEVICE_INTEL_HDA_ICH6: u16 = 0x2668;
/// `PCI_VENDOR_ID_REDHAT_QUMRANET` (virtio).
pub const VENDOR_VIRTIO: u16 = 0x1af4;
/// Modern virtio-net (`0x1040 + VIRTIO_ID_NET`).
pub const DEVICE_VIRTIO_NET: u16 = 0x1041;
/// Modern virtio-blk (`0x1040 + VIRTIO_ID_BLOCK`).
pub const DEVICE_VIRTIO_BLK: u16 = 0x1042;

/// Shared state handed to every scenario.
pub struct Ctx {
    /// The Hal drivers run against.
    pub hal: QemuHal,
    /// Enumerated and configured PCI functions.
    pub pci: Devices,
    /// Device-visible memory.
    pub dma: BumpDma,
    /// PCI configuration space through the ECAM (PCIEXBAR), for drivers
    /// that walk capability lists.
    pub cfg: Ecam,
    /// PCI configuration space through ports `0xCF8`/`0xCFC`, the legacy
    /// mechanism; kept for the scenario that compares the two.
    pub port_cfg: PortCfg,
    /// The I/O port space, for the platform devices (UART, i8042, RTC,
    /// PIT, IPMI KCS/BT).
    pub ports: X86PortIo,
}
