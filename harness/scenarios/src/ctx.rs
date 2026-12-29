//! Everything a scenario can reach: the Hal, the PCI device table and
//! configuration space, DMA memory, and on x86 the port space.

use crate::bus::{Devices, Ecam};
use crate::dma::BumpDma;
use crate::hal::QemuHal;
use crate::stack::StackGuard;

/// QEMU's PCI vendor ID.
pub const VENDOR_REDHAT_QEMU: u16 = 0x1b36;
/// QEMU's NVMe controller (`-device nvme`).
pub const DEVICE_QEMU_NVME: u16 = 0x0010;
/// QEMU's xHCI controller (`-device qemu-xhci`).
pub const DEVICE_QEMU_XHCI: u16 = 0x000d;
/// Intel.
pub const VENDOR_INTEL: u16 = 0x8086;
/// ICH9 AHCI (`-device ich9-ahci`; built into q35 at 00:1f.2).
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
    /// Every function `halos-pci` found, with the BARs it assigned.
    pub pci: Devices,
    /// Device-visible memory.
    pub dma: BumpDma,
    /// The painted boot stack, checked after every scenario.
    pub stack: Option<StackGuard>,
    /// PCI configuration space through the ECAM, for drivers that walk
    /// capability lists (`FunctionConfig::new(&ctx.cfg, func.bdf)`).
    pub cfg: Ecam,
    /// PCI configuration space through ports `0xCF8`/`0xCFC`, the legacy
    /// mechanism; kept for the scenario that compares the two.
    #[cfg(target_arch = "x86_64")]
    pub port_cfg: crate::bus::PortCfg,
    /// The I/O port space, for the platform devices (UART, i8042, RTC,
    /// PIT, IPMI KCS/BT).
    #[cfg(target_arch = "x86_64")]
    pub ports: hal_baremetal::X86PortIo,
}

#[cfg(target_arch = "x86_64")]
impl Ctx {
    /// The port space for one device, its accesses counted under `tag`
    /// (the driver's `DEVICE` name) for the end-of-run summary
    /// ([`crate::mmio`]).
    pub const fn ports_for(&self, tag: &'static str) -> crate::mmio::Ports {
        halos::pure::drivers::probe::Traced::new(self.ports, tag, &crate::mmio::REGS)
    }
}
