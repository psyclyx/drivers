//! PCI bring-up through `halos-pci`, the way a kernel would use it.
//!
//! Neither machine leaves us a usable layout (`-M virt -kernel` has no
//! firmware; SeaBIOS on q35 has one we choose not to trust), so
//! [`bring_up`] runs `halos-pci`'s `pci_host_probe()` sequence from scratch
//! over the board's ECAM: scan, size and assign every BAR and bridge
//! window from the board's apertures, program them, enable the bridges.
//! Then the harness's own policy, standing in for each function's driver
//! calling `pci_enable_device_mem()` + `pci_set_master()`: memory decoding
//! and bus mastering on for every endpoint, I/O decoding off until a
//! scenario asks for it.
//!
//! The [`Topology`] it returns is the scenarios' device table
//! ([`Ctx::pci`](crate::Ctx::pci)); a scenario looks its device up by
//! [`PciId`] and hands the driver
//! `FunctionConfig::new(&ctx.cfg, func.bdf)` as its `impl PciConfig`.

use hal_baremetal::VolatileMmio;
use halos::pure::drivers::hw::hal::block_on;
use halos::pure::drivers::hw::{PciConfig, PciId};
use halos::pure::drivers::pci;
use halos::pure::drivers::pci::assign::AssignOutcome;
use halos::pure::drivers::pci::regs::{
    PCI_COMMAND, PCI_COMMAND_IO, PCI_COMMAND_MASTER, PCI_COMMAND_MEMORY,
};
use halos::pure::drivers::pci::topology::Topology;
use halos::pure::drivers::pci::{ConfigSpace, Controller};

pub use halos::pure::drivers::pci::assign::HostWindows;
pub use halos::pure::drivers::pci::wire::Range;
pub use halos::pure::drivers::pci::{Bdf, Function, FunctionConfig};

use crate::hal::QemuHal;
use crate::mmio::{Mapped, counted};
use crate::runner::Failure;

/// Upper bound on functions recorded; `virt` with our devices has 23.
pub const MAX_DEVICES: usize = 48;

/// The scenarios' device table.
pub type Devices = Topology<MAX_DEVICES>;

/// Configuration space through the board's ECAM window.
pub type Ecam = pci::Ecam<VolatileMmio>;

/// The ECAM window of `len` bytes at `base`.
///
/// # Safety
///
/// `base..base + len` must be the host bridge's ECAM window, mapped as
/// device memory, and not accessed through any other path.
pub unsafe fn ecam(base: usize, len: usize) -> Ecam {
    // SAFETY: forwarded from our own contract.
    pci::Ecam::with_len(unsafe { VolatileMmio::new(base as *mut u8, len) }, len)
}

/// Enumerate, assign and program everything behind `cfg` from `host`'s
/// apertures, then enable memory decoding and bus mastering on every
/// endpoint (and clear its I/O decoding).
pub fn bring_up(
    hal: &QemuHal,
    cfg: Ecam,
    host: HostWindows,
) -> Result<(Devices, AssignOutcome), pci::Error> {
    let ctrl = Controller::new(cfg, pci::Config::new(0, cfg.max_bus(), host))?;
    let mut topo = Devices::new();
    let out = block_on(ctrl.bring_up(hal, &mut topo), || {})?;
    for f in topo.iter().filter(|f| !f.is_bridge()) {
        let fc = cfg.function(f.bdf);
        let cmd = fc.read16(PCI_COMMAND);
        fc.write16(
            PCI_COMMAND,
            (cmd & !PCI_COMMAND_IO) | PCI_COMMAND_MEMORY | PCI_COMMAND_MASTER,
        );
    }
    Ok((topo, out))
}

/// Map memory BAR `n` of `f`, its accesses counted under the device's
/// name ([`device_tag`]).
pub fn bar(f: &Function, n: usize) -> Result<Mapped, Failure> {
    let Some(r) = f.bar_mem(n) else {
        crate::fail!("{} has no memory BAR{n}", f.bdf);
    };
    // SAFETY: `bring_up` programmed BAR`n` to `r` inside the board's PCI
    // MMIO window, which is device memory (MMU off on virt, mapped uncached
    // by the q35 boot page tables), and enabled memory decoding. A BAR is
    // wrapped once per scenario and the scenarios run sequentially.
    let regs = unsafe { VolatileMmio::new(r.start as *mut u8, r.size() as usize) };
    Ok(counted(device_tag(f.id()), regs))
}

/// Map memory BAR 0 of `f`.
pub fn bar0(f: &Function) -> Result<Mapped, Failure> {
    bar(f, 0)
}

/// The name a function's register accesses are counted under: its
/// driver's `DEVICE`, so the summary lines up with that driver's waits;
/// `"pci"` for a function no scenario has a driver for.
pub fn device_tag(id: PciId) -> &'static str {
    const QEMU: u16 = crate::ctx::VENDOR_REDHAT_QEMU;
    const INTEL: u16 = crate::ctx::VENDOR_INTEL;
    match (id.vendor, id.device) {
        (QEMU, 0x0010) => "nvme",
        (QEMU, 0x000d) => "xhci",
        (QEMU, 0x0007) => "sdhci",
        (QEMU, 0x0013) => "ufs",
        (INTEL, 0x2922) => "ahci",
        (INTEL, 0x10d3) => "e1000e",
        (INTEL, 0x10c9) => "igb",
        (INTEL, 0x2668) => "hda",
        (0x1000, _) => "megaraid-sas",
        (0x1234, 0x1111) => "bochs",
        (crate::ctx::VENDOR_VIRTIO, _) => "virtio",
        _ => "pci",
    }
}

#[cfg(target_arch = "x86_64")]
pub use x86::{MCH_PCIEXBAR, PciExBar, PortCfg, program_pciexbar};

#[cfg(target_arch = "x86_64")]
mod x86 {
    use hal_baremetal::X86PortIo;
    use halos::pure::drivers::hw::{PciId, PortIo};
    use halos::pure::drivers::pci::{Bdf, ConfigSpace};

    /// The legacy configuration mechanism #1: address to port `0xCF8`, data
    /// at `0xCFC` (PCI 3.0 §3.2.2.3.2; Linux `pci_conf1_read()`).
    ///
    /// Narrow accesses use the matching narrow data-port access, as Linux
    /// does, so a byte write does not read-modify-write its neighbours.
    #[derive(Debug, Clone, Copy)]
    pub struct PortCfg {
        io: X86PortIo,
    }

    /// `CONFIG_ADDRESS`.
    const PCI_CONF1_ADDRESS: u16 = 0xcf8;
    /// `CONFIG_DATA`.
    const PCI_CONF1_DATA: u16 = 0xcfc;

    impl PortCfg {
        /// Configuration space through `io`.
        pub const fn new(io: X86PortIo) -> Self {
            Self { io }
        }

        /// `PCI_CONF1_ADDRESS(bus, devfn, reg)`: enable bit, bus, device,
        /// function, dword-aligned register.
        #[inline(always)]
        const fn address(bdf: Bdf, offset: u16) -> u32 {
            0x8000_0000
                | ((bdf.bus as u32) << 16)
                | ((bdf.dev as u32) << 11)
                | ((bdf.func as u32) << 8)
                | (offset as u32 & 0xfc)
        }

        #[inline(always)]
        fn select(self, bdf: Bdf, offset: u16) -> u16 {
            self.io.outl(PCI_CONF1_ADDRESS, Self::address(bdf, offset));
            PCI_CONF1_DATA + (offset & 3)
        }
    }

    impl ConfigSpace for PortCfg {
        #[inline]
        fn read32(&self, bdf: Bdf, offset: u16) -> u32 {
            let p = self.select(bdf, offset & !3);
            self.io.inl(p)
        }
        #[inline]
        fn write32(&self, bdf: Bdf, offset: u16, value: u32) {
            let p = self.select(bdf, offset & !3);
            self.io.outl(p, value);
        }
        #[inline]
        fn read16(&self, bdf: Bdf, offset: u16) -> u16 {
            let p = self.select(bdf, offset & !1);
            self.io.inw(p)
        }
        #[inline]
        fn read8(&self, bdf: Bdf, offset: u16) -> u8 {
            let p = self.select(bdf, offset);
            self.io.inb(p)
        }
        #[inline]
        fn write16(&self, bdf: Bdf, offset: u16, value: u16) {
            let p = self.select(bdf, offset & !1);
            self.io.outw(p, value);
        }
        #[inline]
        fn write8(&self, bdf: Bdf, offset: u16, value: u8) {
            let p = self.select(bdf, offset);
            self.io.outb(p, value);
        }
    }

    /// The Q35 host bridge (`MCH`, 00:00.0).
    const Q35_MCH: PciId = PciId::new(0x8086, 0x29c0);
    /// Q35 `PCIEXBAR`: the 64-bit register at configuration offset `0x60`
    /// whose bit 0 enables the ECAM window, bits 2:1 select its length
    /// (`0b00` = 256 MiB = 256 buses) and bits 35:28 its base (QEMU
    /// `hw/pci-host/q35.c`, `MCH_HOST_BRIDGE_PCIEXBAR*`; Linux
    /// `arch/x86/pci/mmconfig-shared.c` `pci_mmcfg_intel_945()` decodes the
    /// same layout).
    pub const MCH_PCIEXBAR: u16 = 0x60;
    /// `MCH_HOST_BRIDGE_PCIEXBAREN`.
    const PCIEXBAR_ENABLE: u64 = 1;
    /// Length field: `0b00` is 256 MiB.
    const PCIEXBAR_LENGTH_MASK: u64 = 0b110;
    /// Base address bits.
    const PCIEXBAR_ADDR_MASK: u64 = 0x0000_000f_f000_0000;

    /// What `PCIEXBAR` held before [`program_pciexbar`] touched it.
    #[derive(Debug, Clone, Copy, PartialEq, Eq)]
    pub struct PciExBar {
        /// Raw register.
        pub raw: u64,
        /// Enabled.
        pub enabled: bool,
        /// Base address.
        pub base: u64,
        /// Window length in bytes (256, 128 or 64 MiB).
        pub len: usize,
    }

    impl PciExBar {
        fn decode(raw: u64) -> Self {
            let len = match (raw & PCIEXBAR_LENGTH_MASK) >> 1 {
                0 => 256 << 20,
                1 => 128 << 20,
                _ => 64 << 20,
            };
            Self {
                raw,
                enabled: raw & PCIEXBAR_ENABLE != 0,
                base: raw & PCIEXBAR_ADDR_MASK,
                len,
            }
        }

        fn read<C: ConfigSpace>(cfg: &C, mch: Bdf) -> Self {
            Self::decode(
                u64::from(cfg.read32(mch, MCH_PCIEXBAR))
                    | (u64::from(cfg.read32(mch, MCH_PCIEXBAR + 4)) << 32),
            )
        }
    }

    /// Make the Q35 ECAM window live at `base` with 256 buses. Returns the
    /// previous value (SeaBIOS usually has already programmed
    /// `0xB000_0000`) and what it reads back as. `None` if 00:00.0 is not a
    /// Q35 MCH.
    pub fn program_pciexbar<C: ConfigSpace>(cfg: &C, base: u64) -> Option<(PciExBar, PciExBar)> {
        let mch = Bdf::new(0, 0, 0);
        let id = cfg.read32(mch, 0);
        if id != (u32::from(Q35_MCH.device) << 16) | u32::from(Q35_MCH.vendor) {
            return None;
        }
        let before = PciExBar::read(cfg, mch);
        if !before.enabled || before.base != base || before.len != 256 << 20 {
            // Disable, move, enable: QEMU re-maps the region on each write.
            cfg.write32(mch, MCH_PCIEXBAR, 0);
            cfg.write32(mch, MCH_PCIEXBAR + 4, (base >> 32) as u32);
            cfg.write32(
                mch,
                MCH_PCIEXBAR,
                (base as u32 & 0xf000_0000) | PCIEXBAR_ENABLE as u32,
            );
        }
        Some((before, PciExBar::read(cfg, mch)))
    }
}
