//! Milestone 1: the harness itself works and the devices are reachable.

use core::time::Duration;

use hal_baremetal::VolatileMmio;
use pure_hw::{DmaBuffer, Hal, Mmio, hal::block_on};

use crate::ctx::{Ctx, DEVICE_QEMU_NVME, DEVICE_QEMU_XHCI, VENDOR_REDHAT_QEMU};
use crate::pci::{Bar, Function};
use crate::runner::Result;
use crate::{ensure, fail, println};

/// Sleep 2 ms on the Hal and check the clock agrees.
pub fn clock_monotonic(ctx: &mut Ctx) -> Result {
    let hal = &ctx.hal;
    let freq = crate::clock::frequency_hz();
    println!("  cntfrq_el0 = {freq} Hz");
    let t0 = hal.now();
    block_on(hal.sleep(Duration::from_millis(2)), || {});
    let t1 = hal.now();
    let elapsed = t1 - t0;
    println!("  slept for {elapsed:?}");
    ensure!(t1 > t0, "clock did not advance");
    ensure!(
        elapsed >= Duration::from_millis(2),
        "slept {elapsed:?}, wanted >= 2 ms"
    );
    ensure!(
        elapsed < Duration::from_secs(1),
        "slept {elapsed:?}; clock scaling is off"
    );
    Ok(())
}

/// Allocate from the DMA region and round-trip bytes through the buffer.
pub fn dma_alloc(ctx: &mut Ctx) -> Result {
    let before = ctx.dma.used();
    let Some(mut a) = ctx.dma.alloc_pages(4096) else {
        fail!("allocation failed");
    };
    let Some(b) = ctx.dma.alloc(64, 64) else {
        fail!("second allocation failed");
    };
    println!(
        "  a: bus {:#x} len {}; b: bus {:#x} len {}; region {:#x}..{:#x}",
        a.bus_addr(),
        a.len(),
        b.bus_addr(),
        b.len(),
        ctx.dma.start(),
        ctx.dma.end()
    );
    ensure!(a.bus_addr().is_aligned(4096), "a not page aligned");
    ensure!(b.bus_addr().is_aligned(64), "b not 64-byte aligned");
    ensure!(
        b.bus_addr().0 >= a.bus_addr().0 + 4096,
        "allocations overlap"
    );
    ensure!(
        ctx.dma.used() - before >= 4096 + 64,
        "used() did not advance"
    );
    ensure!(a.read_u64_le(0) == 0, "fresh buffer not zeroed");

    a.write_u32_le(0, 0xdead_beef);
    a.write_u64_le(8, 0x0102_0304_0506_0708);
    a.write_bytes(16, b"pure-hw");
    ensure!(a.read_u32_le(0) == 0xdead_beef, "u32 round trip");
    ensure!(a.read_u64_le(8) == 0x0102_0304_0506_0708, "u64 round trip");
    let mut s = [0u8; 7];
    a.read_bytes(16, &mut s);
    ensure!(&s == b"pure-hw", "bytes round trip");
    ensure!(a.read_u8_at(21) == b'h', "byte at 21");
    Ok(())
}

trait ReadU8 {
    fn read_u8_at(&self, off: usize) -> u8;
}
impl<D: DmaBuffer> ReadU8 for D {
    fn read_u8_at(&self, off: usize) -> u8 {
        let mut b = [0u8; 1];
        self.read_bytes(off, &mut b);
        b[0]
    }
}

fn print_function(d: &Function) {
    println!(
        "  {} {:04x}:{:04x} class {:02x}{:02x}{:02x} rev {:02x} hdr {}{}{}{}",
        d.bdf,
        d.vendor,
        d.device,
        d.class,
        d.subclass,
        d.prog_if,
        d.revision,
        d.header_type,
        if d.caps.pcie { " pcie" } else { "" },
        if d.caps.msi { " msi" } else { "" },
        if d.caps.msix { " msi-x" } else { "" },
    );
    if d.caps.msix {
        println!(
            "      msi-x: {} entries, table in BAR{}",
            d.caps.msix_table_size, d.caps.msix_table_bar
        );
    }
    for (i, bar) in d.bars.iter().enumerate() {
        match *bar {
            Bar::Unused | Bar::UpperHalf => {}
            Bar::Mem {
                addr,
                size,
                is_64,
                prefetchable,
            } => println!(
                "      BAR{i}: mem{} {:#010x} size {:#x}{}",
                if is_64 { "64" } else { "32" },
                addr,
                size,
                if prefetchable { " prefetchable" } else { "" }
            ),
            Bar::Io { size } => println!("      BAR{i}: io size {size:#x} (not assigned)"),
            Bar::Unassigned { size } => println!("      BAR{i}: mem size {size:#x} UNASSIGNED"),
        }
    }
}

/// Print the bus and check the two devices the run script attaches are there.
pub fn pci_enumerate(ctx: &mut Ctx) -> Result {
    println!("  {} function(s) on the PCIe root", ctx.pci.len());
    for d in ctx.pci.iter() {
        print_function(d);
    }
    ensure!(
        ctx.pci.overflow == 0,
        "{} functions not recorded",
        ctx.pci.overflow
    );
    let nvme = ctx.pci.find(VENDOR_REDHAT_QEMU, DEVICE_QEMU_NVME);
    let xhci = ctx.pci.find(VENDOR_REDHAT_QEMU, DEVICE_QEMU_XHCI);
    ensure!(nvme.is_some(), "no NVMe controller 1b36:0010 on the bus");
    ensure!(xhci.is_some(), "no xHCI controller 1b36:000d on the bus");
    for d in ctx.pci.iter() {
        for (i, bar) in d.bars.iter().enumerate() {
            if let Bar::Unassigned { size } = bar {
                fail!("{} BAR{i} ({size:#x} bytes) could not be assigned", d.bdf);
            }
        }
    }
    Ok(())
}

/// Map BAR0 of a device as a [`VolatileMmio`].
pub fn bar0(d: &Function) -> core::result::Result<VolatileMmio, crate::runner::Failure> {
    let Some((addr, size)) = d.bar_mem(0) else {
        fail!("{} has no memory BAR0", d.bdf);
    };
    // SAFETY: the enumerator programmed BAR0 to `addr..addr + size` inside
    // the PCIe MMIO window, which is device memory with the MMU off, and
    // enabled memory decoding. BAR0 of each device is wrapped once per
    // scenario and the scenarios run sequentially.
    Ok(unsafe { VolatileMmio::new(addr as *mut u8, size as usize) })
}

/// NVMe controller registers (NVMe 1.4 section 3.1).
mod nvme_regs {
    use pure_hw::Reg;
    /// Controller capabilities.
    pub const CAP: Reg<u64> = Reg::new(0x00);
    /// Version.
    pub const VS: Reg<u32> = Reg::new(0x08);
    /// Controller configuration.
    pub const CC: Reg<u32> = Reg::new(0x14);
    /// Controller status.
    pub const CSTS: Reg<u32> = Reg::new(0x1c);
}

/// Read CAP and VS through `VolatileMmio` and sanity-check them.
pub fn nvme_registers(ctx: &mut Ctx) -> Result {
    let Some(d) = ctx.pci.find(VENDOR_REDHAT_QEMU, DEVICE_QEMU_NVME) else {
        fail!("no NVMe controller");
    };
    let regs = bar0(d)?;
    let cap = regs.read(nvme_regs::CAP);
    let vs = regs.read(nvme_regs::VS);
    let cc = regs.read(nvme_regs::CC);
    let csts = regs.read(nvme_regs::CSTS);
    let mqes = (cap & 0xffff) as u16;
    let cqr = (cap >> 16) & 1;
    let ams = (cap >> 17) & 0b11;
    let to = (cap >> 24) & 0xff;
    let dstrd = (cap >> 32) & 0xf;
    let nssrs = (cap >> 36) & 1;
    let css = (cap >> 37) & 0xff;
    let mpsmin = (cap >> 48) & 0xf;
    let mpsmax = (cap >> 52) & 0xf;
    println!("  CAP  = {cap:#018x}");
    println!(
        "         MQES={} (max queue entries {}) CQR={cqr} AMS={ams:#b} TO={to} ({} ms)",
        mqes,
        u32::from(mqes) + 1,
        to * 500
    );
    println!(
        "         DSTRD={dstrd} (doorbell stride {} B) NSSRS={nssrs} CSS={css:#04x} MPSMIN={mpsmin} ({} B) MPSMAX={mpsmax} ({} B)",
        4u32 << dstrd,
        4096u64 << mpsmin,
        4096u64 << mpsmax
    );
    println!(
        "  VS   = {vs:#010x} (NVMe {}.{}.{})",
        vs >> 16,
        (vs >> 8) & 0xff,
        vs & 0xff
    );
    println!("  CC   = {cc:#010x}");
    println!("  CSTS = {csts:#010x}");
    ensure!(vs >> 16 >= 1, "VS {vs:#x} is not an NVMe 1.x+ version");
    ensure!(mqes > 0, "MQES is zero");
    ensure!(css & 1 == 1, "CSS does not advertise the NVM command set");
    ensure!(cc & 1 == 0, "CC.EN already set before any driver ran");
    Ok(())
}

/// xHCI capability registers (xHCI 1.2 section 5.3).
mod xhci_regs {
    use pure_hw::Reg;
    /// CAPLENGTH (bits 7:0) and HCIVERSION (bits 31:16). The spec (xHCI 1.2
    /// section 5.1) only guarantees DWORD access and QEMU returns 0 for a
    /// 16-bit read at offset 2; Linux reads the DWORD (`hc_capbase`) too.
    pub const CAPBASE: Reg<u32> = Reg::new(0x00);
    /// Structural parameters 1.
    pub const HCSPARAMS1: Reg<u32> = Reg::new(0x04);
    /// Capability parameters 1.
    pub const HCCPARAMS1: Reg<u32> = Reg::new(0x10);
    /// Doorbell array offset.
    pub const DBOFF: Reg<u32> = Reg::new(0x14);
    /// Runtime register space offset.
    pub const RTSOFF: Reg<u32> = Reg::new(0x18);
    /// Operational: USB status, relative to CAPLENGTH.
    pub const USBSTS: Reg<u32> = Reg::new(0x04);
}

/// Read CAPLENGTH/HCIVERSION through `VolatileMmio` and sanity-check them.
pub fn xhci_registers(ctx: &mut Ctx) -> Result {
    let Some(d) = ctx.pci.find(VENDOR_REDHAT_QEMU, DEVICE_QEMU_XHCI) else {
        fail!("no xHCI controller");
    };
    let regs = bar0(d)?;
    let capbase = regs.read(xhci_regs::CAPBASE);
    let caplength = (capbase & 0xff) as u8;
    let hciversion = (capbase >> 16) as u16;
    let hcs1 = regs.read(xhci_regs::HCSPARAMS1);
    let hcc1 = regs.read(xhci_regs::HCCPARAMS1);
    let dboff = regs.read(xhci_regs::DBOFF);
    let rtsoff = regs.read(xhci_regs::RTSOFF);
    println!("  CAPBASE    = {capbase:#010x}");
    println!("  CAPLENGTH  = {caplength:#04x}");
    println!(
        "  HCIVERSION = {hciversion:#06x} (xHCI {}.{}{})",
        hciversion >> 8,
        (hciversion >> 4) & 0xf,
        hciversion & 0xf
    );
    println!(
        "  HCSPARAMS1 = {hcs1:#010x} MaxSlots={} MaxIntrs={} MaxPorts={}",
        hcs1 & 0xff,
        (hcs1 >> 8) & 0x7ff,
        hcs1 >> 24
    );
    println!(
        "  HCCPARAMS1 = {hcc1:#010x} AC64={} CSZ={} xECP={:#x}",
        hcc1 & 1,
        (hcc1 >> 2) & 1,
        (hcc1 >> 16) << 2
    );
    println!("  DBOFF = {dboff:#x} RTSOFF = {rtsoff:#x}");
    let op = regs.window(usize::from(caplength));
    let usbsts = op.read(xhci_regs::USBSTS);
    println!(
        "  USBSTS = {usbsts:#010x} (HCH={} CNR={})",
        usbsts & 1,
        (usbsts >> 11) & 1
    );
    ensure!(caplength >= 0x20, "CAPLENGTH {caplength:#x} too small");
    ensure!(
        (0x0090..=0x0130).contains(&hciversion),
        "HCIVERSION {hciversion:#x} is not an xHCI version"
    );
    ensure!(hcs1 & 0xff > 0, "MaxSlots is zero");
    ensure!(hcs1 >> 24 > 0, "MaxPorts is zero");
    ensure!(usbsts & 1 == 1, "HCHalted clear before any driver ran");
    Ok(())
}

/// Execute `brk #0`: the exception handler must print the syndrome and exit
/// QEMU with status 2. Only built with `--features selftest-exception`.
#[cfg(feature = "selftest-exception")]
pub fn selftest_exception(_ctx: &mut Ctx) -> Result {
    println!("  executing brk #0; expect an EXCEPTION report and exit status 2");
    // SAFETY: `brk` raises a synchronous exception that our vector table
    // handles by exiting; it touches no memory.
    unsafe { core::arch::asm!("brk #0", options(nomem, nostack)) };
    fail!("survived brk #0; the vector table is not installed")
}
