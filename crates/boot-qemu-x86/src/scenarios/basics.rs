//! The harness itself works and the devices are reachable.

use core::time::Duration;

use hal_baremetal::VolatileMmio;
use pure_hw::{DmaBuffer, Hal, Mmio, PortIo, Reg, hal::block_on};

use crate::ctx::{
    Ctx, DEVICE_82574L, DEVICE_ICH9_AHCI, DEVICE_INTEL_HDA_ICH6, DEVICE_QEMU_NVME,
    DEVICE_VIRTIO_BLK, DEVICE_VIRTIO_NET, VENDOR_INTEL, VENDOR_REDHAT_QEMU, VENDOR_VIRTIO,
};
use crate::pci::{Bar, ConfigSpace, Function};
use crate::runner::Result;
use crate::{ensure, fail, println, q35};

/// Sleep 2 ms on the Hal and check the clock agrees.
pub fn clock_monotonic(ctx: &mut Ctx) -> Result {
    let hal = &ctx.hal;
    let freq = crate::clock::frequency_hz();
    println!("  tsc = {freq} Hz");
    ensure!(
        (100_000_000..=10_000_000_000).contains(&freq),
        "TSC calibrated to {freq} Hz, outside 100 MHz..10 GHz"
    );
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
    ensure!(a.read_u8(21) == b'h', "byte at 21");
    Ok(())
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

/// Print the bus and check the devices the run script attaches are there.
pub fn pci_enumerate(ctx: &mut Ctx) -> Result {
    println!("  {} function(s) on the PCI root", ctx.pci.len());
    for d in ctx.pci.iter() {
        print_function(d);
    }
    ensure!(
        ctx.pci.overflow == 0,
        "{} functions not recorded",
        ctx.pci.overflow
    );
    let want: [(&str, u16, u16); 6] = [
        ("ICH9 AHCI (q35 built-in)", VENDOR_INTEL, DEVICE_ICH9_AHCI),
        ("NVMe", VENDOR_REDHAT_QEMU, DEVICE_QEMU_NVME),
        ("e1000e", VENDOR_INTEL, DEVICE_82574L),
        ("intel-hda", VENDOR_INTEL, DEVICE_INTEL_HDA_ICH6),
        ("virtio-blk", VENDOR_VIRTIO, DEVICE_VIRTIO_BLK),
        ("virtio-net", VENDOR_VIRTIO, DEVICE_VIRTIO_NET),
    ];
    for (name, v, d) in want {
        ensure!(
            ctx.pci.find(v, d).is_some(),
            "no {name} {v:04x}:{d:04x} on the bus"
        );
    }
    for d in ctx.pci.iter() {
        for (i, bar) in d.bars.iter().enumerate() {
            if let Bar::Unassigned { size } = bar {
                fail!("{} BAR{i} ({size:#x} bytes) could not be assigned", d.bdf);
            }
        }
    }
    Ok(())
}

/// Every function reads the same ids, class and BAR0 through the ECAM and
/// through ports `0xCF8`/`0xCFC`.
pub fn pci_config_mechanisms_agree(ctx: &mut Ctx) -> Result {
    let mut n = 0;
    for d in ctx.pci.iter() {
        for off in [0x00u16, 0x08, 0x0c, 0x10, 0x2c, 0x34] {
            let e = ctx.cfg.read32(d.bdf, off);
            let p = ctx.port_cfg.read32(d.bdf, off);
            ensure!(
                e == p,
                "{} config {off:#x}: ecam {e:#010x} != cf8 {p:#010x}",
                d.bdf
            );
        }
        // Narrow reads too.
        ensure!(
            ctx.cfg.read16(d.bdf, 0x02) == ctx.port_cfg.read16(d.bdf, 0x02),
            "{} 16-bit device id disagrees",
            d.bdf
        );
        ensure!(
            ctx.cfg.read8(d.bdf, 0x0e) == ctx.port_cfg.read8(d.bdf, 0x0e),
            "{} 8-bit header type disagrees",
            d.bdf
        );
        n += 1;
    }
    // Nothing there reads all ones both ways.
    let empty = crate::pci::Bdf::new(0, 31, 7);
    let e = ctx.cfg.read32(empty, 0);
    let p = ctx.port_cfg.read32(empty, 0);
    println!("  {n} functions agree on 8 registers; {empty} reads {e:#x} / {p:#x}");
    ensure!(e == p, "empty slot disagrees: ecam {e:#x} cf8 {p:#x}");
    Ok(())
}

/// Map BAR0 of a device as a [`VolatileMmio`].
pub fn bar0(d: &Function) -> core::result::Result<VolatileMmio, crate::runner::Failure> {
    bar(d, 0)
}

/// Map memory BAR `n` of a device as a [`VolatileMmio`].
pub fn bar(d: &Function, n: usize) -> core::result::Result<VolatileMmio, crate::runner::Failure> {
    let Some((addr, size)) = d.bar_mem(n) else {
        fail!("{} has no memory BAR{n}", d.bdf);
    };
    // SAFETY: the enumerator programmed BAR`n` to `addr..addr + size` inside
    // the PCI MMIO window, which the boot page tables map uncached, and
    // enabled memory decoding. A BAR is wrapped once per scenario and the
    // scenarios run sequentially.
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
///
/// Unlike the aarch64 harness, `CC.EN` is not asserted clear: SeaBIOS has
/// an NVMe driver and leaves the controller enabled after POST.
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
    println!(
        "  CC   = {cc:#010x} (EN={}; SeaBIOS may leave it enabled)",
        cc & 1
    );
    println!("  CSTS = {csts:#010x}");
    ensure!(vs >> 16 >= 1, "VS {vs:#x} is not an NVMe 1.x+ version");
    ensure!(mqes > 0, "MQES is zero");
    ensure!(css & 1 == 1, "CSS does not advertise the NVM command set");
    ensure!(csts != u32::MAX, "CSTS reads all ones");
    Ok(())
}

/// IOAPIC index register (82093AA §3.1.1).
const IOREGSEL: Reg<u32> = Reg::new(0x00);
/// IOAPIC data window.
const IOWIN: Reg<u32> = Reg::new(0x10);

/// The x86 platform devices answer at their fixed addresses: HPET, LAPIC,
/// IOAPIC, RTC, i8042, PIT. Read-only except for the index registers.
pub fn platform_registers(ctx: &mut Ctx) -> Result {
    let io = &ctx.ports;

    // HPET (IA-PC HPET spec §2.3.4): capabilities and period.
    // SAFETY: fixed q35 address, mapped uncached, read-only here.
    let hpet = unsafe { VolatileMmio::new(crate::clock::HPET_BASE as *mut u8, 0x400) };
    let cap = hpet.read(Reg::<u64>::new(0));
    let period_fs = (cap >> 32) as u32;
    let timers = ((cap >> 8) & 0x1f) + 1;
    println!(
        "  HPET  cap {cap:#018x}: rev {} timers {timers} count64 {} legacy-rt {} vendor {:#06x} period {period_fs} fs ({} MHz)",
        cap & 0xff,
        (cap >> 13) & 1,
        (cap >> 15) & 1,
        (cap >> 16) & 0xffff,
        1_000_000_000 / u64::from(period_fs.max(1))
    );
    let c0 = hpet.read(Reg::<u64>::new(0xf0));
    let c1 = hpet.read(Reg::<u64>::new(0xf0));
    println!(
        "        cfg {:#x} counter {c0:#x} -> {c1:#x}",
        hpet.read(Reg::<u64>::new(0x10))
    );
    ensure!(
        (100_000..=100_000_000).contains(&period_fs),
        "HPET period {period_fs} fs out of range"
    );
    ensure!(c1 > c0, "HPET main counter does not advance");

    // Local APIC (SDM vol. 3A §11.4): ID and version.
    // SAFETY: fixed address, mapped uncached, read-only here.
    let lapic = unsafe { VolatileMmio::new(q35::LAPIC_BASE as *mut u8, 0x1000) };
    let id = lapic.read(Reg::<u32>::new(0x20));
    let ver = lapic.read(Reg::<u32>::new(0x30));
    println!(
        "  LAPIC id {:#x} version {ver:#010x}: version {:#x} max LVT {} eoi-suppress {}",
        id >> 24,
        ver & 0xff,
        (ver >> 16) & 0xff,
        (ver >> 24) & 1
    );
    ensure!(
        (0x10..=0x1f).contains(&(ver & 0xff)),
        "LAPIC version {:#x} is not an integrated APIC",
        ver & 0xff
    );

    // IOAPIC (82093AA §3.1): indirect index/data registers.
    // SAFETY: fixed address, mapped uncached; only the index register is written.
    let ioapic = unsafe { VolatileMmio::new(q35::IOAPIC_BASE as *mut u8, 0x20) };
    ioapic.write(IOREGSEL, 0);
    let ioapic_id = ioapic.read(IOWIN);
    ioapic.write(IOREGSEL, 1);
    let ioapic_ver = ioapic.read(IOWIN);
    let rtes = ((ioapic_ver >> 16) & 0xff) + 1;
    println!(
        "  IOAPIC id {:#x} version {ioapic_ver:#010x}: version {:#x}, {rtes} redirection entries",
        (ioapic_id >> 24) & 0xf,
        ioapic_ver & 0xff
    );
    ensure!(
        matches!(ioapic_ver & 0xff, 0x11 | 0x20),
        "IOAPIC version {:#x} unexpected",
        ioapic_ver & 0xff
    );
    ensure!(rtes == 24, "IOAPIC has {rtes} RTEs, expected 24");

    // RTC/CMOS (MC146818): register D's valid-RAM-and-time bit, NMI bit clear.
    io.outb(0x70, 0x0d);
    let reg_d = io.inb(0x71);
    io.outb(0x70, 0x0a);
    let reg_a = io.inb(0x71);
    io.outb(0x70, 0x0b);
    let reg_b = io.inb(0x71);
    println!(
        "  RTC   A {reg_a:#04x} B {reg_b:#04x} D {reg_d:#04x} (VRT {})",
        reg_d >> 7
    );
    ensure!(
        reg_d & 0x80 != 0,
        "RTC reports invalid time/RAM (VRT clear)"
    );

    // i8042 status (port 0x64) and the PIT channel 0 latch (0x43/0x40).
    let kbd_status = io.inb(0x64);
    io.outb(0x43, 0x00);
    let lo = io.inb(0x40);
    let hi = io.inb(0x40);
    println!(
        "  i8042 status {kbd_status:#04x} (OBF {} IBF {} SYS {})  PIT ch0 latch {:#06x}",
        kbd_status & 1,
        (kbd_status >> 1) & 1,
        (kbd_status >> 2) & 1,
        u16::from(hi) << 8 | u16::from(lo)
    );
    ensure!(kbd_status != 0xff, "i8042 status reads all ones");
    Ok(())
}

/// Execute `ud2`: the IDT must print the frame and exit QEMU with status 2.
/// Only built with `--features selftest-exception`.
#[cfg(feature = "selftest-exception")]
pub fn selftest_exception(_ctx: &mut Ctx) -> Result {
    println!("  executing ud2; expect an EXCEPTION report and exit status 2");
    // SAFETY: `ud2` raises #UD, which our IDT handles by exiting; it touches
    // no memory.
    unsafe { core::arch::asm!("ud2", options(nomem, nostack)) };
    fail!("survived ud2; the IDT is not installed")
}
