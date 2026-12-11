//! # boot-qemu-x86
//!
//! A bare-metal x86_64 harness that runs the workspace's pure drivers
//! against QEMU's device models on the `q35` machine, with nothing
//! underneath but the caller-side traits from `hal-baremetal`. See
//! `README.md` for the memory map, the QEMU command line and the scenario
//! list.
//!
//! Control flow: Multiboot `_start` (boot.rs) → long mode → [`rust_entry`]
//! → IDT, console, TSC calibration → PCIEXBAR + PCI enumeration →
//! scenarios → `isa-debug-exit` with 0 if nothing failed.

#![no_std]
#![no_main]
// Cohesion pass 4: this crate still calls the pre-label `hw::wait_*` shims.
// Phase 3 moves it to `hw::wait::{until, field, bit}` and drops this allow.
#![allow(deprecated)]
mod boot;
mod clock;
mod ctx;
mod dma;
mod exit;
mod hal;
mod pci;
mod runner;
mod scenarios;
mod uart;

use hal_baremetal::X86PortIo;
use hw::PortIo;

use ctx::Ctx;
use dma::BumpDma;
use hal::QemuHal;
use pci::{Ecam, PortCfg, WindowAlloc};

/// `-M q35` memory map (QEMU `hw/pci-host/q35.c`, `hw/i386/pc_q35.c`).
mod q35 {
    /// Where we put the PCIe ECAM (`PCIEXBAR`); also SeaBIOS's choice.
    pub const PCIE_ECAM_BASE: u64 = 0xb000_0000;
    /// 256 MiB: buses 0..255.
    pub const PCIE_ECAM_SIZE: usize = 0x1000_0000;
    /// Start of the 32-bit PCI MMIO window we assign BARs from (above the
    /// 512 MiB of RAM, below the ECAM).
    pub const PCIE_MMIO_BASE: u64 = 0x8000_0000;
    /// End (exclusive) of the MMIO window.
    pub const PCIE_MMIO_END: u64 = 0xb000_0000;
    /// IOAPIC.
    pub const IOAPIC_BASE: usize = 0xfec0_0000;
    /// Local APIC (xAPIC MMIO page).
    pub const LAPIC_BASE: usize = 0xfee0_0000;
}

unsafe extern "C" {
    static __image_start: u8;
    static __image_end: u8;
    static __bss_start: u8;
    static __bss_end: u8;
    static __stack_bottom: u8;
    static __stack_top: u8;
    static __dma_start: u8;
    static __dma_end: u8;
}

/// Address of a linker-script symbol.
macro_rules! sym_addr {
    ($s:ident) => {{ core::ptr::addr_of!($s) as usize }};
}

/// Mask every line on both 8259 PICs so a device interrupt can never reach
/// the CPU even if someone executes `sti` (`PIC_MASTER_IMR`, `PIC_SLAVE_IMR`).
fn mask_pics(io: X86PortIo) {
    io.outb(0x21, 0xff);
    io.outb(0xa1, 0xff);
}

/// Called once from `_start` in long mode with the stack set and `.bss`
/// cleared.
pub extern "C" fn rust_entry() -> ! {
    boot::install_idt();
    uart::UART.init();
    // SAFETY: ring 0, single CPU; the port space is shared with the console
    // and the scenarios by convention (each device's ports have one owner).
    let ports = unsafe { X86PortIo::new() };
    mask_pics(ports);
    let reference = clock::calibrate();

    println!();
    println!("boot-qemu-x86: pure drivers on QEMU q35 (x86_64, long mode, identity-mapped)");
    println!(
        "  image {:#x}..{:#x}  bss {:#x}..{:#x}  stack {:#x}..{:#x}  dma {:#x}..{:#x}",
        sym_addr!(__image_start),
        sym_addr!(__image_end),
        sym_addr!(__bss_start),
        sym_addr!(__bss_end),
        sym_addr!(__stack_bottom),
        sym_addr!(__stack_top),
        sym_addr!(__dma_start),
        sym_addr!(__dma_end),
    );
    println!(
        "  tsc {} kHz ({reference:?})  uart {:#x}",
        clock::frequency_hz() / 1000,
        uart::BASE
    );

    let port_cfg = PortCfg::new(ports);
    if let Some((before, after)) = pci::program_pciexbar(&port_cfg, q35::PCIE_ECAM_BASE) {
        println!(
            "  pciexbar {:#x} (enabled {}, base {:#x}, {} MiB) -> {:#x}",
            before.raw,
            before.enabled,
            before.base,
            before.len >> 20,
            after.raw
        );
    } else {
        println!("  00:00.0 is not a Q35 MCH; ECAM may not be live");
    }
    // SAFETY: the ECAM window we just programmed, mapped uncached by the
    // boot page tables, touched only through this value (and read-only
    // through `PortCfg` in one scenario).
    let cfg = unsafe { Ecam::new(q35::PCIE_ECAM_BASE as *mut u8, q35::PCIE_ECAM_SIZE) };
    let mut window = WindowAlloc::new(q35::PCIE_MMIO_BASE, q35::PCIE_MMIO_END);
    let pci = pci::enumerate(&cfg, &mut window, (cfg.buses() - 1) as u8);
    println!(
        "  ecam {:#x} (+{:#x})  pci mmio {:#x}..{:#x} used up to {:#x}  {} function(s)",
        q35::PCIE_ECAM_BASE,
        q35::PCIE_ECAM_SIZE,
        q35::PCIE_MMIO_BASE,
        q35::PCIE_MMIO_END,
        window.cursor(),
        pci.len()
    );

    // SAFETY: `__dma_start..__dma_end` is RAM the linker script reserves
    // after the stacks, 2 MiB aligned, used by nothing else; bus == CPU
    // address on q35 without an IOMMU.
    let dma = unsafe { BumpDma::new(sym_addr!(__dma_start), sym_addr!(__dma_end)) };

    let mut ctx = Ctx {
        hal: QemuHal::new(),
        pci,
        dma,
        cfg,
        port_cfg,
        ports,
    };

    let summary = runner::run_all(&mut ctx, scenarios::ALL);
    println!();
    println!(
        "boot-qemu-x86: {} passed, {} failed, {} skipped; dma used {} KiB, {} KiB free",
        summary.passed,
        summary.failed,
        summary.skipped,
        ctx.dma.used() / 1024,
        ctx.dma.remaining() / 1024
    );
    uart::UART.flush();
    exit::exit(if summary.failed == 0 {
        exit::EXIT_PASS
    } else {
        exit::EXIT_FAIL
    })
}

#[panic_handler]
fn panic(info: &core::panic::PanicInfo<'_>) -> ! {
    println!();
    println!("PANIC: {info}");
    uart::UART.flush();
    exit::exit(exit::EXIT_FAIL)
}
