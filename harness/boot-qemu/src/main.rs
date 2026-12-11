//! # boot-qemu
//!
//! A bare-metal aarch64 harness that runs the workspace's pure drivers
//! against QEMU's device models, with nothing underneath but the caller-side
//! traits from `hal-baremetal`. See `README.md` for the memory map, the QEMU
//! command line and the scenario list.
//!
//! Control flow: `_start` (boot.rs) → [`rust_entry`] → PCI enumeration →
//! scenarios → semihosting exit with 0 if nothing failed.

#![no_std]
#![no_main]

// Cohesion pass 4: this crate still calls the pre-label `hw::wait_*` shims.
// Phase 3 moves it to `hw::wait::{until, field, bit}` and drops this allow.
#![allow(deprecated)]
mod boot;
mod clock;
mod ctx;
mod dma;
mod hal;
mod mmu;
mod pci;
mod runner;
mod scenarios;
mod semihosting;
mod uart;

use core::arch::asm;

use ctx::Ctx;
use dma::BumpDma;
use hal::QemuHal;
use pci::{Ecam, WindowAlloc};

/// `-M virt,highmem=off` memory map (QEMU `hw/arm/virt.c`, `base_memmap`).
mod virt {
    /// PCIe ECAM (`VIRT_PCIE_ECAM`): 16 MiB, buses 0..16.
    pub const PCIE_ECAM_BASE: usize = 0x3f00_0000;
    /// Size of the ECAM region.
    pub const PCIE_ECAM_SIZE: usize = 0x0100_0000;
    /// Start of the 32-bit PCIe MMIO window (`VIRT_PCIE_MMIO`).
    pub const PCIE_MMIO_BASE: u64 = 0x1000_0000;
    /// End (exclusive) of the PCIe MMIO window.
    pub const PCIE_MMIO_END: u64 = 0x3eff_0000;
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

fn current_el() -> u64 {
    let el: u64;
    // SAFETY: reading CurrentEL has no side effects.
    unsafe { asm!("mrs {}, CurrentEL", out(reg) el, options(nomem, nostack, preserves_flags)) };
    (el >> 2) & 0b11
}

/// Called once from `_start` with the stack set and `.bss` cleared.
pub extern "C" fn rust_entry() -> ! {
    uart::UART.init();
    #[cfg(feature = "mmu")]
    mmu::enable(sym_addr!(__dma_start), sym_addr!(__dma_end));
    println!();
    println!(
        "boot-qemu: pure drivers on QEMU virt (aarch64, EL{}, MMU {})",
        current_el(),
        if mmu::is_enabled() { "on" } else { "off" }
    );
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
        "  ecam {:#x} (+{:#x})  pcie mmio {:#x}..{:#x}  uart {:#x}",
        virt::PCIE_ECAM_BASE,
        virt::PCIE_ECAM_SIZE,
        virt::PCIE_MMIO_BASE,
        virt::PCIE_MMIO_END,
        uart::BASE
    );

    // SAFETY: the ECAM window of the `virt` machine's host bridge, device
    // memory with the MMU off, touched only through this value.
    let cfg = unsafe { Ecam::new(virt::PCIE_ECAM_BASE as *mut u8, virt::PCIE_ECAM_SIZE) };
    let mut window = WindowAlloc::new(virt::PCIE_MMIO_BASE, virt::PCIE_MMIO_END);
    let pci = pci::enumerate(&cfg, &mut window, (cfg.buses() - 1) as u8);
    println!(
        "  pci: {} function(s), mmio window used up to {:#x}",
        pci.len(),
        window.cursor()
    );

    // SAFETY: `__dma_start..__dma_end` is RAM the linker script reserves
    // after the stack, 2 MiB aligned, used by nothing else; bus == CPU
    // address on `virt`.
    let dma = unsafe { BumpDma::new(sym_addr!(__dma_start), sym_addr!(__dma_end)) };

    let mut ctx = Ctx {
        hal: QemuHal::new(),
        pci,
        dma,
        cfg,
    };

    let summary = runner::run_all(&mut ctx, scenarios::ALL);
    println!();
    println!(
        "boot-qemu: {} passed, {} failed, {} skipped; dma used {} KiB, {} KiB free",
        summary.passed,
        summary.failed,
        summary.skipped,
        ctx.dma.used() / 1024,
        ctx.dma.remaining() / 1024
    );
    uart::UART.flush();
    semihosting::exit(if summary.failed == 0 {
        semihosting::EXIT_PASS
    } else {
        semihosting::EXIT_FAIL
    })
}

#[panic_handler]
fn panic(info: &core::panic::PanicInfo<'_>) -> ! {
    println!();
    println!("PANIC: {info}");
    uart::UART.flush();
    semihosting::exit(semihosting::EXIT_FAIL)
}
