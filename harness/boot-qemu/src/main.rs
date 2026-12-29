//! # boot-qemu
//!
//! A bare-metal aarch64 harness that runs the workspace's pure drivers
//! against QEMU's device models, with nothing underneath but the caller-side
//! traits from `hal-baremetal`. See `README.md` for the memory map, the QEMU
//! command line and the scenario list.
//!
//! Control flow: `_start` (boot.rs) → [`rust_entry`] → PCI bring-up through
//! `halos-pci` → the scenarios of `harness/scenarios` → semihosting exit with
//! 0 if nothing failed. Everything but the CPU bring-up, the MMU and the
//! exit path lives in `harness/scenarios` (package `qemu-scenarios`).

#![no_std]
#![no_main]

mod boot;
mod mmu;
mod semihosting;

use core::arch::asm;

use scenarios::board::virt;
use scenarios::bus::{self, HostWindows, Range};
use scenarios::console::UART;
use scenarios::dma::BumpDma;
use scenarios::hal::QemuHal;
use scenarios::stack::StackGuard;
use scenarios::{Ctx, println};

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
    UART.init();
    // SAFETY: `__stack_bottom..__stack_top` is the stack `_start` gave us;
    // nothing runs below this frame yet and no interrupt is enabled.
    let stack = unsafe { StackGuard::paint(sym_addr!(__stack_bottom), sym_addr!(__stack_top)) };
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
        scenarios::console::BASE
    );

    // SAFETY: the ECAM window of the `virt` machine's host bridge, device
    // memory with the MMU off, touched only through `halos-pci` and the
    // scenarios' `FunctionConfig`s (one function at a time).
    let cfg = unsafe { bus::ecam(virt::PCIE_ECAM_BASE, virt::PCIE_ECAM_SIZE) };
    let hal = QemuHal::new();
    // The 32-bit window only; no I/O window (nothing here uses port I/O).
    let host = HostWindows {
        mem: Some(Range::new(virt::PCIE_MMIO_BASE, virt::PCIE_MMIO_END - 1)),
        ..HostWindows::default()
    };
    let pci = match bus::bring_up(&hal, cfg, host) {
        Ok((pci, out)) => {
            println!(
                "  pci: {} function(s), {} resource(s) assigned, {} failed",
                pci.len(),
                out.assigned,
                out.failed
            );
            pci
        }
        Err(e) => panic!("pci bring-up: {e}"),
    };

    // SAFETY: `__dma_start..__dma_end` is RAM the linker script reserves
    // after the stack, 2 MiB aligned, used by nothing else; bus == CPU
    // address on `virt`.
    let dma = unsafe { BumpDma::new(sym_addr!(__dma_start), sym_addr!(__dma_end)) };

    let mut ctx = Ctx {
        hal,
        pci,
        dma,
        stack: Some(stack),
        cfg,
    };

    let summary = scenarios::run_all(&mut ctx, scenarios::ALL);
    println!();
    println!(
        "boot-qemu: {} passed, {} failed, {} skipped; dma used {} KiB, {} KiB free",
        summary.passed,
        summary.failed,
        summary.skipped,
        ctx.dma.used() / 1024,
        ctx.dma.remaining() / 1024
    );
    UART.flush();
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
    UART.flush();
    semihosting::exit(semihosting::EXIT_FAIL)
}
