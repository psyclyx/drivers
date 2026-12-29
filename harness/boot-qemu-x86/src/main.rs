//! # boot-qemu-x86
//!
//! A bare-metal x86_64 harness that runs the workspace's pure drivers
//! against QEMU's device models on the `q35` machine, with nothing
//! underneath but the caller-side traits from `hal-baremetal`. See
//! `README.md` for the memory map, the QEMU command line and the scenario
//! list.
//!
//! Control flow: Multiboot `_start` (boot.rs) → long mode → [`rust_entry`]
//! → IDT, console, TSC calibration → PCIEXBAR + PCI bring-up through
//! `halos-pci` → the scenarios of `harness/scenarios` → `isa-debug-exit`
//! with 0 if nothing failed. Everything but the CPU bring-up, the IDT and
//! the exit path lives in `harness/scenarios` (package `qemu-scenarios`).

#![no_std]
#![no_main]
mod boot;
mod exit;

use hal_baremetal::X86PortIo;
use halos::pure::drivers::hw::PortIo;

use scenarios::board::q35;
use scenarios::bus::{self, HostWindows, PortCfg, Range};
use scenarios::clock;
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
    UART.init();
    // SAFETY: `__stack_bottom..__stack_top` is the stack `_start` gave us;
    // nothing runs below this frame yet and no interrupt is enabled.
    let stack = unsafe { StackGuard::paint(sym_addr!(__stack_bottom), sym_addr!(__stack_top)) };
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
        scenarios::console::BASE
    );

    let port_cfg = PortCfg::new(ports);
    if let Some((before, after)) = bus::program_pciexbar(&port_cfg, q35::PCIE_ECAM_BASE) {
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
    // boot page tables, touched only through `halos-pci` and the scenarios'
    // `FunctionConfig`s (and read-only through `PortCfg` in one scenario).
    let cfg = unsafe { bus::ecam(q35::PCIE_ECAM_BASE as usize, q35::PCIE_ECAM_SIZE) };
    let hal = QemuHal::new();
    // SeaBIOS assigned everything already; we lay it out again from
    // scratch (`Config::reassign`), memory from our window and I/O from the
    // top quarter of the port space, where SeaBIOS puts it too, clear of
    // the ISA devices below 0x1000.
    let host = HostWindows {
        io: Some(Range::new(0xc000, 0xffff)),
        mem: Some(Range::new(q35::PCIE_MMIO_BASE, q35::PCIE_MMIO_END - 1)),
        ..HostWindows::default()
    };
    let pci = match bus::bring_up(&hal, cfg, host) {
        Ok((pci, out)) => {
            println!(
                "  ecam {:#x} (+{:#x})  pci mmio {:#x}..{:#x}  {} function(s), {} resource(s) assigned, {} failed",
                q35::PCIE_ECAM_BASE,
                q35::PCIE_ECAM_SIZE,
                q35::PCIE_MMIO_BASE,
                q35::PCIE_MMIO_END,
                pci.len(),
                out.assigned,
                out.failed
            );
            pci
        }
        Err(e) => panic!("pci bring-up: {e}"),
    };

    // SAFETY: `__dma_start..__dma_end` is RAM the linker script reserves
    // after the stacks, 2 MiB aligned, used by nothing else; bus == CPU
    // address on q35 without an IOMMU.
    let dma = unsafe { BumpDma::new(sym_addr!(__dma_start), sym_addr!(__dma_end)) };

    let mut ctx = Ctx {
        hal,
        pci,
        dma,
        stack: Some(stack),
        cfg,
        port_cfg,
        ports,
    };

    let summary = scenarios::run_all(&mut ctx, scenarios::ALL);
    println!();
    println!(
        "boot-qemu-x86: {} passed, {} failed, {} skipped; dma used {} KiB, {} KiB free",
        summary.passed,
        summary.failed,
        summary.skipped,
        ctx.dma.used() / 1024,
        ctx.dma.remaining() / 1024
    );
    UART.flush();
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
    UART.flush();
    exit::exit(exit::EXIT_FAIL)
}
