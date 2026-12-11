//! Reset entry point and exception vectors.
//!
//! QEMU's `-kernel` loader starts the primary core at the ELF entry point in
//! EL1 (no firmware, `virtualization=off`), MMU and caches off, with every
//! other core parked by PSCI. `_start` parks any core that nonetheless shows
//! up, enables FP/SIMD (the compiler uses NEON for `memcpy`), installs the
//! vector table, sets up the stack, zeroes `.bss` and calls into Rust.
//!
//! The vector table routes every exception to one handler that prints the
//! syndrome registers and exits QEMU with status 2, so a stray access faults
//! loudly instead of hanging the run.

use core::arch::global_asm;

use scenarios::println;

use crate::semihosting;

global_asm!(
    r#"
    .section .text.boot, "ax"
    .globl _start
    .type _start, %function
_start:
    // Only the primary core runs the harness; park everyone else.
    mrs     x0, mpidr_el1
    and     x0, x0, #0xffffff
    cbz     x0, 1f
0:  wfe
    b       0b
1:
    // Allow FP/SIMD at EL1 and EL0; the compiler emits NEON for memcpy/memset.
    mov     x0, #(3 << 20)
    msr     cpacr_el1, x0
    // Exception vectors, so a fault reports itself instead of hanging.
    adrp    x0, exc_vectors
    add     x0, x0, :lo12:exc_vectors
    msr     vbar_el1, x0
    isb
    // Stack grows down from the top of the .stack section.
    adrp    x0, __stack_top
    add     x0, x0, :lo12:__stack_top
    mov     sp, x0
    // Zero .bss (QEMU zero-fills NOLOAD segments, but a loader need not).
    adrp    x0, __bss_start
    add     x0, x0, :lo12:__bss_start
    adrp    x1, __bss_end
    add     x1, x1, :lo12:__bss_end
2:  cmp     x0, x1
    b.hs    3f
    str     xzr, [x0], #8
    b       2b
3:  bl      {rust_entry}
    // rust_entry never returns; if it somehow does, park.
4:  wfe
    b       4b
    .size _start, . - _start

    // 16 vectors, 128 bytes apart, 2 KiB aligned. Each records its index
    // and jumps to the common handler.
    .balign 2048
exc_vectors:
    .irp n, 0,1,2,3,4,5,6,7,8,9,10,11,12,13,14,15
    .balign 128
    mov     x0, #\n
    b       exc_common
    .endr

exc_common:
    mrs     x1, esr_el1
    mrs     x2, elr_el1
    mrs     x3, far_el1
    // Use a fresh stack in case the fault was a stack overflow; we never return.
    adrp    x4, __stack_top
    add     x4, x4, :lo12:__stack_top
    mov     sp, x4
    bl      {exception_entry}
5:  wfe
    b       5b
    "#,
    rust_entry = sym crate::rust_entry,
    exception_entry = sym exception_entry,
);

/// Called from the vector table with the exception's vector index and the
/// EL1 syndrome registers. Prints a diagnostic and exits QEMU.
extern "C" fn exception_entry(vector: u64, esr: u64, elr: u64, far: u64) -> ! {
    let kind = match vector {
        0..=3 => "current EL, SP0",
        4..=7 => "current EL, SPx",
        8..=11 => "lower EL, AArch64",
        _ => "lower EL, AArch32",
    };
    let class = match vector % 4 {
        0 => "synchronous",
        1 => "IRQ",
        2 => "FIQ",
        _ => "SError",
    };
    let ec = (esr >> 26) & 0x3f;
    let iss = esr & 0x1ff_ffff;
    println!();
    println!("EXCEPTION: {class} from {kind} (vector {vector})");
    println!(
        "  esr={esr:#010x} ec={ec:#04x} ({}) iss={iss:#x}",
        ec_name(ec)
    );
    println!("  elr={elr:#018x} far={far:#018x}");
    semihosting::exit(semihosting::EXIT_EXCEPTION)
}

/// Human name for the ESR_EL1.EC values a bare-metal harness is likely to hit.
fn ec_name(ec: u64) -> &'static str {
    match ec {
        0x00 => "unknown/undefined",
        0x07 => "FP/SIMD trapped (CPACR_EL1.FPEN)",
        0x0e => "illegal execution state",
        0x15 => "SVC",
        0x18 => "trapped system register",
        0x20 => "instruction abort, lower EL",
        0x21 => "instruction abort",
        0x22 => "PC alignment",
        0x24 => "data abort, lower EL",
        0x25 => "data abort",
        0x26 => "SP alignment",
        0x2c => "FP exception",
        0x2f => "SError",
        0x30 | 0x31 => "breakpoint",
        0x3c => "BRK",
        _ => "?",
    }
}
