//! Multiboot entry, long-mode switch, and the exception stubs.
//!
//! QEMU's `-kernel` with a Multiboot image runs SeaBIOS first, then its
//! `multiboot.bin` option ROM loads the flat binary at `__image_start`
//! (the a.out kludge fields of the header, since the loader refuses ELF64)
//! and jumps to `_start` in 32-bit protected mode with paging off, flat
//! segments, interrupts disabled, `EAX = 0x2BADB002` and `EBX` pointing at
//! the Multiboot information structure (which we do not use).
//!
//! `_start` (`.code32`) zeroes `.bss`, builds an identity map of the first
//! 4 GiB with 2 MiB pages (everything from 2 GiB up uncached: the PCI MMIO
//! window, the ECAM, IOAPIC, HPET and LAPIC live there), enables PAE, long
//! mode and paging, loads our own GDT and far-jumps into 64-bit code, which
//! sets the stack and calls [`crate::rust_entry`].
//!
//! Thirty-two exception stubs record their vector (pushing a dummy error
//! code where the CPU pushes none) and funnel into one handler that prints
//! the frame and exits QEMU with status 2, so a stray access faults loudly
//! instead of hanging the run. The IDT itself is built at run time by
//! [`install_idt`] from the stub address table the assembly exports.
//!
//! References: Multiboot Specification 0.6.96 §3.1; Intel SDM vol. 3A
//! §10.8.5 "Initializing IA-32e Mode", §6.14 "Exception and Interrupt
//! Handling in 64-bit Mode".

use core::arch::{asm, global_asm};
use core::cell::UnsafeCell;

use scenarios::println;

use crate::exit;

/// `MULTIBOOT_HEADER_MAGIC`.
const MB_MAGIC: u32 = 0x1BAD_B002;
/// `MULTIBOOT_AOUT_KLUDGE | MULTIBOOT_MEMORY_INFO`.
const MB_FLAGS: u32 = 0x0001_0000 | 0x0000_0002;
/// Header checksum: magic + flags + checksum == 0 (mod 2^32).
const MB_CHECKSUM: u32 = 0u32.wrapping_sub(MB_MAGIC).wrapping_sub(MB_FLAGS);

/// GDT selectors (`gdt` below).
const SEL_CODE64: u16 = 0x18;
#[allow(dead_code)] // documents the layout; loaded by the asm below
const SEL_DATA: u16 = 0x20;

global_asm!(
    r#"
    // --- Multiboot 1 header, first thing in the image --------------------
    .section .multiboot, "a"
    .balign 4
mb_header:
    .long {mb_magic}
    .long {mb_flags}
    .long {mb_checksum}
    .long mb_header            // header_addr
    .long __image_start        // load_addr
    .long 0                    // load_end_addr: 0 = the whole file
    .long __bss_end_mb         // bss_end_addr
    .long _start               // entry_addr

    // --- 32-bit entry -------------------------------------------------------
    .section .text.boot, "ax"
    .globl _start
    .type _start, @function
    .code32
_start:
    cli
    cld
    // Not loaded by a Multiboot loader: nothing sensible to do but stop.
    cmpl $0x2BADB002, %eax
    jne 9f

    // Zero .bss (the page tables below live there).
    movl $__bss_start, %edi
    movl $__bss_end, %ecx
    subl %edi, %ecx
    shrl $2, %ecx
    xorl %eax, %eax
    rep stosl

    // PML4[0] -> PDPT; PDPT[0..4] -> PD[0..4]; PD entries: 2 MiB pages.
    movl $boot_pdpt, %eax
    orl $0x3, %eax
    movl %eax, boot_pml4
    movl $boot_pds, %eax
    orl $0x3, %eax
    movl $boot_pdpt, %edi
    movl $4, %ecx
1:  movl %eax, (%edi)
    addl $4096, %eax
    addl $8, %edi
    loop 1b
    // 2048 entries covering 0..4 GiB: present | write | PS; from 2 GiB up
    // also PWT | PCD so device memory is never cached.
    movl $boot_pds, %edi
    movl $0x83, %eax
    movl $2048, %ecx
2:  movl %eax, %edx
    cmpl $0x80000000, %eax
    jb 3f
    orl $0x18, %edx
3:  movl %edx, (%edi)
    movl $0, 4(%edi)
    addl $0x200000, %eax
    addl $8, %edi
    loop 2b

    // CR4.PAE, CR3, EFER.LME, CR0.PG|WP|PE.
    movl %cr4, %eax
    orl $0x20, %eax
    movl %eax, %cr4
    movl $boot_pml4, %eax
    movl %eax, %cr3
    movl $0xC0000080, %ecx
    rdmsr
    orl $0x100, %eax
    wrmsr
    lgdt gdt_desc
    movl %cr0, %eax
    orl $0x80010001, %eax
    movl %eax, %cr0
    ljmp ${sel_code64}, $long_mode

9:  hlt
    jmp 9b
    .size _start, . - _start

    .code64
long_mode:
    movw $0x20, %ax
    movw %ax, %ds
    movw %ax, %es
    movw %ax, %ss
    xorw %ax, %ax
    movw %ax, %fs
    movw %ax, %gs
    movq $__stack_top, %rsp
    call {rust_entry}
    // rust_entry never returns; if it somehow does, halt.
4:  hlt
    jmp 4b

    // --- GDT ----------------------------------------------------------------
    .section .rodata
    .balign 8
gdt:
    .quad 0x0000000000000000   // null
    .quad 0x00CF9A000000FFFF   // 0x08: 32-bit code, flat
    .quad 0x00CF92000000FFFF   // 0x10: 32-bit data, flat
    .quad 0x00AF9A000000FFFF   // 0x18: 64-bit code (L=1)
    .quad 0x00CF92000000FFFF   // 0x20: data
gdt_end:
gdt_desc:
    .word gdt_end - gdt - 1
    .quad gdt

    // --- Exception stubs ----------------------------------------------------
    // Vectors without a CPU-pushed error code push a dummy so the frame is
    // uniform: [rsp] vector, [rsp+8] error, [rsp+16] rip, [rsp+24] cs,
    // [rsp+32] rflags.
    .section .text
    .irp n, 0,1,2,3,4,5,6,7,9,15,16,18,19,20,22,23,24,25,26,27,28,31
    .balign 8
exc_stub_\n:
    pushq $0
    pushq $\n
    jmp exc_common
    .endr
    .irp n, 8,10,11,12,13,14,17,21,29,30
    .balign 8
exc_stub_\n:
    pushq $\n
    jmp exc_common
    .endr

exc_common:
    movq 0(%rsp), %rdi
    movq 8(%rsp), %rsi
    movq 16(%rsp), %rdx
    movq 24(%rsp), %rcx
    movq 32(%rsp), %r8
    movq %cr2, %r9
    // Fresh stack in case the fault was a stack overflow; we never return.
    movq $__exstack_top, %rsp
    call {exception_entry}
5:  hlt
    jmp 5b

    .section .rodata
    .balign 8
    .globl exc_stubs
exc_stubs:
    .irp n, 0,1,2,3,4,5,6,7,8,9,10,11,12,13,14,15,16,17,18,19,20,21,22,23,24,25,26,27,28,29,30,31
    .quad exc_stub_\n
    .endr

    // --- Page tables (zeroed and filled by _start) ------------------------
    .section .bss
    .balign 4096
boot_pml4:
    .skip 4096
boot_pdpt:
    .skip 4096
boot_pds:
    .skip 4096 * 4
    "#,
    mb_magic = const MB_MAGIC,
    mb_flags = const MB_FLAGS,
    mb_checksum = const MB_CHECKSUM,
    sel_code64 = const SEL_CODE64,
    rust_entry = sym crate::rust_entry,
    exception_entry = sym exception_entry,
    options(att_syntax),
);

unsafe extern "C" {
    /// Addresses of the 32 exception stubs, in vector order.
    static exc_stubs: [u64; 32];
}

/// One 64-bit IDT gate (SDM vol. 3A §6.14.1).
#[derive(Clone, Copy)]
#[repr(C)]
struct Gate {
    offset_lo: u16,
    selector: u16,
    ist: u8,
    type_attr: u8,
    offset_mid: u16,
    offset_hi: u32,
    reserved: u32,
}

impl Gate {
    const EMPTY: Self = Self {
        offset_lo: 0,
        selector: 0,
        ist: 0,
        type_attr: 0,
        offset_mid: 0,
        offset_hi: 0,
        reserved: 0,
    };

    /// A present, DPL 0, 64-bit interrupt gate to `handler` in the kernel
    /// code segment.
    const fn interrupt(handler: u64) -> Self {
        Self {
            offset_lo: handler as u16,
            selector: SEL_CODE64,
            ist: 0,
            type_attr: 0x8E,
            offset_mid: (handler >> 16) as u16,
            offset_hi: (handler >> 32) as u32,
            reserved: 0,
        }
    }
}

#[repr(C, align(16))]
struct Idt([Gate; 32]);

struct IdtCell(UnsafeCell<Idt>);

// SAFETY: written once by `install_idt` on the single running CPU before any
// exception can be taken through it, then only read by the CPU.
unsafe impl Sync for IdtCell {}

static IDT: IdtCell = IdtCell(UnsafeCell::new(Idt([Gate::EMPTY; 32])));

#[repr(C, packed)]
struct IdtPointer {
    limit: u16,
    base: u64,
}

/// Point every exception vector at its stub and load the IDT.
pub fn install_idt() {
    // SAFETY: single CPU, called once from `rust_entry` before anything can
    // fault through the table; `exc_stubs` is a static table the assembly
    // above defines with exactly 32 entries.
    let idt = unsafe { &mut *IDT.0.get() };
    // SAFETY: `exc_stubs` is an immutable table the assembly above defines
    // with exactly 32 entries.
    let stubs = unsafe { exc_stubs };
    for (gate, stub) in idt.0.iter_mut().zip(stubs.iter()) {
        *gate = Gate::interrupt(*stub);
    }
    let ptr = IdtPointer {
        limit: (size_of::<Idt>() - 1) as u16,
        base: core::ptr::from_ref(idt) as u64,
    };
    // SAFETY: `ptr` describes a valid, static IDT; `lidt` only loads IDTR.
    unsafe {
        asm!("lidt [{}]", in(reg) &raw const ptr, options(nostack, readonly, preserves_flags));
    }
}

/// Called from `exc_common` with the exception frame unpacked into
/// arguments. Prints a diagnostic and exits QEMU.
extern "C" fn exception_entry(
    vector: u64,
    error: u64,
    rip: u64,
    cs: u64,
    rflags: u64,
    cr2: u64,
) -> ! {
    println!();
    println!(
        "EXCEPTION: vector {vector} ({}) error {error:#x}",
        vector_name(vector)
    );
    println!("  rip={rip:#018x} cs={cs:#x} rflags={rflags:#x} cr2={cr2:#018x}");
    if vector == 14 {
        println!(
            "  page fault: {} {} {}{}",
            if error & 1 != 0 {
                "protection violation"
            } else {
                "not present"
            },
            if error & 2 != 0 { "write" } else { "read" },
            if error & 4 != 0 { "user" } else { "supervisor" },
            if error & 16 != 0 {
                " instruction fetch"
            } else {
                ""
            }
        );
    }
    exit::exit(exit::EXIT_EXCEPTION)
}

/// Names from SDM vol. 3A table 6-1.
fn vector_name(v: u64) -> &'static str {
    match v {
        0 => "#DE divide error",
        1 => "#DB debug",
        2 => "NMI",
        3 => "#BP breakpoint",
        4 => "#OF overflow",
        5 => "#BR bound range",
        6 => "#UD invalid opcode",
        7 => "#NM device not available",
        8 => "#DF double fault",
        10 => "#TS invalid TSS",
        11 => "#NP segment not present",
        12 => "#SS stack fault",
        13 => "#GP general protection",
        14 => "#PF page fault",
        16 => "#MF x87 FP",
        17 => "#AC alignment check",
        18 => "#MC machine check",
        19 => "#XM SIMD FP",
        20 => "#VE virtualization",
        21 => "#CP control protection",
        _ => "reserved",
    }
}
