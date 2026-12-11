/*
 * boot-qemu-x86 memory layout on `qemu-system-x86_64 -M q35`.
 *
 *   0x0000_0000  RAM (512 MiB). Real-mode IVT/BDA, SeaBIOS data below 1 MiB.
 *   0x0010_0000  The image: Multiboot header first, then .text, .rodata,
 *                .data, .bss, a 256 KiB stack, a 16 KiB exception stack, then
 *                a 2 MiB-aligned 16 MiB region handed to the DMA bump allocator.
 *   0x8000_0000  PCI MMIO window (to 0xB000_0000), bus address == CPU address
 *   0xB000_0000  PCIe ECAM (PCIEXBAR), 256 MiB = buses 0..255
 *   0xFEC0_0000  IOAPIC          0xFED0_0000  HPET          0xFEE0_0000  LAPIC
 *
 * QEMU's Multiboot loader refuses ELF64, so the run script flattens the ELF
 * with `objcopy -O binary` and the a.out kludge fields of the header tell
 * the loader where the flat file goes (`__image_start`), where the loaded
 * part ends (`__load_end`) and how far to zero (`__bss_end_mb`, which covers
 * the stacks and the DMA region so nothing else lands in our memory).
 * NOLOAD sections cost nothing in the ELF or the flat file.
 */
ENTRY(_start)

SECTIONS
{
    . = 0x100000;
    __image_start = .;

    .multiboot : {
        KEEP(*(.multiboot))
    }

    .text : {
        KEEP(*(.text.boot))
        *(.text .text.*)
    }

    .rodata : ALIGN(16) {
        *(.rodata .rodata.*)
    }

    .data : ALIGN(16) {
        *(.data .data.*)
        *(.got .got.*)
    }

    . = ALIGN(16);
    __load_end = .;

    .bss (NOLOAD) : ALIGN(4096) {
        __bss_start = .;
        *(.bss .bss.*)
        *(COMMON)
        . = ALIGN(16);
        __bss_end = .;
    }

    .stack (NOLOAD) : ALIGN(4096) {
        __stack_bottom = .;
        . += 0x40000;
        __stack_top = .;
    }

    /* A fresh stack for the exception handler, in case the fault was a
       stack overflow. */
    .exstack (NOLOAD) : ALIGN(4096) {
        __exstack_bottom = .;
        . += 0x4000;
        __exstack_top = .;
    }

    __image_end = .;

    __dma_start = ALIGN(__image_end, 0x200000);
    __dma_end = __dma_start + 0x1000000;
    /* What the Multiboot loader zeroes: everything up to the end of the DMA
       region, so the loader's own info structures land beyond it. */
    __bss_end_mb = __dma_end;

    /DISCARD/ : {
        *(.eh_frame .eh_frame_hdr)
        *(.comment)
        *(.note .note.*)
        *(.rela .rela.*)
        *(.dynamic .dynsym .dynstr .hash .gnu.hash)
    }
}
