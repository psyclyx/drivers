/*
 * boot-qemu memory layout on `qemu-system-aarch64 -M virt,highmem=off`.
 *
 *   0x0900_0000  PL011 UART
 *   0x1000_0000  PCIe MMIO window (to 0x3eff_0000), bus address == CPU address
 *   0x3eff_0000  PCIe I/O window (unused)
 *   0x3f00_0000  PCIe ECAM, 16 MiB (buses 0..15)
 *   0x4000_0000  RAM; `-kernel` loads an ELF at its own addresses, so the image
 *                starts here.
 *
 * In RAM, in order: .text (boot code and vectors first), .rodata, .data,
 * .bss, a 256 KiB stack, then a 2 MiB-aligned 16 MiB region handed to the
 * DMA bump allocator. The DMA region is only symbols, not a section, so it
 * costs nothing in the ELF.
 */
ENTRY(_start)

SECTIONS
{
    . = 0x40000000;
    __image_start = .;

    .text : {
        KEEP(*(.text.boot))
        *(.text .text.*)
    }

    .rodata : ALIGN(16) {
        *(.rodata .rodata.*)
    }

    .data : ALIGN(16) {
        *(.data .data.*)
    }

    .bss (NOLOAD) : ALIGN(16) {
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

    __image_end = .;

    __dma_start = ALIGN(__image_end, 0x200000);
    __dma_end = __dma_start + 0x1000000;

    /DISCARD/ : {
        *(.eh_frame .eh_frame_hdr)
        *(.ARM.exidx .ARM.exidx.*)
        *(.comment)
        *(.note .note.*)
    }
}
