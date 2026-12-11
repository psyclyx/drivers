//! The SPI NOR command set (`include/linux/mtd/spi-nor.h`), the status
//! register bits every JEDEC part shares, and the 3-byte → 4-byte address
//! opcode conversions of `drivers/mtd/spi-nor/core.c`.

use hw::bitfield;

/// Write disable.
pub const SPINOR_OP_WRDI: u8 = 0x04;
/// Write enable.
pub const SPINOR_OP_WREN: u8 = 0x06;
/// Read status register 1.
pub const SPINOR_OP_RDSR: u8 = 0x05;
/// Write status register 1.
pub const SPINOR_OP_WRSR: u8 = 0x01;
/// Read status register 2.
pub const SPINOR_OP_RDSR2: u8 = 0x3f;
/// Write status register 2.
pub const SPINOR_OP_WRSR2: u8 = 0x3e;
/// Write status register 2 (alternative, JESD216F QER 110b).
pub const SPINOR_OP_WRSR2_ALT: u8 = 0x31;
/// Read data bytes (low frequency).
pub const SPINOR_OP_READ: u8 = 0x03;
/// Read data bytes (high frequency).
pub const SPINOR_OP_READ_FAST: u8 = 0x0b;
/// Read data bytes (Dual Output SPI).
pub const SPINOR_OP_READ_1_1_2: u8 = 0x3b;
/// Read data bytes (Dual I/O SPI).
pub const SPINOR_OP_READ_1_2_2: u8 = 0xbb;
/// Read data bytes (Quad Output SPI).
pub const SPINOR_OP_READ_1_1_4: u8 = 0x6b;
/// Read data bytes (Quad I/O SPI).
pub const SPINOR_OP_READ_1_4_4: u8 = 0xeb;
/// Read data bytes (Octal Output SPI).
pub const SPINOR_OP_READ_1_1_8: u8 = 0x8b;
/// Read data bytes (Octal I/O SPI).
pub const SPINOR_OP_READ_1_8_8: u8 = 0xcb;
/// Page program (up to 256 bytes).
pub const SPINOR_OP_PP: u8 = 0x02;
/// Quad page program (1-1-4).
pub const SPINOR_OP_PP_1_1_4: u8 = 0x32;
/// Quad page program (1-4-4).
pub const SPINOR_OP_PP_1_4_4: u8 = 0x38;
/// Octal page program (1-1-8).
pub const SPINOR_OP_PP_1_1_8: u8 = 0x82;
/// Octal page program (1-8-8).
pub const SPINOR_OP_PP_1_8_8: u8 = 0xc2;
/// Erase 4 KiB block.
pub const SPINOR_OP_BE_4K: u8 = 0x20;
/// Erase 4 KiB block on PMC chips.
pub const SPINOR_OP_BE_4K_PMC: u8 = 0xd7;
/// Erase 32 KiB block.
pub const SPINOR_OP_BE_32K: u8 = 0x52;
/// Erase the whole chip.
pub const SPINOR_OP_CHIP_ERASE: u8 = 0xc7;
/// Sector erase (usually 64 KiB).
pub const SPINOR_OP_SE: u8 = 0xd8;
/// Read JEDEC ID.
pub const SPINOR_OP_RDID: u8 = 0x9f;
/// Read SFDP.
pub const SPINOR_OP_RDSFDP: u8 = 0x5a;
/// Read configuration register (status register 2 on most parts).
pub const SPINOR_OP_RDCR: u8 = 0x35;
/// Software reset enable.
pub const SPINOR_OP_SRSTEN: u8 = 0x66;
/// Software reset.
pub const SPINOR_OP_SRST: u8 = 0x99;
/// Global block unlock.
pub const SPINOR_OP_GBULK: u8 = 0x98;

/// Read data bytes, 4-byte address (low frequency).
pub const SPINOR_OP_READ_4B: u8 = 0x13;
/// Read data bytes, 4-byte address (high frequency).
pub const SPINOR_OP_READ_FAST_4B: u8 = 0x0c;
/// Dual Output read, 4-byte address.
pub const SPINOR_OP_READ_1_1_2_4B: u8 = 0x3c;
/// Dual I/O read, 4-byte address.
pub const SPINOR_OP_READ_1_2_2_4B: u8 = 0xbc;
/// Quad Output read, 4-byte address.
pub const SPINOR_OP_READ_1_1_4_4B: u8 = 0x6c;
/// Quad I/O read, 4-byte address.
pub const SPINOR_OP_READ_1_4_4_4B: u8 = 0xec;
/// Octal Output read, 4-byte address.
pub const SPINOR_OP_READ_1_1_8_4B: u8 = 0x7c;
/// Octal I/O read, 4-byte address.
pub const SPINOR_OP_READ_1_8_8_4B: u8 = 0xcc;
/// Page program, 4-byte address.
pub const SPINOR_OP_PP_4B: u8 = 0x12;
/// Quad page program (1-1-4), 4-byte address.
pub const SPINOR_OP_PP_1_1_4_4B: u8 = 0x34;
/// Quad page program (1-4-4), 4-byte address.
pub const SPINOR_OP_PP_1_4_4_4B: u8 = 0x3e;
/// Octal page program (1-1-8), 4-byte address.
pub const SPINOR_OP_PP_1_1_8_4B: u8 = 0x84;
/// Octal page program (1-8-8), 4-byte address.
pub const SPINOR_OP_PP_1_8_8_4B: u8 = 0x8e;
/// Erase 4 KiB block, 4-byte address.
pub const SPINOR_OP_BE_4K_4B: u8 = 0x21;
/// Erase 32 KiB block, 4-byte address.
pub const SPINOR_OP_BE_32K_4B: u8 = 0x5c;
/// Sector erase, 4-byte address.
pub const SPINOR_OP_SE_4B: u8 = 0xdc;

/// Double transfer rate read (1-1-1).
pub const SPINOR_OP_READ_1_1_1_DTR: u8 = 0x0d;
/// Double transfer rate read (1-2-2).
pub const SPINOR_OP_READ_1_2_2_DTR: u8 = 0xbd;
/// Double transfer rate read (1-4-4).
pub const SPINOR_OP_READ_1_4_4_DTR: u8 = 0xed;
/// Double transfer rate read (1-1-1), 4-byte address.
pub const SPINOR_OP_READ_1_1_1_DTR_4B: u8 = 0x0e;
/// Double transfer rate read (1-2-2), 4-byte address.
pub const SPINOR_OP_READ_1_2_2_DTR_4B: u8 = 0xbe;
/// Double transfer rate read (1-4-4), 4-byte address.
pub const SPINOR_OP_READ_1_4_4_DTR_4B: u8 = 0xee;

/// Enter 4-byte address mode.
pub const SPINOR_OP_EN4B: u8 = 0xb7;
/// Exit 4-byte address mode.
pub const SPINOR_OP_EX4B: u8 = 0xe9;
/// Bank register write (Spansion).
pub const SPINOR_OP_BRWR: u8 = 0x17;

/// `SR_WIP`: write in progress.
pub const SR_WIP: u8 = 1 << 0;
/// `SR_WEL`: write enable latch.
pub const SR_WEL: u8 = 1 << 1;
/// `SR_BP0`: block protect 0.
pub const SR_BP0: u8 = 1 << 2;
/// `SR_BP1`: block protect 1.
pub const SR_BP1: u8 = 1 << 3;
/// `SR_BP2`: block protect 2.
pub const SR_BP2: u8 = 1 << 4;
/// `SR_SRWD`: status register write protect.
pub const SR_SRWD: u8 = 1 << 7;

bitfield! {
    /// Status register 1, as every JEDEC part lays out its common bits
    /// (`SR_*` in `spi-nor.h`; bits 5 and 6 are vendor-specific).
    pub struct Sr(u8) {
        /// `SR_WIP`: a program, erase or status write is in progress.
        WIP: [0],
        /// `SR_WEL`: the write enable latch (set by WREN, cleared on completion).
        WEL: [1],
        /// `SR_BP0..SR_BP2`: block protect.
        BP: [2..5],
        /// `SR_SRWD`: status register write disable.
        SRWD: [7],
    }
}

/// Map an opcode through a `(3-byte, 4-byte)` table, keeping it when it
/// has no entry (`spi_nor_convert_opcode`).
#[inline]
const fn convert(opcode: u8, table: &[(u8, u8)]) -> u8 {
    let mut i = 0;
    while i < table.len() {
        if table[i].0 == opcode {
            return table[i].1;
        }
        i += 1;
    }
    opcode
}

/// `spi_nor_3to4_read`.
pub const READ_3TO4: &[(u8, u8)] = &[
    (SPINOR_OP_READ, SPINOR_OP_READ_4B),
    (SPINOR_OP_READ_FAST, SPINOR_OP_READ_FAST_4B),
    (SPINOR_OP_READ_1_1_2, SPINOR_OP_READ_1_1_2_4B),
    (SPINOR_OP_READ_1_2_2, SPINOR_OP_READ_1_2_2_4B),
    (SPINOR_OP_READ_1_1_4, SPINOR_OP_READ_1_1_4_4B),
    (SPINOR_OP_READ_1_4_4, SPINOR_OP_READ_1_4_4_4B),
    (SPINOR_OP_READ_1_1_8, SPINOR_OP_READ_1_1_8_4B),
    (SPINOR_OP_READ_1_8_8, SPINOR_OP_READ_1_8_8_4B),
    (SPINOR_OP_READ_1_1_1_DTR, SPINOR_OP_READ_1_1_1_DTR_4B),
    (SPINOR_OP_READ_1_2_2_DTR, SPINOR_OP_READ_1_2_2_DTR_4B),
    (SPINOR_OP_READ_1_4_4_DTR, SPINOR_OP_READ_1_4_4_DTR_4B),
];

/// `spi_nor_3to4_program`.
pub const PROGRAM_3TO4: &[(u8, u8)] = &[
    (SPINOR_OP_PP, SPINOR_OP_PP_4B),
    (SPINOR_OP_PP_1_1_4, SPINOR_OP_PP_1_1_4_4B),
    (SPINOR_OP_PP_1_4_4, SPINOR_OP_PP_1_4_4_4B),
    (SPINOR_OP_PP_1_1_8, SPINOR_OP_PP_1_1_8_4B),
    (SPINOR_OP_PP_1_8_8, SPINOR_OP_PP_1_8_8_4B),
];

/// `spi_nor_3to4_erase`.
pub const ERASE_3TO4: &[(u8, u8)] = &[
    (SPINOR_OP_BE_4K, SPINOR_OP_BE_4K_4B),
    (SPINOR_OP_BE_32K, SPINOR_OP_BE_32K_4B),
    (SPINOR_OP_SE, SPINOR_OP_SE_4B),
];

/// `spi_nor_convert_3to4_read`: the 4-byte-address form of a read opcode
/// (unchanged when there is none).
#[must_use]
pub const fn read_3to4(opcode: u8) -> u8 {
    convert(opcode, READ_3TO4)
}

/// `spi_nor_convert_3to4_program`.
#[must_use]
pub const fn program_3to4(opcode: u8) -> u8 {
    convert(opcode, PROGRAM_3TO4)
}

/// `spi_nor_convert_3to4_erase`.
#[must_use]
pub const fn erase_3to4(opcode: u8) -> u8 {
    convert(opcode, ERASE_3TO4)
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn conversions() {
        assert_eq!(read_3to4(SPINOR_OP_READ_1_4_4), SPINOR_OP_READ_1_4_4_4B);
        assert_eq!(program_3to4(SPINOR_OP_PP), SPINOR_OP_PP_4B);
        assert_eq!(erase_3to4(SPINOR_OP_SE), SPINOR_OP_SE_4B);
        assert_eq!(erase_3to4(SPINOR_OP_CHIP_ERASE), SPINOR_OP_CHIP_ERASE);
        let sr = Sr(SR_WIP | SR_BP1 | SR_SRWD);
        assert!(sr.is_set(Sr::WIP) && !sr.is_set(Sr::WEL));
        assert_eq!(sr.get(Sr::BP), 2);
    }

    /// Each table is a partial injection whose images are not inputs, so
    /// converting twice is converting once.
    #[test]
    fn tables_are_idempotent_injections() {
        for t in [READ_3TO4, PROGRAM_3TO4, ERASE_3TO4] {
            for (i, (a, b)) in t.iter().enumerate() {
                assert!(t[i + 1..].iter().all(|(c, d)| c != a && d != b));
                assert!(t.iter().all(|(c, _)| c != b));
            }
        }
        for op in 0..=u8::MAX {
            assert_eq!(read_3to4(read_3to4(op)), read_3to4(op));
            assert_eq!(erase_3to4(erase_3to4(op)), erase_3to4(op));
            assert_eq!(program_3to4(program_3to4(op)), program_3to4(op));
        }
    }
}
