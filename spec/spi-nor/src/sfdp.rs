//! JEDEC JESD216 Serial Flash Discoverable Parameters
//! (`drivers/mtd/spi-nor/sfdp.{c,h}`): the SFDP header and parameter
//! headers, the Basic Flash Parameter Table (BFPT) decoded into
//! [`Params`], the 4-byte Address Instruction Table (4BAIT) applied to
//! them, and the choice of the BFPT revision to parse.
//!
//! Reading the bytes is the caller's (a controller's RDSFDP command):
//! [`Header::decode`] takes the first 16 bytes, [`ParamHeader::decode`]
//! each following 8, [`parse_bfpt`] the table the chosen header points at.
//! The Sector Map table is [`crate::smpt`].

use core::fmt;

use crate::erase::{ERASE_TYPE_MAX, EraseMap, EraseType};
use crate::opcode::{
    SPINOR_OP_PP, SPINOR_OP_PP_1_1_4_4B, SPINOR_OP_PP_1_1_8_4B, SPINOR_OP_PP_1_4_4_4B,
    SPINOR_OP_PP_1_8_8_4B, SPINOR_OP_PP_4B, SPINOR_OP_RDCR, SPINOR_OP_RDSR, SPINOR_OP_RDSR2,
    SPINOR_OP_READ, SPINOR_OP_READ_FAST, SPINOR_OP_WRSR, SPINOR_OP_WRSR2, SPINOR_OP_WRSR2_ALT,
    read_3to4,
};
use crate::proto::{Hwcaps, PP_MAX, PpCmd, Proto, READ_MAX, ReadCmd};

/// `SFDP_SIGNATURE`: "SFDP" read as a little-endian dword.
pub const SFDP_SIGNATURE: u32 = 0x5044_4653;
/// `SFDP_JESD216_MAJOR`.
pub const SFDP_JESD216_MAJOR: u8 = 1;
/// `SFDP_JESD216_MINOR`.
pub const SFDP_JESD216_MINOR: u8 = 0;
/// `SFDP_JESD216A_MINOR`.
pub const SFDP_JESD216A_MINOR: u8 = 5;
/// `SFDP_JESD216B_MINOR`.
pub const SFDP_JESD216B_MINOR: u8 = 6;
/// `SFDP_JESD216F_MINOR`.
pub const SFDP_JESD216F_MINOR: u8 = 10;

/// `SFDP_BFPT_ID`: Basic Flash Parameter Table.
pub const SFDP_BFPT_ID: u16 = 0xff00;
/// `SFDP_SECTOR_MAP_ID`: Sector Map Parameter Table.
pub const SFDP_SECTOR_MAP_ID: u16 = 0xff81;
/// `SFDP_4BAIT_ID`: 4-byte Address Instruction Table.
pub const SFDP_4BAIT_ID: u16 = 0xff84;
/// `SFDP_PROFILE1_ID`: xSPI Profile 1.0.
pub const SFDP_PROFILE1_ID: u16 = 0xff05;
/// `SFDP_SCCR_MAP_ID`: Status, Control and Configuration Register Map.
pub const SFDP_SCCR_MAP_ID: u16 = 0xff87;
/// `SFDP_SCCR_MAP_MC_ID`: the same for multi-chip devices.
pub const SFDP_SCCR_MAP_MC_ID: u16 = 0xff88;

/// `BFPT_DWORD_MAX`: JESD216 rev D's 20 DWORDs.
pub const BFPT_DWORD_MAX: usize = 20;
/// `BFPT_DWORD_MAX_JESD216`: the first revision's 9.
pub const BFPT_DWORD_MAX_JESD216: u8 = 9;
/// `BFPT_DWORD_MAX_JESD216B`: rev B's 16.
pub const BFPT_DWORD_MAX_JESD216B: u8 = 16;
/// `SFDP_4BAIT_DWORD_MAX`.
pub const SFDP_4BAIT_DWORD_MAX: u8 = 2;
/// `SFDP_MAX_SIZE`: Linux reads at most this much SFDP.
pub const SFDP_MAX_SIZE: usize = 16 * 1024;
/// Bytes of the SFDP header including the first (BFPT) parameter header.
pub const HEADER_LEN: usize = 16;
/// Bytes of one parameter header.
pub const PARAM_HEADER_LEN: usize = 8;

/// Why SFDP could not be used.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum SfdpError {
    /// The first dword is not `SFDP_SIGNATURE`.
    Signature(u32),
    /// A major revision other than JESD216's.
    Major(u8),
    /// The first parameter header is not a JESD216 BFPT.
    NotBfpt {
        /// Its id.
        id: u16,
        /// Its major revision.
        major: u8,
    },
    /// A table shorter than its revision requires (`length` dwords).
    TooShort {
        /// The table's id.
        id: u16,
        /// Its length in dwords.
        length: u8,
    },
    /// A density of 2^n bits with `n > 63`: a corrupt BFPT.
    Density(u32),
    /// 8D-8D-8D with 16-bit opcodes, which Linux does not support.
    Opcodes16Bit,
    /// A Sector Map whose detection selects no map, or whose map allows no
    /// erase type.
    SectorMap,
}

impl fmt::Display for SfdpError {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        match self {
            Self::Signature(s) => write!(f, "bad SFDP signature {s:#010x}"),
            Self::Major(m) => write!(f, "SFDP major revision {m}"),
            Self::NotBfpt { id, major } => {
                write!(f, "first parameter header {id:#06x} v{major} is not a BFPT")
            }
            Self::TooShort { id, length } => {
                write!(f, "parameter table {id:#06x} too short ({length} dwords)")
            }
            Self::Density(d) => write!(f, "flash density {d:#010x} out of range"),
            Self::Opcodes16Bit => f.write_str("16-bit opcodes not supported"),
            Self::SectorMap => f.write_str("sector map selects no usable map"),
        }
    }
}

/// `struct sfdp_parameter_header`.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct ParamHeader {
    /// `id_msb << 8 | id_lsb` (`SFDP_PARAM_HEADER_ID`).
    pub id: u16,
    /// Minor revision.
    pub minor: u8,
    /// Major revision.
    pub major: u8,
    /// Length in dwords.
    pub length: u8,
    /// Byte address of the table (`SFDP_PARAM_HEADER_PTP`, 24 bits).
    pub pointer: u32,
}

impl ParamHeader {
    /// Decode the 8 on-flash bytes.
    #[must_use]
    pub const fn decode(b: &[u8; PARAM_HEADER_LEN]) -> Self {
        Self {
            id: (b[7] as u16) << 8 | b[0] as u16,
            minor: b[1],
            major: b[2],
            length: b[3],
            pointer: (b[6] as u32) << 16 | (b[5] as u32) << 8 | b[4] as u32,
        }
    }
    /// Encode as the 8 on-flash bytes (the pointer's low 24 bits).
    #[must_use]
    pub const fn encode(&self) -> [u8; PARAM_HEADER_LEN] {
        [
            self.id as u8,
            self.minor,
            self.major,
            self.length,
            self.pointer as u8,
            (self.pointer >> 8) as u8,
            (self.pointer >> 16) as u8,
            (self.id >> 8) as u8,
        ]
    }
    /// `SFDP_PARAM_HEADER_PARAM_LEN`: the table length in bytes.
    #[must_use]
    pub const fn len_bytes(&self) -> usize {
        self.length as usize * 4
    }
    /// The byte just past the table.
    #[must_use]
    pub const fn end(&self) -> usize {
        self.pointer as usize + self.len_bytes()
    }
    /// Is this a JESD216 BFPT header?
    #[must_use]
    pub const fn is_bfpt(&self) -> bool {
        self.id == SFDP_BFPT_ID && self.major == SFDP_JESD216_MAJOR
    }
    /// The BFPT rule of `spi_nor_parse_sfdp`: does `self` supersede `cur`
    /// (a JESD216 BFPT of a later minor revision, or the same with more
    /// dwords)?
    #[must_use]
    pub const fn supersedes(&self, cur: &Self) -> bool {
        self.is_bfpt()
            && (self.minor > cur.minor || (self.minor == cur.minor && self.length > cur.length))
    }
}

/// `struct sfdp_header`, validated.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct Header {
    /// Minor revision.
    pub minor: u8,
    /// Major revision (always JESD216's).
    pub major: u8,
    /// Parameter headers after the BFPT's (`nph`, 0-based count).
    pub nph: u8,
    /// The first, mandatory, parameter header (a BFPT).
    pub bfpt: ParamHeader,
}

impl Header {
    /// Decode and validate the first 16 bytes of SFDP: the signature,
    /// JESD216's major revision, and a JESD216 BFPT as the first parameter
    /// header (`spi_nor_parse_sfdp`).
    pub const fn decode(b: &[u8; HEADER_LEN]) -> Result<Self, SfdpError> {
        let sig = u32::from_le_bytes([b[0], b[1], b[2], b[3]]);
        if sig != SFDP_SIGNATURE {
            return Err(SfdpError::Signature(sig));
        }
        if b[5] != SFDP_JESD216_MAJOR {
            return Err(SfdpError::Major(b[5]));
        }
        let bfpt = ParamHeader::decode(&[b[8], b[9], b[10], b[11], b[12], b[13], b[14], b[15]]);
        if !bfpt.is_bfpt() {
            return Err(SfdpError::NotBfpt {
                id: bfpt.id,
                major: bfpt.major,
            });
        }
        Ok(Self {
            minor: b[4],
            major: b[5],
            nph: b[6],
            bfpt,
        })
    }
    /// Bytes of the additional parameter headers that follow the header.
    #[must_use]
    pub const fn param_headers_len(&self) -> usize {
        self.nph as usize * PARAM_HEADER_LEN
    }
}

/// The parameter headers in `bytes` (the [`Header::param_headers_len`]
/// bytes after the header), in order; a trailing partial header is ignored.
pub fn param_headers(bytes: &[u8]) -> impl Iterator<Item = ParamHeader> + Clone + '_ {
    bytes
        .as_chunks::<PARAM_HEADER_LEN>()
        .0
        .iter()
        .map(ParamHeader::decode)
}

/// The BFPT to parse: the latest JESD216 revision among the headers
/// (`spi_nor_parse_sfdp`'s first pass).
pub fn select_bfpt(
    first: ParamHeader,
    others: impl IntoIterator<Item = ParamHeader>,
) -> ParamHeader {
    others
        .into_iter()
        .fold(first, |cur, h| if h.supersedes(&cur) { h } else { cur })
}

/// The bytes of SFDP Linux caches: up to the end of the furthest table,
/// at most [`SFDP_MAX_SIZE`].
pub fn sfdp_size(header: &Header, others: impl IntoIterator<Item = ParamHeader>) -> usize {
    others
        .into_iter()
        .fold(header.bfpt.end(), |m, h| m.max(h.end()))
        .min(SFDP_MAX_SIZE)
}

/// Little-endian dwords of a table, zero-filled past `bytes`
/// (`le32_to_cpu_array` over a zeroed buffer).
#[must_use]
pub fn dwords<const N: usize>(bytes: &[u8]) -> [u32; N] {
    let mut d = [0u32; N];
    for (w, c) in d.iter_mut().zip(bytes.chunks(4)) {
        let mut b = [0u8; 4];
        b[..c.len()].copy_from_slice(c);
        *w = u32::from_le_bytes(b);
    }
    d
}

/// `SFDP_DWORD(i)`: JESD216 numbers DWORDs from 1.
#[inline]
const fn dw(i: usize) -> usize {
    i - 1
}

/// `BFPT_DWORD1_ADDRESS_BYTES_MASK`.
pub const BFPT_DWORD1_ADDRESS_BYTES_MASK: u32 = 0b11 << 17;
/// `BFPT_DWORD1_ADDRESS_BYTES_3_ONLY`.
pub const BFPT_DWORD1_ADDRESS_BYTES_3_ONLY: u32 = 0 << 17;
/// `BFPT_DWORD1_ADDRESS_BYTES_3_OR_4`.
pub const BFPT_DWORD1_ADDRESS_BYTES_3_OR_4: u32 = 1 << 17;
/// `BFPT_DWORD1_ADDRESS_BYTES_4_ONLY`.
pub const BFPT_DWORD1_ADDRESS_BYTES_4_ONLY: u32 = 2 << 17;
/// `BFPT_DWORD11_PAGE_SIZE_SHIFT`.
pub const BFPT_DWORD11_PAGE_SIZE_SHIFT: u32 = 4;
/// `BFPT_DWORD15_QER_MASK` (bits 22:20).
pub const BFPT_DWORD15_QER_MASK: u32 = 0b111 << 20;
/// `BFPT_DWORD16_EN4B_*`/`EX4B_*`: the bits [`FourByteMode`] reads.
pub const BFPT_DWORD16_4B_ADDR_MODE_MASK: u32 = 0xff00_0000 | (0x1f << 14);
/// `BFPT_DWORD16_4B_ADDR_MODE_BRWR`.
pub const BFPT_DWORD16_4B_ADDR_MODE_BRWR: u32 = (1 << 27) | (1 << 17);
/// `BFPT_DWORD16_4B_ADDR_MODE_WREN_EN4B_EX4B`.
pub const BFPT_DWORD16_4B_ADDR_MODE_WREN_EN4B_EX4B: u32 = (1 << 25) | (1 << 15);
/// `BFPT_DWORD16_4B_ADDR_MODE_EN4B_EX4B`.
pub const BFPT_DWORD16_4B_ADDR_MODE_EN4B_EX4B: u32 = (1 << 24) | (1 << 14);
/// `BFPT_DWORD16_SWRST_EN_RST`.
pub const BFPT_DWORD16_SWRST_EN_RST: u32 = 1 << 12;
/// `BFPT_DWORD18_CMD_EXT_MASK` (bits 30:29).
pub const BFPT_DWORD18_CMD_EXT_MASK: u32 = 0b11 << 29;
/// `BFPT_DWORD18_BYTE_ORDER_SWAPPED`.
pub const BFPT_DWORD18_BYTE_ORDER_SWAPPED: u32 = 1 << 31;

/// `struct sfdp_bfpt_read`: where the BFPT says a Fast Read is supported
/// and where its settings half-word lives.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct BfptRead {
    /// The capability.
    pub hwcaps: Hwcaps,
    /// The DWORD (0-based) holding the supported bit.
    pub supported_dword: usize,
    /// The supported bit.
    pub supported_bit: u32,
    /// The DWORD (0-based) holding the settings.
    pub settings_dword: usize,
    /// The settings half-word's shift.
    pub settings_shift: u32,
    /// The protocol.
    pub proto: Proto,
}

/// `sfdp_bfpt_reads[]`.
pub const BFPT_READS: [BfptRead; 6] = [
    BfptRead {
        hwcaps: Hwcaps::READ_1_1_2,
        supported_dword: dw(1),
        supported_bit: 1 << 16,
        settings_dword: dw(4),
        settings_shift: 0,
        proto: Proto::P1_1_2,
    },
    BfptRead {
        hwcaps: Hwcaps::READ_1_2_2,
        supported_dword: dw(1),
        supported_bit: 1 << 20,
        settings_dword: dw(4),
        settings_shift: 16,
        proto: Proto::P1_2_2,
    },
    BfptRead {
        hwcaps: Hwcaps::READ_2_2_2,
        supported_dword: dw(5),
        supported_bit: 1 << 0,
        settings_dword: dw(6),
        settings_shift: 16,
        proto: Proto::P2_2_2,
    },
    BfptRead {
        hwcaps: Hwcaps::READ_1_1_4,
        supported_dword: dw(1),
        supported_bit: 1 << 22,
        settings_dword: dw(3),
        settings_shift: 16,
        proto: Proto::P1_1_4,
    },
    BfptRead {
        hwcaps: Hwcaps::READ_1_4_4,
        supported_dword: dw(1),
        supported_bit: 1 << 21,
        settings_dword: dw(3),
        settings_shift: 0,
        proto: Proto::P1_4_4,
    },
    BfptRead {
        hwcaps: Hwcaps::READ_4_4_4,
        supported_dword: dw(5),
        supported_bit: 1 << 4,
        settings_dword: dw(7),
        settings_shift: 16,
        proto: Proto::P4_4_4,
    },
];

/// `sfdp_bfpt_erases[]`: (DWORD, shift) of Erase Types 1..4.
pub const BFPT_ERASES: [(usize, u32); ERASE_TYPE_MAX] =
    [(dw(8), 0), (dw(8), 16), (dw(9), 0), (dw(9), 16)];

/// Quad Enable Requirements (BFPT DWORD 15 bits 22:20, JESD216 rev B/F).
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum Qer {
    /// 000b: no QE bit (Micron).
    None,
    /// 001b: QE is SR2 bit 1; a one-byte WRSR clears SR2.
    Sr2Bit1No1bWr,
    /// 010b: QE is SR1 bit 6 (Macronix).
    Sr1Bit6,
    /// 011b: QE is SR2 bit 7, written with 3Eh and read with 3Fh.
    Sr2Bit7,
    /// 100b: QE is SR2 bit 1; SR2 cannot be read (no 35h).
    Sr2Bit1NoRd,
    /// 101b: QE is SR2 bit 1, read with 35h, written with two-byte 01h
    /// (Spansion).
    Sr2Bit1,
    /// 110b: QE is SR2 bit 1, written alone with 31h (Winbond).
    Sr2Bit1OneByte,
    /// 111b: reserved.
    Reserved,
}

impl Qer {
    /// Decode BFPT DWORD 15.
    #[must_use]
    pub const fn from_dword15(d: u32) -> Self {
        match (d & BFPT_DWORD15_QER_MASK) >> 20 {
            0 => Self::None,
            1 => Self::Sr2Bit1No1bWr,
            2 => Self::Sr1Bit6,
            3 => Self::Sr2Bit7,
            4 => Self::Sr2Bit1NoRd,
            5 => Self::Sr2Bit1,
            6 => Self::Sr2Bit1OneByte,
            _ => Self::Reserved,
        }
    }
}

/// The status register opcodes (`struct spi_nor_flash_parameter.opcodes`);
/// 0 = not available.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct SrOpcodes {
    /// Read status register 1.
    pub read_sr1: u8,
    /// Read status register 2.
    pub read_sr2: u8,
    /// Write status register 1 alone.
    pub write_sr1: u8,
    /// Write status registers 1 and 2 (two data bytes).
    pub write_sr1_and_sr2: u8,
    /// Write status register 2 alone.
    pub write_sr2: u8,
}

impl SrOpcodes {
    /// The JESD216 defaults `spi_nor_parse_bfpt` starts from.
    pub const DEFAULT: Self = Self {
        read_sr1: SPINOR_OP_RDSR,
        read_sr2: SPINOR_OP_RDCR,
        write_sr1: SPINOR_OP_WRSR,
        write_sr1_and_sr2: SPINOR_OP_WRSR,
        write_sr2: 0,
    };

    /// The opcodes and QE masks (`qe_mask[0]` for SR1, `[1]` for SR2) a
    /// Quad Enable Requirement implies (`spi_nor_parse_bfpt`'s QER switch).
    #[must_use]
    pub const fn for_qer(qer: Qer) -> (Self, [u8; 2]) {
        let mut o = Self::DEFAULT;
        let mut qe = [0u8; 2];
        match qer {
            Qer::None | Qer::Reserved => {}
            Qer::Sr2Bit1No1bWr | Qer::Sr2Bit1NoRd => {
                o.read_sr2 = 0;
                o.write_sr1 = 0;
                qe[1] = 1 << 1;
            }
            Qer::Sr1Bit6 => {
                o.read_sr2 = 0;
                o.write_sr1_and_sr2 = 0;
                qe[0] = 1 << 6;
            }
            Qer::Sr2Bit7 => {
                o.read_sr2 = SPINOR_OP_RDSR2;
                o.write_sr1_and_sr2 = 0;
                o.write_sr2 = SPINOR_OP_WRSR2;
                qe[1] = 1 << 7;
            }
            Qer::Sr2Bit1 => {
                o.write_sr1 = 0;
                qe[1] = 1 << 1;
            }
            Qer::Sr2Bit1OneByte => {
                qe[1] = 1 << 1;
                o.write_sr1_and_sr2 = 0;
                o.write_sr2 = SPINOR_OP_WRSR2_ALT;
            }
        }
        (o, qe)
    }

    /// The sanity check Linux `WARN_ON`s: SR1 can be read, some write
    /// reaches it, and SR2 is not write-only.
    #[must_use]
    pub const fn is_consistent(&self) -> bool {
        self.read_sr1 != 0
            && (self.write_sr1 != 0 || self.write_sr1_and_sr2 != 0)
            && (self.read_sr2 != 0 || self.write_sr2 == 0)
    }
}

/// How the flash enters 4-byte address mode (BFPT DWORD 16), for the
/// methods Linux implements.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum FourByteMode {
    /// Bank register write, `BRWR` (17h) bit 7.
    Brwr,
    /// WREN, then EN4B/EX4B.
    WrenEn4bEx4b,
    /// EN4B (B7h) / EX4B (E9h).
    En4bEx4b,
}

impl FourByteMode {
    /// Decode BFPT DWORD 16 (the first method Linux recognises, in its
    /// order).
    #[must_use]
    pub const fn from_dword16(d: u32) -> Option<Self> {
        let d = d & BFPT_DWORD16_4B_ADDR_MODE_MASK;
        if d & BFPT_DWORD16_4B_ADDR_MODE_BRWR == BFPT_DWORD16_4B_ADDR_MODE_BRWR {
            Some(Self::Brwr)
        } else if d & BFPT_DWORD16_4B_ADDR_MODE_WREN_EN4B_EX4B
            == BFPT_DWORD16_4B_ADDR_MODE_WREN_EN4B_EX4B
        {
            Some(Self::WrenEn4bEx4b)
        } else if d & BFPT_DWORD16_4B_ADDR_MODE_EN4B_EX4B == BFPT_DWORD16_4B_ADDR_MODE_EN4B_EX4B {
            Some(Self::En4bEx4b)
        } else {
            None
        }
    }
}

/// The 8D-8D-8D command extension (BFPT DWORD 18).
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum CmdExt {
    /// The extension repeats the opcode (`SPI_NOR_EXT_REPEAT`).
    Repeat,
    /// The extension is the inverted opcode (`SPI_NOR_EXT_INVERT`).
    Invert,
    /// A reserved encoding (Linux logs and ignores it).
    Reserved,
}

/// What SFDP said about a flash: the subset of `struct
/// spi_nor_flash_parameter` that `spi_nor_parse_bfpt` and
/// `spi_nor_parse_4bait` fill.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct Params {
    /// Bytes.
    pub size: u64,
    /// Address bytes for read/program/erase (0: unknown, the caller's
    /// default).
    pub addr_nbytes: u8,
    /// Address bytes of the current address mode (0: unknown).
    pub addr_mode_nbytes: u8,
    /// Supported read and page program commands.
    pub hwcaps: Hwcaps,
    /// Read commands, one per read [`Hwcaps`] bit.
    pub reads: [Option<ReadCmd>; READ_MAX],
    /// Page program commands, one per PP [`Hwcaps`] bit (bit − 16).
    pub pps: [Option<PpCmd>; PP_MAX],
    /// Page size in bytes.
    pub page_size: u32,
    /// The erase types and the uniform region.
    pub erase: EraseMap,
    /// Quad Enable Requirements (`None` before JESD216A).
    pub qer: Option<Qer>,
    /// Status register opcodes.
    pub sr: SrOpcodes,
    /// The QE bit in SR1 (`[0]`) or SR2 (`[1]`).
    pub qe_mask: [u8; 2],
    /// The 4-byte address mode entry method.
    pub four_byte_mode: Option<FourByteMode>,
    /// `SNOR_F_SOFT_RESET`: 66h/99h soft reset.
    pub soft_reset: bool,
    /// 8D-8D-8D command extension.
    pub cmd_ext: Option<CmdExt>,
    /// `SNOR_F_SWAP16`: byte order swapped in 8D-8D-8D mode.
    pub swap16: bool,
    /// `SNOR_F_4B_OPCODES | SNOR_F_HAS_4BAIT`: the opcodes above are the
    /// 4-byte-address ones (from the 4BAIT).
    pub four_byte_opcodes: bool,
}

impl Params {
    /// What `spi_nor_init_default_params` gives a flash before SFDP: READ
    /// (03h) and READ_FAST (0Bh, 8 wait states) at 1-1-1, PP (02h),
    /// 256-byte pages, JESD216's status register opcodes.
    pub const DEFAULT: Self = {
        let mut reads = [None; READ_MAX];
        reads[0] = Some(ReadCmd::new(SPINOR_OP_READ, 0, 0, Proto::P1_1_1));
        reads[1] = Some(ReadCmd::new(SPINOR_OP_READ_FAST, 0, 8, Proto::P1_1_1));
        let mut pps = [None; PP_MAX];
        pps[0] = Some(PpCmd {
            opcode: SPINOR_OP_PP,
            proto: Proto::P1_1_1,
        });
        Self {
            size: 0,
            addr_nbytes: 0,
            addr_mode_nbytes: 0,
            hwcaps: Hwcaps(Hwcaps::READ.0 | Hwcaps::READ_FAST.0 | Hwcaps::PP.0),
            reads,
            pps,
            page_size: 256,
            erase: EraseMap::EMPTY,
            qer: None,
            sr: SrOpcodes::DEFAULT,
            qe_mask: [0; 2],
            four_byte_mode: None,
            soft_reset: false,
            cmd_ext: None,
            swap16: false,
            four_byte_opcodes: false,
        }
    };

    /// The read command of a read [`Hwcaps`] bit.
    #[must_use]
    pub const fn read(&self, bit: u32) -> Option<ReadCmd> {
        if (bit as usize) < READ_MAX {
            self.reads[bit as usize]
        } else {
            None
        }
    }
}

/// `BFPT_DWORD2`: the flash density in bytes (`params->size`). Bit 31
/// set: 2^n bits; clear: n + 1 bits.
pub const fn density_bytes(dword2: u32) -> Result<u64, SfdpError> {
    let bits = if dword2 & (1 << 31) != 0 {
        let n = dword2 & !(1 << 31);
        if n > 63 {
            return Err(SfdpError::Density(dword2));
        }
        1u64 << n
    } else {
        dword2 as u64 + 1
    };
    Ok(bits >> 3)
}

/// The Erase Types of BFPT DWORDs 8 and 9 at their BFPT positions. An
/// exponent of 0 is an absent type; one of 32 or more (which C's `1U <<`
/// cannot represent) is treated as absent too.
#[must_use]
pub const fn erase_types(dword8: u32, dword9: u32) -> [EraseType; ERASE_TYPE_MAX] {
    let mut t = [EraseType::NONE; ERASE_TYPE_MAX];
    let mut i = 0;
    while i < ERASE_TYPE_MAX {
        let (d, shift) = BFPT_ERASES[i];
        let half = ((if d == dw(8) { dword8 } else { dword9 }) >> shift) as u16;
        let exp = half & 0xff;
        if exp != 0 && exp < 32 {
            t[i] = EraseType::new(1 << exp, (half >> 8) as u8, i as u8);
        }
        i += 1;
    }
    t
}

/// `spi_nor_parse_bfpt`: decode a BFPT of `header.length` dwords
/// (`bfpt` zero-filled beyond them, as [`dwords`] gives it) over
/// [`Params::DEFAULT`]. Manufacturer fixups (`post_bfpt`) are not applied.
pub fn parse_bfpt(header: &ParamHeader, bfpt: &[u32; BFPT_DWORD_MAX]) -> Result<Params, SfdpError> {
    if header.length < BFPT_DWORD_MAX_JESD216 {
        return Err(SfdpError::TooShort {
            id: header.id,
            length: header.length,
        });
    }
    // A header longer than the table we read is read to BFPT_DWORD_MAX.
    let mut d = *bfpt;
    for (i, w) in d.iter_mut().enumerate() {
        if i >= header.length as usize {
            *w = 0;
        }
    }
    let mut p = Params::DEFAULT;

    match d[dw(1)] & BFPT_DWORD1_ADDRESS_BYTES_MASK {
        BFPT_DWORD1_ADDRESS_BYTES_3_ONLY | BFPT_DWORD1_ADDRESS_BYTES_3_OR_4 => {
            p.addr_nbytes = 3;
            p.addr_mode_nbytes = 3;
        }
        BFPT_DWORD1_ADDRESS_BYTES_4_ONLY => {
            p.addr_nbytes = 4;
            p.addr_mode_nbytes = 4;
        }
        _ => {}
    }

    p.size = density_bytes(d[dw(2)])?;

    for rd in &BFPT_READS {
        let bit = rd.hwcaps.0.trailing_zeros() as usize;
        if d[rd.supported_dword] & rd.supported_bit == 0 {
            p.hwcaps = p.hwcaps.without(rd.hwcaps);
            continue;
        }
        p.hwcaps |= rd.hwcaps;
        let half = (d[rd.settings_dword] >> rd.settings_shift) as u16;
        p.reads[bit] = Some(ReadCmd::from_bfpt(half, rd.proto));
    }

    p.erase = EraseMap::from_types(erase_types(d[dw(8)], d[dw(9)]), p.size);

    if header.length == BFPT_DWORD_MAX_JESD216 {
        return Ok(p);
    }

    p.page_size = 1 << ((d[dw(11)] >> BFPT_DWORD11_PAGE_SIZE_SHIFT) & 0xf);
    let qer = Qer::from_dword15(d[dw(15)]);
    p.qer = Some(qer);
    (p.sr, p.qe_mask) = SrOpcodes::for_qer(qer);
    p.four_byte_mode = FourByteMode::from_dword16(d[dw(16)]);
    p.soft_reset = d[dw(16)] & BFPT_DWORD16_SWRST_EN_RST != 0;

    if header.length == BFPT_DWORD_MAX_JESD216B {
        return Ok(p);
    }

    let d17 = d[dw(17)];
    let op_118 = (d17 >> 24) as u8;
    if op_118 != 0 {
        p.hwcaps |= Hwcaps::READ_1_1_8;
        p.reads[Hwcaps::READ_1_1_8.0.trailing_zeros() as usize] = Some(ReadCmd::new(
            op_118,
            ((d17 >> 21) & 0x7) as u8,
            ((d17 >> 16) & 0x1f) as u8,
            Proto::P1_1_8,
        ));
    }
    let op_188 = (d17 >> 8) as u8;
    if op_188 != 0 {
        p.hwcaps |= Hwcaps::READ_1_8_8;
        p.reads[Hwcaps::READ_1_8_8.0.trailing_zeros() as usize] = Some(ReadCmd::new(
            op_188,
            ((d17 >> 5) & 0x7) as u8,
            (d17 & 0x1f) as u8,
            Proto::P1_8_8,
        ));
    }

    let d18 = d[dw(18)];
    p.cmd_ext = match (d18 & BFPT_DWORD18_CMD_EXT_MASK) >> 29 {
        0 => Some(CmdExt::Repeat),
        1 => Some(CmdExt::Invert),
        2 => Some(CmdExt::Reserved),
        _ => return Err(SfdpError::Opcodes16Bit),
    };
    p.swap16 = d18 & BFPT_DWORD18_BYTE_ORDER_SWAPPED != 0;
    Ok(p)
}

/// One row of the 4BAIT tables: a capability and its DWORD 1 bit.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct FourBaitRow {
    /// The capability (`0` for the erase rows).
    pub hwcaps: Hwcaps,
    /// The bit in 4BAIT DWORD 1.
    pub supported_bit: u32,
}

/// `spi_nor_parse_4bait`'s `reads[]`.
pub const FOUR_BAIT_READS: [FourBaitRow; 11] = [
    FourBaitRow {
        hwcaps: Hwcaps::READ,
        supported_bit: 1 << 0,
    },
    FourBaitRow {
        hwcaps: Hwcaps::READ_FAST,
        supported_bit: 1 << 1,
    },
    FourBaitRow {
        hwcaps: Hwcaps::READ_1_1_2,
        supported_bit: 1 << 2,
    },
    FourBaitRow {
        hwcaps: Hwcaps::READ_1_2_2,
        supported_bit: 1 << 3,
    },
    FourBaitRow {
        hwcaps: Hwcaps::READ_1_1_4,
        supported_bit: 1 << 4,
    },
    FourBaitRow {
        hwcaps: Hwcaps::READ_1_4_4,
        supported_bit: 1 << 5,
    },
    FourBaitRow {
        hwcaps: Hwcaps::READ_1_1_1_DTR,
        supported_bit: 1 << 13,
    },
    FourBaitRow {
        hwcaps: Hwcaps::READ_1_2_2_DTR,
        supported_bit: 1 << 14,
    },
    FourBaitRow {
        hwcaps: Hwcaps::READ_1_4_4_DTR,
        supported_bit: 1 << 15,
    },
    FourBaitRow {
        hwcaps: Hwcaps::READ_1_1_8,
        supported_bit: 1 << 20,
    },
    FourBaitRow {
        hwcaps: Hwcaps::READ_1_8_8,
        supported_bit: 1 << 21,
    },
];

/// `spi_nor_parse_4bait`'s `programs[]`, with the 4-byte opcode each
/// selects.
pub const FOUR_BAIT_PROGRAMS: [(FourBaitRow, u8); 5] = [
    (
        FourBaitRow {
            hwcaps: Hwcaps::PP,
            supported_bit: 1 << 6,
        },
        SPINOR_OP_PP_4B,
    ),
    (
        FourBaitRow {
            hwcaps: Hwcaps::PP_1_1_4,
            supported_bit: 1 << 7,
        },
        SPINOR_OP_PP_1_1_4_4B,
    ),
    (
        FourBaitRow {
            hwcaps: Hwcaps::PP_1_4_4,
            supported_bit: 1 << 8,
        },
        SPINOR_OP_PP_1_4_4_4B,
    ),
    (
        FourBaitRow {
            hwcaps: Hwcaps::PP_1_1_8,
            supported_bit: 1 << 23,
        },
        SPINOR_OP_PP_1_1_8_4B,
    ),
    (
        FourBaitRow {
            hwcaps: Hwcaps::PP_1_8_8,
            supported_bit: 1 << 24,
        },
        SPINOR_OP_PP_1_8_8_4B,
    ),
];

/// `spi_nor_parse_4bait`'s `erases[]`: DWORD 1 bits 9..12 for Erase Types
/// 1..4 (BFPT order).
pub const FOUR_BAIT_ERASE_BITS: [u32; ERASE_TYPE_MAX] = [1 << 9, 1 << 10, 1 << 11, 1 << 12];

/// `spi_nor_parse_4bait`: switch `p` to the 4-byte address instruction
/// set when the table (`header`, DWORDs 1 and 2) offers at least one
/// read, one page program and one erase. Returns whether it did; a table
/// that does not qualify leaves `p` unchanged, as Linux does.
pub fn apply_4bait(
    p: &mut Params,
    header: &ParamHeader,
    d1: u32,
    d2: u32,
) -> Result<bool, SfdpError> {
    if header.major != SFDP_JESD216_MAJOR || header.length < SFDP_4BAIT_DWORD_MAX {
        return Err(SfdpError::TooShort {
            id: header.id,
            length: header.length,
        });
    }
    let mut discard = 0u32;
    let mut read_hwcaps = 0u32;
    for r in &FOUR_BAIT_READS {
        discard |= r.hwcaps.0;
        if p.hwcaps.contains(r.hwcaps) && d1 & r.supported_bit != 0 {
            read_hwcaps |= r.hwcaps.0;
        }
    }
    let mut pp_hwcaps = 0u32;
    for (r, _) in &FOUR_BAIT_PROGRAMS {
        discard |= r.hwcaps.0;
        if d1 & r.supported_bit != 0 {
            pp_hwcaps |= r.hwcaps.0;
        }
    }
    let mut bfpt_mask = 0u8;
    for (i, bit) in FOUR_BAIT_ERASE_BITS.iter().enumerate() {
        if d1 & bit != 0 {
            bfpt_mask |= 1 << i;
        }
    }
    let erase_mask = p.erase.sort_mask(bfpt_mask);
    if read_hwcaps == 0 || pp_hwcaps == 0 || erase_mask == 0 {
        return Ok(false);
    }
    p.hwcaps = Hwcaps((p.hwcaps.0 & !discard) | read_hwcaps | pp_hwcaps);
    for r in p.reads.iter_mut().flatten() {
        r.opcode = read_3to4(r.opcode);
    }
    for (r, op) in &FOUR_BAIT_PROGRAMS {
        if pp_hwcaps & r.hwcaps.0 != 0 {
            let slot = (r.hwcaps.0.trailing_zeros() - 16) as usize;
            let proto = crate::proto::PP_PROTOS[slot];
            p.pps[slot] = Some(PpCmd { opcode: *op, proto });
        }
    }
    for (i, t) in p.erase.types.iter_mut().enumerate() {
        if erase_mask & (1 << i) != 0 {
            t.opcode = (d2 >> (u32::from(t.idx) * 8)) as u8;
        } else {
            t.size = 0;
        }
    }
    // linux: a masked type leaves the uniform region too
    // (spi_nor_select_uniform_erase skips it).
    p.erase.uniform.erase_mask &= erase_mask;
    p.addr_nbytes = 4;
    p.four_byte_opcodes = true;
    Ok(true)
}

/// What [`parse`] found in an SFDP image.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct Parsed {
    /// The header.
    pub header: Header,
    /// The BFPT parsed (the latest revision present).
    pub bfpt: ParamHeader,
    /// The parameters after the BFPT and the 4BAIT.
    pub params: Params,
    /// The Sector Map table's header, if any: the caller runs its
    /// detection reads ([`crate::smpt::detection`]) and applies the map
    /// ([`crate::smpt::SectorMap`]).
    pub smpt: Option<ParamHeader>,
    /// Optional tables whose parse failed and were rolled back, as Linux
    /// does ("Failed to parse optional parameter table").
    pub skipped: u8,
}

/// The bytes of table `h` in `image` (empty past its end).
#[must_use]
pub fn table<'a>(image: &'a [u8], h: &ParamHeader) -> &'a [u8] {
    let start = (h.pointer as usize).min(image.len());
    let end = h.end().min(image.len());
    &image[start..end]
}

/// `spi_nor_parse_sfdp` over an SFDP image the caller read from address
/// 0 ([`sfdp_size`] bytes, or at least through the tables it wants):
/// validate the header, pick the latest BFPT, parse it, then apply the
/// 4BAIT. The Sector Map is reported, not applied (it needs reads of the
/// flash's configuration registers). xSPI Profile 1.0 and the SCCR maps
/// are not parsed.
pub fn parse(image: &[u8]) -> Result<Parsed, SfdpError> {
    let mut hb = [0u8; HEADER_LEN];
    let n = image.len().min(HEADER_LEN);
    hb[..n].copy_from_slice(&image[..n]);
    let header = Header::decode(&hb)?;
    let ph = image.get(HEADER_LEN..).unwrap_or(&[]);
    let ph = &ph[..header.param_headers_len().min(ph.len())];
    let bfpt = select_bfpt(header.bfpt, param_headers(ph));
    let mut params = parse_bfpt(&bfpt, &dwords(table(image, &bfpt)))?;
    let mut smpt = None;
    let mut skipped = 0;
    for h in param_headers(ph) {
        match h.id {
            SFDP_SECTOR_MAP_ID => smpt = Some(h),
            SFDP_4BAIT_ID => {
                let d: [u32; 2] = dwords(table(image, &h));
                let saved = params;
                if apply_4bait(&mut params, &h, d[0], d[1]).is_err() {
                    params = saved;
                    skipped += 1;
                }
            }
            _ => {}
        }
    }
    Ok(Parsed {
        header,
        bfpt,
        params,
        smpt,
        skipped,
    })
}

#[cfg(test)]
mod tests {
    use super::*;

    /// A Winbond W25Q128-like JESD216B BFPT.
    pub(crate) fn w25q128() -> [u32; BFPT_DWORD_MAX] {
        let mut d = [0u32; BFPT_DWORD_MAX];
        d[0] = 0xfff1_20e5; // 1-1-2, 1-2-2, 1-4-4, 1-1-4; 3-byte; 4K erase 0x20
        d[1] = 0x07ff_ffff; // 128 Mbit
        d[2] = 0x6b08_eb44; // 1-4-4: 0xeb 2+4; 1-1-4: 0x6b 0+8
        d[3] = 0xbb42_3b08; // 1-1-2: 0x3b 0+8; 1-2-2: 0xbb 2+2
        d[4] = 0xffff_fffe;
        d[5] = 0xff00_ffff;
        d[6] = 0xff00_ffff;
        d[7] = 0x520f_200c; // 4K/0x20, 32K/0x52
        d[8] = 0xff00_d810; // 64K/0xd8
        d[10] = 0x0000_0080; // page 2^8
        d[14] = 0x0050_0000; // QER 101b
        d[15] = 0x0100_4000 | (1 << 12); // EN4B/EX4B, soft reset
        d
    }

    #[test]
    fn header_roundtrip_and_validation() {
        let bfpt = ParamHeader {
            id: SFDP_BFPT_ID,
            minor: 6,
            major: 1,
            length: 16,
            pointer: 0x80,
        };
        let mut b = [0u8; HEADER_LEN];
        b[..4].copy_from_slice(&SFDP_SIGNATURE.to_le_bytes());
        b[4] = 6;
        b[5] = 1;
        b[6] = 1;
        b[7] = 0xff;
        b[8..].copy_from_slice(&bfpt.encode());
        let h = Header::decode(&b).unwrap();
        assert_eq!(h.bfpt, bfpt);
        assert_eq!(h.param_headers_len(), 8);
        b[0] = 0;
        assert!(matches!(Header::decode(&b), Err(SfdpError::Signature(_))));
        b[..4].copy_from_slice(&SFDP_SIGNATURE.to_le_bytes());
        b[15] = 0;
        assert!(matches!(Header::decode(&b), Err(SfdpError::NotBfpt { .. })));
        let later = ParamHeader { minor: 8, ..bfpt };
        let longer = ParamHeader { length: 20, ..bfpt };
        let smpt = ParamHeader {
            id: SFDP_SECTOR_MAP_ID,
            minor: 9,
            ..bfpt
        };
        assert_eq!(select_bfpt(bfpt, [smpt, longer]), longer);
        assert_eq!(select_bfpt(bfpt, [later, longer]), later);
        assert_eq!(sfdp_size(&h, [smpt]), 0x80 + 64);
    }

    #[test]
    fn w25q128_bfpt() {
        let h = ParamHeader {
            id: SFDP_BFPT_ID,
            minor: 6,
            major: 1,
            length: 16,
            pointer: 0x80,
        };
        let p = parse_bfpt(&h, &w25q128()).unwrap();
        assert_eq!(p.size, 16 << 20);
        assert_eq!(p.addr_nbytes, 3);
        assert!(
            p.hwcaps
                .contains(Hwcaps::READ_1_4_4 | Hwcaps::READ_1_1_2 | Hwcaps::PP)
        );
        assert!(!p.hwcaps.contains(Hwcaps::READ_2_2_2));
        let r = p.read(8).unwrap();
        assert_eq!((r.opcode, r.dummy()), (0xeb, 6));
        assert_eq!(p.read(7).unwrap().opcode, 0x6b);
        assert_eq!(p.page_size, 256);
        assert_eq!(p.qer, Some(Qer::Sr2Bit1));
        assert_eq!(p.qe_mask, [0, 2]);
        assert_eq!(p.sr.write_sr1, 0);
        assert!(p.sr.is_consistent());
        assert_eq!(p.four_byte_mode, Some(FourByteMode::En4bEx4b));
        assert!(p.soft_reset);
        let sizes: [u32; 4] = core::array::from_fn(|i| p.erase.types[i].size);
        assert_eq!(sizes, [0, 4096, 32768, 65536]);
        // A JESD216 (9-dword) header stops before the page size.
        let p9 = parse_bfpt(&ParamHeader { length: 9, ..h }, &w25q128()).unwrap();
        assert_eq!((p9.page_size, p9.qer), (256, None));
        assert!(matches!(
            parse_bfpt(&ParamHeader { length: 8, ..h }, &w25q128()),
            Err(SfdpError::TooShort { .. })
        ));
    }

    #[test]
    fn four_bait_switches_opcodes() {
        let h = ParamHeader {
            id: SFDP_BFPT_ID,
            minor: 6,
            major: 1,
            length: 16,
            pointer: 0x80,
        };
        let mut p = parse_bfpt(&h, &w25q128()).unwrap();
        let t = ParamHeader {
            id: SFDP_4BAIT_ID,
            length: 2,
            ..h
        };
        // READ, FAST, 1-4-4 4B; PP 4B; erase types 1 and 3 (4K, 64K).
        let d1 = (1 << 0) | (1 << 1) | (1 << 5) | (1 << 6) | (1 << 9) | (1 << 11);
        let d2 = 0x00dc_5c21;
        assert!(apply_4bait(&mut p, &t, d1, d2).unwrap());
        assert_eq!(p.read(8).unwrap().opcode, 0xec);
        assert!(!p.hwcaps.contains(Hwcaps::READ_1_1_4));
        assert_eq!(p.pps[0].unwrap().opcode, SPINOR_OP_PP_4B);
        let ops: [(u32, u8); 4] =
            core::array::from_fn(|i| (p.erase.types[i].size, p.erase.types[i].opcode));
        assert_eq!(ops[1], (4096, 0x21));
        assert_eq!(ops[2].0, 0);
        assert_eq!(ops[3], (65536, 0xdc));
        assert_eq!(p.addr_nbytes, 4);
        // No erase bit: unchanged.
        let mut q = parse_bfpt(&h, &w25q128()).unwrap();
        let before = q;
        assert!(!apply_4bait(&mut q, &t, 0b100_0011, d2).unwrap());
        assert_eq!(q, before);
    }

    #[test]
    fn density() {
        assert_eq!(density_bytes(0x07ff_ffff), Ok(16 << 20));
        assert_eq!(density_bytes(0x8000_0021), Ok(1 << 30));
        assert!(density_bytes(0x8000_0040).is_err());
        assert_eq!(density_bytes(0), Ok(0));
    }
}
