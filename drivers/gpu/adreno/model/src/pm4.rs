//! PM4 packets, decoded from the bit layout in the study notes
//! (`adreno_pm4types.h`), not with the driver's encoder.

/// A packet header.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Header {
    /// Type 4: write `count` consecutive registers from `reg`.
    Registers {
        /// First register number.
        reg: u32,
        /// Payload dwords.
        count: u32,
    },
    /// Type 7: an operation with `count` payload dwords.
    Operation {
        /// Opcode.
        op: u8,
        /// Payload dwords.
        count: u32,
    },
}

/// Why a dword is not a header.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Malformed {
    /// Neither type 4 nor type 7.
    Type(u8),
    /// A parity bit is wrong.
    Parity,
    /// A bit that must be zero is set.
    Reserved,
}

/// The bit that makes the number of ones in `v` and itself odd.
#[must_use]
pub const fn parity(v: u32) -> u32 {
    (v.count_ones() + 1) & 1
}

impl Header {
    /// Decode one dword.
    pub const fn decode(word: u32) -> Result<Self, Malformed> {
        match word >> 28 {
            4 => {
                let (reg, count) = ((word >> 8) & 0x3_ffff, word & 0x7f);
                if word & (1 << 26) != 0 {
                    return Err(Malformed::Reserved);
                }
                if (word >> 27) & 1 != parity(reg) || (word >> 7) & 1 != parity(count) {
                    return Err(Malformed::Parity);
                }
                Ok(Self::Registers { reg, count })
            }
            7 => {
                let (op, count) = ((word >> 16) & 0x7f, word & 0x3fff);
                if word & (0xf << 24 | 1 << 14) != 0 {
                    return Err(Malformed::Reserved);
                }
                if (word >> 23) & 1 != parity(op) || (word >> 15) & 1 != parity(count) {
                    return Err(Malformed::Parity);
                }
                Ok(Self::Operation {
                    op: op as u8,
                    count,
                })
            }
            other => Err(Malformed::Type(other as u8)),
        }
    }

    /// Payload dwords.
    #[must_use]
    pub const fn count(self) -> u32 {
        match self {
            Self::Registers { count, .. } | Self::Operation { count, .. } => count,
        }
    }
}

/// Operations the model knows (`adreno_pm4.xml`).
#[allow(missing_docs)]
pub mod op {
    pub const NOP: u8 = 0x10;
    pub const WAIT_MEM_WRITES: u8 = 0x12;
    pub const WAIT_FOR_ME: u8 = 0x13;
    pub const REG_RMW: u8 = 0x21;
    pub const WAIT_FOR_IDLE: u8 = 0x26;
    pub const BLIT: u8 = 0x2c;
    pub const EXEC_CS: u8 = 0x33;
    pub const WAIT_REG_MEM: u8 = 0x3c;
    pub const MEM_WRITE: u8 = 0x3d;
    pub const REG_TO_MEM: u8 = 0x3e;
    pub const INDIRECT_BUFFER: u8 = 0x3f;
    pub const INTERRUPT: u8 = 0x40;
    pub const EVENT_WRITE: u8 = 0x46;
    pub const ME_INIT: u8 = 0x48;
    pub const SMMU_TABLE_UPDATE: u8 = 0x53;
    pub const SET_AMBLE: u8 = 0x55;
    pub const SET_PSEUDO_REG: u8 = 0x56;
    pub const INDIRECT_BUFFER_CHAIN: u8 = 0x57;
    pub const SET_PROTECTED_MODE: u8 = 0x5f;
    pub const WHERE_AM_I: u8 = 0x62;
    pub const SET_MARKER: u8 = 0x65;
    pub const SET_SECURE_MODE: u8 = 0x66;
    pub const CONTEXT_SWITCH_YIELD: u8 = 0x6b;
    pub const MEM_TO_MEM: u8 = 0x73;
}

/// `CP_EVENT_WRITE` events (`vgt_event_type`).
#[allow(missing_docs)]
pub mod event {
    pub const CACHE_FLUSH_TS: u32 = 0x04;
    pub const WT_DONE_TS: u32 = 0x08;
    pub const RB_DONE_TS: u32 = 0x16;
    pub const CCU_INVALIDATE_DEPTH: u32 = 0x18;
    pub const CCU_INVALIDATE_COLOR: u32 = 0x19;
    pub const CCU_RESOLVE_TS: u32 = 0x1a;
    pub const CCU_FLUSH_DEPTH_TS: u32 = 0x1c;
    pub const CCU_FLUSH_COLOR_TS: u32 = 0x1d;
    pub const CACHE_INVALIDATE: u32 = 0x31;
}

#[cfg(test)]
mod tests {
    use super::*;

    /// Header, opcode, count: the table in the notes, section 5.1.
    const OPS: [(u32, u8, u32); 17] = [
        (0x7010_0001, 0x10, 1),
        (0x70d3_0004, 0x53, 4),
        (0x7026_8000, 0x26, 0),
        (0x7062_0002, 0x62, 2),
        (0x70bc_8006, 0x3c, 6),
        (0x706b_0004, 0x6b, 4),
        (0x703d_8005, 0x3d, 5),
        (0x70df_0001, 0x5f, 1),
        (0x703e_8003, 0x3e, 3),
        (0x70e6_0001, 0x66, 1),
        (0x70bf_8003, 0x3f, 3),
        (0x70e5_0001, 0x65, 1),
        (0x7046_0001, 0x46, 1),
        (0x7046_0004, 0x46, 4),
        (0x70d6_8006, 0x56, 6),
        (0x70c8_0008, 0x48, 8),
        (0x70c8_000b, 0x48, 11),
    ];

    #[test]
    fn decodes_the_noted_headers() {
        for (word, op, count) in OPS {
            assert_eq!(
                Header::decode(word),
                Ok(Header::Operation { op, count }),
                "{word:#x}"
            );
        }
        for (word, reg) in [(0x4005_0e01, 0x50e), (0x4808_8501, 0x885)] {
            assert_eq!(
                Header::decode(word),
                Ok(Header::Registers { reg, count: 1 })
            );
        }
    }

    #[test]
    fn any_flipped_bit_is_noticed_or_changes_the_type() {
        // One parity bit per field: a single flip within a header can never
        // decode as another packet of the same type.
        for (word, ..) in OPS {
            for bit in 0..28 {
                assert!(
                    Header::decode(word ^ 1 << bit).is_err(),
                    "{word:#x} bit {bit}"
                );
            }
        }
    }
}
