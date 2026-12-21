//! Image processor (PP) address limits. Linux `ope_pp_reg`.
//! PP hardware status is at offset 4 in each block. Two wide
//! blocks span 0x400 bytes at relative offsets 0x1e00 and 0x2200.
use crate::{Invalid, Result, regs};
use cdm::{Command, Dmi, Span};

/// A validated dword address within the writable part of a PP block.
/// This prevents escaping into TOP or the DMA clients. The caller still
/// selects documented tuning registers for its image processing pipeline.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct Pp {
    offset: u32,
    remaining: u16,
}
impl Pp {
    /// Number of status-bearing blocks.
    pub const COUNT: usize = 32;

    const fn base(block: u8) -> Option<u32> {
        Some(match block {
            0..=15 => (block as u32) * 0x200,
            16 => 0x2200,
            17..=31 => 0x2600 + ((block - 17) as u32) * 0x200,
            _ => return None,
        })
    }

    /// PP bank byte offset of this block's hardware status.
    #[must_use]
    pub const fn status(block: u8) -> Option<u32> {
        match Self::base(block) {
            Some(v) => Some(v + 4),
            None => None,
        }
    }

    /// Select a register by zero-based block and block-local byte offset.
    /// The first two dwords in every block are reserved.
    pub fn new(block: u8, byte: u16) -> Result<Self> {
        let base = Self::base(block).ok_or(Invalid::Tuning)?;
        let span = if matches!(block, 15 | 16) {
            0x400
        } else {
            0x200
        };
        if byte < 8 || byte >= span || !byte.is_multiple_of(4) {
            return Err(Invalid::Tuning.into());
        }
        Ok(Self {
            offset: regs::PP_BANK.offset as u32 + base + u32::from(byte),
            remaining: (span - byte) / 4,
        })
    }
    /// Camera register byte offset relative to the dispatcher.
    #[must_use]
    pub const fn offset(self) -> u32 {
        self.offset
    }
}

/// Ordered processing parameters. DMI table spans must also be passed
/// to and validated by the dispatcher before publication.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum Tuning<'a> {
    /// Contiguous PP registers in one block.
    Registers {
        /// First dword.
        first: Pp,
        /// Consecutive values.
        values: &'a [u32],
    },
    /// Table upload through the dispatcher's DMI instruction.
    Table {
        /// Table data port.
        port: Pp,
        /// DMI encoding.
        mode: Dmi,
        /// Table selector.
        select: u8,
        /// Source DMA span.
        source: Span,
    },
}
impl<'a> Tuning<'a> {
    pub(super) fn command(self) -> Result<Command<'a>> {
        match self {
            Self::Registers { first, values } => {
                if values.is_empty() || values.len() > usize::from(first.remaining) {
                    return Err(Invalid::Tuning.into());
                }
                Ok(Command::Continuous {
                    offset: first.offset,
                    values,
                })
            }
            Self::Table {
                port,
                mode,
                select,
                source,
            } => Ok(Command::Dmi {
                mode,
                offset: port.offset,
                select,
                source,
            }),
        }
    }
}
