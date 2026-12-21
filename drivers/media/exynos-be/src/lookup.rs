//! Lookup RAM ports for per-module calibration.
//!
//! linux: `is-sfr-rgbp-v1_1.h` and `is-sfr-yuvp-v1_1.h` specify the
//! bank selectors, write-only address and trigger ports, and data widths.
//! `is-hw-api-{rgbp,yuvp}-v1_1.c` give the table budgets. The matching
//! `*_range_cfgs` in the v1.20 SFRs and `pablo-mmio.c:pmio_noinc_write`
//! specify the select, optional offset, trigger and repeated write order.

use crate::{
    Block, Invalid, Result,
    regs::{rgbp, yuvp},
};
use hw::Reg;
use pablo_cmdq::{self as q, Sink};

/// Hardware bank for the frame's RAM updates.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
#[repr(u8)]
pub enum Bank {
    /// First bank.
    A = 0,
    /// Second bank.
    B = 1,
}

/// Calibration data destination.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Ram {
    /// RGBP luma shading. Two 15-bit words per node, up to 25 × 33 nodes.
    Shading,
    /// YUVP dynamic range compression.
    Tone,
    /// YUVP face-specific dynamic range compression.
    Face,
}

impl Ram {
    /// Block that implements this port.
    #[must_use]
    pub const fn block(self) -> Block {
        match self {
            Self::Shading => Block::Rgbp,
            Self::Tone | Self::Face => Block::Yuvp,
        }
    }

    /// Maximum number of words budgeted for a single table. The actual
    /// calibration length depends on the IP revision and tuning profile.
    #[must_use]
    pub const fn capacity(self) -> usize {
        match self {
            Self::Shading => 2 * 25 * 33,
            Self::Tone | Self::Face => 2560,
        }
    }

    pub(crate) const fn port(self, bank: Bank) -> Reg<u32> {
        match self {
            Self::Shading => rgbp::SHADING_PORT.at(bank as usize, 4),
            Self::Tone => yuvp::TONE_PORT.at(bank as usize, 8),
            Self::Face => yuvp::FACE_PORT.at(bank as usize, 8),
        }
    }
}

/// Load a contiguous prefix of one RAM from offset zero. Supply the
/// complete used portion of the table before enabling its consumer.
/// Tone and face RAM share a selector. The last bank chosen remains
/// selected for both.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Lookup<'a> {
    /// RAM destination.
    pub ram: Ram,
    /// Active bank after the transfer.
    pub bank: Bank,
    /// Data words in the order expected by the calibration port.
    pub words: &'a [u32],
}

impl Lookup<'_> {
    /// Validate destination, length and word representation.
    pub fn check(self, block: Block) -> Result<()> {
        if self.ram.block() != block
            || self.words.is_empty()
            || self.words.len() > self.ram.capacity()
            || (self.ram == Ram::Shading
                && (!self.words.len().is_multiple_of(2) || self.words.iter().any(|&v| v > 0x7fff)))
        {
            return Err(Invalid::Tuning(self.ram.port(self.bank).offset).into());
        }
        Ok(())
    }

    pub(crate) fn emit(self, out: &mut impl Sink) -> q::Result<()> {
        let port = self.ram.port(self.bank);
        match self.ram {
            Ram::Shading => {
                out.write(rgbp::SHADING_SELECT, self.bank as u32)?;
                out.write(rgbp::SHADING_START, 0)?;
            }
            Ram::Tone | Ram::Face => {
                out.write(yuvp::TONE_SELECT, self.bank as u32)?;
                out.write(port.at(1, 4), 1)?;
            }
        }
        out.repeat(port, self.words)
    }
}
