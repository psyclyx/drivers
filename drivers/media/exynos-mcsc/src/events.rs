//! MCSC event layouts. The extra reader on the Google variant moves
//! writeback and filter status up by one. Its bit 9 is unassigned.
//! See `is-sfr-mcsc-v11_0.h` and `dt-bindings/lwis/platform/zuma/mcsc.h`.
use pablo_cmdq::{Masks, regs};

/// Select the interrupt layout independently of the programming interface.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum Layout {
    /// Samsung 11.0 with only a high-frequency reader.
    V11,
    /// Separate image and high-frequency readers.
    WithImageReader,
}
impl Layout {
    /// All defined events across the three banks.
    #[must_use]
    pub const fn enabled(self) -> Masks {
        Masks {
            pipeline: 0x3fff_ffff,
            auxiliary: match self {
                Self::V11 => 0x7fff_ffff,
                Self::WithImageReader => 0xffff_fdff,
            },
            command: 7,
        }
    }
    /// Transport, compression, control and protocol faults. Includes
    /// VOTF loss even when the pipeline bank does not signal it.
    #[must_use]
    pub const fn fatal(self) -> Masks {
        Masks {
            pipeline: regs::ERRORS,
            auxiliary: match self {
                Self::V11 => 0x381,
                Self::WithImageReader => 0x501,
            },
            command: 5,
        }
    }
    /// Interpret the second event bank and extract fatal causes across all banks.
    #[must_use]
    pub const fn decode(self, masks: Masks) -> Events {
        let two = matches!(self, Self::WithImageReader);
        let a = masks.auxiliary >> (two as u32);
        Events {
            faults: masks.intersection(self.fatal()),
            image: two && masks.auxiliary & 2 != 0,
            high_frequency: a & 2 != 0,
            dma: ports(a, 2),
            djag: a & (1 << 10) != 0,
            scaler: ports(a, 11),
            post: ports(a, 16),
            conversion: ports(a, 21),
            color: ports(a, 26),
        }
    }
}
const fn ports(bits: u32, shift: u32) -> u8 {
    ((bits >> shift) & 31) as u8
}
/// Port bit sets are in M0..M4 order, independent of hardware revision.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct Events {
    /// Fatal raw status bits.
    pub faults: Masks,
    /// Main image read finished, when present.
    pub image: bool,
    /// High-frequency image read finished.
    pub high_frequency: bool,
    /// Completed WDMA ports.
    pub dma: u8,
    /// De-jagging finished.
    pub djag: bool,
    /// Completed polyphase scalers.
    pub scaler: u8,
    /// Completed post scalers.
    pub post: u8,
    /// Completed 4:2:0 converters.
    pub conversion: u8,
    /// Completed color adjustments.
    pub color: u8,
}
