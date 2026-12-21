//! Register-set identity is independent of the event bank layout.
//!
//! linux: Samsung `is-sfr-rgbp-v1_1.h`, `is-sfr-mcfp-v10_1.h`,
//! `is-sfr-yuvp-v1_1.h` and Google `dt-bindings/lwis/platform/zuma/be_core.h`.
//! Google documents the event numbers and IRQ registers independently
//! of any image-programming interface.

use crate::{Masks, Timeouts, regs};
use pablo_cmdq::{self as q, Startup, wire::Addressing};

/// Select a data-register map. Some blocks have identical version
/// words and must be distinguished by the caller's resource binding.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum Block {
    /// Bayer processing, color conversion and high-frequency decomposition, 1.1.
    Rgbp,
    /// Motion-compensated frame processing and temporal writeback, 10.1.
    Mcfp,
    /// YUV processing, auxiliary statistics and output routing, 1.1.
    Yuvp,
}
impl Block {
    /// Default SFR reset value for IP_VERSION.
    #[must_use]
    pub const fn version(self) -> u32 {
        match self {
            Self::Rgbp | Self::Yuvp => 0x0101_0000,
            Self::Mcfp => 0x1001_0000,
        }
    }
    pub(crate) const fn startup(self) -> Startup {
        match self {
            Self::Rgbp => Startup::IgnoreInterrupt,
            Self::Mcfp => Startup::HardwareFinish,
            Self::Yuvp => Startup::IgnorePready,
        }
    }
}

/// Independently selectable status/enable/acknowledge masks.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum Layout {
    /// Samsung SFR event positions.
    Samsung,
    /// LWIS BE_CORE event positions. MCFP exposes only queue zero.
    Lwis,
}

/// Decoded status with all source bits retained.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct Events {
    /// Observed events after removing reserved bits.
    pub observed: Masks,
    /// Conditions that prevent a successful completion.
    pub faults: Masks,
    /// Frame-start source.
    pub started: bool,
    /// Frame-end source. An accompanying fault takes precedence.
    pub ended: bool,
    /// Pipeline or auxiliary virtual-link loss.
    pub link_error: bool,
    /// MCFP reader completion bits in input channel order.
    pub readers: u16,
    /// MCFP Y, chroma and weight write completion bits.
    pub writers: u8,
}

impl Layout {
    /// All documented events. Holes in each table are kept disabled.
    #[must_use]
    pub const fn enabled(self, block: Block) -> Masks {
        let (pipeline, auxiliary, command) = match (self, block) {
            (Self::Samsung, Block::Rgbp) => (0x38e1_ffff, 0x000f_ffff, 255),
            (Self::Lwis, Block::Rgbp) => (0x18e1_ffff, 0x7fff, 255),
            (Self::Samsung, Block::Mcfp) => (0x3fff_ffff, 0x0fff_fffe, 255),
            (Self::Lwis, Block::Mcfp) => (0x3fff_ffff, 0x0dff_fffe, 7),
            (Self::Samsung, Block::Yuvp) => (0x3fe1_ffff, 0x000f_ffff, 255),
            (Self::Lwis, Block::Yuvp) => (0x3fe1_ffff, 0x01ff_ffff, 255),
        };
        Masks {
            pipeline,
            auxiliary,
            command,
        }
    }

    /// Frame protocol, FIFO, processing and command errors.
    #[must_use]
    pub const fn fatal(self, block: Block) -> Masks {
        let enabled = self.enabled(block);
        Masks {
            pipeline: enabled.pipeline & q::regs::ERRORS,
            auxiliary: if matches!(block, Block::Mcfp) {
                3 << 26
            } else {
                enabled.auxiliary
            },
            command: enabled.command & !2,
        }
    }

    /// Interpret even an independently captured LWIS status triplet.
    #[must_use]
    pub const fn decode(self, block: Block, raw: Masks) -> Events {
        let observed = raw.intersection(self.enabled(block));
        let (pipeline, auxiliary) = match (block, self) {
            (Block::Rgbp, Self::Lwis) => (1 << 27, 7),
            (Block::Rgbp, Self::Samsung) => (3 << 27, 0x3f),
            (Block::Mcfp, _) => (3 << 27, 0),
            (Block::Yuvp, _) => (3 << 27, 1),
        };
        let dma = if matches!(block, Block::Mcfp) {
            observed.auxiliary
        } else {
            0
        };
        Events {
            observed,
            faults: observed.intersection(self.fatal(block)),
            started: observed.pipeline & q::regs::FRAME_START != 0,
            ended: observed.pipeline & q::regs::FRAME_END != 0,
            link_error: observed.pipeline & pipeline != 0 || observed.auxiliary & auxiliary != 0,
            readers: ((dma >> 1) & 0x7ff) as u16,
            writers: ((dma >> 12) & 7) as u8,
        }
    }
}

/// Immutable identity, interfaces and time bounds.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct Config {
    /// Verified pixel and DMA register layout.
    pub block: Block,
    /// Exact expected version. Only override the SFR default for
    /// independently established, register-compatible revisions.
    pub version: u32,
    /// Event table. Its layout alone does not identify a processor.
    pub interrupts: Layout,
    /// Queue, reset and completion budgets.
    pub timeouts: Timeouts,
}
impl Config {
    /// Samsung SFR defaults for the selected processor.
    #[must_use]
    pub const fn new(block: Block) -> Self {
        Self {
            block,
            version: block.version(),
            interrupts: Layout::Samsung,
            timeouts: Timeouts::LINUX,
        }
    }
    /// Shared command-engine profile for a single frame.
    #[must_use]
    pub const fn queue(self) -> q::Config {
        q::Config {
            version: self.version,
            enabled: self.interrupts.enabled(self.block),
            fatal: self.interrupts.fatal(self.block),
            groups: 255,
            max_frames: 1,
            addressing: Some(Addressing::Bits32),
            loader_gate: Some(regs::LOADER),
            vertical_blank: false,
            auto_clock: false,
            timeouts: self.timeouts,
        }
    }
}
