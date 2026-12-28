//! Block rows and register programs.
use crate::{Invalid, Result, regs as r};
use cdm::{Builder, Command};
use hw::{
    Bound, Reg,
    time::{ms, us},
};

/// Register window of either block.
pub const WINDOW: u32 = 0x1000;

/// The two JPEG blocks.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum Block {
    /// `qcom,cam_jpeg_enc_780`: baseline encoder with a scaler in front.
    Encoder,
    /// `qcom,cam_jpeg_dma_780`: scaler from memory to memory.
    Dma,
}
/// Register row of a block.
#[derive(Debug, Clone, Copy)]
pub(crate) struct Row {
    pub version: Reg<u32>,
    pub reset: Reg<u32>,
    pub command: Reg<u32>,
    pub mask: Reg<u32>,
    pub clear: Reg<u32>,
    pub status: Reg<u32>,
    /// Reset command word.
    pub reset_all: u32,
    /// Stop command word. One starts both blocks.
    pub stop: u32,
    /// Interrupts wanted during a pass.
    pub running: u32,
    pub done: u32,
    pub reset_done: u32,
    pub stop_done: u32,
    pub errors: u32,
}
impl Block {
    pub(crate) const fn row(self) -> Row {
        match self {
            Self::Encoder => Row {
                version: r::ENC_VERSION,
                reset: r::ENC_RESET,
                command: r::ENC_COMMAND,
                mask: r::ENC_IRQ_MASK,
                clear: r::ENC_IRQ_CLEAR,
                status: r::ENC_IRQ_STATUS,
                reset_all: 0x2003_20d3,
                stop: 2,
                running: u32::MAX,
                done: 1,
                reset_done: 1 << 28,
                stop_done: 1 << 27,
                // CAM_JPEG_HW_MASK_COMP_ERR: bits 19 to 26 and 29.
                errors: 0x27f8_0000,
            },
            Self::Dma => Row {
                version: r::DMA_VERSION,
                reset: r::DMA_RESET,
                command: r::DMA_COMMAND,
                mask: r::DMA_IRQ_MASK,
                clear: r::DMA_IRQ_CLEAR,
                status: r::DMA_IRQ_STATUS,
                reset_all: 0x3_2083,
                stop: 4,
                // linux: cam_jpeg_dma_start_hw()
                running: 0x601,
                done: 1,
                reset_done: 1 << 10,
                stop_done: 1 << 9,
                errors: 0,
            },
        }
    }
    /// Whether the driver keeps this register to itself.
    #[must_use]
    pub const fn reserved(self, offset: u32) -> bool {
        match self {
            Self::Encoder => matches!(offset, 0 | 0x8 | 0x10 | 0x18 | 0x1c | 0x20),
            Self::Dma => matches!(offset, 0 | 0x8 | 0xc | 0x10 | 0x14 | 0x1c),
        }
    }
}

/// Register writes that describe one pass: formats, quantization and
/// Huffman tables, scaler and the DMA addresses of the caller's buffers.
/// Linux takes them as a finished command stream from user space, whose
/// contents no open source documents.
#[derive(Debug, Clone, Copy)]
pub struct Program<'a>(&'a [[u32; 2]]);
impl<'a> Program<'a> {
    /// Check offsets and values of `[byte offset, value]` pairs.
    pub fn new(block: Block, writes: &'a [[u32; 2]]) -> Result<Self> {
        if writes.is_empty() || writes.len() > usize::from(u16::MAX) {
            return Err(Invalid::Program.into());
        }
        for &[offset, _] in writes {
            if offset >= WINDOW || !offset.is_multiple_of(4) || block.reserved(offset) {
                return Err(Invalid::Register(offset).into());
            }
        }
        Ok(Self(writes))
    }
    /// The writes in order.
    #[must_use]
    pub const fn writes(&self) -> &'a [[u32; 2]] {
        self.0
    }
    /// Command words of [`Self::commands`].
    #[must_use]
    pub const fn words(&self) -> usize {
        2 + 2 * self.0.len()
    }
    /// Encode for the camera command dispatcher: a base change to the
    /// block's `reg-cam-base` and the writes. Returns the words used.
    pub fn commands(&self, base: u32, out: &mut [u32]) -> Result<usize> {
        let mut list = Builder::new(out);
        list.extend(&[Command::Base(base), Command::Random(self.0)])
            .map_err(|_| Invalid::Commands)?;
        Ok(list.finish().len())
    }
}

/// Bounded waits.
#[derive(Debug, Clone, Copy)]
pub struct Timeouts {
    /// Reset and stop, `CAM_JPEG_{ENC,DMA}_RESET_TIMEOUT`.
    pub control: Bound,
    /// One pass. Linux has no watchdog here, the caller of the request
    /// gives up instead.
    pub pass: Bound,
}
impl Timeouts {
    /// Kernel limits, and one second for a pass.
    pub const LINUX: Self = Self {
        control: Bound::new(ms(500), us(50)),
        pass: Bound::new(ms(1000), us(200)),
    };
    pub(crate) const fn valid(&self) -> bool {
        const fn good(b: Bound) -> bool {
            !b.poll.is_zero() || b.limit.is_zero()
        }
        good(self.control) && good(self.pass)
    }
}
