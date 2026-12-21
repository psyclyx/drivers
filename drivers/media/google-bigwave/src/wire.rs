//! Public portions of the register image. Linux bigo_io.h and
//! bigo_unlocked_ioctl in bigo.c. Offsets are dwords in image APIs.
use crate::{Fault, Invalid, Result, Unsupported, regs};
use video::Direction;

hw::flags! {
    /// Capability bits reported by BIGO_REG_CFG.
    pub struct Capabilities(u32) {
        /// H.264 path.
        H264=2,"H264";
        /// VP9 decoder.
        VP9D=3,"VP9D";
        /// VP9 encoder.
        VP9E=4,"VP9E";
        /// AV1 datapath.
        AV1=5,"AV1";
    }
}

hw::flags! {
    /// BIGO_REG_STAT control and interrupt fields.
    pub struct Status(u32) {
        /// Run the engine.
        ENABLE=0,"ENABLE";
        /// Select decode on Bigwave.
        MODE=1,"MODE";
        /// Hardware watchdog interrupt.
        IRQ_TIMEOUT=2,"IRQ_TIMEOUT";
        /// Bus error.
        IRQ_BUS_ERROR=3,"IRQ_BUS_ERROR";
        /// Completed frame.
        IRQ_FRAME_READY=4,"IRQ_FRAME_READY";
        /// Malformed stream or decoding fault.
        IRQ_DEC_ERROR=5,"IRQ_DEC_ERROR";
        /// Shared interrupt pending.
        IRQ=6,"IRQ";
        /// Read overflow.
        AXI_RD_OVERFLOW=9,"AXI_RD_OVERFLOW";
        /// Write overflow.
        AXI_WR_OVERFLOW=10,"AXI_WR_OVERFLOW";
        /// Outstanding reads.
        AXI_RD_PENDING=19,"AXI_RD_PENDING";
        /// Outstanding writes.
        AXI_WR_PENDING=20,"AXI_WR_PENDING";
    }
}

/// Select the documented revision-dependent status and bit-depth fields.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum Revision {
    /// BigOcean decode-only block.
    Ocean,
    /// Bigwave first stepping with CSR clock restriction.
    WaveA0,
    /// Bigwave encode/decode block.
    Wave,
}

impl Revision {
    /// Bit mask in FORMAT.
    pub const fn high_depth(self) -> u32 {
        match self {
            Self::Ocean => 1 << 17,
            Self::WaveA0 | Self::Wave => 1 << 21,
        }
    }
    /// Hardware clears these writable fields when the owner clears IRQ.
    pub const fn clear_mask(self) -> u32 {
        match self {
            Self::Ocean => Status::IRQ_MASK,
            _ => Status::IRQ_MASK | Status::MODE.0 | Status::CODING_MODE,
        }
    }
    /// Maximum permitted clock during control register access, in kHz.
    pub const fn clock_limit(self) -> u32 {
        match self {
            Self::WaveA0 => 166_000,
            _ => u32::MAX,
        }
    }
}
impl Status {
    /// Control bits selecting the coding mode.
    pub const CODING_MODE: u32 = 3 << 21;
    /// All interrupt latches, including the shared indicator.
    pub const IRQ_MASK: u32 = 31 << 2;
    /// Overflow transaction identifier.
    pub const OVERFLOW_ID: u32 = 255 << 23;
    /// Ongoing DMA, independent of the interrupt state.
    pub const PENDING: u32 = Self::ENABLE.0 | Self::AXI_RD_PENDING.0 | Self::AXI_WR_PENDING.0;
    /// Fields reserved for the owner, including the start bit.
    pub const OWNED: u32 = Self::PENDING
        | Self::IRQ_MASK
        | Self::AXI_RD_OVERFLOW.0
        | Self::AXI_WR_OVERFLOW.0
        | Self::OVERFLOW_ID;
    /// Error fields. The AXI pending bits are sampled again before retirement.
    pub const FAULTS: u32 = Self::IRQ_TIMEOUT.0
        | Self::IRQ_BUS_ERROR.0
        | Self::IRQ_DEC_ERROR.0
        | Self::AXI_RD_OVERFLOW.0
        | Self::AXI_WR_OVERFLOW.0;
    /// AXI client causing an overflow, when present.
    pub const fn overflow_id(self) -> Option<u8> {
        if self.0 & (Self::AXI_RD_OVERFLOW.0 | Self::AXI_WR_OVERFLOW.0) == 0 {
            None
        } else {
            Some((self.0 >> 23) as u8)
        }
    }
    /// Coding mode bits from the register compiler.
    pub const fn coding(self) -> u8 {
        ((self.0 >> 21) & 3) as u8
    }
    /// Select direction according to this revision.
    pub const fn direction(self, revision: Revision) -> Direction {
        if matches!(revision, Revision::Ocean) || self.0 & Self::MODE.0 != 0 {
            Direction::Decode
        } else {
            Direction::Encode
        }
    }
    /// Whether all engine and bus activity has stopped.
    pub const fn idle(self) -> bool {
        self.0 & Self::PENDING == 0
    }
    /// Value written by the hard interrupt acknowledgement path.
    pub const fn ack(self, revision: Revision) -> u32 {
        self.0 & !revision.clear_mask()
    }
    /// Value written to stop the engine and clear pending interrupts.
    pub const fn disable(self, revision: Revision) -> u32 {
        self.ack(revision) & !Self::ENABLE.0
    }
    /// Require frame-ready with a valid shared IRQ and no latched fault.
    pub fn check(self) -> Result<()> {
        if self.0 & Self::FAULTS != 0 || !self.contains(Self::IRQ | Self::IRQ_FRAME_READY) {
            return Err(Fault::Status(self.0).into());
        }
        Ok(())
    }
}

/// Device access for a bound DMA mapping.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
#[repr(u8)]
pub enum Access {
    /// Read-only for this device.
    Read = 1,
    /// Device writes.
    Write = 2,
    /// Device can read and write the same mapping.
    Both = 3,
}
impl Access {
    /// Whether the authority includes the requested access.
    pub const fn allows(self, want: Self) -> bool {
        (self as u8) & (want as u8) == want as u8
    }
}

/// Trusted register layout supplied alongside the codec compiler.
/// Unspecified fields are never written.
#[derive(Debug, Default, Clone, Copy, PartialEq, Eq)]
pub enum Field {
    /// Read-only or inaccessible word.
    #[default]
    Skip,
    /// Bit mask writable by the compiler.
    Value(u32),
    /// A DMA address injected by the driver.
    Pointer {
        /// Required access.
        access: Access,
        /// Required alignment in bytes.
        alignment: u32,
        /// Accept an unbound zero pointer.
        optional: bool,
    },
}
impl Field {
    /// Require a binding for this pointer.
    pub const fn address(access: Access, alignment: u32) -> Self {
        Self::Pointer {
            access,
            alignment,
            optional: false,
        }
    }
    /// Check a single rule against the known public register definitions.
    pub fn validate(self, index: u16) -> Result<()> {
        let i = index as usize;
        if i < regs::STAT || i == regs::AXI || i == regs::AXI + 1 {
            if self != Self::Skip {
                return Err(Invalid::Profile(index).into());
            }
            return Ok(());
        }
        if i == regs::STAT && !matches!(self,Self::Value(mask) if mask&Status::OWNED==0) {
            return Err(Invalid::Profile(index).into());
        }
        if i == regs::DEPTH && !matches!(self, Self::Value(_)) {
            return Err(Invalid::Profile(index).into());
        }
        if let Self::Pointer { alignment, .. } = self
            && !alignment.is_power_of_two()
        {
            return Err(Invalid::Profile(index).into());
        }
        Ok(())
    }
    /// Validate an original, unrelocated word.
    #[inline]
    pub fn check(self, index: u16, value: u32) -> Result<()> {
        let allowed = if let Self::Value(mask) = self {
            mask
        } else {
            0
        };
        if value & !allowed == 0 {
            Ok(())
        } else {
            Err(Invalid::Value(index).into())
        }
    }
}

/// Per-transaction workload inferred from a validated image.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct Work {
    /// Decode or encode.
    pub direction: Direction,
    /// Two bytes per sample in the clock load calculation.
    pub high_depth: bool,
    /// Private coding mode.
    pub coding: u8,
}

impl Work {
    /// Inspect the public words without exposing private controls.
    pub fn parse(revision: Revision, image: &[u32]) -> Result<Self> {
        if image.len() < usize::from(regs::MIN_WORDS) || image.len() > usize::from(u16::MAX) {
            return Err(Invalid::Length.into());
        }
        let status = Status(image[regs::STAT]);
        if status.0 & Status::OWNED != 0 {
            return Err(Invalid::Value(regs::STAT as u16).into());
        }
        if revision == Revision::Ocean && status.0 & (Status::MODE.0 | Status::CODING_MODE) != 0 {
            return Err(Unsupported::Revision.into());
        }
        Ok(Self {
            direction: status.direction(revision),
            high_depth: image[regs::DEPTH] & revision.high_depth() != 0,
            coding: status.coding(),
        })
    }
}
