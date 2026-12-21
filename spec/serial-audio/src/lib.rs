//! Signal timing, frame geometry and slot assignments for serial audio.
//!
//! A [`Frame`] describes one physical pair of data lines sharing a bit
//! clock and a frame clock. Data directions are relative to each
//! [`Endpoint`]. [`Link::check`] validates the complete set of participants
//! on the pair. Multiple serial data pins are checked separately.
//!
//! linux: sound/soc/soc-dai.c snd_soc_dai_set_tdm_slot and
//! sound/soc/soc-utils.c snd_soc_tdm_params_to_bclk.
#![no_std]
#![forbid(unsafe_code)]
#![warn(missing_docs)]

mod link;
#[cfg(kani)]
mod proofs;
mod samples;
pub use link::{Endpoint, Idle, Link};

/// Framing or interconnection error.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Error {
    /// Invalid sample rate, width, slot count or synchronization signal.
    Geometry,
    /// Bit clock exceeds a 32-bit frequency.
    Clock,
    /// Slot outside the frame or assigned twice in a single direction.
    Slot,
    /// An offset is not a whole number of bytes.
    Alignment,
    /// A frame exceeds the provided storage.
    Length,
    /// Sample does not fit its signed word.
    Sample,
    /// Endpoints disagree on clock, phase or frame geometry.
    Timing,
    /// No clock source or more than one.
    Provider,
    /// Multiple drivers on the same data slot.
    Contention,
    /// An input slot has no corresponding output.
    Undriven,
}

/// Result of a frame or signal check.
pub type Result<T> = core::result::Result<T, Error>;

/// Frame clock shape.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Sync {
    /// Stereo word select with a left channel starting at a falling edge.
    I2s,
    /// Positive one-bit pulse.
    Bit,
    /// Positive one-slot pulse.
    Slot,
    /// Long frame pulse.
    Long,
}

/// Serial port clocking as seen at the pins.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Timing {
    /// Frame synchronization signal before polarity inversion.
    pub sync: Sync,
    /// Bit clocks between the sync transition and the first data bit.
    pub delay: u8,
    /// Sample at the falling BCLK edge.
    pub invert_bit: bool,
    /// Reverse the normal frame clock polarity.
    pub invert_frame: bool,
}

impl Timing {
    /// Standard stereo I²S, left channel first.
    pub const I2S: Self = Self {
        sync: Sync::I2s,
        delay: 1,
        invert_bit: false,
        invert_frame: false,
    };
    /// TDM with a one-clock delay.
    pub const DSP_A: Self = Self {
        sync: Sync::Bit,
        ..Self::I2S
    };
    /// TDM without a delay.
    pub const DSP_B: Self = Self {
        delay: 0,
        ..Self::DSP_A
    };
    /// Apply bit and frame clock polarity.
    pub const fn polarity(mut self, invert_bit: bool, invert_frame: bool) -> Self {
        self.invert_bit = invert_bit;
        self.invert_frame = invert_frame;
        self
    }
}
/// Validated physical geometry. The maximum slot index is 63.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Frame {
    timing: Timing,
    rate: u32,
    slots: u8,
    width: u8,
}
impl Frame {
    /// Define the number of physical slots per frame and bit clocks per
    /// slot. These include unused positions and any per-word padding.
    pub const fn new(timing: Timing, rate: u32, slots: u8, width: u8) -> Result<Self> {
        if rate == 0
            || slots == 0
            || slots > 64
            || width == 0
            || width > 64
            || timing.delay > 2
            || (matches!(timing.sync, Sync::I2s) && (slots != 2 || timing.delay != 1))
        {
            return Err(Error::Geometry);
        }
        let frame = Self {
            timing,
            rate,
            slots,
            width,
        };
        if rate.checked_mul(frame.bits() as u32).is_none() {
            return Err(Error::Clock);
        }
        Ok(frame)
    }
    /// Data delay, sync shape and polarities.
    pub const fn timing(self) -> Timing {
        self.timing
    }
    /// Frames per second.
    pub const fn rate(self) -> u32 {
        self.rate
    }
    /// Physical slots per frame.
    pub const fn slots(self) -> u8 {
        self.slots
    }
    /// Bit clocks per slot.
    pub const fn width(self) -> u8 {
        self.width
    }
    /// Total bit clocks per frame, including padding.
    pub const fn bits(self) -> u16 {
        self.slots as u16 * self.width as u16
    }
    /// Minimum storage for one bit-packed frame.
    pub const fn bytes(self) -> usize {
        (self.bits() as usize).div_ceil(8)
    }
    /// Bit clock frequency in Hz.
    pub const fn bclk(self) -> u32 {
        self.rate * self.bits() as u32
    }
    /// Check that a nonempty word fits the slot.
    pub const fn fits(self, word: u8) -> bool {
        word != 0 && word <= self.width
    }
    /// Bitmap of every physical slot, including inactive ones.
    pub const fn mask(self) -> u64 {
        u64::MAX >> (64 - self.slots)
    }
    /// Bit position of a slot's MSB, relative to the first data bit.
    pub const fn offset(self, slot: u8) -> Result<u16> {
        if slot >= self.slots {
            return Err(Error::Slot);
        }
        Ok(slot as u16 * self.width as u16)
    }
    /// Exact byte position. Fails when the first bit would share a byte
    /// with the preceding slot.
    pub fn byte_offset(self, slot: u8) -> Result<u16> {
        let offset = self.offset(slot)?;
        if !offset.is_multiple_of(8) {
            return Err(Error::Alignment);
        }
        Ok(offset / 8)
    }
    /// Add one distinct physical slot to a bitmap.
    pub const fn add(self, mask: u64, slot: u8) -> Result<u64> {
        if mask & !self.mask() != 0 || slot >= self.slots || mask & (1 << slot) != 0 {
            return Err(Error::Slot);
        }
        Ok(mask | 1 << slot)
    }
    /// Construct a bitmap from distinct channel positions. The first slot
    /// occupies bit zero. An empty iterator disables the direction.
    pub fn bitmap(self, slots: impl IntoIterator<Item = u8>) -> Result<u64> {
        slots
            .into_iter()
            .try_fold(0, |mask, slot| self.add(mask, slot))
    }
}
