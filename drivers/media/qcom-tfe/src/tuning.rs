//! Image processor configuration ranges from the register table in
//! `cam_tfe530.h`. Calibration and algorithm parameters belong to the
//! caller. No write can reach the decoder, interrupts or DMA registers.
use crate::{Controller, Invalid, Result, regs as r};
use hw::{Mmio, Reg};

/// Image processing and statistics register bank.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
#[repr(u8)]
pub enum Block {
    /// Channel gain.
    ChannelGain,
    /// Lens shading.
    LensShading,
    /// White balance and Bayer downsampling.
    WhiteBalance,
    /// Histogram.
    Histogram,
    /// Tintless Bayer grid.
    Tintless,
    /// Bayer autofocus.
    Focus,
    /// White balance grid.
    Awb,
    /// Exposure grid.
    Exposure,
    /// Raw output.
    Raw,
    /// Post-downsampling crop.
    Crop,
}
impl Block {
    /// Frontend bank order.
    pub const ALL: [Self; 10] = [
        Self::ChannelGain,
        Self::LensShading,
        Self::WhiteBalance,
        Self::Histogram,
        Self::Tintless,
        Self::Focus,
        Self::Awb,
        Self::Exposure,
        Self::Raw,
        Self::Crop,
    ];
    /// First configuration register and number of addressable dwords.
    #[must_use]
    pub const fn range(self) -> (Reg<u32>, usize) {
        match self {
            Self::ChannelGain => (r::IQ_CHANNEL_GAIN, 14),
            Self::LensShading => (r::IQ_LENS_ROLL_OFF, 10),
            Self::WhiteBalance => (r::IQ_WB_BDS, 54),
            Self::Histogram => (r::IQ_BHIST, 9),
            Self::Tintless => (r::IQ_TINTLESS_BG, 8),
            Self::Focus => (r::IQ_BAF, 45),
            Self::Awb => (r::IQ_AWB_BG, 7),
            Self::Exposure => (r::IQ_AEC_BG, 7),
            Self::Raw => (r::IQ_RAW_OUT, 10),
            Self::Crop => (r::IQ_CROP_POST_BDS, 10),
        }
    }
    /// Check an aligned frontend-relative byte offset.
    #[must_use]
    #[inline]
    pub fn contains(self, offset: u32) -> bool {
        let (base, count) = self.range();
        offset.is_multiple_of(4)
            && (base.offset..base.offset + count * 4).contains(&(offset as usize))
    }
}
/// Reject an entire program if any target lies outside an IQ bank.
pub fn validate(writes: &[[u32; 2]]) -> Result<()> {
    for &[offset, _] in writes {
        if !Block::ALL.iter().any(|b| b.contains(offset)) {
            return Err(Invalid::Tuning(offset).into());
        }
    }
    Ok(())
}
impl<M: Mmio, D> Controller<M, D> {
    /// Write checked processing parameters outside active capture.
    /// The next pixel-path update commits the new parameters.
    pub fn tune(&mut self, writes: &[[u32; 2]]) -> Result<()> {
        self.ready()?;
        if self.cfg.camif.is_none() {
            return Err(Invalid::Paths.into());
        }
        if !self.idle() {
            return Err(Invalid::Busy.into());
        }
        validate(writes)?;
        self.write_tuning(writes);
        Ok(())
    }
    pub(crate) fn write_tuning(&self, writes: &[[u32; 2]]) {
        for &[off, value] in writes {
            self.regs.write(Reg::new(off as usize), value);
        }
    }
}
