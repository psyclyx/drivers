//! MCFP 10.1 motion-compensated temporal noise reduction.
//!
//! linux: `is-hw-mcfp.c`, `__is_hw_mcfp_set_dma_cmd`, `is_hw_mcfp_set_config`
//! and `is-hw-api-mcfp-v10_1.c`. Prepare a history image, then compute
//! weights against that image, then alternate two image and weight sets.
//! Input 0 and input 1 fetch the same reference from independent readers.
//! The caller selects completed references, motion estimation results and
//! calibration. Keep those references across a skipped history update.
//! Start over at prepare after a change in stream geometry or precision.

use crate::{
    Image, Input, Invalid, Output, Plane, Result, Size, Table, Unsupported,
    dma::{Channels, Resolver},
    program::{fifo, paths},
    regs::mcfp as r,
    tuning,
};
use blit::{Access, Address};
use hw::Reg;
use pablo_cmdq::{self as q, Paths, Sink};

pub(crate) const GATES: &[Reg<u32>] = &[
    r::READ,
    r::READ.at(1, 0x200),
    r::MOTION,
    r::SATURATION,
    r::DRC,
    r::DRC.at(1, 0x200),
    r::PREVIOUS,
    r::PREVIOUS.at(1, 0x200),
    r::PREVIOUS.at(2, 0x200),
    r::PREVIOUS.at(3, 0x200),
    r::WEIGHTS,
    r::WRITE,
    r::WRITE.at(1, 0x200),
    r::UPDATE,
];

/// Temporal weight precision, one weight per 2×2 pixels.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum Weights {
    /// Two four-bit weights per byte.
    Nibbles,
    /// One eight-bit weight per byte.
    Bytes,
}
impl Weights {
    /// Weight transfers are rounded to whole 16-bit words.
    #[must_use]
    pub const fn plane(self, size: Size) -> Plane {
        let per_word = match self {
            Self::Nibbles => 4,
            Self::Bytes => 2,
        };
        Plane::bytes_per_line(
            (size.width() / 2).div_ceil(per_word) * 2,
            size.height() / 2,
            false,
        )
    }
}

/// Inter-frame motion vectors in the GEOMATCH reader layout.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct Motion {
    /// Base of the four-byte-per-vector map.
    pub at: Address,
    /// Horizontal shift applied to the 32-pixel reference grid. Valid through 2.
    pub x: u8,
    /// Vertical shift applied to the 16-pixel reference grid. Valid through 3.
    pub y: u8,
}
impl Motion {
    /// Vector rows are tight even for a partial final block.
    pub fn plane(self, size: Size) -> Result<Plane> {
        if self.x > 2 || self.y > 3 {
            return Err(Invalid::Scale.into());
        }
        let [w, h] = size.dimensions();
        Ok(Plane::bytes_per_line(
            4 * w.div_ceil(32 << self.x),
            h.div_ceil(16 << self.y),
            true,
        ))
    }
}

/// Local dynamic range maps for successive frames.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct Distribution {
    /// Current frame distribution.
    pub current: Address,
    /// History image distribution.
    pub previous: Address,
}
impl Distribution {
    /// One four-byte entry at each 16-pixel boundary including the origin.
    #[must_use]
    pub const fn plane(size: Size) -> Plane {
        Plane::bytes_per_line(4 * (size.width() / 16 + 1), size.height() / 16 + 1, false)
    }
}

/// Temporal mixer phase and required history buffers.
///
/// An updated history image is the memory destination in [`Frame::output`].
/// Use [`Output::Live`] when bypassing or preserving history. Use
/// [`Output::Both`] for concurrent streaming and history updates.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum Mode {
    /// Disable history DMA and route the current image to the live output.
    Bypass,
    /// Write the initial history image.
    Prepare,
    /// Mix against an image and initialize its weight history.
    First {
        /// Completed history image.
        previous: Image,
        /// Destination for the new weight map.
        update: Address,
    },
    /// Mix against an image and its weight map.
    Normal {
        /// Completed history image.
        previous: Image,
        /// Completed weight map for that image.
        weights: Address,
        /// Destination weight map. Omit together with memory output
        /// to use the current references again on the next frame.
        update: Option<Address>,
    },
}
impl Mode {
    const fn previous(self) -> Option<Image> {
        match self {
            Self::First { previous, .. } | Self::Normal { previous, .. } => Some(previous),
            Self::Prepare | Self::Bypass => None,
        }
    }
    const fn update(self) -> Option<Address> {
        match self {
            Self::First { update, .. } => Some(update),
            Self::Normal { update, .. } => update,
            Self::Prepare | Self::Bypass => None,
        }
    }
    const fn code(self) -> u32 {
        match self {
            Self::Bypass | Self::Prepare => 0,
            Self::First { .. } => 1,
            Self::Normal { .. } => 2,
        }
    }
}

/// Full-frame current input, optional live output and temporal references.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct Frame {
    /// Active region for current and reference data.
    pub size: Size,
    /// Current frame.
    pub input: Input,
    /// Clean live image and/or next history image.
    pub output: Output,
    /// Mixer phase.
    pub mode: Mode,
    /// History weight format.
    pub weights: Weights,
    /// Optional vectors for geometry matching against the reference.
    pub motion: Option<Motion>,
    /// Optional current and history distribution maps for the mixer.
    pub drc: Option<Distribution>,
    /// One saturation bit per pixel when reading the current frame from memory.
    pub saturation: Option<Address>,
}
impl Frame {
    /// Start with a live output and history processing bypassed.
    #[must_use]
    pub const fn new(size: Size, input: Input) -> Self {
        Self {
            size,
            input,
            output: Output::Live,
            mode: Mode::Bypass,
            weights: Weights::Bytes,
            motion: None,
            drc: None,
            saturation: None,
        }
    }

    /// Current frame saturation reader geometry.
    #[must_use]
    pub const fn saturation_plane(self) -> Plane {
        Plane::bytes_per_line(self.size.width().div_ceil(8), self.size.height(), false)
    }

    pub(crate) fn history(&self) -> Result<()> {
        let write = self.output.image();
        let read = self.mode.previous();
        let expected = self.mode == Mode::Prepare || self.mode.update().is_some();
        if expected != write.is_some()
            || (read.is_none() && (self.motion.is_some() || self.drc.is_some()))
        {
            return Err(Invalid::History.into());
        }
        if read.is_some_and(|i| !i.packing.packed()) || write.is_some_and(|i| !i.packing.packed()) {
            return Err(Unsupported::Format.into());
        }
        if let (Some(a), Some(b)) = (read, write)
            && a.packing != b.packing
        {
            return Err(Invalid::History.into());
        }
        Ok(())
    }

    pub(crate) fn bind(&self, channels: &mut Channels, plan: &mut impl Resolver) -> Result<Paths> {
        self.history()?;
        if let Some(image) = self.input.image() {
            channels.pair(plan, r::READ, self.size, image, Access::Read)?;
        }
        if let Some(image) = self.output.image() {
            channels.pair(plan, r::WRITE, self.size, image, Access::Write)?;
        }
        if let Some(image) = self.mode.previous() {
            channels.pair(plan, r::PREVIOUS, self.size, image, Access::Read)?;
            channels.pair(
                plan,
                r::PREVIOUS.at(2, 0x200),
                self.size,
                image,
                Access::Read,
            )?;
        }
        if let Some(m) = self.motion {
            channels.plane(plan, r::MOTION, m.at, m.plane(self.size)?, Access::Read)?;
        }
        if let Some(at) = self.saturation {
            if self.input.live() {
                return Err(Invalid::Route.into());
            }
            channels.plane(
                plan,
                r::SATURATION,
                at,
                self.saturation_plane(),
                Access::Read,
            )?;
        }
        if let Some(d) = self.drc {
            for (i, at) in [d.current, d.previous].into_iter().enumerate() {
                channels.plane(
                    plan,
                    r::DRC.at(i, 0x200),
                    at,
                    Distribution::plane(self.size),
                    Access::Read,
                )?;
            }
        }
        let weights = self.weights.plane(self.size);
        if let Mode::Normal { weights: at, .. } = self.mode {
            channels.plane(plan, r::WEIGHTS, at, weights, Access::Read)?;
        }
        if let Some(at) = self.mode.update() {
            channels.plane(plan, r::UPDATE, at, weights, Access::Write)?;
        }
        Ok(paths(self.input.live(), self.output.live()))
    }

    pub(crate) fn program(&self, out: &mut impl Sink, tables: &[Table<'_>]) -> q::Result<()> {
        let live = self.input.live();
        fifo(
            out,
            live,
            self.output.live(),
            0x18 | u32::from(live),
            0x38,
            46,
        )?;
        out.write(r::NR, 0)?;
        out.write(r::NR_INPUT, 0)?;
        out.write(r::NR_CONFIG, 0x0a)?;
        out.consecutive(r::NR_BLANK, &[32, 46])?;
        out.write(r::LIVE, if live { 0x11 } else { 0 })?;
        out.consecutive(r::SIZE, &self.size.dimensions())?;
        out.write(r::FIRST, 0)?;
        out.write(r::SHARE, 1)?;
        let image = self.mode.previous().or_else(|| self.output.image());
        let shift = image.map_or(0, |i| 12 - i.packing.precision());
        let wgt = if self.weights == Weights::Nibbles {
            4
        } else {
            0
        };
        let fields = [u32::from(shift == 0), shift, u32::from(wgt == 0), wgt];
        for i in [0, 4] {
            out.consecutive(r::SHIFT_IN.at(i, 4), &fields)?;
        }
        for reg in [r::EXPAND, r::COLOR, r::GAMMA, r::INVERSE, r::REDUCE] {
            out.write(reg, 1)?;
        }
        tuning::emit(out, tables)?;
        for paired in [r::LIVE_BYPASS, r::DMA_BYPASS] {
            out.write(paired, 1)?;
            out.write(paired.at(1, 0x10), 1)?;
        }
        self.mix(out)
    }

    fn mix(&self, out: &mut impl Sink) -> q::Result<()> {
        let size = self.size.reversed();
        let [w, h] = self.size.dimensions();
        let (x, y) = self
            .motion
            .map_or((0, 0), |m| (u32::from(m.x), u32::from(m.y)));
        let mv = w.div_ceil(32 << x) | (h.div_ceil(16 << y) << 16);
        let grid = w.div_ceil(32) | (h.div_ceil(16) << 16);
        let motion = self.motion.is_some();
        let previous = self.mode.previous().is_some();
        out.consecutive(
            r::GEOMATCH,
            &[u32::from(previous), u32::from(!motion), u32::from(motion)],
        )?;
        out.write(
            r::WEIGHT_ENABLE,
            u32::from(matches!(self.mode, Mode::Normal { .. })),
        )?;
        out.write(r::VECTORS, 0)?;
        out.consecutive(
            r::GEOMETRY,
            &[size, 0, size, size, 0, size, 0, x | (y << 2), mv, grid, 1],
        )?;
        out.consecutive(r::MIXER, &[u32::from(self.mode != Mode::Bypass), 0])?;
        out.write(r::MODE, self.mode.code())?;
        out.consecutive(r::SENSOR, &[w, h])?;
        out.consecutive(r::SCALE, &[x, y])?;
        out.consecutive(r::FUSION, &[0, w | (h << 15)])?;
        out.consecutive(r::STITCH, &[0, w | (h << 15)])
    }
}
