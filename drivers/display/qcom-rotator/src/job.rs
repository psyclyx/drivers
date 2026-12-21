//! Validate complete jobs before touching the MMIO or DMA apertures.
//! linux: sde_rotator_verify_format and sde_hw_rotator_validate_entry.
use crate::{
    Capabilities, Config, Format, Invalid, MAX_DIMENSION, Mode, Pixel, Ratio, Result, Unsupported,
};
use blit::Layout;
use scanout::Transform;

/// One source or destination surface.
pub type Image = blit::Image<Format>;

/// Separate register DMA queues with independent completion counts.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
#[repr(u8)]
pub enum Queue {
    /// High priority or direct transport.
    High = 0,
    /// Low priority.
    Low = 1,
}
impl Queue {
    pub(crate) const BOTH: [Self; 2] = [Self::High, Self::Low];
    pub(crate) const fn index(self) -> usize {
        self as usize
    }
    pub(crate) const fn slot(self, sequence: u16) -> usize {
        self.index() * 8 + (sequence & 7) as usize
    }
}
/// Field selection for alternating-line storage. Field crop coordinates
/// are in field lines, while the source allocation retains its full height.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Default)]
pub enum Field {
    /// Read all lines.
    #[default]
    Frame,
    /// Read rows 0, 2, 4 and so on.
    Even,
    /// Read rows 1, 3, 5 and so on.
    Odd,
}
/// Stream-buffer start source after the register DMA list is armed.
/// The display owner supplies a matching MDP flush.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
#[repr(u8)]
pub enum Trigger {
    /// Start at the previous rotation completion.
    Done = 1,
    /// Register DMA engine trigger.
    RegisterDma = 2,
    /// Display hardware trigger.
    Display = 3,
}
/// Granted system-cache slice and stream-buffer protocol.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct Inline {
    /// System-cache slice ID.
    pub slice: u8,
    /// Write through to the output backing store.
    pub writeback: bool,
    /// Headroom in lines.
    pub headroom: u8,
    /// Start signal routed by the display owner.
    pub trigger: Trigger,
}
impl Inline {
    /// Display-triggered stream with Linux's 20-line headroom.
    pub const fn display(slice: u8) -> Self {
        Self {
            slice,
            writeback: false,
            headroom: 20,
            trigger: Trigger::Display,
        }
    }
}
/// One immutable frame request. Source reflection precedes clockwise
/// rotation. Hardware derives one isotropic scale from the two crops.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct Job {
    /// Fetch surface and crop.
    pub source: Image,
    /// Writeback surface and rectangle to update.
    pub destination: Image,
    /// Rotation and flips.
    pub transform: Transform,
    /// Optional alternating-line deinterlacing.
    pub field: Field,
    /// Frames per second for OT limits, shaping and resource votes.
    pub fps: u16,
    /// Estimated raw to compressed byte ratios for read and write.
    pub compression: [Ratio; 2],
    /// Explicit prefill bytes/s, zero for automatic shaping.
    pub prefill: u64,
    /// Stream-buffer handshake, if requested.
    pub inline: Option<Inline>,
}
impl Job {
    /// Whole-frame offline operation without reflection.
    pub const fn new(source: Image, destination: Image, fps: u16) -> Self {
        Self {
            source,
            destination,
            transform: Transform::IDENTITY,
            field: Field::Frame,
            fps,
            compression: [Ratio::ONE; 2],
            prefill: 0,
            inline: None,
        }
    }
    /// Check surfaces, transformation, field fetch and inline grant.
    pub fn check(&self, caps: Capabilities, cfg: &Config) -> Result<Geometry> {
        cfg.validate()?;
        self.geometry(caps, cfg)
    }
    pub(crate) fn geometry(&self, caps: Capabilities, cfg: &Config) -> Result<Geometry> {
        let (mut src, dst) = (self.source, self.destination);
        let (input, output) = (src.format, dst.format);
        let inline = self.inline.is_some();
        if !input.supported(caps, false, inline) || !output.supported(caps, true, inline) {
            return Err(Unsupported::Format.into());
        }
        if !input.compatible(output, self.transform.rotate) {
            return Err(Invalid::Pair.into());
        }
        if let Some(i) = self.inline {
            if cfg.mode != Mode::RegisterDma {
                return Err(Invalid::Inline.into());
            }
            if i.slice >= 32 || cfg.slices & (1 << i.slice) == 0 {
                return Err(Invalid::Cache.into());
            }
        }
        if self.fps == 0 || !self.compression.iter().all(|r| r.valid()) {
            return Err(Invalid::Rate.into());
        }
        let source = input.layout(src.width, src.height)?;
        let destination = output.layout(dst.width, dst.height)?;
        if self.field != Field::Frame {
            if input.modifier.tiled()
                || src.height & 1 != 0
                || source.pitch.iter().any(|p| *p > 0x7fff)
            {
                return Err(Invalid::Geometry.into());
            }
            src.height /= 2;
        }
        src.check(MAX_DIMENSION, input.pixel.subsampling())
            .map_err(|_| Invalid::Geometry)?;
        dst.check(MAX_DIMENSION, output.pixel.subsampling())
            .map_err(|_| Invalid::Geometry)?;
        let (x, y) = output.origin();
        if src.crop.width() > u32::from(cfg.line_width)
            || !dst.crop.x1.cast_unsigned().is_multiple_of(x)
            || !dst.crop.y1.cast_unsigned().is_multiple_of(y)
        {
            return Err(Invalid::Geometry.into());
        }
        let from = self.transform.size(src.crop);
        let to = (dst.crop.width(), dst.crop.height());
        let scale = downscale(caps.fractional(), output, from, to).ok_or(Unsupported::Scale)?;
        Ok(Geometry {
            source,
            destination,
            scale,
        })
    }
    pub(crate) const fn shape(&self) -> bool {
        self.inline.is_none()
            && self.fps <= 30
            && self.source.crop.width() * self.source.crop.height() >= 3840 * 2160
    }
    pub(crate) fn shaper(&self) -> u32 {
        if self.prefill != 0 {
            return (1 << 31) | (1 << 27) | self.prefill.div_ceil(19_200_000).min(255) as u32;
        }
        if !self.shape() {
            return 0;
        }
        let d = &self.destination;
        let n = d.crop.width() * d.crop.height();
        let p = d.format.pixel;
        let bytes = if p.subsampling() == (2, 2) {
            n * 3 / 2
        } else {
            n * p.bpp()
        };
        (1 << 31) | (bytes / 230_400).clamp(1, 255)
    }
}
/// Validated plane sizes and hardware scale factor.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct Geometry {
    /// Register-order source planes.
    pub source: Layout,
    /// Register-order destination planes.
    pub destination: Layout,
    /// Zero for unity, one for 3:2, otherwise a power of two.
    pub scale: u8,
}
pub(crate) fn downscale(
    fractional: bool,
    output: Format,
    (w, h): (u32, u32),
    (dw, dh): (u32, u32),
) -> Option<u8> {
    if dw == 0 || dh == 0 {
        return None;
    }
    if w == dw && h == dh {
        return Some(0);
    }
    if fractional && u64::from(dw) * 3 == u64::from(w) * 2 && u64::from(dh) * 3 == u64::from(h) * 2
    {
        return Some(1);
    }
    let n = w / dw;
    let max = if output.pixel == Pixel::Tp10 {
        2
    } else if output.compressed() {
        4
    } else {
        64
    };
    if n < 2 || n > max || !n.is_power_of_two() || w % dw != 0 || h % dh != 0 || h / dh != n {
        return None;
    }
    Some(n as u8)
}
