//! Checked composition geometry.
//! linux: g2d_validate_source_commands, g2d_set_taskctl_commands.
use crate::{
    Family, Format, Image, Invalid, Modifier, Pixel, Result, Unsupported, format::checked, hdr::Hdr,
};
use blit::{Access, Layout, Rect};
use scanout::{Alpha, Blend, Transform};

const EMPTY: Layout = Layout {
    pitch: [0; 4],
    bytes: [0; 4],
    offsets: [0; 4],
    align: [0; 4],
    total: 0,
};

/// Maximum source count including the optional dedicated background.
pub const LAYERS: usize = 5;
/// Coordinate step for an unscaled axis.
pub const ONE: u32 = 1 << 16;

/// Job manager priority in ascending service order.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
#[repr(u32)]
pub enum Priority {
    /// Background.
    Low = 0,
    /// Normal.
    Medium = 1,
    /// Latency-sensitive.
    High = 2,
    /// Highest arbitration class.
    Highest = 3,
}
impl Priority {
    /// Decode a hardware field.
    #[inline]
    pub const fn from_raw(value: u32) -> Option<Self> {
        Some(match value {
            0 => Self::Low,
            1 => Self::Medium,
            2 => Self::High,
            3 => Self::Highest,
            _ => return None,
        })
    }
}

/// Input layer in increasing z order.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Source {
    /// Memory-backed image.
    Image(Image),
    /// One constant ARGB8888 pixel.
    Solid(u32),
}

/// A layer contributes the intersection of its destination and the output crop.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Layer<'a> {
    /// Solid color or checked image storage.
    pub source: Source,
    /// Placement within the destination image.
    pub window: Rect,
    /// Source reflections then counterclockwise quarter turn.
    pub transform: Transform,
    /// Global opacity and per-pixel convention.
    pub blend: Blend,
    /// Fractional initial coordinates in units of 1/65536 pixel.
    pub phase: [u16; 2],
    /// Optional HDR transfer stages.
    pub hdr: Hdr<'a>,
}
impl Layer<'_> {
    const fn base(source: Source, window: Rect) -> Self {
        Self {
            source,
            window,
            transform: Transform::IDENTITY,
            blend: Blend {
                alpha: Alpha::Premultiplied,
                opacity: 255,
            },
            phase: [0; 2],
            hdr: Hdr::Bypass,
        }
    }
    /// Place an image over the preceding layers. The bottom layer copies
    /// its alpha field to the destination without blending.
    pub const fn image(image: Image, window: Rect) -> Self {
        Self::base(Source::Image(image), window)
    }
    /// Fill a rectangle. The input is premultiplied ARGB.
    pub const fn solid(color: u32, window: Rect) -> Self {
        Self::base(Source::Solid(color), window)
    }

    pub(crate) const fn crop(&self) -> Rect {
        match self.source {
            Source::Image(i) => i.crop,
            Source::Solid(_) => Rect::from_size(self.window.width(), self.window.height()),
        }
    }
    pub(crate) const fn format(&self) -> Format {
        match self.source {
            Source::Image(i) => i.format,
            Source::Solid(_) => Format::linear(Pixel::Argb8888),
        }
    }
    fn validate(self, family: Family, window: Rect) -> Result<Layout> {
        if window.intersect(&self.window) != Some(self.window) {
            return Err(Invalid::Geometry.into());
        }
        self.hdr.validate(family)?;
        match self.source {
            Source::Image(image) => {
                if self.blend.alpha == Alpha::Opaque {
                    image.format.pixel.opaque()?;
                }
                checked(family, &image, Access::Read)
            }
            Source::Solid(_) => {
                if self.transform != Transform::IDENTITY
                    || self.phase != [0; 2]
                    || self.hdr.active()
                {
                    return Err(Invalid::Layers.into());
                }
                Ok(EMPTY)
            }
        }
    }
}

/// One hardware command list. The lowest layer must cover the output crop.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Job<'a> {
    /// Memory destination with a global clip rectangle.
    pub target: Image,
    /// Sources ordered from bottom to top.
    pub layers: &'a [Layer<'a>],
    /// Scheduling priority.
    pub priority: Priority,
    /// Desired frame rate for resource planning.
    pub fps: u16,
}

/// Input step and phase-filter choices before rotation.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct Scale {
    /// Source samples per output pixel in Q14.16.
    pub x: u32,
    /// Source rows per output row in Q14.16.
    pub y: u32,
    /// Independent horizontal and vertical filter indices.
    pub luma: [u8; 2],
    /// Chroma filter indices for YCbCr inputs.
    pub chroma: [u8; 2],
}
impl Scale {
    /// Exact identity, with reset filter values.
    pub const IDENTITY: Self = Self {
        x: ONE,
        y: ONE,
        luma: [0; 2],
        chroma: [0; 2],
    };
    /// Whether scaling or fractional placement needs interpolation.
    pub const fn enabled(self, phase: [u16; 2]) -> bool {
        self.x != ONE || self.y != ONE || phase[0] != 0 || phase[1] != 0
    }
    /// Calculate a 16-bit fractional step with a fourfold reduction
    /// and eightfold expansion limit. Both endpoints must fit the IP.
    pub fn step(from: u32, to: u32) -> Result<u32> {
        if from == 0
            || to == 0
            || from > crate::MAX_DIMENSION
            || to > crate::MAX_DIMENSION
            || from > to * 4
            || to > from * 8
        {
            return Err(Unsupported::Scale.into());
        }
        Ok((from << 16) / to)
    }

    fn layer(layer: &Layer<'_>) -> Result<Self> {
        let crop = layer.crop();
        let (w, h) = layer.transform.size(layer.window);
        let x = Self::step(crop.width(), w)?;
        let y = Self::step(crop.height(), h)?;
        let filter = |v| exynos_color::Precision::Compositor.filter(v) as u8;
        // AOSP libacryl getChromaScaleFactor uses the Y step for 422.
        let chroma = match layer.format().pixel.index() {
            8 | 9 => [filter(x / 2), filter(y / 2)],
            11 => [filter(x), filter(y / 2)],
            _ => [0; 2],
        };
        Ok(Self {
            x,
            y,
            luma: [filter(x), filter(y)],
            chroma,
        })
    }
}

/// Fully validated surface, scale and traversal plan.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct Geometry {
    /// Target plane extents.
    pub target: Layout,
    /// Source plane extents in z order. Unused and fill entries are zero.
    pub sources: [Layout; LAYERS],
    /// Input scaler steps.
    pub scales: [Scale; LAYERS],
    /// Selected coefficient bank per layer.
    pub banks: [u8; LAYERS],
    /// Traversal flags.
    pub order: u32,
    /// Tile partition and split axis.
    pub split: u32,
    /// Hardware layer update mask.
    pub update: u32,
}

impl<'a> Job<'a> {
    /// Compose in normal priority at the supplied frame rate.
    pub const fn new(target: Image, layers: &'a [Layer<'a>], fps: u16) -> Self {
        Self {
            target,
            layers,
            fps,
            priority: Priority::Medium,
        }
    }

    /// Validate the complete frame without accessing a device or DMA mappings.
    pub fn geometry(&self, family: Family) -> Result<Geometry> {
        if self.fps == 0 {
            return Err(Invalid::Rate.into());
        }
        let target = checked(family, &self.target, Access::Write)?;
        let bottom = self.layers.first().ok_or(Invalid::Layers)?;
        let background = matches!(bottom.source, Source::Solid(_));
        let n = self.layers.len();
        if n > family.layers()
            || (!background && (n > 4 || matches!(self.target.format.modifier, Modifier::Sbwc(_))))
            || bottom.window.intersect(&self.target.crop) != Some(self.target.crop)
        {
            return Err(Invalid::Layers.into());
        }
        let (w, h) = (self.target.width, self.target.height);
        let canvas = Rect::from_size(w, h);
        let all = bottom.window == canvas;
        let mut sources = [EMPTY; LAYERS];
        let mut scales = [Scale::IDENTITY; LAYERS];
        let mut banks = [0; LAYERS];
        let mut pixels = [0u32; 2];
        let first = usize::from(family == Family::Zuma && background);
        for (i, l) in self.layers.iter().enumerate() {
            sources[i] = l.validate(family, canvas)?;
            if !all {
                let window = Image {
                    crop: l.window,
                    ..self.target
                };
                checked(family, &window, Access::Write)?;
            }
            banks[i] = i.saturating_sub(first) as u8;
            scales[i] = Scale::layer(l)?;
            let crop = l.crop();
            pixels[usize::from(l.transform.rotate)] += crop.width() * crop.height();
        }
        let vertical = pixels[1] > pixels[0];
        let walk = vertical && matches!(self.target.format.pixel.index(), 8 | 11);
        let order = u32::from(vertical) | (u32::from(walk) << 4);
        let split = if vertical && h > w {
            h >> 5
        } else {
            (1 << 16) | (w >> 5)
        };
        let update = ((1u32 << n) - 1) << family.first();
        Ok(Geometry {
            target,
            sources,
            scales,
            banks,
            order,
            split,
            update,
        })
    }
}
