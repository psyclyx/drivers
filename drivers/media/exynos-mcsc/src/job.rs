//! Whole-frame validation, port arbitration and storage binding.
use crate::{Compression, Format, Invalid, Pixel, Result, Scale, Unsupported, error::queue};
use blit::{Access, Address, Layout, Plan, Rect, Storage};
use hw::{BusAddr, DmaBuffer};
use pablo_cmdq::{self as q, Frame, Paths, detail::Detail};

/// What supplies the input FIFO.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum Source {
    /// Wait for one external frame per batch slot.
    Upstream,
    /// Internal incrementing test data with a starting byte.
    Incrementing(u8),
    /// External low-frequency stream with a one-line VOTF service.
    /// The single-frame 8-bit detail plane must remain pinned until
    /// both sides are idle. Output crop coordinates are relative to
    /// the reconstructed, high-resolution raster.
    Recompose {
        /// Shared extents. The live input must match the low raster.
        detail: Detail,
        /// Start of the common detail mapping in this DMA pool.
        address: Address,
        /// 12-bit Q10 contribution. Unity is 1024.
        weight: u16,
    },
}
/// Incoming 10-bit stream. The input crop belongs to each scaler.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct Input {
    /// Width in pixels.
    pub width: u32,
    /// Line count.
    pub height: u32,
    /// Luma-only input. All outputs must then use [Pixel::Gray8].
    pub mono: bool,
    /// FIFO source.
    pub source: Source,
}
impl Input {
    /// Receive a live raster plus an external RGBP detail plane.
    /// Arm the scaler before starting the producer.
    #[must_use]
    pub const fn recompose(detail: Detail, address: Address, weight: u16) -> Self {
        let [width, height] = detail.low();
        Self {
            width,
            height,
            mono: false,
            source: Source::Recompose {
                detail,
                address,
                weight,
            },
        }
    }

    fn raster(self, count: usize) -> Result<[u32; 2]> {
        let live = [self.width, self.height];
        let Source::Recompose { detail, weight, .. } = self.source else {
            return Ok(live);
        };
        if count != 1 {
            return Err(Invalid::Count.into());
        }
        if self.mono {
            return Err(Unsupported::Format.into());
        }
        if weight >= 4096 {
            return Err(Invalid::Weight.into());
        }
        if detail.low() != live {
            return Err(Invalid::Geometry.into());
        }
        Ok(detail.high())
    }

    /// Ordinary external 10-bit YUV 4:2:2 raster.
    #[must_use]
    pub const fn new(width: u32, height: u32) -> Self {
        Self {
            width,
            height,
            mono: false,
            source: Source::Upstream,
        }
    }
}
/// Writeback mirroring. Filters operate before mirroring.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
#[repr(u32)]
pub enum Flip {
    /// Preserve scan order.
    None = 0,
    /// Reverse columns.
    X = 1,
    /// Reverse rows.
    Y = 2,
    /// Reverse rows and columns.
    Both = 3,
}
impl Flip {
    /// Decode a hardware field.
    #[inline]
    pub const fn from_raw(value: u32) -> Option<Self> {
        Some(match value {
            0 => Self::None,
            1 => Self::X,
            2 => Self::Y,
            3 => Self::Both,
            _ => return None,
        })
    }
}

/// Per-port brightness, contrast, hue and saturation adjustments.
/// Gains have ten fractional bits. Clamps use 10-bit sample units.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct Bchs {
    /// Brightness offset.
    pub offset: u16,
    /// Unsigned 14-bit luma multiplier.
    pub gain: u16,
    /// Signed 15-bit, row-major chroma matrix.
    pub chroma: [i16; 4],
    /// Minimum and maximum luma.
    pub luma_limits: [u16; 2],
    /// Minimum and maximum chroma.
    pub chroma_limits: [u16; 2],
}
impl Bchs {
    /// Unity gain, full 10-bit output.
    pub const FULL: Self = Self {
        offset: 0,
        gain: 1024,
        chroma: [1024, 0, 0, 1024],
        luma_limits: [0, 1023],
        chroma_limits: [0, 1023],
    };
    /// Unity gain with studio-range clipping. See `is_hw_bchs_clamp`.
    pub const STUDIO: Self = Self {
        luma_limits: [64, 940],
        chroma_limits: [64, 960],
        ..Self::FULL
    };
    /// Check field ranges and ordered clip intervals.
    pub fn validate(self) -> Result<()> {
        let limits = |[lo, hi]: [u16; 2]| lo <= hi && hi < 1024;
        if self.offset >= 1024
            || self.gain >= 16384
            || self.chroma.iter().any(|&v| !(-16384..16384).contains(&v))
            || !limits(self.luma_limits)
            || !limits(self.chroma_limits)
        {
            return Err(Invalid::Color.into());
        }
        Ok(())
    }
}
/// One independently cropped, scaled and formatted writeback port.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct Output<'a> {
    /// Hardware channel, zero through four.
    pub port: u8,
    /// Visible region of the original input.
    pub crop: Rect,
    /// Destination width.
    pub width: u32,
    /// Destination height.
    pub height: u32,
    /// Packing, stride and compression.
    pub format: Format,
    /// One independent write lease for each batch slot.
    pub buffers: &'a [Storage],
    /// Optional color adjustment before output quantization.
    pub color: Option<Bchs>,
    /// Mirroring on writeback.
    pub flip: Flip,
    /// Constant alpha for RGB writeback.
    pub alpha: u8,
    /// Enable hardware flow control to an external consumer.
    /// W3 can run alone or together with W4.
    pub hwfc: bool,
}
impl<'a> Output<'a> {
    /// Opaque output without mirror, color adjustment or flow control.
    #[must_use]
    pub const fn new(
        port: u8,
        crop: Rect,
        width: u32,
        height: u32,
        format: Format,
        buffers: &'a [Storage],
    ) -> Self {
        Self {
            port,
            crop,
            width,
            height,
            format,
            buffers,
            color: None,
            flip: Flip::None,
            alpha: 255,
            hwfc: false,
        }
    }
    /// Storage required for each member of this batch.
    pub fn layout(&self) -> Result<Layout> {
        self.format.layout(self.port, self.width, self.height)
    }
}
/// A single stream and one to five outputs with the same batch length.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct Job<'a> {
    /// Sequence number common to every entry.
    pub id: u16,
    /// Input raster and source.
    pub input: Input,
    /// Distinct destination ports in any order.
    pub outputs: &'a [Output<'a>],
}
impl Job<'_> {
    /// Validate all geometry, formats and port-sharing rules. Return the
    /// required layout at each active port index, independent of view order.
    pub fn layouts(&self) -> Result<[Option<Layout>; 5]> {
        Ok(Command::new(*self)?.ports.map(|p| p.map(|v| v.layout)))
    }
    /// Exact allocation for the C-loader representation.
    pub fn loader_bytes(&self) -> Result<usize> {
        q::loader_bytes(&Command::new(*self)?).map_err(queue)
    }
}
pub(crate) struct Command<'a> {
    pub(crate) job: Job<'a>,
    pub(crate) count: u8,
    pub(crate) ports: [Option<Port<'a>>; 5],
    pub(crate) sram: u32,
    pub(crate) detail_address: BusAddr,
}
pub(crate) struct Port<'a> {
    pub(crate) output: &'a Output<'a>,
    pub(crate) scale: Scale,
    pub(crate) layout: Layout,
    pub(crate) addresses: [[BusAddr; 4]; 8],
    pub(crate) flow: Option<Flow>,
}
/// Hardware flow control counts active bytes, independently of pitch.
#[derive(Debug, Clone, Copy)]
pub(crate) struct Flow {
    pub(crate) control: u32,
    pub(crate) rows: [u32; 3],
    pub(crate) totals: [u32; 3],
}
impl Flow {
    pub(crate) fn new(o: &Output<'_>) -> Result<Self> {
        let p = o.format.pixel;
        if !matches!(o.port, 3 | 4) || !matches!(p,Pixel::Yuv(y) if (y as u32)<=9) {
            return Err(Unsupported::Flow.into());
        }
        let rows = p.rows(o.width)?;
        let mut totals = [0; 3];
        let mut planes = 0;
        for (i, row) in rows.into_iter().enumerate() {
            if row >= 1 << 15 {
                return Err(Invalid::Geometry.into());
            }
            planes += u32::from(row != 0);
            let height = if i != 0 && p.subsample() {
                o.height / 2
            } else {
                o.height
            };
            totals[i] = row * height;
            if totals[i] >= 1 << 28 {
                return Err(Invalid::Geometry.into());
            }
        }
        let base = u32::from(o.port) * 8;
        let control = planes
            | (base << 4)
            | ((base + 2) << 12)
            | ((base + 4) << 20)
            | (u32::from(p.subsample()) << 28);
        Ok(Self {
            control,
            rows,
            totals,
        })
    }
}
impl<'a> Command<'a> {
    pub(crate) fn new(job: Job<'a>) -> Result<Self> {
        let input = job.input;
        let n = job.outputs.first().ok_or(Invalid::Port)?.buffers.len();
        if !(1..=8).contains(&n) {
            return Err(Invalid::Count.into());
        }
        let raster = input.raster(n)?;
        let mut ports = [const { None }; 5];
        let mut compressed = [0; 2];
        let mut hwfc = 0;
        for o in job.outputs {
            let index = usize::from(o.port);
            if index >= ports.len() || ports[index].is_some() {
                return Err(Invalid::Port.into());
            }
            if o.buffers.len() != n {
                return Err(Invalid::Count.into());
            }
            if input.mono && o.format.pixel != Pixel::Gray8 {
                return Err(Unsupported::Format.into());
            }
            if let Some(c) = o.color {
                c.validate()?;
            }
            let scale = Scale::new(raster, o.crop, o.port, [o.width, o.height])?;
            let layout = o.layout()?;
            if o.format.compression != Compression::None {
                compressed[index] = o.width.next_multiple_of(32);
            }
            let flow = if o.hwfc {
                hwfc |= 1 << index;
                Some(Flow::new(o)?)
            } else {
                None
            };
            ports[index] = Some(Port {
                output: o,
                scale,
                layout,
                addresses: [[BusAddr(0); 4]; 8],
                flow,
            });
        }
        if hwfc == 1 << 4 {
            return Err(Unsupported::Flow.into());
        }
        if compressed[0] + compressed[1] > 9216 {
            return Err(Invalid::Sram.into());
        }
        let sram = if compressed[1] > 0 { compressed[0] } else { 0 };
        Ok(Self {
            job,
            count: n as u8,
            ports,
            sram,
            detail_address: BusAddr(0),
        })
    }
    pub(crate) const fn frame(&self) -> Frame {
        Frame {
            id: self.job.id,
            count: self.count,
            paths: Paths {
                input: [true, false],
                output: [false; 2],
                synchronize: !matches!(self.job.input.source, Source::Incrementing(_)),
            },
        }
    }
    pub(crate) fn bind<D: DmaBuffer, const N: usize>(
        &mut self,
        plan: &mut Plan<'_, D, N, 1>,
    ) -> Result<()> {
        if let Source::Recompose {
            detail, address, ..
        } = self.job.input.source
        {
            self.detail_address = plan
                .bind(address, detail.bytes(), 16, Access::Read)
                .map_err(Invalid::Buffer)?
                .addr;
        }
        for p in self.ports.iter_mut().flatten() {
            for (addr, &storage) in p.addresses.iter_mut().zip(p.output.buffers) {
                *addr = plan
                    .image(storage, p.layout, Access::Write)
                    .map_err(Invalid::Buffer)?
                    .segments
                    .map(|s| s.addr);
            }
        }
        Ok(())
    }
}
