//! DMA layout and source restrictions, exynos_drm_dpp.c and
//! exynos_drm_format.h. Layout validation needs no register access.
use crate::{
    Error, Invalid, Result, Unsupported,
    hdr::Hdr,
    regs::{
        IDMA_AFBC_EN, IDMA_ALL_IRQ_CLEAR, IDMA_SBWC_EN, IDMA_SBWC_LOSSY, ODMA_ALL_IRQ_CLEAR,
        RCD_ALL_IRQ_CLEAR,
    },
};
use fb::Format as Rgb;
use scanout::{Format, Image, Layer, Rect, Transform};

/// Hardware resources of a single display channel.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Channel {
    /// RGB fetch with reflections, AFBC and scaling.
    Graphics(u8),
    /// Adds YUV, CSC, quarter turns and SBWC.
    Video(u8),
    /// Capture mixer output into memory.
    Writeback,
    /// Read an eight-bit round-corner mask.
    Corner,
}

impl Channel {
    pub(crate) const fn mask(self) -> u32 {
        match self {
            Self::Writeback => ODMA_ALL_IRQ_CLEAR,
            Self::Corner => RCD_ALL_IRQ_CLEAR,
            _ => IDMA_ALL_IRQ_CLEAR,
        }
    }
    /// Coefficient bank is shared by four channel IDs.
    #[must_use]
    pub const fn bank(self) -> Option<u8> {
        match self {
            Self::Graphics(id) | Self::Video(id) => Some(id / 4),
            _ => None,
        }
    }
    pub(crate) const fn writes(self) -> bool {
        matches!(self, Self::Writeback)
    }
}
/// AFBC superblock shape and RDMA_AFBC_PARAM encoding.
pub use afbc::Block as Afbc;

/// Samsung block compression parameters.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Sbwc {
    /// Encoded block size, two through six.
    pub block: u8,
    /// Enable lossy compression.
    pub lossy: bool,
    /// Use 32-byte payload alignment for ten-bit samples.
    pub align32: bool,
}

/// Framebuffer storage modifier.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Layout {
    /// Pitched rows.
    Linear,
    /// Packed AFBC surface with one mapped header/body allocation.
    /// The producer supplies valid offsets to all compressed data.
    Afbc(Afbc),
    /// Separate luma and chroma, payload followed by header in each mapping.
    Sbwc(Sbwc),
    /// Separate high eight and low two bits within each P010 component plane.
    Split10,
}

/// One shadow transaction. For writeback, `src` describes the area of
/// memory to update and `dst` describes the originating mixer region.
#[derive(Clone, Copy, Debug)]
pub struct Frame<'a> {
    /// Mapped image and placement.
    pub layer: &'a Layer,
    /// Storage modifier.
    pub layout: Layout,
    /// Exclude an opaque overlap in cropped source coordinates.
    pub block: Option<Rect>,
    /// Ten-bit connection to the mixer.
    pub ten_bit: bool,
    /// Optional color adjustments for input channels.
    pub hdr: Option<&'a Hdr<'a>>,
}
impl<'a> Frame<'a> {
    /// Eight-bit output with no occlusion or color adjustment.
    #[must_use]
    pub const fn linear(layer: &'a Layer) -> Self {
        Self {
            layer,
            layout: Layout::Linear,
            block: None,
            ten_bit: false,
            hdr: None,
        }
    }
}
/// Hardware format selectors.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Encoding {
    /// RDMA or WDMA pixel packing.
    pub dma: u8,
    /// Pixel representation inside the DPP.
    pub core: u8,
}

impl Encoding {
    /// CAL codes from exynos_drm_format.c and regs-dpp.h.
    pub fn new(format: Format) -> Result<Self> {
        let (dma, core) = match format {
            Format::Rgb(f) => match f {
                Rgb::Bgra8888 => (0, 0),
                Rgb::Rgba8888 => (1, 0),
                Rgb::Abgr8888 => (2, 0),
                Rgb::Argb8888 => (3, 0),
                Rgb::Bgrx8888 => (4, 0),
                Rgb::Rgbx8888 => (5, 0),
                Rgb::Xbgr8888 => (6, 0),
                Rgb::Xrgb8888 => (7, 0),
                Rgb::Bgr565 => (8, 0),
                Rgb::Rgb565 => (9, 0),
                Rgb::Abgr2101010 => (18, 1),
                Rgb::Argb2101010 => (19, 1),
                _ => return Err(Error::Unsupported(Unsupported::Format)),
            },
            Format::Bgra1010102 => (16, 1),
            Format::Rgba1010102 => (17, 1),
            Format::Nv21 => (24, 2),
            Format::Nv12 => (25, 2),
            Format::P010 => (29, 3),
            Format::Argb16161616f => (32, 1),
            Format::Abgr16161616f => (33, 1),
            Format::Nv61 => (56, 5),
            Format::Nv16 => (57, 5),
            _ => return Err(Error::Unsupported(Unsupported::Format)),
        };
        Ok(Self { dma, core })
    }
}
/// Validated register values for one frame.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Plan {
    /// Hardware pixel codes.
    pub format: Encoding,
    /// Full line width including stride padding.
    pub width: u32,
    /// Plane addresses in DMA register order.
    pub address: [u32; 4],
    /// SBWC payload and header strides.
    pub stride: [u32; 4],
    /// Horizontal step in Q3.20.
    pub horizontal: u32,
    /// Vertical step in Q3.20.
    pub vertical: u32,
    /// Low half of RDMA_IN_CTRL_0 or WDMA_OUT_CTRL_0.
    pub control: u32,
    /// SRAMC line-store mode.
    pub sram: u32,
    /// DPP_COM_IO_CON.
    pub io: u32,
}

const LAST: u64 = u32::MAX as u64;
pub(crate) const ONE: u32 = exynos_color::Precision::Display.one();
pub(crate) const fn step(src: u32, dst: u32) -> u32 {
    (((src as u64) << 20) / dst as u64) as u32
}
/// Polyphase filter selection for a Q3.20 input step.
#[must_use]
pub const fn filter(ratio: u32) -> usize {
    exynos_color::Precision::Display.filter(ratio)
}
fn dimensions(channel: Channel, frame: &Frame<'_>) -> Result<Encoding> {
    let l = frame.layer;
    let img = &l.image;
    let f = img.format;
    let corner = channel == Channel::Corner;
    let enc = if corner && f == Format::Rgb(Rgb::C8) {
        Encoding { dma: 0, core: 0 }
    } else {
        if corner || f.yuv() && matches!(channel, Channel::Graphics(_)) {
            return Err(Error::Unsupported(Unsupported::Format));
        }
        Encoding::new(f)?
    };
    let rotate = l.transform.rotate;
    if rotate && (!matches!(channel, Channel::Video(_)) || f.subsampling() != (2, 2))
        || (channel.bank().is_none() && l.transform != Transform::IDENTITY)
    {
        return Err(Error::Unsupported(Unsupported::Transform));
    }
    let (up, down) = if channel.bank().is_some() {
        (8, 4)
    } else {
        (1, 1)
    };
    l.check(Rect::from_size(8190, 8190), up, down)
        .map_err(layer_error)?;
    let min = if f.yuv() { 32 } else { 16 };
    if img.width > 65534
        || img.height > 8190
        || !(min..=4096).contains(&l.src.width())
        || !(min..=if rotate { 2160 } else { 4096 }).contains(&l.src.height())
        || !(16..=4096).contains(&l.dst.width())
        || !(16..=4096).contains(&l.dst.height())
        || channel.writes() && l.src.x2 > 8190
        || corner && l.src.x2 > 0x3fff
    {
        return Err(Error::Invalid(Invalid::Size));
    }
    if let Some(block) = frame.block {
        let bounds = Rect::from_size(l.src.width(), l.src.height());
        if channel.writes()
            || block.intersect(&bounds) != Some(block)
            || block.width() < 4
            || block.height() < 4
            || l.transform != Transform::IDENTITY
        {
            return Err(Error::Invalid(Invalid::Block));
        }
    }
    if let Some(hdr) = frame.hdr {
        if channel.bank().is_none() {
            return Err(Error::Unsupported(Unsupported::Hdr));
        }
        hdr.validate(enc.dma == 32 || enc.dma == 33)?;
    }
    Ok(enc)
}
impl Plan {
    /// Validate a frame without acquiring or modifying the channel.
    pub fn calculate(channel: Channel, frame: &Frame<'_>) -> Result<Self> {
        let mut format = dimensions(channel, frame)?;
        if channel.bank().is_some_and(|v| v >= 4) {
            return Err(Error::Invalid(Invalid::Config));
        }
        let l = frame.layer;
        let img = &l.image;
        let f = img.format;
        let tr = l.transform;
        let (sw, sh) = tr.size(l.src);
        let horizontal = step(sw, l.dst.width());
        let vertical = step(sh, l.dst.height());
        let scale = horizontal != ONE || vertical != ONE;
        let mut address = [0; 4];
        let mut stride = [0; 4];
        let mut width = img.width;
        let mut control = (u32::from(tr.rotate) << 6)
            | (u32::from(tr.reflect_y) << 5)
            | (u32::from(tr.reflect_x) << 4)
            | u32::from(frame.block.is_some());
        match frame.layout {
            Layout::Linear => {
                img.check_linear(LAST).map_err(layer_error)?;
                let pitch = img.planes[0].pitch;
                if !pitch.is_multiple_of(f.cpp()) || f.yuv() && img.planes[1].pitch != pitch {
                    return Err(Error::Invalid(Invalid::Layout));
                }
                width = pitch / f.cpp();
                if width > 65534 || f.yuv() && !width.is_multiple_of(2) {
                    return Err(Error::Invalid(Invalid::Size));
                }
                for (v, p) in address.iter_mut().zip(&img.planes[..f.planes()]) {
                    *v = p.data.addr.0 as u32;
                }
            }
            Layout::Afbc(shape) => {
                if channel.bank().is_none() || matches!(format.dma, 18 | 19 | 32 | 33 | 56 | 57) {
                    return Err(Error::Unsupported(Unsupported::Compression));
                }
                // linux: AFBC_8B_Y_SIZE, AFBC_10B_Y_SIZE. A ten-bit
                // 4:2:0 sample group rounds to 16 bits per luma pixel.
                let format = match f {
                    Format::P010 => afbc::Format::P010,
                    Format::Nv12 | Format::Nv21 => afbc::Format::Yuv420,
                    _ if f.cpp() == 2 => afbc::Format::Rgb16,
                    _ => afbc::Format::Rgb32,
                };
                let layout = afbc::Layout::new(format, shape, width, img.height)
                    .map_err(|_| Error::Invalid(Invalid::Layout))?;
                let p = &img.planes[0];
                if !p.data.addr.is_aligned(16) {
                    return Err(Error::Invalid(Invalid::Layout));
                }
                p.check(u64::from(layout.total), LAST)
                    .map_err(layer_error)?;
                address[..2].fill(p.data.addr.0 as u32);
                control |= IDMA_AFBC_EN;
            }
            Layout::Sbwc(sb) => {
                if !matches!(channel, Channel::Video(_) | Channel::Writeback)
                    || f.subsampling() != (2, 2)
                {
                    return Err(Error::Unsupported(Unsupported::Compression));
                }
                (address, stride) = sbwc(img, sb)?;
                if channel.writes() && stride[1] > 0xffff {
                    return Err(Error::Invalid(Invalid::Layout));
                }
                control |= IDMA_SBWC_EN | if sb.lossy { IDMA_SBWC_LOSSY } else { 0 };
            }
            Layout::Split10 => {
                if !matches!(channel, Channel::Video(_)) || f != Format::P010 {
                    return Err(Error::Unsupported(Unsupported::Compression));
                }
                format = Encoding { dma: 27, core: 4 };
                for i in 0..2 {
                    let p = &img.planes[i];
                    let lines = u64::from(img.height.next_multiple_of(16)) >> i;
                    let pitch = u64::from(width.next_multiple_of(64));
                    let high = pitch * lines + 256;
                    p.check(high + (pitch / 4) * lines + 64, LAST)
                        .map_err(layer_error)?;
                    address[i] = p.data.addr.0 as u32;
                    address[i + 2] = (p.data.addr.0 + high) as u32;
                }
            }
        }
        control |= u32::from(format.dma) << 8;
        let ten = if channel.writes() {
            matches!(format.core, 1 | 3 | 4)
        } else {
            frame.ten_bit
        };
        let io = (u32::from(f.alpha()) << 7) | (u32::from(ten) << 6) | u32::from(format.core);
        let sram = (u32::from(scale && f.alpha()) << 13)
            | (u32::from(scale) << 12)
            | (u32::from(f.yuv() && matches!(frame.layout, Layout::Afbc(_))) << 10)
            | (u32::from(matches!(frame.layout, Layout::Afbc(_) | Layout::Sbwc(_))) << 8)
            | (u32::from(tr.rotate) << 4)
            | (u32::from(f.subsampling() == (2, 1)) << 2)
            | if f.yuv() {
                if f == Format::P010 { 3 } else { 2 }
            } else {
                u32::from(f.cpp() == 2)
            };
        Ok(Self {
            format,
            width,
            address,
            stride,
            horizontal,
            vertical,
            control,
            sram,
            io,
        })
    }
}
// linux: videodev2_exynos_media.h, SBWC_*_SIZE. Each header starts
// after the payload guard bytes. Strides are programmed in a different
// order from the corresponding base registers.
fn sbwc(img: &Image, sb: Sbwc) -> Result<([u32; 4], [u32; 4])> {
    if !(2..=6).contains(&sb.block) {
        return Err(Error::Invalid(Invalid::Layout));
    }
    let depth = sbwc::Depth::from_ten_bit(img.format == Format::P010);
    let format = sbwc::Format::lossless(depth, !sb.align32);
    let layout = sbwc::Layout::video(format, img.width, img.height).map_err(|_| Invalid::Layout)?;
    // The DPP payload pitch uses the 64-byte block stride even when
    // the header address is calculated for 32-byte blocks.
    let pitch = sbwc::Format::lossless(depth, true)
        .pitch(img.width)
        .map_err(|_| Invalid::Layout)?;
    let mut addr = [0; 4];
    for (i, plane) in layout.planes.into_iter().enumerate() {
        let p = &img.planes[i];
        p.check(u64::from(plane.bytes().map_err(|_| Invalid::Layout)?), LAST)
            .map_err(layer_error)?;
        addr[2 * i] = (p.data.addr.0 + u64::from(plane.payload)) as u32;
        addr[2 * i + 1] = p.data.addr.0 as u32;
    }
    Ok((
        addr,
        [pitch.payload, pitch.payload, pitch.header, pitch.header],
    ))
}

fn layer_error(e: scanout::Invalid) -> Error {
    Error::Invalid(Invalid::Layer(e))
}
