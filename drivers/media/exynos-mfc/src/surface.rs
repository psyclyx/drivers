//! Raw image geometry. Linux mfc_utils.c decoder and encoder stride
//! selection, mfc_core_set_pixel_format and videodev2_exynos_media.h.
//! All auxiliary two-bit and SBWC header bytes belong to their parent
//! plane. A queue slot is one contiguous IOVA interval.

use crate::{Features, Invalid, Result, Unsupported};
use hw::Segment;
use video::{Arena, Direction, Size};

/// Memory packing known to the firmware register interface.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum Pixel {
    /// Semi-planar 4:2:0, Cb before Cr.
    Nv12,
    /// Semi-planar 4:2:0, Cr before Cb.
    Nv21,
    /// Semi-planar 4:2:2, Cb before Cr.
    Nv16,
    /// Semi-planar 4:2:2, Cr before Cb.
    Nv61,
    /// Three planes, Y Cb Cr.
    Yuv420,
    /// Three planes, Y Cr Cb.
    Yvu420,
    /// 4:2:0 in 16-bit words, Cb before Cr.
    P010,
    /// 4:2:0 in 16-bit words, Cr before Cb.
    P010Vu,
    /// 4:2:2 in 16-bit words, Cb before Cr.
    P210,
    /// 4:2:2 in 16-bit words, Cr before Cb.
    P210Vu,
    /// Split 8+2 bits, 4:2:0, Cb before Cr.
    S10b420,
    /// Split 8+2 bits, 4:2:0, Cr before Cb.
    S10b420Vu,
    /// Split 8+2 bits, 4:2:2, Cb before Cr.
    S10b422,
    /// Split 8+2 bits, 4:2:2, Cr before Cb.
    S10b422Vu,
    /// ARGB32 encoder input.
    Argb32,
    /// RGB24 encoder input.
    Rgb24,
    /// RGB565 encoder input.
    Rgb565,
    /// RGB32 encoder input.
    Rgb32,
    /// RGB32X encoder input.
    Rgb32X,
    /// BGR32 encoder input.
    Bgr32,
    /// Lossless 8-bit Samsung block compression.
    Sbwc8,
    /// Lossless 10-bit Samsung block compression.
    Sbwc10,
    /// Lossy 8-bit block compression at 50%.
    Sbwcl50,
    /// Lossy 8-bit block compression at 75%.
    Sbwcl75,
    /// Lossy 10-bit block compression at 60%.
    Sbwcl60,
    /// Lossy 10-bit block compression at 80%.
    Sbwcl80,
}

impl Pixel {
    /// Supported raw memory packings.
    pub const ALL: [Self; 26] = [
        Self::Nv12,
        Self::Nv21,
        Self::Nv16,
        Self::Nv61,
        Self::Yuv420,
        Self::Yvu420,
        Self::P010,
        Self::P010Vu,
        Self::P210,
        Self::P210Vu,
        Self::S10b420,
        Self::S10b420Vu,
        Self::S10b422,
        Self::S10b422Vu,
        Self::Argb32,
        Self::Rgb24,
        Self::Rgb565,
        Self::Rgb32,
        Self::Rgb32X,
        Self::Bgr32,
        Self::Sbwc8,
        Self::Sbwc10,
        Self::Sbwcl50,
        Self::Sbwcl75,
        Self::Sbwcl60,
        Self::Sbwcl80,
    ];

    /// Raw format code in PIXEL_FORMAT bits 0 through 3.
    #[inline]
    pub const fn selector(self) -> u32 {
        match self {
            Self::Nv12
            | Self::Nv16
            | Self::P010
            | Self::P210
            | Self::S10b420
            | Self::S10b422
            | Self::Sbwc8
            | Self::Sbwc10
            | Self::Sbwcl50
            | Self::Sbwcl75
            | Self::Sbwcl60
            | Self::Sbwcl80 => 0,
            Self::Nv21
            | Self::Nv61
            | Self::P010Vu
            | Self::P210Vu
            | Self::S10b420Vu
            | Self::S10b422Vu => 1,
            Self::Yuv420 => 3,
            Self::Yvu420 => 2,
            Self::Argb32 => 8,
            Self::Rgb24 => 9,
            Self::Rgb565 => 10,
            Self::Rgb32 => 11,
            Self::Rgb32X => 12,
            Self::Bgr32 => 13,
        }
    }

    /// Raw memory plane count, excluding auxiliary data.
    #[inline]
    pub const fn planes(self) -> usize {
        if self.rgb_bytes() > 0 {
            1
        } else if matches!(self, Self::Yuv420 | Self::Yvu420) {
            3
        } else {
            2
        }
    }
    /// Packed RGB bytes per pixel or zero for YUV.
    #[inline]
    pub const fn rgb_bytes(self) -> u8 {
        match self {
            Self::Rgb565 => 2,
            Self::Rgb24 => 3,
            Self::Argb32 | Self::Rgb32 | Self::Rgb32X | Self::Bgr32 => 4,
            _ => 0,
        }
    }
    /// Full-height chroma in a YUV 4:2:2 format.
    #[inline]
    pub const fn is_422(self) -> bool {
        matches!(
            self,
            Self::Nv16 | Self::Nv61 | Self::P210 | Self::P210Vu | Self::S10b422 | Self::S10b422Vu
        )
    }
    /// 10-bit components in 16-bit words.
    #[inline]
    pub const fn words(self) -> bool {
        matches!(self, Self::P010 | Self::P010Vu | Self::P210 | Self::P210Vu)
    }
    /// 10-bit components split between main and auxiliary data.
    #[inline]
    pub const fn split(self) -> bool {
        matches!(
            self,
            Self::S10b420 | Self::S10b420Vu | Self::S10b422 | Self::S10b422Vu
        )
    }
    /// Lossy compression ratio in percent, zero for other formats.
    #[inline]
    pub const fn ratio(self) -> u8 {
        match self {
            Self::Sbwcl50 => 50,
            Self::Sbwcl75 => 75,
            Self::Sbwcl60 => 60,
            Self::Sbwcl80 => 80,
            _ => 0,
        }
    }
    /// Any Samsung block compression.
    #[inline]
    pub const fn sbwc(self) -> bool {
        self.ratio() != 0 || matches!(self, Self::Sbwc8 | Self::Sbwc10)
    }
    /// Whether each YUV component carries ten bits.
    #[inline]
    pub const fn ten_bit(self) -> bool {
        self.split() || self.words() || matches!(self, Self::Sbwc10 | Self::Sbwcl60 | Self::Sbwcl80)
    }

    /// Features needed for this format.
    #[inline]
    pub const fn required(self) -> Features {
        let mut flags = Features::NONE;
        if self.ten_bit() {
            flags = flags.with(Features::TEN_BIT);
        }
        if self.is_422() {
            flags = flags.with(Features::CHROMA_422);
        }
        if self.rgb_bytes() > 0 {
            flags = flags.with(Features::RGB);
        }
        if self.sbwc() {
            flags = flags.with(Features::SBWC);
        }
        if self.ratio() != 0 {
            flags = flags.with(Features::SBWCL);
        }
        flags
    }

    /// PIXEL_FORMAT for this session. Encoders can also compress
    /// their internal reconstruction buffers independently of input.
    pub fn word(self, features: Features, recon_sbwc: bool) -> Result<u32> {
        let mut need = self.required();
        if recon_sbwc {
            if self.is_422() || self.rgb_bytes() != 0 {
                return Err(Invalid::Format.into());
            }
            need |= Features::SBWC;
        }
        if !features.contains(need) {
            return Err(Unsupported::Features(need.without(features).0).into());
        }
        let words = self.words()
            || (!self.split() && self.selector() < 4 && features.contains(Features::P010));
        Ok(self.selector()
            | u32::from(words) << 4
            | u32::from(self.sbwc() || recon_sbwc) << 9
            | u32::from(self == Self::Sbwc10) << 10)
    }

    /// Independent input and reconstruction compression fields in E_ENC_OPTIONS.
    #[inline]
    pub const fn options(self, recon_sbwc: bool) -> u32 {
        let source = match (self.sbwc(), recon_sbwc) {
            (true, false) => 1,
            (false, true) => 2,
            _ => 0,
        };
        let loss = match self.ratio() {
            50 | 60 => 1,
            75 | 80 => 2,
            _ => 0,
        };
        (source << 7) | (loss << 24)
    }
}

/// Plane packing policy. Both layouts use one queue ticket.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum Packing {
    /// Separate plane extents including bus overfetch padding.
    Multi,
    /// Contiguous single-buffer layouts with their native stride rules.
    Single,
}

/// Row pitch policy. The decoder uses the platform stride alignment.
/// Encoder pitches are bytes and can exceed the natural minimum.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct Format {
    /// Pixel representation.
    pub pixel: Pixel,
    /// Plane padding convention.
    pub packing: Packing,
    /// Linear stride alignment in bytes, at least 16 and a power of two.
    pub alignment: u16,
    /// For P010/P210, align samples before doubling the byte count.
    pub align_samples: bool,
    /// Per-plane encoder pitches in bytes. Zero selects the natural pitch.
    pub pitch: [u32; 3],
}

impl Format {
    /// Standard multi-plane layout with caller-selected byte alignment.
    pub const fn new(pixel: Pixel, alignment: u16) -> Self {
        Self {
            pixel,
            packing: Packing::Multi,
            alignment,
            align_samples: false,
            pitch: [0; 3],
        }
    }

    /// Verify the format's intrinsic constraints.
    pub fn check(self, direction: Direction) -> Result<()> {
        let p = self.pixel;
        if self.alignment < 16 || !self.alignment.is_power_of_two() {
            return Err(Invalid::Geometry.into());
        }
        if direction == Direction::Decode && (p.rgb_bytes() != 0 || p.ratio() != 0) {
            return Err(Unsupported::Format.into());
        }
        if self.packing == Packing::Single
            && !(matches!(
                p,
                Pixel::Nv12 | Pixel::P010 | Pixel::S10b420 | Pixel::Yvu420 | Pixel::Yuv420
            ) || p.sbwc())
        {
            return Err(Unsupported::Format.into());
        }
        if self.pitch[p.planes()..].iter().any(|&v| v != 0)
            || (direction == Direction::Decode || p.split() || p.sbwc()) && self.pitch != [0; 3]
        {
            return Err(Invalid::Geometry.into());
        }
        Ok(())
    }

    fn linear(self, size: Size, i: usize) -> Result<Plane> {
        let width = u64::from(size.width);
        let p = self.pixel;
        let rgb = p.rgb_bytes();
        // YUV420N keeps 256 bytes after each component. YVU420N uses
        // contiguous stride-derived planes without this guard.
        let unpadded = self.packing == Packing::Single && p != Pixel::Yuv420;
        let mut align = u64::from(self.alignment);
        if unpadded {
            align = align.max(if p.words() { 128 } else { 64 });
        }
        let rows = if rgb != 0 {
            u64::from(size.height)
        } else {
            u64::from(size.height).next_multiple_of(16) / if i == 0 || p.is_422() { 1 } else { 2 }
        };
        let y = width.next_multiple_of(align);
        let natural = if rgb != 0 {
            y * u64::from(rgb)
        } else if p.words() {
            if self.align_samples {
                y * 2
            } else {
                (width * 2).next_multiple_of(align)
            }
        } else if i != 0 && p.planes() == 3 {
            (y / 2).next_multiple_of(align)
        } else {
            y
        };
        let pitch = match u64::from(self.pitch[i]) {
            0 => natural,
            n if n >= natural && n.is_multiple_of(align) => n,
            _ => return Err(Invalid::Geometry.into()),
        };
        Plane::new(pitch, pitch * rows + if unpadded { 0 } else { 256 }, 0, 0)
    }

    fn plane(self, size: Size, i: usize) -> Result<Plane> {
        let p = self.pixel;
        if p.split() {
            let packing = if self.packing == Packing::Single {
                s10b::Packing::Single
            } else {
                s10b::Packing::Separate
            };
            let sampling = if p.is_422() {
                s10b::Sampling::Yuv422
            } else {
                s10b::Sampling::Yuv420
            };
            let split = s10b::Layout::new(
                u32::from(size.width),
                u32::from(size.height),
                sampling,
                packing,
            )
            .map_err(|_| Invalid::Overflow)?;
            Ok(Plane {
                offset: 0,
                stride: split.stride,
                bytes: split.planes[i].high,
                aux_stride: split.auxiliary,
                aux_bytes: split.planes[i].low,
            })
        } else if p.sbwc() {
            let depth = sbwc::Depth::from_ten_bit(p.ten_bit());
            let format = if p.ratio() == 0 {
                sbwc::Format::lossless(depth, true)
            } else {
                sbwc::Format::lossy(depth, p.ratio()).map_err(|_| Invalid::Format)?
            };
            let layout = sbwc::Layout::video(format, u32::from(size.width), u32::from(size.height))
                .map_err(|_| Invalid::Overflow)?;
            Ok(compressed(layout.planes[i]))
        } else {
            self.linear(size, i)
        }
    }
}

pub(crate) fn sbwc_plane(width: u64, rows: u64, ten: bool, luma: bool) -> Result<Plane> {
    let format = sbwc::Format::lossless(sbwc::Depth::from_ten_bit(ten), true);
    let component = if luma {
        sbwc::Component::Luma
    } else {
        sbwc::Component::Chroma
    };
    let plane = sbwc::Plane::new(
        format,
        u32::try_from(width).map_err(|_| Invalid::Overflow)?,
        u32::try_from(rows).map_err(|_| Invalid::Overflow)?,
        component,
        sbwc::Padding::Guarded,
    )
    .map_err(|_| Invalid::Overflow)?;
    Ok(compressed(plane))
}

fn compressed(p: sbwc::Plane) -> Plane {
    Plane {
        offset: 0,
        stride: p.pitch.payload,
        bytes: p.payload,
        aux_stride: p.pitch.header,
        aux_bytes: p.header,
    }
}

/// Firmware-advertised minimum buffer sizes for independent planes.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Default)]
pub struct Minimum {
    /// Main data bytes by plane.
    pub data: [u32; 3],
    /// Two-bit or header bytes by plane.
    pub auxiliary: [u32; 2],
}

/// One plane including any immediately adjacent auxiliary bytes.
#[derive(Debug, Default, Clone, Copy, PartialEq, Eq)]
pub struct Plane {
    /// Offset from the queue slot base.
    pub offset: u32,
    /// Bytes per row or compressed block row.
    pub stride: u32,
    /// Main data bytes including any padding.
    pub bytes: u32,
    /// Auxiliary pitch in bytes.
    pub aux_stride: u32,
    /// Auxiliary bytes following main data.
    pub aux_bytes: u32,
}
impl Plane {
    fn new(stride: u64, bytes: u64, aux_stride: u64, aux_bytes: u64) -> Result<Self> {
        if stride > u64::from(u32::MAX)
            || aux_stride > u64::from(u32::MAX)
            || bytes + aux_bytes > u64::from(u32::MAX)
        {
            return Err(Invalid::Overflow.into());
        }
        Ok(Self {
            offset: 0,
            stride: stride as u32,
            bytes: bytes as u32,
            aux_stride: aux_stride as u32,
            aux_bytes: aux_bytes as u32,
        })
    }
}

/// All plane addresses for one validated queue slot.
#[derive(Debug, Default, Clone, Copy, PartialEq, Eq)]
pub struct Addresses {
    /// Main data addresses.
    pub data: [u32; 3],
    /// Split two-bit or SBWC header addresses.
    pub auxiliary: [u32; 2],
}

/// Validated surface extent and register values.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct Surface {
    size: Size,
    format: Format,
    planes: [Plane; 3],
    bytes: u32,
}
impl Surface {
    /// Compute register values and allocation bounds. Firmware minima
    /// apply to padded independent planes. Single-buffer and auxiliary
    /// layouts have intrinsic offsets defined by the format.
    pub fn new(size: Size, format: Format, direction: Direction, min: Minimum) -> Result<Self> {
        if size.pixels() == 0 {
            return Err(Invalid::Geometry.into());
        }
        format.check(direction)?;
        let mut bytes = 0u32;
        let mut planes = [Plane::default(); 3];
        for (i, p) in planes[..format.pixel.planes()].iter_mut().enumerate() {
            *p = format.plane(size, i)?;
            p.offset = bytes;
            if format.packing == Packing::Multi && !format.pixel.ten_bit() {
                p.bytes = p
                    .bytes
                    .max(min.data[i])
                    .checked_next_multiple_of(16)
                    .ok_or(Invalid::Overflow)?;
                if p.aux_bytes > 0 {
                    p.aux_bytes = p
                        .aux_bytes
                        .max(min.auxiliary[i])
                        .checked_next_multiple_of(16)
                        .ok_or(Invalid::Overflow)?;
                }
            }
            bytes = bytes
                .checked_add(p.bytes)
                .and_then(|v| v.checked_add(p.aux_bytes))
                .ok_or(Invalid::Overflow)?;
        }
        Ok(Self {
            size,
            format,
            planes,
            bytes,
        })
    }
    /// Coded picture dimensions.
    pub const fn size(self) -> Size {
        self.size
    }
    /// Plane packing and stride policy.
    pub const fn format(self) -> Format {
        self.format
    }
    /// Total bytes from the start of the queue slot.
    pub const fn bytes(self) -> u32 {
        self.bytes
    }
    /// Active planes in firmware order.
    pub fn planes(&self) -> &[Plane] {
        &self.planes[..self.format.pixel.planes()]
    }
    /// Plane registers including zeroed inactive fields.
    pub const fn all(&self) -> &[Plane; 3] {
        &self.planes
    }
    /// Resolve a queue slot into checked, 32-bit plane addresses.
    pub fn addresses(&self, slot: Segment) -> Result<Addresses> {
        let a = Arena::new(slot).map_err(Invalid::Video)?;
        if a.base() == 0 || !a.base().is_multiple_of(16) || a.bytes() < self.bytes {
            return Err(Invalid::Buffer.into());
        }
        let mut addresses = Addresses::default();
        for (i, p) in self.planes().iter().enumerate() {
            addresses.data[i] = a.base() + p.offset;
            if p.aux_bytes != 0 {
                addresses.auxiliary[i] = a.base() + p.offset + p.bytes;
            }
        }
        Ok(addresses)
    }
}
