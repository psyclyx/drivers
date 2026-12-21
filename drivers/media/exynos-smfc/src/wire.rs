//! Stream DMA checks, table packing and preflight of one submission.
//! linux: exynos/smfc/smfc-regs.c, smfc_hwconfigure_*.

use crate::{
    Config, Format, Image, Invalid, Rect, Result, Sampling, Unsupported, Variant, image::Raw,
    regs as r,
};
use hw::{BusAddr, ByteSource, DmaBuffer, Mmio, Reg, Segment};
use jpeg::{Frame, Huffman, Tables};

/// Disjoint, contiguous 32-bit DMA mappings for this codec.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct Layout {
    input: Segment,
    output: Segment,
}
impl Layout {
    /// Both arenas must be nonempty and fit the 32-bit bus window.
    pub fn new(input: Segment, output: Segment) -> Result<Self> {
        for s in [input, output] {
            if s.is_empty() || s.addr.0 > u64::from(u32::MAX) || s.end() > 1 << 32 {
                return Err(Invalid::Buffer.into());
            }
        }
        if input.addr.0 < output.end() && output.addr.0 < input.end() {
            return Err(Invalid::Overlap.into());
        }
        Ok(Self { input, output })
    }
    /// Image input for compression or JPEG input for decompression.
    pub const fn input(self) -> Segment {
        self.input
    }
    /// JPEG output for compression or image output for decompression.
    pub const fn output(self) -> Segment {
        self.output
    }
}

/// Byte range relative to the corresponding DMA arena.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct Stream {
    /// Start of the JPEG, including SOI.
    pub offset: u32,
    /// Exact input size or allocated output capacity.
    pub len: u32,
}

impl Stream {
    /// A byte range inside an arena.
    #[inline]
    pub const fn new(offset: u32, len: u32) -> Self {
        Self { offset, len }
    }

    fn resolve(self, s: Segment) -> Result<Segment> {
        if self.len == 0
            || self
                .offset
                .checked_add(self.len)
                .is_none_or(|end| end > s.len)
        {
            return Err(Invalid::Buffer.into());
        }
        Ok(Segment::new(
            BusAddr(s.addr.0 + u64::from(self.offset)),
            self.len,
        ))
    }
}

/// Encoded capacity sufficient for the baseline scan, SOI, maximum
/// standard table headers and final burst rounding. The hardware has
/// no programmable output limit. A too-small arena is never submitted.
#[inline]
pub const fn capacity(f: &Frame) -> u64 {
    // The standard four Huffman definitions total 416 bytes, two DQT
    // definitions 130, and all other SMFC header fields fit in 478.
    (f.scan_bound() + 1024).next_multiple_of(64)
}

/// Decoder DMA in bus bursts. The stream begins at the SOS marker.
/// The caller must map the full leading and trailing bursts.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct Bursts {
    /// Actual, possibly unaligned, SOS address.
    pub base: u32,
    /// Burst count in MAIN_STREAM_SIZE.
    pub count: u32,
}
impl Bursts {
    /// Compute the exact alignment slop at both ends.
    pub fn new(layout: Layout, variant: Variant, stream: Stream, sos: u32) -> Result<Self> {
        let src = stream.resolve(layout.input)?;
        if sos >= stream.len {
            return Err(Invalid::Buffer.into());
        }
        let bytes = u64::from(variant.burst());
        let base = src.addr.0 + u64::from(sos);
        let start = base & !(bytes - 1);
        let count = (src.end() - start).div_ceil(bytes);
        if start < layout.input.addr.0 || start + count * bytes > layout.input.end() {
            return Err(Invalid::Buffer.into());
        }
        Ok(Self {
            base: base as u32,
            count: count as u32,
        })
    }
}

/// Main quantizer selection. The custom tables are luma and chroma
/// with 64 nonzero values each, in zigzag order.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum Quantization<'a> {
    /// Percentage, 1 through 100.
    Quality(u8),
    /// Explicit DQT values.
    Custom(&'a [[u8; 64]; 2]),
}

impl Quantization<'_> {
    /// Prepare both tables without mutating register state.
    pub fn tables(self) -> Result<[[u8; 64]; 2]> {
        match self {
            Self::Custom(q) => {
                if q.iter().any(|table| table.contains(&0)) {
                    return Err(Invalid::Quantization.into());
                }
                Ok(*q)
            }
            Self::Quality(q) => {
                let mut tables = jpeg::QUANT;
                for v in tables.iter_mut().flatten() {
                    *v = jpeg::scaled(*v, q).map_err(|_| Invalid::Quantization)?;
                }
                Ok(tables)
            }
        }
    }
}

/// Optional second JPEG from an independently supplied image.
/// Both images must share a raw format. There is no internal scaler.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct Thumbnail {
    /// Smaller source image. Cropping is only available for the main image.
    pub image: Image,
    /// Separate JPEG output range.
    pub stream: Stream,
    /// Compression quality, 1 through 100.
    pub quality: u8,
}
impl Thumbnail {
    /// Linux's default secondary quality.
    pub const fn new(image: Image, stream: Stream) -> Self {
        Self {
            image,
            stream,
            quality: 50,
        }
    }
}

/// Main compression request and optional back-to-back secondary job.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct Encode<'a> {
    /// Image in the input arena.
    pub image: Image,
    /// Main crop.
    pub crop: Rect,
    /// Destination in the output arena.
    pub stream: Stream,
    /// JPEG component sampling.
    pub sampling: Sampling,
    /// Main quantizers.
    pub quantization: Quantization<'a>,
    /// MCU restart interval. Zero disables restart markers.
    pub restart: u8,
    /// Use camera flow control with externally synchronized input DMA.
    pub camera: bool,
    /// Simultaneous second stream.
    pub thumbnail: Option<Thumbnail>,
}
impl Encode<'_> {
    /// Full image with Linux default quality and 4:2:2 sampling,
    /// adjusted to the native chroma resolution of the source.
    pub const fn new(image: Image, stream: Stream) -> Self {
        let sampling = match image.format.sampling() {
            Sampling::Y444 => Sampling::Y422,
            s => s,
        };
        Self {
            image,
            crop: image.full(),
            stream,
            sampling,
            quantization: Quantization::Quality(96),
            restart: 0,
            camera: false,
            thumbnail: None,
        }
    }

    /// Declared primary frame, for sizing and table generation.
    #[inline]
    pub const fn frame(&self) -> Frame {
        let mut f = Frame::new(self.crop.width, self.crop.height, self.sampling);
        f.restart = self.restart as u16;
        f
    }

    /// Secondary sampling follows the input in camera mode and is
    /// 4:2:0 in memory mode. Gray sources use a single-component scan.
    #[inline]
    pub const fn secondary(&self) -> Option<Frame> {
        let Some(t) = self.thumbnail else {
            return None;
        };
        let s = if self.camera || matches!(t.image.format, Format::Gray) {
            t.image.format.sampling()
        } else {
            Sampling::Y420
        };
        let mut f = Frame::new(t.image.width, t.image.height, s);
        f.restart = self.restart as u16;
        Some(f)
    }

    pub(crate) fn plan(&self, layout: Layout, cfg: Config) -> Result<Compression> {
        if self.restart > 64 {
            return Err(Invalid::Restart.into());
        }
        self.image.format.check_sampling(self.sampling)?;
        if self.camera
            && (!cfg.variant.camera()
                || !self.image.format.camera()
                || self.sampling != self.image.format.sampling())
        {
            return Err(Unsupported::Camera.into());
        }
        let main = Picture::new(
            layout,
            self.image,
            self.crop,
            self.stream,
            self.frame(),
            self.quantization,
        )?;
        let secondary = if let (Some(t), Some(f)) = (self.thumbnail, self.secondary()) {
            if !cfg.variant.dual() {
                return Err(Unsupported::Thumbnail.into());
            }
            if t.image.format != self.image.format {
                return Err(Invalid::Geometry.into());
            }
            let sec = Picture::new(
                layout,
                t.image,
                t.image.full(),
                t.stream,
                f,
                Quantization::Quality(t.quality),
            )?;
            if sec.stream.addr.0 < main.stream.end() && main.stream.addr.0 < sec.stream.end() {
                return Err(Invalid::Overlap.into());
            }
            Some(sec)
        } else {
            None
        };
        Ok(Compression { main, secondary })
    }
}

pub(crate) struct Picture {
    raw: Raw,
    q: [[u8; 64]; 2],
    gray: bool,
    pub(crate) stream: Segment,
}

impl Picture {
    fn new(
        layout: Layout,
        image: Image,
        crop: Rect,
        stream: Stream,
        f: Frame,
        q: Quantization<'_>,
    ) -> Result<Self> {
        let raw = Raw::new(layout.input, image, crop, f.sampling)?;
        let stream = stream.resolve(layout.output)?;
        let needed = capacity(&f);
        if u64::from(stream.len) < needed {
            return Err(Invalid::Capacity(needed).into());
        }
        Ok(Self {
            raw,
            q: q.tables()?,
            gray: f.sampling == Sampling::Gray,
            stream,
        })
    }

    fn program(&self, m: &impl Mmio, secondary: bool) {
        let (offset, base, selector, select, len) = if secondary {
            (
                2,
                r::SEC_BASE,
                r::SEC_TABLE_SELECT,
                r::SEC_SELECT,
                r::SEC_DHT_LEN,
            )
        } else {
            (
                0,
                r::MAIN_BASE,
                r::MAIN_TABLE_SELECT,
                r::MAIN_SELECT,
                r::MAIN_DHT_LEN,
            )
        };
        for (i, q) in self.q.iter().enumerate() {
            words(m, r::QTBL_BASE.at(i + offset, 64), q, 16);
        }
        m.write(selector, select);
        m.write(
            len,
            if self.gray {
                r::DHT_GRAY_LEN
            } else {
                r::DHT_LEN
            },
        );
        self.raw.program(m, secondary);
        m.write(base, self.stream.addr.0 as u32);
    }
}

pub(crate) struct Compression {
    pub(crate) main: Picture,
    pub(crate) secondary: Option<Picture>,
}

impl Compression {
    pub(crate) fn program(&self, m: &impl Mmio) {
        for i in 0..2 {
            codes(m, i, Some(&jpeg::DC[i]), Some(&jpeg::AC[i]));
        }
        self.main.program(m, false);
        if let Some(s) = &self.secondary {
            s.program(m, true);
        }
    }
}

/// Baseline decode. The visible dimensions must match the parsed frame.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct Decode {
    /// JPEG payload in the input arena.
    pub stream: Stream,
    /// Full output image.
    pub image: Image,
    /// Also check every entropy symbol and restart position in software.
    pub verify_coefficients: bool,
}

struct View<'a, D> {
    dma: &'a D,
    stream: Stream,
}

impl<D: DmaBuffer> ByteSource for View<'_, D> {
    fn len(&self) -> usize {
        self.stream.len as usize
    }
    fn read_into(&self, offset: usize, dst: &mut [u8]) {
        self.dma
            .read_bytes(self.stream.offset as usize + offset, dst);
    }
}

impl Decode {
    /// Check segment syntax, byte stuffing, restart numbering and EOI.
    pub const fn new(stream: Stream, image: Image) -> Self {
        Self {
            stream,
            image,
            verify_coefficients: false,
        }
    }

    pub(crate) fn plan(
        &self,
        layout: Layout,
        variant: Variant,
        d: &impl DmaBuffer,
        t: &mut Tables,
    ) -> Result<Decompression> {
        if !variant.decode() {
            return Err(Unsupported::Decode.into());
        }
        self.stream.resolve(layout.input)?;
        let view = View {
            dma: d,
            stream: self.stream,
        };
        let header = jpeg::parse(&view, t).map_err(Invalid::Jpeg)?;
        let f = header.frame;
        if f.width != self.image.width || f.height != self.image.height {
            return Err(Invalid::Size.into());
        }
        let raw = Raw::new(layout.output, self.image, self.image.full(), f.sampling)?;
        let selector = selectors(&f)?;
        if f.restart > 255 {
            return Err(Invalid::Restart.into());
        }
        let stream = Bursts::new(layout, variant, self.stream, header.sos as u32)?;
        if self.verify_coefficients {
            header
                .decode(&view, t, |_, _, _| Ok(()))
                .map_err(Invalid::Jpeg)?;
        } else {
            header.check_scan(&view).map_err(Invalid::Jpeg)?;
        }
        Ok(Decompression {
            raw,
            stream,
            selector,
            restart: f.restart as u8,
        })
    }
}

/// Decode selector encoding, following Linux
/// smfc_hwconfigure_tables_for_decompression. The third quantizer
/// field shares bits 4 and 5 with the first Huffman selectors in
/// this programming sequence. Require shared chroma quantizers and
/// DC0/AC0 for luma in color scans to avoid ambiguous combinations.
pub fn selectors(f: &Frame) -> Result<u32> {
    let mut value = (f.active().len() as u32) << 16;
    for (i, c) in f.active().iter().enumerate() {
        if usize::from(c.id) != i + 1 || c.quant > 3 || c.dc > 1 || c.ac > 1 {
            return Err(Unsupported::Selectors.into());
        }
        value |= u32::from(c.quant) << (i * 2);
        value |= u32::from(c.dc | c.ac << 1) << (i * 2 + 4);
    }
    let [y, u, v] = f.components;
    if f.sampling != Sampling::Gray && (y.dc != 0 || y.ac != 0 || u.quant != v.quant) {
        return Err(Unsupported::Selectors.into());
    }
    Ok(value)
}

pub(crate) struct Decompression {
    raw: Raw,
    stream: Bursts,
    selector: u32,
    pub(crate) restart: u8,
}

impl Decompression {
    pub(crate) fn program(&self, m: &impl Mmio, t: &Tables) {
        self.raw.program(m, false);
        m.write(r::MAIN_BASE, self.stream.base);
        m.write(r::MAIN_STREAM_SIZE, self.stream.count);
        for (i, q) in t.quant.iter().enumerate() {
            if let Some(q) = q {
                words(m, r::QTBL_BASE.at(i, 64), q, 16);
            }
        }
        for i in 0..2 {
            codes(m, i, t.dc[i].as_ref(), t.ac[i].as_ref());
        }
        m.write(r::MAIN_TABLE_SELECT, self.selector);
    }
}

// smfc-regs.h reserves 16-byte DC and 172-byte AC value slots.
// Pack partial final words and clear unused bytes on optimized tables.
fn words(m: &impl Mmio, r: Reg<u32>, bytes: &[u8], count: usize) {
    for i in 0..count {
        let mut w = [0; 4];
        if let Some(s) = bytes.get(i * 4..) {
            let n = s.len().min(4);
            w[..n].copy_from_slice(&s[..n]);
        }
        m.write(r.at(i, 4), u32::from_le_bytes(w));
    }
}

fn codes(m: &impl Mmio, i: usize, dc: Option<&Huffman<12>>, ac: Option<&Huffman<162>>) {
    let (dl, dv, al, av) = if i == 0 {
        (
            r::HTBL_LUMA_DCLEN,
            r::HTBL_LUMA_DCVAL,
            r::HTBL_LUMA_ACLEN,
            r::HTBL_LUMA_ACVAL,
        )
    } else {
        (
            r::HTBL_CHROMA_DCLEN,
            r::HTBL_CHROMA_DCVAL,
            r::HTBL_CHROMA_ACLEN,
            r::HTBL_CHROMA_ACVAL,
        )
    };
    words(m, dl, dc.map_or(&[], |d| d.counts.as_slice()), 4);
    words(m, dv, dc.map_or(&[], |d| d.symbols.as_slice()), 4);
    words(m, al, ac.map_or(&[], |a| a.counts.as_slice()), 4);
    words(m, av, ac.map_or(&[], |a| a.symbols.as_slice()), 43);
}
