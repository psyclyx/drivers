//! Per-sequence working sets. The firmware supplies minimum requirements
//! after sequence header processing. Linux mfc_buf.c, mfc_macros.h and
//! mfc_core_reg_api.c mfc_core_set_*_codec_buffers.

use crate::{
    Error, Fault, Format, Invalid, Minimum, Result, Surface, Unsupported, regs as r,
    surface::sbwc_plane,
};
use hw::{Mmio, Segment};
use video::{Arena, Codec, Crop, Direction, Mode, Size, Span};

/// Firmware sequence properties in host units.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct Sequence {
    /// Full coded dimensions.
    pub coded: Size,
    /// Visible crop within the coded image.
    pub visible: Crop,
    /// Required decoded or reconstructed picture count.
    pub pictures: u8,
    /// Number of motion-vector allocations for decode.
    pub vectors: u8,
    /// Minimum scratch size in bytes.
    pub scratch: u32,
    /// Firmware plane minima. Cleared if the reported compressed
    /// layout is excluded by the integration's SBWC limits.
    pub minimum: Minimum,
    /// Codec profile code.
    pub profile: u8,
    /// Bits per luma sample.
    pub luma_bits: u8,
    /// Bits per chroma sample.
    pub chroma_bits: u8,
    /// Chroma format IDC, 0 monochrome, 1 for 4:2:0, 2 for 4:2:2.
    pub chroma: u8,
    /// Firmware and the decoder's SBWC limits permit block compression.
    /// For encoders, compression is the reconstruction buffer choice.
    pub compressed: bool,
}

impl Sequence {
    /// Check a proposed decoder output format. The caller can change
    /// packing after parsing the header and before installing buffers.
    pub fn decoded(self, format: Format, dither: bool) -> Result<Surface> {
        let p = format.pixel;
        if !matches!(self.luma_bits, 8 | 10)
            || !matches!(self.chroma_bits, 8 | 10)
            || self.chroma > 2
        {
            return Err(Unsupported::Format.into());
        }
        let ten = self.luma_bits == 10 || self.chroma_bits == 10;
        if (p.ten_bit() != ten && !(ten && !p.ten_bit() && dither))
            || p.is_422() != (self.chroma == 2)
            || (p.sbwc() && !self.compressed)
        {
            return Err(Invalid::Format.into());
        }
        // mfc_dec_calc_dpb_size treats header minima as obsolete when
        // switching ten-bit layouts or returning to linear storage.
        let minimum = if ten || self.compressed && !p.sbwc() {
            Minimum::default()
        } else {
            self.minimum
        };
        Surface::new(self.coded, format, Direction::Decode, minimum)
    }
}

/// Optional processing requirements affecting private memory.
#[derive(Debug, Default, Clone, Copy, PartialEq, Eq)]
pub struct Options {
    /// MPEG-4 decoder postprocessing buffers.
    pub loop_filter: bool,
    /// Use SBWC for internal encoder reconstruction.
    pub compressed: bool,
}

/// Encoder reconstruction or decoder reference memory sizes.
#[derive(Debug, Default, Clone, Copy, PartialEq, Eq)]
pub struct PictureBytes {
    /// Luma allocation per reference.
    pub luma: u32,
    /// Chroma allocation per reference.
    pub chroma: u32,
    /// Motion vectors or encoder motion estimation bytes per picture.
    pub motion: u32,
}

fn word(n: u64) -> Result<u32> {
    u32::try_from(n).map_err(|_| Invalid::Overflow.into())
}

/// Bytes for one decoder motion-vector slot.
pub fn motion_bytes(codec: Codec, size: Size) -> Result<u32> {
    let (w, h) = (u64::from(size.width), u64::from(size.height));
    if w == 0 || h == 0 {
        return Err(Invalid::Geometry.into());
    }
    let bytes = match codec {
        Codec::H264 | Codec::H264Mvc => w.div_ceil(16) * h.div_ceil(32) * 128 + 1024,
        Codec::Hevc | Codec::Bpg => w.div_ceil(64) * h.div_ceil(64) * 256 + 512,
        Codec::Av1 => w.div_ceil(128) * h.div_ceil(128) * 15360,
        _ => 0,
    };
    word(bytes.next_multiple_of(32))
}

/// Bytes for the codec's fixed decoder working area.
pub fn static_bytes(codec: Codec, size: Size) -> Result<u32> {
    if size.pixels() == 0 {
        return Err(Invalid::Geometry.into());
    }
    match codec {
        Codec::Vp9 => Ok(20480),
        Codec::Av1 => word(440_192 + u64::from(size.blocks(64).map_err(Invalid::Video)?) * 8192),
        _ => Ok(0),
    }
}

/// Per-picture encoder motion estimation storage. AVC, MPEG-4, H.263
/// and VP8 use 16×16 units, HEVC and VP9 use 32×32 units.
pub fn estimation_bytes(codec: Codec, size: Size) -> Result<u32> {
    if size.pixels() == 0 {
        return Err(Invalid::Geometry.into());
    }
    let edge = if matches!(codec, Codec::Hevc | Codec::Bpg | Codec::Vp9) {
        32
    } else {
        16
    };
    let x = u64::from(size.width).div_ceil(edge);
    let y = u64::from(size.height).div_ceil(edge);
    let total = match codec {
        Codec::Hevc | Codec::Bpg => (x + 3) * (y + 3) * 32 + (y * 128 + 2304) * (x + 3) / 4,
        Codec::Vp9 => (2 * x + 3) * (2 * y + 3) * 128 + (y * 256 + 2304) * (x + 1) / 2,
        Codec::H264 | Codec::Mpeg4 | Codec::H263 | Codec::Vp8 => {
            let extra = match codec {
                Codec::H264 => (x * y).div_ceil(64) * 32,
                Codec::Mpeg4 | Codec::H263 => (x * y).div_ceil(128) * 16,
                _ => 0,
            };
            (x + 3) * (y + 3) * 8 + extra + (y * 64 + 2304) * (x + 7) / 8
        }
        _ => return Err(Unsupported::Codec.into()),
    };
    word(total.next_multiple_of(256))
}

fn reconstruction(codec: Codec, seq: Sequence, sbwc: bool) -> Result<PictureBytes> {
    let (width, height) = (
        u64::from(seq.visible.size.width),
        u64::from(seq.visible.size.height),
    );
    let rows = height.next_multiple_of(32);
    let wide = seq.luma_bits == 10 || seq.chroma_bits == 10 || seq.chroma == 2;
    let width64 = width.next_multiple_of(64);
    let (luma, chroma) = if sbwc {
        if seq.chroma == 2 {
            return Err(Invalid::Format.into());
        }
        let ten = seq.luma_bits == 10;
        let y = sbwc_plane(width, rows / 4, ten, true)?;
        let c = sbwc_plane(width, rows / 8, ten, false)?;
        (
            u64::from(y.bytes + y.aux_bytes),
            u64::from(c.bytes + c.aux_bytes),
        )
    } else if wide {
        let stride = match codec {
            Codec::Hevc | Codec::Bpg => {
                width64 + (width.next_multiple_of(32) / 4).next_multiple_of(16)
            }
            Codec::Vp9 => (width * 2).next_multiple_of(128),
            _ => return Err(Unsupported::Format.into()),
        };
        let bytes = stride * rows + 64;
        (bytes, bytes)
    } else {
        (width64 * rows + 64, width64 * rows / 2 + 64)
    };
    Ok(PictureBytes {
        luma: word(
            luma.max(u64::from(seq.minimum.data[0]))
                .next_multiple_of(64),
        )?,
        chroma: word(
            chroma
                .max(u64::from(seq.minimum.data[1]))
                .next_multiple_of(64),
        )?,
        motion: estimation_bytes(codec, seq.visible.size)?,
    })
}

/// One checked, reusable layout for private per-sequence work memory.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct Workspace {
    mode: Mode,
    bytes: u32,
    scratch: u32,
    extra: u32,
    picture: PictureBytes,
    count: u8,
}
impl Workspace {
    /// Match working memory to a negotiated sequence and surface.
    pub fn new(mode: Mode, seq: Sequence, surface: Surface, options: Options) -> Result<Self> {
        if !seq.visible.fits(seq.coded)
            || surface.size() != seq.coded
            || seq.pictures == 0
            || seq.pictures
                > if mode.decoding() {
                    r::DPB_COUNT
                } else {
                    r::RECON_COUNT
                }
            || seq.vectors > r::MV_COUNT
        {
            return Err(Fault::Sequence.into());
        }
        if (options.loop_filter && mode != Mode::decoder(Codec::Mpeg4))
            || (options.compressed && mode.decoding())
        {
            return Err(Invalid::Parameters.into());
        }
        let scratch = word(u64::from(seq.scratch).next_multiple_of(256))?;
        let (extra, picture, count) = if mode.decoding() {
            let mut extra = static_bytes(mode.codec, seq.coded)?;
            let motion = motion_bytes(mode.codec, seq.coded)?;
            if motion == 0 && seq.vectors != 0 {
                return Err(Fault::Sequence.into());
            }
            if options.loop_filter {
                let [y, u, v] = *surface.all();
                let luma = u64::from(y.bytes).next_multiple_of(256);
                let chroma = (u64::from(u.bytes) + u64::from(v.bytes)).next_multiple_of(256);
                extra = word((luma + chroma) * 2)?;
                (
                    extra,
                    PictureBytes {
                        luma: luma as u32,
                        chroma: chroma as u32,
                        motion: 0,
                    },
                    0,
                )
            } else {
                (
                    extra,
                    PictureBytes {
                        luma: 0,
                        chroma: 0,
                        motion,
                    },
                    seq.vectors,
                )
            }
        } else {
            (
                0,
                reconstruction(mode.codec, seq, options.compressed)?,
                seq.pictures,
            )
        };
        let stride =
            u64::from(picture.luma) + u64::from(picture.chroma) + u64::from(picture.motion);
        let bytes = word(u64::from(scratch) + u64::from(extra) + stride * u64::from(count))?;
        Ok(Self {
            mode,
            bytes,
            scratch,
            extra,
            picture,
            count,
        })
    }

    /// Required arena bytes. The base must be aligned to 256 bytes.
    pub const fn bytes(self) -> u32 {
        self.bytes
    }
    /// Firmware scratch bytes.
    pub const fn scratch(self) -> u32 {
        self.scratch
    }
    /// Per-reference memory requirements.
    pub const fn picture(self) -> PictureBytes {
        self.picture
    }
    /// Additional codec-specific or MPEG-4 loop filter bytes.
    pub const fn extra(self) -> u32 {
        self.extra
    }
    /// Confirm all register values will fit the selected DMA mapping.
    pub fn check(self, arena: Arena) -> Result<()> {
        if arena.base() == 0 || !arena.base().is_multiple_of(256) {
            return Err(Invalid::Buffer.into());
        }
        if self.bytes > arena.bytes() {
            return Err(Invalid::Workspace(self.bytes).into());
        }
        Ok(())
    }

    /// Program private memory after validating the complete layout.
    /// linux: mfc_core_set_dec_codec_buffers and mfc_core_set_enc_codec_buffers.
    pub(crate) fn program(self, regs: &impl Mmio, arena: Arena) -> Result<()> {
        self.check(arena)?;
        let mut pos = u64::from(arena.base());
        let mut allocate = |bytes: u32| {
            let start = pos;
            pos += u64::from(bytes);
            start as u32
        };
        let picture = self.picture;
        let count = usize::from(self.count);
        if self.mode.decoding() {
            regs.write(r::D_SCRATCH_BUFFER_ADDR, allocate(self.scratch));
            regs.write(r::D_SCRATCH_BUFFER_SIZE, self.scratch);
            if picture.luma != 0 {
                for i in 0..2 {
                    regs.write(r::D_POST_FILTER_LUMA_DPB0.at(i, 4), allocate(picture.luma));
                    regs.write(
                        r::D_POST_FILTER_CHROMA_DPB0.at(i, 4),
                        allocate(picture.chroma),
                    );
                }
            } else if self.extra != 0 {
                regs.write(r::D_STATIC_BUFFER_ADDR, allocate(self.extra));
                regs.write(r::D_STATIC_BUFFER_SIZE, self.extra);
            }
            regs.write(r::D_NUM_MV, u32::from(self.count));
            if picture.motion != 0 {
                regs.write(r::D_MV_BUFFER_SIZE, picture.motion);
                for i in 0..count {
                    regs.write(r::D_MV_BUFFER0.at(i, 4), allocate(picture.motion));
                }
            }
        } else {
            regs.write(r::E_SCRATCH_BUFFER_ADDR, allocate(self.scratch));
            regs.write(r::E_SCRATCH_BUFFER_SIZE, self.scratch);
            for (table, bytes) in [
                (r::E_LUMA_DPB, picture.luma),
                (r::E_CHROMA_DPB, picture.chroma),
                (r::E_ME_BUFFER, picture.motion),
            ] {
                for i in 0..count {
                    regs.write(table.at(i, 4), allocate(bytes));
                }
            }
            // TMV length is zero for this interface.
            let tmv = allocate(0);
            regs.write(r::E_TMV_BUFFER0, tmv);
            regs.write(r::E_TMV_BUFFER1, tmv);
        }
        debug_assert_eq!(pos, u64::from(arena.base()) + u64::from(self.bytes));
        Ok(())
    }
}

/// Compressed-picture buffer, including decoder read-ahead.
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq)]
pub struct Stream {
    /// Raw address of the slot.
    pub base: u32,
    /// Programmed byte capacity, including a nonzero start offset.
    pub size: u32,
    /// Data start relative to base.
    pub offset: u32,
    /// Actual compressed byte count, zero for encoder output.
    pub bytes: u32,
}
impl Stream {
    /// Decoder stream registers. Linux requests 511 bytes of additional
    /// read-ahead and rounds up to 512. Bound the result to the slot,
    /// including any offset used to resume a partially consumed input.
    pub fn input(slot: Segment, payload: Span) -> Result<Self> {
        let a = Arena::new(slot).map_err(Invalid::Video)?;
        if a.base() == 0 || payload.len == 0 || !payload.fits(a.bytes()) {
            return Err(Invalid::Buffer.into());
        }
        let desired =
            (u64::from(payload.len) + 511).next_multiple_of(512) + u64::from(payload.offset);
        Ok(Self {
            base: a.base(),
            size: word(desired.min(u64::from(a.bytes())))?,
            offset: payload.offset,
            bytes: payload.len,
        })
    }

    /// Encoder stream registers. Require complete units of 512 bytes
    /// so rounding can never expose bytes outside the supplied slot.
    pub fn output(slot: Segment, offset: u32) -> Result<Self> {
        let a = Arena::new(slot).map_err(Invalid::Video)?;
        if a.base() == 0
            || !a.base().is_multiple_of(16)
            || !a.bytes().is_multiple_of(512)
            || offset >= a.bytes()
        {
            return Err(Invalid::Buffer.into());
        }
        Ok(Self {
            base: a.base(),
            size: a.bytes(),
            offset,
            bytes: 0,
        })
    }

    /// Verify an encoder completion against the published slot.
    pub fn payload(self, len: u32) -> Result<Span> {
        let span = Span::new(self.offset, len);
        if !span.fits(self.size) {
            return Err(Error::Device(Fault::Length(len)));
        }
        Ok(span)
    }
}
