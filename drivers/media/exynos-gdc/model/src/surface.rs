//! Independent reader and writer decode.
use crate::{Error, Result};
use blit::Planes;
use blit_model::{Format, Mappings, Raster};
use exynos_gdc::regs as r;
use hw::{Reg, Segment};
use pablo_cmdq::wire::Addressing;
use pablo_cmdq_model::Registers;
use sbwc::{Compression, Depth, Padding, Sampling, V27};

#[derive(Debug, Clone, Copy)]
pub(super) enum Surface {
    Raw(Raster),
    Blocks {
        format: sbwc::Format,
        planes: Planes,
    },
    Stream,
}
impl Surface {
    pub(super) fn planes(self) -> [Segment; 4] {
        match self {
            Self::Raw(raster) => raster.planes().segments,
            Self::Blocks { planes, .. } => planes.segments,
            Self::Stream => [Segment::default(); 4],
        }
    }
}

pub(super) struct Decoder<'a> {
    pub regs: &'a Registers,
    pub maps: &'a Mappings,
    pub addr: Addressing,
}
impl Decoder<'_> {
    fn read(&self, base: Reg<u32>, field: usize) -> u32 {
        self.regs.read(Reg::new(base.offset + field))
    }
    fn packed(&self, writer: bool) -> Result<(Format, u32)> {
        let format = self.regs.read(r::YUV_FORMAT);
        let chan = if writer { r::WRITE } else { r::READ_Y };
        let yuv = self.read(chan, 0x10) >> 8;
        let mono = format & 32 != 0;
        let depth = if writer {
            (format >> 3) & 3
        } else {
            (format >> 1) & 3
        };
        let vertical = 1 + (format as u8 & 1);
        let reverse = matches!(yuv, 5 | 8 | 17 | 21 | 33 | 37);
        let code = match (depth, vertical) {
            (0, 1) => 4,
            (0, 2) => 7,
            (1, 1) => 16,
            (1, 2) => 32,
            (2, 1) => 20,
            (2, 2) => 36,
            _ => return Err(Error::Format),
        };
        if yuv != code + u32::from(reverse) {
            return Err(Error::Format);
        }
        let layout = if mono {
            if yuv != 7 {
                return Err(Error::Format);
            }
            Format::Packed {
                lanes: [0; 4],
                bits: [8, 0, 0, 0],
            }
        } else if depth == 2 {
            Format::Split { vertical, reverse }
        } else {
            Format::Semi {
                horizontal: 2,
                vertical,
                reverse,
                ten: depth == 1,
            }
        };
        Ok((layout, yuv))
    }
    pub(super) fn decode(&self, writer: bool, [width, height]: [u32; 2]) -> Result<Surface> {
        let (format, yuv) = self.packed(writer)?;
        let mono = matches!(format, Format::Packed { .. });
        let chan = if writer { r::WRITE } else { r::READ_Y };
        let control = self.read(chan, 4);
        let quality = self.read(chan, 0x18);
        let cmd = self.regs.read(r::COMPRESSOR) >> (if writer { 8 } else { 0 });
        if self.read(chan, 0x20) != width
            || self.read(chan, 0x24) != height
            || cmd & 3 != control & 3
        {
            return Err(Error::Geometry);
        }
        if writer {
            if self.read(chan, 0x14) != u32::from(mono) {
                return Err(Error::Format);
            }
            if self.regs.read(chan) == 0 {
                if self.addr != Addressing::Bits36
                    || self.regs.read(r::OUTPUT_SELECT) != 6
                    || control != 0
                {
                    return Err(Error::Format);
                }
                return Ok(Surface::Stream);
            }
            if self.addr == Addressing::Bits36 && self.regs.read(r::OUTPUT_SELECT) != 1 {
                return Err(Error::Format);
            }
        } else {
            let uv = r::READ_UV;
            let vertical = 1 + (self.regs.read(r::YUV_FORMAT) & 1);
            if self.regs.read(uv) != u32::from(!mono)
                || (!mono
                    && (self.read(uv, 0x20) != width
                        || self.read(uv, 0x24) != height / vertical
                        || self.read(uv, 0x10) != yuv << 8
                        || self.read(uv, 4) != control
                        || self.read(uv, 0x18) != quality))
            {
                return Err(Error::Format);
            }
        }
        if self.regs.read(chan) != 1 {
            return Err(Error::Format);
        }
        let mut pitch = [0; 4];
        let mut base = [0; 4];
        for n in 0..if mono { 1 } else { 2u8 } {
            let i = usize::from(n);
            let ch = if !writer && n == 1 { r::READ_UV } else { chan };
            let plane = if writer { n } else { 0 };
            pitch[i] = self.read(ch, 0x28 + usize::from(plane) * 4);
            pitch[i + 2] = self.read(ch, 0x34 + usize::from(plane) * 4);
            base[i] = self
                .regs
                .image(ch, self.addr, plane, 0)
                .ok_or(Error::Address)?
                .0;
            base[i + 2] = self
                .regs
                .header(ch, self.addr, plane, 0)
                .ok_or(Error::Address)?
                .0;
            if base[i] == 0 || (base[i] | base[i + 2] | u64::from(pitch[i])) & 15 != 0 {
                return Err(Error::Address);
            }
        }
        if control != 0 {
            let sbwc = blocks(yuv, control, quality)?;
            return compressed(self.maps, sbwc, [width, height], base, pitch);
        }
        if matches!(format, Format::Split { .. }) {
            pitch[2..4].fill(width.div_ceil(4).next_multiple_of(16));
        }
        let raster = Raster::bind(self.maps, format, base, pitch, width, height)?;
        Ok(Surface::Raw(raster))
    }
}
fn blocks(yuv: u32, mode: u32, quality: u32) -> Result<sbwc::Format> {
    let depth = match yuv {
        7 => Depth::Eight,
        32 => Depth::Ten,
        _ => return Err(Error::Format),
    };
    let compression = match (mode, quality) {
        (1, 0) => Compression::Lossless32,
        (2, 2) => Compression::Bytes64,
        (2, 3) => Compression::Bytes96,
        (2, 0) => Compression::V27(V27::Quality32),
        (10, 0) => Compression::V27(V27::Quality64),
        (10, 2) => Compression::V27(V27::Footprint),
        _ => return Err(Error::Format),
    };
    Ok(sbwc::Format { depth, compression })
}
fn compressed(
    maps: &Mappings,
    format: sbwc::Format,
    [width, height]: [u32; 2],
    base: [u64; 4],
    pitch: [u32; 4],
) -> Result<Surface> {
    let layout = if format == sbwc::Format::lossless(Depth::Ten, false) {
        sbwc::Layout::new(
            format,
            width,
            height,
            Sampling::Yuv420,
            16,
            Padding::Reserve10,
        )
    } else {
        sbwc::Layout::video(format, width, height)
    }
    .map_err(|_| Error::Format)?;
    let [y, c] = layout.planes;
    if pitch[0] != y.pitch.payload
        || pitch[1] != c.pitch.payload
        || (y.header > 0 && (pitch[2] != y.pitch.header || pitch[3] != c.pitch.header))
    {
        return Err(Error::Address);
    }
    let planes = maps.planes(base, pitch, [y.payload, c.payload, y.header, c.header])?;
    Ok(Surface::Blocks { format, planes })
}
