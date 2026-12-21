//! Independent WDMA descriptor decoding, HWFC checks and simulated DMA.
use crate::{Error, Result, filter::Image};
use blit::Planes;
use blit_model::{Format, Mappings, Raster, Sample};
use exynos_mcsc::regs as r;
use hw::Segment;
use pablo_cmdq::wire::Addressing;
use pablo_cmdq_model::Registers;
use sim::Bus;
use std::vec::Vec;

/// A decoded writeback passed to a caller-provided block compressor.
#[derive(Clone, Copy, Debug)]
pub struct Encoding<'a> {
    /// Active MCSC port.
    pub port: u8,
    /// Frame slot.
    pub slot: u8,
    /// Requested compression.
    pub format: sbwc::Format,
    /// Chroma order is VU.
    pub reverse: bool,
    /// Pixels per row.
    pub width: u32,
    /// Number of rows.
    pub height: u32,
    /// Normalized samples in row-major YCbCr order, after mirroring.
    pub pixels: &'a [Sample],
    /// Per-block-row byte pitches in DMA order.
    pub pitch: [u32; 4],
}
/// Write Y, UV, Y header and UV header into bounded planes. Returning
/// an error prevents DMA publication for the failing port.
pub type Encoder = fn(Encoding<'_>, [&mut [u8]; 4]) -> Result<()>;

#[derive(Clone, Copy)]
pub(super) enum Surface {
    Raster(Raster),
    Compressed {
        format: sbwc::Format,
        reverse: bool,
        planes: Planes,
    },
}
impl Surface {
    pub(super) fn segments(self) -> [Segment; 4] {
        match self {
            Self::Raster(view) => view.planes().segments,
            Self::Compressed { planes, .. } => planes.segments,
        }
    }
    pub(super) fn store(
        self,
        bus: &mut Bus,
        image: &Image,
        port: u8,
        slot: u8,
        encoder: Option<Encoder>,
    ) -> Result<()> {
        match self {
            Self::Raster(view) => {
                for y in 0..image.height {
                    for x in 0..image.width {
                        view.write(bus, x, y, image.get(x, y))?;
                    }
                }
            }
            Self::Compressed {
                format,
                reverse,
                planes,
            } => {
                let encode = encoder.ok_or(Error::Codec)?;
                let desc = Encoding {
                    port,
                    slot,
                    format,
                    reverse,
                    width: image.width,
                    height: image.height,
                    pixels: &image.pixels,
                    pitch: planes.pitch,
                };
                let mut storage: [Vec<u8>; 4] = core::array::from_fn(|_| Vec::new());
                for (plane, s) in storage.iter_mut().zip(planes.segments) {
                    plane
                        .try_reserve_exact(s.len as usize)
                        .map_err(|_| Error::Overflow)?;
                    plane.resize(s.len as usize, 0);
                }
                encode(desc, storage.each_mut().map(Vec::as_mut_slice))?;
                for (plane, s) in storage.iter().zip(planes.segments) {
                    bus.write(s.addr, plane);
                }
            }
        }
        Ok(())
    }
}

fn decode(raw: u32, mono: bool) -> Result<Format> {
    if mono {
        if raw != 8 << 8 {
            return Err(Error::Format);
        }
        return Ok(Format::Packed {
            lanes: [0, 4, 4, 4],
            bits: [8, 0, 0, 0],
        });
    }
    if raw >> 31 != 0 {
        let (lanes, bits) = match (raw >> 16) & 15 {
            1 => ([3, 2, 1, 0], [8; 4]),
            2 => ([0, 1, 2, 3], [8; 4]),
            3 => ([2, 1, 0, 3], [8; 4]),
            4 => ([3, 0, 1, 2], [8; 4]),
            8 => ([3, 2, 1, 0], [2, 10, 10, 10]),
            9 => ([0, 1, 2, 3], [10, 10, 10, 2]),
            _ => return Err(Error::Format),
        };
        return Ok(Format::Packed { lanes, bits });
    }
    let code = raw >> 8;
    let vertical = if matches!(code,7..=9|32..=37) { 2 } else { 1 };
    let reverse = matches!(code, 1 | 3 | 5 | 8 | 17 | 21 | 33 | 37);
    Ok(match code {
        0..=3 => Format::Pair {
            chroma_first: code >= 2,
            reverse,
        },
        4 | 5 | 7 | 8 | 16 | 17 | 32 | 33 => Format::Semi {
            horizontal: 2,
            vertical,
            reverse,
            ten: code >= 16,
        },
        6 => Format::Planar422 { reverse: false },
        9 => Format::Planar { reverse: false },
        20 | 21 | 36 | 37 => Format::Packed10 { vertical, reverse },
        _ => return Err(Error::Format),
    })
}
pub(super) struct Writer<'a> {
    pub regs: &'a Registers,
    pub maps: &'a Mappings,
    pub index: usize,
    pub slot: u8,
}
impl Writer<'_> {
    fn read(&self, field: usize) -> u32 {
        self.regs.read(r::WRITE.at(self.index, 0x200).at(field, 1))
    }
    pub(super) fn size(&self) -> [u32; 2] {
        [self.read(0x20), self.read(0x24)]
    }
    pub(super) fn rgb(&self) -> bool {
        self.read(0x10) >> 31 != 0
    }
    pub(super) fn bind(&self) -> Result<Surface> {
        let [width, height] = self.size();
        let i = self.index;
        let mode = self.read(4);
        let format = decode(self.read(0x10), self.read(0x14) != 0)?;
        let base = r::WRITE.at(i, 0x200);
        let enabled = self.regs.read(r::SUB_FRAME.at(i, 0x20));
        if self.slot >= 8
            || enabled & (1 << self.slot) == 0
            || width == 0
            || height == 0
            || width > 65535
            || height > 16383
            || (width | height) & 1 != 0
            || self.regs.read(r::CONV420.at(i, 0x100)) != u32::from(format.sampling().1 == 2)
        {
            return Err(Error::Format);
        }
        self.flow(format, width, height)?;
        let compressed = mode != 0;
        let mut pitch = [0; 4];
        let mut addrs = [0; 4];
        for plane in 0..if compressed { 2 } else { 3 } {
            let addr = Addressing::Bits36;
            pitch[plane] = self.read(0x28 + 4 * plane);
            if pitch[plane] > 0x7_ffff || pitch[plane] & 15 != 0 {
                return Err(Error::Address);
            }
            if pitch[plane] > 0 {
                addrs[plane] = self
                    .regs
                    .image(base, addr, plane as u8, self.slot)
                    .ok_or(Error::Address)?
                    .0;
            }
            if compressed {
                addrs[plane + 2] = self
                    .regs
                    .header(base, addr, plane as u8, self.slot)
                    .ok_or(Error::Address)?
                    .0;
                pitch[plane + 2] = self.read(0x34 + 4 * plane);
            }
        }
        if !compressed {
            return Ok(Surface::Raster(Raster::bind(
                self.maps, format, addrs, pitch, width, height,
            )?));
        }
        let Format::Semi {
            ten,
            reverse,
            vertical: 2,
            ..
        } = format
        else {
            return Err(Error::Format);
        };
        if i >= 2 || !matches!(mode, 1 | 9) {
            return Err(Error::Format);
        }
        let ty = sbwc::Format::lossless(sbwc::Depth::from_ten_bit(ten), mode == 9);
        let [y, uv] = sbwc::Layout::new(
            ty,
            width,
            height,
            sbwc::Sampling::Yuv420,
            1,
            sbwc::Padding::Tight,
        )
        .map_err(|_| Error::Format)?
        .planes;
        if pitch
            != [
                y.pitch.payload,
                uv.pitch.payload,
                y.pitch.header,
                uv.pitch.header,
            ]
        {
            return Err(Error::Address);
        }
        let planes =
            self.maps
                .planes(addrs, pitch, [y.payload, uv.payload, y.header, uv.header])?;
        Ok(Surface::Compressed {
            format: ty,
            reverse,
            planes,
        })
    }
    fn flow(&self, format: Format, width: u32, height: u32) -> Result<()> {
        let mode = self.regs.read(r::FLOW_MODE);
        let expected = matches!((self.index, mode), (3, 1 | 2) | (4, 1));
        if mode > 2 || self.read(0x3c) != u32::from(expected) {
            return Err(Error::Flow);
        }
        if !expected {
            return Ok(());
        }
        let plane_widths = match format {
            Format::Pair { .. } => [2 * width, 0, 0],
            Format::Semi { ten: false, .. } => [width, width, 0],
            Format::Planar { .. } | Format::Planar422 { .. } => [width, width / 2, width / 2],
            _ => return Err(Error::Flow),
        };
        let h = format.sampling().1;
        let bank = self.index - 3;
        let cfg = self.regs.read(r::FLOW_CONFIG.at(bank, 0x1c));
        let planes = plane_widths.iter().filter(|&&n| n != 0).count() as u32;
        if cfg & 3 != planes
            || cfg >> 28 != h - 1
            || self.regs.read(r::FLOW_HEIGHT) >> (bank * 16) & 0xffff != height
            || self.regs.read(r::FLOW_MASTER) >> (bank * 4) & 7 != self.index as u32
        {
            return Err(Error::Flow);
        }
        for (i, n) in plane_widths.into_iter().enumerate() {
            let lines = if i == 0 { height } else { height / h };
            if cfg >> (4 + 8 * i) & 63 != (self.index * 8 + i * 2) as u32
                || self.regs.read(r::FLOW_WIDTH.at(bank, 0x1c).at(i, 8)) != n
                || self.regs.read(r::FLOW_TOTAL.at(bank, 0x1c).at(i, 8)) != n * lines
            {
                return Err(Error::Flow);
            }
        }
        Ok(())
    }
}
