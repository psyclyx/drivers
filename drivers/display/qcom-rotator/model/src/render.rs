//! Decode the programmed frame and run a nearest-neighbor linear reference.
//! Private A5X tiling and UBWC are checked as opaque DMA footprints.

use crate::{Queue, Registers, r};
use blit::Planes;
use blit_model::{Domains, Format, Mappings, Raster};
use hw::{BusAddr, Reg};
use scanout::{Rect, Transform};
use sim::Ctx;
use venus::{Grid, Layout, Tile};

type Result<T> = core::result::Result<T, &'static str>;

/// Result of one successful hardware operation.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum Transfer {
    /// Pixel values read from source and written to the output.
    Linear,
    /// A5X or UBWC. Addresses were checked but bytes remain opaque.
    Opaque,
    /// One-pixel write to software timestamp storage.
    Stamp(u32),
}
/// Snapshot of an executed command.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct Frame {
    /// Register DMA priority, absent in direct mode.
    pub queue: Option<Queue>,
    /// Both SSPP and WB addressed protected storage.
    pub protected: bool,
    /// Input crop.
    pub source: Rect,
    /// Output rectangle.
    pub destination: Rect,
    /// Read planes and active extents.
    pub read: Planes,
    /// Write planes and active extents.
    pub write: Planes,
    /// Rotation and reflections.
    pub transform: Transform,
    /// Raw hardware scale code.
    pub scale: u8,
    /// Reference execution result.
    pub transfer: Transfer,
}
#[derive(Clone, Copy)]
struct Port {
    format: u32,
    order: u32,
    mode: u32,
    write: bool,
    bases: [u64; 4],
    pitch: [u32; 4],
}
fn pair(value: u32) -> (u32, u32) {
    (value & 0xffff, value >> 16)
}
fn rectangle(xy: u32, wh: u32) -> Result<Rect> {
    let (x, y) = pair(xy);
    let (width, height) = pair(wh);
    if width == 0 || height == 0 || x + width > 0x3fff || y + height > 0x3fff {
        return Err("invalid rectangle");
    }
    Ok(Rect {
        x1: x.cast_signed(),
        y1: y.cast_signed(),
        x2: (x + width).cast_signed(),
        y2: (y + height).cast_signed(),
    })
}
impl Port {
    fn new(regs: &Registers, write: bool) -> Self {
        let (format, order, mode, base, stride) = if write {
            (
                r::WB_DST_FORMAT,
                r::WB_DST_PACK_PATTERN,
                r::WB_DST_OP_MODE,
                r::WB_DST_ADDR,
                r::WB_DST_YSTRIDE,
            )
        } else {
            (
                r::SSPP_SRC_FORMAT,
                r::SSPP_SRC_UNPACK_PATTERN,
                r::SSPP_SRC_OP_MODE,
                r::SSPP_SRC_ADDR,
                r::SSPP_SRC_YSTRIDE,
            )
        };
        let (a, b) = pair(regs.read(stride));
        let (c, d) = pair(regs.read(stride.at(1, 4)));
        Self {
            format: regs.read(format),
            order: regs.read(order),
            mode: regs.read(mode),
            write,
            bases: core::array::from_fn(|i| u64::from(regs.read(base.at(i, 4)))),
            pitch: [a, b, c, d],
        }
    }
    const fn ten(self) -> bool {
        self.format & if self.write { 1 << 21 } else { 1 << 14 } != 0
    }
    const fn tiled(self) -> bool {
        self.format & (1 << 31) != 0
    }
    const fn yuv(self) -> bool {
        self.format & (1 << 15) != 0
    }
    const fn unit(self) -> u32 {
        1 + ((self.format >> 9) & 3)
    }
    const fn count(self) -> usize {
        (1 + ((self.format >> 12) & 3)) as usize
    }
    const fn sampling(self) -> (u8, u8) {
        (
            1 + ((self.format >> 23) & 1) as u8,
            1 + ((self.format >> 24) & 1) as u8,
        )
    }
    fn rgb(self) -> Result<Format> {
        let mut lanes = [4; 4];
        let mut bits = [0; 4];
        let mut seen = 0;
        for i in 0..self.count() {
            let selector = (self.order >> (i * 8)) & 255;
            if selector > 3 || seen & (1 << selector) != 0 {
                return Err("invalid component order");
            }
            seen |= 1 << selector;
            let field = (self.format >> (selector * 2)) & 3;
            bits[i] = if self.ten() {
                if selector == 3 { 2 } else { 10 }
            } else if selector == 3 {
                [1, 4, 6, 8][field as usize]
            } else {
                [4, 5, 6, 8][field as usize]
            };
            let enabled =
                self.format & (1 << 8) != 0 && (!self.write || self.format & (1 << 14) == 0);
            lanes[i] = if selector == 3 && !enabled {
                4
            } else {
                [1, 2, 0, 3][selector as usize]
            };
        }
        if seen & 7 != 7 || u32::from(bits.iter().sum::<u8>()) != self.unit() * 8 {
            return Err("invalid component widths");
        }
        Ok(Format::Packed { lanes, bits })
    }
    fn linear(self) -> Result<Format> {
        if !self.yuv() {
            return self.rgb();
        }
        let (horizontal, vertical) = self.sampling();
        match (self.format >> 19 & 3, self.count(), self.order) {
            (0, 4, 0x0001_0002) if (horizontal, vertical) == (2, 1) => Ok(Format::Pair {
                chroma_first: true,
                reverse: true,
            }),
            (1, 1, 0x0102 | 0x0201) if (horizontal, vertical) == (2, 2) => Ok(Format::Planar {
                reverse: self.order == 0x0201,
            }),
            (2, 2, 0x0102 | 0x0201) => {
                if self.ten() && self.format & (3 << 17) != 1 << 18 {
                    return Err("unexpected ten-bit alignment");
                }
                Ok(Format::Semi {
                    horizontal,
                    vertical,
                    reverse: self.order == 0x0102,
                    ten: self.ten(),
                })
            }
            _ => Err("invalid YUV fields"),
        }
    }
    fn opaque(self, maps: &Mappings, width: u32, height: u32) -> Result<Planes> {
        let tile = if self.yuv() {
            if self.sampling() != (2, 2) || self.count() != 2 {
                return Err("invalid tile sampling");
            }
            if !self.ten() {
                Tile::Nv12
            } else if self.format & (1 << 17) != 0 {
                Tile::Tp10
            } else {
                Tile::P010
            }
        } else {
            self.rgb()?;
            if self.unit() == 2 {
                Tile::Rgb565
            } else {
                Tile::Rgb32
            }
        };
        let image = if self.mode & 1 == 0 {
            Layout::Tiled(tile)
        } else {
            Layout::Ubwc(tile)
        };
        let grid = Grid::calculate(image, width, height).map_err(|_| "invalid tile geometry")?;
        let mut lengths = [0; 4];
        for (i, n) in lengths.iter_mut().enumerate() {
            if grid.pitch[i] == 0 {
                continue;
            }
            if self.bases[i] & 4095 != 0 || self.pitch[i] < grid.pitch[i] {
                return Err("unaligned compressed plane");
            }
            *n = (self.pitch[i] * grid.rows[i]).next_multiple_of(4096);
        }
        maps.planes(self.bases, self.pitch, lengths)
            .map_err(|_| "unmapped tile")
    }
    fn bind(self, maps: &Mappings, width: u32, height: u32) -> Result<(Planes, Option<Raster>)> {
        if self.tiled() {
            return Ok((self.opaque(maps, width, height)?, None));
        }
        if self.mode & 1 != 0 {
            return Err("compression on linear data");
        }
        let raster = Raster::bind(maps, self.linear()?, self.bases, self.pitch, width, height)
            .map_err(|_| "invalid linear DMA")?;
        Ok((raster.planes(), Some(raster)))
    }
}

fn scale(code: u8, n: u32) -> u32 {
    match code {
        0 => n,
        1 => n * 3 / 2,
        _ => n * u32::from(code),
    }
}
impl Frame {
    fn pixels(
        &mut self,
        cx: &mut Ctx,
        source: Raster,
        destination: Raster,
        maximum: u32,
    ) -> Result<()> {
        if self.destination.width() * self.destination.height() > maximum {
            return Err("pixel budget");
        }
        let w = self.source.width();
        let h = self.source.height();
        for row in 0..self.destination.height() {
            for col in 0..self.destination.width() {
                let (left, top) = (scale(self.scale, col), scale(self.scale, row));
                let (mut x, mut y) = if self.transform.rotate {
                    (top, h - left - 1)
                } else {
                    (left, top)
                };
                if self.transform.reflect_x {
                    x = w - 1 - x;
                }
                if self.transform.reflect_y {
                    y = h - 1 - y;
                }
                let sample = source
                    .read(
                        cx,
                        self.source.x1.cast_unsigned() + x,
                        self.source.y1.cast_unsigned() + y,
                    )
                    .map_err(|_| "bad input coordinate")?;
                destination
                    .write(
                        cx,
                        self.destination.x1.cast_unsigned() + col,
                        self.destination.y1.cast_unsigned() + row,
                        sample,
                    )
                    .map_err(|_| "bad output coordinate")?;
            }
        }
        self.transfer = Transfer::Linear;
        Ok(())
    }
}
pub(super) fn execute(
    regs: &Registers,
    domains: &Domains,
    cx: &mut Ctx,
    maximum: u32,
    queue: Option<Queue>,
) -> Result<Frame> {
    let read = |r: Reg<u32>| regs.read(r);
    let input = Port::new(regs, false);
    let output = Port::new(regs, true);
    let op = read(r::ROTTOP_OP_MODE);
    let dst = rectangle(read(r::WB_OUT_XY), read(r::WB_OUT_SIZE))?;
    let (width, height) = pair(read(r::WB_OUT_IMG_SIZE));
    if width > 0x3fff
        || height > 0x3fff
        || dst.x2.cast_unsigned() > width
        || dst.y2.cast_unsigned() > height
    {
        return Err("destination outside image");
    }
    if op & 1 == 0 {
        return Err("disabled engine");
    }
    let protected = match (
        read(r::SSPP_SRC_ADDR_SW_STATUS),
        read(r::WB_DST_ADDR_SW_STATUS),
    ) {
        (0, 0) => false,
        (15, 1) => true,
        _ => return Err("mismatched address domains"),
    };
    let maps = domains.image(protected);
    let src = rectangle(read(r::SSPP_SRC_XY), read(r::SSPP_SRC_SIZE))?;
    if input.format & (1 << 22) != 0 {
        let value = read(r::SSPP_SRC_CONSTANT_COLOR);
        if protected
            || src != Rect::from_size(1, 1)
            || dst != src
            || input.bases[0] != output.bases[0]
        {
            return Err("invalid timestamp packet");
        }
        let target = maps
            .planes(output.bases, output.pitch, [4, 0, 0, 0])
            .map_err(|_| "unmapped timestamp")?;
        cx.write_u32_le(BusAddr(output.bases[0]), value);
        return Ok(Frame {
            queue,
            protected,
            source: src,
            destination: dst,
            read: target,
            write: target,
            transform: Transform::IDENTITY,
            scale: 0,
            transfer: Transfer::Stamp(value),
        });
    }
    let transform = Transform {
        reflect_x: input.mode & (1 << 13) != 0,
        reflect_y: input.mode & (1 << 14) != 0,
        rotate: op & 2 != 0,
    };
    let (factor, other) = pair(read(r::ROTTOP_DNSC));
    if factor != other || !matches!(factor, 0 | 1 | 2 | 4 | 8 | 16 | 32 | 64) {
        return Err("invalid scale");
    }
    let code = factor as u8;
    if transform.size(src) != (scale(code, dst.width()), scale(code, dst.height()))
        || transform.rotate != (input.format & (1 << 11) != 0)
        || input.yuv() != output.yuv()
        || input.ten() != output.ten()
        || read(r::SSPP_OUT_SIZE) != read(r::SSPP_SRC_SIZE)
        || read(r::SSPP_OUT_XY) != read(r::SSPP_SRC_XY)
    {
        return Err("inconsistent source and output");
    }
    let (read, source) = input.bind(maps, src.x2.cast_unsigned(), src.y2.cast_unsigned())?;
    let (write, destination) = output.bind(maps, width, height)?;
    let mut frame = Frame {
        queue,
        protected,
        source: src,
        destination: dst,
        read,
        write,
        transform,
        scale: code,
        transfer: Transfer::Opaque,
    };
    if let (Some(src), Some(dst)) = (source, destination) {
        frame.pixels(cx, src, dst, maximum)?;
    }
    Ok(frame)
}
