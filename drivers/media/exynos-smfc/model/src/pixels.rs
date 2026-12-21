//! Independent interpretation of SMFC pixel memory, plane strides,
//! packing and full-range YCbCr conversion.
use crate::{Mapping, SmfcModel, transform::Raster};
use exynos_smfc::regs as r;
use hw::{BusAddr, Reg};
use jpeg::{Frame, Sampling};
use sim::Ctx;

#[derive(Clone, Copy)]
enum Packing {
    Gray,
    Rgb {
        bytes: usize,
        swap: bool,
    },
    Pair {
        order: usize,
    },
    Planes {
        h: usize,
        v: usize,
        interleaved: bool,
        swap: bool,
    },
}
impl Packing {
    fn decode(bits: u32) -> Option<Self> {
        let (h, v, interleaved, swap) = match bits {
            0x20 => return Some(Self::Gray),
            0x101 | 0x4000_0101 => {
                return Some(Self::Rgb {
                    bytes: 2,
                    swap: bits != 0x101,
                });
            }
            0x181 | 0x4000_0181 => {
                return Some(Self::Rgb {
                    bytes: 3,
                    swap: bits != 0x181,
                });
            }
            0x141 | 0x4000_0141 => {
                return Some(Self::Rgb {
                    bytes: 4,
                    swap: bits == 0x141,
                });
            }
            _ if bits & !0x3000_0000 == 0x4003 => {
                return Some(Self::Pair {
                    order: (bits >> 28) as usize,
                });
            }
            0x0002_0004 | 0x0802_0004 => (2, 2, true, bits != 0x0002_0004),
            0x5003 | 0x0800_5003 => (2, 1, true, bits != 0x5003),
            0x0002_8004 | 0x0802_8004 => (2, 2, false, bits != 0x0002_8004),
            0x6003 => (2, 1, false, false),
            0xa02 => (1, 1, false, false),
            _ => return None,
        };
        Some(Self::Planes {
            h,
            v,
            interleaved,
            swap,
        })
    }

    fn load(self, planes: &[Vec<u8>; 3], x: usize, y: usize, width: usize) -> [u8; 3] {
        let idx = y * width + x;
        match self {
            Self::Gray => [planes[0][idx], 128, 128],
            Self::Rgb { bytes, swap } => {
                let src = &planes[0][idx * bytes..];
                let mut rgb = if bytes == 2 {
                    let pixel = u16::from_le_bytes([src[0], src[1]]);
                    [
                        (((pixel >> 11) * 255 + 15) / 31) as u8,
                        ((((pixel >> 5) & 63) * 255 + 31) / 63) as u8,
                        (((pixel & 31) * 255 + 15) / 31) as u8,
                    ]
                } else {
                    [src[0], src[1], src[2]]
                };
                if swap {
                    rgb.swap(0, 2);
                }
                to_yuv(rgb)
            }
            Self::Pair { order } => {
                let first = &planes[0][(idx & !1) * 2..];
                let y0 = order >> 1;
                let uv = (1 - y0) + 2 * (order & 1);
                [first[y0 + 2 * (x & 1)], first[uv], first[uv ^ 2]]
            }
            Self::Planes {
                h,
                v,
                interleaved,
                swap,
            } => {
                let pos = y / v * (width / h) + x / h;
                let (first, last) = if interleaved {
                    (planes[1][pos * 2], planes[1][pos * 2 + 1])
                } else {
                    (planes[1][pos], planes[2][pos])
                };
                if swap {
                    [planes[0][idx], last, first]
                } else {
                    [planes[0][idx], first, last]
                }
            }
        }
    }

    fn store(self, planes: &mut [Vec<u8>; 3], x: usize, y: usize, raster: &Raster) {
        let idx = y * raster.width + x;
        let pixel = raster.sample(x, y);
        match self {
            Self::Gray => planes[0][idx] = pixel[0],
            Self::Rgb { bytes, swap } => {
                let dst = &mut planes[0][idx * bytes..];
                let mut rgb = to_rgb(pixel);
                if swap {
                    rgb.swap(0, 2);
                }
                if bytes == 2 {
                    let [r, g, last] = rgb.map(u16::from);
                    let word = ((r >> 3) << 11) | ((g >> 2) << 5) | (last >> 3);
                    dst[..2].copy_from_slice(&word.to_le_bytes());
                } else {
                    dst[..3].copy_from_slice(&rgb);
                    if bytes == 4 {
                        dst[3] = 255;
                    }
                }
            }
            Self::Pair { order } => {
                let first = &mut planes[0][(idx & !1) * 2..];
                let y0 = order >> 1;
                let uv = (1 - y0) + 2 * (order & 1);
                first[y0 + 2 * (x & 1)] = pixel[0];
                if x & 1 == 0 {
                    first[uv] = raster.average(x, y, 2, 1, 1);
                    first[uv ^ 2] = raster.average(x, y, 2, 1, 2);
                }
            }
            Self::Planes {
                h,
                v,
                interleaved,
                swap,
            } => {
                planes[0][idx] = pixel[0];
                if x.is_multiple_of(h) && y.is_multiple_of(v) {
                    let pos = y / v * (raster.width / h) + x / h;
                    let first = raster.average(x, y, h, v, 1 + usize::from(swap));
                    let last = raster.average(x, y, h, v, 2 - usize::from(swap));
                    if interleaved {
                        planes[1][pos * 2] = first;
                        planes[1][pos * 2 + 1] = last;
                    } else {
                        planes[1][pos] = first;
                        planes[2][pos] = last;
                    }
                }
            }
        }
    }
}

fn channel(n: i32) -> u8 {
    ((n + 128) >> 8).clamp(0, 255).cast_unsigned() as u8
}
fn to_yuv(rgb: [u8; 3]) -> [u8; 3] {
    let [r, g, b] = rgb.map(i32::from);
    [
        channel(77 * r + 150 * g + 29 * b),
        channel(32768 - 43 * r - 85 * g + 128 * b),
        channel(32768 + 128 * r - 107 * g - 21 * b),
    ]
}
fn to_rgb(yuv: [u8; 3]) -> [u8; 3] {
    let [y, u, v] = yuv.map(i32::from);
    let (y, u, v) = (y * 256, u - 128, v - 128);
    [
        channel(y + 359 * v),
        channel(y - 88 * u - 183 * v),
        channel(y + 454 * u),
    ]
}

#[derive(Default, Clone, Copy)]
struct Plane {
    start: u64,
    stride: u64,
    row: usize,
    rows: usize,
}

impl Plane {
    fn address(self, y: usize) -> BusAddr {
        BusAddr(self.start + self.stride * y as u64)
    }
}

/// Active portions of a mapped image, after crop and row skip.
pub(crate) struct Surface {
    packing: Packing,
    planes: [Plane; 3],
    pub(crate) frame: Frame,
}

impl Surface {
    pub(crate) fn new(m: &SmfcModel, mapping: Mapping, second: bool) -> Option<Self> {
        let reg = |a: Reg<u32>, b: Reg<u32>| if second { b } else { a };
        let dims = m.word(reg(r::MAIN_IMAGE_SIZE, r::SEC_IMAGE_SIZE));
        let w = usize::from(dims as u16);
        let h = usize::from((dims >> 16) as u16);
        if !(8..=16368).contains(&w) || !(8..=16368).contains(&h) || w * h > m.config().max_pixels {
            return None;
        }
        let bits = m.word(reg(r::MAIN_IMAGE_FORMAT, r::SEC_IMAGE_FORMAT));
        let sampling = match (bits >> 24) & 7 {
            0 => Sampling::Gray,
            1 => Sampling::Y444,
            2 => Sampling::Y422,
            3 => Sampling::Y420,
            4 => Sampling::Y422V,
            5 => Sampling::Y411,
            _ => return None,
        };
        let packing = Packing::decode(bits & !0x0700_0000)?;
        let ctrl = m.word(r::MAIN_CNTL);
        if ctrl & r::HWFC != 0
            && !matches!(
                packing,
                Packing::Pair { .. }
                    | Packing::Planes {
                        h: 2,
                        v: 2,
                        interleaved: true,
                        ..
                    }
            )
        {
            return None;
        }
        let mut frame = Frame::new(w as u16, h as u16, sampling);
        if ctrl & r::RST_EN != 0 {
            frame.restart = ((ctrl & r::RST_MASK) >> 3) as u16;
        }
        let mut planes = [Plane::default(); 3];
        let mut plane = |i: usize, row: usize, rows: usize| -> Option<()> {
            let v = |a, b| u64::from(m.word(reg(a, b).at(i, 12)));
            let base = v(r::MAIN_IMAGE_BASE, r::SEC_IMAGE_BASE);
            let off = v(r::MAIN_IMAGE_PO_PLANE, r::SEC_IMAGE_PO_PLANE);
            let stride = row as u64 + v(r::MAIN_IMAGE_SO_PLANE, r::SEC_IMAGE_SO_PLANE);
            let start = base + off;
            let len = off + stride * (rows - 1) as u64 + row as u64;
            if mapping.available(base)? < len {
                return None;
            }
            planes[i] = Plane {
                start,
                stride,
                row,
                rows,
            };
            Some(())
        };
        match packing {
            Packing::Gray => plane(0, w, h)?,
            Packing::Rgb { bytes, .. } => plane(0, w * bytes, h)?,
            Packing::Pair { .. } => {
                if w & 1 != 0 {
                    return None;
                }
                plane(0, w * 2, h)?;
            }
            Packing::Planes {
                h: xd,
                v: yd,
                interleaved,
                ..
            } => {
                if !w.is_multiple_of(xd) || !h.is_multiple_of(yd) {
                    return None;
                }
                plane(0, w, h)?;
                if interleaved {
                    plane(1, w / xd * 2, h / yd)?;
                } else {
                    plane(1, w / xd, h / yd)?;
                    plane(2, w / xd, h / yd)?;
                }
            }
        }
        Some(Self {
            packing,
            planes,
            frame,
        })
    }

    pub(crate) fn blank(&self) -> Raster {
        Raster::new(
            usize::from(self.frame.width),
            usize::from(self.frame.height),
        )
    }

    pub(crate) fn read(&self, cx: &Ctx) -> Raster {
        let p = self.planes.map(|s| {
            let mut bytes = vec![0; s.row * s.rows];
            for y in 0..s.rows {
                cx.read(s.address(y), &mut bytes[y * s.row..(y + 1) * s.row]);
            }
            bytes
        });
        let mut raster = self.blank();
        for y in 0..raster.height {
            for x in 0..raster.width {
                raster.put(x, y, self.packing.load(&p, x, y, raster.width));
            }
        }
        raster
    }

    pub(crate) fn write(&self, cx: &mut Ctx, raster: &Raster) {
        let mut p = self.planes.map(|s| vec![0; s.row * s.rows]);
        for y in 0..raster.height {
            for x in 0..raster.width {
                self.packing.store(&mut p, x, y, raster);
            }
        }
        for (s, bytes) in self.planes.iter().zip(&p) {
            for y in 0..s.rows {
                cx.write(s.address(y), &bytes[y * s.row..(y + 1) * s.row]);
            }
        }
    }
}
