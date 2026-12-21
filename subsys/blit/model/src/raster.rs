//! Checked linear raster access. The hardware models independently
//! decode register formats to these memory operations.

use crate::{Error, Mappings, Result};
use blit::Planes;
use hw::{BusAddr, Segment};
use sim::Bus;

/// Full-scale unsigned components in R,G,B,A or Y,Cb,Cr,A order.
/// Missing alpha reads as opaque.
#[derive(Debug, Default, Clone, Copy, PartialEq, Eq)]
pub struct Sample(pub [u16; 4]);
impl Sample {
    /// Expand an 8-bit component tuple without loss.
    pub fn from_bytes(channels: [u8; 4]) -> Self {
        Self(channels.map(|n| u16::from(n) * 257))
    }
    /// Round each component to the nearest 8-bit level.
    pub fn bytes(self) -> [u8; 4] {
        self.0.map(|n| ((u32::from(n) + 128) / 257) as u8)
    }
}
/// Storage of 10- or 12-bit components in each semiplanar row.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum Alignment {
    /// Consecutive bits in little-endian order, starting at bit zero.
    Packed,
    /// Upper bits of a 16-bit little-endian word.
    High,
    /// Lower bits of a 16-bit little-endian word.
    Low,
}
/// Memory coding, independent of any hardware format number.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum Format {
    /// One to four bytes per pixel, 0 through 16 bits per channel.
    Packed {
        /// Destination component of each field from the low bits up.
        /// Four selects a zero filler on write and discards on read.
        lanes: [u8; 4],
        /// Bit count in the same order. Zero omits a field.
        bits: [u8; 4],
    },
    /// Two interleaved 4:2:2 pixels per word.
    Pair {
        /// First byte of the pair is chroma.
        chroma_first: bool,
        /// Cr precedes Cb.
        reverse: bool,
    },
    /// Luma and one interleaved chroma plane.
    Semi {
        /// Horizontal sample divisor, one or two.
        horizontal: u8,
        /// Vertical sample divisor, one or two.
        vertical: u8,
        /// Cr precedes Cb.
        reverse: bool,
        /// High-aligned ten-bit components in 16-bit words.
        ten: bool,
    },
    /// Semiplanar 4:2:x with the high eight bits in Y and UV, and
    /// the low two bits in planes 2 and 3. The leftmost sample is
    /// in bits 1:0 of each auxiliary byte.
    Split {
        /// Vertical sample divisor, one or two.
        vertical: u8,
        /// Cr precedes Cb.
        reverse: bool,
    },
    /// Four little-endian 10-bit samples per five bytes in each
    /// semiplanar 4:2:x plane.
    Packed10 {
        /// Vertical sample divisor, one or two.
        vertical: u8,
        /// Cr precedes Cb.
        reverse: bool,
    },
    /// Semiplanar 4:2:x with 10- or 12-bit components. The last
    /// pair of samples can occupy a partial byte group.
    HighDepth {
        /// Vertical sample divisor, one or two.
        vertical: u8,
        /// Cr precedes Cb.
        reverse: bool,
        /// Precision of one component, either 10 or 12.
        bits: u8,
        /// Word alignment or tight packing.
        alignment: Alignment,
    },
    /// Three separate byte planes with 4:2:2 sampling.
    Planar422 {
        /// Cr precedes Cb.
        reverse: bool,
    },
    /// Three separate byte planes with 4:2:0 sampling.
    Planar {
        /// Cr precedes Cb.
        reverse: bool,
    },
}

fn expand(value: u32, mask: u32) -> u16 {
    ((value * 65535 + mask / 2) / mask) as u16
}
fn narrow(value: u16, mask: u32) -> u32 {
    (u32::from(value) * mask + 32767) / 65535
}

impl Format {
    /// Number of pixels sharing chroma on each axis.
    pub const fn sampling(self) -> (u32, u32) {
        match self {
            Self::Packed { .. } => (1, 1),
            Self::Pair { .. } | Self::Planar422 { .. } => (2, 1),
            Self::Split { vertical, .. }
            | Self::Packed10 { vertical, .. }
            | Self::HighDepth { vertical, .. } => (2, vertical as u32),
            Self::Planar { .. } => (2, 2),
            Self::Semi {
                horizontal,
                vertical,
                ..
            } => (horizontal as u32, vertical as u32),
        }
    }
    const fn depth(self) -> Option<(u8, Alignment)> {
        match self {
            Self::HighDepth {
                bits, alignment, ..
            } => Some((bits, alignment)),
            Self::Packed10 { .. } => Some((10, Alignment::Packed)),
            Self::Semi { ten: true, .. } => Some((10, Alignment::High)),
            _ => None,
        }
    }
    fn unit(self) -> Result<u32> {
        Ok(match self {
            Self::Packed { lanes, bits } => {
                if lanes.iter().any(|n| *n > 4) || bits.iter().any(|n| *n > 16) {
                    return Err(Error::Format);
                }
                let sum = bits.into_iter().sum::<u8>();
                if !matches!(sum, 8 | 16 | 24 | 32) {
                    return Err(Error::Format);
                }
                u32::from(sum / 8)
            }
            Self::Pair { .. } | Self::Semi { ten: true, .. } => 2,
            Self::HighDepth {
                bits, alignment, ..
            } => {
                if !matches!(bits, 10 | 12) {
                    return Err(Error::Format);
                }
                if alignment == Alignment::Packed { 1 } else { 2 }
            }
            _ => 1,
        })
    }
}
/// Validated rectangular view over one or more planes.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct Raster {
    format: Format,
    planes: Planes,
    unit: u32,
    width: u32,
    height: u32,
}
impl Raster {
    /// Validate all rows before reading or producing any output.
    pub fn bind(
        maps: &Mappings,
        format: Format,
        addresses: [u64; 4],
        pitch: [u32; 4],
        width: u32,
        height: u32,
    ) -> Result<Self> {
        let (horizontal, vertical) = format.sampling();
        if !matches!(horizontal, 1 | 2) || !matches!(vertical, 1 | 2) {
            return Err(Error::Format);
        }
        let unit = format.unit()?;
        if (matches!(format, Format::Packed10 { .. }) && !width.is_multiple_of(4))
            || (matches!(format, Format::HighDepth { .. }) && !width.is_multiple_of(2))
        {
            return Err(Error::Extent);
        }
        let bytes = if let Some((bits, Alignment::Packed)) = format.depth() {
            u32::try_from((u64::from(width) * u64::from(bits)).div_ceil(8))
                .map_err(|_| Error::Extent)?
        } else {
            width.checked_mul(unit).ok_or(Error::Extent)?
        };
        let mut segments = [Segment::default(); 4];
        segments[0] = maps.plane(addresses[0], pitch[0], bytes, height)?;
        let columns = width.div_ceil(horizontal);
        let rows = height.div_ceil(vertical);
        match format {
            Format::Packed { .. } => (),
            Format::Packed10 { .. } | Format::HighDepth { .. } => {
                segments[1] = maps.plane(addresses[1], pitch[1], bytes, rows)?;
            }
            Format::Pair { .. } => {
                if !width.is_multiple_of(2) {
                    return Err(Error::Extent);
                }
            }
            Format::Split { .. } | Format::Semi { .. } => {
                let n = columns.checked_mul(2 * unit).ok_or(Error::Extent)?;
                segments[1] = maps.plane(addresses[1], pitch[1], n, rows)?;
                if matches!(format, Format::Split { .. }) {
                    segments[2] = maps.plane(addresses[2], pitch[2], width.div_ceil(4), height)?;
                    segments[3] = maps.plane(addresses[3], pitch[3], n.div_ceil(4), rows)?;
                }
            }
            Format::Planar { .. } | Format::Planar422 { .. } => {
                for i in 1..=2 {
                    segments[i] = maps.plane(addresses[i], pitch[i], columns, rows)?;
                }
            }
        }
        Ok(Self {
            format,
            planes: Planes { segments, pitch },
            unit,
            width,
            height,
        })
    }
    /// Validated DMA spans.
    pub const fn planes(&self) -> Planes {
        self.planes
    }
    /// Color or chroma layout.
    pub const fn format(&self) -> Format {
        self.format
    }
    fn address(&self, plane: usize, offset: u32, y: u32) -> BusAddr {
        let v = self.planes.segments[plane].addr.0
            + u64::from(self.planes.pitch[plane]) * u64::from(y)
            + u64::from(offset);
        BusAddr(v)
    }
    fn chroma(&self, x: u32, y: u32, reverse: bool) -> (BusAddr, BusAddr) {
        let (horizontal, vertical) = self.format.sampling();
        let col = x / horizontal;
        let line = y / vertical;
        let (a, b) = if matches!(
            self.format,
            Format::Planar { .. } | Format::Planar422 { .. }
        ) {
            (self.address(1, col, line), self.address(2, col, line))
        } else {
            let offset = col * 2 * self.unit;
            (
                self.address(1, offset, line),
                self.address(1, offset + self.unit, line),
            )
        };
        if reverse { (b, a) } else { (a, b) }
    }
    fn lsb(&self, plane: usize, addr: BusAddr) -> (BusAddr, u32) {
        let relative = (addr.0 - self.planes.segments[plane].addr.0) as u32;
        let pitch = self.planes.pitch[plane];
        let column = relative % pitch;
        (
            self.address(plane + 2, column / 4, relative / pitch),
            (column % 4) * 2,
        )
    }
    // Like split planes, the caller supplies the logical component
    // index in the row. A packed component always spans two bytes.
    fn sample_word(&self, plane: usize, addr: BusAddr) -> Option<(BusAddr, u32, u32, Alignment)> {
        let (bits, alignment) = self.format.depth()?;
        let mask = (1_u32 << bits) - 1;
        let (address, shift) = match alignment {
            Alignment::Packed => {
                let relative = (addr.0 - self.planes.segments[plane].addr.0) as u32;
                let pitch = self.planes.pitch[plane];
                let bit = u64::from(relative % pitch) * u64::from(bits);
                (
                    self.address(plane, (bit / 8) as u32, relative / pitch),
                    (bit % 8) as u32,
                )
            }
            Alignment::High => (addr, u32::from(16 - bits)),
            Alignment::Low => (addr, 0),
        };
        Some((address, shift, mask, alignment))
    }
    fn read_yuv(&self, bus: &Bus, plane: usize, addr: BusAddr) -> u16 {
        let mut bytes = [0; 2];
        if let Some((at, shift, mask, _)) = self.sample_word(plane, addr) {
            bus.read(at, &mut bytes);
            return expand(u32::from(u16::from_le_bytes(bytes) >> shift) & mask, mask);
        }
        bus.read(addr, &mut bytes[..1]);
        if matches!(self.format, Format::Split { .. }) {
            let (at, shift) = self.lsb(plane, addr);
            let mut low = [0];
            bus.read(at, &mut low);
            expand(
                u32::from(bytes[0]) * 4 + u32::from((low[0] >> shift) & 3),
                1023,
            )
        } else {
            u16::from(bytes[0]) * 257
        }
    }
    fn write_yuv(&self, bus: &mut Bus, plane: usize, addr: BusAddr, value: u16) {
        if let Some((at, shift, mask, alignment)) = self.sample_word(plane, addr) {
            let mut bytes = [0; 2];
            if alignment == Alignment::Packed {
                bus.read(at, &mut bytes);
            }
            let code = narrow(value, mask) as u16;
            let word = (u16::from_le_bytes(bytes) & !((mask as u16) << shift)) | (code << shift);
            bus.write(at, &word.to_le_bytes());
        } else if matches!(self.format, Format::Split { .. }) {
            let v = narrow(value, 1023);
            bus.write(addr, &[(v >> 2) as u8]);
            let (at, shift) = self.lsb(plane, addr);
            let mut low = [0];
            bus.read(at, &mut low);
            low[0] = (low[0] & !(3 << shift)) | ((v as u8 & 3) << shift);
            bus.write(at, &low);
        } else {
            bus.write(addr, &[narrow(value, 255) as u8]);
        }
    }
    /// Read one pixel with nearest-neighbor chroma reconstruction.
    pub fn read(&self, bus: &Bus, x: u32, y: u32) -> Result<Sample> {
        if x >= self.width || y >= self.height {
            return Err(Error::Extent);
        }
        let addr = self.address(0, x * self.unit, y);
        let mut out = [0, 0, 0, u16::MAX];
        match self.format {
            Format::Packed { lanes, bits } => {
                let mut bytes = [0; 4];
                bus.read(addr, &mut bytes[..self.unit as usize]);
                let mut word = u32::from_le_bytes(bytes);
                for (lane, width) in lanes.into_iter().zip(bits) {
                    if lane < 4 && width != 0 {
                        let mask = (1 << width) - 1;
                        out[usize::from(lane)] = expand(word & mask, mask);
                    }
                    word >>= width;
                }
            }
            Format::Pair {
                chroma_first,
                reverse,
            } => {
                let addr = self.address(0, (x & !1) * 2, y);
                let mut bytes = [0; 4];
                bus.read(addr, &mut bytes);
                let c = usize::from(!chroma_first);
                let l = usize::from(chroma_first);
                out[0] = u16::from(bytes[l + 2 * (x as usize & 1)]) * 257;
                out[1] = u16::from(bytes[c + 2 * usize::from(reverse)]) * 257;
                out[2] = u16::from(bytes[c + 2 * usize::from(!reverse)]) * 257;
            }
            Format::Split { reverse, .. }
            | Format::Semi { reverse, .. }
            | Format::Packed10 { reverse, .. }
            | Format::HighDepth { reverse, .. }
            | Format::Planar422 { reverse }
            | Format::Planar { reverse } => {
                let (cb, cr) = self.chroma(x, y, reverse);
                out[0] = self.read_yuv(bus, 0, addr);
                out[1] = self.read_yuv(bus, 1, cb);
                out[2] = self.read_yuv(bus, 1, cr);
            }
        }
        Ok(Sample(out))
    }
    /// Write one pixel. For sub-sampled output the first pixel of each
    /// group supplies its shared chroma values.
    pub fn write(&self, bus: &mut Bus, x: u32, y: u32, sample: Sample) -> Result<()> {
        if x >= self.width || y >= self.height {
            return Err(Error::Extent);
        }
        let addr = self.address(0, x * self.unit, y);
        let channels = sample.0;
        match self.format {
            Format::Packed { lanes, bits } => {
                let mut word = 0;
                for (lane, width) in lanes.into_iter().zip(bits).rev() {
                    word <<= width;
                    if lane < 4 && width != 0 {
                        word |= narrow(channels[usize::from(lane)], (1 << width) - 1);
                    }
                }
                bus.write(addr, &word.to_le_bytes()[..self.unit as usize]);
            }
            Format::Pair {
                chroma_first,
                reverse,
            } => {
                let bytes = sample.bytes();
                let j = u64::from(!chroma_first);
                bus.write(BusAddr(addr.0 + u64::from(chroma_first)), &[bytes[0]]);
                if x.is_multiple_of(2) {
                    bus.write(BusAddr(addr.0 + j), &[bytes[1 + usize::from(reverse)]]);
                    bus.write(BusAddr(addr.0 + j + 2), &[bytes[1 + usize::from(!reverse)]]);
                }
            }
            Format::Split { reverse, .. }
            | Format::Semi { reverse, .. }
            | Format::Packed10 { reverse, .. }
            | Format::HighDepth { reverse, .. }
            | Format::Planar422 { reverse }
            | Format::Planar { reverse } => {
                self.write_yuv(bus, 0, addr, channels[0]);
                let (horizontal, vertical) = self.format.sampling();
                if x.is_multiple_of(horizontal) && y.is_multiple_of(vertical) {
                    let (cb, cr) = self.chroma(x, y, reverse);
                    self.write_yuv(bus, 1, cb, channels[1]);
                    self.write_yuv(bus, 1, cr, channels[2]);
                }
            }
        }
        Ok(())
    }
}
