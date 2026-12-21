//! Buffer-relative storage and checked bus-facing plane addresses.
use crate::{Error, Rect, Result};
use hw::{BusAddr, Segment};

/// Byte address in the engine's DMA pool.
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq)]
pub struct Address {
    /// Pool index.
    pub buffer: u8,
    /// Byte offset in the mapping.
    pub offset: u32,
}
impl Address {
    /// A buffer-relative location.
    #[inline]
    pub const fn new(buffer: u8, offset: u32) -> Self {
        Self { buffer, offset }
    }
    /// The first byte in a buffer.
    #[inline]
    pub const fn base(buffer: u8) -> Self {
        Self::new(buffer, 0)
    }
}
/// Storage for one image. Plane indices are in hardware order.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Storage {
    /// One contiguous allocation with the layout's offsets.
    Packed(Address),
    /// Per-plane mappings or offsets overriding the contiguous offsets.
    Split([Address; 4]),
}
impl Storage {
    /// One complete image starting at the beginning of a mapping.
    #[inline]
    pub const fn one(index: u8) -> Self {
        Self::Packed(Address::base(index))
    }
}
/// Image with device-specific format and modifier.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Image<F> {
    /// Engine format or format and memory modifier.
    pub format: F,
    /// Stored width in luma pixels.
    pub width: u32,
    /// Stored height in luma pixels.
    pub height: u32,
    /// Source crop or destination subrectangle.
    pub crop: Rect,
    /// Source or destination memory.
    pub storage: Storage,
}
impl<F> Image<F> {
    /// Full image region. Call [`Self::check`] before use.
    pub const fn new(format: F, width: u32, height: u32, storage: Storage) -> Self {
        Self {
            format,
            width,
            height,
            crop: Rect::from_size(width, height),
            storage,
        }
    }
    /// Require positive in-bounds edges on the given sampling grid.
    /// All checks precede any narrowing of signed crop coordinates.
    #[inline]
    pub fn check(&self, maximum: u32, sampling: (u32, u32)) -> Result<()> {
        let r = self.crop;
        let (h, v) = sampling;
        if h == 0
            || v == 0
            || self.width > maximum
            || self.height > maximum
            || self.width > i32::MAX as u32
            || self.height > i32::MAX as u32
            || !r.is_visible()
            || r.x1 < 0
            || r.y1 < 0
            || r.x2.cast_unsigned() > self.width
            || r.y2.cast_unsigned() > self.height
            || ![self.width, r.x1.cast_unsigned(), r.x2.cast_unsigned()]
                .iter()
                .all(|x| x.is_multiple_of(h))
            || ![self.height, r.y1.cast_unsigned(), r.y2.cast_unsigned()]
                .iter()
                .all(|y| y.is_multiple_of(v))
        {
            return Err(Error::Geometry);
        }
        Ok(())
    }
}
/// Hardware plane description. Active lanes have a nonzero byte length.
/// Every offset refers to a contiguous representation of this image.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Layout {
    /// Pitch in bytes, zero for an implicit stride.
    pub pitch: [u32; 4],
    /// Required storage per lane, including hardware padding.
    pub bytes: [u32; 4],
    /// Offsets for [`Storage::Packed`].
    pub offsets: [u32; 4],
    /// Required power-of-two base alignment per lane.
    pub align: [u32; 4],
    /// Required packed allocation including tail padding.
    pub total: u32,
}
impl Layout {
    /// Pack planes in numerical order with alignment between active lanes.
    pub fn sequential(pitch: [u32; 4], bytes: [u32; 4], align: [u32; 4]) -> Result<Self> {
        let mut offsets = [0; 4];
        let mut total = 0u32;
        for i in 0..4 {
            if bytes[i] == 0 {
                continue;
            }
            if !align[i].is_power_of_two() {
                return Err(Error::Layout);
            }
            offsets[i] = total
                .checked_next_multiple_of(align[i])
                .ok_or(Error::Layout)?;
            total = offsets[i].checked_add(bytes[i]).ok_or(Error::Layout)?;
        }
        if total == 0 {
            return Err(Error::Layout);
        }
        Ok(Self {
            pitch,
            bytes,
            offsets,
            align,
            total,
        })
    }
    /// Check sizes and pairwise separation without assuming that memory
    /// order matches hardware register order.
    pub fn check(self) -> Result<()> {
        if self.total == 0 || self.bytes == [0; 4] {
            return Err(Error::Layout);
        }
        for (i, &n) in self.bytes.iter().enumerate() {
            if n == 0 {
                continue;
            }
            let off = self.offsets[i];
            if !self.align[i].is_power_of_two() || off > self.total || n > self.total - off {
                return Err(Error::Layout);
            }
            for j in 0..i {
                if self.bytes[j] != 0
                    && self.offsets[j] < off + n
                    && off < self.offsets[j] + self.bytes[j]
                {
                    return Err(Error::Overlap);
                }
            }
        }
        Ok(())
    }
    /// Translate a contiguous segment. The input can be larger than
    /// the image. Only the required lengths appear in the result.
    pub fn packed(self, mapping: Segment) -> Result<Planes> {
        self.check()?;
        if mapping.len < self.total {
            return Err(Error::Mapping);
        }
        let mut segments = [Segment::default(); 4];
        for (i, segment) in segments.iter_mut().enumerate() {
            if self.bytes[i] != 0 {
                *segment = resolve(mapping, self.offsets[i], self.bytes[i], self.align[i])?;
            }
        }
        Ok(Planes {
            segments,
            pitch: self.pitch,
        })
    }
}
/// Resolved plane locations and pitches. Inactive slots are zero.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Planes {
    /// Active portions of the allocation.
    pub segments: [Segment; 4],
    /// Byte pitches for matching hardware lanes.
    pub pitch: [u32; 4],
}
/// Validate and resolve a nonempty slice, including untrusted mappings.
#[inline]
pub(crate) fn resolve(base: Segment, offset: u32, bytes: u32, align: u32) -> Result<Segment> {
    if bytes == 0
        || !align.is_power_of_two()
        || offset > base.len
        || bytes > base.len - offset
        || base.addr.0.checked_add(u64::from(base.len)).is_none()
    {
        return Err(Error::Mapping);
    }
    let address = BusAddr(base.addr.0 + u64::from(offset));
    if !address.is_aligned(u64::from(align)) {
        return Err(Error::Mapping);
    }
    Ok(Segment::new(address, bytes))
}
#[inline]
pub(crate) fn overlaps(a: Segment, b: Segment) -> bool {
    a.len != 0 && b.len != 0 && a.addr.0 < b.end() && b.addr.0 < a.end()
}
