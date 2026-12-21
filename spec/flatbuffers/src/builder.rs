//! Back-to-front writer using a caller-provided byte slice.
//! All offsets are distances from the end, independent of slice capacity.
use crate::{Align, Error, Frame, MAX_BYTES, Result, Scalar};
use core::ops::Range;
/// Offset of a previously written object in the current builder.
/// Keep offsets on the builder that created them and discard them on reset.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Offset(u32);
impl Offset {
    /// Distance of the object's first byte from the end of the buffer.
    pub const fn distance(self) -> u32 {
        self.0
    }
    fn check(self, built: usize) -> Result<()> {
        if self.0 < 4 || self.0 as usize > built || !self.0.is_multiple_of(4) {
            return Err(Error::Offset);
        }
        Ok(())
    }
}
/// A field in vtable slot order. Use [`Self::Absent`] for omitted
/// optional or default-valued fields. The writer omits trailing gaps.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Field<'a> {
    /// No inline field or offset.
    Absent,
    /// A `bool` scalar.
    Bool(bool),
    /// A `u8` scalar.
    U8(u8),
    /// A `i8` scalar.
    I8(i8),
    /// A `u16` scalar.
    U16(u16),
    /// A `i16` scalar.
    I16(i16),
    /// A `u32` scalar.
    U32(u32),
    /// A `i32` scalar.
    I32(i32),
    /// A `u64` scalar.
    U64(u64),
    /// A `i64` scalar.
    I64(i64),
    /// Forward reference to an earlier object.
    Offset(Offset),
    /// Raw inline struct including its schema padding.
    Inline(Align, &'a [u8]),
}
impl Field<'_> {
    /// Include this field only when the predicate holds.
    pub const fn when(self, present: bool) -> Self {
        if present { self } else { Self::Absent }
    }
    fn layout(self) -> Result<(usize, usize)> {
        let width = match self {
            Self::Absent => return Ok((0, 1)),
            Self::Bool(_) | Self::U8(_) | Self::I8(_) => 1,
            Self::U16(_) | Self::I16(_) => 2,
            Self::U32(_) | Self::I32(_) | Self::Offset(_) => 4,
            Self::U64(_) | Self::I64(_) => 8,
            Self::Inline(align, bytes) => {
                let alignment = align as usize;
                if bytes.is_empty() || !bytes.len().is_multiple_of(alignment) {
                    return Err(Error::Alignment);
                }
                return Ok((bytes.len(), alignment));
            }
        };
        Ok((width, width))
    }
    fn write(self, dst: &mut [u8], distance: usize) -> Result<()> {
        match self {
            Self::Absent => Ok(()),
            Self::Bool(v) => v.encode(dst),
            Self::U8(v) => v.encode(dst),
            Self::I8(v) => v.encode(dst),
            Self::U16(v) => v.encode(dst),
            Self::I16(v) => v.encode(dst),
            Self::U32(v) => v.encode(dst),
            Self::I32(v) => v.encode(dst),
            Self::U64(v) => v.encode(dst),
            Self::I64(v) => v.encode(dst),
            Self::Offset(offset) => {
                let delta = distance
                    .checked_sub(offset.0 as usize)
                    .ok_or(Error::Offset)?;
                (delta as u32).encode(dst)
            }
            Self::Inline(_, bytes) => {
                dst.copy_from_slice(bytes);
                Ok(())
            }
        }
    }
}
impl From<Option<Offset>> for Field<'_> {
    fn from(offset: Option<Offset>) -> Self {
        offset.map_or(Self::Absent, Self::Offset)
    }
}
impl From<Offset> for Field<'_> {
    fn from(offset: Offset) -> Self {
        Self::Offset(offset)
    }
}

/// Backwards writer. All tables, fields, vectors and padding are
/// initialized before publication. No heap or external metadata needed.
pub struct Builder<'a> {
    bytes: &'a mut [u8],
    used: usize,
    largest: usize,
}
fn aligned(len: usize, align: usize) -> Result<usize> {
    len.checked_next_multiple_of(align).ok_or(Error::Length)
}
fn u16_len(n: usize) -> Result<u16> {
    u16::try_from(n).map_err(|_| Error::Length)
}
impl<'a> Builder<'a> {
    /// Start with empty storage. Unused bytes are never part of a frame.
    pub const fn new(bytes: &'a mut [u8]) -> Self {
        Self {
            bytes,
            used: 0,
            largest: 4,
        }
    }
    /// Current unframed length.
    pub const fn used(&self) -> usize {
        self.used
    }
    /// Discard the current contents and all previously issued offsets.
    pub fn clear(&mut self) {
        self.used = 0;
        self.largest = 4;
    }
    fn start(&self, distance: usize) -> Result<usize> {
        if distance > MAX_BYTES {
            return Err(Error::Length);
        }
        self.bytes
            .len()
            .checked_sub(distance)
            .ok_or(Error::Capacity)
    }
    // Reserve an aligned object with an immediately preceding prefix.
    // The prefix is a vtable for objects or a length for vectors.
    fn reserve(&mut self, bytes: usize, align: usize, prefix: usize) -> Result<usize> {
        let distance = aligned(self.used.checked_add(bytes).ok_or(Error::Length)?, align)?;
        let next = distance.checked_add(prefix).ok_or(Error::Length)?;
        let start = self.start(next)?;
        let previous = self.bytes.len() - self.used;
        self.bytes[start..previous].fill(0);
        self.used = next;
        self.largest = self.largest.max(align);
        Ok(start)
    }
    fn vector_area(
        &mut self,
        count: usize,
        len: usize,
        align: usize,
    ) -> Result<(Offset, Range<usize>)> {
        let count = u32::try_from(count).map_err(|_| Error::Length)?;
        let start = self.reserve(len, align.max(4), 4)?;
        self.bytes[start..start + 4].copy_from_slice(&count.to_le_bytes());
        Ok((Offset(self.used as u32), start + 4..start + 4 + len))
    }
    /// Write a byte vector without a terminator.
    pub fn bytes(&mut self, bytes: &[u8]) -> Result<Offset> {
        let (offset, area) = self.vector_area(bytes.len(), bytes.len(), 1)?;
        self.bytes[area].copy_from_slice(bytes);
        Ok(offset)
    }
    /// Fill a byte vector in place. Failure leaves prior objects available.
    pub fn fill(
        &mut self,
        len: usize,
        write: impl FnOnce(&mut [u8]) -> Result<()>,
    ) -> Result<Offset> {
        let previous = self.used;
        let (offset, area) = self.vector_area(len, len, 1)?;
        if let Err(e) = write(&mut self.bytes[area]) {
            self.used = previous;
            return Err(e);
        }
        Ok(offset)
    }
    /// Write UTF-8 followed by a NUL outside the declared length.
    pub fn text(&mut self, text: &str) -> Result<Offset> {
        let len = text.len().checked_add(1).ok_or(Error::Length)?;
        let (offset, area) = self.vector_area(text.len(), len, 1)?;
        self.bytes[area.start..area.end - 1].copy_from_slice(text.as_bytes());
        Ok(offset)
    }
    /// Write a vector of primitive scalars.
    pub fn vector<T: Scalar>(&mut self, values: &[T]) -> Result<Offset> {
        let len = values.len().checked_mul(T::SIZE).ok_or(Error::Length)?;
        let (offset, area) = self.vector_area(values.len(), len, T::SIZE)?;
        for (&value, dst) in values
            .iter()
            .zip(self.bytes[area].chunks_exact_mut(T::SIZE))
        {
            value.encode(dst)?;
        }
        Ok(offset)
    }
    /// Write a contiguous vector of fixed-width inline structs. Every
    /// struct includes the padding required by its wire alignment.
    pub fn structures(&mut self, bytes: &[u8], width: usize, alignment: Align) -> Result<Offset> {
        let align = alignment as usize;
        if width == 0 || !width.is_multiple_of(align) || !bytes.len().is_multiple_of(width) {
            return Err(Error::Alignment);
        }
        let (offset, area) = self.vector_area(bytes.len() / width, bytes.len(), align)?;
        self.bytes[area].copy_from_slice(bytes);
        Ok(offset)
    }
    /// Write a vector of offsets to previously built child tables.
    pub fn offsets(&mut self, values: &[Offset]) -> Result<Offset> {
        for &target in values {
            target.check(self.used)?;
        }
        let len = values.len().checked_mul(4).ok_or(Error::Length)?;
        let (offset, area) = self.vector_area(values.len(), len, 4)?;
        let mut distance = self.used - 4;
        for (&target, dst) in values.iter().zip(self.bytes[area].as_chunks_mut::<4>().0) {
            Field::Offset(target).write(dst, distance)?;
            distance -= 4;
        }
        Ok(offset)
    }
    /// Build a variable-length vector of child tables without a separate
    /// offsets array. Each callback has an independent builder and must
    /// return an offset from that invocation. Existing parent objects
    /// remain usable after a callback or capacity failure.
    pub fn tables<T>(
        &mut self,
        items: &[T],
        mut build: impl FnMut(&mut Builder<'_>, &T) -> Result<Offset>,
    ) -> Result<Offset> {
        self.tables_with(items.len(), |child, i| build(child, &items[i]))
    }
    /// Indexed counterpart of [`Self::tables`] for lazily decoded child
    /// tables. The index visits each element in increasing order.
    pub fn tables_with(
        &mut self,
        count: usize,
        mut build: impl FnMut(&mut Builder<'_>, usize) -> Result<Offset>,
    ) -> Result<Offset> {
        if count == 0 {
            return self.offsets(&[]);
        }
        // Initially reserve the future vector's words in the unused
        // prefix. Each child is written backwards at the other end.
        // Distances from the end survive moving that prefix into place.
        let words = count.checked_mul(4).ok_or(Error::Length)?;
        let mut cursor = self.used;
        let mut largest = self.largest;
        for index in 0..count {
            let base = aligned(cursor, 8)?;
            let end = self.start(base)?;
            let (indices, free) = self.bytes[..end]
                .split_at_mut_checked(words)
                .ok_or(Error::Capacity)?;
            let mut child = Builder::new(free);
            let root = build(&mut child, index)?;
            root.check(child.used)?;
            let target = base + root.0 as usize;
            indices[4 * index..4 * index + 4].copy_from_slice(
                &u32::try_from(target)
                    .map_err(|_| Error::Length)?
                    .to_le_bytes(),
            );
            largest = largest.max(child.largest);
            let next = base + child.used;
            let previous = self.bytes.len() - cursor;
            self.bytes[end..previous].fill(0);
            cursor = next;
        }
        let distance = aligned(cursor, 4)?;
        let total = distance
            .checked_add(words)
            .and_then(|n| n.checked_add(4))
            .ok_or(Error::Length)?;
        let start = self.start(total)?;
        let end = self.bytes.len() - cursor;
        self.bytes[start + 4 + words..end].fill(0);
        self.bytes.copy_within(..words, start + 4);
        self.bytes[start..start + 4].copy_from_slice(&(count as u32).to_le_bytes());
        let mut at = total - 4;
        for dst in self.bytes[start + 4..start + 4 + words]
            .as_chunks_mut::<4>()
            .0
        {
            let target = Offset(u32::from_le_bytes(*dst));
            Field::Offset(target).write(dst, at)?;
            at -= 4;
        }
        self.used = total;
        self.largest = largest;
        Ok(Offset(total as u32))
    }
    /// Build an independently rooted FlatBuffer inside a byte vector.
    /// The inner frame shares unused space and requires no copy.
    pub fn nested(
        &mut self,
        build: impl FnOnce(&mut Builder<'_>) -> Result<Offset>,
    ) -> Result<Offset> {
        let old_end = self.bytes.len() - self.used;
        let end = self.start(aligned(self.used, 8)?)?;
        let mut child = Builder::new(&mut self.bytes[..end]);
        let root = build(&mut child)?;
        let n = child.finish(root)?.len();
        let start = end.checked_sub(n + 4).ok_or(Error::Capacity)?;
        let total = self.bytes.len() - start;
        if total > MAX_BYTES {
            return Err(Error::Length);
        }
        self.bytes[end..old_end].fill(0);
        self.bytes[start..start + 4].copy_from_slice(&(n as u32).to_le_bytes());
        self.used = total;
        self.largest = 8;
        Ok(Offset(total as u32))
    }
    /// Write a table in schema slot order. The caller decides which
    /// fields use defaults. Every table gets a local vtable.
    pub fn table(&mut self, fields: &[Field<'_>]) -> Result<Offset> {
        let n = fields
            .iter()
            .rposition(|f| *f != Field::Absent)
            .map_or(0, |i| i + 1);
        let vlen = n
            .checked_mul(2)
            .and_then(|v| v.checked_add(4))
            .ok_or(Error::Length)?;
        let vtable_bytes = u16_len(vlen)?;
        let mut align = 4;
        let mut size = 4;
        for &field in &fields[..n] {
            if let Field::Offset(target) = field {
                target.check(self.used)?;
            }
            let (width, a) = field.layout()?;
            align = align.max(a);
            size = aligned(size, a)?.checked_add(width).ok_or(Error::Length)?;
        }
        let object_bytes = u16_len(size)?;
        let start = self.reserve(size, align, vlen)?;
        let body = start + vlen;
        self.bytes[start..start + 2].copy_from_slice(&vtable_bytes.to_le_bytes());
        self.bytes[start + 2..start + 4].copy_from_slice(&object_bytes.to_le_bytes());
        self.bytes[body..body + 4].copy_from_slice(&i32::from(vtable_bytes).to_le_bytes());
        let mut at = 4;
        for (slot, &field) in fields[..n].iter().enumerate() {
            if field == Field::Absent {
                continue;
            }
            let (width, a) = field.layout()?;
            at = aligned(at, a)?;
            let entry = start + 4 + slot * 2;
            self.bytes[entry..entry + 2].copy_from_slice(&(at as u16).to_le_bytes());
            let begin = body + at;
            let distance = self.bytes.len() - begin;
            field.write(&mut self.bytes[begin..begin + width], distance)?;
            at += width;
        }
        Ok(Offset((self.used - vlen) as u32))
    }
    fn header(&mut self, root: Offset, frame: Frame) -> Result<usize> {
        root.check(self.used)?;
        let start = self.reserve(frame.len(), self.largest, 0)?;
        let prefix = frame.prefix();
        let base = start + prefix;
        if frame.size_prefixed {
            self.bytes[start..base].copy_from_slice(&((self.used - 4) as u32).to_le_bytes());
        }
        let relative = (self.used - prefix) as u32 - root.0;
        self.bytes[base..base + 4].copy_from_slice(&relative.to_le_bytes());
        if let Some(id) = frame.identifier {
            self.bytes[base + 4..base + 8].copy_from_slice(&id);
        }
        Ok(start)
    }
    /// Complete an unprefixed packet at the end of the supplied storage.
    pub fn finish(self, root: Offset) -> Result<&'a [u8]> {
        self.finish_frame(root, Frame::PLAIN)
    }
    /// Complete a framed packet at the end of the supplied storage.
    pub fn finish_frame(mut self, root: Offset, frame: Frame) -> Result<&'a [u8]> {
        let start = self.header(root, frame)?;
        Ok(&self.bytes[start..])
    }
    /// Finish and move the unprefixed message to the front of the
    /// supplied buffer. Return the valid prefix length.
    pub fn finish_into(mut self, root: Offset) -> Result<usize> {
        let start = self.header(root, Frame::PLAIN)?;
        self.bytes.copy_within(start.., 0);
        Ok(self.used)
    }
}
