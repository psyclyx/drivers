//! Borrowed, checked views of FlatBuffers objects.
use crate::{Align, Error, Frame, MAX_BYTES, Result, Scalar};
use core::marker::PhantomData;

#[inline]
fn region(bytes: &[u8], at: usize, n: usize, alignment: usize) -> Result<&[u8]> {
    if !at.is_multiple_of(alignment) {
        return Err(Error::Alignment);
    }
    let end = at.checked_add(n).ok_or(Error::Length)?;
    bytes.get(at..end).ok_or(Error::Truncated)
}
#[inline]
fn number<T: Scalar>(bytes: &[u8], at: usize) -> Result<T> {
    T::decode(region(bytes, at, T::SIZE, T::SIZE)?)
}
#[inline]
fn forward(bytes: &[u8], at: usize) -> Result<usize> {
    let delta = number::<u32>(bytes, at)? as usize;
    if !(4..=MAX_BYTES).contains(&delta) {
        return Err(Error::Offset);
    }
    let target = at.checked_add(delta).ok_or(Error::Offset)?;
    region(bytes, target, 4, 4)?;
    Ok(target)
}

/// Borrowed table. Validation of the table header is eager. Validation
/// of an individual field, including child offsets, happens on access.
#[derive(Debug, Clone, Copy)]
pub struct Table<'a> {
    bytes: &'a [u8],
    object: usize,
    size: usize,
    fields: &'a [u8],
}
impl<'a> Table<'a> {
    /// Follow the four-byte root offset of an unprefixed packet.
    pub fn root(bytes: &'a [u8]) -> Result<Self> {
        Self::open(bytes, Frame::PLAIN)
    }
    /// Verify framing, optional identifier and root table.
    pub fn open(bytes: &'a [u8], frame: Frame) -> Result<Self> {
        if bytes.len() > MAX_BYTES {
            return Err(Error::Length);
        }
        let prefix = frame.prefix();
        if frame.size_prefixed && number::<u32>(bytes, 0)? as usize != bytes.len() - prefix {
            return Err(Error::Length);
        }
        if let Some(id) = frame.identifier
            && region(bytes, prefix + 4, 4, 1)? != id
        {
            return Err(Error::Identifier);
        }
        let object = forward(bytes, prefix)?;
        if object < frame.len() {
            return Err(Error::Offset);
        }
        Self::at(bytes, object)
    }
    fn at(bytes: &'a [u8], object: usize) -> Result<Self> {
        let displacement = number::<i32>(bytes, object)?;
        // Deduplicated vtables can lie on either side of the object.
        let table = if displacement < 0 {
            object.checked_add(displacement.unsigned_abs() as usize)
        } else {
            object.checked_sub(displacement.unsigned_abs() as usize)
        }
        .ok_or(Error::Vtable)?;
        let length = usize::from(number::<u16>(bytes, table)?);
        let size = usize::from(number::<u16>(bytes, table + 2)?);
        if length < 4 || !length.is_multiple_of(2) || size < 4 {
            return Err(Error::Vtable);
        }
        let raw = region(bytes, table, length, 2)?;
        region(bytes, object, size, 4)?;
        if table < object + size && object < table + length {
            return Err(Error::Vtable);
        }
        Ok(Self {
            bytes,
            object,
            size,
            fields: &raw[4..],
        })
    }
    /// Number of explicit vtable entries, including omitted middle fields.
    pub const fn slots(self) -> usize {
        self.fields.len() / 2
    }
    /// Length of the inline object including its vtable displacement.
    pub const fn size(self) -> usize {
        self.size
    }
    fn location(self, slot: u16, width: usize, alignment: usize) -> Result<Option<usize>> {
        if usize::from(slot) >= self.slots() {
            return Ok(None);
        }
        let offset = usize::from(number::<u16>(self.fields, usize::from(slot) * 2)?);
        if offset == 0 {
            return Ok(None);
        }
        if offset < 4 || offset > self.size || width > self.size - offset {
            return Err(Error::Vtable);
        }
        let at = self.object + offset;
        if !at.is_multiple_of(alignment) {
            return Err(Error::Alignment);
        }
        Ok(Some(at))
    }
    /// Determine whether this field occupies storage.
    pub fn has(self, slot: u16) -> Result<bool> {
        Ok(self.location(slot, 1, 1)?.is_some())
    }
    /// Read an optional integer or Boolean.
    pub fn get<T: Scalar>(self, slot: u16) -> Result<Option<T>> {
        self.location(slot, T::SIZE, T::SIZE)?
            .map(|at| number(self.bytes, at))
            .transpose()
    }
    /// Read an integer or Boolean, substituting the schema default
    /// only when the field is absent.
    pub fn scalar<T: Scalar>(self, slot: u16, default: T) -> Result<T> {
        Ok(self.get(slot)?.unwrap_or(default))
    }
    /// Borrow a fixed-layout inline structure.
    pub fn inline(self, slot: u16, width: usize, alignment: Align) -> Result<Option<&'a [u8]>> {
        let align = alignment as usize;
        if width == 0 || !width.is_multiple_of(align) {
            return Err(Error::Alignment);
        }
        self.location(slot, width, align)?
            .map(|at| region(self.bytes, at, width, align))
            .transpose()
    }
    fn reference(self, slot: u16) -> Result<Option<usize>> {
        self.location(slot, 4, 4)?
            .map(|at| forward(self.bytes, at))
            .transpose()
    }
    /// Follow one optional child table.
    pub fn table(self, slot: u16) -> Result<Option<Self>> {
        self.reference(slot)?
            .map(|at| Self::at(self.bytes, at))
            .transpose()
    }
    /// Follow a mandatory child table.
    pub fn required_table(self, slot: u16) -> Result<Self> {
        self.table(slot)?.ok_or(Error::Missing)
    }
    fn elements(
        self,
        slot: u16,
        width: usize,
        alignment: usize,
    ) -> Result<Option<(usize, &'a [u8])>> {
        let Some(at) = self.reference(slot)? else {
            return Ok(None);
        };
        let count = number::<u32>(self.bytes, at)? as usize;
        let n = count.checked_mul(width).ok_or(Error::Length)?;
        let start = at + 4;
        Ok(Some((
            start,
            region(self.bytes, start, n, if n == 0 { 1 } else { alignment })?,
        )))
    }
    /// Borrow the bytes of a vector of fixed-width inline structures.
    pub fn structures(self, slot: u16, width: usize, alignment: Align) -> Result<Option<&'a [u8]>> {
        let a = alignment as usize;
        if width == 0 || !width.is_multiple_of(a) {
            return Err(Error::Alignment);
        }
        Ok(self.elements(slot, width, a)?.map(|(_, b)| b))
    }
    /// Borrow a byte vector. No string terminator is expected.
    pub fn bytes(self, slot: u16) -> Result<Option<&'a [u8]>> {
        Ok(self.elements(slot, 1, 1)?.map(|(_, b)| b))
    }
    /// Borrow a mandatory byte vector.
    pub fn required_bytes(self, slot: u16) -> Result<&'a [u8]> {
        self.bytes(slot)?.ok_or(Error::Missing)
    }
    /// Read a root table stored inside a byte vector.
    pub fn nested(self, slot: u16) -> Result<Option<Self>> {
        self.bytes(slot)?.map(Self::root).transpose()
    }
    /// Verify a FlatBuffers string's UTF-8 and trailing NUL.
    pub fn text(self, slot: u16) -> Result<Option<&'a str>> {
        let Some((start, bytes)) = self.elements(slot, 1, 1)? else {
            return Ok(None);
        };
        if self.bytes.get(start + bytes.len()) != Some(&0) {
            return Err(Error::Text);
        }
        core::str::from_utf8(bytes)
            .map(Some)
            .map_err(|_| Error::Text)
    }
    /// Read a vector of primitive scalars.
    pub fn vector<T: Scalar>(self, slot: u16) -> Result<Option<Vector<'a, T>>> {
        Ok(self
            .elements(slot, T::SIZE, T::SIZE)?
            .map(|(_, bytes)| Vector {
                bytes,
                marker: PhantomData,
            }))
    }
    /// Read a vector of table offsets. Individual tables are checked on access.
    pub fn tables(self, slot: u16) -> Result<Option<Tables<'a>>> {
        Ok(self.elements(slot, 4, 4)?.map(|(start, raw)| Tables {
            bytes: self.bytes,
            start,
            count: raw.len() / 4,
        }))
    }
}
/// Checked vector of scalar values.
#[derive(Clone, Copy, Debug)]
pub struct Vector<'a, T> {
    bytes: &'a [u8],
    marker: PhantomData<T>,
}
impl<'a, T: Scalar> Vector<'a, T> {
    /// Number of elements.
    pub const fn len(self) -> usize {
        self.bytes.len() / T::SIZE
    }
    /// Whether the vector contains no elements.
    pub const fn is_empty(self) -> bool {
        self.bytes.is_empty()
    }
    /// Decode one scalar at a zero-based index.
    pub fn get(self, index: usize) -> Result<T> {
        if index >= self.len() {
            return Err(Error::Index);
        }
        number(self.bytes, index * T::SIZE)
    }
    /// Decode each element in wire order.
    pub fn iter(self) -> impl DoubleEndedIterator<Item = Result<T>> + ExactSizeIterator + 'a
    where
        T: 'a,
    {
        self.bytes.chunks_exact(T::SIZE).map(T::decode)
    }
}
/// Checked vector of table references.
#[derive(Clone, Copy, Debug)]
pub struct Tables<'a> {
    bytes: &'a [u8],
    start: usize,
    count: usize,
}
impl<'a> Tables<'a> {
    /// Number of table references.
    pub const fn len(self) -> usize {
        self.count
    }
    /// Whether there are no table references.
    pub const fn is_empty(self) -> bool {
        self.count == 0
    }
    /// Follow and validate one table.
    pub fn get(self, index: usize) -> Result<Table<'a>> {
        if index >= self.count {
            return Err(Error::Index);
        }
        let target = forward(self.bytes, self.start + 4 * index)?;
        Table::at(self.bytes, target)
    }
    /// Follow the table references in wire order.
    pub fn iter(
        self,
    ) -> impl DoubleEndedIterator<Item = Result<Table<'a>>> + ExactSizeIterator + 'a {
        (0..self.count).map(move |i| self.get(i))
    }
}
