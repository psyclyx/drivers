//! Byte-oriented codecs for variable-width QMI structures.
//!
//! Readers borrow field data. A writer first measures and validates an
//! element, then writes it directly into an exact-size TLV reservation.
//! Use pure, deterministic [`Element`] implementations. A writer error
//! invalidates the pending message, which the caller must discard.
use crate::{Builder, Error, Message, ServiceError, ServiceResult};

/// Cursor over one packed field. All nested errors retain the enclosing tag.
#[derive(Clone, Copy, Debug)]
pub struct Reader<'a> {
    bytes: &'a [u8],
    tag: u8,
}
impl<'a> Reader<'a> {
    /// Begin a packed field.
    pub const fn new(bytes: &'a [u8], tag: u8) -> Self {
        Self { bytes, tag }
    }
    /// TLV tag used in diagnostics.
    pub const fn tag(self) -> u8 {
        self.tag
    }
    /// Unconsumed suffix.
    pub const fn rest(self) -> &'a [u8] {
        self.bytes
    }
    /// Verify exact consumption.
    pub fn finish(self) -> ServiceResult<()> {
        if self.bytes.is_empty() {
            Ok(())
        } else {
            Err(Error::Width(self.tag).into())
        }
    }
    /// Consume a bounded prefix.
    pub fn take(&mut self, n: usize) -> ServiceResult<&'a [u8]> {
        let (field, tail) = self
            .bytes
            .split_at_checked(n)
            .ok_or(Error::Width(self.tag))?;
        self.bytes = tail;
        Ok(field)
    }
    /// Read a fixed-width value.
    pub fn array<const N: usize>(&mut self) -> ServiceResult<[u8; N]> {
        let (field, tail) = self
            .bytes
            .split_first_chunk()
            .ok_or(Error::Width(self.tag))?;
        self.bytes = tail;
        Ok(*field)
    }
    /// Read one byte.
    pub fn u8(&mut self) -> ServiceResult<u8> {
        Ok(self.array::<1>()?[0])
    }
    /// Read an embedded little-endian 16-bit field.
    pub fn u16(&mut self) -> ServiceResult<u16> {
        Ok(u16::from_le_bytes(self.array()?))
    }
    /// Read an embedded little-endian 32-bit field.
    pub fn u32(&mut self) -> ServiceResult<u32> {
        Ok(u32::from_le_bytes(self.array()?))
    }
    /// Read an embedded little-endian 64-bit field.
    pub fn u64(&mut self) -> ServiceResult<u64> {
        Ok(u64::from_le_bytes(self.array()?))
    }
    /// Read a QMI_DATA_LEN field. The maximum determines the encoded width.
    pub fn count(&mut self, max: u16) -> ServiceResult<usize> {
        let n = if max < 256 {
            u16::from(self.u8()?)
        } else {
            self.u16()?
        };
        if n > max {
            return Err(ServiceError::Value(self.tag));
        }
        Ok(usize::from(n))
    }
    /// Consume a length-prefixed byte sequence.
    pub fn octets(&mut self, max: u16) -> ServiceResult<&'a [u8]> {
        let n = self.count(max)?;
        self.take(n)
    }
}
/// Writer for a packed field. Available inside an [`Element::write`] method.
pub struct Writer<'a> {
    dst: Option<&'a mut [u8]>,
    at: usize,
    tag: u8,
}
impl Writer<'_> {
    /// TLV tag used in diagnostics.
    pub const fn tag(&self) -> u8 {
        self.tag
    }
    /// Append bytes without a prefix.
    pub fn bytes(&mut self, v: &[u8]) -> ServiceResult<()> {
        let end = self
            .at
            .checked_add(v.len())
            .filter(|&n| n <= crate::MAX_PAYLOAD)
            .ok_or(Error::Length)?;
        if let Some(b) = &mut self.dst {
            b.get_mut(self.at..end)
                .ok_or(Error::Width(self.tag))?
                .copy_from_slice(v);
        }
        self.at = end;
        Ok(())
    }
    /// Write one byte.
    pub fn u8(&mut self, v: u8) -> ServiceResult<()> {
        self.bytes(&[v])
    }
    /// Write an embedded little-endian 16-bit field.
    pub fn u16(&mut self, v: u16) -> ServiceResult<()> {
        self.bytes(&v.to_le_bytes())
    }
    /// Write an embedded little-endian 32-bit field.
    pub fn u32(&mut self, v: u32) -> ServiceResult<()> {
        self.bytes(&v.to_le_bytes())
    }
    /// Write an embedded little-endian 64-bit field.
    pub fn u64(&mut self, v: u64) -> ServiceResult<()> {
        self.bytes(&v.to_le_bytes())
    }
    /// Encode a QMI_DATA_LEN prefix after checking the schema limit.
    pub fn count(&mut self, n: usize, max: u16) -> ServiceResult<()> {
        if n > usize::from(max) {
            return Err(ServiceError::Value(self.tag));
        }
        if max < 256 {
            self.u8(n as u8)
        } else {
            self.u16(n as u16)
        }
    }
    /// Write a length-prefixed byte sequence.
    pub fn octets(&mut self, b: &[u8], max: u16) -> ServiceResult<()> {
        self.count(b.len(), max)?;
        self.bytes(b)
    }
}
/// Variable-width packed field or array member. Use [`super::Record`]
/// for fixed-size structures.
pub trait Element<'a>: Copy {
    /// Advance by one element. A member of a counted sequence must be nonempty.
    fn read(reader: &mut Reader<'a>) -> ServiceResult<Self>;
    /// Encode one element. This method runs once for sizing and once for output.
    fn write(&self, writer: &mut Writer<'_>) -> ServiceResult<()>;
}
/// Read one complete packed TLV value.
pub fn read<'a, T: Element<'a>>(b: &'a [u8], tag: u8) -> ServiceResult<T> {
    let mut r = Reader::new(b, tag);
    let v = T::read(&mut r)?;
    r.finish()?;
    Ok(v)
}
/// Append one variable-width TLV.
pub fn write<'a, T: Element<'a>>(w: &mut Builder<'_>, tag: u8, value: &T) -> ServiceResult<()> {
    encode(w, tag, |out| value.write(out))
}
fn encode(
    w: &mut Builder<'_>,
    tag: u8,
    fill: impl Fn(&mut Writer<'_>) -> ServiceResult<()>,
) -> ServiceResult<()> {
    let mut size = Writer {
        dst: None,
        at: 0,
        tag,
    };
    fill(&mut size)?;
    let bytes = w.reserve(tag, size.at)?;
    let mut out = Writer {
        dst: Some(bytes),
        at: 0,
        tag,
    };
    fill(&mut out)?;
    if out.at != size.at {
        return Err(Error::Width(tag).into());
    }
    Ok(())
}

#[derive(Clone, Copy, Debug)]
enum Source<'a, T> {
    Values(&'a [T]),
    Bytes(Reader<'a>, usize),
}
/// Counted variable-width records, validated before iteration.
#[derive(Clone, Copy, Debug)]
pub struct Sequence<'a, T>(Source<'a, T>);
impl<'a, T: Element<'a>> Sequence<'a, T> {
    /// Borrow values for encoding.
    pub const fn new(values: &'a [T]) -> Self {
        Self(Source::Values(values))
    }
    /// Read all entries and validate the enclosing field ends exactly there.
    pub fn parse(b: &'a [u8], tag: u8, max: u16) -> ServiceResult<Self> {
        let mut r = Reader::new(b, tag);
        let list = Self::take(&mut r, max)?;
        r.finish()?;
        Ok(list)
    }
    /// Decode an optional counted field.
    pub fn optional(msg: Message<'a>, tag: u8, max: u16) -> ServiceResult<Option<Self>> {
        msg.get(tag)?.map(|b| Self::parse(b, tag, max)).transpose()
    }
    /// Read a counted array inside a larger packed structure.
    pub fn take(r: &mut Reader<'a>, max: u16) -> ServiceResult<Self> {
        let count = r.count(max)?;
        Self::take_entries(r, count)
    }
    // Some message lists encode a 32-bit count outside QMI_DATA_LEN.
    pub(crate) fn take_entries(r: &mut Reader<'a>, count: usize) -> ServiceResult<Self> {
        let start = *r;
        if count > r.bytes.len() {
            return Err(Error::Width(r.tag).into());
        }
        for _ in 0..count {
            let n = r.bytes.len();
            T::read(r)?;
            if r.bytes.len() >= n {
                return Err(Error::Width(r.tag).into());
            }
        }
        let bytes = &start.bytes[..start.bytes.len() - r.bytes.len()];
        Ok(Self(Source::Bytes(Reader::new(bytes, r.tag), count)))
    }
    /// Append a counted field.
    pub fn write(self, w: &mut Builder<'_>, tag: u8, max: u16) -> ServiceResult<()> {
        encode(w, tag, |out| self.put(out, max))
    }
    /// Append the count and elements inside a larger packed structure.
    pub fn put(self, out: &mut Writer<'_>, max: u16) -> ServiceResult<()> {
        out.count(self.len(), max)?;
        self.put_entries(out)
    }
    pub(crate) fn put_entries(self, out: &mut Writer<'_>) -> ServiceResult<()> {
        match self.0 {
            Source::Bytes(r, _) => out.bytes(r.bytes)?,
            Source::Values(entries) => {
                for e in entries {
                    let at = out.at;
                    e.write(out)?;
                    if out.at == at {
                        return Err(Error::Width(out.tag).into());
                    }
                }
            }
        }
        Ok(())
    }
    /// Number of records.
    pub const fn len(self) -> usize {
        match self.0 {
            Source::Bytes(_, n) => n,
            Source::Values(entries) => entries.len(),
        }
    }
    /// Whether the count is zero.
    pub const fn is_empty(self) -> bool {
        self.len() == 0
    }
    /// Read in wire order. Decoding each record once avoids quadratic walks.
    pub fn iter(self) -> impl Iterator<Item = T> + 'a {
        let mut source = self.0;
        core::iter::from_fn(move || match &mut source {
            Source::Values(entries) => {
                let (first, rest) = entries.split_first()?;
                *entries = rest;
                Some(*first)
            }
            Source::Bytes(r, n) => {
                *n = n.checked_sub(1)?;
                T::read(r).ok()
            }
        })
    }
}
