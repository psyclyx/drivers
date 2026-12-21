//! Bounded Protocol Buffers encoder. Field operations commit length
//! only after the entire field fits and nested construction succeeds.
use crate::{Error, MAX_BYTES, MAX_FIELD, Message, Result, Value, varint_len, zigzag};

/// Write the minimal varint representation into the prefix of `dst`.
pub fn encode_varint(dst: &mut [u8], mut value: u64) -> Result<usize> {
    let n = varint_len(value);
    let out = dst.get_mut(..n).ok_or(Error::Capacity)?;
    for byte in out {
        *byte = (value & 127) as u8;
        value >>= 7;
        if value != 0 {
            *byte |= 0x80;
        }
    }
    Ok(n)
}
fn key(number: u32, kind: u8) -> Result<u64> {
    if number == 0 || number > MAX_FIELD {
        return Err(Error::Number);
    }
    Ok(u64::from((number << 3) | u32::from(kind)))
}
fn sum(a: usize, b: usize) -> Result<usize> {
    a.checked_add(b)
        .filter(|n| *n <= MAX_BYTES)
        .ok_or(Error::Length)
}
/// Append fields to caller-owned storage. An error leaves all previously
/// committed fields intact. Unused bytes may have changed.
pub struct Writer<'a> {
    buffer: &'a mut [u8],
    used: usize,
}
impl<'a> Writer<'a> {
    /// Begin an empty message.
    pub const fn new(buffer: &'a mut [u8]) -> Self {
        Self { buffer, used: 0 }
    }
    /// Number of bytes committed.
    pub const fn len(&self) -> usize {
        self.used
    }
    /// Whether the message is empty.
    pub const fn is_empty(&self) -> bool {
        self.used == 0
    }
    /// Unused bytes up to the wire length limit.
    pub fn remaining(&self) -> usize {
        self.buffer.len().min(MAX_BYTES) - self.used
    }
    /// Reuse storage for another message.
    pub fn clear(&mut self) {
        self.used = 0;
    }
    /// Borrow the valid prefix.
    pub fn bytes_written(&self) -> &[u8] {
        &self.buffer[..self.used]
    }
    /// Return the completed prefix.
    pub fn finish(self) -> &'a [u8] {
        &self.buffer[..self.used]
    }
    fn range(&mut self, extra: usize) -> Result<&mut [u8]> {
        let end = sum(self.used, extra)?;
        self.buffer.get_mut(self.used..end).ok_or(Error::Capacity)
    }
    fn scalar(
        &mut self,
        field: u32,
        wire: u8,
        size: usize,
        put: impl FnOnce(&mut [u8]) -> Result<()>,
    ) -> Result<()> {
        let key = key(field, wire)?;
        let n = sum(varint_len(key), size)?;
        let bytes = self.range(n)?;
        let offset = encode_varint(bytes, key)?;
        put(&mut bytes[offset..])?;
        self.used += n;
        Ok(())
    }
    /// Copy a field, preserving its wire type.
    pub fn field(&mut self, field: u32, value: Value<'_>) -> Result<()> {
        match value {
            Value::Varint(x) => self.uint(field, x),
            Value::Fixed64(x) => self.fixed64(field, x),
            Value::Bytes(bytes) => self.bytes(field, bytes),
            Value::Fixed32(x) => self.fixed32(field, x),
        }
    }
    /// Unsigned integer or nonnegative enum discriminant.
    pub fn uint(&mut self, field: u32, value: u64) -> Result<()> {
        self.scalar(field, 0, varint_len(value), |dst| {
            encode_varint(dst, value).map(|_| ())
        })
    }
    /// Signed int32 or int64 encoded by sign extension to 64 bits.
    pub fn int(&mut self, field: u32, value: i64) -> Result<()> {
        self.uint(field, value.cast_unsigned())
    }
    /// Signed sint32 or sint64 via ZigZag encoding.
    pub fn sint(&mut self, field: u32, value: i64) -> Result<()> {
        self.uint(field, zigzag(value))
    }
    /// Boolean encoded as zero or one.
    pub fn boolean(&mut self, field: u32, value: bool) -> Result<()> {
        self.uint(field, u64::from(value))
    }
    /// Fixed32, sfixed32 or IEEE binary32 bits.
    pub fn fixed32(&mut self, field: u32, value: u32) -> Result<()> {
        self.scalar(field, 5, 4, |dst| {
            dst.copy_from_slice(&value.to_le_bytes());
            Ok(())
        })
    }
    /// Fixed64, sfixed64 or IEEE binary64 bits.
    pub fn fixed64(&mut self, field: u32, value: u64) -> Result<()> {
        self.scalar(field, 1, 8, |dst| {
            dst.copy_from_slice(&value.to_le_bytes());
            Ok(())
        })
    }
    /// Raw string bytes or a previously serialized submessage.
    pub fn bytes(&mut self, field: u32, bytes: &[u8]) -> Result<()> {
        let n = sum(varint_len(bytes.len() as u64), bytes.len())?;
        self.scalar(field, 2, n, |dst| {
            let offset = encode_varint(dst, bytes.len() as u64)?;
            dst[offset..].copy_from_slice(bytes);
            Ok(())
        })
    }
    /// UTF-8 string without an extra terminator.
    pub fn text(&mut self, field: u32, value: &str) -> Result<()> {
        self.bytes(field, value.as_bytes())
    }
    /// Concatenate the fields of a previously validated message.
    pub fn append(&mut self, message: Message<'_>) -> Result<()> {
        let bytes = message.bytes();
        self.range(bytes.len())?.copy_from_slice(bytes);
        self.used += bytes.len();
        Ok(())
    }
    /// Build a length-delimited field in place. Its size prefix grows
    /// after construction, so the callback can use the exact remaining
    /// capacity even for a one-byte length. Failure rolls back the field.
    pub fn message(
        &mut self,
        field: u32,
        build: impl FnOnce(&mut Writer<'_>) -> Result<()>,
    ) -> Result<()> {
        let key = key(field, 2)?;
        let key_len = varint_len(key);
        let start = sum(self.used, key_len + 1)?;
        let available = self.buffer.len().min(MAX_BYTES);
        let mut child = Writer::new(
            self.buffer
                .get_mut(start..available)
                .ok_or(Error::Capacity)?,
        );
        build(&mut child)?;
        let n = child.used;
        let prefix = varint_len(n as u64);
        let offset = sum(self.used, key_len + prefix)?;
        let end = sum(offset, n)?;
        if end > available {
            return Err(Error::Capacity);
        }
        if prefix > 1 {
            self.buffer.copy_within(start..start + n, offset);
        }
        encode_varint(&mut self.buffer[self.used..], key)?;
        encode_varint(&mut self.buffer[self.used + key_len..], n as u64)?;
        self.used = end;
        Ok(())
    }
    fn raw(&mut self, bytes: &[u8]) -> Result<()> {
        self.range(bytes.len())?.copy_from_slice(bytes);
        self.used += bytes.len();
        Ok(())
    }
    /// One packed varint segment.
    pub fn packed_varints(&mut self, field: u32, values: &[u64]) -> Result<()> {
        self.message(field, |w| {
            for &v in values {
                let n = varint_len(v);
                encode_varint(w.range(n)?, v)?;
                w.used += n;
            }
            Ok(())
        })
    }
    /// One packed fixed32 segment.
    pub fn packed_fixed32(&mut self, field: u32, values: &[u32]) -> Result<()> {
        self.message(field, |w| {
            for v in values {
                w.raw(&v.to_le_bytes())?;
            }
            Ok(())
        })
    }
    /// One packed fixed64 segment.
    pub fn packed_fixed64(&mut self, field: u32, values: &[u64]) -> Result<()> {
        self.message(field, |w| {
            for v in values {
                w.raw(&v.to_le_bytes())?;
            }
            Ok(())
        })
    }
}
