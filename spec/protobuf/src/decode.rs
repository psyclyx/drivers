//! Zero-copy decoding of fields and packed primitive arrays.
use crate::{Error, MAX_BYTES, MAX_FIELD, MAX_VARINT, Numeric, Result, unzigzag};

/// Decode a varint at the beginning of a slice, returning the number
/// of bytes consumed. Accept redundant high zero groups within ten bytes.
pub fn varint(src: &[u8]) -> Result<(u64, usize)> {
    let mut output = 0u64;
    for (i, &byte) in src.iter().take(MAX_VARINT).enumerate() {
        if i == 9 && byte > 1 {
            return Err(Error::Overflow);
        }
        output |= u64::from(byte & 0x7f) << (i * 7);
        if byte < 128 {
            return Ok((output, i + 1));
        }
    }
    Err(Error::Truncated)
}
fn read_varint(source: &mut &[u8]) -> Result<u64> {
    let (value, used) = varint(source)?;
    *source = &source[used..];
    Ok(value)
}
fn take<'a>(source: &mut &'a [u8], n: usize) -> Result<&'a [u8]> {
    let (data, rest) = source.split_at_checked(n).ok_or(Error::Truncated)?;
    *source = rest;
    Ok(data)
}
fn number<'a>(source: &mut &'a [u8], wire: Numeric) -> Result<Value<'a>> {
    Ok(match wire {
        Numeric::Varint => Value::Varint(read_varint(source)?),
        Numeric::Fixed32 => Value::Fixed32(u32::from_le_bytes(
            take(source, 4)?.try_into().map_err(|_| Error::Truncated)?,
        )),
        Numeric::Fixed64 => Value::Fixed64(u64::from_le_bytes(
            take(source, 8)?.try_into().map_err(|_| Error::Truncated)?,
        )),
    })
}
/// Primitive wire values. Length-delimited fields borrow the payload
/// without the size prefix.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Value<'a> {
    /// Unsigned varint bits.
    Varint(u64),
    /// Fixed-width little-endian word.
    Fixed64(u64),
    /// String, bytes, embedded message or packed numbers.
    Bytes(&'a [u8]),
    /// Fixed-width little-endian word.
    Fixed32(u32),
}
impl<'a> Value<'a> {
    /// Read an unsigned varint.
    pub const fn uint(self) -> Result<u64> {
        if let Self::Varint(v) = self {
            Ok(v)
        } else {
            Err(Error::Type)
        }
    }
    /// Checked 32-bit unsigned varint.
    pub fn uint32(self) -> Result<u32> {
        u32::try_from(self.uint()?).map_err(|_| Error::Overflow)
    }
    /// Signed two's-complement integer.
    pub fn int(self) -> Result<i64> {
        Ok(self.uint()?.cast_signed())
    }
    /// Signed 32-bit two's-complement integer. Accept sign extension or
    /// the low 32 bits, rejecting inconsistent high bits.
    pub fn int32(self) -> Result<i32> {
        let raw = self.uint()?;
        let low = (raw as u32).cast_signed();
        if raw > u64::from(u32::MAX) && i64::from(low).cast_unsigned() != raw {
            return Err(Error::Overflow);
        }
        Ok(low)
    }
    /// Signed ZigZag integer.
    pub fn sint(self) -> Result<i64> {
        Ok(unzigzag(self.uint()?))
    }
    /// Signed ZigZag 32-bit integer.
    pub fn sint32(self) -> Result<i32> {
        i32::try_from(self.sint()?).map_err(|_| Error::Overflow)
    }
    /// Strict Boolean decoding, accepting only zero and one.
    pub fn boolean(self) -> Result<bool> {
        match self.uint()? {
            0 => Ok(false),
            1 => Ok(true),
            _ => Err(Error::Boolean),
        }
    }
    /// Fixed32, sfixed32 or float bits.
    pub const fn fixed32(self) -> Result<u32> {
        if let Self::Fixed32(v) = self {
            Ok(v)
        } else {
            Err(Error::Type)
        }
    }
    /// Fixed64, sfixed64 or double bits.
    pub const fn fixed64(self) -> Result<u64> {
        if let Self::Fixed64(v) = self {
            Ok(v)
        } else {
            Err(Error::Type)
        }
    }
    /// Raw bytes without the length prefix.
    pub const fn bytes(self) -> Result<&'a [u8]> {
        if let Self::Bytes(v) = self {
            Ok(v)
        } else {
            Err(Error::Type)
        }
    }
    /// UTF-8 string. Embedded and trailing zero bytes are preserved.
    pub fn text(self) -> Result<&'a str> {
        core::str::from_utf8(self.bytes()?).map_err(|_| Error::Text)
    }
    /// Validate and open an embedded message.
    pub fn message(self) -> Result<Message<'a>> {
        Message::parse(self.bytes()?)
    }
}
/// Field key and corresponding decoded value.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Field<'a> {
    /// Schema field number.
    pub number: u32,
    /// Value decoded using the key's wire type.
    pub value: Value<'a>,
}
fn field<'a>(source: &mut &'a [u8]) -> Result<Field<'a>> {
    let key = read_varint(source)?;
    let tag = key >> 3;
    if tag == 0 || tag > u64::from(MAX_FIELD) {
        return Err(Error::Number);
    }
    let value = match key & 7 {
        0 => number(source, Numeric::Varint)?,
        1 => number(source, Numeric::Fixed64)?,
        2 => {
            let length = read_varint(source)?;
            if length > MAX_BYTES as u64 {
                return Err(Error::Length);
            }
            Value::Bytes(take(source, length as usize)?)
        }
        3 | 4 => return Err(Error::Group),
        5 => number(source, Numeric::Fixed32)?,
        _ => return Err(Error::Wire),
    };
    Ok(Field {
        number: tag as u32,
        value,
    })
}
/// Incremental decoder. Stops after yielding the first error.
#[derive(Clone, Debug)]
pub struct Decoder<'a> {
    rest: &'a [u8],
}
impl<'a> Decoder<'a> {
    /// Open the entire message. An oversize input fails on first access.
    pub const fn new(src: &'a [u8]) -> Self {
        Self { rest: src }
    }
    /// Not-yet-visited input, empty after an error.
    pub const fn remaining(&self) -> &'a [u8] {
        self.rest
    }
}
impl<'a> Iterator for Decoder<'a> {
    type Item = Result<Field<'a>>;
    fn next(&mut self) -> Option<Self::Item> {
        if self.rest.is_empty() {
            return None;
        }
        let result = if self.rest.len() > MAX_BYTES {
            Err(Error::Length)
        } else {
            field(&mut self.rest)
        };
        if result.is_err() {
            self.rest = &[];
        }
        Some(result)
    }
}
impl core::iter::FusedIterator for Decoder<'_> {}

/// Checked message. Validation covers the current level. The meaning
/// and internal structure of length-delimited fields is schema specific.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Message<'a>(&'a [u8]);
impl<'a> Message<'a> {
    /// Validate all top-level keys, varints and extents.
    pub fn parse(bytes: &'a [u8]) -> Result<Self> {
        for item in Decoder::new(bytes) {
            item?;
        }
        Ok(Self(bytes))
    }
    /// Serialized bytes, preserving unknown fields and occurrence order.
    pub const fn bytes(self) -> &'a [u8] {
        self.0
    }
    /// Each field in wire order. No new errors are possible after parsing.
    pub fn fields(self) -> impl Iterator<Item = Field<'a>> + 'a {
        Decoder::new(self.0).flatten()
    }
    /// All occurrences of a field.
    pub fn values(self, number: u32) -> Values<'a> {
        Values {
            inner: Decoder::new(self.0),
            number,
        }
    }
    /// Last occurrence, for singular fields with scalar semantics.
    pub fn get(self, number: u32) -> Option<Value<'a>> {
        self.values(number).last()
    }
    /// Required field using last-value semantics.
    pub fn required(self, number: u32) -> Result<Value<'a>> {
        self.get(number).ok_or(Error::Missing(number))
    }
    /// Optional field with duplicate rejection.
    pub fn unique(self, number: u32) -> Result<Option<Value<'a>>> {
        let mut values = self.values(number);
        let first = values.next();
        if values.next().is_some() {
            return Err(Error::Duplicate(number));
        }
        Ok(first)
    }
    /// Iterate repeated numbers, accepting both packed and unpacked fields.
    pub fn numbers(self, number: u32, kind: Numeric) -> Numbers<'a> {
        Numbers {
            values: self.values(number),
            kind,
            packed: &[],
            failed: false,
        }
    }
    /// Unsigned varint sequence.
    pub fn varints(self, number: u32) -> impl Iterator<Item = Result<u64>> + 'a {
        self.numbers(number, Numeric::Varint).map(|v| v?.uint())
    }
    /// Fixed32 sequence, including IEEE 754 binary32 payloads.
    pub fn fixed32s(self, number: u32) -> impl Iterator<Item = Result<u32>> + 'a {
        self.numbers(number, Numeric::Fixed32).map(|v| v?.fixed32())
    }
    /// Fixed64 sequence, including IEEE 754 binary64 payloads.
    pub fn fixed64s(self, number: u32) -> impl Iterator<Item = Result<u64>> + 'a {
        self.numbers(number, Numeric::Fixed64).map(|v| v?.fixed64())
    }
}
/// Fields with one requested number in a validated message.
#[derive(Clone, Debug)]
pub struct Values<'a> {
    inner: Decoder<'a>,
    number: u32,
}
impl<'a> Iterator for Values<'a> {
    type Item = Value<'a>;
    fn next(&mut self) -> Option<Self::Item> {
        self.inner
            .by_ref()
            .flatten()
            .find(|f| f.number == self.number)
            .map(|f| f.value)
    }
}
impl core::iter::FusedIterator for Values<'_> {}
/// Numeric elements across all occurrences. A malformed packed extent
/// or mismatched wire type yields one error and terminates the iterator.
#[derive(Clone, Debug)]
pub struct Numbers<'a> {
    values: Values<'a>,
    kind: Numeric,
    packed: &'a [u8],
    failed: bool,
}
impl<'a> Iterator for Numbers<'a> {
    type Item = Result<Value<'a>>;
    fn next(&mut self) -> Option<Self::Item> {
        if self.failed {
            return None;
        }
        let result = loop {
            if !self.packed.is_empty() {
                break number(&mut self.packed, self.kind);
            }
            let v = self.values.next()?;
            match (v, self.kind) {
                (Value::Bytes(data), _) => self.packed = data,
                (Value::Varint(_), Numeric::Varint)
                | (Value::Fixed32(_), Numeric::Fixed32)
                | (Value::Fixed64(_), Numeric::Fixed64) => break Ok(v),
                _ => break Err(Error::Type),
            }
        };
        self.failed = result.is_err();
        Some(result)
    }
}
impl core::iter::FusedIterator for Numbers<'_> {}
