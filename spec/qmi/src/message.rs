//! Borrowed messages and strict field access.
use crate::{Error, HEADER, Header, OPTIONAL, RESPONSE, Result, Status, TLV_HEADER};

/// One field in a service message.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct Tlv<'a> {
    /// Service-defined tag.
    pub tag: u8,
    /// Raw value without its TLV prefix.
    pub value: &'a [u8],
}
/// Iterate in wire order. A malformed field ends iteration with one error.
#[derive(Debug, Clone)]
pub struct Tlvs<'a> {
    rest: &'a [u8],
}
impl<'a> Tlvs<'a> {
    /// Iterate over a bare payload without a QMI header.
    pub const fn new(payload: &'a [u8]) -> Self {
        Self { rest: payload }
    }
}
impl<'a> Iterator for Tlvs<'a> {
    type Item = Result<Tlv<'a>>;
    fn next(&mut self) -> Option<Self::Item> {
        let bytes = core::mem::take(&mut self.rest);
        if bytes.is_empty() {
            return None;
        }
        let &[tag, n0, n1, ..] = bytes else {
            return Some(Err(Error::Field));
        };
        let n = usize::from(u16::from_le_bytes([n0, n1]));
        let Some((value, rest)) = bytes[TLV_HEADER..].split_at_checked(n) else {
            return Some(Err(Error::Field));
        };
        self.rest = rest;
        Some(Ok(Tlv { tag, value }))
    }
}
impl core::iter::FusedIterator for Tlvs<'_> {}

/// Single complete datagram.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct Message<'a> {
    /// Type and correlation fields.
    pub header: Header,
    /// Packed TLVs.
    pub payload: &'a [u8],
}
impl<'a> Message<'a> {
    /// Verify both outer size and the boundaries of every field.
    pub fn parse(bytes: &'a [u8]) -> Result<Self> {
        let (header, n) = Header::parse(bytes)?;
        let payload = &bytes[HEADER..];
        if payload.len() != n {
            return Err(Error::Length);
        }
        for field in Tlvs::new(payload) {
            field?;
        }
        Ok(Self { header, payload })
    }
    /// Iterate all TLVs, including repeated or unknown tags.
    pub const fn tlvs(self) -> Tlvs<'a> {
        Tlvs::new(self.payload)
    }
    /// Check a schema with singleton fields. Reject unknown mandatory
    /// tags, repeated tags and missing required fields. Ignore unknown
    /// optional tags. linux: qmi_encdec.c qmi_decode without C layout.
    pub fn validate(self, required: &[u8], optional: &[u8]) -> Result<()> {
        let mut seen = [0u32; 8];
        for field in self.tlvs() {
            let tag = field?.tag;
            if !required.contains(&tag) && !optional.contains(&tag) {
                if tag < OPTIONAL {
                    return Err(Error::Unknown(tag));
                }
                continue;
            }
            let word = &mut seen[usize::from(tag / 32)];
            let bit = 1u32 << (tag % 32);
            if *word & bit != 0 {
                return Err(Error::Duplicate(tag));
            }
            *word |= bit;
        }
        for &tag in required {
            if seen[usize::from(tag / 32)] & (1 << (tag % 32)) == 0 {
                return Err(Error::Missing(tag));
            }
        }
        Ok(())
    }
    /// Read a singleton optional TLV, rejecting ambiguity.
    pub fn get(self, tag: u8) -> Result<Option<&'a [u8]>> {
        let mut value = None;
        for field in self.tlvs() {
            let field = field?;
            if field.tag == tag && value.replace(field.value).is_some() {
                return Err(Error::Duplicate(tag));
            }
        }
        Ok(value)
    }
    /// Read an optional TLV as Linux's decoder does: each repetition is
    /// written over the one before, so the last counts.
    pub fn last(self, tag: u8) -> Result<Option<&'a [u8]>> {
        let mut value = None;
        for field in self.tlvs() {
            let field = field?;
            if field.tag == tag {
                value = Some(field.value);
            }
        }
        Ok(value)
    }
    /// Read a singleton required TLV.
    pub fn bytes(self, tag: u8) -> Result<&'a [u8]> {
        self.get(tag)?.ok_or(Error::Missing(tag))
    }
    /// Read a fixed-width packed value.
    pub fn array<const N: usize>(self, tag: u8) -> Result<[u8; N]> {
        self.bytes(tag)?.try_into().map_err(|_| Error::Width(tag))
    }
    /// Read a fixed-width optional value. A present but empty field is
    /// malformed unless the requested width is zero.
    pub fn optional<const N: usize>(self, tag: u8) -> Result<Option<[u8; N]>> {
        self.get(tag)?
            .map(|v| v.try_into().map_err(|_| Error::Width(tag)))
            .transpose()
    }
    /// Decode an optional `u8` field.
    pub fn optional_u8(self, tag: u8) -> Result<Option<u8>> {
        Ok(self.optional(tag)?.map(u8::from_le_bytes))
    }
    /// Decode an optional `u16` field.
    pub fn optional_u16(self, tag: u8) -> Result<Option<u16>> {
        Ok(self.optional(tag)?.map(u16::from_le_bytes))
    }
    /// Decode an optional `u32` field.
    pub fn optional_u32(self, tag: u8) -> Result<Option<u32>> {
        Ok(self.optional(tag)?.map(u32::from_le_bytes))
    }
    /// Decode an optional `u64` field.
    pub fn optional_u64(self, tag: u8) -> Result<Option<u64>> {
        Ok(self.optional(tag)?.map(u64::from_le_bytes))
    }
    /// Decode an optional `i16` field.
    pub fn optional_i16(self, tag: u8) -> Result<Option<i16>> {
        Ok(self.optional(tag)?.map(i16::from_le_bytes))
    }
    /// Decode an optional `i32` field.
    pub fn optional_i32(self, tag: u8) -> Result<Option<i32>> {
        Ok(self.optional(tag)?.map(i32::from_le_bytes))
    }
    /// Decode an optional `i64` field.
    pub fn optional_i64(self, tag: u8) -> Result<Option<i64>> {
        Ok(self.optional(tag)?.map(i64::from_le_bytes))
    }
    /// Decode a required `u8` field.
    pub fn u8(self, tag: u8) -> Result<u8> {
        Ok(u8::from_le_bytes(self.array(tag)?))
    }
    /// Decode a required `u16` field.
    pub fn u16(self, tag: u8) -> Result<u16> {
        Ok(u16::from_le_bytes(self.array(tag)?))
    }
    /// Decode a required `u32` field.
    pub fn u32(self, tag: u8) -> Result<u32> {
        Ok(u32::from_le_bytes(self.array(tag)?))
    }
    /// Decode a required `u64` field.
    pub fn u64(self, tag: u8) -> Result<u64> {
        Ok(u64::from_le_bytes(self.array(tag)?))
    }
    /// Decode a required `i16` field.
    pub fn i16(self, tag: u8) -> Result<i16> {
        Ok(i16::from_le_bytes(self.array(tag)?))
    }
    /// Decode a required `i32` field.
    pub fn i32(self, tag: u8) -> Result<i32> {
        Ok(i32::from_le_bytes(self.array(tag)?))
    }
    /// Decode a required `i64` field.
    pub fn i64(self, tag: u8) -> Result<i64> {
        Ok(i64::from_le_bytes(self.array(tag)?))
    }
    /// Decode the common response value.
    pub fn status(self) -> Result<Status> {
        let [r0, r1, e0, e1] = self.array(RESPONSE)?;
        Ok(Status {
            result: u16::from_le_bytes([r0, r1]),
            error: u16::from_le_bytes([e0, e1]),
        })
    }
}
