//! Counted QMI arrays of fixed-width records. QMI_DATA_LEN uses a
//! one-byte count for limits below 256 and a two-byte count otherwise.
//! Each wire array is validated in full before exposing any entries.
//! linux: qmi_encode and qmi_decode in drivers/soc/qcom/qmi_encdec.c.
mod variable;
use crate::{Builder, Error, Message, ServiceError, ServiceResult};
pub use variable::{Element, Reader, Sequence, Writer, read, write};

/// Fixed packed QMI structure. These are wire bytes without C padding.
pub trait Record<const N: usize>: Copy {
    /// Decode or reject one record. The tag identifies its enclosing TLV.
    fn read(bytes: &[u8; N], tag: u8) -> ServiceResult<Self>;
    /// Write one record, replacing every meaningful byte. Storage begins zeroed.
    fn write(&self, bytes: &mut [u8; N], tag: u8) -> ServiceResult<()>;
}
impl Record<4> for u32 {
    fn read(b: &[u8; 4], _: u8) -> ServiceResult<Self> {
        Ok(Self::from_le_bytes(*b))
    }
    fn write(&self, b: &mut [u8; 4], _: u8) -> ServiceResult<()> {
        *b = self.to_le_bytes();
        Ok(())
    }
}
impl Record<1> for u8 {
    fn read(b: &[u8; 1], _: u8) -> ServiceResult<Self> {
        Ok(b[0])
    }
    fn write(&self, b: &mut [u8; 1], _: u8) -> ServiceResult<()> {
        b[0] = *self;
        Ok(())
    }
}
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
enum Data<'a, T, const N: usize> {
    Host(&'a [T]),
    Wire(&'a [[u8; N]], u8),
}
/// Zero-copy view over either native values or a validated counted field.
#[derive(Clone, Copy, Debug)]
pub struct Array<'a, T, const N: usize>(Data<'a, T, N>);
impl<'a, T: Record<N>, const N: usize> Array<'a, T, N> {
    /// Borrow values. The service-specific limit is checked on encoding.
    pub const fn new(entries: &'a [T]) -> Self {
        Self(Data::Host(entries))
    }
    /// Decode a complete TLV value, including its count.
    pub fn parse(value: &'a [u8], tag: u8, max: u16) -> ServiceResult<Self> {
        if N == 0 {
            return Err(ServiceError::Value(tag));
        }
        let (count, rest) = if max < 256 {
            let (count, rest) = value.split_first().ok_or(Error::Width(tag))?;
            (u16::from(*count), rest)
        } else {
            let (count, rest) = value.split_first_chunk().ok_or(Error::Width(tag))?;
            (u16::from_le_bytes(*count), rest)
        };
        if count > max {
            return Err(ServiceError::Value(tag));
        }
        let (entries, tail) = rest.as_chunks::<N>();
        if entries.len() != usize::from(count) || !tail.is_empty() {
            return Err(Error::Width(tag).into());
        }
        for b in entries {
            T::read(b, tag)?;
        }
        Ok(Self(Data::Wire(entries, tag)))
    }
    /// Parse an optional singleton TLV. An absent field remains distinct from a zero count.
    pub fn optional(msg: Message<'a>, tag: u8, max: u16) -> ServiceResult<Option<Self>> {
        msg.get(tag)?.map(|b| Self::parse(b, tag, max)).transpose()
    }
    /// Encode a complete counted field. Discard the builder on error.
    pub fn write(self, w: &mut Builder<'_>, tag: u8, max: u16) -> ServiceResult<()> {
        let n = self.len();
        if n > usize::from(max) || N == 0 {
            return Err(ServiceError::Value(tag));
        }
        let prefix = if max < 256 { 1 } else { 2 };
        let bytes = n
            .checked_mul(N)
            .and_then(|v| v.checked_add(prefix))
            .ok_or(Error::Length)?;
        let dst = w.reserve(tag, bytes)?;
        dst[..prefix].copy_from_slice(&(n as u16).to_le_bytes()[..prefix]);
        let parts = dst[prefix..].as_chunks_mut::<N>().0;
        match self.0 {
            Data::Host(entries) => {
                for (value, b) in entries.iter().zip(parts) {
                    value.write(b, tag)?;
                }
            }
            Data::Wire(entries, _) => parts.copy_from_slice(entries),
        }
        Ok(())
    }
    /// Number of records.
    pub const fn len(self) -> usize {
        match self.0 {
            Data::Host(entries) => entries.len(),
            Data::Wire(entries, _) => entries.len(),
        }
    }
    /// No entries in this field.
    pub const fn is_empty(self) -> bool {
        self.len() == 0
    }
    /// Fetch a value without materializing its neighbors.
    pub fn get(self, index: usize) -> Option<T> {
        match self.0 {
            Data::Host(entries) => entries.get(index).copied(),
            Data::Wire(entries, tag) => T::read(entries.get(index)?, tag).ok(),
        }
    }
    /// Read values in wire order.
    pub fn iter(self) -> impl Iterator<Item = T> + 'a {
        (0..self.len()).filter_map(move |i| self.get(i))
    }
}
/// Common four-byte value array.
pub type Words<'a> = Array<'a, u32, 4>;
