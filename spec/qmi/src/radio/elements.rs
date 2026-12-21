//! Primitive values use little-endian QMI encoding. Fixed arrays keep
//! wire byte order, including IPv6 addresses and network-order attributes.
use crate::{
    ServiceResult,
    data::Endpoint,
    packed::{Element, Reader, Sequence, Writer},
    service::boolean,
};
macro_rules! numbers {
    ($($n:ty),+) => { $(
        impl Element<'_> for $n {
            fn read(r:&mut Reader<'_>) -> ServiceResult<Self>{
                Ok(Self::from_le_bytes(r.array()?))
            }
            fn write(&self, w:&mut Writer<'_>) -> ServiceResult<()>{
                w.bytes(&self.to_le_bytes())
            }
        }
    )+ };
}
numbers!(u8, i8, u16, i16, u32, i32, u64, i64);
impl Element<'_> for bool {
    fn read(r: &mut Reader<'_>) -> ServiceResult<Self> {
        boolean(r.u8()?, r.tag())
    }
    fn write(&self, w: &mut Writer<'_>) -> ServiceResult<()> {
        w.u8(u8::from(*self))
    }
}
impl<const N: usize> Element<'_> for [u8; N] {
    fn read(r: &mut Reader<'_>) -> ServiceResult<Self> {
        r.array()
    }
    fn write(&self, w: &mut Writer<'_>) -> ServiceResult<()> {
        w.bytes(self)
    }
}
impl Element<'_> for Endpoint {
    fn read(r: &mut Reader<'_>) -> ServiceResult<Self> {
        Ok(Self::read(r.array()?))
    }
    fn write(&self, w: &mut Writer<'_>) -> ServiceResult<()> {
        w.bytes(&self.bytes())
    }
}
/// Unprefixed byte string. Use only at the end of a TLV.
impl<'a> Element<'a> for &'a [u8] {
    fn read(r: &mut Reader<'a>) -> ServiceResult<Self> {
        r.take(r.rest().len())
    }
    fn write(&self, w: &mut Writer<'_>) -> ServiceResult<()> {
        w.bytes(self)
    }
}
/// QMI string or byte sequence with an embedded count. The maximum
/// selects an eight- or sixteen-bit prefix, as for QMI_DATA_LEN.
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq)]
pub struct Octets<'a, const MAX: u16>(pub &'a [u8]);
/// One-byte length prefix.
pub type Short<'a> = Octets<'a, 255>;
/// Two-byte length prefix.
pub type Long<'a> = Octets<'a, 65535>;
impl<'a, const MAX: u16> Element<'a> for Octets<'a, MAX> {
    fn read(r: &mut Reader<'a>) -> ServiceResult<Self> {
        Ok(Self(r.octets(MAX)?))
    }
    fn write(&self, w: &mut Writer<'_>) -> ServiceResult<()> {
        w.octets(self.0, MAX)
    }
}
impl<'a, T: Element<'a>> Element<'a> for Sequence<'a, T> {
    fn read(r: &mut Reader<'a>) -> ServiceResult<Self> {
        Self::take(r, 255)
    }
    fn write(&self, w: &mut Writer<'_>) -> ServiceResult<()> {
        self.put(w, 255)
    }
}
/// Packed records prefixed by a 16-bit count.
#[derive(Clone, Copy, Debug)]
pub struct Wide<'a, T>(pub Sequence<'a, T>);
impl<'a, T: Element<'a>> Element<'a> for Wide<'a, T> {
    fn read(r: &mut Reader<'a>) -> ServiceResult<Self> {
        Ok(Self(Sequence::take(r, u16::MAX)?))
    }
    fn write(&self, w: &mut Writer<'_>) -> ServiceResult<()> {
        self.0.put(w, u16::MAX)
    }
}
