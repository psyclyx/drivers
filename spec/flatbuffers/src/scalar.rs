//! Primitive integer and Boolean elements. Floating-point fields can
//! be preserved bit-for-bit with an integer of matching width.
use crate::{Error, Result};
mod private {
    pub trait Sealed {}
}
/// A little-endian scalar with natural wire alignment.
pub trait Scalar: private::Sealed + Copy {
    /// Encoded width in bytes.
    const SIZE: usize;
    /// Decode exactly one value.
    fn decode(bytes: &[u8]) -> Result<Self>;
    /// Encode into a slice of exactly the scalar width.
    fn encode(self, bytes: &mut [u8]) -> Result<()>;
}
macro_rules! integers {
    ($($ty:ty),+ $(,)?)=>{$(
        impl private::Sealed for $ty{}
        impl Scalar for $ty{
            const SIZE:usize=core::mem::size_of::<Self>();
            #[inline]
            fn decode(bytes:&[u8])->Result<Self>{
                Ok(Self::from_le_bytes(bytes.try_into().map_err(|_|Error::Length)?))
            }
            #[inline]
            fn encode(self,bytes:&mut[u8])->Result<()>{
                let dst:&mut [u8;core::mem::size_of::<Self>()]=bytes.try_into().map_err(|_|Error::Length)?;
                *dst=self.to_le_bytes();
                Ok(())
            }
        }
    )+};
}
integers!(u8, i8, u16, i16, u32, i32, u64, i64);
impl private::Sealed for bool {}
impl Scalar for bool {
    const SIZE: usize = 1;
    fn decode(bytes: &[u8]) -> Result<Self> {
        match u8::decode(bytes)? {
            0 => Ok(false),
            1 => Ok(true),
            _ => Err(Error::Boolean),
        }
    }
    fn encode(self, bytes: &mut [u8]) -> Result<()> {
        u8::from(self).encode(bytes)
    }
}
