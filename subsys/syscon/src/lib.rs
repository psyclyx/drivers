//! Shared 32-bit system controller registers. Linux clients often use
//! a syscon regmap when several devices own fields in one word.
//!
//! The platform lends a single owner to one client at a time. Clients
//! name the registers through their own maps. A provider checks the
//! register span and implements masked writes using the mechanism safe
//! for its hardware, which may require requests to firmware.
//!
//! Use [Direct] only for ordinary configuration registers with no
//! external writers. DMA publication and W1C semantics are outside
//! the masked update operation.
#![no_std]
#![forbid(unsafe_code)]
use hw::{Kind, Mmio, Reg, error::BusError};
pub mod error;
pub use error::{Error, Invalid, Result};
#[cfg(kani)]
mod proofs;
/// Diagnostic name.
pub const DEVICE: &str = "syscon";
/// A shared system controller implementing a single register space.
pub trait Syscon {
    /// Register access or firmware error.
    type Error: BusError;
    /// Read a complete word. A valid payload may consist of all ones.
    fn read(&self, reg: Reg<u32>) -> core::result::Result<u32, Self::Error>;
    /// Write a complete word owned by the caller.
    fn write(&mut self, reg: Reg<u32>, value: u32) -> core::result::Result<(), Self::Error>;
    /// Set masked bits to their corresponding values and preserve the
    /// remaining bits. After failure the selected bits can be in a
    /// partially updated state. An identical request may be retried.
    fn update(
        &mut self,
        reg: Reg<u32>,
        mask: u32,
        value: u32,
    ) -> core::result::Result<(), Self::Error>;
    /// Read a status word where all ones indicates removal.
    #[inline]
    fn status(&self, reg: Reg<u32>) -> core::result::Result<u32, Kind> {
        match self.read(reg).map_err(|e| e.bus_kind())? {
            u32::MAX => Err(Kind::Gone),
            v => Ok(v),
        }
    }
}
/// An absent optional register provider.
impl Syscon for () {
    type Error = Kind;
    fn read(&self, _: Reg<u32>) -> core::result::Result<u32, Kind> {
        Err(Kind::Unsupported)
    }
    fn write(&mut self, _: Reg<u32>, _: u32) -> core::result::Result<(), Kind> {
        Err(Kind::Unsupported)
    }
    fn update(&mut self, _: Reg<u32>, _: u32, _: u32) -> core::result::Result<(), Kind> {
        Err(Kind::Unsupported)
    }
}
/// Validate the entire aligned access without adding to the offset.
#[inline]
pub const fn contains(bytes: usize, reg: Reg<u32>) -> bool {
    reg.offset.is_multiple_of(4) && reg.offset / 4 < bytes / 4
}
/// Replace just the fields selected by `mask`.
#[inline]
pub const fn merge(old: u32, mask: u32, value: u32) -> u32 {
    (old & !mask) | (value & mask)
}
/// MMIO adapter with sole ownership of the writable registers.
pub struct Direct<M> {
    mmio: M,
    bytes: usize,
}
impl<M> Direct<M> {
    /// Bind the byte length mapped by the caller.
    pub const fn new(mmio: M, bytes: usize) -> Self {
        Self { mmio, bytes }
    }
    /// Return the mapping.
    pub fn into_inner(self) -> M {
        self.mmio
    }
    fn check(&self, reg: Reg<u32>) -> Result<()> {
        if contains(self.bytes, reg) {
            Ok(())
        } else {
            Err(Invalid::Offset(reg.offset).into())
        }
    }
}
impl<M: Mmio> Syscon for Direct<M> {
    type Error = Error;
    fn read(&self, reg: Reg<u32>) -> Result<u32> {
        self.check(reg)?;
        Ok(self.mmio.read(reg))
    }
    fn write(&mut self, reg: Reg<u32>, value: u32) -> Result<()> {
        self.check(reg)?;
        self.mmio.write(reg, value);
        Ok(())
    }
    fn update(&mut self, reg: Reg<u32>, mask: u32, value: u32) -> Result<()> {
        self.check(reg)?;
        if mask != 0 {
            let old = self.mmio.read(reg);
            let next = merge(old, mask, value);
            if old != next {
                self.mmio.write(reg, next);
            }
        }
        Ok(())
    }
}
