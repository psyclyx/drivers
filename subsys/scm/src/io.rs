//! 32-bit secure register access. The caller owns the physical
//! resource and its access policy. Read data can be all ones. Firmware
//! signals failure through the transport, independent of register data.
//! Linux drivers/firmware/qcom_scm-smc.c __qcom_scm_io_readl,
//! __qcom_scm_io_writel.
use crate::{Arg::Value, Mode, Request, Scm, service};
use hw::Hal;

/// Form an atomic read of the physical register.
#[inline]
pub const fn read(address: u64) -> Request {
    Request::new(service::IO_READ, [Value(address)]).with_mode(Mode::Fast)
}
/// Form an atomic write of the physical register.
#[inline]
pub const fn write(address: u64, word: u32) -> Request {
    Request::new(service::IO_WRITE, [Value(address), Value(word as u64)]).with_mode(Mode::Fast)
}
/// Return the low 32 bits of a1 on a successful read.
#[inline]
pub async fn read32<S: Scm + ?Sized>(
    s: &mut S,
    h: &(impl Hal + ?Sized),
    address: u64,
) -> Result<u32, S::Error> {
    Ok(s.call(h, &read(address)).await?.0[0] as u32)
}
/// Only the transport status is defined on a write.
#[inline]
pub async fn write32<S: Scm + ?Sized>(
    s: &mut S,
    h: &(impl Hal + ?Sized),
    address: u64,
    word: u32,
) -> Result<(), S::Error> {
    s.call(h, &write(address, word)).await?;
    Ok(())
}
