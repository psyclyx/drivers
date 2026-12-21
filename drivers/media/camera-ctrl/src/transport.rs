//! Camera-specific transport framing. Linux `lwis_i2c.c`,
//! `lwis_spi.c` and `cam_sensor_cci_i2c.c`.
use crate::{Invalid, Result, Unsupported, Width, error};
use core::future::Future;
use hw::{Diag, Sleep};

/// One address or chip select. Implemented for ordinary I²C targets and
/// SPI clients that reserve the high address bit for writes.
pub trait Target: Copy {
    /// Use the most significant offset bit as a write flag.
    const SPI: bool;
    /// Reject incompatible offsets and bus configuration.
    fn validate(self, offset: Width) -> Result<()>;
}
impl Target for i2c::Addr {
    const SPI: bool = false;
    fn validate(self, _: Width) -> Result<()> {
        if !self.is_valid_strict() || self.is_ten_bit() {
            return Err(Invalid::Target.into());
        }
        Ok(())
    }
}
impl Target for spi::Client {
    const SPI: bool = true;
    fn validate(self, offset: Width) -> Result<()> {
        if self.max_hz == 0 {
            return Err(Invalid::Target.into());
        }
        if !matches!(offset, Width::U8 | Width::U16) {
            return Err(Unsupported::SpiWidth.into());
        }
        Ok(())
    }
}

/// A camera transaction on an already configured adapter. The blanket
/// implementations let callers pass an [`i2c::I2c`] or [`spi::Spi`] bus.
pub trait Bus<T: Target> {
    /// Send a register address and receive a reply without an intervening
    /// STOP or deassertion of chip select.
    fn fetch<H: Sleep + Diag + ?Sized>(
        &mut self,
        h: &H,
        target: T,
        address: &[u8],
        out: &mut [u8],
    ) -> impl Future<Output = Result<()>>;
    /// Send a complete address and payload as one message.
    fn store<H: Sleep + Diag + ?Sized>(
        &mut self,
        h: &H,
        target: T,
        frame: &[u8],
    ) -> impl Future<Output = Result<()>>;
}
impl<B: i2c::I2c + ?Sized> Bus<i2c::Addr> for B {
    async fn fetch<H: Sleep + Diag + ?Sized>(
        &mut self,
        h: &H,
        target: i2c::Addr,
        address: &[u8],
        out: &mut [u8],
    ) -> Result<()> {
        i2c::Client::new(target)
            .write_read(self, h, address, out)
            .await
            .map_err(error::i2c)
    }
    async fn store<H: Sleep + Diag + ?Sized>(
        &mut self,
        h: &H,
        target: i2c::Addr,
        frame: &[u8],
    ) -> Result<()> {
        i2c::Client::new(target)
            .send(self, h, frame)
            .await
            .map_err(error::i2c)
    }
}
impl<B: spi::Spi + ?Sized> Bus<spi::Client> for B {
    async fn fetch<H: Sleep + Diag + ?Sized>(
        &mut self,
        h: &H,
        target: spi::Client,
        address: &[u8],
        out: &mut [u8],
    ) -> Result<()> {
        target
            .write_read(self, h, address, out, 0)
            .await
            .map_err(error::spi)
    }
    async fn store<H: Sleep + Diag + ?Sized>(
        &mut self,
        h: &H,
        target: spi::Client,
        frame: &[u8],
    ) -> Result<()> {
        target.write(self, h, frame).await.map_err(error::spi)
    }
}
