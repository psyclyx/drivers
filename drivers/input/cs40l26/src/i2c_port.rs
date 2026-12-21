//! I²C register access in bus byte order. linux: cs40l26-i2c.c.
use crate::{
    Error, Invalid, Result,
    error::{bus, image},
};
use cirrus_dsp::{Register, Transport, transport::burst};
use hw::{Diag, Sleep};
use i2c::{Client, I2c};
/// One exclusively borrowed adapter, client and staging buffer.
pub struct I2cPort<'a, B: ?Sized> {
    adapter: &'a mut B,
    client: Client,
    frame: &'a mut [u8],
}
impl<'a, B: I2c + ?Sized> I2cPort<'a, B> {
    /// Frame length limits the combined address and payload in a write.
    /// Reads use a repeated START after the register address.
    pub fn new(adapter: &'a mut B, client: Client, frame: &'a mut [u8]) -> Result<Self> {
        if client.pec || frame.len() < 8 {
            return Err(Error::Invalid(Invalid::Bus));
        }
        Ok(Self {
            adapter,
            client,
            frame,
        })
    }
    fn check(&self, reg: Register, len: usize) -> Result<()> {
        if len > burst(reg, len, self.max_payload()).map_err(image)? {
            return Err(Error::Invalid(Invalid::Bus));
        }
        Ok(())
    }
}
impl<B: I2c + ?Sized> Transport for I2cPort<'_, B> {
    type Error = Error;
    fn image_error(error: cirrus_dsp::Error) -> Error {
        image(error)
    }
    fn max_payload(&self) -> usize {
        (self.frame.len() - 4) & !3
    }
    async fn read_raw<H: Sleep + Diag + ?Sized>(
        &mut self,
        h: &H,
        reg: Register,
        data: &mut [u8],
    ) -> Result<()> {
        self.check(reg, data.len())?;
        self.client
            .write_read(self.adapter, h, &(reg.offset as u32).to_be_bytes(), data)
            .await
            .map_err(bus)
    }
    async fn write_raw<H: Sleep + Diag + ?Sized>(
        &mut self,
        h: &H,
        reg: Register,
        data: &[u8],
    ) -> Result<()> {
        self.check(reg, data.len())?;
        let frame = &mut self.frame[..4 + data.len()];
        frame[..4].copy_from_slice(&(reg.offset as u32).to_be_bytes());
        frame[4..].copy_from_slice(data);
        self.client.send(self.adapter, h, frame).await.map_err(bus)
    }
}
