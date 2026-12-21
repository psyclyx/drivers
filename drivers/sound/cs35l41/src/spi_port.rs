//! SPI register framing. linux: cs35l41-spi.c cs35l41_regmap_spi,
//! regmap-spi.c read_flag_mask and cs35l41_otp_unpack.
use crate::{
    Error, Invalid, Result,
    error::{bus, image},
    regs,
};
use cirrus_dsp::{Register, Transport, transport::burst};
use hw::{Diag, Sleep};
use spi::{Client, Spi, Transfer};
/// One client on a borrowed SPI adapter.
pub struct SpiPort<'a, B: ?Sized> {
    bus: &'a mut B,
    client: Client,
    burst: usize,
}
impl<'a, B: Spi + ?Sized> SpiPort<'a, B> {
    /// Bind a client and specify the largest data portion of a message,
    /// excluding the six-byte header.
    pub fn new(bus: &'a mut B, client: Client, burst: usize) -> Result<Self> {
        if client.max_hz == 0 || burst < 4 {
            return Err(Error::Invalid(Invalid::Bus));
        }
        Ok(Self { bus, client, burst })
    }
    fn check(&self, reg: Register, len: usize) -> Result<()> {
        if len > burst(reg, len, self.burst).map_err(image)? {
            return Err(Error::Invalid(Invalid::Bus));
        }
        Ok(())
    }
}
/// Four-byte big-endian register address, read bit and 16 pad clocks.
#[inline]
pub const fn header(address: u32, read: bool) -> [u8; 6] {
    let [a, b, c, d] = address.to_be_bytes();
    [a & 0x7f | ((read as u8) << 7), b, c, d, 0, 0]
}
impl<B: Spi + ?Sized> Transport for SpiPort<'_, B> {
    type Error = Error;
    fn image_error(issue: cirrus_dsp::Error) -> Error {
        image(issue)
    }
    fn max_payload(&self) -> usize {
        self.burst
    }
    async fn read_raw<H: Sleep + Diag + ?Sized>(
        &mut self,
        h: &H,
        reg: Register,
        data: &mut [u8],
    ) -> Result<()> {
        self.check(reg, data.len())?;
        let mut client = self.client;
        // OTP memory alone has a 4 MHz SPI ceiling. Do not mutate
        // the bus-wide frequency or relax a stricter board limit.
        if reg.offset < regs::OTP_MEM0.offset + 128
            && reg.offset + data.len() > regs::OTP_MEM0.offset
        {
            client.max_hz = client.max_hz.min(4_000_000);
        }
        client
            .write_read(self.bus, h, &header(reg.offset as u32, true), data, 0)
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
        self.bus
            .transfer(
                h,
                self.client,
                &mut [
                    Transfer::Write(&header(reg.offset as u32, false)),
                    Transfer::Write(data),
                ],
            )
            .await
            .map_err(bus)
    }
}
