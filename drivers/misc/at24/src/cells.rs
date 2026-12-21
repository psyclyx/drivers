//! NVMEM cells use the same chunking, write policy and ACK polling as byte spans.
use crate::{Controller, Error, Result};
use hw::{Diag, Sleep};
use i2c::I2c;
impl<B: I2c + ?Sized> nvmem::Reader<B> for Controller {
    type Error = Error;
    async fn read_at<H: Sleep + Diag + ?Sized>(
        &mut self,
        bus: &mut B,
        h: &H,
        offset: u32,
        out: &mut [u8],
    ) -> Result<()> {
        self.read(bus, h, offset, out).await
    }
}

impl<B: I2c + ?Sized> nvmem::Writer<B> for Controller {
    async fn write_at<H: Sleep + Diag + ?Sized>(
        &mut self,
        b: &mut B,
        h: &H,
        offset: u32,
        data: &[u8],
    ) -> Result<()> {
        self.write(b, h, offset, data).await
    }
}
