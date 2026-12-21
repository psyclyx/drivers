//! Word-addressed, four-page scratch storage. linux: max77779_sp.c.
use crate::{Error, Invalid, Result, error::bus, wire};
use hw::{Diag, Sleep};
use i2c::{Addr, Client, I2c};
const PAGE_CTRL: u8 = 0x70;
/// Caller-assigned region of the scratchpad. Hold exclusive access to
/// the page selector even when clients use disjoint storage regions.
pub struct Scratch {
    c: Client,
    first: u16,
    size: u16,
}
impl Scratch {
    /// Limit all accesses to one assigned span.
    pub fn new(addr: Addr, first: u16, size: u16) -> Result<Self> {
        if size == 0 || first >= 1024 || size > 1024 - first {
            return Err(Error::Invalid(Invalid::Range));
        }
        Ok(Self {
            c: Client::new(addr),
            first,
            size,
        })
    }
    fn base(&self, offset: u16, len: usize) -> Result<u16> {
        if offset > self.size || len > usize::from(self.size - offset) {
            return Err(Error::Invalid(Invalid::Range));
        }
        Ok(self.first + offset)
    }
    /// Read arbitrary byte spans including unaligned page crossings.
    pub async fn read<B: I2c + ?Sized, H: Sleep + Diag + ?Sized>(
        &self,
        b: &mut B,
        h: &H,
        offset: u16,
        out: &mut [u8],
    ) -> Result<()> {
        let mut addr = self.base(offset, out.len())?;
        let mut done = 0;
        while done < out.len() {
            let (page, reg, lane) = wire::location(addr).ok_or(Error::Invalid(Invalid::Range))?;
            if done == 0 || addr.trailing_zeros() >= 8 {
                self.c
                    .write_reg16_le(b, h, PAGE_CTRL, page.into())
                    .await
                    .map_err(bus)?;
            }
            let pair = self
                .c
                .read_reg16_le(b, h, reg)
                .await
                .map_err(bus)?
                .to_le_bytes();
            let start = usize::from(lane);
            let n = (2 - start).min(out.len() - done);
            out[done..done + n].copy_from_slice(&pair[start..start + n]);
            done += n;
            addr += n as u16;
        }
        Ok(())
    }
    /// Preserve adjacent bytes. Multiple words are not atomic.
    pub async fn write<B: I2c + ?Sized, H: Sleep + Diag + ?Sized>(
        &mut self,
        b: &mut B,
        h: &H,
        offset: u16,
        data: &[u8],
    ) -> Result<()> {
        let mut addr = self.base(offset, data.len())?;
        let mut done = 0;
        while done < data.len() {
            let (page, reg, lane) = wire::location(addr).ok_or(Error::Invalid(Invalid::Range))?;
            if done == 0 || addr.trailing_zeros() >= 8 {
                self.c
                    .write_reg16_le(b, h, PAGE_CTRL, page.into())
                    .await
                    .map_err(bus)?;
            }
            let n = if lane == 0 && data.len() - done >= 2 {
                self.c
                    .write_reg16_le(b, h, reg, u16::from_le_bytes([data[done], data[done + 1]]))
                    .await
                    .map_err(bus)?;
                2
            } else {
                let shift = 8 * lane;
                self.c
                    .update_reg16_le(b, h, reg, 0xff << shift, u16::from(data[done]) << shift)
                    .await
                    .map_err(bus)?;
                1
            };
            done += n;
            addr += n as u16;
        }
        Ok(())
    }
}

impl<B: I2c + ?Sized> nvmem::Reader<B> for Scratch {
    type Error = Error;
    async fn read_at<H: Sleep + Diag + ?Sized>(
        &mut self,
        b: &mut B,
        h: &H,
        offset: u32,
        out: &mut [u8],
    ) -> Result<()> {
        let offset = u16::try_from(offset).map_err(|_| Invalid::Range)?;
        self.read(b, h, offset, out).await
    }
}

impl<B: I2c + ?Sized> nvmem::Writer<B> for Scratch {
    async fn write_at<H: Sleep + Diag + ?Sized>(
        &mut self,
        b: &mut B,
        h: &H,
        offset: u32,
        data: &[u8],
    ) -> Result<()> {
        let offset = u16::try_from(offset).map_err(|_| Invalid::Range)?;
        self.write(b, h, offset, data).await
    }
}
