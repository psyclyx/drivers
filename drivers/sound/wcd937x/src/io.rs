//! Codec register access through the transmit SoundWire device.
use crate::{Error, Fault, Result, error::bus};
use hw::{Diag, Reg, Sleep};
use soundwire::{Bus, Client, Number};
pub(crate) type Byte = Reg<u8>;
pub(crate) struct Io<'a, B: ?Sized, H: ?Sized> {
    pub(crate) bus: &'a mut B,
    pub(crate) h: &'a H,
    target: Client,
}
impl<'a, B: Bus + ?Sized, H: Sleep + Diag + ?Sized> Io<'a, B, H> {
    pub(crate) fn new(bus: &'a mut B, h: &'a H, n: Number) -> Self {
        Self {
            bus,
            h,
            target: Client(n),
        }
    }
    pub(crate) async fn read(&mut self, reg: Byte) -> Result<u8> {
        self.target
            .read(self.bus, self.h, reg.offset as u16)
            .await
            .map_err(bus)
    }
    pub(crate) async fn write(&mut self, reg: Byte, value: u8) -> Result<()> {
        self.target
            .write(self.bus, self.h, reg.offset as u16, value)
            .await
            .map_err(bus)
    }
    pub(crate) async fn set(&mut self, reg: Byte, mask: u8, value: u8) -> Result<()> {
        if mask == 0xff {
            return self.write(reg, value).await;
        }
        self.target
            .update(self.bus, self.h, reg.offset as u16, mask, value)
            .await
            .map_err(bus)?;
        Ok(())
    }
    // Stable read/write controls, never detector triggers or W1C.
    // linux: wcd937x-tables.c.
    pub(crate) async fn latch(&mut self, reg: Byte, mask: u8, value: u8) -> Result<()> {
        let old = self.read(reg).await?;
        let next = (old & !mask) | (value & mask);
        if old != next {
            self.write(reg, next).await?;
            if (self.read(reg).await? ^ next) & mask != 0 {
                return Err(Error::Device(Fault::Readback(reg.offset)));
            }
        }
        Ok(())
    }
    pub(crate) async fn bits(&mut self, reg: Byte, mask: u8, on: bool) -> Result<()> {
        self.set(reg, mask, if on { mask } else { 0 }).await
    }
    pub(crate) async fn steps(&mut self, seq: &[(Byte, u8, u8)]) -> Result<()> {
        for &(reg, mask, value) in seq {
            self.set(reg, mask, value).await?;
        }
        Ok(())
    }

    pub(crate) async fn save<const N: usize>(
        &mut self,
        regs: [Byte; N],
    ) -> Result<[(Byte, u8); N]> {
        let mut saved = regs.map(|reg| (reg, 0));
        for (reg, value) in &mut saved {
            *value = self.read(*reg).await?;
        }
        Ok(saved)
    }
    pub(crate) async fn restore<T>(
        &mut self,
        saved: &[(Byte, u8)],
        mut result: Result<T>,
    ) -> Result<T> {
        if matches!(result, Err(Error::Gone)) {
            return result;
        }
        for &(reg, value) in saved {
            match self.write(reg, value).await {
                Ok(()) => {}
                Err(Error::Gone) => return Err(Error::Gone),
                Err(_) => result = Err(Error::Device(Fault::Restore)),
            }
        }
        result
    }
}
