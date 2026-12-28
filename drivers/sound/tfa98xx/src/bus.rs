//! Register access: an 8-bit index and a big-endian 16-bit value.
use crate::{Field, Result, error::bus};
use hw::{Diag, Sleep};
use i2c::{Client, I2c};

pub(crate) struct Port<'a, B: ?Sized, H: ?Sized> {
    pub(crate) bus: &'a mut B,
    pub(crate) hal: &'a H,
    pub(crate) client: Client,
}
impl<B: I2c + ?Sized, H: Sleep + Diag + ?Sized> Port<'_, B, H> {
    pub(crate) async fn read(&mut self, address: u8) -> Result<u16> {
        let mut v = [0; 2];
        self.client
            .write_read(self.bus, self.hal, &[address], &mut v)
            .await
            .map_err(bus)?;
        Ok(u16::from_be_bytes(v))
    }
    pub(crate) async fn write(&mut self, address: u8, value: u16) -> Result<()> {
        let [high, low] = value.to_be_bytes();
        self.client
            .send(self.bus, self.hal, &[address, high, low])
            .await
            .map_err(bus)
    }
    pub(crate) async fn get(&mut self, field: Field) -> Result<u16> {
        Ok(field.get(self.read(field.address()).await?))
    }
    /// Write only if the field changes. linux: tfa_set_bf_v6.
    pub(crate) async fn set(&mut self, field: Field, value: u16) -> Result<()> {
        let old = self.read(field.address()).await?;
        let new = field.set(old, value);
        if old == new {
            return Ok(());
        }
        self.write(field.address(), new).await
    }
    /// Write even if unchanged. linux: tfa_set_bf_v6_volatile.
    pub(crate) async fn force(&mut self, field: Field, value: u16) -> Result<()> {
        let old = self.read(field.address()).await?;
        self.write(field.address(), field.set(old, value)).await
    }
}
