//! Raw I²C client helpers for devices with byte register addresses.
//!
//! Reads issue a repeated START. Writes send the index and value in
//! one message. Like [`Client::send`], these methods do not use SMBus
//! framing or PEC. Use the SMBus byte and word methods for PEC clients.

use crate::{Client, I2c};
use hw::{Diag, Sleep};

impl Client {
    /// Read one byte from `reg`.
    pub async fn read_reg8<B: I2c + ?Sized, H: Sleep + Diag + ?Sized>(
        &self,
        b: &mut B,
        h: &H,
        reg: u8,
    ) -> Result<u8, B::Error> {
        let mut value = [0; 1];
        self.write_read(b, h, &[reg], &mut value).await?;
        Ok(u8::from_le_bytes(value))
    }

    /// Write one byte to `reg`.
    pub async fn write_reg8<B: I2c + ?Sized, H: Sleep + Diag + ?Sized>(
        &self,
        b: &mut B,
        h: &H,
        reg: u8,
        value: u8,
    ) -> Result<(), B::Error> {
        self.send(b, h, &[reg, value]).await
    }

    /// Update the masked bits in one byte and return the new value.
    /// The caller must own the register across both transfers. Use
    /// only for stable read/write fields without side effects.
    pub async fn update_reg8<B: I2c + ?Sized, H: Sleep + Diag + ?Sized>(
        &self,
        b: &mut B,
        h: &H,
        reg: u8,
        mask: u8,
        bits: u8,
    ) -> Result<u8, B::Error> {
        let old = self.read_reg8(b, h, reg).await?;
        let value = (old & !mask) | (bits & mask);
        if old != value {
            self.write_reg8(b, h, reg, value).await?;
        }
        Ok(value)
    }

    /// Read one little-endian word from `reg`.
    pub async fn read_reg16_le<B: I2c + ?Sized, H: Sleep + Diag + ?Sized>(
        &self,
        b: &mut B,
        h: &H,
        reg: u8,
    ) -> Result<u16, B::Error> {
        let mut value = [0; 2];
        self.write_read(b, h, &[reg], &mut value).await?;
        Ok(u16::from_le_bytes(value))
    }

    /// Write one little-endian word to `reg`.
    pub async fn write_reg16_le<B: I2c + ?Sized, H: Sleep + Diag + ?Sized>(
        &self,
        b: &mut B,
        h: &H,
        reg: u8,
        value: u16,
    ) -> Result<(), B::Error> {
        let [lo, hi] = value.to_le_bytes();
        self.send(b, h, &[reg, lo, hi]).await
    }

    /// Update the masked bits in one little-endian word and return the new value.
    /// The caller must own the register across both transfers. Use
    /// only for stable read/write fields without side effects.
    pub async fn update_reg16_le<B: I2c + ?Sized, H: Sleep + Diag + ?Sized>(
        &self,
        b: &mut B,
        h: &H,
        reg: u8,
        mask: u16,
        bits: u16,
    ) -> Result<u16, B::Error> {
        let old = self.read_reg16_le(b, h, reg).await?;
        let value = (old & !mask) | (bits & mask);
        if old != value {
            self.write_reg16_le(b, h, reg, value).await?;
        }
        Ok(value)
    }
}
