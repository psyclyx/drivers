//! Installed OTP and SRAM firmware. linux: p9221_charger.c, fw_rev_show.
use crate::{
    Controller, Result, Sample,
    regs::{OTP_FW_MAJOR_REV, SRAM_FW_MAJOR_REV},
};
use hw::{Diag, Sleep};
use i2c::I2c;
/// Firmware build metadata. Strings are raw bytes and may lack a
/// terminating NUL or contain padding.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Build {
    /// Major, minor revision.
    pub version: (u16, u16),
    /// Image date.
    pub date: [u8; 12],
    /// Image time.
    pub time: [u8; 8],
}
impl Build {
    /// Decode 24 contiguous little-endian descriptor bytes.
    pub fn decode(raw: &[u8; 24]) -> Self {
        let mut date = [0; 12];
        date.copy_from_slice(&raw[4..16]);
        let mut time = [0; 8];
        time.copy_from_slice(&raw[16..]);
        Self {
            version: (
                u16::from_le_bytes([raw[0], raw[1]]),
                u16::from_le_bytes([raw[2], raw[3]]),
            ),
            date,
            time,
        }
    }
}
/// Firmware reported by the live device.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Firmware {
    /// Factory image.
    pub otp: Build,
    /// RAM image.
    pub sram: Build,
}
impl Controller {
    /// Read both descriptor blocks without changing the running image.
    pub async fn firmware<B: I2c + ?Sized, H: Sleep + Diag + ?Sized>(
        &self,
        b: &mut B,
        h: &H,
    ) -> Result<Firmware> {
        self.active()?;
        let mut raw = [0; 24];
        self.bytes(b, h, OTP_FW_MAJOR_REV, &mut raw).await?;
        let otp = Build::decode(&raw);
        self.bytes(b, h, SRAM_FW_MAJOR_REV, &mut raw).await?;
        Ok(Firmware {
            otp,
            sram: Build::decode(&raw),
        })
    }
}
/// Die temperature, valid for the lifetime of a current telemetry sample.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct Die;
impl thermal::Zones for Sample {
    type Id = Die;
    fn cached_temperature(&self, _: Die) -> Option<i32> {
        Some(i32::from(self.die_c) * 1000)
    }
}
