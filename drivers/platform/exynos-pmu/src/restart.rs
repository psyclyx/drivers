//! Retained boot modes. linux: power/reset/pixel-zuma-reboot.c,
//! pixel_reboot_mode_set. The caller chooses a mode and reset type.
//! The PMU and battery-backed records are independent.
use crate::{Controller, Error, Fault, Monitor, Result};
use hw::{Diag, Mmio, Reg, Sleep};
use nvmem::{Reader, Writer};
use syscon::Syscon;
const BMS_RSBM_VALID: u32 = 1 << 31;
/// Firmware boot-mode values.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
#[repr(u8)]
pub enum BootMode {
    /// Normal boot.
    Normal = 0x00,
    /// Offline charging.
    Charge = 0x0a,
    /// Verified storage fault.
    VerityCorrupted = 0x50,
    /// Thermal shutdown.
    Thermal = 0x51,
    /// Apply A/B update.
    Update = 0x52,
    /// Rescue boot.
    Rescue = 0xf9,
    /// Userspace fastboot.
    Fastboot = 0xfa,
    /// Bootloader interface.
    Bootloader = 0xfc,
    /// Factory boot.
    Factory = 0xfd,
    /// Recovery environment.
    Recovery = 0xff,
}
impl BootMode {
    /// Parse an untagged PMU word.
    #[must_use]
    pub const fn decode(v: u32) -> Option<Self> {
        Some(match v {
            0x00 => Self::Normal,
            0x0a => Self::Charge,
            0x50 => Self::VerityCorrupted,
            0x51 => Self::Thermal,
            0x52 => Self::Update,
            0xf9 => Self::Rescue,
            0xfa => Self::Fastboot,
            0xfc => Self::Bootloader,
            0xfd => Self::Factory,
            0xff => Self::Recovery,
            _ => return None,
        })
    }
    /// GBMS_TAG_RSBM payload with validity flag.
    #[must_use]
    pub const fn tagged(self) -> u32 {
        self as u32 | BMS_RSBM_VALID
    }
    /// Reject an invalid, reserved or unknown scratch record.
    #[must_use]
    pub const fn from_tagged(v: u32) -> Option<Self> {
        if v & BMS_RSBM_VALID == 0 {
            return None;
        }
        Self::decode(v & !BMS_RSBM_VALID)
    }
}
impl<M: Mmio, F: Monitor> Controller<M, F> {
    /// Write the configured PMU_ALIVE reason word through EL3 and verify
    /// it locally. The usual register is [crate::regs::SYSIP_DAT0].
    pub fn record_boot(&mut self, reg: Reg<u32>, mode: BootMode) -> Result<()> {
        self.write(reg, mode as u32)?;
        match self.read(reg)? {
            u32::MAX => Err(Error::Gone),
            n if n == mode as u32 => Ok(()),
            n => Err(Fault::Boot(n).into()),
        }
    }
}
/// Four bytes in caller-assigned storage. The owner keeps the provider
/// and bus exclusive across the three writes and through recovery.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Mirror(u32);
impl Mirror {
    /// Validate a slot in the provider's byte address space.
    #[must_use]
    pub const fn new(offset: u32) -> Option<Self> {
        if offset <= u32::MAX - 3 {
            Some(Self(offset))
        } else {
            None
        }
    }
    /// Read the retained mode. The validity bit must be set.
    pub async fn load<B: ?Sized, P: Reader<B> + ?Sized>(
        &self,
        p: &mut P,
        b: &mut B,
        h: &(impl Sleep + Diag + ?Sized),
    ) -> core::result::Result<Option<BootMode>, P::Error> {
        let mut data = [0; 4];
        p.read_at(b, h, self.0, &mut data).await?;
        Ok(BootMode::from_tagged(u32::from_le_bytes(data)))
    }
    /// Invalidate the high half before replacing the mode. Publish the
    /// validity bit last, even for providers that transfer only one word
    /// at a time. After a lost response, read back or retry the same value.
    pub async fn save<B: ?Sized, P: Writer<B> + ?Sized>(
        &self,
        p: &mut P,
        b: &mut B,
        h: &(impl Sleep + Diag + ?Sized),
        mode: BootMode,
    ) -> core::result::Result<(), P::Error> {
        let bytes = mode.tagged().to_le_bytes();
        p.write_at(b, h, self.0 + 2, &[0; 2]).await?;
        p.write_at(b, h, self.0, &bytes[..2]).await?;
        p.write_at(b, h, self.0 + 2, &bytes[2..]).await
    }
}
