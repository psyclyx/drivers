//! What the boot code does after a crash. linux: qcom-dload-mode.c.
use crate::{
    Fault, Result,
    error::{fits, monitor, read, write},
    regs::TARGET,
};
use hw::{Hal, Mmio};
use scm::{
    Scm,
    io::{read32, write32},
};

/// Where a crash dump goes. linux: enum qcom_download_dest.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
#[repr(u32)]
pub enum Target {
    /// To a host over USB. linux: QCOM_DOWNLOAD_DEST_QPST.
    Usb = 0,
    /// To the storage of the phone. linux: QCOM_DOWNLOAD_DEST_EMMC.
    Storage = 2,
}
impl Target {
    /// Decode the word.
    pub const fn parse(word: u32) -> Option<Self> {
        match word {
            0 => Some(Self::Usb),
            2 => Some(Self::Storage),
            _ => None,
        }
    }
    /// What the word says now. linux: get_download_dest.
    pub fn load(m: &impl Mmio, bytes: usize) -> Result<Self> {
        fits(bytes, 4)?;
        let v = read(m, TARGET)?;
        Self::parse(v).ok_or_else(|| Fault::Target(v).into())
    }
    /// Choose. linux: set_download_dest.
    pub fn store(self, m: &impl Mmio, bytes: usize) -> Result<()> {
        fits(bytes, 4)?;
        write(m, TARGET, self as u32)
    }
}

/// What to dump. Set [`Dump::None`] on an orderly restart, or the boot code
/// takes it for a crash. linux: enum qcom_download_mode.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
#[repr(u32)]
pub enum Dump {
    /// Nothing, start normally.
    None = 0,
    /// All memory.
    Full = 0x10,
    /// The regions of the minidump table.
    Mini = 0x20,
    /// Both.
    Both = 0x30,
}
impl Dump {
    /// Decode the register.
    pub const fn parse(word: u32) -> Option<Self> {
        match word {
            0 => Some(Self::None),
            0x10 => Some(Self::Full),
            0x20 => Some(Self::Mini),
            0x30 => Some(Self::Both),
            _ => None,
        }
    }
    /// Ask the secure monitor for the mode. `address` is physical, from
    /// `qcom,dload-mode` of the monitor's node: base of the register block
    /// plus offset. linux: qcom_scm_get_download_mode.
    pub async fn load<S: Scm + ?Sized>(
        h: &(impl Hal + ?Sized),
        s: &mut S,
        address: u64,
    ) -> Result<Self> {
        let v = read32(s, h, address).await.map_err(monitor)?;
        Self::parse(v).ok_or_else(|| Fault::Mode(v).into())
    }
    /// Have the secure monitor set the mode. After an error ask with
    /// [`Self::load`] or set it again. linux: qcom_scm_set_download_mode.
    pub async fn store<S: Scm + ?Sized>(
        self,
        h: &(impl Hal + ?Sized),
        s: &mut S,
        address: u64,
    ) -> Result<()> {
        write32(s, h, address, self as u32).await.map_err(monitor)
    }
}
