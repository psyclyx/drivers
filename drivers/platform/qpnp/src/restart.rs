//! Restart reason that PMK8350, PMK8550 and PMK8850 keep for the boot
//! firmware: bits 1 to 7 of one SDAM byte.
//! linux: drivers/power/reset/qcom-reboot-reason.c with the Oplus codes.
use crate::{Fault, Invalid, Result, Unsupported, error::bus};
use hw::{Diag, Sleep};
use spmi::{Peripheral, Spmi};

/// `reg` of `restart@48` in `sdam@7100`.
pub const OFFSET: u8 = 0x48;
/// `bits = <1 7>`. Bit 0 is not part of the cell.
pub const MASK: u8 = 0xfe;

/// Where the boot firmware goes next, with the code it reads. The names are
/// the `reboot` commands of the vendor kernel. No source says what the
/// firmware does for the codes from 0x21 on.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
#[repr(u8)]
pub enum Reason {
    /// `recovery`.
    Recovery = 0x01,
    /// `bootloader`.
    Bootloader = 0x02,
    /// `rtc`.
    Rtc = 0x03,
    /// `dm-verity device corrupted`.
    VerityCorrupted = 0x04,
    /// `dm-verity enforcing`.
    VerityEnforcing = 0x05,
    /// `keys clear`.
    KeysClear = 0x06,
    /// `silence`.
    Silence = 0x21,
    /// `sau`.
    Sau = 0x22,
    /// `rf`.
    Rf = 0x23,
    /// `wlan`.
    Wlan = 0x24,
    /// `mos`.
    Mos = 0x25,
    /// `ftm`, the factory mode.
    Factory = 0x26,
    /// `kernel`.
    Kernel = 0x27,
    /// `modem`.
    Modem = 0x28,
    /// `android`.
    Android = 0x29,
    /// `safe`.
    Safe = 0x2a,
    /// `sbllowmemtest`.
    LowMemoryTest = 0x2b,
    /// `sblmemtest`.
    MemoryTest = 0x2c,
    /// `usermemaging`.
    MemoryAging = 0x2d,
    /// `other`. Oplus writes it for every command it does not know.
    Other = 0x3e,
}
impl Reason {
    /// All reasons in the order of the vendor table.
    pub const ALL: [Self; 20] = [
        Self::Recovery,
        Self::Bootloader,
        Self::Rtc,
        Self::VerityCorrupted,
        Self::VerityEnforcing,
        Self::KeysClear,
        Self::Silence,
        Self::Sau,
        Self::Rf,
        Self::Wlan,
        Self::Mos,
        Self::Factory,
        Self::Kernel,
        Self::Modem,
        Self::Android,
        Self::Safe,
        Self::LowMemoryTest,
        Self::MemoryTest,
        Self::MemoryAging,
        Self::Other,
    ];
    /// The seven-bit code.
    #[must_use]
    pub const fn code(self) -> u8 {
        self as u8
    }
    /// The `reboot` command.
    #[must_use]
    pub const fn command(self) -> &'static str {
        match self {
            Self::Recovery => "recovery",
            Self::Bootloader => "bootloader",
            Self::Rtc => "rtc",
            Self::VerityCorrupted => "dm-verity device corrupted",
            Self::VerityEnforcing => "dm-verity enforcing",
            Self::KeysClear => "keys clear",
            Self::Silence => "silence",
            Self::Sau => "sau",
            Self::Rf => "rf",
            Self::Wlan => "wlan",
            Self::Mos => "mos",
            Self::Factory => "ftm",
            Self::Kernel => "kernel",
            Self::Modem => "modem",
            Self::Android => "android",
            Self::Safe => "safe",
            Self::LowMemoryTest => "sbllowmemtest",
            Self::MemoryTest => "sblmemtest",
            Self::MemoryAging => "usermemaging",
            Self::Other => "other",
        }
    }
    /// The reason for a whole `reboot` command. Fails for any other text,
    /// where Oplus would write [`Self::Other`].
    pub fn from_command(command: &str) -> Result<Self> {
        let mut all = Self::ALL.into_iter();
        all.find(|r| r.command() == command)
            .ok_or_else(|| Invalid::RestartCommand.into())
    }
    /// The reason for a stored code, `None` for zero.
    pub fn from_code(code: u8) -> Result<Option<Self>> {
        if code == 0 {
            return Ok(None);
        }
        match Self::ALL.into_iter().find(|r| r.code() == code) {
            Some(reason) => Ok(Some(reason)),
            None => Err(Unsupported::RestartReason(code).into()),
        }
    }
    /// The byte that replaces `old`.
    #[must_use]
    pub const fn pack(self, old: u8) -> u8 {
        old & !MASK | self.code() << 1
    }
}
/// The record in one SDAM page.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct RestartReason {
    page: Peripheral,
}
impl RestartReason {
    /// The record in the page of `sdam@7100`, slave ID 0 on the OnePlus 15.
    /// No transfer.
    #[must_use]
    pub const fn new(page: Peripheral) -> Self {
        Self { page }
    }
    /// Read the record. `None` if no reason is stored. Fails for a code
    /// outside the table, such as 0x2e, which the boot firmware stores
    /// after a failed memory test.
    pub async fn read<B: Spmi + ?Sized, H: Sleep + Diag + ?Sized>(
        &self,
        b: &mut B,
        h: &H,
    ) -> Result<Option<Reason>> {
        let raw = self.page.byte(b, h, OFFSET).await.map_err(bus)?;
        Reason::from_code(raw >> 1)
    }
    /// Store the reason for the next start and read it back. Once this
    /// returns `Ok` the PMIC has the value and the reset may be issued.
    ///
    /// The byte is read and written, so nothing else may write it
    /// meanwhile. After an error or a dropped call it has either the old or
    /// the new value.
    pub async fn write<B: Spmi + ?Sized, H: Sleep + Diag + ?Sized>(
        &self,
        b: &mut B,
        h: &H,
        reason: Reason,
    ) -> Result<()> {
        let page = self.page;
        let old = page.byte(b, h, OFFSET).await.map_err(bus)?;
        let new = reason.pack(old);
        page.write(b, h, OFFSET, &[new]).await.map_err(bus)?;
        if page.byte(b, h, OFFSET).await.map_err(bus)? != new {
            return Err(Fault::RestartReason.into());
        }
        Ok(())
    }
}
