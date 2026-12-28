//! Image choice, measurements and debug words. linux: spss_utils.c.
use crate::{
    Invalid, Result,
    regs::{APPS, CALC_FW, GP0, GP1, SAVED_FW},
};
use hw::{Mmio, Reg};
/// Applications that the boot loader starts. linux: MAX_SPU_UEFI_APPS.
pub const APPLICATIONS: usize = 7;
/// One 128 bit measurement.
pub type Cmac = [u32; 4];
/// Firmware image that fits the fuses.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Image {
    /// Signed for production, `qcom,spss-prod-firmware-name`.
    Production,
    /// Signed for tests, `qcom,spss-test-firmware-name`.
    Test,
    /// An emulator without the processor.
    None,
}
impl Image {
    /// Choose from the two configuration fuses and the emulation type.
    /// Both fuses set also means production. linux: spss_parse_dt.
    pub const fn choose(fuses: [bool; 2], emulation: u32) -> Self {
        match (emulation & 3, fuses) {
            (0, [true, false] | [false, true]) | (1 | 3, _) => Self::Test,
            (0, _) => Self::Production,
            _ => Self::None,
        }
    }
}
/// Both words of a mailbox.
pub fn debug(mailbox: &impl Mmio) -> [u32; 2] {
    [mailbox.read(GP0), mailbox.read(GP1)]
}
/// The table that lets the processor check, when it is restarted, that the
/// same firmware and applications come up again. Map it anew for each boot.
pub struct Measurements<M> {
    page: M,
}
impl<M: Mmio> Measurements<M> {
    /// The page right behind the image, as `qcom-pas` measures it.
    pub const fn new(page: M) -> Self {
        Self { page }
    }
    /// Return the mapping.
    pub fn into_inner(self) -> M {
        self.page
    }
    fn get(&self, start: Reg<u32>, first: usize) -> Cmac {
        core::array::from_fn(|i| self.page.read(start.at(first + i, 4)))
    }
    fn set(&self, start: Reg<u32>, first: usize, value: Cmac) {
        for (i, v) in value.into_iter().enumerate() {
            self.page.write(start.at(first + i, 4), v);
        }
    }
    /// Write the expected values, before each start of the processor.
    /// linux: spss_set_saved_fw_cmac, spss_set_saved_uefi_apps_cmac.
    pub fn save(&self, firmware: Cmac, applications: &[Cmac]) -> Result<()> {
        if applications.len() > APPLICATIONS {
            return Err(Invalid::Applications.into());
        }
        self.set(SAVED_FW, 0, firmware);
        for (i, &a) in applications.iter().enumerate() {
            self.set(APPS, i * 8, a);
        }
        Ok(())
    }
    /// What the boot ROM measured. None while the memory still has a fill
    /// pattern. linux: spss_get_fw_calc_cmac.
    pub fn firmware(&self) -> Option<Cmac> {
        valid(self.get(CALC_FW, 0))
    }
    /// Measurements of the applications, up to the first one missing.
    /// linux: spss_get_apps_calc_cmac.
    pub fn applications(&self) -> [Option<Cmac>; APPLICATIONS] {
        let mut all = [None; APPLICATIONS];
        for (i, a) in all.iter_mut().enumerate() {
            *a = valid(self.get(APPS, i * 8 + 4));
            if a.is_none() {
                break;
            }
        }
        all
    }
}
/// Two equal words are a fill pattern.
fn valid(c: Cmac) -> Option<Cmac> {
    (c[0] != c[1]).then_some(c)
}
