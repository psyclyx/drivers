//! Modem PMIC pages with write tracking and injectable faults.
#![forbid(unsafe_code)]
use cp_pmic::regs;
use hw::Kind;
use spmi::{Data, Peripheral};
use spmi_model::{Page, Target, TargetBus};
/// Initial version byte.
#[derive(Clone, Copy, Debug)]
pub struct ModelConfig {
    /// Address of the version byte.
    pub otp: u16,
    /// Simulated revision.
    pub version: u8,
}
/// Per-page fault.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Fault {
    /// Fail a number of transfers with a target error.
    Reject(u16),
    /// One addressed fault.
    Once(spmi_model::Injection),
}
/// One SPMI page of the modem PMIC.
pub struct Model {
    config: ModelConfig,
    upper: u8,
    page: Page,
    reject: u16,
    /// Access attempts including failed transfers.
    pub attempts: usize,
    /// Accepted command bytes and their complete addresses.
    pub writes: Vec<(u16, u8)>,
}
impl Model {
    /// Attach all four pages under a shared SID.
    pub fn attach(bus: &mut TargetBus, sid: u8, config: ModelConfig) -> Result<(), Kind> {
        if !regs::readable(config.otp) {
            return Err(Kind::Invalid);
        }
        for upper in 3..=6 {
            let p = Peripheral::new(sid, upper).ok_or(Kind::Invalid)?;
            let mut page = Page::default();
            if upper == (config.otp >> 8) as u8 {
                page[config.otp as u8] = config.version;
            }
            bus.attach(
                p,
                Self {
                    config,
                    upper,
                    page,
                    reject: 0,
                    attempts: 0,
                    writes: Vec::new(),
                },
            );
        }
        Ok(())
    }
    /// Initial configuration.
    pub const fn config(&self) -> ModelConfig {
        self.config
    }
    /// Arm a fault.
    pub fn inject(&mut self, f: Fault) {
        match f {
            Fault::Reject(n) => self.reject = n,
            Fault::Once(op) => self.page.inject(op),
        }
    }
    /// Remove this page.
    pub fn vanish(&mut self) {
        self.page.vanish();
    }
}
impl Target for Model {
    fn transfer(&mut self, offset: u8, data: Data<'_>) -> Result<(), Kind> {
        self.attempts += 1;
        if !self.page.present() {
            return Err(Kind::Gone);
        }
        if self.reject != 0 {
            self.reject -= 1;
            return Err(Kind::Device);
        }
        let r = u16::from_be_bytes([self.upper, offset]);
        if data.len() != 1
            || !regs::readable(r)
            || matches!(data, Data::Write(_)) && !regs::writable(r)
        {
            return Err(Kind::Invalid);
        }
        if self.page.access(offset, data)? {
            self.writes.push((r, self.page[offset]));
        }
        Ok(())
    }
}
