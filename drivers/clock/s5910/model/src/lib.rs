//! Three sparse SPMI pages of an S5910. Attach the pages to
//! [`spmi_model::TargetBus`] for either ideal or clocked transfers.
#![forbid(unsafe_code)]
use hw::Kind;
use s5910::regs;
use spmi::{Data, Peripheral};
use spmi_model::{Page, Target, TargetBus};

/// Initial target state.
#[derive(Clone, Copy, Debug, Default)]
pub struct ModelConfig {
    /// DCXO low-power byte.
    pub mode: u8,
    /// Read-only byte at 0x0200.
    pub identification: u8,
}
/// Per-page fault.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Fault {
    /// Ignore writes to one register until cleared.
    Locked(Option<u8>),
    /// Fail or ignore a single access.
    Once(spmi_model::Injection),
}
/// One of the device's register pages.
pub struct Model {
    config: ModelConfig,
    upper: u8,
    image: Page,
    locked: Option<u8>,
    /// Read and write attempts.
    pub accesses: Vec<(u8, bool)>,
}
impl Model {
    /// Install all three pages under a single SID.
    pub fn attach(bus: &mut TargetBus, sid: u8, config: ModelConfig) -> Result<(), Kind> {
        for upper in 0..=2 {
            let page = Peripheral::new(sid, upper).ok_or(Kind::Invalid)?;
            let mut image = Page::default();
            if upper == 2 {
                image[0] = config.identification;
                image[regs::DCXO_LPM as u8] = config.mode;
            }
            bus.attach(
                page,
                Self {
                    config,
                    upper,
                    image,
                    locked: None,
                    accesses: Vec::new(),
                },
            );
        }
        Ok(())
    }
    /// Initial state.
    pub const fn config(&self) -> ModelConfig {
        self.config
    }
    /// Read backing storage.
    pub fn reg(&self, offset: u8) -> u8 {
        self.image[offset]
    }
    /// Inject one fault.
    pub fn inject(&mut self, f: Fault) {
        match f {
            Fault::Locked(o) => self.locked = o,
            Fault::Once(i) => self.image.inject(i),
        }
    }
    /// Remove this page.
    pub fn vanish(&mut self) {
        self.image.vanish();
    }
}
impl Target for Model {
    fn transfer(&mut self, offset: u8, data: Data<'_>) -> Result<(), Kind> {
        let write = matches!(data, Data::Write(_));
        let r = u16::from_be_bytes([self.upper, offset]);
        if data.len() != 1 || !regs::readable(r) || write && !regs::writable(r) {
            return Err(Kind::Invalid);
        }
        self.accesses.push((offset, write));
        if !self.image.present() {
            return Err(Kind::Gone);
        }
        if write && self.locked == Some(offset) {
            return Ok(());
        }
        self.image.transfer(offset, data)
    }
}
