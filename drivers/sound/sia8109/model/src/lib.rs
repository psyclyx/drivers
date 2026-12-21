//! An SIA8109 register target and GPIO transition recorder.
#![forbid(unsafe_code)]
use gpio::{Gpio, Line};
use i2c_model::{Indexed, Registers};
use sia8109::{Config, Pins, wire};

/// Simulated client with excursion filtering on.
pub const CONFIG: Config = Config::new(i2c::Addr::new(0x34), true);
/// Shared enable and OWI.
pub const SHARED: Pins<u8> = Pins {
    owi: Line {
        pin: 0,
        active_low: false,
    },
    enable: None,
};
/// GPIO outputs for a simulated amplifier.
#[derive(Default)]
pub struct Outputs {
    /// Physical levels in chronological order.
    pub trace: Vec<(u8, bool)>,
    /// Current levels.
    pub levels: [bool; 2],
    /// Reject the numbered GPIO write.
    pub reject: Option<usize>,
}
impl Gpio for Outputs {
    type Pin = u8;
    type Error = hw::Kind;
    fn get(&self, p: u8) -> Result<bool, hw::Kind> {
        self.levels
            .get(p as usize)
            .copied()
            .ok_or(hw::Kind::Invalid)
    }
    fn set(&mut self, p: u8, value: bool) -> Result<(), hw::Kind> {
        if self.reject == Some(self.trace.len()) {
            self.reject = None;
            return Err(hw::Kind::Device);
        }
        *self.levels.get_mut(p as usize).ok_or(hw::Kind::Invalid)? = value;
        self.trace.push((p, value));
        Ok(())
    }
}
/// Chip identity.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct ModelConfig {
    /// Read-only CHIP_ID.
    pub id: u8,
}
impl Default for ModelConfig {
    fn default() -> Self {
        Self { id: 9 }
    }
}
/// One-shot write fault.
#[derive(Clone, Copy)]
pub enum Fault {
    /// NAK the selected register.
    Nak(u8),
    /// Acknowledge but drop the data.
    Ignore(u8),
}
/// Register image, externally inspectable.
pub struct Amplifier {
    cfg: ModelConfig,
    /// SYSCTRL through EXCUR_CTRL_4.
    pub regs: [u8; 14],
    /// Applied register writes.
    pub writes: Vec<(u8, u8)>,
    fault: Option<Fault>,
}
impl Amplifier {
    /// Power-up register image.
    pub fn new(cfg: ModelConfig) -> Self {
        Self {
            cfg,
            regs: [0; 14],
            writes: Vec::new(),
            fault: None,
        }
    }
    /// Identity at creation.
    pub const fn config(&self) -> ModelConfig {
        self.cfg
    }
    /// Apply one fault at the next matching write.
    pub fn inject(&mut self, fault: Fault) {
        self.fault = Some(fault);
    }
}
impl Registers<1> for Amplifier {
    fn read(&mut self, address: u8) -> [u8; 1] {
        [if address == wire::CHIP_ID {
            self.cfg.id
        } else {
            self.regs.get(address as usize).copied().unwrap_or(0xff)
        }]
    }
    fn write(&mut self, address: u8, [v]: [u8; 1]) -> bool {
        if let Some(Fault::Nak(a) | Fault::Ignore(a)) = self.fault
            && a == address
        {
            return matches!(self.fault.take(), Some(Fault::Ignore(_)));
        }
        let Some(r) = self.regs.get_mut(address as usize) else {
            return false;
        };
        *r = v;
        self.writes.push((address, v));
        true
    }
}
/// Attach to an I²C target bus.
pub fn target() -> Indexed<Amplifier> {
    Indexed::new(Amplifier::new(ModelConfig::default()))
}
