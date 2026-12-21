//! ST54 wire and control-pin models. The wire accepts scripted
//! responses under individual chip-select assertions. Use synthetic
//! traffic only, since the simulator records each transmitted byte.
#![forbid(unsafe_code)]
pub mod t1;
use hw::Kind;
use spi_model::Target;
use st54spi::{Pins, Signal};
use std::collections::VecDeque;
/// Synthetic SPI endpoint.
pub const CLIENT: spi::Client = spi::Client {
    cs: 0,
    max_hz: 8_000_000,
    mode: spi::Mode::Mode0,
};
/// Bus levels between replies.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct ModelConfig {
    /// Level returned when no reply is queued.
    pub idle: u8,
}
impl Default for ModelConfig {
    fn default() -> Self {
        Self { idle: 0xff }
    }
}
/// Hardware faults.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum Injection {
    /// Hold the return line at a fixed data pattern.
    Stuck(u8),
    /// Leave no response to the next selection.
    Omit,
}
/// Scripted SPI target.
pub struct Model {
    cfg: ModelConfig,
    present: bool,
    pending: VecDeque<Vec<u8>>,
    data: VecDeque<u8>,
    inj: Option<Injection>,
    /// One vector per CS assertion.
    pub messages: Vec<Vec<u8>>,
    /// Total bytes of unread replies at deselection.
    pub unread: usize,
}
impl Model {
    /// Start with no queued responses.
    pub fn new(cfg: ModelConfig) -> Self {
        Self {
            cfg,
            present: true,
            pending: VecDeque::new(),
            data: VecDeque::new(),
            inj: None,
            messages: vec![],
            unread: 0,
        }
    }
    /// Configured bus behavior.
    pub const fn config(&self) -> ModelConfig {
        self.cfg
    }
    /// One reply, indexed from the first byte of the next message.
    pub fn reply(&mut self, data: &[u8]) {
        self.pending.push_back(data.to_vec());
    }
    /// Force the next response or all responses.
    pub fn inject(&mut self, f: Injection) {
        self.inj = Some(f);
    }
    /// Clear persistent return-line faults.
    pub fn release(&mut self) {
        self.inj = None;
    }
    /// An absent SPI chip leaves the input high.
    pub fn vanish(&mut self) {
        self.present = false;
    }
}
impl Target for Model {
    fn select(&mut self) {
        self.messages.push(vec![]);
        let bytes = self.pending.pop_front().unwrap_or_default();
        if self.inj == Some(Injection::Omit) {
            self.inj = None;
        } else {
            self.data = bytes.into();
        }
    }
    fn exchange(&mut self, v: u8) -> u8 {
        if let Some(stream) = self.messages.last_mut() {
            stream.push(v);
        }
        if !self.present {
            return 0xff;
        }
        if let Some(Injection::Stuck(stuck)) = self.inj {
            return stuck;
        }
        self.data.pop_front().unwrap_or(self.cfg.idle)
    }
    fn deselect(&mut self) {
        self.unread += self.data.len();
        self.data.clear();
    }
}
/// Pin transitions seen by the model.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Change {
    /// Reset or power level.
    Reset(bool),
    /// Chip enable level.
    Enable(bool),
    /// MOSI routed for output.
    Mosi(bool),
}
/// Control side, reusable independently of the simulated SPI master.
#[derive(Default)]
pub struct Control {
    /// Successful transitions in order.
    pub changes: Vec<Change>,
    /// Present reset level.
    pub reset: bool,
    /// Present chip enable level.
    pub enabled: bool,
    /// Driven by the SPI master.
    pub routed: bool,
    fail: Option<Change>,
    gone: bool,
}
impl Control {
    /// Fail the next matching transition.
    pub fn inject(&mut self, v: Change) {
        self.fail = Some(v);
    }
    /// Remove the GPIO controller.
    pub fn vanish(&mut self) {
        self.gone = true;
    }
    fn change(&mut self, v: Change) -> Result<(), Kind> {
        if self.gone {
            return Err(Kind::Gone);
        }
        if self.fail == Some(v) {
            self.fail = None;
            return Err(Kind::Device);
        }
        self.changes.push(v);
        match v {
            Change::Reset(b) => self.reset = b,
            Change::Enable(b) => self.enabled = b,
            Change::Mosi(b) => self.routed = b,
        }
        Ok(())
    }
}
impl Pins for Control {
    type Error = Kind;
    fn set(&mut self, signal: Signal, level: bool) -> Result<(), Kind> {
        self.change(match signal {
            Signal::Reset => Change::Reset(level),
            Signal::Enable => Change::Enable(level),
        })
    }
    fn get(&self, signal: Signal) -> Result<bool, Kind> {
        if self.gone {
            return Err(Kind::Gone);
        }
        Ok(match signal {
            Signal::Reset => self.reset,
            Signal::Enable => self.enabled,
        })
    }
    fn mosi(&mut self, spi: bool) -> Result<(), Kind> {
        self.change(Change::Mosi(spi))
    }
}
impl gpio::Gpio for Control {
    type Error = Kind;
    type Pin = Signal;
    fn get(&self, pin: Signal) -> Result<bool, Kind> {
        Pins::get(self, pin)
    }
    fn set(&mut self, pin: Signal, high: bool) -> Result<(), Kind> {
        Pins::set(self, pin, high)
    }
}
