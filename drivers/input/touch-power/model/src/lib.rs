//! Discrete panel controls. Banks, regulators and panel protocol models
//! can be combined independently.
#![forbid(unsafe_code)]
use core::time::Duration;
use gpio::{Gpio, Interrupt, Trigger};
use hw::{Diag, Kind, Sleep, wait::delay};
use regulator::Level;
use sim::{DMA_BASE, FlatRegs, Sim};
use touch::power::Mode;

/// Test clock, independent of simulated GPIO levels.
pub fn clock() -> Sim<FlatRegs> {
    Sim::new(FlatRegs::new(0), DMA_BASE)
}

/// Four pin model.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Pin {
    /// Attention input.
    Attention,
    /// Reset output.
    Reset,
    /// First gate.
    Analog,
    /// Second gate.
    Digital,
}
/// Initial pad levels.
#[derive(Default, Clone, Copy, Debug, PartialEq, Eq)]
pub struct ModelConfig {
    /// Attention voltage.
    pub high: bool,
}
/// External faults.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Fault {
    /// All GPIO access fails.
    Gone,
    /// The next mask, acknowledge or arm operation fails.
    Irq,
    /// The next pin selection fails.
    Select,
}
/// Operations visible at the pin bank.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Op {
    /// IRQ masked.
    Mask,
    /// Read and acknowledge a pending IRQ.
    Ack(bool),
    /// Arm for this trigger.
    Arm(Trigger),
    /// Set an output.
    Output(Pin, bool),
    /// Apply a pin state.
    Pins(Mode),
}

/// Independent electrical state and acknowledgement latch.
pub struct Bank {
    config: ModelConfig,
    fault: Option<Fault>,
    levels: [bool; 4],
    pending: bool,
    trigger: Option<Trigger>,
    /// Transitions.
    pub log: Vec<Op>,
}
impl Bank {
    /// Start masked, with all outputs low.
    pub fn new(config: ModelConfig) -> Self {
        Self {
            config,
            fault: None,
            levels: [config.high, false, false, false],
            pending: false,
            trigger: None,
            log: vec![],
        }
    }
    /// Original input levels.
    pub const fn config(&self) -> ModelConfig {
        self.config
    }
    /// Schedule a fault.
    pub fn inject(&mut self, fault: Fault) {
        self.fault = Some(fault);
    }
    fn check(&self) -> Result<(), Kind> {
        if self.fault == Some(Fault::Gone) {
            return Err(Kind::Gone);
        }
        Ok(())
    }
    /// Select the platform state. Selecting the pins while IRQ delivery
    /// is enabled is an error.
    pub fn select(&mut self, mode: Mode) -> Result<(), Kind> {
        self.check()?;
        if self.fault == Some(Fault::Select) {
            self.fault = None;
            return Err(Kind::Device);
        }
        if self.trigger.is_some() {
            return Err(Kind::Invalid);
        }
        self.log.push(Op::Pins(mode));
        Ok(())
    }
    /// Current external line level.
    pub fn input(&mut self, high: bool) {
        let old = core::mem::replace(&mut self.levels[0], high);
        self.pending |= self.trigger.is_some_and(|t| t.asserted(old, high));
    }
    /// Pending and unmasked.
    pub const fn signaled(&self) -> bool {
        self.pending && self.trigger.is_some()
    }
    fn irq(&mut self, p: Pin) -> Result<(), Kind> {
        self.check()?;
        if self.fault == Some(Fault::Irq) {
            self.fault = None;
            return Err(Kind::Device);
        }
        if p != Pin::Attention {
            return Err(Kind::Invalid);
        }
        Ok(())
    }
}
impl Gpio for Bank {
    type Pin = Pin;
    type Error = Kind;
    fn get(&self, p: Pin) -> Result<bool, Kind> {
        self.check()?;
        Ok(self.levels[p as usize])
    }
    fn set(&mut self, p: Pin, high: bool) -> Result<(), Kind> {
        self.check()?;
        if p == Pin::Attention {
            return Err(Kind::Invalid);
        }
        self.levels[p as usize] = high;
        self.log.push(Op::Output(p, high));
        Ok(())
    }
}
impl Interrupt for Bank {
    fn mask(&mut self, p: Pin) -> Result<(), Kind> {
        self.irq(p)?;
        self.trigger = None;
        self.log.push(Op::Mask);
        Ok(())
    }
    fn take_irq(&mut self, p: Pin) -> Result<bool, Kind> {
        self.irq(p)?;
        let old = core::mem::take(&mut self.pending);
        self.input(self.levels[0]);
        self.log.push(Op::Ack(old));
        Ok(old)
    }
    fn interrupt(&mut self, p: Pin, t: Trigger) -> Result<(), Kind> {
        self.irq(p)?;
        self.trigger = Some(t);
        self.pending = false;
        self.input(self.levels[0]);
        self.log.push(Op::Arm(t));
        Ok(())
    }
}

/// Supply controller log. Requests take effect before the settling wait.
#[derive(Default)]
pub struct Votes {
    /// Provider number and requested active level.
    pub writes: Vec<(u8, u16)>,
    /// Delay between the physical request and the return status.
    pub settle: Duration,
    /// A single request number to fail, zero based.
    pub fail: Option<usize>,
}
/// Numbered supply.
pub struct Supply(pub u8);
impl Level<Votes> for Supply {
    type Error = Kind;
    async fn level<H: Sleep + Diag + ?Sized>(
        &mut self,
        b: &mut Votes,
        h: &H,
        level: u16,
    ) -> Result<(), Kind> {
        let n = b.writes.len();
        b.writes.push((self.0, level));
        delay(h, b.settle).await;
        if b.fail == Some(n) {
            return Err(Kind::Device);
        }
        Ok(())
    }
}
/// A pair of supply requests and an active-low reset.
pub fn config() -> touch_power::Config<Pin> {
    use gpio::Line;
    use hw::time::us;
    use touch_power::{Config, Rail, Reset, Source};
    Config {
        irq: Line {
            pin: Pin::Attention,
            active_low: true,
        },
        trigger: Trigger::Low,
        reset: Some(Reset {
            line: Line {
                pin: Pin::Reset,
                active_low: true,
            },
            hold: us(4),
            settle: us(10),
        }),
        rails: [7, 11].map(|level| Rail {
            source: Source::Vote(level),
            on: us(1),
            off: us(2),
        }),
    }
}
