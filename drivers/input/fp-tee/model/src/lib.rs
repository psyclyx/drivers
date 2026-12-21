//! Sideband GPIO, supply and clock models. Faults may follow a completed
//! device write to exercise recovery from uncertain outcomes.
#![forbid(unsafe_code)]
use clock::{Demand, Provider};
use core::time::Duration;
use fp_tee::{Chip, Clocks, Config, Power, Rail, Supply, Timeouts};
use gpio::{Gpio, Line};
use hw::{Diag, Kind, Sleep, time::ms, wait::delay};
use regulator::Level;

/// Symbolic GPIOs.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Pin {
    /// Reset output.
    Reset,
    /// Switched supply.
    Enable,
    /// Sensor IRQ.
    Irq,
    /// Identification input.
    Strap(u8),
}
impl Pin {
    /// Logical line with sensor-facing polarity.
    pub const fn line(self) -> Line<Self> {
        Line {
            pin: self,
            active_low: matches!(self, Self::Reset),
        }
    }
}
/// Clock selectors.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Gate {
    /// Core gate.
    Core,
    /// Interface gate.
    Interface,
}
/// Regulator voting model.
#[derive(Default)]
pub struct RailModel {
    /// Current level.
    pub level: u16,
    /// Optional settlement latency.
    pub latency: Duration,
    /// Next write fails after submission.
    pub fault: Option<Kind>,
}
impl Level<Vec<(u16, hw::Instant)>> for RailModel {
    type Error = Kind;
    async fn level<H: Sleep + Diag + ?Sized>(
        &mut self,
        b: &mut Vec<(u16, hw::Instant)>,
        h: &H,
        v: u16,
    ) -> Result<(), Kind> {
        self.level = v;
        b.push((v, h.now()));
        delay(h, self.latency).await;
        self.fault.take().map_or(Ok(()), Err)
    }
}
/// Clock request trace.
#[derive(Default)]
pub struct ClockModel {
    /// All requests in order.
    pub requests: Vec<(Gate, Demand)>,
    /// Delay after accepting a request.
    pub latency: Duration,
    /// Failure returned once for a matching request.
    pub fault: Option<(Gate, Kind)>,
}
impl Provider for ClockModel {
    type Id = Gate;
    type Error = Kind;
    async fn request<H: Sleep + Diag + ?Sized>(
        &mut self,
        (): &mut (),
        h: &H,
        id: Gate,
        d: Demand,
    ) -> Result<(), Kind> {
        self.requests.push((id, d));
        delay(h, self.latency).await;
        if let Some((gate, fault)) = self.fault
            && gate == id
        {
            self.fault = None;
            return Err(fault);
        }
        Ok(())
    }
}
/// Physical pin values.
#[derive(Default)]
pub struct Pins {
    /// IRQ line.
    pub irq: bool,
    /// Identification bits.
    pub id: u8,
    /// Current reset output voltage.
    pub reset: bool,
    /// Power switch output voltage.
    pub enable: bool,
    /// Physical output trace.
    pub writes: Vec<(Pin, bool)>,
    /// Fail after the selected output transition.
    pub fail_at: Option<usize>,
    /// Acknowledge a numbered valid write without driving its level.
    pub drop_at: Option<usize>,
    /// Remove all lines.
    pub gone: bool,
}
impl Gpio for Pins {
    type Pin = Pin;
    type Error = Kind;
    fn get(&self, pin: Pin) -> Result<bool, Kind> {
        if self.gone {
            return Err(Kind::Gone);
        }
        match pin {
            Pin::Reset => Ok(self.reset),
            Pin::Enable => Ok(self.enable),
            Pin::Irq => Ok(self.irq),
            Pin::Strap(i) if i < 8 => Ok(self.id & (1 << i) != 0),
            Pin::Strap(_) => Err(Kind::Invalid),
        }
    }
    fn set(&mut self, pin: Pin, v: bool) -> Result<(), Kind> {
        if self.gone {
            return Err(Kind::Gone);
        }
        let level = match pin {
            Pin::Reset => &mut self.reset,
            Pin::Enable => &mut self.enable,
            _ => return Err(Kind::Invalid),
        };
        self.writes.push((pin, v));
        if self.drop_at != Some(self.writes.len()) {
            *level = v;
        }
        if self.fail_at == Some(self.writes.len()) {
            return Err(Kind::Device);
        }
        Ok(())
    }
}
/// Synthetic sideband resource set.
#[derive(Default)]
pub struct Model {
    /// Pin state.
    pub pins: Pins,
    /// Supply votes.
    pub regulator: [RailModel; 1],
    /// Supply request trace.
    pub history: Vec<(u16, hw::Instant)>,
    /// Optional clocks.
    pub clocks: ClockModel,
}
impl Model {
    /// Borrowed power adapter.
    pub fn power(&mut self) -> Power<'_, Pins, RailModel, Vec<(u16, hw::Instant)>> {
        Power {
            gpio: &mut self.pins,
            regulators: &mut self.regulator,
            bus: &mut self.history,
        }
    }
    /// Small, synthetic resource list exercising all supply classes.
    pub const fn config(chip: Chip) -> Config<'static, Pin, Gate> {
        const RAILS: [Rail<Pin>; 3] = [
            Rail {
                supply: Supply::Regulator { index: 0, level: 3 },
                delay: ms(2),
            },
            Rail {
                supply: Supply::Enable(Pin::Enable.line()),
                delay: ms(1),
            },
            Rail {
                supply: Supply::Automatic,
                delay: ms(4),
            },
        ];
        let (reset, clocks) = match chip {
            Chip::Fpc1020 => (None, None),
            Chip::Goodix => (
                Some(Pin::Reset.line()),
                Some(Clocks {
                    core: Gate::Core,
                    interface: Gate::Interface,
                    rate: Some(500_000),
                }),
            ),
        };
        Config {
            chip,
            irq: Pin::Irq.line(),
            reset,
            rails: &RAILS,
            clocks,
            timeouts: Timeouts::LINUX,
        }
    }
}
