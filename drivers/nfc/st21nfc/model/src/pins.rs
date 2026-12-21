//! Logical recovery pins. The active levels are high for DATA and
//! PIDLE, low for reset. A host can use external inversion as needed.
use gpio::{Direction, Gpio};
use hw::Kind;
/// GPIO activity in physical levels.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Change {
    /// Reset pin level.
    Reset(bool),
    /// Data IRQ level while output enabled.
    Drive(bool),
    /// Direction release.
    Input,
}
/// Local pins.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Pin {
    /// Data-ready.
    Data,
    /// nRST.
    Reset,
    /// PIDLE.
    Active,
}
/// External states and observed changes.
pub struct Pads {
    /// IRQ state when the host pin is an input.
    pub ready: bool,
    /// PIDLE state.
    pub active: bool,
    /// Last driven IRQ level or None for input.
    pub driven: Option<bool>,
    /// Physical reset level.
    pub high: bool,
    /// All successful pin changes.
    pub log: Vec<Change>,
    /// Fail the next matching output.
    pub fail: Option<Change>,
}
impl Default for Pads {
    fn default() -> Self {
        Self {
            ready: false,
            active: false,
            driven: None,
            high: true,
            log: vec![],
            fail: None,
        }
    }
}
impl Pads {
    fn push(&mut self, change: Change) -> Result<(), Kind> {
        if self.fail == Some(change) {
            self.fail = None;
            return Err(Kind::Device);
        }
        match change {
            Change::Reset(high) => self.high = high,
            Change::Drive(high) => self.driven = Some(high),
            Change::Input => self.driven = None,
        }
        self.log.push(change);
        Ok(())
    }
}
impl Gpio for Pads {
    type Pin = Pin;
    type Error = Kind;
    fn get(&self, pin: Pin) -> Result<bool, Kind> {
        Ok(match pin {
            Pin::Reset => self.high,
            Pin::Data => self.driven.unwrap_or(self.ready),
            Pin::Active => self.active,
        })
    }
    fn set(&mut self, pin: Pin, level: bool) -> Result<(), Kind> {
        match pin {
            Pin::Data if self.driven.is_some() => self.push(Change::Drive(level)),
            Pin::Reset => self.push(Change::Reset(level)),
            _ => Err(Kind::Invalid),
        }
    }
}
impl Direction for Pads {
    fn set_direction(&mut self, pin: Pin, level: Option<bool>) -> Result<(), Kind> {
        if pin != Pin::Data || level.is_some() && self.high {
            return Err(Kind::Invalid);
        }
        self.push(level.map_or(Change::Input, Change::Drive))
    }
}
