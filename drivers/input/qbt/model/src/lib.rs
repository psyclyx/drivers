//! Finger detector and interrupt-output GPIO target.
#![forbid(unsafe_code)]
use gpio::{Gpio, Line};
use hw::Kind;
use qbt::{Config, Timeouts};

/// Simulated lines. IPC is a separately acknowledged interrupt.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Pin {
    /// Direct detector signal.
    Detector,
    /// Aggregate touch output.
    Intr2,
}
/// Line polarities.
#[derive(Clone, Copy, Debug, Default)]
pub struct ModelConfig {
    /// Invert the direct detector.
    pub detector_low: bool,
    /// Invert the output.
    pub intr2_low: bool,
}
impl ModelConfig {
    /// Wire the simulated lines with matching polarities.
    pub const fn wiring(self) -> Config<Pin> {
        Config {
            detect: Some(Line {
                pin: Pin::Detector,
                active_low: self.detector_low,
            }),
            intr2: Some(Line {
                pin: Pin::Intr2,
                active_low: self.intr2_low,
            }),
            timeouts: Timeouts::LINUX,
        }
    }
}
/// GPIO fault injection.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Fault {
    /// Read error on the detector.
    Read(Kind),
    /// Output transfer error.
    Write(Kind),
    /// Return a stuck electrical level.
    Stuck(bool),
}
/// External GPIO state and output history.
pub struct Model {
    cfg: ModelConfig,
    detector: bool,
    fault: Option<Fault>,
    /// Physical INTR2 transitions including the initial setup.
    pub writes: Vec<bool>,
}
impl Model {
    /// Construct with inactive detector.
    pub fn new(cfg: ModelConfig) -> Self {
        Self {
            cfg,
            detector: false,
            fault: None,
            writes: Vec::new(),
        }
    }
    /// Current line configuration.
    pub const fn config(&self) -> ModelConfig {
        self.cfg
    }
    /// Change the detector's logical position.
    pub fn detect(&mut self, down: bool) {
        self.detector = down;
    }
    /// Replace the current persistent fault.
    pub fn inject(&mut self, fault: Fault) {
        self.fault = Some(fault);
    }
    /// Clear injected faults.
    pub fn recover(&mut self) {
        self.fault = None;
    }
    /// Produce a complete synthetic touch frame in slot order.
    pub fn frame(points: &[(u8, u16, u16)]) -> touch::Frame {
        let mut frame = touch::Frame::default();
        for &(slot, x, y) in points {
            assert!(frame.insert(
                slot,
                touch::Contact {
                    x,
                    y,
                    ..touch::Contact::default()
                }
            ));
        }
        frame
    }
}
impl Default for Model {
    fn default() -> Self {
        Self::new(ModelConfig::default())
    }
}
impl Gpio for Model {
    type Pin = Pin;
    type Error = Kind;
    fn get(&self, pin: Pin) -> Result<bool, Kind> {
        if let Some(Fault::Read(k)) = self.fault {
            return Err(k);
        }
        if let Some(Fault::Stuck(v)) = self.fault {
            return Ok(v);
        }
        match pin {
            Pin::Detector => Ok(self.detector ^ self.cfg.detector_low),
            Pin::Intr2 => self.writes.last().copied().ok_or(Kind::Invalid),
        }
    }
    fn set(&mut self, pin: Pin, high: bool) -> Result<(), Kind> {
        if pin != Pin::Intr2 {
            return Err(Kind::Invalid);
        }
        if let Some(Fault::Write(k)) = self.fault {
            return Err(k);
        }
        self.writes.push(high);
        Ok(())
    }
}
