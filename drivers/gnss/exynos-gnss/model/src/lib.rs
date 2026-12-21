//! Kepler handshake and SPI target shared by a GPIO adapter and SPI bus.
#![forbid(unsafe_code)]
use core::cell::RefCell;
use exynos_gnss::{BLOCK, BURST, MAX_TX, Pins};
use gpio::{Gpio, Line};
use hw::Kind;
use spi_model::{SimSpi, Target, TargetBus};
use std::{collections::VecDeque, rc::Rc};

/// Logical signals.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Pin {
    /// Host request.
    Host,
    /// Target ready.
    Ready,
}
/// Independent simulated line polarity.
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq)]
pub struct ModelConfig {
    /// Invert AP output.
    pub host_low: bool,
    /// Invert ready input.
    pub ready_low: bool,
}
impl ModelConfig {
    /// Matching host wiring.
    pub const fn pins(self) -> Pins<Pin> {
        Pins {
            host: Line {
                pin: Pin::Host,
                active_low: self.host_low,
            },
            ready: Line {
                pin: Pin::Ready,
                active_low: self.ready_low,
            },
        }
    }
}
/// Faults injected via the peripheral. Use [`SimSpi::inject`] for bus errors.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Fault {
    /// Skip this many ready probes.
    Delay(usize),
    /// Force ready asserted or inactive until cleared.
    Ready(Option<bool>),
    /// Fail the next release write.
    Release,
}
#[derive(Default)]
struct Device {
    cfg: ModelConfig,
    removed: bool,
    delay: usize,
    force: Option<bool>,
    release_fault: bool,
    host: bool,
    wrote: bool,
    tx: bool,
    count: usize,
    credit: usize,
    rx: VecDeque<u8>,
    duplex: VecDeque<u8>,
    pulses: usize,
    errors: usize,
}
impl Device {
    fn ready(&self) -> bool {
        self.force.unwrap_or(self.host || !self.rx.is_empty())
    }
    fn drive(&mut self, level: bool) {
        if self.host
            && !level
            && !self.wrote
            && self.ready()
            && (!self.rx.is_empty() || self.force == Some(true))
        {
            self.pulses += 1;
            self.credit = BURST;
        }
        if level && !self.host {
            self.wrote = false;
        }
        self.host = level;
    }
}
/// Each clone sees the same controller lines and queues.
#[derive(Clone, Default)]
pub struct Model(Rc<RefCell<Device>>);
impl Model {
    /// Initially idle target.
    #[must_use]
    pub fn new(cfg: ModelConfig) -> Self {
        Self(Rc::new(RefCell::new(Device {
            cfg,
            ..Device::default()
        })))
    }
    /// Line polarity.
    pub fn config(&self) -> ModelConfig {
        self.0.borrow().cfg
    }
    /// An adapter connected to this target.
    #[must_use]
    pub fn spi(&self, cs: u8) -> SimSpi {
        SimSpi::new(TargetBus::default().with(cs, self.clone()))
    }
    /// Transfer fault for the next operation.
    pub fn inject(&self, f: Fault) {
        let mut d = self.0.borrow_mut();
        match f {
            Fault::Delay(n) => d.delay = n,
            Fault::Ready(level) => d.force = level,
            Fault::Release => d.release_fault = true,
        }
    }
    /// Fail future GPIO accesses and float MISO.
    pub fn vanish(&self) {
        self.0.borrow_mut().removed = true;
    }
    /// Append unsolicited bytes in wire order, zero-padding a partial block.
    pub fn deliver(&self, bytes: &[u8]) {
        let mut d = self.0.borrow_mut();
        d.rx.extend(bytes);
        let pad = (BLOCK - bytes.len() % BLOCK) % BLOCK;
        d.rx.extend(core::iter::repeat_n(0, pad));
    }
    /// Bytes returned during the next full-duplex exchanges, then zero.
    pub fn reply(&self, bytes: &[u8]) {
        self.0.borrow_mut().duplex.extend(bytes);
    }
    /// Number of receive grants.
    pub fn pulses(&self) -> usize {
        self.0.borrow().pulses
    }
    /// Protocol violations detected by the target.
    pub fn errors(&self) -> usize {
        self.0.borrow().errors
    }
    /// Current logical host level.
    pub fn host(&self) -> bool {
        self.0.borrow().host
    }
}
impl Gpio for Model {
    type Pin = Pin;
    type Error = Kind;
    fn get(&self, p: Pin) -> Result<bool, Kind> {
        let mut d = self.0.borrow_mut();
        if d.removed {
            return Err(Kind::Gone);
        }
        Ok(match p {
            Pin::Host => d.host ^ d.cfg.host_low,
            Pin::Ready => {
                let mut active = d.ready();
                if active && d.delay != 0 {
                    d.delay -= 1;
                    active = false;
                }
                active ^ d.cfg.ready_low
            }
        })
    }
    fn set(&mut self, p: Pin, level: bool) -> Result<(), Kind> {
        let mut d = self.0.borrow_mut();
        if d.removed {
            return Err(Kind::Gone);
        }
        if p != Pin::Host {
            return Err(Kind::Invalid);
        }
        let host = level ^ d.cfg.host_low;
        if !host && d.release_fault {
            d.release_fault = false;
            return Err(Kind::Device);
        }
        d.drive(host);
        Ok(())
    }
}
impl Target for Model {
    fn select(&mut self) {
        let mut d = self.0.borrow_mut();
        d.count = 0;
        d.tx = d.host;
        if d.tx {
            if d.wrote {
                d.errors += 1;
            }
            d.wrote = true;
        } else if d.credit < BLOCK {
            d.errors += 1;
        }
    }
    fn exchange(&mut self, byte: u8) -> u8 {
        let mut d = self.0.borrow_mut();
        if d.removed {
            return 0xff;
        }
        d.count += 1;
        if d.tx != d.host {
            d.errors += 1;
        }
        if d.tx {
            d.duplex.pop_front().unwrap_or(0)
        } else {
            if byte != 0 {
                d.errors += 1;
            }
            d.credit = d.credit.saturating_sub(1);
            d.rx.pop_front().unwrap_or(0)
        }
    }
    fn deselect(&mut self) {
        let mut d = self.0.borrow_mut();
        if d.tx {
            if d.count == 0 || d.count > MAX_TX || !d.count.is_multiple_of(4) {
                d.errors += 1;
            }
        } else if d.count != BLOCK {
            d.errors += 1;
        }
        if d.rx.is_empty() && d.force != Some(true) {
            d.credit = 0;
        }
    }
    fn irq_asserted(&self) -> bool {
        let d = self.0.borrow();
        !d.removed && d.ready()
    }
}
