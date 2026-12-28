//! The haptics block of PMIH010x behind SPMI and SoundWire.
#![forbid(unsafe_code)]
use core::{cell::RefCell, time::Duration};
use hw::{Instant, Kind};
use qcom_hv_haptics::{
    Config, Pages, Shape,
    wire::{FIFO, MAX_TOTAL_MV},
};
use spmi::{Data, Peripheral};
use spmi_model::{Page, Target, TargetBus};
use std::{collections::VecDeque, rc::Rc};

/// Pages of the OnePlus 15, on the second bus.
pub const PAGES: Pages = Pages {
    config: Peripheral::new(7, 0xf0).unwrap(),
    pattern: Peripheral::new(7, 0xf1).unwrap(),
    boost: Peripheral::new(7, 0xf2).unwrap(),
};
/// Settings of the OnePlus 15. The coil resistance is a guess.
pub const CONFIG: Config = Config {
    period_us: 7692,
    steady_mv: 1600,
    link_mv: 0,
    drive: Shape::Sine,
    brake: Shape::Sine,
    brake_pattern: [0xff, 0x3f, 0x1f, 0, 0, 0, 0, 0],
    threshold: 480,
    ohm: Some(20),
};

/// State behind the three pages.
#[derive(Default)]
pub struct Block {
    /// HAPTICS_CFG.
    pub config: Page,
    /// HAPTICS_PATTERN.
    pub pattern: Page,
    /// HAPTICS_HBOOST.
    pub boost: Page,
    /// Samples waiting.
    pub fifo: VecDeque<i8>,
    /// Samples played.
    pub played: Vec<i8>,
    /// Broken programming rules.
    pub violations: Vec<&'static str>,
    /// The supply never settles.
    pub stuck: bool,
    /// Times the block was turned on.
    pub enables: u32,
    now: Instant,
    settled: Instant,
    supply: u8,
}
impl Block {
    /// SPMI play is on.
    #[must_use]
    pub fn playing(&self) -> bool {
        self.config[0x4c] & 0x80 != 0
    }
    /// The FIFO interrupt line.
    #[must_use]
    pub fn pending(&self) -> bool {
        let limit = usize::from(self.pattern[0x2a] & 0x7f) * 64;
        self.playing() && self.config[0x4c].trailing_zeros() >= 3 && self.fifo.len() <= limit
    }
    /// Play samples from the FIFO.
    pub fn consume(&mut self, count: usize) {
        if self.playing() {
            let count = count.min(self.fifo.len());
            self.played.extend(self.fifo.drain(..count));
        }
    }
    fn push(&mut self, offset: u8, count: u8) {
        for i in 0..count {
            self.fifo.push_back(self.pattern[offset + i].cast_signed());
        }
        if self.fifo.len() > usize::from(FIFO) {
            self.violations.push("FIFO overflow");
        }
    }
    /// Go through a change of the supply that ends in `state`.
    fn change(&mut self, state: u8, after: Duration) {
        self.supply = state;
        self.settled = self.now + after;
    }
    fn configured(&mut self, offset: u8, was: u8) {
        let value = self.config[offset];
        let on = self.config[0x46] & 0x80 != 0;
        match offset {
            0x46 if value & !was & 0x80 != 0 => self.enables += 1,
            0x46 if value & 0x80 == 0 => {
                self.stuck = false;
                self.change(0, Duration::ZERO);
            }
            0x48 => {
                if self.config[0x6f] & 4 == 0 {
                    self.violations.push("voltage without crossing guard");
                }
                if self.playing() {
                    self.violations.push("voltage while playing");
                }
                let total = (u16::from(value) + u16::from(self.config[0x67])) * 50;
                if total > MAX_TOTAL_MV {
                    self.violations.push("voltage above the stage");
                }
                if on {
                    self.change(3, hw::time::ms(2));
                }
            }
            0x4c if value & !was & 0x80 != 0 => {
                if !on {
                    self.violations.push("play while off");
                }
                if self.config[0x4b] & 0x10 == 0 {
                    self.violations.push("play against SoundWire");
                }
                self.change(3, Duration::ZERO);
            }
            0x4c if was & !value & 0x80 != 0 => {
                let samples = (0..8).filter(|&i| self.pattern[0x70 + i] != 0).count();
                let halves = if was & 8 == 0 { 0 } else { samples as u32 };
                let half = u32::from(self.config[0x5c]) << 8 | u32::from(self.config[0x5d]);
                self.change(0, hw::time::us(u64::from(half * 5 / 2 * halves)));
            }
            _ => {}
        }
    }
    fn refresh(&mut self) {
        let ready = !self.stuck && self.now >= self.settled;
        self.config[0x0b] = if ready { self.supply } else { 1 };
        self.config[0x10] = u8::from(self.pending()) << 1;
        if (self.config[0x71], self.config[0x70]) == (0x80, 5) {
            let count = self.fifo.len();
            let flags = match count {
                0 => 0x40,
                n if n == usize::from(FIFO) => 0x20,
                _ => 0,
            };
            let [high, low] = (count as u16 & 0x1fff).to_be_bytes();
            self.config[0x09] = high | flags;
            self.config[0x0a] = low;
        }
    }
}
#[derive(Clone, Copy)]
enum Part {
    Config,
    Pattern,
    Boost,
}
struct Unit(Rc<RefCell<Block>>, Part);
impl Target for Unit {
    fn transfer(&mut self, offset: u8, data: Data<'_>) -> Result<(), Kind> {
        let block = &mut *self.0.borrow_mut();
        let count = data.len() as u8;
        match self.1 {
            Part::Config => {
                block.refresh();
                let was = block.config[offset];
                if block.config.access(offset, data)? {
                    block.configured(offset, was);
                }
            }
            Part::Pattern => {
                if block.pattern.access(offset, data)? {
                    match offset {
                        0x20 | 0x2c => block.push(offset, count),
                        0x2d if block.pattern[offset] & 1 != 0 => block.fifo.clear(),
                        _ => {}
                    }
                }
            }
            Part::Boost => {
                block.boost.access(offset, data)?;
            }
        }
        Ok(())
    }
    fn pending(&self) -> u8 {
        match self.1 {
            Part::Config => u8::from(self.0.borrow().pending()) << 1,
            _ => 0,
        }
    }
    fn tick(&mut self, now: Instant) -> Option<Instant> {
        self.0.borrow_mut().now = now;
        None
    }
}
/// The second bus with the block on it, off as after a reset.
#[must_use]
pub fn bus() -> (TargetBus, Rc<RefCell<Block>>) {
    let mut block = Block::default();
    block.config[1] = 5;
    block.config[0x0d] = 2;
    block.pattern[1] = 5;
    let block = Rc::new(RefCell::new(block));
    let unit = |part| Unit(Rc::clone(&block), part);
    let b = TargetBus::default()
        .with(PAGES.config, unit(Part::Config))
        .with(PAGES.pattern, unit(Part::Pattern))
        .with(PAGES.boost, unit(Part::Boost));
    (b, block)
}

/// The registers on SoundWire.
#[derive(Default, Debug, Clone, PartialEq, Eq)]
pub struct Stream {
    /// Voltage code.
    pub vmax: u8,
    /// Play register.
    pub play: u8,
    /// Gain of the sense stream.
    pub gain: u8,
    fetched: u8,
}
impl soundwire_model::Target for Stream {
    fn read(&mut self, reg: u32) -> Result<u8, Kind> {
        match reg {
            0x3080 => return Ok(self.fetched),
            0x3081 => self.fetched = self.play,
            0x3082 => self.fetched = self.vmax,
            0x3083 => self.fetched = self.gain,
            _ => return Err(Kind::Device),
        }
        Ok(0)
    }
    fn write(&mut self, reg: u32, value: u8) -> Result<(), Kind> {
        match reg {
            0x3081 => self.play = value,
            0x3082 => self.vmax = value,
            0x3083 => self.gain = value,
            _ => return Err(Kind::Device),
        }
        Ok(())
    }
}
