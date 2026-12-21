//! An AT24 bank responds to an I²C target address. Each bank maintains
//! its own pointer, page buffer and busy interval. Addresses wrap at
//! the end of a bank for reads, and at the end of a page for writes.

#![forbid(unsafe_code)]
#![warn(missing_docs)]

use at24::{Chip, Geometry, Invalid};
use core::time::Duration;
use hw::{Instant, time::ms};
use i2c::Addr;
use i2c_model::{Target, TargetBus};
use sim::Presence;

/// EEPROM parameters, independent of the driver's configuration.
#[derive(Debug, Clone, Copy)]
pub struct ModelConfig {
    /// Lowest target address.
    pub base: Addr,
    /// Density and word-address format.
    pub chip: Chip,
    /// Physical page buffer size.
    pub page_size: u16,
    /// Duration of a write cycle after STOP.
    pub cycle: Duration,
    /// Initial contents.
    pub fill: u8,
    /// Level of the write protection input.
    pub write_protected: bool,
}
impl ModelConfig {
    /// An erased, writable part with a 5 ms write cycle.
    #[must_use]
    pub const fn new(base: Addr, chip: Chip, page_size: u16) -> Self {
        Self {
            base,
            chip,
            page_size,
            cycle: ms(5),
            fill: 0xff,
            write_protected: false,
        }
    }
}

/// Faults affect one bank until explicitly cleared or consumed.
#[derive(Debug, Clone, Copy)]
pub enum Fault {
    /// Acknowledge writes but suppress programming.
    Protect(bool),
    /// Flip bit zero of the next programmed byte.
    Corrupt,
    /// Hold the part busy on all address phases.
    Stuck(bool),
    /// Reject the next data byte following a complete word address.
    DataNak,
}

/// I²C view of one bank.
pub struct EepromModel {
    cfg: ModelConfig,
    data: Vec<u8>,
    pending: Vec<(usize, u8)>,
    pointer: usize,
    prefix: u8,
    now: Instant,
    due: Option<Instant>,
    presence: Presence,
    stuck: bool,
    protect: bool,
    corrupt: bool,
    nak: bool,
    writes: u64,
}

impl EepromModel {
    fn new(cfg: ModelConfig) -> Self {
        Self {
            cfg,
            data: vec![cfg.fill; cfg.chip.bank_size() as usize],
            pending: Vec::new(),
            pointer: 0,
            prefix: 0,
            now: Instant::ZERO,
            due: None,
            presence: Presence::new(0),
            stuck: false,
            protect: cfg.write_protected,
            corrupt: false,
            nak: false,
            writes: 0,
        }
    }
    /// Original configuration at install time.
    #[must_use]
    pub const fn config(&self) -> &ModelConfig {
        &self.cfg
    }
    /// Committed bank contents.
    #[must_use]
    pub fn data(&self) -> &[u8] {
        &self.data
    }
    /// Access for test fixtures to initialise the bank.
    pub fn data_mut(&mut self) -> &mut [u8] {
        &mut self.data
    }
    /// Number of completed programming cycles.
    #[must_use]
    pub const fn writes(&self) -> u64 {
        self.writes
    }
    /// Inject a target fault.
    pub fn inject(&mut self, f: Fault) {
        match f {
            Fault::Protect(v) => self.protect = v,
            Fault::Corrupt => self.corrupt = true,
            Fault::Stuck(v) => self.stuck = v,
            Fault::DataNak => self.nak = true,
        }
    }
    /// Subsequent address phases NACK.
    pub fn vanish(&mut self) {
        self.presence.vanish();
    }

    fn commit(&mut self) {
        if self.due.is_some_and(|t| self.now >= t) {
            for (i, value) in self.pending.drain(..) {
                self.data[i] = value ^ u8::from(core::mem::take(&mut self.corrupt));
            }
            self.due = None;
            self.writes += 1;
        }
    }
}

/// Reserve consecutive addresses on a target bus, starting with bank zero.
/// Installing replaces any existing targets at these addresses.
pub fn install(bus: &mut TargetBus, cfg: ModelConfig) -> Result<(), Invalid> {
    Geometry::new(cfg.chip, cfg.base, cfg.page_size, 1)?;
    for i in 0..cfg.chip.banks() {
        bus.attach(Addr::new(cfg.base.raw() as u8 + i), EepromModel::new(cfg));
    }
    Ok(())
}

impl Target for EepromModel {
    fn start(&mut self, read: bool) -> bool {
        if !self.presence.is_present() || self.due.is_some() || self.stuck {
            return false;
        }
        // Only a STOP can initiate a programming cycle.
        self.pending.clear();
        self.prefix = if read {
            0
        } else {
            self.pointer = 0;
            self.cfg.chip.address_len()
        };
        true
    }
    fn read(&mut self) -> u8 {
        let out = self.data[self.pointer];
        self.pointer = (self.pointer + 1) % self.data.len();
        out
    }
    fn write(&mut self, byte: u8) -> bool {
        if self.prefix != 0 {
            self.pointer = (self.pointer * 256 + usize::from(byte)) % self.data.len();
            self.prefix -= 1;
        } else {
            if core::mem::take(&mut self.nak) {
                return false;
            }
            self.pending.push((self.pointer, byte));
            let page = usize::from(self.cfg.page_size);
            self.pointer = self.pointer / page * page + (self.pointer + 1) % page;
        }
        true
    }
    fn stop(&mut self) {
        self.prefix = 0;
        if self.protect {
            self.pending.clear();
        } else if !self.pending.is_empty() {
            self.due = Some(self.now + self.cfg.cycle);
            self.commit();
        }
    }
    fn tick(&mut self, now: Instant) -> Option<Instant> {
        self.now = now;
        self.commit();
        self.due
    }
}
