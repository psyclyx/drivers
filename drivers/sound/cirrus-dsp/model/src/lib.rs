//! Cirrus SPI/I²C register target, sparse RAM and synthetic HALO images.
#![forbid(unsafe_code)]
use cirrus_dsp::{Error, Register, Transport};
use core::future::{Future, ready};
use hw::{Diag, Sleep};
use sim::Presence;
use std::collections::BTreeMap;
pub mod image;
pub mod mapped;
mod pause;
pub use pause::PauseAfter;

/// Device-specific register side effects.
pub trait Registers: 'static {
    /// Called once on the first data byte of a read word.
    fn read(&mut self, reg: Register) -> u32;
    /// Commit a complete register word.
    fn write(&mut self, reg: Register, value: u32);
    /// Shared IRQ output.
    fn irq_asserted(&self) -> bool {
        false
    }
}
/// Framing for one chip, usable on the ideal or controller-model buses.
pub struct Target<D> {
    /// Register-level behavior of this chip.
    pub device: D,
    presence: Presence,
    address: u32,
    lane: usize,
    shift: u32,
    input: bool,
    header: usize,
    padding: u8,
}
impl<D: Registers> Target<D> {
    /// Select a register model.
    pub fn new(device: D) -> Self {
        Self {
            device,
            presence: Presence::new(0x8000_0000),
            address: 0,
            lane: 0,
            shift: 0,
            input: false,
            header: 0,
            padding: 0,
        }
    }
    /// Drop the target from the bus.
    pub fn vanish(&mut self) {
        self.presence.vanish();
    }
    fn transfer(&mut self, byte: u8) -> u8 {
        if !self.presence.is_present() {
            return u8::MAX;
        }
        if self.header != 0 {
            self.shift = (self.shift << 8) | u32::from(byte);
            self.header -= 1;
            if self.header == 0 {
                self.address = self.shift & 0x7fff_ffff;
                self.input = self.shift >> 31 != 0;
            }
            return 0;
        }
        let reg = Register::new(self.address as usize);
        let output = if self.input {
            if self.lane == 0 {
                self.shift = self.device.read(reg);
            }
            self.shift.to_be_bytes()[self.lane]
        } else {
            self.shift = (self.shift << 8) | u32::from(byte);
            if self.lane == 3 {
                self.device.write(reg, self.shift);
            }
            0
        };
        self.lane = (self.lane + 1) & 3;
        if self.lane == 0 {
            self.address = self.address.wrapping_add(4);
        }
        output
    }
}
impl<D: Registers> i2c_model::Target for Target<D> {
    fn start(&mut self, read: bool) -> bool {
        self.input = read;
        self.lane = 0;
        self.header = if read { 0 } else { 4 };
        self.presence.is_present()
    }
    fn write(&mut self, byte: u8) -> bool {
        self.transfer(byte);
        self.presence.is_present()
    }
    fn read(&mut self) -> u8 {
        self.transfer(0)
    }
    fn stop(&mut self) {
        self.lane = 0;
    }
    fn irq_asserted(&self) -> bool {
        self.presence.is_present() && self.device.irq_asserted()
    }
}
impl<D: Registers> spi_model::Target for Target<D> {
    fn select(&mut self) {
        self.header = 4;
        // Two ignored pad bytes between SPI address and data.
        self.lane = 0;
        self.padding = 2;
    }
    fn exchange(&mut self, byte: u8) -> u8 {
        if self.header == 0 && self.padding != 0 {
            self.padding -= 1;
            0
        } else {
            self.transfer(byte)
        }
    }
    fn irq_asserted(&self) -> bool {
        self.presence.is_present() && self.device.irq_asserted()
    }
}

/// HALO loader model with a configurable bus payload limit.
#[derive(Clone, Copy, Debug)]
pub struct ModelConfig {
    /// Maximum data burst in bytes.
    pub burst: usize,
}
impl Default for ModelConfig {
    fn default() -> Self {
        Self { burst: 32 }
    }
}
/// Single-address fault.
#[derive(Clone, Copy, Debug)]
pub enum Fault {
    /// Discard the first matching write.
    Drop(Register),
    /// Let the specified number of matching writes through, then drop one.
    DropAfter(Register, usize),
    /// Force the next matching read.
    Override(Register, u32),
}
/// Independent sparse RAM model with register history.
pub struct Memory {
    cfg: ModelConfig,
    values: BTreeMap<usize, u32>,
    /// Reads in order.
    pub reads: Vec<Register>,
    /// Writes in order.
    pub writes: Vec<(Register, u32)>,
    /// Bursts observed through the direct memory transport.
    pub bursts: Vec<(Register, usize)>,
    fault: Option<Fault>,
}
impl Default for Memory {
    fn default() -> Self {
        Self::new(ModelConfig::default())
    }
}
impl Memory {
    /// Start with all words zero.
    pub fn new(cfg: ModelConfig) -> Self {
        Self {
            cfg,
            values: BTreeMap::new(),
            reads: Vec::new(),
            writes: Vec::new(),
            bursts: Vec::new(),
            fault: None,
        }
    }
    /// Transport limits.
    pub const fn config(&self) -> ModelConfig {
        self.cfg
    }
    /// One-shot memory fault.
    pub fn inject(&mut self, f: Fault) {
        self.fault = Some(f);
    }
    /// Record a bus write and report whether it reached the register.
    /// Device models should apply W1C, mailbox and strobe side effects
    /// only on success, even when the stored value already matched.
    pub fn commit(&mut self, reg: Register, value: u32) -> bool {
        self.writes.push((reg, value));
        match self.fault {
            Some(Fault::Drop(target) | Fault::DropAfter(target, 0)) if target == reg => {
                self.fault = None;
                return false;
            }
            Some(Fault::DropAfter(target, n)) if target == reg => {
                self.fault = Some(Fault::DropAfter(target, n - 1));
            }
            _ => {}
        }
        self.set(reg, value);
        true
    }
    /// Read without a side effect.
    pub fn get(&self, r: Register) -> u32 {
        self.values.get(&r.offset).copied().unwrap_or(0)
    }
    /// Device-originated change.
    pub fn set(&mut self, r: Register, value: u32) {
        self.values.insert(r.offset, value);
    }
}
impl Registers for Memory {
    fn read(&mut self, reg: Register) -> u32 {
        self.reads.push(reg);
        if let Some(Fault::Override(target, value)) = self.fault
            && target == reg
        {
            self.fault = None;
            return value;
        }
        self.get(reg)
    }
    fn write(&mut self, reg: Register, value: u32) {
        self.commit(reg, value);
    }
}
impl Transport for Memory {
    type Error = Error;
    fn image_error(e: Error) -> Error {
        e
    }
    fn max_payload(&self) -> usize {
        self.cfg.burst
    }
    fn read_raw<H: Sleep + Diag + ?Sized>(
        &mut self,
        _: &H,
        reg: Register,
        data: &mut [u8],
    ) -> impl Future<Output = Result<(), Error>> {
        if data.len() > self.cfg.burst
            || !data.len().is_multiple_of(4)
            || !reg.offset.is_multiple_of(4)
        {
            return ready(Err(Error::Range));
        }
        self.bursts.push((reg, data.len()));
        for (i, b) in data.as_chunks_mut::<4>().0.iter_mut().enumerate() {
            *b = Registers::read(self, reg.at(i, 4)).to_be_bytes();
        }
        ready(Ok(()))
    }
    fn write_raw<H: Sleep + Diag + ?Sized>(
        &mut self,
        _: &H,
        reg: Register,
        data: &[u8],
    ) -> impl Future<Output = Result<(), Error>> {
        if data.len() > self.cfg.burst
            || !data.len().is_multiple_of(4)
            || !reg.offset.is_multiple_of(4)
        {
            return ready(Err(Error::Range));
        }
        self.bursts.push((reg, data.len()));
        for (i, b) in data.as_chunks::<4>().0.iter().enumerate() {
            Registers::write(self, reg.at(i, 4), u32::from_be_bytes(*b));
        }
        ready(Ok(()))
    }
}
