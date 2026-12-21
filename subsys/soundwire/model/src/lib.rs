//! Shared SoundWire peripheral simulation. Attach a peripheral behind
//! a simulated manager or use the direct register adapter in unit tests.
#![forbid(unsafe_code)]
use hw::{Diag, Kind, Sleep};
use sim::Presence;
use soundwire::{
    Bank, Bus, Id, Manager, Number, Port, Schedule, Status,
    wire::{self, Field},
};
use std::collections::BTreeMap;

/// Peripheral-specific registers, excluding standard SCP and data ports.
pub trait Target {
    /// Read an absolute register.
    fn read(&mut self, reg: u32) -> Result<u8, Kind>;
    /// Write an absolute register.
    fn write(&mut self, reg: u32, value: u8) -> Result<(), Kind>;
    /// Implementation-defined interrupt line.
    fn pending(&self) -> bool {
        false
    }
    /// Reset volatile state.
    fn reset(&mut self) {}
}
/// Sparse vendor register file.
#[derive(Default, Debug)]
pub struct Memory(pub BTreeMap<u32, u8>);
impl Target for Memory {
    fn read(&mut self, reg: u32) -> Result<u8, Kind> {
        Ok(*self.0.get(&reg).unwrap_or(&0))
    }
    fn write(&mut self, reg: u32, value: u8) -> Result<(), Kind> {
        self.0.insert(reg, value);
        Ok(())
    }
    fn reset(&mut self) {
        self.0.clear();
    }
}

/// One endpoint with standard and implementation-defined registers.
pub struct Peripheral<T> {
    /// Assigned logical number.
    pub number: Number,
    /// Silicon identification.
    pub id: Id,
    /// Vendor resources.
    pub target: T,
    /// Enable the page registers.
    pub paging: bool,
    /// Simulate a channel which never becomes ready.
    pub stalled: bool,
    /// Active bank.
    pub bank: Bank,
    /// Clock stop has been requested.
    pub stopped: bool,
    regs: BTreeMap<u16, u8>,
}
impl<T: Target> Peripheral<T> {
    /// Attach a peripheral to a number in the reset bank.
    pub fn new(number: Number, id: Id, target: T) -> Self {
        assert!(id.bytes().is_some());
        Self {
            number,
            id,
            target,
            paging: false,
            stalled: false,
            bank: Bank::Zero,
            stopped: false,
            regs: BTreeMap::new(),
        }
    }
    /// Reset both the link-facing registers and the vendor device.
    pub fn reset(&mut self) {
        self.regs.clear();
        self.stopped = false;
        self.bank = Bank::Zero;
        self.target.reset();
    }
    /// Inject latched SCP causes.
    pub fn signal(&mut self, causes: u8) {
        *self.regs.entry(wire::INT1).or_default() |= causes & 7;
    }
    /// Inject a data port interrupt.
    pub fn signal_port(&mut self, port: Port, bits: u8) {
        *self.regs.entry(port.interrupt()).or_default() |= bits;
    }
    /// PING response.
    pub fn status(&self) -> Status {
        let sources = self.causes() & self.reg(wire::MASK1);
        if sources != 0 || self.ports() != 0 {
            Status::Alert
        } else {
            Status::Attached
        }
    }
    fn causes(&self) -> u8 {
        self.reg(wire::INT1)
            | if self.target.pending() {
                wire::IMPLEMENTATION
            } else {
                0
            }
    }
    fn ports(&self) -> u16 {
        let mut mask = 0u16;
        for port in 0..=14 {
            let base = port << 8;
            if self.reg(base) & self.reg(base + 1) != 0 {
                mask |= 1 << port;
            }
        }
        mask
    }
    /// Standard register storage, before synthesizing read-only fields.
    pub fn reg(&self, reg: u16) -> u8 {
        self.regs.get(&reg).copied().unwrap_or(0)
    }
    /// Active data port channels.
    pub fn channels(&self, port: Port) -> u8 {
        self.reg(port.register(self.bank, Field::Channels))
    }
    fn absolute(&self, reg: u16) -> u32 {
        if !self.paging || reg < 0x8000 {
            return u32::from(reg);
        }
        u32::from(reg & 0x7fff)
            | u32::from(self.reg(wire::PAGE1)) << 23
            | u32::from(self.reg(wire::PAGE2)) << 15
    }
    /// Process a direct read.
    pub fn read(&mut self, reg: u16) -> Result<u8, Kind> {
        if self.stopped {
            return Err(Kind::Device);
        }
        Ok(match reg {
            wire::NUMBER => self.number.get(),
            wire::DEVICE_ID..=0x55 => self.id.bytes().unwrap()[usize::from(reg - wire::DEVICE_ID)],
            wire::CONTROL => {
                if self.bank == Bank::One {
                    wire::BANK
                } else {
                    0
                }
            }
            wire::INT1 => {
                let p = self.ports();
                self.causes() | ((p as u8 & 15) << 3) | if p > 15 { 128 } else { 0 }
            }
            wire::INT2 => {
                let p = self.ports();
                ((p >> 4) as u8 & 0x7f) | if p >= 1 << 11 { 128 } else { 0 }
            }
            wire::INT3 => (self.ports() >> 11) as u8,
            0..=0xfff => self.reg(reg),
            _ => self.target.read(self.absolute(reg))?,
        })
    }
    /// Process a direct write.
    pub fn write(&mut self, reg: u16, value: u8) -> Result<(), Kind> {
        if self.stopped {
            return Err(Kind::Device);
        }
        match reg {
            wire::CONTROL => {
                if value & wire::RESET != 0 {
                    self.reset();
                } else {
                    self.stopped = value & wire::CLOCK_STOP != 0;
                }
            }
            wire::INT1 => {
                self.regs.insert(reg, self.reg(reg) & !value);
            }
            0x60 | 0x70 => {
                self.bank = if reg == 0x60 { Bank::Zero } else { Bank::One };
                self.regs.insert(reg, value);
            }
            0..=0xfff if reg.is_multiple_of(0x100) => {
                self.regs.insert(reg, self.reg(reg) & !value);
            }
            0..=0xfff if reg & 0xff == 5 => {
                let changing = self.reg(reg) ^ value;
                self.regs.insert(reg, value);
                self.regs
                    .insert(reg - 1, if self.stalled { changing } else { 0 });
            }
            0..=0xfff => {
                self.regs.insert(reg, value);
            }
            _ => self.target.write(self.absolute(reg), value)?,
        }
        Ok(())
    }
}
/// One command sent by an adapter.
#[derive(Debug, Copy, Clone, PartialEq, Eq)]
pub struct Command {
    /// Unicast number or 15.
    pub device: u8,
    /// Sixteen-bit address.
    pub reg: u16,
    /// Value on write.
    pub value: Option<u8>,
}
/// Fault injection for the direct adapter.
#[derive(Debug, Copy, Clone, Default)]
pub struct ModelConfig {
    /// Remove the bus after this many operations.
    pub remove: Option<usize>,
    /// Fail just this zero-based operation.
    pub fault: Option<usize>,
}
/// Link model with addressable peripherals.
pub struct Model<T = Memory> {
    /// Fault controls.
    pub cfg: ModelConfig,
    /// Enumeration identity for testing number reuse. None models a legacy bus.
    pub generation: Option<u64>,
    /// Peripheral inventory.
    pub devices: BTreeMap<Number, Peripheral<T>>,
    /// Command trace including failed transactions.
    pub commands: Vec<Command>,
    present: Presence,
}
impl<T: Target> Model<T> {
    /// Empty link.
    pub fn new(cfg: ModelConfig) -> Self {
        Self {
            cfg,
            generation: None,
            devices: BTreeMap::new(),
            commands: Vec::new(),
            present: Presence::new(0),
        }
    }
    /// Permanently remove the link.
    pub fn vanish(&mut self) {
        self.present.vanish();
    }
    /// Attach a peripheral. Replaces any previous occupant.
    pub fn attach(&mut self, node: Peripheral<T>) {
        self.devices.insert(node.number, node);
    }
    /// PING table indexed by device number.
    pub fn status(&self) -> u32 {
        self.devices
            .iter()
            .fold(0, |s, (n, d)| s | ((d.status() as u32) << (2 * n.get())))
    }
    /// Execute a register read or write. Broadcast writes are delivered
    /// once per online device.
    pub fn command(&mut self, c: Command) -> Result<u8, Kind> {
        let n = self.commands.len();
        self.commands.push(c);
        if self.cfg.remove == Some(n) {
            self.vanish();
        }
        if !self.present.is_present() {
            return Err(Kind::Gone);
        }
        if self.cfg.fault == Some(n) {
            return Err(Kind::Device);
        }
        if c.device == wire::BROADCAST {
            let v = c.value.ok_or(Kind::Invalid)?;
            for d in self.devices.values_mut() {
                d.write(c.reg, v)?;
            }
            return Ok(v);
        }
        let number = Number::new(c.device).ok_or(Kind::Invalid)?;
        let d = self.devices.get_mut(&number).ok_or(Kind::Device)?;
        if let Some(v) = c.value {
            d.write(c.reg, v)?;
            Ok(v)
        } else {
            d.read(c.reg)
        }
    }
}
impl<T: Target> Bus for Model<T> {
    type Error = Kind;
    fn generation(&self) -> Option<u64> {
        self.generation
    }
    fn read<H: Sleep + Diag + ?Sized>(
        &mut self,
        _h: &H,
        device: Number,
        reg: u16,
    ) -> impl Future<Output = Result<u8, Kind>> {
        core::future::ready(self.command(Command {
            device: device.get(),
            reg,
            value: None,
        }))
    }
    fn write<H: Sleep + Diag + ?Sized>(
        &mut self,
        _h: &H,
        device: Number,
        reg: u16,
        value: u8,
    ) -> impl Future<Output = Result<(), Kind>> {
        core::future::ready(
            self.command(Command {
                device: device.get(),
                reg,
                value: Some(value),
            })
            .map(|_| ()),
        )
    }
}

impl<T: Target> Model<T> {
    fn write_command(&mut self, device: u8, reg: u16, value: u8) -> Result<(), Kind> {
        self.command(Command {
            device,
            reg,
            value: Some(value),
        })?;
        Ok(())
    }
    fn prepare(&mut self, number: Number, port: Port, channels: u8) -> Result<(), Kind> {
        self.write_command(number.get(), port.prepare(), channels)?;
        let status = self.command(Command {
            device: number.get(),
            reg: port.status(),
            value: None,
        })?;
        if status == 0 {
            Ok(())
        } else {
            Err(Kind::Timeout)
        }
    }
    fn switch(&mut self, schedule: Schedule<'_>) -> Result<(), Kind> {
        // All peripherals hear the same broadcast. Erase stale channels in
        // the inactive bank, program each merged port, switch and release
        // channels that are no longer prepared.
        let bank = self
            .devices
            .values()
            .next()
            .map_or(Bank::One, |p| p.bank.other());
        let mut release = Vec::new();
        let mut clear = Vec::new();
        for (&number, node) in &self.devices {
            for p in 1..=wire::PORTS {
                let port = Port::new(p).unwrap();
                let path = schedule
                    .peripherals()
                    .find(|(n, ep, _)| *n == number && ep.port == port);
                if path.is_none() && node.reg(port.register(bank, Field::Channels)) != 0 {
                    clear.push((number, port));
                }
                let want = path
                    .filter(|&(_, _, prepare)| prepare)
                    .map_or(0, |(_, ep, _)| ep.channels);
                if node.reg(port.prepare()) & !want != 0 {
                    release.push((number, port, want));
                }
            }
        }
        for (n, p) in clear {
            self.write_command(n.get(), p.register(bank, Field::Channels), 0)?;
        }
        for (n, ep, prepare) in schedule.peripherals() {
            for (reg, value) in ep.writes(bank, true) {
                self.write_command(n.get(), reg, value)?;
            }
            if prepare {
                let old = self.devices[&n].reg(ep.port.prepare());
                self.prepare(n, ep.port, old | ep.channels)?;
            }
        }
        self.write_command(wire::BROADCAST, bank.frame(), schedule.frame().encode())?;
        for (n, p, channels) in release {
            self.prepare(n, p, channels)?;
        }
        Ok(())
    }
}
impl<T: Target> Manager for Model<T> {
    fn configure<H: Sleep + Diag + ?Sized>(
        &mut self,
        _h: &H,
        schedule: Schedule<'_>,
    ) -> impl Future<Output = Result<(), Kind>> {
        core::future::ready(self.switch(schedule))
    }
}
