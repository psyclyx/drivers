//! # halos-i2c-model
//!
//! The far side of an I2C bus, for tests:
//!
//! * [`Target`]: a simulated I2C/SMBus target at the level of bus events
//!   (START with direction, a byte written and its ACK, a byte read, STOP),
//!   the same shape as QEMU's `I2CSlaveClass` (`event`, `send`, `recv`) and
//!   Linux's `i2c_slave_event`. A controller model drives it byte by byte
//!   the way its hardware would; a target never knows which controller is
//!   in front of it.
//! * [`TargetBus`]: the targets on one bus keyed by address, routing
//!   events, NAKing unclaimed addresses, recording every event
//!   ([`BusEvent`]) for trace assertions, and executing a whole
//!   [`i2c::Msg`] list ([`TargetBus::execute`]).
//! * [`Eeprom`]: a 256-byte SMBus EEPROM with QEMU `smbus_eeprom`
//!   semantics (the first written byte sets the offset, the rest are
//!   stored; reads stream from the offset), what q35 puts at `0x50..=0x57`
//!   as SPD.
//! * [`SimI2c`]: an ideal adapter implementing [`i2c::I2c`] straight
//!   over a `TargetBus`, for client-driver tests that want no controller
//!   in the way; [`ModelConfig`], [`SimI2c::inject`] ([`Fault`]) and
//!   [`SimI2c::vanish`] (through `sim::Presence`) as every model has.
//!
//! Everything here uses `std`; nothing is linked into a kernel.

#![forbid(unsafe_code)]
#![warn(missing_docs)]
#![allow(clippy::std_instead_of_core, clippy::alloc_instead_of_core)]

use std::any::Any;

mod indexed;
mod pause;
pub use indexed::{Indexed, Registers};
pub use pause::PauseAfter;

use hw::{Diag, Instant, Sleep};
use i2c::{Adapter, Addr, Buf, ErrorKind, Func, I2C_SMBUS_BLOCK_MAX, I2c, Msg, MsgFlags};
use sim::Presence;

/// A simulated target, driven by bus events.
pub trait Target: Any {
    /// A START (or repeated START) addressed to this target, in direction
    /// `read`. Return whether the target ACKs its address.
    fn start(&mut self, read: bool) -> bool;
    /// The controller wrote `byte`. Return ACK (`true`) or NAK.
    fn write(&mut self, byte: u8) -> bool;
    /// The controller reads a byte.
    fn read(&mut self) -> u8;
    /// A STOP (the transaction ended).
    fn stop(&mut self);
    /// Is the target asserting its interrupt line (an I2C-HID device's
    /// `ATTN`, an SMBALERT#)? Default: no line.
    fn irq_asserted(&self) -> bool {
        false
    }
    /// Advance to `now`; return when the target next wants to be ticked.
    fn tick(&mut self, now: Instant) -> Option<Instant> {
        let _ = now;
        None
    }
}

/// One recorded bus event.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum BusEvent {
    /// START (or repeated START) to `addr` in direction `read`; `ack` is
    /// whether anything answered.
    Start {
        /// The address.
        addr: Addr,
        /// Direction.
        read: bool,
        /// Did a target ACK?
        ack: bool,
    },
    /// A byte the controller wrote, and whether it was ACKed.
    Write {
        /// The byte.
        byte: u8,
        /// ACK?
        ack: bool,
    },
    /// A byte the controller read.
    Read(u8),
    /// STOP.
    Stop,
}

/// The targets on one bus.
#[derive(Default)]
pub struct TargetBus {
    targets: Vec<(Addr, Box<dyn Target>)>,
    active: Option<usize>,
    events: Vec<BusEvent>,
    recording: bool,
}

impl core::fmt::Debug for TargetBus {
    fn fmt(&self, f: &mut core::fmt::Formatter<'_>) -> core::fmt::Result {
        f.debug_struct("TargetBus")
            .field(
                "targets",
                &self.targets.iter().map(|(a, _)| *a).collect::<Vec<_>>(),
            )
            .field("active", &self.active)
            .field("events", &self.events.len())
            .field("recording", &self.recording)
            .finish()
    }
}

impl TargetBus {
    /// An empty bus that records events.
    #[must_use]
    pub fn new() -> Self {
        Self {
            recording: true,
            ..Self::default()
        }
    }

    /// Put `target` at `addr` (replacing whatever was there).
    pub fn attach(&mut self, addr: Addr, target: impl Target) {
        self.targets.retain(|(a, _)| *a != addr);
        self.targets.push((addr, Box::new(target)));
    }

    /// With `target` at `addr`.
    #[must_use]
    pub fn with(mut self, addr: Addr, target: impl Target) -> Self {
        self.attach(addr, target);
        self
    }

    /// Remove the target at `addr`.
    pub fn detach(&mut self, addr: Addr) {
        self.targets.retain(|(a, _)| *a != addr);
        self.active = None;
    }

    /// The addresses with a target, in attach order.
    #[must_use]
    pub fn addresses(&self) -> Vec<Addr> {
        self.targets.iter().map(|(a, _)| *a).collect()
    }

    /// The target at `addr` as a `T`.
    #[must_use]
    pub fn target<T: Target>(&self, addr: Addr) -> Option<&T> {
        let (_, t) = self.targets.iter().find(|(a, _)| *a == addr)?;
        let any: &dyn Any = t.as_ref();
        any.downcast_ref()
    }

    /// The target at `addr` as a `T`, mutably.
    pub fn target_mut<T: Target>(&mut self, addr: Addr) -> Option<&mut T> {
        let (_, t) = self.targets.iter_mut().find(|(a, _)| *a == addr)?;
        let any: &mut dyn Any = t.as_mut();
        any.downcast_mut()
    }

    /// Every event since the last [`clear_events`](Self::clear_events).
    #[must_use]
    pub fn events(&self) -> &[BusEvent] {
        &self.events
    }

    /// Forget recorded events.
    pub fn clear_events(&mut self) {
        self.events.clear();
    }

    /// Turn event recording on or off (off for benchmarks).
    pub fn set_recording(&mut self, on: bool) {
        self.recording = on;
        if !on {
            self.events.clear();
        }
    }

    fn record(&mut self, e: BusEvent) {
        if self.recording {
            self.events.push(e);
        }
    }

    /// START to `addr`; returns ACK. A repeated START to another target
    /// leaves the previous one without a STOP, as on a real bus.
    pub fn start(&mut self, addr: Addr, read: bool) -> bool {
        self.active = self.targets.iter().position(|(a, _)| *a == addr);
        let ack = match self.active {
            Some(i) => self.targets[i].1.start(read),
            None => false,
        };
        if !ack {
            self.active = None;
        }
        self.record(BusEvent::Start { addr, read, ack });
        ack
    }

    /// The controller writes `byte` to the addressed target; returns ACK
    /// (NAK if nothing is addressed).
    pub fn write(&mut self, byte: u8) -> bool {
        let ack = match self.active {
            Some(i) => self.targets[i].1.write(byte),
            None => false,
        };
        self.record(BusEvent::Write { byte, ack });
        ack
    }

    /// The controller reads a byte (all ones from an idle bus).
    pub fn read(&mut self) -> u8 {
        let b = match self.active {
            Some(i) => self.targets[i].1.read(),
            None => 0xff,
        };
        self.record(BusEvent::Read(b));
        b
    }

    /// STOP: every target sees it (only the addressed one cares).
    pub fn stop(&mut self) {
        if let Some(i) = self.active.take() {
            self.targets[i].1.stop();
        }
        self.record(BusEvent::Stop);
    }

    /// Is the target at `addr` asserting its interrupt?
    #[must_use]
    pub fn irq_asserted(&self, addr: Addr) -> bool {
        self.targets
            .iter()
            .any(|(a, t)| *a == addr && t.irq_asserted())
    }

    /// Is any target asserting its interrupt?
    #[must_use]
    pub fn any_irq(&self) -> bool {
        self.targets.iter().any(|(_, t)| t.irq_asserted())
    }

    /// Tick every target; the earliest next tick any of them wants.
    pub fn tick(&mut self, now: Instant) -> Option<Instant> {
        self.targets
            .iter_mut()
            .filter_map(|(_, t)| t.tick(now))
            .min()
    }

    /// Execute `msgs` as one combined transaction the way an ideal
    /// controller would: START/address per message (none before a
    /// `NOSTART` message), every byte, STOP at the end (and after a
    /// `STOP`-flagged message). A NAK on an address is
    /// [`ErrorKind::NoAck`], on data [`ErrorKind::DataNak`] (unless
    /// `IGNORE_NAK`); a `RECV_LEN` count of 0 or over 32 is
    /// [`ErrorKind::Protocol`]; either ends the transaction with a STOP.
    pub fn execute(&mut self, msgs: &mut [Msg<'_>]) -> Result<(), ErrorKind> {
        let r = self.execute_inner(msgs);
        self.stop();
        r
    }

    fn execute_inner(&mut self, msgs: &mut [Msg<'_>]) -> Result<(), ErrorKind> {
        for (i, m) in msgs.iter_mut().enumerate() {
            let ignore = m.flags.contains(MsgFlags::IGNORE_NAK);
            if i == 0 || !m.flags.contains(MsgFlags::NOSTART) {
                let rd = m.is_read() != m.flags.contains(MsgFlags::REV_DIR_ADDR);
                if !self.start(m.addr, rd) && !ignore {
                    return Err(ErrorKind::NoAck);
                }
            }
            let recv_len = m.flags.contains(MsgFlags::RECV_LEN);
            let pec = usize::from(m.flags.contains(MsgFlags::PEC));
            match &mut m.buf {
                Buf::Write(b) => {
                    for &byte in *b {
                        if !self.write(byte) && !ignore {
                            return Err(ErrorKind::DataNak);
                        }
                    }
                }
                Buf::Read(b) if recv_len => {
                    let n = self.read();
                    if n == 0 || usize::from(n) > I2C_SMBUS_BLOCK_MAX {
                        return Err(ErrorKind::Protocol);
                    }
                    let total = 1 + usize::from(n) + pec;
                    if total > b.len() {
                        return Err(ErrorKind::Overflow);
                    }
                    b[0] = n;
                    for x in &mut b[1..total] {
                        *x = self.read();
                    }
                }
                Buf::Read(b) => {
                    for x in b.iter_mut() {
                        *x = self.read();
                    }
                }
            }
            if m.flags.contains(MsgFlags::STOP) {
                self.stop();
            }
        }
        Ok(())
    }
}

/// Size of an [`Eeprom`].
pub const EEPROM_SIZE: usize = 256;

/// A 256-byte SMBus EEPROM with QEMU `hw/i2c/smbus_eeprom.c` semantics:
/// in a write, the first byte sets the offset and the rest are stored
/// there, the offset advancing (and wrapping) per byte; a read streams
/// from the offset. With `writable` off, data bytes are ACKed and dropped
/// (an SPD with Write Disable).
#[derive(Debug, Clone, PartialEq, Eq)]
pub struct Eeprom {
    /// The contents.
    pub data: [u8; EEPROM_SIZE],
    /// The current offset.
    pub offset: u8,
    /// Are writes stored?
    pub writable: bool,
    first: bool,
    /// Bytes written (including offset bytes), for assertions.
    pub writes: u64,
    /// Bytes read, for assertions.
    pub reads: u64,
}

impl Default for Eeprom {
    fn default() -> Self {
        Self::new([0; EEPROM_SIZE])
    }
}

impl Eeprom {
    /// An EEPROM holding `data`.
    #[must_use]
    pub const fn new(data: [u8; EEPROM_SIZE]) -> Self {
        Self {
            data,
            offset: 0,
            writable: true,
            first: false,
            writes: 0,
            reads: 0,
        }
    }

    /// Filled with `f(offset)`.
    #[must_use]
    pub fn from_fn(f: impl Fn(u8) -> u8) -> Self {
        let mut d = [0; EEPROM_SIZE];
        for (i, b) in d.iter_mut().enumerate() {
            *b = f(i as u8);
        }
        Self::new(d)
    }
}

impl Target for Eeprom {
    fn start(&mut self, read: bool) -> bool {
        self.first = !read;
        true
    }
    fn write(&mut self, byte: u8) -> bool {
        self.writes += 1;
        if self.first {
            self.offset = byte;
            self.first = false;
        } else {
            if self.writable {
                self.data[usize::from(self.offset)] = byte;
            }
            self.offset = self.offset.wrapping_add(1);
        }
        true
    }
    fn read(&mut self) -> u8 {
        self.reads += 1;
        let b = self.data[usize::from(self.offset)];
        self.offset = self.offset.wrapping_add(1);
        b
    }
    fn stop(&mut self) {
        self.first = false;
    }
}

/// The SMBus CRC-8 (x^8 + x^2 + x + 1) of one more byte, computed bit by
/// bit the textbook way (independently of `i2c::smbus::pec`).
#[must_use]
pub fn crc8(mut crc: u8, byte: u8) -> u8 {
    crc ^= byte;
    for _ in 0..8 {
        crc = if crc & 0x80 != 0 {
            (crc << 1) ^ 0x07
        } else {
            crc << 1
        };
    }
    crc
}

/// A target that is always PEC-correct whatever the protocol: it keeps
/// the running CRC-8 of every byte of the transaction (address bytes
/// included) and answers every read with it, so a PEC byte read after any
/// number of data bytes matches. On writes it checks that the last byte
/// before STOP was the PEC of what preceded it ([`CrcEcho::last_write_pec_ok`]).
#[derive(Debug, Clone, Default, PartialEq, Eq)]
pub struct CrcEcho {
    addr: u8,
    crc: u8,
    prev_crc: u8,
    wrote: usize,
    last_write_byte: u8,
    /// Was the last write transaction's final byte its PEC? `None` until
    /// a write transaction with at least two bytes ended.
    pub last_write_pec_ok: Option<bool>,
    /// Bytes written in the last write transaction (PEC included).
    pub last_write_len: usize,
}

impl CrcEcho {
    /// An echo target answering at 7-bit `addr` (the address is part of
    /// the CRC).
    #[must_use]
    pub fn new(addr: u8) -> Self {
        Self {
            addr,
            ..Self::default()
        }
    }
}

impl Target for CrcEcho {
    fn start(&mut self, read: bool) -> bool {
        // The CRC restarts at STOP; a repeated START continues it.
        self.crc = crc8(self.crc, (self.addr << 1) | u8::from(read));
        true
    }
    fn write(&mut self, byte: u8) -> bool {
        self.prev_crc = self.crc;
        self.crc = crc8(self.crc, byte);
        self.wrote += 1;
        self.last_write_byte = byte;
        true
    }
    fn read(&mut self) -> u8 {
        let b = self.crc;
        self.crc = crc8(self.crc, b);
        self.wrote = usize::MAX / 2; // a read happened: not a pure write
        b
    }
    fn stop(&mut self) {
        if self.wrote >= 2 && self.wrote < usize::MAX / 2 {
            self.last_write_pec_ok = Some(self.last_write_byte == self.prev_crc);
            self.last_write_len = self.wrote;
        }
        self.wrote = 0;
        self.crc = 0;
    }
}

/// How a [`SimI2c`] is built.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct ModelConfig {
    /// What the adapter reports (default: plain I2C, 10-bit, the full
    /// SMBus emulation including `RECV_LEN`).
    pub func: Func,
    /// Record bus events ([`TargetBus::events`]); off for benchmarks.
    pub record: bool,
}

impl Default for ModelConfig {
    fn default() -> Self {
        Self {
            func: Func::I2C | Func::TEN_BIT_ADDR | Func::SMBUS_EMUL_ALL,
            record: true,
        }
    }
}

/// A fault [`SimI2c::inject`] arms.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum Fault {
    /// Fail the next `times` transfers with `kind` without touching the
    /// bus (a lost arbitration, a bus that times out), then behave.
    Fail {
        /// The error the adapter reports.
        kind: ErrorKind,
        /// How many transfers fail.
        times: u32,
    },
}

/// An ideal adapter: [`I2c`] executed directly on a [`TargetBus`], with
/// no controller and no time. Targets are ticked to `hal.now()` before
/// each transfer, so time-driven targets (an I2C-HID reset) progress as
/// the driver sleeps.
#[derive(Debug)]
pub struct SimI2c {
    /// The bus.
    pub bus: TargetBus,
    cfg: ModelConfig,
    /// Transfers executed.
    pub transfers: u64,
    failing: Option<(ErrorKind, u32)>,
    presence: Presence,
}

impl Default for SimI2c {
    fn default() -> Self {
        Self::new(TargetBus::new())
    }
}

impl SimI2c {
    /// An adapter over `bus` with the default [`ModelConfig`].
    #[must_use]
    pub fn new(bus: TargetBus) -> Self {
        Self::with_config(bus, ModelConfig::default())
    }

    /// An adapter over `bus` built as `cfg` says.
    #[must_use]
    pub fn with_config(mut bus: TargetBus, cfg: ModelConfig) -> Self {
        bus.set_recording(cfg.record);
        Self {
            bus,
            cfg,
            transfers: 0,
            failing: None,
            presence: Presence::new(0),
        }
    }

    /// How it was built.
    #[must_use]
    pub const fn config(&self) -> &ModelConfig {
        &self.cfg
    }

    /// Arm a fault.
    pub fn inject(&mut self, f: Fault) {
        match f {
            Fault::Fail { kind, times } => self.failing = (times > 0).then_some((kind, times)),
        }
    }

    /// The adapter leaves (surprise removal): every transfer from now on
    /// fails with [`ErrorKind::Gone`].
    pub fn vanish(&mut self) {
        self.presence.vanish();
    }
}

impl Adapter for SimI2c {
    type Error = ErrorKind;
    fn functionality(&self) -> Func {
        self.cfg.func
    }
}

impl I2c for SimI2c {
    fn transfer<H: Sleep + Diag + ?Sized>(
        &mut self,
        hal: &H,
        msgs: &mut [Msg<'_>],
    ) -> impl core::future::Future<Output = Result<(), ErrorKind>> {
        self.bus.tick(hal.now());
        self.transfers += 1;
        let r = if !self.presence.is_present() {
            Err(ErrorKind::Gone)
        } else if let Some((e, n)) = self.failing {
            self.failing = (n > 1).then_some((e, n - 1));
            Err(e)
        } else {
            self.bus.execute(msgs)
        };
        core::future::ready(r)
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn eeprom_offset_then_data_then_stream() {
        let a = Addr::new(0x50);
        let mut bus = TargetBus::new().with(a, Eeprom::from_fn(|i| i));
        bus.execute(&mut [Msg::write(a, &[0x10, 0xaa, 0xbb])])
            .unwrap();
        let mut out = [0u8; 4];
        bus.execute(&mut [Msg::write(a, &[0x0f]), Msg::read(a, &mut out)])
            .unwrap();
        assert_eq!(out, [0x0f, 0xaa, 0xbb, 0x12]);
        assert_eq!(
            bus.execute(&mut [Msg::write(Addr::new(0x51), &[0])]),
            Err(ErrorKind::NoAck)
        );
        assert_eq!(bus.target::<Eeprom>(a).unwrap().data[0x11], 0xbb);
        assert!(bus.target::<Eeprom>(Addr::new(0x51)).is_none());
        assert!(matches!(bus.events().last(), Some(BusEvent::Stop)));
    }

    #[test]
    fn recv_len_reads_the_count() {
        struct Blk;
        impl Target for Blk {
            fn start(&mut self, _: bool) -> bool {
                true
            }
            fn write(&mut self, _: u8) -> bool {
                true
            }
            fn read(&mut self) -> u8 {
                3
            }
            fn stop(&mut self) {}
        }
        let a = Addr::new(0x20);
        let mut bus = TargetBus::new().with(a, Blk);
        let mut b = [0u8; 34];
        bus.execute(&mut [Msg::read(a, &mut b).with_flags(MsgFlags::RECV_LEN)])
            .unwrap();
        assert_eq!(&b[..5], &[3, 3, 3, 3, 0]);
    }

    #[test]
    fn injected_faults_and_vanish() {
        use hw::{NopHal, hal::block_on};
        let hal = NopHal::new();
        let a = Addr::new(0x50);
        let mut i2c = SimI2c::new(TargetBus::new().with(a, Eeprom::default()));
        let mut b = [0u8; 1];
        let run = |i2c: &mut SimI2c, b: &mut [u8]| {
            block_on(i2c.transfer(&hal, &mut [Msg::read(a, b)]), || {})
        };
        i2c.inject(Fault::Fail {
            kind: ErrorKind::ArbitrationLost,
            times: 2,
        });
        assert_eq!(run(&mut i2c, &mut b), Err(ErrorKind::ArbitrationLost));
        assert_eq!(run(&mut i2c, &mut b), Err(ErrorKind::ArbitrationLost));
        assert_eq!(run(&mut i2c, &mut b), Ok(()));
        i2c.vanish();
        assert_eq!(run(&mut i2c, &mut b), Err(ErrorKind::Gone));
        assert_eq!(i2c.transfers, 4);
        assert!(i2c.config().record);
    }
}
