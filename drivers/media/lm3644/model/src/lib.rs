//! LM3644 target. Models standby-only configuration, independently
//! triggered channels, TX fallback, read-to-clear status and timeout.

#![forbid(unsafe_code)]
#![warn(missing_docs)]

use core::time::Duration;
use hw::{Instant, time::ms};
use i2c_model::Target;
use lm3644::{Flags, wire};
use sim::Presence;

/// Initial silicon and HWEN parameters.
#[derive(Debug, Clone, Copy)]
pub struct ModelConfig {
    /// Raw ID, including optional reserved bits.
    pub id: u8,
    /// I²C availability after HWEN.
    pub ready: Duration,
    /// Status at initial probe.
    pub flags: Flags,
}
impl Default for ModelConfig {
    fn default() -> Self {
        Self {
            id: 2,
            ready: Duration::ZERO,
            flags: Flags::NONE,
        }
    }
}

/// LED output mode observed by the target.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum Output {
    /// Neither channel active.
    Off,
    /// Torch current.
    Torch,
    /// Flash current.
    Flash,
    /// A flash is temporarily reduced to torch current.
    Transmit,
}

/// Fault injection and externally observable status.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum Fault {
    /// NACK the next matching write.
    Reject(u8),
    /// Acknowledge but ignore a register write.
    Discard(u8),
    /// NACK the next matching read address phase.
    Read(u8),
    /// Latch hardware flags.
    Latch(Flags),
    /// IVFM limited the flash current.
    Scale(u8),
    /// Suppress the next hardware pulse timeout.
    Stuck,
}

/// Dual-channel I²C target.
pub struct FlashModel {
    cfg: ModelConfig,
    regs: [u8; 14],
    writes: Vec<(u8, u8)>,
    pointer: u8,
    index: bool,
    presence: Presence,
    hwen: bool,
    now: Instant,
    ready: Instant,
    expiry: Option<Instant>,
    output: Output,
    strobe: bool,
    torch: bool,
    tx: bool,
    fault: Option<Fault>,
}

impl FlashModel {
    /// HWEN asserted at time zero.
    #[must_use]
    pub fn new(cfg: ModelConfig) -> Self {
        let mut model = Self {
            cfg,
            regs: [0; 14],
            writes: Vec::new(),
            pointer: 0,
            index: false,
            presence: Presence::new(0),
            hwen: true,
            now: Instant::ZERO,
            ready: Instant::ZERO + cfg.ready,
            expiry: None,
            output: Output::Off,
            strobe: false,
            torch: false,
            tx: false,
            fault: None,
        };
        model.reset();
        model.inject(Fault::Latch(cfg.flags));
        model
    }
    fn reset(&mut self) {
        self.regs = [
            0,
            0x80,
            1,
            0xbf,
            0x3f,
            0xbf,
            0x3f,
            9,
            0x1a,
            8,
            0,
            0,
            self.cfg.id,
            0,
        ];
        self.expiry = None;
        self.output = Output::Off;
    }
    /// Configuration at installation.
    #[must_use]
    pub const fn config(&self) -> &ModelConfig {
        &self.cfg
    }
    /// Externally visible operating state.
    #[must_use]
    pub const fn output(&self) -> Output {
        self.output
    }
    /// Brightness codes for active LEDs, including hardware override
    /// and TX fallback. Disabled outputs return `None`.
    #[must_use]
    pub fn codes(&self) -> [Option<u8>; 2] {
        let mode = match self.output {
            Output::Off => return [None, None],
            Output::Torch | Output::Transmit => 5,
            Output::Flash => 3,
        };
        let first = self.regs[mode];
        let second = if first & 0x80 != 0 {
            first
        } else {
            self.regs[mode + 1]
        };
        [first, second]
            .into_iter()
            .enumerate()
            .fold([None; 2], |mut out, (i, v)| {
                if self.regs[1] & (1 << i) != 0 {
                    out[i] = Some(v & 0x7f);
                }
                out
            })
    }
    /// Inspect the register bank without clearing status.
    #[must_use]
    pub const fn raw(&self) -> &[u8; 14] {
        &self.regs
    }
    /// Accepted register writes, in order.
    #[must_use]
    pub fn writes(&self) -> &[(u8, u8)] {
        &self.writes
    }
    /// Set a fault or control event.
    pub fn inject(&mut self, f: Fault) {
        match f {
            Fault::Latch(bits) => {
                self.latch(bits);
                // Current limit, TX and IVFM indications alone do not
                // stop the output. Electrical faults force standby.
                if bits.0 & 0x1b76 != 0 {
                    self.shutdown();
                }
            }
            Fault::Scale(v) => {
                self.regs[13] = v & 0x7f;
                self.latch(Flags::IVFM);
            }
            _ => self.fault = Some(f),
        }
    }
    /// Ignore future bus operations.
    pub fn vanish(&mut self) {
        self.presence.vanish();
    }
    /// Change HWEN, restoring reset values when disabled.
    pub fn power(&mut self, on: bool, now: Instant) {
        if !on {
            self.reset();
        } else if !self.hwen {
            self.ready = now + self.cfg.ready;
        }
        self.hwen = on;
        self.now = now;
    }
    /// Drive STROBE at the specified simulated time.
    pub fn strobe(&mut self, high: bool, now: Instant) {
        self.advance(now);
        let en = self.regs[1];
        if self.hwen && en & 0x2c == 0x20 && en & 3 != 0 {
            if high && !self.strobe && self.output == Output::Off {
                self.flash();
            }
            if !high && en & 0x40 == 0 {
                self.shutdown();
            }
        }
        self.strobe = high;
    }
    /// Drive the physical TORCH input. The NTC function ignores it.
    pub fn torch(&mut self, high: bool) {
        let inv = self.regs[9] & 0x40 != 0;
        let en = self.regs[1];
        if self.hwen && self.regs[9] & 1 == 0 && en & 0x1c == 0x10 && en & 3 != 0 {
            if (high ^ inv) && !(self.torch ^ inv) {
                self.output = Output::Torch;
            }
            if !(high ^ inv) {
                self.output = Output::Off;
            }
        }
        self.torch = high;
    }
    /// Assert or release RF synchronization.
    pub fn transmit(&mut self, high: bool) {
        self.tx = high;
        if self.regs[1] & 0x80 != 0 && matches!(self.output, Output::Flash | Output::Transmit) {
            self.output = if high {
                self.latch(Flags::TX);
                Output::Transmit
            } else {
                Output::Flash
            };
        }
    }

    fn latch(&mut self, bits: Flags) {
        let [lo, hi] = bits.0.to_le_bytes();
        self.regs[10] |= lo;
        self.regs[11] |= hi & 0x1f;
    }
    fn consume(&mut self, f: Fault) -> bool {
        if self.fault == Some(f) {
            self.fault = None;
            true
        } else {
            false
        }
    }
    fn shutdown(&mut self) {
        self.expiry = None;
        self.output = Output::Off;
        self.regs[1] &= !0x0c;
    }
    fn flash(&mut self) {
        let code = u64::from(self.regs[8] & 0x0f);
        let base = if code <= 9 {
            10 + code * 10
        } else {
            150 + (code - 10) * 50
        };
        let scale = if self.regs[12] & 0x3f == 4 { 4 } else { 1 };
        self.output = Output::Flash;
        self.transmit(self.tx);
        self.expiry = if self.consume(Fault::Stuck) {
            None
        } else {
            Some(self.now + ms(base * scale))
        };
    }
    fn advance(&mut self, now: Instant) {
        self.now = now;
        if self.expiry.is_some_and(|t| t <= now) {
            self.shutdown();
            self.latch(Flags::TIMEOUT);
        }
    }
    fn program(&mut self, reg: u8, v: u8) -> bool {
        if !(1..=9).contains(&reg) || self.consume(Fault::Reject(reg)) {
            return false;
        }
        if self.consume(Fault::Discard(reg)) {
            return true;
        }
        if reg == wire::BOOST && v & 0x80 != 0 {
            self.reset();
            return true;
        }
        if reg != wire::ENABLE && self.regs[1] & 0x3f != 0 {
            return false;
        }
        self.regs[usize::from(reg)] = v;
        if reg == wire::ENABLE {
            self.expiry = None;
            self.output = Output::Off;
            if v & 3 != 0 {
                match v & 0x0c {
                    8 => self.output = Output::Torch,
                    12 => self.flash(),
                    _ => {}
                }
            }
        }
        true
    }
}

impl Target for FlashModel {
    fn start(&mut self, read: bool) -> bool {
        if !(self.hwen && self.presence.is_present() && self.now >= self.ready) {
            return false;
        }
        self.index = !read;
        !read || !self.consume(Fault::Read(self.pointer))
    }
    fn write(&mut self, byte: u8) -> bool {
        if self.index {
            self.pointer = byte;
            self.index = false;
            true
        } else if self.program(self.pointer, byte) {
            self.writes.push((self.pointer, byte));
            self.pointer = self.pointer.wrapping_add(1);
            true
        } else {
            false
        }
    }
    fn read(&mut self) -> u8 {
        let r = usize::from(self.pointer);
        let value = self.regs.get(r).copied().unwrap_or(0xff);
        if r == 10 || r == 11 {
            self.regs[r] = 0;
        }
        self.pointer = self.pointer.wrapping_add(1);
        value
    }
    fn stop(&mut self) {
        self.index = false;
    }
    fn tick(&mut self, now: Instant) -> Option<Instant> {
        self.advance(now);
        self.expiry
    }
}
