//! Synthetic LWIS peripheral. Its byte-addressable RAM, FIFO port,
//! in-place DMA transform and five interrupt banks exercise the host
//! interfaces independently of any product's camera configuration.
#![forbid(unsafe_code)]
#![warn(missing_docs)]

pub mod capture;
pub mod platform;
pub mod processing;
use core::time::Duration;
use google_lwis::{Bank, Kind, Mapping, Register, Registers, Route};
use hw::{BusAddr, DmaBuffer, Instant, time::us};
use sim::{Ctx, Device, Presence, Width};

/// Byte-granular apertures. A translated DMA bus enforces page permissions
/// independently of the sparse operand and frame bounds checked here.
#[derive(Default)]
struct Apertures(Vec<(BusAddr, usize)>);
impl Apertures {
    fn insert(&mut self, base: BusAddr, len: usize) {
        if !self.0.contains(&(base, len)) {
            self.0.push((base, len));
        }
    }
    fn remove(&mut self, d: &impl DmaBuffer) -> bool {
        let key = (d.bus_addr(), d.len());
        let Some(index) = self.0.iter().position(|m| *m == key) else {
            return false;
        };
        self.0.swap_remove(index);
        true
    }
    fn contains(&self, address: u64, bytes: u64) -> bool {
        bytes > 0
            && address.checked_add(bytes - 1).is_some()
            && self.0.iter().any(|&(base, size)| {
                address
                    .checked_sub(base.0)
                    .and_then(|n| n.checked_add(bytes))
                    .is_some_and(|end| end <= size as u64)
            })
    }
}

/// Register aperture in bytes.
pub const SIZE: usize = 0x400;
/// Read-only signature.
pub const ID: u32 = 0x5349_574c;
/// Submit one in-place bytewise inversion.
pub const GO: usize = 0xc0;
/// Status is zero while busy, one on completion and two on error.
pub const DONE: usize = 0xc4;
/// Little-endian DMA address, in two dwords.
pub const ADDRESS: usize = 0xc8;
/// Transfer length.
pub const LENGTH: usize = 0xd0;
/// Repeated dword output.
pub const FIFO: usize = 0xe0;
/// General scratch area.
pub const DATA: usize = 0x100;

/// A regular W1C bank, an aggregate, two leaves sharing aggregate bit
/// three, and one external GPIO. The first leaf has a clear alias and
/// overflow latch. The second has read-to-clear and active-low masks.
pub const BANKS: [Bank<'static>; 5] = [
    Bank::regular(
        Registers {
            overflow: Some(0x28),
            ..Registers::w1c(Register::dword(0, 0x20), 0x24)
        },
        Mapping::Linear {
            base: 0,
            bits: 0xff,
            critical: 2,
        },
    ),
    Bank {
        kind: Kind::Aggregate,
        registers: Some(Registers::w1c(Register::dword(0, 0x40), 0x44)),
        mapping: Mapping::linear(32, 0x18),
    },
    Bank {
        kind: Kind::Leaf { parent: 1, bit: 3 },
        registers: Some(Registers {
            source: Register::dword(0, 0x60),
            mask: 0x68,
            reset: Some(0x64),
            overflow: Some(0x6c),
            inverted: false,
        }),
        mapping: Mapping::Sparse(&[
            Route {
                bit: 9,
                code: 70,
                critical: false,
            },
            Route {
                bit: 5,
                code: 95,
                critical: true,
            },
        ]),
    },
    Bank {
        kind: Kind::Leaf { parent: 1, bit: 3 },
        registers: Some(Registers {
            source: Register::dword(0, 0x80),
            mask: 0x84,
            reset: None,
            overflow: None,
            inverted: true,
        }),
        mapping: Mapping::linear(96, 0xf),
    },
    Bank::gpio(Mapping::linear(128, 1)),
];

/// Synthetic timing and reset state.
#[derive(Debug, Clone, Copy)]
pub struct ModelConfig {
    /// Initial ID.
    pub id: u32,
    /// Time from GO to first completion.
    pub delay: Duration,
    /// Initial regular IRQ mask. Use high bits to model other owners.
    pub mask: u32,
}
impl Default for ModelConfig {
    fn default() -> Self {
        Self {
            id: ID,
            delay: us(32),
            mask: 0x4000_0000,
        }
    }
}

/// Persistent behavior or one-shot event.
#[derive(Debug, Clone, Copy)]
pub enum Fault {
    /// Ignore mask writes at a particular offset.
    Stuck(usize),
    /// Ignore GO.
    Stall,
    /// Replace the ID register.
    Identity(u32),
    /// Latch regular sources regardless of the mask.
    Regular(u32),
    /// Latch direct parent sources.
    Parent(u32),
    /// Raise leaf sources and signal the parent for armed leaves.
    Leaves(u32, u32),
    /// Resume accepting writes and restore the initial ID.
    Recover,
}

/// A test peripheral with independent mask, overflow and DMA state.
pub struct LwisModel {
    cfg: ModelConfig,
    presence: Presence,
    regs: [u8; SIZE],
    fifo: Vec<u32>,
    mapped: Option<(u64, u64)>,
    pending: Option<(Instant, u64, u32)>,
    stuck: Option<usize>,
    stall: bool,
}
impl LwisModel {
    /// Create an idle device.
    #[must_use]
    pub fn new(cfg: ModelConfig) -> Self {
        let mut m = Self {
            cfg,
            presence: Presence::new(SIZE),
            regs: [0; SIZE],
            fifo: Vec::new(),
            mapped: None,
            pending: None,
            stuck: None,
            stall: false,
        };
        m.set(0, cfg.id);
        m.set(0x24, cfg.mask);
        m
    }
    /// Effective configuration.
    #[must_use]
    pub const fn config(&self) -> &ModelConfig {
        &self.cfg
    }
    /// Disconnect the device, discarding pending work.
    pub fn vanish(&mut self) {
        self.pending = None;
        self.presence.vanish();
    }
    /// Supply a single mapping allocated on the same simulation bus.
    pub fn map(&mut self, d: &impl DmaBuffer) {
        self.mapped = Some((d.bus_addr().0, d.len() as u64));
    }
    /// FIFO write history.
    #[must_use]
    pub fn fifo(&self) -> &[u32] {
        &self.fifo
    }
    /// Dword inspection without read side effects.
    #[must_use]
    pub fn word(&self, off: usize) -> u32 {
        let mut b = [0; 4];
        b.copy_from_slice(&self.regs[off..off + 4]);
        u32::from_le_bytes(b)
    }
    fn set(&mut self, off: usize, v: u32) {
        self.regs[off..off + 4].copy_from_slice(&v.to_le_bytes());
    }
    fn latch(&mut self, off: usize, overflow: Option<usize>, value: u32) {
        let old = self.word(off);
        self.set(off, old | value);
        if let Some(status) = overflow {
            self.set(status, self.word(status) | (old & value));
        }
    }
    /// Apply a persistent fault or latch input events.
    pub fn inject(&mut self, f: Fault) {
        match f {
            Fault::Stuck(off) => self.stuck = Some(off),
            Fault::Stall => self.stall = true,
            Fault::Identity(v) => self.set(0, v),
            Fault::Regular(v) => self.latch(0x20, Some(0x28), v),
            Fault::Parent(v) => self.latch(0x40, None, v),
            Fault::Leaves(a, b) => {
                self.latch(0x60, Some(0x6c), a);
                self.latch(0x80, None, b);
                if a & self.word(0x68) != 0 || b & !self.word(0x84) != 0 {
                    self.latch(0x40, None, 8);
                }
            }
            Fault::Recover => {
                self.stall = false;
                self.stuck = None;
                self.set(0, self.cfg.id);
            }
        }
    }
    fn submit(&mut self, cx: &mut Ctx) {
        self.set(DONE, 0);
        if self.stall {
            return;
        }
        let address = u64::from(self.word(ADDRESS)) | u64::from(self.word(ADDRESS + 4)) << 32;
        let at = cx.now() + self.cfg.delay;
        self.pending = Some((at, address, self.word(LENGTH)));
        cx.wake_at(at);
    }
    fn complete(&mut self, cx: &mut Ctx, address: u64, len: u32) {
        let valid = len > 0
            && self.mapped.is_some_and(|(base, size)| {
                address
                    .checked_sub(base)
                    .and_then(|offset| offset.checked_add(u64::from(len)))
                    .is_some_and(|end| end <= size)
            });
        let mut transfer = || {
            let addr = BusAddr(address);
            let mut data = vec![0; len as usize];
            cx.try_read(addr, &mut data)?;
            for x in &mut data {
                *x = !*x;
            }
            cx.try_write(addr, &data)
        };
        let result = if valid && transfer().is_ok() { 1 } else { 2 };
        self.set(DONE, result);
        self.inject(Fault::Regular(result));
    }
}
impl Device for LwisModel {
    fn mmio_read(&mut self, cx: &mut Ctx, off: usize, w: Width) -> u64 {
        if let Some(v) = self.presence.guard(off, w) {
            return v;
        }
        sim::catch_up(self, cx);
        let mut bytes = [0; 8];
        bytes[..w.bytes()].copy_from_slice(&self.regs[off..off + w.bytes()]);
        if off == 0x80 && w == Width::W32 {
            self.set(0x80, 0);
        }
        u64::from_le_bytes(bytes)
    }
    fn mmio_write(&mut self, cx: &mut Ctx, off: usize, w: Width, v: u64) {
        if !self.presence.accepts(off, w) || off < 4 {
            return;
        }
        sim::catch_up(self, cx);
        if w == Width::W32 {
            let value = v as u32;
            match off {
                0x20 | 0x28 | 0x40 | 0x6c => self.set(off, self.word(off) & !value),
                0x64 => self.set(0x60, self.word(0x60) & !value),
                0x60 | 0x80 | DONE => {}
                0x24 | 0x44 | 0x68 | 0x84 if self.stuck == Some(off) => {}
                FIFO => self.fifo.push(value),
                GO if value & 1 != 0 => self.submit(cx),
                _ => self.set(off, value),
            }
        } else {
            self.regs[off..off + w.bytes()].copy_from_slice(&v.to_le_bytes()[..w.bytes()]);
        }
    }
    fn tick(&mut self, cx: &mut Ctx) -> Option<Instant> {
        let (at, address, len) = self.pending?;
        if cx.now() < at {
            return Some(at);
        }
        self.pending = None;
        self.complete(cx, address, len);
        None
    }
    fn irq_asserted(&self) -> bool {
        self.presence.is_present()
            && (self.word(0x20) & self.word(0x24) != 0 || self.word(0x40) & self.word(0x44) != 0)
    }
}
