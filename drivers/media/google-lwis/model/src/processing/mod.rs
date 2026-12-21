//! Google ISP processing handshake and DMA model.
//!
//! The event registers use the published hardware bank layouts.
//! Identity, launch and direct pointer registers at the end of each
//! test aperture are synthetic. [Operand] describes exactly the fields
//! to decode in a caller's command fixture. Packet contents are opaque
//! except for those bindings. Output data may be supplied or copied from
//! an input. The model exercises command and image ownership, hardware
//! errors and independent frame, output and reset acknowledgements.

use core::time::Duration;
use google_lwis::{
    Bank, Block, Entry, Guard, Register, Width as Native,
    zuma::{
        Pointer,
        processing::{Binding, MAX, Role, Stage},
    },
};
use hw::{BusAddr, DmaBuffer, Instant, Window, time::us};
use sim::{Ctx, Device, Presence, Width, regfile::DwordRegs};
use std::collections::BTreeMap;
mod dma;
mod engine;
use dma::{Data, Output};
use engine::Phase;

/// Bytes per model register aperture.
pub const SIZE: usize = 0x8_0000;
/// Multiple apertures allow independent FE PDMA and wrapper windows.
pub const WINDOWS: usize = 3;
const SYNTHETIC: usize = SIZE - 0x1000;
const ID: usize = SIZE - 4;
const MAGIC: u32 = 0x4953_5046;
const ARM: usize = SIZE - 8;
const ABORT: usize = SIZE - 12;

fn reg(off: usize) -> Register {
    Register::dword(0, off)
}
/// One identity-guarded device block.
#[must_use]
pub fn block<M>(m: M) -> Block<M> {
    Block::new(
        m,
        SIZE,
        Native::W32,
        Guard::Probe {
            offset: ID,
            mask: u64::from(u32::MAX),
            expected: u64::from(MAGIC),
        },
    )
}
/// Map the three windows separately, with one guard per block.
#[must_use]
pub fn windows<M: Clone + hw::Mmio>(m: &M) -> [Block<Window<M>>; WINDOWS] {
    core::array::from_fn(|i| block(Window::new(m.clone(), i * SIZE)))
}
/// Synthetic direct pointer with two 32-bit halves.
#[must_use]
pub fn pointer(index: u8) -> Pointer {
    let at = SYNTHETIC + usize::from(index) * 8;
    Pointer {
        low: reg(at),
        high: Some(reg(at + 4)),
        shift: 0,
    }
}
/// Synthetic one-shot trigger.
#[must_use]
pub fn launch() -> Entry<'static> {
    Entry::Write(reg(ARM), 1)
}
/// Synthetic abort and reset trigger.
#[must_use]
pub fn abort() -> Entry<'static> {
    Entry::Write(reg(ABORT), 1)
}

/// Descriptor supplied independently of the driver's DMA enrollment.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct Operand {
    /// How the hardware uses the range.
    pub role: Role,
    /// Which register or packet words to read.
    pub binding: Binding,
    /// Exact transfer size.
    pub bytes: usize,
}
impl Operand {
    /// Direct addressing through the model's pointer block.
    #[must_use]
    pub fn direct(index: u8, role: Role, bytes: usize) -> Self {
        Self {
            role,
            binding: Binding::Direct(pointer(index)),
            bytes,
        }
    }
}

/// Timing, independently expected layout and allocation limit.
#[derive(Debug, Clone)]
pub struct ModelConfig {
    /// Hardware context and output routing.
    pub stage: Stage,
    /// Transfer declarations in the test program.
    pub operands: Vec<Operand>,
    /// Time for each command, data or completion step.
    pub delay: Duration,
    /// Total command and data bytes the model accepts per launch.
    pub limit: usize,
}
impl ModelConfig {
    /// A register-only operation with no DMA and a 16 MiB budget.
    #[must_use]
    pub fn new(stage: Stage) -> Self {
        Self {
            stage,
            operands: Vec::new(),
            delay: us(12),
            limit: 16 << 20,
        }
    }
}

/// Persistent faults and externally raised native events.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum Fault {
    /// Latch source bits in one bank.
    Source(usize, u32),
    /// Latch overflow without a matching source.
    Overflow(usize, u32),
    /// Suppress matching future events.
    Suppress(usize, u32),
    /// Discard writes to an absolute model register offset.
    Stuck(usize),
    /// Hold execution before fetching the command packet.
    Stall,
    /// Transfer every byte but omit the final frame indication.
    StallEnd,
    /// Hold the second abort phase.
    StallAbort,
    /// Clear persistent injections for subsequent operations.
    Recover,
}

/// Model diagnostics in addition to the native hardware fault banks.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum Error {
    /// Invalid or unsupported window, stage or operation declaration.
    Config,
    /// Missing or malformed command word.
    Packet,
    /// Unmapped or overlapping DMA interval.
    Address,
    /// Response byte count or transfer role mismatch.
    Payload,
    /// Launch before previous operation retired.
    Busy,
}
type Result<T> = core::result::Result<T, Error>;

#[derive(Debug, Clone, Copy)]
struct Line {
    source: usize,
    mask: usize,
    reset: usize,
    overflow: Option<usize>,
    inverted: bool,
    bits: u32,
}
impl Line {
    fn new(bank: Bank<'_>) -> Result<Self> {
        let regs = bank.registers.ok_or(Error::Config)?;
        let base = usize::from(regs.source.block) * SIZE;
        let at = |offset| {
            if base < WINDOWS * SIZE && offset < SYNTHETIC {
                Ok(base + offset)
            } else {
                Err(Error::Config)
            }
        };
        Ok(Self {
            source: at(regs.source.offset)?,
            mask: at(regs.mask)?,
            reset: at(regs.reset.ok_or(Error::Config)?)?,
            overflow: regs.overflow.map(at).transpose()?,
            inverted: regs.inverted,
            bits: bank.mapping.bits() as u32,
        })
    }
}

/// Sparse register windows, DMA and one free-running processing engine.
pub struct Model {
    cfg: ModelConfig,
    presence: Presence,
    regs: BTreeMap<usize, u32>,
    lines: Vec<Line>,
    data: Data,
    next: Option<(Instant, Phase)>,
    fault: Option<Fault>,
    error: Option<Error>,
    busy: bool,
}
impl Model {
    /// Construct the selected register layout with all sources masked.
    pub fn new(cfg: ModelConfig) -> Result<Self> {
        let mut storage = [Bank::EMPTY; MAX];
        let banks = cfg.stage.banks(&mut storage).map_err(|_| Error::Config)?;
        let lines = banks
            .iter()
            .copied()
            .map(Line::new)
            .collect::<Result<_>>()?;
        let data = Data::new(&cfg)?;
        let mut m = Self {
            cfg,
            presence: Presence::new(WINDOWS * SIZE),
            regs: BTreeMap::new(),
            lines,
            data,
            next: None,
            fault: None,
            error: None,
            busy: false,
        };
        m.reset();
        Ok(m)
    }
    /// Immutable register, operand and timing descriptions.
    #[must_use]
    pub const fn config(&self) -> &ModelConfig {
        &self.cfg
    }
    /// Device removal, including all alternate register windows.
    pub fn vanish(&mut self) {
        self.presence.vanish();
        self.next = None;
    }
    /// External reset, preserving DMA mappings and output fixtures.
    pub fn reset(&mut self) {
        self.regs.clear();
        for i in 0..WINDOWS {
            self.regs.insert(i * SIZE + ID, MAGIC);
        }
        for line in &self.lines {
            if line.inverted {
                self.regs.insert(line.mask, u32::MAX);
            }
        }
        self.next = None;
        self.error = None;
        self.busy = false;
        self.fault = None;
    }
    /// Record a DMA mapping visible to this device.
    pub fn map(&mut self, d: &impl DmaBuffer) {
        self.data.mapped.insert(d.bus_addr(), d.len());
    }
    /// Record a translated buffer's visible span.
    pub fn map_span(&mut self, span: google_lwis::Span) {
        self.data.mapped.insert(span.address(), span.bytes());
    }
    /// Remove a full buffer mapping once queued and in-flight work has retired.
    pub fn unmap(&mut self, d: &impl DmaBuffer) -> bool {
        !self.busy && self.next.is_none() && self.data.mapped.remove(d)
    }
    /// Payload read from an input or packet during the most recent launch.
    #[must_use]
    pub fn input(&self, index: usize) -> Option<&[u8]> {
        self.data.read.get(index)?.as_deref()
    }
    /// Return these synthetic bytes from an output.
    pub fn output(&mut self, index: usize, bytes: &[u8]) -> Result<()> {
        if self
            .cfg
            .operands
            .get(index)
            .is_none_or(|o| o.role != Role::Output || o.bytes != bytes.len())
        {
            return Err(Error::Payload);
        }
        self.data.write[index] = Output::Bytes(bytes.to_vec());
        Ok(())
    }
    /// Copy a declared input to a same-length output using simulated DMA.
    pub fn forward(&mut self, from: usize, to: usize) -> Result<()> {
        let src = self.cfg.operands.get(from).ok_or(Error::Payload)?;
        let dst = self.cfg.operands.get(to).ok_or(Error::Payload)?;
        if src.role != Role::Input || dst.role != Role::Output || src.bytes != dst.bytes {
            return Err(Error::Payload);
        }
        self.data.write[to] = Output::Forward(from);
        Ok(())
    }
    /// Last DMA address decoded for an operand.
    #[must_use]
    pub fn address(&self, index: usize) -> Option<BusAddr> {
        *self.data.addresses.get(index)?
    }
    /// Last transfer fault.
    #[must_use]
    pub const fn error(&self) -> Option<Error> {
        self.error
    }
    /// Direct register observation without side effects.
    #[must_use]
    pub fn word(&self, off: usize) -> u32 {
        self.regs.get(&off).copied().unwrap_or_default()
    }
    fn set(&mut self, at: usize, v: u32) {
        self.regs.insert(at, v);
    }
    fn latch(&mut self, bank: usize, value: u32) {
        let Some(&line) = self.lines.get(bank) else {
            return;
        };
        let suppressed = match self.fault {
            Some(Fault::Suppress(i, m)) if i == bank => m,
            _ => 0,
        };
        let v = value & line.bits & !suppressed;
        let old = self.word(line.source);
        if let Some(over) = line.overflow {
            self.set(over, self.word(over) | (old & v));
        }
        self.set(line.source, old | v);
    }
    /// Raise an event or hold the next operation at a phase boundary.
    pub fn inject(&mut self, fault: Fault) {
        match fault {
            Fault::Source(bank, bits) => self.latch(bank, bits),
            Fault::Overflow(bank, bits) => {
                if let Some(over) = self.lines.get(bank).and_then(|l| l.overflow) {
                    self.set(over, self.word(over) | bits);
                }
            }
            Fault::Recover => self.fault = None,
            _ => self.fault = Some(fault),
        }
    }
}

impl DwordRegs for Model {
    fn read_dword(&mut self, _: &mut Ctx, off: usize) -> u32 {
        self.word(off)
    }
    fn write_dword(&mut self, cx: &mut Ctx, off: usize, v: u32) {
        if self.fault == Some(Fault::Stuck(off)) || off % SIZE == ID {
            return;
        }
        if off == ARM || off == ABORT {
            if v == 1 {
                self.launch(cx, off == ABORT);
            }
            return;
        }
        for l in &self.lines {
            if off == l.reset {
                let src = l.source;
                self.set(src, self.word(src) & !v);
                return;
            }
            if Some(off) == l.overflow {
                self.set(off, self.word(off) & !v);
                return;
            }
            if off == l.source {
                return;
            }
        }
        self.set(off, v);
    }
}
impl Device for Model {
    fn mmio_read(&mut self, cx: &mut Ctx, off: usize, width: Width) -> u64 {
        if let Some(v) = self.presence.guard(off, width) {
            return v;
        }
        sim::catch_up(self, cx);
        self.read_dwords(cx, off, width)
    }
    fn mmio_write(&mut self, cx: &mut Ctx, off: usize, width: Width, v: u64) {
        if self.presence.accepts(off, width) {
            sim::catch_up(self, cx);
            self.write_dwords(cx, off, width, v);
        }
    }
    fn tick(&mut self, cx: &mut Ctx) -> Option<Instant> {
        while let Some((when, phase)) = self.next {
            if when > cx.now() {
                return Some(when);
            }
            self.next = self
                .advance(cx, phase)
                .map(|p| (when.saturating_add(self.cfg.delay), p));
        }
        None
    }
    fn irq_asserted(&self) -> bool {
        self.presence.is_present()
            && self.lines.iter().any(|line| {
                let mut mask = self.word(line.mask);
                if line.inverted {
                    mask = !mask;
                }
                self.word(line.source) & mask & line.bits != 0
            })
    }
}
