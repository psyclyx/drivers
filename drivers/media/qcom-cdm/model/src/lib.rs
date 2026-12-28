//! CDM 2.1 and 2.2 register, DMA, arbitration and event model. Lists execute
//! from the bus once their FIFO wins arbitration.
#![forbid(unsafe_code)]
#![warn(missing_docs)]
#![allow(clippy::std_instead_of_core, clippy::alloc_instead_of_core)]
mod execute;
use core::time::Duration;
use execute::Job;
pub use execute::{Table, Write};
use hw::{DmaBuffer, Instant, Reg, time::us};
use qcom_cdm::{Fifo, regs as r};
use sim::{Ctx, Device, Presence, Width, regfile::DwordRegs};
use std::collections::{BTreeMap, VecDeque};

/// CDM aperture.
pub const SIZE: usize = 0x400;
/// Independent hardware timing and version.
#[derive(Debug, Clone, Copy)]
pub struct ModelConfig {
    /// Revision.
    pub version: u32,
    /// Delay to reset-done.
    pub reset: Duration,
    /// Minimum delay per list or event retry.
    pub dispatch: Duration,
}
impl Default for ModelConfig {
    fn default() -> Self {
        Self {
            version: r::V21,
            reset: us(150),
            dispatch: us(20),
        }
    }
}
/// Fault injection.
#[derive(Debug, Clone, Copy)]
pub enum Fault {
    /// Never acknowledge reset.
    StuckReset,
    /// Stall execution while accepting new lists.
    Stall,
    /// Ignore core configuration.
    Discard,
    /// Never acknowledge a pause (2.2).
    Unpaused,
    /// Fail writes to this camera-relative byte address.
    Ahb(u32),
    /// Raise a raw status interrupt.
    Status(Fifo, u32),
    /// Raise an inline interrupt with this tag.
    Tag(Fifo, u8),
    /// Clear persistent fault injection.
    Recover,
}
/// Four dispatcher FIFOs and simulated camera register targets.
pub struct CdmModel {
    cfg: ModelConfig,
    presence: Presence,
    regs: Vec<u32>,
    mapped: Vec<(u64, usize)>,
    queues: [VecDeque<Job>; 4],
    bases: [u32; 4],
    targets: BTreeMap<u32, u32>,
    writes: Vec<Write>,
    tables: Vec<Table>,
    events: u8,
    composite: u64,
    selected: usize,
    reset: Option<Instant>,
    next: Option<Instant>,
    resets: usize,
    halted: bool,
    stall: bool,
    stuck: bool,
    unpaused: bool,
    pauses: usize,
    discard: bool,
    ahb: Option<u32>,
}
impl CdmModel {
    /// Empty context banks and no mapped input regions.
    #[must_use]
    pub fn new(cfg: ModelConfig) -> Self {
        let mut regs = vec![0; SIZE / 4];
        regs[r::HW_VERSION.offset / 4] = cfg.version;
        Self {
            cfg,
            presence: Presence::new(SIZE),
            regs,
            mapped: Vec::new(),
            queues: core::array::from_fn(|_| VecDeque::new()),
            bases: [0; 4],
            targets: BTreeMap::new(),
            writes: Vec::new(),
            tables: Vec::new(),
            events: 0,
            composite: 0,
            selected: 0,
            reset: None,
            next: None,
            resets: 0,
            halted: false,
            stall: false,
            stuck: false,
            unpaused: false,
            pauses: 0,
            discard: false,
            ahb: None,
        }
    }
    /// Hardware parameters.
    #[must_use]
    pub const fn config(&self) -> &ModelConfig {
        &self.cfg
    }
    /// Map a buffer allocated by the same [`sim::Sim`] on the model bus.
    /// Each arena and indirect or DMI source needs a mapping.
    pub fn map<D: DmaBuffer>(&mut self, d: &D) {
        self.mapped.push((d.bus_addr().0, d.len()));
    }
    /// Forget all bus mappings.
    pub fn unmap_all(&mut self) {
        self.mapped.clear();
    }
    /// Remove the dispatcher.
    pub fn vanish(&mut self) {
        self.presence.vanish();
    }
    /// Set a fault or synthesize a device interrupt.
    pub fn inject(&mut self, f: Fault) {
        match f {
            Fault::StuckReset => self.stuck = true,
            Fault::Stall => self.stall = true,
            Fault::Discard => self.discard = true,
            Fault::Unpaused => self.unpaused = true,
            Fault::Ahb(addr) => self.ahb = Some(addr),
            Fault::Status(f, bits) => self.raise(f, bits),
            Fault::Tag(f, tag) => self.inline(f, tag),
            Fault::Recover => {
                self.stuck = false;
                self.unpaused = false;
                self.stall = false;
                self.discard = false;
                self.ahb = None;
            }
        }
    }
    /// External event bits for WAIT_EVENT.
    pub fn signal(&mut self, bits: u8) {
        self.events |= bits;
    }
    /// Composite event bits, for example a camera register update or idle.
    pub fn composite(&mut self, bits: u64) {
        self.composite |= bits;
    }
    /// Inspect a target register by camera-relative byte address.
    #[must_use]
    pub fn target(&self, addr: u32) -> Option<u32> {
        self.targets.get(&addr).copied()
    }
    /// Take completed bus writes in execution order.
    pub fn take_writes(&mut self) -> Vec<Write> {
        core::mem::take(&mut self.writes)
    }
    /// Take DMI table uploads in execution order.
    pub fn take_tables(&mut self) -> Vec<Table> {
        core::mem::take(&mut self.tables)
    }
    /// Completed resets.
    #[must_use]
    pub const fn resets(&self) -> usize {
        self.resets
    }
    /// Reads that found a 2.2 core paused.
    #[must_use]
    pub const fn pauses(&self) -> usize {
        self.pauses
    }
    /// Number of pending jobs including a blocked list.
    #[must_use]
    pub fn pending(&self, f: Fifo) -> usize {
        self.queues[f as usize].len()
    }
    /// Inspect any stored register.
    #[must_use]
    pub fn word(&self, reg: Reg<u32>) -> u32 {
        self.regs[reg.offset / 4]
    }
    fn set(&mut self, reg: Reg<u32>, value: u32) {
        self.regs[reg.offset / 4] = value;
    }
    fn raise(&mut self, f: Fifo, bits: u32) {
        let status = f.reg(r::IRQ_STATUS);
        self.set(status, self.word(status) | bits);
    }
    fn inline(&mut self, f: Fifo, tag: u8) {
        let shift = 8 * (f as u8);
        self.set(
            r::USR_DATA,
            (self.word(r::USR_DATA) & !(255 << shift)) | (u32::from(tag) << shift),
        );
        self.raise(f, 2);
    }
    fn summary(&self) -> u32 {
        let mut bits = 0;
        for f in Fifo::ALL {
            if self.word(f.reg(r::IRQ_MASK)) & self.word(f.reg(r::IRQ_STATUS)) != 0 {
                bits |= 1 << (f as u8);
            }
        }
        bits
    }
    fn finish_reset(&mut self) {
        self.reset = None;
        self.next = None;
        self.resets += 1;
        self.selected = 0;
        self.halted = false;
        self.bases = [0; 4];
        self.events = 0;
        self.composite = 0;
        let cmd = self.word(r::RST_CMD);
        self.set(r::USR_DATA, 0);
        self.set(r::WAIT_STATUS, 0);
        self.set(r::CORE_CFG, 0);
        self.set(r::CORE_EN, 1);
        self.set(r::RST_CMD, 0);
        for f in Fifo::ALL {
            if cmd & (8 << (f as u8)) != 0 {
                self.queues[f as usize].clear();
            }
            self.set(f.reg(r::IRQ_STATUS), 1);
            self.set(f.reg(r::BL_FIFO_CFG), 0);
        }
    }
    fn schedule(&mut self, cx: &mut Ctx) {
        if self.next.is_none()
            && self.reset.is_none()
            && !self.halted
            && self.word(r::CORE_EN) & 3 == 1
            && self.queues.iter().any(|q| !q.is_empty())
        {
            let at = cx.now() + self.cfg.dispatch.max(us(1));
            self.next = Some(at);
            cx.wake_at(at);
        }
    }
    fn commit(&mut self, cx: &mut Ctx, f: Fifo) {
        let depth = (self.word(f.reg(r::BL_FIFO_CFG)) >> 16) as usize;
        if self.pending(f) >= depth {
            self.raise(f, 1 << 17);
            self.halted = true;
            return;
        }
        let job = Job::new(
            self.word(f.reg(r::BL_FIFO_BASE)),
            self.word(f.reg(r::BL_FIFO_LEN)),
        );
        self.queues[f as usize].push_back(job);
        self.schedule(cx);
    }
}
impl DwordRegs for CdmModel {
    fn read_dword(&mut self, _: &mut Ctx, off: usize) -> u32 {
        if off == r::IRQ_CONTEXT_STATUS.offset {
            return self.summary();
        }
        if off == r::CORE_STATUS.offset {
            let paused = r::reports_pause(self.cfg.version)
                && self.word(r::CORE_EN) & 2 != 0
                && !self.unpaused;
            self.pauses += usize::from(paused);
            return u32::from(paused) << 1;
        }
        for i in 0..2 {
            if off == r::PENDING_REQ.at(i, 4).offset {
                return self.queues[2 * i].len() as u32
                    | ((self.queues[2 * i + 1].len() as u32) << 16);
            }
            if off == r::COMP_WAIT_STATUS.at(i, 4).offset {
                return (self.composite >> (32 * i)) as u32;
            }
        }
        self.regs[off / 4]
    }
    fn write_dword(&mut self, cx: &mut Ctx, off: usize, v: u32) {
        if off == r::HW_VERSION.offset || (self.discard && off == r::CORE_CFG.offset) {
            return;
        }
        if off == r::IRQ_CLEAR_CMD.offset && v & 1 != 0 {
            for f in Fifo::ALL {
                let clear = core::mem::take(&mut self.regs[f.reg(r::IRQ_CLEAR).offset / 4]);
                self.regs[f.reg(r::IRQ_STATUS).offset / 4] &= !clear;
            }
            return;
        }
        for f in Fifo::ALL {
            if off == f.reg(r::BL_FIFO_STORE).offset && v & 1 != 0 {
                self.commit(cx, f);
                return;
            }
        }
        self.regs[off / 4] = v;
        if off == r::RST_CMD.offset && v & 1 != 0 {
            self.reset = None;
            self.next = None;
            if !self.stuck {
                let at = cx.now() + self.cfg.reset;
                self.reset = Some(at);
                cx.wake_at(at);
            }
        }
        if off == r::CORE_EN.offset {
            self.schedule(cx);
        }
    }
}
impl Device for CdmModel {
    fn mmio_read(&mut self, cx: &mut Ctx, off: usize, w: Width) -> u64 {
        if let Some(value) = self.presence.guard(off, w) {
            return value;
        }
        self.read_dwords(cx, off, w)
    }
    fn mmio_write(&mut self, cx: &mut Ctx, off: usize, w: Width, v: u64) {
        if self.presence.accepts(off, w) {
            self.write_dwords(cx, off, w, v);
        }
    }
    fn tick(&mut self, cx: &mut Ctx) -> Option<Instant> {
        if !self.presence.is_present() {
            return None;
        }
        if let Some(at) = self.reset {
            if at > cx.now() {
                return Some(at);
            }
            self.finish_reset();
        }
        let at = self.next?;
        if at > cx.now() {
            return Some(at);
        }
        self.next = None;
        if self.word(r::CORE_EN) & 3 == 1 && !self.halted && !self.stall {
            self.dispatch(cx);
        }
        self.schedule(cx);
        self.next
    }
    fn irq_asserted(&self) -> bool {
        self.presence.is_present() && self.summary() != 0
    }
}
