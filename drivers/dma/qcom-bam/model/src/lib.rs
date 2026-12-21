//! BAM MMIO, DMA fetch, command execution, producer writeback and IRQs.
//!
//! [`BamModel`] accepts an independent [`Target`] implementation for
//! peripheral integration. [`Peripheral`] records registers and data for
//! standalone testing. Processing occurs on event writes, polling and
//! ticks. Backpressured descriptors remain queued.
#![forbid(unsafe_code)]
mod pipe;
mod target;
use pipe::Channel;
use qcom_bam::{
    Layout,
    regs::{self, v14},
};
use sim::{Ctx, Device, Presence, Width, regfile::DwordRegs};
pub use target::{Fragment, Peripheral, Produced, Target};

/// Simulated BAM feature register contents and EE assignment.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct ModelConfig {
    /// Generation.
    pub layout: Layout,
    /// Revision code.
    pub revision: u8,
    /// Hardware pipe count.
    pub pipes: u8,
    /// Number of usable EEs.
    pub environments: u8,
    /// Simulated local environment.
    pub ee: u8,
    /// Initially enabled by another owner.
    pub enabled: bool,
    /// Hardware command support.
    pub commands: bool,
    /// 36-bit addressing.
    pub extended: bool,
    /// Per-EE pipe grant bitmap.
    pub grants: u32,
}
impl ModelConfig {
    /// Eight pipes with all local grants and addressing extensions.
    #[must_use]
    pub const fn new(layout: Layout, ee: u8) -> Self {
        Self {
            layout,
            revision: 0x19,
            pipes: 8,
            environments: 4,
            ee,
            enabled: false,
            commands: true,
            extended: true,
            grants: 0xff,
        }
    }
}
impl Default for ModelConfig {
    fn default() -> Self {
        Self::new(Layout::V1_7, 0)
    }
}
/// Injected behavior.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Fault {
    /// Discard one write to this register offset.
    Ignore(usize),
    /// Ignore subsequent local enable requests.
    Enable,
    /// Do not acknowledge P_CTRL.EN.
    Start(u8),
    /// Ignore halt and resume requests.
    Halt(u8),
    /// Leave a running pipe active across disable and reset.
    Reset(u8),
    /// Defer pipe execution.
    Stall(u8),
    /// Report this raw completion cursor until reset.
    Cursor(u8, u16),
    /// Report a longer producer completion once.
    Long(u8),
    /// Corrupt one producer writeback address.
    Address(u8),
    /// Raise global status.
    Global(u32),
    /// Raise pipe status.
    Pipe(u8, u32),
}
/// Controller register model and peripheral.
pub struct BamModel<T = Peripheral> {
    /// The connected data and register interface.
    pub target: T,
    cfg: ModelConfig,
    presence: Presence,
    control: u32,
    config: u32,
    threshold: u32,
    mask: u32,
    status: u32,
    enable: u32,
    hold: bool,
    ignored: Option<usize>,
    channels: Vec<Channel>,
    locks: [Option<u8>; 32],
    cursors: [Option<u16>; regs::PIPES],
    /// Descriptor count across resets.
    pub processed: usize,
}
impl<T: Target> BamModel<T> {
    /// Construct the pair's parent device. The local execution environment
    /// sees all pipes but can only drive its assigned resources.
    pub fn new(cfg: ModelConfig, target: T) -> Self {
        assert!(usize::from(cfg.pipes) <= regs::PIPES);
        let end = cfg.layout.channel(cfg.pipes).ctrl.offset;
        Self {
            target,
            cfg,
            presence: Presence::new(end),
            control: u32::from(cfg.enabled) << 1,
            config: u32::from(cfg.commands) << 27,
            threshold: 0,
            mask: 0,
            status: 0,
            enable: 0,
            hold: false,
            ignored: None,
            channels: (0..cfg.pipes).map(|_| Channel::default()).collect(),
            locks: [None; 32],
            cursors: [None; regs::PIPES],
            processed: 0,
        }
    }
    /// Original configuration.
    pub const fn config(&self) -> &ModelConfig {
        &self.cfg
    }
    /// Permanent removal.
    pub fn vanish(&mut self) {
        self.presence.vanish();
    }
    /// Simulate remote handoff or withdrawal.
    pub fn remote_enable(&mut self, active: bool) {
        self.control = (self.control & !2) | (u32::from(active) << 1);
    }
    /// Fault injection.
    pub fn inject(&mut self, fault: Fault) {
        match fault {
            Fault::Enable => self.hold = true,
            Fault::Ignore(off) => self.ignored = Some(off),
            Fault::Start(i) => self.channels[i as usize].blocked_enable = true,
            Fault::Halt(i) => self.channels[i as usize].blocked_halt = true,
            Fault::Reset(i) => self.channels[i as usize].blocked_reset = true,
            Fault::Stall(i) => self.channels[i as usize].stalled = true,
            Fault::Cursor(i, offset) => self.cursors[i as usize] = Some(offset),
            Fault::Long(i) | Fault::Address(i) => self.channels[i as usize].corrupt = Some(fault),
            Fault::Global(bits) => self.status |= bits,
            Fault::Pipe(i, bits) => self.channels[i as usize].status |= bits,
        }
    }
    /// Release artificial holds without clearing pending interrupts.
    pub fn release(&mut self) {
        self.hold = false;
        self.ignored = None;
        for channel in &mut self.channels {
            channel.blocked_enable = false;
            channel.blocked_halt = false;
            channel.blocked_reset = false;
            channel.stalled = false;
        }
    }
    /// Current command lock holder in a group.
    #[must_use]
    pub fn lock_owner(&self, group: u8) -> Option<u8> {
        self.locks[group as usize]
    }
    /// Execute available entries once on each unblocked pipe.
    pub fn service(&mut self, cx: &mut Ctx) {
        if !self.presence.is_present() || self.control & 2 == 0 {
            return;
        }
        for (id, ch) in self.channels.iter_mut().enumerate() {
            let lock = &mut self.locks[ch.unlock_group()];
            let commands = self.cfg.commands && self.config & (1 << 27) != 0;
            self.processed += ch.step(cx, id as u8, &mut self.target, lock, commands);
        }
    }
    fn sources(&self) -> u32 {
        let mut bits = u32::from(self.status & self.enable != 0) << 31;
        for (i, ch) in self.channels.iter().enumerate() {
            if ch.enabled() != 0 {
                bits |= 1 << i;
            }
        }
        bits & self.mask
    }
    fn pipe(&self, off: usize) -> Option<(usize, usize)> {
        let offset = off.checked_sub(self.cfg.layout.channel(0).ctrl.offset)?;
        let index = offset / regs::PIPE_STRIDE;
        (index < self.channels.len()).then_some((index, offset % regs::PIPE_STRIDE))
    }
    fn read_pipe(&self, id: usize, off: usize) -> u32 {
        let q = &self.channels[id];
        match off {
            0 => q.ctrl,
            8 => q.halt | u32::from(q.head == q.tail) << 3,
            0x10 => q.status,
            0x18 => q.enable,
            0x800 => u32::from(self.cursors[id].unwrap_or(q.head)),
            0x818 => u32::from(q.tail),
            0x81c => q.base as u32,
            0x820 => u32::from(q.size),
            0x828 => q.threshold,
            0x914 => (q.base >> 32) as u32,
            _ => 0,
        }
    }
    fn reset_pipe(&mut self, id: usize) {
        let ch = &mut self.channels[id];
        if !ch.blocked_reset {
            if ch.locks {
                self.locks[ch.unlock_group()] = None;
            }
            self.cursors[id] = None;
        }
        ch.reset();
    }
    fn write_pipe(&mut self, cx: &mut Ctx, id: usize, off: usize, v: u32) {
        let q = &mut self.channels[id];
        match off {
            0 if !q.blocked_reset => q.ctrl = if q.blocked_enable { v & !2 } else { v },
            4 if v & 1 != 0 => self.reset_pipe(id),
            8 if !q.blocked_halt => q.halt = v & 1,
            0x14 => q.status &= !v,
            0x18 => q.enable = v,
            0x818 => {
                q.kick(v as u16);
                self.service(cx);
            }
            0x81c => q.base = (q.base & !u64::from(u32::MAX)) | u64::from(v),
            0x820 => q.size = v as u16,
            0x828 => q.threshold = v,
            0x914 if self.cfg.extended => {
                q.base = (q.base & u64::from(u32::MAX)) | (u64::from(v & 15) << 32);
            }
            _ => {}
        }
    }
}
impl<T: Target> DwordRegs for BamModel<T> {
    fn read_dword(&mut self, cx: &mut Ctx, off: usize) -> u32 {
        let env = self.cfg.layout.environment(self.cfg.ee);
        if off == env.sources.offset {
            self.service(cx);
            return self.sources();
        }
        if let Some((id, rel)) = self.pipe(off) {
            return self.read_pipe(id, rel);
        }
        if off == env.mask.offset {
            return self.mask;
        }
        if off == env.attr.offset {
            return self.cfg.grants & 0x7fff_ffff | ((self.control & 2) << 30);
        }
        if off == env.revision.offset {
            return u32::from(self.cfg.revision)
                | (u32::from(self.cfg.environments) << 8)
                | (u32::from(self.cfg.commands) << 23);
        }
        if off == env.count.offset {
            return u32::from(self.cfg.pipes) | (u32::from(self.cfg.extended) << 14);
        }
        match off {
            0 => self.control,
            8 => self.threshold,
            0x14 => self.status,
            0x1c => self.enable,
            0x7c => self.config,
            _ => 0,
        }
    }
    fn write_dword(&mut self, cx: &mut Ctx, off: usize, v: u32) {
        if self.ignored == Some(off) {
            self.ignored = None;
            return;
        }
        if let Some((id, rel)) = self.pipe(off) {
            self.write_pipe(cx, id, rel, v);
            return;
        }
        let env = self.cfg.layout.environment(self.cfg.ee);
        if off == env.mask.offset {
            self.mask = v;
            return;
        }
        if off == v14::CTRL.offset {
            if v & 1 != 0 {
                self.mask = 0;
                self.status = 0;
                self.enable = 0;
                for id in 0..self.channels.len() {
                    self.reset_pipe(id);
                }
            }
            self.control = if self.hold { v & !2 } else { v };
        } else if off == v14::DESC_CNT_TRSHLD.offset {
            self.threshold = v;
        } else if off == v14::IRQ_CLR.offset {
            self.status &= !v;
        } else if off == v14::IRQ_EN.offset {
            self.enable = v;
        } else if off == v14::CNFG_BITS.offset {
            self.config = if self.cfg.commands { v } else { v & !(1 << 27) };
        }
    }
}
impl<T: Target> Device for BamModel<T> {
    fn mmio_read(&mut self, cx: &mut Ctx, off: usize, width: Width) -> u64 {
        if let Some(v) = self.presence.guard(off, width) {
            return v;
        }
        self.read_dwords(cx, off, width)
    }
    fn mmio_write(&mut self, cx: &mut Ctx, off: usize, width: Width, v: u64) {
        if self.presence.accepts(off, width) {
            self.write_dwords(cx, off, width, v);
        }
    }
    fn tick(&mut self, cx: &mut Ctx) -> Option<hw::Instant> {
        self.service(cx);
        None
    }
    fn irq_asserted(&self) -> bool {
        self.presence.is_present() && self.sources() != 0
    }
}
