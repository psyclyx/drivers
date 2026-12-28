//! GSI AP simulator with deferred commands, wired interrupts, DMA
//! submission and event moderation. Device-side descriptors are read from
//! the simulated bus, independently of the host driver's queue metadata.
#![forbid(unsafe_code)]
#![warn(missing_docs)]
use core::time::Duration;
use hw::{
    Reg,
    time::{Instant, us},
};
use qcom_gsi::regs::{
    self, BYTES, CH_C_CNTXT_0, CH_C_CNTXT_6, CH_CMD, CH_DOORBELL_0, CNTXT_GLOB_IRQ_CLR,
    CNTXT_GLOB_IRQ_EN, CNTXT_GLOB_IRQ_STTS, CNTXT_GSI_IRQ_CLR, CNTXT_GSI_IRQ_EN,
    CNTXT_GSI_IRQ_STTS, CNTXT_SCRATCH_0, CNTXT_SRC_CH_IRQ, CNTXT_SRC_CH_IRQ_CLR,
    CNTXT_SRC_CH_IRQ_MSK, CNTXT_SRC_EV_CH_IRQ, CNTXT_SRC_EV_CH_IRQ_CLR, CNTXT_SRC_EV_CH_IRQ_MSK,
    CNTXT_SRC_IEOB_IRQ, CNTXT_SRC_IEOB_IRQ_CLR, CNTXT_SRC_IEOB_IRQ_MSK, CNTXT_TYPE_IRQ,
    CNTXT_TYPE_IRQ_MSK, ERROR_LOG, ERROR_LOG_CLR, EV_CH_CMD, EV_CH_DOORBELL_0, EV_CH_E_CNTXT_0,
    EV_CH_E_CNTXT_6, GENERIC_CMD, GSI_CFG, GSI_MCS_CFG, GSI_STATUS, GSI_SW_VERSION, HW_PARAM_2,
};
use sim::{Ctx, Device, Presence, Width, catch_up, regfile::DwordRegs};
use std::collections::{HashMap, VecDeque};
mod dma;
mod v5;
pub use dma::{Descriptor, Event, Receive, Transmission};
/// Execution environment capabilities.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct ModelConfig {
    /// Transfer channels.
    pub channels: u8,
    /// Event rings.
    pub events: u8,
    /// Firmware has already been released.
    pub enabled: bool,
    /// Command completion delay.
    pub latency: Duration,
}

impl Default for ModelConfig {
    fn default() -> Self {
        Self {
            channels: 16,
            events: 16,
            enabled: true,
            latency: us(10),
        }
    }
}
#[derive(Clone, Copy, Debug, Default)]
struct Timer {
    count: u8,
    expires: Option<Instant>,
}
#[derive(Clone, Copy, Debug)]
struct Command {
    reg: Reg<u32>,
    word: u32,
    due: Instant,
}
/// Device-level conditions delivered independently of the command owner.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Fault {
    /// Delay all pending commands until cleared.
    Stall(bool),
    /// Report stop in progress on this many channel stop commands.
    StopBusy(u8),
    /// Report resource exhaustion on the next allocation.
    Exhausted,
    /// Override one returned ring, channel or local flow-control state.
    State(u8),
    /// Queue a generic command result and returned value.
    Reply(u8, u8),
    /// Hold new DMA events for explicit release.
    Defer(bool),
    /// Raise a firmware error with an encoded error log.
    Global(u32),
}

/// AP device, including host-facing fault injection.
pub struct Model {
    cfg: ModelConfig,
    presence: Presence,
    /// Raw stores by address in the 5.x layout, None for 2.11.
    wide: Option<HashMap<usize, u32>>,
    words: Vec<u32>,
    timer: [Timer; 32],
    flow: [u8; 32],
    pending: Option<Command>,
    /// Command completion delay.
    pub latency: Duration,
    /// Hold commands until cleared.
    pub stalled: bool,
    /// Signal stop-in-progress for this many stop commands.
    pub stop_busy: u8,
    /// Raise the firmware resource exhaustion error on the next allocation.
    pub exhausted: bool,
    /// Override the next channel or event command state.
    pub next_state: Option<u8>,
    /// Scripted generic replies, as (result, value).
    pub replies: VecDeque<(u8, u8)>,
    /// Posted command register and word.
    pub commands: Vec<(Reg<u32>, u32)>,
    /// Captured outbound transfers, including command addresses and opcodes.
    pub tx: VecDeque<Transmission>,
    /// Buffers available to receive DMA from IPA.
    pub rx: VecDeque<Receive>,
    /// Hold newly created completions for manual delivery or fault injection.
    pub defer: bool,
    /// Held event records, ready to modify and post.
    pub deferred: VecDeque<Event>,
}
impl Default for Model {
    fn default() -> Self {
        Self::new(ModelConfig::default())
    }
}
impl Model {
    /// Initialize the advertised hardware limits and initial firmware state.
    #[must_use]
    pub fn new(cfg: ModelConfig) -> Self {
        assert!(cfg.events < 32 && cfg.channels < 32);
        let mut m = Self {
            cfg,
            presence: Presence::new(BYTES),
            wide: None,
            words: vec![0; BYTES / 4],
            timer: [Timer::default(); 32],
            flow: [0; 32],
            pending: None,
            latency: cfg.latency,
            stalled: false,
            stop_busy: 0,
            exhausted: false,
            next_state: None,
            replies: VecDeque::new(),
            commands: Vec::new(),
            tx: VecDeque::new(),
            rx: VecDeque::new(),
            defer: false,
            deferred: VecDeque::new(),
        };
        m.set(
            HW_PARAM_2,
            3 | (u32::from(cfg.channels) << 3) | (u32::from(cfg.events) << 8),
        );
        m.set(GSI_STATUS, u32::from(cfg.enabled));
        m.set(GSI_SW_VERSION, 0x200b_0001);
        m
    }
    /// The same engine behind the GSI 5.x register layout. [`Self::get`],
    /// [`Self::set`] and `commands` keep using 2.11 names and fields.
    #[must_use]
    pub fn v5(cfg: ModelConfig) -> Self {
        let mut m = Self::new(cfg);
        m.presence = Presence::new(regs::v5::BYTES);
        m.wide = Some(HashMap::new());
        m
    }
    /// Initial firmware state, limits and command latency.
    pub const fn config(&self) -> ModelConfig {
        self.cfg
    }
    /// Apply an error or flow-control condition to the running device.
    pub fn inject(&mut self, fault: Fault) {
        match fault {
            Fault::Stall(v) => self.stalled = v,
            Fault::StopBusy(n) => self.stop_busy = n,
            Fault::Exhausted => self.exhausted = true,
            Fault::State(v) => self.next_state = Some(v),
            Fault::Reply(result, value) => self.replies.push_back((result, value)),
            Fault::Defer(v) => self.defer = v,
            Fault::Global(word) => self.fault(word),
        }
    }
    /// Inspect raw register contents without touching the command engine.
    #[must_use]
    pub fn get(&self, reg: Reg<u32>) -> u32 {
        self.words[reg.offset / 4]
    }
    /// Override a register, bypassing access semantics.
    pub fn set(&mut self, reg: Reg<u32>, word: u32) {
        self.words[reg.offset / 4] = word;
    }
    fn raise(&mut self, r: Reg<u32>, mask: u32) {
        self.set(r, self.get(r) | mask);
    }
    fn pair(&self, r: Reg<u32>) -> u64 {
        u64::from(self.get(r)) | (u64::from(self.get(r.at(1, 4))) << 32)
    }
    fn set_pair(&mut self, r: Reg<u32>, n: u64) {
        self.set(r, n as u32);
        self.set(r.at(1, 4), (n >> 32) as u32);
    }
    /// Generate a firmware error with an encoded error log.
    pub fn fault(&mut self, word: u32) {
        self.set(ERROR_LOG, word);
        self.raise(CNTXT_GLOB_IRQ_STTS, 1);
    }
    /// Inject surprise removal.
    pub fn vanish(&mut self) {
        self.presence.vanish();
    }
    fn classes(&self) -> u32 {
        let mut bits = 0;
        for (status, enable, class) in [
            (CNTXT_SRC_CH_IRQ, CNTXT_SRC_CH_IRQ_MSK, 1),
            (CNTXT_SRC_EV_CH_IRQ, CNTXT_SRC_EV_CH_IRQ_MSK, 2),
            (CNTXT_GLOB_IRQ_STTS, CNTXT_GLOB_IRQ_EN, 4),
            (CNTXT_SRC_IEOB_IRQ, CNTXT_SRC_IEOB_IRQ_MSK, 8),
            (CNTXT_GSI_IRQ_STTS, CNTXT_GSI_IRQ_EN, 64),
        ] {
            if self.get(status) & self.get(enable) != 0 {
                bits |= class;
            }
        }
        bits & self.get(CNTXT_TYPE_IRQ_MSK)
    }
    fn issue(&mut self, cx: &mut Ctx, reg: Reg<u32>, word: u32) {
        if self.pending.is_some() {
            self.raise(CNTXT_GSI_IRQ_STTS, 4);
            return;
        }
        self.commands.push((reg, word));
        let due = cx.now().saturating_add(self.latency);
        self.pending = Some(Command { reg, word, due });
        cx.wake_at(due);
    }
    fn apply_flow(&mut self, word: u32) -> u8 {
        let op = word & 31;
        let ee = (word >> 10) & 15;
        if ee != 0 || !matches!(op, 3 | 4) {
            return 1;
        }
        let id = ((word >> 5) & 31) as usize;
        let ctx = CH_C_CNTXT_0.at(id, 128);
        let value = self.get(ctx);
        if !matches!((value >> 20) & 15, 2 | 5) {
            return 2;
        }
        let bit = 1 << ((word >> 24) & 1);
        if op == 3 {
            self.flow[id] |= bit;
        } else {
            self.flow[id] &= !bit;
        }
        let state = self
            .next_state
            .take()
            .unwrap_or(if self.flow[id] == 0 { 2 } else { 5 });
        self.set(ctx, (value & !0xf0_0000) | (u32::from(state & 15) << 20));
        1
    }
    fn complete(&mut self, cmd: Command) {
        if cmd.reg == GENERIC_CMD {
            let (mut code, value) = self
                .replies
                .pop_front()
                .unwrap_or((1, (cmd.word >> 24) as u8));
            if code == 1 {
                code = self.apply_flow(cmd.word);
            }
            let next = self.get(CNTXT_SCRATCH_0) & !0x1ce0
                | u32::from(code & 7) << 5
                | u32::from(value & 7) << 10;
            self.set(CNTXT_SCRATCH_0, next);
            self.raise(CNTXT_GLOB_IRQ_STTS, 2);
            return;
        }
        let channel = cmd.reg == CH_CMD;
        let id = cmd.word as u8;
        assert!(id < 32);
        let (reg, status) = if channel {
            (CH_C_CNTXT_0, CNTXT_SRC_CH_IRQ)
        } else {
            (EV_CH_E_CNTXT_0, CNTXT_SRC_EV_CH_IRQ)
        };
        let ctx = reg.at(id as usize, 128);
        let op = cmd.word >> 24;
        let old = (self.get(ctx) >> 20) & 15;
        if self.exhausted && op == 0 {
            self.exhausted = false;
            self.fault(((if channel { 2 } else { 3 }) << 24) | u32::from(id) << 19 | 3 << 12);
            return;
        }
        let mut state = match (op, old) {
            (0, 0) => 1,
            (1, 1 | 3) if channel => 2,
            (2 | 11, 2 | 4 | 5) if channel => {
                if self.stop_busy == 0 {
                    3
                } else {
                    self.stop_busy -= 1;
                    4
                }
            }
            (9, 1 | 3 | 15) => {
                if channel {
                    self.rx.retain(|r| r.channel != id);
                    self.deferred.retain(|e| e.channel != id);
                } else {
                    self.timer[id as usize] = Timer::default();
                }
                1
            }
            (10, 1) => 0,
            _ => 15,
        };
        if let Some(override_state) = self.next_state.take() {
            state = u32::from(override_state & 15);
        }
        if channel && state != 5 {
            self.flow[id as usize] = 0;
        }
        if op == 10 && state == 0 {
            for i in 0..32 {
                self.set(ctx.at(i, 4), 0);
            }
        }
        self.set(ctx, (self.get(ctx) & !0xf0_0000) | (state << 20));
        self.raise(status, 1 << id);
    }
    fn write(&mut self, cx: &mut Ctx, reg: Reg<u32>, value: u32) {
        for (clear, status) in [
            (CNTXT_SRC_CH_IRQ_CLR, CNTXT_SRC_CH_IRQ),
            (CNTXT_SRC_EV_CH_IRQ_CLR, CNTXT_SRC_EV_CH_IRQ),
            (CNTXT_SRC_IEOB_IRQ_CLR, CNTXT_SRC_IEOB_IRQ),
            (CNTXT_GLOB_IRQ_CLR, CNTXT_GLOB_IRQ_STTS),
            (CNTXT_GSI_IRQ_CLR, CNTXT_GSI_IRQ_STTS),
            (ERROR_LOG_CLR, ERROR_LOG),
        ] {
            if reg == clear {
                self.set(status, self.get(status) & !value);
                return;
            }
        }
        if [CH_CMD, EV_CH_CMD, GENERIC_CMD].contains(&reg) {
            self.issue(cx, reg, value);
            return;
        }
        if reg == GSI_CFG && value & 1 != 0 && self.get(GSI_MCS_CFG) & 1 != 0 {
            self.set(GSI_STATUS, 1);
        }
        for first in [CH_C_CNTXT_0, EV_CH_E_CNTXT_0] {
            if let Some(offset) = reg.offset.checked_sub(first.offset).filter(|v| *v < 4096) {
                let id = offset / 128;
                if offset % 128 == 0 {
                    self.set(
                        reg,
                        (self.get(reg) & 0xf0_0000) | (value & !0xf0_0000) | ((id as u32) << 8),
                    );
                    return;
                }
                if offset % 128 == 12 {
                    let base = first.at(id, 128);
                    self.set(reg, value);
                    let region = self.pair(base.at(2, 4));
                    self.set_pair(base.at(4, 4), region);
                    self.set_pair(base.at(6, 4), region);
                    return;
                }
            }
        }
        self.set(reg, value);
        if !reg.offset.is_multiple_of(8) {
            return;
        }
        for (first, cursor) in [
            (CH_DOORBELL_0, CH_C_CNTXT_6),
            (EV_CH_DOORBELL_0, EV_CH_E_CNTXT_6),
        ] {
            if let Some(off) = reg.offset.checked_sub(first.offset).filter(|v| *v < 256) {
                let id = off / 8;
                let address = self.pair(reg);
                self.set_pair(cursor.at(id, 128), address);
                if first == CH_DOORBELL_0 {
                    self.fetch(cx, id as u8, address);
                }
                return;
            }
        }
    }
}
impl DwordRegs for Model {
    fn read_dword(&mut self, _: &mut Ctx, offset: usize) -> u32 {
        let mut offset = offset;
        if self.wide.is_some() {
            if let Some(n) = self.limit(offset) {
                return n;
            }
            let Some(at) = v5::locate(offset) else {
                return self.wide(Reg::new(offset)).unwrap_or_default();
            };
            offset = at;
        }
        let reg = Reg::new(offset);
        if reg == CNTXT_TYPE_IRQ {
            self.classes()
        } else {
            self.get(reg)
        }
    }
    fn write_dword(&mut self, cx: &mut Ctx, offset: usize, value: u32) {
        if self.wide.is_none() {
            self.write(cx, Reg::new(offset), value);
        } else if let Some((offset, value)) = self.store(offset, value) {
            self.write(cx, Reg::new(offset), value);
        }
    }
}
impl Device for Model {
    fn mmio_read(&mut self, cx: &mut Ctx, offset: usize, width: Width) -> u64 {
        if let Some(v) = self.presence.guard(offset, width) {
            return v;
        }
        catch_up(self, cx);
        self.read_dwords(cx, offset, width)
    }
    fn mmio_write(&mut self, cx: &mut Ctx, offset: usize, width: Width, value: u64) {
        if !self.presence.accepts(offset, width) {
            return;
        }
        catch_up(self, cx);
        self.write_dwords(cx, offset, width, value);
    }
    fn tick(&mut self, cx: &mut Ctx) -> Option<Instant> {
        if !self.presence.is_present() {
            return None;
        }
        let mut next = None;
        if !self.stalled
            && let Some(cmd) = self.pending
        {
            if cx.now() >= cmd.due {
                self.pending = None;
                self.complete(cmd);
            } else {
                next = Some(cmd.due);
            }
        }
        for i in 0..self.timer.len() {
            if let Some(at) = self.timer[i].expires {
                if at <= cx.now() {
                    self.timer[i] = Timer::default();
                    self.raise(CNTXT_SRC_IEOB_IRQ, 1 << i);
                } else {
                    next = Some(next.map_or(at, |t| t.min(at)));
                }
            }
        }
        next
    }
    fn irq_asserted(&self) -> bool {
        self.presence.is_present() && self.classes() != 0
    }
}
