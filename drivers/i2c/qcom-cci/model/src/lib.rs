//! Qualcomm CCI command RAM, sequencers and FIFO. Both masters drive
//! independent [`i2c_model::TargetBus`] instances through START, byte,
//! repeated START and STOP events. Command decoding is local to the model.
//! Use [`CciModel::line`] to release a frame-synchronised write.

#![forbid(unsafe_code)]
#![warn(missing_docs)]
#![allow(clippy::std_instead_of_core, clippy::alloc_instead_of_core)]

mod sequencer;
use sequencer::{Engine, Event};

use hw::{Instant, Reg};
use i2c_model::TargetBus;
use qcom_cci::{Master, Queue, regs as r};
use sim::{Ctx, Device, Presence, Width, regfile::DwordRegs};

/// Simulated CCI register aperture.
pub const SIZE: usize = 0x1000;

/// Hardware parameters independent of driver configuration.
#[derive(Clone, Copy, Debug)]
pub struct ModelConfig {
    /// Raw CCI_HW_VERSION.
    pub version: u32,
    /// Sequencer clock for WAIT.
    pub source_hz: u32,
    /// Number of FIFO words exposed per refill. At most 64, except on
    /// 1.10.0, whose depth is not published.
    pub fifo_words: u16,
}

impl Default for ModelConfig {
    fn default() -> Self {
        Self {
            version: 0x2000_0001,
            source_hz: 37_500_000,
            fifo_words: 64,
        }
    }
}

/// Persistent device faults.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum Fault {
    /// Never signal RESET_DONE.
    Reset,
    /// Ignore HALT_REQ.
    Halt(Master),
    /// Drop timing writes to MISC_CTL.
    Timing(Master),
    /// Stall queue execution.
    Stall(Master),
    /// Fail the I²C address phase.
    Nack(Master),
    /// Signal a transfer error.
    Bus(Master),
    /// Discard queue words.
    DropWord(Master),
    /// Misreport the FIFO level at read completion.
    Level(Master),
}

/// A fetched command list.
#[derive(Debug, Clone, PartialEq, Eq)]
pub struct Submission {
    /// Master index.
    pub master: Master,
    /// Queue index.
    pub queue: Queue,
    /// Raw command words, including control operations.
    pub words: Vec<u32>,
}

/// Dual-master CCI model.
pub struct CciModel {
    cfg: ModelConfig,
    presence: Presence,
    regs: Vec<u32>,
    engines: [Engine; 2],
    faults: Vec<Fault>,
    history: Vec<Submission>,
    halt: u32,
    reset: u32,
    arms: [bool; 4],
}

impl CciModel {
    /// Create a reset device with empty buses.
    #[must_use]
    pub fn new(cfg: ModelConfig) -> Self {
        let mut regs = vec![0; SIZE / 4];
        regs[r::HW_VERSION.offset / 4] = cfg.version;
        Self {
            cfg,
            presence: Presence::new(SIZE),
            regs,
            engines: core::array::from_fn(|_| Engine::new()),
            faults: Vec::new(),
            history: Vec::new(),
            halt: 0,
            reset: 0,
            arms: [false; 4],
        }
    }
    /// Configured hardware parameters.
    pub const fn config(&self) -> &ModelConfig {
        &self.cfg
    }
    /// Target bus for one master.
    pub fn bus(&self, m: Master) -> &TargetBus {
        &self.engines[m as usize].bus
    }
    /// Populate targets or inject target-side behaviour.
    pub fn bus_mut(&mut self, m: Master) -> &mut TargetBus {
        &mut self.engines[m as usize].bus
    }
    /// Inspect the submitted queues.
    pub fn submissions(&self) -> &[Submission] {
        &self.history
    }
    /// Inspect a non-FIFO register.
    pub fn word(&self, reg: Reg<u32>) -> u32 {
        self.regs.get(reg.offset / 4).copied().unwrap_or(u32::MAX)
    }
    /// Inject a persistent fault.
    pub fn inject(&mut self, f: Fault) {
        self.faults.push(f);
    }
    /// Release all injected faults.
    pub fn clear_faults(&mut self) {
        self.faults.clear();
    }
    /// Disconnect the register bank.
    pub fn vanish(&mut self) {
        self.presence.vanish();
    }
    /// Deliver a timer edge to both masters on a shared route.
    /// Returns the number of synchronised queues released.
    pub fn line(&mut self, csid: u8, cid: u8, line: u16) -> usize {
        Master::ALL
            .into_iter()
            .filter(|&m| self.line_for(m, csid, cid, line))
            .count()
    }

    /// Deliver an externally routed timer edge to one master. WAIT_SYNC
    /// encodes a line number. The external path selects the CSID timer.
    pub fn line_for(&mut self, master: Master, csid: u8, cid: u8, line: u16) -> bool {
        let i = usize::from(csid);
        self.presence.is_present()
            && self.arms.get(i) == Some(&true)
            && self.word(r::SET_CID_SYNC_TIMER.at(i, 4)) == u32::from(cid)
            && self.engines[master as usize].release(line)
    }

    fn start(&mut self, m: Master, q: Queue) {
        let expected = self.word(r::queue(r::I2C_M0_Q0_EXEC_WORD_CNT, m, q)) as usize;
        let clock = self.word(r::master(r::I2C_M0_SCL_CTL, m));
        let e = &mut self.engines[m as usize];
        let words = core::mem::take(&mut e.words[q as usize]);
        if words.len() != expected
            || words.is_empty()
            || clock >> 16 == 0
            || clock as u16 == 0
            || !e.idle()
        {
            self.regs[r::IRQ_STATUS_0.offset / 4] |= 2 * m.read_done();
            return;
        }
        self.history.push(Submission {
            master: m,
            queue: q,
            words: words.clone(),
        });
        e.start(q, words);
    }

    fn tick_master(&mut self, now: Instant, m: Master) -> Option<Instant> {
        let index = m as usize;
        let mut next = self.engines[index].bus.tick(now);
        if self.halt & (1 << index) != 0 && !self.faults.contains(&Fault::Halt(m)) {
            self.halt &= !(1 << index);
            self.engines[index].reset();
            self.regs[r::IRQ_STATUS_0.offset / 4] |= m.halt_ack();
        }
        if self.faults.contains(&Fault::Stall(m)) {
            return next;
        }
        let threshold = self.word(r::master(r::I2C_M0_RD_THRESHOLD, m));
        let e = &mut self.engines[index];
        let event = e.tick(
            now,
            self.cfg,
            self.faults.contains(&Fault::Nack(m)),
            self.faults.contains(&Fault::Bus(m)),
        );
        let status = match event {
            Event::Busy(at) => {
                if let Some(t) = at {
                    next = Some(next.map_or(t, |n| n.min(t)));
                }
                0
            }
            Event::Nack(q) => m.nack(q),
            Event::Error => 2 * m.read_done(),
            Event::Report(q, id) => {
                self.regs[r::queue(r::I2C_M0_Q0_REPORT_STATUS, m, q).offset / 4] = id;
                m.report(q)
            }
            Event::Read { done } => {
                if threshold != 0 && e.level() >= threshold {
                    self.regs[r::IRQ_STATUS_1.offset / 4] |= m.threshold();
                }
                if done { m.read_done() } else { 0 }
            }
        };
        self.regs[r::IRQ_STATUS_0.offset / 4] |= status;
        next
    }
}

impl DwordRegs for CciModel {
    fn read_dword(&mut self, _: &mut Ctx, off: usize) -> u32 {
        for m in Master::ALL {
            let e = &mut self.engines[m as usize];
            if off == r::master(r::I2C_M0_READ_BUF_LEVEL, m).offset {
                let n = e.level();
                return if n != 0 && self.faults.contains(&Fault::Level(m)) {
                    n + 1
                } else {
                    n
                };
            }
            if off == r::master(r::I2C_M0_READ_DATA, m).offset {
                return e.pop();
            }
            for q in [Queue::Priority, Queue::Sync] {
                if off == r::queue(r::I2C_M0_Q0_CUR_WORD_CNT, m, q).offset {
                    return e.words[q as usize].len() as u32;
                }
            }
        }
        self.regs[off / 4]
    }

    fn write_dword(&mut self, _: &mut Ctx, off: usize, v: u32) {
        if off == r::HW_VERSION.offset
            || off == r::IRQ_STATUS_0.offset
            || off == r::IRQ_STATUS_1.offset
        {
            return;
        }
        if off == r::RESET_CMD.offset {
            self.reset |= v;
            return;
        }
        if off == r::HALT_REQ.offset {
            self.halt |= v & 3;
            return;
        }
        if off == r::IRQ_GLOBAL_CLEAR_CMD.offset {
            if v & 1 != 0 {
                for (status, clear) in [
                    (r::IRQ_STATUS_0, r::IRQ_CLEAR_0),
                    (r::IRQ_STATUS_1, r::IRQ_CLEAR_1),
                ] {
                    self.regs[status.offset / 4] &= !self.word(clear);
                    self.regs[clear.offset / 4] = 0;
                }
            }
            return;
        }
        if (0x10..0x20).contains(&off) {
            self.arms[(off - 0x10) / 4] = true;
        }
        for m in Master::ALL {
            if off == r::master(r::I2C_M0_MISC_CTL, m).offset
                && self.faults.contains(&Fault::Timing(m))
            {
                return;
            }
            for q in [Queue::Priority, Queue::Sync] {
                if off == r::queue(r::I2C_M0_Q0_LOAD_DATA, m, q).offset {
                    let words = &mut self.engines[m as usize].words[q as usize];
                    let capacity = match (q, self.cfg.version) {
                        (Queue::Priority, 0x100a_0000) => 1024,
                        (Queue::Priority, 0x1002_0009) => 64,
                        (Queue::Priority, _) => 128,
                        (Queue::Sync, 0x1002_0009) => 16,
                        (Queue::Sync, _) => 32,
                    };
                    if words.len() < capacity && !self.faults.contains(&Fault::DropWord(m)) {
                        words.push(v);
                    }
                    return;
                }
                if off == r::QUEUE_START.offset && v & m.start(q) != 0 {
                    self.start(m, q);
                }
            }
        }
        self.regs[off / 4] = v;
    }
}

impl Device for CciModel {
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
        if self.reset != 0 && !self.faults.contains(&Fault::Reset) {
            let bits = core::mem::take(&mut self.reset);
            if bits == r::RESET_ALL {
                self.arms.fill(false);
                self.regs[0x10 / 4..0x20 / 4].fill(0);
            }
            for m in Master::ALL {
                if bits == r::RESET_ALL || bits == m.reset() {
                    self.engines[m as usize].reset();
                    self.halt &= !(1 << m as u8);
                    let base = 0x100 * (m as usize + 1);
                    self.regs[base / 4..(base + 0x100) / 4].fill(0);
                }
            }
            self.regs[r::IRQ_STATUS_0.offset / 4] |= r::RESET_DONE;
        }
        Master::ALL
            .into_iter()
            .filter_map(|m| self.tick_master(cx.now(), m))
            .min()
    }
    fn irq_asserted(&self) -> bool {
        self.presence.is_present()
            && (self.word(r::IRQ_STATUS_0) & self.word(r::IRQ_MASK_0) != 0
                || self.word(r::IRQ_STATUS_1) & self.word(r::IRQ_MASK_1) != 0)
    }
}
