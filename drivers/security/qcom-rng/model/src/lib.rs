//! Scripted FIFO for transport tests. This model produces no randomness.
#![forbid(unsafe_code)]
use hw::Instant;
use qcom_rng::regs::{
    MAX_HW_FIFO_DEPTH, PRNG_CONFIG_OFFSET, PRNG_DATA_OUT_OFFSET, PRNG_HW_ENABLE,
    PRNG_LFSR_CFG_OFFSET, PRNG_STATUS_OFFSET,
};
use sim::{Ctx, Device, Presence, Width, regfile::DwordRegs};
use std::collections::VecDeque;
/// Initial PRNG registers.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct ModelConfig {
    /// Firmware owns the configuration.
    pub restricted: bool,
    /// Initial enable and control bits.
    pub control: u32,
    /// Initial divider register.
    pub lfsr: u32,
}

impl Default for ModelConfig {
    fn default() -> Self {
        Self {
            restricted: true,
            control: PRNG_HW_ENABLE,
            lfsr: 0xdddd,
        }
    }
}
/// Fault injection.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Injection {
    /// Ignore configuration writes at an offset.
    Lock(usize),
    /// Withhold data available.
    Stall,
}

/// Time-ordered queue feeding a sixteen-word FIFO.
pub struct Model {
    presence: Presence,
    cfg: ModelConfig,
    control: u32,
    lfsr: u32,
    fault: Option<Injection>,
    fifo: VecDeque<u32>,
    scheduled: VecDeque<(Instant, u32)>,
    /// Attempts to touch a firmware-only field.
    pub forbidden: u32,
    /// Number of reads without a valid FIFO head.
    pub underruns: u32,
}
impl Default for Model {
    fn default() -> Self {
        Self::new(ModelConfig::default())
    }
}
impl Model {
    /// Start with no supplied words.
    pub fn new(cfg: ModelConfig) -> Self {
        Self {
            cfg,
            presence: Presence::new(0x108),
            control: cfg.control,
            lfsr: cfg.lfsr,
            fault: None,
            fifo: VecDeque::new(),
            scheduled: VecDeque::new(),
            forbidden: 0,
            underruns: 0,
        }
    }
    /// Power-on values.
    pub const fn config(&self) -> ModelConfig {
        self.cfg
    }
    /// Simulate or withdraw faults.
    pub fn inject(&mut self, f: Option<Injection>) {
        self.fault = f;
    }
    /// Remove the device.
    pub fn vanish(&mut self) {
        self.presence.vanish();
    }
    /// Ordered arrival times for synthetic words. Reject a reversed script.
    pub fn supply(&mut self, at: Instant, words: &[u32]) -> bool {
        if self.scheduled.back().is_some_and(|&(last, _)| at < last) {
            return false;
        }
        self.scheduled.extend(words.iter().map(|&v| (at, v)));
        true
    }
    /// Clock and control register images.
    pub const fn registers(&self) -> (u32, u32) {
        (self.control, self.lfsr)
    }
    /// Unconsumed words, including future arrivals.
    pub fn remaining(&self) -> usize {
        self.fifo.len() + self.scheduled.len()
    }
    fn ready(&mut self, now: Instant) -> bool {
        if self.control & PRNG_HW_ENABLE == 0 || self.fault == Some(Injection::Stall) {
            return false;
        }
        while self.fifo.len() < MAX_HW_FIFO_DEPTH {
            let Some(&(at, word)) = self.scheduled.front() else {
                break;
            };
            if at > now {
                break;
            }
            self.fifo.push_back(word);
            self.scheduled.pop_front();
        }
        !self.fifo.is_empty()
    }
}
impl DwordRegs for Model {
    fn read_dword(&mut self, cx: &mut Ctx, o: usize) -> u32 {
        if o == PRNG_STATUS_OFFSET.offset {
            return u32::from(self.ready(cx.now()));
        }
        if o == PRNG_DATA_OUT_OFFSET.offset {
            if self.ready(cx.now())
                && let Some(value) = self.fifo.pop_front()
            {
                return value;
            }
            self.underruns += 1;
            return u32::MAX;
        }
        if self.cfg.restricted {
            self.forbidden += 1;
            return u32::MAX;
        }
        if o == PRNG_CONFIG_OFFSET.offset {
            self.control
        } else if o == PRNG_LFSR_CFG_OFFSET.offset {
            self.lfsr
        } else {
            u32::MAX
        }
    }
    fn write_dword(&mut self, _: &mut Ctx, o: usize, v: u32) {
        if self.cfg.restricted {
            self.forbidden += 1;
            return;
        }
        if self.fault == Some(Injection::Lock(o)) {
            return;
        }
        if o == PRNG_CONFIG_OFFSET.offset {
            self.control = v;
        } else if o == PRNG_LFSR_CFG_OFFSET.offset {
            self.lfsr = v;
        }
    }
}
impl Device for Model {
    fn mmio_read(&mut self, cx: &mut Ctx, o: usize, w: Width) -> u64 {
        self.presence
            .guard(o, w)
            .unwrap_or_else(|| self.read_dwords(cx, o, w))
    }
    fn mmio_write(&mut self, cx: &mut Ctx, o: usize, w: Width, v: u64) {
        if self.presence.accepts(o, w) {
            self.write_dwords(cx, o, w, v);
        }
    }
    fn irq_asserted(&self) -> bool {
        false
    }
}
