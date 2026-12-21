//! TPDA input gates, trace identity, element sizing and flush status.
#![forbid(unsafe_code)]
use coresight_model::{Management, ModelConfig as ManagementConfig};
use coresight_tpda::regs::{TPDA_CR, TPDA_FLUSH_CR, TPDA_FLUSH_ERR, TPDA_FLUSH_SR, TPDA_PN_CR};
use hw::{AmbaId, Reg};
use sim::{Ctx, Device, Presence, Width, regfile::DwordRegs};

/// TPDA reset state.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct ModelConfig {
    /// Component identifiers and authorization.
    pub management: ManagementConfig,
    /// Shared register reset value.
    pub control: u32,
    /// Initial port fields.
    pub ports: [u32; 32],
}

impl Default for ModelConfig {
    fn default() -> Self {
        Self {
            management: ManagementConfig {
                pid: AmbaId(0x000b_b969),
                ..ManagementConfig::default()
            },
            control: 0,
            ports: [0; 32],
        }
    }
}
/// Input data set.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Dataset {
    /// Basic count.
    Bc,
    /// Tenure count.
    Tc,
    /// Discrete single-bit.
    Dsb,
    /// Continuous multi-bit.
    Cmb,
}

/// Logical element accepted by the aggregator.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Sample {
    /// Source ID.
    pub id: u8,
    /// Physical input.
    pub port: u8,
    /// Originating data set.
    pub dataset: Dataset,
    /// Element width.
    pub bits: u8,
    /// Masked data.
    pub value: u64,
}

/// Modeled event.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Fault {
    /// CoreSight ownership fault.
    Management(coresight_model::Fault),
    /// Ignore a selected write.
    Ignore(usize),
    /// Restore the reset image.
    PowerLoss,
    /// Change global control externally.
    Shared(u32),
}

/// A TPDA with one output trace ID and up to 32 independent inputs.
pub struct Model {
    presence: Presence,
    cfg: ModelConfig,
    /// Shared component state.
    pub block: Management,
    regs: [u32; 39],
    ignore: Option<usize>,
}
impl Model {
    /// Initialize one aggregator.
    pub fn new(cfg: ModelConfig) -> Self {
        let mut regs = [0; 39];
        regs[0] = cfg.control;
        regs[1..33].copy_from_slice(&cfg.ports);
        Self {
            presence: Presence::new(4096),
            cfg,
            block: Management::new(cfg.management),
            regs,
            ignore: None,
        }
    }
    /// Initial hardware wiring.
    pub const fn config(&self) -> ModelConfig {
        self.cfg
    }
    /// Simulate loss of context or a write.
    pub fn inject(&mut self, f: Fault) {
        match f {
            Fault::Management(e) => self.block.inject(e),
            Fault::Ignore(o) => self.ignore = Some(o),
            Fault::PowerLoss => *self = Self::new(self.cfg),
            Fault::Shared(v) => self.regs[0] = v,
        }
    }
    /// Hot-unplug.
    pub fn vanish(&mut self) {
        self.presence.vanish();
    }
    /// Control register without bus side effects.
    pub fn word(&self, r: Reg<u32>) -> u32 {
        self.regs.get(r.offset / 4).copied().unwrap_or(0)
    }
    /// Complete the pending request with externally supplied status.
    pub fn complete(&mut self, status: u32, errors: u32) {
        self.regs[TPDA_CR.offset / 4] &= !1;
        self.regs[TPDA_FLUSH_CR.offset / 4] = 0;
        self.regs[TPDA_FLUSH_SR.offset / 4] = status;
        self.regs[TPDA_FLUSH_ERR.offset / 4] = errors;
    }
    /// Accept one logical element on a programmed input. No packet encoding.
    pub fn sample(&self, port: u8, dataset: Dataset, value: u64) -> Option<Sample> {
        if !self.presence.is_present() || port >= 32 {
            return None;
        }
        let ctrl = self.word(TPDA_PN_CR.at(usize::from(port), 4));
        if ctrl & 1 == 0 {
            return None;
        }
        let bits = match dataset {
            Dataset::Bc => {
                if ctrl & 16 == 0 {
                    32
                } else {
                    64
                }
            }
            Dataset::Tc => {
                if ctrl & 32 == 0 {
                    32
                } else {
                    64
                }
            }
            Dataset::Dsb => {
                if ctrl & 256 == 0 {
                    32
                } else {
                    64
                }
            }
            Dataset::Cmb => match ctrl >> 6 & 3 {
                0 => 8,
                1 => 32,
                2 => 64,
                _ => return None,
            },
        };
        Some(Sample {
            id: ((self.regs[0] >> 6) & 127) as u8,
            port,
            dataset,
            bits,
            value: value & (u64::MAX >> (64 - bits)),
        })
    }
}
impl Default for Model {
    fn default() -> Self {
        Self::new(ModelConfig::default())
    }
}
impl DwordRegs for Model {
    fn read_dword(&mut self, _: &mut Ctx, o: usize) -> u32 {
        self.block
            .read(o)
            .unwrap_or_else(|| self.regs.get(o / 4).copied().unwrap_or(0))
    }
    fn write_dword(&mut self, _: &mut Ctx, o: usize, v: u32) {
        if self.block.write(o, v) {
            return;
        }
        if self.ignore == Some(o) {
            self.ignore = None;
            return;
        }
        if let Some(r) = self.regs.get_mut(o / 4) {
            *r = v;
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
