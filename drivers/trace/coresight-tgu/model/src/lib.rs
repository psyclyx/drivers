//! CoreSight TGU programming, readback and injected external trigger edges.
//! The test fixture supplies the sequencer's observed status. Signal
//! interpretation depends on the trigger sources wired to the unit.
#![forbid(unsafe_code)]
use coresight_model::{Management, ModelConfig as ManagementConfig};
use coresight_tgu::{
    Status,
    regs::{
        COUNTER0_COMPARE_STEP, COUNTER0_STATUS, ENABLE, MAP, SLOTS, STRIDE, TGU_CONTROL,
        TGU_STATUS, TIMER0_COMPARE_STEP, TIMER0_STATUS,
    },
};
use hw::{AmbaId, Reg};
use sim::{Ctx, Device, Presence, Width, regfile::DwordRegs};
/// Identity and boot state.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct ModelConfig {
    /// Identification, claim and lock configuration.
    pub management: ManagementConfig,
    /// Already running at attach.
    pub enabled: bool,
    /// Mask of connected interrupt lines.
    pub lines: u8,
}
impl Default for ModelConfig {
    fn default() -> Self {
        Self {
            management: ManagementConfig {
                pid: AmbaId(0x000b_b999),
                ..ManagementConfig::default()
            },
            enabled: false,
            lines: 15,
        }
    }
}
/// Trigger unit fault or power transition.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Fault {
    /// Management operation failed.
    Management(coresight_model::Fault),
    /// Ignore one functional write at this offset.
    Ignore(usize),
    /// Reset the register file.
    PowerLoss,
    /// Hardware has dropped enable.
    Halt,
}
/// A trigger generation unit with externally supplied matches.
pub struct Model {
    presence: Presence,
    cfg: ModelConfig,
    /// CoreSight management block.
    pub block: Management,
    regs: [u32; 0xf00 / 4],
    ignore: Option<usize>,
}
impl Default for Model {
    fn default() -> Self {
        Self::new(ModelConfig::default())
    }
}
impl Model {
    /// Apply initial register values.
    pub fn new(cfg: ModelConfig) -> Self {
        let mut regs = [0; 0xf00 / 4];
        regs[TGU_CONTROL.offset / 4] = u32::from(cfg.enabled);
        Self {
            presence: Presence::new(4096),
            block: Management::new(cfg.management),
            cfg,
            regs,
            ignore: None,
        }
    }
    /// Reset settings.
    pub const fn config(&self) -> ModelConfig {
        self.cfg
    }
    /// Remove the device.
    pub fn vanish(&mut self) {
        self.presence.vanish();
    }
    /// Inject one fault.
    pub fn inject(&mut self, f: Fault) {
        match f {
            Fault::Management(x) => self.block.inject(x),
            Fault::Ignore(offset) => self.ignore = Some(offset),
            Fault::PowerLoss => {
                self.block.reset();
                self.regs.fill(0);
                self.regs[TGU_CONTROL.offset / 4] = u32::from(self.cfg.enabled);
                self.ignore = None;
            }
            Fault::Halt => self.regs[TGU_CONTROL.offset / 4] = 0,
        }
    }
    /// Peek at a sequencer or status word.
    pub fn word(&self, r: Reg<u32>) -> u32 {
        self.regs.get(r.offset / 4).copied().unwrap_or(0)
    }
    /// Supply the results of an external trigger condition. Return the
    /// routed rising edges for the host to deliver.
    pub fn trigger(&mut self, status: Status, lines: u8) -> u8 {
        if !self.presence.is_present() || self.word(TGU_CONTROL) & ENABLE == 0 {
            return 0;
        }
        self.regs[TGU_STATUS.offset / 4] = status.trigger;
        self.regs[TIMER0_STATUS.offset / 4] = status.timer;
        self.regs[COUNTER0_STATUS.offset / 4] = status.counter;
        self.cfg.lines & lines & 15
    }
    /// Current timer and counter equality inputs, independent of how
    /// the host combines them in a trigger program.
    pub fn equal(&self, slot: u8) -> Option<(bool, bool)> {
        let n = usize::from(slot);
        if n >= SLOTS {
            return None;
        }
        Some((
            self.word(TIMER0_STATUS) == self.word(TIMER0_COMPARE_STEP.at(n, STRIDE)),
            self.word(COUNTER0_STATUS) == self.word(COUNTER0_COMPARE_STEP.at(n, STRIDE)),
        ))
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
        if o == TGU_CONTROL.offset {
            self.regs[o / 4] = v & ENABLE;
            return;
        }
        if self.word(TGU_CONTROL) & ENABLE == 0
            && (TIMER0_COMPARE_STEP.offset..0xf00).contains(&o)
            && hw::regmap::lookup(&MAP, o).is_some()
        {
            self.regs[o / 4] = v;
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
