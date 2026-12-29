//! TPDM data set model with selectable counters and captured signal words.
#![forbid(unsafe_code)]
use coresight_model::{Management, ModelConfig as ManagementConfig};
use coresight_tpdm::regs::TPDM_CLK_CTRL;
use coresight_tpdm::{
    Bank, Datasets,
    regs::{
        TPDM_BC_CNTENCLR, TPDM_BC_CNTENSET, TPDM_BC_CNTR_HI, TPDM_BC_CNTR_LO, TPDM_BC_CR,
        TPDM_BC_INTENCLR, TPDM_BC_INTENSET, TPDM_BC_OVSR, TPDM_BC_SATROLL, TPDM_BC_SELR,
        TPDM_BC_SHADOW_HI, TPDM_BC_SHADOW_LO, TPDM_BC_SWINC, TPDM_CMB_MARKR, TPDM_CMB_READCTL,
        TPDM_CMB_READVAL, TPDM_DSB_CR, TPDM_DSB_MSR, TPDM_TC_CNTENCLR, TPDM_TC_CNTENSET,
        TPDM_TC_CNTR_HI, TPDM_TC_CNTR_LO, TPDM_TC_CR, TPDM_TC_INTENCLR, TPDM_TC_INTENSET,
        TPDM_TC_OVSR_GP, TPDM_TC_OVSR_IMPL, TPDM_TC_SELR, TPDM_TC_SHADOW_HI, TPDM_TC_SHADOW_LO,
        TPDM_TC_SWINC,
    },
};
use hw::{AmbaId, Reg};
use sim::{Ctx, Device, Presence, Width, regfile::DwordRegs};
use std::collections::BTreeMap;

/// Monitor revision and reset parameters.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct ModelConfig {
    /// Component identification including live PIDR0 and PIDR2.
    pub management: ManagementConfig,
    /// Simulate the optional clock integration.
    pub clock: bool,
}
impl Default for ModelConfig {
    fn default() -> Self {
        Self {
            management: ManagementConfig {
                pid: AmbaId(0x001b_b968),
                devid: [0x7f0, 0, 0],
                ..ManagementConfig::default()
            },
            clock: false,
        }
    }
}
impl ModelConfig {
    /// Select the feature bits for a component with a firmware match ID.
    pub const fn datasets(mut self, sets: Datasets) -> Self {
        self.management.pid.0 = (self.management.pid.0 & !255) | sets.0 as u32;
        self
    }
}
/// A disturbance in a control or counter access.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Fault {
    /// Management event.
    Management(coresight_model::Fault),
    /// Ignore the next matching write.
    Ignore(usize),
    /// One or more high-word changes between the two halves of a read.
    Rollover(Bank, u8),
    /// A previous owner left a bank running.
    Busy(Bank),
}
/// One monitor. A tenure shadow image is supplied by the signal
/// source because its 44 metric slots are implementation defined.
pub struct Model {
    presence: Presence,
    cfg: ModelConfig,
    /// Shared management registers.
    pub block: Management,
    regs: [u32; 800],
    basic: [u64; 32],
    tenure: BTreeMap<u32, u64>,
    shadow: [u64; 44],
    continuous: [u64; 8],
    ignore: Option<usize>,
    rollover: Option<(Bank, u8)>,
    /// Last value sent through the marker register.
    pub marker: Option<u32>,
    /// Whether the DSB was running when its MSRs were written.
    pub late: Option<bool>,
}
impl Default for Model {
    fn default() -> Self {
        Self::new(ModelConfig::default())
    }
}
impl Model {
    /// Create an idle monitor.
    pub fn new(cfg: ModelConfig) -> Self {
        Self {
            presence: Presence::new(4096),
            cfg,
            block: Management::new(cfg.management),
            regs: [0; 800],
            basic: [0; 32],
            tenure: BTreeMap::new(),
            shadow: [0; 44],
            continuous: [0; 8],
            ignore: None,
            rollover: None,
            marker: None,
            late: None,
        }
    }
    /// Reset parameters.
    pub const fn config(&self) -> ModelConfig {
        self.cfg
    }
    /// Simulate contention, reset conditions or an unstable read.
    pub fn inject(&mut self, event: Fault) {
        match event {
            Fault::Management(f) => self.block.inject(f),
            Fault::Ignore(o) => self.ignore = Some(o),
            Fault::Rollover(b, n) => self.rollover = Some((b, n)),
            Fault::Busy(bank) => self.set(
                if bank == Bank::Basic {
                    TPDM_BC_CR
                } else {
                    TPDM_TC_CR
                },
                1,
            ),
        }
    }
    /// Remove the mapping.
    pub fn vanish(&mut self) {
        self.presence.vanish();
    }
    /// Sample a control register.
    pub fn word(&self, r: Reg<u32>) -> u32 {
        self.regs.get(r.offset / 4).copied().unwrap_or(0)
    }
    /// Reset value of a control register, for bits the driver must keep.
    pub fn preset(&mut self, r: Reg<u32>, v: u32) {
        self.set(r, v);
    }
    fn set(&mut self, r: Reg<u32>, v: u32) {
        self.regs[r.offset / 4] = v;
    }
    /// Provide the next tenure capture image and implementation overflows.
    pub fn metrics(&mut self, values: [u64; 44], overflow: u32) {
        self.shadow = values;
        self.set(TPDM_TC_OVSR_IMPL, self.word(TPDM_TC_OVSR_IMPL) | overflow);
    }
    /// Supply live CMB lanes for APB samples.
    pub fn signals(&mut self, lanes: [u64; 8]) {
        self.continuous = lanes;
    }
    /// Add a pulse to enabled basic counters.
    pub fn pulse(&mut self, mask: u32) {
        if self.word(TPDM_BC_CR) & 1 == 0 {
            return;
        }
        let active = mask & self.word(TPDM_BC_CNTENSET);
        for i in 0..32 {
            if active & (1 << i) != 0 {
                let (value, carry) = self.basic[i].overflowing_add(1);
                if carry {
                    self.set(TPDM_BC_OVSR, self.word(TPDM_BC_OVSR) | (1 << i));
                }
                if !carry || self.word(TPDM_BC_SATROLL) & (1 << i) == 0 {
                    self.basic[i] = value;
                }
            }
        }
    }
    fn tenure_increment(&mut self, mask: u32) {
        if self.word(TPDM_TC_CR) & 1 == 0 {
            return;
        }
        let active = mask & self.word(TPDM_TC_CNTENSET);
        let metric = self.word(TPDM_TC_SELR) & 2047;
        for i in 0..4 {
            if active & (1 << i) == 0 {
                continue;
            }
            let key = (i << 11) | metric;
            let (value, carry) = self
                .tenure
                .get(&key)
                .copied()
                .unwrap_or(0)
                .overflowing_add(1);
            if carry {
                self.set(TPDM_TC_OVSR_GP, self.word(TPDM_TC_OVSR_GP) | (1 << i));
            }
            if !carry || self.word(TPDM_TC_CR) & 16 == 0 {
                self.tenure.insert(key, value);
            }
        }
    }
    fn selected(&mut self, bank: Bank) -> &mut u64 {
        match bank {
            Bank::Basic => &mut self.basic[(self.regs[TPDM_BC_SELR.offset / 4] & 31) as usize],
            Bank::Tenure => self
                .tenure
                .entry(self.regs[TPDM_TC_SELR.offset / 4] & 8191)
                .or_default(),
        }
    }
    fn control(&mut self, bank: Bank, v: u32) {
        let (r, lo, hi, n) = match bank {
            Bank::Basic => (TPDM_BC_CR, TPDM_BC_SHADOW_LO, TPDM_BC_SHADOW_HI, 32),
            Bank::Tenure => (TPDM_TC_CR, TPDM_TC_SHADOW_LO, TPDM_TC_SHADOW_HI, 44),
        };
        if v & 2 != 0 {
            match bank {
                Bank::Basic => self.basic.fill(0),
                Bank::Tenure => self.tenure.clear(),
            }
        }
        if v & 8 != 0 && v & 4 != 0 {
            for i in 0..n {
                let x = if bank == Bank::Basic {
                    self.basic[i]
                } else {
                    self.shadow[i]
                };
                self.set(lo.at(i, 4), x as u32);
                self.set(hi.at(i, 4), (x >> 32) as u32);
            }
        }
        self.set(r, v & !0xa);
    }
    fn irq(&self) -> bool {
        (self.word(TPDM_BC_CR) & 1 != 0
            && self.word(TPDM_BC_INTENSET) & self.word(TPDM_BC_OVSR) != 0)
            || (self.word(TPDM_TC_CR) & 1 != 0
                && self.word(TPDM_TC_INTENSET) & self.word(TPDM_TC_OVSR_GP) != 0)
    }
}
fn counter(o: usize) -> Option<(Bank, bool)> {
    if o == TPDM_BC_CNTR_LO.offset {
        Some((Bank::Basic, false))
    } else if o == TPDM_BC_CNTR_HI.offset {
        Some((Bank::Basic, true))
    } else if o == TPDM_TC_CNTR_LO.offset {
        Some((Bank::Tenure, false))
    } else if o == TPDM_TC_CNTR_HI.offset {
        Some((Bank::Tenure, true))
    } else {
        None
    }
}
impl DwordRegs for Model {
    fn read_dword(&mut self, _: &mut Ctx, o: usize) -> u32 {
        if let Some(v) = self.block.read(o) {
            return v;
        }
        if self.cfg.clock && o != TPDM_CLK_CTRL.offset && self.word(TPDM_CLK_CTRL) & 1 == 0 {
            return 0;
        }
        if let Some((bank, high)) = counter(o) {
            let value = *self.selected(bank);
            if high {
                return (value >> 32) as u32;
            }
            if let Some((b, n)) = self.rollover
                && b == bank
                && n != 0
            {
                *self.selected(bank) = value.wrapping_add(1 << 32) & !u64::from(u32::MAX);
                self.rollover = Some((b, n - 1));
            }
            return value as u32;
        }
        if o == TPDM_CMB_READVAL.offset {
            let sel = self.word(TPDM_CMB_READCTL);
            return (self.continuous[((sel >> 1) & 7) as usize] >> ((sel & 1) * 32)) as u32;
        }
        self.regs.get(o / 4).copied().unwrap_or(0)
    }
    fn write_dword(&mut self, _: &mut Ctx, o: usize, v: u32) {
        if self.block.write(o, v) {
            return;
        }
        if self.cfg.clock && o != TPDM_CLK_CTRL.offset && self.word(TPDM_CLK_CTRL) & 1 == 0 {
            return;
        }
        if self.ignore == Some(o) {
            self.ignore = None;
            return;
        }
        if let Some((bank, high)) = counter(o) {
            let value = self.selected(bank);
            if high {
                *value = (*value & 0xffff_ffff) | (u64::from(v) << 32);
            } else {
                *value = (*value & !u64::from(u32::MAX)) | u64::from(v);
            }
            return;
        }
        for (set, clear) in [
            (TPDM_BC_CNTENSET, TPDM_BC_CNTENCLR),
            (TPDM_BC_INTENSET, TPDM_BC_INTENCLR),
            (TPDM_TC_CNTENSET, TPDM_TC_CNTENCLR),
            (TPDM_TC_INTENSET, TPDM_TC_INTENCLR),
        ] {
            if o == set.offset {
                self.set(set, self.word(set) | v);
                return;
            }
            if o == clear.offset {
                self.set(set, self.word(set) & !v);
                return;
            }
        }
        for r in [TPDM_BC_OVSR, TPDM_TC_OVSR_GP, TPDM_TC_OVSR_IMPL] {
            if o == r.offset {
                self.set(r, self.word(r) & !v);
                return;
            }
        }
        if o == TPDM_BC_CR.offset {
            self.control(Bank::Basic, v);
        } else if o == TPDM_TC_CR.offset {
            self.control(Bank::Tenure, v);
        } else if o == TPDM_BC_SWINC.offset {
            self.pulse(v);
        } else if o == TPDM_TC_SWINC.offset {
            self.tenure_increment(v);
        } else {
            if o == TPDM_CMB_MARKR.offset {
                self.marker = Some(v);
            }
            if (TPDM_DSB_MSR.offset..TPDM_DSB_MSR.offset + 128).contains(&o) {
                self.late = Some(self.word(TPDM_DSB_CR) & 1 != 0);
            }
            if let Some(r) = self.regs.get_mut(o / 4) {
                *r = v;
            }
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
        self.presence.is_present() && (self.irq())
    }
}
