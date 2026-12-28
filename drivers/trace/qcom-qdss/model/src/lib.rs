//! QDSS main and always-on CSR register model.
//! Events cross to the STM through a test-supplied connection. Inject
//! trace bytes to obtain the number of interrupt edges delivered.
#![forbid(unsafe_code)]
use coresight_model::{Management, ModelConfig as ManagementConfig};
use hw::{Reg, time::ns_to_ticks};
use qcom_qdss::{
    Features,
    regs::{
        AO_QDSSTIMEVAL0, AO_QDSSTIMEVAL1, AO_TIMESTAMPCTRL, CSR_ATID, CSR_BYTECNTVAL,
        CSR_QDSSTIMEVAL0, CSR_QDSSTIMEVAL1, CSR_STMEXTHWCTRL, CSR_TIMESTAMPCTRL, CSR_USBBAMCTRL,
        CSR_USBFLSHCTRL,
    },
};
use sim::{Ctx, Device, Presence, Width, regfile::DwordRegs};

/// Reset values and trace clock parameters.
#[derive(Clone, Copy, Debug, Eq, PartialEq)]
pub struct ModelConfig {
    /// Software lock and claim register readback.
    pub management: ManagementConfig,
    /// Implemented registers.
    pub features: Features,
    /// Timestamp frequency.
    pub hz: u32,
    /// Timestamp offset in ticks.
    pub epoch: u64,
    /// Hardware event controls at boot.
    pub events: [u32; 4],
    /// USB BAM reset word.
    pub bam: u32,
    /// USB flush reset word.
    pub flush: u32,
    /// Initial threshold in units of eight.
    pub count: u32,
}
impl Default for ModelConfig {
    fn default() -> Self {
        Self {
            management: ManagementConfig::default(),
            features: Features::USB | Features::COUNT | Features::EVENTS | Features::TIMESTAMP,
            hz: 19_200_000,
            epoch: 0,
            events: [0; 4],
            bam: 0,
            flush: 0,
            count: 0,
        }
    }
}
/// One-shot write failure or change in platform state.
#[derive(Clone, Copy, Debug, Eq, PartialEq)]
pub enum Fault {
    /// Drop one functional write.
    Ignore(usize),
    /// Lock or ownership change.
    Management(coresight_model::Fault),
    /// Restore all reset values.
    PowerLoss,
}
/// Register file for a single CSR.
pub struct Model {
    presence: Presence,
    cfg: ModelConfig,
    /// Software lock and claim state.
    pub block: Management,
    regs: [u32; 70],
    partial: u64,
    ignore: Option<usize>,
}
impl Default for Model {
    fn default() -> Self {
        Self::new(ModelConfig::default())
    }
}
impl Model {
    /// Create a fresh aperture.
    pub fn new(cfg: ModelConfig) -> Self {
        let mut regs = [0; 70];
        if cfg.features.contains(Features::EVENTS) {
            regs[8..12].copy_from_slice(&cfg.events);
        }
        if cfg.features.contains(Features::USB) {
            regs[CSR_USBBAMCTRL.offset / 4] = cfg.bam;
            regs[CSR_USBFLSHCTRL.offset / 4] = cfg.flush;
        }
        if cfg.features.contains(Features::COUNT) {
            regs[CSR_BYTECNTVAL.offset / 4] = cfg.count;
        }
        Self {
            cfg,
            block: Management::new(cfg.management),
            regs,
            presence: Presence::new(4096),
            partial: 0,
            ignore: None,
        }
    }
    /// Initial settings.
    pub const fn config(&self) -> ModelConfig {
        self.cfg
    }
    /// Apply a platform event.
    pub fn inject(&mut self, f: Fault) {
        match f {
            Fault::Ignore(o) => self.ignore = Some(o),
            Fault::Management(e) => self.block.inject(e),
            Fault::PowerLoss => {
                let reset = Self::new(self.cfg);
                self.block.reset();
                self.partial = 0;
                self.regs = reset.regs;
                self.ignore = None;
            }
        }
    }
    /// Remove the device.
    pub fn vanish(&mut self) {
        self.presence.vanish();
    }
    /// Observe one functional register without going through the bus.
    pub fn word(&self, r: Reg<u32>) -> u32 {
        self.regs.get(r.offset / 4).copied().unwrap_or(0)
    }
    /// Deliver trace payload and return the number of byte-counter edges.
    /// Multiple edges may span a single delivery. No CSR acknowledges them.
    pub fn produce(&mut self, bytes: u64) -> u64 {
        let step = u64::from(self.word(CSR_BYTECNTVAL)) * 8;
        if !self.presence.is_present() || step == 0 {
            return 0;
        }
        let total = self.partial + bytes % step;
        self.partial = total % step;
        bytes / step + total / step
    }
}
impl DwordRegs for Model {
    fn read_dword(&mut self, _: &mut Ctx, o: usize) -> u32 {
        self.block
            .read(o)
            .unwrap_or_else(|| self.regs.get(o / 4).copied().unwrap_or(0))
    }
    fn write_dword(&mut self, cx: &mut Ctx, o: usize, v: u32) {
        if self.block.write(o, v) {
            return;
        }
        if self.ignore == Some(o) {
            self.ignore = None;
            return;
        }
        let f = self.cfg.features;
        let (ctrl, lo, hi) = if f.contains(Features::AO) {
            (AO_TIMESTAMPCTRL, AO_QDSSTIMEVAL0, AO_QDSSTIMEVAL1)
        } else {
            (CSR_TIMESTAMPCTRL, CSR_QDSSTIMEVAL0, CSR_QDSSTIMEVAL1)
        };
        if o == ctrl.offset && f.contains(Features::TIMESTAMP) {
            if v & 1 != 0 && self.word(ctrl) & 1 == 0 {
                let tick = self
                    .cfg
                    .epoch
                    .wrapping_add(ns_to_ticks(cx.now().as_nanos(), self.cfg.hz));
                self.regs[lo.offset / 4] = tick as u32;
                self.regs[hi.offset / 4] = (tick >> 32) as u32;
            }
        } else if o == CSR_BYTECNTVAL.offset && f.contains(Features::COUNT) {
            self.partial = 0;
        } else if !(f.contains(Features::EVENTS)
            && (CSR_STMEXTHWCTRL.offset..CSR_USBBAMCTRL.offset).contains(&o)
            || f.contains(Features::USB)
                && (o == CSR_USBBAMCTRL.offset || o == CSR_USBFLSHCTRL.offset)
            || !f.contains(Features::AO) && (CSR_ATID.offset..CSR_ATID.offset + 32).contains(&o))
        {
            return;
        }
        self.regs[o / 4] = v;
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
