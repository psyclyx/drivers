//! CoreSight link apertures and ATB port gating.
#![forbid(unsafe_code)]
use coresight_link::regs::{
    FUNNEL_FUNCTL, FUNNEL_PRICTL, REPLICATOR_IDFILTER0, REPLICATOR_IDFILTER1,
};
use coresight_model::{Management, ModelConfig as ManagementConfig};
use hw::AmbaId;
use sim::{Ctx, Device, Presence, Width, regfile::DwordRegs};
/// Link layout and reset values.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct ModelConfig {
    /// Common CoreSight management registers.
    pub management: ManagementConfig,
    /// An eight-input funnel when set, two-output replicator otherwise.
    pub funnel: bool,
    /// Initial control and priority, or two ID filter fields.
    pub reset: [u32; 2],
}

impl ModelConfig {
    /// Standard dynamic funnel.
    pub fn funnel() -> Self {
        Self {
            management: ManagementConfig::default(),
            funnel: true,
            reset: [0; 2],
        }
    }
    /// Dynamic replicator resetting to pass-through.
    pub fn replicator() -> Self {
        Self {
            management: ManagementConfig {
                pid: AmbaId(0x000b_b909),
                ..ManagementConfig::default()
            },
            funnel: false,
            reset: [0; 2],
        }
    }
}
/// Link-level fault.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Fault {
    /// Ignore the next link-specific control write.
    Ignore,
    /// Clear claim tags and restore power-on values.
    PowerLoss,
    /// Replace enabled ports behind the driver's back.
    Change(u8),
    /// Disturb claim ownership or the software lock.
    Management(coresight_model::Fault),
}

/// One dynamic funnel or replicator.
pub struct Model {
    presence: Presence,
    cfg: ModelConfig,
    /// CoreSight software lock and ownership.
    pub block: Management,
    words: [u32; 2],
    ignore: bool,
}
impl Model {
    /// Create a stand-alone link.
    pub const fn new(cfg: ModelConfig) -> Self {
        Self {
            presence: Presence::new(4096),
            cfg,
            block: Management::new(cfg.management),
            words: cfg.reset,
            ignore: false,
        }
    }
    /// Original register layout.
    pub const fn config(&self) -> ModelConfig {
        self.cfg
    }
    /// Disrupt the link or simulate a power cycle.
    pub fn inject(&mut self, fault: Fault) {
        match fault {
            Fault::Ignore => self.ignore = true,
            Fault::PowerLoss => {
                self.block.reset();
                self.words = self.cfg.reset;
                self.ignore = false;
            }
            Fault::Change(v) if self.cfg.funnel => {
                self.words[0] = (self.words[0] & !0xff) | u32::from(v);
            }
            Fault::Change(v) => {
                for (i, w) in self.words.iter_mut().enumerate() {
                    *w = if v & (1 << i) == 0 { 255 } else { 0 };
                }
            }
            Fault::Management(f) => self.block.inject(f),
        }
    }
    /// Disconnect the link.
    pub fn vanish(&mut self) {
        self.presence.vanish();
    }
    /// Enabled funnel inputs or unfiltered replicator outputs.
    pub fn enabled(&self) -> u8 {
        if self.cfg.funnel {
            self.words[0] as u8
        } else {
            u8::from(self.words[0] == 0) | u8::from(self.words[1] == 0) << 1
        }
    }
    /// Current hardware control words.
    pub const fn words(&self) -> [u32; 2] {
        self.words
    }
    /// Output mask reached by an incoming stream.
    pub fn outputs(&self, input: u8) -> u8 {
        if !self.presence.is_present() {
            return 0;
        }
        if self.cfg.funnel {
            u8::from(input < 8 && self.enabled() & (1 << input) != 0)
        } else if input == 0 {
            self.enabled()
        } else {
            0
        }
    }
}
impl DwordRegs for Model {
    fn read_dword(&mut self, _: &mut Ctx, o: usize) -> u32 {
        self.block
            .read(o)
            .unwrap_or_else(|| self.words.get(o / 4).copied().unwrap_or(0))
    }
    fn write_dword(&mut self, _: &mut Ctx, o: usize, v: u32) {
        if self.block.write(o, v) || core::mem::take(&mut self.ignore) {
            return;
        }
        if self.cfg.funnel {
            if o == FUNNEL_FUNCTL.offset {
                self.words[0] = v;
            } else if o == FUNNEL_PRICTL.offset && self.enabled() == 0 {
                self.words[1] = v & 0x00ff_ffff;
            }
        } else if o == REPLICATOR_IDFILTER0.offset {
            self.words[0] = v & 255;
        } else if o == REPLICATOR_IDFILTER1.offset {
            self.words[1] = v & 255;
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
