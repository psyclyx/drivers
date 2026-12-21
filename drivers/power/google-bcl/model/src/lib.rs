//! Model of one powered divider bank. PMU and SYSREG are separate providers.
#![forbid(unsafe_code)]
use google_bcl::{
    Domain, Profile, Ratios,
    regs::{
        CLKOUT, CPU_STATUS, FILTER, GRAPHICS_STATUS, HEAVY, LIGHT, LITTLE_STATUS, STEP, TPU_STATUS,
    },
};
use hw::Reg;
use sim::{Ctx, Device, Presence, Width, regfile::DwordRegs};
/// Settings for a dual-ratio bank. Values are synthetic.
pub const PROFILE: Profile = Profile {
    step: 0x302,
    output: Some(0x45),
    ratios: Ratios::Dual {
        heavy: 7,
        light: 3,
        filter: Some(0x93),
    },
};
/// Hardware inputs at attach.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct ModelConfig {
    /// Bank layout.
    pub domain: Domain,
    /// Initial divider word.
    pub step: u32,
    /// Gating input.
    pub powered: bool,
}
impl Default for ModelConfig {
    fn default() -> Self {
        Self {
            domain: Domain::Tpu,
            step: 1,
            powered: true,
        }
    }
}
/// Runtime controls.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Injection {
    /// Power transition. Loss of power destroys programmed registers.
    Power(bool),
    /// Change the read-only hardware status input.
    Status(u32),
    /// Ignore the next write to the indicated offset.
    Drop(usize),
}
/// MMIO bank. An access while gated or to an undefined offset is a test failure.
pub struct Model {
    cfg: ModelConfig,
    presence: Presence,
    powered: bool,
    dropped: Option<usize>,
    status: u32,
    regs: [u32; 0x60 / 4],
    /// Accepted writes.
    pub writes: Vec<(usize, u32)>,
}
impl Default for Model {
    fn default() -> Self {
        Self::new(ModelConfig::default())
    }
}
impl Model {
    /// Create the supplied bank.
    pub fn new(cfg: ModelConfig) -> Self {
        let mut regs = [0; 0x60 / 4];
        regs[(STEP.offset - 0x800) / 4] = cfg.step;
        Self {
            cfg,
            presence: Presence::new(0x1000),
            powered: cfg.powered,
            dropped: None,
            status: 0,
            regs,
            writes: Vec::new(),
        }
    }
    /// Original settings.
    pub const fn config(&self) -> ModelConfig {
        self.cfg
    }
    /// Permanently remove the device.
    pub fn vanish(&mut self) {
        self.presence.vanish();
    }
    /// Set an external input.
    pub fn inject(&mut self, event: Injection) {
        match event {
            Injection::Power(on) => {
                self.powered = on;
                if !on {
                    self.regs.fill(0);
                    self.status = 0;
                }
            }
            Injection::Status(v) => self.status = v,
            Injection::Drop(o) => self.dropped = Some(o),
        }
    }
    fn status_reg(&self) -> usize {
        match self.cfg.domain {
            Domain::Little => LITTLE_STATUS,
            Domain::Middle | Domain::Big => CPU_STATUS,
            Domain::Tpu => TPU_STATUS,
            Domain::Graphics => GRAPHICS_STATUS,
            Domain::Aurora => FILTER,
        }
        .offset
    }
    fn index(&self, o: usize) -> usize {
        assert!(
            o == STEP.offset
                || o == CLKOUT.offset
                || (o == FILTER.offset && self.cfg.domain != Domain::Aurora)
                || ((o == HEAVY.offset || o == LIGHT.offset)
                    && !matches!(self.cfg.domain, Domain::Little | Domain::Aurora))
        );
        (o - 0x800) / 4
    }
    /// Inspect a configuration word.
    pub fn peek(&self, r: Reg<u32>) -> u32 {
        self.regs[self.index(r.offset)]
    }
}
impl DwordRegs for Model {
    fn read_dword(&mut self, _: &mut Ctx, o: usize) -> u32 {
        assert!(self.powered);
        if o == self.status_reg() {
            return self.status;
        }
        self.regs[self.index(o)]
    }
    fn write_dword(&mut self, _: &mut Ctx, o: usize, v: u32) {
        assert!(self.powered);
        assert_ne!(o, self.status_reg());
        let i = self.index(o);
        if self.dropped == Some(o) {
            self.dropped = None;
            return;
        }
        self.writes.push((o, v));
        self.regs[i] = v;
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
