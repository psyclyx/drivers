//! Titan CPAS model. Independent camera power handshakes,
//! arbitration registers and a one-record slave error logger.
#![forbid(unsafe_code)]
#![warn(missing_docs)]

pub mod v1080;

use core::time::Duration;
use hw::{Instant, Reg, time::us};
use qcom_cpas::regs as r;
use sim::{Ctx, Device, Presence, Width, regfile::DwordRegs};

/// Synthetic TOP aperture, above the modeled camera NoC.
pub const TOP_BASE: usize = 0x6000;
/// Combined aperture including TOP.
pub const SIZE: usize = TOP_BASE + 0x1000;

/// Hardware identity and power timing.
#[derive(Debug, Clone, Copy)]
pub struct ModelConfig {
    /// Camera revision register.
    pub camera: u32,
    /// CPAS revision register.
    pub cpas: u32,
    /// Uninterpreted capability bits.
    pub features: u32,
    /// Read-only TFE2 disable word at TOP + 0xfe8.
    pub tfe2_disable: u32,
    /// Read-only TFE2 IPP disable word at TOP + 0xfe4.
    pub pixel_disable: u32,
    /// Initially powered and accepting data.
    pub active: bool,
    /// Delay between QREQN low and QACCEPTN low.
    pub idle: Duration,
}
impl Default for ModelConfig {
    fn default() -> Self {
        Self {
            camera: 0x0005_0405,
            cpas: 0x1001_0000,
            features: 0,
            tfe2_disable: 0,
            pixel_disable: 0,
            active: true,
            idle: us(500),
        }
    }
}

/// Sticky faults and one-shot error reports.
#[derive(Debug, Clone, Copy)]
pub enum Fault {
    /// Remain active after a request to stop.
    Stuck,
    /// Raise QDENY on completion.
    Deny,
    /// Ignore sideband enable.
    Discard,
    /// Latch eight logger words if no report is pending.
    Slave([u32; 8]),
    /// Remove sticky faults.
    Recover,
}

/// Combined TOP and camera NoC model.
pub struct CpasModel {
    cfg: ModelConfig,
    regs: Vec<u32>,
    presence: Presence,
    idle: Option<Instant>,
    stuck: bool,
    deny: bool,
    discard: bool,
    requests: u64,
}

impl CpasModel {
    /// Create a camera NoC with no errors pending.
    #[must_use]
    pub fn new(cfg: ModelConfig) -> Self {
        let mut m = Self {
            cfg,
            regs: vec![0; SIZE / 4],
            presence: Presence::new(SIZE),
            idle: None,
            stuck: false,
            deny: false,
            discard: false,
            requests: 0,
        };
        m.power(cfg.active);
        m
    }
    /// Hardware identity and timing.
    #[must_use]
    pub const fn config(&self) -> &ModelConfig {
        &self.cfg
    }
    /// Simulate external power and clock initialization.
    pub fn power(&mut self, active: bool) {
        self.idle = None;
        self.regs.fill(0);
        for (r, v) in [
            (r::CAMERA, self.cfg.camera),
            (r::CPAS, self.cfg.cpas),
            (r::CAPABILITIES, self.cfg.features),
            (r::TFE2_DISABLE, self.cfg.tfe2_disable),
            (r::TFE2_PIXEL_DISABLE, self.cfg.pixel_disable),
            (r::Q_CTRL, u32::from(active)),
            (r::Q_STATUS, u32::from(active)),
        ] {
            self.regs[(TOP_BASE + r.offset) / 4] = v;
        }
    }
    /// Remove device mappings.
    pub fn vanish(&mut self) {
        self.presence.vanish();
    }
    /// Inject a sticky fault or raise a slave event.
    pub fn inject(&mut self, f: Fault) {
        match f {
            Fault::Stuck => self.stuck = true,
            Fault::Deny => self.deny = true,
            Fault::Discard => self.discard = true,
            Fault::Recover => {
                self.stuck = false;
                self.deny = false;
                self.discard = false;
            }
            Fault::Slave(words) => {
                if self.word(r::ERR_VALID) & 1 == 0 {
                    let start = r::ERR_LOG.offset / 4;
                    self.regs[start..start + 8].copy_from_slice(&words);
                    self.regs[r::ERR_VALID.offset / 4] = 1;
                }
                self.regs[r::SBM_STATUS.offset / 4] |= 1;
            }
        }
    }
    /// Raw camera NoC register inspection.
    #[must_use]
    pub fn word(&self, r: Reg<u32>) -> u32 {
        self.regs[r.offset / 4]
    }
    /// QACCEPTN and QDENY bits.
    #[must_use]
    pub fn channel(&self) -> u32 {
        self.regs[(TOP_BASE + r::Q_STATUS.offset) / 4]
    }
    /// Number of quiescence requests.
    #[must_use]
    pub const fn requests(&self) -> u64 {
        self.requests
    }
}
impl DwordRegs for CpasModel {
    fn read_dword(&mut self, _: &mut Ctx, off: usize) -> u32 {
        self.regs[off / 4]
    }
    fn write_dword(&mut self, cx: &mut Ctx, off: usize, v: u32) {
        if off >= TOP_BASE {
            if off == TOP_BASE + r::Q_CTRL.offset && v == 0 {
                self.requests = self.requests.saturating_add(1);
                self.regs[off / 4] = 0;
                self.idle = (!self.stuck).then_some(cx.now() + self.cfg.idle);
            }
        } else if off == r::SBM_CLEAR.offset {
            self.regs[r::SBM_STATUS.offset / 4] &= !v;
        } else if off == r::ERR_CLEAR.offset {
            if v & 1 != 0 {
                self.regs[r::ERR_VALID.offset / 4] = 0;
                let start = r::ERR_LOG.offset / 4;
                self.regs[start..start + 8].fill(0);
            }
        } else if !(off == r::SBM_ENABLE.offset && self.discard) {
            self.regs[off / 4] = v;
        }
    }
}
impl Device for CpasModel {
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
        let at = self.idle?;
        if at > cx.now() {
            return Some(at);
        }
        self.idle = None;
        self.regs[(TOP_BASE + r::Q_STATUS.offset) / 4] = if self.deny { 3 } else { 0 };
        None
    }
    fn irq_asserted(&self) -> bool {
        self.presence.is_present() && self.word(r::SBM_STATUS) & self.word(r::SBM_ENABLE) & 1 != 0
    }
}
