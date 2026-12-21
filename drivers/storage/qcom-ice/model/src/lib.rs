//! Register model for the Qualcomm inline engine. The standalone
//! aperture puts ICE at zero and the host CCAP array at [`HOST`].
//! A UFSHCI or CQHCI model can embed [`IceModel`] and use
//! [`IceModel::host_word`] for the host-facing capability table.
//!
//! This models the transport of crypto metadata. There are no keys
//! and no payload transformation.

#![forbid(unsafe_code)]

use core::time::Duration;
use hw::{Instant, time::us};
use qcom_ice::regs as r;
use sim::{Ctx, Device, Presence, Width, regfile::DwordRegs};

/// Extent of the engine's non-secure window.
pub const SIZE: usize = 0x2000;
/// Standalone model's host-controller window.
pub const HOST: usize = SIZE;

/// Hardware and host properties.
#[derive(Clone, Debug, PartialEq, Eq)]
pub struct ModelConfig {
    /// ICE major, minor, step.
    pub version: u32,
    /// Fuse readout on revisions that expose it.
    pub fuses: u32,
    /// Built-in self-test duration.
    pub bist: Duration,
    /// Mask reset value. All bits set is legal.
    pub mask: u32,
    /// Advanced settings that must survive configure.
    pub advanced: u32,
    /// Number of slots minus one.
    pub config_count: u8,
    /// Configuration table pointer in 256-byte units.
    pub table: u8,
    /// Raw CRYPTOCAP words.
    pub capabilities: Vec<u32>,
}

impl Default for ModelConfig {
    fn default() -> Self {
        Self {
            version: 0x0301_0002,
            fuses: 0,
            bist: us(120),
            mask: u32::MAX,
            advanced: 0x80,
            config_count: 15,
            table: 8,
            capabilities: vec![0x0003_0102, 0x0003_0900],
        }
    }
}

/// Device-side faults and asynchronous stream errors.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Fault {
    /// Ignore the next advanced-control write.
    DropAdvanced,
    /// Self-test never finishes.
    Stuck,
    /// Self-test completes with a failure syndrome.
    Bist(u16),
    /// Latch error bits on the interrupt line.
    Irq(u16),
}

/// ICE with one non-secure interrupt.
pub struct IceModel {
    cfg: ModelConfig,
    presence: Presence,
    advanced: u32,
    mask: u32,
    status: u32,
    at: Option<Instant>,
    drop_advanced: bool,
    stuck: bool,
    error: u16,
}

impl IceModel {
    /// Reset state.
    pub fn new(cfg: ModelConfig) -> Self {
        Self {
            advanced: cfg.advanced,
            mask: cfg.mask,
            cfg,
            presence: Presence::new(HOST + 0x500),
            status: 0,
            at: None,
            drop_advanced: false,
            stuck: false,
            error: 0,
        }
    }
    /// Static device properties.
    pub const fn config(&self) -> &ModelConfig {
        &self.cfg
    }
    /// Raise a fault.
    pub fn inject(&mut self, f: Fault) {
        match f {
            Fault::DropAdvanced => self.drop_advanced = true,
            Fault::Stuck => self.stuck = true,
            Fault::Bist(v) => self.error = v,
            Fault::Irq(v) => self.status |= u32::from(v),
        }
    }
    /// Resolve persistent test faults.
    pub fn clear_faults(&mut self) {
        self.stuck = false;
        self.error = 0;
        self.drop_advanced = false;
    }
    /// Reset with the storage controller, retaining injected faults.
    pub fn reset(&mut self) {
        self.advanced = self.cfg.advanced;
        self.mask = self.cfg.mask;
        self.status = 0;
        self.at = None;
    }
    /// Simulate removal of this aperture.
    pub fn vanish(&mut self) {
        self.presence.vanish();
    }
    /// Advanced-control register.
    pub const fn advanced(&self) -> u32 {
        self.advanced
    }
    /// Interrupt mask.
    pub const fn mask(&self) -> u32 {
        self.mask
    }
    /// Unfiltered pending status.
    pub const fn status(&self) -> u32 {
        self.status
    }
    /// Whether the engine completed its self-test and can accept host traffic.
    pub fn ready(&self, now: Instant) -> bool {
        self.presence.is_present() && self.bist(now) == 0
    }
    fn bist(&self, now: Instant) -> u32 {
        if self.stuck || self.at.is_none_or(|end| end > now) {
            0xa000_0000
        } else {
            u32::from(self.error)
        }
    }
    /// Read a word at a host-relative offset.
    pub fn host_word(&self, off: usize) -> u32 {
        if !self.presence.is_present() {
            return u32::MAX;
        }
        let count = self.cfg.capabilities.len().min(255);
        match off {
            0x100 => u32::from_le_bytes([count as u8, self.cfg.config_count, 0, self.cfg.table]),
            0x104..=0x4fc if (off - 0x104) / 4 < count => self.cfg.capabilities[(off - 0x104) / 4],
            _ => 0,
        }
    }
}

impl DwordRegs for IceModel {
    fn read_dword(&mut self, cx: &mut Ctx, off: usize) -> u32 {
        if off >= HOST {
            return self.host_word(off - HOST);
        }
        if off == r::ICE_REGS_VERSION.offset {
            self.cfg.version
        } else if off == r::ICE_REGS_FUSE_SETTING.offset {
            self.cfg.fuses
        } else if off == r::ICE_REGS_ADVANCED_CONTROL.offset {
            self.advanced
        } else if off == r::ICE_REGS_NON_SEC_IRQ_MASK.offset {
            self.mask
        } else if off == r::ICE_REGS_NON_SEC_IRQ_STTS.offset {
            self.status
        } else if off == r::ICE_REGS_BIST_STATUS.offset {
            self.bist(cx.now())
        } else {
            0
        }
    }
    fn write_dword(&mut self, cx: &mut Ctx, off: usize, v: u32) {
        if off == r::ICE_REGS_ADVANCED_CONTROL.offset {
            if self.drop_advanced {
                self.drop_advanced = false;
                return;
            }
            self.advanced = v;
            if v & 0x0d80_7100 == 0x0d80_7100 {
                self.at = Some(cx.now() + self.cfg.bist);
            }
        }
        if off == r::ICE_REGS_NON_SEC_IRQ_MASK.offset {
            self.mask = v;
        }
        if off == r::ICE_REGS_NON_SEC_IRQ_CLR.offset {
            self.status &= !v;
        }
    }
}

impl Device for IceModel {
    fn mmio_read(&mut self, cx: &mut Ctx, off: usize, w: Width) -> u64 {
        self.presence
            .guard(off, w)
            .unwrap_or_else(|| self.read_dwords(cx, off, w))
    }
    fn mmio_write(&mut self, cx: &mut Ctx, off: usize, w: Width, v: u64) {
        if self.presence.accepts(off, w) {
            self.write_dwords(cx, off, w, v);
        }
    }
    fn irq_asserted(&self) -> bool {
        self.presence.is_present() && self.status & !self.mask != 0
    }
}
