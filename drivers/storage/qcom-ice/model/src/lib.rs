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
pub const SIZE: usize = 0x1_8000;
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
    /// Self-test word of the key manager slave, if the engine has one.
    pub key_manager: Option<u32>,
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
            key_manager: None,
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
    /// The secure monitor refuses the next slot change.
    Refuse,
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
    refuse: bool,
    km: KeyManager,
}

/// Key manager slave state. Slots are numbered as firmware sees them.
#[derive(Clone, Debug, Default)]
struct KeyManager {
    legacy: bool,
    control: u32,
    grants: [u32; r::BBAC_WORDS],
    stale_response: bool,
    config: Vec<u32>,
    keys: Vec<u8>,
}

impl KeyManager {
    fn reset() -> Self {
        Self {
            legacy: true,
            control: 7,
            stale_response: true,
            config: vec![0; r::CRYPTOCFG_SLOTS],
            ..Self::default()
        }
    }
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
            refuse: false,
            km: KeyManager::reset(),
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
            Fault::Refuse => self.refuse = true,
        }
    }
    /// Resolve persistent test faults.
    pub fn clear_faults(&mut self) {
        self.stuck = false;
        self.error = 0;
        self.drop_advanced = false;
        self.refuse = false;
    }
    /// Secure monitor call `ICE_CONFIG`: unwrap a key into the pair at
    /// `slot`. Refused unless the slave is open to firmware and the crypto
    /// configuration that uses the pair is disarmed.
    pub fn program(&mut self, slot: u8) -> bool {
        let granted = self.km.grants[usize::from(slot) / 32] >> (slot % 32) & 1 != 0;
        let armed = logical(slot).is_some_and(|i| self.km.config[i] >> 31 != 0);
        if core::mem::take(&mut self.refuse)
            || self.cfg.key_manager.is_none()
            || self.km.legacy
            || self.km.control != 6
            || self.km.stale_response
            || !granted
            || armed
        {
            return false;
        }
        self.km.keys.retain(|&k| k != slot);
        self.km.keys.push(slot);
        true
    }
    /// Secure monitor call `ICE_CLEAR`.
    pub fn clear(&mut self, slot: u8) -> bool {
        if core::mem::take(&mut self.refuse) || self.km.legacy {
            return false;
        }
        self.km.keys.retain(|&k| k != slot);
        true
    }
    /// A descriptor naming `slot` finds an armed configuration for this
    /// size mask and a key behind it.
    pub fn bound(&self, slot: u8, size_mask: u8) -> bool {
        let slot = usize::from(slot);
        self.km.config.get(slot) == Some(&(0x8000_0300 | u32::from(size_mask)))
            && self.km.keys.iter().any(|&k| logical(k) == Some(slot))
    }
    /// Reset with the storage controller, retaining injected faults.
    pub fn reset(&mut self) {
        self.advanced = self.cfg.advanced;
        self.mask = self.cfg.mask;
        self.status = 0;
        self.at = None;
        self.km = KeyManager::reset();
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

// The model has key manager 2.1, with no reserved slots.
fn logical(slot: u8) -> Option<usize> {
    let i = usize::from(slot / 2);
    (slot.is_multiple_of(2) && i < r::CRYPTOCFG_SLOTS).then_some(i)
}

impl IceModel {
    fn km_read(&self, off: usize, health: u32) -> u32 {
        if off == r::ICE_REGS_CONTROL.offset {
            u32::from(self.km.legacy)
        } else if off == r::HWKM_IPCAT_VERSION.offset {
            0x0201_0000
        } else if off == r::HWKM_TZ_KM_CTL.offset {
            self.km.control
        } else if off == r::HWKM_TZ_KM_STATUS.offset && !self.km.legacy {
            // The slave is not visible in legacy mode.
            health
        } else {
            0
        }
    }
    fn km_write(&mut self, off: usize, v: u32) {
        let table = r::LUT_KEYS_CRYPTOCFG_R16.offset;
        let grants = r::HWKM_BANK0_BBAC.offset;
        if off == r::ICE_REGS_CONTROL.offset {
            self.km.legacy = v & r::LEGACY_MODE != 0;
        } else if off == r::HWKM_TZ_KM_CTL.offset {
            self.km.control = v;
        } else if off == r::HWKM_BANK0_BANKN_IRQ_STATUS.offset {
            self.km.stale_response &= v & r::RSP_FIFO_CLEAR == 0;
        } else if (grants..grants + 4 * r::BBAC_WORDS).contains(&off) {
            self.km.grants[(off - grants) / 4] = v;
        } else if (table..table + r::CRYPTOCFG_SLOTS * r::CRYPTOCFG_STRIDE).contains(&off)
            && (off - table).is_multiple_of(r::CRYPTOCFG_STRIDE)
        {
            self.km.config[(off - table) / r::CRYPTOCFG_STRIDE] = v;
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
        } else if let Some(health) = self.cfg.key_manager {
            self.km_read(off, health)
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
        if self.cfg.key_manager.is_some() {
            self.km_write(off, v);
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
