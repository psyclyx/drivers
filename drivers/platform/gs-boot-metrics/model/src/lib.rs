//! Firmware-owned timing table on a non-secure SRAM aperture.
#![forbid(unsafe_code)]
use gs_boot_metrics::regs::{BOOT_METRICS_MAX, INDEX, MAXIMUM, METRIC};
use sim::{Ctx, Device, Presence, Width, regfile::DwordRegs};

/// Largest table including its two-word header.
pub const BYTES: usize = METRIC.offset + 4 * BOOT_METRICS_MAX;

/// Firmware header and SRAM placement.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct ModelConfig {
    /// Record position.
    pub offset: usize,
    /// Initial write index.
    pub index: u32,
    /// Advertised capacity.
    pub maximum: u32,
}

impl Default for ModelConfig {
    fn default() -> Self {
        Self {
            offset: 0,
            index: 0,
            maximum: BOOT_METRICS_MAX as u32,
        }
    }
}
/// One firmware update immediately after the specified word is read.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Fault {
    /// Change the producer's index.
    Index,
    /// Change the number of slots.
    Maximum,
    /// Change the given slot, including a zero terminator.
    Entry(usize),
}

/// In-memory record with independent firmware write access.
pub struct Model {
    presence: Presence,
    cfg: ModelConfig,
    index: u32,
    maximum: u32,
    entries: [u32; BOOT_METRICS_MAX],
    change: Option<Fault>,
}
impl Default for Model {
    fn default() -> Self {
        Self::new(ModelConfig::default())
    }
}
impl Model {
    /// Start with zeroed entries.
    #[must_use]
    pub fn new(cfg: ModelConfig) -> Self {
        Self {
            presence: Presence::new(cfg.offset.saturating_add(BYTES)),
            cfg,
            index: cfg.index,
            maximum: cfg.maximum,
            entries: [0; BOOT_METRICS_MAX],
            change: None,
        }
    }
    /// Boot-time configuration.
    #[must_use]
    pub const fn config(&self) -> ModelConfig {
        self.cfg
    }
    /// Replace the table as a firmware writer would.
    pub fn publish(&mut self, entries: &[u32]) -> bool {
        if entries.len() > self.entries.len() {
            return false;
        }
        self.entries.fill(0);
        self.entries[..entries.len()].copy_from_slice(entries);
        self.index = entries.len() as u32;
        true
    }
    /// Schedule a one-shot concurrent firmware update.
    pub fn inject(&mut self, fault: Fault) {
        self.change = Some(fault);
    }
    /// Disconnect the mapped region.
    pub fn vanish(&mut self) {
        self.presence.vanish();
    }
}
impl DwordRegs for Model {
    fn read_dword(&mut self, _: &mut Ctx, offset: usize) -> u32 {
        let Some(off) = offset.checked_sub(self.cfg.offset) else {
            return 0;
        };
        let (field, fault) = if off == INDEX.offset {
            (&mut self.index, Fault::Index)
        } else if off == MAXIMUM.offset {
            (&mut self.maximum, Fault::Maximum)
        } else if off >= METRIC.offset {
            let i = (off - METRIC.offset) / 4;
            let Some(entry) = self.entries.get_mut(i) else {
                return u32::MAX;
            };
            (entry, Fault::Entry(i))
        } else {
            return 0;
        };
        let before = *field;
        if self.change == Some(fault) {
            *field ^= 1;
            self.change = None;
        }
        before
    }
    fn write_dword(&mut self, _: &mut Ctx, _: usize, _: u32) {}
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
