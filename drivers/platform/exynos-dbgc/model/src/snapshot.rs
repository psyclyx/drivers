//! The uncached debug snapshot header observed by the ELD plugin.
use exynos_dbgc::ehld::snapshot::{CORE_EHLD_STAT, CORE_PMU_VAL, CPUS, HANDLED};
use sim::{Ctx, Device, Presence, Width, regfile::DwordRegs};
/// Initial progress words and pending statuses.
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq)]
pub struct ModelConfig {
    /// CPU samples.
    pub progress: [u32; CPUS],
    /// Firmware status words.
    pub status: [u32; CPUS],
}
/// Firmware status publication or host mapping loss.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Injection {
    /// Report an event for one CPU.
    Report(u8, u32),
    /// Revoke the header.
    Gone,
}
/// Monitor words shared with the host.
pub struct Snapshot {
    cfg: ModelConfig,
    presence: Presence,
    /// Live header.
    pub words: ModelConfig,
    /// Successful host acknowledgements.
    pub acknowledgements: Vec<(usize, u32)>,
    /// No unexpected addresses or destructive status writes.
    pub valid: bool,
}
impl Default for Snapshot {
    fn default() -> Self {
        Self::new(ModelConfig::default())
    }
}
impl Snapshot {
    /// Construct a header with pending observations.
    #[must_use]
    pub fn new(cfg: ModelConfig) -> Self {
        Self {
            cfg,
            presence: Presence::new(CORE_EHLD_STAT.offset + CPUS * 4),
            words: cfg,
            acknowledgements: Vec::new(),
            valid: true,
        }
    }
    /// Initial layout.
    pub const fn config(&self) -> ModelConfig {
        self.cfg
    }
    /// Queue a lockup or lose access to the header.
    pub fn inject(&mut self, f: Injection) {
        match f {
            Injection::Report(cpu, v) => self.words.status[usize::from(cpu)] = v,
            Injection::Gone => self.vanish(),
        }
    }
    /// Permanently remove the status page.
    pub fn vanish(&mut self) {
        self.presence.vanish();
    }
}
fn index(offset: usize, base: usize) -> Option<usize> {
    offset
        .checked_sub(base)
        .filter(|&n| n < CPUS * 4 && n.is_multiple_of(4))
        .map(|n| n / 4)
}
impl DwordRegs for Snapshot {
    fn read_dword(&mut self, _: &mut Ctx, o: usize) -> u32 {
        if let Some(i) = index(o, CORE_EHLD_STAT.offset) {
            self.words.status[i]
        } else if let Some(i) = index(o, CORE_PMU_VAL.offset) {
            self.words.progress[i]
        } else {
            self.valid = false;
            u32::MAX
        }
    }
    fn write_dword(&mut self, _: &mut Ctx, o: usize, v: u32) {
        if let Some(i) = index(o, CORE_EHLD_STAT.offset) {
            let before = self.words.status[i];
            self.valid &= before != 0 && before & HANDLED == 0 && v == before | HANDLED;
            self.words.status[i] = v;
            self.acknowledgements.push((i, before));
        } else if let Some(i) = index(o, CORE_PMU_VAL.offset) {
            self.words.progress[i] = v;
        } else {
            self.valid = false;
        }
    }
}
impl Device for Snapshot {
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
