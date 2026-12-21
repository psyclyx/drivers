//! Firmware view of the GS debug snapshot, including a shared DBGC window.
#![forbid(unsafe_code)]
pub mod lockup;
use exynos_snapshot::{quick, wire as w};
use hw::BusAddr;
use sim::{Ctx, Device, Presence, Width, regfile::DwordRegs};
/// Mappings provided to this firmware instance. Allocate the corresponding
/// regions on the simulator bus before any access.
#[derive(Debug, Copy, Clone, PartialEq, Eq)]
pub struct ModelConfig {
    /// Physical header base.
    pub header: BusAddr,
    /// Expected quick-dump directory or none.
    pub quick: Option<BusAddr>,
}
impl Default for ModelConfig {
    fn default() -> Self {
        Self {
            header: sim::DMA_BASE,
            quick: None,
        }
    }
}
/// Firmware activity or header damage.
#[derive(Debug, Copy, Clone, PartialEq, Eq)]
pub enum Injection {
    /// Post an early lockup status.
    Report(u8, u32),
    /// Simulate a damaged enable flag.
    Enabled(u32),
    /// Simulate a stale quick-dump address.
    Quick(BusAddr),
    /// Remove the uncached monitor window.
    Gone,
}
/// Bootloader observation made at a reset boundary.
#[derive(Debug, Copy, Clone, PartialEq, Eq)]
pub struct Boot {
    /// Total enabled DSS bytes.
    pub bytes: u64,
    /// Reason word.
    pub reason: u32,
    /// Firmware will see the scratch latch.
    pub requested: bool,
    /// Entries in the validated quick table.
    pub entries: usize,
}
/// Uncached header aperture and firmware reader. Quick-dump entries are
/// validated as records. They never cause a read from a payload address.
pub struct Model {
    cfg: ModelConfig,
    presence: Presence,
}
impl Default for Model {
    fn default() -> Self {
        Self::new(ModelConfig::default())
    }
}
impl Model {
    /// Set up firmware for the specified reservations.
    #[must_use]
    pub fn new(cfg: ModelConfig) -> Self {
        Self {
            cfg,
            presence: Presence::new(w::HEADER),
        }
    }
    /// Address contract.
    pub const fn config(&self) -> ModelConfig {
        self.cfg
    }
    /// Revoke only the monitor aperture.
    pub fn vanish(&mut self) {
        self.presence.vanish();
    }
    /// Update a firmware-owned word or inject a fault.
    pub fn inject(&mut self, cx: &mut Ctx, f: Injection) {
        let base = self.cfg.header;
        match f {
            Injection::Report(cpu, status) if usize::from(cpu) < w::CPUS => {
                cx.write_u32_le(base.offset(w::EHLD as u64 + 4 * u64::from(cpu)), status);
            }
            Injection::Report(..) => {}
            Injection::Quick(a) => cx.write_u64_le(base.offset(w::QD_ENTRY as u64), a.0),
            Injection::Enabled(v) => cx.write_u32_le(base.offset(w::ENABLED as u64), v),
            Injection::Gone => self.vanish(),
        }
    }
    fn count(&self, cx: &Ctx, ptr: u64) -> Option<usize> {
        let Some(expected) = self.cfg.quick else {
            return (ptr == 0).then_some(0);
        };
        if ptr != expected.0 {
            return None;
        }
        let mut names = Vec::new();
        for i in 0..quick::ENTRIES {
            let a = expected.offset((i * quick::ENTRY) as u64);
            let magic = cx.read_u32_le(a.offset(60));
            if magic == 0 {
                return (i != 0).then_some(i);
            }
            let mut name = [0; quick::NAME];
            cx.read(a, &mut name);
            let base = cx.read_u64_le(a.offset(40));
            let size = cx.read_u64_le(a.offset(48));
            if base == 0
                || size == 0
                || base.checked_add(size - 1).is_none()
                || cx.read_u64_le(a.offset(32)) == 0
                || magic != (w::MAGIC | i as u32)
                || name[0] == 0
                || !name.contains(&0)
                || names.contains(&name)
                || !matches!(cx.read_u32_le(a.offset(56)), quick::STRUCT | quick::BINARY)
            {
                return None;
            }
            names.push(name);
        }
        None
    }
    /// Inspect one publication. Reject stale addresses before any table access.
    #[must_use]
    pub fn boot(&self, cx: &Ctx) -> Option<Boot> {
        let base = self.cfg.header;
        let read = |offset: usize| cx.read_u32_le(base.offset(offset as u64));
        if read(w::ENABLED) != 1
            || read(w::VERSION) != w::REVISION
            || cx.read_u64_le(base.offset(w::PADDR as u64)) != base.0
        {
            return None;
        }
        let entries = self.count(cx, cx.read_u64_le(base.offset(w::QD_ENTRY as u64)))?;
        Some(Boot {
            bytes: cx.read_u64_le(base),
            reason: read(w::REASON),
            requested: read(w::SCRATCH) == w::SCRATCH_SIGN,
            entries,
        })
    }
}
impl DwordRegs for Model {
    fn read_dword(&mut self, cx: &mut Ctx, o: usize) -> u32 {
        cx.read_u32_le(self.cfg.header.offset(o as u64))
    }
    fn write_dword(&mut self, cx: &mut Ctx, o: usize, v: u32) {
        cx.write_u32_le(self.cfg.header.offset(o as u64), v);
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
