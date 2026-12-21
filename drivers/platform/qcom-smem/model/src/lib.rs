//! TCSR arbitration model and bootloader SMEM layouts.
#![forbid(unsafe_code)]
use qcom_smem::regs::OWNER;
use sim::{Ctx, Device, Presence, Width, regfile::DwordRegs};
pub mod firmware;
/// TCSR reset state.
#[derive(Clone, Copy, Debug, Default)]
pub struct ModelConfig {
    /// An existing lock owner, or zero.
    pub owner: u32,
    /// Number of owner reads before an initial holder releases. Zero holds
    /// the initial owner indefinitely.
    pub busy_reads: u32,
}
/// Arbitration faults.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Fault {
    /// A peer wins the race between the initial read and claim.
    Race(u32),
    /// Ownership changes after a successful acquisition.
    Lost(u32),
}
/// One hardware lock word.
pub struct Model {
    cfg: ModelConfig,
    presence: Presence,
    fault: Option<Fault>,
    count: u32,
    /// Currently held value.
    pub owner: u32,
    /// Number of writes releasing the slot.
    pub releases: usize,
}
impl Model {
    /// Start in the configured ownership state.
    pub fn new(cfg: ModelConfig) -> Self {
        Self {
            cfg,
            presence: Presence::new(4),
            owner: cfg.owner,
            count: cfg.busy_reads,
            releases: 0,
            fault: None,
        }
    }
    /// Get the reset parameters.
    pub const fn config(&self) -> ModelConfig {
        self.cfg
    }
    /// Inject an arbitration fault.
    pub fn inject(&mut self, fault: Fault) {
        self.fault = Some(fault);
    }
    /// Remove the hardware lock.
    pub fn vanish(&mut self) {
        self.presence.vanish();
    }
}
impl Default for Model {
    fn default() -> Self {
        Self::new(ModelConfig::default())
    }
}
impl DwordRegs for Model {
    fn read_dword(&mut self, _: &mut Ctx, o: usize) -> u32 {
        if o != OWNER.offset {
            return u32::MAX;
        }
        let owner = self.owner;
        if self.count != 0 {
            self.count -= 1;
            if self.count == 0 {
                self.owner = 0;
            }
        }
        if let Some(Fault::Lost(peer)) = self.fault
            && owner != 0
        {
            self.owner = peer;
            self.fault = None;
        }
        owner
    }
    fn write_dword(&mut self, _: &mut Ctx, o: usize, v: u32) {
        if o == OWNER.offset {
            if v == 0 {
                self.owner = 0;
                self.releases += 1;
            } else if self.owner == 0 {
                if let Some(Fault::Race(peer)) = self.fault {
                    self.owner = peer;
                    self.fault = None;
                    self.count = 2;
                } else {
                    self.owner = v;
                }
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
        false
    }
}
