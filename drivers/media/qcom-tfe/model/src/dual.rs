//! Coupled frontend model. Two consecutive synthetic apertures
//! independently decode their camera and bus registers. The slave arms
//! its shadow update before the master. A composite interrupt requires
//! both stripe writes, and either side can fail independently.

use crate::{Fault, Outcome, Payload, SIZE, TfeModel};
use hw::{DmaBuffer, Instant};
use qcom_tfe::{Path, dual::Side, regs as r};
use sim::{Ctx, Device, Width};

/// Two physical TFE indices and independent reset and revision parameters.
#[derive(Debug, Clone, Copy)]
pub struct ModelConfig {
    /// Local indices in left, right order.
    pub indices: [u8; 2],
    /// TFE timing and identification.
    pub engines: [crate::ModelConfig; 2],
}
impl Default for ModelConfig {
    fn default() -> Self {
        Self {
            indices: [0, 1],
            engines: [crate::ModelConfig::default(); 2],
        }
    }
}

/// Rejected inter-frontend handshake.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum Error {
    /// Invalid hardware pair or wrong reciprocal selector.
    Index,
    /// Group masks or master/slave ownership disagree.
    Groups,
    /// Master issued first or strobe masks disagree.
    Update,
    /// A second stripe arrived before the matching first peer.
    Overrun,
}

/// Composite device. Removal is delegated to each model's own Presence.
pub struct Model {
    cfg: ModelConfig,
    engines: [TfeModel; 2],
    armed: Option<u32>,
    arrived: [u32; 2],
    error: Option<Error>,
}

impl Model {
    /// Create two empty register files and an idle interconnect.
    #[must_use]
    pub fn new(cfg: ModelConfig) -> Self {
        Self {
            cfg,
            engines: cfg.engines.map(TfeModel::new),
            armed: None,
            arrived: [0; 2],
            error: None,
        }
    }
    /// Immutable model parameters.
    #[must_use]
    pub const fn config(&self) -> &ModelConfig {
        &self.cfg
    }
    /// First coupling failure until reset.
    #[must_use]
    pub const fn error(&self) -> Option<Error> {
        self.error
    }
    /// Inspect a member's register state and queued addresses.
    #[must_use]
    pub const fn engine(&self, side: Side) -> &TfeModel {
        &self.engines[side as usize]
    }
    /// Install the common DMA mapping on both frontends.
    pub fn map(&mut self, d: &impl DmaBuffer) {
        for e in &mut self.engines {
            e.map(d);
        }
    }
    /// Install an authorized camera range on both frontends.
    pub fn map_protected(&mut self, range: hw::Segment) {
        for e in &mut self.engines {
            e.map_protected(range);
        }
    }
    /// Select the external protection mode of both frontends.
    pub fn protect_images(&mut self, enabled: bool) {
        for e in &mut self.engines {
            e.protect_images(enabled);
        }
    }
    /// Revoke the shared and per-side DMA mappings.
    pub fn unmap_all(&mut self) {
        for e in &mut self.engines {
            e.unmap_all();
        }
    }
    /// Inject one hardware fault.
    pub fn inject(&mut self, side: Side, fault: Fault) {
        self.engines[side as usize].inject(fault);
    }
    /// Remove one member without affecting the other one.
    pub fn disconnect(&mut self, side: Side) {
        self.engines[side as usize].vanish();
    }
    /// Disconnect both apertures.
    pub fn vanish(&mut self) {
        for e in &mut self.engines {
            e.vanish();
        }
    }

    fn fail(&mut self, e: Error) {
        self.error.get_or_insert(e);
        self.engines[0].raise(r::TOP_IRQ_STATUS.at(2, 4), 1);
    }
    fn agreement(&self) -> Result<(), Error> {
        let [left, right] = self.cfg.indices;
        if left == right || left >= 3 || right >= 3 {
            return Err(Error::Index);
        }
        let groups = self.engines[0].word(r::BUS_COMP_CFG_1);
        if groups == 0 || groups > 255 {
            return Err(Error::Groups);
        }
        for (i, e) in self.engines.iter().enumerate() {
            let other = self.cfg.indices[1 - i];
            let expected = ((u32::from(other) + 1) << 18) | 2 | i as u32;
            if e.word(r::CORE_CFG_0) & 0xc0003 != expected {
                return Err(Error::Index);
            }
            let comp0 = (groups << 16) | if i == 1 { groups } else { 0 };
            let done = if i == 1 { 0 } else { groups };
            if e.word(r::BUS_COMP_CFG_1) != groups
                || e.word(r::BUS_COMP_CFG_0) != comp0
                || e.word(r::BUS_IRQ_MASK) >> 8 & 255 != done
            {
                return Err(Error::Groups);
            }
        }
        Ok(())
    }
    fn strobe(&mut self, i: usize, mask: u32) {
        if !self.engines.iter().all(|e| e.presence.is_present()) {
            return;
        }
        if let Err(e) = self.agreement() {
            self.fail(e);
            return;
        }
        if i == 1 {
            if self.armed.replace(mask).is_some() {
                self.fail(Error::Update);
            }
        } else if self.armed.take() == Some(mask) {
            self.engines[1].update(mask);
            self.engines[0].update(mask);
        } else {
            self.fail(Error::Update);
        }
    }
    fn signal(&mut self, i: usize, groups: u32) {
        if self.arrived[i] & groups != 0 {
            self.fail(Error::Overrun);
            return;
        }
        self.arrived[i] |= groups;
        let complete = self.arrived[0] & self.arrived[1];
        self.arrived[0] &= !complete;
        self.arrived[1] &= !complete;
        self.engines[0].signal(complete);
    }
    /// Deliver one cropped stripe with optional per-side statistics.
    /// The two deliveries may occur in either order.
    #[must_use]
    pub fn pixels(
        &mut self,
        cx: &mut Ctx,
        side: Side,
        samples: &[u16],
        extra: &[Payload<'_>],
    ) -> Outcome {
        let i = side as usize;
        let (result, groups) = self.engines[i].write_pixels(cx, samples, extra);
        self.signal(i, groups);
        result
    }
    /// Deliver externally prepared post-processing payloads for one side.
    #[must_use]
    pub fn capture(&mut self, cx: &mut Ctx, side: Side, payloads: &[Payload<'_>]) -> Outcome {
        let i = side as usize;
        let (result, groups) = self.engines[i].write_frame(cx, Path::Camif, payloads);
        self.signal(i, groups);
        result
    }
}

impl Device for Model {
    fn mmio_read(&mut self, cx: &mut Ctx, off: usize, w: Width) -> u64 {
        self.engines
            .get_mut(off / SIZE)
            .map_or(w.mask(), |m| m.mmio_read(cx, off % SIZE, w))
    }
    fn mmio_write(&mut self, cx: &mut Ctx, off: usize, w: Width, value: u64) {
        let i = off / SIZE;
        let off = off % SIZE;
        if i >= 2 || !self.engines[i].presence.accepts(off, w) {
            return;
        }
        if off == r::REG_UPDATE_CMD.offset && w == Width::W32 {
            self.strobe(i, value as u32);
            return;
        }
        if off == r::GLOBAL_RESET_CMD.offset && value & 1 != 0 {
            self.armed = None;
            self.arrived = [0; 2];
            self.error = None;
        }
        self.engines[i].mmio_write(cx, off, w, value);
    }
    fn tick(&mut self, cx: &mut Ctx) -> Option<Instant> {
        self.engines.iter_mut().filter_map(|m| m.tick(cx)).min()
    }
    fn irq_asserted(&self) -> bool {
        self.engines.iter().any(Device::irq_asserted)
    }
}
