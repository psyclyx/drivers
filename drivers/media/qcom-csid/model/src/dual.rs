//! Linked IPP apertures with synchronous resume, frame-boundary halt and
//! independent receiver, IRQ, timing and fault state. Each aperture uses
//! the underlying decoder model's presence checks.

use crate::{CsidModel, Fault, Frame, Image, SIZE};
use csi2::{Lanes, PacketId, frame};
use hw::Instant;
use qcom_csid::{Path, regs as r};
use sim::{Ctx, Device, Width};

/// Select one decoder for inspection or fault injection.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum Side {
    /// IPP master.
    Left,
    /// IPP slave.
    Right,
}

/// Independent timing, revision and fuse settings.
#[derive(Debug, Default, Clone, Copy)]
pub struct ModelConfig {
    /// Left and right hardware parameters.
    pub decoders: [crate::ModelConfig; 2],
}

/// The synthetic windows are consecutive in left, right order.
pub struct Model {
    cfg: ModelConfig,
    decoders: [CsidModel; 2],
}

impl Model {
    /// Initially disconnected from the source.
    #[must_use]
    pub fn new(cfg: ModelConfig) -> Self {
        Self {
            cfg,
            decoders: cfg.decoders.map(CsidModel::new),
        }
    }
    /// Immutable parameters.
    #[must_use]
    pub const fn config(&self) -> &ModelConfig {
        &self.cfg
    }
    /// Inspect one member.
    #[must_use]
    pub const fn decoder(&self, side: Side) -> &CsidModel {
        &self.decoders[side as usize]
    }
    /// Raise a fault on one side.
    pub fn inject(&mut self, side: Side, fault: Fault) {
        self.decoders[side as usize].inject(fault);
    }
    /// Disconnect a single receiver.
    pub fn disconnect(&mut self, side: Side) {
        self.decoders[side as usize].vanish();
    }
    /// Remove both apertures.
    pub fn vanish(&mut self) {
        for d in &mut self.decoders {
            d.vanish();
        }
    }
    /// Pixel forwarding state.
    #[must_use]
    pub fn running(&self) -> [bool; 2] {
        self.decoders.each_ref().map(|d| d.running(Path::Ipp))
    }
    /// Feed the same frame to the two independent packet filters.
    #[must_use]
    pub fn frame(&mut self, f: Frame<'_>) -> [Option<Image>; 2] {
        self.decoders
            .each_mut()
            .map(|d| d.frame(f)[Path::Ipp as usize].take())
    }
    /// Feed a lane-merged frame. The decoders parse and check the burst
    /// independently, each cropping its IPP result.
    pub fn receive(
        &mut self,
        phy: u8,
        lanes: Lanes,
        id: PacketId,
        bytes: &[u8],
        ticks: [u64; 2],
    ) -> [Result<Option<Image>, frame::Error>; 2] {
        self.decoders.each_mut().map(|d| {
            d.receive(phy, lanes, id, bytes, ticks)
                .map(|mut images| images[Path::Ipp as usize].take())
        })
    }
    fn propagate(&mut self) {
        let [master, slave] = &mut self.decoders;
        if master.presence.is_present()
            && master.word(r::PATH_CTRL) & 0x3c == 0x38
            && slave.presence.is_present()
        {
            slave.master(master.running(Path::Ipp));
        }
    }
}

impl Device for Model {
    fn mmio_read(&mut self, cx: &mut Ctx, off: usize, w: Width) -> u64 {
        self.decoders
            .get_mut(off / SIZE)
            .map_or(w.mask(), |d| d.mmio_read(cx, off % SIZE, w))
    }
    fn mmio_write(&mut self, cx: &mut Ctx, off: usize, w: Width, v: u64) {
        if let Some(d) = self.decoders.get_mut(off / SIZE) {
            d.mmio_write(cx, off % SIZE, w, v);
        }
        if off == r::PATH_CTRL.offset {
            self.propagate();
        }
    }
    fn tick(&mut self, cx: &mut Ctx) -> Option<Instant> {
        let active = self.decoders[0].running(Path::Ipp);
        let next = self.decoders.iter_mut().filter_map(|d| d.tick(cx)).min();
        if active != self.decoders[0].running(Path::Ipp) {
            self.propagate();
        }
        next
    }
    fn irq_asserted(&self) -> bool {
        self.decoders.iter().any(Device::irq_asserted)
    }
}
