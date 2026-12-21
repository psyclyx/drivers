//! Combined SysMMU and S2MPU walks for masters with several ports.
//!
//! Each modeled port has a translator and a protection unit. All ports
//! can read the same DMA tables. Every port must authorize each endpoint
//! of a shared lease before another simulated device can use its snapshot.
//! The caller supplies stream metadata after any upstream VID selection.

use super::{Request, WalkError};
use gs_s2mpu_model as s2;
use hw::{BusAddr, Window};
use iommu::{Access, lease::Mapping};
use iommu_model::CaptureError;
use sim::{Ctx, Device, DmaPages, Presence, Sim, SimMmio, Width};

// Model-local aperture sizes. Include the S2MPU auxiliary sync windows.
const TRANSLATION: usize = 0x1_0000;
const SLOT: usize = TRANSLATION + 0x2_0000;

/// Capabilities of one port.
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq)]
pub struct ModelConfig {
    /// SysMMU geometry.
    pub translation: super::ModelConfig,
    /// S2MPU contexts and synchronization.
    pub protection: s2::ModelConfig,
}

/// Independent injected behavior on either device.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Injection {
    /// Inject in the translator.
    Translation(super::Injection),
    /// Inject in the protection unit.
    Protection(s2::Injection),
    /// Disconnect the protection unit.
    Disconnect,
}

/// A walk failed or a port disagreed on the resulting address.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Fault {
    /// Invalid port or request metadata.
    Invalid,
    /// First-stage translation failed.
    Translation(usize, WalkError),
    /// Port's S2MPU is disabled or gone.
    Inactive(usize),
    /// S2MPU rejected a translated request.
    Protection(usize, s2::Abort),
    /// Another translator resolved a different physical byte.
    Address(usize, BusAddr),
}

struct Port {
    mmu: super::Model,
    mpu: s2::Model,
}

/// N independently programmable pairs on one table bus.
pub struct Group<const N: usize> {
    ports: [Port; N],
    presence: Presence,
}

impl<const N: usize> Default for Group<N> {
    fn default() -> Self {
        Self::new([ModelConfig::default(); N])
    }
}

/// One nested register view.
pub type Registers<const N: usize> = Window<SimMmio<Group<N>>>;

impl<const N: usize> Group<N> {
    /// Start with no ports under translation.
    #[must_use]
    pub fn new(cfg: [ModelConfig; N]) -> Self {
        Self {
            ports: cfg.map(|c| Port {
                mmu: super::Model::new(c.translation),
                mpu: s2::Model::new(c.protection),
            }),
            presence: Presence::new(N.saturating_mul(SLOT)),
        }
    }
    /// Port capabilities.
    #[must_use]
    pub fn config(&self) -> [ModelConfig; N] {
        self.ports.each_ref().map(|p| ModelConfig {
            translation: p.mmu.config(),
            protection: p.mpu.config(),
        })
    }
    /// A pair of independent MMIO handles in translation, protection order.
    #[must_use]
    pub fn registers(sim: &Sim<Self>, index: usize) -> Option<(Registers<N>, Registers<N>)> {
        if index >= N {
            return None;
        }
        let base = index.checked_mul(SLOT)?;
        base.checked_add(SLOT)?;
        Some((
            Window::new(sim.mmio(), base),
            Window::new(sim.mmio(), base + TRANSLATION),
        ))
    }
    /// Disconnect all ports.
    pub fn vanish(&mut self) {
        self.presence.vanish();
        for p in &mut self.ports {
            p.mmu.vanish();
            p.mpu.vanish();
        }
    }
    /// Inject an error. Returns false for an out-of-bounds port.
    pub fn inject(&mut self, index: usize, f: Injection) -> bool {
        let Some(p) = self.ports.get_mut(index) else {
            return false;
        };
        match f {
            Injection::Translation(x) => p.mmu.inject(x),
            Injection::Protection(x) => p.mpu.inject(x),
            Injection::Disconnect => p.mpu.vanish(),
        }
        true
    }
    /// Translate one byte and check the resulting physical permission.
    /// Disallowed transactions latch faults on the rejecting device.
    pub fn check(&mut self, cx: &Ctx, index: usize, q: Request) -> Result<BusAddr, Fault> {
        let p = self.ports.get_mut(index).ok_or(Fault::Invalid)?;
        let cfg = p.mmu.config();
        if q.pmmu >= cfg.private
            || q.sid > 0xff_ffff
            || q.address >= 1 << if cfg.wide { 36 } else { 32 }
        {
            return Err(Fault::Invalid);
        }
        let pa = p
            .mmu
            .checked(cx, q)
            .map_err(|e| Fault::Translation(index, e))?;
        if !p.mpu.enabled(q.vid) {
            return Err(Fault::Inactive(index));
        }
        p.mpu
            .check(
                cx,
                s2::Request {
                    vid: q.vid,
                    pa: pa.0,
                    stream: (u32::from(q.pmmu) << 24) | q.sid,
                    axi: q.axi,
                    write: q.access == Access::Write,
                },
            )
            .map_err(|e| Fault::Protection(index, e))?;
        Ok(pa)
    }

    /// Capture the directions permitted by a shared RAM lease after all
    /// invalidations. Each stream supplies identifiers only. The walk
    /// sets its address and direction. Use only for direct IOVA masters.
    /// Quiesce DMA and recapture after any grant, mapping or route change.
    pub fn dma_pages(
        sim: &Sim<Self>,
        streams: [Request; N],
        mappings: &[Mapping],
    ) -> Result<DmaPages, CaptureError<Fault>> {
        iommu_model::dma_pages(
            mappings,
            |m| Some(BusAddr(m.iova)),
            |_, _, address, access| {
                sim.with_device(|model, cx| {
                    let mut result = None;
                    for (index, &stream) in streams.iter().enumerate() {
                        let pa = model.check(
                            cx,
                            index,
                            Request {
                                address,
                                access,
                                ..stream
                            },
                        )?;
                        if result.is_some_and(|previous| previous != pa) {
                            return Err(Fault::Address(index, pa));
                        }
                        result = Some(pa);
                    }
                    result.ok_or(Fault::Invalid)
                })
            },
        )
    }
}

impl<const N: usize> Device for Group<N> {
    fn mmio_read(&mut self, cx: &mut Ctx, offset: usize, width: Width) -> u64 {
        if let Some(v) = self.presence.guard(offset, width) {
            return v;
        }
        let p = &mut self.ports[offset / SLOT];
        let o = offset % SLOT;
        if o < TRANSLATION {
            p.mmu.mmio_read(cx, o, width)
        } else {
            p.mpu.mmio_read(cx, o - TRANSLATION, width)
        }
    }
    fn mmio_write(&mut self, cx: &mut Ctx, offset: usize, width: Width, value: u64) {
        if !self.presence.accepts(offset, width) {
            return;
        }
        let p = &mut self.ports[offset / SLOT];
        let o = offset % SLOT;
        if o < TRANSLATION {
            p.mmu.mmio_write(cx, o, width, value);
        } else {
            p.mpu.mmio_write(cx, o - TRANSLATION, width, value);
        }
    }
    fn irq_asserted(&self) -> bool {
        self.ports
            .iter()
            .any(|p| p.mmu.irq_asserted() || p.mpu.irq_asserted())
    }
}
