//! Shared scaffolding: a simulated unit, the driver attached to it, a
//! bring-up that leaves a root table programmed (with or without queued
//! invalidation), and a way to apply what table changes owe.
#![allow(dead_code, unreachable_pub)]

use hw::Bound;
use hw::time::{ms, us};
use intel_iommu::ctrl::{Config, Controller, Timeouts};
use intel_iommu::qi::InvQueue;
use intel_iommu::table::RootTable;
use intel_iommu::wire::{Flush, SourceId};
use intel_iommu::{Domain, Perms};
use intel_iommu_model::{IommuModel, ModelConfig};
use sim::{DMA_BASE, Sim, SimDma, SimMmio};

pub type S = Sim<IommuModel>;
pub type Ctrl = Controller<SimMmio<IommuModel>>;
pub type Dma = SimDma<IommuModel>;
pub type Queue = InvQueue<SimMmio<IommuModel>, Dma>;
pub type Dom = Domain<Dma>;

/// The device under test and a bystander, as on QEMU's q35.
pub const NVME: SourceId = SourceId::new(0, 3, 0);
pub const OTHER: SourceId = SourceId::new(0, 2, 0);

/// Linux's configuration (no platform quirks).
pub fn config() -> Config {
    Config::LINUX
}

/// Linux's configuration with every bound shortened, for tests that let
/// waits time out.
pub fn fast() -> Config {
    Config {
        timeouts: Timeouts {
            operation: Bound::new(ms(1), us(10)),
            invalidation: Bound::new(ms(1), us(10)),
            drain: Bound::new(ms(1), us(10)),
        },
        ..config()
    }
}

pub fn world(m: ModelConfig) -> (S, Ctrl) {
    world_with(m, config())
}

pub fn world_with(m: ModelConfig, c: Config) -> (S, Ctrl) {
    let sim = Sim::new(IommuModel::new(m), DMA_BASE);
    let ctrl = Controller::new(sim.mmio(), c).expect("unit attaches");
    (sim, ctrl)
}

/// What bring-up leaves: the root table and, if used, the queue.
pub struct Rig {
    pub root: RootTable<Dma>,
    pub queue: Option<Queue>,
}

/// Handoff, root table (and the queue when `queued`), the root's flush
/// applied. Translation stays off.
pub fn bring_up(sim: &S, ctrl: &mut Ctrl, queued: bool) -> Rig {
    sim.run(ctrl.handoff(sim)).expect("handoff");
    let root = RootTable::new(sim.alloc(4 * 4096, 4096)).expect("root table");
    let queue = queued.then(|| {
        let mut q = InvQueue::new(
            sim.mmio(),
            sim.alloc(4096, 4096),
            sim.alloc(4, 4),
            &ctrl.unit(),
            ctrl.config().timeouts,
        )
        .expect("queue");
        sim.run(ctrl.enable_queue(sim, &mut q))
            .expect("enable queue");
        q
    });
    let mut rig = Rig { root, queue };
    let f = sim
        .run(ctrl.set_root_table(sim, &rig.root))
        .expect("root table pointer");
    apply(sim, ctrl, &mut rig, f);
    rig
}

/// Apply `f` through the queue if there is one, else the registers.
pub fn apply(sim: &S, ctrl: &mut Ctrl, rig: &mut Rig, f: Flush) {
    try_apply(sim, ctrl, rig, f).expect("invalidation");
}

pub fn try_apply(sim: &S, ctrl: &mut Ctrl, rig: &mut Rig, f: Flush) -> intel_iommu::Result<()> {
    match rig.queue.as_mut() {
        Some(q) => sim.run(ctrl.invalidate_queued(sim, q, f)),
        None => sim.run(ctrl.invalidate(sim, f)),
    }
}

/// A domain with id `did` over a pool of `pages`.
pub fn domain(sim: &S, ctrl: &Ctrl, did: u16, pages: usize) -> Dom {
    Domain::new(sim.alloc(pages * 4096, 4096), did, &ctrl.unit()).expect("domain")
}

/// Attach `sid` to `dom` and apply the flush.
pub fn attach(sim: &S, ctrl: &mut Ctrl, rig: &mut Rig, sid: SourceId, dom: &Dom) {
    let f = rig
        .root
        .attach(sim, &ctrl.unit(), sid, dom.context_entry())
        .expect("attach");
    apply(sim, ctrl, rig, f);
}

/// Map and apply the flush.
pub fn map(sim: &S, ctrl: &mut Ctrl, rig: &mut Rig, dom: &mut Dom, iova: u64, pa: u64, len: u64) {
    let f = dom.map(sim, iova, pa, len, Perms::RW).expect("map");
    apply(sim, ctrl, rig, f);
}

/// A device write through the unit.
pub fn dev_write(
    sim: &S,
    sid: SourceId,
    iova: u64,
    data: &[u8],
) -> Result<(), intel_iommu::FaultRecord> {
    sim.with_device(|m, cx| m.dma_write(cx, sid, iova, data))
}

/// A device read through the unit.
pub fn dev_read(
    sim: &S,
    sid: SourceId,
    iova: u64,
    len: usize,
) -> Result<Vec<u8>, intel_iommu::FaultRecord> {
    let mut b = vec![0; len];
    sim.with_device(|m, cx| m.dma_read(cx, sid, iova, &mut b))?;
    Ok(b)
}

/// Bytes at a physical address, read directly from the bus.
pub fn phys(sim: &S, pa: u64, len: usize) -> Vec<u8> {
    let mut b = vec![0; len];
    sim.with_bus(|bus| bus.read(sim::BusAddr(pa), &mut b));
    b
}
