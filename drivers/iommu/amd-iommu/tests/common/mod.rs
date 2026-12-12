//! Shared scaffolding: a simulated IOMMU, the driver attached to it, a
//! bring-up that leaves it enabled with a device table, command buffer and
//! event log, and helpers for domains and device DMA.
#![allow(dead_code, unreachable_pub)]

use amd_iommu::ctrl::{Config, Controller, Timeouts};
use amd_iommu::wire::{Event, Flush, Perms, devid};
use amd_iommu::{CmdBuffer, DeviceTable, Domain, EventLog};
use amd_iommu_model::{AmdIommuModel, ModelConfig};
use hw::Bound;
use hw::time::{ms, us};
use sim::{DMA_BASE, Sim, SimDma, SimMmio};

pub type S = Sim<AmdIommuModel>;
pub type Regs = SimMmio<AmdIommuModel>;
pub type Ctrl = Controller<Regs>;
pub type Dma = SimDma<AmdIommuModel>;
pub type Cmds = CmdBuffer<Regs, Dma>;
pub type Log = EventLog<Regs, Dma>;
pub type Dom = Domain<Dma>;

/// The device under test and a bystander (QEMU's IOMMU is 00:03.0).
pub const NVME: u16 = devid(0, 4, 0);
pub const OTHER: u16 = devid(0, 2, 0);
/// The domain the tests translate NVME through.
pub const DOMID: u16 = 2;

/// Linux's configuration for a segment whose highest id is 0xff (an 8 KiB
/// device table).
pub fn config() -> Config {
    Config {
        last_devid: 0xff,
        ..Config::LINUX
    }
}

/// [`config`] with every bound shortened, for tests that let waits time out.
pub fn fast() -> Config {
    Config {
        timeouts: Timeouts {
            completion: Bound::new(ms(1), us(10)),
            command_space: Bound::new(ms(1), us(10)),
            stop: Bound::new(ms(1), us(10)),
        },
        ..config()
    }
}

pub fn world(m: ModelConfig) -> (S, Ctrl) {
    world_with(m, config())
}

pub fn world_with(m: ModelConfig, c: Config) -> (S, Ctrl) {
    let sim = Sim::new(AmdIommuModel::new(m), DMA_BASE);
    let ctrl = Controller::new(sim.mmio(), c).expect("IOMMU attaches");
    (sim, ctrl)
}

/// What bring-up leaves.
pub struct Rig {
    pub table: DeviceTable<Dma>,
    pub cmd: Cmds,
    pub log: Log,
}

pub fn rig(sim: &S, ctrl: &Ctrl) -> Rig {
    let unit = ctrl.unit();
    let table = DeviceTable::new(
        sim.alloc(
            amd_iommu::wire::dte::table_bytes(unit.last_devid, false),
            4096,
        ),
        unit.last_devid,
        false,
    )
    .expect("device table");
    let cmd = CmdBuffer::new(
        sim.mmio(),
        sim.alloc(8192, 4096),
        sim.alloc(8, 8),
        ctrl.config().timeouts,
    )
    .expect("command buffer");
    let log = EventLog::new(sim.mmio(), sim.alloc(8192, 4096)).expect("event log");
    Rig { table, cmd, log }
}

/// Handoff, the structures, enable.
pub fn bring_up(sim: &S, ctrl: &mut Ctrl) -> Rig {
    sim.run(ctrl.handoff(sim)).expect("handoff");
    let mut r = rig(sim, ctrl);
    sim.run(ctrl.enable(sim, &r.table, &mut r.cmd, &mut r.log))
        .expect("enable");
    r
}

/// Apply `f` through the command buffer.
pub fn apply(sim: &S, rig: &mut Rig, f: Flush) {
    sim.run(rig.cmd.invalidate(sim, &f)).expect("invalidation");
}

/// A mode-3 domain with id `domid` over a pool of `pages`.
pub fn domain(sim: &S, ctrl: &Ctrl, domid: u16, pages: usize) -> Dom {
    Domain::new(sim.alloc(pages * 4096, 4096), domid, 3, &ctrl.unit()).expect("domain")
}

/// Map and apply what the map owes.
pub fn map(sim: &S, rig: &mut Rig, dom: &mut Dom, iova: u64, pa: u64, len: u64) {
    if let Some(f) = dom.map(sim, iova, pa, len, Perms::RW).expect("map") {
        apply(sim, rig, f);
    }
}

/// Point `devid` at `dom` and apply the flush.
pub fn attach(sim: &S, rig: &mut Rig, devid: u16, dom: &Dom) {
    let f = rig
        .table
        .attach(sim, devid, dom.domid(), dom.mode(), dom.root())
        .expect("attach");
    apply(sim, rig, f);
}

/// A device write through the IOMMU.
pub fn dev_write(sim: &S, devid: u16, iova: u64, data: &[u8]) -> Result<(), Event> {
    sim.with_device(|m, cx| m.dma_write(cx, devid, iova, data))
}

/// A device read through the IOMMU.
pub fn dev_read(sim: &S, devid: u16, iova: u64, len: usize) -> Result<Vec<u8>, Event> {
    let mut b = vec![0; len];
    sim.with_device(|m, cx| m.dma_read(cx, devid, iova, &mut b))?;
    Ok(b)
}

/// Bytes at a physical address, read directly from the bus.
pub fn phys(sim: &S, pa: u64, len: usize) -> Vec<u8> {
    let mut b = vec![0; len];
    sim.with_bus(|bus| bus.read(sim::BusAddr(pa), &mut b));
    b
}

/// Every event in the log, popped.
pub fn events(sim: &S, rig: &mut Rig) -> Vec<Event> {
    let mut v = Vec::new();
    rig.log.drain(sim, |e| v.push(e)).expect("event log");
    v
}
