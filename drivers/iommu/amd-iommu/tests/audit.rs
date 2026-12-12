//! `probe` audits over a full bring-up, a translated device's DMA, a
//! fault drained from the event log, teardown, and a surprise removal at
//! every register access of bring-up.
//!
//! * Fences and syncs: handoff, device table, command buffer, event log,
//!   enable with its cache flush, a domain mapped and attached, a
//!   pass-through bystander, the device's DMA, a fault popped from the
//!   log, unmap, detach, disable; `probe::audit::fences` and
//!   `probe::audit::sync` must find nothing against [`AMD_IOMMU`].
//! * Removal: the IOMMU's register window (controller, command buffer and
//!   event log share one `Removal`) gone after every access count up to a
//!   clean bring-up's; each run must end `Gone`, or `Ok` with no read
//!   lost, within bounded virtual time.

mod common;

use core::time::Duration;

use amd_iommu::ctrl::Controller;
use amd_iommu::regs::AMD_IOMMU;
use amd_iommu::wire::Perms;
use amd_iommu::{CmdBuffer, DeviceTable, Domain, EventLog};
use amd_iommu_model::{AmdIommuModel, ModelConfig};
use common::*;
use hw::Kind;
use probe::fault::{Faulty, Removal};
use probe::{Stamped, audit, decode};
use sim::{DMA_BASE, DmaBuffer, Sim};

fn show(t: &[Stamped], what: &dyn core::fmt::Display, from: usize, to: usize) {
    eprintln!("{what}");
    eprint!(
        "{}",
        decode::with(AMD_IOMMU).span(t, from.saturating_sub(4), to)
    );
}

fn scenario(cfg: ModelConfig) -> Vec<Stamped> {
    let (sim, mut ctrl) = world(cfg);
    let mut rig = bring_up(&sim, &mut ctrl);
    let mut dom = domain(&sim, &ctrl, DOMID, 8);
    let mut data = sim.alloc(2 * 4096, 4096);
    map(
        &sim,
        &mut rig,
        &mut dom,
        0x8000_0000,
        data.bus_addr().0,
        2 * 4096,
    );
    attach(&sim, &mut rig, NVME, &dom);
    let f = rig.table.pass_through(&sim, OTHER, 1).unwrap();
    apply(&sim, &mut rig, f);

    // The CPU fills a buffer, the device reads it through its IOVA and
    // writes an answer the CPU reads back, as a block layer would.
    data.write_bytes(0, b"request");
    data.sync_for_device(0, 7);
    assert_eq!(dev_read(&sim, NVME, 0x8000_0000, 7).unwrap(), b"request");
    dev_write(&sim, NVME, 0x8000_1000, b"answer").unwrap();
    data.sync_for_cpu(4096, 6);
    let mut got = [0u8; 6];
    data.read_bytes(4096, &mut got);
    assert_eq!(&got, b"answer");
    assert!(dev_write(&sim, NVME, 0x9000_0000, b"x").is_err());
    assert_eq!(events(&sim, &mut rig).len(), 1);
    let _ = ctrl.take_irq();

    let f = dom.unmap(0x8000_0000, 2 * 4096).unwrap();
    apply(&sim, &mut rig, f);
    let f = rig.table.detach(&sim, NVME).unwrap();
    apply(&sim, &mut rig, f);
    sim.run(ctrl.disable(&sim)).unwrap();
    sim.records()
}

fn audit_fences(cfg: ModelConfig) {
    let t = scenario(cfg);
    let unfenced: Vec<_> = audit::fences(&t, AMD_IOMMU).collect();
    for u in &unfenced {
        show(&t, u, u.dma, u.write);
    }
    assert_eq!(
        unfenced,
        [],
        "amd-iommu: register writes not ordered after DMA writes"
    );
}

fn audit_sync(cfg: ModelConfig) {
    let t = scenario(cfg);
    let unsynced: Vec<_> = audit::sync(&t, AMD_IOMMU).collect();
    for u in &unsynced {
        let (from, to) = match *u {
            audit::Unsynced::Write { write, fence, .. } => (write, fence),
            audit::Unsynced::Read { read, .. } => (read, read),
        };
        show(&t, u, from, to);
    }
    assert_eq!(
        unsynced,
        [],
        "amd-iommu: table, buffer or log memory without cache maintenance"
    );
}

#[test]
fn bring_up_translation_and_teardown_are_fenced() {
    audit_fences(ModelConfig::default());
}

#[test]
fn bring_up_translation_and_teardown_are_synced() {
    audit_sync(ModelConfig::default());
}

#[test]
fn np_cache_and_per_device_flushes_are_fenced_and_synced() {
    audit_fences(ModelConfig::qemu());
    audit_sync(ModelConfig::without_invalidate_all());
}

/// Every bound a bring-up can wait on is far below this.
const HANG: Duration = Duration::from_secs(600);

/// Attach, handoff, the structures, enable, a domain mapped and attached,
/// with the IOMMU gone after `k` register accesses.
fn removed_after(k: u64) -> (Result<(), amd_iommu::Error>, u64, u64) {
    let sim = Sim::new(AmdIommuModel::new(ModelConfig::default()), DMA_BASE);
    let removal = Removal::after(k);
    let regs = Faulty::new(sim.mmio(), &removal);
    let r = sim.run_within(HANG, async {
        let mut ctrl = Controller::new(&regs, config())?;
        ctrl.handoff(&sim).await?;
        let unit = ctrl.unit();
        let table = DeviceTable::new(sim.alloc(8192, 4096), unit.last_devid, false)?;
        let mut table = table;
        let mut cmd = CmdBuffer::new(
            Faulty::new(sim.mmio(), &removal),
            sim.alloc(4096, 4096),
            sim.alloc(8, 8),
            ctrl.config().timeouts,
        )?;
        let mut log = EventLog::new(Faulty::new(sim.mmio(), &removal), sim.alloc(4096, 4096))?;
        ctrl.enable(&sim, &table, &mut cmd, &mut log).await?;
        let mut dom = Domain::new(sim.alloc(4 * 4096, 4096), DOMID, 3, &unit)?;
        let data = sim.alloc(4096, 4096);
        if let Some(f) = dom.map(&sim, 0, data.bus_addr().0, 4096, Perms::RW)? {
            cmd.invalidate(&sim, &f).await?;
        }
        let f = table.attach(&sim, NVME, dom.domid(), dom.mode(), dom.root())?;
        cmd.invalidate(&sim, &f).await?;
        if ctrl.take_irq().is_gone() {
            return Err(amd_iommu::Error::Gone);
        }
        log.pop(&sim)?;
        Ok(())
    });
    let r = r.unwrap_or_else(|| {
        panic!("amd-iommu: bring-up with the IOMMU gone after {k} accesses hung")
    });
    (r, removal.accesses(), removal.lost_reads())
}

#[test]
fn surprise_removal_during_bring_up_is_gone() {
    let (r, clean, lost) = removed_after(u64::MAX);
    r.expect("clean bring-up");
    assert_eq!(lost, 0);
    assert!(clean > 20, "bring-up made {clean} accesses");
    for k in 0..clean {
        let (r, _, lost) = removed_after(k);
        match r {
            Err(e) => assert_eq!(
                e.kind(),
                Kind::Gone,
                "amd-iommu: gone after {k} of {clean} accesses: {e:?}"
            ),
            Ok(()) => assert_eq!(
                lost, 0,
                "amd-iommu: gone after {k} of {clean} accesses, {lost} reads of all ones, and Ok"
            ),
        }
    }
}
