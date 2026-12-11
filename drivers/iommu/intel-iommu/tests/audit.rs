//! `probe` audits over a full bring-up, a translated device's DMA,
//! teardown, and a surprise removal at every register access of bring-up.
//!
//! * Fences and syncs: handoff, root table, queued invalidation, a domain
//!   mapped and attached, a pass-through bystander, translation on, the
//!   device's DMA, unmap, detach, translation and queue off;
//!   `probe::audit::fences` and `probe::audit::sync` must find nothing
//!   against [`DMAR`] plus the unit's placed rows
//!   ([`regs::unit_rows`](intel_iommu::regs::unit_rows)).
//! * Removal: the unit's register handle (controller and queue share one
//!   `Removal`) gone after every access count up to a clean bring-up's;
//!   each run must end `Gone`, or `Ok` with no read lost, within bounded
//!   virtual time.

mod common;

use core::time::Duration;

use common::*;
use hw::{Kind, RegInfo, RegMap};
use intel_iommu::ctrl::Controller;
use intel_iommu::qi::InvQueue;
use intel_iommu::regs::{DMAR, unit_rows};
use intel_iommu::table::RootTable;
use intel_iommu::wire::ContextEntry;
use intel_iommu::{Domain, Perms};
use intel_iommu_model::{IommuModel, ModelConfig};
use probe::fault::{Faulty, Removal};
use probe::{Stamped, audit, decode};
use sim::{DMA_BASE, DmaBuffer, Sim};

/// [`DMAR`] plus this unit's IOTLB and fault-record rows (every model
/// configuration here places them at QEMU's offsets).
fn map(ctrl: &Ctrl) -> RegMap {
    static MAP: std::sync::OnceLock<Vec<RegInfo>> = std::sync::OnceLock::new();
    MAP.get_or_init(|| {
        let mut rows: Vec<RegInfo> = DMAR.to_vec();
        rows.extend(unit_rows(ctrl.caps()));
        rows.sort_by_key(|r| r.offset);
        rows
    })
}

fn show(map: RegMap, t: &[Stamped], what: &dyn core::fmt::Display, from: usize, to: usize) {
    eprintln!("{what}");
    eprint!("{}", decode::with(map).span(t, from.saturating_sub(4), to));
}

fn scenario(cfg: ModelConfig) -> (Vec<Stamped>, RegMap) {
    let (sim, mut ctrl) = world(cfg);
    let regmap = map(&ctrl);
    let mut rig = bring_up(&sim, &mut ctrl, true);
    let mut dom = domain(&sim, &ctrl, 2, 8);
    let mut data = sim.alloc(2 * 4096, 4096);
    map_dom(
        &sim,
        &mut ctrl,
        &mut rig,
        &mut dom,
        0x8000_0000,
        data.bus_addr().0,
    );
    attach(&sim, &mut ctrl, &mut rig, NVME, &dom);
    let pt = ContextEntry::pass_through(1, ctrl.caps().max_agaw().unwrap());
    let f = rig.root.attach(&sim, &ctrl.unit(), OTHER, pt).unwrap();
    apply(&sim, &mut ctrl, &mut rig, f);
    sim.run(ctrl.enable_translation(&sim)).unwrap();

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
    assert_eq!(ctrl.take_faults().faults().count(), 1);

    let f = dom.unmap(0x8000_0000, 2 * 4096).unwrap();
    apply(&sim, &mut ctrl, &mut rig, f);
    let f = rig.root.detach(NVME).unwrap();
    apply(&sim, &mut ctrl, &mut rig, f);
    sim.run(ctrl.disable_translation(&sim)).unwrap();
    sim.run(ctrl.disable_queue(&sim)).unwrap();
    (sim.records(), regmap)
}

fn map_dom(sim: &S, ctrl: &mut Ctrl, rig: &mut Rig, dom: &mut Dom, iova: u64, pa: u64) {
    let f = dom.map(sim, iova, pa, 2 * 4096, Perms::RW).unwrap();
    apply(sim, ctrl, rig, f);
}

fn audit_fences(cfg: ModelConfig) {
    let (t, map) = scenario(cfg);
    let unfenced: Vec<_> = audit::fences(&t, map).collect();
    for u in &unfenced {
        show(map, &t, u, u.dma, u.write);
    }
    assert_eq!(
        unfenced,
        [],
        "intel-iommu: register writes not ordered after DMA writes"
    );
}

fn audit_sync(cfg: ModelConfig) {
    let (t, map) = scenario(cfg);
    let unsynced: Vec<_> = audit::sync(&t, map).collect();
    for u in &unsynced {
        let (from, to) = match *u {
            audit::Unsynced::Write { write, fence, .. } => (write, fence),
            audit::Unsynced::Read { read, .. } => (read, read),
        };
        show(map, &t, u, from, to);
    }
    assert_eq!(
        unsynced,
        [],
        "intel-iommu: table or queue memory without cache maintenance"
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
fn caching_mode_bring_up_is_fenced_and_synced() {
    audit_fences(ModelConfig::caching_mode());
    audit_sync(ModelConfig::caching_mode());
}

/// Every bound a bring-up can wait on is far below this.
const HANG: Duration = Duration::from_secs(600);

/// Attach, handoff, root table, queue, a domain mapped and attached,
/// translation on, with the unit gone after `k` register accesses.
fn removed_after(k: u64, queued: bool) -> (Result<(), intel_iommu::Error>, u64, u64) {
    let sim = Sim::new(IommuModel::new(ModelConfig::caching_mode()), DMA_BASE);
    let removal = Removal::after(k);
    let regs = Faulty::new(sim.mmio(), &removal);
    let r = sim.run_within(HANG, async {
        let mut ctrl = Controller::new(&regs, config())?;
        ctrl.handoff(&sim).await?;
        let root = RootTable::new(sim.alloc(2 * 4096, 4096))?;
        let mut q = if queued {
            let mut q = InvQueue::new(
                Faulty::new(sim.mmio(), &removal),
                sim.alloc(4096, 4096),
                sim.alloc(4, 4),
                &ctrl.unit(),
                ctrl.config().timeouts,
            )?;
            ctrl.enable_queue(&sim, &mut q).await?;
            Some(q)
        } else {
            None
        };
        let mut root = root;
        let mut flushes = Vec::new();
        flushes.push(ctrl.set_root_table(&sim, &root).await?);
        let mut dom = Domain::new(sim.alloc(4 * 4096, 4096), 2, &ctrl.unit())?;
        let data = sim.alloc(4096, 4096);
        flushes.push(dom.map(&sim, 0, data.bus_addr().0, 4096, Perms::RW)?);
        flushes.push(root.attach(&sim, &ctrl.unit(), NVME, dom.context_entry())?);
        for f in flushes {
            match q.as_mut() {
                Some(q) => ctrl.invalidate_queued(&sim, q, f).await?,
                None => ctrl.invalidate(&sim, f).await?,
            }
        }
        ctrl.enable_translation(&sim).await?;
        if ctrl.take_faults().is_gone() {
            return Err(intel_iommu::Error::Gone);
        }
        Ok(())
    });
    let r = r.unwrap_or_else(|| {
        panic!("intel-iommu: bring-up with the unit gone after {k} accesses hung")
    });
    (r, removal.accesses(), removal.lost_reads())
}

fn sweep(queued: bool) {
    let (r, clean, lost) = removed_after(u64::MAX, queued);
    r.expect("clean bring-up");
    assert_eq!(lost, 0);
    assert!(clean > 15, "bring-up made {clean} accesses");
    for k in 0..clean {
        let (r, _, lost) = removed_after(k, queued);
        match r {
            Err(e) => assert_eq!(
                e.kind(),
                Kind::Gone,
                "intel-iommu: gone after {k} of {clean} accesses: {e:?}"
            ),
            Ok(()) => assert_eq!(
                lost, 0,
                "intel-iommu: gone after {k} of {clean} accesses, {lost} reads of all ones, and Ok"
            ),
        }
    }
}

#[test]
fn surprise_removal_during_queued_bring_up_is_gone() {
    sweep(true);
}

#[test]
fn surprise_removal_during_register_bring_up_is_gone() {
    sweep(false);
}
