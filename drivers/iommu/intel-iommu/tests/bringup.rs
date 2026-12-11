//! Bring-up and translation against the model: handoff, root table, queued
//! and register-based invalidation, a translated device, pass-through for a
//! bystander, faults, caching mode, teardown.

mod common;

use common::*;
use hw::Kind;
use intel_iommu::ctrl::State;
use intel_iommu::wire::fault::{Access, reason};
use intel_iommu::wire::{ContextEntry, IotlbInv};
use intel_iommu::{Error, Invalid, Perms, Unsupported, Wait};
use intel_iommu_model::{ModelConfig, Stats};
use sim::DmaBuffer;
use sim::trace::only_reads;

#[test]
fn attach_only_reads() {
    let (sim, ctrl) = world(ModelConfig::default());
    assert_eq!(ctrl.state(), State::New);
    assert!(only_reads(&sim.trace()));
    let caps = ctrl.caps();
    assert_eq!(caps.version(), (1, 0));
    assert_eq!(caps.mgaw(), 48);
    assert_eq!(ctrl.agaw(), intel_iommu::Agaw::L4);
    assert!(caps.queued_invalidation() && caps.pass_through() && caps.psi());
    assert_eq!(caps.fault_reg_offset(), 0x220);
    assert_eq!(caps.iotlb_reg_offset(), 0xf0);
    assert_eq!(caps.num_domains(), 65536);
}

#[test]
fn handoff_turns_off_what_firmware_left_on() {
    let (sim, mut ctrl) = world(ModelConfig {
        firmware_translation: Some(0x1000_0000),
        ..ModelConfig::default()
    });
    assert!(ctrl.detected().translation_was_enabled);
    sim.run(ctrl.handoff(&sim)).unwrap();
    assert_eq!(ctrl.state(), State::Disabled);
    assert!(!sim.with_device(|m, _| m.translating()));
    assert!(
        sim.events()
            .iter()
            .any(|e| e.contains("TranslationDisable"))
    );
}

/// The whole story with either invalidation interface: a translated
/// device, a pass-through bystander, an unattached one, faults decoded,
/// translation off again.
fn translate_one_device(queued: bool) {
    let (sim, mut ctrl) = world(ModelConfig::default());
    let mut rig = bring_up(&sim, &mut ctrl, queued);
    assert_eq!(ctrl.state(), State::RootSet);
    assert_eq!(ctrl.queue_enabled(), queued);

    let mut dom = domain(&sim, &ctrl, 2, 8);
    let data = sim.alloc(2 * 4096, 4096);
    let pa = data.bus_addr().0;
    let iova = 0x4000_0000;
    map(&sim, &mut ctrl, &mut rig, &mut dom, iova, pa, 2 * 4096);
    attach(&sim, &mut ctrl, &mut rig, NVME, &dom);
    let pt = ContextEntry::pass_through(1, ctrl.caps().max_agaw().unwrap());
    let f = rig.root.attach(&sim, &ctrl.unit(), OTHER, pt).unwrap();
    apply(&sim, &mut ctrl, &mut rig, f);
    sim.run(ctrl.enable_translation(&sim)).unwrap();
    assert_eq!(ctrl.state(), State::Translating);

    // The translated device reaches the buffer through its IOVA.
    let msg: Vec<u8> = (0..6000u32).map(|i| (i * 13) as u8).collect();
    dev_write(&sim, NVME, iova, &msg).unwrap();
    assert_eq!(phys(&sim, pa, msg.len()), msg);
    assert_eq!(dev_read(&sim, NVME, iova + 100, 50).unwrap(), msg[100..150]);
    assert_eq!(
        dom.translate(iova + 0x1234).unwrap().unwrap().pa,
        pa + 0x1234
    );

    // The bystander's DMA passes through.
    dev_write(&sim, OTHER, pa, b"pass").unwrap();
    assert_eq!(phys(&sim, pa, 4), b"pass");

    // An unmapped IOVA faults; the record decodes like Linux prints it.
    let f = dev_read(&sim, NVME, 0x7000_0000, 8).unwrap_err();
    assert_eq!(f.reason, reason::NO_READ);
    let irq = ctrl.take_faults();
    let got: Vec<_> = irq.faults().copied().collect();
    assert_eq!(got.len(), 1);
    assert_eq!(got[0].source, NVME);
    assert_eq!(got[0].addr, 0x7000_0000);
    assert_eq!(got[0].access, Access::Read);
    assert_eq!(
        got[0].to_string(),
        "[DMA Read NO_PASID] Request device [00:03.0] fault addr 0x70000000 [fault reason 0x06] PTE Read access is not set"
    );
    assert_eq!(
        sim.with_device(|m, _| m.fsts()) & 0b11,
        0,
        "records cleared"
    );
    assert!(ctrl.take_faults().faults().next().is_none());

    // A device with no context entry is blocked.
    let blocked = intel_iommu::SourceId::new(0, 4, 0);
    let f = dev_write(&sim, blocked, pa, b"x").unwrap_err();
    assert_eq!(f.reason, reason::CONTEXT_NOT_PRESENT);
    assert_eq!(ctrl.take_faults().faults().count(), 1);

    // Translation off: everything passes through again.
    sim.run(ctrl.disable_translation(&sim)).unwrap();
    assert_eq!(ctrl.state(), State::RootSet);
    dev_write(&sim, blocked, pa, b"free").unwrap();
    assert_eq!(phys(&sim, pa, 4), b"free");
    if queued {
        sim.run(ctrl.disable_queue(&sim)).unwrap();
        assert!(!sim.with_device(|m, _| m.queue_enabled()));
        assert!(sim.with_device(|m, _| m.stats()).waits >= 1);
    }
}

#[test]
fn translates_with_queued_invalidation() {
    translate_one_device(true);
}

#[test]
fn translates_with_register_invalidation() {
    translate_one_device(false);
}

#[test]
fn large_pages_are_used_where_aligned() {
    let (sim, mut ctrl) = world(ModelConfig::default());
    let mut rig = bring_up(&sim, &mut ctrl, true);
    let mut dom = domain(&sim, &ctrl, 3, 8);
    let data = sim.alloc(4 << 20, 2 << 20);
    let pa = data.bus_addr().0;
    assert_eq!(pa % (2 << 20), 0);
    map(&sim, &mut ctrl, &mut rig, &mut dom, 0x20_0000, pa, 4 << 20);
    let t = dom.translate(0x20_0000 + 0x12_3456).unwrap().unwrap();
    assert_eq!(t.page_size, 2 << 20);
    assert_eq!(t.pa, pa + 0x12_3456);
    // Top, level 3, level 2: two leaves of 2 MiB in one level-2 table.
    assert_eq!(dom.table_pages().0, 3);
    attach(&sim, &mut ctrl, &mut rig, NVME, &dom);
    sim.run(ctrl.enable_translation(&sim)).unwrap();
    dev_write(&sim, NVME, 0x20_0000 + (3 << 20), b"big").unwrap();
    assert_eq!(phys(&sim, pa + (3 << 20), 3), b"big");
    // Unmapping half a large page is refused; a whole one works.
    assert_eq!(
        dom.unmap(0x20_0000, 4096).unwrap_err(),
        Invalid::SplitLargePage {
            iova: 0x20_0000,
            size: 2 << 20
        }
        .into()
    );
    let f = dom.unmap(0x20_0000, 2 << 20).unwrap();
    apply(&sim, &mut ctrl, &mut rig, f);
    assert!(dev_write(&sim, NVME, 0x20_0000, b"x").is_err());
    dev_write(&sim, NVME, 0x40_0000, b"ok").unwrap();
}

#[test]
fn unmap_is_not_visible_until_flushed() {
    let (sim, mut ctrl) = world(ModelConfig::default());
    let mut rig = bring_up(&sim, &mut ctrl, true);
    let mut dom = domain(&sim, &ctrl, 2, 8);
    let data = sim.alloc(4096, 4096);
    map(
        &sim,
        &mut ctrl,
        &mut rig,
        &mut dom,
        0x1000,
        data.bus_addr().0,
        4096,
    );
    attach(&sim, &mut ctrl, &mut rig, NVME, &dom);
    sim.run(ctrl.enable_translation(&sim)).unwrap();
    dev_write(&sim, NVME, 0x1000, b"a").unwrap(); // fills the IOTLB
    let f = dom.unmap(0x1000, 4096).unwrap();
    assert_eq!(
        f.iotlb,
        Some(IotlbInv::Pages {
            did: 2,
            addr: 0x1000,
            am: 0,
            ih: false
        })
    );
    assert!(dom.translate(0x1000).unwrap().is_none());
    // The unit still holds the old translation: the flush is what ends it.
    dev_write(&sim, NVME, 0x1000, b"b").unwrap();
    apply(&sim, &mut ctrl, &mut rig, f);
    assert_eq!(
        dev_write(&sim, NVME, 0x1000, b"c").unwrap_err().reason,
        reason::NO_WRITE
    );
}

#[test]
fn caching_mode_needs_the_flushes_linux_issues() {
    let (sim, mut ctrl) = world(ModelConfig::caching_mode());
    assert!(ctrl.caps().caching_mode());
    let mut rig = bring_up(&sim, &mut ctrl, true);
    let mut dom = domain(&sim, &ctrl, 2, 8);
    let data = sim.alloc(2 * 4096, 4096);
    let pa = data.bus_addr().0;
    sim.run(ctrl.enable_translation(&sim)).unwrap();

    // Bus 0 has a context table (a bystander passes through), but not
    // yet an entry for the device: the unit caches the not-present entry
    // (tagged domain 0).
    let pt = ContextEntry::pass_through(1, ctrl.caps().max_agaw().unwrap());
    let f = rig.root.attach(&sim, &ctrl.unit(), OTHER, pt).unwrap();
    apply(&sim, &mut ctrl, &mut rig, f);
    assert_eq!(
        dev_write(&sim, NVME, 0x1000, b"x").unwrap_err().reason,
        reason::CONTEXT_NOT_PRESENT
    );
    let f = rig
        .root
        .attach(&sim, &ctrl.unit(), NVME, dom.context_entry())
        .unwrap();
    assert!(f.context.is_some() && f.iotlb.is_some());
    assert_eq!(
        dev_write(&sim, NVME, 0x1000, b"x").unwrap_err().reason,
        reason::CONTEXT_NOT_PRESENT,
        "stale cached context entry until flushed"
    );
    apply(&sim, &mut ctrl, &mut rig, f);

    // Not-present translations are cached too: a map owes a PSI.
    assert!(dev_write(&sim, NVME, 0x1000, b"x").is_err());
    let f = dom.map(&sim, 0x1000, pa, 4096, Perms::RW).unwrap();
    assert!(matches!(f.iotlb, Some(IotlbInv::Pages { did: 2, .. })));
    assert!(
        dev_write(&sim, NVME, 0x1000, b"x").is_err(),
        "stale not-present"
    );
    apply(&sim, &mut ctrl, &mut rig, f);
    dev_write(&sim, NVME, 0x1000, b"x").unwrap();
    ctrl.take_faults();
}

#[test]
fn detach_blocks_the_device() {
    let (sim, mut ctrl) = world(ModelConfig::default());
    let mut rig = bring_up(&sim, &mut ctrl, false);
    let mut dom = domain(&sim, &ctrl, 2, 8);
    let data = sim.alloc(4096, 4096);
    map(
        &sim,
        &mut ctrl,
        &mut rig,
        &mut dom,
        0,
        data.bus_addr().0,
        4096,
    );
    attach(&sim, &mut ctrl, &mut rig, NVME, &dom);
    sim.run(ctrl.enable_translation(&sim)).unwrap();
    dev_write(&sim, NVME, 0, b"x").unwrap();
    assert_eq!(
        rig.root
            .attach(&sim, &ctrl.unit(), NVME, dom.context_entry())
            .unwrap_err(),
        Invalid::Attached { sid: NVME.0 }.into()
    );
    let f = rig.root.detach(NVME).unwrap();
    assert!(f.context.is_some());
    apply(&sim, &mut ctrl, &mut rig, f);
    assert_eq!(
        dev_write(&sim, NVME, 0, b"x").unwrap_err().reason,
        reason::CONTEXT_NOT_PRESENT
    );
    assert!(rig.root.detach(NVME).unwrap().is_none());
    ctrl.take_faults();
}

#[test]
fn several_fault_records_drain_in_order_and_overflow_is_reported() {
    let (sim, mut ctrl) = world(ModelConfig {
        fault_records: 4,
        ..ModelConfig::default()
    });
    let mut rig = bring_up(&sim, &mut ctrl, true);
    let dom = domain(&sim, &ctrl, 2, 4);
    attach(&sim, &mut ctrl, &mut rig, NVME, &dom);
    sim.run(ctrl.enable_translation(&sim)).unwrap();
    for i in 0..6u64 {
        assert!(dev_write(&sim, NVME, i << 12, b"x").is_err());
    }
    let irq = ctrl.take_faults();
    let addrs: Vec<u64> = irq.faults().map(|f| f.addr).collect();
    assert_eq!(addrs, [0, 0x1000, 0x2000, 0x3000]);
    assert!(irq.faults().all(|f| f.access == Access::Write));
    assert!(irq.status.is_set(intel_iommu::regs::Fsts::PFO));
    // Acknowledged: new faults are recorded again, from where the unit is.
    assert!(dev_write(&sim, NVME, 0x9000, b"x").is_err());
    let next: Vec<u64> = ctrl.take_faults().faults().map(|f| f.addr).collect();
    assert_eq!(next, [0x9000]);
}

#[test]
fn queued_invalidation_waits_for_the_unit() {
    let (sim, mut ctrl) = world(ModelConfig {
        queue_latency: Some(core::time::Duration::from_micros(50)),
        ..ModelConfig::default()
    });
    let mut rig = bring_up(&sim, &mut ctrl, true);
    let q = rig.queue.as_mut().unwrap();
    let t = q
        .submit(&sim, &intel_iommu::Flush::root_table(ctrl.caps()))
        .unwrap();
    assert!(!q.poll(&sim, t).unwrap(), "not before the latency");
    sim.advance(core::time::Duration::from_micros(60));
    assert!(q.poll(&sim, t).unwrap());
    // A wait with nothing before it is a barrier.
    let t2 = q.submit(&sim, &intel_iommu::Flush::NONE).unwrap();
    assert_eq!(t2.seq, t.seq + 1);
    sim.advance(core::time::Duration::from_micros(60));
    assert!(q.poll(&sim, t2).unwrap());
}

#[test]
fn a_rejected_descriptor_is_reported_and_the_queue_recovers() {
    let (sim, mut ctrl) = world(ModelConfig::default());
    let mut rig = bring_up(&sim, &mut ctrl, true);
    sim.with_device(|m, _| m.inject(intel_iommu_model::Fault::RejectDescriptor(2)));
    let flush = intel_iommu::Flush::root_table(ctrl.caps());
    let r = try_apply(&sim, &mut ctrl, &mut rig, flush);
    let Err(Error::Device(intel_iommu::Fault::QueueError { iqei, .. })) = r else {
        panic!("{r:?}")
    };
    assert_eq!(iqei, 1);
    // The queue was drained past the bad descriptor and works again.
    apply(&sim, &mut ctrl, &mut rig, flush);
    assert_eq!(sim.with_device(|m, _| m.fsts()) & (1 << 4), 0);
}

#[test]
fn a_full_queue_refuses_until_the_unit_catches_up() {
    let (sim, mut ctrl) = world(ModelConfig {
        queue_latency: Some(core::time::Duration::from_millis(1)),
        ..ModelConfig::default()
    });
    let mut rig = bring_up(&sim, &mut ctrl, true);
    let q = rig.queue.as_mut().unwrap();
    let flush = intel_iommu::Flush::root_table(ctrl.caps());
    let mut n = 0;
    let full = loop {
        match q.submit(&sim, &flush) {
            Ok(_) => n += 1,
            Err(e) => break e,
        }
    };
    assert_eq!(full, intel_iommu::Fault::QueueFull.into());
    assert_eq!(n, 255 / 3);
    // The async path waits for room, then for its own wait descriptor.
    sim.run(q.invalidate(&sim, flush)).unwrap();
}

#[test]
fn a_hung_unit_times_out_with_the_wait_named() {
    let (sim, mut ctrl) = world_with(ModelConfig::default(), fast());
    sim.run(ctrl.handoff(&sim)).unwrap();
    sim.with_device(|m, _| m.inject(intel_iommu_model::Fault::Hang));
    let root = intel_iommu::RootTable::new(sim.alloc(2 * 4096, 4096)).unwrap();
    let e = sim.run(ctrl.set_root_table(&sim, &root)).unwrap_err();
    assert!(matches!(
        e,
        Error::Timeout {
            waiting_for: Wait::RootTablePointer,
            ..
        }
    ));
    assert_eq!(ctrl.state(), State::Failed);
    assert_eq!(
        sim.run(ctrl.set_root_table(&sim, &root))
            .unwrap_err()
            .kind(),
        Kind::Invalid
    );
}

#[test]
fn a_vanished_unit_is_gone() {
    let (sim, mut ctrl) = world(ModelConfig::default());
    sim.with_device(|m, _| m.vanish());
    assert_eq!(sim.run(ctrl.handoff(&sim)).unwrap_err(), Error::Gone);
    assert!(ctrl.take_faults().is_gone());
    let sim2 = sim::Sim::new(
        intel_iommu_model::IommuModel::new(ModelConfig::default()),
        sim::DMA_BASE,
    );
    sim2.with_device(|m, _| m.vanish());
    assert_eq!(
        intel_iommu::Controller::new(sim2.mmio(), config())
            .err()
            .unwrap(),
        Error::Gone
    );
}

#[test]
fn write_buffer_and_protected_memory_units() {
    let (sim, mut ctrl) = world(ModelConfig {
        rwbf: true,
        pmr: true,
        ..ModelConfig::default()
    });
    let mut rig = bring_up(&sim, &mut ctrl, false);
    let before = sim.with_device(|m, _| m.stats()).write_buffer_flushes;
    assert!(before >= 1, "set_root_table flushes the write buffer");
    let mut dom = domain(&sim, &ctrl, 2, 4);
    let data = sim.alloc(4096, 4096);
    let f = dom
        .map(&sim, 0, data.bus_addr().0, 4096, Perms::READ)
        .unwrap();
    assert!(f.write_buffer && f.iotlb.is_none());
    apply(&sim, &mut ctrl, &mut rig, f);
    assert_eq!(
        sim.with_device(|m, _| m.stats()).write_buffer_flushes,
        before + 1
    );
    sim.run(ctrl.enable_translation(&sim)).unwrap();
    let pmen: u32 = hw::Mmio::read(ctrl.mmio(), intel_iommu::regs::DMAR_PMEN_REG).0;
    assert_eq!(pmen, 0, "protected memory released after TE");
    attach(&sim, &mut ctrl, &mut rig, NVME, &dom);
    assert_eq!(
        dev_write(&sim, NVME, 0, b"x").unwrap_err().reason,
        reason::NO_WRITE,
        "read-only mapping"
    );
    assert!(dev_read(&sim, NVME, 0, 1).is_ok());
}

#[test]
fn domain_errors_change_nothing() {
    let (sim, mut ctrl) = world(ModelConfig {
        large_pages: 0,
        ..ModelConfig::default()
    });
    let rig = bring_up(&sim, &mut ctrl, true);
    drop(rig);
    let unit = ctrl.unit();
    for did in [0u16, 1] {
        assert!(matches!(
            intel_iommu::Domain::new(sim.alloc(4096, 4096), did, &unit),
            Err(Error::Invalid(Invalid::DomainId { .. }))
        ));
    }
    // Room for the top table plus two more: a map needing three fails whole.
    let mut dom = domain(&sim, &ctrl, 2, 3);
    let e = dom.map(&sim, 0, 0x1000_0000, 4096, Perms::RW).unwrap_err();
    assert_eq!(e, Invalid::OutOfTablePages { need: 3, free: 2 }.into());
    assert_eq!(dom.table_pages().0, 1);
    assert!(dom.translate(0).unwrap().is_none());
    let mut dom = domain(&sim, &ctrl, 2, 8);
    let f = dom.map(&sim, 0x1000, 0x2000_0000, 0x3000, Perms::RW);
    assert!(f.is_ok());
    assert_eq!(
        dom.map(&sim, 0, 0x3000_0000, 0x3000, Perms::RW)
            .unwrap_err(),
        Invalid::AlreadyMapped { iova: 0x1000 }.into()
    );
    assert!(dom.translate(0).unwrap().is_none(), "nothing half-mapped");
    assert_eq!(
        dom.unmap(0x1000, 0x4000).unwrap_err(),
        Invalid::NotMapped { iova: 0x4000 }.into()
    );
    assert!(
        dom.translate(0x1000).unwrap().is_some(),
        "nothing half-unmapped"
    );
    assert_eq!(
        dom.map(&sim, 0x123, 0, 4096, Perms::RW).unwrap_err(),
        Invalid::Unaligned { addr: 0x123 }.into()
    );
    assert_eq!(
        dom.map(&sim, 1 << 48, 0, 4096, Perms::RW)
            .unwrap_err()
            .kind(),
        Kind::Invalid
    );
    assert_eq!(
        dom.map(&sim, 0x8000, 0, 4096, Perms::NONE).unwrap_err(),
        Invalid::NoPermission.into()
    );
    assert_eq!(dom.unmap(0, 0).unwrap_err(), Invalid::EmptyRange.into());
}

#[test]
fn pass_through_needs_the_capability_and_queue_needs_qi() {
    let (sim, mut ctrl) = world(ModelConfig {
        pass_through: false,
        queued_invalidation: false,
        ..ModelConfig::default()
    });
    let mut rig = bring_up(&sim, &mut ctrl, false);
    let pt = ContextEntry::pass_through(1, intel_iommu::Agaw::L4);
    assert_eq!(
        rig.root.attach(&sim, &ctrl.unit(), OTHER, pt).unwrap_err(),
        Unsupported::PassThrough.into()
    );
    let mut q = intel_iommu::InvQueue::new(
        sim.mmio(),
        sim.alloc(4096, 4096),
        sim.alloc(4, 4),
        &ctrl.unit(),
        ctrl.config().timeouts,
    )
    .unwrap();
    assert_eq!(
        sim.run(ctrl.enable_queue(&sim, &mut q)).unwrap_err(),
        Unsupported::QueuedInvalidation.into()
    );
    let _ = &mut rig;
}

#[test]
fn context_tables_run_out_per_bus() {
    let (sim, mut ctrl) = world(ModelConfig::default());
    let _ = bring_up(&sim, &mut ctrl, false);
    let mut root = intel_iommu::RootTable::new(sim.alloc(2 * 4096, 4096)).unwrap();
    let dom = domain(&sim, &ctrl, 2, 2);
    let unit = ctrl.unit();
    let f = root
        .attach(
            &sim,
            &unit,
            intel_iommu::SourceId::new(0, 1, 0),
            dom.context_entry(),
        )
        .unwrap();
    assert!(f.is_none(), "no caching mode, no RWBF: nothing owed");
    let f = root
        .attach(
            &sim,
            &unit,
            intel_iommu::SourceId::new(0, 2, 0),
            dom.context_entry(),
        )
        .unwrap();
    assert!(f.is_none());
    assert_eq!(
        root.attach(
            &sim,
            &unit,
            intel_iommu::SourceId::new(1, 0, 0),
            dom.context_entry()
        )
        .unwrap_err(),
        Invalid::OutOfContextTables { bus: 1 }.into()
    );
    assert_eq!(root.context_tables(), (1, 1));
    let e = root.entry(intel_iommu::SourceId::new(0, 2, 0)).unwrap();
    assert_eq!(e, dom.context_entry());
    let _ = Stats::default();
}

#[test]
fn dmar_table_names_the_unit() {
    let t = intel_iommu::wire::dmar::example();
    let d = intel_iommu::wire::dmar::Dmar::parse(&t).unwrap();
    let u = d.units().next().unwrap();
    assert_eq!(u.address, 0xfed9_0000);
}
