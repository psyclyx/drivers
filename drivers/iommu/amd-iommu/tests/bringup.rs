//! Bring-up, translation, faults and recovery against the model: handoff,
//! enable, a translated device, pass-through and blocked devices, the
//! caches that need invalidating, large pages, the event log, illegal
//! commands, hangs and overflow, IVRS-driven configuration.

mod common;

use amd_iommu::ctrl::{Config, Escalation, State};
use amd_iommu::regs::{Control, Status};
use amd_iommu::wire::cmd::{CMD_INV_DEV_ENTRY, Cmd};
use amd_iommu::wire::event::EventKind;
use amd_iommu::wire::ivrs::{Ivrs, example};
use amd_iommu::wire::{Dte, Flush, Perms};
use amd_iommu::{Error, Fault, Invalid, Popped, Wait};
use amd_iommu_model::{AmdIommuModel, CAP_OFFSET, ModelConfig, QEMU_EFR};
use common::*;
use hw::Kind;
use sim::DmaBuffer;
use sim::trace::only_reads;

#[test]
fn attach_only_reads() {
    let (sim, ctrl) = world(ModelConfig::default());
    assert_eq!(ctrl.state(), State::New);
    assert!(only_reads(&sim.trace()));
    let f = ctrl.features();
    assert_eq!(f.raw(), QEMU_EFR);
    assert!(f.invalidate_all());
    assert_eq!(f.host_levels(), Some(6));
    let u = ctrl.unit();
    assert_eq!(u.va_bits, Some(64));
    assert!(!u.np_cache);
    assert!(!ctrl.detected().translation_was_enabled);
}

#[test]
fn handoff_turns_off_what_firmware_left_on() {
    let (sim, mut ctrl) = world(ModelConfig {
        firmware_enabled: true,
        ..ModelConfig::default()
    });
    assert!(ctrl.detected().translation_was_enabled);
    sim.run(ctrl.handoff(&sim)).unwrap();
    assert_eq!(ctrl.state(), State::Disabled);
    assert!(!sim.with_device(|m, _| m.enabled()));
    assert!(
        sim.logs()
            .iter()
            .any(|(_, l)| l.contains("not in kdump mode"))
    );
    assert!(sim.events().iter().any(|e| e.contains("CommandBufferStop")));
}

#[test]
fn enable_programs_what_linux_programs() {
    let (sim, mut ctrl) = world(ModelConfig::default());
    let rig = bring_up(&sim, &mut ctrl);
    assert_eq!(ctrl.state(), State::Running);
    let c = Control(sim.with_device(|m, _| m.control()));
    for f in [
        Control::IOMMU_EN,
        Control::CMDBUF_EN,
        Control::EVT_LOG_EN,
        Control::COHERENT_EN,
    ] {
        assert!(c.is_set(f), "{c:#x?}");
    }
    assert!(!c.is_set(Control::EVT_INT_EN));
    assert_eq!(c.get(Control::INV_TIMEOUT), 4);
    let s = ctrl.status();
    assert!(s.is_set(Status::CMDBUF_RUN) && s.is_set(Status::EVT_RUN));
    // amd_iommu_flush_all_caches() with FEATURE_IA: one INVALIDATE_IOMMU_ALL.
    let st = sim.with_device(|m, _| m.stats());
    assert_eq!((st.invalidate_all, st.stores), (1, 1));
    assert_eq!(rig.table.base_register().0 & 0x1ff, 1);
    let mut again = common::rig(&sim, &ctrl);
    assert!(matches!(
        sim.run(ctrl.enable(&sim, &again.table, &mut again.cmd, &mut again.log)),
        Err(Error::Invalid(Invalid::State {
            state: State::Running
        }))
    ));
}

#[test]
fn flush_all_without_invalidate_all_loops_like_linux() {
    let (sim, mut ctrl) = world(ModelConfig::without_invalidate_all());
    let _rig = bring_up(&sim, &mut ctrl);
    let st = sim.with_device(|m, _| m.stats());
    assert_eq!(st.invalidate_all, 0);
    assert_eq!(st.dte_invalidations, 256);
    assert_eq!(st.irt_invalidations, 256);
    assert_eq!(st.page_invalidations, 256);
}

/// The whole story: a translated device, a bystander passed through, an
/// untouched one, faults logged and decoded, teardown.
#[test]
fn translate_one_device() {
    let (sim, mut ctrl) = world(ModelConfig::default());
    let mut rig = bring_up(&sim, &mut ctrl);
    let mut dom = domain(&sim, &ctrl, DOMID, 8);
    let data = sim.alloc(2 * 4096, 4096);
    let pa = data.bus_addr().0;
    let iova = 0x4000_0000;
    map(&sim, &mut rig, &mut dom, iova, pa, 2 * 4096);
    attach(&sim, &mut rig, NVME, &dom);
    let f = rig.table.pass_through(&sim, OTHER, 1).unwrap();
    apply(&sim, &mut rig, f);

    let msg: Vec<u8> = (0..6000u32).map(|i| (i * 13) as u8).collect();
    dev_write(&sim, NVME, iova, &msg).unwrap();
    assert_eq!(phys(&sim, pa, msg.len()), msg);
    assert_eq!(dev_read(&sim, NVME, iova + 100, 50).unwrap(), msg[100..150]);
    let t = dom.translate(iova + 0x1234).unwrap().unwrap();
    assert_eq!((t.pa, t.page_size), (pa + 0x1234, 4096));

    // The bystander passes through, so does a device nobody touched (V = 0).
    let other = sim.alloc(4096, 4096);
    dev_write(&sim, OTHER, other.bus_addr().0, b"bystander").unwrap();
    dev_write(&sim, 0x30, other.bus_addr().0 + 16, b"untouched").unwrap();
    assert_eq!(phys(&sim, other.bus_addr().0, 9), b"bystander");

    // An unmapped IOVA faults and is logged.
    let bad = 0x20_0000_0000;
    let e = dev_write(&sim, NVME, bad, b"x").unwrap_err();
    assert_eq!(e.kind, EventKind::IoPageFault);
    let logged = events(&sim, &mut rig);
    assert_eq!(logged.len(), 1);
    let ev = logged[0];
    assert_eq!(
        (ev.devid, ev.address, ev.pasid),
        (NVME, bad, u32::from(DOMID))
    );
    assert!(ev.is_write() && ev.is_memory());
    let fault = ev.fault().unwrap();
    assert_eq!(fault.device, u32::from(NVME));
    assert_eq!(fault.access, iommu::Access::Write);
    assert_eq!(fault.reason, iommu::Reason::Unmapped);
    assert_eq!(
        ev.to_string(),
        "Event logged [IO_PAGE_FAULT device=00:04.0 domain=0x0002 address=0x2000000000 flags=0x0020]"
    );
    let irq = ctrl.take_irq();
    assert!(irq.events() && !irq.overflowed() && !irq.still_pending());
    assert_eq!(ctrl.on_irq(&sim, irq), Escalation::None);
    assert!(!ctrl.status().is_set(Status::EVT_INT));
    assert_eq!(rig.log.pop(&sim).unwrap(), Popped::Empty);

    // Read-only mapping: a write is a permission fault.
    let ro = sim.alloc(4096, 4096);
    assert!(
        dom.map(
            &sim,
            0x5000_0000,
            ro.bus_addr().0,
            4096,
            Perms {
                read: true,
                write: false
            }
        )
        .unwrap()
        .is_none()
    );
    dev_read(&sim, NVME, 0x5000_0000, 8).unwrap();
    let e = dev_write(&sim, NVME, 0x5000_0000, b"no").unwrap_err();
    assert_eq!(e.fault().unwrap().reason, iommu::Reason::Permission);

    // Unmap and its flush: the device faults there again.
    let f = dom.unmap(iova, 2 * 4096).unwrap();
    apply(&sim, &mut rig, f);
    assert!(dev_read(&sim, NVME, iova, 8).is_err());
    // Detach: Linux's blocking entry.
    let f = rig.table.detach(&sim, NVME).unwrap();
    assert_eq!(f.old_domain, Some(DOMID));
    apply(&sim, &mut rig, f);
    assert_eq!(rig.table.entry(NVME).unwrap(), Dte::blocked());
    assert!(dev_read(&sim, NVME, 0x5000_0000, 8).is_err());

    sim.run(ctrl.disable(&sim)).unwrap();
    assert_eq!(ctrl.state(), State::Disabled);
    assert!(!sim.with_device(|m, _| m.enabled()));
    // Off: DMA passes through untranslated.
    dev_write(&sim, NVME, pa, b"off").unwrap();
}

/// What a missing flush looks like: the IOMMU keeps its cached device
/// table entry and translations until told.
#[test]
fn caches_hold_until_invalidated() {
    let (sim, mut ctrl) = world(ModelConfig::default());
    let mut rig = bring_up(&sim, &mut ctrl);
    let mut dom = domain(&sim, &ctrl, DOMID, 8);
    let data = sim.alloc(4096, 4096);
    map(&sim, &mut rig, &mut dom, 0x1000, data.bus_addr().0, 4096);
    attach(&sim, &mut rig, NVME, &dom);
    dev_write(&sim, NVME, 0x1000, b"cached").unwrap();

    let stale = dom.unmap(0x1000, 4096).unwrap();
    assert!(
        dev_read(&sim, NVME, 0x1000, 6).is_ok(),
        "the IOTLB still holds the page"
    );
    apply(&sim, &mut rig, stale);
    assert!(dev_read(&sim, NVME, 0x1000, 6).is_err());

    // A new DTE is not seen until INVALIDATE_DEVTAB_ENTRY.
    let f = rig.table.pass_through(&sim, NVME, 1).unwrap();
    assert!(dev_read(&sim, NVME, 0x1000, 6).is_err());
    apply(&sim, &mut rig, f);
    dev_read(&sim, NVME, data.bus_addr().0, 6).unwrap();
}

#[test]
fn np_cache_makes_maps_owe_flushes() {
    let (sim, mut ctrl) = world(ModelConfig::qemu());
    let cs = AmdIommuModel::config_space(&ModelConfig::qemu());
    let caps = ctrl.init_pci(&sim, &cs, u16::from(CAP_OFFSET)).unwrap();
    assert!(caps.header.np_cache() && caps.header.efr());
    assert_eq!(caps.misc.va_size(), 48);
    assert!(ctrl.unit().np_cache);
    let mut rig = bring_up(&sim, &mut ctrl);
    let mut dom = domain(&sim, &ctrl, DOMID, 8);
    attach(&sim, &mut rig, NVME, &dom);
    // A miss is cached as not present.
    assert!(dev_read(&sim, NVME, 0x7000, 8).is_err());
    let data = sim.alloc(0x4000, 4096);
    let f = dom
        .map(&sim, 0x4000, data.bus_addr().0, 0x4000, Perms::RW)
        .unwrap()
        .expect("NpCache: a map owes a flush");
    assert!(f.pages.unwrap().pde && f.pages.unwrap().split);
    assert!(
        dev_read(&sim, NVME, 0x7000, 8).is_err(),
        "not-present is cached"
    );
    apply(&sim, &mut rig, f);
    dev_read(&sim, NVME, 0x7000, 8).unwrap();
    // The unmap's flush goes out in aligned pieces.
    let before = sim.with_device(|m, _| m.stats().page_invalidations);
    let f = dom.unmap(0x4000, 0x4000).unwrap();
    assert_eq!(f.command_count(), 1);
    apply(&sim, &mut rig, f);
    assert_eq!(
        sim.with_device(|m, _| m.stats().page_invalidations),
        before + 1
    );
    assert!(matches!(
        ctrl.init_pci(&sim, &sim::pci::ConfigBytes::new(), 0x40),
        Err(Error::Invalid(Invalid::Capability { id: 0 }))
    ));
}

#[test]
fn large_pages_of_every_kind() {
    let (sim, mut ctrl) = world(ModelConfig::default());
    let mut rig = bring_up(&sim, &mut ctrl);
    let mut dom = domain(&sim, &ctrl, DOMID, 16);
    attach(&sim, &mut rig, NVME, &dom);
    // Physical addresses need not exist for a mapping; the model reads
    // only what is touched, so map onto a real buffer at a large alignment.
    let big = sim.alloc(4 << 20, 2 << 20);
    let pa = big.bus_addr().0;
    // 2 MiB at level 2 (next level 0), 64 KiB at level 1 (16 entries, next level 7).
    map(&sim, &mut rig, &mut dom, 0x4000_0000, pa, 2 << 20);
    map(
        &sim,
        &mut rig,
        &mut dom,
        0x5000_0000,
        pa + (2 << 20),
        64 << 10,
    );
    let t = dom.translate(0x4000_0000 + 0x12_3456).unwrap().unwrap();
    assert_eq!((t.pa, t.page_size), (pa + 0x12_3456, 2 << 20));
    let t = dom.translate(0x5000_0000 + 0xabcd).unwrap().unwrap();
    assert_eq!((t.pa, t.page_size), (pa + (2 << 20) + 0xabcd, 64 << 10));
    dev_write(&sim, NVME, 0x4000_0000 + 0x1f_f000, b"top of 2M").unwrap();
    assert_eq!(phys(&sim, pa + 0x1f_f000, 9), b"top of 2M");
    dev_write(&sim, NVME, 0x5000_0000 + 0xf000, b"top of 64K").unwrap();
    assert_eq!(phys(&sim, pa + (2 << 20) + 0xf000, 10), b"top of 64K");
    // Only 3 table pages: the top, one level 2, one level 1.
    assert_eq!(dom.table_pages().0, 3);
    // A 1 GiB page needs a 1 GiB-aligned physical address: map it onto
    // address 1 GiB (nothing is read there).
    map(&sim, &mut rig, &mut dom, 0x8000_0000, 1 << 30, 1 << 30);
    assert_eq!(
        dom.translate(0x8000_1000).unwrap().unwrap().page_size,
        1 << 30
    );
    // Splitting refused, nothing changed.
    assert!(matches!(
        dom.unmap(0x5000_0000, 0x1000),
        Err(Error::Invalid(Invalid::SplitLargePage {
            size: 0x1_0000,
            ..
        }))
    ));
    assert!(matches!(
        dom.map(&sim, 0x4000_1000, pa, 0x1000, Perms::RW),
        Err(Error::Invalid(Invalid::AlreadyMapped { iova: 0x4000_0000 }))
    ));
    let f = dom.unmap(0x5000_0000, 64 << 10).unwrap();
    apply(&sim, &mut rig, f);
    assert!(dev_read(&sim, NVME, 0x5000_8000, 4).is_err());
    // Re-map that range with 4 KiB pages under the existing level-1 table.
    map(&sim, &mut rig, &mut dom, 0x5000_0000, pa, 0x3000);
    assert_eq!(dom.translate(0x5000_2000).unwrap().unwrap().page_size, 4096);
}

#[test]
fn domains_refuse_what_they_cannot_hold() {
    let (sim, ctrl) = world(ModelConfig::default());
    let mut dom = domain(&sim, &ctrl, DOMID, 2);
    let r = dom.map(&sim, 0, 0x10_0000, 0x1000, Perms::RW);
    assert!(matches!(
        r,
        Err(Error::Invalid(Invalid::OutOfTablePages {
            need: 2,
            free: 1
        }))
    ));
    assert_eq!(dom.table_pages(), (1, 2));
    assert!(matches!(
        dom.map(&sim, 1 << 39, 0, 0x1000, Perms::RW),
        Err(Error::Invalid(Invalid::IovaRange { width: 39, .. }))
    ));
    assert!(matches!(
        dom.map(&sim, 0, 0, 0x1000, Perms::default()),
        Err(Error::Invalid(Invalid::NoPermission))
    ));
    assert!(matches!(
        dom.unmap(0, 0x1000),
        Err(Error::Invalid(Invalid::NotMapped { iova: 0 }))
    ));
    assert!(matches!(
        amd_iommu::Domain::new(sim.alloc(4096, 4096), 1, 7, &ctrl.unit()),
        Err(Error::Invalid(Invalid::Mode { mode: 7 }))
    ));
    let no_hats = amd_iommu::ctrl::Unit {
        va_bits: None,
        ..ctrl.unit()
    };
    assert!(matches!(
        amd_iommu::Domain::new(sim.alloc(4096, 4096), 1, 3, &no_hats),
        Err(Error::Unsupported(amd_iommu::Unsupported::HostTranslation))
    ));
}

#[test]
fn block_all_is_linuxs_default() {
    let (sim, mut ctrl) = world(ModelConfig::default());
    sim.run(ctrl.handoff(&sim)).unwrap();
    let mut rig = common::rig(&sim, &ctrl);
    rig.table.block_all(&sim);
    sim.run(ctrl.enable(&sim, &rig.table, &mut rig.cmd, &mut rig.log))
        .unwrap();
    let buf = sim.alloc(4096, 4096);
    let e = dev_write(&sim, OTHER, buf.bus_addr().0, b"x").unwrap_err();
    assert_eq!(e.kind, EventKind::IoPageFault);
    assert_eq!(rig.table.entry(OTHER).unwrap(), Dte::no_dma());
    // IVHD flags land in the entries.
    let r = amd_iommu::wire::ivrs::Covered {
        first: 0x10,
        last: 0x11,
        flags: 0x40,
        ext: 0,
        alias: None,
    };
    rig.table.apply_acpi(&sim, &r);
    assert_eq!(rig.table.entry(0x11).unwrap().0[2], 1 << 62);
    let f = rig.table.pass_through(&sim, 0x11, 1).unwrap();
    assert_eq!(
        rig.table.entry(0x11).unwrap().0[2],
        1 << 62,
        "IVHD bits survive"
    );
    apply(&sim, &mut rig, f);
    assert!(matches!(
        rig.table.detach(&sim, 0x100),
        Err(Error::Invalid(Invalid::DeviceId {
            devid: 0x100,
            last: 0xff
        }))
    ));
}

#[test]
fn illegal_command_stops_the_buffer_until_reset() {
    let (sim, mut ctrl) = world_with(ModelConfig::default(), fast());
    let mut rig = bring_up(&sim, &mut ctrl);
    sim.with_device(|m, _| m.inject(amd_iommu_model::Fault::RejectCommand(CMD_INV_DEV_ENTRY)));
    let r = sim.run(rig.cmd.invalidate(&sim, &Flush::dte(NVME)));
    assert!(
        matches!(r, Err(Error::Device(Fault::CommandBufferStopped { .. }))),
        "{r:?}"
    );
    let ev = events(&sim, &mut rig);
    assert_eq!(ev.len(), 1);
    assert_eq!(ev[0].kind, EventKind::IllegalCommand);
    assert!(ev[0].fault().is_none());
    ctrl.reset_cmd_buffer(&sim, &mut rig.cmd).unwrap();
    apply(&sim, &mut rig, Flush::dte(NVME));
    assert!(ctrl.status().is_set(Status::CMDBUF_RUN));
}

#[test]
fn hung_iommu_times_out() {
    let (sim, mut ctrl) = world_with(ModelConfig::default(), fast());
    let mut rig = bring_up(&sim, &mut ctrl);
    sim.with_device(|m, _| m.inject(amd_iommu_model::Fault::Hang));
    match sim.run(rig.cmd.invalidate(&sim, &Flush::dte(NVME))) {
        Err(Error::Timeout { waiting_for, .. }) => {
            assert!(matches!(waiting_for, Wait::CompletionWait { .. }));
        }
        r => panic!("{r:?}"),
    }
    let r = sim.run(ctrl.disable(&sim));
    assert!(matches!(
        r,
        Err(Error::Timeout {
            waiting_for: Wait::CommandBufferStop,
            ..
        })
    ));
    assert_eq!(ctrl.state(), State::Failed);
    // The queue fills: the sync primitive says so instead of waiting.
    let mut n = 0;
    let err = loop {
        match rig.cmd.submit(&sim, &Flush::dte(NVME)) {
            Ok(_) => n += 1,
            Err(e) => break e,
        }
    };
    assert_eq!(err, Error::Device(Fault::CommandBufferFull));
    assert!(n > 100);
}

#[test]
fn completion_store_lost_times_out() {
    let (sim, mut ctrl) = world_with(ModelConfig::default(), fast());
    let mut rig = bring_up(&sim, &mut ctrl);
    sim.with_device(|m, _| m.inject(amd_iommu_model::Fault::DropStore));
    let r = sim.run(rig.cmd.invalidate(&sim, &Flush::NONE));
    assert_eq!(r.unwrap_err().kind(), Kind::Timeout);
}

#[test]
fn submit_and_poll_without_waiting() {
    let (sim, mut ctrl) = world(ModelConfig {
        cmd_latency: Some(core::time::Duration::from_micros(50)),
        ..ModelConfig::default()
    });
    let mut rig = bring_up(&sim, &mut ctrl);
    let t = rig.cmd.submit(&sim, &Flush::domain(DOMID)).unwrap();
    assert!(!rig.cmd.poll(&sim, t).unwrap());
    sim.advance(core::time::Duration::from_micros(60));
    assert!(rig.cmd.poll(&sim, t).unwrap());
    // Moving the buffer between contexts.
    let st = rig.cmd.state();
    let (ring, sem) = rig.cmd.into_buffers();
    let mut cmd =
        amd_iommu::CmdBuffer::from_parts(sim.mmio(), ring, sem, ctrl.config().timeouts, st)
            .unwrap();
    assert_eq!(cmd.seq(), t.seq);
    sim.run(cmd.issue(&sim, [Cmd::inv_dte(NVME), Cmd::inv_all()]))
        .unwrap();
}

#[test]
fn event_log_overflow_and_restart() {
    let (sim, mut ctrl) = world_with(
        ModelConfig::default(),
        Config {
            event_interrupt: true,
            ..config()
        },
    );
    sim.run(ctrl.handoff(&sim)).unwrap();
    let mut rig = common::rig(&sim, &ctrl);
    // A 256-record log.
    rig.log = amd_iommu::EventLog::new(sim.mmio(), sim.alloc(4096, 4096)).unwrap();
    rig.table.block_all(&sim);
    sim.run(ctrl.enable(&sim, &rig.table, &mut rig.cmd, &mut rig.log))
        .unwrap();
    for i in 0..300u64 {
        let _ = dev_read(&sim, NVME, i << 12, 4);
    }
    assert!(sim.irq_asserted());
    let irq = ctrl.irq_handle().take_irq();
    assert!(irq.events() && irq.overflowed());
    assert_eq!(ctrl.on_irq(&sim, irq), Escalation::RestartEventLog);
    assert!(!ctrl.status().is_set(Status::EVT_RUN));
    assert_eq!(events(&sim, &mut rig).len(), 255);
    assert!(ctrl.restart_event_log(&sim).unwrap());
    assert!(ctrl.status().is_set(Status::EVT_RUN));
    let _ = dev_read(&sim, NVME, 0, 4);
    assert_eq!(events(&sim, &mut rig).len(), 1);
    assert!(!ctrl.restart_event_log(&sim).unwrap(), "already running");
}

#[test]
fn a_vanished_iommu_is_gone() {
    let (sim, mut ctrl) = world(ModelConfig::default());
    let mut rig = bring_up(&sim, &mut ctrl);
    sim.with_device(|m, _| m.vanish());
    let r = sim.run(rig.cmd.invalidate(&sim, &Flush::dte(NVME)));
    assert_eq!(r.unwrap_err(), Error::Gone);
    assert!(matches!(rig.log.pop(&sim), Err(Error::Gone)));
    let irq = ctrl.take_irq();
    assert!(irq.is_gone());
    assert_eq!(ctrl.on_irq(&sim, irq), Escalation::Gone);
    assert_eq!(ctrl.state(), State::Failed);
    assert_eq!(sim.run(ctrl.handoff(&sim)).unwrap_err(), Error::Gone);
}

#[test]
fn configured_from_ivrs_and_pci() {
    let t = example();
    let ivrs = Ivrs::parse(&t).unwrap();
    let unit = ivrs.units().next().unwrap();
    let cs = AmdIommuModel::config_space(&ModelConfig::qemu());
    let key = hw::PciKey::read_from(&cs);
    let cfg = Config::for_pci(key, amd_iommu::Cpu::default())
        .unwrap()
        .with_ivrs(&ivrs, &unit)
        .unwrap();
    assert_eq!(cfg.ivhd_flags, 0x11);
    assert_eq!(cfg.ivhd_efr, unit.efr);
    assert_eq!(cfg.last_devid, 0xffff);
    assert!(
        Config::for_pci(
            hw::PciKey::new(hw::PciId::new(0x1b36, 0x10)),
            amd_iommu::Cpu::default()
        )
        .is_none()
    );
    // An IVHD EFR that disagrees with the register wins, and is reported.
    let (sim, mut ctrl) = world_with(
        ModelConfig::default(),
        Config {
            ivhd_efr: Some(QEMU_EFR & !(1 << 6)),
            ..cfg
        },
    );
    assert!(ctrl.detected().efr_mismatch);
    assert!(!ctrl.features().invalidate_all());
    ctrl.init_pci(&sim, &cs, unit.cap_ptr).unwrap();
    sim.run(ctrl.handoff(&sim)).unwrap();
    assert!(sim.logs().iter().any(|(_, l)| l.contains("EFR mismatch")));
}
