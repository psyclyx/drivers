//! Controller bring-up, identification, queue creation, shutdown and the
//! quirks that change those sequences, against the device model.

mod common;

use common::*;
use core::time::Duration;
use nvme::ctrl::{Config, Health, State};
use nvme::error::{Error, Fault, Invalid, Unsupported, Wait};
use nvme::quirks::{PciId, Quirks};
use nvme::regs;
use nvme::wire::admin::{CreateSq, QueuePriority};
use nvme_model::ModelConfig;
use nvme_spec::admin::opcode as admin_op;
use nvme_spec::features::fid;
use nvme_spec::identify::oncs;
use nvme_spec::property::{Cc, Csts};
use nvme_spec::{NsList, Status};
use sim::{Access, DmaBuffer, Instant, Width};

#[test]
fn full_bring_up_to_io_queues() {
    let (sim, mut ctrl) = world(ModelConfig::default());
    assert_eq!(ctrl.state(), State::New);
    let (id, granted) = bring_up(&sim, &mut ctrl, 4);
    assert_eq!(ctrl.state(), State::Ready);
    assert_eq!(granted, 4);
    assert_eq!(id.vid, 0x1b36);
    assert_eq!(&id.mn[..16], b"halos-nvme model");
    assert_eq!(id.nn, 1);
    assert!(id.supports(oncs::DSM));
    assert!(id.sgl_supported());
    assert!(ctrl.aer_outstanding());
    sim.with_device(|m, _| {
        assert!(m.is_ready());
        assert_eq!(m.outstanding_aers(), 1);
        assert_eq!(m.aen_config(), 1 << 8);
    });

    let p1 = make_pair(&sim, &mut ctrl, 1, None);
    let p2 = make_pair(&sim, &mut ctrl, 2, None);
    assert!(p1.is_live() && p2.is_live());
    assert_eq!(p1.vector(), Some(1));
    assert_eq!(p1.depth(), 1024);
    sim.with_device(|m, _| {
        assert_eq!(m.io_sq_ids(), [1, 2]);
        assert_eq!(m.io_cq_ids(), [1, 2]);
    });

    // Linux's register sequence: CC.EN=0, AQA, ASQ, ACQ, CC (EN=0 with
    // config), CC (EN=1), in that order.
    let trace = sim.trace();
    let en0 = find_write(&trace, regs::CC.offset, |v| v & 1 == 0).unwrap();
    let aqa = find_write(&trace, regs::AQA.offset, |_| true).unwrap();
    let asq = find_write(&trace, regs::ASQ.offset, |_| true).unwrap();
    let acq = find_write(&trace, regs::ACQ.offset, |_| true).unwrap();
    let cfg = find_write(&trace, regs::CC.offset, |v| v == 0x0046_0000).unwrap();
    let en1 = find_write(&trace, regs::CC.offset, |v| v == 0x0046_0001).unwrap();
    assert!(
        en0 < aqa && aqa < asq && asq < acq && acq < cfg && cfg < en1,
        "{trace:#?}"
    );
    assert_eq!(
        trace[aqa],
        Access::Write {
            offset: regs::AQA.offset,
            width: Width::W32,
            value: 31 | (31 << 16)
        }
    );
    // Every doorbell write is preceded by a DmaWrite fence.
    let db = regs::sq_tail_doorbell(0, 0).offset;
    for i in 0..trace.len() {
        if sim::trace::find_write(&trace[i..=i], db, |_| true).is_some() {
            assert_eq!(trace[i - 1], Access::Fence(sim::Fence::DmaWrite), "at {i}");
        }
    }
}

#[test]
fn enable_disables_an_already_enabled_controller_first() {
    let (sim, mut ctrl) = world(ModelConfig::default());
    bring_up(&sim, &mut ctrl, 1);
    let _p = make_pair(&sim, &mut ctrl, 1, None);
    sim.clear_trace();
    sim.run(ctrl.enable(&sim)).unwrap();
    let trace = sim.trace();
    // First CC write clears EN; the model drops its queues on that.
    let first_cc = find_write(&trace, regs::CC.offset, |_| true).unwrap();
    assert!(matches!(trace[first_cc], Access::Write { value, .. } if value & 1 == 0));
    sim.with_device(|m, _| {
        assert_eq!(m.io_sq_ids(), Vec::<u16>::new());
        assert!(m.is_ready());
    });
    assert_eq!(ctrl.state(), State::Ready);
    assert!(
        ctrl.identity().is_none(),
        "identity is invalidated by a reset"
    );
}

#[test]
fn page_size_outside_cap_range_is_rejected() {
    let cfg = ModelConfig {
        mpsmin: 1, // 8 KiB minimum
        ..ModelConfig::default()
    };
    let sim = sim::Sim::new(nvme_model::NvmeModel::new(cfg), sim::DMA_BASE);
    let r = attach(&sim, config());
    assert!(matches!(
        r,
        Err(Error::Unsupported(Unsupported::PageSize {
            host_shift: 12,
            min_shift: 13,
            max_shift: 16
        }))
    ));
    // A 64 KiB host page is accepted: CC.MPS = 4.
    let cfg = Config {
        page_shift: 16,
        ..config()
    };
    let mut ctrl = attach(&sim, cfg).unwrap();
    sim.run(ctrl.enable(&sim)).unwrap();
    assert_eq!(sim.with_device(|m, _| m.cc()).get(Cc::MPS), 4);
}

#[test]
fn vanished_controller_is_reported() {
    let (sim, mut ctrl) = world(ModelConfig::default());
    bring_up(&sim, &mut ctrl, 1);
    sim.with_device(|m, _| m.vanish());
    assert_eq!(ctrl.health(), Health::Gone);
    assert!(ctrl.needs_reset());
    assert_eq!(sim.run(ctrl.enable(&sim)), Err(Error::Gone));
    assert_eq!(ctrl.state(), State::Failed);
    assert!(matches!(attach(&sim, config()), Err(Error::Gone)));
}

#[test]
fn ready_timeout_follows_cap_to_and_crto() {
    // CAP.TO = 4 (2 s); the model never becomes ready.
    let cfg = ModelConfig {
        to: 4,
        rdy_latency: Duration::from_secs(100),
        ..ModelConfig::default()
    };
    let (sim, mut ctrl) = world(cfg);
    let t0 = sim.now();
    let r = sim.run(ctrl.enable(&sim));
    assert!(
        matches!(
            r,
            Err(Error::Timeout {
                waiting_for: Wait::Ready,
                ..
            })
        ),
        "{r:?}"
    );
    let elapsed = sim.now() - t0;
    // (4 + 1) / 2 = 2 s, plus up to one poll interval.
    assert!(
        elapsed >= Duration::from_secs(2) && elapsed < Duration::from_millis(2010),
        "{elapsed:?}"
    );
    assert_eq!(ctrl.state(), State::Failed);

    // With CAP.CRWMS and CRTO.CRWMT = 20 (10 s) the larger value wins and
    // the controller gets ready at 5 s.
    let cfg = ModelConfig {
        to: 4,
        crwmt: Some(20),
        rdy_latency: Duration::from_secs(5),
        ..ModelConfig::default()
    };
    let (sim, mut ctrl) = world(cfg);
    sim.run(ctrl.enable(&sim)).unwrap();
    assert!(sim.now() >= Instant::from_nanos(5_000_000_000));
}

#[test]
fn delay_before_chk_rdy_quirk_waits_2300ms() {
    let cfg = Config {
        quirks: Quirks::DELAY_BEFORE_CHK_RDY,
        ..config()
    };
    let (sim, mut ctrl) = world_with(ModelConfig::default(), cfg);
    let t0 = sim.now();
    sim.run(ctrl.enable(&sim)).unwrap();
    let elapsed = sim.now() - t0;
    assert!(elapsed >= Duration::from_millis(2300), "{elapsed:?}");
    // Unquirked, bring-up is two latencies of a millisecond.
    let (sim, mut ctrl) = world(ModelConfig::default());
    sim.run(ctrl.enable(&sim)).unwrap();
    assert!(sim.now() - Instant::ZERO < Duration::from_millis(10));
}

#[test]
fn medium_prio_sq_quirk_sets_qprio() {
    for (quirks, want) in [
        (Quirks::NONE, QueuePriority::Urgent),
        (Quirks::MEDIUM_PRIO_SQ, QueuePriority::Medium),
    ] {
        let cfg = Config { quirks, ..config() };
        let (sim, mut ctrl) = world_with(ModelConfig::default(), cfg);
        bring_up(&sim, &mut ctrl, 1);
        let _p = make_pair(&sim, &mut ctrl, 1, None);
        let sq = sim.with_device(|m, _| {
            m.executed()
                .iter()
                .find(|e| e.sqe.opcode() == admin_op::CREATE_SQ)
                .map(|e| CreateSq::decode(&e.sqe).unwrap())
                .unwrap()
        });
        assert_eq!(sq.priority, want);
        assert_eq!(sq.cqid, 1);
        assert_eq!(sq.size, 1024);
    }
}

#[test]
fn identify_keyed_quirks_are_applied() {
    let cfg = ModelConfig {
        vid: 0x1179,
        mn: "THNSF5256GPUK TOSHIBA",
        ..ModelConfig::default()
    };
    let (sim, mut ctrl) = world(cfg);
    assert!(!ctrl.quirks().contains(Quirks::NO_APST));
    bring_up(&sim, &mut ctrl, 1);
    assert!(ctrl.quirks().contains(Quirks::NO_APST));
    // PCI-id quirks come from the table.
    let intel_qemu = Config::for_pci(hw::PciKey::new(PciId::new(0x8086, 0x5845))).unwrap();
    assert!(intel_qemu.quirks.contains(Quirks::IDENTIFY_CNS));
}

#[test]
fn identify_cns_quirk_blocks_active_list() {
    let cfg = Config::for_pci(hw::PciKey::new(PciId::new(0x8086, 0x5845))).unwrap();
    let (sim, mut ctrl) = world_with(ModelConfig::default(), cfg);
    bring_up(&sim, &mut ctrl, 1);
    let mut buf = sim.alloc(4096, 4096);
    assert_eq!(
        sim.run(ctrl.identify_active_namespaces(&sim, 0, &mut buf)),
        Err(Error::Unsupported(Unsupported::IdentifyCns(2)))
    );
}

#[test]
fn queue_depth_policy_from_cap_and_quirks() {
    let cfg = ModelConfig {
        mqes: 63,
        ..ModelConfig::default()
    };
    let (sim, mut ctrl) = world(cfg);
    assert_eq!(ctrl.geometry().depth, 64);
    bring_up(&sim, &mut ctrl, 1);
    let p = make_pair(&sim, &mut ctrl, 1, None);
    assert_eq!(p.depth(), 64);

    let cfg = Config {
        quirks: Quirks::QDEPTH_ONE,
        ..config()
    };
    let (_sim, ctrl) = world_with(ModelConfig::default(), cfg);
    assert_eq!(ctrl.geometry().depth, 2);

    let cfg = Config {
        quirks: Quirks::SQES_128_BYTES,
        ..config()
    };
    let (_sim, ctrl) = world_with(ModelConfig::default(), cfg);
    assert_eq!(ctrl.geometry().sqe_shift, 7);
}

#[test]
fn identify_namespace_and_active_list() {
    let cfg = ModelConfig {
        nn: 3,
        ns_blocks: 1000,
        lba_shift: 12,
        ..ModelConfig::default()
    };
    let (sim, mut ctrl) = world(cfg);
    bring_up(&sim, &mut ctrl, 1);
    let mut buf = sim.alloc(4096, 4096);
    let ns = sim.run(ctrl.identify_namespace(&sim, 2, &mut buf)).unwrap();
    assert_eq!(ns.nsze, 1000);
    assert!(ns.is_present());
    assert_eq!(ns.block_size(), Some(4096));
    assert_eq!(ns.size_bytes(), 1000 * 4096);
    assert_eq!(ns.eui64, [0x50, 0x55, 0x52, 0x45, 0, 0, 0, 1]);
    // Invalid NSID: the model answers with a status, the driver with Error::Command.
    let r = sim.run(ctrl.identify_namespace(&sim, 9, &mut buf));
    assert!(
        matches!(r, Err(Error::Device(Fault::Command { opcode: 0x06, status })) if status.sc() == Status::INVALID_NS.sc())
    );
    // Active namespace list.
    sim.run(ctrl.identify_active_namespaces(&sim, 0, &mut buf))
        .unwrap();
    let mut raw = vec![0u8; 4096];
    buf.read_bytes(0, &mut raw);
    let list = NsList::new(&raw[..]).unwrap();
    assert_eq!(list.iter().collect::<Vec<_>>(), [1, 2, 3]);
    sim.run(ctrl.identify_active_namespaces(&sim, 2, &mut buf))
        .unwrap();
    buf.read_bytes(0, &mut raw);
    assert_eq!(
        NsList::new(&raw[..]).unwrap().iter().collect::<Vec<_>>(),
        [3]
    );
}

#[test]
fn set_queue_count_negotiation() {
    let cfg = ModelConfig {
        max_io_queues: 3,
        ..ModelConfig::default()
    };
    let (sim, mut ctrl) = world(cfg);
    sim.run(ctrl.enable(&sim)).unwrap();
    assert_eq!(sim.run(ctrl.set_io_queue_count(&sim, 8)).unwrap(), 3);
    assert_eq!(sim.run(ctrl.set_io_queue_count(&sim, 2)).unwrap(), 2);
    // A degraded controller failing the command yields 0 pairs, not an error.
    sim.with_device(|m, _| {
        m.inject(nvme_model::FaultRule {
            qid: Some(0),
            opcode: Some(admin_op::SET_FEATURES),
            fault: nvme_model::Fault::Fail(Status::INVALID_FIELD.with_dnr()),
        });
    });
    assert_eq!(sim.run(ctrl.set_io_queue_count(&sim, 2)).unwrap(), 0);
    // Shared-tags controllers get one queue.
    let cfg = Config {
        quirks: Quirks::SHARED_TAGS,
        ..config()
    };
    let (sim, mut ctrl) = world_with(ModelConfig::default(), cfg);
    sim.run(ctrl.enable(&sim)).unwrap();
    assert_eq!(sim.run(ctrl.set_io_queue_count(&sim, 8)).unwrap(), 1);
    assert_eq!(ctrl.geometry().depth, 1024);
}

#[test]
fn features_roundtrip_through_model() {
    let (sim, mut ctrl) = world(ModelConfig::default());
    bring_up(&sim, &mut ctrl, 1);
    sim.run(ctrl.set_features(&sim, fid::VOLATILE_WC, 0))
        .unwrap();
    assert_eq!(
        sim.run(ctrl.get_features(&sim, fid::VOLATILE_WC, 0))
            .unwrap(),
        0
    );
    sim.run(ctrl.set_features(&sim, fid::VOLATILE_WC, 1))
        .unwrap();
    assert_eq!(
        sim.run(ctrl.get_features(&sim, fid::VOLATILE_WC, 0))
            .unwrap(),
        1
    );
    let r = sim.run(ctrl.set_features(&sim, 0x7f, 0));
    assert!(matches!(
        r,
        Err(Error::Device(Fault::Command { opcode: 0x09, .. }))
    ));
}

#[test]
fn create_sq_failure_deletes_the_cq() {
    let (sim, mut ctrl) = world(ModelConfig::default());
    bring_up(&sim, &mut ctrl, 2);
    sim.with_device(|m, _| {
        m.inject(nvme_model::FaultRule {
            qid: Some(0),
            opcode: Some(admin_op::CREATE_SQ),
            fault: nvme_model::Fault::Fail(Status::QUEUE_SIZE.with_dnr()),
        });
    });
    let geo = ctrl.geometry();
    let sq = sim.alloc(geo.sq_bytes(), 4096);
    let cq = sim.alloc(geo.cq_bytes(), 4096);
    let mut pair = nvme::IoQueuePair::new(1, sq, cq, sim.mmio(), &geo).unwrap();
    let r = sim.run(ctrl.create_io_queue_pair(&sim, &mut pair, Some(1)));
    assert!(
        matches!(r, Err(Error::Device(Fault::Command { opcode: 0x01, .. }))),
        "{r:?}"
    );
    assert!(!pair.is_live());
    sim.with_device(|m, _| {
        assert!(
            m.io_cq_ids().is_empty(),
            "CQ must be deleted after SQ creation failed"
        );
    });
    // The pair can be created afterwards.
    sim.run(ctrl.create_io_queue_pair(&sim, &mut pair, Some(1)))
        .unwrap();
    assert!(pair.is_live());
}

#[test]
fn qid_zero_and_oversized_pairs_are_rejected() {
    let (sim, mut ctrl) = world(ModelConfig::default());
    bring_up(&sim, &mut ctrl, 1);
    let geo = ctrl.geometry();
    let sq = sim.alloc(geo.sq_bytes(), 4096);
    let cq = sim.alloc(geo.cq_bytes(), 4096);
    assert!(matches!(
        Pair::new(0, sq, cq, sim.mmio(), &geo),
        Err(Error::Invalid(nvme::error::Invalid::QueueId(0)))
    ));
    let small = sim.alloc(64, 4096);
    let cq = sim.alloc(geo.cq_bytes(), 4096);
    assert!(matches!(
        Pair::new(1, small, cq, sim.mmio(), &geo),
        Err(Error::Invalid(nvme::error::Invalid::BufferTooSmall { .. }))
    ));
}

#[test]
fn delete_pairs_then_shutdown() {
    let (sim, mut ctrl) = world(ModelConfig {
        rtd3e: 7_000_000,
        ..ModelConfig::default()
    });
    bring_up(&sim, &mut ctrl, 2);
    assert_eq!(ctrl.shutdown_timeout_value(), Duration::from_secs(7));
    let mut p1 = make_pair(&sim, &mut ctrl, 1, None);
    let mut p2 = make_pair(&sim, &mut ctrl, 2, None);
    sim.run(ctrl.delete_io_queue_pair(&sim, &mut p2)).unwrap();
    sim.run(ctrl.delete_io_queue_pair(&sim, &mut p1)).unwrap();
    assert!(!p1.is_live());
    sim.with_device(|m, _| {
        assert!(m.io_sq_ids().is_empty() && m.io_cq_ids().is_empty());
        // Deletion order: SQ before CQ for each pair.
        let ops: Vec<u8> = m
            .executed()
            .iter()
            .map(|e| e.sqe.opcode())
            .filter(|o| matches!(*o, 0x00 | 0x04))
            .collect();
        assert_eq!(ops, [0x00, 0x04, 0x00, 0x04]);
    });
    sim.clear_trace();
    sim.run(ctrl.shutdown(&sim)).unwrap();
    assert_eq!(ctrl.state(), State::ShutDown);
    let csts = sim.with_device(|m, _| m.csts());
    assert_eq!(
        csts.get(Csts::SHST),
        nvme_spec::property::CSTS_SHST_COMPLETE
    );
    assert!(
        csts.is_set(Csts::RDY),
        "shutdown leaves EN/RDY set, as Linux does"
    );
    // The shutdown write keeps EN set and sets SHN = normal.
    let trace = sim.trace();
    let shn = find_write(&trace, regs::CC.offset, |_| true).unwrap();
    assert!(
        matches!(trace[shn], Access::Write { value, .. } if value & 1 == 1 && (value >> 14) & 3 == 1)
    );
    // After a shutdown, admin commands are refused until re-enabled.
    let mut buf = sim.alloc(4096, 4096);
    assert!(matches!(
        sim.run(ctrl.identify_controller(&sim, &mut buf)),
        Err(Error::Invalid(Invalid::NotReady {
            state: State::ShutDown
        }))
    ));
    sim.run(ctrl.enable(&sim)).unwrap();
    assert_eq!(ctrl.state(), State::Ready);
}

#[test]
fn shutdown_timeout_fails_cleanly() {
    let (sim, mut ctrl) = world(ModelConfig {
        shutdown_latency: Duration::from_secs(30),
        ..ModelConfig::default()
    });
    bring_up(&sim, &mut ctrl, 1);
    let r = sim.run(ctrl.shutdown(&sim));
    assert!(matches!(
        r,
        Err(Error::Timeout {
            waiting_for: Wait::ShutdownComplete,
            ..
        })
    ));
    assert_eq!(ctrl.state(), State::Failed);
}

#[test]
fn disable_then_reenable() {
    let (sim, mut ctrl) = world(ModelConfig::default());
    bring_up(&sim, &mut ctrl, 1);
    sim.run(ctrl.disable(&sim)).unwrap();
    assert_eq!(ctrl.state(), State::Disabled);
    assert!(!sim.with_device(|m, _| m.csts()).is_set(Csts::RDY));
    sim.run(ctrl.enable(&sim)).unwrap();
    assert_eq!(ctrl.state(), State::Ready);
}

#[test]
fn subsystem_reset_when_supported() {
    let (sim, mut ctrl) = world(ModelConfig::default());
    bring_up(&sim, &mut ctrl, 1);
    assert!(ctrl.subsystem_reset_supported());
    ctrl.subsystem_reset(&sim).unwrap();
    assert_eq!(ctrl.state(), State::Failed);
    // The model reports NSSRO; the driver sees it and clears it on enable.
    assert_eq!(ctrl.health(), Health::SubsystemResetOccurred);
    assert!(ctrl.needs_reset());
    sim.clear_trace();
    sim.run(ctrl.enable(&sim)).unwrap();
    assert_eq!(ctrl.health(), Health::Ok);
    let trace = sim.trace();
    assert!(
        find_write(&trace, regs::CSTS.offset, |v| v == 1 << 4).is_some(),
        "NSSRO cleared by writing CSTS"
    );

    let (sim, mut ctrl) = world(ModelConfig {
        nssrs: false,
        ..ModelConfig::default()
    });
    bring_up(&sim, &mut ctrl, 1);
    assert_eq!(
        ctrl.subsystem_reset(&sim),
        Err(Error::Unsupported(Unsupported::SubsystemReset))
    );
}

#[test]
fn interrupt_mask_registers() {
    let (sim, mut ctrl) = world(ModelConfig::default());
    bring_up(&sim, &mut ctrl, 1);
    sim.clear_trace();
    ctrl.mask_vector(3);
    ctrl.unmask_vector(3);
    let t = sim.trace();
    assert_eq!(
        t[0],
        Access::Write {
            offset: regs::INTMS.offset,
            width: Width::W32,
            value: 8
        }
    );
    assert_eq!(
        t[1],
        Access::Write {
            offset: regs::INTMC.offset,
            width: Width::W32,
            value: 8
        }
    );
}

/// The control futures are `Send` when the caller's types are (D5.4), and
/// their sizes are what an embedder pinning them in a static needs (the
/// README records them).
#[test]
fn control_futures_are_send() {
    use hw::dma::HostDma;
    use hw::testing::assert_send;
    use hw::{Mmio, NopHal};
    /// A `Sync` BAR (as `hal-baremetal::VolatileMmio` is; `ArrayMmio` is
    /// not, and a future holding `&M` across a sleep is `Send` only if `M:
    /// Sync`): `CAP.MQES` = 1023, everything else zero.
    struct Bar0;
    impl Mmio for Bar0 {
        fn read32(&self, off: usize) -> u32 {
            if off == regs::CAP.offset { 0x3ff } else { 0 }
        }
        fn write32(&self, _: usize, _: u32) {}
        fn read16(&self, _: usize) -> u16 {
            0
        }
        fn write16(&self, _: usize, _: u16) {}
        fn read8(&self, _: usize) -> u8 {
            0
        }
        fn write8(&self, _: usize, _: u8) {}
    }
    let hal = NopHal::new();
    let regs = Bar0;
    let page = || HostDma::new(vec![0; 4096], sim::BusAddr(0x10_0000));
    let mut ctrl = nvme::Controller::new(regs, page(), page(), config()).unwrap();
    let mut buf = page();
    let mut sizes = Vec::new();
    {
        let f = ctrl.enable(&hal);
        assert_send(&f);
        sizes.push(("enable", size_of_val(&f)));
    }
    {
        let f = ctrl.identify_controller(&hal, &mut buf);
        assert_send(&f);
        sizes.push(("identify_controller", size_of_val(&f)));
    }
    {
        let f = ctrl.admin_command(&hal, nvme_spec::Sqe::new(0));
        assert_send(&f);
        sizes.push(("admin_command", size_of_val(&f)));
    }
    {
        let f = ctrl.shutdown(&hal);
        assert_send(&f);
        sizes.push(("shutdown", size_of_val(&f)));
    }
    for (name, size) in sizes {
        eprintln!("{name}: {size} bytes");
        assert!(size < 1024, "{name} future is {size} bytes");
    }
}
