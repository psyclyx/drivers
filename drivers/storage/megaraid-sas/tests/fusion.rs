//! The Fusion interface against the model's Fusion mode: bring-up on each
//! generation (IOC INIT, DCMDs by MFI pass-through), LD I/O on the
//! firmware path with each RAID context, chained SGLs, the system-PD fast
//! path, several reply queues (contiguous and RDPQ, combined index
//! registers), atomic descriptors on Aero, IOC INIT layout checks, the
//! fault watchdog, and the online controller reset ladder.

mod common;

use core::time::Duration;

use common::*;
use hw::{DmaBuffer, PciId, PciKey, Segment};
use megaraid_sas::Queues;
use megaraid_sas::ctrl::{Controller, Escalation, Health, Recovery, State};
use megaraid_sas::error::{Error, Fault, Invalid};
use megaraid_sas::fusion::{FusionQueues, completed_by_driver};
use megaraid_sas::io::{Request, Target};
use megaraid_sas::quirks::{AdapterType, LSI_LOGIC};
use megaraid_sas::regs::{
    FUSION_SEQ_OFFSET, INBOUND_LOW_QUEUE_PORT, MPI2_WRITE_SEQUENCE, OUTBOUND_INTR_MASK,
    REPLY_POST_HOST_INDEX, SUP_REPLY_POST_HOST_INDEX,
};
use megaraid_sas::wire::Outcome;
use megaraid_sas::wire::dcmd::{
    MR_DCMD_CTRL_GET_INFO, MR_DCMD_CTRL_SHUTDOWN, MR_DCMD_LD_LIST_QUERY, MR_DCMD_PD_LIST_QUERY,
};
use megaraid_sas::wire::frame::cmd;
use megaraid_sas::wire::mpt::{
    MEGASAS_REQ_DESCRIPT_FLAGS_LD_IO, MEGASAS_REQ_DESCRIPT_FLAGS_MFA,
    MEGASAS_REQ_DESCRIPT_FLAGS_NO_LOCK, MPI2_REQ_DESCRIPT_FLAGS_FP_IO,
    MPI2_REQ_DESCRIPT_FLAGS_SCSI_IO, function,
};
use megaraid_sas_model::{FusionModel, Inject, ModelConfig};
use scsi::{Command, Sense, SenseKey, Status};
use sim::trace::{find_write, writes};

const GENERATIONS: [AdapterType; 4] = [
    AdapterType::Thunderbolt,
    AdapterType::Invader,
    AdapterType::Ventura,
    AdapterType::Aero,
];

fn model(a: AdapterType) -> ModelConfig {
    ModelConfig::fusion(FusionModel::new(a))
}

fn segments(base: hw::BusAddr, total: usize, pieces: usize) -> Vec<Segment> {
    let n = total / pieces;
    (0..pieces)
        .map(|i| Segment::new(base.offset((i * n) as u64), n as u32))
        .collect()
}

#[test]
fn every_generation_brings_up_and_moves_data() {
    for a in GENERATIONS {
        let (sim, mut ctrl) = fusion_world(model(a), fusion_config(a));
        let mut up = fusion_bring_up(&sim, &mut ctrl, 1, 8);
        assert_eq!(ctrl.state(), State::Running, "{a:?}");
        assert_eq!(up.lds.iter().collect::<Vec<_>>(), [0], "{a:?}");
        assert_eq!(up.info.product(), b"PURE MegaRAID SAS model");
        let geo = ctrl.geometry().unwrap();
        // 1008 commands from the status word, minus one.
        assert_eq!(geo.max_fw_cmds, 1007);
        assert_eq!(geo.reply_depth, 2016);
        assert_eq!(geo.max_scsi_cmds, 1007 - 11);
        let data = pattern(8 * 512, a as u8);
        let src = filled(&sim, &data);
        let c = frun(
            &sim,
            &mut up.qs[0],
            Target::Logical(0),
            Command::write10(32, 8, false, 512),
            &segments(src.bus_addr(), 8 * 512, 4),
        );
        assert!(c.outcome.is_good(), "{a:?}: {c:?}");
        assert_eq!(up.qs[0].transferred(c.tag), 8 * 512);
        let dst = sim.alloc(8 * 512, 4096);
        let c = frun(
            &sim,
            &mut up.qs[0],
            Target::Logical(0),
            Command::read16(32, 8, false, 512),
            &segments(dst.bus_addr(), 8 * 512, 2),
        );
        assert!(c.outcome.is_good(), "{a:?}: {c:?}");
        assert!(contents(&dst, 8 * 512) == data, "{a:?}: read back differs");
        sim.with_device(|m, _| {
            let ex = m.executed();
            // IOC INIT went as an MFA descriptor; the DCMDs as pass-through.
            assert_eq!(ex[0].cmd, cmd::INIT);
            assert_eq!(ex[0].desc.unwrap().0, MEGASAS_REQ_DESCRIPT_FLAGS_MFA);
            let dcmds: Vec<_> = ex.iter().filter_map(|e| e.opcode).collect();
            assert_eq!(
                dcmds,
                [
                    MR_DCMD_CTRL_GET_INFO,
                    MR_DCMD_PD_LIST_QUERY,
                    MR_DCMD_LD_LIST_QUERY
                ]
            );
            let io: Vec<_> = ex
                .iter()
                .filter(|e| e.cmd == function::LD_IO_REQUEST)
                .map(|e| e.desc.unwrap().0)
                .collect();
            let want = if a == AdapterType::Invader {
                MEGASAS_REQ_DESCRIPT_FLAGS_NO_LOCK
            } else {
                MEGASAS_REQ_DESCRIPT_FLAGS_LD_IO
            };
            assert_eq!(io, [want, want], "{a:?}");
            assert_eq!(m.reply_overflows(), 0);
        });
        let atomic = sim.with_device(|m, _| m.descriptor_posts().1);
        assert_eq!(atomic > 0, a == AdapterType::Aero, "{a:?}");
        assert_eq!(ctrl.atomic_descriptors(), a == AdapterType::Aero);
        assert!(ctrl.sync_cache());
    }
}

#[test]
fn chained_sgl_and_sense() {
    let a = AdapterType::Ventura;
    let (sim, mut ctrl) = fusion_world(model(a), fusion_config(a));
    let mut up = fusion_bring_up(&sim, &mut ctrl, 1, 4);
    // 20 segments: 7 in the frame, 13 in the chain.
    let data = pattern(20 * 512, 9);
    let src = filled(&sim, &data);
    let c = frun(
        &sim,
        &mut up.qs[0],
        Target::Logical(0),
        Command::write10(100, 20, false, 512),
        &segments(src.bus_addr(), 20 * 512, 20),
    );
    assert!(c.outcome.is_good(), "{c:?}");
    let dst = sim.alloc(20 * 512, 4096);
    let c = frun(
        &sim,
        &mut up.qs[0],
        Target::Logical(0),
        Command::read10(100, 20, false, 512),
        &segments(dst.bus_addr(), 20 * 512, 20),
    );
    assert!(c.outcome.is_good(), "{c:?}");
    assert!(contents(&dst, 20 * 512) == data);
    // Past the end of the disk: CHECK CONDITION with sense.
    let c = frun(
        &sim,
        &mut up.qs[0],
        Target::Logical(0),
        Command::read10(1 << 20, 1, false, 512),
        &[Segment::new(dst.bus_addr(), 512)],
    );
    assert_eq!(
        c.outcome,
        Outcome::Done {
            status: Status::CheckCondition,
            sense: true
        }
    );
    assert_eq!(c.sense_len, 96);
    let mut s = [0u8; 96];
    assert_eq!(up.qs[0].sense(c.tag, &mut s), 96);
    assert_eq!(
        Sense::normalize(&s[..]).unwrap().sense_key,
        SenseKey::IllegalRequest
    );
    // An unknown LD.
    let c = frun(
        &sim,
        &mut up.qs[0],
        Target::Logical(7),
        Command::test_unit_ready(),
        &[],
    );
    assert!(matches!(c.outcome, Outcome::BadTarget { .. }), "{c:?}");
    // Too many segments.
    let many = segments(src.bus_addr(), 65 * 64, 65);
    let e = up.qs[0]
        .submit(
            &sim,
            &Request {
                target: Target::Logical(0),
                lun: 0,
                command: Command::read10(0, 1, false, 512),
                data: &many,
            },
        )
        .unwrap_err();
    assert!(matches!(e, Error::Invalid(Invalid::TooManySegments { .. })));
}

#[test]
fn system_pds_take_the_fast_path() {
    let a = AdapterType::Invader;
    let m = ModelConfig { pds: 2, ..model(a) };
    let (sim, mut ctrl) = fusion_world(m, fusion_config(a));
    let mut up = fusion_bring_up(&sim, &mut ctrl, 1, 4);
    assert_eq!(up.pds.iter().collect::<Vec<_>>(), [0, 1]);
    let data = pattern(512, 4);
    let src = filled(&sim, &data);
    let c = frun(
        &sim,
        &mut up.qs[0],
        Target::Physical(1),
        Command::write10(5, 1, false, 512),
        &[Segment::new(src.bus_addr(), 512)],
    );
    assert!(c.outcome.is_good(), "{c:?}");
    let inq = sim.alloc(36, 64);
    let c = frun(
        &sim,
        &mut up.qs[0],
        Target::Physical(1),
        Command::inquiry(36),
        &[Segment::new(inq.bus_addr(), 36)],
    );
    assert!(c.outcome.is_good(), "{c:?}");
    assert!(sim.with_device(|m, _| m.pd(1).store(0)[5 * 512..6 * 512] == data[..]));
    sim.with_device(|m, _| {
        let pd: Vec<_> = m
            .executed()
            .iter()
            .filter(|e| e.cmd == mpi2::function::SCSI_IO_REQUEST && e.scsi.is_some())
            .map(|e| (e.desc.unwrap().0, e.scsi.unwrap().0))
            .collect();
        // Both PD commands as fast path (MPI2 SCSI I/O), not LD.
        assert_eq!(
            pd,
            [
                (MPI2_REQ_DESCRIPT_FLAGS_FP_IO, false),
                (MPI2_REQ_DESCRIPT_FLAGS_FP_IO, false)
            ]
        );
    });
    // A non-read/write LD command goes as SCSI I/O through the firmware.
    let c = frun(
        &sim,
        &mut up.qs[0],
        Target::Logical(0),
        Command::test_unit_ready(),
        &[],
    );
    assert!(c.outcome.is_good());
    let last = sim.with_device(|m, _| m.executed().last().copied().unwrap());
    assert_eq!(last.cmd, function::LD_IO_REQUEST);
    assert_eq!(last.desc.unwrap().0, MPI2_REQ_DESCRIPT_FLAGS_SCSI_IO);
}

fn multi(a: AdapterType, rdpq: bool, queues: u8, fw_queues: u8) {
    let m = ModelConfig::fusion(FusionModel {
        rdpq,
        reply_queues: fw_queues,
        ..FusionModel::new(a)
    });
    let (sim, mut ctrl) = fusion_world(m, fusion_config(a));
    let mut up = fusion_bring_up(&sim, &mut ctrl, queues, 4);
    let geo = ctrl.geometry().unwrap();
    assert_eq!(geo.rdpq, rdpq);
    let (_, rings) = sim.with_device(|m, _| m.fusion_queues().unwrap());
    assert_eq!(rings.len(), usize::from(queues));
    for (q, r) in up.qs.iter().zip(&rings) {
        assert_eq!(q.reply_addr(), *r);
    }
    // One command per queue, all outstanding at once; each completes on
    // its own queue (its own MSI-X vector).
    let bufs: Vec<_> = (0..queues).map(|_| sim.alloc(512, 512)).collect();
    let mut tags = Vec::new();
    for (q, b) in up.qs.iter_mut().zip(&bufs) {
        tags.push(
            q.submit(
                &sim,
                &Request {
                    target: Target::Logical(0),
                    lun: 0,
                    command: Command::read10(u32::from(q.msix()), 1, false, 512),
                    data: &[Segment::new(b.bus_addr(), 512)],
                },
            )
            .unwrap(),
        );
    }
    sim.advance(Duration::from_millis(1));
    let vectors = sim.with_device(|m, _| sim::Device::asserted_vectors(m));
    assert_eq!(vectors, (0..u16::from(queues)).collect::<Vec<_>>());
    for (q, tag) in up.qs.iter_mut().zip(tags) {
        let c: Vec<_> = q.completions(&sim).collect();
        assert_eq!(c.len(), 1);
        assert_eq!((c[0].tag, c[0].queue), (tag, q.msix()));
    }
    assert_eq!(
        sim.with_device(|m, _| sim::Device::asserted_vectors(m)),
        [0u16; 0]
    );
    // The host index went to the register the generation wants.
    let t = sim.trace();
    if geo.combined {
        let n = usize::from(queues - 1) / 8;
        assert!(find_write(&t, SUP_REPLY_POST_HOST_INDEX.at(n, 0x10).offset, |_| true).is_some());
    } else {
        assert!(find_write(&t, REPLY_POST_HOST_INDEX.offset, |_| true).is_some());
    }
}

#[test]
fn several_reply_queues_rdpq() {
    multi(AdapterType::Ventura, true, 4, 8);
}

#[test]
fn several_reply_queues_contiguous() {
    multi(AdapterType::Invader, false, 3, 8);
}

#[test]
fn combined_reply_queues_on_invader() {
    // More than 8 firmware queues on Invader: combined index registers.
    multi(AdapterType::Invader, true, 10, 12);
}

#[test]
fn ioc_init_layout_is_checked() {
    let a = AdapterType::Invader;
    let m = ModelConfig::fusion(FusionModel {
        rdpq: false,
        ..FusionModel::new(a)
    });
    let (sim, mut ctrl) = fusion_world(m, fusion_fast(a));
    sim.run(ctrl.make_ready(&sim)).unwrap();
    let mut qs = fusion_queues(&sim, &ctrl, 2, 4);
    // MSI-X indices 0 and 0: not a layout.
    qs.swap(0, 1);
    let mut two = qs;
    let mut wrong = FusionQueues::new(&mut two[..1], true);
    let mut init = wrong.reset();
    init.present = 0b10;
    let e = sim.run(ctrl.init_firmware(&sim, init)).unwrap_err();
    assert_eq!(e, Error::from(Invalid::ReplyQueues));
    assert_eq!(ctrl.state(), State::Failed);
}

#[test]
fn queue_placement_is_checked() {
    let a = AdapterType::Invader;
    let (sim, mut ctrl) = fusion_world(model(a), fusion_config(a));
    sim.run(ctrl.make_ready(&sim)).unwrap();
    let geo = ctrl.geometry().unwrap();
    let _gap = sim.alloc(16, 16);
    let frames = sim.alloc(4 * 256, 256);
    // Not at SMID 2 of the pool, but still an SMID position: fine.
    assert!(frames.bus_addr().0 > geo.frames_at(2).0);
    let off = sim.alloc(4 * 256 + 64, 16);
    let bad = megaraid_sas::FusionQueue::new(
        ctrl.mmio_handle(),
        sim.alloc(64, 16),
        sim.alloc(megaraid_sas::FusionGeometry::sgl_bytes(4), 64),
        off,
        &geo,
        megaraid_sas::QueueShape {
            msix: 0,
            slots: 4,
            timeout_s: 90,
        },
    );
    assert!(bad.is_err());
}

#[test]
fn dcmd_and_shutdown_over_passthrough() {
    let a = AdapterType::Aero;
    let (sim, mut ctrl) = fusion_world(model(a), fusion_config(a));
    let mut up = fusion_bring_up(&sim, &mut ctrl, 2, 4);
    sim.run(ctrl.flush_cache(&sim)).unwrap();
    sim.run(ctrl.shutdown(&sim, MR_DCMD_CTRL_SHUTDOWN)).unwrap();
    assert_eq!(sim.with_device(|m, _| m.flushes_and_shutdowns()), (1, 1));
    // Every DCMD's reply landed on queue 0 (MSI-X index 0) at the control
    // SMID, which the data queue consumes and skips.
    assert_eq!(up.qs[0].completions(&sim).count(), 0);
    assert_eq!(
        sim.with_device(|m, _| sim::Device::asserted_vectors(m)),
        [0u16; 0]
    );
}

#[test]
fn sync_cache_follows_the_firmware() {
    let r = Request {
        target: Target::Logical(0),
        lun: 0,
        command: Command::synchronize_cache10(0, 0),
        data: &[],
    };
    assert!(completed_by_driver(&r, false).unwrap().is_good());
    assert_eq!(completed_by_driver(&r, true), None);
    let pd = Request {
        target: Target::Physical(0),
        ..r
    };
    assert_eq!(completed_by_driver(&pd, false), None);
}

#[test]
fn the_watchdog_sees_a_fault_and_ocr_resets() {
    let a = AdapterType::Invader;
    let (sim, mut ctrl) = fusion_world(model(a), fusion_fast(a));
    let mut up = fusion_bring_up(&sim, &mut ctrl, 1, 4);
    let buf = sim.alloc(512, 512);
    sim.with_device(|m, cx| m.inject(cx, Inject::Hang));
    let tag = up.qs[0]
        .submit(
            &sim,
            &Request {
                target: Target::Logical(0),
                lun: 0,
                command: Command::read10(0, 1, false, 512),
                data: &[Segment::new(buf.bus_addr(), 512)],
            },
        )
        .unwrap();
    sim.with_device(|m, cx| m.inject(cx, Inject::Fault { code: 0x42 }));
    assert_eq!(
        ctrl.health(),
        Health::Fault {
            code: 0x42,
            ocr_disabled: false
        }
    );
    let mut done = Vec::new();
    let r = {
        let mut qs = FusionQueues::new(&mut up.qs, true);
        let r = sim.run(ctrl.recover(&sim, &mut qs, |c| done.push(c)));
        qs.set_atomic(ctrl.atomic_descriptors());
        r
    };
    assert_eq!(r, Ok(Escalation::Done));
    // The outstanding command came back for requeueing, not reissued.
    assert_eq!(done.len(), 1);
    assert_eq!((done[0].tag, done[0].outcome), (tag, Outcome::Requeue));
    assert_eq!(ctrl.state(), State::Running);
    assert!(ctrl.interrupts_enabled());
    let t = sim.trace();
    let keys: Vec<u64> = writes(&t, FUSION_SEQ_OFFSET.offset)
        .into_iter()
        .map(|(_, v)| v)
        .collect();
    assert_eq!(
        keys,
        MPI2_WRITE_SEQUENCE
            .iter()
            .map(|&k| u64::from(k))
            .collect::<Vec<_>>()
    );
    // The queue works again after the reset.
    let c = frun(
        &sim,
        &mut up.qs[0],
        Target::Logical(0),
        Command::read10(0, 1, false, 512),
        &[Segment::new(buf.bus_addr(), 512)],
    );
    assert!(c.outcome.is_good());
    let inits = sim.with_device(|m, _| m.executed().iter().filter(|e| e.cmd == cmd::INIT).count());
    assert_eq!(inits, 2);
}

#[test]
fn an_unresettable_fault_kills() {
    let a = AdapterType::Ventura;
    let m = ModelConfig {
        fault_resettable: false,
        ..model(a)
    };
    let (sim, mut ctrl) = fusion_world(m, fusion_fast(a));
    let mut up = fusion_bring_up(&sim, &mut ctrl, 1, 4);
    sim.with_device(|m, cx| m.inject(cx, Inject::Fault { code: 7 }));
    let mut qs = FusionQueues::new(&mut up.qs, true);
    let r = sim.run(ctrl.recover(&sim, &mut qs, |_| {}));
    assert_eq!(r, Err(Error::from(Fault::Killed)));
    assert!(sim.with_device(|m, _| m.killed()));
    assert_eq!(qs.in_flight(), 0);
}

#[test]
fn manual_recovery_reports_the_rung() {
    let a = AdapterType::Invader;
    let cfg = megaraid_sas::Config {
        recovery: Recovery::Manual,
        ..fusion_fast(a)
    };
    let (sim, mut ctrl) = fusion_world(model(a), cfg);
    let mut up = fusion_bring_up(&sim, &mut ctrl, 1, 4);
    let mut qs = FusionQueues::new(&mut up.qs, true);
    assert_eq!(
        sim.run(ctrl.recover(&sim, &mut qs, |_| {})),
        Ok(Escalation::Done)
    );
    sim.with_device(|m, cx| m.inject(cx, Inject::Fault { code: 1 }));
    assert_eq!(
        sim.run(ctrl.recover(&sim, &mut qs, |_| {})),
        Ok(Escalation::AdapterReset)
    );
    let reposted = sim.run(ctrl.adapter_reset(&sim, &mut qs)).unwrap();
    assert_eq!(reposted, 0);
    assert_eq!(ctrl.state(), State::Running);
}

#[test]
fn ioc_init_fault_is_reset_and_retried() {
    let a = AdapterType::Invader;
    let (sim, mut ctrl) = fusion_world(model(a), fusion_fast(a));
    sim.run(ctrl.make_ready(&sim)).unwrap();
    let mut qs = fusion_queues(&sim, &ctrl, 1, 4);
    sim.with_device(|m, cx| m.inject(cx, Inject::Fault { code: 3 }));
    let mut all = FusionQueues::new(&mut qs, true);
    sim.run(ctrl.init_firmware(&sim, all.reset()))
        .expect("IOC INIT after the reset");
    assert_eq!(ctrl.state(), State::Initialized);
    let ev = sim.events();
    assert!(
        ev.iter()
            .any(|e| e.contains("FwInit") || e.contains("DiagReset")),
        "{ev:?}"
    );
}

#[test]
fn stale_replies_are_skipped() {
    let a = AdapterType::Invader;
    let (sim, mut ctrl) = fusion_world(model(a), fusion_config(a));
    let mut up = fusion_bring_up(&sim, &mut ctrl, 1, 4);
    let first = up.qs[0].first_smid();
    // A completion for a SMID never submitted, and one outside the queue.
    sim.with_device(|m, cx| {
        m.inject(
            cx,
            Inject::Reply {
                msix: 0,
                smid: first,
            },
        );
        m.inject(cx, Inject::Reply { msix: 0, smid: 900 });
    });
    assert_eq!(up.qs[0].completions(&sim).count(), 0);
    assert_eq!(up.qs[0].state().index, 2 + 3); // three DCMDs, two stale
}

#[test]
fn attach_checks_the_interface() {
    let sim = sim::Sim::new(
        megaraid_sas_model::MegasasModel::new(ModelConfig::default()),
        sim::DMA_BASE,
    );
    let e = Controller::fusion(
        sim.mmio(),
        sim.alloc(512, 256),
        sim.alloc(4096, 4096),
        config(),
    )
    .err()
    .unwrap();
    assert_eq!(e, Error::from(Invalid::Interface { fusion: false }));
    // Linux refuses the Aero ids "in non secure mode".
    for d in [0x10e0, 0x10e3, 0x10e4, 0x10e7] {
        assert!(megaraid_sas::Config::for_pci(PciKey::new(PciId::new(LSI_LOGIC, d))).is_none());
    }
}

#[test]
fn interrupts_mask_and_the_descriptor_is_one_store() {
    let a = AdapterType::Ventura;
    let (sim, mut ctrl) = fusion_world(model(a), fusion_config(a));
    let _up = fusion_bring_up(&sim, &mut ctrl, 1, 4);
    let t = sim.trace();
    // Masked before IOC INIT, unmasked by start (MFI_FUSION_ENABLE_INTERRUPT_MASK).
    let mask = find_write(&t, OUTBOUND_INTR_MASK.offset, |v| v == 0xffff_ffff).unwrap();
    let post = find_write(&t, INBOUND_LOW_QUEUE_PORT.offset, |_| true).unwrap();
    assert!(mask < post);
    assert!(find_write(&t, OUTBOUND_INTR_MASK.offset, |v| v == u64::from(!9u32)).is_some());
    let (whole, atomic) = sim.with_device(|m, _| m.descriptor_posts());
    assert!(whole >= 4);
    assert_eq!(atomic, 0);
}
