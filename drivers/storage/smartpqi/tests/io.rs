//! The data path against the model: RAID and AIO path I/O through
//! `halos-scsi`, spanned and chained SG lists, errors with sense, the AIO
//! path disabled, flow control, protocol violations, and moving a queue
//! between contexts.

mod common;

use core::time::Duration;

use common::*;
use hw::{DmaBuffer, Segment};
use scsi::{Command, Sense, SenseKey, Status};
use smartpqi::Request;
use smartpqi::error::{Error, Invalid};
use smartpqi::io::{IoQueue, Nexus, Path};
use smartpqi::regs::ShutdownReason;
use smartpqi::wire::Host;
use smartpqi::wire::bmic::Device;
use smartpqi::wire::iu::{CISS_SG_CHAIN, SgList};
use smartpqi_model::{Inject, ModelConfig};

fn setup(m: ModelConfig) -> (S, Ctrl, Up, Vec<Device>) {
    let (sim, mut ctrl) = world(m);
    let mut up = bring_up(&sim, &mut ctrl);
    let devs = discover(&sim, &mut ctrl, &mut up);
    (sim, ctrl, up, devs)
}

#[test]
fn raid_path_write_then_read() {
    let (sim, _ctrl, mut up, devs) = setup(ModelConfig::default());
    let vol = devs[0];
    let data = pattern(4096, 3);
    let src = filled(&sim, &data);
    let c = io(
        &sim,
        &mut up,
        &vol,
        Command::write10(8, 8, false, 512),
        &[Segment::new(src.bus_addr(), 4096)],
    );
    assert!(c.outcome.is_good(), "{c:?}");
    let dst = sim.alloc(4096, 4096);
    let segs = [
        Segment::new(dst.bus_addr(), 1024),
        Segment::new(dst.bus_addr().offset(1024), 3072),
    ];
    let c = io(
        &sim,
        &mut up,
        &vol,
        Command::read10(8, 8, false, 512),
        &segs,
    );
    assert!(c.outcome.is_good());
    assert_eq!(contents(&dst, 4096), data);
    sim.with_device(|m, _| {
        assert_eq!(&m.volume(0).store(0)[8 * 512..16 * 512], &data[..]);
        let e = m.executed().iter().rev().find(|e| e.iu == 0x14).unwrap();
        assert_eq!(e.iq, 2);
        assert_eq!(e.op, 0x28);
    });
}

#[test]
fn aio_path_to_a_drive() {
    let (sim, _ctrl, mut up, devs) = setup(ModelConfig::default());
    let drive = devs[1];
    assert!(matches!(
        Request::to(&drive, 0, 30, Command::test_unit_ready(), &[]).path,
        Path::Aio { handle: 0x1000 }
    ));
    let data = pattern(1024, 9);
    let src = filled(&sim, &data);
    let c = io(
        &sim,
        &mut up,
        &drive,
        Command::write16(100, 2, false, 512),
        &[Segment::new(src.bus_addr(), 1024)],
    );
    assert!(c.outcome.is_good());
    let dst = sim.alloc(1024, 4096);
    let c = io(
        &sim,
        &mut up,
        &drive,
        Command::read16(100, 2, false, 512),
        &[Segment::new(dst.bus_addr(), 1024)],
    );
    assert!(c.outcome.is_good());
    assert_eq!(contents(&dst, 1024), data);
    sim.with_device(|m, _| {
        assert_eq!(&m.drive(0).store(0)[100 * 512..102 * 512], &data[..]);
        assert!(m.executed().iter().any(|e| e.iu == 0x15 && e.iq == 3));
    });
}

#[test]
fn raid_path_to_a_drive_without_aio() {
    let (sim, _ctrl, mut up, devs) = setup(ModelConfig {
        aio: false,
        ..ModelConfig::default()
    });
    let drive = devs[1];
    let r = Request::to(&drive, 0, 30, Command::test_unit_ready(), &[]);
    assert_eq!(r.path, Path::Raid { timeout: 27 });
    let c = run(&sim, &mut up, &r);
    assert!(c.outcome.is_good());
}

#[test]
fn check_condition_carries_sense() {
    let (sim, _ctrl, mut up, devs) = setup(ModelConfig::default());
    let dst = sim.alloc(512, 4096);
    for d in [devs[0], devs[1]] {
        let c = io(
            &sim,
            &mut up,
            &d,
            Command::read10(1 << 30, 1, false, 512),
            &[Segment::new(dst.bus_addr(), 512)],
        );
        assert_eq!(c.outcome.status, Status::CheckCondition, "{c:?}");
        assert!(c.outcome.sense_len >= 18);
        let mut s = [0u8; 96];
        let n = up.errs.sense(c.error.unwrap(), c.outcome.sense_len, &mut s);
        let sense = Sense::normalize(&s[..n]).unwrap();
        assert_eq!(sense.sense_key, SenseKey::IllegalRequest);
    }
}

#[test]
fn underflow_reports_the_residual() {
    let (sim, _ctrl, mut up, devs) = setup(ModelConfig::default());
    let dst = sim.alloc(512, 4096);
    // INQUIRY returns 36 bytes into a 255-byte allocation.
    let c = io(
        &sim,
        &mut up,
        &devs[0],
        Command::inquiry(255),
        &[Segment::new(dst.bus_addr(), 255)],
    );
    assert_eq!(c.outcome.status, Status::Good);
    assert_eq!(c.outcome.host, Host::Ok);
    assert_eq!(c.outcome.residual, 255 - 36);
    let c = io(
        &sim,
        &mut up,
        &devs[1],
        Command::inquiry(255),
        &[Segment::new(dst.bus_addr(), 255)],
    );
    assert_eq!(c.outcome.residual, 255 - 36);
}

#[test]
fn spanned_and_chained_lists() {
    let (sim, ctrl, mut up, devs) = setup(ModelConfig::default());
    let max = ctrl.geometry().max_sg_per_iu;
    assert_eq!(max, 68);
    for n in [1usize, 4, 5, 12, 67, 68, 100] {
        let len = n * 512;
        let data = pattern(len, n as u8);
        let src = filled(&sim, &data);
        let segs: Vec<_> = (0..n)
            .map(|i| Segment::new(src.bus_addr().offset(i as u64 * 512), 512))
            .collect();
        for d in [devs[0], devs[1]] {
            let c = io(
                &sim,
                &mut up,
                &d,
                Command::write10(0, n as u16, false, 512),
                &segs,
            );
            assert!(c.outcome.is_good(), "{n} segments: {c:?}");
            let dst = sim.alloc(len, 4096);
            let rsegs: Vec<_> = (0..n)
                .map(|i| Segment::new(dst.bus_addr().offset(i as u64 * 512), 512))
                .collect();
            let c = io(
                &sim,
                &mut up,
                &d,
                Command::read10(0, n as u16, false, 512),
                &rsegs,
            );
            assert!(c.outcome.is_good());
            assert_eq!(contents(&dst, len), data, "{n} segments");
        }
        let l = SgList::new(n as u32, max);
        sim.with_device(|m, _| {
            let e = m.executed().last().unwrap();
            assert_eq!(e.descriptors, l.in_iu());
        });
    }
    // Past the chain buffer.
    let segs = vec![Segment::new(hw::BusAddr(0x1000_0000), 512); (max - 1 + CHAIN + 1) as usize];
    let r = up.q.submit(
        &sim,
        &Request::to(&devs[0], 0, 0, Command::read10(0, 1, false, 512), &segs),
    );
    assert!(matches!(
        r,
        Err(Error::Invalid(Invalid::TooManySegments { .. }))
    ));
    let _ = CISS_SG_CHAIN;
}

#[test]
fn aio_path_disabled_asks_for_a_retry() {
    let (sim, _ctrl, mut up, devs) = setup(ModelConfig::default());
    sim.with_device(|m, cx| m.inject(cx, Inject::AioPathDisabled));
    let c = io(&sim, &mut up, &devs[1], Command::test_unit_ready(), &[]);
    assert_eq!(c.outcome.host, Host::Retry);
    assert!(c.outcome.aio_disabled);
    // The caller turns AIO off for the drive and resends on the RAID path.
    let r = Request {
        path: Path::Raid { timeout: 0 },
        ..Request::to(&devs[1], 0, 0, Command::test_unit_ready(), &[])
    };
    assert!(run(&sim, &mut up, &r).outcome.is_good());
}

#[test]
fn inbound_queue_full_is_busy_and_slots_run_out() {
    let (sim, _ctrl, mut up, devs) = setup(ModelConfig::default());
    sim.with_device(|m, cx| m.inject(cx, Inject::Hang));
    let mut tags = 0u64;
    let mut busy = false;
    for _ in 0..SLOTS {
        match up.q.submit(
            &sim,
            &Request::to(&devs[0], 0, 0, Command::test_unit_ready(), &[]),
        ) {
            Ok(t) => tags |= 1 << t,
            Err(Error::Invalid(Invalid::Busy)) => {
                busy = true;
                break;
            }
            Err(e) => panic!("{e}"),
        }
    }
    // The model consumes elements as they are posted, so the IQ never
    // fills; the slots do.
    assert!(!busy);
    assert_eq!(tags.count_ones(), SLOTS);
    let r = up.q.submit(
        &sim,
        &Request::to(&devs[0], 0, 0, Command::test_unit_ready(), &[]),
    );
    assert!(matches!(r, Err(Error::Invalid(Invalid::QueueFull))));
    sim.with_device(|m, cx| m.inject(cx, Inject::Unhang));
    sim.advance(Duration::from_millis(1));
    // The OQ holds 18; the rest wait for the consumer index.
    let mut done = 0;
    for _ in 0..4 {
        done += reap(&sim, &mut up.q, &up.errs).len();
    }
    assert_eq!(done, SLOTS as usize);
    assert_eq!(up.q.outstanding(), 0);
}

#[test]
fn protocol_violations_stop_the_queue() {
    let (sim, mut ctrl, mut up, devs) = setup(ModelConfig::default());
    let c = up.q.created().unwrap();
    sim.with_device(|m, cx| m.inject(cx, Inject::ProducerIndex { oq: c.oq, pi: 1000 }));
    assert_eq!(up.q.completions(&sim, &up.errs).count(), 0);
    assert_eq!(up.q.fault(), Some(ShutdownReason::IoPiOutOfRange));
    let r = up.q.submit(
        &sim,
        &Request::to(&devs[0], 0, 0, Command::test_unit_ready(), &[]),
    );
    assert!(r.is_err());
    // What Linux does next.
    ctrl.take_offline(&sim, up.q.fault().unwrap()).unwrap();
    up.q.abandon();
    sim.with_device(|m, _| assert!(m.shutdown().0));
}

#[test]
fn a_response_for_a_free_slot_is_unmatched() {
    let (sim, _ctrl, mut up, devs) = setup(ModelConfig::default());
    up.q.submit(
        &sim,
        &Request::to(&devs[0], 0, 0, Command::test_unit_ready(), &[]),
    )
    .unwrap();
    sim.advance(Duration::from_millis(1));
    // Forget the slot, as if the host had freed it.
    up.q.abandon();
    assert_eq!(up.q.completions(&sim, &up.errs).count(), 0);
    assert_eq!(up.q.fault(), Some(ShutdownReason::UnmatchedReqId));
}

#[test]
fn queue_moves_between_contexts_mid_io() {
    let (sim, ctrl, mut up, devs) = setup(ModelConfig::default());
    let tag =
        up.q.submit(
            &sim,
            &Request::to(&devs[0], 0, 0, Command::test_unit_ready(), &[]),
        )
        .unwrap();
    let state = up.q.state();
    let geo = ctrl.geometry();
    let (vector, first) = (up.q.vector(), up.q.first_id());
    let mem = up.q.into_buffer();
    let mut q = IoQueue::from_parts(
        ctrl.mmio_handle(),
        mem,
        &geo,
        SLOTS,
        CHAIN,
        vector,
        first,
        state,
    )
    .unwrap();
    assert_eq!(
        q.nexus(tag),
        Some(Nexus {
            addr: devs[0].addr,
            lun: 0,
            physical: false
        })
    );
    let c = reap(&sim, &mut q, &up.errs);
    assert_eq!(c.len(), 1);
    assert_eq!(c[0].tag, tag);
    // A state no queue of this shape can be in.
    let bad = smartpqi::QueueState {
        oq_ci: 1000,
        ..q.state()
    };
    let mem = q.into_buffer();
    assert!(matches!(
        IoQueue::from_parts(
            ctrl.mmio_handle(),
            mem,
            &geo,
            SLOTS,
            CHAIN,
            vector,
            first,
            bad
        ),
        Err(Error::Invalid(Invalid::QueueState))
    ));
}

#[test]
fn not_created_queue_refuses() {
    let (sim, ctrl, _up, devs) = setup(ModelConfig::default());
    let mut q = queue(&sim, &ctrl, 1, 100);
    let r = q.submit(
        &sim,
        &Request::to(&devs[0], 0, 0, Command::test_unit_ready(), &[]),
    );
    assert!(matches!(r, Err(Error::Invalid(Invalid::NotCreated))));
}

#[test]
fn interrupts_name_the_vector() {
    let (sim, mut ctrl, mut up, devs) = setup(ModelConfig::default());
    let mut q2 = queue(&sim, &ctrl, 3, CONTROL_IDS_2);
    sim.run(ctrl.create_queue_group(&sim, &mut q2)).unwrap();
    q2.submit(
        &sim,
        &Request::to(&devs[0], 0, 0, Command::test_unit_ready(), &[]),
    )
    .unwrap();
    sim.advance(Duration::from_millis(1));
    assert_eq!(sim.asserted_vectors(), [3]);
    assert_eq!(q2.completions(&sim, &up.errs).count(), 1);
    assert_eq!(sim.asserted_vectors(), Vec::<u16>::new());
    assert_eq!(up.q.completions(&sim, &up.errs).count(), 0);
    let _ = &mut up;
}

const CONTROL_IDS_2: u16 = smartpqi::io::CONTROL_IDS + SLOTS as u16;
