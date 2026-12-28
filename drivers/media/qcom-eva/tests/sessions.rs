//! Client sessions: packets, buffers and the end of both.
mod common;
use common::{
    Core, LEASES, answered, bring_up, buffer, cfg, clean, frame, instance, next, open, read, run,
    session, submit, world,
};
use hw::time::ms;
use qcom_eva::{
    Access, Error, Event, Feature, Id, Instance, Invalid, Kind, Operation as Op, Phase, Request,
    SCRATCH_WORDS, Setup, Storage, packet::id as code,
};
use qcom_eva_model::{Model, Port as Provider, Power};
use sim::{Sim, SimMmio};

type Eva<'a> = Core<'a, SimMmio<Model>>;
fn with(test: impl AsyncFnOnce(&Sim<Model>, &mut Eva<'_>, Id)) {
    let s = world();
    let mut scratch = [0; SCRATCH_WORDS];
    let mut c = open(&s, s.mmio(), &mut scratch, &cfg());
    let mut power = Power::default();
    s.run_within(ms(5000), async {
        bring_up(&s, &mut c, &mut power).await.unwrap();
        let id = session(&s, &mut c).await.unwrap();
        test(&s, &mut c, id).await;
        clean(&s);
        let mut provider = Provider {
            sim: &s,
            power: &mut power,
        };
        c.stop(&s, &mut provider).await.unwrap();
        assert!(s.with_device(|m, _| m.unpowered()));
        clean(&s);
    })
    .expect("bounded");
}
const fn invalid<T>(e: Invalid) -> Result<T, Error> {
    Err(Error::Invalid(e))
}

#[test]
fn a_session_opens_with_the_vendor_packets() {
    with(async |s, c, id| {
        assert_eq!(id.raw(), 0x7fff_0000);
        assert_eq!(c.instance(id).unwrap().phase(), Phase::Open);
        s.with_device(|m, _| {
            assert_eq!(
                m.last(code::SYS_SESSION_INIT),
                Some(&[32, 0x0110_1008, 0x7fff_0000, 1, u32::MAX, 0, 0, 0][..])
            );
            let memory = m.last(code::SET_BUFFERS).unwrap();
            assert_eq!((memory.len(), memory[14]), (24, 204_800));
            assert_eq!(
                m.last(code::SYS_SET_PROPERTY),
                Some(&[20, 0x0110_1006, 1, 5, 1][..])
            );
            assert_eq!(m.sessions(), 1);
        });
        run(s, c, id, Op::Close).await.unwrap();
        assert_eq!(s.with_device(|m, _| m.sessions()), 0);
        assert_eq!(c.instance(id).unwrap().phase(), Phase::Closed);
        // A closed session may open again or leave.
        run(s, c, id, Op::Open).await.unwrap();
        run(s, c, id, Op::Close).await.unwrap();
        c.unregister(id).unwrap().into_storage();
        assert_eq!(c.instance(id).err(), Some(Error::Invalid(Invalid::Session)));
    });
}

#[test]
fn a_frame_moves_data_and_returns_its_numbers() {
    with(async |s, c, id| {
        run(s, c, id, Op::Start).await.unwrap();
        c.instance_mut(id)
            .unwrap()
            .write(s, 256, &[9; 256])
            .unwrap();
        let job = frame(s, c, id, 256, 0).unwrap();
        let Event::Reply(reply) = next(s, c, id).await.unwrap() else {
            panic!("no reply");
        };
        assert_eq!((reply.job, reply.error), (job, 0));
        assert_eq!(reply.code, Feature::Dmm.reply());
        assert_eq!((reply.transaction, reply.stream), (0x1_0000_0002, 3));
        // Results behind the error word stay readable.
        assert_eq!(c.message()[17..], [7, 7, 7]);
        assert_eq!(read(s, c, id, 0, 256), [10; 256]);
        let base = s.with_device(|m, _| {
            let p = m.last(Feature::Dmm.frame()).unwrap();
            assert_eq!((p[0], p.len()), (4 * 44, 44));
            assert_eq!((p[20], p[21], p[33]), (p[32] + 256, 256, 256));
            p[32]
        });
        assert!(base.is_multiple_of(4096));
    });
}

#[test]
fn every_function_has_its_commands() {
    with(async |s, c, id| {
        for f in Feature::ALL {
            let job = submit(s, c, id, Kind::Config(f), &[]).unwrap();
            answered(s, c, id, job).await.unwrap();
        }
        run(s, c, id, Op::Start).await.unwrap();
        for f in Feature::ALL {
            let job = submit(s, c, id, Kind::Frame(f), &[]).unwrap();
            let Ok(Event::Reply(r)) = next(s, c, id).await else {
                panic!("{f:?}");
            };
            assert_eq!((r.job, r.code), (job, f.reply()));
        }
    });
    // Spot checks against the two enumerations of cvp_hfi_v2.h.
    for (f, config, frame) in [
        (Feature::Fpx, 0x0120_2001, 0x0120_3001),
        (Feature::DmeOnly, 0x0120_200f, 0x0120_300f),
        (Feature::Gme, 0x0120_2017, 0x0120_3017),
        (Feature::Dc, 0x0120_2018, 0x0120_3019),
        (Feature::Dcm, 0x0120_201a, 0x0120_301b),
        (Feature::WarpNcc, 0x0120_201b, 0x0120_301c),
        (Feature::Scaler, 0x0120_201d, 0x0120_301e),
        (Feature::PysHcd, 0x0120_201e, 0x0120_3018),
        (Feature::Warp, 0x0120_201f, 0x0120_301f),
    ] {
        assert_eq!((f.config(), f.frame()), (config, frame), "{f:?}");
    }
}

#[test]
fn buffers_in_use_are_out_of_reach() {
    with(async |s, c, id| {
        run(s, c, id, Op::Start).await.unwrap();
        let job = frame(s, c, id, 0, 1024).unwrap();
        let i = c.instance_mut(id).unwrap();
        assert!(i.outstanding(job));
        assert_eq!(i.in_use(), 2);
        let mut byte = [0];
        // The engine reads this one, so reading is fine.
        i.read(s, 255, &mut byte).unwrap();
        assert_eq!(i.write(s, 255, &[1]), invalid(Invalid::Busy));
        i.write(s, 256, &[1]).unwrap();
        assert_eq!(i.read(s, 1279, &mut byte), invalid(Invalid::Busy));
        i.read(s, 1280, &mut byte).unwrap();
        // Two readers share, a writer does not.
        let second = frame(s, c, id, 0, 2048).unwrap();
        assert_eq!(frame(s, c, id, 1024, 4096), invalid(Invalid::Busy));
        assert_eq!(frame(s, c, id, 4096, 0), invalid(Invalid::Busy));
        assert_eq!(s.with_device(|m, _| m.violation()), None);
        answered(s, c, id, job).await.unwrap();
        answered(s, c, id, second).await.unwrap();
        assert_eq!(c.instance(id).unwrap().in_use(), 0);
        frame(s, c, id, 1024, 4096).unwrap();
        next(s, c, id).await.unwrap();
    });
}

#[test]
fn persistent_memory_stays_until_the_close() {
    with(async |s, c, id| {
        let keep = [
            buffer(0, 4096, Access::Write),
            None,
            buffer(8192, 64, Access::Read),
        ];
        let job = submit(s, c, id, Kind::Persist, &keep).unwrap();
        assert_eq!(
            s.with_device(|m, cx| {
                m.kick(cx);
                m.violation()
            }),
            None
        );
        answered(s, c, id, job).await.unwrap();
        let i = c.instance_mut(id).unwrap();
        assert_eq!((i.in_use(), i.outstanding(job)), (2, false));
        assert_eq!(i.write(s, 100, &[0]), invalid(Invalid::Busy));
        assert_eq!(i.write(s, 8200, &[0]), invalid(Invalid::Busy));
        let unused = s.with_device(|m, _| m.last(code::SET_PERSIST).unwrap()[32..44].to_vec());
        assert_eq!(unused, [0; 12]);
        run(s, c, id, Op::Close).await.unwrap();
        let i = c.instance_mut(id).unwrap();
        assert_eq!(i.in_use(), 0);
        i.write(s, 100, &[0]).unwrap();
    });
}

#[test]
fn a_flush_cancels_and_a_stop_finishes() {
    with(async |s, c, id| {
        run(s, c, id, Op::Start).await.unwrap();
        for (op, error) in [(Op::Flush, code::ERR_FLUSHED), (Op::Stop, 0)] {
            let jobs = [
                frame(s, c, id, 0, 1024).unwrap(),
                frame(s, c, id, 0, 2048).unwrap(),
            ];
            let mut seen = Vec::new();
            c.execute(s, id, op, |_, e| match e {
                Event::Reply(r) => seen.push((r.job, r.error)),
                e => panic!("{e:?}"),
            })
            .await
            .unwrap();
            assert_eq!(seen, jobs.map(|j| (j, error)));
            assert_eq!(c.instance(id).unwrap().in_use(), 0);
        }
        assert_eq!(c.instance(id).unwrap().phase(), Phase::Open);
        assert_eq!(frame(s, c, id, 0, 1024), invalid(Invalid::State));
        run(s, c, id, Op::Start).await.unwrap();
    });
}

#[test]
fn an_abort_ends_running_frames() {
    with(async |s, c, id| {
        run(s, c, id, Op::Start).await.unwrap();
        for _ in 0..3 {
            frame(
                s,
                c,
                id,
                0,
                0x1000 + 0x100 * c.instance(id).unwrap().in_use() as u32,
            )
            .unwrap();
        }
        // It also replaces an operation nobody waits for.
        c.issue(s, id, Op::Flush).unwrap();
        assert_eq!(c.issue(s, id, Op::Stop), invalid(Invalid::Busy));
        c.execute(s, id, Op::Abort, |_, _| {}).await.unwrap();
        let i = c.instance(id).unwrap();
        assert_eq!((i.phase(), i.in_use()), (Phase::Closed, 0));
        assert_eq!(s.with_device(|m, _| m.queued()), 0);
    });
}

#[test]
fn a_wrong_request_leaves_nothing_behind() {
    with(async |s, c, id| {
        // Frames need a started session.
        assert_eq!(frame(s, c, id, 0, 1024), invalid(Invalid::State));
        for op in [Op::Open, Op::Stop] {
            assert_eq!(c.issue(s, id, op), invalid(Invalid::State));
        }
        run(s, c, id, Op::Start).await.unwrap();
        assert_eq!(c.issue(s, id, Op::Close), invalid(Invalid::State));
        let sent = s.with_device(|m, _| m.seen().count());
        let request = |payload, buffers, at| Request {
            kind: Kind::Frame(Feature::Ncc),
            stream: 0,
            transaction: 0,
            payload,
            buffers,
            at,
        };
        let one = [buffer(0, 16, Access::Read)];
        let many = [None; 41];
        let empty = [buffer(0, 0, Access::Read)];
        let past = [buffer(65_535, 2, Access::Read)];
        let far = [buffer(u32::MAX, 2, Access::Read)];
        let crowd = [one[0]; LEASES + 1];
        let cases = [
            (request(&[0; 585], &[], 0), Invalid::Packet),
            (request(&[0; 11], &one, 0), Invalid::Packet),
            (request(&[0; 12], &one, 1), Invalid::Packet),
            (request(&[0; 12], &one, usize::MAX), Invalid::Packet),
            (request(&[0; 584], &many, 0), Invalid::Packet),
            (request(&[0; 12], &empty, 0), Invalid::Range),
            (request(&[0; 12], &past, 0), Invalid::Range),
            (request(&[0; 12], &far, 0), Invalid::Range),
            (request(&[0; 108], &crowd, 0), Invalid::Capacity),
        ];
        for (request, error) in cases {
            assert_eq!(c.submit(s, id, request), invalid(error), "{request:?}");
        }
        assert_eq!(c.instance(id).unwrap().in_use(), 0);
        let mut big = vec![0; common::DATA + 1];
        let i = c.instance_mut(id).unwrap();
        assert_eq!(i.write(s, 0, &big), invalid(Invalid::Range));
        assert_eq!(i.read(s, 1, &mut big[1..]), invalid(Invalid::Range));
        hw::Sleep::sleep(s, ms(1)).await;
        assert_eq!(s.with_device(|m, _| m.seen().count()), sent);
    });
}

#[test]
fn sessions_are_apart_and_limited() {
    with(async |s, c, id| {
        let other = session(s, c).await.unwrap();
        let mut third = Some(instance(s));
        assert_eq!(c.register(&mut third), invalid(Invalid::Capacity));
        assert!(third.is_some());
        run(s, c, other, Op::Start).await.unwrap();
        run(s, c, id, Op::Start).await.unwrap();
        let first = frame(s, c, other, 0, 1024).unwrap();
        let second = frame(s, c, id, 0, 1024).unwrap();
        // An abort of one leaves the other alone.
        c.execute(s, other, Op::Abort, |_, _| {}).await.unwrap();
        answered(s, c, id, second).await.unwrap();
        assert!(first < second);
        assert_eq!(c.unregister(id).err(), Some(Error::Invalid(Invalid::Busy)));
        c.unregister(other).unwrap();
        assert!(c.register(&mut third).is_ok());
    });
}

#[test]
fn wrong_session_memory_is_refused() {
    let memory = |n: usize, at| hw::dma::HostDma::new(vec![0u8; n], hw::BusAddr(at));
    let build =
        |setup: Setup, scratch, data| Instance::<_, 4>::new(Storage { scratch, data }, setup).err();
    let setup = |concurrency| Setup {
        concurrency,
        ..Setup::default()
    };
    let refused = |e| Some(Error::Invalid(e));
    let page = || memory(4096, 0x5000_0000);
    assert_eq!(build(setup(0), page(), page()), refused(Invalid::Config));
    assert_eq!(build(setup(17), page(), page()), refused(Invalid::Config));
    let room = memory(204_800, 0x6000_0000);
    assert_eq!(
        build(setup(2), room.clone(), page()),
        refused(Invalid::Workspace)
    );
    assert_eq!(build(setup(1), room.clone(), page()), None);
    assert_eq!(
        build(setup(1), room.clone(), room),
        refused(Invalid::Overlap)
    );
    assert_eq!(setup(16).scratch_bytes(), Ok(3_276_800));
}
