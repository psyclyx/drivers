//! Active requests, the kept sets, hardware channels and faults.
mod common;
use common::{borrowing, bring_up, world, world_with};
use core::{pin::pin, task::Poll};
use hw::{Mmio, exec::step, time::us};
use proptest::prelude::*;
use qcom_rpmh_rsc::{
    Config, Controller, Error, Invalid, State, Unsupported, Wait,
    regs::{
        Cmd, Layout, RSC_DRV_CTL_TCS_DATA_HI, RSC_DRV_CTL_TCS_DATA_LO, RSC_DRV_IRQ_ENABLE, Tcs,
    },
    tcs::{Groups, Kind},
};
use qcom_rpmh_rsc_model::{Injection, Model, ModelConfig};
use rpmh::{Command, FastPath, Rpmh, Set};
use sim::Sim;
use std::collections::BTreeMap;

fn run<F: Future>(h: &Sim<Model>, f: F) -> F::Output {
    h.run_within(hw::time::ms(100), f).expect("stalled")
}

const CX: u32 = 0x3_0000;
const LDO: u32 = 0x4_1100;
const fn cmd(addr: u32, data: u32) -> Command {
    Command::new(addr, data)
}

#[test]
fn canoe_layout() {
    let (h, c) = world();
    let d = c.detected();
    assert_eq!((d.tcs, d.commands, d.solver), (8, 16, false));
    // Active 0-2, sleep 3-4, wake 5-6, fast path 7.
    let g = Groups::new(Config::SM8850_APPS.first, 0).unwrap();
    assert_eq!(g.get(Kind::Sleep).mask(), 0b11000);
    assert_eq!(g.get(Kind::FastPath).first, 7);
    assert_eq!(h.mmio().read32(0xd00 + RSC_DRV_IRQ_ENABLE.offset), 0b111);
    let camera = Config::sm8850_camera(0);
    let second = Groups::new(camera.second.unwrap(), 2).unwrap();
    assert_eq!(second.get(Kind::Wake).first, 2);
    assert_eq!(second.get(Kind::Sleep).first, 3);
    assert_eq!(Layout::of(0x0002_0700), Layout::V2);
    assert_eq!(Layout::V2.cmd(Cmd::Response, 1).offset, 0x40 + 20);
    assert_eq!(Layout::V3.tcs(Tcs::Enable).offset, 0x2c);
}

#[test]
fn rejects_what_does_not_fit() {
    let (h, mut c) = world_with(ModelConfig {
        tcs: 7,
        ..ModelConfig::APPS
    });
    assert_eq!(
        run(&h, c.write(&h, Set::Sleep, &[cmd(CX, 0)])),
        Err(Error::Invalid(Invalid::State))
    );
    assert_eq!(c.start(&h), Err(Error::Invalid(Invalid::Layout)));
    let far = Config {
        drv: 3,
        ..Config::SM8850_APPS
    };
    assert_eq!(
        Controller::<_, 1, 1>::new(h.mmio(), far).err(),
        Some(Error::Unsupported(Unsupported::Drv(3)))
    );
    let (h, mut c) = world();
    for n in [0, 17] {
        assert_eq!(
            run(&h, c.write(&h, Set::Active, &vec![cmd(CX, 0); n])),
            Err(Error::Invalid(Invalid::Payload))
        );
    }
    assert_eq!(c.solve(true), Err(Error::Unsupported(Unsupported::Solver)));
}

#[test]
fn write_waits_for_the_answer() {
    let (h, mut c) = world();
    let two = [
        cmd(CX, 5),
        Command {
            wait: true,
            ..cmd(LDO, 1800)
        },
    ];
    run(&h, c.write(&h, Set::Active, &two)).unwrap();
    assert!(h.now() >= hw::Instant::ZERO + us(120));
    assert_eq!(c.outstanding(), 0);
    h.with_device(|d, _| {
        assert_eq!((d.resources[&CX], d.resources[&LDO]), (5, 1800));
        assert!(d.seen.iter().all(|s| s.respond && s.tcs == 0));
        assert_eq!(d.violations, [""; 0]);
    });
    assert_eq!(run(&h, c.read(&h, LDO)), Ok(1800));
    c.stop(&h).unwrap();
    assert_eq!(c.state(), State::Stopped);
}

#[test]
fn posting_does_not_wait() {
    let (h, mut c) = world();
    let t0 = h.now();
    run(&h, c.post(&h, &[cmd(CX, 3)])).unwrap();
    assert!(h.now().since(t0) < us(50));
    assert_eq!(c.outstanding(), 0);
    // The next request takes the same TCS, but only once it is idle.
    run(&h, c.write(&h, Set::Active, &[cmd(CX, 4)])).unwrap();
    h.with_device(|d, _| {
        let v: Vec<_> = d.seen.iter().map(|s| (s.data, s.respond)).collect();
        assert_eq!(v, [(3, false), (4, true)]);
        assert_eq!(d.violations, [""; 0]);
    });
}

#[test]
fn interrupts_complete_tickets() {
    let (h, mut c) = world();
    let irq = c.irq_handle();
    let first = run(&h, c.submit(&h, &[cmd(CX, 1)])).unwrap();
    let second = run(&h, c.submit(&h, &[cmd(LDO, 2)])).unwrap();
    assert_eq!(
        (c.outstanding(), c.poll(first), c.poll(second)),
        (3, None, None)
    );
    // Another word of the same regulator has to wait for the first.
    {
        let next = [cmd(LDO + 8, 1)];
        let mut f = pin!(c.submit(&h, &next));
        assert_eq!(step(f.as_mut()), Poll::Pending);
    }
    h.advance(us(200));
    assert!(h.irq_asserted());
    let done = irq.take_irq().unwrap();
    assert_eq!(done.0, 3);
    assert!(!h.irq_asserted());
    c.on_irq(done).unwrap();
    assert_eq!((c.poll(first), c.poll(second)), (Some(0), Some(0)));
    // A repeated completion is stale.
    c.on_irq(done).unwrap();
    let t = run(&h, c.submit(&h, &[cmd(LDO + 8, 1)])).unwrap();
    assert_eq!(c.poll(t), None);
    assert_eq!(c.poll(first), Some(0));
    assert_eq!(c.stop(&h), Err(Error::Invalid(Invalid::Busy)));
    h.with_device(|d, _| assert_eq!(d.violations, [""; 0]));
}

#[test]
fn a_dropped_request_is_reclaimed() {
    let (h, mut c) = world();
    {
        let nine = [cmd(CX, 9)];
        let mut f = pin!(c.write(&h, Set::Active, &nine));
        assert_eq!(step(f.as_mut()), Poll::Pending);
    }
    h.advance(us(200));
    run(&h, c.write(&h, Set::Active, &[cmd(CX, 2)])).unwrap();
    assert_eq!(c.outstanding(), 0);
    h.with_device(|d, _| {
        assert_eq!(d.resources[&CX], 2);
        assert_eq!(d.violations, [""; 0]);
    });
}

#[test]
fn sleep_and_wake() {
    let (h, mut c) = world();
    run(&h, async {
        c.write(&h, Set::Active, &[cmd(CX, 5), cmd(LDO, 1)]).await?;
        c.write(&h, Set::Sleep, &[cmd(CX, 0), cmd(LDO, 1)]).await?;
        // Only a sleep vote: left alone.
        c.write(&h, Set::Sleep, &[cmd(0x3_0010, 0)]).await?;
        c.batch(&h, Set::Sleep, &[cmd(0x5_0000, 0), cmd(0x5_0004, 0)], &[2])
            .await?;
        c.batch(&h, Set::Wake, &[cmd(0x5_0000, 7), cmd(0x5_0004, 8)], &[2])
            .await?;
        assert!(c.dirty());
        c.flush(&h, None).await
    })
    .unwrap();
    assert!(!c.dirty());
    h.with_device(|d, _| {
        d.seen.clear();
        d.sleep();
        d.wake();
        let v: Vec<_> = d.seen.iter().map(|s| (s.addr, s.data, s.respond)).collect();
        assert_eq!(
            v,
            [
                (0x5_0000, 0, false),
                (0x5_0004, 0, false),
                (CX, 0, false),
                (0x5_0000, 7, false),
                (0x5_0004, 8, false),
                (CX, 5, true),
            ]
        );
    });
    h.clear_trace();
    run(&h, c.flush(&h, None)).unwrap();
    assert!(h.trace().len() < 4, "nothing changed, nothing written");
    c.invalidate();
    run(&h, c.flush(&h, None)).unwrap();
    h.with_device(|d, _| {
        d.seen.clear();
        d.wake();
        assert_eq!(d.seen.len(), 1);
    });
}

#[test]
fn flush_refuses_early() {
    let (h, mut c) = world();
    // 33 requests of one command need three TCSes. There are two.
    let many: Vec<_> = (0..33).map(|i| cmd(0x5_0000 + 4 * i, 1)).collect();
    run(&h, c.batch(&h, Set::Wake, &many, &[1; 33])).unwrap();
    h.clear_trace();
    assert_eq!(
        run(&h, c.flush(&h, None)),
        Err(Error::Unsupported(Unsupported::Slots))
    );
    assert_eq!(
        sim::trace::writes(&h.trace(), 0xd00 + 5 * 0x2a0 + 0x2c),
        [] as [(sim::Width, u64); 0]
    );
    assert!(c.dirty());
    let too_many: Vec<_> = (0..33).map(|i| cmd(0x3_0000 + 4 * i, 1)).collect();
    for part in too_many[..32].chunks(16) {
        run(&h, c.write(&h, Set::Sleep, part)).unwrap();
    }
    assert_eq!(
        run(&h, c.write(&h, Set::Sleep, &too_many[31..])),
        Err(Error::Invalid(Invalid::Resources))
    );
    let _ = run(&h, c.submit(&h, &[cmd(LDO, 1)])).err();
    let (h, mut c) = world();
    let _t = run(&h, c.submit(&h, &[cmd(LDO, 1)])).unwrap();
    assert_eq!(
        run(&h, c.flush(&h, None)),
        Err(Error::Invalid(Invalid::Busy))
    );
}

#[test]
fn borrowed_wake_tcs() {
    let (h, mut c) = bring_up(borrowing());
    run(&h, async {
        c.write(&h, Set::Sleep, &[cmd(CX, 0)]).await?;
        c.write(&h, Set::Active, &[cmd(CX, 5)]).await?;
        c.flush(&h, Some(0x12_3456_789a)).await?;
        // Unchanged value: the cache agrees, but the TCS was overwritten.
        c.write(&h, Set::Active, &[cmd(CX, 5)]).await?;
        assert!(c.dirty());
        c.post(&h, &[cmd(LDO, 1)]).await?;
        assert_ne!(c.outstanding(), 0);
        assert_eq!(c.flush(&h, None).await, Err(Error::Invalid(Invalid::Busy)));
        h.sleep(us(200)).await;
        c.flush(&h, None).await
    })
    .unwrap();
    let m = h.mmio();
    assert_eq!(m.read(RSC_DRV_CTL_TCS_DATA_LO), u32::MAX);
    assert_eq!(m.read(RSC_DRV_CTL_TCS_DATA_HI), 0x80ff_ffff);
    assert_eq!(m.read32(0xd00 + RSC_DRV_IRQ_ENABLE.offset), 0);
    h.with_device(|d, _| {
        d.sleep();
        d.wake();
        assert_eq!(d.resources[&CX], 5);
        assert_eq!(d.violations, [""; 0]);
    });
    c.solve(true).unwrap();
    assert!(c.autonomous());
    assert_eq!(
        run(&h, c.write(&h, Set::Active, &[cmd(CX, 1)])),
        Err(Error::Invalid(Invalid::Autonomous))
    );
    c.solve(false).unwrap();
    run(&h, c.write(&h, Set::Active, &[cmd(CX, 1)])).unwrap();
}

#[test]
fn camera_channels() {
    let (h, mut c) = bring_up(ModelConfig::CAMERA);
    assert!(c.autonomous());
    let bus = 0x5_0010;
    let vote = async |c: &mut Controller<_, 32, 48>, v| {
        c.batch(&h, Set::Wake, &[cmd(bus, v)], &[1]).await?;
        c.batch(&h, Set::Sleep, &[cmd(bus, 0)], &[1]).await
    };
    run(&h, async {
        vote(&mut c, 3).await?;
        c.hardware(&h, true).await?;
        assert_eq!(
            c.hardware(&h, true).await,
            Err(Error::Invalid(Invalid::Channel))
        );
        vote(&mut c, 4).await?;
        c.flush(&h, None).await?;
        // Nothing new: stay on the channel that has the votes.
        c.flush(&h, None).await?;
        vote(&mut c, 6).await?;
        c.flush(&h, None).await?;
        vote(&mut c, 0).await?;
        c.hardware(&h, false).await
    })
    .unwrap();
    h.with_device(|d, _| {
        let v: Vec<_> = d.seen.iter().map(|s| (s.tcs, s.data)).collect();
        assert_eq!(v, [(0, 3), (2, 4), (0, 6), (2, 0)]);
    });
    assert_eq!(
        run(&h, c.write(&h, Set::Active, &[cmd(CX, 1)])),
        Err(Error::Invalid(Invalid::Autonomous))
    );
}

#[test]
fn fast_path() {
    let (h, mut c) = world();
    c.arm(&[cmd(0x5_0100, 1), cmd(0x5_0104, 2)]).unwrap();
    h.with_device(|d, _| assert_eq!(d.seen, [] as [qcom_rpmh_rsc_model::Seen; 0]));
    run(&h, c.fire(&h, &[7, 8], 0b10)).unwrap();
    assert!(matches!(
        run(&h, c.fire(&h, &[7, 8], 0b11)),
        Err(Error::Timeout {
            waiting_for: Wait::FastPath,
            ..
        })
    ));
    assert_eq!(
        run(&h, c.flush(&h, None)),
        Err(Error::Invalid(Invalid::Busy))
    );
    h.advance(us(200));
    run(&h, c.fire(&h, &[7, 8], 0b11)).unwrap();
    h.advance(us(200));
    h.with_device(|d, _| {
        let v: Vec<_> = d.seen.iter().map(|s| s.data).collect();
        assert_eq!(v, [1, 8, 7, 8]);
        assert_eq!(d.violations, [""; 0]);
    });
    let (_, mut c) = bring_up(borrowing());
    assert_eq!(
        c.arm(&[cmd(1, 1)]),
        Err(Error::Unsupported(Unsupported::Group))
    );
}

#[test]
fn memory_votes_on_the_fast_path() {
    use rpmh::dcvs::{Memory, Node};
    let (h, mut c) = world();
    let node = |addr, unit, width| {
        let f = cmd_db::aux::Bcm {
            unit,
            width,
            vcd: 0,
        };
        Node::new(addr, &f).unwrap()
    };
    let nodes = [node(0x5_0100, 300_000, 4), node(0x5_0104, 1_600_000, 32)];
    let mut m = run(&h, Memory::start(&h, &mut c, nodes[0], nodes[1])).unwrap();
    // The kept votes only count when the system sleeps.
    h.with_device(|d, _| assert_eq!(d.seen, [] as [qcom_rpmh_rsc_model::Seen; 0]));
    run(&h, m.set(&h, &mut c, Some(547_200), Some(300_000))).unwrap();
    let late = run(&h, m.set(&h, &mut c, None, Some(100_000)));
    assert!(matches!(
        late,
        Err(Error::Timeout {
            waiting_for: Wait::FastPath,
            ..
        })
    ));
    assert_eq!(m.khz(), [547_200, 300_000]);
    h.advance(us(200));
    run(&h, m.set(&h, &mut c, None, Some(100_000))).unwrap();
    h.advance(us(200));
    h.with_device(|d, _| {
        let v: Vec<_> = d.seen.iter().map(|s| (s.addr, s.data)).collect();
        let on = 0x6000_0000;
        assert_eq!(
            v,
            [
                (0x5_0100, on + 7296),
                (0x5_0104, on + 6000),
                (0x5_0100, on + 7296),
                (0x5_0104, on + 2000),
            ]
        );
        assert_eq!(d.violations, [""; 0]);
    });
}

#[test]
fn faults() {
    let (h, mut c) = world();
    h.with_device(|d, _| d.inject(Some(Injection::Mute)));
    for _ in 0..3 {
        // Each unanswered request holds its TCS.
        let r = run(&h, c.write(&h, Set::Active, &[cmd(CX, 1)]));
        assert!(matches!(r, Err(Error::Timeout { .. })), "{r:?}");
    }
    assert_eq!(c.outstanding(), 1, "same resource, so only one was sent");
    c.restore().unwrap();
    h.with_device(|d, _| d.inject(None));
    let (h, mut c) = world();
    let control = 0xd00 + Layout::V3.tcs(Tcs::Control).offset;
    h.with_device(|d, _| d.inject(Some(Injection::Stuck(control))));
    assert!(matches!(
        run(&h, c.write(&h, Set::Active, &[cmd(CX, 1)])),
        Err(Error::Timeout {
            waiting_for: Wait::Latch(_),
            ..
        })
    ));
    assert_eq!(c.outstanding(), 0);
    let mut cfg = ModelConfig::APPS;
    cfg.platform.standalone = true;
    let (h, mut c) = bring_up(cfg);
    h.clear_trace();
    run(&h, c.write(&h, Set::Active, &[cmd(CX, 1)])).unwrap();
    assert_eq!(h.trace(), [] as [sim::Access; 0]);
}

proptest! {
    /// After any mix of votes and a sleep cycle every resource holds what
    /// a plain model says it should.
    #[test]
    fn votes_match_a_map(ops in prop::collection::vec((0u8..5, 0u32..6, 0u32..4, any::<bool>()), 1..40), borrow: bool) {
        let (h, mut c) = if borrow { bring_up(borrowing()) } else { world() };
        let mut now = BTreeMap::new();
        let mut kept = [BTreeMap::new(), BTreeMap::new()];
        for (op, r, v, wait) in ops {
            let addr = 0x4_0000 + r * 16;
            let c1 = [Command { wait, ..cmd(addr, v) }];
            match op {
                0 => {
                    run(&h, c.write(&h, Set::Active, &c1)).unwrap();
                    now.insert(addr, v);
                    kept[1].insert(addr, v);
                }
                1 => {
                    run(&h, c.post(&h, &c1)).unwrap();
                    now.insert(addr, v);
                    kept[1].insert(addr, v);
                }
                2 => { run(&h, c.write(&h, Set::Sleep, &c1)).unwrap(); kept[0].insert(addr, v); }
                3 => { run(&h, c.write(&h, Set::Wake, &c1)).unwrap(); kept[1].insert(addr, v); }
                _ => {
                    h.advance(us(300));
                    run(&h, c.flush(&h, None)).unwrap();
                    h.with_device(|d, _| d.sleep());
                    let both: Vec<u32> = kept[0].keys().filter(|a| {
                        kept[1].get(*a).is_some_and(|w| *w != kept[0][*a])
                    }).copied().collect();
                    for a in &both { now.insert(*a, kept[0][a]); }
                    h.with_device(|d, _| assert_eq!(d.resources, now));
                    h.with_device(|d, _| d.wake());
                    for a in &both { now.insert(*a, kept[1][a]); }
                }
            }
        }
        h.advance(us(300));
        h.with_device(|d, _| {
            assert_eq!(d.resources, now);
            assert_eq!(d.violations, [""; 0]);
        });
    }
}
