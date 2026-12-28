//! Performance domains, vendor parameters and firmware faults.
mod common;
use common::{cpucp, perf, run, vendor, world};
use core::time::Duration;
use hw::{Bound, Mmio, time::ms};
use qcom_cpucp::{
    Agent, Config, Error, Fast, FastLevel, Fault, Invalid, Sender, Timeouts, Unsupported, Wait,
    vendor::{
        Algorithm,
        memlat::{Governor, Group, Memory, Monitor},
        misc::{self, SliceRule},
    },
};
use qcom_cpucp_model::{FAST, Injection, Model, ModelConfig, REQUESTS, TX};
use scmi::{Refusal, perf::Level};
use sim::{DMA_BASE, Sim};

#[test]
fn a_cluster_changes_its_level() {
    let sim = world();
    let io = sim.mmio();
    let mut p = perf(&io);
    run(&sim, async {
        let none = p.domain(&sim, 0).await;
        assert_eq!(none, Err(Invalid::State.into()));
        assert_eq!(p.start(&sim).await.unwrap().domains, 2);
        assert_eq!(p.domain(&sim, 2).await, Err(Invalid::Domain(2).into()));
        let d = p.domain(&sim, 1).await.unwrap();
        assert_eq!(d.info.name.as_bytes(), b"cpu-1");
        let mut levels = [Level::default(); 64];
        let n = p.levels(&sim, &d, &mut levels).await.unwrap();
        assert_eq!(n, 10);
        assert_eq!(d.info.hz(&levels[9]), 1_284_000_000);
        p.set(&sim, &d, &levels[9]).await.unwrap();
        // The firmware takes indexes, not performance values.
        assert_eq!(p.get(&sim, &d).await, Ok(9));
        p.limit(&sim, &d, &levels[2], &levels[7]).await.unwrap();
        p.notify(&sim, &d, true).await.unwrap();
        sim.with_device(|io, _| {
            assert_eq!((io.level, io.limits[1]), ([0, 9], (7, 2)));
        });
        let r = p.limit(&sim, &d, &levels[7], &levels[2]).await;
        assert_eq!(r, Err(Invalid::Limits.into()));
        let r = p.levels(&sim, &d, &mut levels[..9]).await;
        assert_eq!(r, Err(Fault::Levels(9).into()));
    });
}
#[test]
fn old_firmware_has_unsorted_levels_and_no_index() {
    let mut cfg = ModelConfig {
        version: 0x2_0000,
        flags: 1 << 30,
        ..ModelConfig::default()
    };
    cfg.levels.reverse();
    cfg.levels.push(cfg.levels[3]);
    let sim = Sim::new(Model::new(cfg), DMA_BASE);
    let io = sim.mmio();
    let mut p = perf(&io);
    run(&sim, async {
        p.start(&sim).await.unwrap();
        let d = p.domain(&sim, 0).await.unwrap();
        let mut levels = [Level::default(); 10];
        assert_eq!(p.levels(&sim, &d, &mut levels).await, Ok(10));
        assert!(levels.is_sorted_by_key(|l| l.perf));
        p.set(&sim, &d, &levels[9]).await.unwrap();
        assert_eq!(p.get(&sim, &d).await, Ok(190));
        let r = p.limit(&sim, &d, &levels[0], &levels[9]).await;
        assert_eq!(r, Err(Invalid::ReadOnly(0).into()));
        assert_eq!(p.fast_channel(&sim, &d, Fast::SetLevel).await, Ok(None));
    });
    let cfg = ModelConfig {
        version: 0x5_0000,
        ..ModelConfig::default()
    };
    let sim = Sim::new(Model::new(cfg), DMA_BASE);
    let r = run(&sim, perf(&sim.mmio()).start(&sim));
    assert_eq!(r, Err(Unsupported::Version(0x5_0000).into()));
}
#[test]
fn a_fast_channel_needs_no_message() {
    let sim = world();
    let io = sim.mmio();
    let mut p = perf(&io);
    run(&sim, async {
        p.start(&sim).await.unwrap();
        let d = p.domain(&sim, 0).await.unwrap();
        assert_eq!(p.fast_channel(&sim, &d, Fast::GetLevel).await, Ok(None));
        let c = p.fast_channel(&sim, &d, Fast::SetLimits).await.unwrap();
        assert_eq!(c.unwrap().bytes, 8);
        let c = p.fast_channel(&sim, &d, Fast::SetLevel).await.unwrap();
        let c = c.unwrap();
        assert_eq!(c.address, FAST as u64);
        let bell = c.doorbell.unwrap();
        io.write(hw::Reg::<u32>::new(FAST + 0x10), 0xabcd);
        let value = io.window(c.address as usize);
        let missing = FastLevel::new(&c, value, None::<hw::testing::ZeroMmio>);
        assert_eq!(missing.err(), Some(Invalid::FastChannel.into()));
        let value = io.window(c.address as usize);
        let fast = FastLevel::new(&c, value, Some(io.window(bell.address as usize))).unwrap();
        let level = Level {
            index: 6,
            ..Level::default()
        };
        fast.set(&d, &level);
        sim.with_device(|io, _| {
            assert_eq!((io.word(FAST), io.word(FAST + 0x10)), (6, 0xab01));
        });
        // The other domain has none.
        let d = p.domain(&sim, 1).await.unwrap();
        assert_eq!(p.fast_channel(&sim, &d, Fast::SetLevel).await, Ok(None));
    });
}
#[test]
fn firmware_faults() {
    let sim = world();
    let io = sim.mmio();
    let mut p = perf(&io);
    let inject = |i| sim.with_device(|d, _| d.inject(i));
    run(&sim, async {
        p.start(&sim).await.unwrap();
        let d = p.domain(&sim, 0).await.unwrap();
        inject(Injection::Refuse(-6));
        let busy = Fault::Refused(Refusal::Busy);
        assert_eq!(p.get(&sim, &d).await, Err(busy.into()));
        inject(Injection::ChannelError);
        assert_eq!(p.get(&sim, &d).await, Err(Fault::Channel.into()));
        for bad in [
            Injection::WrongToken,
            Injection::Length(0),
            Injection::Length(4),
            Injection::Length(8),
            Injection::Length(105),
            Injection::Length(u32::MAX),
        ] {
            inject(bad);
            let r = p.get(&sim, &d).await;
            // A length of 105 bytes still rounds down to the whole memory.
            let good = bad == Injection::Length(105);
            assert_eq!(r.is_ok(), good, "{bad:?}");
            assert!(good || r == Err(Fault::Reply.into()), "{bad:?}");
        }
        assert_eq!(p.get(&sim, &d).await, Ok(0));
    });
}
#[test]
fn a_late_reply_does_not_answer_the_next_command() {
    let sim = world();
    let io = sim.mmio();
    let mut p = perf(&io);
    let level = |index| Level {
        index,
        ..Level::default()
    };
    run(&sim, async {
        p.start(&sim).await.unwrap();
        let d = p.domain(&sim, 0).await.unwrap();
        sim.with_device(|d, _| d.inject(Injection::Hang));
        let r = p.set(&sim, &d, &level(4)).await;
        assert!(matches!(
            r,
            Err(Error::Timeout {
                waiting_for: Wait::Reply,
                ..
            })
        ));
        let r = p.get(&sim, &d).await;
        assert!(matches!(
            r,
            Err(Error::Timeout {
                waiting_for: Wait::Free,
                ..
            })
        ));
        sim.with_device(|d, _| d.inject(Injection::Wake));
        // The first command still ran.
        assert_eq!(p.get(&sim, &d).await, Ok(4));
        // A dropped future leaves the channel usable.
        let short = sim.run_within(hw::time::us(10), async {});
        assert_eq!(short, Some(()));
    });
    let d = run(&sim, p.domain(&sim, 0)).unwrap();
    assert!(
        sim.run_within(hw::time::us(10), p.set(&sim, &d, &level(5)))
            .is_none()
    );
    assert_eq!(run(&sim, p.get(&sim, &d)), Ok(5));
}
#[test]
fn requests_that_cannot_be_sent() {
    let sim = world();
    let io = sim.mmio();
    let agent = |cfg| Agent::new(io.window(REQUESTS), Sender::new(io.window(TX)), cfg);
    let call = |cfg, words: &[u32]| {
        let mut a = agent(cfg);
        run(&sim, a.call(&sim, (0x13, 0), words, &mut []))
    };
    let pdp = Config::CANOE_PDP;
    assert_eq!(call(pdp, &[0; 26]), Err(Invalid::Request(26).into()));
    let bad = Config { channel: 8, ..pdp };
    assert_eq!(call(bad, &[]), Err(Invalid::Channel(8).into()));
    // Time does not pass in a wait without a pause.
    let timeouts = Timeouts {
        reply: Bound::new(ms(30), Duration::ZERO),
        ..Timeouts::LINUX
    };
    let bad = Config { timeouts, ..pdp };
    assert_eq!(call(bad, &[]), Err(Invalid::Timing.into()));
    sim.with_device(|d, _| assert_eq!(d.rings.len(), 0));
}
const CLUSTER: Monitor<'static> = Monitor {
    cpus: 0x3f,
    name: "gold",
    compute: false,
    map: &[(787, 547), (960, 1353)],
};
fn governor<'a>(groups: &'a [Group<'a>]) -> Governor<'a> {
    Governor {
        cpus: 0xff,
        instructions: 2,
        cycles: 0,
        sample_ms: 8,
        groups,
    }
}
#[test]
fn memory_latency_governor() {
    let sim = cpucp();
    let io = sim.mmio();
    let mut v = vendor(&io);
    let monitors = [
        CLUSTER,
        Monitor {
            cpus: 0xc0,
            name: "a name of over nineteen bytes",
            compute: true,
            map: &[(2035, 0)],
        },
    ];
    let group = Group {
        memory: Memory::Ddr,
        misses: 5,
        min: 547_000,
        max: 5_333_000,
        monitors: &monitors,
    };
    run(&sim, async {
        assert_eq!(v.identify(&sim).await.unwrap().as_bytes(), b"CPUCP");
        v.memlat(&sim, &governor(&[group])).await.unwrap();
        v.memlat_stop(&sim).await.unwrap();
    });
    sim.with_device(|d, _| {
        let c = &d.commands;
        assert!(c.iter().all(|c| c.1 == 0x4d45_4d4c_4154));
        // Events, group, its events, two monitors of 12, period, timer.
        assert_eq!(c.len(), 3 + 2 * 12 + 2 + 1);
        assert_eq!((c[0].2, &c[0].3[..]), (18, &[4, 0xff, 0xffff_0002][..]));
        assert_eq!((c[2].2, &c[2].3[..]), (19, &[3, 0, 0xffff_ff05][..]));
        let gold = u32::from_le_bytes(*b"gold");
        assert_eq!(c[3].3, [0x3f, 0, 0, 0, gold, 0, 0, 0, 0]);
        assert_eq!((c[4].2, &c[4].3[..]), (23, &[0, 0, 400][..]));
        let map = &c[12];
        assert_eq!((map.2, map.3.len()), (32, 17));
        assert_eq!(map.3[..5], [0, 0, 2, 0x0223_0313, 0x0549_03c0]);
        // The second monitor, by CPU frequency alone. Its name ends in zero.
        assert_eq!(c[15].3[..4], [0xc0, 0, 1, 1]);
        assert_eq!(c[15].3[8] >> 24, 0);
        let [.., period, start, stop] = &c[..] else {
            panic!("commands");
        };
        assert_eq!((period.2, &period.3[..]), (31, &[8][..]));
        assert_eq!((start.0, start.2), (0x12, 36));
        assert_eq!((stop.0, stop.2), (0x13, 37));
    });
}
const fn group<'a>(monitors: &'a [Monitor<'a>]) -> Group<'a> {
    Group {
        memory: Memory::Llcc,
        misses: 5,
        min: 0,
        max: 0,
        monitors,
    }
}
#[test]
fn governor_errors() {
    let sim = cpucp();
    let io = sim.mmio();
    let mut v = vendor(&io);
    run(&sim, async {
        // No monitors: configured, but no timer.
        v.memlat(&sim, &governor(&[group(&[])])).await.unwrap();
        sim.with_device(|d, _| assert!(d.commands.iter().all(|c| c.0 == 0x10)));
        let empty = [Monitor {
            map: &[],
            ..CLUSTER
        }];
        let r = v.memlat(&sim, &governor(&[group(&empty)])).await;
        assert_eq!(r, Err(Invalid::Map(0).into()));
        let long = [Monitor {
            map: &[(1, 1); 15],
            ..CLUSTER
        }];
        let r = v.memlat(&sim, &governor(&[group(&long)])).await;
        assert_eq!(r, Err(Invalid::Map(15).into()));
        let r = v.memlat_vote(&sim, Memory::Llcc, 0).await;
        assert_eq!(r, Err(Fault::Refused(Refusal::NotFound).into()));
        sim.with_device(|d, _| {
            d.answers.insert((0x4d45_4d4c_4154, 35), vec![806_000]);
            d.answers.insert((0x4d45_4d4c_4154, 22), vec![]);
        });
        assert_eq!(v.memlat_vote(&sim, Memory::Llcc, 0).await, Ok(806_000));
        let r = v.memlat_adaptive(&sim, Memory::Llcc).await;
        assert_eq!(r, Err(Fault::Reply.into()));
    });
}
#[test]
fn small_algorithms() {
    let sim = cpucp();
    let io = sim.mmio();
    let mut v = vendor(&io);
    let last = || sim.with_device(|d, _| d.commands.last().cloned().unwrap());
    let answer = |a: Algorithm, id, words: &[u32]| {
        sim.with_device(|d, _| d.answers.insert((a.0, id), words.to_vec()));
    };
    run(&sim, async {
        let mut map = [[misc::NO_COUNTER; misc::EVENTS]; 8];
        map[7][8] = 3;
        v.set(&sim, &misc::counters(&map)).await.unwrap();
        assert_eq!(last().3[17], 0x03ff_ffff);
        v.set(&sim, &misc::counter_cache(true)).await.unwrap();
        assert_eq!((last().2, last().3), (13, vec![1]));
        v.set(&sim, &SliceRule::CANOE.param()).await.unwrap();
        let c = last();
        assert_eq!(
            (c.1, c.3[0], c.3[8], c.3[17]),
            (misc::SLICE.0, 28, 0x13_2900, 1)
        );
        assert_eq!(c.3[1], 0x10_4280);
        v.set(&sim, &SliceRule::off()).await.unwrap();
        assert_eq!((last().2, last().3[17]), (1, 0));

        v.set_trip(&sim, 1, 105_000).await.unwrap();
        assert_eq!(last().3, [1, 105_000]);
        assert_eq!(last().1.to_le_bytes(), *b"dyntj\0\0\0");
        answer(misc::TRIP, 1, &[(-5i32).cast_unsigned()]);
        assert_eq!(v.trip(&sim, 1).await, Ok(-5));

        answer(misc::FAST, 1, &[0xffff]);
        let r = v.start_hints(&sim).await;
        assert_eq!(r, Err(Unsupported::Version(0xffff).into()));
        answer(misc::FAST, 1, &[0x1_0000]);
        answer(misc::FAST, 3, &[2]);
        assert_eq!(v.start_hints(&sim).await, Err(Fault::Reply.into()));
        answer(misc::FAST, 3, &[3]);
        v.start_hints(&sim).await.unwrap();
        assert_eq!((last().0, last().3), (0x12, vec![1, 0]));
        v.stop_hints(&sim).await.unwrap();
        assert_eq!(last().0, 0x13);

        v.set_log_level(&sim, 1 << 32 | 2).await.unwrap();
        assert_eq!(last().3, [2, 1]);
        v.set_module_log_level(&sim, 4, 2).await.unwrap();
        v.flush_log(&sim).await.unwrap();
        assert_eq!((last().1, last().2), (misc::CONTROL.0, 3));
        let name = u32::from_le_bytes(*b"dcvs");
        answer(misc::CONTROL, 5, &[4, name, 0, 0, 0, 0, 0, 0, 0, 6]);
        let (name, left) = v.log_module(&sim, 4).await.unwrap();
        assert_eq!((name.as_bytes(), left), (&b"dcvs"[..], 6));
    });
}
