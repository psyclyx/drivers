//! Encoding, timer conversion and disjoint ownership.
use crate::{Encoding, Level, Timing, wire::ticks};
use smccc::psci::Format;
#[kani::proof]
fn extend() {
    let enc = Encoding {
        mask: kani::any(),
        shift: kani::any(),
    };
    let level = Level {
        id: kani::any(),
        reset: kani::any(),
        broadcast: false,
        timing: Timing {
            entry_us: 0,
            exit_us: 0,
            minimum_us: 0,
        },
    };
    let shared: Option<u32> = kani::any();
    if let Some(power) = enc.power(level, shared) {
        assert!(enc.valid());
        let word = power.encode(Format::Extended).unwrap();
        assert_eq!(word >> 30, u32::from(level.reset));
        assert_eq!(
            (word >> 24) & 3,
            u32::from(shared.is_some() && enc.shift != 0)
        );
        let mask = enc.mask << enc.shift;
        assert_eq!(word & 0x00ff_ffff & !mask, level.id);
        assert_eq!((word & mask) >> enc.shift, shared.unwrap_or(0));
    }
}
#[kani::proof]
fn layout() {
    let id: u32 = kani::any();
    let group: u32 = kani::any();
    kani::assume(id < 16 && group < 4096);
    let enc = Encoding {
        shift: 4,
        mask: 4095,
    };
    let level = Level {
        id,
        reset: true,
        broadcast: false,
        timing: Timing {
            entry_us: 0,
            exit_us: 0,
            minimum_us: 0,
        },
    };
    let power = enc.power(level, Some(group)).unwrap();
    assert_eq!(
        power.encode(Format::Extended),
        Some(0x4100_0000 + id + (group << 4))
    );
}
#[kani::proof]
fn timer() {
    let ns: u64 = kani::any();
    let n = ticks(ns);
    if ns < 53 {
        assert_eq!(n, 0);
    }
    if ns >= 1_000_000_000 {
        assert!(n >= 19_200_000);
    }
    if ns >= 224_000_000_000 {
        assert_eq!(n, u32::MAX);
    }
}

/// A failed timer read during wake must invalidate the waiting peer.
/// Either CPU may finish first after the register window returns.
#[kani::proof]
#[kani::unwind(10)]
fn timer_wake() {
    use crate::{
        ClusterLevel, Config, Controller, Error, Group, Invalid, Limits, Request, State,
        regs::{TIMER_CTRL, TIMER_THRESHOLD},
    };
    use hw::{ArrayMmio, Instant, Mmio, NopHal};

    let ctrl = kani::any::<u32>() & 0xffff_fffc;
    let threshold = kani::any::<u32>();
    let timer = ArrayMmio::<8>::new();
    timer.write(TIMER_CTRL, ctrl);
    timer.write(TIMER_THRESHOLD, threshold);
    let timing = Timing {
        entry_us: 1,
        exit_us: 2,
        minimum_us: 4,
    };
    let levels = [
        Level {
            id: 1,
            reset: false,
            broadcast: false,
            timing,
        },
        Level {
            id: 2,
            reset: true,
            broadcast: true,
            timing,
        },
    ];
    let cluster = [ClusterLevel {
        id: 1,
        min_child: 0,
        notify: false,
        timing,
    }];
    let owner = usize::from(kani::any::<bool>());
    let peer = 1 - owner;
    let cfg = Config {
        groups: [
            Group {
                members: 1 << owner,
                levels: &levels,
            },
            Group {
                members: 1 << peer,
                levels: &levels,
            },
        ],
        cluster: &cluster,
        encoding: Encoding { shift: 4, mask: 15 },
        online: 3,
    };
    let mut c = Controller::<_, 2, 2>::new([Some(&timer), None], cfg).unwrap();
    let h = NopHal;
    c.start(&h).unwrap();
    let limits = Limits {
        wake: Some(Instant::from_nanos(100_000)),
        ..Limits::ANY
    };
    c.begin(&h, &(), &(), Request::idle(owner, limits)).unwrap();
    c.commit(&h, owner, &(), &mut (), 0).unwrap();
    assert_eq!(timer.read(TIMER_CTRL), ctrl | 1);
    c.begin(&h, &(), &(), Request::idle(peer, limits)).unwrap();
    timer.write(TIMER_CTRL, u32::MAX);
    assert_eq!(c.exit(&h, owner, &mut ()), Err(Error::Gone));
    assert_eq!(c.idle(), 3);
    assert_eq!(
        c.commit(&h, peer, &(), &mut (), 0),
        Err(Invalid::State.into())
    );
    timer.write(TIMER_CTRL, ctrl | 1);
    let first = usize::from(kani::any::<bool>());
    c.exit(&h, first, &mut ()).unwrap();
    assert_eq!(c.state(), State::Interrupted);
    assert_eq!(c.idle(), 1 << (1 - first));
    c.exit(&h, 1 - first, &mut ()).unwrap();
    assert_eq!(c.state(), State::Running);
    assert_eq!(c.idle(), 0);
    c.stop(&h).unwrap();
    assert_eq!(timer.read(TIMER_CTRL), ctrl);
    assert_eq!(timer.read(TIMER_THRESHOLD), threshold);
}
