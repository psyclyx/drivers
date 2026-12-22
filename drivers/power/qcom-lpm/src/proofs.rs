//! Encoding, timer conversion and disjoint ownership.
use crate::{
    ClusterLevel, Config, Controller, Encoding, Error, Group, Invalid, Level, Mode, Request, State,
    Timing,
    regs::{TIMER_CTRL, TIMER_THRESHOLD, TIMER_VAL},
    wire::ticks,
};
use core::future::Future;
use cpuidle::Limits;
use hw::{ArrayMmio, Barrier, Diag, Instant, Kind, Mmio, NopHal, Sleep};
use rpm::sleep::{Votes, Wake};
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
    assert_eq!(n == 0, ns < 53);
    if ns >= 1_000_000_000 {
        assert!(n >= 19_200_000);
    }
    if ns >= 224_000_000_000 {
        assert_eq!(n, u32::MAX);
    }
}

/// Any count that `ticks` may return, as `timer` proves: zero for less than
/// one tick and for nothing else. Its 128-bit division is no business of the
/// proofs below.
fn any_ticks(ns: u64) -> u32 {
    let n = kani::any();
    kani::assume((n == 0) == (ns < 53));
    n
}

/// A vote queue and wake controller that answer anything at any time.
struct Any;
fn any_result() -> Result<(), Kind> {
    if kani::any() { Ok(()) } else { Err(Kind::Gone) }
}
impl Votes for Any {
    type Error = Kind;
    fn available(&self) -> bool {
        kani::any()
    }
    fn dirty(&self) -> bool {
        kani::any()
    }
    fn flush(&mut self, _: usize) -> Result<usize, Kind> {
        any_result().map(|()| kani::any())
    }
}
impl Wake for Any {
    type Error = Kind;
    type Event = ();
    fn ready(&self) -> bool {
        kani::any()
    }
    fn prepare<H: Sleep + Diag + ?Sized>(
        &mut self,
        _: &H,
        _: Option<u64>,
    ) -> impl Future<Output = Result<(), Kind>> {
        core::future::ready(any_result())
    }
    fn notify<H: Barrier + Diag + ?Sized>(&mut self, _: &H) -> Result<(), Kind> {
        any_result()
    }
    fn resume<H: Diag + ?Sized>(&mut self, _: &H) -> Result<(), Kind> {
        any_result()
    }
}

const TIMING: Timing = Timing {
    entry_us: 1,
    exit_us: 2,
    minimum_us: 4,
};
const LEVELS: [Level; 2] = [
    Level {
        id: 1,
        reset: false,
        broadcast: false,
        timing: TIMING,
    },
    Level {
        id: 2,
        reset: true,
        broadcast: true,
        timing: TIMING,
    },
];
const CLUSTER: [ClusterLevel; 2] = [
    ClusterLevel {
        id: 1,
        min_child: 0,
        notify: false,
        timing: TIMING,
    },
    ClusterLevel {
        id: 2,
        min_child: 1,
        notify: true,
        timing: TIMING,
    },
];
/// Two CPUs, each its own group. Only the first has a timer.
const CONFIG: Config<'static, 2> = Config {
    groups: [
        Group {
            members: 1,
            levels: &LEVELS,
        },
        Group {
            members: 2,
            levels: &LEVELS,
        },
    ],
    cluster: &CLUSTER,
    encoding: Encoding { shift: 4, mask: 15 },
    online: 3,
};
/// A third CPU, in the group with the timer.
const PAIR: Config<'static, 2> = Config {
    groups: [
        Group {
            members: 0b101,
            levels: &LEVELS,
        },
        CONFIG.groups[1],
    ],
    ..CONFIG
};

type Timer = ArrayMmio<8>;

fn planned<const N: usize>(c: &Controller<&Timer, N, 2>) -> Option<usize> {
    c.plan().map(|(p, _)| p.cpu)
}

fn any_timer() -> Timer {
    let timer = Timer::new();
    timer.write(TIMER_CTRL, kani::any());
    timer.write(TIMER_THRESHOLD, kani::any());
    timer
}

/// Taking over the timer and giving it back leaves both registers as they
/// were. A running or absent timer is not taken.
/// The other proofs start from a controller with either configuration, which
/// `new` accepts.
#[kani::proof]
#[kani::unwind(4)]
#[kani::stub(ticks, any_ticks)]
fn timer_handoff() {
    assert!(Controller::<&Timer, 3, 2>::new([None, None], PAIR).is_ok());
    let timer = any_timer();
    let (ctrl, threshold) = (timer.read(TIMER_CTRL), timer.read(TIMER_THRESHOLD));
    let mut c = Controller::<_, 2, 2>::new([Some(&timer), None], CONFIG).unwrap();
    let taken = c.start(&NopHal);
    assert_eq!(taken.is_ok(), ctrl & 1 == 0);
    if taken.is_ok() {
        assert_eq!(c.state(), State::Running);
        c.stop(&NopHal).unwrap();
        assert_eq!(c.state(), State::Stopped);
    }
    assert_eq!(timer.read(TIMER_CTRL), ctrl);
    assert_eq!(timer.read(TIMER_THRESHOLD), threshold);
}

/// From any state, a failed timer read during wake keeps every vote. It
/// leaves a state in which no peer can commit, as `timer_commit` shows.
#[kani::proof]
#[kani::unwind(3)]
fn timer_wake() {
    let timer = any_timer();
    let mut c = Controller::<_, 2, 2>::any([Some(&timer), None], CONFIG);
    let idle = c.idle();
    kani::assume(c.armed(0));
    timer.write(TIMER_CTRL, u32::MAX);
    assert_eq!(c.exit(&NopHal, 0, &mut Any), Err(Error::Gone));
    assert!(matches!(c.state(), State::Interrupted | State::Waking));
    assert_eq!(c.idle(), idle);
    assert!(c.armed(0) && c.returning(0) && c.coherent());
}

/// From any state, whichever CPU returns next, its exit withdraws its vote
/// and no other, and stops its timer. The controller runs again once no CPU
/// has a plan or a failed exit to finish. An exit that fails can be
/// repeated: the vote is still there.
#[kani::proof]
#[kani::unwind(3)]
fn timer_exit() {
    let timer = any_timer();
    let ctrl = timer.read(TIMER_CTRL);
    let mut c = Controller::<_, 2, 2>::any([Some(&timer), None], CONFIG);
    let cpu = usize::from(kani::any::<bool>());
    let peer = 1 - cpu;
    let (idle, armed) = (c.idle(), c.armed(0));
    let (waiting, returning) = (planned(&c), c.returning(peer));
    let done = c.exit(&NopHal, cpu, &mut Any);
    assert!(c.coherent());
    if done.is_ok() {
        assert_eq!(c.idle(), idle & !(1 << cpu));
        let left = returning || waiting == Some(peer);
        assert_eq!(c.state() == State::Running, !left);
        assert!(!c.returning(cpu));
        assert_eq!(c.returning(peer), returning);
        assert!(cpu != 0 || !c.armed(0));
    } else {
        assert_eq!(c.idle(), idle);
        assert!(idle & (1 << cpu) == 0 || c.returning(cpu));
    }
    if cpu == 0 && armed && ctrl != u32::MAX {
        assert_eq!(timer.read(TIMER_CTRL), ctrl & !1);
    } else {
        assert_eq!(timer.read(TIMER_CTRL), ctrl);
        assert_eq!(c.armed(0), armed);
    }
}

/// From any state, only the CPU with a plan that is ready can commit. Any
/// other attempt changes nothing.
#[kani::proof]
#[kani::unwind(3)]
fn commit_needs_a_ready_plan() {
    let timer = any_timer();
    let ctrl = timer.read(TIMER_CTRL);
    let mut c = Controller::<_, 2, 2>::any([Some(&timer), None], CONFIG);
    let (idle, state, plan) = (c.idle(), c.state(), c.plan());
    let cpu = kani::any();
    kani::assume(!ready(&c, cpu));
    let done = c.commit(&NopHal, cpu, &Any, &mut Any, kani::any());
    assert_eq!(done, Err(Invalid::State.into()));
    assert_eq!((c.idle(), c.state(), c.plan()), (idle, state, plan));
    assert_eq!(timer.read(TIMER_CTRL), ctrl);
}

fn ready(c: &Controller<&Timer, 2, 2>, cpu: usize) -> bool {
    matches!(c.state(), State::Voted | State::Prepared) && planned(c) == Some(cpu)
}

/// A ready plan for the group with the timer: its commit starts the timer
/// for the deepest level with a deadline, with a count, and leaves the other
/// control bits alone. Every vote stays.
#[kani::proof]
#[kani::unwind(3)]
#[kani::stub(ticks, any_ticks)]
fn timer_commit() {
    let timer = any_timer();
    let ctrl = timer.read(TIMER_CTRL);
    let mut c = Controller::<_, 2, 2>::any([Some(&timer), None], CONFIG);
    kani::assume(ready(&c, 0));
    let (idle, armed) = (c.idle(), c.armed(0));
    let deadline = c.limits(0).is_some_and(|l| l.wake.is_some());
    let deepest = c
        .plan()
        .is_some_and(|(p, mode)| p.level == 1 && mode != Mode::Suspend);
    let done = c.commit(&NopHal, 0, &Any, &mut Any, kani::any());
    assert!(c.coherent());
    assert_eq!(c.idle(), idle);
    if done.is_ok() {
        assert!(matches!(c.state(), State::Running | State::Sleeping));
        assert!(!deepest || !deadline || c.armed(0));
    }
    if c.armed(0) && !armed {
        assert_eq!(timer.read(TIMER_CTRL), ctrl | 1);
        assert_ne!(timer.read(TIMER_VAL), 0);
    }
}

/// A ready plan for the other group: its commit leaves the timer alone.
#[kani::proof]
#[kani::unwind(3)]
#[kani::stub(ticks, any_ticks)]
fn commit_without_a_timer() {
    let timer = any_timer();
    let ctrl = timer.read(TIMER_CTRL);
    let mut c = Controller::<_, 2, 2>::any([Some(&timer), None], CONFIG);
    kani::assume(ready(&c, 1));
    let (idle, armed) = (c.idle(), c.armed(0));
    let done = c.commit(&NopHal, 1, &Any, &mut Any, kani::any());
    assert!(c.coherent());
    assert_eq!((c.idle(), c.armed(0)), (idle, armed));
    assert!(done.is_err() || matches!(c.state(), State::Running | State::Sleeping));
    assert_eq!(timer.read(TIMER_CTRL), ctrl);
}

/// From any state, a request for idle publishes at most the caller's vote,
/// for the deepest level that its limits allow.
#[kani::proof]
#[kani::unwind(3)]
fn requests_keep_the_state() {
    let timer = any_timer();
    let mut c = Controller::<_, 2, 2>::any([Some(&timer), None], CONFIG);
    let (state, idle) = (c.state(), c.idle());
    let limits = Limits {
        wake: kani::any::<Option<u64>>().map(Instant::from_nanos),
        latency_us: kani::any(),
    };
    let cpu = kani::any();
    let req = Request {
        mode: Mode::any(),
        ..Request::idle(cpu, limits)
    };
    let plan = c.begin(&NopHal, &Any, &Any, req);
    assert!(c.coherent());
    if let Ok(plan) = plan {
        assert_eq!(state, State::Running);
        assert_eq!(c.plan(), Some((plan, req.mode)));
        assert_eq!(plan.level == 1, TIMING.fits(Instant::ZERO, limits));
        assert_eq!(c.idle(), idle | 1 << cpu);
    } else {
        assert_eq!((c.state(), c.idle()), (state, idle));
    }
}

/// From any state, a change of online CPUs changes no vote, and leaves alone
/// a group with a CPU that is idle.
#[kani::proof]
#[kani::unwind(4)]
fn hotplug_keeps_the_state() {
    let timer = any_timer();
    let mut c = Controller::<_, 3, 2>::any([Some(&timer), None], PAIR);
    let (state, idle) = (c.state(), c.idle());
    let online = kani::any();
    if c.set_online(online).is_ok() {
        assert_eq!(c.online(), online);
    }
    assert_eq!((c.state(), c.idle()), (state, idle));
    assert!(c.coherent());
}

/// From any state, preparing the wake controller keeps the plan and every
/// vote, and is refused unless the plan needs it.
#[kani::proof]
#[kani::unwind(3)]
fn preparation_keeps_the_state() {
    let timer = any_timer();
    let mut c = Controller::<_, 2, 2>::any([Some(&timer), None], CONFIG);
    let (idle, waiting, state) = (c.idle(), planned(&c), c.state());
    let ready = hw::hal::block_on(
        c.prepare_system(&NopHal, &mut Any, &mut Any, kani::any(), kani::any()),
        || unreachable!(),
    );
    if ready.is_ok() {
        assert_eq!(c.state(), State::Prepared);
    } else {
        assert!(c.state() == state || c.state() == State::Preparing);
    }
    assert_eq!((c.idle(), planned(&c)), (idle, waiting));
    assert!(c.coherent());
}
