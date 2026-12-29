//! Rings that interrupt each other, without the firmware's scheduler.
#![allow(clippy::many_single_char_names, reason = "as in the other test files")]
mod common;
use adreno_gen8::{
    Action, Capture, Completion, Controller, Error, Fault, Invalid, IrqHandle, Outcome, Preemption,
    StallsTerminated, Switch, Table, Taken, Verdict, Watchdog,
};
use adreno_gen8_model::{Injection, Model, Stream};
use common::*;
use core::time::Duration;
use gpu::Point;
use hw::time::{Instant, ms, us};
use std::collections::VecDeque;

struct Set<'a> {
    s: &'a World,
    gpu: Controller<Regs>,
    gmu: Gmu,
    q: Many,
    kernel: Table,
    switch: Switch<Regs>,
    irq: IrqHandle<Regs>,
    dog: Watchdog,
    done: Vec<Completion>,
    failed: bool,
    fault: Option<adreno_gen8::SmmuFault>,
}

fn cold(s: &World, how: Preemption) -> Set<'_> {
    let q = rings(s, how);
    let gmu = gmu(s);
    let kernel = space(s, q.globals(), 1, 0);
    let gpu = Controller::new(windows(&s.mmio()), config(), LEVEL);
    power_up(s, &gmu, kernel);
    Set {
        s,
        switch: gpu.switch(),
        irq: gpu.irq_handle(),
        dog: Watchdog::new(config().patience),
        gpu,
        gmu,
        q,
        kernel,
        done: Vec::new(),
        failed: false,
        fault: None,
    }
}
fn running(s: &World, how: Preemption) -> Set<'_> {
    let mut r = cold(s, how);
    r.start().unwrap();
    r.interrupt();
    r
}

impl Set<'_> {
    fn start(&mut self) -> adreno_gen8::Result<()> {
        let mut rest = Rest {
            s: self.s,
            refuse: None,
        };
        let (gmu, q) = (&mut self.gmu, &mut self.q);
        let f = self.gpu.start_rings(self.s, gmu, q, self.kernel, &mut rest);
        self.s.run_within(PATIENCE, f).expect("start ends")
    }
    fn space(&self, asid: u16) -> Table {
        space(self.s, self.q.globals(), asid, asid.into())
    }
    /// A stream of its own at the `n`th place.
    fn code(&self, to: Table, n: u64, c: &Stream) -> adreno_gen8::Stream {
        code(self.s, to, CODE + n * 0x1000, c)
    }
    fn submit(&mut self, level: usize, to: Table, c: &[adreno_gen8::Stream]) -> Point {
        let sent = self.q.submit(self.s, &self.switch, level, to, c);
        sent.unwrap()
    }
    fn drive(&mut self) -> adreno_gen8::Result<Option<Instant>> {
        let f = self.q.drive(self.s, &self.switch);
        self.s.run_within(PATIENCE, f).expect("drive ends")
    }
    fn interrupt(&mut self) {
        while let Some(f) = self.s.with_device(|m, _| m.take_fault()) {
            self.fault = Some(f);
        }
        while self.s.with_device(|m, _| m.core_line()) {
            match self.irq.take_irq().unwrap() {
                Taken::Irq(irq) => {
                    self.failed |= matches!(irq.action(), Action::Recover(_));
                }
                Taken::Fenced => self.s.advance(us(1)),
                Taken::Nothing => break,
            }
            self.collect();
        }
    }
    fn collect(&mut self) {
        while let Some(c) = self.q.poll(self.s) {
            self.done.push(c);
        }
    }
    /// Let time pass for this long, as an embedder does.
    fn spend(&mut self, time: Duration) {
        let end = self.s.now() + time;
        while self.s.now() < end {
            self.interrupt();
            self.drive().unwrap();
            self.s.advance(us(1));
        }
        self.interrupt();
    }
    /// Until nothing runs. `Err` says that the GPU hangs.
    fn settle(&mut self) -> adreno_gen8::Result<(), Option<Error>> {
        for _ in 0..20_000 {
            self.interrupt();
            if self.failed {
                return Err(None);
            }
            let change = self.drive().map_err(Some)?;
            self.collect();
            if self.q.outstanding() == 0 && change.is_none() {
                return Ok(());
            }
            let (now, gpu) = (self.s.now(), &self.gpu);
            let running = self.q.running(self.s);
            assert!(change.is_none() || running.is_none());
            if let Verdict::Hung(_) = self.dog.look(now, running, || gpu.progress()).unwrap() {
                return Err(None);
            }
            self.s.advance(us(3));
        }
        panic!("neither done nor hung");
    }
    fn halt(&mut self) -> Option<Capture> {
        let s = self.s;
        let capture = self.gpu.abort(s, &mut self.q).unwrap();
        s.with_device(|m, _| m.terminate());
        let f = self.gpu.suspend(s, StallsTerminated);
        let core = s.run_within(PATIENCE, f).unwrap().unwrap();
        if core.is_on() {
            s.with_device(Model::cut_core);
        }
        let f = self.gpu.sleep(s, core);
        s.run_within(PATIENCE, f).unwrap().unwrap();
        self.cut();
        capture
    }
    fn cut(&mut self) {
        self.s.with_device(Model::power_down);
        self.gpu.power_lost(self.s, &mut self.q);
    }
    fn again(&mut self) {
        power_up(self.s, &self.gmu, self.kernel);
        self.start().unwrap();
        self.q.replay(self.s, &self.switch, |_, _| true).unwrap();
        (self.failed, self.fault) = (false, None);
        self.interrupt();
    }
    fn recover(&mut self) -> Option<Point> {
        let base = self.halt().map(|c| c.base);
        let stalled = self.fault.filter(adreno_gen8::SmmuFault::is_stalled);
        let (why, table) = stalled.map_or((HANG, None), |f| (f.fault(), Some(f.ttbr0)));
        let guilty = self.q.settle(self.s, why, table, base).unwrap();
        self.again();
        guilty
    }
    fn down(&mut self) {
        let f = self.gpu.stop(self.s, &mut self.q);
        self.s.run_within(PATIENCE, f).unwrap().unwrap();
        let f = self.gpu.slumber(self.s, &mut self.gmu);
        self.s.run_within(PATIENCE, f).unwrap().unwrap();
        self.cut();
    }
    fn outcomes(&mut self) -> Vec<(Point, Outcome)> {
        self.done.drain(..).map(|c| (c.point, c.outcome)).collect()
    }
    fn changes(&self) -> u32 {
        self.s.with_device(|m, _| m.changes())
    }
    fn inject(&self, what: Injection) {
        self.s.with_device(|m, cx| m.inject(cx, what));
    }
    fn repair(&self) {
        self.s.with_device(|m, _| m.repair());
    }
}

/// `n` bins of 10 us, each of which draws a word; then one more.
fn long(n: u32, value: u32) -> Stream {
    let bin = |s: Stream, i| s.work(10_000).draw(DATA + u64::from(i) * 4, value + i);
    (0..n).fold(Stream::new().bin(DATA + 0x800, value), bin)
}
const OK: Outcome = Outcome::Done;

/// The urgent one does not wait for the long one, which then goes on where
/// it was.
#[test]
fn between_bins() {
    let s = world();
    let mut r = running(&s, HOW);
    let (a, b) = (r.space(0x10), r.space(0x11));
    let (mem_a, mem_b) = (map(&s, a, DATA, &[]), map(&s, b, DATA, &[]));
    let slow = r.code(a, 0, &long(50, 100));
    let slow = r.submit(2, a, &[slow]);
    r.spend(us(100));
    assert_eq!((r.q.level(), r.changes()), (2, 1));
    let quick = r.code(b, 0, &Stream::new().work(1000).draw(DATA, 7));
    let quick = r.submit(0, b, &[quick]);
    r.spend(us(60));
    assert_eq!(r.outcomes(), [(quick, OK)]);
    assert_eq!(words(&mem_b, 1), [7]);
    assert!(words(&mem_a, 50)[49] == 0, "the long one has not ended");
    r.settle().unwrap();
    assert_eq!(r.outcomes(), [(slow, OK)]);
    let want: Vec<u32> = (100..150).collect();
    assert_eq!(words(&mem_a, 50), want);
    assert_eq!(words(&mem_a, 0x201)[0x200], 100);
    assert_eq!(r.changes(), 3);
    clean(&s);
}

/// At level 0 it waits for the end of a submission, and no longer.
#[test]
fn between_submissions() {
    let s = world();
    let mut r = running(&s, Preemption { level: 0, ..HOW });
    let a = r.space(0x10);
    let _mem = map(&s, a, DATA, &[]);
    let one = r.code(a, 0, &long(10, 1));
    let two = r.code(a, 1, &long(10, 2));
    let one = r.submit(1, a, &[one]);
    let two = r.submit(1, a, &[two]);
    r.spend(us(30));
    let quick = r.submit(0, a, &[]);
    r.settle().unwrap();
    assert_eq!(r.outcomes(), [(one, OK), (quick, OK), (two, OK)]);
    clean(&s);
}

/// Three levels nest, and work comes in while the GPU changes.
#[test]
fn work_that_comes_during_a_change() {
    let s = world();
    let mut r = running(&s, HOW);
    let spaces = [0x10, 0x11, 0x12].map(|n| r.space(n));
    let mem = spaces.map(|t| map(&s, t, DATA, &[]));
    let mut points = [vec![], vec![], vec![]];
    for (n, level) in [2, 2, 1, 1, 0, 0, 2, 1].into_iter().enumerate() {
        let c = r.code(spaces[level], n as u64, &long(5, 1 + 10 * n as u32));
        points[level].push(r.submit(level, spaces[level], &[c]));
        // In the middle of the change.
        r.interrupt();
        let change = r.drive().unwrap();
        assert!(change.is_some() || level == r.q.level(), "{n}");
    }
    r.settle().unwrap();
    let done = r.outcomes();
    for (level, points) in points.iter().enumerate() {
        let mine = done.iter().filter(|(p, _)| p.timeline == 10 + level as u32);
        assert_eq!(mine.map(|(p, _)| *p).collect::<Vec<_>>(), *points);
    }
    let last = mem.map(|m| words(&m, 1)[0]);
    assert_eq!(last, [51, 71, 61]);
    // The most urgent ones first.
    assert_eq!(done[..2].iter().map(|d| d.0).collect::<Vec<_>>(), points[0]);
    clean(&s);
}

/// The core sleeps in between, and is woken for a change.
#[test]
fn out_of_a_collapse() {
    let s = world();
    let mut r = running(&s, HOW);
    let a = r.space(0x10);
    for level in [1, 0, 2, 2] {
        r.spend(ms(1));
        assert!(!s.with_device(|m, _| m.core_on()), "nothing keeps it on");
        let p = r.submit(level, a, &[]);
        r.settle().unwrap();
        assert_eq!(r.outcomes(), [(p, OK)]);
        assert_eq!(r.q.level(), level);
    }
    r.down();
    clean(&s);
}

/// After power-up nothing is left of what the records held.
#[test]
fn records_of_an_earlier_life() {
    let s = world();
    let mut r = running(&s, HOW);
    let a = r.space(0x10);
    for _ in 0..3 {
        for level in [2, 1, 0] {
            r.submit(level, a, &[]);
        }
        r.settle().unwrap();
        assert_eq!(r.outcomes().len(), 3);
        r.down();
        assert_eq!(r.drive(), Err(Invalid::Asleep.into()));
        assert!(!r.q.holds(a));
        r.again();
        assert_eq!(r.q.level(), 0);
    }
    clean(&s);
}

/// Nobody says that the change is done.
#[test]
fn a_lost_interrupt() {
    let s = world();
    let mut r = running(&s, HOW);
    let a = r.space(0x10);
    r.inject(Injection::DropInterrupts(100));
    let p = r.submit(1, a, &[]);
    let until = r.drive().unwrap().unwrap();
    s.advance(until.since(s.now()));
    assert_eq!(r.drive(), Ok(None));
    r.settle().unwrap();
    assert_eq!(r.outcomes(), [(p, OK)]);
    clean(&s);
}

/// The GPU does not leave the ring. The one that was in it pays.
#[test]
fn a_change_that_does_not_end() {
    let s = world();
    let mut r = running(&s, HOW);
    let a = r.space(0x10);
    let _mem = map(&s, a, DATA, &[]);
    let slow = r.code(a, 0, &long(1000, 1));
    let slow = r.submit(2, a, &[slow]);
    r.spend(us(30));
    r.inject(Injection::ChangeStuck);
    let quick = r.submit(0, a, &[]);
    let until = r.drive().unwrap().unwrap();
    assert_eq!(until.since(s.now()), ms(1));
    assert_eq!(r.drive(), Ok(Some(until)));
    let e = r.settle().unwrap_err().unwrap();
    assert_eq!(e, Fault::Preemption { level: 0 }.into());
    r.repair();
    assert_eq!(r.recover(), Some(slow));
    r.settle().unwrap();
    let mut all = r.outcomes();
    all.sort_by_key(|(p, _)| p.timeline);
    assert_eq!(all, [(quick, OK), (slow, Outcome::Failed(HANG))]);
    clean(&s);
}

/// The urgent one hangs. What it interrupted runs again from its start.
#[test]
fn a_hang_after_a_change() {
    for told in [true, false] {
        let s = world();
        let mut r = running(&s, HOW);
        let (a, b) = (r.space(0x10), r.space(0x11));
        let mem = map(&s, a, DATA, &[]);
        let slow = r.code(a, 0, &long(20, 1));
        let slow = r.submit(2, a, &[slow]);
        r.spend(us(50));
        let bad = r.code(b, 0, &Stream::new().hang());
        let bad = r.submit(0, b, &[bad]);
        let next = r.submit(0, b, &[]);
        if told {
            r.settle().unwrap_err();
            assert_eq!(r.q.level(), 0);
        } else {
            // It has changed, and the host has not looked.
            assert!(r.drive().unwrap().is_some());
            s.advance(us(100));
            assert_eq!(r.q.level(), 2);
        }
        assert_eq!(r.recover(), Some(bad));
        r.settle().unwrap();
        let ends = [(bad, Outcome::Failed(HANG)), (next, OK), (slow, OK)];
        assert_eq!(r.outcomes(), ends);
        assert_eq!(words(&mem, 20), (1..21).collect::<Vec<u32>>());
        clean(&s);
    }
}

/// The less urgent one hangs with a change under way: it cannot be left.
#[test]
fn a_hang_before_a_change() {
    let s = world();
    let mut r = running(&s, HOW);
    let a = r.space(0x10);
    let bad = r.code(a, 0, &Stream::new().hang());
    let bad = r.submit(1, a, &[bad]);
    r.spend(us(30));
    let quick = r.submit(0, a, &[]);
    r.settle().unwrap_err();
    assert_eq!(r.recover(), Some(bad));
    r.settle().unwrap();
    assert_eq!(r.outcomes(), [(bad, Outcome::Failed(HANG)), (quick, OK)]);
    clean(&s);
}

/// A page fault, with the space's name.
#[test]
fn a_page_fault_among_rings() {
    let s = world();
    let mut r = running(&s, HOW);
    let (a, b) = (r.space(0x10), r.space(0x11));
    let _mem = map(&s, a, DATA, &[]);
    let slow = r.code(a, 0, &long(20, 1));
    let slow = r.submit(2, a, &[slow]);
    r.spend(us(50));
    let bad = r.code(b, 0, &Stream::new().store(0x7000_0000, 1));
    let bad = r.submit(1, b, &[bad]);
    r.settle().unwrap_err();
    let f = r.fault.unwrap();
    assert_eq!(f.ttbr0, b.ttbr0);
    assert_eq!(r.recover(), Some(bad));
    r.settle().unwrap();
    assert_eq!(
        r.outcomes(),
        [(bad, Outcome::Failed(f.fault())), (slow, OK)]
    );
    clean(&s);
}

/// `drive` is dropped at each await, on a core that sleeps.
#[test]
fn a_drive_that_is_dropped() {
    let mut most = 0;
    for n in 1.. {
        let s = world();
        let mut r = running(&s, HOW);
        let a = r.space(0x10);
        r.spend(ms(1));
        let one = r.submit(1, a, &[]);
        let done = cut(&s, r.q.drive(&s, &r.switch), n).is_some();
        // Something else is more urgent by now.
        let two = r.submit(0, a, &[]);
        r.settle().unwrap();
        let mut all = r.outcomes();
        all.sort_by_key(|(p, _)| p.timeline);
        assert_eq!(all, [(two, OK), (one, OK)]);
        r.spend(ms(1));
        assert!(!s.with_device(|m, _| m.core_on()));
        clean(&s);
        if done {
            most = n;
            break;
        }
    }
    assert!(most > 2, "{most}");
}

/// A ring that has run dry is still in its table.
#[test]
fn a_table_that_a_ring_was_left_in() {
    let s = world();
    let mut r = running(&s, HOW);
    let (a, b) = (r.space(0x10), r.space(0x11));
    r.submit(1, a, &[]);
    r.settle().unwrap();
    r.submit(0, b, &[]);
    r.settle().unwrap();
    assert!(r.q.holds(a) && r.q.holds(b));
    r.submit(1, r.kernel, &[]);
    r.settle().unwrap();
    assert!(!r.q.holds(a) && r.q.holds(b));
    s.with_device(|m, _| m.maps.retire(a.ttbr0));
    r.submit(0, b, &[]);
    r.submit(1, b, &[]);
    r.settle().unwrap();
    assert_eq!(r.outcomes().len(), 5);
    clean(&s);
}

#[test]
fn what_is_refused() {
    let s = world();
    let mut r = cold(&s, HOW);
    let submit =
        |r: &mut Set<'_>, level| r.q.submit(&s, &r.switch, level, r.kernel, &[]).map(|_| ());
    assert_eq!(submit(&mut r, 0), Err(Invalid::Asleep.into()));
    assert_eq!(r.drive(), Err(Invalid::Asleep.into()));
    r.start().unwrap();
    r.interrupt();
    assert_eq!(submit(&mut r, 3), Err(Invalid::Priority(3).into()));
    for _ in 0..6 {
        submit(&mut r, 1).unwrap();
    }
    assert_eq!(submit(&mut r, 1), Err(Invalid::Full.into()));
    let f = r.gpu.stop(&s, &mut r.q);
    assert_eq!(
        s.run_within(PATIENCE, f).unwrap(),
        Err(Invalid::Busy.into())
    );
    r.settle().unwrap();
    assert_eq!(r.outcomes().len(), 6);
    let p = r.submit(2, r.kernel, &[]);
    assert_eq!(r.q.is_done(p), Some(false));
    r.settle().unwrap();
    assert_eq!(r.q.is_done(p), Some(true));
    assert_eq!(r.q.is_done(Point { timeline: 9, ..p }), None);
    clean(&s);
}

/// The device leaves at each register access of a change.
#[test]
fn a_device_that_leaves() {
    let s = world();
    let mut r = running(&s, HOW);
    let a = r.space(0x10);
    r.submit(1, a, &[]);
    s.with_device(|m, _| m.vanish());
    assert_eq!(r.drive(), Err(Error::Gone));
    let s = world();
    let mut r = running(&s, HOW);
    let a = r.space(0x10);
    r.submit(1, a, &[]);
    assert!(r.drive().unwrap().is_some());
    s.with_device(|m, _| m.vanish());
    assert_eq!(r.drive(), Err(Error::Gone));
}

/// xorshift64
struct Dice(u64);
impl Dice {
    fn roll(&mut self, n: u64) -> u64 {
        self.0 ^= self.0 << 13;
        self.0 ^= self.0 >> 7;
        self.0 ^= self.0 << 17;
        self.0 % n
    }
}

struct Job {
    point: Point,
    slot: usize,
    value: u32,
    good: bool,
}

/// Work of all levels at any time, with stops at any moment. Each level
/// keeps its order, and memory ends as if each had run alone.
fn day(seed: u64) -> [usize; 4] {
    let s = quick();
    let mut d = Dice(seed * 0x9e37_79b9 + 1);
    let how = Preemption {
        level: d.roll(2) as u8,
        ..HOW
    };
    let mut r = running(&s, how);
    let spaces = [0x10, 0x11, 0x12].map(|n| r.space(n));
    let mem = spaces.map(|t| map(&s, t, DATA, &[]));
    let mut jobs = [(); LEVELS].map(|()| VecDeque::<Job>::new());
    let mut expect = [[0u32; 16]; LEVELS];
    let mut count = [0; 4];
    for n in 0..120u32 {
        let level = d.roll(LEVELS as u64) as usize;
        match d.roll(10) {
            0..=4 if jobs[level].len() < 6 => {
                // Each level writes to a third of any space, in its order.
                let (slot, value) = (d.roll(16) as usize, n + 1);
                let to = spaces[d.roll(3) as usize];
                let at = |t: usize| DATA + (level * 16 + t) as u64 * 4;
                let mut c = Stream::new().binning(d.roll(4000) as u32);
                for _ in 0..d.roll(5) {
                    c = c.work(d.roll(4000) as u32);
                }
                let good = d.roll(15) != 0;
                c = if good {
                    c.draw(at(slot), value)
                } else {
                    c.hang()
                };
                let c = r.code(to, u64::from(n), &c);
                let point = r.submit(level, to, &[c]);
                jobs[level].push_back(Job {
                    point,
                    slot,
                    value,
                    good,
                });
            }
            5 | 6 => s.advance(Duration::from_nanos(d.roll(5000))),
            7 => s.advance(us(d.roll(600))),
            8 => r.inject(Injection::DropInterrupts(1)),
            _ if d.roll(6) == 0 => {
                r.recover();
                count[2] += 1;
            }
            _ => {}
        }
        if d.roll(2) == 0 {
            r.interrupt();
            if !r.failed {
                r.drive().unwrap();
            }
        }
        let all = d.roll(8) == 0 || n == 119;
        if all || r.failed {
            let mut left = 20;
            while r.settle().is_err() {
                r.recover();
                count[2] += 1;
                left -= 1;
                assert!(left > 0, "{seed}: it never ends");
            }
            assert_eq!(r.q.outstanding(), 0);
        }
        for (point, outcome) in r.outcomes() {
            let level = point.timeline as usize - 10;
            let job = jobs[level].pop_front().unwrap();
            assert_eq!(point, job.point);
            match outcome {
                Outcome::Done => {
                    assert!(job.good);
                    expect[level][job.slot] = job.value;
                    count[0] += 1;
                }
                Outcome::Failed(_) => {
                    // It got to its draw or not.
                    let now = mem.iter().map(|m| words(m, 48)[level * 16 + job.slot]);
                    if now.max() == Some(job.value) {
                        expect[level][job.slot] = job.value;
                    }
                    count[1] += 1;
                }
                Outcome::Dropped => panic!("{seed}: dropped"),
            }
        }
        if all {
            for (level, want) in expect.iter().enumerate() {
                for (slot, want) in want.iter().enumerate() {
                    let have = mem.iter().map(|m| words(m, 48)[level * 16 + slot]).max();
                    assert_eq!(have, Some(*want), "{seed} at {n}: {level} {slot}");
                }
            }
        }
        clean(&s);
    }
    count[3] += r.changes() as usize;
    count
}

#[test]
fn random_levels_match_the_oracle() {
    let mut sum = [0; 4];
    for seed in 1..=24 {
        for (s, n) in sum.iter_mut().zip(day(seed)) {
            *s += n;
        }
    }
    eprintln!("{sum:?} jobs done, jobs failed, recoveries, changes");
    assert!(sum[0] > 500 && sum[1] > 20 && sum[3] > 500, "{sum:?}");
}

/// The steps of the ladder that only rings have, dropped at every await.
#[test]
fn a_start_that_is_dropped() {
    let mut most = 0;
    for n in 1.. {
        let s = quick();
        let mut r = cold(&s, HOW);
        let mut rest = Rest {
            s: &s,
            refuse: None,
        };
        let f = r
            .gpu
            .start_rings(&s, &mut r.gmu, &mut r.q, r.kernel, &mut rest);
        let done = cut(&s, f, n).map(Result::unwrap);
        if r.gpu.abort(&s, &mut r.q).is_ok() {
            let f = r.gpu.suspend(&s, StallsTerminated);
            let core = s.run_within(PATIENCE, f).unwrap().unwrap();
            if core.is_on() {
                s.with_device(Model::cut_core);
            }
            let f = r.gpu.sleep(&s, core);
            s.run_within(PATIENCE, f).unwrap().unwrap();
        }
        r.cut();
        assert_eq!(r.q.settle(&s, HANG, None, None), Ok(None));
        r.again();
        r.submit(1, r.kernel, &[]);
        r.settle().unwrap();
        assert_eq!(r.outcomes().len(), 1);
        clean(&s);
        if done.is_some() {
            most = n;
            break;
        }
    }
    assert!(most > 20, "{most}");
}

/// Work has ended and the host has not yet seen that the change has.
#[test]
fn a_stop_during_a_change() {
    let s = world();
    let mut r = running(&s, HOW);
    let a = r.space(0x10);
    let one = r.submit(1, a, &[]);
    assert!(r.drive().unwrap().is_some());
    s.advance(us(100));
    r.collect();
    assert_eq!((r.outcomes(), r.q.outstanding()), (vec![(one, OK)], 0));
    let f = r.gpu.stop(&s, &mut r.q);
    let busy = Err(Invalid::Busy.into());
    assert_eq!(s.run_within(PATIENCE, f).unwrap(), busy);
    r.settle().unwrap();
    r.down();
    clean(&s);
}

/// The first of one ring is not the first of another.
#[test]
fn numbers_for_the_watchdog() {
    let s = world();
    let mut r = running(&s, HOW);
    let a = r.space(0x10);
    let _mem = map(&s, a, DATA, &[]);
    let c = r.code(a, 0, &long(10, 1));
    let mut seen = Vec::new();
    for level in [2, 1, 0] {
        r.submit(level, a, &[c]);
        r.spend(us(25));
        seen.push(r.q.running(&s).unwrap());
    }
    seen.sort_unstable();
    seen.dedup();
    assert_eq!(seen.len(), 3);
    r.settle().unwrap();
    clean(&s);
}
