//! Recovery at every moment, and cancellation at every await.
mod common;
use adreno::{Invalid, Outcome, StallsTerminated, State};
use adreno_model::{Injection, Model, Resume, Stream, Violation};
use common::*;
use core::future::{Future, poll_fn};
use core::task::Poll;
use gpu::Point;
use hw::time::us;

/// Poll `f` up to `n` times, then drop it.
fn cut<T>(s: &World, f: impl Future<Output = T>, n: usize) -> Option<T> {
    let mut left = n;
    let mut f = Box::pin(f);
    s.run(poll_fn(move |cx| match f.as_mut().poll(cx) {
        Poll::Ready(v) => Poll::Ready(Some(v)),
        Poll::Pending if left <= 1 => Poll::Ready(None),
        Poll::Pending => {
            left -= 1;
            Poll::Pending
        }
    }))
}

/// What an embedder does when it does not know what state things are in.
fn rescue(r: &mut Rig<'_>) {
    match r.gpu.abort(r.s, &mut r.q) {
        Ok(_) => r.down(),
        Err(e) => {
            assert_eq!(e, Invalid::Asleep.into());
            r.s.with_device(|m, _| m.mmu.resume(Resume::Terminate));
            r.s.with_device(Model::power_down);
            r.gpu.power_lost(r.s, &mut r.q);
        }
    }
    r.q.settle(r.s, HANG, None).unwrap();
    power_up(r.s, r.kernel.table());
    r.start().unwrap();
    r.q.replay(r.s, &r.bell, |_, _| true).unwrap();
}

/// Jobs that show if they run twice: each notes the number the one before
/// left and then leaves its own.
struct Chain {
    last: Dma,
    notes: Dma,
    a: User,
    points: Vec<Point>,
}
impl Chain {
    const LAST: u64 = DATA;
    const NOTES: u64 = DATA + 0x1000;
    fn new(r: &mut Rig<'_>) -> Self {
        let mut a = space(r.s, &r.q, 0x10, 7);
        Self {
            last: r.map(&mut a, Self::LAST, &[]),
            notes: r.map(&mut a, Self::NOTES, &[]),
            a,
            points: Vec::new(),
        }
    }
    fn link(&mut self, r: &mut Rig<'_>, end: impl FnOnce(Stream) -> Stream) {
        let n = self.points.len() as u64 + 1;
        let job = Stream::new()
            .copy(Self::NOTES + n * 4, Self::LAST)
            .wait_idle()
            .write(Self::LAST, &[n as u32])
            .wait_idle()
            .nop(20);
        let job = r.code(&mut self.a, CODE + n * 0x1000, &end(job));
        // An empty one for every second, so that there are switches too.
        let to = self.a.table();
        self.points.push(r.submit(to, &[job]));
    }
    /// Check `outcomes`; those in `failed` may have run in part.
    fn check(&self, outcomes: &[(Point, Outcome)]) -> usize {
        let points: Vec<Point> = outcomes.iter().map(|o| o.0).collect();
        assert_eq!(points, self.points);
        let notes = words(&self.notes, self.points.len() + 1);
        let mut failed = 0;
        let mut before = vec![0u32];
        for (n, (_, o)) in (1u32..).zip(outcomes) {
            match o {
                Outcome::Done => {
                    assert!(before.contains(&notes[n as usize]), "{n}: {notes:?}");
                    before = vec![n];
                }
                Outcome::Failed(f) => {
                    assert_eq!(*f, HANG);
                    failed += 1;
                    before.push(n);
                }
                Outcome::Dropped => {}
            }
        }
        assert!(before.contains(&words(&self.last, 1)[0]));
        failed
    }
}

/// The host decides to recover at any moment, for no reason. One submission
/// at most pays for it, and no other runs twice or not at all.
#[test]
fn at_every_moment() {
    let mut paid = 0;
    let mut spared = 0;
    for t in 0..160u64 {
        let s = world();
        let mut r = bring_up(&s);
        let mut c = Chain::new(&mut r);
        for _ in 0..5 {
            c.link(&mut r, |j| j);
        }
        s.advance(core::time::Duration::from_nanos(t * 1500));
        // Half of the time nobody has looked at the interrupts.
        if t % 2 == 0 {
            r.interrupt();
        }
        r.recover(HANG, None, |_, _| true);
        r.settle().unwrap();
        let all = r.outcomes();
        match c.check(&all) {
            0 => spared += 1,
            1 => paid += 1,
            n => panic!("{n} failed at {t}"),
        }
        r.clean();
    }
    eprintln!("{paid} recoveries cost a submission, {spared} did not");
    assert!(paid > 20 && spared > 20, "{paid} {spared}");
}

#[test]
fn one_hang_after_another() {
    let s = world();
    let mut r = bring_up(&s);
    let mut c = Chain::new(&mut r);
    for n in 0..8 {
        c.link(&mut r, |j| if n % 3 == 1 { j.stall() } else { j });
    }
    let mut recoveries = 0;
    while let Err(seqno) = r.settle() {
        assert_eq!(Some(seqno), r.q.running());
        r.recover(HANG, None, |_, _| true);
        recoveries += 1;
    }
    assert_eq!(recoveries, 3);
    let all = r.outcomes();
    assert_eq!(c.check(&all), 3);
    r.clean();
}

/// The GPU does not come back at first. What waited still runs once.
#[test]
fn a_recovery_that_fails_at_first() {
    let stuck = [
        Injection::SptpracStuck,
        Injection::MicrocodeDead,
        Injection::SecureStuck,
    ];
    for what in stuck {
        let s = world();
        let mut r = bring_up(&s);
        let mut c = Chain::new(&mut r);
        c.link(&mut r, Stream::stall);
        c.link(&mut r, |j| j);
        c.link(&mut r, |j| j);
        r.settle().unwrap_err();
        r.gpu.abort(&s, &mut r.q).unwrap();
        r.down();
        r.q.settle(&s, HANG, None).unwrap();
        for _ in 0..2 {
            power_up(&s, r.kernel.table());
            r.inject(what);
            r.start().unwrap_err();
            assert_eq!(r.gpu.state(), State::Unsettled);
            assert_eq!(
                r.q.replay(&s, &r.bell, |_, _| true),
                Err(Invalid::Asleep.into())
            );
            s.with_device(|m, _| m.repair());
            r.gpu.abort(&s, &mut r.q).unwrap();
            r.down();
            r.q.settle(&s, HANG, None).unwrap();
        }
        if what == Injection::SecureStuck {
            // What this injection is.
            let seen = s.with_device(|m, _| m.take_violations());
            assert_eq!(seen, [Violation::StillSecure]);
        }
        power_up(&s, r.kernel.table());
        r.start().unwrap();
        // No new work ahead of the old.
        let kernel = r.kernel.table();
        assert_eq!(
            r.q.submit(&s, &r.bell, kernel, &[]),
            Err(Invalid::Replay.into())
        );
        r.q.replay(&s, &r.bell, |_, _| true).unwrap();
        r.settle().unwrap();
        let all = r.outcomes();
        assert_eq!(c.check(&all), 1);
        r.clean();
    }
}

/// A process dies while the GPU is down. Its memory can go at once, and its
/// submissions are reported without having run.
#[test]
fn a_space_that_is_gone() {
    let s = world();
    let mut r = bring_up(&s);
    let mut a = space(&s, &r.q, 0x10, 7);
    let mut b = space(&s, &r.q, 0x11, 8);
    let (left, right) = (r.map(&mut a, DATA, &[]), r.map(&mut b, DATA, &[]));
    let hang = r.code(&mut a, CODE, &Stream::new().stall());
    let lost = r.code(&mut b, CODE, &Stream::new().shade(DATA, 1, 1));
    let kept = r.code(&mut a, CODE + 0x1000, &Stream::new().shade(DATA, 1, 2));
    let points = [
        r.submit(a.table(), &[hang]),
        r.submit(b.table(), &[lost]),
        r.submit(a.table(), &[kept]),
    ];
    r.settle().unwrap_err();
    let dead = b.table();
    r.recover(HANG, None, |_, t| t != dead);
    // Nothing of it is left in the queue, so it can go before the rest ran.
    r.retire(b).map_err(|_| "held").unwrap();
    r.settle().unwrap();
    assert_eq!(
        r.outcomes(),
        [
            (points[0], Outcome::Failed(HANG)),
            (points[1], Outcome::Dropped),
            (points[2], Outcome::Done),
        ]
    );
    assert_eq!((words(&left, 1), words(&right, 1)), (vec![2], vec![0]));
    r.clean();
}

/// Run `step` on a rig prepared by `before`, dropping it at every await in
/// turn. Each time the GPU comes back and works.
fn everywhere(
    name: &str,
    before: impl Fn(&mut Rig<'_>),
    step: impl Fn(&mut Rig<'_>, usize) -> bool,
) {
    let mut n = 1;
    loop {
        let s = world();
        let mut r = cold(&s);
        before(&mut r);
        let finished = step(&mut r, n);
        if !finished {
            assert_ne!(r.gpu.state(), State::Running, "{name} at {n}");
            // Whatever was in the air lands.
            s.advance(us(n as u64 * 7 % 40));
        }
        rescue(&mut r);
        let mut c = Chain::new(&mut r);
        c.link(&mut r, |j| j);
        c.link(&mut r, |j| j);
        r.settle().unwrap();
        let all = r.outcomes();
        assert_eq!(c.check(&all), 0);
        r.clean();
        if finished {
            break;
        }
        n += 1;
    }
    eprintln!("{name}: {} awaits", n - 1);
    assert!(n > 1, "{name} never waits");
}

#[test]
fn cancelled_anywhere() {
    let up = |r: &mut Rig<'_>| r.start().unwrap();
    let halted = |r: &mut Rig<'_>| {
        r.start().unwrap();
        r.s.run(r.gpu.stop(r.s, &mut r.q)).unwrap();
    };
    everywhere(
        "start",
        |_| (),
        |r, n| {
            let mut world = Firmware {
                s: r.s,
                refuse: None,
            };
            let kernel = r.kernel.table();
            let f = r.gpu.start(r.s, &mut r.q, kernel, &mut world);
            cut(r.s, f, n).map(Result::unwrap).is_some()
        },
    );
    everywhere("halt", halted, |r, n| {
        let f = r.gpu.halt(r.s, StallsTerminated);
        cut(r.s, f, n).map(|v| drop(v.unwrap())).is_some()
    });
    everywhere("power_off", halted, |r, n| {
        let retain = r.s.run(r.gpu.halt(r.s, StallsTerminated)).unwrap();
        let f = r.gpu.power_off(r.s, retain);
        cut(r.s, f, n).map(Result::unwrap).is_some()
    });
    everywhere(
        "stop",
        |r| {
            up(r);
            // Still busy with the interrupt of the last submission.
            r.submit(r.kernel.table(), &[]);
            while r.q.outstanding() > 0 {
                r.collect();
                r.s.advance(core::time::Duration::from_nanos(20));
            }
            r.done.clear();
            r.actions.clear();
        },
        |r, n| {
            let f = r.gpu.stop(r.s, &mut r.q);
            cut(r.s, f, n).map(Result::unwrap).is_some()
        },
    );
}

/// The invalidation of released memory is cancelled. The memory stays the
/// space's until that is retired.
#[test]
fn a_cancelled_release() {
    let s = world();
    let mut r = bring_up(&s);
    let mut a = space(&s, &r.q, 0x10, 7);
    let old = r.map(&mut a, DATA, &[]);
    let job = r.code(&mut a, CODE, &Stream::new().shade(DATA, 1, 1));
    r.submit(a.table(), &[job]);
    r.settle().unwrap();
    let mut tlb = Tlb(&s);
    let f = a.release(&s, &mut tlb, DATA, 0x1000);
    assert!(cut(&s, f, 1).is_none());
    r.submit(r.kernel.table(), &[]);
    r.settle().unwrap();
    r.retire(a).map_err(|_| "held").unwrap();
    assert_eq!(words(&old, 1), [1]);
    r.clean();
}

/// One submission faults many times. The ones behind it are not blamed.
#[test]
fn many_faults_have_one_culprit() {
    let s = world();
    let mut r = bring_up(&s);
    let mut a = space(&s, &r.q, 0x10, 7);
    let bad = (1..5).fold(Stream::new(), |j, n| j.write(DATA + n * 0x1000, &[1]));
    let bad = r.code(&mut a, CODE, &bad);
    let good = r.code(&mut a, CODE + 0x1000, &Stream::new().nop(1));
    let points = [
        r.submit(a.table(), &[bad]),
        r.submit(a.table(), &[good]),
        r.submit(a.table(), &[good]),
    ];
    r.settle().unwrap();
    assert_eq!(r.faults.len(), 4);
    let first = r.faults[0].fault();
    assert_eq!(
        r.outcomes(),
        [
            (points[0], Outcome::Failed(first)),
            (points[1], Outcome::Done),
            (points[2], Outcome::Done),
        ]
    );
    r.clean();
}
