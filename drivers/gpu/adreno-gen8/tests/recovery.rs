//! Recovery at every moment, and cancellation at every await.
#![allow(clippy::many_single_char_names, reason = "as in the other test files")]
mod common;
use adreno_gen8::{Error, Invalid, Outcome, Table, Verdict, Wait};
use adreno_gen8_model::{Injection, Model, Stream};
use common::*;
use core::future::{Future, poll_fn};
use core::task::Poll;
use core::time::Duration;
use gpu::{Point, Scope};
use hw::time::us;

/// Poll `f` up to `n` times, then drop it.
fn cut<T>(s: &World, f: impl Future<Output = T>, n: usize) -> Option<T> {
    let mut left = n;
    let mut f = Box::pin(f);
    let f = poll_fn(move |cx| match f.as_mut().poll(cx) {
        Poll::Ready(v) => Poll::Ready(Some(v)),
        Poll::Pending if left <= 1 => Poll::Ready(None),
        Poll::Pending => {
            left -= 1;
            Poll::Pending
        }
    });
    s.run_within(PATIENCE, f).expect("it ends")
}

/// What an embedder does when it does not know what state things are in.
fn rescue(r: &mut Rig<'_>) {
    match r.gpu.abort(r.s, &mut r.q) {
        Ok(_) => r.suspend(),
        Err(e) => {
            assert_eq!(e, Invalid::Asleep.into());
            r.cut();
        }
    }
    r.q.settle(r.s, HANG, None).unwrap();
    r.again(|_, _| true);
}

/// Jobs that show if they run twice or not at all: each has a word of its
/// own, which this side clears once the job is known to be done.
struct Chain {
    out: Dma,
    a: Table,
    points: Vec<Point>,
}
impl Chain {
    fn new(r: &Rig<'_>) -> Self {
        let a = r.space(0x10, 7);
        Self {
            out: r.map(a, DATA),
            a,
            points: Vec::new(),
        }
    }
    fn link(&mut self, r: &mut Rig<'_>, end: impl FnOnce(Stream) -> Stream) {
        let n = self.points.len() as u32;
        let job = Stream::new()
            .binning(300)
            .bin(DATA + 0x800 + u64::from(n) * 4, n + 1)
            .work(400);
        let job = end(job).draw(DATA + u64::from(n) * 4, n + 1);
        let job = r.code(self.a, CODE + u64::from(n) * 0x1000, &job);
        // Every second one in another space, so that there are switches.
        let to = if n % 2 == 1 {
            r.space(0x20 + n as u16, n)
        } else {
            self.a
        };
        let job = if n % 2 == 1 { vec![] } else { vec![job] };
        self.points.push(r.submit(to, &job));
    }
    /// Check `outcomes`, and return how many failed.
    fn check(&self, outcomes: &[(Point, Outcome)]) -> usize {
        let points: Vec<Point> = outcomes.iter().map(|o| o.0).collect();
        assert_eq!(points, self.points);
        let out = words(&self.out, 0x300);
        let mut failed = 0;
        for (n, (_, o)) in (0..).zip(outcomes) {
            let want = if n % 2 == 1 { 0 } else { n as u32 + 1 };
            match o {
                Outcome::Done => assert_eq!((out[n], out[0x200 + n]), (want, want), "{n}"),
                Outcome::Failed(f) => {
                    assert_eq!(*f, HANG);
                    failed += 1;
                }
                Outcome::Dropped => assert_eq!(out[n], 0),
            }
        }
        failed
    }
}

/// The host decides to recover at any moment, for no reason. One submission
/// at most pays for it.
#[test]
fn at_every_moment() {
    let (mut paid, mut spared) = (0, 0);
    for t in 0..150u64 {
        let s = quick();
        let mut r = bring_up(&s);
        let mut c = Chain::new(&r);
        for _ in 0..6 {
            c.link(&mut r, |j| j);
        }
        s.advance(Duration::from_nanos(t * 80));
        // Half of the time nobody has looked at the interrupts.
        if t % 2 == 0 {
            r.interrupt();
        }
        r.recover(HANG, None, |_, _| true);
        r.settle().unwrap();
        r.collect();
        let all = r.outcomes();
        match c.check(&all) {
            0 => spared += 1,
            1 => paid += 1,
            n => panic!("{n} failed at {t}"),
        }
        r.clean();
    }
    eprintln!("{paid} recoveries cost a submission, {spared} did not");
    assert!(paid > 20 && spared > 10, "{paid} {spared}");
}

/// No submission that never began is lost, and none that ended runs again.
#[test]
fn nothing_runs_twice() {
    let s = world();
    let mut r = bring_up(&s);
    let a = r.space(0x10, 7);
    let out = r.map(a, DATA);
    let first = r.code(a, CODE, &Stream::new().draw(DATA, 1));
    let hang = r.code(a, CODE + 0x1000, &Stream::new().hang());
    let third = r.code(a, CODE + 0x2000, &Stream::new().draw(DATA + 4, 3));
    r.submit(a, &[first]);
    r.submit(a, &[hang]);
    r.submit(a, &[third]);
    r.settle().unwrap_err();
    assert_eq!(words(&out, 2), [1, 0]);
    // The GPU owns the memory again, with zeros in it.
    let mut own = out;
    hw::DmaBuffer::zero(&mut own, 0, 8);
    hw::DmaBuffer::sync_for_device(&own, 0, 8);
    r.recover(HANG, None, |_, _| true);
    r.settle().unwrap();
    assert_eq!(words(&own, 2), [0, 3]);
    let ends: Vec<_> = r.outcomes().iter().map(|o| o.1).collect();
    assert_eq!(ends, [Outcome::Done, Outcome::Failed(HANG), Outcome::Done]);
    r.clean();
}

#[test]
fn one_hang_after_another() {
    let s = world();
    let mut r = bring_up(&s);
    let mut c = Chain::new(&r);
    for n in 0..8 {
        c.link(&mut r, |j| if n % 4 == 2 { j.spin() } else { j });
    }
    let mut recoveries = 0;
    while let Err(seqno) = r.settle() {
        assert_eq!(Some(seqno), r.q.running(&s));
        r.recover(HANG, None, |_, _| true);
        recoveries += 1;
    }
    assert_eq!(recoveries, 2);
    let all = r.outcomes();
    assert_eq!(c.check(&all), 2);
    r.clean();
}

/// A space that is gone by the time of the replay.
#[test]
fn what_is_dropped() {
    let s = world();
    let mut r = bring_up(&s);
    let (a, b) = (r.space(0x10, 7), r.space(0x11, 8));
    let hang = r.code(a, CODE, &Stream::new().hang());
    r.submit(a, &[hang]);
    r.submit(b, &[]);
    r.submit(a, &[]);
    r.settle().unwrap_err();
    assert!(r.q.holds(b));
    r.gpu.abort(&s, &mut r.q).unwrap();
    r.suspend();
    r.q.settle(&s, HANG, None).unwrap();
    s.with_device(|m, _| m.maps.retire(b.ttbr0));
    r.again(|_, t| t != b);
    r.settle().unwrap();
    r.collect();
    let ends: Vec<_> = r.outcomes().iter().map(|o| o.1).collect();
    assert_eq!(
        ends,
        [Outcome::Failed(HANG), Outcome::Dropped, Outcome::Done]
    );
    assert!(!r.q.holds(b));
    r.clean();
}

/// A table may go once `holds` says so, whatever the GPU still has to read.
#[test]
fn a_table_goes_away() {
    let s = world();
    let mut r = bring_up(&s);
    for n in 0..20u16 {
        let (a, b) = (r.space(0x100 + n, 7), r.space(0x200 + n, 8));
        let work = r.code(a, CODE, &Stream::new().work(2000));
        r.submit(a, &[work]);
        assert!(r.q.holds(a));
        r.submit(b, &[]);
        while r.q.holds(a) {
            s.advance(us(1));
            r.collect();
        }
        s.with_device(|m, _| m.maps.retire(a.ttbr0));
        r.settle().unwrap();
    }
    r.clean();
}

/// A lost interrupt costs time and nothing else.
#[test]
fn lost_interrupts() {
    let s = world();
    let mut r = bring_up(&s);
    let mut c = Chain::new(&r);
    r.inject(Injection::DropInterrupts(100));
    for _ in 0..4 {
        c.link(&mut r, |j| j);
    }
    r.settle().unwrap();
    assert_eq!(r.outcomes(), []);
    let running = r.q.running(&s);
    let look = r.dog.look(s.now(), running, || r.gpu.progress());
    assert_eq!(look, Ok(Verdict::Idle));
    r.collect();
    let all = r.outcomes();
    assert_eq!(c.check(&all), 0);
    r.clean();
}

/// The firmware crashes: with work running, between two pieces of work, and
/// before the write pointer is through.
#[test]
fn a_crash_of_the_gmu() {
    for wait in [0, 1, 1000] {
        let s = world();
        let mut r = bring_up(&s);
        let mut c = Chain::new(&r);
        c.link(&mut r, |j| j.work(20_000));
        c.link(&mut r, |j| j);
        s.advance(us(wait));
        r.interrupt();
        // Long enough to collapse, once the interrupt is served.
        s.advance(us(wait));
        r.inject(Injection::Assert);
        let sent = r.q.submit(&s, &r.bell, c.a, &[]).unwrap();
        c.points.push(sent.point);
        if wait == 1000 {
            assert!(!sent.delivered);
            assert!(matches!(
                r.flush(),
                Err(Error::Timeout {
                    waiting_for: Wait::Doorbell,
                    ..
                })
            ));
        }
        let irq = r.irq.take_gmu_irq().unwrap().unwrap();
        let fault = irq.fault().unwrap();
        assert_eq!(fault.scope, Scope::Device);
        // Requests see it too.
        let f = r.gpu.set_level(&s, &mut r.gmu, Some(0), None, None);
        let e = s.run_within(PATIENCE, f).unwrap().unwrap_err();
        assert!(
            matches!(e, Error::Device(adreno_gen8::Fault::GmuReset { .. })),
            "{e:?}"
        );
        r.recover(HANG, None, |_, _| true);
        r.settle().unwrap();
        r.collect();
        let all = r.outcomes();
        assert_eq!(all.len(), 3);
        assert_eq!(all[2].1, Outcome::Done);
        r.clean();
    }
}

/// The GPU does not come back at first. What waited still runs once.
#[test]
fn a_recovery_that_fails_at_first() {
    for what in [Injection::NoBoot, Injection::CoreStuck, Injection::CpStuck] {
        let s = world();
        let mut r = bring_up(&s);
        let mut c = Chain::new(&r);
        c.link(&mut r, Stream::hang);
        c.link(&mut r, |j| j);
        c.link(&mut r, |j| j);
        r.settle().unwrap_err();
        r.gpu.abort(&s, &mut r.q).unwrap();
        r.suspend();
        r.q.settle(&s, HANG, None).unwrap();
        for _ in 0..2 {
            power_up(&s, &r.gmu, r.kernel);
            r.inject(what);
            r.start().unwrap_err();
            assert_eq!(
                r.q.replay(&s, &r.bell, |_, _| true),
                Err(Invalid::Asleep.into())
            );
            s.with_device(|m, _| m.repair());
            r.gpu.abort(&s, &mut r.q).unwrap();
            r.suspend();
            assert_eq!(r.q.settle(&s, HANG, None), Ok(None));
        }
        r.again(|_, _| true);
        r.settle().unwrap();
        let all = r.outcomes();
        assert_eq!(c.check(&all), 1);
        r.clean();
    }
}

/// Every step is dropped at every await, and the way out is always the
/// same.
#[test]
fn cancelled_anywhere() {
    let mut points = [0; 4];
    for (step, most) in points.iter_mut().enumerate() {
        for n in 1.. {
            let s = quick();
            let mut r = if step == 0 { cold(&s) } else { bring_up(&s) };
            let mut rest = Rest {
                s: &s,
                refuse: None,
            };
            let done = match step {
                0 => {
                    let f = r.gpu.start(&s, &mut r.gmu, &mut r.q, r.kernel, &mut rest);
                    cut(&s, f, n).map(Result::unwrap)
                }
                1 => cut(&s, r.gpu.stop(&s, &mut r.q), n).map(Result::unwrap),
                2 => {
                    let f = r.gpu.stop(&s, &mut r.q);
                    s.run_within(PATIENCE, f).unwrap().unwrap();
                    cut(&s, r.gpu.slumber(&s, &mut r.gmu), n).map(Result::unwrap)
                }
                _ => {
                    let f = r.gpu.set_level(&s, &mut r.gmu, Some(0), None, None);
                    cut(&s, f, n).map(Result::unwrap)
                }
            };
            rescue(&mut r);
            let a = r.space(0x10, 7);
            r.submit(a, &[]);
            r.settle().unwrap();
            r.down().unwrap();
            r.clean();
            if done.is_some() {
                *most = n;
                break;
            }
        }
    }
    eprintln!("awaits of start, stop, slumber, set_level: {points:?}");
    assert!(
        points[0] > 20 && points[1..].iter().all(|n| *n > 1),
        "{points:?}"
    );
}

/// A dropped `flush` loses nothing: the next one repeats the write.
#[test]
fn a_flush_that_is_dropped() {
    let s = world();
    let mut r = bring_up(&s);
    let a = r.space(0x10, 7);
    s.advance(us(1000));
    let sent = r.q.submit(&s, &r.bell, a, &[]).unwrap();
    assert!(!sent.delivered);
    assert!(cut(&s, r.q.flush(&s, &r.bell), 1).is_none());
    r.flush().unwrap();
    r.settle().unwrap();
    assert_eq!(r.outcomes(), [(sent.point, Outcome::Done)]);
    r.clean();
}

/// Power goes without warning.
#[test]
fn power_goes_away() {
    let s = world();
    let mut r = bring_up(&s);
    let mut c = Chain::new(&r);
    for _ in 0..3 {
        c.link(&mut r, |j| j);
    }
    s.advance(us(1));
    s.with_device(Model::power_down);
    let _ = s.with_device(|m, _| m.take_violations());
    r.gpu.power_lost(&s, &mut r.q);
    r.q.settle(&s, HANG, None).unwrap();
    // The votes outlive it; a cold resource controller is awake.
    r.again(|_, _| true);
    r.settle().unwrap();
    let all = r.outcomes();
    assert!(c.check(&all) <= 1);
    r.clean();
}

/// Start marks that make no sense convict nobody.
#[test]
fn start_marks_of_nonsense() {
    let s = world();
    let mut r = bring_up(&s);
    let a = r.space(0x10, 7);
    let out = r.map(a, DATA);
    let work = r.code(a, CODE, &Stream::new().work(400_000).draw(DATA, 5));
    let p = r.submit(a, &[work]);
    s.advance(us(100));
    r.gpu.abort(&s, &mut r.q).unwrap();
    r.suspend();
    let shared = r.q.globals().nth(1).unwrap().pa;
    s.with_bus(|b| {
        b.write_u32_le(shared.offset(0x80), 0xdead_beef);
        b.write_u32_le(shared.offset(0x180), 0xdead_beef);
    });
    assert_eq!(r.q.settle(&s, HANG, None), Ok(None));
    r.again(|_, _| true);
    r.settle().unwrap();
    assert_eq!(r.outcomes(), [(p, Outcome::Done)]);
    assert_eq!(words(&out, 1), [5]);
    r.clean();
}
