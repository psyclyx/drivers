//! The GPU stops, or the caller does, at any moment. What had finished stays
//! finished, what can go on goes on, and nothing happens twice.

#![allow(clippy::many_single_char_names)] // Groups are a, b and c.

mod common;

use common::*;
use gpu::{Cause, Scope};
use hw::DmaBuffer;
use hw::time::{ms, us};
use mali_csf::sched::{Class, Phase, Report};
use mali_csf::{Config, Error, Escalation, Rails, State, Wait};

/// Counts the jobs of a client that ran, from memory.
const COUNT: usize = 64;

/// Five groups on three slots and two address spaces, all with work that
/// must happen exactly once, one of them waiting for another.
fn busy() -> World {
    let cfg = Config {
        ping: ms(5),
        ..config()
    };
    let mut w = world_with(small(3, 2), &cfg).up();
    w.thorough = false;
    let classes = [
        Class::Medium,
        Class::Low,
        Class::High,
        Class::Medium,
        Class::Medium,
    ];
    let all = classes.map(|c| w.client(c));
    for (n, &c) in all.iter().enumerate() {
        w.submit(c, 0, &signal(SHARED + COUNT as u64, 1));
        let job = asm::Job {
            address: DATA,
            value: 1 + n as u32,
            micros: 40,
            fault: 0,
        };
        w.shade(c, 1, job);
        w.submit(c, 0, &signal(SHARED + COUNT as u64, 1));
        if n == 0 {
            w.submit(c, 0, &wait_above(COMMON, 3));
        } else {
            w.submit(c, 0, &signal(COMMON, 1));
        }
        w.submit(c, 0, &signal(SHARED + COUNT as u64, 1));
    }
    w
}

/// Every job ended once and in order, and memory agrees with what was said.
/// The number of groups that did not live to see the end.
fn check(w: &mut World) -> usize {
    let mut lost = 0;
    for i in 0..w.clients.len() {
        if w.clients[i].is_none() {
            continue;
        }
        let c = w.at(i);
        for q in 0..Q {
            let told: Vec<u64> = c.done.iter().filter(|d| d.0 == q).map(|d| d.1).collect();
            assert_eq!(told, (1..=c.issued[q]).collect::<Vec<_>>());
        }
        let well = |n: u64| c.done.contains(&(0, n, false));
        let counted = u32::from(well(1)) + u32::from(well(2)) + u32::from(well(4));
        let shaded = c.done.contains(&(1, 1, false));
        let ended = c.reports.iter().any(|r| matches!(r, Report::Ended(_)));
        let failed = c.done.iter().any(|d| d.2);
        // A job fails with a cause.
        assert!(ended || !failed, "{:?}", c.done);
        lost += usize::from(ended);
        let found = w.shared(i, COUNT);
        if ended {
            assert!((counted..=3).contains(&found));
        } else {
            assert_eq!(found, 3);
        }
        if shaded {
            assert_eq!(w.data(i, 0), 1 + i as u32);
        }
    }
    lost
}

/// Bring the GPU back, however often it takes.
fn revive(w: &mut World) {
    for _ in 0..3 {
        match w.recover() {
            Ok(Escalation::Done) => return,
            Ok(Escalation::CycleRails) => w.cycle_rails(),
            Err(e) => panic!("{e:?}"),
        }
    }
    panic!("beyond repair");
}

/// Nobody waits for a signal that died with its sender.
fn release_waiters(w: &mut World) {
    w.common.write_u64_le(0, 100);
    w.common.sync_for_device(0, 8);
    let _woken = w.c.signalled(&w.sim, &mut w.g, |_, _| None);
    w.seen.tick = true;
}

fn finish(mut w: World) -> usize {
    release_waiters(&mut w);
    w.drain();
    // Brings what shaders wrote out of the GPU's caches.
    w.suspend().unwrap();
    assert_eq!(w.resume(Rails::Kept), Ok(Escalation::Done));
    let lost = check(&mut w);
    // The GPU works, and gives everything back.
    let fresh = w.client(Class::Medium);
    w.submit(fresh, 0, &store(SHARED, 5));
    w.drain();
    assert_eq!(w.shared(fresh, 0), 5);
    for i in 0..w.clients.len() {
        if w.clients[i].is_some() {
            w.retire(i);
        }
    }
    w.clean();
    lost
}

/// The caller gives up on a GPU that is in fact fine: every group can be
/// saved, so every job is done, once.
#[test]
fn a_reset_at_any_time() {
    for n in 0..80 {
        let mut w = busy();
        w.until(us(20 * n), |_| false).unwrap();
        w.c.give_up(&w.sim);
        revive(&mut w);
        assert_eq!(finish(w), 0, "after {n}");
    }
}

/// The firmware dies. Groups on slots are lost, the others are not.
#[test]
fn a_dead_firmware_at_any_time() {
    let (mut most, mut least) = (0, usize::MAX);
    for n in 0..40 {
        let mut w = busy();
        w.until(us(50 * n), |_| false).unwrap();
        w.inject(Injection::FirmwareFatal);
        // Told by an interrupt or by the ping, at the latest.
        let r = w.until(ms(15), |_| false);
        assert_eq!(w.c.state(), State::Failed, "{r:?}");
        assert!(r.is_err());
        w.heal();
        revive(&mut w);
        let lost = finish(w);
        (most, least) = (most.max(lost), least.min(lost));
    }
    assert!(least > 0 && most <= 3, "{least}..{most}");
}

/// The firmware lives, but one group does not let itself be saved.
#[test]
fn a_stubborn_group_goes_alone() {
    for n in 0..20 {
        let mut w = busy();
        w.until(us(50 * n), |_| false).unwrap();
        w.inject(Injection::IgnoreGroup { group: 0, bits: !0 });
        w.c.give_up(&w.sim);
        // The reset takes the injection's victim with it.
        let r = w.recover();
        assert_eq!(r, Ok(Escalation::Done));
        w.heal();
        // Whoever forces resets is known by name.
        let reports = w.clients.iter().flatten().flat_map(|c| &c.reports);
        for r in reports {
            assert!(
                matches!(r, Report::Ended(f) if f.cause == Cause::Hang),
                "after {n}: {r:?}"
            );
        }
        assert!(finish(w) <= 1, "after {n}");
    }
}

/// An address space slot that hangs is no reason to lose the groups of the
/// others.
#[test]
fn a_stuck_space_goes_alone() {
    let mut w = world().up();
    let all = [(); 3].map(|()| w.client(Class::Medium));
    let [a, b, c] = all;
    for i in all {
        // Runs on, so that all three are on slots.
        w.submit(i, 1, &spin());
        w.submit(i, 0, &wait_above(SHARED + COUNT as u64, 0));
        w.submit(i, 0, &store(if i == a { SPARE } else { SHARED }, 1));
    }
    w.until(us(500), |_| false).unwrap();
    // The page fault has the slot shut, and that does not work.
    let first = w.sim.with_device(|m, _| m.group(0).unwrap());
    w.inject(Injection::StickAs(first.space));
    w.signal(a, COUNT, 1);
    let r = w.until(ms(5), |_| false);
    assert!(
        matches!(
            r,
            Err(Error::Timeout {
                waiting_for: Wait::AsCommand,
                ..
            })
        ),
        "{r:?}"
    );
    assert_eq!(w.recover(), Ok(Escalation::Done));
    for i in [b, c] {
        assert_eq!(w.at(i).reports, []);
        w.signal(i, COUNT, 1);
        let done = |w: &World| w.result(i, 0, 2) == Some(true);
        assert_eq!(w.until(ms(20), done), Ok(true));
    }
    let told = w.at(a).reports.clone();
    assert!(
        matches!(told[..], [Report::Ended(f)] if matches!(f.cause, Cause::Translation { .. })),
        "{told:?}"
    );
    for i in all {
        w.retire(i);
    }
    w.clean();
}

/// Firmware that says nothing at all is not asked to save anybody: no group
/// is to blame, and nobody waits for every group's time to run out.
#[test]
fn silent_firmware_is_not_waited_for() {
    let cfg = Config {
        eviction: ms(4000),
        ..config()
    };
    let mut w = world_with(model(), &cfg).up();
    let a = w.client(Class::Medium);
    w.submit(a, 0, &spin());
    w.until(ms(1), |_| false).unwrap();
    w.inject(Injection::IgnoreGlobal(!0));
    w.inject(Injection::IgnoreGroup { group: 0, bits: !0 });
    w.c.give_up(&w.sim);
    let from = w.sim.now();
    assert!(w.recover().is_err());
    assert!(w.sim.now().since(from) < ms(50));
    let told = w.at(a).reports.clone();
    assert!(
        matches!(told[..], [Report::Ended(f)] if f.cause == Cause::Collateral),
        "{told:?}"
    );
}

/// A group whose state never reached memory must not run again: it would
/// resume from whatever is there.
#[test]
fn no_flush_no_survivors() {
    let mut w = world().up();
    let a = w.client(Class::Medium);
    w.submit(a, 0, &wait_above(SHARED + COUNT as u64, 0));
    let n = w.submit(a, 0, &store(SHARED, 1));
    w.until(us(500), |_| false).unwrap();
    w.inject(Injection::HangFlush);
    w.c.give_up(&w.sim);
    assert_eq!(w.recover(), Ok(Escalation::Done));
    w.heal();
    let Some(Report::Ended(f)) = w.at(a).reports.last().copied() else {
        panic!("still there");
    };
    assert_eq!((f.cause, f.scope), (Cause::Collateral, Scope::Group));
    assert_eq!(w.group(a).phase(), Phase::Over);
    assert_eq!(w.result(a, 0, n), Some(false));
    let b = w.client(Class::Medium);
    w.submit(b, 0, &store(SHARED, 1));
    w.drain();
    w.retire(a);
    // Nothing was done with its state, which the reset threw away.
    w.expect(&[]);
}

// ---- the caller stops -----------------------------------------------------------

/// Try `op` once per suspension point it has, dropping the future there.
/// `op` says whether it got to the end.
fn everywhere(times: &[u64], least: usize, mut op: impl FnMut(&mut World, usize) -> bool) {
    let mut most = 0;
    for n in times {
        let mut k = 1;
        loop {
            let mut w = busy();
            w.until(us(20 * n), |_| false).unwrap();
            let done = op(&mut w, k);
            if w.c.state() == State::Asleep {
                assert_eq!(w.resume(Rails::Kept), Ok(Escalation::Done));
            }
            if w.c.state() != State::Running {
                assert!(!done);
                revive(&mut w);
            }
            assert_eq!(finish(w), 0, "at {k}");
            if done {
                break;
            }
            k += 1;
        }
        most = most.max(k);
    }
    assert!(most > least, "only {most} points");
}

/// The last time is that of a rotation.
#[test]
fn a_dropped_tick() {
    everywhere(&[3, 7, 29], 3, |w, k| {
        let f = w.c.tick(&w.sim, &mut w.g, |_, _| None);
        let r = cut(&w.sim, f, k);
        w.seen.tick = true;
        r.map(Result::unwrap).is_some()
    });
}

#[test]
fn a_dropped_suspend() {
    everywhere(&[7, 25], 8, |w, k| {
        let f = w.c.suspend(&w.sim, &mut w.g);
        let done = cut(&w.sim, f, k).map(Result::unwrap).is_some();
        // What it set off goes on: L2 may be off by the time of the recovery.
        w.sim.advance(us(200));
        done
    });
}

#[test]
fn a_dropped_resume() {
    for rails in [Rails::Kept, Rails::Lost] {
        everywhere(&[7], 5, |w, k| {
            w.suspend().unwrap();
            w.rails(false, false);
            w.rails(true, rails == Rails::Kept);
            w.next = hw::time::Instant::ZERO;
            let f = w.c.resume(&w.sim, rails);
            cut(&w.sim, f, k).map(Result::unwrap).is_some()
        });
    }
}

#[test]
fn a_dropped_recovery() {
    everywhere(&[7], 10, |w, k| {
        w.c.give_up(&w.sim);
        w.next = hw::time::Instant::ZERO;
        let bytes = w.image.clone();
        let image = mali_csf::wire::image::Image::parse(&bytes).unwrap();
        let f = w.c.recover(&w.sim, &mut w.g, &image);
        cut(&w.sim, f, k).map(Result::unwrap).is_some()
    });
}

#[test]
fn a_dropped_start() {
    let mut k = 1;
    loop {
        let mut w = world();
        let bytes = w.image.clone();
        let image = mali_csf::wire::image::Image::parse(&bytes).unwrap();
        let done = cut(&w.sim, w.c.start(&w.sim, &image), k).is_some();
        if !done {
            // From before the reset on, starting again will do.
            let r = w.sim.run(w.c.start(&w.sim, &image));
            if r != Ok(Escalation::Done) {
                assert_eq!(r, Err(mali_csf::Invalid::Failed.into()));
                revive(&mut w);
            }
        }
        assert_eq!(finish(w), 0);
        if done {
            break;
        }
        k += 1;
    }
    assert!(k > 5);
}

/// Mappings of a space whose group is running, changed and dropped midway.
/// Repeating the call completes it, and the pages are free only then.
#[test]
fn a_dropped_edit() {
    everywhere(&[3, 7, 25], 1, |w, k| {
        let d = zeroed(&w.sim, 4 * PAGE);
        let mut c = w.clients[2].take().unwrap();
        let f = w.c.map(&w.sim, &mut c.space, SPARE, extent(&d), CACHED);
        let mapped = cut(&w.sim, f, k).is_some();
        if !mapped {
            // It may be there or not. Taking it away works for both.
            let f = w.c.unmap(&w.sim, &mut c.space, SPARE, d.len() as u64);
            w.sim.run(f).unwrap();
            w.freed(&d);
            let f = w.c.map(&w.sim, &mut c.space, SPARE, extent(&d), CACHED);
            w.sim.run(f).unwrap();
        }
        let f = w.c.unmap(&w.sim, &mut c.space, SPARE, d.len() as u64);
        let unmapped = cut(&w.sim, f, k).is_some();
        if !unmapped {
            let f = w.c.unmap(&w.sim, &mut c.space, SPARE, d.len() as u64);
            w.sim.run(f).unwrap();
        }
        w.freed(&d);
        w.clients[2] = Some(c);
        mapped && unmapped
    });
}

/// The next edit belongs to somebody else: it completes the dropped one.
#[test]
fn a_dropped_edit_is_finished_by_the_next() {
    for k in 1.. {
        let mut w = busy();
        w.until(us(100), |_| false).unwrap();
        let (d, e) = (zeroed(&w.sim, PAGE), zeroed(&w.sim, PAGE));
        let mut c = w.clients[2].take().unwrap();
        w.map(&mut c.space, SPARE, &d, CACHED);
        let f = w.c.unmap(&w.sim, &mut c.space, SPARE, PAGE as u64);
        let done = cut(&w.sim, f, k).is_some();
        w.clients[2] = Some(c);
        let mut o = w.clients[0].take().unwrap();
        w.map(&mut o.space, SPARE, &e, CACHED);
        w.clients[0] = Some(o);
        // The range is unlocked, or the group could not finish.
        assert_eq!(finish(w), 0);
        if done {
            break;
        }
    }
}

#[test]
fn a_dropped_attach_and_detach() {
    everywhere(&[3, 7, 25], 1, |w, k| {
        // Its only group comes and goes, dropped at the same point.
        let c = w.clients[4].take().unwrap();
        let out = cut(&w.sim, w.c.detach(&w.sim, &mut w.g, c.group), k).is_some();
        if w.c.state() != State::Running {
            w.clients[4] = Some(c);
            return false;
        }
        let mut c = c;
        w.sim
            .run(w.c.detach(&w.sim, &mut w.g, c.group))
            .or_else(|e| if out { Ok(()) } else { Err(e) })
            .unwrap();
        w.g.remove(c.group).unwrap();
        let f = w.c.release_space(&w.sim, &w.g, &mut c.space);
        let released = cut(&w.sim, f, k).is_some();
        if !released {
            let f = w.c.release_space(&w.sim, &w.g, &mut c.space);
            w.sim.run(f).unwrap();
        }
        w.freed(&c.data);
        out && released
    });
}

/// What the driver waits for, however it ends, is in the error.
#[test]
fn a_hung_flush_is_reported() {
    let mut w = busy();
    w.until(us(100), |_| false).unwrap();
    w.inject(Injection::HangFlush);
    let r = w.suspend();
    let Err(Error::Timeout { waiting_for, .. }) = r else {
        panic!("{r:?}");
    };
    assert_eq!(waiting_for, Wait::Flush);
    w.heal();
    revive(&mut w);
    // It hangs for good: whoever had left a slot since the last one is lost.
    assert!((1..=3).contains(&finish(w)));
}

// ---- what comes back, and when --------------------------------------------------

/// Ways to ask for memory while nobody knows how the driver got here. All
/// may be refused, none may give away what the GPU can still reach. True if
/// something came back.
const WAYS: usize = 3;
fn take_back(mut w: World, way: usize) -> bool {
    let state = w.c.state();
    let mut given = false;
    let mut clients: Vec<_> = w.clients.iter_mut().filter_map(Option::take).collect();
    match way {
        0 => {
            for c in &mut clients {
                for (va, d) in [(SHARED, &c.shared), (DATA, &c.data)] {
                    let f = w.c.unmap(&w.sim, &mut c.space, va, d.len() as u64);
                    if w.sim.run(f).is_ok() {
                        w.freed(d);
                        given = true;
                    }
                }
            }
        }
        1 => {
            for mut c in clients {
                let r = w.sim.run(w.c.detach(&w.sim, &mut w.g, c.group));
                if r.is_err() {
                    continue;
                }
                let (saved, queues) = w.g.remove(c.group).unwrap().into_buffers();
                w.freed(&saved);
                for q in queues.into_iter().flatten() {
                    w.freed(&q.into_buffer());
                }
                let r = w.sim.run(w.c.release_space(&w.sim, &w.g, &mut c.space));
                if r.is_ok() {
                    w.freed(&c.shared);
                    w.freed(&c.data);
                    for tables in c.space.into_chunks().ok().unwrap().into_iter().flatten() {
                        w.freed(&tables);
                    }
                    given = true;
                }
            }
        }
        _ => {
            let (sim, c) = (w.sim.clone(), w.c);
            if let Ok((memory, tables)) = c.into_buffers() {
                for d in core::iter::once(memory).chain(tables.into_iter().flatten()) {
                    let (at, len) = (d.bus_addr(), d.len());
                    sim.with_device(|m, cx| m.release(cx, at, len));
                }
                given = true;
            }
            let found = sim.with_device(|m, _| m.take_violations());
            assert_eq!(found, [], "firmware memory in state {state:?}");
            return given;
        }
    }
    let found = w.sim.with_device(|m, _| m.take_violations());
    assert_eq!(found, [], "way {way} in state {state:?}");
    given
}

/// Cut `op` at every point it has and then ask for memory, in every way. How
/// often it was granted and refused, by way.
fn cut_and_take(
    make: impl Fn() -> World,
    op: impl Fn(&mut World, usize) -> bool,
) -> [(usize, usize); WAYS] {
    core::array::from_fn(|way| {
        let (mut given, mut refused) = (0, 0);
        for k in 1.. {
            let mut w = make();
            if op(&mut w, k) {
                break;
            }
            if take_back(w, way) {
                given += 1;
            } else {
                refused += 1;
            }
        }
        (given, refused)
    })
}

fn cut_recovery(w: &mut World, k: usize) -> bool {
    let bytes = w.image.clone();
    let image = mali_csf::wire::image::Image::parse(&bytes).unwrap();
    let f = w.c.recover(&w.sim, &mut w.g, &image);
    cut(&w.sim, f, k).is_some()
}

/// Until the reset is over, the GPU goes on with what it did before the
/// failure: here a group that keeps writing and cannot be saved.
#[test]
fn a_dropped_recovery_gives_nothing_away() {
    // The driver gives up on the group soon, or there would be hundreds of
    // points.
    let mut cfg = config();
    cfg.timeouts.group = hw::Bound::new(us(200), us(50));
    let writing = || {
        let mut w = world_with(model(), &cfg).up();
        let a = w.client(Class::Medium);
        let mut writes = store(SHARED, 1);
        writes.push(asm::branch(-3));
        w.submit(a, 0, &writes);
        w.until(us(500), |_| false).unwrap();
        w.inject(Injection::IgnoreGroup { group: 0, bits: !0 });
        w.c.give_up(&w.sim);
        w
    };
    let taken = cut_and_take(writing, cut_recovery);
    assert!(taken.iter().all(|t| t.0 > 0 && t.1 > 0), "{taken:?}");
}

/// The GPU was up without a recovery being due.
#[test]
fn a_dropped_start_gives_nothing_away() {
    let booted = || {
        let mut w = world();
        let bytes = w.image.clone();
        let image = mali_csf::wire::image::Image::parse(&bytes).unwrap();
        w.c.identify(&w.sim).unwrap();
        let r = w.sim.run(w.c.reset(&w.sim));
        assert_eq!(r, Ok(Escalation::Done));
        w.sim.run(w.c.power_l2(&w.sim)).unwrap();
        w.sim.run(w.c.boot(&w.sim, &image)).unwrap();
        w
    };
    let taken = cut_and_take(booted, |w, k| {
        let bytes = w.image.clone();
        let image = mali_csf::wire::image::Image::parse(&bytes).unwrap();
        cut(&w.sim, w.c.start(&w.sim, &image), k).is_some()
    });
    // There are no groups, only the firmware's memory.
    assert!(taken[2].0 > 0 && taken[2].1 > 0, "{taken:?}");
}

#[test]
fn a_dropped_resume_gives_nothing_away() {
    for rails in [Rails::Kept, Rails::Lost] {
        let asleep = || {
            let mut w = busy();
            w.until(us(100), |_| false).unwrap();
            w.suspend().unwrap();
            w.rails(false, false);
            w.rails(true, rails == Rails::Kept);
            w
        };
        let taken = cut_and_take(asleep, |w, k| {
            cut(&w.sim, w.c.resume(&w.sim, rails), k).is_some()
        });
        // With the rails kept, the firmware's slot never forgot its tables.
        let some = rails == Rails::Lost;
        assert!(
            taken.iter().all(|t| (t.0 > 0) == some && t.1 > 0),
            "{taken:?}"
        );
    }
}

/// And on the way down, up to the moment when L2 and the MCU are off.
#[test]
fn a_dropped_suspend_gives_nothing_away() {
    for way in 0..WAYS {
        for k in 1.. {
            let mut w = busy();
            w.until(us(100), |_| false).unwrap();
            let f = w.c.suspend(&w.sim, &mut w.g);
            let done = cut(&w.sim, f, k).is_some();
            assert_eq!(take_back(w, way), done);
            if done {
                break;
            }
        }
    }
}

/// Nor does a reset that never ends. Without power there is nothing left to
/// wait for.
#[test]
fn a_hung_reset_gives_nothing_away() {
    let mut w = busy();
    w.until(us(100), |_| false).unwrap();
    w.inject(Injection::HangReset);
    w.inject(Injection::IgnoreGroup { group: 0, bits: !0 });
    w.c.give_up(&w.sim);
    assert_eq!(w.recover(), Ok(Escalation::CycleRails));
    // One group is stuck on its slot and may still write: it is not over.
    let ended = |w: &World| w.clients.iter().flatten().any(|c| !c.reports.is_empty());
    assert!(!ended(&w));
    let mut c = w.clients[0].take().unwrap();
    let f = w.c.unmap(&w.sim, &mut c.space, DATA, PAGE as u64);
    assert_eq!(w.sim.run(f), Err(mali_csf::Invalid::Failed.into()));
    let mut w = World {
        c: w.c.into_buffers().map(drop).unwrap_err(),
        ..w
    };
    w.rails(false, false);
    w.c.power_lost(&w.sim, &mut w.g);
    w.sim
        .run(w.c.unmap(&w.sim, &mut c.space, DATA, PAGE as u64))
        .unwrap();
    w.freed(&c.data);
    w.clients[0] = Some(c);
    w.collect();
    assert!(ended(&w));
    assert!(w.c.into_buffers().is_ok());
}
