//! Who runs, when, and how a group ends.

#![allow(clippy::many_single_char_names)] // Groups are a, b and c.

mod common;

use common::*;
use gpu::{Cause, Scope};
use hw::DmaBuffer as _;
use hw::time::ms;
use mali_csf::heap::oom::Limits;
use mali_csf::iface;
use mali_csf::sched::{Class, Phase, Report};
use mali_csf::{Config, Error, Escalation, Fault, Invalid};

fn ended(w: &mut World, i: usize) -> Option<gpu::Fault> {
    w.at(i).reports.iter().find_map(|r| match r {
        Report::Ended(f) => Some(*f),
        Report::Fault { .. } => None,
    })
}

/// Far more groups and spaces than slots, each with work that never ends in
/// between, and everybody's finite work gets done.
#[test]
fn everyone_gets_a_turn() {
    for (groups, spaces) in [(3, 1), (3, 2), (4, 7)] {
        let mut w = world_with(small(groups, spaces), &config()).up();
        let all: Vec<_> = (0..10).map(|_| w.client(Class::Medium)).collect();
        for &c in &all {
            w.submit(c, 1, &spin());
            for n in 0..3 {
                w.submit(c, 0, &store(SHARED + 4 * n, 1 + n as u32));
            }
        }
        for &c in &all {
            let done = |w: &World| w.result(c, 0, 3).is_some();
            assert_eq!(w.until(ms(400), done), Ok(true), "{}", w.stuck());
            assert_eq!(w.result(c, 0, 3), Some(true));
        }
        for c in all {
            w.retire(c);
        }
        w.clean();
    }
}

/// Classes are strict, real time does not wait for the next turn.
#[test]
fn classes() {
    let mut w = world_with(small(3, 7), &config()).up();
    let busy: Vec<_> = (0..3).map(|_| w.client(Class::Medium)).collect();
    for &c in &busy {
        w.submit(c, 0, &spin());
    }
    w.until(ms(1), |_| false).unwrap();
    let low = w.client(Class::Low);
    w.submit(low, 0, &store(SHARED, 1));
    let rt = w.client(Class::Realtime);
    let from = w.sim.now();
    w.submit(rt, 0, &store(SHARED, 1));
    w.drain_one(rt);
    assert!(w.sim.now() < from.saturating_add(ms(2)));
    // With real time idle, its slot is free for the low one only if nobody
    // of the middle wants it, and somebody does.
    let high = w.client(Class::High);
    w.submit(high, 0, &spin());
    w.until(ms(60), |_| false).unwrap();
    assert_eq!(w.group(high).phase(), Phase::Running);
    assert_eq!(w.result(low, 0, 1), None);
    for c in busy {
        w.retire(c);
    }
    w.drain_one(low);
    w.clean();
}

/// Each waits for the one before, and only one address space fits: every
/// wait but the first must be found over by the driver.
#[test]
fn chains_of_waits_across_groups() {
    let mut w = world_with(small(3, 1), &config()).up();
    let all: Vec<_> = (0..6).map(|_| w.client(Class::Medium)).collect();
    // The last in line is asked first.
    for (n, &c) in all.iter().enumerate().rev() {
        if n > 0 {
            w.submit(c, 0, &wait_above(COMMON, n as u64 - 1));
        }
        w.submit(c, 0, &store(SHARED, 7));
        w.submit(c, 0, &signal(COMMON, 1));
        w.step().unwrap();
    }
    let from = w.sim.now();
    w.drain();
    // By being woken, not by the occasional look.
    assert!(w.sim.now() < from.saturating_add(ms(200)));
    for c in all {
        assert_eq!(w.shared(c, 0), 7);
        w.retire(c);
    }
    w.clean();
}

/// A blocked group gives way and comes back when the CPU signals: a real-time
/// group at once, any other with the next turn of the clock.
#[test]
fn the_cpu_wakes_a_group_off_its_slot() {
    for (class, within) in [(Class::Realtime, ms(3)), (Class::High, ms(13))] {
        let mut w = world_with(small(3, 1), &config()).up();
        let a = w.client(class);
        w.submit(a, 0, &wait_above(SHARED + 64, 0));
        let b = w.client(Class::Low);
        w.submit(b, 0, &spin());
        let saved = |w: &World| w.group(a).phase() == Phase::Saved;
        assert_eq!(w.until(ms(50), saved), Ok(true));
        // Not before.
        assert_eq!(w.until(ms(50), |w| !saved(w)), Ok(false));
        let from = w.sim.now();
        w.signal(a, 64, 1);
        w.drain_one(a);
        assert!(w.sim.now() < from.saturating_add(within));
        w.clean();
    }
}

#[test]
fn queues_of_a_group_wait_for_each_other() {
    let mut w = world().up();
    let a = w.client(Class::Medium);
    for n in 0..8 {
        w.submit(a, 0, &wait_above(SHARED + 64, n));
        w.submit(a, 0, &signal(SHARED + 128, 1));
        w.submit(a, 1, &signal(SHARED + 64, 1));
        w.submit(a, 1, &wait_above(SHARED + 128, n));
        w.step().unwrap();
    }
    w.drain();
    assert_eq!((w.shared(a, 64), w.shared(a, 128)), (8, 8));
    w.clean();
}

/// Nothing to do is told to the caller, who knows whether more is coming.
#[test]
fn idleness_is_noticed() {
    let mut w = world().up();
    let a = w.client(Class::Medium);
    w.submit(a, 0, &spin());
    assert_eq!(w.until(ms(20), |w| w.idle), Ok(false));
    w.retire(a);
    let b = w.client(Class::Medium);
    w.submit(b, 0, &store(SHARED, 1));
    assert_eq!(w.until(ms(20), |w| w.idle && w.drained()), Ok(true));
    // Blocked counts as idle too.
    w.submit(b, 0, &wait_above(SHARED + 64, 0));
    w.idle = false;
    assert_eq!(w.until(ms(20), |w| w.idle), Ok(true));
    w.suspend().unwrap();
    assert_eq!(w.resume(mali_csf::Rails::Kept), Ok(Escalation::Done));
    w.signal(b, 64, 1);
    w.drain();
    w.clean();
}

/// A shader that never ends holds up its own group, for a while.
#[test]
fn no_progress_ends_the_group() {
    let cfg = Config {
        progress: 100 << 10,
        ..config()
    };
    let mut w = world_with(model(), &cfg).up();
    let (a, b) = (w.client(Class::Medium), w.client(Class::Medium));
    let forever = asm::Job {
        address: DATA,
        value: 1,
        micros: asm::Job::FOREVER,
        fault: 0,
    };
    let (n, m) = (w.shade(a, 0, forever), w.submit(a, 0, &store(SHARED, 1)));
    w.submit(b, 0, &store(SHARED, 1));
    let over = |w: &World| w.group(a).phase() == Phase::Over;
    assert_eq!(w.until(ms(300), over), Ok(true));
    w.collect();
    let f = ended(&mut w, a).unwrap();
    assert_eq!((f.cause, f.scope), (Cause::Hang, Scope::Group));
    assert_eq!(
        (w.result(a, 0, n), w.result(a, 0, m)),
        (Some(false), Some(false))
    );
    w.drain();
    assert_eq!(w.result(b, 0, 1), Some(true));
    w.retire(a);
    w.clean();
}

/// Nobody is told yet that such a shader makes no progress, but its group's
/// turn is over. The firmware kills what holds up the suspend: that costs
/// one job, and no reset.
#[test]
fn a_shader_that_will_not_leave_is_thrown_out() {
    let mut w = world_with(small(3, 1), &config()).up();
    let (a, b) = (w.client(Class::Medium), w.client(Class::Medium));
    let forever = asm::Job {
        address: DATA,
        value: 1,
        micros: asm::Job::FOREVER,
        fault: 0,
    };
    let n = [
        w.submit(a, 0, &store(SHARED, 1)),
        w.shade(a, 0, forever),
        w.submit(a, 0, &store(SHARED + 4, 1)),
    ];
    w.submit(b, 0, &store(SHARED, 1));
    w.drain();
    assert_eq!(
        n.map(|n| w.result(a, 0, n)),
        [Some(true), Some(false), Some(true)]
    );
    assert_eq!(w.result(b, 0, 1), Some(true));
    let told = w.at(a).reports.clone();
    assert!(
        matches!(told[..], [Report::Fault { fault: f, .. }]
            if (f.cause, f.scope) == (Cause::Hang, Scope::Work)),
        "{told:?}"
    );
    assert_eq!(w.at(b).reports, []);
    w.retire(a);
    w.retire(b);
    w.clean();
}

/// Should the firmware call it fatal, the group ends, and only that.
#[test]
fn a_fatal_eviction_ends_one_group() {
    let mut w = world_with(small(3, 1), &config()).up();
    let (a, b) = (w.client(Class::Medium), w.client(Class::Medium));
    w.submit(a, 0, &spin());
    w.until(ms(1), |_| false).unwrap();
    w.submit(b, 0, &store(SHARED, 1));
    w.inject(Injection::QueueFatal {
        group: 0,
        queue: 0,
        kind: mali_csf::regs::exception::CSF_RES_EVICTION_TIMEOUT,
    });
    let over = |w: &World| w.group(a).phase() == Phase::Over;
    assert_eq!(w.until(ms(20), over), Ok(true));
    w.collect();
    let f = ended(&mut w, a).unwrap();
    assert_eq!((f.cause, f.scope), (Cause::Hang, Scope::Group));
    w.drain_one(b);
    assert_eq!(w.result(b, 0, 1), Some(true));
    w.retire(a);
    w.clean();
}

/// `FAULT`: one job goes wrong, the next ones do not. `FATAL`, as for an
/// instruction that does not exist: the group ends there.
#[test]
fn a_fault_costs_one_job() {
    let mut w = world().up();
    let a = w.client(Class::Medium);
    let bad = asm::Job {
        address: DATA,
        value: 1,
        micros: 5,
        fault: 0x58,
    };
    let good = asm::Job { fault: 0, ..bad };
    let n = [
        w.shade(a, 0, good),
        w.shade(a, 0, bad),
        w.shade(a, 0, good),
        w.submit(a, 0, &[asm::illegal()]),
        w.shade(a, 0, good),
    ];
    w.drain();
    let ok = n.map(|n| w.result(a, 0, n));
    assert_eq!(ok, [true, false, true, false, false].map(Some));
    let reports = w.at(a).reports.clone();
    let [Report::Fault { queue: 0, fault }, Report::Ended(end)] = reports[..] else {
        panic!("{reports:?}");
    };
    assert_eq!((fault.cause, fault.scope), (Cause::Execution, Scope::Work));
    assert_eq!((end.cause, end.scope), (Cause::Command, Scope::Group));
    w.retire(a);
    w.clean();
}

/// `FATAL`: the group ends, its neighbours do not. Two kinds take the
/// whole GPU, and even then they come back.
#[test]
fn a_fatal_error_ends_the_group() {
    for (kind, whole) in [(0x44, false), (0x41, true), (0x68, true)] {
        let mut w = world().up();
        let (a, b) = (w.client(Class::Medium), w.client(Class::Medium));
        w.submit(a, 0, &spin());
        w.submit(b, 0, &wait_above(SHARED + 64, 0));
        let n = w.submit(b, 0, &store(SHARED, 1));
        w.until(ms(1), |_| false).unwrap();
        w.inject(Injection::QueueFatal {
            group: 0,
            queue: 0,
            kind,
        });
        let over = |w: &World| w.group(a).phase() == Phase::Over;
        let r = w.until(ms(5), over);
        if whole {
            assert!(
                matches!(r, Err(Error::Device(Fault::Unrecoverable(_)))),
                "{r:?}"
            );
            assert_eq!(w.recover(), Ok(Escalation::Done));
        } else {
            assert_eq!(r, Ok(true));
            w.collect();
        }
        let f = ended(&mut w, a).unwrap();
        assert_eq!(f.scope, Scope::Group, "{f:?}");
        assert_ne!(f.cause, Cause::Collateral);
        assert_eq!(w.result(a, 0, 1), Some(false));
        w.signal(b, 64, 1);
        w.drain_one(b);
        assert_eq!(w.result(b, 0, n), Some(true));
        w.retire(a);
        w.clean();
    }
}

/// Groups can go at any point of their lives, and their names go with them.
#[test]
fn detaching() {
    let mut w = world_with(small(3, 1), &config()).up();
    // Never ran.
    let a = w.client(Class::Medium);
    let h = w.at(a).group;
    w.retire(a);
    assert!(w.g.get(h).is_none());
    let stale = w.sim.run(w.c.detach(&w.sim, &mut w.g, h));
    assert_eq!(stale, Err(Invalid::Handle.into()));
    // Running, and saved.
    let (a, b) = (w.client(Class::Medium), w.client(Class::Medium));
    w.submit(a, 0, &spin());
    w.submit(b, 0, &spin());
    w.until(ms(1), |_| false).unwrap();
    let phases = [w.group(a).phase(), w.group(b).phase()];
    assert!(phases.contains(&Phase::Running));
    assert!(w.g.remove(w.clients[a].as_ref().unwrap().group).is_none());
    let mut c = w.clients[a].take().unwrap();
    let busy = w.sim.run(w.c.release_space(&w.sim, &w.g, &mut c.space));
    assert_eq!(busy, Err(Invalid::SpaceBusy.into()));
    w.clients[a] = Some(c);
    w.retire(a);
    w.retire(b);
    w.clean();
    // The table has an end, and a full one gives the group back.
    for _ in 0..G {
        w.client(Class::Low);
    }
    w.clean();
}

/// The tiler wants more than it may have.
#[test]
fn a_heap_has_limits() {
    let mut w = world().up();
    let a = w.client(Class::Medium);
    let limits = Limits {
        chunks: 3,
        in_flight: 2,
    };
    w.heap(a, 3, 1, limits);
    let n = w.submit(a, 0, &render(6));
    let m = w.submit(a, 0, &store(SHARED, 1));
    w.drain();
    // The model fails a job that gets no chunk.
    assert_eq!(
        (w.result(a, 0, n), w.result(a, 0, m)),
        (Some(false), Some(true))
    );
    assert_eq!(w.at(a).heap.as_ref().unwrap().lent(), 3);
    w.clean();
}

/// A pass that wants forty chunks and may have three is drawn in parts, if its stream says how.
/// The host has nothing to do for it but to say that there is no more.
#[test]
fn a_stream_makes_room_for_itself() {
    let mut w = world().up();
    let a = w.client(Class::Medium);
    let limits = Limits {
        chunks: 3,
        in_flight: 2,
    };
    w.heap(a, 3, 1, limits);
    // Pixels are not in this model, only what is given back after them.
    let handler = [asm::finish_fragment(6, 8, false)];
    for (at, i) in (0x800..).step_by(8).zip(handler) {
        let d = &mut w.at(a).shared;
        d.write_u64_le(at, i);
        d.sync_for_device(at, 8);
    }
    let mut all = vec![
        asm::mov48(10, SHARED + 0x800),
        asm::mov32(12, handler.len() as u32 * 8),
        asm::on_no_chunk(10, 12),
    ];
    all.extend(render(40));
    let n = w.submit(a, 0, &all);
    let m = w.submit(a, 0, &store(SHARED, 1));
    w.drain();
    assert_eq!(
        (w.result(a, 0, n), w.result(a, 0, m)),
        (Some(true), Some(true))
    );
    assert_eq!(w.at(a).heap.as_ref().unwrap().lent(), 3);
    w.clean();
}

/// The firmware does not answer one group. The caller hears of a device in
/// need, and recovery ends whoever cannot be saved, and says who it was.
#[test]
fn a_group_that_does_not_answer() {
    let mut w = world().up();
    let (a, b) = (w.client(Class::Medium), w.client(Class::Medium));
    w.submit(a, 0, &spin());
    w.submit(b, 0, &wait_above(SHARED + 64, 0));
    let n = w.submit(b, 0, &store(SHARED, 1));
    w.until(ms(1), |_| false).unwrap();
    w.inject(Injection::IgnoreGroup {
        group: 0,
        bits: 1 << iface::CsgReq::STATUS_UPDATE.shift | iface::CsgReq::STATE.mask(),
    });
    let r = w.tick();
    assert!(matches!(r, Err(Error::Timeout { .. })), "{r:?}");
    assert_eq!(w.recover(), Ok(Escalation::Done));
    w.heal();
    assert_eq!(ended(&mut w, a).unwrap().cause, Cause::Hang);
    assert_eq!(ended(&mut w, b), None);
    w.signal(b, 64, 1);
    w.drain_one(b);
    assert_eq!(w.result(b, 0, n), Some(true));
    w.clean();
}
