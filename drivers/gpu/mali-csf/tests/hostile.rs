//! Groups run what users wrote. The worst they can do is to themselves.

#![allow(clippy::many_single_char_names)] // Groups are a, b and c.

mod common;

use common::*;
use hw::DmaBuffer;
use hw::time::{ms, us};
use mali_csf::sched::{Class, Phase, Report};
use mali_csf::{Config, State};
use proptest::prelude::*;

/// Where the driver puts the sync object of job `n` of queue `q`.
fn object(q: usize, n: u64) -> u64 {
    SYNC + (q * PAGE) as u64 + (n % 16) * 128
}
fn put(va: u64, value: u64) -> Vec<u64> {
    vec![
        asm::mov48(4, va),
        asm::mov48(6, value),
        asm::sync_set(true, 4, 6, false),
    ]
}

/// A group may say that its job is over before it is. It is believed only
/// for what the firmware has read from the ring, so memory of a job that has
/// not begun is never given back.
#[test]
fn completion_cannot_run_ahead() {
    let mut w = world().up();
    let a = w.client(Class::Medium);
    let mut forge = put(object(0, 2), 1);
    forge.extend(put(object(0, 3), 1));
    w.submit(a, 0, &forge);
    w.submit(a, 0, &wait_above(SHARED + 64, 0));
    w.submit(a, 0, &store(SHARED, 1));
    w.until(ms(5), |_| false).unwrap();
    assert_eq!(w.result(a, 0, 1), Some(true));
    // This one has begun: the lie costs its author, who asked for it.
    assert_eq!((w.result(a, 0, 3), w.shared(a, 0)), (None, 0));
    w.signal(a, 64, 1);
    w.drain();
    assert_eq!((w.result(a, 0, 3), w.shared(a, 0)), (Some(true), 1));
    w.clean();
}

/// It may also deny that its jobs are over. They then never are, until the
/// caller loses patience, and end as failures.
#[test]
fn completion_can_be_denied() {
    let mut w = world().up();
    let (a, b) = (w.client(Class::Medium), w.client(Class::Medium));
    // From the other queue, after the fact.
    w.interrupts = false;
    w.submit(a, 0, &store(SHARED, 1));
    w.tick().unwrap();
    w.sim.advance(us(200));
    w.submit(a, 1, &put(object(0, 1), 0));
    w.sim.advance(us(200));
    w.interrupts = true;
    let n = w.submit(b, 0, &store(SHARED, 1));
    w.drain_one(b);
    assert_eq!(w.result(b, 0, n), Some(true));
    w.until(ms(20), |_| false).unwrap();
    assert_eq!((w.result(a, 0, 1), w.shared(a, 0)), (None, 1));
    let mut c = w.retire(a);
    c.jobs[0].abandon();
    let last = c.jobs[0].next_done().unwrap();
    assert!(last.failed && c.jobs[0].next_done().is_none());
    w.clean();
}

fn anywhere() -> impl Strategy<Value = u64> {
    let known = prop::sample::select(vec![
        RING,
        SYNC,
        SYNC + PAGE as u64,
        CODE,
        DATA,
        SHARED,
        CONTEXT,
        CHUNKS,
        CHUNKS + 0x10_0000,
        SPARE,
        0,
    ]);
    prop_oneof![
        8 => (known, 0..PAGE as u64 / 8).prop_map(|(va, n)| va + n * 8),
        1 => 0..1u64 << 48,
    ]
}

/// A few instructions that do something, right or wrong.
fn mischief() -> impl Strategy<Value = Vec<u64>> {
    let value = prop_oneof![0..4u64, 0..1u64 << 48, Just((1 << 48) - 1)];
    prop_oneof![
        4 => (anywhere(), value.clone()).prop_map(|(va, v)| put(va, v)),
        3 => (anywhere(), any::<u32>()).prop_map(|(va, v)| store(va, v)),
        2 => anywhere().prop_map(compute),
        2 => (anywhere(), anywhere()).prop_map(|(a, b)| copy(a, b)),
        2 => (0..12u32).prop_map(render),
        1 => (anywhere(), value).prop_map(|(va, v)| wait_above(va, v)),
        1 => (anywhere(), 0..64u32).prop_map(|(va, n)| {
            vec![asm::mov48(0, va), asm::mov32(2, n * 8), asm::call(0, 2)]
        }),
        1 => (anywhere(), 0..4u8).prop_map(|(va, k)| {
            vec![asm::mov48(0, va), asm::store_state(0, k)]
        }),
        1 => anywhere().prop_map(|va| vec![asm::mov48(0, va), asm::heap_set(0)]),
        1 => (-8..8i16).prop_map(|n| vec![asm::branch(n)]),
        1 => Just(vec![asm::protected_region()]),
        1 => Just(vec![asm::illegal()]),
        1 => any::<u64>().prop_map(|x| vec![x]),
    ]
}

proptest! {
    #![proptest_config(ProptestConfig {
        cases: if cfg!(miri) { 2 } else { 200 },
        failure_persistence: None,
        ..ProptestConfig::default()
    })]

    /// Whatever one group runs, on both queues, in its own rings and
    /// objects too: the others finish in time, the GPU needs no reset, and
    /// the troublemaker can be taken away.
    #[test]
    fn a_bystander_does_not_notice(
        jobs in prop::collection::vec((0..Q, prop::collection::vec(mischief(), 1..5)), 1..10),
        class in prop::sample::select(vec![Class::Low, Class::Medium, Class::High]),
        crowded in any::<bool>(),
        hang in prop::option::of((0..10usize, 0..Q)),
    ) {
        let cfg = Config { progress: 100 << 10, ..config() };
        let model = if crowded { small(3, 1) } else { small(3, 7) };
        let mut w = world_with(model, &cfg).up();
        w.thorough = false;
        let (a, b) = (w.client(class), w.client(Class::High));
        w.heap(a, 4, 1, limits());
        for (n, (q, program)) in jobs.iter().enumerate() {
            // A shader that never ends, if there still is a group to run it.
            if let Some((_, q)) = hang.filter(|(at, _)| *at == n)
                && w.group(a).fault().is_none()
            {
                let job = asm::Job { address: DATA, value: 0, micros: asm::Job::FOREVER, fault: 0 };
                w.shade(a, q, job);
            }
            // It may be over already.
            let _over = w.try_submit(a, *q, &program.concat());
            w.submit(b, 0, &signal(SHARED + 64, 1));
            let job = asm::Job { address: DATA, value: n as u32, micros: 20, fault: 0 };
            w.shade(b, 1, job);
            prop_assert_eq!(w.until(us(300), |_| false), Ok(false));
        }
        w.drain_one(b);
        prop_assert_eq!(w.shared(b, 64), jobs.len() as u32);
        prop_assert!(w.at(b).done.iter().all(|d| !d.2));
        prop_assert_eq!(w.at(b).reports.len(), 0);
        prop_assert_eq!(w.c.state(), State::Running);

        // Failed jobs have a cause.
        let over = w.group(a).phase() == Phase::Over;
        let c = w.at(a);
        prop_assert!(!c.reports.is_empty() || c.done.iter().all(|d| !d.2) || over);
        let ends = c.reports.iter().filter(|r| matches!(r, Report::Ended(_))).count();
        prop_assert!(ends <= 1);
        w.retire(a);
        let c = w.retire(b);
        c.data.sync_for_cpu(0, 4);
        prop_assert_eq!(c.data.read_u32_le(0), jobs.len() as u32 - 1);
        // The one rule that is the user's to keep.
        let mut broken = w.sim.with_device(|m, _| m.take_violations());
        broken.retain(|v| !matches!(v, Violation::CachedSyncObject(_)));
        prop_assert_eq!(broken, vec![]);
    }
}
