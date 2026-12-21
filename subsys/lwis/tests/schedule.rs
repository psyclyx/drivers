//! Trigger counters and preconditions, coalescing and serialized dispatch.
use hw::{
    Instant,
    time::{ms, ns},
};
use lwis::{
    Combine, Condition, Context, Counter, Event, EventId, Fence, FenceStatus, Input, Outcome,
    Request, ScheduleError, Scheduler, Trigger,
};
use proptest::prelude::*;

const AT: Instant = Instant::from_nanos(90);
const ID: EventId = EventId::irq(1, 5);
const PASS: EventId = EventId::completion(1, 8, false, false);
const FAIL: EventId = EventId::completion(1, 9, true, false);
const A: Fence = Fence(1);
const B: Fence = Fence(2);
const C: Fence = Fence(3);
fn count(_: EventId) -> u64 {
    2
}
fn status(_: Fence) -> FenceStatus {
    FenceStatus::Pending
}
fn event(n: u64) -> Event {
    Event {
        id: ID,
        at: AT,
        counter: n,
    }
}
fn exact(n: u64) -> Input {
    Input::Event {
        id: ID,
        counter: Counter::Exact(n),
        after: None,
    }
}
fn req(program: u8, trigger: Trigger<'_>) -> Request<'_, u8> {
    let mut r = Request::new(program, trigger);
    r.success = Some(PASS);
    r.failure = Some(FAIL);
    r
}

#[test]
fn priority_then_fifo_skips_delayed_and_worker_only_programs() {
    let mut s = Scheduler::<u8, 4, 4>::new();
    s.submit(AT, req(1, Trigger::Immediate), count, status)
        .unwrap();
    let mut delayed = req(2, Trigger::Immediate);
    delayed.priority = true;
    delayed.context = Context::Event;
    delayed.minimum_delay = ms(5);
    s.submit(AT, delayed, count, status).unwrap();
    let mut high = req(3, Trigger::Immediate);
    high.priority = true;
    let id = s.submit(AT, high, count, status).unwrap();
    let mut immediate = req(4, Trigger::Immediate);
    immediate.context = Context::Event;
    s.submit(AT, immediate, count, status).unwrap();
    assert_eq!(
        s.submit(AT, immediate, count, status),
        Err(ScheduleError::Full)
    );
    assert_eq!(s.deadline(), Some(AT));
    let d = s.dispatch(AT, Context::Event).unwrap();
    assert_eq!(d.program, Some(4));
    assert!(s.dispatch(AT, Context::Worker).is_none());
    s.finish(d.ticket, true).unwrap();
    let h = s.dispatch(AT, Context::Worker).unwrap();
    assert_eq!(h.id, id);
    assert_eq!(s.finish(d.ticket, true), Err(ScheduleError::Stale));
    assert_eq!(s.finish(h.ticket, false).unwrap().event, Some(FAIL));
    let first = s.dispatch(AT, Context::Worker).unwrap();
    assert_eq!(first.program, Some(1));
    s.finish(first.ticket, true).unwrap();
    assert!(s.dispatch(AT, Context::Worker).is_none());
    assert_eq!(s.deadline(), Some(AT + ms(5)));
    assert!(s.dispatch(AT + ms(5), Context::Event).is_none());
    let last = s.dispatch(AT + ms(5), Context::Worker).unwrap();
    assert_eq!(last.program, Some(2));
    s.finish(last.ticket, true).unwrap();
    assert_eq!(s.active(), 0);
}

#[test]
fn level_and_edge_match_exact_counters_and_report_missed_targets() {
    let mut s = Scheduler::<u8, 2, 2>::new();
    for n in [1, 2] {
        assert_eq!(
            s.submit(AT, req(1, Trigger::On(exact(n))), count, status),
            Err(ScheduleError::Past(ID))
        );
    }
    let mut level = req(1, Trigger::On(exact(2)));
    level.level = true;
    s.submit(AT, level, count, status).unwrap();
    s.submit(AT, req(2, Trigger::On(exact(4))), count, status)
        .unwrap();
    assert_eq!(s.event(event(3)), Ok(0));
    assert_eq!(s.event(event(5)), Ok(1));
    let d = s.dispatch(AT, Context::Worker).unwrap();
    assert_eq!(d.program, Some(1));
    s.finish(d.ticket, true).unwrap();
    let missed = s.dispatch(AT, Context::Worker).unwrap();
    assert_eq!(missed.program, None);
    let c = s.finish(missed.ticket, true).unwrap();
    assert_eq!(c.event, Some(FAIL));
    assert_eq!(c.outcome, Outcome::Missed(ID));
}

#[test]
fn precondition_is_sampled_before_each_event_after_submission() {
    let mut s = Scheduler::<u8, 1, 1>::new();
    let node = Input::Event {
        id: ID,
        counter: Counter::Next,
        after: Some(A),
    };
    s.submit(AT, req(42, Trigger::On(node)), count, status)
        .unwrap();
    assert_eq!(s.event(event(3)), Ok(0));
    assert_eq!(s.signal(AT, A, FenceStatus::Success), Ok(0));
    assert_eq!(
        s.event(Event {
            id: ID.overflow(),
            ..event(4)
        }),
        Ok(1)
    );
    assert_eq!(s.event(event(5)), Ok(0));
    let d = s.dispatch(AT, Context::Worker).unwrap();
    assert_eq!(d.program, Some(42));
    assert_eq!(s.finish(d.ticket, true).unwrap().outcome, Outcome::Success);
}

#[test]
fn condition_waits_for_distinct_nodes_and_signals_completion_fences() {
    let inputs = [Input::next(ID), Input::Fence(A), Input::Fence(B)];
    let fences = [C, Fence(4)];
    let mut r = req(
        9,
        Trigger::When(Condition {
            mode: Combine::All,
            inputs: &inputs,
        }),
    );
    r.fences = &fences;
    let mut s = Scheduler::<u8, 1, 2>::new();
    s.submit(AT, r, count, |f| {
        if f == A {
            FenceStatus::Success
        } else {
            FenceStatus::Pending
        }
    })
    .unwrap();
    assert_eq!(s.event(event(3)), Ok(0));
    assert_eq!(s.event(event(4)), Ok(0));
    assert_eq!(s.signal(AT, A, FenceStatus::Success), Ok(0));
    assert_eq!(s.signal(AT, B, FenceStatus::Success), Ok(1));
    assert_eq!(s.signal(AT, B, FenceStatus::Failed), Ok(0));
    let d = s.dispatch(AT, Context::Worker).unwrap();
    let c = s.finish(d.ticket, true).unwrap();
    assert_eq!(c.event, Some(PASS));
    assert_eq!(c.fences, fences);
    assert_eq!(c.outcome, Outcome::Success);
}

#[test]
fn combine_any_retries_other_producers_while_all_fails_fast() {
    let choices = [Input::Fence(A), Input::Fence(B)];
    for mode in [Combine::All, Combine::Any] {
        let mut s = Scheduler::<u8, 1, 1>::new();
        let r = req(
            3,
            Trigger::When(Condition {
                mode,
                inputs: &choices,
            }),
        );
        s.submit(AT, r, count, status).unwrap();
        let all = mode == Combine::All;
        assert_eq!(s.signal(AT, A, FenceStatus::Failed), Ok(usize::from(all)));
        assert_eq!(s.signal(AT, B, FenceStatus::Success), Ok(usize::from(!all)));
        let d = s.dispatch(AT, Context::Worker).unwrap();
        assert_eq!(d.program.is_none(), all);
        let c = s.finish(d.ticket, true).unwrap();
        assert_eq!(
            c.outcome,
            if all {
                Outcome::FenceFailed(A)
            } else {
                Outcome::Success
            }
        );
    }
}
#[test]
fn queue_pressure_can_be_retried_without_partial_delivery() {
    let mut s = Scheduler::<u8, 3, 2>::new();
    s.submit(AT, req(1, Trigger::Immediate), count, status)
        .unwrap();
    let repeat = s
        .submit(AT, req(2, Trigger::Every(ID)), count, status)
        .unwrap();
    s.submit(AT, req(3, Trigger::On(Input::next(ID))), count, status)
        .unwrap();
    assert_eq!(s.event(event(3)), Err(ScheduleError::Backpressure));
    assert_eq!(s.queued(), 1);
    let first = s.dispatch(AT, Context::Worker).unwrap();
    s.finish(first.ticket, true).unwrap();
    assert_eq!(s.event(event(3)), Ok(2));
    let a = s.dispatch(AT, Context::Worker).unwrap();
    assert_eq!(a.program, Some(2));
    assert_eq!(s.event(event(4)), Ok(1));
    assert_eq!(s.cancel(repeat, |_| panic!()), Err(ScheduleError::Busy));
    assert!(s.finish(a.ticket, false).unwrap().retained);
    for program in [3, 2] {
        let d = s.dispatch(AT, Context::Worker).unwrap();
        assert_eq!(d.program, Some(program));
        s.finish(d.ticket, true).unwrap();
    }
    assert_eq!(s.active(), 1);
    assert_eq!(
        s.cancel(repeat, |c| assert_eq!(c.outcome, Outcome::Cancelled)),
        Ok(1)
    );
    assert_eq!(s.active(), 0);
}
#[test]
fn too_many_waiters_for_one_signal_is_distinct_from_transient_pressure() {
    let mut s = Scheduler::<u8, 2, 1>::new();
    let r = req(1, Trigger::On(Input::next(ID)));
    let first = s.submit(AT, r, count, status).unwrap();
    s.submit(AT, r, count, status).unwrap();
    assert_eq!(s.event(event(3)), Err(ScheduleError::Fanout(2)));
    s.cancel(first, |_| {}).unwrap();
    assert_eq!(s.event(event(3)), Ok(1));
}
#[test]
fn nested_cancellation_walks_shared_older_jobs_once() {
    let mut s = Scheduler::<u8, 4, 4>::new();
    let a = s
        .submit(AT, req(1, Trigger::Immediate), count, status)
        .unwrap();
    let ids = [a];
    let mut child = req(2, Trigger::On(Input::Fence(A)));
    child.nested = &ids;
    let b = s.submit(AT, child, count, status).unwrap();
    let direct = [a, b];
    let mut group = req(3, Trigger::On(Input::Fence(B)));
    group.nested = &direct;
    let parent = s.submit(AT, group, count, status).unwrap();
    let mut cancelled = Vec::new();
    assert_eq!(s.cancel(parent, |c| cancelled.push(c.id)), Ok(3));
    assert_eq!(cancelled, [a, b, parent]);
    assert_eq!(s.queued(), 0);
    assert_eq!(s.active(), 0);
    assert_eq!(s.cancel(a, |_| {}), Err(ScheduleError::Unknown(a)));
}
#[test]
fn periodic_batches_skip_elapsed_slots_without_drift_and_stop_on_failure() {
    let mut s = Scheduler::<u8, 1, 4>::new();
    let r = req(
        4,
        Trigger::Periodic {
            period: ms(10),
            batch: 2,
        },
    );
    s.submit(AT, r, count, status).unwrap();
    assert_eq!(s.advance(AT + ms(9)), Ok(0));
    assert_eq!(s.advance(AT + ms(35)), Ok(1));
    let d = s.dispatch(AT + ms(35), Context::Worker).unwrap();
    assert_eq!(d.triggered, AT + ms(10));
    let partial = s.finish(d.ticket, true).unwrap();
    assert!(!partial.publish);
    assert_eq!(partial.event, None);
    assert_eq!(s.deadline(), Some(AT + ms(40)));
    assert_eq!(s.advance(AT + ms(40)), Ok(1));
    let d = s.dispatch(AT + ms(40), Context::Worker).unwrap();
    assert_eq!(d.index, 1);
    let batch = s.finish(d.ticket, true).unwrap();
    assert!(batch.publish && batch.retained);
    assert_eq!(batch.count, 2);
    assert_eq!(batch.event, Some(PASS));
    s.advance(AT + ms(50)).unwrap();
    s.advance(AT + ms(60)).unwrap();
    let d = s.dispatch(AT + ms(61), Context::Worker).unwrap();
    let err = s.finish(d.ticket, false).unwrap();
    assert_eq!(err.count, 1);
    assert_eq!(err.outcome, Outcome::ProgramFailed);
    assert_eq!(s.active(), 0);
    assert_eq!(s.queued(), 0);
}

#[test]
fn submission_limits_and_end_of_clock() {
    let mut s = Scheduler::<u8, 1, 1>::new();
    let inputs = [Input::Fence(Fence(9)); 17];
    for n in [0, 2, 17] {
        let r = req(
            1,
            Trigger::When(Condition {
                mode: Combine::All,
                inputs: &inputs[..n],
            }),
        );
        assert_eq!(s.submit(AT, r, count, status), Err(ScheduleError::Inputs));
    }
    let mut every = req(1, Trigger::Every(ID));
    every.fences = &[Fence(7)];
    assert_eq!(
        s.submit(AT, every, count, status),
        Err(ScheduleError::Fences)
    );
    let r = req(
        1,
        Trigger::Periodic {
            period: ns(5),
            batch: u16::MAX,
        },
    );
    let now = Instant::from_nanos(u64::MAX - 4);
    assert_eq!(s.submit(now, r, count, status), Err(ScheduleError::Period));
    s.submit(Instant::from_nanos(u64::MAX - 10), r, count, status)
        .unwrap();
    s.advance(now).unwrap();
    let d = s.dispatch(now, Context::Worker).unwrap();
    assert!(s.finish(d.ticket, true).unwrap().retained);
    let end = Instant::from_nanos(u64::MAX);
    s.advance(end).unwrap();
    let d = s.dispatch(end, Context::Worker).unwrap();
    let c = s.finish(d.ticket, true).unwrap();
    assert!(!c.retained && c.publish);
    assert_eq!(s.deadline(), None);
}

proptest! {
    #[test]
    fn forward_timer_preserves_cadence(phase in 0u32..10000,step in 1u32..10000,late in 0u32..1_000_000){
        let mut s=Scheduler::<u8,1,1>::new();
        let r=req(1,Trigger::Periodic{period:ns(u64::from(step)),batch:1});
        let start=Instant::from_nanos(u64::from(phase));
        s.submit(start,r,count,status).unwrap();
        let now=start+ns(u64::from(late)+u64::from(step));
        prop_assert_eq!(s.advance(now),Ok(1));
        let d=s.dispatch(now,Context::Worker).unwrap();
        s.finish(d.ticket,true).unwrap();
        let next=s.deadline().unwrap();
        prop_assert!(next>now&&next<=now+ns(u64::from(step)));
        prop_assert_eq!((next-start).as_nanos()%u128::from(step),0);
    }

    #[test]
    fn every_notification_remains_ordered(n in 1u64..=16){
        let mut s=Scheduler::<u8,1,16>::new();
        s.submit(AT,req(1,Trigger::Every(ID)),count,status).unwrap();
        for k in 1..=n{
            let mut e=event(k);e.at=AT+ns(k);
            prop_assert_eq!(s.event(e),Ok(1));
        }
        for k in 1..=n{
            let d=s.dispatch(AT+ns(n),Context::Worker).unwrap();
            prop_assert_eq!(d.triggered,AT+ns(k));
            s.finish(d.ticket,true).unwrap();
        }
        prop_assert_eq!(s.flush(|_|{}),Ok(1));
    }
}
