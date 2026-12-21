//! Encoding, fan-in, timer and queue invariants.
use crate::{
    ClientQueue, Combine, Condition, Envelope, Event, EventId, Fence, FenceStatus, Flags, Input,
    Scratch, Trigger,
    trigger::{self, Progress, Signal},
};
use hw::Instant;

#[kani::proof]
fn event_identifier_components() {
    let owner: u16 = kani::any();
    let code: u32 = kani::any();
    let flags = Flags(kani::any());
    if let Some(id) = EventId::new(owner, code, flags) {
        assert_ne!(id.raw(), 0);
        assert_ne!(id.base().raw(), 0);
        assert_eq!(id.owner(), owner);
        assert_eq!(id.code(), code);
        assert_eq!(id.flags(), flags);
        assert_eq!(id.overflow().base(), id.base());
    }
    let id = EventId::irq(owner, code);
    assert_eq!(
        id.raw(),
        (1 << 61) | (u64::from(owner) << 32) | u64::from(code)
    );
}

#[kani::proof]
fn periodic_deadline_and_phase() {
    let at = u64::from(kani::any::<u8>());
    let now = u64::from(kani::any::<u8>());
    let period = u64::from(kani::any::<u8>());
    let tick = trigger::forward(Instant::from_nanos(at), Instant::from_nanos(now), period);
    assert_eq!(tick.is_some(), period != 0 && now >= at);
    if let Some(next) = tick {
        let t = next.as_nanos();
        assert!(t > now && t <= now + period);
        assert_eq!((t - at) % period, 0);
    }
}

#[kani::proof]
fn scratch_preserves_unmasked_bits() {
    let mut s = Scratch::new();
    let index: usize = kani::any();
    let bits: u8 = kani::any();
    let value: u8 = kani::any();
    let before: u8 = kani::any();
    if s.modify(index, 255, before).is_some() {
        assert!(index < 16);
        let result = s.modify(index, bits, value).unwrap();
        assert_eq!(result & bits, value & bits);
        assert_eq!(result & !bits, before & !bits);
    } else {
        assert!(index >= 16);
    }
}

#[kani::proof]
#[kani::unwind(6)]
fn repeated_fence_cannot_satisfy_other_input() {
    let nodes = [Input::Fence(Fence(1)), Input::Fence(Fence(2))];
    let trigger = Trigger::When(Condition {
        mode: Combine::All,
        inputs: &nodes,
    });
    let t = Instant::ZERO;
    let (mut state, ready) =
        Progress::start(trigger, t, false, |_| 0, |_| FenceStatus::Pending).unwrap();
    assert!(ready.is_none());
    let idx = if kani::any() { 1 } else { 2 };
    let done = Signal::Fence(Fence(idx), FenceStatus::Success);
    assert!(state.apply(trigger, done, t).is_none());
    assert!(state.apply(trigger, done, t).is_none());
    let ok = kani::any();
    let status = if ok {
        FenceStatus::Success
    } else {
        FenceStatus::Failed
    };
    let r = state
        .apply(trigger, Signal::Fence(Fence(3 - idx), status), t)
        .unwrap();
    assert_eq!(r.failed.is_none(), ok);
    assert!(state.apply(trigger, done, t).is_none());
}

#[kani::proof]
#[kani::unwind(6)]
fn any_condition_waits_for_an_alternative() {
    let nodes = [Input::Fence(Fence(1)), Input::Fence(Fence(2))];
    let trigger = Trigger::When(Condition {
        mode: Combine::Any,
        inputs: &nodes,
    });
    let t = Instant::ZERO;
    let (mut state, ready) =
        Progress::start(trigger, t, false, |_| 0, |_| FenceStatus::Pending).unwrap();
    assert!(ready.is_none());
    let first = Signal::Fence(Fence(1), FenceStatus::Failed);
    assert!(state.apply(trigger, first, t).is_none());
    let ok = kani::any();
    let status = if ok {
        FenceStatus::Success
    } else {
        FenceStatus::Failed
    };
    let r = state
        .apply(trigger, Signal::Fence(Fence(2), status), t)
        .unwrap();
    assert_eq!(r.failed.is_none(), ok);
}

#[kani::proof]
fn full_queue_keeps_first_payload() {
    let mut queue = ClientQueue::<u8, 1, 0>::new(7);
    let event = Event {
        id: EventId::irq(7, 0),
        counter: 1,
        at: Instant::ZERO,
    };
    let first = Envelope {
        event,
        payload: Some(kani::any()),
    };
    let second = Envelope {
        event,
        payload: Some(kani::any()),
    };
    assert!(queue.push(first).is_ok());
    assert_eq!(queue.push(second), Err(second));
    assert!(queue.pop().unwrap().payload.is_none());
    assert_eq!(queue.pop(), Some(first));
    assert!(queue.is_empty());
}
