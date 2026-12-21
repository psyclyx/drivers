//! Channel framing, wake eligibility and private inbox invariants.
use crate::{Channel, Control, Endpoint, Flow, Id, Lane, Service, Slot, wire::Message};

#[kani::proof]
fn controls_roundtrip() {
    let raw: u32 = kani::any();
    if let Some(id) = Id::new(raw) {
        let op: u8 = kani::any();
        let command = match op {
            0 => Control::Open(id),
            1 => Control::Close(id),
            2 => Control::Block(id),
            3 => Control::Unblock(id),
            4 => Control::Suspend,
            _ => Control::Resume,
        };
        assert_eq!(Control::parse(&command.encode()), Ok(command));
        assert!(Message::parse(&command.encode()).is_err());
    } else {
        assert!(raw == 0 || raw >> 31 != 0);
    }
}
#[kani::proof]
fn packet_prefix() {
    let bytes: [u8; 8] = kani::any();
    if let Ok(message) = Message::parse(&bytes) {
        assert_eq!(message.non_wake, bytes[3] & 128 != 0);
        assert_ne!(message.id.get(), 0);
        assert_eq!(message.id.get() >> 31, 0);
        let mut copy = [0; 8];
        assert_eq!(message.encode(&mut copy), Ok(8));
        assert_eq!(bytes, copy);
    }
}
#[kani::proof]
fn endpoint_index() {
    let service = match kani::any::<u8>() {
        0 => Service::Usf,
        1 => Service::Chre,
        _ => Service::Bluetooth,
    };
    let lane = if kani::any() {
        Lane::Wake
    } else {
        Lane::NonWake
    };
    let endpoint = Endpoint { service, lane };
    assert!(endpoint.index() < 6);
    assert_eq!(endpoint.index() ^ 1, endpoint.sibling().index());
    assert_eq!(endpoint.sibling().sibling(), endpoint);
}
#[kani::proof]
fn threshold_comparisons() {
    let threshold: u32 = kani::any();
    let occupancy: u32 = kani::any();
    if let Some(flow) = Flow::linux(threshold) {
        assert!(flow.resume < flow.pause);
        assert_eq!(occupancy >= flow.pause, occupancy > threshold);
        assert_eq!(occupancy <= flow.resume, occupancy < threshold);
    } else {
        assert!(threshold == 0 || threshold == u32::MAX);
    }
}
#[kani::proof]
fn private_inbox_and_hysteresis() {
    let mut slots = [Slot::<4>::EMPTY; 3];
    let mut ch = Channel::new(&mut slots, Flow::linux(1).unwrap()).unwrap();
    let id = Id::new(3).unwrap();
    let ep = Endpoint::USF;
    ch.bind(id, ep);
    let payload: [u8; 4] = kani::any();
    let first = Message {
        id,
        non_wake: kani::any(),
        payload: &payload,
    };
    let second = Message {
        id,
        non_wake: false,
        payload: &[],
    };
    let a = ch.push(ep, first).unwrap();
    let b = ch.push(ep.sibling(), second).unwrap();
    assert_eq!(a.wakes(), !first.non_wake);
    assert!(!b.wakes());
    assert_eq!(ch.control(), Some((ep.sibling(), Control::Block(id))));
    ch.sent(Control::Block(id));
    assert!(ch.push(ep, first).is_none());
    let mut dst = [0; 4];
    assert!(ch.receive(&mut dst).is_err());
    assert!(ch.receive(&mut dst[..3]).is_err());
    assert_eq!(ch.queued(), 2);
    assert_eq!(ch.receive(&mut dst), Ok(Some(a)));
    assert_eq!(dst, payload);
    assert!(ch.control().is_none());
    assert_eq!(ch.receive(&mut dst), Ok(Some(b)));
    assert_eq!(ch.control(), Some((ep, Control::Unblock(id))));
}
#[kani::proof]
fn subscriber_counter_wrap() {
    let mut slots = [Slot::<4>::EMPTY; 3];
    let mut ch = Channel::new(&mut slots, Flow::linux(1).unwrap()).unwrap();
    ch.bind(Id::new(2).unwrap(), Endpoint::USF);
    let initial: u32 = kani::any();
    let delta: u32 = kani::any();
    let now = initial.wrapping_add(delta);
    ch.watch(true, initial).unwrap();
    assert_eq!(ch.poll(now).doorbells, delta);
    assert_eq!(ch.poll(now).doorbells, 0);
    ch.watch(false, now).unwrap();
    assert_eq!(ch.poll(kani::any()).doorbells, 0);
}
