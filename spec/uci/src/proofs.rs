//! Bounded wire invariants.
use crate::{Assembler, Command, Frame, Id, Kind, Message};

#[kani::proof]
#[kani::unwind(8)]
fn packet_roundtrip() {
    let id = Id {
        kind: match kani::any::<u8>() & 3 {
            0 => Kind::Data,
            1 => Kind::Command,
            2 => Kind::Response,
            _ => Kind::Notification,
        },
        group: kani::any(),
        opcode: kani::any(),
    };
    let data: [u8; 5] = kani::any();
    let n = kani::any::<u8>() as usize;
    kani::assume(n <= 5);
    let frame = Frame {
        id,
        more: kani::any(),
        payload: &data[..n],
    };
    let mut out = [0; 9];
    if let Ok(written) = frame.encode(&mut out) {
        assert_eq!(written, n + 4);
        assert_eq!(Frame::parse(&out[..written]), Ok(frame));
    }
}

/// The fragments of a message make up the message again, for every limit
/// that splits six bytes and the one that does not, one by one.
#[kani::proof]
#[kani::unwind(9)]
fn fragment_chain() {
    for limit in 1..=6 {
        fragments_of(limit);
    }
}
fn fragments_of(limit: usize) {
    let data: [u8; 6] = kani::any();
    let m = Message {
        id: Id::command(3, 4),
        payload: &data,
    };
    let mut dst = [0; 6];
    let mut a = Assembler::new(&mut dst);
    let mut done = false;
    for f in m.fragments(limit).unwrap() {
        assert!(!done);
        assert!(f.payload.len() <= limit);
        if let Some(got) = a.push(f).unwrap() {
            assert_eq!(got, m);
            done = true;
        }
    }
    assert!(done);
    assert!(a.pending().is_none());
}

#[kani::proof]
#[kani::unwind(8)]
fn init_control() {
    let id: u32 = kani::any();
    let session_type: u8 = kani::any();
    let c = Command::Init { id, session_type };
    let mut dst = [0; 9];
    assert_eq!(c.encode(&mut dst), Ok(9));
    let f = Frame::parse(&dst).unwrap();
    assert_eq!(f.id, c.id());
    assert_eq!(f.payload[..4], id.to_le_bytes());
    assert_eq!(f.payload[4], session_type);
}
/// The records are as many as the first byte says and fill the rest. The
/// proofs differ in the count only: up to one, two, three, and any above, for
/// which six bytes have no room. So a loop ends in its fourth pass.
#[kani::proof]
#[kani::unwind(5)]
fn up_to_one_counted_record() {
    for count in 0..=1 {
        counted_records(count);
    }
}
#[kani::proof]
#[kani::unwind(5)]
fn two_counted_records() {
    counted_records(2);
}
#[kani::proof]
#[kani::unwind(5)]
fn three_counted_records() {
    counted_records(3);
}
#[kani::proof]
#[kani::unwind(5)]
fn too_many_counted_records() {
    let count = kani::any();
    kani::assume(count > 3);
    counted_records(count);
}
fn counted_records(count: u8) {
    let v: [u8; 6] = kani::any();
    let b = [count, v[0], v[1], v[2], v[3], v[4], v[5]];
    if let Ok(values) = crate::response::Tlvs::parse(&b) {
        let mut consumed = 1;
        let mut records = 0;
        for v in values {
            consumed += 2 + v.value.len();
            records += 1;
        }
        assert_eq!(records, usize::from(b[0]));
        assert_eq!(consumed, b.len());
    }
}

#[kani::proof]
#[kani::unwind(4)]
fn data_limit() {
    use crate::session::Version;
    let rev = if kani::any() {
        Version::V1
    } else {
        Version::V2
    };
    let value: u16 = kani::any();
    let tag: u8 = kani::any();
    let [lo, hi] = value.to_le_bytes();
    let b = [1, tag, 2, lo, hi];
    let caps = crate::response::Tlvs::parse(&b).unwrap();
    let limit = rev.data_limit(caps);
    if (rev == Version::V1 && tag == 0x13) || (rev == Version::V2 && tag == 1) {
        if value == 0 {
            assert!(limit.is_err());
        } else {
            assert_eq!(limit, Ok(value));
        }
    } else {
        assert_eq!(limit, Ok(255));
    }
}
#[kani::proof]
fn active_once() {
    use crate::{
        Notice,
        session::{Flow, State},
    };
    let token: u32 = kani::any();
    let mut f = Flow::new(token);
    let state = |state| Notice::Session {
        token,
        state,
        reason: 0,
    };
    f.update(&state(2)).unwrap();
    assert!(f.take());
    f.update(&state(2)).unwrap();
    assert!(!f.available());
    let other: u32 = kani::any();
    let credit = Notice::Credit {
        token: other,
        available: true,
    };
    f.update(&credit).unwrap();
    assert_eq!(f.take(), other == token);
    assert!(!f.take());
    f.update(&state(1)).unwrap();
    assert!(f.update(&state(2)).is_err());
    f.update(&credit).unwrap();
    assert_eq!(f.state(), State::Deinit);
    assert!(!f.take());
}

#[kani::proof]
#[kani::unwind(4)]
fn allocation_width() {
    use crate::{
        ranging::Address,
        session::{Allocation, Schedule},
    };
    let control: u8 = kani::any();
    let wide: bool = kani::any();
    let address = if wide {
        Address::Extended(7)
    } else {
        Address::Short(8)
    };
    let n = usize::from(kani::any::<u8>());
    kani::assume(n <= 128);
    let b = [4; 128];
    let peers = [Allocation {
        address,
        slots: &b[..n],
        stop: false,
    }];
    let c = Command::Schedule(
        3,
        Schedule::Data {
            repetition: 1,
            control,
            peers: &peers,
        },
    );
    if (control & 1 == 1) == wide && n == 1 << ((control & 14) / 2) {
        assert_eq!(c.payload_len(), Ok(8 + if wide { 8 } else { 2 } + n));
    } else {
        assert!(c.payload_len().is_err());
    }
}

#[kani::proof]
#[kani::unwind(6)]
fn multicast_entries() {
    use crate::session::{Multicast, Version};
    let version = if kani::any() {
        Version::V1
    } else {
        Version::V2
    };
    let bytes: [u8; 13] = kani::any();
    let n = usize::from(kani::any::<u8>());
    kani::assume(n <= 13);
    let m = Message {
        id: Id {
            kind: Kind::Notification,
            group: 1,
            opcode: 7,
        },
        payload: &bytes[..n],
    };
    if let Ok(entries) = Multicast::parse(version, m) {
        let v1 = version == Version::V1;
        let head = if v1 { 6 } else { 5 };
        let size = if v1 { 7 } else { 3 };
        assert_eq!(entries.remaining().is_some(), v1);
        assert_eq!(entries.len(), usize::from(bytes[head - 1]));
        assert_eq!(entries.len() * size + head, n);
        let mut used = head;
        for status in entries {
            assert_eq!(status.subsession.is_some(), v1);
            used += size;
        }
        assert_eq!(used, n);
    }
}
