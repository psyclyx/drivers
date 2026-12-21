//! Circular buffer span invariants.
use crate::spans;
#[kani::proof]
fn bounds() {
    let cap: usize = kani::any();
    let off: usize = kani::any();
    let n: usize = kani::any();
    if let Some([a, b]) = spans(cap, off, n) {
        assert!(a.start == off && a.end <= cap);
        assert!(b.start == 0 && b.end <= off);
        assert_eq!(a.end - a.start + b.end, n);
        assert!(b.end == 0 || a.end == cap);
    } else {
        assert!(off >= cap || n > cap);
    }
}

#[kani::proof]
#[kani::unwind(3)]
fn qmi_publication_requires_exact_header() {
    use crate::qmi::{Channel, State};
    use ::qmi::{Header, Kind};
    let transaction: u16 = kani::any();
    let id: u16 = kani::any();
    let response: bool = kani::any();
    let mut channel = Channel::new([0; 7], [0; 7]).unwrap();
    let header = Header::request(transaction, id);
    let encoded = if response { header.response() } else { header };
    let result = channel.begin(&hw::NopHal, |bytes, _| Ok(encoded.write(bytes, 0)?));
    assert_eq!(result.is_ok(), transaction == 1 && !response);
    if let Ok(key) = result {
        assert_eq!(key.kind, Kind::Request);
        assert_eq!(key.id, id);
        assert_eq!(channel.pending(), Some(key));
        assert!(channel.cancel_unsent(&hw::NopHal).is_ok());
    }
    assert_eq!(channel.state(), State::Idle);
    assert!(channel.pending().is_none());
}
#[kani::proof]
#[kani::unwind(3)]
fn invalid_qmi_encoder_length() {
    use crate::qmi::{Channel, State};
    let size: usize = kani::any();
    let mut channel = Channel::new([0; 7], [0; 7]).unwrap();
    assert!(channel.begin(&hw::NopHal, |_, _| Ok(size)).is_err());
    assert_eq!(channel.state(), State::Idle);
}

#[kani::proof]
#[kani::unwind(3)]
fn qmi_auxiliary_identity() {
    use crate::qmi::Channel;
    use ::qmi::Header;
    let mut channel = Channel::new([0; 7], [0; 7]).unwrap();
    let primary = channel
        .begin(&hw::NopHal, |dst, txn| {
            Ok(Header::request(txn, kani::any()).write(dst, 0)?)
        })
        .unwrap();
    let id: u16 = kani::any();
    let auxiliary = channel.auxiliary(id);
    assert_ne!(auxiliary.transaction, primary.transaction);
    assert_eq!(id, auxiliary.id);
    assert_eq!(channel.pending(), Some(primary));
    assert!(!auxiliary.response().matches(primary));
}

#[kani::proof]
#[kani::unwind(9)]
fn typed_service() {
    use crate::qmi::{State, radio::Client};
    use ::qmi::{radio::Empty, wds};
    let id: u32 = kani::any();
    let mut c = Client::new(id, [0; 7], [0; 7]).unwrap();
    assert_eq!(
        c.begin(&hw::NopHal, wds::GetStatus, Empty).is_ok(),
        id == wds::SERVICE
    );
    assert_eq!(c.state() == State::Queued, id == wds::SERVICE);
}
#[kani::proof]
#[kani::unwind(10)]
fn typed_release() {
    use crate::qmi::radio::Client;
    let c = Client::new(1, kani::any::<[u8; 7]>(), kani::any::<[u8; 8]>()).unwrap();
    let (a, b) = c.into_buffers();
    assert_eq!(a, [0; 7]);
    assert_eq!(b, [0; 8]);
}

fn snapshot() -> crate::cyclic::Snapshot {
    use crate::cyclic::{Flow, Snapshot};
    Snapshot {
        generation: kani::any(),
        channel: kani::any(),
        flow: if kani::any() {
            Flow::Input
        } else {
            Flow::Output
        },
        buffer: hw::Segment::new(hw::BusAddr(kani::any()), kani::any()),
        cursor: kani::any(),
        tx: kani::any(),
        rx: kani::any(),
    }
}
#[kani::proof]
fn checked_publication() {
    let s = snapshot();
    let n: u32 = kani::any();
    if let Some(next) = s.advanced(n) {
        assert!(next.valid());
        assert_eq!(next.pending(), s.pending() + n);
        assert_eq!(next.remote(), s.remote());
        assert_eq!(next.buffer, s.buffer);
        assert_eq!((next.generation, next.channel), (s.generation, s.channel));
        let sum = u64::from(s.cursor) + u64::from(n);
        let offset = u64::from(next.cursor);
        assert!(offset == sum || offset + u64::from(s.buffer.len) == sum);
    }
}
#[kani::proof]
fn peer_consumption_preserves_reserved_output() {
    let old = snapshot();
    assert!(!old.follows(crate::cyclic::Snapshot {
        generation: old.generation.wrapping_add(1),
        ..old
    }));
    assert!(!old.follows(crate::cyclic::Snapshot {
        channel: old.channel.wrapping_add(1),
        ..old
    }));
    let new = crate::cyclic::Snapshot {
        rx: kani::any(),
        ..old
    };
    let bytes: u32 = kani::any();
    if new.follows(old) && old.advanced(bytes).is_some() {
        assert!(new.advanced(bytes).is_some());
    }
}
