//! Bounds of every length that comes from the other side.
use crate::{event::Event, irq, mem, membuf, rpc, vm};

/// A header survives its encoding.
#[kani::proof]
fn header_round_trip() {
    let more: u8 = kani::any();
    kani::assume(more <= rpc::MAX_MORE);
    let kind = match kani::any::<u8>() & 3 {
        0 => rpc::Kind::More,
        1 => rpc::Kind::Request,
        2 => rpc::Kind::Reply,
        _ => rpc::Kind::Event,
    };
    let h = rpc::Header {
        kind,
        more,
        sequence: kani::any(),
        id: kani::any(),
    };
    let bytes = h.pack();
    assert!(rpc::Header::unpack(&bytes) == Some((h, &[][..])));
}
/// The parts cover a payload, and one part less does not.
#[kani::proof]
fn parts_cover_the_payload() {
    let len: usize = kani::any();
    kani::assume(len <= 1 << 20);
    match rpc::parts(len) {
        Some(more) => {
            assert!(len <= (usize::from(more) + 1) * rpc::PART);
            assert!(more == 0 || len > usize::from(more) * rpc::PART);
        }
        None => assert!(len > rpc::MAX_PAYLOAD),
    }
}
/// No event reads outside of its payload. This one has lists in it, the
/// proof below is about all others.
#[kani::proof]
#[kani::unwind(6)]
fn shared_memory_stays_in_the_payload() {
    events_stay_in_the_payload(0x5110_0011);
}
#[kani::proof]
#[kani::unwind(6)]
fn other_events_stay_in_the_payload() {
    let id = kani::any();
    kani::assume(id != 0x5110_0011);
    events_stay_in_the_payload(id);
}
fn events_stay_in_the_payload(id: u32) {
    let b: [u8; 40] = kani::any();
    let n: usize = kani::any();
    kani::assume(n <= 40);
    if let Some(Event::MemShared { lists, .. }) = Event::parse(id, &b[..n]) {
        let bytes =
            lists.access().count() * 4 + lists.sizes().count() * 8 + lists.attributes().count() * 4;
        assert!(bytes + 32 == n);
    }
}
/// Neither do replies.
#[kani::proof]
#[kani::unwind(4)]
fn replies_stay_in_the_payload() {
    let b: [u8; 50] = kani::any();
    let n: usize = kani::any();
    kani::assume(n <= 50);
    if let Some(a) = mem::Accepted::parse(&b[..n]) {
        assert!(a.ranges().count() * 16 + 4 == n);
    }
    if let Some(r) = vm::Resources::parse(&b[..n]) {
        assert!(r.iter().count() * 44 + 4 == n);
    }
}
/// Neither do requests of another machine.
#[kani::proof]
#[kani::unwind(5)]
fn foreign_requests_stay_in_the_message() {
    let b: [u8; 44] = kani::any();
    let n: usize = kani::any();
    kani::assume(n <= 44);
    if let Some(membuf::Request::Allocate { access, .. }) = membuf::Request::parse(&b[..n]) {
        assert!(access.iter().count() * 4 + 32 == n);
    }
}
/// A request that does not fit is never sent in part.
#[kani::proof]
#[kani::unwind(4)]
fn short_buffers_fail() {
    let mut b = [0; 16];
    let n: usize = kani::any();
    kani::assume(n <= 16);
    let mut w = crate::Writer::new(&mut b[..n]);
    irq::notify(&mut w, kani::any(), irq::Tell::Lent(&[kani::any()]));
    assert!(w.finish() == if n == 16 { Some(16) } else { None });
}
