//! Byte layout, length and counter checks.
use crate::{HEADER, Header, Kind, MAX_PAYLOAD, Packet};
#[kani::proof]
fn lengths() {
    let n: usize = kani::any();
    let r = Header::command(kani::any(), kani::any(), n);
    assert_eq!(r.is_ok(), n <= MAX_PAYLOAD);
    if let Ok(h) = r {
        assert_eq!(h.len as usize, n + HEADER);
    }
}
#[kani::proof]
fn envelope() {
    let h = Header {
        kind: if kani::any() {
            Kind::NoAck
        } else {
            Kind::Command
        },
        counter: kani::any(),
        len: 8,
        id: kani::any(),
        reply: kani::any(),
    };
    let mut dst = [0; 8];
    assert_eq!(h.write(&mut dst), Ok(8));
    assert_eq!(Header::parse(&dst), Ok(h));
    let p = Packet::parse(&dst).unwrap();
    assert!(p.payload.is_empty());
    assert_eq!(p.header.matches(h), h.kind == Kind::Command);
    let mut other = h;
    other.counter = other.counter.wrapping_add(1);
    assert!(!p.header.matches(other));
}
#[kani::proof]
fn arbitrary_bytes() {
    let b: [u8; 12] = kani::any();
    let len: usize = kani::any();
    kani::assume(len <= b.len());
    if let Ok(p) = Packet::parse(&b[..len]) {
        assert_eq!(p.header.len as usize, len);
        assert_eq!(p.payload.len() + HEADER, len);
        assert!(p.header.kind == Kind::Command || p.header.kind == Kind::NoAck);
    }
}

#[kani::proof]
fn control_range() {
    let region = crate::control::Region {
        handle: kani::any(),
        base: kani::any(),
        size: kani::any(),
    };
    assert_eq!(
        region.valid(),
        region.handle != 0
            && region.size != 0
            && u64::from(region.base) + u64::from(region.size) <= 1u64 << 32
    );
}
#[kani::proof]
#[kani::unwind(20)]
fn control_identity() {
    use crate::control::{Region, Reply, Request};
    let region = Region {
        handle: kani::any(),
        base: kani::any(),
        size: kani::any(),
    };
    let req = Request::Map {
        region,
        mapped: kani::any(),
    };
    let mut b = [0; 25];
    let c: u8 = kani::any();
    if req.encode(c, &mut b).is_ok() {
        assert!(region.valid());
        assert_eq!(req.reply(c, &b), Ok(Reply::Ack));
        let i: usize = kani::any();
        kani::assume(i >= 8 && i < 25);
        b[i] ^= 1;
        assert!(req.reply(c, &b).is_err());
    } else {
        assert!(!region.valid());
    }
}
