//! Exhaustive wire boundaries and bit layouts.
use crate::{board, htc, wmi};

#[kani::proof]
fn header_round_trip() {
    let h = htc::Header {
        eid: kani::any(),
        flags: kani::any(),
        payload_len: kani::any(),
        ctrl0: kani::any(),
        ctrl1: kani::any(),
    };
    let decoded = htc::Header::decode(&h.encode()).unwrap();
    assert_eq!(decoded, h);
}

#[kani::proof]
#[kani::unwind(5)]
fn split_and_walk() {
    let frame: [u8; 16] = kani::any();
    let len: u8 = kani::any();
    kani::assume(len <= 16);
    if let Ok(v) = htc::Frame::parse(&frame[..len as usize]) {
        assert_eq!(v.payload.0, 8);
        assert!(v.payload.0 <= v.payload.1);
        assert_eq!(v.payload.1, v.trailer.0);
        assert!(v.trailer.0 <= v.trailer.1 && v.trailer.1 <= len as usize);
        let mut count = 0u8;
        if htc::for_each_credit(&frame[v.trailer.0..v.trailer.1], |_| count += 1).is_ok() {
            assert!(count <= 1);
        }
    }
}

#[kani::proof]
fn padded_wire_length() {
    let len: usize = kani::any();
    let v = wmi::padded(len);
    assert_eq!(v.is_ok(), len <= 65_532);
    if let Ok(n) = v {
        assert_eq!(n % 4, 0);
        assert!(usize::from(n) >= len && usize::from(n) - len < 4);
    }
}
#[kani::proof]
#[kani::unwind(5)]
fn tlvs_contained() {
    let body: [u8; 12] = kani::any();
    let len: u8 = kani::any();
    kani::assume(len <= 12);
    let mut iter = wmi::Tlvs::new(&body[..len as usize]);
    let mut bytes = 0;
    while let Some(value) = iter.next() {
        let Ok(value) = value else {
            assert!(iter.next().is_none());
            break;
        };
        bytes += 4 + value.value.len();
        assert!(bytes <= len as usize);
        assert_eq!(bytes, iter.offset());
    }
}

#[kani::proof]
#[kani::unwind(4)]
fn board_ie_contained() {
    let b: [u8; 20] = kani::any();
    let len: u8 = kani::any();
    kani::assume(len <= 20);
    for ie in board::ies(&b[..len as usize]) {
        let Ok((at, _, data)) = ie else { break };
        assert!(at + 8 + data.len() <= len as usize);
        assert_eq!(at % 4, 0);
    }
}
