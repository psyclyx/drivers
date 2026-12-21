//! Packet bounds and checksum arithmetic.
use crate::{Headers, checksum::fold, packet::half};
#[kani::proof]
fn folding() {
    let value: u32 = kani::any();
    let folded = fold(value);
    assert_eq!(folded == 0, value == 0);
    if value <= 65535 {
        assert_eq!(u32::from(folded), value);
    }
}
#[kani::proof]
#[kani::unwind(5)]
fn network_order() {
    let pair: [u8; 2] = kani::any();
    assert_eq!(half(&pair, 0), u16::from_be_bytes(pair));
}
#[kani::proof]
#[kani::unwind(9)]
fn tcp_offset() {
    let mut b = [0; 40];
    b[0] = 0x45;
    b[9] = 6;
    b[32] = kani::any();
    if let Ok(h) = Headers::template(&b) {
        assert_eq!(h.header_len(), 40);
        assert_eq!(h.checksum(), 36);
    }
}

#[kani::proof]
#[kani::unwind(10)]
fn udp_lengths() {
    let mut b = [0; 28];
    b[0] = 0x45;
    b[9] = 17;
    b[2] = kani::any();
    b[3] = kani::any();
    b[24] = kani::any();
    b[25] = kani::any();
    if let Ok(h) = Headers::parse(&b) {
        assert_eq!(h.header_len(), 28);
        assert_eq!(b[3], 28);
        assert_eq!(b[25], 8);
        assert_eq!(h.payload_len(), 0);
    }
}
#[kani::proof]
#[kani::unwind(10)]
fn ipv6_packet_extent() {
    let mut b = [0; 60];
    b[0] = 0x60;
    b[6] = 6;
    b[52] = 0x50;
    b[4] = kani::any();
    b[5] = kani::any();
    if let Ok(h) = Headers::parse(&b) {
        assert_eq!(h.header_len(), 60);
        assert_eq!(h.ip_len(), 40);
        assert_eq!(h.checksum(), 56);
    }
}
#[kani::proof]
#[kani::unwind(8)]
fn odd_splits() {
    let a: [u8; 3] = kani::any();
    let mut sum = crate::Sum::default();
    sum.add(&a[..1]);
    sum.add(&a[1..]);
    let mut all = crate::Sum::default();
    all.add(&a);
    assert_eq!(sum, all);
}
#[kani::proof]
#[kani::unwind(9)]
fn segment_limit() {
    let mut b = [0; 48];
    b[0] = 0x60;
    b[6] = 17;
    let h = Headers::template(&b).unwrap();
    let payload: usize = kani::any();
    if let Ok(bytes) = h.size(payload) {
        assert!(payload <= 65527);
        assert_eq!(bytes, payload + 48);
    }
}
