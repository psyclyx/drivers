//! Size, codec and correlation proofs.
use crate::{Address, Class, HEADER, Header, MAX_PACKET, Packet, Reply};
fn header() -> Header {
    let h = Header {
        source: Address::new(kani::any(), kani::any()),
        destination: Address::new(kani::any(), kani::any()),
        client: kani::any(),
        token: kani::any(),
        opcode: kani::any(),
    };
    kani::assume(h.source.valid() && h.destination.valid());
    h
}
#[kani::proof]
fn packet_size() {
    let n: usize = kani::any();
    let mut dst = [0u8; 40];
    match header().write(&mut dst, n) {
        Ok(total) => {
            assert!(n <= 16 && total == HEADER + n);
            let head = u32::from_le_bytes([dst[0], dst[1], dst[2], dst[3]]);
            assert!((head >> 8) as usize == total && head & 0xff == 0x60);
        }
        Err(_) => assert!(n > 16),
    }
    assert!(MAX_PACKET < 1 << 24);
}
#[kani::proof]
fn header_round_trip() {
    let h = header();
    let mut dst = [0u8; HEADER];
    assert_eq!(h.write(&mut dst, 0), Ok(HEADER));
    assert_eq!(Packet::parse(&dst).unwrap().header, h);
}
#[kani::proof]
fn basic_response() {
    let cmd = header();
    let status: u32 = kani::any();
    let mut dst = [0; 32];
    assert_eq!(cmd.result(&mut dst, status), Ok(32));
    let packet = Packet::parse(&dst).unwrap();
    assert!(matches!(packet.reply_to(cmd), Ok(Some(Reply::Result(v))) if v == status));
    let mut other = cmd;
    other.token ^= 1;
    assert!(matches!(packet.reply_to(other), Ok(None)));
}
#[kani::proof]
fn wire_bounds() {
    let bytes: [u8; 64] = kani::any();
    let n: usize = kani::any();
    kani::assume(n <= 64);
    if let Ok(p) = Packet::parse(&bytes[..n]) {
        assert_eq!(HEADER + p.extension.len() + p.payload.len(), n);
        assert!(p.version <= 1 && p.extension.len().is_multiple_of(4));
        assert!(p.header.source.valid() && p.header.destination.valid());
    }
}
#[kani::proof]
fn class_ignores_the_owner_bits() {
    let op: u32 = kani::any();
    assert_eq!(Class::of(op), Class::of(op & 0x0f00_0000));
}
