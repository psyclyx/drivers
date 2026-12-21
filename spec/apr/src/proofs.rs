//! Size, codec and correlation proofs.
use crate::{HEADER, Header, MAX_PAYLOAD, Packet, Reply, service};
#[kani::proof]
fn packet_size() {
    let n: usize = kani::any();
    let mut dst = [0u8; 32];
    let hdr = Header::adsp(service::AFE, 0, 0, 0, 0);
    if let Ok(total) = hdr.write(&mut dst, n) {
        assert!(n <= MAX_PAYLOAD && n <= 12);
        assert!(total == HEADER + n);
        assert!(usize::from(u16::from_le_bytes([dst[2], dst[3]])) == total);
    } else {
        assert!(n > 12);
    }
}
#[kani::proof]
fn basic_response() {
    let cmd = Header::adsp(
        service::CORE,
        kani::any(),
        kani::any(),
        kani::any(),
        kani::any(),
    );
    let status: u32 = kani::any();
    let mut dst = [0; 28];
    let n = cmd.result(&mut dst, status).unwrap();
    assert_eq!(n, 28);
    let packet = Packet::parse(&dst).unwrap();
    assert!(matches!(packet.reply_to(cmd),Ok(Some(Reply::Result(value))) if value==status));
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
        assert!(p.version <= 1);
        assert!(p.header.source.valid() && p.header.destination.valid());
        assert!(p.extension.len().is_multiple_of(4));
    }
}
