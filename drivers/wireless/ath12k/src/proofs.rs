//! Kani harnesses (`scripts/kani.sh -p ath12k`).
use crate::desc::{BufferAddr, ReoDest, TxCompletion, WbmRelease};
use crate::htt::PeerEvent;
use crate::reo::Update;

/// Every address, manager and cookie that fits comes back as it was.
#[kani::proof]
fn buffer_addr_round_trips() {
    let b = BufferAddr {
        addr: kani::any(),
        manager: kani::any(),
        cookie: kani::any(),
    };
    kani::assume(b.addr < 1 << 40 && b.manager < 16 && b.cookie < 1 << 20);
    assert_eq!(BufferAddr::decode(b.encode()), b);
}
/// No entry from the chip makes a decoder fail, and its cookie stays in its
/// 20 bits.
#[kani::proof]
fn entries_decode_whatever_they_hold() {
    let d: [u32; 8] = kani::any();
    assert!(TxCompletion::decode(d).buffer.cookie < 1 << 20);
    assert!(ReoDest::decode(d).buffer.cookie < 1 << 20);
    assert!(WbmRelease::decode(d).buffer.addr < 1 << 40);
}
/// No message is too short or strange for the parser.
#[kani::proof]
#[kani::unwind(8)]
fn peer_events_parse_any_bytes() {
    let bytes: [u8; 17] = kani::any();
    let n: usize = kani::any();
    kani::assume(n <= bytes.len());
    let _ = PeerEvent::parse(&bytes[..n]);
}
/// A window never leaves its field, nor a sequence number.
#[kani::proof]
fn window_updates_stay_in_their_fields() {
    let (size, ssn) = (kani::any(), kani::any());
    let d = Update::Window { size, ssn }.encode(kani::any(), kani::any());
    assert!(d[5] >> 25 == 0 && d[5] & 0x1c00 == 0);
}
