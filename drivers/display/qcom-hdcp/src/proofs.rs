//! Message windows.
use crate::{
    Message,
    wire::{REQUEST, RESPONSE},
};
use dp::hdcp::modern::{RX_STATUS, STREAM_TYPE};

fn message() -> Message {
    let m = Message::parse(kani::any());
    kani::assume(m.is_some());
    m.unwrap()
}
/// Identifiers survive a round trip.
#[kani::proof]
fn identifiers() {
    let id: u8 = kani::any();
    if let Some(m) = Message::parse(id) {
        assert_eq!(m as u8, id);
    }
}
/// Every message of the sink fits the request buffer, and every window
/// stays clear of the status byte.
#[kani::proof]
fn windows() {
    let m = message();
    let (address, len) = m.window();
    assert!(len < REQUEST);
    assert!(address + len as u32 <= RX_STATUS || address == STREAM_TYPE);
}
/// What is written comes from the reply and stays in the window.
#[kani::proof]
fn lengths() {
    let m = message();
    let body: [u8; RESPONSE - 1] = kani::any();
    let n: usize = kani::any();
    kani::assume(n <= body.len());
    if let Some(len) = m.length(&body[..n]) {
        assert!(len > 0 && len <= n);
        assert!(m.window().0 + len as u32 <= RX_STATUS || m == Message::Type);
        assert!(m == Message::Streams || len == m.window().1);
    }
}
/// Two windows never overlap.
#[kani::proof]
fn disjoint() {
    let (m, n) = (message(), message());
    kani::assume(m != n);
    let ((x, a), (y, b)) = (m.window(), n.window());
    assert!(x + a as u32 <= y || y + b as u32 <= x);
}
