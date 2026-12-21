//! FIFO and header arithmetic.
use crate::{
    fifo::{advance, available},
    wire::{Header, frame_size},
};
#[kani::proof]
fn cursor_delta() {
    let (capacity, head, tail): (usize, usize, usize) = kani::any();
    if let Some(n) = available(capacity, head, tail) {
        assert!(n < capacity && n.is_multiple_of(8));
        assert_eq!(advance(capacity, tail, n), head);
    }
}
#[kani::proof]
fn padded_frame() {
    let n: usize = kani::any();
    if let Some(size) = frame_size(16, n) {
        assert!(size.is_multiple_of(8) && size >= 16 + n);
        assert!(size - n - 16 < 8);
    }
}
#[kani::proof]
fn header_fields() {
    let bytes: [u8; 8] = kani::any();
    if let Ok(h) = Header::decode(bytes) {
        assert_eq!(h.bytes(), bytes);
    }
}
