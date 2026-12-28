//! Ring arithmetic and map bounds.
use crate::{
    ring::Ring,
    wire::{MAP, channel, record},
};
fn any() -> (Ring, u32, u32) {
    let ring = Ring {
        base: 0,
        size: kani::any(),
    };
    let (head, tail): (u32, u32) = kani::any();
    kani::assume(ring.size.is_multiple_of(4) && ring.size >= 4);
    let (Ok(head), Ok(tail)) = (ring.index(head), ring.index(tail)) else {
        kani::assume(false);
        unreachable!()
    };
    (ring, head, tail)
}
/// Used and free bytes add up to the capacity for every accepted index pair.
#[kani::proof]
fn capacity() {
    let (ring, head, tail) = any();
    assert!(head < ring.size && head.is_multiple_of(4));
    let used = ring.used(head, tail);
    assert!(used <= ring.limit());
    assert_eq!(used + ring.free(head, tail), ring.limit());
    assert_eq!(used == 0, head == tail);
}
/// A write within the free bytes adds exactly that many used bytes and never
/// makes a full ring look empty.
#[kani::proof]
fn no_overrun() {
    let (ring, head, tail) = any();
    let bytes: u32 = kani::any();
    kani::assume(bytes.is_multiple_of(4) && bytes <= ring.free(head, tail));
    let next = ring.advance(head, bytes);
    assert!(next < ring.size);
    assert_eq!(ring.used(next, tail), ring.used(head, tail) + bytes);
    let (first, rest) = ring.split(head, bytes);
    assert_eq!(first + rest, bytes as usize);
    assert!(head as usize + first <= ring.size as usize && rest <= ring.size as usize);
}
/// Both rings of an accepted entry lie in the item, after the map.
#[kani::proof]
fn rings_inside_item() {
    let bytes: u32 = kani::any();
    if let Some(c) = channel(kani::any(), kani::any(), kani::any(), bytes as usize) {
        assert!(c.id < 32 && c.incoming.head() >= MAP);
        assert_eq!(
            c.outgoing.head(),
            c.incoming.data() + c.incoming.size as usize
        );
        assert!(c.outgoing.data() + c.outgoing.size as usize <= bytes as usize);
    }
}
/// A record is whole words and holds its headers and data.
#[kani::proof]
fn record_size() {
    let length: u16 = kani::any();
    let n = record(usize::from(length));
    assert!(n.is_multiple_of(4) && n >= 16 + usize::from(length) && n < 20 + usize::from(length));
}
