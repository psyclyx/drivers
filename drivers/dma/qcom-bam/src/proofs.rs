//! All valid software cursor positions and hardware offset responses.
use crate::{Cursor, Layout, queue::overlaps};
use hw::{BusAddr, Segment};
#[kani::proof]
fn cursor_push() {
    let mut c = Cursor::arbitrary();
    let before = c;
    let value = c.push();
    assert_eq!(value.is_none(), before.free() == 0);
    if let Some(offset) = value {
        assert_eq!(offset, before.tail());
        assert_eq!(c.head(), before.head());
        assert_eq!(c.pending(), before.pending() + 1);
        assert_eq!(c.free() + 1, before.free());
        assert_ne!(c.head(), c.tail());
    } else {
        assert_eq!(c, before);
    }
}
#[kani::proof]
fn cursor_pop() {
    let mut c = Cursor::arbitrary();
    let before = c;
    let value = c.pop();
    assert_eq!(value.is_none(), before.pending() == 0);
    if let Some(offset) = value {
        assert_eq!(offset, before.head());
        assert_eq!(c.tail(), before.tail());
        assert_eq!(c.pending() + 1, before.pending());
        assert_eq!(c.free(), before.free() + 1);
    } else {
        assert_eq!(c, before);
    }
}
#[kani::proof]
fn completion_bounds() {
    let c = Cursor::arbitrary();
    let raw: u16 = kani::any();
    if let Some(done) = c.completed(raw) {
        assert_eq!(raw % 8, 0);
        assert!(done <= c.pending());
        assert_eq!(done == 0, raw == c.head());
        assert_eq!(done == c.pending(), raw == c.tail());
    }
    assert_eq!(c.completed(c.head()), Some(0));
    assert_eq!(c.completed(c.tail()), Some(c.pending()));
}
#[kani::proof]
fn mapped_intersections() {
    let a = Segment::new(BusAddr(kani::any()), kani::any());
    let b = Segment::new(BusAddr(kani::any()), kani::any());
    kani::assume(a.addr.0 < 1 << 36 && b.addr.0 < 1 << 36);
    assert_eq!(overlaps(a, b), overlaps(b, a));
    assert_eq!(
        overlaps(a, b),
        a.addr.0.max(b.addr.0) < a.end().min(b.end())
    );
}
#[kani::proof]
fn register_windows() {
    let layout = match kani::any::<u8>() {
        0 => Layout::V1_4,
        1 => Layout::V1_7,
        _ => Layout::V2_0,
    };
    let id: u8 = kani::any();
    kani::assume(id < 31);
    let channel = layout.channel(id);
    let next = layout.channel(id + 1);
    assert_eq!(next.ctrl.offset - channel.ctrl.offset, 4096);
    assert!(channel.high.offset < next.ctrl.offset);
    assert_eq!(channel.event.offset - channel.cursor.offset, 24);
    assert!(layout.environment(layout.environments() - 1).attr.offset < channel.ctrl.offset);
}
