use crate::{Cursor, Features, Width, ring::span};
#[kani::proof]
fn short_cursor() {
    let word: u32 = kani::any();
    let p = Width::Short.position(&word.to_le_bytes()).unwrap();
    assert_eq!(p.wrap, word & 65535);
    assert_eq!(p.offset, word >> 16);
}
#[kani::proof]
fn versions() {
    let f = Features {
        version: kani::any(),
        diag: kani::any(),
        sealed: kani::any(),
    };
    assert_eq!(
        f.wide(),
        ((9 << 22) | (2 << 12)..(9 << 22) | (5 << 12)).contains(&f.diag)
    );
}
#[kani::proof]
fn ring_bounds() {
    let cap = u32::from(kani::any::<u8>());
    let pos = Cursor {
        wrap: u32::from(kani::any::<u8>()),
        offset: u32::from(kani::any::<u8>()),
    };
    let end = Cursor {
        wrap: u32::from(kani::any::<u8>()),
        offset: u32::from(kani::any::<u8>()),
    };
    let limit = usize::from(kani::any::<u8>());
    if let Ok(s) = span(Width::Short, pos, end, cap, limit) {
        assert!(s.next.offset < cap && s.start < cap as usize);
        assert!(s.copied <= limit);
        assert!(s.copied + s.remaining <= cap as usize);
        if s.remaining == 0 {
            assert_eq!(s.next, end);
        }
    }
}
