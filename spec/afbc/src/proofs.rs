//! Grid and allocation bounds.
use crate::{Block, Error, Format, Layout};

fn block() -> Block {
    match kani::any::<u8>() {
        0 => Block::Square,
        1 => Block::Wide,
        _ => Block::ExtraWide,
    }
}
#[kani::proof]
fn grid() {
    let (x, y) = block().dimensions();
    let w: u32 = kani::any();
    let h: u32 = kani::any();
    assert_eq!(x * y, 256);
    let cols = u64::from(w.div_ceil(x)) * u64::from(x);
    let rows = u64::from(h.div_ceil(y)) * u64::from(y);
    assert!(cols >= u64::from(w) && cols - u64::from(w) < u64::from(x));
    assert!(rows >= u64::from(h) && rows - u64::from(h) < u64::from(y));
}
#[kani::proof]
fn extent() {
    let format = match kani::any::<u8>() {
        0 => Format::Rgb16,
        1 => Format::Rgb32,
        2 => Format::Yuv420,
        3 => Format::Yuv422,
        4 => Format::P010,
        _ => Format::P210,
    };
    let w: u32 = kani::any();
    let h: u32 = kani::any();
    match Layout::new(format, block(), w, h) {
        Ok(l) => {
            assert!(w > 0 && h > 0 && l.blocks > 0);
            assert!(
                l.header % 128 == 0 && l.header >= 16 * l.blocks && l.header - 16 * l.blocks < 128
            );
            assert_eq!(l.payload, l.blocks * format.bytes());
            assert_eq!(l.total, l.header + l.payload);
        }
        Err(Error::Empty) => assert!(w == 0 || h == 0),
        Err(Error::Overflow) => assert!(w != 0 && h != 0),
    }
}
