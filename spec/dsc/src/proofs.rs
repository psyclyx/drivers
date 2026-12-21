use crate::{Geometry, Range};
#[kani::proof]
fn range() {
    let range = Range {
        min: kani::any(),
        max: kani::any(),
        offset: kani::any(),
    };
    if let Ok(word) = range.encode() {
        assert_eq!(Range::decode(word), range);
    }
}
#[kani::proof]
fn geometry() {
    let g = Geometry {
        width: kani::any(),
        height: kani::any(),
        slice_width: kani::any(),
        slice_height: kani::any(),
    };
    if let Ok(count) = g.slices() {
        assert!(count > 0);
        assert_eq!(
            u32::from(count) * u32::from(g.slice_width),
            u32::from(g.width)
        );
        assert!(g.slice_height >= 2 && g.height > 0);
    }
}

#[kani::proof]
fn chunk() {
    let width: u16 = kani::any();
    kani::assume(width != 0);
    let g = Geometry {
        width,
        height: 2,
        slice_width: width,
        slice_height: 2,
    };
    assert_eq!(g.chunk(128), Ok(width));
}
