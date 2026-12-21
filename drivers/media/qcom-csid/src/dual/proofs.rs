//! Inclusive crop bounds and optional processing overlap.
use super::Split;
use crate::Crop;

#[kani::proof]
fn stripes_cover_input() {
    let crop = Crop {
        left: kani::any(),
        top: kani::any(),
        width: kani::any(),
        height: kani::any(),
        early_eof: kani::any(),
    };
    let split = Split {
        crop,
        left: kani::any(),
        border: kani::any(),
    };
    if let Ok([left, right]) = split.crops() {
        let [h, v] = crop.words().unwrap();
        let [a, b] = left.words().unwrap();
        let [c, d] = right.words().unwrap();
        assert!(b == v && d == v);
        assert!(a as u16 == h as u16 && c >> 16 == h >> 16);
        assert!(left.width != 0 && right.width != 0);
        assert!(right.left >= left.left);
        assert!(u32::from(right.left) <= 1 + (a >> 16));
        assert!(
            u32::from(left.width) + u32::from(right.width)
                == u32::from(crop.width) + u32::from(split.border[0]) + u32::from(split.border[1])
        );
        assert!(left.early_eof == right.early_eof && right.early_eof == crop.early_eof);
    }
}
