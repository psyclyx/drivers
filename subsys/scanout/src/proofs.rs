//! Segment and source-coordinate invariants.
use super::*;
#[kani::proof]
fn dma_extent() {
    let addr: u64 = kani::any();
    let len: u32 = kani::any();
    let plane = Plane::new(Segment::new(BusAddr(addr), len), 0);
    let n: u64 = kani::any();
    let max: u64 = kani::any();
    if plane.check(n, max).is_ok() {
        assert!(n > 0 && n <= u64::from(len));
        assert!(addr + (n - 1) <= max);
    }
}
#[kani::proof]
fn chroma_crop() {
    let image = Image {
        format: Format::Nv12,
        width: 128,
        height: 150,
        planes: [Plane::EMPTY; 4],
    };
    let src = Rect {
        x1: kani::any(),
        y1: kani::any(),
        x2: kani::any(),
        y2: kani::any(),
    };
    if image.check_crop(src).is_ok() {
        assert!(src.x1 >= 0 && src.y1 >= 0 && src.x2 <= 128 && src.y2 <= 150);
        assert!(src.width() >= 2 && src.height() >= 2);
        assert!(src.width() % 2 == 0 && src.height() % 2 == 0);
    }
}
#[kani::proof]
#[kani::unwind(4)]
fn dimensions() {
    let mut layer = Layer::full(Image {
        format: Format::Nv16,
        width: 200,
        height: 64,
        planes: [Plane::EMPTY; 4],
    });
    layer.transform.rotate = kani::any();
    layer.dst = Rect::from_size(kani::any(), kani::any());
    if layer.check(Rect::from_size(1024, 1024), 2, 4).is_ok() {
        let h = if layer.transform.rotate { 200 } else { 64 };
        assert!(layer.dst.height() >= h / 4 && layer.dst.height() <= 2 * h);
    }
}
