//! Alignment, guards and segment containment.
use super::*;
use hw::BusAddr;
#[kani::proof]
fn strides_cover_partial_groups() {
    let width: u32 = kani::any();
    if let Ok(l) = Layout::new(width, 1, Sampling::Yuv420, Packing::Separate) {
        assert!(width > 0 && l.stride >= width && l.stride - width < 64);
        assert!(l.stride % 64 == 0 && l.auxiliary % 16 == 0);
        assert_eq!(l.stride, l.auxiliary * 4);
        assert_eq!(l.planes[0].low, l.auxiliary * 16 + 256);
    }
}
#[kani::proof]
fn guard_and_subsampling() {
    let height: u32 = kani::any();
    let full: bool = kani::any();
    let single: bool = kani::any();
    let sampling = if full {
        Sampling::Yuv422
    } else {
        Sampling::Yuv420
    };
    let packing = if single {
        Packing::Single
    } else {
        Packing::Separate
    };
    if let Ok(l) = Layout::new(64, height, sampling, packing) {
        let [y, c] = l.planes;
        let low = if single { 64 } else { 256 };
        let rows = (y.high - 256) / 64;
        assert!(rows >= height && rows - height < 16 && rows % 16 == 0);
        assert_eq!(y.low, rows * 16 + low);
        let n = if full { rows } else { rows / 2 };
        assert_eq!(c.high, n * 64 + 256);
        assert_eq!(c.low, n * 16 + low);
        assert!(!single || l.bytes().is_ok());
    }
}
#[kani::proof]
fn split_guards_disjoint() {
    let p = Plane {
        high: kani::any(),
        low: kani::any(),
    };
    let area = Segment::new(BusAddr(kani::any()), kani::any());
    if let Ok([a, b]) = p.regions(area) {
        assert_eq!(a.addr, area.addr);
        assert_eq!(a.end(), b.addr.0);
        assert!(a.len != 0 && b.len != 0 && b.end() - a.addr.0 <= u64::from(area.len));
    }
}
#[kani::proof]
fn packed_mapping_never_wraps() {
    let plane = || Plane {
        high: kani::any(),
        low: kani::any(),
    };
    let l = Layout {
        stride: 0,
        auxiliary: 0,
        planes: [plane(), plane()],
    };
    let area = Segment::new(BusAddr(kani::any()), kani::any());
    if let Ok([y, c, yl, cl]) = l.packed(area) {
        assert_eq!(y.end(), yl.addr.0);
        assert_eq!(yl.end(), c.addr.0);
        assert_eq!(c.end(), cl.addr.0);
        assert!(cl.end() - area.addr.0 <= u64::from(area.len));
    }
}
