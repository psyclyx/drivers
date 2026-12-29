//! Symbolic bounds for SMFC geometry, selectors and DMA.
use crate::{
    Bursts, Format, Image, Layout, Rect, Sampling, Stream, Variant, capacity, wire::selectors,
};
use hw::{BusAddr, Segment};
use jpeg::Frame;

#[kani::proof]
#[kani::unwind(4)]
fn disjoint_mappings() {
    let a = Segment::new(BusAddr(kani::any()), kani::any());
    let b = Segment::new(BusAddr(kani::any()), kani::any());
    if Layout::new(a, b).is_ok() {
        assert!(!a.is_empty() && !b.is_empty());
        assert!(a.end() <= 1 << 32 && b.end() <= 1 << 32);
        assert!(a.end() <= b.addr.0 || b.end() <= a.addr.0);
    }
}

#[kani::proof]
#[kani::unwind(4)]
fn burst_coverage() {
    let variant = if kani::any() {
        Variant::Exynos7420
    } else {
        Variant::Exynos8890
    };
    let bytes = u64::from(variant.burst());
    let src = Segment::new(BusAddr(0x1007), 0x2000);
    let layout = Layout::new(src, Segment::new(BusAddr(0x4000), 0x2000)).unwrap();
    let offset: u16 = kani::any();
    let len: u16 = kani::any();
    let sos: u16 = kani::any();
    let s = Stream::new(u32::from(offset), u32::from(len));
    if let Ok(b) = Bursts::new(layout, variant, s, u32::from(sos)) {
        assert!(sos < len && b.count > 0);
        assert_eq!(
            u64::from(b.base),
            src.addr.0 + u64::from(offset) + u64::from(sos)
        );
        let start = u64::from(b.base) & !(bytes - 1);
        let end = start + u64::from(b.count) * bytes;
        let payload = src.addr.0 + u64::from(offset) + u64::from(len);
        assert!(start >= src.addr.0 && end <= src.end());
        assert!(end >= payload && end - payload < bytes);
    }
}

#[kani::proof]
#[kani::unwind(5)]
fn crop_inside_plane() {
    let width: u8 = kani::any();
    let height: u8 = kani::any();
    let Ok(mut i) = Image::packed(Format::Gray, width.into(), height.into(), 0) else {
        return;
    };
    // It is known already, but not to the prover, which would go through the
    // planes of every other format.
    assert_eq!(i.format, Format::Gray);
    i.format = Format::Gray;
    // One 256-byte scan line. Width chooses the padding, all
    // four crop coordinates remain symbolic.
    i.planes[0].stride = 256;
    let crop = Rect {
        left: kani::any(),
        top: kani::any(),
        width: kani::any(),
        height: kani::any(),
    };
    if let Ok(a) = i.addresses(crop, u32::MAX) {
        let a = a[0];
        let stride = a.row + a.skip;
        assert_eq!(stride, i.planes[0].stride);
        assert!(a.rows > 0 && a.row > 0);
        assert_eq!(stride, 256);
        assert!(a.initial + (a.rows - 1) * 256 + a.row <= a.span);
    }
}

#[kani::proof]
#[kani::unwind(6)]
fn color_selectors() {
    let mut f = Frame::new(640, 480, Sampling::Y420);
    let q: u8 = kani::any();
    f.components[0].quant = kani::any();
    f.components[1].quant = q;
    f.components[2].quant = q;
    f.components[1].dc = kani::any();
    f.components[2].ac = kani::any();
    if let Ok(s) = selectors(&f) {
        assert_eq!(s >> 16, 3);
        assert_eq!(s & 3, u32::from(f.components[0].quant));
        assert_eq!((s >> 2) & 3, u32::from(q));
        assert_eq!((s >> 4) & 3, u32::from(q));
        assert_eq!((s >> 6) & 1, u32::from(f.components[1].dc));
        assert_eq!((s >> 9) & 1, u32::from(f.components[2].ac));
    }
}

#[kani::proof]
fn capacity_rounding() {
    let mut f = Frame::new(kani::any(), kani::any(), Sampling::Y444);
    f.restart = 1;
    let len = capacity(&f);
    assert_eq!(len & 63, 0);
    assert!(len >= f.scan_bound() + 1024);
    assert!(len < f.scan_bound() + 1088);
}

#[kani::proof]
#[kani::unwind(3)]
fn camera_formats() {
    let n: u8 = kani::any();
    kani::assume(usize::from(n) < Format::ALL.len());
    let f = Format::ALL[usize::from(n)];
    assert_eq!(
        f.camera(),
        matches!((f.alignment(), f.planes()), ((2, 1), 1) | ((2, 2), 2))
    );
    assert!(f.check_sampling(f.sampling()).is_ok());
    if f.camera() {
        assert_eq!(f.sampling().factors(), f.alignment());
    }
}
