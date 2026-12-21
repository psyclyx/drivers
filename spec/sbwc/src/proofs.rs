//! Invariants of full-width geometry and bounded hardware dimensions.
use super::*;
#[kani::proof]
fn header_pitch_covers_the_last_partial_pair() {
    let width: u32 = kani::any();
    let pitch = header_stride(width);
    let n = width.div_ceil(32).div_ceil(2);
    assert!(pitch >= n && pitch - n < 16);
    assert!(pitch.is_multiple_of(16));
}
#[kani::proof]
fn all_fixed_rates_have_their_declared_size() {
    let depth = Depth::from_ten_bit(kani::any());
    let rate: u8 = kani::any();
    if let Ok(f) = Format::lossy(depth, rate) {
        let raw = if depth == Depth::Ten { 160 } else { 128 };
        let bytes = f.block().unwrap();
        assert!(bytes.is_multiple_of(32));
        assert_eq!(bytes * 100, raw * u32::from(rate));
        assert_eq!(f.pitch(32).unwrap().header, 0);
    }
}
#[kani::proof]
fn video_strides_and_guards() {
    let width = u32::from(kani::any::<u16>());
    let ten: bool = kani::any();
    let align: bool = kani::any();
    let format = Format::lossless(Depth::from_ten_bit(ten), align);
    if let Ok(layout) = Layout::video(format, width, 16) {
        let [y, c] = layout.planes;
        assert_eq!(y.pitch, c.pitch);
        assert_eq!(y.payload - 64, 2 * (c.payload - 64));
        assert_eq!(y.header, 2 * c.header);
        assert!(y.pitch.payload.is_multiple_of(if align { 64 } else { 32 }));
        assert_eq!(
            layout.bytes().unwrap(),
            y.bytes().unwrap() + c.bytes().unwrap()
        );
    }
}
#[kani::proof]
fn legacy_reserve_contains_trailer() {
    let width = u32::from(kani::any::<u16>());
    let rows = u32::from(kani::any::<u8>());
    let format = Format::lossless(Depth::Ten, false);
    if let Ok(plane) = Plane::new(format, width, rows, Component::Luma, Padding::Reserve10) {
        let regular = Plane::new(format, width, rows, Component::Luma, Padding::Guarded).unwrap();
        assert!(plane.covers(regular));
        assert_eq!(
            plane.bytes().unwrap(),
            width.next_multiple_of(32) * 8 * rows + 256
        );
    }
}
#[kani::proof]
fn successful_regions_are_adjacent() {
    let s = Segment::new(hw::BusAddr(kani::any()), kani::any());
    let p = Plane {
        pitch: Pitch {
            payload: kani::any(),
            header: kani::any(),
        },
        payload: kani::any(),
        header: kani::any(),
    };
    if let Ok(mapped) = p.regions(s) {
        let n = p.bytes().unwrap();
        assert!(n <= s.len);
        assert_eq!(mapped.payload.addr, s.addr);
        assert_eq!(mapped.payload.len, p.payload);
        if let Some(h) = mapped.header {
            assert_eq!(mapped.payload.end(), h.addr.0);
            assert_eq!(h.end() - s.addr.0, u64::from(n));
        }
    }
}
#[kani::proof]
fn tight_rows_are_rounded_only_for_chroma() {
    let height: u32 = kani::any();
    let format = Format::lossless(Depth::Eight, false);
    if let Ok(layout) = Layout::new(format, 32, height, Sampling::Yuv420, 1, Padding::Tight) {
        let [y, c] = layout.planes;
        assert_eq!(y.payload / 128, height.div_ceil(4));
        assert_eq!(c.payload / 128, height.div_ceil(8));
        assert_eq!(c.header / 16, height.div_ceil(8));
    }
}

#[kani::proof]
fn v27_has_a_header_after_the_last_block() {
    let width = u32::from(kani::any::<u16>());
    let mode = match kani::any::<u8>() {
        0 => V27::Quality32,
        1 => V27::Quality64,
        _ => V27::Footprint,
    };
    let format = Format {
        depth: Depth::from_ten_bit(kani::any()),
        compression: Compression::V27(mode),
    };
    if let Ok(plane) = Plane::new(format, width, 3, Component::Chroma, Padding::Tight) {
        assert_eq!(plane.header, 64 + header_stride(width) * 3);
        assert_eq!(
            plane.payload / 3,
            format.block().unwrap() * width.div_ceil(32)
        );
    }
}
