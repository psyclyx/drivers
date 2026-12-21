//! Geometry, allocation compatibility and device address boundaries.
use hw::{BusAddr, Segment};
use proptest::prelude::*;
use sbwc::{
    Component, Compression, Depth, Error, Format, Layout, Padding, Plane, Sampling, header_stride,
};

#[test]
fn ten_bit_alignment_changes_both_pitch_and_trailer_position() {
    let short = Format::lossless(Depth::Ten, false);
    let long = Format::lossless(Depth::Ten, true);
    let wide = Layout::video(long, 1920, 1080).unwrap();
    let compact = Layout::video(short, 1920, 1080).unwrap();
    let camera = Layout::new(short, 1920, 1080, Sampling::Yuv420, 16, Padding::Reserve10).unwrap();
    assert_eq!(wide.planes[0].pitch.payload, 60 * 192);
    assert_eq!(compact.planes[0].pitch.payload, 60 * 160);
    assert_eq!(wide.planes[0].payload, 60 * 192 * 270 + 64);
    assert_eq!(compact.planes[0].payload, 60 * 160 * 272 + 64);
    assert_eq!(compact.planes[0].pitch.header, 32);
    assert_eq!(camera.planes[0].bytes(), Ok(1920 * 1088 * 2 + 256));
    assert_eq!(camera.planes[1].bytes(), Ok(1920 * 1088 + 256));
    assert!(camera.covers(compact));
    assert!(!compact.covers(camera));
    assert!(!wide.covers(compact));
}

#[test]
fn partial_block_pairs_round_up_before_header_alignment() {
    assert_eq!(
        [1024, 1025, 1056, 1088].map(header_stride),
        [16, 32, 32, 32]
    );
    let format = Format::lossless(Depth::Eight, true);
    let g2d = Layout::new(format, 1056, 1080, Sampling::Yuv420, 8, Padding::Guarded).unwrap();
    let codec = Layout::video(format, 1056, 1080).unwrap();
    assert_eq!(g2d.planes[0].pitch, codec.planes[0].pitch);
    assert!(!codec.covers(g2d));
    let same = Layout::new(format, 1056, 1088, Sampling::Yuv420, 8, Padding::Guarded).unwrap();
    assert!(same.covers(Layout::video(Format::lossless(Depth::Eight, false), 1056, 1088).unwrap()));
}
#[test]
fn public_views_resist_forged_extents() {
    let format = Format::lossless(Depth::Eight, true);
    let mut image = Layout::video(format, 32, 8).unwrap();
    let s = Segment::new(BusAddr(0x1000), u32::MAX);
    image.planes[0].header = u32::MAX;
    assert_eq!(image.packed(s), Err(Error::Overflow));
    image.planes[0].header = 0;
    image.planes[0].payload = 0;
    assert_eq!(image.packed(s), Err(Error::Mapping));
    let bad = Format {
        depth: Depth::Eight,
        compression: Compression::Bytes128,
    };
    assert_eq!(bad.block(), Err(Error::Format));
    assert_eq!(Format::lossy(Depth::Ten, 50), Err(Error::Format));
}
#[test]
fn zero_and_overflow() {
    let f = Format::lossless(Depth::Eight, false);
    for dims in [(0, 1), (1, 0)] {
        assert_eq!(Layout::video(f, dims.0, dims.1), Err(Error::Size));
    }
    assert_eq!(f.pitch(u32::MAX), Err(Error::Overflow));
    assert_eq!(Layout::video(f, 1, u32::MAX), Err(Error::Overflow));
    assert_eq!(Layout::video(f, 1 << 22, 1 << 20), Err(Error::Overflow));
    assert_eq!(
        Plane::new(f, 12, 4, Component::Luma, Padding::Reserve10),
        Err(Error::Format)
    );
    assert_eq!(
        Layout::new(f, 32, 1, Sampling::Yuv422, 3, Padding::Guarded),
        Err(Error::Size)
    );
}

proptest! {
    #[test]
    fn lossless_planes_match_block_counts(w in 1u32..16385,h in 1u32..12289,ten in any::<bool>(),aligned in any::<bool>()){
        let f=Format::lossless(Depth::from_ten_bit(ten),aligned);
        let l=Layout::video(f,w,h).unwrap();
        let pitch=w.div_ceil(32)*match(ten,aligned){(true,true)=>192,(true,false)=>160,_=>128};
        let header=w.div_ceil(1024)*16;
        let lines=if ten&&aligned{h.div_ceil(8)*8}else{h.div_ceil(16)*16};
        for (i,plane)in l.planes.iter().enumerate(){
            let rows=lines>>(2+i);
            prop_assert_eq!(plane.pitch.payload,pitch);
            prop_assert_eq!(plane.pitch.header,header);
            prop_assert_eq!(plane.payload,pitch*rows+64);
            prop_assert_eq!(plane.header,header*rows+(256>>i));
        }
        prop_assert!(l.covers(l));
    }
    #[test]
    fn fixed_budgets_preserve_active_data(w in 1u32..16385,h in 1u32..12289,i in 0usize..5){
        let (d,rate)=[(8,50),(8,75),(10,40),(10,60),(10,80)][i];
        let f=Format::lossy(Depth::from_ten_bit(d==10),rate).unwrap();
        let video=Layout::video(f,w,h).unwrap();
        let view=Layout::new(f,w,h,Sampling::Yuv420,1,Padding::Tight).unwrap();
        prop_assert!(video.covers(view));
        for p in video.planes{
            prop_assert_eq!(p.pitch.payload,w.div_ceil(32)*d*16*u32::from(rate)/100);
            prop_assert_eq!(p.header,0);
        }
    }
    #[test]
    fn packed_regions_partition_exactly(w in 1u32..16385,h in 1u32..12289,addr in any::<u64>(),full in any::<bool>()){
        let sampling=if full{Sampling::Yuv422}else{Sampling::Yuv420};
        let l=Layout::new(Format::lossless(Depth::Ten,false),w,h,sampling,1,Padding::Tight).unwrap();
        let bytes=l.bytes().unwrap();
        let segments=l.packed(Segment::new(BusAddr(addr),bytes));
        prop_assert_eq!(segments.is_ok(),addr.checked_add(u64::from(bytes)).is_some());
        if let Ok([y,c])=segments{
            prop_assert_eq!(y.payload.addr.0,addr);
            prop_assert_eq!(y.payload.end(),y.header.unwrap().addr.0);
            prop_assert_eq!(y.header.unwrap().end(),c.payload.addr.0);
            prop_assert_eq!(c.payload.end(),c.header.unwrap().addr.0);
            prop_assert_eq!(c.header.unwrap().end()-addr,u64::from(bytes));
        }
        prop_assert_eq!(l.packed(Segment::new(BusAddr(addr),bytes-1)),Err(Error::Mapping));
    }
    #[test]
    fn reserve_uses_full_linear_fallback(w in 1u32..16385,h in 1u32..12289){
        let f=Format::lossless(Depth::Ten,false);
        let image=Layout::new(f,w,h,Sampling::Yuv420,16,Padding::Reserve10).unwrap();
        let linear=w.next_multiple_of(32)*h.next_multiple_of(16);
        prop_assert_eq!(image.bytes(),Ok(3*linear+512));
        prop_assert!(image.covers(Layout::video(f,w,h).unwrap()));
    }
}

#[test]
fn quality_and_footprint_trailers() {
    use sbwc::V27;
    for (m, b) in [
        (V27::Footprint, 64),
        (V27::Quality32, 96),
        (V27::Quality64, 128),
    ] {
        for depth in [Depth::Eight, Depth::Ten] {
            let format = Format {
                depth,
                compression: Compression::V27(m),
            };
            let [y, c] = Layout::video(format, 1056, 66).unwrap().planes;
            assert_eq!(y.payload, 33 * b * 17);
            assert_eq!(c.payload, 33 * b * 9);
            assert_eq!(y.header, 32 * 17 + 64);
            assert_eq!(c.header, 32 * 9 + 64);
            assert_eq!(
                Plane::new(format, 1056, 1, Component::Luma, Padding::Guarded),
                Err(Error::Format)
            );
        }
    }
}
