//! Media header examples, field splitting and checked aperture tests.
use hw::{BusAddr, Segment};
use proptest::prelude::*;
use venus::{Error, Grid, Layout, Surface, Tile};

const FORMATS: [Layout; 14] = [
    Layout::Nv12,
    Layout::Nv12Wide,
    Layout::P010,
    Layout::Rgba,
    Layout::Tiled(Tile::Nv12),
    Layout::Tiled(Tile::P010),
    Layout::Tiled(Tile::Tp10),
    Layout::Tiled(Tile::Rgb565),
    Layout::Tiled(Tile::Rgb32),
    Layout::Ubwc(Tile::Nv12),
    Layout::Ubwc(Tile::P010),
    Layout::Ubwc(Tile::Tp10),
    Layout::Ubwc(Tile::Rgb565),
    Layout::Ubwc(Tile::Rgb32),
];
fn map(addr: u64, len: u32) -> Segment {
    Segment::new(BusAddr(addr), len)
}

#[test]
fn media_header() {
    // VENUS_BUFFER_SIZE and VENUS_BUFFER_SIZE_USED for a full-HD picture.
    let cases = [
        (Layout::Nv12, 1920, 3_133_440, 3_133_440),
        (Layout::Nv12Wide, 2048, 4_718_592, 4_718_592),
        (Layout::P010, 3840, 6_266_880, 6_266_880),
        (Layout::Rgba, 7680, 8_355_840, 8_355_840),
        (Layout::Ubwc(Tile::Nv12), 1920, 3_219_456, 3_153_920),
        (Layout::Ubwc(Tile::P010), 3840, 6_299_648, 6_299_648),
        (Layout::Ubwc(Tile::Tp10), 2560, 4_210_688, 4_210_688),
        (Layout::Ubwc(Tile::Rgb565), 3840, 4_214_784, 4_214_784),
        (Layout::Ubwc(Tile::Rgb32), 7680, 8_392_704, 8_392_704),
    ];
    for (layout, stride, size, used) in cases {
        let s = Surface::calculate(layout, 1920, 1080, false).unwrap();
        assert_eq!(
            (s.grid.pitch[0], s.allocation, s.used()),
            (stride, size, used)
        );
    }
}
#[test]
fn split_fields() {
    let layout = Layout::Ubwc(Tile::Nv12);
    let interlaced = Surface::calculate(layout, 641, 481, true).unwrap();
    let progressive = Surface::calculate(layout, 641, 481, false).unwrap();
    assert_eq!(interlaced.used(), 606_208);
    assert_eq!(progressive.used(), 598_016);
    assert_eq!(interlaced.allocation, progressive.allocation);
    let m = map(4096, interlaced.allocation);
    let first = interlaced.addresses(m, 0).unwrap();
    let second = interlaced.addresses(m, 1).unwrap();
    assert_eq!(first[2], 4096);
    assert_eq!(second[2], 4096 + interlaced.grid.total);
    assert!(
        first[2] < first[0] && first[0] < first[3] && first[3] < first[1] && first[1] < second[2]
    );
    assert_eq!(progressive.addresses(m, 1), Err(Error::Fields));
    assert_eq!(
        Surface::calculate(layout, 1920, 1090, true),
        Err(Error::Fields)
    );
    assert_eq!(
        Surface::calculate(Layout::Nv12, 640, 480, true),
        Err(Error::Fields)
    );
}
#[test]
fn dimensions() {
    for f in FORMATS {
        for (w, h) in [(0, 4), (4, 0), (16385, 1), (2, 16385), (u32::MAX, u32::MAX)] {
            assert_eq!(Grid::calculate(f, w, h), Err(Error::Dimensions));
        }
        let top = Grid::calculate(f, 16384, 16384).unwrap();
        assert!(top.total > 0 && top.total < (1 << 31));
        let least = Grid::calculate(f, 1, 1).unwrap();
        assert!(least.total >= 4096);
    }
}
#[test]
fn page_boundaries() {
    let g = Grid::calculate(Layout::Ubwc(Tile::Tp10), 193, 35).unwrap();
    assert_eq!(g.pitch, [512, 512, 64, 64]);
    let end = (1u64 << 32) - u64::from(g.total);
    assert!(g.addresses(map(end, g.total)).is_ok());
    for m in [
        map(end + 4096, g.total),
        map(1024, g.total),
        map(0, g.total - 1),
        map(1u64 << 32, g.total),
    ] {
        assert_eq!(g.addresses(m), Err(Error::Mapping));
    }
}
#[test]
fn linear_pitch_and_plane_padding() {
    let g = Grid::calculate(Layout::Nv12, 127, 13).unwrap();
    assert_eq!(g.pitch, [128, 128, 0, 0]);
    assert_eq!(g.rows, [32, 16, 0, 0]);
    assert_eq!(g.bytes, [4096, 2048, 0, 0]);
    assert_eq!(g.total, 8192);
    assert_eq!(g.addresses(map(4096, g.total)).unwrap(), [4096, 8192, 0, 0]);
}
proptest! {
    #[test]
    fn extents(w in 1u32..=16384,h in 1u32..=16384,f in 0usize..FORMATS.len()){
        let layout=FORMATS[f];
        let g=Grid::calculate(layout,w,h).unwrap();
        let a=g.addresses(map(4096,g.total)).unwrap();
        let mut next=4096;
        for i in [2,0,3,1]{
            if g.bytes[i]==0{prop_assert_eq!((g.pitch[i],g.rows[i],a[i]),(0,0,0));continue}
            prop_assert_eq!(a[i],next);
            prop_assert!(g.pitch[i]*g.rows[i]<=g.bytes[i]);
            next+=g.bytes[i];
        }
        prop_assert_eq!(next.next_multiple_of(4096),4096+g.total);
        prop_assert_eq!(g.bytes[1]!=0,layout.yuv());
        prop_assert_eq!(g.bytes[2]!=0,layout.compressed());
    }
    #[test]
    fn compressed_superset(w in 1u32..=16384,h in 1u32..=16384,t in 0usize..5){
        let tile=[Tile::Nv12,Tile::P010,Tile::Tp10,Tile::Rgb565,Tile::Rgb32][t];
        let raw=Grid::calculate(Layout::Tiled(tile),w,h).unwrap();
        let ubwc=Grid::calculate(Layout::Ubwc(tile),w,h).unwrap();
        prop_assert_eq!(&raw.bytes[..2],&ubwc.bytes[..2]);
        prop_assert_eq!(raw.total+ubwc.bytes[2]+ubwc.bytes[3],ubwc.total);
    }
    #[test]
    fn interlace_reservation(w in 1u32..=1920,h in 1u32..=1920){
        let layout=Layout::Ubwc(Tile::Nv12);
        let progressive=Surface::calculate(layout,w,h,false).unwrap();
        if let Ok(fields)=Surface::calculate(layout,w,h,true){
            prop_assert_eq!(fields.used(),progressive.allocation);
            prop_assert!(fields.used()>=progressive.used());
        }else{prop_assert_eq!(progressive.used(),progressive.allocation);}
    }
}
