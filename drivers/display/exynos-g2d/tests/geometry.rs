//! Field, allocation and admission regressions.
use blit::{Access, Address, Rect, Storage};
use exynos_g2d::{
    Block, Config, Family, Format, Image, Invalid, Job, Layer, Modifier, Pixel, Point, Sbwc, Scale,
    Unsupported, Vote,
    hdr::{Curve, Hdr, Legacy, LegacyGamut, LegacyTone, Modern, Tone},
};
use hw::{BusAddr, Segment};
use proptest::prelude::*;
use scanout::Alpha;
const GS: Family = Family::Zuma;
fn image(pixel: Pixel, w: u32, h: u32) -> Image {
    Image::new(Format::linear(pixel), w, h, Storage::one(0))
}
fn job<'a>(layers: &'a [Layer<'a>]) -> Job<'a> {
    Job::new(image(Pixel::Argb8888, 64, 32), layers, 60)
}

#[test]
fn pixel_fields_and_modifier_flags() {
    for p in Pixel::ALL {
        assert_eq!(Pixel::from_raw(p as u32), Some(p));
        assert_eq!(Format::linear(p).word(), p as u32);
    }
    assert_eq!(Format::linear(Pixel::Argb8888).word(), 0x3210);
    assert_eq!(Format::linear(Pixel::P210).word(), 0x110b_3210);
    assert_eq!(
        Format::new(Pixel::Nv21, Modifier::Sbwc(Sbwc::Lossless)).word(),
        0x0048_3210
    );
    assert_eq!(
        Format::new(Pixel::Rgb565, Modifier::Afbc(Block::Wide)).word(),
        0x0011_5012
    );
    assert_eq!(Pixel::from_raw(0x010a_3210), None);
    for f in [Family::Gs101, Family::Gs201, GS] {
        assert_eq!(f.source(0), Some(if f == GS { 0x300 } else { 0x200 }));
        assert!(f.source(f.layers()).is_none());
    }
}
#[test]
fn linear_padding_and_planar_chroma() {
    let planar = Format::linear(Pixel::Yvu420)
        .layout(GS, Access::Read, 34, 6)
        .unwrap();
    assert_eq!(planar.pitch, [34, 32, 32, 0]);
    assert_eq!(planar.bytes, [204, 96, 96, 0]);
    assert_eq!(planar.offsets, [0, 208, 304, 0]);
    assert_eq!(planar.total, 400);
    let mfc = Format::new(Pixel::Nv12, Modifier::Mfc)
        .layout(GS, Access::Write, 70, 34)
        .unwrap();
    assert_eq!(mfc.bytes, [6144, 3072, 0, 0]);
    assert_eq!(mfc.offsets[1], 6144);
    let full = Format::linear(Pixel::P210Vu)
        .layout(GS, Access::Read, 6, 3)
        .unwrap();
    assert_eq!(full.pitch, [12, 12, 0, 0]);
    assert_eq!(full.offsets[1], 48);
    assert_eq!(full.total, 84);
    let tiled = Format::new(Pixel::Rgb888, Modifier::UOrder);
    assert_eq!(
        tiled.layout(GS, Access::Read, 2, 1),
        Err(Unsupported::Format.into())
    );
    assert_eq!(tiled.layout(GS, Access::Write, 7, 2).unwrap().pitch[0], 32);
}

#[test]
fn stride_and_dimensions_are_checked_before_multiplication() {
    let mut f = Format::linear(Pixel::Rgb565);
    for (w, h) in [(0, 1), (1, 0), (8193, 1), (1, u32::MAX)] {
        assert_eq!(
            f.layout(GS, Access::Read, w, h),
            Err(Invalid::Geometry.into())
        );
    }
    for stride in [63, 16385, u32::MAX] {
        f.stride = stride;
        assert!(f.layout(GS, Access::Read, 32, 2).is_err());
    }
    f.stride = 64;
    assert_eq!(f.layout(GS, Access::Read, 32, 2).unwrap().total, 128);
    f.pixel = Pixel::Nv12;
    assert!(f.layout(GS, Access::Read, 32, 2).is_err());
    assert!(
        Format::linear(Pixel::P010)
            .layout(GS, Access::Read, 32, 1)
            .is_err()
    );
}

#[test]
fn afbc_sizes_and_clip() {
    let mut f = Format::new(Pixel::P010, Modifier::Afbc(Block::Wide));
    let l = f.layout(GS, Access::Read, 34, 18).unwrap();
    assert_eq!(l.bytes, [128, 3072, 0, 0]);
    assert_eq!(l.total, 3200);
    assert!(l.packed(Segment::new(BusAddr(64), 3200)).is_err());
    assert!(f.layout(GS, Access::Write, 34, 18).is_err());
    f.pixel = Pixel::Argb8888;
    // Source size registers contain the last pixel index. A final
    // one-pixel row and column still require their own superblocks.
    let partial = f.layout(GS, Access::Read, 33, 9).unwrap();
    assert_eq!(partial.bytes, [128, 4096, 0, 0]);
    f.pixel = Pixel::Rgb888;
    assert_eq!(
        f.layout(GS, Access::Read, 32, 8),
        Err(Unsupported::Compression.into())
    );
    let background = [Layer::solid(0, Rect::from_size(64, 32))];
    let mut j = job(&background);
    j.target.format.modifier = Modifier::Afbc(Block::Wide);
    j.target.crop = Rect::new(32, 8, 32, 16);
    assert!(j.geometry(GS).is_ok());
    j.target.crop = Rect::new(0, 4, 32, 16);
    assert_eq!(j.geometry(GS), Err(Invalid::Geometry.into()));
    j.target.crop = Rect::from_size(64, 32);
    j.target.storage = Storage::Split([Address::base(0); 4]);
    assert!(j.geometry(GS).is_err());
}

#[test]
fn sbwc_pads_alignment_and_lossy_limits() {
    let mut f = Format::new(Pixel::P010, Modifier::Sbwc(Sbwc::Lossless));
    let p = f.layout(GS, Access::Read, 1920, 1080).unwrap();
    assert_eq!(p.pitch, [9600, 32, 9600, 32]);
    assert_eq!(p.bytes, [2_592_064, 8896, 1_296_064, 4448]);
    let short = f.layout(GS, Access::Read, 32, 4).unwrap();
    assert_eq!(short.bytes, [384, 288, 224, 144]);
    assert_eq!(
        f.layout(GS, Access::Write, 32, 4),
        Err(Invalid::Geometry.into())
    );
    let wider = f.layout(GS, Access::Write, 1056, 16).unwrap();
    assert_eq!(wider.pitch[1], 32);
    f.modifier = Modifier::Sbwc(Sbwc::Bytes128);
    assert_eq!(
        f.layout(Family::Gs101, Access::Read, 64, 8),
        Err(Unsupported::Compression.into())
    );
    assert_eq!(
        f.layout(Family::Gs201, Access::Read, 64, 8).unwrap().bytes,
        [512, 0, 256, 0]
    );
    f.pixel = Pixel::Nv12;
    assert!(f.layout(GS, Access::Read, 64, 8).is_err());
    f.modifier = Modifier::Sbwc(Sbwc::Bytes64);
    assert_eq!(
        f.layout(GS, Access::Read, 64, 8).unwrap().bytes,
        [256, 0, 128, 0]
    );
    f.pixel = Pixel::Nv16;
    assert_eq!(
        f.layout(GS, Access::Write, 32, 4).unwrap().bytes,
        [64, 0, 64, 0]
    );
}
#[test]
fn sbwc_contiguous_headers_and_background() {
    let f = Format::new(Pixel::Nv12, Modifier::Sbwc(Sbwc::Lossless));
    let storage = f
        .sbwc_storage(
            GS,
            Access::Write,
            (64, 32),
            Address::base(1),
            Address::new(2, 32),
        )
        .unwrap();
    let Storage::Split(mut parts) = storage else {
        panic!()
    };
    assert_eq!(parts[1], Address::new(1, 2112));
    assert_eq!(parts[3], Address::new(2, 1120));
    let rect = Rect::from_size(64, 32);
    let l = Layer::image(image(Pixel::Argb8888, 64, 32), rect);
    let mut out = Image::new(f, 64, 32, storage);
    assert_eq!(
        Job::new(out, &[l], 30).geometry(GS),
        Err(Invalid::Layers.into())
    );
    let layers = [Layer::solid(0, rect), l];
    assert!(Job::new(out, &layers, 30).geometry(GS).is_ok());
    parts[1].offset += 16;
    out.storage = Storage::Split(parts);
    assert_eq!(
        Job::new(out, &layers, 30).geometry(GS),
        Err(Invalid::Geometry.into())
    );
    assert!(
        f.sbwc_storage(
            GS,
            Access::Read,
            (64, 32),
            Address::new(0, u32::MAX),
            Address::base(2)
        )
        .is_err()
    );
}

#[test]
fn full_destination_or_covered_clip() {
    let window = Rect::new(8, 8, 8, 8);
    let layers = [Layer::solid(0, window)];
    let mut j = job(&layers);
    assert_eq!(j.geometry(GS), Err(Invalid::Layers.into()));
    j.target.crop = window;
    assert!(j.geometry(GS).is_ok());
    j.target.crop = Rect::new(9, 8, 4, 6);
    j.target.format = Format::linear(Pixel::Nv21);
    assert!(j.geometry(GS).is_err());
    let beyond = [Layer::solid(0, Rect::from_size(65, 32))];
    assert!(job(&beyond).geometry(GS).is_err());
    let negative = [Layer::solid(0, Rect::new(-1, 0, 65, 32))];
    assert!(job(&negative).geometry(GS).is_err());
}

#[test]
fn distinct_register_banks_and_solid_limit() {
    let rect = Rect::from_size(64, 32);
    let layer = Layer::image(image(Pixel::Nv12, 64, 32), rect);
    assert!(job(&[]).geometry(GS).is_err());
    assert!(job(&[layer; 5]).geometry(GS).is_err());
    let mut five = [layer; 5];
    five[0] = Layer::solid(0, rect);
    let g = job(&five).geometry(GS).unwrap();
    assert_eq!(g.banks, [0, 0, 1, 2, 3]);
    assert_eq!(g.update, 0x3e);
    assert_eq!(
        job(&five).geometry(Family::Gs201),
        Err(Invalid::Layers.into())
    );
    assert_eq!(job(&five[..4]).geometry(Family::Gs201).unwrap().update, 15);
}
#[test]
fn unsupported_opaque_alpha_and_rotated_fill() {
    let rect = Rect::from_size(64, 32);
    let mut l = Layer::image(image(Pixel::Argb4444, 64, 32), rect);
    l.blend.alpha = Alpha::Opaque;
    assert_eq!(job(&[l]).geometry(GS), Err(Unsupported::Format.into()));
    l = Layer::solid(0, rect);
    l.transform.rotate = true;
    assert_eq!(job(&[l]).geometry(GS), Err(Invalid::Layers.into()));
}

#[test]
fn checked_area_votes_and_rounded_clock_points() {
    let cfg = Config::new(GS);
    let rect = Rect::from_size(64, 32);
    let layers = [Layer::image(image(Pixel::Abgr8888, 64, 32), rect)];
    let frame = job(&layers);
    let vote = Vote::calculate(&cfg, &[frame]).unwrap();
    assert_eq!(vote.hz, 49_280);
    assert_eq!(vote.read, 491_520);
    assert_eq!(vote.write, 491_520);
    assert_eq!(vote.peak(), 491_520);
    let doubled = Vote::calculate(&cfg, &[frame; 2]).unwrap();
    assert_eq!(doubled.hz, vote.hz * 2);
    assert_eq!(doubled.peak(), vote.peak() * 2);
    let points = [
        Point {
            hz: 100_000,
            level: 3,
        },
        Point {
            hz: 10_000,
            level: 1,
        },
        Point {
            hz: 50_000,
            level: 2,
        },
    ];
    assert_eq!(vote.select(&points).unwrap(), Some(points[2]));
    assert_eq!(doubled.select(&points).unwrap(), Some(points[0]));
    assert_eq!(Vote::IDLE.select(&points).unwrap(), Some(points[1]));
    assert_eq!(Vote::OFF.select(&points).unwrap(), None);
    assert_eq!(doubled.select(&points[1..]), Err(Invalid::Rate.into()));
    let mut bad = cfg;
    bad.throughput.paths[0][0][1] = 0;
    assert_eq!(Vote::calculate(&bad, &[frame]), Err(Invalid::Config.into()));
}

#[test]
fn rotated_420_write_peak_and_z_walk() {
    let mut l = Layer::image(image(Pixel::Nv21, 64, 32), Rect::from_size(32, 64));
    l.transform.rotate = true;
    let layers = [l];
    let frame = Job::new(image(Pixel::Nv12, 32, 64), &layers, 60);
    let g = frame.geometry(GS).unwrap();
    assert_eq!(g.order, 17);
    assert_eq!(g.split, 2);
    assert_eq!(g.scales[0], Scale::IDENTITY);
    let v = Vote::calculate(&Config::new(GS), &[frame]).unwrap();
    assert_eq!(v.write, 2 * v.read);
}

#[test]
fn hdr_layout_and_field_checks() {
    let mut tone = Tone {
        luma: [1; 3],
        mix: [8191, 8191, 16383, 8191],
        curve: Curve {
            x: [0; 48],
            y: [8191; 48],
        },
    };
    let valid = Hdr::Modern(Modern {
        tone: Some(&tone),
        ..Modern::default()
    });
    assert!(valid.validate(GS).is_ok());
    assert_eq!(valid.validate(Family::Gs201), Err(Unsupported::Hdr.into()));
    tone.curve.y[47] = 8192;
    assert_eq!(
        Hdr::Modern(Modern {
            tone: Some(&tone),
            ..Modern::default()
        })
        .validate(GS),
        Err(Invalid::Hdr.into())
    );
    assert_eq!(
        Hdr::Legacy(Legacy::default()).validate(Family::Gs201),
        Err(Invalid::Hdr.into())
    );
}

#[test]
fn excessive_hdr_and_filter_list_rejected_before_resource_vote() {
    let transfer = Legacy {
        eotf: Some(&Curve {
            x: [1; 129],
            y: [255; 129],
        }),
        gamut: Some(&LegacyGamut {
            coefficients: [1; 9],
            offsets: [0; 3],
        }),
        tone: Some(&LegacyTone {
            luma: [1; 3],
            input: [0, 4095],
            output: [1, 511],
            x: [0; 33],
            y: [1; 33],
        }),
        oetf: Some(&Curve {
            x: [0; 33],
            y: [255; 33],
        }),
    };
    let mut source = Layer::image(image(Pixel::Nv12, 256, 128), Rect::from_size(64, 32));
    source.hdr = Hdr::Legacy(transfer);
    let f = Family::Gs201;
    assert!(job(&[source; 3]).commands(f).is_ok());
    assert_eq!(job(&[source; 4]).commands(f), Err(Invalid::Program.into()));
    assert_eq!(
        Vote::calculate(&Config::new(f), &[job(&[source; 4])]),
        Err(Invalid::Program.into())
    );
}

proptest! {
    #[test]
    fn step_truncates_only_fractional_bits(x in 1u32..=8192,y in 1u32..=8192){
        match Scale::step(x,y){
            Ok(step)=>{
                prop_assert!(step*y<=x*65536);
                prop_assert!((step+1)*y>x*65536);
                prop_assert!(x<=4*y&&y<=8*x);
            },
            Err(_)=>prop_assert!(x>4*y||y>8*x),
        }
    }

    #[test]
    fn packed_extents_are_valid(index in 0usize..22,kind in 0u8..8,width in 1u32..=256,height in 1u32..=512){
        let modifier=match kind{
            0=>Modifier::Linear,1=>Modifier::UOrder,2=>Modifier::Afbc(Block::Square),
            3=>Modifier::Afbc(Block::Wide),4=>Modifier::Mfc,
            5=>Modifier::Sbwc(Sbwc::Lossless),6=>Modifier::Sbwc(Sbwc::Bytes64),_=>Modifier::Sbwc(Sbwc::Bytes96),
        };
        let fmt=Format::new(Pixel::ALL[index],modifier);
        if let Ok(layout)=fmt.layout(GS,Access::Write,width*32,height*16){
            prop_assert!(layout.total<=1<<29);
            let mapping=Segment::new(BusAddr(0x1000),layout.total);
            let planes=layout.packed(mapping).unwrap();
            for p in planes.segments{prop_assert!(p.len==0||p.end()<=mapping.end());}
            prop_assert!(layout.packed(Segment::new(mapping.addr,mapping.len-1)).is_err());
        }
    }

    #[test]
    fn increasing_fps_reserves_at_least_as_much(fps in 1u16..=30000){
        let layers=[Layer::image(image(Pixel::Argb8888,48,48),Rect::from_size(64,32))];
        let mut f=job(&layers);
        let c=Config::new(GS);
        f.fps=fps;
        let a=Vote::calculate(&c,&[f]).unwrap();
        f.fps*=2;
        let b=Vote::calculate(&c,&[f]).unwrap();
        prop_assert!(b.hz>a.hz&&b.read==2*a.read&&b.write==2*a.write);
    }
    #[test]
    fn bandwidth_peak_is_ceil(read in any::<u64>(),write in any::<u64>()){
        let v=Vote{read,write,..Vote::IDLE};
        prop_assert_eq!(u128::from(v.peak()),(u128::from(read)+u128::from(write)).div_ceil(2));
    }
}
