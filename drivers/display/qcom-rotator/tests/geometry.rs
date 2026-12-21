//! Surface layout, supported version pairs, decimation and resource policy.
use blit::{Rect, Storage};
use hw::{BusAddr, Segment};
use proptest::prelude::*;
use qcom_rotator::{
    Capabilities, Config, Error, Field, Format, Image, Interface, Invalid, Job, Limits, Mode,
    Modifier, Pixel, Ratio, Reservation, Unsupported, Vote,
};

fn version(mdss: u32) -> Capabilities {
    Capabilities::detect(mdss, 0x1001_0007).unwrap()
}
fn config() -> Config {
    let mut iface = Interface::new(1, 5);
    iface.limits = Limits::new(23, 27);
    Config::new(Mode::RegisterDma, iface)
}
fn job(f: Format, w: u32, h: u32) -> Job {
    Job::new(
        Image::new(f, w, h, Storage::one(0)),
        Image::new(f, w, h, Storage::one(1)),
        30,
    )
}
fn nv12() -> Format {
    Format::linear(Pixel::Nv12)
}
fn modern() -> Capabilities {
    version(0x6000_0010)
}

#[test]
fn revision_stepping_and_format_counts() {
    for (revision, ubwc, inline, counters, counts) in [
        (0x3000_0000, 0, false, false, [50, 42]),
        (0x4000_0011, 2, true, false, [78, 74]),
        (0x4001_0031, 2, true, false, [78, 74]),
        (0x5000_0030, 3, true, true, [78, 74]),
        (0x5002_0000, 2, true, true, [78, 74]),
        (0x5003_0002, 2, true, true, [78, 74]),
        (0x5004_0000, 2, false, true, [78, 74]),
        (0x6000_0001, 4, true, true, [78, 74]),
        (0x6003_0000, 0, false, true, [70, 66]),
        (0x6006_0077, 0, false, true, [70, 66]),
        (0x6009_0000, 0, false, true, [70, 66]),
    ] {
        let caps = version(revision);
        assert_eq!(
            (caps.ubwc(), caps.inline(), caps.counters()),
            (ubwc, inline, counters)
        );
        let count = |inline| {
            [false, true].map(|write| {
                Pixel::ALL
                    .into_iter()
                    .map(|p| {
                        Modifier::ALL
                            .into_iter()
                            .filter(|&m| Format::new(p, m).supported(caps, write, inline))
                            .count()
                    })
                    .sum::<usize>()
            })
        };
        assert_eq!(count(false), counts);
        assert_eq!(count(true), if inline { [9, 3] } else { [0, 0] });
    }
    assert_eq!(
        Capabilities::detect(0x4000_0000, 0),
        Err(Unsupported::Revision(0).into())
    );
    assert_eq!(Capabilities::detect(1, 2), Err(Unsupported::Mdss(1).into()));
}
#[test]
fn register_encodings_match_known_words() {
    let rgb = Format::linear(Pixel::Argb8888);
    assert_eq!(rgb.packing(false).unwrap().format, 0x0002_37ff);
    assert_eq!(rgb.packing(false).unwrap().pattern, 0x0302_0001);
    let xrgb = Format::new(Pixel::Xbgr2101010, Modifier::Ubwc);
    let src = xrgb.packing(false).unwrap();
    let dst = xrgb.packing(true).unwrap();
    assert_eq!((src.format, src.pattern), (0x8002_76ff, 0x0301_0002));
    assert_eq!((dst.format, dst.pattern), (0x8022_77ff, src.pattern));
    let p010 = Format::linear(Pixel::P010).packing(true).unwrap();
    assert_eq!((p010.format, p010.pattern), (0x01b4_923f, 0x0201));
    let planar = Format::linear(Pixel::Yuv420);
    assert_eq!(planar.packing(false).unwrap().pattern, 0x0102);
    assert_eq!(planar.packing(true), Err(Unsupported::Format.into()));
}
#[test]
fn tiled_footprints_and_alignment() {
    let p = Format::new(Pixel::Tp10, Modifier::Ubwc)
        .layout(1920, 1080)
        .unwrap();
    assert_eq!(p.pitch, [2560, 2560, 64, 64]);
    assert_eq!(
        p.offsets,
        [p.bytes[2], p.total - p.bytes[1], 0, p.bytes[2] + p.bytes[0]]
    );
    assert!(p.packed(Segment::new(BusAddr(16), p.total)).is_err());
    let rgb = Format::new(Pixel::Abgr8888, Modifier::Ubwc)
        .layout(64, 16)
        .unwrap();
    assert_eq!(rgb.bytes, [4096, 0, 4096, 0]);
    assert_eq!(rgb.offsets, [4096, 0, 0, 0]);
    let venus = Format::new(Pixel::Nv21, Modifier::Venus)
        .layout(2, 2)
        .unwrap();
    assert_eq!(venus.bytes, [262_144, 131_072, 0, 0]);
    let aligned = Format::new(Pixel::Yvu420, Modifier::Aligned16)
        .layout(34, 4)
        .unwrap();
    assert_eq!(aligned.pitch, [48, 32, 32, 0]);
    assert_eq!(aligned.total, 320);
    for (width, height) in [(0, 1), (2, 0), (1, 1), (16384, 2), (2, 16384), (2, 3)] {
        assert_eq!(nv12().layout(width, height), Err(Invalid::Geometry.into()));
    }
}
#[test]
fn exact_downscale_and_unsupported_ratios() {
    let original = Capabilities::detect(0x3000_0000, 0x1000_0000).unwrap();
    for (dst, expected) in [
        (192, Some(0)),
        (128, Some(1)),
        (96, Some(2)),
        (64, None),
        (48, Some(4)),
        (24, Some(8)),
        (12, Some(16)),
        (6, Some(32)),
        (3, Some(64)),
        (2, None),
        (1, None),
    ] {
        let mut req = job(Format::linear(Pixel::Abgr8888), 192, 192);
        req.destination.crop = Rect::from_size(dst, dst);
        assert_eq!(
            req.check(modern(), &config()).ok().map(|v| v.scale),
            expected
        );
        if dst == 128 {
            assert_eq!(
                req.check(original, &config()),
                Err(Unsupported::Scale.into())
            );
        }
    }
    let mut req = job(nv12(), 192, 128);
    req.destination.crop = Rect::from_size(96, 32);
    assert_eq!(
        req.check(modern(), &config()),
        Err(Unsupported::Scale.into())
    );
    req.destination.crop = Rect::from_size(24, 16);
    req.destination.format.modifier = Modifier::Ubwc;
    assert_eq!(
        req.check(modern(), &config()),
        Err(Unsupported::Scale.into())
    );
    let mut tp = job(Format::new(Pixel::Tp10, Modifier::Tiled), 192, 128);
    tp.destination.crop = Rect::from_size(48, 32);
    assert_eq!(
        tp.check(modern(), &config()),
        Err(Unsupported::Scale.into())
    );
}
#[test]
fn reject_changed_color_space_and_bad_field_or_metadata_crop() {
    let c = modern();
    let cfg = config();
    let mut req = job(nv12(), 640, 256);
    for p in [Pixel::Nv16, Pixel::P010, Pixel::Bgr888] {
        req.destination.format = Format::linear(p);
        assert_eq!(req.check(c, &cfg), Err(Invalid::Pair.into()));
    }
    req.destination.format = Format::new(Pixel::Nv12, Modifier::Ubwc);
    req.source.crop = Rect::from_size(128, 128);
    req.destination.crop = Rect::new(256, 128, 128, 128);
    assert_eq!(req.check(c, &cfg), Err(Invalid::Geometry.into()));
    req.destination.crop = Rect::new(512, 128, 128, 128);
    assert!(req.check(c, &cfg).is_ok());
    req.source.format.modifier = Modifier::Tiled;
    req.field = Field::Even;
    assert_eq!(req.check(c, &cfg), Err(Invalid::Geometry.into()));
}
#[test]
fn aggregate_rates_round_up_and_enforce_each_product_limit() {
    let cfg = config();
    let mut a = job(nv12(), 1920, 1080);
    let b = job(Format::new(Pixel::Nv12, Modifier::Ubwc), 1920, 1080);
    let baseline = Reservation::calculate(modern(), &cfg, &[a]).unwrap();
    assert_eq!(
        baseline.vote,
        Vote {
            hz: 20_000_000,
            bytes: 186_624_000
        }
    );
    assert_eq!(baseline.limits, Limits::new(2, 2));
    a.fps = 60;
    let mut b = b;
    b.compression = [Ratio::new(2, 1), Ratio::new(3, 2)];
    let both = Reservation::calculate(modern(), &cfg, &[a, b]).unwrap();
    assert_eq!(both.limits, Limits::new(4, 4));
    let one = (1920_u64 * 1080 * 60 * 10 * 105 * 1_000_000).div_ceil(36 * 100 * 838_000);
    assert_eq!(both.vote.hz, one * 2);
    assert_eq!(both.vote.bytes, 186_624_000 * 2 + 93_312_000 + 124_416_000);
    let mut big = job(nv12(), 3840, 2160);
    big.fps = 120;
    assert_eq!(
        Reservation::calculate(version(0x5003_0000), &cfg, &[big]),
        Err(Invalid::Rate.into())
    );
    assert!(Reservation::calculate(modern(), &cfg, &[big]).is_ok());
    big.fps = 371;
    assert_eq!(
        Reservation::calculate(modern(), &cfg, &[big]),
        Err(Invalid::Rate.into())
    );
    big.fps = 0;
    assert_eq!(
        Reservation::calculate(modern(), &cfg, &[big]),
        Err(Invalid::Rate.into())
    );
}
#[test]
fn product_specific_bus_limits() {
    let check = |mdss, format, w, h, fps| {
        let mut req = job(Format::linear(format), w, h);
        req.fps = fps;
        Reservation::calculate(version(mdss), &config(), &[req])
            .unwrap()
            .limits
    };
    assert_eq!(
        check(0x5004_0000, Pixel::Nv12, 2560, 1600, 60),
        Limits::new(4, 4)
    );
    assert_eq!(
        check(0x5004_0000, Pixel::Nv12, 3840, 2150, 30),
        Limits::new(8, 8)
    );
    assert_eq!(
        check(0x5004_0000, Pixel::Argb8888, 512, 512, 30),
        Limits::new(16, 16)
    );
    assert_eq!(
        check(0x5003_0000, Pixel::Argb8888, 512, 512, 30),
        Limits::new(23, 27)
    );
    assert_eq!(
        check(0x6006_0000, Pixel::Argb8888, 512, 512, 30),
        Limits::new(2, 2)
    );
}
#[test]
fn invalid_configuration_never_panics() {
    let req = job(nv12(), 128, 128);
    let mut cfg = config();
    cfg.performance.margin = Ratio::new(0, 1);
    assert_eq!(
        req.check(modern(), &cfg),
        Err(Error::Invalid(Invalid::Config))
    );
    let mut cfg = config();
    cfg.line_width = 120;
    assert_eq!(req.check(modern(), &cfg), Err(Invalid::Geometry.into()));
}

proptest! {
    #[test]
    fn formats_are_bounded(pixel in 0..Pixel::ALL.len(),modifier in 0..Modifier::ALL.len(),
        width in 0u32..17001,height in 0u32..17001){
        let f=Format::new(Pixel::ALL[pixel],Modifier::ALL[modifier]);
        if let Ok(layout)=f.layout(width,height){
            prop_assert!(f.valid());
            prop_assert!(layout.check().is_ok());
            let region=Segment::new(BusAddr(1<<20),layout.total);
            let packed=layout.packed(region).unwrap();
            for (i,segment) in packed.segments.iter().enumerate(){
                if segment.len!=0{
                    prop_assert!(segment.end()<=region.end());
                    prop_assert!(packed.pitch[i]<=65535);
                    prop_assert!(segment.addr.is_aligned(u64::from(layout.align[i])));
                }
            }
        }
    }
    #[test]
    fn generated_flips_and_dimensions_use_one_ratio(src_w in 1u32..=4096,src_h in 1u32..=8192,
        ratio in 0u32..=8,rotate in any::<bool>()){
        let mut req=job(Format::linear(Pixel::Argb8888),src_w,src_h);
        req.transform.rotate=rotate;
        let (w,h)=req.transform.size(req.source.crop);
        req.destination=Image::new(req.source.format,w>>ratio,h>>ratio,Storage::one(1));
        let result=req.check(modern(),&config());
        prop_assert_eq!(result.is_ok(),ratio<=6&&w%(1<<ratio)==0&&h%(1<<ratio)==0);
    }
    #[test]
    fn larger_rates_never_lower_capacity(a in 1u16..=365,b in 1u16..=365,w in 2u32..4096,h in 2u32..4096){
        let mut req=job(Format::linear(Pixel::Rgb565),w,h);
        req.fps=a.min(b);
        let low=Reservation::calculate(modern(),&config(),&[req]).unwrap();
        req.fps=a.max(b);
        let high=Reservation::calculate(modern(),&config(),&[req]).unwrap();
        prop_assert!(high.vote.hz>=low.vote.hz);
        prop_assert!(high.vote.bytes>=low.vote.bytes);
    }
}
