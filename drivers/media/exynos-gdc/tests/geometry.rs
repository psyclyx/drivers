//! Geometry, precision and storage cross-checks.
mod common;
use blit::{Address, Rect, Storage};
use common::*;
use exynos_gdc::{
    Format, Grid, Image, Invalid, Job, POINTS, Pixel, Revision, Scale, Target, Unsupported, Warp,
    regs::LOADER_BYTES,
};
use proptest::prelude::*;
use sbwc::{Compression, Depth, V27};

#[test]
fn invalid_jobs_rejected_before_publication() {
    let rev = Revision::V1011;
    let reference = job();
    let mut cropped = reference;
    cropped.source.crop = Rect::new(0, 0, 46, 32);
    assert_eq!(cropped.layouts(rev), Err(Invalid::Geometry.into()));
    cropped.warp = Warp::Input(Grid::IDENTITY);
    assert_eq!(cropped.layouts(rev), Err(Invalid::Scale.into()));
    cropped.source.crop = Rect::new(0, 0, 48, 32);
    cropped.layouts(rev).unwrap();
    let mut sample = [0; POINTS];
    sample[POINTS - 1] = 0xff7f_ffff;
    cropped.warp = Warp::Input(Grid {
        vertical: &sample,
        ..Grid::IDENTITY
    });
    assert_eq!(cropped.layouts(rev), Err(Invalid::Grid.into()));
    cropped.warp = Warp::Bypass;
    cropped.source = image(Pixel::Nv12, 0);
    assert_eq!(cropped.layouts(rev), Err(Unsupported::Sampling.into()));
    cropped.destination = Target::Stream {
        format: cropped.source.format,
        width: 96,
        height: 64,
    };
    assert_eq!(cropped.layouts(rev), Err(Unsupported::Stream.into()));
    assert!(cropped.layouts(Revision::V11).unwrap().1.is_none());
}
#[test]
fn every_supported_linear_pair_fits_one_arena() {
    let mut count = 0;
    for a in Pixel::ALL {
        for b in Pixel::ALL {
            let shot = Job::new(7, image(a, 0), image(b, 1), Warp::Input(Grid::IDENTITY));
            let compatible = a.mono() == b.mono() && a.code().vertical() == b.code().vertical();
            for rev in REV {
                assert_eq!(shot.layouts(rev).is_ok(), compatible);
                if let Ok(bytes) = shot.loader_bytes(rev) {
                    assert!(bytes <= LOADER_BYTES && bytes > 1089 * 8);
                    count += 1;
                } else {
                    assert!(!compatible || rev.loader().is_none());
                }
            }
        }
    }
    assert_eq!(count, 219);
}
#[test]
fn signed_samples_and_geometry_limits() {
    assert!(Grid::valid(0x007f_ffff));
    assert!(Grid::valid(0x0080_0000));
    assert!(Grid::valid(0x00ff_ffff));
    assert!(!Grid::valid(0x0100_0000));
    assert!(!Grid::valid(0xff7f_ffff));
    assert!(Grid::valid(0xff80_0000));
    for revision in REV {
        let [width, height] = revision.maximum();
        assert_eq!(Revision::from_raw(revision as u32), Some(revision));
        let format = Format::new(Pixel::P210);
        assert!(format.layout(revision, width, height).is_ok());
        assert_eq!(
            format.layout(revision, width + 2, height),
            Err(Invalid::Geometry.into())
        );
        assert_eq!(
            format.layout(revision, width, height + 2),
            Err(Invalid::Geometry.into())
        );
    }
}
#[test]
fn incompatible_compression_rejected() {
    let fmt = |compression| {
        Format::compressed(sbwc::Format {
            compression,
            depth: Depth::Ten,
        })
    };
    for (r, c) in [
        (Revision::V10Evt0, Compression::Bytes64),
        (Revision::V1011, Compression::Bytes96),
        (Revision::V11, Compression::V27(V27::Footprint)),
        (Revision::V1120, Compression::Lossless32),
        (Revision::V1011, Compression::V27(V27::Quality32)),
    ] {
        assert_eq!(
            fmt(c).layout(r, 640, 480),
            Err(Unsupported::Compression.into())
        );
    }
    let mut f = fmt(Compression::V27(V27::Quality64));
    f.pixel = Pixel::P210;
    assert_eq!(
        f.layout(Revision::V11, 640, 480),
        Err(Unsupported::Compression.into())
    );
    f.pixel = Pixel::Nv12;
    f.pitch[0] = 640;
    assert_eq!(
        f.layout(Revision::V11, 640, 480),
        Err(Invalid::Pitch.into())
    );
}
proptest! {
    #[test]
    fn reference_scale(width in 48..=8192u32,height in 32..=6144u32,
        dst_x in 48..=8192u32,dst_y in 32..=6144u32,output in any::<bool>()){
        let source=Image::new(Format::new(Pixel::Nv12),2*width,2*height,Storage::one(0));
        let target=Target::Memory(Image::new(source.format,2*dst_x,2*dst_y,Storage::one(1)));
        let warp=if output{Warp::Output(Grid::IDENTITY)}else{Warp::Input(Grid::IDENTITY)};
        let result=Scale::new(Revision::V11,&source,&target,warp);
        prop_assert_eq!(result.is_ok(),dst_x<=width*2&&dst_y<=height*2);
        if let Ok(scale)=result{
            for (i,(src,dest,extent)) in [(width,dst_x,16384u64),(height,dst_y,12288)].into_iter().enumerate(){
                let raw=if output{dest}else{src};
                let size=u64::from(raw)*2;
                let sh=7-(extent/size).ilog2().min(7);
                let normalized=(extent<<(8+sh))+size/2;
                prop_assert_eq!(scale.shift[i],sh);
                prop_assert_eq!(u64::from(scale.factors[i]),(normalized/size).min(65535));
                prop_assert_eq!(scale.offset[i],src.saturating_sub(dest)&!1);
                prop_assert_eq!(scale.step[i],(8192*src/dest).min(8192));
                prop_assert!((4096..=8192).contains(&scale.step[i]));
            }
        }
    }
    #[test]
    fn arbitrary_pitches_never_wrap(pixel in prop::sample::select(Pixel::ALL.to_vec()),
        width in 48_u32..8193,height in 32_u32..6145, pitch in prop_oneof![Just(0),0_u32..32769,any::<u32>()]){
        let mut f=Format::new(pixel);
        f.pitch=[pitch.saturating_mul(16),if pixel.mono(){0}else{pitch.saturating_mul(16)}];
        if let Ok(layout)=f.layout(Revision::V1120,2*width,2*height){
            prop_assert_eq!(layout.check(),Ok(()));
            prop_assert!(layout.pitch[0]>=2*width&&layout.pitch[0]<(1<<19));
            prop_assert!(u64::from(layout.bytes[0])>=u64::from(layout.pitch[0])*u64::from(height)*2);
            prop_assert_eq!(layout.bytes[1]==0,pixel.mono());
            prop_assert_eq!(layout.bytes[2]!=0,pixel.packing()==2);
        }
    }
    #[test]
    fn split_planes_include_padding(width in 24_u32..4097,height in 32_u32..6145,full in any::<bool>()){
        let f=Format::new(if full{Pixel::S10b422Vu}else{Pixel::S10b420});
        let dims=(width*4,height*2);
        let layout=f.layout(Revision::V11,dims.0,dims.1).unwrap();
        let rows=dims.1.next_multiple_of(16);
        let main=dims.0.next_multiple_of(64);
        let side=width.next_multiple_of(16);
        let divisor=if full{1}else{2};
        prop_assert_eq!(layout.bytes,[main*rows+256,main*rows/divisor+256,side*rows+256,side*rows/divisor+256]);
        let pair=f.pair(Revision::V11,dims.0,dims.1,Address::new(0,96),Address::new(1,64)).unwrap();
        prop_assert_eq!(pair,Storage::Split([Address::new(0,96),Address::new(1,64),Address::new(0,96+layout.bytes[0]),Address::new(1,64+layout.bytes[1])]));
        prop_assert!(f.pair(Revision::V11,dims.0,dims.1,Address::new(0,u32::MAX),Address::base(1)).is_err());
    }
}
