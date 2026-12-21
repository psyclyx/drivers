//! Sensor projections, raster ranges and auxiliary traffic.
use blit::Address;
use exynos_be::{
    Axis, Block, Image, Input, Invalid, Job, Output, Packing, Sensor, Size, Stage,
    mcfp::{self, Mode, Motion, Weights},
    rgbp::{self, Order, Shading},
    yuvp::{Consumers, Distribution, Histogram, Segmentation},
};
use proptest::prelude::*;

#[test]
fn cropped_sensor_preserves_the_two_distinct_fixed_point_paths() {
    // linux: is-hw-api-{rgbp,mcfp,yuvp} sensor, mixer and sharpen
    // size programming. Both radial center signs and a two-bit
    // normalization shift are exercised by this synthetic crop.
    let x = Axis {
        extent: 3025,
        sensor_crop: 11,
        sensor_binning: 2134,
        bns_binning: 1500,
        crop_start: 438,
        crop: 98,
    };
    let sensor = Sensor {
        x,
        y: Axis {
            extent: 2203,
            sensor_crop: 23,
            crop: 84,
            ..x
        },
        shift: 11,
    };
    let size = Size::new(64, 48).unwrap();
    for b in [Block::Rgbp, Block::Mcfp, Block::Yuvp] {
        let r = sensor.radial(b, size).unwrap();
        assert_eq!(r.extent, [3025, 2203]);
        assert_eq!(r.origin, [1425, 1451]);
        assert_eq!(
            r.bins,
            if b == Block::Rgbp {
                [819; 2]
            } else {
                [1255, 1434]
            }
        );
        assert_eq!(r.center, [-22, 88]);
        assert_eq!(r.shift, 7);
        if b == Block::Yuvp {
            assert_eq!(r.steps, [1254, 1434]);
        }
    }
    let shading = Shading {
        step: [211, 223],
        bayer_crop: [9, 7],
        center: None,
    };
    let grid = shading.grid(sensor, size).unwrap();
    assert_eq!(grid.bins, [3277; 2]);
    assert_eq!(grid.crop, [10761, 15833]);
    assert_eq!(grid.radial, [-1461, -1030]);
    let calibrated = Shading {
        center: Some([49, 64]),
        ..shading
    };
    assert_eq!(calibrated.grid(sensor, size).unwrap().radial, [2, 7]);
}

#[test]
fn no_silent_field_truncation_at_extreme_crops() {
    let size = Size::new(16, 16).unwrap();
    let mut sensor = Sensor::native(size);
    sensor.x = Axis {
        extent: 32767,
        crop_start: 32766,
        crop: 1,
        ..sensor.x
    };
    assert_eq!(sensor.radial(Block::Rgbp, size), Err(Invalid::Scale.into()));
    assert_eq!(sensor.radial(Block::Yuvp, size), Err(Invalid::Scale.into()));
    assert_eq!(
        sensor.radial(Block::Mcfp, size).unwrap().center,
        [16384, -8]
    );
    sensor.x.crop_start -= 1;
    assert_eq!(
        sensor.radial(Block::Rgbp, size).unwrap().center,
        [16383, -8]
    );
    sensor.shift = 12;
    assert!(sensor.radial(Block::Mcfp, size).is_err());
    sensor.shift = 0;
    sensor.x.crop = 3;
    assert!(sensor.radial(Block::Rgbp, size).is_err());

    let good = Shading {
        step: [0x000f_ffff, 1],
        bayer_crop: [32, 0],
        center: None,
    };
    assert_eq!(good.grid(sensor, size).unwrap().crop, [0x01ff_ffe0, 0]);
    for bad in [
        Shading {
            step: [1 << 20, 1],
            ..good
        },
        Shading {
            bayer_crop: [33, 0],
            ..good
        },
        Shading {
            step: [0, 1],
            ..good
        },
        Shading {
            bayer_crop: [32766, 0],
            ..good
        },
        Shading {
            center: Some([0, 16]),
            ..good
        },
    ] {
        assert!(bad.grid(sensor, size).is_err());
    }
}

#[test]
fn mixer_history_requires_stable_storage_and_paired_weights() {
    let at = Address::base(3);
    let size = Size::new(32, 18).unwrap();
    let previous = Image::new(1, Packing::Packed10);
    let image = Image::new(2, Packing::Packed10);
    let bad = [
        (Mode::Prepare, Output::Live),
        (Mode::Bypass, Output::Memory(image)),
        (
            Mode::First {
                previous,
                update: at,
            },
            Output::Live,
        ),
        (
            Mode::First {
                previous,
                update: at,
            },
            Output::Both(Image::new(2, Packing::Bits8)),
        ),
        (Mode::Prepare, Output::Memory(Image::new(2, Packing::Lsb10))),
        (
            Mode::Normal {
                previous,
                weights: at,
                update: None,
            },
            Output::Both(image),
        ),
        (
            Mode::Normal {
                previous,
                weights: at,
                update: Some(Address::base(4)),
            },
            Output::Live,
        ),
    ];
    for (mode, output) in bad {
        let frame = mcfp::Frame {
            mode,
            output,
            ..mcfp::Frame::new(size, Input::Live)
        };
        assert!(Job::new(1, Stage::Mcfp(&frame)).loader_bytes().is_err());
    }
    let motion = Motion { at, x: 0, y: 1 };
    let frame = mcfp::Frame {
        motion: Some(motion),
        ..mcfp::Frame::new(size, Input::Live)
    };
    assert!(Job::new(1, Stage::Mcfp(&frame)).loader_bytes().is_err());
}

proptest! {
    #[test]
    fn packing_and_pitch_cover_the_last_pixel(
        w in 8u32..=4096,h in 8u32..=8191,code in 0u32..=15)
    {
        let size=Size::new(w*2,h*2).unwrap();
        if let Some(p)=Packing::from_raw(code) {
            prop_assert_eq!(p as u32,code);
            let bits=match code {0=>8,4=>10,8=>12,5|6|9|10=>16,_=>unreachable!()};
            let pitch=(2*w*bits).div_ceil(128)*16;
            let plane=pitch*h*2;
            let l=p.layout(size).unwrap();
            prop_assert_eq!(p.pitch(size),pitch);
            prop_assert_eq!(l.bytes,[plane,plane,0,0]);
            prop_assert_eq!(l.offsets,[0,plane,0,0]);
            prop_assert_eq!(l.total,2*plane);
        } else {
            prop_assert!(!matches!(code,0|4..=6|8..=10));
        }
    }
    #[test]
    fn native_sensor_and_resample_steps(
        w in 8u32..=4096,h in 8u32..=8191,x in 8u32..=4096,y in 8u32..=8191)
    {
        let source=Size::new(w*2,h*2).unwrap();
        let target=Size::new(x*2,y*2).unwrap();
        let mut f=rgbp::Frame::new(source,Order::Bggr,Output::Live);
        f.target=target;
        let ok=(x..=4*x).contains(&w)&&(y..=4*y).contains(&h);
        prop_assert_eq!(f.steps().is_ok(),ok);
        if ok {
            let exact=|n:u32,d:u32| ((u64::from(n)<<20)/u64::from(d)) as u32;
            prop_assert_eq!(f.steps().unwrap(),[exact(w,x),exact(h,y)]);
        }
        f.detail=Some(Address::base(0));
        prop_assert_eq!(f.detail_shape().is_ok(),x<w&&y<h&&x*h==y*w&&2*w<=5*x);
        let sensor=Sensor::native(source);
        for b in [Block::Rgbp, Block::Mcfp,Block::Yuvp] {
            let r=sensor.radial(b,source).unwrap();
            prop_assert_eq!(r.origin,[0,0]);
            prop_assert_eq!(r.center,[-((w&!1)as i16),-((h&!1)as i16)]);
            prop_assert_eq!(r.bins,[1024,1024]);
            prop_assert_eq!(r.steps,[256,256]);
        }
    }
    #[test]
    fn auxiliary_channels_preserve_stride_units(
        w in 8u32..=4096,h in 8u32..=8191,x in 0u8..6,y in 0u8..6)
    {
        let at=Address::base(0);
        let size=Size::new(w*2,h*2).unwrap();
        for (weight,per_byte) in [(Weights::Nibbles,2),(Weights::Bytes,1)] {
            let p=weight.plane(size);
            prop_assert_eq!(p.width(),w.div_ceil(per_byte).next_multiple_of(2));
            prop_assert_eq!(p.rows(),h);
            prop_assert_eq!(p.pitch(),w.div_ceil(per_byte*16)*16);
            prop_assert_eq!(p.bytes(),p.pitch()*h);
        }
        let motion=Motion{at,x,y}.plane(size);
        prop_assert_eq!(motion.is_ok(),x<=2&&y<=3);
        if let Ok(p)=motion {
            prop_assert_eq!(p.pitch(),w.div_ceil(16<<x)*4);
            prop_assert_eq!(p.rows(),h.div_ceil(8<<y));
        }
        let flags=mcfp::Frame::new(size,Input::Live).saturation_plane();
        prop_assert_eq!(flags.pitch(),w.div_ceil(64)*16);
        let drc=mcfp::Distribution::plane(size);
        prop_assert_eq!(drc.width(),4*(w/8+1));
        prop_assert_eq!(drc.rows(),h/8+1);
    }
    #[test]
    fn side_maps_use_checked_counts_and_receivers(
        width in any::<u16>(),rows in 0u16..=17000,consumers in 0u32..=15,columns in 0u16..1024)
    {
        let at=Address::base(0);
        let seg=Segmentation{at,width,rows,consumers:Consumers(consumers)}.plane();
        let ok=(1..16384).contains(&rows);
        prop_assert_eq!(seg.is_ok(),ok && width!=0 && (1..8).contains(&consumers));
        if let Ok(plane)=seg {prop_assert_eq!(plane.bytes(),u32::from(width)*u32::from(rows));}
        let hist=Histogram{at,rows}.plane();
        prop_assert_eq!(hist.is_ok(),ok);
        if let Ok(p)=hist {prop_assert_eq!(p.pitch(),1024);}
        let d=Distribution{at,columns,rows,dual:true}.plane();
        prop_assert_eq!(d.is_ok(),(1..512).contains(&columns)&&(1..512).contains(&rows));
    }
}
