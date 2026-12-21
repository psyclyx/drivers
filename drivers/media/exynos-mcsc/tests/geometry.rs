//! Port layout and geometry independent of the command transport.
mod common;
use blit::{Address, Rect, Storage};
use common::*;
use exynos_mcsc::{
    Axis, Bchs, Compression, Format, Input, Invalid, Job, Masks, Output, Pixel, Rgb, Scale,
    Unsupported, Yuv, events, regs,
};
use proptest::prelude::*;

#[test]
fn downsampling_boundaries_and_post_buffer() {
    let scale = |w, h, p, x, y| Scale::new([w, h], Rect::from_size(w, h), p, [x, y]);
    assert_eq!(scale(8192, 4096, 0, 2048, 1024).unwrap().post, None);
    let s = scale(8192, 4096, 0, 2046, 1024).unwrap();
    assert_eq!(s.poly.destination, [2048, 1024]);
    assert_eq!(s.post.unwrap().destination, [2046, 1024]);
    assert_eq!(scale(8192, 4096, 1, 2050, 16), Err(Invalid::Scale.into()));
    let s = scale(8192, 4096, 1, 2050, 18).unwrap();
    assert_eq!(s.post, None);

    let s = scale(8192, 4096, 1, 2048, 16).unwrap();
    assert_eq!(s.poly.destination, [2048, 256]);
    assert_eq!(s.post.unwrap().vertical.step, 16 << 20);
    assert_eq!(scale(8192, 4096, 4, 32, 16), Err(Invalid::Scale.into()));
    assert_eq!(scale(8192, 4096, 3, 34, 18).unwrap().post, None);
    assert_eq!(
        scale(8192, 4096, 2, 32, 16).unwrap().poly.destination,
        [512, 256]
    );
    assert_eq!(scale(8192, 4096, 0, 30, 16), Err(Invalid::Scale.into()));
    assert_eq!(scale(16, 16, 0, 402, 16), Err(Invalid::Scale.into()));
    assert_eq!(
        scale(16, 16, 0, 400, 400).unwrap().poly.horizontal.phase,
        (1 << 19) / 25
    );
    let s = scale(314, 314, 0, 40, 40).unwrap();
    assert_eq!(s.poly.destination, [78, 78]);
    let s = scale(316, 316, 0, 40, 40).unwrap();
    assert_eq!(s.poly.destination, [80, 79]);
}
#[test]
fn cutoff_rounding_and_phases() {
    for d in 1..=8 {
        let a = Axis::new(8, d).unwrap();
        assert_eq!(a.step, (8 << 20) / d);
        assert_eq!(a.phase, 0);
        assert_eq!(a.filter, (8 - d).min(6) as usize);
    }
    assert_eq!(Axis::new(1, 2).unwrap().phase, 1 << 18);
    assert_eq!(Axis::new(0, 20), Err(Invalid::Geometry.into()));
    assert_eq!(Axis::new(u32::MAX, 1), Err(Invalid::Geometry.into()));
}
#[test]
fn crop_pitch_and_extent_rejections() {
    let crop = |r| Scale::new([256, 128], r, 3, [128, 64]);
    for area in [
        Rect::new(-2, 0, 128, 64),
        Rect::new(0, 0, 0, 64),
        Rect::new(0, 1, 128, 64),
        Rect::new(0, 0, 127, 64),
        Rect::new(200, 0, 128, 64),
        Rect::new(i32::MAX, i32::MIN, u32::MAX, u32::MAX),
    ] {
        assert!(crop(area).is_err());
    }
    let nv = Format::new(Pixel::Yuv(Yuv::Nv12));
    for (w, h) in [(6, 16), (8, 14), (8, 16384), (18, 17), (65536, 16)] {
        assert_eq!(nv.layout(0, w, h), Err(Invalid::Geometry.into()));
    }
    let pitched = |pitch| Format { pitch, ..nv }.layout(0, 96, 64);
    for p in [[80, 96, 0], [96, 98, 0], [96, 0x80000, 0], [96, 96, 16]] {
        assert_eq!(pitched(p), Err(Invalid::Pitch.into()));
    }
    let l = pitched([128, 112, 0]).unwrap();
    assert_eq!(l.offsets, [0, 8192, 0, 0]);
    assert_eq!(l.total, 8192 + 112 * 32);
    assert_eq!(
        Format::new(Pixel::Yuv(Yuv::Nv16Packed10)).layout(1, 18, 64),
        Err(Invalid::Geometry.into())
    );
    assert!(
        Format::new(Pixel::Rgb(Rgb::Abgr8888))
            .layout(1, 65534, 16382)
            .is_ok()
    );
    assert!(
        Format {
            pitch: [0x7fff0, 0, 0],
            ..nv
        }
        .layout(1, 65534, 16382)
        .is_err()
    );
}
#[test]
fn dma_mask_and_selector_round_trip() {
    let mut accepted = 0;
    for id in 0..64 {
        if let Some(yuv) = Yuv::from_raw(id) {
            let p = Pixel::Yuv(yuv);
            assert_eq!(p.selector(), id << 8);
            if Format::new(p).layout(3, 128, 64).is_ok() {
                accepted |= 1u64 << id;
            }
        }
    }
    // Restrict the port mask to defined YUV selectors. Bits 22..29 and 38..39 are reserved.
    assert_eq!(accepted, 0x33_0033_03ff);
    for id in 0..16 {
        if let Some(rgb) = Rgb::from_raw(id) {
            let p = Pixel::Rgb(rgb);
            assert_eq!(p.selector(), 0x8000_0000 | (id << 16));
            assert_eq!(Format::new(p).layout(2, 16, 16).unwrap().total, 1024);
        } else {
            assert!(!matches!(id, 1..=4 | 8 | 9));
        }
    }
}
#[test]
fn lossless_layout_and_arbitration() {
    let blocked = Format {
        compression: Compression::Lossless64,
        ..Format::new(Pixel::Yuv(Yuv::P010))
    };
    let l = blocked.layout(0, 98, 18).unwrap();
    assert_eq!(l.pitch, [768, 768, 16, 16]);
    assert_eq!(l.bytes, [3840, 2304, 80, 48]);
    assert_eq!(l.offsets, [0, 3920, 3840, 6224]);
    l.check().unwrap();
    let (y, c) = (Address::new(0, 32), Address::new(1, 16));
    assert_eq!(
        blocked.compressed_pair(0, 98, 18, y, c).unwrap(),
        Storage::Split([y, c, Address::new(0, 3872), Address::new(1, 2320)])
    );
    assert!(
        blocked
            .compressed_pair(0, 98, 18, Address::new(0, u32::MAX), c)
            .is_err()
    );
    assert_eq!(
        blocked.layout(2, 98, 18),
        Err(Unsupported::Compression.into())
    );
    assert_eq!(
        Format {
            pixel: Pixel::Yuv(Yuv::P210),
            ..blocked
        }
        .layout(0, 96, 64),
        Err(Unsupported::Compression.into())
    );
    let one = Output {
        format: blocked,
        width: 4608,
        height: 32,
        crop: Rect::from_size(1024, 32),
        ..BASIC
    };
    let two = Output {
        port: 1,
        buffers: &TWO,
        ..one
    };
    assert!(generated(1024, 32, &[two, one]).layouts().is_ok());
    assert_eq!(
        generated(1024, 32, &[Output { width: 4610, ..two }, one]).layouts(),
        Err(Invalid::Sram.into())
    );
}
#[test]
fn conflicting_ports_and_controls() {
    assert_eq!(generated(16, 16, &[]).layouts(), Err(Invalid::Port.into()));
    assert_eq!(
        generated(16, 16, &[BASIC, BASIC]).layouts(),
        Err(Invalid::Port.into())
    );
    let layout = |o| generated(16, 16, &[o]).layouts();
    assert_eq!(
        layout(Output { port: 5, ..BASIC }),
        Err(Invalid::Port.into())
    );
    for buffers in [&[][..], &[ONE[0]; 9][..]] {
        assert_eq!(
            layout(Output { buffers, ..BASIC }),
            Err(Invalid::Count.into())
        );
    }
    assert_eq!(
        generated(
            16,
            16,
            &[
                BASIC,
                Output {
                    port: 1,
                    buffers: &[TWO[0]; 2],
                    ..BASIC
                }
            ]
        )
        .layouts(),
        Err(Invalid::Count.into())
    );
    let nv = Output {
        format: Format::new(Pixel::Yuv(Yuv::Nv12)),
        ..BASIC
    };
    assert_eq!(
        Job {
            id: 1,
            input: Input {
                mono: true,
                ..Input::new(16, 16)
            },
            outputs: &[nv]
        }
        .layouts(),
        Err(Unsupported::Format.into())
    );
    for x in [
        Bchs {
            gain: 16384,
            ..Bchs::FULL
        },
        Bchs {
            offset: 1024,
            ..Bchs::FULL
        },
        Bchs {
            chroma: [-16385, 0, 0, 1],
            ..Bchs::FULL
        },
        Bchs {
            chroma_limits: [4, 2],
            ..Bchs::FULL
        },
    ] {
        assert_eq!(
            layout(Output {
                color: Some(x),
                ..nv
            }),
            Err(Invalid::Color.into())
        );
    }
    for out in [
        Output {
            port: 4,
            hwfc: true,
            ..nv
        },
        Output {
            port: 0,
            hwfc: true,
            ..nv
        },
        Output {
            port: 3,
            hwfc: true,
            ..BASIC
        },
    ] {
        assert_eq!(layout(out), Err(Unsupported::Flow.into()));
    }
}
#[test]
fn event_layouts_do_not_alias_the_second_reader() {
    let raw = Masks {
        pipeline: 3,
        auxiliary: 0x8000_0202,
        command: 2,
    };
    let v = events::Layout::V11.decode(raw);
    assert!(!v.image && v.high_frequency);
    assert_eq!(v.color, 0);
    assert_eq!(v.faults.auxiliary, 1 << 9);
    let u = events::Layout::WithImageReader.decode(raw);
    assert!(u.image && !u.high_frequency);
    assert_eq!(u.color, 16);
    assert!(u.faults.empty());
}
#[test]
fn largest_register_images_fit_the_recommended_arena() {
    let crop = Rect::from_size(8192, 4096);
    let sets: [[Storage; 8]; 5] =
        core::array::from_fn(|i| core::array::from_fn(|k| Storage::one((i * 8 + k) as u8)));
    let outputs: [Output; 5] = core::array::from_fn(|i| {
        let format = match i {
            0 | 1 => Format {
                compression: Compression::Lossless64,
                ..Format::new(Pixel::Yuv(Yuv::P010))
            },
            2 => Format::new(Pixel::Rgb(Rgb::Abgr8888)),
            _ => Format::new(Pixel::Yuv(Yuv::Yuv420)),
        };
        Output {
            color: Some(Bchs::STUDIO),
            hwfc: i >= 3,
            ..Output::new(i as u8, crop, 640, 360, format, &sets[i])
        }
    });
    let bytes = generated(8192, 4096, &outputs).loader_bytes().unwrap();
    eprintln!("Five-port FRO8 loader {bytes} bytes");
    assert!(bytes <= regs::LOADER_BYTES);
}

proptest! {
    #[test]
    fn valid_stages_fit_and_compose(w in 8u32..=4096,h in 8u32..=8191,x in 4u32..=8191,y in 8u32..=8191,p in 0u8..5){
        let src=[2*w,2*h];
        let dst=[2*x,2*y];
        let result=Scale::new(src,Rect::from_size(src[0],src[1]),p,dst);
        let legal=dst[0]<=25*src[0] && dst[1]<=25*src[1] &&
          if p>=3 || dst[0]>2048{src[0]<256*dst[0] && src[1]<256*dst[1]}else{src[0]<=256*dst[0] && src[1]<=256*dst[1]};
        prop_assert_eq!(result.is_ok(),legal);
        if let Ok(scale)=result{
            prop_assert_eq!(scale.poly.source,src);
            if let Some(post)=scale.post{
                prop_assert!(p<3 && post.source[0]<=2048);
                prop_assert_eq!(post.source,scale.poly.destination);
                prop_assert_eq!(post.destination,dst);
            }else{prop_assert_eq!(scale.poly.destination,dst);}
        }
    }
    #[test]
    fn crop_never_escapes(x in any::<i32>(),y in any::<i32>(),w in any::<u32>(),h in any::<u32>()){
        let area=Rect::new(x,y,w,h);
        if Scale::new([8192,8192],area,1,[96,96]).is_ok(){
            prop_assert!(x>=0 && y>=0 && area.x2<=8192 && area.y2<=8192);
        }
    }
}
