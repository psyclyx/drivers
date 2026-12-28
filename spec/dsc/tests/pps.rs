//! Rate-control arithmetic and VESA PPS round trips.
use dsc::{Config, Geometry, Profile, Range, Rate, Version};
use proptest::prelude::*;
fn picture(w: u16, h: u16) -> Config {
    Config {
        id: 0,
        version: Version::V1_2,
        geometry: Geometry {
            width: w,
            height: h,
            slice_width: w / 2,
            slice_height: 42,
        },
        profile: Profile::PreScr,
    }
}
#[test]
fn reference() {
    for (w, h, delay, increment, decrement, slice) in [
        (1280, 2856, 577, 1130, 8, 522),
        (960, 2142, 496, 977, 6, 698),
    ] {
        let cfg = picture(w, h);
        let rc = Rate::compute(cfg.geometry).unwrap();
        assert_eq!(
            rc,
            Rate {
                decoder_delay: delay,
                initial_scale: 32,
                increment,
                decrement,
                non_first: 600,
                slice_bpg: slice,
                final_offset: 4336
            }
        );
        let bytes = cfg.pack().unwrap();
        assert_eq!(&bytes[..6], &[0x12, 0, 0, 0x89, 0x30, 0x80]);
        assert_eq!(&bytes[58..62], &[0x01, 0x02, 0x01, 0x00]);
        assert_eq!(&bytes[86..88], &[0x6b, 0xf4]);
        assert_eq!(Config::parse(&bytes), Ok(cfg));
    }
}
#[test]
fn invalid() {
    let mut cfg = picture(1200, 840);
    let mut bytes = cfg.pack().unwrap();
    for index in [2, 6, 16, 31, 45, 58, 90, 127] {
        bytes[index] ^= 1;
        assert!(Config::parse(&bytes).is_err());
        bytes[index] ^= 1;
    }
    assert!(Config::parse(&bytes[..127]).is_err());
    cfg.geometry.slice_width = 0;
    assert!(cfg.pack().is_err());
    assert!(picture(1001, 840).pack().is_err());
    assert!(picture(1000, 841).pack().is_err());
}
proptest! {
    #[test]
    fn packed(width in 32u16..1600,height in 8u16..64,id:u8,pre:bool){
        let geometry=Geometry{width:width*3,height:height*10,slice_width:width,slice_height:height};
        let cfg=Config{id,geometry,version:Version::V1_2,profile:if pre{Profile::PreScr}else{Profile::Rgb444}};
        let data=cfg.pack().unwrap();
        prop_assert_eq!(Config::parse(&data),Ok(cfg));
        let raw=Rate::compute(geometry).unwrap();
        let bits=8*u32::from(width)*u32::from(height);
        let extra=u32::from(raw.final_offset)-4096;
        prop_assert_eq!((bits-extra)%48,0);prop_assert!((199..=246).contains(&extra));
    }
    #[test]
    fn signed(word:u16){
        let r=Range::decode(word);
        prop_assert_eq!(r.min, (word/2048)as u8);
        prop_assert_eq!(r.offset,(((i32::from(word)+32)%64)-32)as i8);
        if r.min<=r.max{prop_assert_eq!(r.encode(),Ok(word));}
    }
    #[test]
    fn arbitrary(width:u16,height:u16,bpp:u16){
        let g=Geometry{width,height,slice_width:width,slice_height:height};
        if let Ok(chunk)=g.chunk(bpp){
            prop_assert_eq!(u64::from(chunk),(u64::from(width)*u64::from(bpp)).div_ceil(128));
        }
        if let Ok(rc)=Rate::compute(g){prop_assert!(rc.final_offset<8192);}
    }
}
/// The OnePlus 15 panels: two slices of 636 by 22 at ten bits.
#[test]
fn deep() {
    let geometry = Geometry {
        width: 1272,
        height: 2772,
        slice_width: 636,
        slice_height: 22,
    };
    let cfg = Config {
        id: 0,
        version: Version::V1_2,
        geometry,
        profile: Profile::Deep,
    };
    // 212 groups, 13 more bits in each of the first line, 240 left over.
    assert_eq!(
        Rate::with_profile(geometry, cfg.profile),
        Ok(Rate {
            decoder_delay: (6144 + 212 * 13_u16).div_ceil(8) - 512,
            initial_scale: 32,
            increment: 558,
            decrement: 8,
            non_first: 1268,
            slice_bpg: 1005,
            final_offset: 4336,
        })
    );
    let bytes = cfg.pack().unwrap();
    assert_eq!(&bytes[..6], &[0x12, 0, 0, 0xab, 0x30, 0x80]);
    assert_eq!((bytes[27], &bytes[36..38]), (13, &[7, 16][..]));
    assert_eq!(&bytes[40..44], &[6, 15, 15, 0x33]);
    // 0..8 with 2, and 16..17 with -12.
    assert_eq!(&bytes[58..60], &[0x02, 0x02]);
    assert_eq!(&bytes[86..88], &[0x84, 0x74]);
    assert_eq!(Config::parse(&bytes), Ok(cfg));
    for (height, bits) in [(2, 2), (7, 12), (8, 12), (20, 13), (31, 14), (42, 15)] {
        assert_eq!(Profile::Deep.first_line(height), bits);
        assert_eq!(Profile::Rgb444.first_line(height), 12);
    }
}
