//! Typed metadata layouts and nested size validation.
use proptest::prelude::*;
use vidc_hfi::{
    Error,
    extra::{self, Content as C, Record, RoiHeader},
};

fn round_trip(value: C<'_>) {
    let mut bytes = [0xa5; 4144];
    let n = value.write(&mut bytes, 1, 2).unwrap();
    let mode = if matches!(
        value,
        C::Roi {
            offsets: Some(_),
            ..
        }
    ) {
        RoiHeader::Offsets
    } else {
        RoiHeader::Delta
    };
    let (record, rest) = Record::split(&bytes).unwrap();
    assert_eq!((record.version, record.port), (1, 2));
    assert_eq!(record.content_with_roi(mode), Ok(value));
    assert_eq!(n, bytes.len() - rest.len());
    assert!(n >= 24 && n.is_multiple_of(4));
    assert!(bytes[20 + record.data.len()..n].iter().all(|v| *v == 0));
    assert!(rest.iter().all(|v| *v == 0xa5));
    bytes[..n].fill(0xa5);
    assert_eq!(value.write(&mut bytes[..n - 1], 1, 2), Err(Error::Space));
    assert!(bytes[..n].iter().all(|v| *v == 0xa5));
}
#[test]
fn video_attributes() {
    for value in [
        C::End,
        C::Timestamp(0x1122_3344_5566_7788),
        C::FrameRate(30 << 16),
        C::InterlaceFormat(8),
        C::Interlace([4, 0x8002]),
        C::MacroblockQp(&[22, 23, 24]),
        C::Concealed(41),
        C::Recovery(2),
        C::Aspect([16, 9]),
        C::InputCrop([22, 31, 544, 780]),
        C::LegacyOutputCrop([0, 2, 1920, 1080, 1920, 1088]),
        C::OutputCrop([12, 0, 540, 960, 1088, 1920, 15, 10, 10], &[41; 264]),
        C::User(1, b"frame"),
        C::FrameQp([21, 207, 44, 13, 70]),
        C::FrameBits([4000, 53]),
        C::LongTerm(0x81),
        C::Mastering([82; 10]),
        C::Light([65, 12]),
        C::Display([21; 14]),
        C::Hdr10Plus(b"dynamic"),
        C::VpxColor([1, 2, 3, 4]),
        C::Stereo([1; 18]),
        C::SequenceDisplay([7; 7]),
        C::PanScan(&[[9; 16]; 4]),
        C::Slices(&[[7; 8]; 5]),
        C::Cvp(&[6; 1024]),
        C::Histogram(&[8; 4096]),
        C::Raw(extra::METADATA_FILLER, &[0xff; 14]),
        C::Raw(0xff00_1100, &[]),
    ] {
        round_trip(value);
    }
}
#[test]
fn indexed_input_crop() {
    let mut dst = [0xff; 76];
    let n = C::InputCrop([1, 2, 320, 240])
        .write(&mut dst, 7, 1)
        .unwrap();
    assert_eq!(n, 52);
    assert_eq!(C::End.write(&mut dst[n..], 0, 0), Ok(24));
    let words = dst
        .as_chunks::<4>()
        .0
        .iter()
        .map(|w| u32::from_le_bytes(*w))
        .collect::<Vec<_>>();
    assert_eq!(
        words,
        [
            52,
            7,
            1,
            0x7f10_0002,
            32,
            0x0700_000e,
            28,
            7,
            1,
            1,
            2,
            320,
            240,
            24,
            0,
            0,
            0,
            0,
            0
        ]
    );
    assert_eq!(extra::records(&dst).count(), 1);
    dst[24] = 27;
    assert_eq!(Record::split(&dst).unwrap().0.content(), Err(Error::Length));
    dst[20] = 0x42;
    assert!(matches!(
        Record::split(&dst).unwrap().0.content(),
        Ok(C::Raw(extra::INDEX, _))
    ));
}
#[test]
fn roi_and_hdr_bounds() {
    let mut dst = [0; 128];
    for offsets in [None, Some([4, -6])] {
        let size = if offsets.is_none() { 24 } else { 32 };
        let mode = if offsets.is_none() {
            RoiHeader::Delta
        } else {
            RoiHeader::Offsets
        };
        let c = C::Roi {
            offsets,
            enabled: true,
            map: &[3, 4, 8, 9, 7],
        };
        let n = c.write(&mut dst, 0, 1).unwrap();
        assert_eq!(n, size + 12);
        assert_eq!(Record::split(&dst).unwrap().0.content_with_roi(mode), Ok(c));
        dst[size - 4] = 2;
        assert_eq!(
            Record::split(&dst).unwrap().0.content_with_roi(mode),
            Err(Error::Value)
        );
        dst[size - 4] = 1;
        for count in [1, 6, 9] {
            dst[size] = count;
            assert_eq!(
                Record::split(&dst).unwrap().0.content_with_roi(mode),
                Err(Error::Length)
            );
        }
    }
    let hdr = C::Hdr10Plus(b"hdr10");
    hdr.write(&mut dst, 1, 2).unwrap();
    dst[16] = 12; // The firmware may include dword padding in data_size.
    assert_eq!(Record::split(&dst).unwrap().0.content(), Ok(hdr));
    dst[20] = 12;
    assert_eq!(Record::split(&dst).unwrap().0.content(), Err(Error::Length));
}
#[test]
fn malformed_records() {
    let mut dst = [0; 512];
    assert_eq!(
        C::OutputCrop([0; 9], &[0; 263]).write(&mut dst, 0, 2),
        Err(Error::Length)
    );
    for value in [C::Slices(&[[0; 8]; 1]), C::PanScan(&[[0; 16]; 2])] {
        value.write(&mut dst, 0, 2).unwrap();
        dst[20] = 0xff;
        assert_eq!(Record::split(&dst).unwrap().0.content(), Err(Error::Length));
    }
    for (kind, data) in [
        (extra::ASPECT_RATIO, &[0; 12][..]),
        (extra::INPUT_CROP, &[0; 20]),
        (extra::TIMESTAMP, &[0; 7]),
        (extra::FRAME_QP, &[0; 1]),
        (extra::VUI_DISPLAY, &[0; 80]),
        (extra::INDEX, &[]),
        (extra::ROI_QP, &[0; 4]),
        (extra::HDR_HISTOGRAM, &[0; 12]),
    ] {
        assert_eq!(
            Record {
                version: 0,
                port: 1,
                kind,
                data
            }
            .content(),
            Err(Error::Length)
        );
    }
}
proptest! {
    #[test]
    fn variable_payloads(map in proptest::collection::vec(any::<u8>(),0..150),offsets in any::<Option<[i32;2]>>(),enabled in any::<bool>()){
        round_trip(C::Roi{offsets,enabled,map:&map});
        round_trip(C::Hdr10Plus(&map));
    }
    #[test]
    fn arbitrary_payloads(data in proptest::collection::vec(any::<u8>(),0..128),mut kind in prop_oneof![0u32..32,0x7f10_0000u32..0x7f10_0010,0x0700_000eu32..0x0700_0011]){
        for _ in 0..2{
            let r=Record{version:1,port:1,kind,data:&data};
            if let Ok(c)=r.content(){round_trip(c);}
            if let Ok(c)=r.content_with_roi(RoiHeader::Offsets){round_trip(c);}
            kind=extra::INDEX;
        }
    }
}
