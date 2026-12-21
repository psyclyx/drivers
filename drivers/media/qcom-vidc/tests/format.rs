//! AR50 Lite session limits, payloads, allocations and power admission.
use proptest::prelude::*;
use qcom_vidc::{
    Control, Deblock, Decoder, Demand, Encoder, Error, Invalid, Metadata, Nal, Pixel, Policy,
    Profile, Quantizers, Rotation, Settings, Setup, Signal, Slice, Ubwc, Unsupported, Vote,
};
use vidc_hfi::{Buffer, Command, property as p};
use video::{Codec, Mode, Rate, Size};

const HD: Size = Size {
    width: 1920,
    height: 1080,
};
const Q: Quantizers = Quantizers {
    i: 12,
    p: 20,
    b: 28,
};
fn rate(fps: u32) -> Rate {
    Rate::new(fps, 1).unwrap()
}
fn dec(codec: Codec, pixel: Pixel) -> Setup {
    Setup::decoder(codec, HD, pixel, rate(30))
}
fn enc(codec: Codec, pixel: Pixel) -> Setup {
    Setup::encoder(codec, HD, pixel, rate(30), 12_000_000)
}
fn settings(setup: Setup, encoder: Encoder) -> Setup {
    Setup {
        settings: Settings::Encode(encoder),
        ..setup
    }
}
fn values(setup: Setup, refresh: bool) -> Vec<(u32, Vec<u32>)> {
    let mut result = Vec::new();
    setup
        .properties(refresh, |key, value| {
            let mut scratch = [u32::MAX; 256];
            let packet = Command::Set { sid: 2, key, value }
                .write(&mut scratch)
                .unwrap();
            let words = packet.words();
            assert_eq!(&words[2..5], &[2, 1, key]);
            assert_eq!(&words[5..], value);
            result.push((key, value.to_vec()));
            Ok(())
        })
        .unwrap();
    result
}
fn has(values: &[(u32, Vec<u32>)], key: u32, words: &[u32]) {
    assert!(
        values.iter().any(|(k, v)| *k == key && v == words),
        "missing property {key:#x} {words:?} from {values:?}"
    );
}
#[test]
fn frame_allocations_at_1080p() {
    for (pixel, code, bytes, used, valid) in [
        (Pixel::Nv12, 2, 4_718_592, 4_718_592, true),
        (Pixel::Nv12Narrow, 2, 3_133_440, 3_133_440, false),
        (Pixel::Nv21, 3, 4_718_592, 4_718_592, false),
        (Pixel::P010, 0x4003, 6_266_880, 6_266_880, true),
        (Pixel::Nv12Ubwc, 0x8002, 3_219_456, 3_153_920, true),
        (Pixel::Tp10Ubwc, 0xc002, 4_210_688, 4_210_688, true),
        (Pixel::RgbaUbwc, 0x8010, 8_392_704, 8_392_704, false),
    ] {
        let layout = pixel.surface(HD, false).unwrap();
        assert_eq!(pixel.color() as u32, code);
        assert_eq!((layout.allocation, layout.used()), (bytes, used));
        assert_eq!(pixel.surface(HD, true).is_ok(), pixel == Pixel::Nv12Ubwc);
        let e = enc(Codec::Hevc, pixel);
        assert_eq!(e.capacities(), Ok([bytes, 1_568_768]));
        assert_eq!(
            e.profile,
            if pixel.ten_bit() {
                Profile::HEVC_MAIN10_41
            } else {
                Profile::HEVC_MAIN_41
            }
        );
        let d = dec(Codec::Hevc, pixel);
        if valid {
            assert_eq!(d.capacities(), Ok([3_133_440, bytes]));
            assert_eq!(d.secondary(), matches!(pixel, Pixel::Nv12 | Pixel::P010));
        } else {
            assert_eq!(d.check(), Err(Unsupported::Format.into()));
        }
    }
}
#[test]
fn codec_matrix() {
    for codec in [
        Codec::H264,
        Codec::Hevc,
        Codec::Vp9,
        Codec::Mpeg2,
        Codec::H263,
    ] {
        for pixel in [Pixel::Nv12, Pixel::P010, Pixel::Nv12Ubwc, Pixel::Tp10Ubwc] {
            for (s, mode) in [
                (dec(codec, pixel), Mode::decoder(codec)),
                (enc(codec, pixel), Mode::encoder(codec)),
            ] {
                assert_eq!(s.mode(), mode);
                let supported = matches!(codec, Codec::Hevc | Codec::H264)
                    || codec == Codec::Vp9 && mode.decoding();
                if !supported {
                    assert_eq!(s.check(), Err(Unsupported::Codec.into()));
                } else if codec == Codec::H264 && pixel.ten_bit() {
                    assert_eq!(s.check(), Err(Unsupported::Format.into()));
                } else {
                    let list = values(s, false);
                    has(&list, p::PARAM_FRAME_SIZE, &[1, 1920, 1080]);
                    has(&list, p::PARAM_WORK_MODE, &[2]);
                }
            }
        }
    }
}
#[test]
fn thumbnail_and_vp9_floor() {
    let mut s = dec(Codec::Vp9, Pixel::Nv12Ubwc);
    assert_eq!(s.minimum_counts(), [4, 9]);
    s.input_count = 1;
    s.output_count = 8;
    assert_eq!(s.check(), Err(Invalid::Capacity.into()));
    s.settings = Settings::Decode(Decoder {
        thumbnail: true,
        decode_order: true,
        input_limit: 8193,
        ..Decoder::default()
    });
    assert_eq!(s.minimum_counts(), [1, 8]);
    assert_eq!(s.capacities().unwrap()[0], 12288);
    s.metadata = Metadata::DISPLAY | Metadata::INTERLACE;
    let list = values(s, false);
    has(&list, p::PARAM_VDEC_THUMBNAIL_MODE, &[1]);
    has(&list, p::PARAM_VDEC_OUTPUT_ORDER, &[0x0100_0002]);
    has(&list, p::PARAM_BUFFER_COUNT_ACTUAL, &[2, 8, 8]);
    has(
        &list,
        p::PARAM_VDEC_VPX_COLORSPACE_EXTRADATA,
        &[1, p::PARAM_VDEC_VPX_COLORSPACE_EXTRADATA],
    );
    assert!(
        !list
            .iter()
            .any(|(k, _)| *k == p::PARAM_VDEC_SEQCHNG_AT_SYNCFRM)
    );
    s.size = Size {
        width: 96,
        height: 96,
    };
    s.codec = Codec::H264;
    s.output_count = 1;
    assert_eq!(s.work_mode(), 1);
    assert_eq!(s.minimum_counts(), [1, 1]);
    assert!(s.check().is_ok());
}
#[test]
fn secondary_decode_refresh_replaces_output_side_only() {
    let mut s = dec(Codec::Hevc, Pixel::P010);
    s.output_count = 8;
    s.settings = Settings::Decode(Decoder {
        sync_changes: true,
        conceal: Some([0x0011_2233, 0x2cc0_4400]),
        ..Decoder::default()
    });
    s.metadata = Metadata::HDR | Metadata::TIMESTAMP | Metadata::DISPLAY | Metadata::RECOVERY;
    s.operating = Some(rate(60));
    let list = values(s, false);
    has(&list, p::CONFIG_OPERATING_RATE, &[60 * 65536]);
    has(&list, p::PARAM_VDEC_SEQCHNG_AT_SYNCFRM, &[1]);
    has(
        &list,
        p::PARAM_VDEC_CONCEAL_COLOR,
        &[0x0011_2233, 0x2cc0_4400],
    );
    for key in [
        p::PARAM_VDEC_MASTER_DISP_COL_SEI_EXTRADATA,
        p::PARAM_VDEC_CLL_SEI_EXTRADATA,
        p::PARAM_VDEC_TIMESTAMP_EXTRADATA,
        p::PARAM_VUI_DISPLAY_INFO_EXTRADATA,
        p::PARAM_VDEC_RECOVERY_POINT_SEI_EXTRADATA,
    ] {
        has(&list, key, &[1, key]);
    }
    assert!(s.secondary());
    assert_eq!(s.output(), Buffer::Output2);
    let refresh = values(s, true);
    assert_eq!(&list[list.len() - refresh.len()..], refresh.as_slice());
    assert_eq!(
        refresh,
        vec![
            (p::PARAM_UNCOMPRESSED_FORMAT_SELECT, vec![3, 0x4003]),
            (
                p::PARAM_UNCOMPRESSED_PLANE_ACTUAL_CONSTRAINTS_INFO,
                vec![3, 2, 256, 8192, 32, 256, 256, 8192, 16, 256]
            ),
            (p::PARAM_UNCOMPRESSED_FORMAT_SELECT, vec![2, 0xc002]),
            (p::PARAM_VDEC_MULTI_STREAM, vec![3, 1]),
            (p::PARAM_VDEC_MULTI_STREAM, vec![2, 0]),
            (0x1001, vec![3, 1920, 1080]),
            (0x20_1001, vec![2, 4, 4]),
            (0x20_1001, vec![3, 8, 4]),
        ]
    );
}
#[test]
fn encoder_parameter_payloads() {
    let e = Encoder {
        control: Control::Constant,
        p_frames: 59,
        idr_period: 2,
        transform8: true,
        nal: Nal::Length32,
        qp: Some(Q),
        range: Some([
            Quantizers { i: 1, p: 3, b: 4 },
            Quantizers {
                i: 33,
                p: 44,
                b: 51,
            },
        ]),
        slice: Some(Slice::Blocks(900)),
        refresh: 18,
        access_units: true,
        timing: true,
        deblock: Some(Deblock {
            enable: true,
            cross_slice: true,
            alpha: -3,
            beta: 2,
        }),
        rotation: Rotation::Left,
        mirror_x: true,
        mirror_y: true,
        signal: Some(Signal {
            format: 5,
            full: true,
            primaries: 9,
            transfer: 16,
            matrix: 9,
        }),
        layers: 2,
        low_power: true,
        ..Encoder::new(8_000_000)
    };
    let s = settings(enc(Codec::H264, Pixel::Nv12Narrow), e);
    assert_eq!(s.work_mode(), 1);
    assert_eq!(
        s.destination(),
        Size {
            width: 1080,
            height: 1920
        }
    );
    let list = values(s, false);
    has(&list, 0x1001, &[2, 1080, 1920]);
    has(
        &list,
        0x20_1002,
        &[1, 2, 128, 8192, 32, 128, 128, 8192, 16, 32],
    );
    has(&list, 0x2001, &[2, 30 << 16]);
    has(&list, 0x200_6001, &[8_000_000, 255]);
    has(&list, p::CONFIG_VENC_IDR_PERIOD, &[2]);
    has(&list, p::CONFIG_VENC_INTRA_PERIOD, &[59, 0]);
    has(&list, p::PARAM_VENC_RATE_CONTROL, &[0x100_0005]);
    has(
        &list,
        p::PARAM_VENC_SESSION_QP_RANGE,
        &[
            0x0004_0301,
            255,
            0,
            0,
            0,
            0,
            0x0033_2c21,
            255,
            0,
            0,
            0,
            0,
            0,
            0,
            0,
            0,
        ],
    );
    has(
        &list,
        p::CONFIG_VENC_FRAME_QP,
        &[0x001c_140c, 255, 7, 0, 0, 0],
    );
    has(&list, p::PARAM_VENC_H264_ENTROPY_CONTROL, &[2, 3]);
    has(&list, p::PARAM_VENC_H264_8X8_TRANSFORM, &[1]);
    has(&list, p::PARAM_VENC_MULTI_SLICE_CONTROL, &[2, 900]);
    has(&list, p::PARAM_VENC_INTRA_REFRESH, &[5, 18]);
    has(
        &list,
        p::PARAM_VENC_H264_DEBLOCK_CONTROL,
        &[3, 0xffff_fffd, 2],
    );
    has(
        &list,
        p::PARAM_VENC_VIDEO_SIGNAL_INFO,
        &[1, 5, 1, 1, 9, 16, 9],
    );
    has(&list, p::PARAM_VENC_VUI_TIMING_INFO, &[1, 1, 30_000_000]);
    has(&list, p::PARAM_NAL_STREAM_FORMAT_SELECT, &[16]);
    has(&list, p::PARAM_VPE_ROTATION, &[4, 6]);
    has(&list, p::PARAM_VENC_HIER_P_MAX_NUM_ENH_LAYER, &[2]);
    has(&list, p::CONFIG_VENC_HIER_P_ENH_LAYER, &[2]);
    has(&list, p::PARAM_VENC_LOW_LATENCY_MODE, &[1]);
    has(&list, p::CONFIG_VENC_PERF_MODE, &[2]);
    assert_eq!(
        s.properties(true, |_, _| Ok(())),
        Err(Invalid::State.into())
    );
}
#[test]
fn fixed_quality_and_quantizers() {
    let base = enc(Codec::Hevc, Pixel::Tp10Ubwc);
    for (control, expected) in [
        (Control::Quality, 6_266_880),
        (Control::Off, 3_133_440),
        (Control::Maximum, 1_568_768),
    ] {
        let s = settings(
            base,
            Encoder {
                control,
                qp: Some(Q),
                quality: 92,
                ..Encoder::new(2_000_000)
            },
        );
        assert_eq!(s.capacities().unwrap()[1], expected);
        let list = values(s, false);
        if control == Control::Quality {
            has(&list, p::CONFIG_HEIC_FRAME_QUALITY, &[92, 0, 0, 0]);
            has(&list, p::CONFIG_HEIC_GRID_ENABLE, &[0]);
        }
    }
}
#[test]
fn incompatible_encoder_controls() {
    let base = enc(Codec::H264, Pixel::Nv12);
    let d = Encoder::new(2_000_000);
    for e in [
        Encoder { bitrate: 0, ..d },
        Encoder {
            bitrate: 60_000_001,
            ..d
        },
        Encoder { layers: 7, ..d },
        Encoder { long_term: 5, ..d },
        Encoder { idr_period: 0, ..d },
        Encoder { b_frames: 2, ..d },
        Encoder {
            b_frames: 1,
            layers: 1,
            ..d
        },
        Encoder {
            b_frames: 1,
            long_term: 1,
            ..d
        },
        Encoder {
            b_frames: 1,
            control: Control::Constant,
            ..d
        },
        Encoder {
            control: Control::Off,
            ..d
        },
        Encoder {
            control: Control::Quality,
            ..d
        },
        Encoder { refresh: 8161, ..d },
        Encoder {
            slice: Some(Slice::Bytes(50)),
            control: Control::Constant,
            ..d
        },
        Encoder {
            slice: Some(Slice::Blocks(815)),
            control: Control::Constant,
            ..d
        },
        Encoder {
            slice: Some(Slice::Blocks(8192)),
            control: Control::Constant,
            ..d
        },
        Encoder {
            slice: Some(Slice::Blocks(816)),
            ..d
        },
        Encoder {
            qp: Some(Quantizers { b: 52, ..Q }),
            ..d
        },
        Encoder {
            range: Some([Q, Quantizers { i: 6, ..Q }]),
            ..d
        },
        Encoder {
            range: Some([Q, Q]),
            qp: Some(Quantizers { b: 30, ..Q }),
            ..d
        },
        Encoder {
            deblock: Some(Deblock {
                enable: true,
                cross_slice: false,
                alpha: -7,
                beta: 2,
            }),
            ..d
        },
        Encoder {
            signal: Some(Signal {
                format: 8,
                full: true,
                primaries: 1,
                transfer: 1,
                matrix: 1,
            }),
            ..d
        },
    ] {
        assert_eq!(
            settings(base, e).properties(false, |_, _| panic!()),
            Err(Invalid::Parameters.into()),
            "{e:?}"
        );
    }
    let mut baseline = base;
    baseline.profile.profile = 1;
    assert_eq!(baseline.check(), Err(Invalid::Parameters.into()));
    assert!(
        settings(baseline, Encoder { cabac: false, ..d })
            .check()
            .is_ok()
    );
    let small = Size {
        width: 128,
        height: 128,
    };
    let all_i = Setup {
        size: small,
        rate: rate(61),
        ..settings(base, Encoder { p_frames: 0, ..d })
    };
    assert_eq!(all_i.check(), Err(Invalid::Rate.into()));
}
#[test]
fn profile_and_rate_rejection() {
    let base = dec(Codec::Hevc, Pixel::Tp10Ubwc);
    for profile in [
        Profile::HEVC_MAIN_41,
        Profile {
            profile: 2,
            level: 3,
        },
        Profile {
            profile: 2,
            level: 0x100,
        },
        Profile {
            profile: 2,
            level: 0x3000_0040,
        },
    ] {
        assert_eq!(
            Setup { profile, ..base }.check(),
            Err(Invalid::Parameters.into())
        );
    }
    for other in [
        Setup {
            rate: rate(61),
            ..base
        },
        Setup {
            operating: Some(rate(29)),
            ..base
        },
        Setup {
            rate: Rate::new(1, 2).unwrap(),
            ..base
        },
        Setup {
            operating: Some(rate(121)),
            ..base
        },
    ] {
        assert_eq!(other.check(), Err(Invalid::Rate.into()));
    }
    for s in [
        Setup {
            input_count: 0,
            ..base
        },
        Setup {
            output_count: 3,
            ..base
        },
        Setup {
            input_count: 51,
            ..base
        },
    ] {
        assert_eq!(s.check(), Err(Invalid::Capacity.into()));
    }
}
#[test]
fn metadata_planning() {
    let base = enc(Codec::H264, Pixel::Nv12);
    assert_eq!(base.metadata_capacities(), Ok([0, 0]));
    assert_eq!(base.roi_bytes(), Ok(16_320));
    let mut roi = Setup {
        metadata: Metadata::ROI | Metadata::FRAME_QP,
        ..base
    };
    assert_eq!(roi.metadata_capacities(), Ok([20_480, 4096]));
    roi.extra_bytes = [65_536, 8192];
    assert_eq!(roi.metadata_capacities(), Ok([65_536, 8192]));
    let mut hevc = enc(Codec::Hevc, Pixel::Tp10Ubwc);
    hevc.metadata = Metadata::ROI | Metadata::CROP | Metadata::HDR10_PLUS | Metadata::LTR;
    assert_eq!(hevc.roi_bytes(), Ok(4352));
    assert_eq!(hevc.metadata_capacities(), Ok([8192, 4096]));
    let d = dec(Codec::H264, Pixel::Nv12);
    assert_eq!(
        Setup {
            metadata: Metadata::TIMESTAMP,
            ..d
        }
        .metadata_capacities(),
        Ok([0, 16_384])
    );
    for bad in [
        Setup {
            metadata: Metadata::ROI,
            ..d
        },
        Setup {
            extra_bytes: [64, 0],
            ..d
        },
        Setup {
            metadata: Metadata::HDR,
            ..d
        },
        Setup {
            metadata: Metadata::HDR10_PLUS,
            ..base
        },
        Setup {
            metadata: Metadata::TIMESTAMP,
            ..base
        },
        Setup {
            metadata: Metadata(u32::MAX),
            ..base
        },
    ] {
        assert_eq!(bad.check(), Err(Invalid::Metadata.into()));
    }
    assert_eq!(d.roi_bytes(), Err(Invalid::Metadata.into()));
}
#[test]
fn ar50_frequency_and_interconnect_estimates() {
    for (codec, size, hz, decode, enc) in [
        (
            Codec::H264,
            HD,
            30,
            (114_491_250, 772_000_000),
            (173_502_000, 348_000_000),
        ),
        (
            Codec::Hevc,
            Size {
                width: 1280,
                height: 720,
            },
            60,
            (108_598_500, 639_000_000),
            (159_358_500, 303_000_000),
        ),
        (
            Codec::Vp9,
            Size {
                width: 640,
                height: 480,
            },
            24,
            (28_571_429, 274_000_000),
            (0, 0),
        ),
    ] {
        let s = Setup::decoder(codec, size, Pixel::Nv12Ubwc, rate(hz));
        let d = Demand::stream(s, 0).unwrap();
        assert_eq!((d.cycles, d.bandwidth), decode);
        assert_eq!(d.blocks, u64::from(d.frame * hz));
        if codec != Codec::Vp9 {
            let s = Setup::encoder(codec, size, Pixel::Nv12Ubwc, rate(hz), 12_000_000);
            let d = Demand::stream(s, 0).unwrap();
            assert_eq!((d.cycles, d.bandwidth), enc);
        }
    }
    let mut s = enc(Codec::H264, Pixel::Nv12Narrow);
    s.size = Size {
        width: 128,
        height: 128,
    };
    s.rate = Rate::new(1001, 1000).unwrap();
    s.operating = Some(rate(120));
    assert_eq!(
        Demand::stream(s, 0).unwrap().cycles,
        1_438_561_439u64.saturating_mul(10).div_ceil(7)
    );
}
#[test]
fn admission_and_arithmetic_overflow() {
    let p = Policy {
        rates: &[80_000_000, 160_000_000, 250_000_000],
        peak: 1_000_000_000,
    };
    for rates in [&[][..], &[0], &[2, 2], &[8, 4]] {
        assert_eq!(Policy { rates, ..p }.maximum(), Err(Invalid::Rate.into()));
    }
    let d = Demand {
        cycles: 80_000_001,
        bandwidth: 420_000_000,
        blocks: 244_800,
        frame: 8160,
    };
    assert_eq!(
        p.select(d),
        Ok(Vote {
            hz: 160_000_000,
            bandwidth: d.bandwidth
        })
    );
    let both = d.combine(d).unwrap();
    assert_eq!(
        p.select(both),
        Ok(Vote {
            hz: 250_000_000,
            bandwidth: 840_000_000
        })
    );
    for x in [
        Demand {
            cycles: u64::MAX,
            ..d
        },
        Demand {
            bandwidth: u64::MAX,
            ..d
        },
        Demand {
            blocks: u64::MAX,
            ..d
        },
        Demand {
            frame: u32::MAX,
            ..d
        },
    ] {
        assert_eq!(p.select(x), Err(Invalid::Rate.into()));
        assert_eq!(d.combine(x), Err(Invalid::Rate.into()));
    }
}
#[test]
fn property_stream_stops_on_first_transport_error() {
    let mut seen = 0;
    let result = enc(Codec::H264, Pixel::Nv12).properties(false, |_, _| {
        seen += 1;
        if seen == 6 {
            Err(Error::Invalid(Invalid::Full))
        } else {
            Ok(())
        }
    });
    assert_eq!(result, Err(Invalid::Full.into()));
    assert_eq!(seen, 6);
}
proptest! {
    #[test]
    fn control_values(i in any::<u8>(),p in any::<u8>(),b in any::<u8>(),fields in any::<[Option<u32>;5]>()){
        let packed=Quantizers{i,p,b}.pack();
        prop_assert_eq!(packed.is_some(),i<=51&&p<=51&&b<=51);
        if let Some(word)=packed{prop_assert_eq!(word.to_le_bytes(),[i,p,b,0]);}
        let [channels,mal,bank_bit,swizzle,spread]=fields;
        let words=Ubwc{channels,mal,bank_bit,swizzle,spread}.words();
        prop_assert_eq!([words[0],words[1],words[8],words[9]],[0;4]);
        for (index,field) in fields.into_iter().enumerate(){
            prop_assert_eq!(words[2]&(1<<index)!=0,field.is_some());
            prop_assert_eq!(words[3+index],field.unwrap_or_default());
        }
    }
    #[test]
    fn stream_limits(width in 1u16..2200,height in 1u16..2200,fps in 1u32..142,decode in any::<bool>()){
        let size=Size{width,height};
        let mb=u32::from(width.div_ceil(16))*u32::from(height.div_ceil(16));
        let min=if decode{96}else{128};
        let ok=(min..=1920).contains(&width)&&(min..=1920).contains(&height)
            &&(decode||(width|height)&1==0)&&mb<=8160&&fps<=120&&mb*fps<=489_600;
        let s=if decode{Setup::decoder(Codec::Hevc,size,Pixel::Tp10Ubwc,rate(fps))}else{Setup::encoder(Codec::Hevc,size,Pixel::Tp10Ubwc,rate(fps),8_000_000)};
        prop_assert_eq!(s.check().is_ok(),ok);
        if ok{
            let bytes=s.capacities().unwrap();
            prop_assert!(bytes.iter().all(|n|*n!=0&&n.is_multiple_of(4096)));
            let demand=Demand::stream(s,0).unwrap();
            prop_assert_eq!(demand.blocks,u64::from(mb*fps));
            prop_assert_eq!(demand.frame,mb);
            prop_assert!(demand.bandwidth>0&&demand.cycles>0);
            prop_assert!(!values(s,false).is_empty());
        }
    }
    #[test]
    fn roi_rows_and_rounding(width in 64u16..=960,height in 64u16..=540,hevc in any::<bool>()){
        let mut s=Setup::encoder(if hevc{Codec::Hevc}else{Codec::H264},Size{width:width*2,height:height*2},Pixel::Nv12,rate(30),1_000_000);
        s.metadata=Metadata::ROI;
        let lcu=if hevc{32}else{16};
        let expected=16*u32::from((2*width).div_ceil(lcu*8))*u32::from((2*height).div_ceil(lcu));
        prop_assert_eq!(s.roi_bytes().unwrap(),expected);
        let [input,output]=s.metadata_capacities().unwrap();
        prop_assert_eq!(output,0);
        prop_assert!(input>=expected+1024+72);
        prop_assert_eq!(input%4096,0);
    }
    #[test]
    fn fractional_q16_rate(fps in 1001u32..120_121){
        let s=Setup::encoder(Codec::H264,Size{width:128,height:128},Pixel::Nv12,Rate::new(fps,1001).unwrap(),1_000_000);
        has(&values(s,false),p::CONFIG_FRAME_RATE,&[2,((u64::from(fps)*65536+500)/1001) as u32]);
    }
}

#[test]
fn decoder_record_groups_and_indexed_settings() {
    let s = Setup {
        metadata: Metadata::decoder(Codec::Hevc)
            | Metadata::ADVANCED
            | Metadata::FRAME_BITS
            | Metadata::COMPRESSION,
        ..dec(Codec::Hevc, Pixel::P010)
    };
    let list = values(s, false);
    for key in [
        p::PARAM_VDEC_HDR10_HIST_EXTRADATA,
        p::PARAM_VDEC_NUM_CONCEALED_MB,
        p::PARAM_S3D_FRAME_PACKING_EXTRADATA,
        p::PARAM_VDEC_FRAME_RATE_EXTRADATA,
        p::PARAM_VDEC_PANSCAN_WNDW_EXTRADATA,
        p::PARAM_VDEC_FRAME_BITS_INFO_EXTRADATA,
        p::PARAM_VDEC_UBWC_CR_STAT_INFO_EXTRADATA,
    ] {
        has(&list, key, &[1, key]);
    }
    has(
        &list,
        p::PARAM_INDEX_EXTRADATA,
        &[1, vidc_hfi::extra::OUTPUT_CROP],
    );
    has(
        &list,
        p::PARAM_INDEX_EXTRADATA,
        &[1, vidc_hfi::extra::ASPECT_RATIO],
    );
    let vp9 = Metadata::decoder(Codec::Vp9);
    assert!(vp9.contains(Metadata::HISTOGRAM));
    assert!(!vp9.contains(Metadata::HDR));
    assert!(!Metadata::decoder(Codec::H264).contains(Metadata::HISTOGRAM));
}
#[test]
fn external_cvp_metadata_requires_an_explicit_request() {
    use qcom_vidc::Cvp;
    let base = enc(Codec::H264, Pixel::Nv12);
    let cvp = Cvp {
        capture: rate(60),
        analysis: rate(18),
    };
    let e = Encoder {
        cvp: Some(cvp),
        ..Encoder::new(4_000_000)
    };
    assert_eq!(settings(base, e).check(), Err(Invalid::Metadata.into()));
    let s = Setup {
        metadata: Metadata::CVP,
        ..settings(base, e)
    };
    assert_eq!(s.metadata_capacities(), Ok([4096, 0]));
    assert_eq!(cvp.skip_ratio(), Ok(218_234));
    let list = values(s, false);
    has(&list, p::CONFIG_CVP_SKIP_RATIO, &[218_234]);
    has(
        &list,
        p::PARAM_VENC_CVP_METADATA_EXTRADATA,
        &[1, p::PARAM_VENC_CVP_METADATA_EXTRADATA],
    );
    assert_eq!(
        Cvp {
            capture: rate(u32::MAX),
            analysis: rate(1)
        }
        .skip_ratio(),
        Err(Invalid::Rate.into())
    );
    assert_eq!(
        Cvp {
            capture: rate(1),
            analysis: rate(u32::MAX)
        }
        .skip_ratio(),
        Err(Invalid::Rate.into())
    );
}
