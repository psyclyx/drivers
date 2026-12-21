//! Register and layout checks independent of the simulated RISC.
use exynos_mfc::{
    Allocation, Cache, Coding, Color, Command, Counts, Decoder, Encoder, Error, Fault, Features,
    Firmware, Format, HdrPlus, Invalid, Minimum, Options, Packing, Pixel, Reason, Roi, Setup,
    StaticHdr, Status, Stream, Surface, Tuning, Unsupported, Workspace,
    encoder::{self, Avc, Control, Gop, Hevc, Layers, Qp, Slices, Target},
    hdr::{self, Percentile, ToneMap},
    memory::{estimation_bytes, motion_bytes, static_bytes},
    nal, regs as r, wire,
};
use hw::{BusAddr, Reg, Segment};
use proptest::prelude::*;
use video::{Arena, Codec, Direction, Mode, Rate, Size, Span};

const ALL: Features = Features(0x7fff_ffff);
const HD: Size = Size {
    width: 1920,
    height: 1080,
};
fn raw(pixel: Pixel) -> Format {
    Format::new(pixel, 64)
}
fn slot(base: u64, bytes: u32) -> Segment {
    Segment::new(BusAddr(base), bytes)
}

#[test]
fn firmware_interface() {
    let mut codecs = [0; 2];
    for i in 0..=u16::MAX {
        if let Some(m) = wire::mode(i) {
            codecs[usize::from(!m.decoding())] += 1;
            assert_eq!(wire::codec_id(m), Ok(i));
            let context = wire::context_bytes(m).unwrap();
            assert_ne!(context, 0);
            assert_eq!(context % 4096, 0);
        }
    }
    assert_eq!(codecs, [16, 7]);
    assert_eq!(
        wire::codec_id(Mode::encoder(Codec::H264Mvc)),
        Err(Error::Unsupported(Unsupported::Codec))
    );
    for raw in 0..512 {
        if let Some(command) = Command::from_raw(raw) {
            assert_eq!(command.word(true), raw | 1 << 16);
        }
        if let Some(reason) = Reason::from_raw(raw) {
            assert_eq!(reason as u32, raw);
        }
    }
    assert!(Command::Frame.accepts(Reason::BufferFull));
    assert!(!Command::Frame.accepts(Reason::SequenceEnd));
    assert!(!Command::FlushCache.accepts(Reason::Firmware));
    assert!(!Command::StartQueue.accepts(Reason::Frame));
    assert!(Status(140).fatal());
    assert!(!Status(140 << 16).fatal());
    let fw = Firmware {
        ip: 1,
        build: 0x4001_2007,
    };
    let floors = [
        (Features::WAIT_READY | Features::NAL_QUEUE, 0x1_2007),
        (Features::NAL_QUEUE | Features::AV1, 0x1_2008),
    ];
    assert_eq!(fw.family(), b'N');
    assert_eq!(
        ALL.supported(fw, &floors),
        ALL.without(Features::NAL_QUEUE | Features::AV1)
    );
}

#[test]
fn plane_vectors() {
    // videodev2_exynos_media.h, 1920x1080. The ten-bit SBWC block
    // allocation aligns to eight rows, all other vectors use 16.
    for (pixel, expected) in [
        (Pixel::Nv12, [1920, 2_089_216, 0, 1_044_736, 0, 3_133_952]),
        (Pixel::P010, [3840, 4_178_176, 0, 2_089_216, 0, 6_267_392]),
        (
            Pixel::S10b420,
            [1920, 2_089_216, 522_496, 1_044_736, 261_376, 3_917_824],
        ),
        (
            Pixel::Sbwc8,
            [7680, 2_089_024, 8960, 1_044_544, 4480, 3_147_008],
        ),
        (
            Pixel::Sbwc10,
            [11520, 3_110_464, 8896, 1_555_264, 4448, 4_679_072],
        ),
        (Pixel::Sbwcl60, [5760, 1_566_784, 0, 783_424, 0, 2_350_208]),
        (Pixel::Sbwcl50, [3840, 1_044_544, 0, 522_304, 0, 1_566_848]),
    ] {
        let s = Surface::new(HD, raw(pixel), Direction::Encode, Minimum::default()).unwrap();
        let [y, c, _] = *s.all();
        assert_eq!(
            [
                y.stride,
                y.bytes,
                y.aux_bytes,
                c.bytes,
                c.aux_bytes,
                s.bytes()
            ],
            expected,
            "{pixel:?}"
        );
    }
    let odd = Size::new(65, 25).unwrap();
    let mut fmt = raw(Pixel::P010);
    let pitch = |fmt| {
        Surface::new(odd, fmt, Direction::Decode, Minimum::default())
            .unwrap()
            .planes()[0]
            .stride
    };
    assert_eq!(pitch(fmt), 192);
    fmt.align_samples = true;
    assert_eq!(pitch(fmt), 256);
    fmt.pitch = [0, 96, 0];
    assert_eq!(
        fmt.check(Direction::Decode),
        Err(Error::Invalid(Invalid::Geometry))
    );
    assert_eq!(
        Surface::new(odd, fmt, Direction::Encode, Minimum::default()),
        Err(Error::Invalid(Invalid::Geometry))
    );
}

#[test]
fn single_plane_layout_conventions() {
    for (pixel, total) in [
        (Pixel::Nv12, 3_133_440),
        (Pixel::P010, 6_266_880),
        (Pixel::S10b420, 3_917_440),
        (Pixel::Yvu420, 3_133_440),
        (Pixel::Yuv420, 3_134_208),
    ] {
        let mut fmt = raw(pixel);
        fmt.packing = Packing::Single;
        let s = Surface::new(HD, fmt, Direction::Decode, Minimum::default()).unwrap();
        assert_eq!(s.bytes(), total, "{pixel:?}");
    }
    let mut f = raw(Pixel::Nv21);
    f.packing = Packing::Single;
    assert_eq!(
        f.check(Direction::Encode),
        Err(Error::Unsupported(Unsupported::Format))
    );
}

#[test]
fn feature_gates_for_surface_and_controls() {
    for (pixel, need) in [
        (Pixel::P210, Features::CHROMA_422 | Features::TEN_BIT),
        (Pixel::Sbwc10, Features::SBWC | Features::TEN_BIT),
        (Pixel::Sbwcl75, Features::SBWC | Features::SBWCL),
        (Pixel::Argb32, Features::RGB),
    ] {
        assert_eq!(pixel.required(), need);
        assert_eq!(
            pixel.word(Features::NONE, false),
            Err(Error::Unsupported(Unsupported::Features(need.0)))
        );
    }
    let mut c = Decoder::default();
    assert_eq!(
        c.check(Codec::Fimv1, ALL),
        Err(Error::Invalid(Invalid::Geometry))
    );
    assert_eq!(
        c.check(Codec::Av1, Features::NONE),
        Err(Error::Unsupported(Unsupported::Features(Features::AV1.0)))
    );
    c.raw_hdr = true;
    assert_eq!(
        c.check(Codec::Hevc, Features::METADATA),
        Err(Error::Unsupported(Unsupported::Features(
            Features::FULL_HDR.0
        )))
    );
    assert!(
        Setup::decoder(Codec::Hevc, raw(Pixel::P010))
            .check(ALL.without(Features::P010))
            .is_err()
    );
    assert!(
        Setup::decoder(Codec::H264, raw(Pixel::Sbwcl50))
            .check(ALL)
            .is_err()
    );
    assert_eq!(Pixel::Sbwcl80.options(false), 0x0200_0080);
    assert_eq!(Pixel::Sbwc10.word(ALL, false), Ok(0x610));
    assert_eq!(Pixel::S10b422Vu.word(ALL, false), Ok(1));
    assert_eq!(Pixel::Nv21.word(Features::P010, false), Ok(17));
}

#[test]
fn sequence_constraints_and_firmware_minima() {
    let mut seq = exynos_mfc_model::sequence(HD);
    let min = 3_000_001;
    seq.minimum.data[0] = min;
    let nv12 = raw(Pixel::Nv12);
    let surface = seq.decoded(nv12, false).unwrap();
    assert_eq!(surface.planes()[0].bytes, 3_000_016);
    assert_eq!(
        seq.decoded(raw(Pixel::P010), false),
        Err(Error::Invalid(Invalid::Format))
    );
    seq.luma_bits = 10;
    assert_eq!(
        seq.decoded(nv12, false),
        Err(Error::Invalid(Invalid::Format))
    );
    assert_eq!(
        seq.decoded(nv12, true).unwrap().planes()[0].bytes,
        2_089_216
    );
    seq.chroma = 2;
    assert_eq!(
        seq.decoded(raw(Pixel::P210), false).unwrap().planes()[1].bytes,
        4_178_176
    );
    seq.chroma = 3;
    assert_eq!(
        seq.decoded(nv12, true),
        Err(Error::Unsupported(Unsupported::Format))
    );
    seq.chroma = 1;
    seq.luma_bits = 8;
    seq.compressed = true;
    assert_eq!(
        seq.decoded(nv12, false).unwrap().planes()[0].bytes,
        2_089_216
    );
    assert_eq!(
        seq.decoded(raw(Pixel::Sbwc8), false).unwrap().planes()[0].bytes,
        3_000_016
    );
    seq.pictures = 60;
    assert_eq!(seq.recommended(Codec::H264), 64);
    seq.pictures = 4;
    assert_eq!(seq.recommended(Codec::Vp9), 11);
    seq.coded = Size::new(4096, 2176).unwrap();
    assert_eq!(seq.recommended(Codec::Vp9), 9);
    assert_eq!(seq.recommended(Codec::Av1), 11);
}

#[test]
fn workspace_units() {
    for (codec, motion) in [
        (Codec::H264, 523_264),
        (Codec::Hevc, 131_072),
        (Codec::Av1, 2_073_600),
        (Codec::Vp9, 0),
    ] {
        assert_eq!(motion_bytes(codec, HD), Ok(motion), "{codec:?}");
    }
    assert_eq!(static_bytes(Codec::Vp9, HD), Ok(20480));
    assert_eq!(static_bytes(Codec::Av1, HD), Ok(4_618_112));
    for (codec, me, roi) in [
        (Codec::H264, 179_712, 8288),
        (Codec::Hevc, 179_456, 2040),
        (Codec::Vp9, 1_453_568, 2040),
        (Codec::Vp8, 175_616, 8160),
        (Codec::H263, 176_640, 8160),
    ] {
        assert_eq!(estimation_bytes(codec, HD), Ok(me), "{codec:?}");
        assert_eq!(Roi::bytes(codec, HD), Ok(roi), "{codec:?}");
    }
    let mut seq = exynos_mfc_model::sequence(HD);
    seq.scratch = 257;
    seq.vectors = 4;
    let surface = seq.decoded(raw(Pixel::Nv12), false).unwrap();
    let plan =
        Workspace::new(Mode::decoder(Codec::Hevc), seq, surface, Options::default()).unwrap();
    assert_eq!(plan.bytes(), 4 * 131_072 + 512);
    assert_eq!(
        plan.check(Arena::new(slot(256, plan.bytes() - 1)).unwrap()),
        Err(Error::Invalid(Invalid::Workspace(plan.bytes())))
    );
    seq.vectors = 0;
    let opts = Options {
        loop_filter: true,
        compressed: false,
    };
    let filter = Workspace::new(Mode::decoder(Codec::Mpeg4), seq, surface, opts).unwrap();
    assert_eq!(filter.extra(), 2 * surface.bytes());
    assert_eq!(filter.bytes(), 512 + 2 * surface.bytes());
    seq.scratch = u32::MAX;
    assert_eq!(
        Workspace::new(Mode::decoder(Codec::Mpeg4), seq, surface, opts),
        Err(Error::Invalid(Invalid::Overflow))
    );
}

#[test]
fn stream_boundary_and_doorbell_sizes() {
    let input = slot(0xffff_f000, 4096);
    assert_eq!(Stream::input(input, Span::new(100, 1)).unwrap().size, 612);
    assert_eq!(Stream::input(input, Span::new(100, 2)).unwrap().size, 1124);
    assert_eq!(Stream::input(input, Span::new(4095, 1)).unwrap().size, 4096);
    assert!(Stream::input(input, Span::new(4095, 2)).is_err());
    assert!(Stream::input(input, Span::new(0, 0)).is_err());
    assert!(Stream::output(slot(0x1000, 4095), 0).is_err());
    assert!(Stream::output(slot(0x1001, 4096), 0).is_err());
    let output = Stream::output(input, 1024).unwrap();
    assert_eq!(output.payload(3072), Ok(Span::new(1024, 3072)));
    assert_eq!(
        output.payload(3073),
        Err(Error::Device(Fault::Length(3073)))
    );
    let c = Counts {
        posted: 4,
        retired: u32::MAX - 2,
    };
    assert_eq!(c.outstanding(), 7);
    assert_eq!(c.available(0), Some(3));
    assert_eq!(c.available(5), None);
    assert_eq!(c.offset(), 125 * 512);
}

#[test]
fn rates_fields_and_validation() {
    let fps = Rate::new(60_000, 1001).unwrap();
    assert_eq!(encoder::frame_rate(Codec::Hevc, fps), Ok(0x2710_00a6));
    assert_eq!(encoder::frame_rate(Codec::H263, fps), Ok(0x00ff_0004));
    assert!(encoder::frame_rate(Codec::H264, Rate::new(1, 10).unwrap()).is_err());
    assert_eq!(Slices::Rows(8).words(HD), Ok([1, 960, 0]));
    assert_eq!(Slices::Bits(8000).words(HD), Ok([6, 0, 8000]));
    assert_eq!(Slices::Fixed(8000).words(HD), Ok([7, 0, 8000]));
    assert!(Slices::Blocks(8161).words(HD).is_err());
    assert!(
        Gop {
            period: u32::MAX,
            b: 3,
            anchors: true
        }
        .words(false)
        .is_err()
    );
    let mut enc = Encoder::new(
        Coding::Avc(Avc::default()),
        Size::new(7680, 4320).unwrap(),
        raw(Pixel::Nv12),
        fps,
    );
    assert_eq!(enc.profile() & 0xff, 2);
    enc.two_references = true;
    assert!(enc.check(ALL).is_err());
    enc.two_references = false;
    enc.layers = Layers {
        count: 2,
        priority: Some(63),
        ..Layers::default()
    };
    assert!(enc.check(ALL).is_err());
    enc.layers = Layers::default();
    enc.qp[0] = Qp {
        min: 0,
        max: 51,
        value: -1,
    };
    assert!(enc.check(ALL).is_err());
    enc.qp[0] = Qp::new(Codec::H264);
    enc.target = Target {
        control: Control::Constant,
        ..Target::default()
    };
    assert!(enc.check(ALL).is_err());
    enc.target.bitrate = 32_000_000;
    assert!(enc.check(ALL).is_ok());
    enc.coding = Coding::Hevc(Hevc {
        depth: 4,
        ..Hevc::default()
    });
    assert!(enc.check(ALL).is_err());
}

#[test]
fn tuning_permits_controls_only() {
    for reg in [
        r::E_H264_OPTIONS,
        r::E_HEVC_OPTIONS,
        r::E_MV_HOR_RANGE,
        r::E_RC_MODE,
        r::E_MVC_INTER_VIEW_PREDICTION_ON,
    ] {
        assert_eq!(Tuning::check(&[Tuning { reg, value: 1 }]), Ok(()));
    }
    for reg in [
        r::HOST2RISC_CMD,
        r::D_DECODED_FIRST_PLANE_ADDR,
        r::E_SOURCE_FIRST_ADDR,
        r::E_RC_MODE.at(1, 2),
        r::E_STREAM_BUFFER_ADDR,
        r::E_ROI_BUFFER_ADDR,
        r::E_METADATA_BUFFER_ADDR,
        Reg::new(usize::MAX),
    ] {
        assert_eq!(
            Tuning::check(&[Tuning { reg, value: 1 }]),
            Err(Error::Invalid(Invalid::Control(reg.offset as u32)))
        );
    }
    assert_eq!(
        Tuning::check(
            &[Tuning {
                reg: r::E_ENC_OPTIONS,
                value: 1
            }; 101]
        ),
        Err(Error::Invalid(Invalid::Capacity))
    );
}

#[test]
fn metadata_bounds_and_wire_order() {
    let mut h = HdrPlus {
        country: 0xb5,
        provider: 0x3c,
        oriented: 0x5a55,
        application: 4,
        version: 1,
        target: 0x7ff_ffff,
        target_actual: true,
        max_scl: [0x1_ffff; 3],
        average: 88,
        count: 15,
        distribution: core::array::from_fn(|i| Percentile {
            percentage: i as u8 * 6,
            value: i as u32 * 201,
        }),
        bright: 1023,
        mastering_actual: true,
        tone: Some(ToneMap {
            knee: [3000, 4019],
            count: 15,
            anchors: core::array::from_fn(|i| i as u16 * 70),
        }),
        saturation: Some(63),
    };
    let mut words = h.words().unwrap();
    assert_eq!(&words[..3], &[0x5a00_3cb5, 0x0101_0455, 0x0fff_ffff]);
    assert_eq!(words[22], 4095);
    assert_eq!(words[29], 127);
    assert_eq!(HdrPlus::decode(&words), Ok(h));
    words[7] = 101;
    assert_eq!(HdrPlus::decode(&words), Err(Error::Device(Fault::Metadata)));
    h.count = 16;
    assert_eq!(h.words(), Err(Error::Invalid(Invalid::Metadata)));
    h.count = 15;
    h.tone.as_mut().unwrap().anchors[14] = 1024;
    assert!(h.words().is_err());
    let record = [9, 0, 0, 0, 2, 0, 0, 0, 0x12, 0x42, 1, 0, 0, 0, 0, 0, 0, 0];
    let (ty, data, rest) = hdr::payload(&record).unwrap();
    assert_eq!(ty, 9);
    assert_eq!(data, [0x12, 0x42]);
    assert_eq!(hdr::payload(rest).unwrap().0, 1);
    for cut in 0..10 {
        assert_eq!(
            hdr::payload(&record[..cut]),
            Err(Error::Device(Fault::Metadata))
        );
    }
    let a = Arena::new(slot(0x4000, 4096)).unwrap();
    for (addr, len) in [(0x3ffc, 8), (0x4001, 8), (0x4000, 1025), (0x4ffc, 8)] {
        assert!(hdr::record(a, addr, len).is_err());
    }
    let light = StaticHdr::from_words([0x1234_5678, 1, 2, 3, 4, 5, 6]);
    assert_eq!(light.max_content, 0x1234);
    assert_eq!(light.max_average, 0x5678);
}

#[test]
fn color_and_cache_fields() {
    let color = Color {
        full: true,
        primaries: 1,
        transfer: 16,
        matrix: 9,
    };
    assert_eq!(color.word(false, false), Ok(0x8301_1009));
    assert_eq!(Color::decode(0x2301_1009, false), Some(color));
    assert_eq!(Color::decode(0x2000_0000, false), Some(Color::default()));
    assert_eq!(Color::decode(0, false), None);
    let vp9 = Color {
        primaries: 7,
        full: true,
        ..Color::default()
    };
    assert_eq!(vp9.word(true, false), Ok(0x9e00_0000));
    assert_eq!(Color::decode(0x78, true), Some(vp9));
    let mut cache = Cache {
        pictures: Allocation::Partial(3),
        chroma: true,
        ..Cache::default()
    };
    assert_eq!(cache.words(HD).unwrap()[4..], [1920 << 16, 384]);
    cache.pictures = Allocation::None;
    assert!(cache.words(HD).is_err());
    cache.pictures = Allocation::Partial(0);
    assert!(cache.words(HD).is_err());
}

proptest! {
    #[test]
    fn reported_curve_boundaries(w in prop::array::uniform::<_, 44>(any::<u32>())){
        let data=exynos_mfc::FilmGrain::decode(&w);
        prop_assert_eq!(data.is_ok(), w[1]&15<=14 && w[9]&15<=10 && w[15]&15<=10);
        if let Ok(frame)=data {
            let bytes=w.map(u32::to_le_bytes);
            let flat=bytes.as_flattened();
            prop_assert_eq!(&frame.luma.position,&flat[5..19]);
            prop_assert_eq!(&frame.luma.scale,&flat[20..34]);
            prop_assert_eq!(&frame.cb.curve.position,&flat[37..47]);
            prop_assert_eq!(&frame.cr.curve.scale,&flat[72..82]);
            prop_assert_eq!(&frame.coefficients,&flat[88..112]);
            prop_assert_eq!(&frame.cb.coefficients,&flat[112..137]);
            prop_assert_eq!(&frame.cr.coefficients,&flat[140..165]);
            prop_assert_eq!(frame.cb.curve.points().count(),(w[9]&15) as usize);
        }
    }
    #[test]
    fn allowed_tasks_use_granted_cache_ids(a in any::<u8>(),b in prop::option::of(any::<u8>()),c in prop::option::of(any::<u8>())){
        let p=exynos_mfc::Partitions{internal:a,references:b,pictures:c};
        let mask=p.mask();
        let values=[Some(a),b,c];
        prop_assert_eq!(mask.is_ok(),values.into_iter().flatten().all(|id|id<64));
        if let Ok(mask)=mask{
            for id in 0..64 {
                prop_assert_eq!((mask>>id)&1!=0,values.contains(&Some(id)));
            }
        }
    }

    #[test]
    fn planes_are_contiguous_and_addressed_in_bounds(
        idx in 0usize..Pixel::ALL.len(),width in 1u16..=8192,height in 1u16..=8192,
        single in any::<bool>(),shift in 4..=8u8,align_samples in any::<bool>(),bump in 0u32..0x10_0000,
    ){
        let pixel=Pixel::ALL[idx];
        let mut fmt=Format::new(pixel,1<<shift);
        fmt.align_samples=align_samples;
        if single{
            fmt.packing=Packing::Single;
            if fmt.check(Direction::Encode).is_err(){fmt.packing=Packing::Multi;}
        }
        let size=Size{width,height};
        let surface=Surface::new(size,fmt,Direction::Encode,Minimum::default()).unwrap();
        let base=16+bump*16;
        let a=surface.addresses(slot(u64::from(base),surface.bytes())).unwrap();
        let mut end=base;
        for(i,p)in surface.planes().iter().enumerate(){
            prop_assert_eq!(a.data[i],end);
            prop_assert_eq!(p.offset,end-base);
            prop_assert_eq!(end%16,0);
            prop_assert!(p.stride>0&&p.bytes>=p.stride);
            end+=p.bytes;
            if p.aux_bytes!=0{
                prop_assert_eq!(a.auxiliary[i],end);
                prop_assert!(p.aux_stride>0&&p.aux_bytes>=p.aux_stride);
                end+=p.aux_bytes;
            }
        }
        prop_assert_eq!(end-base,surface.bytes());
        prop_assert!(surface.addresses(slot(u64::from(base),surface.bytes()-1)).is_err());
    }

    #[test]
    fn large_plane_minima_are_checked(width in any::<u16>(),height in any::<u16>(),
        n in any::<u32>(),idx in 0usize..Pixel::ALL.len()){
        let pixel=Pixel::ALL[idx];
        let min=Minimum{data:[n,n,n],auxiliary:[n,n]};
        match Surface::new(Size{width,height},raw(pixel),Direction::Encode,min){
            Ok(s)=>{
                let total:u64=s.planes().iter().map(|p|u64::from(p.bytes)+u64::from(p.aux_bytes)).sum();
                prop_assert_eq!(total,u64::from(s.bytes()));
                prop_assert!(width>0&&height>0&&total>0);
                if !pixel.ten_bit(){prop_assert!(s.planes().iter().all(|p|p.bytes>=n));}
            }
            Err(e)=>prop_assert!(matches!(e,Error::Invalid(Invalid::Geometry|Invalid::Overflow))),
        }
    }

    #[test]
    fn encoder_workspace_covers_all_references(width in 1u16..=8192,height in 1u16..=8192,
        ten in any::<bool>(),compressed in any::<bool>(),pictures in 1u8..=r::RECON_COUNT,scratch in any::<u32>()){
        let mut seq=exynos_mfc_model::sequence(Size{width,height});
        seq.luma_bits=if ten{10}else{8};
        seq.chroma_bits=seq.luma_bits;
        seq.compressed=compressed;
        seq.pictures=pictures;
        seq.scratch=scratch;
        seq.vectors=0;
        let surface=seq.decoded(raw(if ten{Pixel::P010}else{Pixel::Nv12}),false).unwrap();
        match Workspace::new(Mode::encoder(Codec::Hevc),seq,surface,Options{compressed,loop_filter:false}){
            Ok(layout)=>{
                let frame=layout.picture();
                prop_assert_eq!(layout.scratch()%256,0);
                prop_assert!(layout.scratch()>=scratch&&layout.scratch()-scratch<256);
                prop_assert!(frame.luma>0&&frame.chroma>0&&frame.motion>0);
                let size=u64::from(frame.luma)+u64::from(frame.chroma)+u64::from(frame.motion);
                prop_assert_eq!(u64::from(layout.bytes()),size*u64::from(pictures)+u64::from(layout.scratch()));
            }
            Err(e)=>prop_assert_eq!(e,Error::Invalid(Invalid::Overflow)),
        }
    }

    #[test]
    fn nal_fields_preserve_byte_order(decode in any::<bool>(),n in any::<u32>(),id in any::<u32>(),
        payload in prop::collection::vec(any::<u32>(),nal::ENTRY/4-3),offset in 0usize..=16){
        let mut entry=nal::Entry::new(decode,n,id);
        entry.0[3..].copy_from_slice(&payload);
        let mut bytes=[0u8;nal::ENTRY+16];
        bytes[offset..offset+nal::ENTRY].copy_from_slice(&entry.bytes());
        prop_assert_eq!(&bytes[offset..offset+4],&[if decode{0xaa}else{0xbb};4]);
        prop_assert_eq!(&bytes[offset+4..offset+8],&n.to_le_bytes());
        prop_assert_eq!(&bytes[offset+8..offset+12],&id.to_le_bytes());
        prop_assert_eq!(nal::Entry::read(&bytes,offset).unwrap(),entry);
        prop_assert!(nal::Entry::read(&bytes[..offset+nal::ENTRY-1],offset).is_err());
        prop_assert!(nal::Entry::read(&bytes,usize::MAX).is_err());
    }

    #[test]
    fn cumulative_counters_are_modular(retired in any::<u32>(),jobs in 0..=128u32,done in 0..=129u32){
        let c=Counts{retired,posted:retired.wrapping_add(jobs)};
        prop_assert_eq!(c.outstanding(),jobs);
        prop_assert_eq!(c.available(retired.wrapping_add(done)),(done<=jobs).then_some(done));
        prop_assert_eq!(c.offset(),(retired as usize&127)*512);
    }

    #[test]
    fn hdr_tone_curve_round_trip(
        count in 0usize..=15,anchors in prop::collection::vec(0u16..1024,15),
        values in prop::collection::vec((0u8..=100,0u32..1<<17),15),k in any::<u16>(),
        country in any::<u8>(),provider in any::<u8>(),oriented in any::<u16>(),saturation in prop::option::of(0u8..64),
    ){
        let mut tone=ToneMap{count:count as u8,knee:[k&4095,k>>4],..Default::default()};
        tone.anchors[..count].copy_from_slice(&anchors[..count]);
        let mut hdr=HdrPlus{country,provider,oriented,count:count as u8,tone:Some(tone),saturation,..Default::default()};
        for(i,&(percentage,value))in values[..count].iter().enumerate(){hdr.distribution[i]=Percentile{percentage,value};}
        let words=hdr.words().unwrap();
        prop_assert_eq!(HdrPlus::decode(&words),Ok(hdr));
    }

    #[test]
    fn cpb_offset_and_read_ahead_within_slot(start in 0u32..1<<20,length in 1u32..1<<20,
        padding in 0u32..=1024){
        let s=slot(0x4000,start+length+padding);
        let c=Stream::input(s,Span::new(start,length)).unwrap();
        prop_assert!(c.size<=s.len&&c.size>=start+length);
        prop_assert_eq!(c.payload(length),Ok(Span::new(start,length)));
        if c.size<s.len{
            prop_assert_eq!((c.size-start)%512,0);
            prop_assert!(c.size>=start+length+511&&c.size<start+length+1023);
        }
    }
}
