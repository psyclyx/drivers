use super::*;

#[test]
fn avc_options_and_picture_edits() {
    use exynos_mfc::{
        Insert,
        encoder::{Map as Groups, Motion, Skip},
    };
    let mut cfg = config();
    cfg.tuning = &[
        Tuning {
            reg: r::E_ENC_OPTIONS,
            value: 1 << 14,
        },
        Tuning {
            reg: r::E_H264_OPTIONS,
            value: 1 << 21,
        },
        Tuning {
            reg: r::E_MV_HOR_RANGE,
            value: 77,
        },
    ];
    let (sim, mut driver) = world(cfg, ModelConfig::default());
    sim.run(driver.start(&sim, &image())).unwrap();
    let avc = Avc {
        profile: 2,
        level: 41,
        cabac: true,
        transform: true,
        filter: 2,
        offsets: [-3, 4],
        interlaced: true,
        refresh: Some(128),
        aspect: Size::new(8, 5).ok(),
        groups: Groups::Interleaved {
            groups: 2,
            runs: [7, 4, 0, 0],
        },
        order: Some([7, 0, 5, 2, 3, 4, 1, 6]),
        weighted: 3,
        long_term: 5,
        vui: true,
        packing: Some((4, true)),
    };
    let mut settings = settings(Coding::Avc(avc), Pixel::Nv12);
    settings.visible = settings.coded.crop(2, 4, 2, 4).unwrap();
    settings.gop = Gop {
        period: 0x12345,
        b: 3,
        anchors: false,
    };
    settings.layers = Layers {
        count: 2,
        maximum: Some(5),
        predictive: true,
        qp: Some([20; 7]),
        bitrate: Some([400_000; 7]),
        priority: Some(6),
    };
    settings.target = Target {
        control: Control::LimitIntra(40),
        bitrate: 1_600_000,
        blocks: true,
        perceptual: 3,
        minimum_quality: true,
        drop: true,
        dynamic_qp: false,
        skip: Skip::Buffer(18),
    };
    settings.motion = Motion {
        mode: 2,
        range: [0, 128],
        centers: [[-4, 3], [127, -128]],
    };
    settings.slices = Slices::Rows(1);
    settings.chroma_qp = [-3, 10];
    settings.padding = Some([16, 128, 128]);
    settings.refresh = 2;
    settings.two_references = true;
    settings.sub_gop = true;
    settings.joined = true;
    settings.prepend = true;
    settings.serial = true;
    settings.weighted_pass = true;
    settings.adaptive_gop = true;
    settings.qp_pass = true;
    let id = encoder(&sim, &mut driver, settings);
    for (reg_id, expected) in [
        (r::E_CROPPED_FRAME_WIDTH, 60),
        (r::E_CROPPED_FRAME_HEIGHT, 12),
        (r::E_FRAME_CROP_OFFSET, 4 << 16 | 2),
        (r::E_ENC_OPTIONS, 2 << 22 | 1 << 18 | 1 << 14 | 0x16),
        (r::E_H264_OPTIONS, 0x6220_37fd),
        (r::E_H264_OPTIONS_2, 0x384),
        (r::E_EXTENDED_SAR, 8 << 16 | 5),
        (r::E_H264_CHROMA_QP_OFFSET, 0x1d | 10 << 5),
        (r::E_H264_LF_ALPHA_OFFSET, 29),
        (r::E_H264_LF_ALPHA_OFFSET.at(1, 4), 4),
        (r::E_PADDING_CTRL, 0x8080_8010),
        (r::E_H264_FMO_SLICE_GRP_MAP_TYPE.at(4, 4), 6),
        (r::E_H264_ASO_SLICE_ORDER_0.at(2, 4), 5),
        (r::E_H264_FRAME_PACKING_SEI_INFO, 5),
        (r::E_MV_HOR_RANGE, 0x03fc_004d),
        (r::E_MV_VER_RANGE, 0x807f_0080),
        (r::E_GOP_CONFIG, 0x3_2345),
        (r::E_GOP_CONFIG2, 1),
        (r::E_NUM_T_LAYER, 0x1da),
        (r::E_PICTURE_PROFILE, 41 << 8 | 2),
        (r::E_HIGH_QUALITY_MODE, 0x51),
        (r::E_MSLICE_MODE, 1),
        (r::E_MSLICE_MODE.at(1, 4), 4),
        (r::E_RC_MODE, 40 << 8 | 0xb3),
        (r::E_VBV_BUFFER_SIZE, 18),
        (r::E_H264_HD_SVC_EXTENSION_0, 6 | 7 << 6),
        (r::E_HIERARCHICAL_BIT_RATE_LAYER0.at(6, 4), 400_000),
    ] {
        assert_eq!(reg(&sim, reg_id), expected, "{reg_id:?}");
    }
    let qp = Qp {
        value: 23,
        min: 5,
        max: 46,
    };
    let edits = Changes {
        insert: Insert::Idr,
        period: Some(0x3_4567),
        rate: Some(Rate::new(30_000, 1001).unwrap()),
        bitrate: Some(2_000_000),
        bounds: Some([qp; 3]),
        quantizer: None,
        intra_ratio: Some(33),
        layers: Some((4, [600_000; 7])),
        long_term: Some([4, 15]),
        weight: 1234,
        minimum_bits: Some(33_000),
        delta: Some(330),
        roi: Some(Roi {
            offset: 32,
            lower: 4,
            upper: 36,
        }),
        hdr: None,
    };
    let (a, b) = pair(&sim, &mut driver, id, 0, 24);
    sim.clear_trace();
    let req = |edits| Request::Encode {
        input: a,
        output: Some(b),
        offset: 19,
        changes: Some(edits),
    };
    assert_eq!(
        driver.submit(&sim, id, req(&edits)),
        Err(Error::Invalid(Invalid::Parameters))
    );
    assert_eq!(sim.records(), []);
    let edits = Changes {
        roi: Some(Roi {
            offset: 4096,
            lower: 4,
            upper: 36,
        }),
        ..edits
    };
    driver
        .session(id)
        .unwrap()
        .frames(Port::Input)
        .write(&sim, a, 4096, &[0x80; 32])
        .unwrap();
    bitstream(
        &sim,
        Encode {
            bytes: vec![42; 1100],
            kind: Kind::P,
            info: 1 << 20 | 28 << 12,
            ..Encode::default()
        },
    );
    let done = cmd(&sim, &mut driver, id, req(&edits));
    assert_eq!(
        (done.input, done.output, done.bytes),
        (Some(a), Some(b), 1100)
    );
    assert_eq!(read::<2>(&sim, &mut driver, id, b, 1098), [42, 42]);
    let e = driver.instance(id).unwrap().encoded().unwrap();
    assert_eq!(e.picture(), Some(Kind::I));
    assert!(e.idr());
    assert_eq!(e.qp(driver.features()), Some(28));
    assert_eq!(e.qp(Features::NONE), None);
    assert_eq!((e.tag, e.offset, e.count, e.cycles), (24, 19, 1, None));
    for (reg_id, expected) in [
        (r::E_FRAME_INSERTION, 3),
        (r::E_GOP_CONFIG, 0x3_4567),
        (r::E_GOP_CONFIG2, 3),
        (r::E_RC_FRAME_RATE, 0x2710_014d),
        (r::E_RC_BIT_RATE, 2_000_000),
        (r::E_RC_QP_BOUND, 0x2e05),
        (r::E_RC_QP_BOUND_PB, 0x2e05_2e05),
        (r::E_NUM_T_LAYER, 0x1dc),
        (r::E_H264_NAL_CONTROL, 0x7c0c),
        (r::E_RC_MODE, 33 << 8 | 0xb3),
        (r::E_BIT_COUNT_ENABLE, 1),
        (r::E_MIN_BIT_COUNT, 33_000),
        (r::E_TIME_STAMP_DELTA, 330),
        (r::E_PARAM_CHANGE, 0x3417),
        (r::E_RC_ROI_CTRL, 0x24_0401),
    ] {
        assert_eq!(reg(&sim, reg_id), expected, "{reg_id:?}");
    }
    release(&mut driver, id, done);
    assert!(!driver.instance(id).unwrap().queue_eligible());
    close(&sim, &mut driver, id);
    settings.target.control = Control::Constant;
    settings.weighted_pass = false;
    settings.adaptive_gop = false;
    settings.qp_pass = false;
    let id = encoder(&sim, &mut driver, settings);
    assert!(driver.instance(id).unwrap().queue_eligible());
    let edits = Changes {
        intra_ratio: None,
        ..edits
    };
    let (a, b) = pair(&sim, &mut driver, id, 1, 111);
    sim.run(driver.start_queue(&sim)).unwrap();
    let t = driver
        .enqueue(
            &sim,
            id,
            Request::Encode {
                input: a,
                output: Some(b),
                offset: 32,
                changes: Some(&edits),
            },
        )
        .unwrap();
    let done = sim.run(driver.wait_next(&sim)).unwrap();
    assert_eq!(done.token, t);
    assert_eq!(read::<4>(&sim, &mut driver, id, b, 0), 111u32.to_le_bytes());
    let e = driver.instance(id).unwrap().encoded().unwrap();
    assert_eq!(e.cycles.unwrap().hardware, 180);
    assert_eq!(e.cycles.unwrap().processing, 160);
    release(&mut driver, id, done);
    sim.with_device(|m, _| {
        assert_eq!(m.transfers().len(), 2);
        for transfer in m.transfers() {
            assert_eq!(
                transfer.changes,
                if transfer.queued.is_some() {
                    0x1417
                } else {
                    0x3417
                }
            );
            assert_eq!(transfer.roi, transfer.planes[0] + 4096);
            assert_eq!(transfer.input, [transfer.tag as u8; 16]);
        }
    });
    sim.run(driver.stop_queue(&sim)).unwrap();
    close(&sim, &mut driver, id);
}

pub(super) fn dynamic() -> exynos_mfc::HdrPlus {
    exynos_mfc::HdrPlus {
        country: 0xb5,
        provider: 0x3c,
        oriented: 0x1234,
        application: 4,
        version: 1,
        target: 1000,
        max_scl: [2, 3, 5],
        saturation: Some(8),
        ..Default::default()
    }
}

#[test]
fn hevc_signed_quantizers_motion_and_hdr() {
    use exynos_mfc::{Color, StaticHdr};
    let (sim, mut driver) = active();
    let hdr = StaticHdr {
        max_content: 1000,
        max_average: 300,
        max_luminance: 60_000,
        min_luminance: 2,
        white: 0x8000_4000,
        primaries: [10, 20, 30],
    };
    let hevc = Hevc {
        level: 62,
        high_tier: true,
        intra_422: false,
        depth: 3,
        refresh_type: 3,
        refresh_period: 555,
        constant_intra: true,
        lossless: false,
        wavefront: true,
        filter_off: false,
        across: true,
        offsets: [-5, 4],
        long_term: Some([3, 1]),
        general_pb: true,
        temporal_id: true,
        smooth: true,
        no_split: true,
        no_temporal_mv: true,
        merge: 7,
        no_start_code: true,
        weighted: true,
        hdr: Some(hdr),
    };
    let mut enc = settings(Coding::Hevc(hevc), Pixel::P010Vu);
    enc.color = Some(Color {
        full: true,
        primaries: 9,
        transfer: 16,
        matrix: 9,
    });
    enc.qp[0].value = -6;
    enc.chroma_qp = [-10, 1];
    enc.compressed = true;
    enc.two_references = true;
    enc.prepend = true;
    enc.sub_gop = true;
    enc.target.dynamic_qp = true;
    let id = encoder(&sim, &mut driver, enc);
    assert_eq!(reg(&sim, r::E_PICTURE_PROFILE), 0x25_3e03);
    assert_eq!(reg(&sim, r::E_HEVC_OPTIONS), 0x149f_e6bf);
    assert_eq!(reg(&sim, r::E_HEVC_OPTIONS_2), 0x81);
    assert_eq!(reg(&sim, r::E_HEVC_CHROMA_QP_OFFSET), 0x36);
    assert_eq!(
        reg(&sim, r::E_HEVC_LF_BETA_OFFSET_DIV2),
        (-5i32).cast_unsigned()
    );
    assert_eq!(reg(&sim, r::E_FIXED_PICTURE_QP) & 0xff00_00ff, 0xfa00_00fa);
    assert_eq!(reg(&sim, r::PIXEL_FORMAT), 0x211);
    assert_eq!(reg(&sim, r::E_ENC_OPTIONS), 1 << 8);
    assert_eq!(reg(&sim, r::E_RC_QP_BOUND) & 0xffff, 0x33f4);
    assert_eq!(reg(&sim, r::E_CONTENT_LIGHT_LEVEL_INFO_SEI), 0x03e8_012c);
    assert_eq!(reg(&sim, r::E_CONTENT_LIGHT_LEVEL_INFO_SEI.at(6, 4)), 30);
    let (a, b) = pair(&sim, &mut driver, id, 0, 14);
    let edit = Changes {
        quantizer: Some(-12),
        hdr: Some(dynamic()),
        ..Changes::default()
    };
    let done = cmd(
        &sim,
        &mut driver,
        id,
        Request::Encode {
            input: a,
            output: Some(b),
            offset: 0,
            changes: Some(&edit),
        },
    );
    assert_eq!(reg(&sim, r::E_FIXED_PICTURE_QP) >> 24, 0xf4);
    assert_eq!(reg(&sim, r::E_HEVC_NAL_CONTROL), 0x47);
    assert_eq!(reg(&sim, r::E_ST_2094_40_SEI_0), 0x1200_3cb5);
    assert_eq!(reg(&sim, r::E_ST_2094_40_SEI_0.at(29, 4)), 17);
    release(&mut driver, id, done);
    let (a, b) = pair(&sim, &mut driver, id, 0, 15);
    let done = cmd(&sim, &mut driver, id, encode(a, b));
    assert_eq!(reg(&sim, r::E_FIXED_PICTURE_QP) >> 24, 0xfa);
    assert_eq!(reg(&sim, r::E_HEVC_NAL_CONTROL), 7);
    release(&mut driver, id, done);
    close(&sim, &mut driver, id);
}

#[test]
fn encoder_reordering_and_drain() {
    let (sim, mut driver) = active();
    let mut enc = h264();
    enc.gop.b = 2;
    let id = encoder(&sim, &mut driver, enc);
    let (a, b) = pair(&sim, &mut driver, id, 0, 101);
    let (d, e) = pair(&sim, &mut driver, id, 1, 102);
    bitstream(
        &sim,
        Encode {
            emit: Emit::Hold,
            ..Default::default()
        },
    );
    let held = cmd(&sim, &mut driver, id, encode(a, b));
    assert_eq!((held.input, held.output, held.bytes), (None, None, 0));
    assert_eq!(
        driver.instance(id).unwrap().queue(Port::Input).pending(),
        a.bit()
    );
    bitstream(
        &sim,
        Encode {
            emit: Emit::Previous,
            bytes: vec![0x31; 9],
            ..Default::default()
        },
    );
    let done = cmd(&sim, &mut driver, id, encode(d, e));
    assert_eq!((done.input, done.output), (Some(a), Some(e)));
    assert_eq!(
        driver
            .instance(id)
            .unwrap()
            .queue(Port::Output)
            .frame(e)
            .unwrap()
            .tag
            .id,
        101
    );
    release(&mut driver, id, done);
    bitstream(
        &sim,
        Encode {
            bytes: vec![0x47; 11],
            ..Default::default()
        },
    );
    let done = cmd(
        &sim,
        &mut driver,
        id,
        Request::Drain {
            output: Some(b),
            offset: 4,
        },
    );
    assert_eq!(
        (done.input, done.output, done.bytes),
        (Some(d), Some(b), 11)
    );
    assert_eq!(
        driver
            .instance(id)
            .unwrap()
            .queue(Port::Output)
            .frame(b)
            .unwrap()
            .tag
            .id,
        102
    );
    assert_eq!(read::<11>(&sim, &mut driver, id, b, 0), [0x47; 11]);
    assert_eq!(done.reason, Reason::SequenceEnd);
    release(&mut driver, id, done);
    assert_eq!(driver.instance(id).unwrap().phase(), Phase::Drained);
    close(&sim, &mut driver, id);
}
