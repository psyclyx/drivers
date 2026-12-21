use super::encode::dynamic;
use super::*;

#[test]
fn each_encoder_and_surface() {
    let (sim, mut driver) = active();
    let vp = Vp {
        version: 2,
        golden: true,
        refresh: 999,
        no_split: true,
        no_ivf: true,
        partitions: 8,
        sharpness: 7,
        filter: 63,
    };
    let coding = [
        Coding::Mpeg4 {
            advanced: true,
            level: 5,
        },
        Coding::H263,
        Coding::Bpg { extensions: 0 },
        Coding::Vp8(vp),
        Coding::Vp9(Vp {
            partitions: 1,
            filter: 0,
            sharpness: 0,
            ..vp
        }),
        Coding::Avc(Avc::default()),
    ];
    for (codec, pixel) in coding.into_iter().map(|v| (v, Pixel::Nv21)).chain(
        Pixel::ALL
            .into_iter()
            .map(|p| (Coding::Hevc(Hevc::default()), p)),
    ) {
        let enc = settings(codec, pixel);
        let id = encoder(&sim, &mut driver, enc);
        assert_eq!(reg(&sim, r::PIXEL_FORMAT) & 15, pixel.selector());
        if matches!(codec, Coding::Vp8(_)) {
            assert_eq!(reg(&sim, r::E_VP8_OPTION) & 0x1c79, 0x1440);
            assert_eq!(reg(&sim, r::E_VP8_FILTER_OPTION), 0x3f07);
        }
        if matches!(codec, Coding::Vp9(_)) {
            assert_eq!(reg(&sim, r::E_VP9_OPTION) & 0x180b, 0x100a);
            assert_eq!(reg(&sim, r::E_VP9_GOLDEN_FRAME_OPTION), 1999);
        }
        let (input_slot, output_slot) = pair(&sim, &mut driver, id, 0, 123);
        let done = cmd(&sim, &mut driver, id, encode(input_slot, output_slot));
        let slot = driver
            .instance(id)
            .unwrap()
            .queue(Port::Input)
            .frame(input_slot)
            .unwrap();
        let planes = enc
            .check(driver.features())
            .unwrap()
            .addresses(slot.segment)
            .unwrap();
        for (i, n) in planes.data.into_iter().enumerate() {
            assert_eq!(reg(&sim, r::E_SOURCE_FIRST_ADDR.at(i, 4)), n);
        }
        for (i, n) in planes.auxiliary.into_iter().enumerate() {
            assert_eq!(reg(&sim, r::E_SOURCE_FIRST_2BIT_ADDR.at(i, 4)), n);
        }
        assert_eq!(
            read::<4>(&sim, &mut driver, id, output_slot, 0),
            [123, 0, 0, 0]
        );
        release(&mut driver, id, done);
        close(&sim, &mut driver, id);
    }
    sim.run(driver.stop(&sim)).unwrap();
}

#[test]
fn sbwc_sequence_needs_both_firmware_and_decoder_permission() {
    use exynos_mfc::SbwcLimits;
    let (s, mut c) = active();
    let coded = Size::new(64, 32).unwrap();
    let hdr = (1 << 29) | (1 << 24) | (9 << 16) | (16 << 8) | 9;
    let limits = SbwcLimits {
        maximum: Some(coded),
        exclude_hdr10: true,
    };
    for (firmware, ten, signal, max, allowed) in [
        (true, true, hdr, coded, false),
        (true, false, 0, Size::new(63, 32).unwrap(), false),
        (true, false, 0, Size::new(64, 31).unwrap(), false),
        (true, false, hdr, coded, true),
        (true, true, hdr & !(1 << 24), coded, true),
        (false, true, 0, coded, false),
    ] {
        let pixel = if ten { Pixel::Sbwc10 } else { Pixel::Sbwc8 };
        let mut seq = sequence(coded);
        seq.visible = coded.crop(2, 2, 2, 2).unwrap();
        seq.compressed = firmware;
        if ten {
            seq.luma_bits = 10;
            seq.chroma_bits = 10;
        }
        if firmware && !allowed {
            // Only valid for the rejected compressed layout.
            seq.minimum.data[0] = 65_536;
        }
        s.with_device(|m, _| {
            m.header_status(
                Header {
                    sequence: Some(seq),
                    ..Header::default()
                },
                exynos_mfc_model::HeaderStatus {
                    signal,
                    ..Default::default()
                },
            );
        });
        let instance = setup(&s, Setup::decoder(Codec::Hevc, format(pixel)), 1 << 20)
            .with_sbwc_limits(SbwcLimits {
                maximum: Some(max),
                ..limits
            });
        let id = open(&s, &mut c, instance);
        let parsed = parse(&s, &mut c, id);
        release(&mut c, id, parsed);
        let negotiated = c.instance(id).unwrap().sequence().unwrap();
        assert_eq!(negotiated.compressed, allowed);
        assert_eq!(negotiated.coded, coded);
        if allowed {
            cmd(&s, &mut c, id, Request::Init(None));
        } else {
            s.clear_trace();
            assert_eq!(
                c.submit(&s, id, Request::Init(None)),
                Err(Error::Invalid(Invalid::Format))
            );
            assert_eq!(s.records(), []);
            let linear = if ten { Pixel::P010 } else { Pixel::Nv12 };
            cmd(&s, &mut c, id, Request::Init(Some(format(linear))));
            assert!(reg(&s, r::D_FIRST_PLANE_DPB_SIZE) < 65_536);
        }
        assert_eq!(reg(&s, r::PIXEL_FORMAT) & (1 << 9) != 0, allowed);
        let (i, t) = pair(&s, &mut c, id, 0, 1);
        let done = cmd(&s, &mut c, id, decode(i, t));
        assert_eq!(done.output, Some(t));
        release(&mut c, id, done);
        close(&s, &mut c, id);
    }
    s.run(c.stop(&s)).unwrap();
}

#[test]
fn sbwc_resize_revalidates_coded_dimensions_before_reusing_the_layout() {
    let (s, mut c) = active();
    let coded = Size::new(64, 32).unwrap();
    let mut seq = sequence(coded);
    seq.compressed = true;
    s.with_device(|m, _| {
        m.header(Header {
            sequence: Some(seq),
            ..Header::default()
        });
    });
    let instance = setup(
        &s,
        Setup::decoder(Codec::Vp9, format(Pixel::Sbwc8)),
        1 << 20,
    )
    .with_sbwc_limits(exynos_mfc::SbwcLimits {
        maximum: Some(coded),
        exclude_hdr10: false,
    });
    let id = open(&s, &mut c, instance);
    let parsed = parse(&s, &mut c, id);
    release(&mut c, id, parsed);
    cmd(&s, &mut c, id, Request::Init(None));
    let mut bigger = sequence(Size::new(96, 32).unwrap());
    bigger.compressed = true;
    bigger.vectors = 0;
    script(
        &s,
        Decode {
            show: Show::Resize(bigger),
            ..Default::default()
        },
    );
    let (i, t) = pair(&s, &mut c, id, 0, 4);
    cmd(&s, &mut c, id, decode(i, t));
    s.clear_trace();
    assert_eq!(c.reconfigure(id), Err(Invalid::Format.into()));
    assert_eq!(s.records(), []);
    let instance = c.instance(id).unwrap();
    assert_eq!(instance.phase(), Phase::Resizing);
    for (port, slot) in [(Port::Input, i), (Port::Output, t)] {
        assert_eq!(
            instance.queue(port).frame(slot).unwrap().ownership,
            Ownership::Staged
        );
    }
    close(&s, &mut c, id);
    s.run(c.stop(&s)).unwrap();
}

#[test]
fn each_decoder_and_surface() {
    let (sim, mut driver) = active();
    let defaults = [
        Codec::H264,
        Codec::H264Mvc,
        Codec::H263,
        Codec::Mpeg2,
        Codec::Mpeg4,
        Codec::Fimv1,
        Codec::Fimv2,
        Codec::Fimv3,
        Codec::Fimv4,
        Codec::Vc1,
        Codec::Vc1Rcv,
        Codec::Vp8,
        Codec::Vp9,
        Codec::Av1,
        Codec::Bpg,
    ];
    let outputs = Pixel::ALL
        .into_iter()
        .filter(|p| p.ratio() == 0 && p.rgb_bytes() == 0);
    for (codec, pixel) in defaults
        .into_iter()
        .map(|v| (v, Pixel::Nv12))
        .chain(outputs.map(|p| (Codec::Hevc, p)))
    {
        let mut seq = sequence(Size::new(64, 32).unwrap());
        if pixel.ten_bit() {
            seq.luma_bits = 10;
            seq.chroma_bits = 10;
        }
        if pixel.is_422() {
            seq.chroma = 2;
        }
        seq.compressed = pixel.sbwc();
        sim.with_device(|m, _| {
            m.header(Header {
                sequence: Some(seq),
                ..Default::default()
            });
        });
        let controls = Decoder {
            fimv_size: (codec == Codec::Fimv1).then_some(seq.coded),
            loop_filter: codec == Codec::Mpeg4,
            crc: true,
            delay: Some(1),
            idr: true,
            sei: true,
            ..Default::default()
        };
        let id = open(
            &sim,
            &mut driver,
            setup(
                &sim,
                Setup::Decode {
                    codec,
                    controls,
                    format: format(pixel),
                },
                1 << 20,
            ),
        );
        let header = parse(&sim, &mut driver, id);
        assert_eq!(reg(&sim, r::D_DEC_OPTIONS), controls.options(codec));
        assert_eq!(reg(&sim, r::D_DISPLAY_DELAY), 1);
        assert_eq!(
            reg(&sim, r::D_SEI_ENABLE),
            if codec == Codec::Av1 { 0xf6 } else { 0x76 }
        );
        assert_eq!(reg(&sim, r::DBG_INFO_ENABLE), u32::from(pixel.sbwc()) << 1);
        release(&mut driver, id, header);
        cmd(&sim, &mut driver, id, Request::Init(None));
        let (input_slot, output_slot) = pair(&sim, &mut driver, id, 0, 55);
        script(
            &sim,
            Decode {
                planes: [
                    vec![1, 2],
                    vec![3, 4],
                    if pixel.planes() == 3 {
                        vec![5, 6]
                    } else {
                        Vec::new()
                    },
                ],
                ..Default::default()
            },
        );
        let done = cmd(&sim, &mut driver, id, decode(input_slot, output_slot));
        let raw = driver.instance(id).unwrap().layout().unwrap().surface;
        for (i, p) in raw.planes().iter().enumerate() {
            let index = 2 * i as u8;
            assert_eq!(
                read::<2>(&sim, &mut driver, id, output_slot, p.offset),
                [1 + index, 2 + index]
            );
        }
        assert_eq!(
            driver
                .instance(id)
                .unwrap()
                .decoded()
                .unwrap()
                .display
                .visible()
                .unwrap(),
            seq.visible
        );
        release(&mut driver, id, done);
        close(&sim, &mut driver, id);
    }
    sim.run(driver.stop(&sim)).unwrap();
}

#[test]
fn raw_metadata_and_color_across_interfaces() {
    let (sim, mut driver) = active();
    let controls = Decoder {
        delay: Some(2),
        serial: true,
        decoding_order: true,
        raw_hdr: true,
        ..Default::default()
    };
    let config = Setup::Decode {
        codec: Codec::Hevc,
        format: format(Pixel::Nv12),
        controls,
    };
    let id = open(&sim, &mut driver, setup(&sim, config, 65536));
    let header = parse(&sim, &mut driver, id);
    release(&mut driver, id, header);
    assert_eq!(reg(&sim, r::METADATA_ENABLE), 8);
    assert_eq!(reg(&sim, r::D_SEI_ENABLE), 0x34);
    cmd(&sim, &mut driver, id, Request::Init(None));
    for queued in [false, true] {
        let (input_slot, output_slot) = pair(&sim, &mut driver, id, 1, 41);
        script(
            &sim,
            Decode {
                raw: vec![1, 3, 5, 7, 9],
                signal: 0x2309_1009,
                ..Default::default()
            },
        );
        if queued {
            sim.run(driver.start_queue(&sim)).unwrap();
            driver
                .enqueue(&sim, id, decode(input_slot, output_slot))
                .unwrap();
        } else {
            driver
                .submit(&sim, id, decode(input_slot, output_slot))
                .unwrap();
        }
        let mut buf = [0; 32];
        assert_eq!(
            driver.instance(id).unwrap().read_metadata(&sim, &mut buf),
            Err(Error::Invalid(Invalid::Busy))
        );
        let done = sim.run(driver.wait_next(&sim)).unwrap();
        let i = driver.instance(id).unwrap();
        assert_eq!(
            i.read_metadata(&sim, &mut buf[..12]),
            Err(Error::Invalid(Invalid::Buffer))
        );
        let n = i.read_metadata(&sim, &mut buf).unwrap();
        assert_eq!(n, 13);
        let (kind, payload, tail) = exynos_mfc::hdr::payload(&buf[..n]).unwrap();
        assert_eq!(kind, 4);
        assert_eq!(payload, [1, 3, 5, 7, 9]);
        assert_eq!(tail, []);
        let r = i.decoded().unwrap();
        assert_eq!(r.cycles.is_some(), queued);
        assert_eq!(
            r.color(Codec::Hevc),
            Some(exynos_mfc::Color {
                full: true,
                primaries: 9,
                transfer: 16,
                matrix: 9
            })
        );
        release(&mut driver, id, done);
        if queued {
            sim.run(driver.stop_queue(&sim)).unwrap();
        }
    }
    close(&sim, &mut driver, id);
    let id = decoder(&sim, &mut driver, Codec::Hevc);
    let (input_slot, output_slot) = pair(&sim, &mut driver, id, 1, 41);
    script(
        &sim,
        Decode {
            hdr: Some(dynamic().words().unwrap()),
            ..Default::default()
        },
    );
    let done = cmd(&sim, &mut driver, id, decode(input_slot, output_slot));
    assert_eq!(
        driver.instance(id).unwrap().decoded().unwrap().hdr(),
        Ok(Some(dynamic()))
    );
    release(&mut driver, id, done);
    close(&sim, &mut driver, id);
}

#[test]
fn slc_bank_selection() {
    let (sim, mut driver) = active();
    let cache = Cache {
        internal: true,
        references: true,
        pictures: Allocation::Partial(2),
        luma: true,
        chroma: true,
    };
    let i = setup(
        &sim,
        Setup::decoder(Codec::Hevc, format(Pixel::Nv12)),
        65_536,
    )
    .with_cache(cache);
    let id = open(&sim, &mut driver, i);
    let header = parse(&sim, &mut driver, id);
    release(&mut driver, id, header);
    cmd(&sim, &mut driver, id, Request::Init(None));
    for (reg_id, value) in [
        (r::D_AXI_RD_ATTR0_SLC, 0x0405_5155),
        (r::D_AXI_RD_ATTR0_SLC.at(1, 4), 0x0425_5100),
        (r::D_AXI_RD_ATTR0_SLC.at(2, 4), 0x5555),
        (r::D_AXI_RD_ATTR0_SLC.at(3, 4), 0x80),
        (r::D_LF_PIXEL_POSX_SLC, 64 << 16),
        (r::D_LF_PIXEL_POSX_SLC.at(1, 4), 64),
    ] {
        assert_eq!(reg(&sim, reg_id), value, "{reg_id:?}");
    }
    close(&sim, &mut driver, id);
    let cache = Cache {
        internal: false,
        references: true,
        pictures: Allocation::Full,
        luma: false,
        chroma: true,
    };
    let id = open(
        &sim,
        &mut driver,
        setup(&sim, Setup::Encode(h264()), 65536).with_cache(cache),
    );
    let output = reserve(&mut driver, id, Port::Output, 0, 0);
    let header = cmd(
        &sim,
        &mut driver,
        id,
        Request::Header {
            output: Some(output),
            offset: 0,
        },
    );
    release(&mut driver, id, header);
    cmd(&sim, &mut driver, id, Request::Init(None));
    assert_eq!(reg(&sim, r::E_AXI_RD_ATTR0_SLC), 0x55);
    assert_eq!(reg(&sim, r::E_AXI_RD_ATTR0_SLC.at(1, 4)), 1 << 20);
    assert_eq!(reg(&sim, r::E_AXI_RD_ATTR0_SLC.at(2, 4)), 0x5555);
    assert_eq!(reg(&sim, r::E_AXI_RD_ATTR0_SLC.at(3, 4)), 0);
    close(&sim, &mut driver, id);
}

#[test]
fn hardware_transport_and_gdc() {
    for feed in [Feed::Hardware, Feed::Display, Feed::Gdc] {
        let sim = Sim::new(MfcModel::new(ModelConfig::default()), DMA_BASE);
        let core = Window::new(sim.mmio(), 0);
        let side = Window::new(sim.mmio(), SIDE);
        let route = match feed {
            Feed::Hardware => Route::hardware(side),
            Feed::Display => Route::display(side, 0x125, 3).unwrap(),
            Feed::Gdc => Route::gdc(side, 0x125),
            Feed::Memory => unreachable!(),
        };
        let mut driver = Controller::<_, _, 2, 8>::new(core, memory(&sim), config())
            .unwrap()
            .with_route(route)
            .unwrap();
        sim.run(driver.start(&sim, &image())).unwrap();
        let mut enc = h264();
        enc.feed = feed;
        let id = driver
            .register(setup(&sim, Setup::Encode(enc), 65536))
            .unwrap();
        assert_eq!(
            driver.register(setup(&sim, Setup::Encode(enc), 65536)),
            Err(Error::Invalid(Invalid::Busy))
        );
        sim.run(driver.execute(&sim, id, Request::Open)).unwrap();
        let mut reserve = |port, slot: u32, tag| {
            driver
                .session(id)
                .unwrap()
                .frames(port)
                .reserve(Span::new(16384 * slot, 16384), Tag::new(tag, 0))
                .unwrap()
        };
        let source = reserve(Port::Input, 0, 99);
        let header = (!feed.streamed()).then(|| reserve(Port::Output, 0, 0));
        let output = (!feed.streamed()).then(|| reserve(Port::Output, 1, 0));
        sim.run(driver.execute(
            &sim,
            id,
            Request::Header {
                output: header,
                offset: 0,
            },
        ))
        .unwrap();
        sim.run(driver.execute(&sim, id, Request::Init(None)))
            .unwrap();
        bitstream(
            &sim,
            Encode {
                bytes: vec![0xdf; 9],
                ..Default::default()
            },
        );
        let frame = sim
            .run(driver.execute(
                &sim,
                id,
                Request::Encode {
                    input: source,
                    output,
                    offset: 0,
                    changes: None,
                },
            ))
            .unwrap();
        sim.with_device(|m, _| {
            assert_eq!(m.failure(), None);
            if feed.streamed() {
                assert_eq!(m.transport().len(), 2);
                assert_eq!(m.transport()[1], [0xdf; 9]);
            } else {
                assert_eq!(m.transport().len(), 0);
            }
            if feed == Feed::Hardware {
                assert_eq!(m.side(r::HWFC_INDEX), 99);
            } else {
                assert_eq!(m.side(r::VOTF_CLOCK), 1);
                assert_eq!(m.side(r::VOTF_LOCAL), 0x125);
                assert_eq!(m.side(r::VOTF_RING), 1);
                assert_eq!(m.side(r::VOTF_CHANNEL_RECOVERY), 3);
                assert_eq!(
                    m.side(r::VOTF_CHANNEL_FIRST),
                    if feed == Feed::Display { 1 } else { 2 }
                );
                assert_eq!(m.side(r::VOTF_CHANNEL_TOKEN), m.side(r::VOTF_CHANNEL_FIRST));
                let display = feed == Feed::Display;
                if display {
                    assert_eq!(m.word(r::E_SOURCE_VOTF_BUF_INDEX), 99);
                }
                assert_eq!(
                    m.side(r::VOTF_CHANNEL_LIMIT.at(1, r::VOTF_STRIDE)),
                    if display { 255 } else { 1 }
                );
                assert_eq!(
                    m.side(r::VOTF_CHANNEL_FRAME.at(1, r::VOTF_STRIDE)),
                    if display { 32 } else { 1 }
                );
            }
        });
        assert_eq!((frame.bytes, frame.output), (9, output));
        sim.run(driver.execute(&sim, id, Request::Close)).unwrap();
        if feed != Feed::Hardware {
            assert_eq!(sim.mmio().window(SIDE).read(r::VOTF_CLOCK), 0);
            assert_eq!(sim.mmio().window(SIDE).read(r::VOTF_RING), 1);
        }
        sim.run(driver.stop(&sim)).unwrap();
    }
}

#[test]
fn av1_grain_crc_and_bars_report() {
    use exynos_mfc_model::Report;
    let (sim, mut c) = active();
    let setup_info = Setup::Decode {
        codec: Codec::Av1,
        format: format(Pixel::Nv12),
        controls: Decoder {
            crc: true,
            black_bar: true,
            sei: true,
            ..Decoder::default()
        },
    };
    let id = open(&sim, &mut c, setup(&sim, setup_info, 1 << 20));
    let header = parse(&sim, &mut c, id);
    release(&mut c, id, header);
    assert_eq!(reg(&sim, r::D_SEI_ENABLE) & 0x82, 0x82);
    cmd(&sim, &mut c, id, Request::Init(None));
    let mut words = [0u32; 44];
    words[0] = (0x4512 << 1) | 1;
    words[1] = 0x4321_1004;
    words[2] = 0xf8;
    words[5] = 0x2030_4050;
    words[8] = 1 << 16;
    words[9] = 0x3322_1103;
    words[12] = 0x0066_5544;
    words[15] = 0x0082_1002;
    words[18] = 0xaabb;
    words[21] = 14;
    words[27] = 0x1357_9bdf;
    words[34] = 0x81;
    words[41] = 0x7f;
    words[42] = 0x15a8_1be9;
    words[43] = 0x0f7b_ae98;
    let report = Report {
        light: Some([0x4000_1000, 65535, 3, 0x234, 10, 15, 20]),
        packing: Some([3, 4, 7]),
        display: [2, 4, 6, 8, 10],
        decoded: [15, 12, 9, 6, 3],
        bars: Some([2 | (4 << 16), 0x3c | (24 << 16)]),
        grain: Some(words),
        av1: 1 << 18,
        ..Report::default()
    };
    script(
        &sim,
        Decode {
            report: report.clone(),
            ..Decode::default()
        },
    );
    let (input, output) = pair(&sim, &mut c, id, 0, 10);
    let frame = cmd(&sim, &mut c, id, decode(input, output));
    assert_eq!(reg(&sim, r::D_NAL_START_OPTIONS) & 8, 8);
    let d = c.instance(id).unwrap().decoded().unwrap();
    assert_eq!(
        d.content().unwrap(),
        Some(Size::new(64, 32).unwrap().crop(2, 4, 2, 4).unwrap())
    );
    assert_eq!(d.light.words(), report.light.unwrap());
    assert_eq!(d.packing, report.packing.unwrap());
    assert_eq!(d.display.crc, report.display);
    assert_eq!(d.decoded.crc, report.decoded);
    assert_eq!(d.grain, Some(words));
    assert_eq!(d.av1, 1 << 18);
    let fg = d.film_grain().unwrap().unwrap();
    assert!(fg.apply && fg.from_luma && fg.overlap && fg.restricted && fg.identity);
    assert_eq!(
        (fg.seed, fg.scaling, fg.lag, fg.shift, fg.scale_shift),
        (0x4512, 10, 3, 7, 2)
    );
    assert_eq!(
        fg.luma.points().collect::<Vec<_>>(),
        [(16, 80), (33, 64), (67, 48), (248, 32)]
    );
    assert_eq!(
        fg.cb.curve.points().collect::<Vec<_>>(),
        [(17, 68), (34, 85), (51, 102)]
    );
    assert_eq!(
        fg.cr.curve.points().collect::<Vec<_>>(),
        [(16, 187), (130, 170)]
    );
    assert_eq!(
        (fg.cb.mult, fg.cb.luma_mult, fg.cb.offset),
        (0xbe, 0x81, 0x15a)
    );
    assert_eq!(
        (fg.cr.mult, fg.cr.luma_mult, fg.cr.offset),
        (0x98, 0xae, 0x17b)
    );
    assert_eq!(
        (
            fg.coefficients[23],
            fg.cb.coefficients[24],
            fg.cr.coefficients[24]
        ),
        (19, 129, 127)
    );
    release(&mut c, id, frame);
    words[1] = 15;
    let malformed = Report {
        grain: Some(words),
        bars: Some([128, 64 | (32 << 16)]),
        ..Report::default()
    };
    script(
        &sim,
        Decode {
            report: malformed,
            ..Decode::default()
        },
    );
    let (a, b) = pair(&sim, &mut c, id, 1, 11);
    let done = cmd(&sim, &mut c, id, decode(a, b));
    let malformed = c.instance(id).unwrap().decoded().unwrap();
    assert_eq!(malformed.film_grain(), Err(DeviceFault::Metadata.into()));
    assert_eq!(malformed.content(), Err(DeviceFault::Metadata.into()));
    release(&mut c, id, done);
    close(&sim, &mut c, id);
    sim.run(c.stop(&sim)).unwrap();
}
