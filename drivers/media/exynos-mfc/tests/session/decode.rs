use super::*;

#[test]
fn firmware_floor_and_legacy_base() {
    let mut cfg = config();
    cfg.nonsecure_base = false;
    cfg.floors = &[
        (Features::NAL_QUEUE, 0x01_0204),
        (Features::VP9_STRIDE, 0x01_0203),
    ];
    let (sim, mut driver) = world(
        cfg,
        ModelConfig {
            split_base: false,
            ..ModelConfig::default()
        },
    );
    assert_eq!(sim.records(), []);
    assert_eq!(
        sim.run(driver.start(&sim, &[])),
        Err(Error::Invalid(Invalid::Image))
    );
    let fw = sim.run(driver.start(&sim, &[1, 2, 3, 4])).unwrap();
    assert_eq!(fw.date(), 0x01_0203);
    assert_eq!(fw.family(), b'E');
    assert_eq!(sim.with_device(|m, _| m.image()), Some(0x0403_0201));
    assert!(reg(&sim, r::RISC_BASE_ADDRESS) != 0);
    assert_eq!(reg(&sim, r::RISC_NONSECURE_BASE_ADDR), 0);
    assert!(driver.features().contains(Features::VP9_STRIDE));
    assert!(!driver.features().contains(Features::NAL_QUEUE));
    assert_eq!(
        sim.run(driver.start_queue(&sim)),
        Err(Error::Unsupported(Unsupported::Features(
            Features::NAL_QUEUE.0
        )))
    );
    assert_eq!(driver.state(), State::Running);
    driver.set_frequency(800_000).unwrap();
    let id = decoder(&sim, &mut driver, Codec::Vp9);
    assert_eq!((reg(&sim, r::D_INIT_BUFFER_OPTIONS) >> 7) & 3, 2);
    let (a, b) = pair(&sim, &mut driver, id, 1, 31);
    driver
        .submit_with_flush(&sim, id, decode(a, b), true)
        .unwrap();
    assert_eq!(reg(&sim, r::HOST2RISC_CMD), 0x1_0005);
    assert_eq!(reg(&sim, r::TIMEOUT_VALUE), 200_000_000);
    sim.run(driver.wait_next(&sim)).unwrap();
    close(&sim, &mut driver, id);
    sim.run(driver.stop(&sim)).unwrap();
    assert_eq!(sim.run(driver.stop(&sim)), Ok(()));
}

#[test]
fn profile_handshake_and_format_retry() {
    let (sim, mut driver) = active();
    let mut seq = sequence(Size::new(80, 32).unwrap());
    seq.visible = seq.coded.crop(2, 0, 2, 2).unwrap();
    seq.luma_bits = 10;
    seq.chroma_bits = 10;
    seq.scratch = 1025;
    seq.minimum.data = [9216, 3584, 0];
    sim.with_device(|m, _| {
        m.header(Header {
            sequence: Some(seq),
            consumed: Some(4),
            ..Header::default()
        });
    });
    let instance = setup(&sim, Setup::decoder(Codec::Hevc, format(Pixel::Nv12)), 256);
    let id = open(&sim, &mut driver, instance);
    let parsed = parse(&sim, &mut driver, id);
    assert_eq!(parsed.bytes, 4);
    assert_eq!(
        driver
            .instance(id)
            .unwrap()
            .queue(Port::Input)
            .frame(parsed.input.unwrap())
            .unwrap()
            .payload,
        Span::new(3, 4)
    );
    assert_eq!(driver.instance(id).unwrap().sequence(), Some(seq));
    release(&mut driver, id, parsed);
    sim.clear_trace();
    assert_eq!(
        driver.submit(&sim, id, Request::Init(None)),
        Err(Error::Invalid(Invalid::Format))
    );
    let fmt = format(Pixel::P010);
    let plan = driver
        .instance(id)
        .unwrap()
        .plan(fmt, driver.features())
        .unwrap();
    assert_eq!(plan.workspace.scratch(), 1280);
    // mfc_dec_calc_dpb_size ignores header minima after a ten-bit memory type change.
    assert_eq!(plan.surface.planes()[0].bytes, 6400);
    assert_eq!(
        driver.submit(&sim, id, Request::Init(Some(fmt))),
        Err(Error::Invalid(Invalid::Workspace(plan.workspace.bytes())))
    );
    assert_eq!(sim.records(), []);
    let mut bigger = dma(&sim, plan.workspace.bytes() as usize);
    driver.replace_workspace(id, &mut bigger).unwrap();
    assert_eq!(bigger.len(), 256);
    cmd(&sim, &mut driver, id, Request::Init(Some(fmt)));
    assert_eq!(driver.instance(id).unwrap().phase(), Phase::Streaming);
    assert_eq!(reg(&sim, r::D_SCRATCH_BUFFER_SIZE), 1280);
    assert_eq!(reg(&sim, r::D_FIRST_PLANE_DPB_SIZE), 6400);
    assert_eq!(reg(&sim, r::D_NUM_DPB), 8);
    assert_eq!(reg(&sim, r::D_NUM_MV), 1);
    assert_eq!(
        reg(&sim, r::D_MV_BUFFER0),
        reg(&sim, r::D_SCRATCH_BUFFER_ADDR) + 1280
    );
    assert_eq!(
        driver.replace_workspace(id, &mut bigger),
        Err(Error::Invalid(Invalid::State))
    );
    close(&sim, &mut driver, id);
    assert!(matches!(
        driver.instance(id),
        Err(Error::Invalid(Invalid::Session))
    ));
}

#[test]
fn decoder_reorders_and_holds_references_across_display() {
    let (sim, mut driver) = active();
    let id = decoder(&sim, &mut driver, Codec::H264);
    let (ia, a) = pair(&sim, &mut driver, id, 0, 1);
    script(
        &sim,
        Decode {
            show: Show::Hold,
            planes: [vec![15; 8], vec![17; 4], vec![]],
            used: a.bit(),
            ..Decode::default()
        },
    );
    let one = cmd(&sim, &mut driver, id, decode(ia, a));
    assert_eq!(one.output, None);
    assert_eq!(one.input, Some(ia));
    release(&mut driver, id, one);
    assert_eq!(
        driver.instance(id).unwrap().queue(Port::Output).pending(),
        a.bit()
    );
    let (ib, b) = pair(&sim, &mut driver, id, 1, 2);
    script(
        &sim,
        Decode {
            show: Show::Previous,
            planes: [vec![20; 8], vec![], vec![]],
            used: a.bit() | b.bit(),
            ..Decode::default()
        },
    );
    let two = cmd(&sim, &mut driver, id, decode(ib, b));
    assert_eq!(two.output, Some(a));
    assert_eq!(read::<8>(&sim, &mut driver, id, a, 0), [15; 8]);
    let chroma = driver
        .instance(id)
        .unwrap()
        .layout()
        .unwrap()
        .surface
        .planes()[1]
        .offset;
    assert_eq!(read::<4>(&sim, &mut driver, id, a, chroma), [17; 4]);
    assert_eq!(
        driver
            .instance(id)
            .unwrap()
            .queue(Port::Output)
            .frame(a)
            .unwrap()
            .tag,
        Tag::new(1, 2000)
    );
    release(&mut driver, id, two);
    assert_eq!(
        driver.instance(id).unwrap().queue(Port::Output).retained(),
        a.bit()
    );
    let (ic, target) = pair(&sim, &mut driver, id, 2, 3);
    script(
        &sim,
        Decode {
            show: Show::Only,
            ..Decode::default()
        },
    );
    let three = cmd(&sim, &mut driver, id, decode(ic, target));
    assert_eq!(
        (three.input, three.output, three.released),
        (None, Some(b), a.bit())
    );
    assert_eq!(read::<8>(&sim, &mut driver, id, b, 0), [20; 8]);
    assert_eq!(
        driver
            .instance(id)
            .unwrap()
            .queue(Port::Input)
            .frame(ic)
            .unwrap()
            .ownership,
        Ownership::Staged
    );
    assert!(
        driver
            .instance(id)
            .unwrap()
            .queue(Port::Output)
            .frame(a)
            .is_err()
    );
    release(&mut driver, id, three);
    let four = cmd(&sim, &mut driver, id, decode(ic, target));
    assert_eq!(four.output, Some(target));
    release(&mut driver, id, four);
    let out = reserve(&mut driver, id, Port::Output, 3, 0);
    let done = cmd(
        &sim,
        &mut driver,
        id,
        Request::Drain {
            output: Some(out),
            offset: 0,
        },
    );
    assert_eq!(done.reason, Reason::SequenceEnd);
    assert_eq!(driver.instance(id).unwrap().phase(), Phase::Drained);
    cmd(&sim, &mut driver, id, Request::Flush);
    assert_eq!(driver.instance(id).unwrap().phase(), Phase::Streaming);
    close(&sim, &mut driver, id);
}

#[test]
fn vp9_show_existing_frame_renews_read_lease() {
    let (sim, mut driver) = active();
    let id = decoder(&sim, &mut driver, Codec::Vp9);
    let (input, t) = pair(&sim, &mut driver, id, 0, 5);
    script(
        &sim,
        Decode {
            planes: [vec![11; 16], vec![], vec![]],
            used: t.bit(),
            ..Decode::default()
        },
    );
    let first = cmd(&sim, &mut driver, id, decode(input, t));
    release(&mut driver, id, first);
    let (input, out) = pair(&sim, &mut driver, id, 1, 6);
    script(
        &sim,
        Decode {
            show: Show::Repeat(t.index() as u8),
            used: t.bit(),
            ..Decode::default()
        },
    );
    let repeated = cmd(&sim, &mut driver, id, decode(input, out));
    let renewed = repeated.output.unwrap();
    assert!(!repeated.shared);
    assert_ne!(renewed, t);
    assert_eq!(renewed.index(), t.index());
    assert_eq!(read::<16>(&sim, &mut driver, id, renewed, 0), [11; 16]);
    let input = source(&sim, &mut driver, id, 2, 7);
    script(
        &sim,
        Decode {
            show: Show::Repeat(t.index() as u8),
            ..Decode::default()
        },
    );
    let shared = cmd(&sim, &mut driver, id, decode(input, out));
    assert_eq!(shared.output, Some(renewed));
    assert!(shared.shared);
    assert_eq!(shared.released, t.bit());
    assert_eq!(
        driver.instance(id).unwrap().queue(Port::Output).retained(),
        0
    );
    close(&sim, &mut driver, id);
}

#[test]
fn decoder_sequence_and_interframe_resolution_changes() {
    let (sim, mut driver) = active();
    let id = decoder(&sim, &mut driver, Codec::Vp9);
    let (i, t) = pair(&sim, &mut driver, id, 0, 1);
    let mut next = sequence(Size::new(96, 48).unwrap());
    next.scratch = 4000;
    next.vectors = 0;
    script(
        &sim,
        Decode {
            show: Show::Resize(next),
            ..Decode::default()
        },
    );
    let changed = cmd(&sim, &mut driver, id, decode(i, t));
    assert_eq!(changed.bytes, 0);
    assert_eq!(driver.instance(id).unwrap().phase(), Phase::Resizing);
    assert_eq!(driver.instance(id).unwrap().sequence(), Some(next));
    driver.reconfigure(id).unwrap();
    assert_eq!(
        driver
            .instance(id)
            .unwrap()
            .layout()
            .unwrap()
            .surface
            .size(),
        next.coded
    );
    let frame = cmd(&sim, &mut driver, id, decode(i, t));
    assert_eq!(reg(&sim, r::D_NAL_START_OPTIONS) & 6, 6);
    assert_eq!(reg(&sim, r::D_SCRATCH_BUFFER_SIZE), 4096);
    release(&mut driver, id, frame);
    let (i, t) = pair(&sim, &mut driver, id, 1, 2);
    script(
        &sim,
        Decode {
            show: Show::Change,
            ..Decode::default()
        },
    );
    cmd(&sim, &mut driver, id, decode(i, t));
    assert_eq!(driver.instance(id).unwrap().phase(), Phase::Changing);
    assert_eq!(
        driver.submit(&sim, id, decode(i, t)),
        Err(Error::Invalid(Invalid::Operation))
    );
    cmd(
        &sim,
        &mut driver,
        id,
        Request::Drain {
            output: Some(t),
            offset: 0,
        },
    );
    assert_eq!(driver.instance(id).unwrap().phase(), Phase::Open);
    cmd(
        &sim,
        &mut driver,
        id,
        Request::Parse {
            input: i,
            data: Span::prefix(8),
        },
    );
    cmd(&sim, &mut driver, id, Request::Init(None));
    close(&sim, &mut driver, id);
}
