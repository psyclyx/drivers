//! Ring ownership, coalesced completions and malformed responses.
use super::*;

fn boot(batch: u8) -> (World, Driver) {
    let (sim, mut driver) = world(
        config(),
        ModelConfig {
            batch,
            ..ModelConfig::default()
        },
    );
    sim.run(driver.start(&sim, &image())).unwrap();
    (sim, driver)
}

#[test]
fn merged_batch_and_reversed_instances() {
    let (sim, mut driver) = boot(4);
    let first = decoder(&sim, &mut driver, Codec::H264);
    let second = encoder(&sim, &mut driver, h264());
    sim.run(driver.start_queue(&sim)).unwrap();
    assert_eq!(driver.state(), State::Queue);
    assert_eq!(
        driver.submit(&sim, first, Request::Flush),
        Err(Error::Invalid(Invalid::Busy))
    );
    assert_eq!(
        driver.enqueue(&sim, first, Request::Flush),
        Err(Error::Unsupported(Unsupported::Direct))
    );
    assert_eq!(
        sim.run(driver.wait_next(&sim)),
        Err(Error::Invalid(Invalid::Job))
    );
    fault(&sim, Fault::Reverse);
    let (src1, dst1) = pair(&sim, &mut driver, first, 0, 18);
    let (src2, dst2) = pair(&sim, &mut driver, second, 0, 19);
    let t1 = driver.enqueue(&sim, first, decode(src1, dst1)).unwrap();
    assert_eq!(
        driver.enqueue(&sim, first, decode(src1, dst1)),
        Err(Error::Invalid(Invalid::Video(video::Error::Ownership)))
    );
    let t2 = driver.enqueue(&sim, second, encode(src2, dst2)).unwrap();
    let (src3, dst3) = pair(&sim, &mut driver, first, 1, 20);
    let t3 = driver.enqueue(&sim, first, decode(src3, dst3)).unwrap();
    assert_eq!(driver.queued().collect::<Vec<_>>(), [t1, t2, t3]);
    assert_eq!(driver.counts().unwrap().outstanding(), 3);
    assert_eq!(driver.instance(first).unwrap().active(), 2);
    assert_eq!(
        sim.run(driver.wait(&sim, t2)),
        Err(Error::Invalid(Invalid::Job))
    );
    let irq = driver.irq_handle();
    assert_eq!(irq.take_irq().unwrap(), None);
    sim.advance(us(100));
    assert_eq!(reg(&sim, r::NAL_QUEUE_INPUT_EXE_COUNT), 3);
    assert_eq!(reg(&sim, r::NAL_QUEUE_OUTPUT_COUNT), 3);
    let event = irq.take_irq().unwrap().unwrap();
    assert_eq!(event.reason(), Reason::QueueDone);
    assert_eq!(event.status().0, 0);
    let done = driver.on_irq(&sim, Ok(Some(event))).unwrap().unwrap();
    assert_eq!(done.token, t2);
    assert_eq!(done.id, Some(second));
    assert_eq!(read::<4>(&sim, &mut driver, second, dst2, 0), [19, 0, 0, 0]);
    release(&mut driver, second, done);
    assert_eq!(irq.take_irq().unwrap(), None);
    assert_eq!(driver.counts().unwrap().outstanding(), 2);
    for (t, input, output) in [(t1, src1, dst1), (t3, src3, dst3)] {
        let done = driver.poll(&sim).unwrap().unwrap();
        assert_eq!(done.token, t);
        assert_eq!(
            (done.id, done.input, done.output),
            (Some(first), Some(input), Some(output))
        );
        release(&mut driver, first, done);
    }
    assert!(driver.poll(&sim).unwrap().is_none());
    assert_eq!(driver.instance(first).unwrap().active(), 0);
    assert_eq!(driver.instance(second).unwrap().active(), 0);
    assert_eq!(driver.counts().unwrap().outstanding(), 0);
    sim.run(driver.stop_queue(&sim)).unwrap();
    assert_eq!(driver.cancelled(), 0);
    close(&sim, &mut driver, first);
    close(&sim, &mut driver, second);
}

#[test]
fn stop_claims_residual_completions_then_withdraws_unexecuted() {
    let (sim, mut driver) = boot(2);
    let id = decoder(&sim, &mut driver, Codec::H264);
    sim.run(driver.start_queue(&sim)).unwrap();
    let (src1, dst1) = pair(&sim, &mut driver, id, 0, 60);
    let (src2, dst2) = pair(&sim, &mut driver, id, 1, 61);
    let (src3, dst3) = pair(&sim, &mut driver, id, 2, 62);
    let t1 = driver.enqueue(&sim, id, decode(src1, dst1)).unwrap();
    let t2 = driver.enqueue(&sim, id, decode(src2, dst2)).unwrap();
    let t3 = driver.enqueue(&sim, id, decode(src3, dst3)).unwrap();
    sim.advance(us(42));
    let stop = driver.request_stop_queue(&sim).unwrap();
    assert_eq!(driver.state(), State::QueueStopping);
    assert_eq!(
        driver.enqueue(&sim, id, decode(src1, dst1)),
        Err(Error::Invalid(Invalid::State))
    );
    assert_eq!(driver.pending(), Some(stop));
    sim.advance(us(60));
    assert_eq!(reg(&sim, r::RISC2HOST_CMD), Reason::QueueStopped as u32);
    for t in [t1, t2] {
        let entry = sim.run(driver.wait_next(&sim)).unwrap();
        assert_eq!(entry.token, t);
        assert_eq!(entry.reason, Reason::QueueDone);
        release(&mut driver, id, entry);
        assert_eq!(driver.state(), State::QueueStopping);
    }
    assert_eq!(driver.queued().collect::<Vec<_>>(), [t3]);
    let stopped = sim.run(driver.wait_next(&sim)).unwrap();
    assert_eq!(stopped.token, stop);
    assert_eq!(stopped.reason, Reason::QueueStopped);
    assert_eq!(driver.state(), State::Running);
    assert_eq!(driver.cancelled(), 1);
    assert_eq!(driver.counts().unwrap().posted, 0);
    assert_eq!(driver.counts().unwrap().retired, 0);
    assert_eq!(driver.instance(id).unwrap().active(), 0);
    assert_eq!(
        driver
            .instance(id)
            .unwrap()
            .queue(Port::Input)
            .frame(src3)
            .unwrap()
            .ownership,
        Ownership::Staged
    );
    let done = cmd(&sim, &mut driver, id, decode(src3, dst3));
    release(&mut driver, id, done);
    close(&sim, &mut driver, id);
}

#[test]
fn queue_wrap_and_backpressure() {
    let (sim, mut driver) = boot(8);
    let id = encoder(&sim, &mut driver, h264());
    let spare = decoder(&sim, &mut driver, Codec::Mpeg2);
    sim.run(driver.start_queue(&sim)).unwrap();
    let (x, y) = pair(&sim, &mut driver, spare, 0, 1);
    for k in 0..18u32 {
        let mut tokens = Vec::new();
        for i in 0..8 {
            let (src1, dst1) = pair(&sim, &mut driver, id, i, k * 8 + i);
            tokens.push(driver.enqueue(&sim, id, encode(src1, dst1)).unwrap());
        }
        assert_eq!(
            driver.enqueue(&sim, spare, decode(x, y)),
            Err(Error::Invalid(Invalid::Full))
        );
        assert_eq!(driver.instance(spare).unwrap().active(), 0);
        for (i, t) in tokens.into_iter().enumerate() {
            let done = sim.run(driver.wait_next(&sim)).unwrap();
            assert_eq!(done.token, t);
            let dst1 = done.output.unwrap();
            let v = read::<4>(&sim, &mut driver, id, dst1, 0);
            assert_eq!(u32::from_le_bytes(v), k * 8 + i as u32);
            release(&mut driver, id, done);
        }
        let counts = driver.counts().unwrap();
        assert_eq!(counts.posted, 8 * (k + 1));
        assert_eq!(counts.outstanding(), 0);
        assert_eq!(counts.offset(), ((k + 1) as usize % 16) * 4096);
    }
    let t = driver.enqueue(&sim, spare, decode(x, y)).unwrap();
    let done = sim.run(driver.wait_next(&sim)).unwrap();
    assert_eq!(done.token, t);
    release(&mut driver, spare, done);
    assert_eq!(
        sim.with_device(|m, _| m.transfers().last().unwrap().queued),
        Some(144)
    );
    sim.run(driver.stop_queue(&sim)).unwrap();
    close(&sim, &mut driver, id);
    close(&sim, &mut driver, spare);
}

#[test]
fn readiness_optional_and_direct_only_modes() {
    let mut cfg = config();
    cfg.features = cfg.features.without(Features::WAIT_QUEUE);
    let (sim, mut driver) = world(cfg, ModelConfig::default());
    sim.run(driver.start(&sim, &image())).unwrap();
    let id = decoder(&sim, &mut driver, Codec::Av1);
    let (src1, dst1) = pair(&sim, &mut driver, id, 0, 3);
    sim.run(driver.start_queue(&sim)).unwrap();
    assert_eq!(
        driver.enqueue(&sim, id, decode(src1, dst1)),
        Err(Error::Unsupported(Unsupported::Direct))
    );
    sim.run(driver.stop_queue(&sim)).unwrap();
    let done = cmd(&sim, &mut driver, id, decode(src1, dst1));
    release(&mut driver, id, done);
    close(&sim, &mut driver, id);
    let id = encoder(&sim, &mut driver, h264());
    let (src1, dst1) = pair(&sim, &mut driver, id, 0, 4);
    sim.run(driver.start_queue(&sim)).unwrap();
    let t = driver.enqueue(&sim, id, encode(src1, dst1)).unwrap();
    let done = sim.run(driver.wait_next(&sim)).unwrap();
    assert_eq!(done.token, t);
    release(&mut driver, id, done);
    sim.run(driver.stop_queue(&sim)).unwrap();
    close(&sim, &mut driver, id);
}

#[test]
fn invalid_entry_header_or_order_requires_reset() {
    for (src3, err) in [
        (Fault::Entry(nal::START_CODE, 0), DeviceFault::Ring(0)),
        (Fault::Entry(nal::INSTANCE_ID, 1), DeviceFault::Ring(0)),
        (Fault::Entry(nal::COMMAND_ID, 7), DeviceFault::Ring(7)),
        (
            Fault::Entry(nal::ERROR_CODE, 142),
            DeviceFault::Firmware(142),
        ),
        (Fault::Reverse, DeviceFault::Ring(1)),
        (
            Fault::Register(r::NAL_QUEUE_OUTPUT_COUNT, u32::MAX),
            DeviceFault::Ring(u32::MAX),
        ),
    ] {
        let (sim, mut driver) = boot(2);
        let id = encoder(&sim, &mut driver, h264());
        sim.run(driver.start_queue(&sim)).unwrap();
        fault(&sim, src3);
        for i in 0..2 {
            let (src1, dst1) = pair(&sim, &mut driver, id, i, i + 1);
            driver.enqueue(&sim, id, encode(src1, dst1)).unwrap();
        }
        assert_eq!(sim.run(driver.wait_next(&sim)), Err(Error::Device(err)));
        assert_eq!(driver.state(), State::Failed);
        assert_eq!(driver.instance(id).unwrap().queue(Port::Input).pending(), 3);
        sim.run(driver.recover(&sim)).unwrap();
        assert_eq!(driver.instance(id).unwrap().phase(), Phase::Attached);
        assert_eq!(driver.instance(id).unwrap().queue(Port::Input).pending(), 0);
        assert_eq!(
            driver.instance(id).unwrap().queue(Port::Output).pending(),
            0
        );
        assert!(driver.queued().next().is_none());
    }
}

#[test]
fn queue_error_is_scoped_to_the_reported_instance() {
    let (sim, mut driver) = boot(2);
    let id = decoder(&sim, &mut driver, Codec::Vp8);
    let other = encoder(&sim, &mut driver, h264());
    sim.run(driver.start_queue(&sim)).unwrap();
    fault(&sim, Fault::Error(42));
    let (src1, dst1) = pair(&sim, &mut driver, id, 0, 15);
    let (src2, dst2) = pair(&sim, &mut driver, other, 0, 16);
    driver.enqueue(&sim, id, decode(src1, dst1)).unwrap();
    driver.enqueue(&sim, other, encode(src2, dst2)).unwrap();
    let err = sim.run(driver.wait_next(&sim)).unwrap();
    assert_eq!(err.id, Some(id));
    assert_eq!(err.status.error(), 42);
    assert_eq!(driver.instance(id).unwrap().phase(), Phase::Failed);
    assert_eq!(
        driver
            .instance(id)
            .unwrap()
            .queue(Port::Input)
            .frame(src1)
            .unwrap()
            .ownership,
        Ownership::Staged
    );
    let ok = sim.run(driver.wait_next(&sim)).unwrap();
    assert_eq!(ok.id, Some(other));
    assert_eq!(ok.bytes, 4);
    release(&mut driver, other, ok);
    sim.run(driver.stop_queue(&sim)).unwrap();
    close(&sim, &mut driver, id);
    close(&sim, &mut driver, other);
}

#[test]
fn header_interlace_and_mbaff_require_direct_frames_before_the_first_submission() {
    let (s, mut c) = active();
    for (codec, interlaced, h264, blocked) in [
        (Codec::Mpeg2, true, 0, true),
        (Codec::H264, false, 1 << 9, true),
        (Codec::H264Mvc, false, 1 << 9, true),
        (Codec::H264, false, 1 << 8, false),
        (Codec::Hevc, false, 1 << 9, false),
    ] {
        s.with_device(|m, _| {
            m.header_status(
                Header::default(),
                exynos_mfc_model::HeaderStatus {
                    interlaced,
                    h264,
                    ..Default::default()
                },
            );
        });
        let id = decoder(&s, &mut c, codec);
        assert_eq!(c.instance(id).unwrap().queue_eligible(), !blocked);
        let (i, t) = pair(&s, &mut c, id, 0, 2);
        s.run(c.start_queue(&s)).unwrap();
        let submitted = c.enqueue(&s, id, decode(i, t));
        if blocked {
            assert_eq!(submitted, Err(Unsupported::Direct.into()));
            assert_eq!(c.instance(id).unwrap().queue(Port::Input).pending(), 0);
            assert_eq!(c.instance(id).unwrap().queue(Port::Output).pending(), 0);
            s.run(c.stop_queue(&s)).unwrap();
            let done = cmd(&s, &mut c, id, decode(i, t));
            release(&mut c, id, done);
        } else {
            let done = s.run(c.wait_next(&s)).unwrap();
            assert_eq!(done.token, submitted.unwrap());
            release(&mut c, id, done);
            s.run(c.stop_queue(&s)).unwrap();
        }
        close(&s, &mut c, id);
    }
    s.run(c.stop(&s)).unwrap();
}

#[test]
fn direct_only_sequence_transitions_keep_slots_staged() {
    let (sim, mut core) = active();
    for (codec, flags, consumed) in [
        (Codec::Bpg, 0, None),
        (Codec::Hevc, 8, None),
        (Codec::H264, 0, Some(8)),
    ] {
        let id = decoder(&sim, &mut core, codec);
        if codec != Codec::Bpg {
            assert!(core.instance(id).unwrap().queue_eligible());
            let (input, output) = pair(&sim, &mut core, id, 0, 20);
            script(
                &sim,
                Decode {
                    flags,
                    consumed,
                    ..Decode::default()
                },
            );
            let done = cmd(&sim, &mut core, id, decode(input, output));
            release(&mut core, id, done);
        }
        assert!(!core.instance(id).unwrap().queue_eligible());
        let (input, output) = pair(&sim, &mut core, id, 1, 22);
        sim.run(core.start_queue(&sim)).unwrap();
        assert_eq!(
            core.enqueue(&sim, id, decode(input, output)),
            Err(Unsupported::Direct.into())
        );
        assert_eq!(core.instance(id).unwrap().queue(Port::Input).pending(), 0);
        assert_eq!(core.instance(id).unwrap().queue(Port::Output).pending(), 0);
        sim.run(core.stop_queue(&sim)).unwrap();
        let done = cmd(&sim, &mut core, id, decode(input, output));
        release(&mut core, id, done);
        close(&sim, &mut core, id);
    }
    for mode in 0..5 {
        let mut enc = h264();
        match mode {
            0 => enc.slices = Slices::Fixed(1024),
            1 => enc.weighted_pass = true,
            2 => enc.adaptive_gop = true,
            3 => enc.qp_pass = true,
            _ => {
                enc.target.control = Control::LimitIntra(20);
                enc.target.bitrate = 65536;
            }
        }
        let id = encoder(&sim, &mut core, enc);
        assert!(!core.instance(id).unwrap().queue_eligible());
        let (a, b) = pair(&sim, &mut core, id, 0, 44);
        let frame = cmd(&sim, &mut core, id, encode(a, b));
        release(&mut core, id, frame);
        assert_eq!(core.instance(id).unwrap().queue_eligible(), mode == 3);
        close(&sim, &mut core, id);
    }
    sim.run(core.stop(&sim)).unwrap();
}
