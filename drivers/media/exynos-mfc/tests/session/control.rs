//! Failure boundaries, split IRQ handoff and cancellation.
use super::*;

fn timeout<T: core::fmt::Debug>(value: exynos_mfc::Result<T>, expected: Wait) {
    let e = value.unwrap_err();
    assert!(
        matches!(e,Error::Timeout{waiting_for,..}if waiting_for==expected),
        "{e:?}"
    );
}

#[test]
fn load_faults_and_recover_retained_image() {
    for (injection, expected) in [
        (Fault::Reason(3), DeviceFault::Reply(3)),
        (Fault::Reason(77), DeviceFault::Reply(77)),
        (Fault::ResetStuck, DeviceFault::Reset(1)),
        (Fault::Error(45), DeviceFault::Firmware(45)),
    ] {
        let (sim, mut driver) = world(config(), ModelConfig::default());
        assert_eq!(
            sim.run(driver.recover(&sim)),
            Err(Error::Invalid(Invalid::Image))
        );
        fault(&sim, injection);
        assert_eq!(
            sim.run(driver.start(&sim, &image())),
            Err(Error::Device(expected))
        );
        assert_eq!(driver.last_error(), Some(Error::Device(expected)));
        assert_eq!(driver.state(), State::Failed);
        assert_eq!(
            sim.run(driver.start(&sim, &image())),
            Err(Error::Invalid(Invalid::State))
        );
        fault(&sim, Fault::Clear);
        let fw = sim.run(driver.recover(&sim)).unwrap();
        assert_eq!(driver.last_error(), None);
        assert_eq!(driver.firmware(), Some(fw));
        assert_eq!(driver.state(), State::Running);
        sim.with_device(|m, _| {
            assert_eq!(m.image(), Some(0x7171_7171));
            assert_eq!(m.resets(), 2);
        });
        sim.run(driver.stop(&sim)).unwrap();
    }
    let mut model = ModelConfig::default();
    model.firmware.ip = 123;
    let (sim, mut driver) = world(config(), model);
    assert_eq!(
        sim.run(driver.start(&sim, &image())),
        Err(Error::Unsupported(Unsupported::Version(123)))
    );
    assert_eq!(driver.state(), State::Failed);
    assert!(driver.firmware().is_none());
}

#[test]
fn command_and_reset_deadlines() {
    let (sim, mut driver) = world(config(), ModelConfig::default());
    fault(&sim, Fault::Stall);
    timeout(
        sim.run_within(ms(5), driver.start(&sim, &image())).unwrap(),
        Wait::Boot,
    );
    fault(&sim, Fault::Clear);
    sim.run(driver.recover(&sim)).unwrap();
    let id = decoder(&sim, &mut driver, Codec::H263);
    let (a, b) = pair(&sim, &mut driver, id, 0, 1);
    fault(&sim, Fault::NotReady);
    assert_eq!(
        driver.submit(&sim, id, decode(a, b)),
        Err(Error::Invalid(Invalid::NotReady))
    );
    timeout(sim.run(driver.execute(&sim, id, decode(a, b))), Wait::Ready);
    assert_eq!(driver.state(), State::Failed);
    assert_eq!(driver.instance(id).unwrap().queue(Port::Input).pending(), 0);
    fault(&sim, Fault::Clear);
    sim.run(driver.recover(&sim)).unwrap();
    cmd(&sim, &mut driver, id, Request::Open);
    let t = source(&sim, &mut driver, id, 0, 3);
    fault(&sim, Fault::Stall);
    timeout(
        sim.run(driver.execute(
            &sim,
            id,
            Request::Parse {
                input: t,
                data: Span::prefix(5),
            },
        )),
        Wait::Command,
    );
    assert!(driver.pending().is_some());
    assert_eq!(
        driver.instance(id).unwrap().queue(Port::Input).pending(),
        t.bit()
    );
    for (injection, waiting) in [
        (Fault::BusStuck, Wait::BusReset),
        (Fault::Pending, Wait::BusIdle),
    ] {
        fault(&sim, Fault::Clear);
        fault(&sim, injection);
        timeout(sim.run_within(ms(4), driver.stop(&sim)).unwrap(), waiting);
        assert_eq!(driver.state(), State::Failed);
        assert_eq!(
            driver.instance(id).unwrap().queue(Port::Input).pending(),
            t.bit()
        );
    }
    fault(&sim, Fault::Clear);
    sim.run(driver.recover(&sim)).unwrap();
    assert!(driver.pending().is_none());
    assert_eq!(driver.instance(id).unwrap().phase(), Phase::Attached);
    assert_eq!(
        driver.instance(id).unwrap().queue(Port::Input).frame(t),
        Err(video::Error::Stale)
    );
}

#[test]
fn queue_timeouts_preserve_ownership() {
    let (sim, mut driver) = active();
    fault(&sim, Fault::QueueNotReady);
    timeout(sim.run(driver.start_queue(&sim)), Wait::QueueReady);
    fault(&sim, Fault::Clear);
    sim.run(driver.recover(&sim)).unwrap();
    let id = encoder(&sim, &mut driver, h264());
    let (a, b) = pair(&sim, &mut driver, id, 0, 9);
    sim.run(driver.start_queue(&sim)).unwrap();
    fault(&sim, Fault::Stall);
    let job = driver.enqueue(&sim, id, encode(a, b)).unwrap();
    timeout(sim.run(driver.wait_next(&sim)), Wait::Queue);
    assert_eq!(driver.queued().collect::<Vec<_>>(), [job]);
    assert_eq!(
        driver.instance(id).unwrap().queue(Port::Output).pending(),
        b.bit()
    );
    sim.run(driver.stop(&sim)).unwrap();
    assert_eq!(
        driver.instance(id).unwrap().queue(Port::Output).occupied(),
        0
    );
    assert!(driver.queued().next().is_none());
}

#[test]
fn cancelled_futures_leave_recoverable_state() {
    let (sim, mut driver) = world(config(), ModelConfig::default());
    assert!(
        sim.run_within(us(10), driver.start(&sim, &image()))
            .is_none()
    );
    assert_eq!(driver.state(), State::Booting);
    sim.run(driver.recover(&sim)).unwrap();
    let id = decoder(&sim, &mut driver, Codec::Hevc);
    let (a, b) = pair(&sim, &mut driver, id, 0, 23);
    assert!(
        sim.run_within(us(5), driver.execute(&sim, id, decode(a, b)))
            .is_none()
    );
    let token = driver.pending().unwrap();
    assert_eq!(driver.instance(id).unwrap().active(), 1);
    assert_eq!(
        driver.submit(&sim, id, Request::Close),
        Err(Error::Invalid(Invalid::Busy))
    );
    assert_eq!(
        sim.run(driver.suspend(&sim)),
        Err(Error::Invalid(Invalid::Busy))
    );
    let done = sim.run(driver.wait(&sim, token)).unwrap();
    assert_eq!((done.input, done.output), (Some(a), Some(b)));
    release(&mut driver, id, done);
    assert!(sim.run_within(us(5), driver.suspend(&sim)).is_none());
    let pending = driver.pending().unwrap();
    assert_eq!(
        sim.run(driver.wait(&sim, pending)).unwrap().command,
        Command::Sleep
    );
    assert_eq!(driver.state(), State::Sleeping);
    assert!(sim.run_within(us(5), driver.resume(&sim)).is_none());
    sim.run(driver.recover(&sim)).unwrap();
    assert_eq!(driver.instance(id).unwrap().phase(), Phase::Attached);
    assert!(sim.run_within(us(5), driver.start_queue(&sim)).is_none());
    assert_eq!(driver.state(), State::Queue);
    assert!(sim.run_within(us(50), driver.stop_queue(&sim)).is_none());
    assert_eq!(driver.state(), State::QueueStopping);
    assert_eq!(
        sim.run(driver.wait_next(&sim)).unwrap().command,
        Command::StopQueue
    );
    assert_eq!(driver.state(), State::Running);
}

#[test]
fn stale_irq_sample_cannot_mask_new_error() {
    let (sim, mut driver) = active();
    let id = encoder(&sim, &mut driver, h264());
    let (a, b) = pair(&sim, &mut driver, id, 0, 88);
    let irq = driver.irq_handle();
    let t = driver.submit(&sim, id, encode(a, b)).unwrap();
    assert_eq!(irq.take_irq().unwrap(), None);
    assert_eq!(driver.poll(&sim).unwrap(), None);
    sim.advance(us(60));
    let event = irq.take_irq().unwrap().unwrap();
    let stale = irq.take_irq().unwrap();
    let duplicate = irq.take_irq().unwrap();
    assert_eq!(event.reason(), Reason::Frame);
    assert_eq!(event.status().error(), 0);
    let done = driver.on_irq(&sim, Ok(Some(event))).unwrap().unwrap();
    assert_eq!(driver.on_irq(&sim, Ok(duplicate)), Ok(None));
    assert_eq!(driver.last_completion(), Some(done));
    assert_eq!(sim.run(driver.wait(&sim, t)), Ok(done));
    release(&mut driver, id, done);
    let (a, b) = pair(&sim, &mut driver, id, 1, 89);
    fault(&sim, Fault::Register(r::ERROR_CODE, 145));
    let next = driver.submit(&sim, id, encode(a, b)).unwrap();
    assert!(next.number() > t.number());
    assert_eq!(
        sim.run(driver.wait(&sim, t)),
        Err(Error::Invalid(Invalid::Job))
    );
    sim.advance(us(60));
    assert_eq!(
        driver.on_irq(&sim, Ok(stale)),
        Err(Error::Device(DeviceFault::Firmware(145)))
    );
    assert_eq!(driver.state(), State::Failed);
    assert_eq!(
        driver.instance(id).unwrap().queue(Port::Input).pending(),
        a.bit()
    );
    sim.run(driver.stop(&sim)).unwrap();
}

#[test]
fn firmware_allocation_retry_and_warning() {
    let (sim, mut driver) = active();
    let id = driver
        .register(setup(
            &sim,
            Setup::decoder(Codec::Mpeg2, format(Pixel::Nv12)),
            65536,
        ))
        .unwrap();
    for (request, phase, error) in [
        (Request::Open, Phase::Attached, 16),
        (Request::Close, Phase::Failed, 24),
    ] {
        fault(&sim, Fault::Error(error));
        let done = sim.run(driver.execute(&sim, id, request)).unwrap();
        assert_eq!(done.reason, Reason::Error);
        assert_eq!(done.status.error(), error as u16);
        assert_eq!(driver.instance(id).unwrap().phase(), phase);
        if phase == Phase::Attached {
            cmd(&sim, &mut driver, id, Request::Open);
        }
    }
    cmd(&sim, &mut driver, id, Request::Close);
    cmd(&sim, &mut driver, id, Request::Open);
    let t = source(&sim, &mut driver, id, 0, 48);
    let request = Request::Parse {
        input: t,
        data: Span::prefix(8),
    };
    fault(&sim, Fault::Error(4));
    let done = sim.run(driver.execute(&sim, id, request)).unwrap();
    assert_eq!(done.status.error(), 4);
    assert_eq!(driver.instance(id).unwrap().phase(), Phase::Open);
    let done = cmd(&sim, &mut driver, id, request);
    release(&mut driver, id, done);
    fault(&sim, Fault::Error(57));
    let done = sim
        .run(driver.execute(&sim, id, Request::Init(None)))
        .unwrap();
    assert!(done.status.insufficient());
    assert_eq!(driver.instance(id).unwrap().phase(), Phase::Parsed);
    cmd(&sim, &mut driver, id, Request::Init(None));
    let (a, b) = pair(&sim, &mut driver, id, 0, 49);
    fault(&sim, Fault::Register(r::ERROR_CODE, 200 << 16));
    let done = cmd(&sim, &mut driver, id, decode(a, b));
    assert_eq!(done.status.warning(), 200);
    assert_eq!(driver.instance(id).unwrap().phase(), Phase::Streaming);
    release(&mut driver, id, done);
    close(&sim, &mut driver, id);
}

#[test]
fn bad_frame_reports_hold_slots_until_core_recovery() {
    let (sim, mut driver) = active();
    for (f, err) in [
        (
            Fault::Register(r::D_USED_DPB_FLAG_LOWER, 1 << 3),
            DeviceFault::References,
        ),
        (
            Fault::Register(r::D_DECODED_NAL_SIZE, 13),
            DeviceFault::Length(13),
        ),
        (
            Fault::Register(r::D_DISPLAY_FIRST_PLANE_ADDR, 0x1010),
            DeviceFault::Address(0x1010),
        ),
        (
            Fault::Register(r::D_DECODED_FIRST_PLANE_ADDR, 0x1014),
            DeviceFault::Address(0x1014),
        ),
        (Fault::Reason(Reason::Header as u32), DeviceFault::Reply(3)),
        (Fault::Error(140), DeviceFault::Firmware(140)),
    ] {
        let id = decoder(&sim, &mut driver, Codec::H264);
        let (a, b) = pair(&sim, &mut driver, id, 0, 7);
        fault(&sim, f);
        assert_eq!(
            sim.run(driver.execute(&sim, id, decode(a, b))),
            Err(Error::Device(err))
        );
        assert_eq!(driver.state(), State::Failed);
        assert_eq!(
            driver.instance(id).unwrap().queue(Port::Input).pending(),
            a.bit()
        );
        assert_eq!(
            driver.instance(id).unwrap().queue(Port::Output).pending(),
            b.bit()
        );
        sim.run(driver.recover(&sim)).unwrap();
        driver.detach(id).unwrap();
    }
    for (f, err) in [
        (
            Fault::Register(r::E_STREAM_SIZE, 16384),
            DeviceFault::Length(16384),
        ),
        (
            Fault::Register(r::E_ENCODED_SOURCE_FIRST_ADDR, 0),
            DeviceFault::Address(0),
        ),
        (
            Fault::Register(r::E_STREAM_BUFFER_ADDR, 0x400),
            DeviceFault::Address(0x400),
        ),
    ] {
        let id = encoder(&sim, &mut driver, h264());
        let (a, b) = pair(&sim, &mut driver, id, 0, 56);
        fault(&sim, f);
        assert_eq!(
            sim.run(driver.execute(&sim, id, encode(a, b))),
            Err(Error::Device(err))
        );
        assert_eq!(
            driver.instance(id).unwrap().queue(Port::Output).pending(),
            b.bit()
        );
        sim.run(driver.recover(&sim)).unwrap();
        driver.detach(id).unwrap();
    }
}

#[test]
fn abort_reclaims_partial_frame() {
    let (sim, mut driver) = active();
    let id = encoder(&sim, &mut driver, h264());
    for reason in [Reason::BufferFull, Reason::Slice] {
        let (a, b) = pair(&sim, &mut driver, id, 0, 77);
        fault(&sim, Fault::Reason(reason as u32));
        let partial = cmd(&sim, &mut driver, id, encode(a, b));
        assert_eq!(
            (partial.reason, partial.input, partial.output),
            (reason, None, None)
        );
        assert_eq!(driver.instance(id).unwrap().phase(), Phase::Partial);
        assert_eq!(
            driver.submit(&sim, id, Request::Close),
            Err(Error::Invalid(Invalid::Operation))
        );
        cmd(&sim, &mut driver, id, Request::Abort);
        let done = cmd(&sim, &mut driver, id, encode(a, b));
        release(&mut driver, id, done);
    }
    close(&sim, &mut driver, id);
}

#[test]
fn invalid_instance_and_sequence_ids() {
    let (sim, mut driver) = active();
    let i = setup(&sim, Setup::Encode(h264()), 65536);
    let first = open(&sim, &mut driver, i);
    assert!(matches!(
        driver.detach(first),
        Err(Error::Invalid(Invalid::Busy))
    ));
    let second = driver
        .register(setup(&sim, Setup::Encode(h264()), 65536))
        .unwrap();
    assert_eq!(
        driver.register(setup(&sim, Setup::Encode(h264()), 65536)),
        Err(Error::Invalid(Invalid::Capacity))
    );
    fault(&sim, Fault::Register(r::RET_INSTANCE_ID, 0));
    assert_eq!(
        sim.run(driver.execute(&sim, second, Request::Open)),
        Err(Error::Device(DeviceFault::Instance(0)))
    );
    sim.run(driver.recover(&sim)).unwrap();
    let context = driver.detach(first).unwrap();
    let next = driver.register(context).unwrap();
    assert_eq!(next.slot(), first.slot());
    assert_ne!(next.generation(), first.generation());
    assert_eq!(
        driver.submit(&sim, first, Request::Open),
        Err(Error::Invalid(Invalid::Session))
    );
    driver.detach(next).unwrap();
    let id = open(
        &sim,
        &mut driver,
        setup(
            &sim,
            Setup::decoder(Codec::H263, format(Pixel::Nv12)),
            65536,
        ),
    );
    fault(&sim, Fault::Register(r::D_MIN_NUM_DPB, 65));
    let t = source(&sim, &mut driver, id, 0, 1);
    assert_eq!(
        sim.run(driver.execute(
            &sim,
            id,
            Request::Parse {
                input: t,
                data: Span::prefix(4)
            }
        )),
        Err(Error::Device(DeviceFault::Sequence))
    );
    sim.run(driver.stop(&sim)).unwrap();
}

#[test]
fn vanished_core_and_missing_ring() {
    let sim = Sim::new(MfcModel::new(ModelConfig::default()), DMA_BASE);
    let buffers = Buffers::direct(
        dma(&sim, wire::FIRMWARE_BYTES as usize),
        dma(&sim, wire::SYSTEM_BYTES as usize),
    );
    let mut driver = Driver::new(sim.mmio(), buffers, config()).unwrap();
    sim.run(driver.start(&sim, &image())).unwrap();
    assert_eq!(
        sim.run(driver.start_queue(&sim)),
        Err(Error::Invalid(Invalid::Ring))
    );
    assert!(driver.counts().is_none());
    let id = decoder(&sim, &mut driver, Codec::Mpeg4);
    sim.with_device(|m, _| m.vanish());
    assert_eq!(driver.submit(&sim, id, Request::Close), Err(Error::Gone));
    assert_eq!(sim.run(driver.stop(&sim)), Err(Error::Gone));
    assert_eq!(sim.run(driver.recover(&sim)), Err(Error::Gone));
    assert_eq!(driver.state(), State::Gone);
}
