//! Client setup, IRQ fan-out, frame leases and error recovery.
mod common;
use common::{arena, cfg, fast, produce, raw, world};
use csi2::{Bayer, Raw};
use hw::{BusAddr, DmaBuffer, Mmio, dma::HostDma, time::us};
use qcom_tfe::{Camif, Config, Format, Layout, Path, Paths, Pattern, Port, Stream};
use qcom_tfe::{
    Controller, Error, Fault, Invalid, Mode, Outputs, Pdaf, Sampling, State, Sync, Unsupported,
    Wait, regs,
};
use qcom_tfe_model::Fault as Injection;
use qcom_tfe_model::{ModelConfig, Payload, TfeModel};
use sim::DMA_BASE;
use sim::Sim;
fn inject(s: &Sim<TfeModel>, fault: Injection) {
    s.with_device(|m, _| m.inject(fault));
}

#[test]
fn parallel_inputs_grouped_statistics_and_padded_lines() {
    let s = world();
    let layout = cfg().layout().unwrap();
    assert_eq!(layout.slot_bytes, Layout::GRAIN);
    assert_eq!(layout.bytes, 4 * Layout::GRAIN);
    assert_eq!(layout.groups, 0x25);
    assert_eq!(layout.rup, 3);
    assert_eq!(layout.paths, Paths::CAMIF | Paths::RDI0);
    let mut c = Controller::new(s.mmio(), arena(&s, &cfg()), cfg()).unwrap();
    assert_eq!(s.records().len(), 0);
    s.run(c.start(&s)).unwrap();
    let irq = c.irq_handle();
    assert_eq!(c.state(), State::Running);
    assert_eq!(c.version(), Some(0x5003_0000));
    s.with_device(|m, _| {
        assert_eq!(m.word(regs::CORE_CFG_0), 0x104);
        assert_eq!(m.word(regs::CORE_CFG_1) & 1, 0);
        assert_eq!(m.word(regs::INPUT_MODULE_CFG), 0x0200_0101);
        assert_eq!(m.word(regs::EPOCH_IRQ_CFG), 0x0001_0014);
        assert_eq!(m.word(regs::TOP_IRQ_MASK.at(1, 4)), 0x37);
        assert_eq!(m.word(regs::BUS_IRQ_MASK), 0xd000_2503);
        assert_eq!(m.word(regs::DIAG_CONFIG), 3);
        assert_eq!(m.word(Port::Full.reg(regs::WM_PACKER_CFG)), 12);
        assert_eq!(m.word(Port::Rdi0.reg(regs::WM_IMAGE_CFG_0)), 0x0002_0002);
    });
    let f = c.submit(&s, layout.paths).unwrap();
    assert_eq!(c.held(), 1);
    assert_eq!(
        c.read(&s, f, Port::Full, 0, &mut [0]),
        Err(Invalid::Busy.into())
    );
    assert_eq!(c.release(f), Err(Invalid::Busy.into()));
    assert_eq!(c.poll(&s).unwrap().updates, 3);
    produce(&s);
    assert!(s.irq_asserted());
    let snap = irq.take_irq().unwrap();
    assert!(!s.irq_asserted());
    assert_eq!(snap.groups(), 5);
    assert_eq!(snap.consumed(Port::Tintless), Some(DMA_BASE.0 as u32));
    let e = c.on_irq(&s, snap).unwrap();
    assert_eq!(e.ready, 0);
    assert_eq!(e.sof, Paths::CAMIF);
    assert_eq!(e.eof, Paths::CAMIF);
    assert_eq!(e.epoch[0], Paths::CAMIF);
    assert_eq!(c.pending(f), Ok(Outputs::RDI0));
    assert!(c.view(&s, f, Port::Rdi0).is_err());
    let plane = c.plane(&s, f, Port::Full).unwrap();
    let loan = c.view(&s, f, Port::Full).unwrap();
    assert_eq!(
        (loan.bus_addr(), loan.len()),
        (plane.addr, plane.len as usize)
    );
    let mut pixels = [0; 32];
    c.read(&s, f, Port::Full, 0, &mut pixels).unwrap();
    assert_eq!(&pixels[..10], &[3, 3, 3, 3, 255, 3, 3, 3, 3, 255]);
    assert_eq!(&pixels[10..16], &[0; 6]);
    assert_eq!(&pixels[16..26], &pixels[..10]);
    let mut stats = [0; 16];
    c.read(&s, f, Port::Tintless, 0, &mut stats).unwrap();
    assert_eq!(stats, [7; 16]);
    raw(&s, 43);
    let e = c.poll(&s).unwrap();
    assert_eq!(e.ready, 1 << f.tag());
    assert_eq!(e.outputs, Outputs::RDI0);
    assert_eq!(c.plane(&s, f, Port::Rdi0).unwrap().len, 32);
    assert_eq!(
        c.read(&s, f, Port::Rdi0, 32, &mut [0]),
        Err(Invalid::Buffer.into())
    );
    assert_eq!(c.plane(&s, f, Port::Rdi1), Err(Invalid::Port.into()));
    let metrics = c.metrics().unwrap();
    assert_eq!(&metrics.counts[..2], &[16, 2]);
    c.release(f).unwrap();
    assert_eq!(c.completed(f), Err(Invalid::Frame.into()));
    s.run(c.stop(&s)).unwrap();
    assert_eq!(c.into_buffers().len(), layout.bytes);
}

#[test]
fn independent_queues_and_retained_cpu_buffers() {
    let s = world();
    let mut c = Controller::new(s.mmio(), arena(&s, &cfg()), cfg()).unwrap();
    s.run(c.start(&s)).unwrap();
    let first = c.submit(&s, Paths::RDI0).unwrap();
    let second = c.submit(&s, Paths::RDI0).unwrap();
    assert_eq!(c.outstanding(Port::Rdi0), 2);
    assert_eq!(c.submit(&s, Paths::RDI0), Err(Invalid::Full.into()));
    let pixel = c.submit(&s, Paths::CAMIF).unwrap();
    raw(&s, 1);
    raw(&s, 2);
    let done = c.poll(&s).unwrap();
    assert_eq!(done.ready, 3);
    assert!(c.completed(first).unwrap() && c.completed(second).unwrap());
    assert!(!c.completed(pixel).unwrap());
    let third = c.submit(&s, Paths::RDI0).unwrap();
    assert_eq!(c.submit(&s, Paths::CAMIF), Err(Invalid::Full.into()));
    c.release(second).unwrap();
    let replacement = c.submit(&s, Paths::CAMIF).unwrap();
    assert_eq!(second.tag(), replacement.tag());
    assert!(second.sequence() < replacement.sequence());
    assert_eq!(c.completed(second), Err(Invalid::Frame.into()));
    raw(&s, 3);
    produce(&s);
    produce(&s);
    s.run(c.wait(&s, third)).unwrap();
    assert!(c.idle());
    let mut value = [0];
    c.read(&s, first, Port::Rdi0, 0, &mut value).unwrap();
    assert_eq!(value, [1]);
    for f in [first, pixel, third, replacement] {
        c.release(f).unwrap();
    }
    assert_eq!(c.held(), 0);
    s.run(c.stop(&s)).unwrap();
}

#[test]
fn sampled_frames_skip_and_coalesce() {
    let s = world();
    let mut out = Stream::new(Port::Rdi0, Format::Bytes, 10, 2, 16);
    out.sampling = Sampling {
        period: 3,
        frames: 5,
        interrupts: 4,
    };
    out.mode = Mode::Frame;
    let cfg = Config::new(2).output(out).unwrap();
    let mut c = Controller::new(s.mmio(), arena(&s, &cfg), cfg).unwrap();
    s.run(c.start(&s)).unwrap();
    let a = c.submit(&s, Paths::RDI0).unwrap();
    let b = c.submit(&s, Paths::RDI0).unwrap();
    assert_eq!(s.mmio().read(Port::Rdi0.reg(regs::WM_IMAGE_CFG_2)), 0xffff);
    assert_eq!(s.mmio().read(Port::Rdi0.reg(regs::WM_CFG)), 0x0001_0001);
    raw(&s, 3);
    assert_eq!(c.poll(&s).unwrap().ready, 0);
    raw(&s, 4);
    assert_eq!(s.with_device(|m, _| m.queued(7)), 1);
    raw(&s, 5);
    assert_eq!(c.poll(&s).unwrap().ready, 3);
    for (f, expected) in [(a, 3), (b, 5)] {
        let mut data = [0; 20];
        c.read(&s, f, Port::Rdi0, 0, &mut data).unwrap();
        assert_eq!(data, [expected; 20]);
        c.release(f).unwrap();
    }
    s.run(c.stop(&s)).unwrap();
}

#[test]
fn dual_pixel_irq_uses_local_consumed_address() {
    fn dual(sync: Sync) -> Config {
        let mut stream = Stream::new(Port::RawDump, Format::Plain16(Raw::Bits12), 4, 1, 16);
        if sync.slave() {
            stream.stripe = 4;
        }
        let mut cfg = Config::new(2).output(stream).unwrap();
        cfg.camif = Some(Camif {
            sync,
            ..Camif::new(Pattern::Bayer(Bayer::Rggb), 1, 0)
        });
        cfg
    }
    let a = world();
    let b = Sim::new(TfeModel::new(ModelConfig::default()), BusAddr(0x2000_0000));
    let m = dual(Sync::Master(1));
    let s = dual(Sync::Slave(0));
    let mut master = Controller::new(a.mmio(), arena(&a, &m), m).unwrap();
    let mut slave = Controller::new(b.mmio(), arena(&b, &s), s).unwrap();
    a.run(master.start(&a)).unwrap();
    b.run(slave.start(&b)).unwrap();
    assert_eq!(a.mmio().read(regs::BUS_COMP_CFG_0), 2 << 16);
    assert_eq!(b.mmio().read(regs::BUS_COMP_CFG_0), 2 << 16 | 2);
    let left = master.submit(&a, Paths::CAMIF).unwrap();
    let right = slave.submit(&b, Paths::CAMIF).unwrap();
    assert_eq!(b.run(slave.wait(&b, right)), Err(Unsupported::Sync.into()));
    b.with_device(|m, cx| m.pixels(cx, &[4, 5, 6, 7], &[]));
    a.with_device(|m, cx| m.pixels(cx, &[0, 1, 2, 3], &[]));
    assert!(!b.irq_asserted());
    let irq = master.irq_handle().take_irq().unwrap();
    slave.on_master_irq(&b, &irq).unwrap();
    master.on_irq(&a, irq).unwrap();
    let mut bytes = [0; 16];
    slave.read(&b, right, Port::RawDump, 0, &mut bytes).unwrap();
    assert_eq!(&bytes[8..], &[64, 0, 80, 0, 96, 0, 112, 0]);
    master.release(left).unwrap();
    slave.release(right).unwrap();
    b.run(slave.stop(&b)).unwrap();
    a.run(master.stop(&a)).unwrap();
}

#[test]
fn pdaf_owns_last_writer_and_uses_camera_pixels() {
    let s = world();
    let mut config = Config::new(2)
        .output(Stream::new(Port::Pdaf, Format::Plain8, 4, 1, 8))
        .unwrap();
    config.camif = Some(Camif {
        pdaf: Some(Pdaf {
            crop: [0x0003_0000, 0],
            skip: [1, 1],
            period: 0,
        }),
        ..Camif::new(Pattern::Bayer(Bayer::Gbrg), 1, 0)
    });
    assert!(matches!(
        config.output(Stream::new(Port::Rdi2, Format::Bytes, 4, 1, 8)),
        Err(Error::Invalid(Invalid::Port))
    ));
    let mut c = Controller::new(s.mmio(), arena(&s, &config), config).unwrap();
    s.run(c.start(&s)).unwrap();
    assert_eq!(s.mmio().read(regs::CORE_CFG_0) & 4, 0);
    assert_eq!(s.mmio().read(regs::PDAF_RAW_CROP_WIDTH_CFG), 0x0003_0000);
    let frame = c.submit(&s, Paths::CAMIF).unwrap();
    s.with_device(|m, cx| {
        m.capture(
            cx,
            Path::Camif,
            &[Payload {
                port: Port::Pdaf,
                rows: 1,
                bytes: &[1, 2, 3, 4],
            }],
        )
    });
    let e = c.poll(&s).unwrap();
    assert_eq!(e.outputs, Outputs::PDAF);
    assert_eq!(e.updates, 9);
    let mut bytes = [0; 4];
    c.read(&s, frame, Port::Pdaf, 0, &mut bytes).unwrap();
    assert_eq!(bytes, [1, 2, 3, 4]);
    c.release(frame).unwrap();
    s.run(c.stop(&s)).unwrap();
}

#[test]
fn bus_errors_quarantine_all_planes_until_reset() {
    let s = world();
    let mut c = Controller::new(s.mmio(), arena(&s, &cfg()), cfg()).unwrap();
    s.run(c.start(&s)).unwrap();
    let f = c.submit(&s, Paths::RDI0).unwrap();
    s.with_device(|m, cx| {
        m.capture(
            cx,
            Path::Rdi0,
            &[Payload {
                port: Port::Rdi0,
                rows: 1,
                bytes: &[0; 2],
            }],
        )
    });
    let snap = c.irq_handle().take_irq().unwrap();
    assert_eq!(snap.violations[2], 1 << 7);
    assert!(matches!(
        c.on_irq(&s, snap),
        Err(Error::Device(Fault::Interrupt { .. }))
    ));
    assert_eq!(c.state(), State::Failed);
    assert_eq!(c.held(), 1);
    assert_eq!(c.release(f), Err(Invalid::State.into()));
    assert_eq!(s.mmio().read(Port::Rdi0.reg(regs::WM_CFG)), 0);
    s.run(c.recover(&s)).unwrap();
    assert_eq!(c.held(), 0);
    assert_eq!(c.completed(f), Err(Invalid::Frame.into()));
    let f = c.submit(&s, Paths::RDI0).unwrap();
    inject(&s, Injection::Address(0x2008));
    raw(&s, 1);
    assert_eq!(
        s.run(c.wait(&s, f)),
        // It never has the lower bits.
        Err(Fault::Address {
            wm: 7,
            addr: 0x2000,
        }
        .into())
    );
    s.run(c.recover(&s)).unwrap();
    inject(
        &s,
        Injection::Bus {
            status: 1 << 30,
            ccif: 0,
            overflow: 1,
            size: 0,
        },
    );
    assert!(c.poll(&s).is_err());
    assert_eq!(s.mmio().read(regs::OVERFLOW_STATUS), 0);
    s.run(c.stop(&s)).unwrap();
}

#[test]
fn bad_revision_stuck_reset_interruption_and_timeout() {
    let s = world();
    let mut config = cfg();
    config.expected = Some(9);
    let mut c = Controller::new(s.mmio(), arena(&s, &config), config).unwrap();
    assert_eq!(
        s.run(c.start(&s)),
        Err(Unsupported::Version(0x5003_0000).into())
    );
    assert_eq!(s.with_device(|m, _| m.resets()), 0);
    config.expected = None;
    config.timeouts = fast();
    let mut c = Controller::new(s.mmio(), arena(&s, &config), config).unwrap();
    inject(&s, Injection::Stuck);
    assert!(matches!(
        s.run(c.start(&s)),
        Err(Error::Timeout {
            waiting_for: Wait::Reset,
            ..
        })
    ));
    inject(&s, Injection::Recover);
    inject(&s, Injection::Discard);
    assert_eq!(
        s.run(c.recover(&s)),
        Err(Fault::Readback(regs::INPUT_MODULE_CFG.offset).into())
    );
    inject(&s, Injection::Recover);
    assert!(s.run_within(us(10), c.recover(&s)).is_none());
    assert_eq!(c.state(), State::Resetting);
    s.run(c.recover(&s)).unwrap();
    let f = c.submit(&s, Paths::RDI0).unwrap();
    assert!(matches!(
        s.run(c.wait(&s, f)),
        Err(Error::Timeout {
            waiting_for: Wait::Frame,
            ..
        })
    ));
    raw(&s, 1);
    s.run(c.wait(&s, f)).unwrap();
    s.with_device(|m, _| m.vanish());
    assert_eq!(c.poll(&s), Err(Error::Gone));
    assert_eq!(s.run(c.stop(&s)), Err(Error::Gone));
}

#[test]
fn invalid_dma_paths_tuning_and_dispatch_leave_no_leaks() {
    let s = world();
    let mut bad = cfg();
    bad.slots = 1;
    assert!(matches!(bad.layout(), Err(Error::Invalid(Invalid::Slots))));
    assert!(
        Controller::new(
            s.mmio(),
            HostDma::new([0; 1024], BusAddr(0xffff_ff00)),
            cfg()
        )
        .is_err()
    );
    let mut c = Controller::new(s.mmio(), arena(&s, &cfg()), cfg()).unwrap();
    s.run(c.start(&s)).unwrap();
    assert_eq!(c.submit(&s, Paths::RDI1), Err(Invalid::Paths.into()));
    c.tune(&[[0x2660, 2], [0x3460, 3]]).unwrap();
    assert_eq!(
        c.tune(&[[0x2660, 5], [0x1c00, 9]]),
        Err(Invalid::Tuning(0x1c00).into())
    );
    assert_eq!(s.mmio().read(regs::IQ_CHANNEL_GAIN), 2);
    let mut ram = [0x7777; 80];
    assert_eq!(
        c.submit_cdm(&s, Paths::CAMIF, 0, &[], &mut ram[..2], |_| Ok::<(), u32>(
            ()
        )),
        Err(Invalid::Commands.into())
    );
    assert_eq!(ram, [0x7777; 80]);
    let rejected = c
        .submit_cdm(&s, Paths::CAMIF, 0, &[], &mut ram, |_| Err::<(), _>(5))
        .unwrap();
    assert_eq!(rejected, Err(5));
    assert_eq!(c.held(), 0);
    assert!(c.idle());
    c.submit(&s, Paths::RDI0).unwrap();
    assert_eq!(c.tune(&[]), Err(Invalid::Busy.into()));
    inject(&s, Injection::Input(1 << 9, 4));
    assert!(c.poll(&s).is_err());
    s.run(c.stop(&s)).unwrap();
}

#[test]
fn translation_denial_quarantines_pixels_and_statistics() {
    let s = world();
    let mut c = Controller::new(s.mmio(), arena(&s, &cfg()), cfg()).unwrap();
    s.run(c.start(&s)).unwrap();
    s.with_bus(|b| b.set_dma_route(|_, _| None));
    let f = c.submit(&s, Paths::CAMIF).unwrap();
    produce(&s);
    let snap = c.irq_handle().take_irq().unwrap();
    let mask = (1 << Port::Full as u8) | (1 << Port::Tintless as u8) | (1 << Port::Histogram as u8);
    assert_eq!(snap.violations, [mask, 0, 0]);
    assert_eq!(snap.groups(), 0);
    assert!(matches!(
        c.on_irq(&s, snap),
        Err(Error::Device(Fault::Interrupt { .. }))
    ));
    assert_eq!(c.state(), State::Failed);
    assert_eq!(c.held(), 1);
    assert_eq!(c.release(f), Err(Invalid::State.into()));
    s.run(c.recover(&s)).unwrap();
    s.with_bus(sim::Bus::clear_dma_route);
    let f = c.submit(&s, Paths::CAMIF).unwrap();
    produce(&s);
    s.run(c.wait(&s, f)).unwrap();
    c.release(f).unwrap();
    s.run(c.stop(&s)).unwrap();
}
