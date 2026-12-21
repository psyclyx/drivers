//! Real frame payloads, CID reuse, independent recovery and fault handling.
mod common;
use common::{CROP, cfg, fast, frame, id, lanes, world};
use csi2::{DataType, Lanes, PacketId, Phy, Raw};
use hw::{Instant, time::ms};
use qcom_csid::{Capture, Config, Crop, Halt, Mark, Mode, Output, Path, Paths, Route};
use qcom_csid::{
    Controller, Error, Fault, Invalid, PathIrq, Receiver, State, Timestamp, Unsupported, Wait, regs,
};
use qcom_csid_model::{CsidModel, Frame, ModelConfig};
use qcom_csid_model::{Fault as Injection, Image, Output as Format};
use sim::DMA_BASE;
use sim::Sim;
fn inject(s: &Sim<CsidModel>, f: Injection) {
    s.with_device(|m, _| m.inject(f));
}
fn send(s: &Sim<CsidModel>, f: Frame<'_>) -> [Option<Image>; 4] {
    s.with_device(|m, _| m.frame(f))
}

#[test]
fn tuned_phy_to_decoder_mosaic_and_packed_raw_fanout() {
    use qcom_csiphy::{Config as PhyConfig, Controller as PhyController, Input};
    use qcom_csiphy_model::{ModelConfig as PhyModelConfig, PhyModel};
    let link = csi2::Link::new(lanes(), 3_100_000_000).unwrap();
    let source = Input::from_link(link, 0x543).unwrap();
    let phy = Sim::new(PhyModel::new(PhyModelConfig::default()), DMA_BASE);
    let mut rx = PhyController::new(phy.mmio(), PhyConfig::new(source)).unwrap();
    let s = world();
    let mut c = Controller::new(s.mmio(), cfg()).unwrap();
    assert_eq!(s.records().len(), 0);
    phy.run(rx.start(&phy)).unwrap();
    s.run(c.configure(&s)).unwrap();
    assert_eq!(c.state(), State::Ready);
    assert_eq!(c.version(), Some(regs::V530));
    phy.with_device(|m, _| assert!(m.accepts(link, 0x543)));
    s.with_device(|m, _| {
        assert!(m.connected(2, link.lanes()));
        assert!(!m.connected(0, link.lanes()));
        assert_eq!(m.resets(), 3);
        assert!(!m.running(Path::Ipp));
    });
    c.resume(&s, c.plan().paths).unwrap();
    let [Some(pixel), Some(plain), Some(packed), None] = send(&s, frame()) else {
        panic!("route mismatch")
    };
    assert_eq!(pixel.format, Format::Pixels);
    assert_eq!((pixel.width, pixel.height), (2, 1));
    assert_eq!(&pixel.bytes, &[0x4a, 1, 0x8f, 1]);
    assert_eq!(plain.format, Format::Plain16);
    assert_eq!(
        &plain.bytes,
        &[
            0x10, 0, 0x21, 0, 0x32, 0, 0x43, 0, 5, 1, 0x4a, 1, 0x8f, 1, 0xd0, 1
        ]
    );
    assert_eq!(packed.format, Format::Packed);
    assert_eq!(packed.bytes, frame().bytes);
    assert_eq!(pixel.cid, plain.cid);
    assert_eq!(packed.cid, plain.cid);
    assert_eq!(c.byte_counts(&s, Path::Rdi0), Ok([16, 0]));
    assert_eq!(c.byte_counts(&s, Path::Rdi1), Ok([10, 0]));
    assert_eq!(c.plan().program(Path::Rdi2).unwrap().cid(), 1);
    let embedded = Frame {
        packet: PacketId::new(2, DataType::EMBEDDED8).unwrap(),
        ..frame()
    };
    let [None, None, None, Some(meta)] = send(&s, embedded) else {
        panic!("metadata filter mismatch")
    };
    assert_eq!(meta.cid, 1);
    assert_eq!(meta.bytes, embedded.bytes);
    s.run(c.stop(&s)).unwrap();
    phy.run(rx.stop(&phy)).unwrap();
    assert_eq!(c.state(), State::Stopped);
}

#[test]
fn short_long_and_cphy_headers_rearm_and_preserve_crc() {
    let s = world();
    let mut c = Controller::new(s.mmio(), cfg()).unwrap();
    let irq = c.irq_handle();
    s.run(c.start(&s)).unwrap();
    for number in [1, 2, 3] {
        let f = Frame {
            number,
            crc: [0xffff; 2],
            ..frame()
        };
        drop(send(&s, f));
        assert!(s.irq_asserted());
        let snapshot = irq.take_irq();
        assert!(!s.irq_asserted());
        let event = c.on_irq(&s, snapshot).unwrap();
        assert_eq!(event.sof, Paths::IPP | Paths::RDI0 | Paths::RDI1);
        assert_eq!(event.eof, event.sof);
        let caps = event.irq.captured;
        let (long, _, expected, actual) = caps.long.unwrap();
        assert_eq!((long.dt(), long.vc(), long.data), (0x2b, 1, 5));
        assert_eq!((expected, actual), (0xffff, 0xffff));
        let (short, _) = caps.short.unwrap();
        assert_eq!((short.vc(), short.dt(), short.data), (1, 0, number));
        assert_eq!(caps.trio, Some(long));
        assert!(c.poll(&s).unwrap().irq.is_empty());
    }
    assert_eq!(c.counters(&s).unwrap().packets, 12);
    drop(send(
        &s,
        Frame {
            crc: [1, 0],
            ..frame()
        },
    ));
    assert!(c.poll(&s).unwrap().irq.rx.intersects(Receiver::CRC));
    assert_eq!(c.counters(&s).unwrap().crc, 1);
    assert_eq!(c.errors(), 0);
    assert_eq!(c.state(), State::Running);
}

#[test]
fn rdi_skips_follow_input_sof_and_remove_temporary_mask() {
    let s = world();
    let mut route = Route::new(id(), Output::Packed);
    route.skip = 2;
    route.events = PathIrq::EOF;
    let mut c =
        Controller::new(s.mmio(), Config::new(2, lanes()).route(Path::Rdi0, route)).unwrap();
    s.run(c.start(&s)).unwrap();
    for n in [1, 0] {
        assert!(send(&s, frame())[1].is_none());
        let event = c.poll(&s).unwrap();
        assert_eq!(event.resumed.contains(Paths::RDI0), n == 0);
        assert_eq!(c.skipping(Path::Rdi0), n);
    }
    s.with_device(|m, _| {
        assert_eq!(
            m.word(Path::Rdi0.irq(regs::PATH_IRQ_MASK)) & PathIrq::SOF.0,
            0
        );
    });
    assert!(send(&s, frame())[1].is_some());
    assert_eq!(c.byte_counts(&s, Path::Rdi0), Ok([10, 0]));
    s.run(c.halt(&s, Paths::RDI0, Halt::Boundary)).unwrap();
    assert_eq!(c.state(), State::Ready);
    c.resume(&s, Paths::RDI0).unwrap();
    assert_eq!(c.skipping(Path::Rdi0), 2);
}

#[test]
fn independent_path_fifo_isolation_and_recovery() {
    let s = world();
    let mut c = Controller::new(s.mmio(), cfg()).unwrap();
    s.run(c.start(&s)).unwrap();
    inject(&s, Injection::Path(Path::Rdi0, PathIrq::FIFO));
    inject(&s, Injection::Path(Path::Ipp, PathIrq::IPP_CCIF));
    let evt = c.poll(&s).unwrap();
    assert_eq!(evt.halted, Paths::RDI0);
    assert_eq!(evt.errors, Paths::IPP);
    assert_eq!(c.failed_paths(), Paths::RDI0);
    assert!(!c.active().contains(Paths::RDI0));
    assert_eq!(c.resume(&s, Paths::RDI0), Err(Invalid::Paths(2).into()));
    let img = send(&s, frame());
    assert!(img[0].is_some() && img[1].is_none() && img[2].is_some());
    s.run(c.reset_path(&s, Path::Rdi0)).unwrap();
    assert_eq!(c.failed_paths(), Paths::NONE);
    c.resume(&s, Paths::RDI0).unwrap();
    assert!(send(&s, frame())[1].is_some());
    assert_eq!(c.state(), State::Running);
}

#[test]
fn framing_budget_and_fatal_receiver_overflow_require_full_reset() {
    let s = world();
    let mut c = Controller::new(s.mmio(), cfg()).unwrap();
    s.run(c.start(&s)).unwrap();
    for i in 1..=5 {
        inject(&s, Injection::Receiver(Receiver::UNDERFLOW));
        c.poll(&s).unwrap();
        assert_eq!(c.errors(), i);
    }
    inject(&s, Injection::Receiver(Receiver::CPHY_EOT));
    assert_eq!(
        c.poll(&s),
        Err(Fault::Receiver(Receiver::CPHY_EOT.0).into())
    );
    assert_eq!(c.state(), State::Failed);
    s.with_device(|m, _| assert!(!m.connected(2, lanes())));
    s.run(c.start(&s)).unwrap();
    assert_eq!(c.errors(), 0);
    inject(&s, Injection::Receiver(Receiver::FIFO3));
    assert_eq!(c.poll(&s), Err(Fault::Receiver(Receiver::FIFO3.0).into()));
    s.run(c.stop(&s)).unwrap();
}

#[test]
fn qtimer_torn_reads_and_rollover_preserve_full_data_width() {
    let s = world();
    let mut cfg = cfg();
    cfg.timeouts.timestamp = fast().timestamp;
    let mut c = Controller::new(s.mmio(), cfg).unwrap();
    s.run(c.start(&s)).unwrap();
    drop(send(&s, frame()));
    assert_eq!(
        s.run(c.timestamp(&s, Path::Ipp, Mark::Sof)),
        Ok(Timestamp(0xffff_ffff))
    );
    assert_eq!(
        s.run(c.timestamp(&s, Path::Ipp, Mark::Eof)),
        Ok(Timestamp(0x1_0000_0192))
    );
    drop(send(
        &s,
        Frame {
            ticks: [u64::MAX; 2],
            ..frame()
        },
    ));
    assert_eq!(
        s.run(c.timestamp(&s, Path::Rdi0, Mark::PreviousSof)),
        Ok(Timestamp(0xffff_ffff))
    );
    assert_eq!(
        s.run(c.timestamp(&s, Path::Rdi0, Mark::Sof)),
        Ok(Timestamp(u64::MAX))
    );
    inject(&s, Injection::Rollover(Path::Rdi0, Mark::Sof, 2));
    assert_eq!(
        s.run(c.timestamp(&s, Path::Rdi0, Mark::Sof)),
        Ok(Timestamp(0x1_ffff_ffff))
    );
    inject(&s, Injection::Rollover(Path::Rdi0, Mark::Sof, 100));
    assert!(matches!(
        s.run_within(ms(1), c.timestamp(&s, Path::Rdi0, Mark::Sof)),
        Some(Err(Error::Timeout {
            waiting_for: Wait::Timestamp(1),
            ..
        }))
    ));
    assert_eq!(c.state(), State::Running);
    assert_eq!(Timestamp(19_200_000).nanos(), Some(1_000_000_000));
    let origin = Instant::ZERO + ms(3);
    assert_eq!(
        Timestamp(19_202).correlate(Timestamp(2), origin),
        Some(origin + ms(1))
    );
    assert_eq!(Timestamp(0).correlate(Timestamp(1), origin), None);
    assert_eq!(Timestamp(u64::MAX).nanos(), None);
}

#[test]
fn revision_and_fused_off_pixel_path_are_respected() {
    use qcom_cpas_model::{CpasModel, ModelConfig as Fuses, TOP_BASE};
    let top = Sim::new(
        CpasModel::new(Fuses {
            pixel_disable: 0x80,
            ..Fuses::default()
        }),
        DMA_BASE,
    );
    let mut cpas = qcom_cpas::Controller::new(
        hw::Window::new(top.mmio(), TOP_BASE),
        top.mmio(),
        qcom_cpas::Config::default(),
    )
    .unwrap();
    top.run(cpas.start(&top)).unwrap();
    let availability = cpas.tfe2().unwrap();
    assert_eq!(availability, qcom_cpas::Tfe2::RawOnly);
    let s = Sim::new(
        CsidModel::new(ModelConfig {
            pixel_pipe: false,
            ..ModelConfig::default()
        }),
        DMA_BASE,
    );
    let mut cfg = cfg();
    cfg.pixel_pipe = availability.pixel_pipe().unwrap();
    assert!(matches!(
        Controller::new(s.mmio(), cfg),
        Err(Error::Unsupported(Unsupported::Pixel))
    ));
    cfg.routes[0] = None;
    cfg.expected = Some(1);
    let mut wrong = Controller::new(s.mmio(), cfg).unwrap();
    assert_eq!(
        s.run(wrong.start(&s)),
        Err(Unsupported::Version(regs::V530).into())
    );
    assert_eq!(s.with_device(|m, _| m.resets()), 0);
    cfg.expected = Some(regs::V530);
    let mut c = Controller::new(s.mmio(), cfg).unwrap();
    s.run(c.start(&s)).unwrap();
    drop(send(&s, frame()));
    assert_eq!(c.poll(&s).unwrap().sof, Paths::RDI0 | Paths::RDI1);
    s.run(c.stop(&s)).unwrap();
    assert_eq!(s.with_device(|m, _| m.violations()), 0);
    top.run(cpas.stop(&top)).unwrap();
}

#[test]
fn slave_waits_for_master_and_immediate_halt_is_local() {
    let s = world();
    let route = Route::new(
        id(),
        Output::Pixels {
            mode: Mode::Slave,
            crop: None,
        },
    );
    let mut c = Controller::new(s.mmio(), Config::new(0, lanes()).route(Path::Ipp, route)).unwrap();
    s.run(c.start(&s)).unwrap();
    assert!(send(&s, frame())[0].is_none());
    s.with_device(|m, _| m.master(true));
    assert!(send(&s, frame())[0].is_some());
    s.with_device(|m, _| m.master(false));
    s.run(c.halt(&s, Paths::IPP, Halt::Boundary)).unwrap();
    c.resume(&s, Paths::IPP).unwrap();
    s.with_device(|m, _| m.master(true));
    s.run(c.halt(&s, Paths::IPP, Halt::Immediate)).unwrap();
    s.with_device(|m, _| {
        assert!(!m.running(Path::Ipp));
        assert_eq!(m.word(regs::PATH_CTRL), 10);
    });
}

#[test]
fn reset_phases_and_halts_have_independent_deadlines() {
    let mut cfg = cfg();
    cfg.timeouts = fast();
    for (fault, what) in [
        (Injection::LogicReset, Wait::Logic),
        (Injection::RegisterReset, Wait::Registers),
    ] {
        let s = world();
        let mut c = Controller::new(s.mmio(), cfg).unwrap();
        inject(&s, fault);
        assert!(
            matches!(s.run_within(ms(5),c.start(&s)),Some(Err(Error::Timeout{waiting_for,..}))if waiting_for==what)
        );
        assert_eq!(c.state(), State::Failed);
        inject(&s, Injection::Recover);
        s.run(c.start(&s)).unwrap();
        inject(&s, Injection::Halt(Path::Ipp));
        assert!(matches!(
            s.run_within(ms(4), c.halt(&s, Paths::IPP, Halt::Boundary)),
            Some(Err(Error::Timeout {
                waiting_for: Wait::Halt(0),
                ..
            }))
        ));
        inject(&s, Injection::Recover);
        s.run(c.configure(&s)).unwrap();
        inject(&s, Injection::PathReset(Path::Rdi1));
        assert!(matches!(
            s.run_within(ms(4), c.reset_path(&s, Path::Rdi1)),
            Some(Err(Error::Timeout {
                waiting_for: Wait::Path(2),
                ..
            }))
        ));
    }
}

#[test]
fn dropped_configuration_and_cancelled_setup_recover() {
    let s = world();
    let mut c = Controller::new(s.mmio(), cfg()).unwrap();
    inject(&s, Injection::Drop(regs::RX_CFG0));
    assert!(matches!(
        s.run(c.start(&s)),
        Err(Error::Device(Fault::Readback { .. }))
    ));
    inject(&s, Injection::Recover);
    assert!(s.run_within(ms(2), c.start(&s)).is_none());
    assert_eq!(c.state(), State::Resetting);
    assert_eq!(c.poll(&s), Err(Invalid::State.into()));
    s.run(c.start(&s)).unwrap();
    s.with_device(|m, _| m.vanish());
    assert_eq!(c.poll(&s), Err(Error::Gone));
    assert_eq!(s.run(c.stop(&s)), Err(Error::Gone));
}

#[test]
fn route_validation_rejects_unsupported_widths_and_bad_crops() {
    let mut cfg = cfg();
    cfg.phy = 4;
    assert_eq!(cfg.plan(), Err(Invalid::Phy(4).into()));
    assert!(Crop { width: 0, ..CROP }.words().is_err());
    assert!(
        Crop {
            left: u16::MAX,
            ..CROP
        }
        .words()
        .is_err()
    );
    let ipp = Output::Pixels {
        crop: None,
        mode: Mode::Local,
    };
    let wide = PacketId::new(0, Raw::Bits14.dt()).unwrap();
    assert_eq!(
        Route::new(wide, ipp).program(Path::Ipp, 0),
        Err(Unsupported::Format(0x2d).into())
    );
    assert!(
        Route::new(wide, Output::Plain)
            .program(Path::Rdi2, 3)
            .is_ok()
    );
    let ext = PacketId::new(4, Raw::Bits10.dt()).unwrap();
    assert_eq!(
        Route::new(ext, Output::Packed).program(Path::Rdi0, 0),
        Err(Unsupported::Channel(4).into())
    );
    assert_eq!(cfg.capture.words(Phy::Dphy), Err(Invalid::Capture.into()));
}

#[test]
fn cphy_replicas_protect_payload_routing_and_capture() {
    use csi2::{
        frame::{Error as FrameError, Layout},
        wire,
    };
    let s = world();
    let mut c = Controller::new(s.mmio(), cfg()).unwrap();
    s.run(c.start(&s)).unwrap();
    let f = frame();
    let l = Layout {
        lanes: lanes(),
        id: id(),
        word_count: 5,
        rows: 2,
        markers: true,
    };
    let mut data = vec![0; l.encoded_bytes().unwrap()];
    l.write(9, f.bytes, &mut data).unwrap();
    data[0] ^= 1;
    let send = |data: &[u8]| s.with_device(|m, _| m.receive(2, lanes(), id(), data, f.ticks));
    let [Some(pixel), Some(_), Some(packed), None] = send(&data).unwrap() else {
        panic!("missing route")
    };
    assert_eq!(pixel.bytes, [0x4a, 1, 0x8f, 1]);
    assert_eq!(packed.bytes, f.bytes);
    let caps = c.poll(&s).unwrap().irq.captured;
    let (long, _, computed, received) = caps.long.unwrap();
    assert_eq!(long.data, 5);
    assert_eq!(computed, received);
    assert_eq!(caps.trio, Some(long));
    assert_eq!(c.counters(&s).unwrap().packets, 8);
    for idx in [2, 4, 18, 20, 22] {
        data[idx] ^= 1;
    }
    assert_eq!(send(&data), Err(FrameError::Wire(wire::Error::HeaderCrc)));
    assert!(c.poll(&s).unwrap().irq.rx.intersects(Receiver::CPHY_CRC));
    assert_eq!(c.counters(&s).unwrap().packets, 8);
}

#[test]
fn differential_raw16_keeps_wire_order_separate_from_cpu_order() {
    use csi2::{frame::Layout, wire};
    let lanes = Lanes::new(Phy::Dphy, &[0, 1]).unwrap();
    let id = PacketId::new(1, Raw::Bits16.dt()).unwrap();
    let s = world();
    let mut cfg = Config::new(0, lanes)
        .route(Path::Rdi0, Route::new(id, Output::Plain))
        .route(Path::Rdi1, Route::new(id, Output::Packed));
    cfg.capture = Capture {
        long: Some(id),
        short: Some(1),
        trio: None,
    };
    cfg.diagnostics = Receiver::ECC_WARNING;
    let mut c = Controller::new(s.mmio(), cfg).unwrap();
    s.run(c.start(&s)).unwrap();
    let l = Layout {
        lanes,
        id,
        word_count: 4,
        rows: 2,
        markers: false,
    };
    let mut data = vec![0; l.encoded_bytes().unwrap()];
    let payload = [0x12, 0x34, 0xab, 0xcd, 0x67, 0x89, 0x21, 0xdc];
    l.write(37, &payload, &mut data).unwrap();
    let send = |data: &[u8]| s.with_device(|m, _| m.receive(0, lanes, id, data, [9, 10]));
    data[4] ^= 4;
    let [None, Some(plain), Some(raw), None] = send(&data).unwrap() else {
        panic!("missing route")
    };
    assert_eq!(
        plain.bytes,
        [0x34, 0x12, 0xcd, 0xab, 0x89, 0x67, 0xdc, 0x21]
    );
    assert_eq!(raw.bytes, payload);
    let irq = c.poll(&s).unwrap().irq;
    assert!(irq.rx.intersects(Receiver::ECC_WARNING));
    let (long, ecc, computed, received) = irq.captured.long.unwrap();
    assert_eq!(ecc, u32::from(wire::Header::new(id, 4).dphy().unwrap()[3]));
    assert_eq!(long.dt(), Raw::Bits16.dt().bits());
    assert_eq!(computed, received);
    assert_eq!(c.counters(&s).unwrap().ecc, 1);
    data[18] ^= 1;
    drop(send(&data).unwrap());
    let irq = c.poll(&s).unwrap().irq;
    assert!(irq.rx.intersects(Receiver::CRC));
    let (_, _, computed, received) = irq.captured.long.unwrap();
    assert_eq!(computed, received);
    assert_eq!(c.counters(&s).unwrap().crc, 1);
    data[4] ^= 1;
    assert!(send(&data).is_err());
    assert!(c.poll(&s).unwrap().irq.rx.intersects(Receiver::ECC));
    assert!(send(&data[..3]).is_err());
    assert!(c.poll(&s).unwrap().irq.rx.intersects(Receiver::UNDERFLOW));
}
