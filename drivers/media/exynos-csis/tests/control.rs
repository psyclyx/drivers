//! Reset, route selection, IRQ ownership, timing and errors.
use csi2::{DataType, Lanes, Link, PacketId, Phy, Raw};
use exynos_csis::{Config, Options, Parallel, Revision, Stream};
use exynos_csis_model::{CsisModel, Frame, ModelConfig};
use sim::DMA_BASE;
fn cfg() -> Config {
    let l = Link::new(Lanes::new(Phy::Cphy, &[0, 1, 2]).unwrap(), 2_000_000_000).unwrap();
    let image = frame();
    let mut stream = Stream::new(image.id, image.width, image.height);
    stream.line = Some(8);
    stream.parallel = Parallel::Bits128;
    stream.count = u32::MAX - 1;
    let meta = PacketId::new(31, DataType::EMBEDDED8).unwrap();
    let mut cfg = Config::new(Revision::V80, l)
        .output(9, stream)
        .unwrap()
        .output(0, Stream::new(meta, 64, 1))
        .unwrap();
    cfg.options = cfg.options | Options::QCHANNEL | Options::LRTE | Options::DESCRAMBLE;
    cfg
}
fn frame() -> Frame {
    Frame {
        id: PacketId::new(31, Raw::Bits10.dt()).unwrap(),
        width: 32,
        height: 16,
    }
}
fn world() -> Sim<CsisModel> {
    Sim::new(CsisModel::new(ModelConfig::default()), DMA_BASE)
}

use exynos_csis::{
    Controller, Error, Fault, Interleave, Invalid, Irq, IrqHandle, Receiver, State, Summary,
    Unsupported, Wait, regs as r,
};
use exynos_csis_model::Fault as Injection;
use hw::{
    Bound, Instant, Mmio, Window,
    time::{ms, us},
};
use probe::query;
use sim::Sim;

#[test]
fn revision_80_programs_shadow_fields_and_three_trios() {
    let s = world();
    let config = cfg();
    let mut c = Controller::new(s.mmio(), config).unwrap();
    assert_eq!(s.records().len(), 0);
    assert_eq!(c.enable(&s), Err(Invalid::State.into()));
    s.run(c.prepare(&s)).unwrap();
    assert_eq!(c.state(), State::Prepared);
    assert_eq!(c.version(), Some(r::V80));
    assert_eq!(s.now(), Instant::ZERO + us(30));
    s.with_device(|m, _| {
        assert_eq!(m.word(r::START_MASK), 0);
        assert_eq!(m.word(r::MASK0), 0);
        assert_eq!(m.word(r::ACTIVE_FORMAT.at(9, 16)), 0xfc);
        assert_eq!(m.word(r::FORMAT.at(9, 16)), 0x001f_f0ac);
        assert_eq!(m.word(r::PHY), 0x1e);
        assert_eq!(m.word(r::COMMON), 0x0030_2e08);
        assert_eq!(m.word(r::LRTE), 0xffff_7fff);
        assert_eq!(m.word(r::OPTIONS), 1 << 23);
        assert!(!m.enabled());
    });
    c.enable(&s).unwrap();
    assert_eq!(
        c.active(&s, 9),
        config.streams[9].unwrap().words(Revision::V80)
    );
    assert_eq!(c.active(&s, 1), Err(Invalid::Channel(1).into()));
    s.with_device(|m, _| {
        assert!(m.enabled());
        assert_eq!(m.word(r::COMMON), 0x0020_2e09);
        assert_eq!(m.word(r::PHY), 31);
        assert_eq!(m.word(r::START_MASK), 0x201);
        assert_eq!(m.word(r::LINE_END_MASK), 0x200);
        assert_eq!(m.word(r::MASK0), 0x01ff_f1ff);
        assert_eq!(m.word(r::MASK1), 0x7f);
    });
    let records = s.records();
    let find = |off, v| query::find_write(&records, off, |x| x == v).unwrap();
    assert!(find(0xc, 0xffff_ffff) < find(0x704, 31));
    assert!(find(0x704, 31) < find(4, 0x0020_2e09));
    s.run(c.stop(&s)).unwrap();
    assert_eq!(c.state(), State::Stopped);
    s.with_device(|m, _| {
        assert_eq!(m.word(r::PHY), 0);
        assert_eq!(m.word(r::COMMON), 0x0030_2e08);
        assert_eq!(m.word(r::DEBUG_MASK), 0);
    });
}

#[test]
fn v54_routes_differential_packets_without_debug_bank() {
    let s = Sim::new(
        CsisModel::new(ModelConfig {
            version: r::V54 | 9,
            ..ModelConfig::default()
        }),
        DMA_BASE,
    );
    let l = Link::new(Lanes::new(Phy::Dphy, &[0, 1, 2]).unwrap(), 1_000_000_000).unwrap();
    let mut config = Config::new(Revision::V54, l)
        .output(5, Stream::new(frame().id, 32, 16))
        .unwrap();
    config.interleave = Interleave::DataType;
    let mut c = Controller::new(s.mmio(), config).unwrap();
    s.run(c.start(&s)).unwrap();
    s.with_device(|m, _| {
        assert_eq!(m.word(r::MASK0), 0x00ff_f07f);
        assert_eq!(m.word(r::SHADOW), 63);
        assert_eq!(m.word(r::PHY), 15);
        assert_eq!(m.word(r::ACTIVE_FORMAT.at(5, 16)), 0x001f_20ac);
        let other = PacketId::new(1, Raw::Bits10.dt()).unwrap();
        assert_eq!(
            m.frame(Frame {
                id: other,
                ..frame()
            }),
            Some(5)
        );
        assert_eq!(
            m.begin(PacketId::new(31, DataType::EMBEDDED8).unwrap()),
            None
        );
    });
    assert_eq!(c.poll(&s).unwrap().end, 1 << 5);
    s.run(c.stop(&s)).unwrap();
    let trace = s.records();
    assert_eq!(query::count_writes(&trace, r::DEBUG_MASK.offset), 0);
    assert_eq!(query::count_reads(&trace, r::DEBUG.offset), 0);
}

#[test]
fn independent_frame_events_and_counter_wrap() {
    let s = world();
    let mut c = Controller::new(s.mmio(), cfg()).unwrap();
    s.run(c.start(&s)).unwrap();
    let irq = c.irq_handle();
    s.with_device(|m, _| {
        assert_eq!(m.begin(frame().id), Some(9));
        assert_eq!(
            m.begin(PacketId::new(31, DataType::EMBEDDED8).unwrap()),
            Some(0)
        );
        assert_eq!(m.pending(), 0x201);
        m.line(9, 8);
    });
    assert!(s.irq_asserted());
    let first = irq.take_irq().unwrap();
    assert_eq!(first.start, 0x201);
    assert_eq!(first.line, 0x200);
    assert_eq!(first.summary, Summary::START | Summary::LINE);
    assert!(!s.irq_asserted());
    assert_eq!(c.on_irq(&s, Ok(first)), Ok(first));
    assert_eq!(c.frame_count(&s, 9), Ok(u32::MAX));
    s.with_device(|m, _| {
        m.end(0, 64, 1);
        m.end(9, 32, 16);
    });
    assert_eq!(c.poll(&s).unwrap().end, 0x201);
    s.with_device(|m, _| assert_eq!(m.frame(frame()), Some(9)));
    assert_eq!(c.poll(&s).unwrap().end, 0x200);
    assert_eq!(c.frame_count(&s, 9), Ok(0));
    assert_eq!(c.frame_count(&s, 0), Ok(1));
    assert_eq!(c.metrics().starts, 3);
    assert_eq!(c.metrics().lines, 2);
    assert_eq!(c.metrics().ends, 3);
    s.run(c.stop(&s)).unwrap();
}

#[test]
fn bounded_frame_wait_keeps_other_deliveries_and_idle_handles_ulps() {
    let s = world();
    let mut config = cfg();
    config.timeouts.frame = Bound::new(us(200), us(20));
    config.timeouts.idle = Bound::new(us(40), us(10));
    let mut c = Controller::new(s.mmio(), config).unwrap();
    s.run(c.start(&s)).unwrap();
    s.with_device(|m, cx| {
        m.schedule(cx, us(125), frame());
        m.schedule(
            cx,
            us(15),
            Frame {
                id: PacketId::new(31, DataType::EMBEDDED8).unwrap(),
                width: 64,
                height: 1,
            },
        );
    });
    let irq = s.run(c.wait_frame(&s, 9)).unwrap();
    assert_eq!(irq.end, 0x201);
    assert_eq!(irq.line, 0x200);
    assert!(matches!(
        s.run(c.wait_frame(&s, 9)),
        Err(Error::Timeout {
            waiting_for: Wait::Frame(9),
            ..
        })
    ));
    s.with_device(|m, _| m.inject(Injection::Phy(0xe1)));
    assert!(matches!(
        s.run(c.wait_idle(&s)),
        Err(Error::Timeout {
            waiting_for: Wait::Idle,
            ..
        })
    ));
    assert_eq!(c.state(), State::Running);
    s.with_device(|m, _| m.inject(Injection::Phy(0x1e1)));
    let status = s.run(c.wait_idle(&s)).unwrap();
    assert!(status.clock_stopped());
    assert_eq!(status.ulps(), 1);
    s.run(c.stop(&s)).unwrap();
}

#[test]
fn events_only_service_touches_just_four_banks_and_all_bits_are_valid() {
    let s = world();
    let irq = IrqHandle::events(s.mmio(), Revision::V80);
    let sample = Irq {
        receiver: Receiver::SOT3 | Receiver::CRC_PH,
        summary: Summary::END | Summary::START,
        start: u32::MAX,
        end: 1 << 31,
        ..Irq::default()
    };
    s.with_device(|m, _| m.inject(Injection::Status(sample)));
    assert_eq!(irq.take_irq(), Ok(sample));
    assert_eq!(irq.take_irq(), Ok(Irq::default()));
    let records = s.records();
    assert_eq!(
        query::count(&records, |r| r
            .io()
            .is_some_and(|i| !matches!(i.offset, 0x14 | 0x1c | 0x24 | 0x2c))),
        0
    );
    assert_eq!(query::count_writes(&records, 0x14), 1);
    assert_eq!(query::count_writes(&records, 0x24), 1);
    s.with_device(|m, _| m.vanish());
    assert_eq!(irq.take_irq(), Err(Error::Gone));
}

#[test]
fn malformed_frame_retains_all_reasons_and_recovery_clears_latches() {
    let s = world();
    let mut c = Controller::new(s.mmio(), cfg()).unwrap();
    s.run(c.start(&s)).unwrap();
    s.with_device(|m, _| {
        assert_eq!(m.begin(frame().id), Some(9));
        assert_eq!(m.begin(frame().id), Some(9));
        m.end(9, 30, 16);
        m.end(0, 64, 2);
        m.inject(Injection::Status(Irq {
            receiver: Receiver::SYNC1 | Receiver::TIMING,
            debug: 0x100,
            ..Irq::default()
        }));
    });
    let expect = Fault::Link {
        receiver: 0x0120_0000,
        summary: 0x7e,
    };
    assert_eq!(c.poll(&s), Err(Error::Device(expect)));
    let event = c.last_fault().unwrap();
    assert_eq!(event.width, 0x200);
    assert_eq!(event.height, 1);
    assert_eq!(event.lost_start, 1);
    assert_eq!(event.lost_end, 0x200);
    assert_eq!(event.bad_outputs(), 0x201);
    assert_eq!(event.receiver.sync(), 2);
    assert_eq!(event.debug, 0x100);
    assert_eq!(c.metrics().errors, 1);
    assert_eq!(c.state(), State::Failed);
    assert!(!s.irq_asserted());
    s.with_device(|m, _| assert!(!m.enabled()));
    s.run(c.recover(&s)).unwrap();
    assert_eq!(c.poll(&s), Ok(Irq::default()));
    s.with_device(|m, _| assert_eq!(m.resets(), 2));
    assert_eq!(c.last_fault(), Some(event));
    s.run(c.stop(&s)).unwrap();
}

#[test]
fn errors_only_keeps_the_receiver_live_without_frame_notifications() {
    let s = world();
    let mut config = cfg();
    config.options = config.options.with(Options::ERRORS_ONLY);
    let mut c = Controller::new(s.mmio(), config).unwrap();
    s.run(c.start(&s)).unwrap();
    s.with_device(|m, _| assert_eq!(m.frame(frame()), Some(9)));
    assert!(!s.irq_asserted());
    assert_eq!(s.run(c.wait_frame(&s, 9)), Err(Invalid::State.into()));
    s.with_device(|m, _| {
        assert_eq!(
            m.frame(Frame {
                height: 12,
                ..frame()
            }),
            Some(9)
        );
    });
    assert!(s.irq_asserted());
    assert!(matches!(c.poll(&s), Err(Error::Device(Fault::Link { .. }))));
    s.run(c.stop(&s)).unwrap();
}

#[test]
fn interrupted_or_stuck_reset_recovers_after_release() {
    let s = world();
    let mut c = Controller::new(s.mmio(), cfg()).unwrap();
    assert_eq!(s.run_within(us(5), c.start(&s)), None);
    assert_eq!(c.state(), State::Resetting);
    s.run(c.stop(&s)).unwrap();
    s.with_device(|m, _| m.inject(Injection::Reset));
    assert!(matches!(
        s.run_within(ms(1), c.start(&s)),
        Some(Err(Error::Timeout {
            waiting_for: Wait::Reset,
            ..
        }))
    ));
    assert_eq!(c.state(), State::Failed);
    s.with_device(|m, _| m.inject(Injection::Recover));
    s.run(c.recover(&s)).unwrap();
    s.run(c.stop(&s)).unwrap();
}

#[test]
fn busy_and_wrong_revision_are_read_only() {
    for busy in [true, false] {
        let s = world();
        let mut config = cfg();
        let expected = if busy {
            s.mmio().write(r::COMMON, 1);
            Invalid::Busy.into()
        } else {
            config.revision = Revision::V54;
            config.streams[9] = None;
            Unsupported::Revision(r::V80).into()
        };
        s.clear_trace();
        let mut c = Controller::new(s.mmio(), config).unwrap();
        assert_eq!(s.run(c.start(&s)), Err(expected));
        assert_eq!(c.state(), State::Attached);
        assert!(query::only_reads(&s.records()));
    }
}

#[test]
fn readback_failure_and_removed_handler_are_distinct() {
    let s = world();
    let mut c = Controller::new(s.mmio(), cfg()).unwrap();
    s.with_device(|m, _| m.inject(Injection::Stuck(r::PHY, 1)));
    assert_eq!(
        s.run(c.start(&s)),
        Err(Error::Device(Fault::Readback {
            offset: 0x704,
            observed: 30
        }))
    );
    s.with_device(|m, _| m.inject(Injection::Recover));
    s.run(c.recover(&s)).unwrap();
    let irq = c.irq_handle();
    s.with_device(|m, _| m.vanish());
    assert_eq!(c.on_irq(&s, irq.take_irq()), Err(Error::Gone));
    assert_eq!(c.state(), State::Gone);
    s.clear_trace();
    assert_eq!(s.run(c.stop(&s)), Err(Error::Gone));
    assert_eq!(s.records().len(), 0);
}

#[test]
fn shared_link_runs_phy_then_csis_and_releases_in_reverse() {
    use exynos_csiphy::{Channel, Config as PhyConfig, Controller as PhyOwner, Profile, Settle};
    use exynos_csiphy_model::{BIAS, ModelConfig as PhyParameters, PhyModel, SYSREG};
    let p = Sim::new(PhyModel::new(PhyParameters::default()), DMA_BASE);
    let s = world();
    let config = cfg();
    let ch = Channel::contiguous(Profile::Dc80, p.mmio(), Some(6));
    let mut phy = PhyOwner::new(
        [ch],
        Window::new(p.mmio(), BIAS),
        Window::new(p.mmio(), SYSREG),
        |_| Ok(()),
        PhyConfig::default(),
    )
    .unwrap();
    let mut c = Controller::new(s.mmio(), config).unwrap();
    p.run(phy.start(&p, 0, config.link, Settle::Lpe4)).unwrap();
    s.run(c.start(&s)).unwrap();
    let ready = p.with_device(|m, cx| m.ready(cx.now(), 0, Profile::Dc80, config.link, Some(6)));
    assert!(ready);
    s.with_device(|m, _| assert_eq!(m.frame(frame()), Some(9)));
    assert_eq!(s.run(c.wait_frame(&s, 9)).unwrap().end, 0x200);
    s.run(c.wait_idle(&s)).unwrap();
    s.run(c.stop(&s)).unwrap();
    phy.stop(&p, 0).unwrap();
    assert_eq!(phy.active(), 0);
}
