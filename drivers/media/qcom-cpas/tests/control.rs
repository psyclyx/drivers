//! Power, arbitration and error logger behavior.
use hw::Window;
use qcom_cpas::Config;
use qcom_cpas_model::{CpasModel, Fault as Injection, ModelConfig, TOP_BASE};
use sim::DMA_BASE;
fn cfg() -> Config {
    Config {
        verify_active: true,
        ..Config::default()
    }
}
fn world() -> Sim<CpasModel> {
    Sim::new(CpasModel::new(ModelConfig::default()), DMA_BASE)
}

use hw::{
    Bound,
    time::{ms, us},
};
use qcom_cpas::{
    Controller, Error, Fault, Invalid, Irq, Port, Qos, Revision, State, Tfe2, Timeouts,
    Unsupported, Wait, regs as r,
};
use sim::Sim;

#[test]
fn known_pairs_select_only_the_present_ports() {
    for (camera, cpas, rev, tfe, extra, ope) in [
        (
            0x0005_0200,
            0x1000_0000,
            Revision::V520_100,
            0x4444_3333,
            0,
            0,
        ),
        (
            0x0005_0200,
            0x1001_0000,
            Revision::V520_110,
            0x4444_3333,
            0,
            0,
        ),
        (
            0x0005_0400,
            0x1000_0000,
            Revision::V540_100,
            0x4444_3333,
            0,
            0xf,
        ),
        (
            0x0005_0405,
            0x1000_0000,
            Revision::V545_100,
            0x5555_4433,
            0x1030,
            0,
        ),
        (
            0x0005_0405,
            0x1001_0000,
            Revision::V545_110,
            0x5555_4433,
            0x1030,
            0,
        ),
    ] {
        let s = Sim::new(
            CpasModel::new(ModelConfig {
                camera,
                cpas,
                features: u32::MAX,
                ..ModelConfig::default()
            }),
            DMA_BASE,
        );
        let mut c = Controller::new(Window::new(s.mmio(), TOP_BASE), s.mmio(), cfg()).unwrap();
        assert_eq!(s.records().len(), 0);
        assert_eq!(c.poll(&s), Err(Invalid::State.into()));
        s.run(c.start(&s)).unwrap();
        assert_eq!(c.capabilities().unwrap().revision, rev);
        assert_eq!(c.capabilities().unwrap().features, u32::MAX);
        if extra == 0 {
            let mark = s.records().len();
            assert_eq!(c.tfe2(), Err(Unsupported::Fuses.into()));
            assert_eq!(s.records().len(), mark);
        } else {
            assert_eq!(c.tfe2(), Ok(Tfe2::Full));
        }
        assert_eq!(s.run(c.start(&s)), Err(Invalid::State.into()));
        s.with_device(|m, _| {
            assert_eq!(m.word(r::CDM_QOS), 0x3333_3333);
            assert_eq!(m.word(r::CDM_QOS.at(2, 4)), 3);
            assert_eq!(m.word(r::TFE0_QOS), tfe);
            assert_eq!(m.word(r::TFE0_THRESHOLDS), 0xffff_0000);
            assert_eq!(m.word(r::TFE0_THRESHOLDS.at(1, 8)), 3);
            assert_eq!(m.word(r::TFE1_QOS.at(2, 4)), extra);
            assert_eq!(m.word(r::TFE2_QOS.at(2, 4)), extra);
            assert_eq!(m.word(r::OPE_THRESHOLDS.at(1, 8)), ope);
            assert_eq!(m.word(r::OPE_QOS.at(2, 4)), 0x33);
        });
        s.run(c.stop(&s)).unwrap();
        s.run(c.stop(&s)).unwrap();
        s.with_device(|m, _| {
            assert_eq!(m.requests(), 1);
            assert_eq!(m.channel(), 0);
            assert_eq!(m.word(r::SBM_ENABLE), 0);
            assert_eq!(m.word(r::ERR_CTL), 0);
        });
    }
}
#[test]
fn disallowed_pair_and_unsupported_luts_fail_before_programming() {
    let s = Sim::new(
        CpasModel::new(ModelConfig {
            camera: 0x0005_0400,
            ..ModelConfig::default()
        }),
        DMA_BASE,
    );
    let mut c = Controller::new(Window::new(s.mmio(), TOP_BASE), s.mmio(), cfg()).unwrap();
    assert_eq!(
        s.run(c.start(&s)),
        Err(Unsupported::Version(0x0005_0400_1001_0000).into())
    );
    assert_eq!(c.capabilities(), None);
    let s = world();
    let mut config = cfg();
    config.qos[Port::Ope as usize] = Revision::V540_100.qos(Port::Ope);
    let mut c = Controller::new(Window::new(s.mmio(), TOP_BASE), s.mmio(), config).unwrap();
    assert_eq!(s.run(c.start(&s)), Err(Invalid::Port.into()));
    s.run(c.stop(&s)).unwrap();
    s.with_device(|m, _| {
        assert_eq!(m.word(r::CDM_QOS), 0);
        assert_eq!(m.word(r::SBM_ENABLE), 0);
        assert_eq!(m.requests(), 0);
    });
}
#[test]
fn arbitration_override_respects_port_boundaries() {
    let s = world();
    let mut config = cfg();
    config.qos[Port::Tfe1 as usize] = Some(Qos {
        priority: 0x1212_3434_5656_2121,
        urgency: 0x323,
        thresholds: Some((0xff00, 0x12)),
    });
    let mut c = Controller::new(Window::new(s.mmio(), TOP_BASE), s.mmio(), config).unwrap();
    s.run(c.start(&s)).unwrap();
    s.with_device(|m, _| {
        assert_eq!(m.word(r::TFE1_QOS), 0x5656_2121);
        assert_eq!(m.word(r::TFE1_QOS.at(1, 4)), 0x1212_3434);
        assert_eq!(m.word(r::TFE1_QOS.at(2, 4)), 0x323);
        assert_eq!(m.word(r::TFE1_THRESHOLDS), 0xff00);
        assert_eq!(m.word(r::TFE1_THRESHOLDS.at(1, 8)), 0x12);
        assert_eq!(m.word(r::TFE2_QOS), 0x5555_4433);
    });
}
#[test]
fn slave_log_preserved_before_ack_and_rearmed() {
    let s = world();
    let mut c = Controller::new(Window::new(s.mmio(), TOP_BASE), s.mmio(), cfg()).unwrap();
    let handle = c.irq_handle();
    s.with_device(|m, _| m.inject(Injection::Slave([11; 8])));
    s.run(c.start(&s)).unwrap();
    assert_eq!(c.poll(&s).unwrap(), Irq::default());
    let words = [
        0x0035_255d,
        0xf123,
        0x1_1234,
        0xa_cdef,
        0xffff_ffff,
        0xdead_babe,
        1,
        2,
    ];
    s.with_device(|m, _| {
        m.inject(Injection::Slave(words));
        m.inject(Injection::Slave([0; 8]));
    });
    assert!(s.irq_asserted());
    let snapshot = handle.take_irq();
    assert!(!s.irq_asserted());
    let f = c.on_irq(&s, snapshot).unwrap().slave.unwrap();
    assert!(f.valid && f.info_valid() && f.device() && f.nonsecure() && !f.word_error());
    assert_eq!(f.words, words);
    assert_eq!(
        (f.control, f.opcode(), f.code(), f.size(), f.space()),
        (1, 5, 5, 4, 0x35)
    );
    assert_eq!((f.len1(), f.path(), f.extid()), (0x123, 0x1234, 0x2_cdef));
    assert_eq!((f.address(), f.user()), (0xbabe_ffff_ffff, 0x2_0000_0001));
    assert_eq!(c.last_fault(), Some(&f));
    s.with_device(|m, _| {
        assert_eq!(m.word(r::ERR_VALID), 0);
        assert_eq!(m.word(r::ERR_LOG), 0);
        m.inject(Injection::Slave([u32::MAX; 8]));
    });
    assert!(s.irq_asserted());
    assert_eq!(c.poll(&s).unwrap().slave.unwrap().user(), u64::MAX);
    assert_eq!(c.errors(), 2);
    assert_eq!(c.state(), State::Running);
}

#[test]
fn idle_denied_stalled_and_cancelled_can_retry() {
    let s = world();
    let mut c = Controller::new(Window::new(s.mmio(), TOP_BASE), s.mmio(), cfg()).unwrap();
    s.run(c.start(&s)).unwrap();
    s.with_device(|m, _| m.inject(Injection::Stuck));
    assert!(matches!(
        s.run_within(ms(20), c.stop(&s)),
        Some(Err(Error::Timeout {
            waiting_for: Wait::Idle,
            ..
        }))
    ));
    assert_eq!(c.state(), State::Quiescing);
    assert_eq!(s.run(c.start(&s)), Err(Invalid::State.into()));
    s.with_device(|m, _| {
        m.inject(Injection::Recover);
        m.inject(Injection::Deny);
    });
    assert_eq!(s.run(c.stop(&s)), Err(Fault::Denied.into()));
    assert_eq!(c.state(), State::Quiescing);
    s.with_device(|m, _| m.inject(Injection::Recover));
    assert!(s.run_within(us(5), c.stop(&s)).is_none());
    assert_eq!(c.state(), State::Quiescing);
    s.run(c.stop(&s)).unwrap();
    assert_eq!(c.state(), State::Stopped);
    assert_eq!(s.with_device(|m, _| m.requests()), 4);
}
#[test]
fn wake_timeout_bad_readback_and_removal() {
    let s = world();
    let mut bad = cfg();
    bad.timeouts = Timeouts {
        channel: Bound::new(ms(10), ms(0)),
    };
    assert!(matches!(
        Controller::new(Window::new(s.mmio(), TOP_BASE), s.mmio(), bad),
        Err(Error::Invalid(Invalid::Interval))
    ));
    let mut c = Controller::new(Window::new(s.mmio(), TOP_BASE), s.mmio(), cfg()).unwrap();
    s.with_device(|m, _| m.power(false));
    assert!(matches!(
        s.run_within(ms(20), c.start(&s)),
        Some(Err(Error::Timeout {
            waiting_for: Wait::Active,
            ..
        }))
    ));
    assert_eq!(c.capabilities(), None);
    s.run(c.stop(&s)).unwrap();
    s.with_device(|m, _| {
        assert_eq!(m.requests(), 0);
        m.power(true);
        m.inject(Injection::Discard);
    });
    assert_eq!(s.run(c.start(&s)), Err(Fault::Config(0).into()));
    assert_eq!(c.state(), State::Failed);
    s.with_device(|m, _| m.inject(Injection::Recover));
    s.run(c.start(&s)).unwrap();
    s.with_device(|m, _| m.vanish());
    assert_eq!(c.poll(&s), Err(Error::Gone));
    assert_eq!(c.state(), State::Gone);
    assert_eq!(s.run(c.start(&s)), Err(Error::Gone));
    assert_eq!(s.run(c.stop(&s)), Err(Error::Gone));
}

#[test]
fn tfe2_disables_are_ordered_and_require_live_top() {
    assert_eq!(
        (r::TFE2_DISABLE.offset, r::TFE2_PIXEL_DISABLE.offset),
        (0xfe8, 0xfe4)
    );
    for (tfe2_disable, pixel_disable, expected) in [
        (0, 0, Ok(Tfe2::Full)),
        (0, 1 << 23, Ok(Tfe2::RawOnly)),
        (1 << 31, 0, Ok(Tfe2::Disabled)),
        (2, u32::MAX, Ok(Tfe2::Disabled)),
        (0, u32::MAX, Err(Error::Gone)),
        (u32::MAX, 0, Err(Error::Gone)),
    ] {
        let s = Sim::new(
            CpasModel::new(ModelConfig {
                tfe2_disable,
                pixel_disable,
                ..ModelConfig::default()
            }),
            DMA_BASE,
        );
        let mut c = Controller::new(Window::new(s.mmio(), TOP_BASE), s.mmio(), cfg()).unwrap();
        assert_eq!(c.tfe2(), Err(Invalid::State.into()));
        assert_eq!(s.records().len(), 0);
        s.run(c.start(&s)).unwrap();
        assert_eq!(c.tfe2(), expected);
        s.run(c.stop(&s)).unwrap();
        assert_eq!(c.tfe2(), Err(Invalid::State.into()));
    }
    let s = world();
    let mut c = Controller::new(Window::new(s.mmio(), TOP_BASE), s.mmio(), cfg()).unwrap();
    s.run(c.start(&s)).unwrap();
    s.with_device(|m, _| m.vanish());
    assert_eq!(c.tfe2(), Err(Error::Gone));
    assert_eq!(s.run(c.stop(&s)), Err(Error::Gone));
    assert_eq!(c.tfe2(), Err(Error::Gone));
}
