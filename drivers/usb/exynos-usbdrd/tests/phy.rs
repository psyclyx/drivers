//! USB2 timing, combo boot and transition scenarios.
mod common;
use common::{PATCH, bring_up, check_stop, config, world, world_with};
use exynos_usbdrd::{
    Ack, Boot, Controller, Error, EusbTune, Fault, Invalid, Mux, Reference, Resource, Revision,
    State, UsbTune, Wait,
    regs::{blk as b, combo as c, debug as d, eusb as e, link as l, tca as t},
};
use exynos_usbdrd_model::{
    BLK, COMBO, DEBUG, EUSB, Fault as F, LINK, ModelConfig, TCA, resources, windows,
};
use hw::{
    Instant,
    testing::ZeroMmio,
    time::{ms, us},
};
use usb_pd::typec::Orientation;

#[test]
fn usb2_boot_role_and_reset() {
    let (s, mut p) = world();
    assert_eq!(p.state(), State::Attached);
    let mut votes = resources(&s);
    s.run(p.start(&s, Orientation::Cc1, false, &mut votes))
        .unwrap();
    assert_eq!(p.mux(), Mux::None);
    assert_eq!(s.now(), Instant::ZERO + us(4558));
    s.with_device(|m, _| {
        assert_eq!(m.get(EUSB, e::RST_CTRL), 2);
        assert_eq!(m.get(EUSB, e::CMN_CTRL) & 0x471, 0x401);
        assert_eq!(m.get(EUSB, e::PLLCFG0), 368 << 8);
        assert_eq!(m.get(EUSB, e::PLLCFG1), 0);
        assert_eq!(m.get(EUSB, e::TXTUNE), 0xc251);
        assert_eq!(m.get(EUSB, e::RXTUNE), 0x510);
        assert_eq!(m.get(BLK, b::LINKCTRL) & 0x7_0000, 0x5_0000);
        assert_eq!(m.get(BLK, b::UTMI_CTRL) & 3, 3);
        m.set(BLK, b::HSP_MISC, 1 << 12);
        m.set(BLK, b::LINK_DEBUG_L, 3);
        m.set(BLK, b::LINK_DEBUG_H, 7);
        m.set(DEBUG, d::PHY_CR_XCVR0_DIG_CTL_EUSB_STATE_JMP_DBG_OUT, 0xac);
    });
    p.set_pullup(false).unwrap();
    p.monitor_lines(true).unwrap();
    assert_eq!(p.lines(), Ok((true, false)));
    assert_eq!(p.eusb_state(), Ok(12));
    assert_eq!(p.logic_trace(), Ok((7 << 32) | 3));
    p.monitor_lines(false).unwrap();
    s.run(p.reset_eusb(&s)).unwrap();
    s.with_device(|m, _| assert_eq!(m.get(BLK, b::UTMI_CTRL) & 3, 0));
    p.set_pullup(true).unwrap();
    check_stop(&s, &mut p);
    assert_eq!(p.state(), State::Stopped);
    s.with_device(|m, _| {
        assert_eq!(m.get(EUSB, e::CMN_CTRL) & 1, 0);
        assert_eq!(m.get(EUSB, e::TESTSE) & 64, 64);
    });
}

#[test]
fn reference_clocks_and_bias_revisions() {
    for (reference, select, feedback, input) in [
        (Reference::Mhz19_2, 0, 368, 0),
        (Reference::Mhz20, 1, 352, 0),
        (Reference::Mhz24, 2, 288, 0),
        (Reference::Mhz26, 3, 263, 0),
        (Reference::Mhz48, 2, 288, 1),
    ] {
        for revision in [Revision::V700, Revision::V701, Revision::V702] {
            let mut cfg = config();
            cfg.reference = reference;
            cfg.revision = revision;
            let (s, mut p) = world_with(&cfg, ModelConfig::default());
            s.run(p.start(&s, Orientation::Cc1, false, &mut resources(&s)))
                .unwrap();
            s.with_device(|m, _| {
                let bias = if revision == Revision::V700 { 3 } else { 0 };
                let advanced = revision == Revision::V702
                    && matches!(reference, Reference::Mhz19_2 | Reference::Mhz26);
                let (extra, prop) = if advanced {
                    (0x0420_0000, if select == 3 { 7 } else { 8 })
                } else {
                    (0, 0)
                };
                assert_eq!(m.get(EUSB, e::CMN_CTRL) & 0x70, select << 4);
                assert_eq!(m.get(EUSB, e::PLLCFG0), extra | (feedback << 8) | bias);
                assert_eq!(m.get(EUSB, e::PLLCFG1), (input << 8) | prop);
            });
            check_stop(&s, &mut p);
        }
    }
}

#[test]
fn combo_orientation_and_lcsr_override() {
    for (port, tx, rx, flip) in [
        (Orientation::Cc1, 0, 0x100, 0),
        (Orientation::Cc2, 0x300, 0x200, 4),
    ] {
        let (s, mut p) = world();
        s.with_device(|m, _| {
            m.set(TCA, t::INTR_STS, 0x101);
            m.set(TCA, t::INTR_EN, 0x100);
            m.set(LINK, l::LCSR_TX_DEEMPH, 1 << 30);
        });
        let mut vote = resources(&s);
        s.run(p.start(&s, port, true, &mut vote)).unwrap();
        assert_eq!(p.state(), State::Running);
        assert_eq!(p.firmware_id(), Some(0x1234));
        assert_eq!(p.mux(), Mux::Usb);
        s.with_device(|m, _| {
            assert_eq!(m.get(COMBO, c::PHY_SRAM_CON) & 7, 6);
            assert_eq!(m.get(COMBO, c::TCA_CONFIG) & 4, flip);
            assert_eq!(m.get(TCA, t::GEN_STATUS) & 7, 1 | flip);
            assert_eq!(m.get(TCA, t::INTR_STS), 0x100);
            assert_eq!(m.get(TCA, t::INTR_EN), 0x100);
            assert_eq!(
                m.get(LINK, l::LCSR_TX_DEEMPH),
                (1 << 30) | 3 | (37 << 6) | (2 << 12)
            );
            assert_eq!(m.get(LINK, l::LCSR_TX_DEEMPH.at(2, 4)), 0x8d80);
            assert_eq!(m.cr(0x301d + rx) & 0xff, 0xb7);
            assert_eq!(m.cr(0x301e + rx), 12 << 8);
            assert_eq!(m.cr(0x1002 + tx), 0x400 | (40 << 4));
            assert_eq!(m.cr(0x1003 + tx), 0x2041 | (7 << 7));
            assert_eq!(m.cr(0x10f0 + rx), 0xfff7);
            assert_eq!(m.cr(0x301a + tx), 0xba);
            assert_eq!(m.cr(0x301a + rx), 0xba);
            assert_eq!(m.cr(0x1029), 777);
            assert_eq!(m.cr(0x22), 0xc0);
            assert_eq!(m.writes()[0], (0x31c5, 0x8000));
            assert_eq!(m.writes()[21], (0x2037, 0x0200));
            assert_eq!(m.writes()[22], (PATCH[0].address, PATCH[0].data));
        });
        s.run(p.retune_usb(&s)).unwrap();
        s.run(p.low_power(&s, true)).unwrap();
        s.with_device(|m, _| assert_eq!(m.get(TCA, t::TCPC) & 15, 9));
        s.run(p.low_power(&s, false)).unwrap();
        check_stop(&s, &mut p);
    }
}

#[test]
fn late_rom_pipe_power_cycle_and_slow_calibration() {
    let mut cfg = config();
    cfg.boot = Boot::Rom;
    let model = ModelConfig {
        sram: 15,
        calibration: us(280),
        ..ModelConfig::default()
    };
    let (s, mut p) = world_with(&cfg, model);
    let mut vote = resources(&s);
    s.run(p.start(&s, Orientation::Cc2, false, &mut vote))
        .unwrap();
    for _ in 0..2 {
        s.run(p.enable_pipe(&s, &mut vote)).unwrap();
        s.with_device(|m, _| {
            assert_eq!(m.get(COMBO, c::PHY_SRAM_CON) & 7, 5);
            assert_eq!(m.get(COMBO, c::TCA_CONFIG) & 4, 4);
            assert_eq!(m.cr(PATCH[1].address), 0);
        });
        s.run(p.disable_pipe(&s, &mut vote)).unwrap();
        assert_eq!(p.mux(), Mux::None);
        assert_eq!(p.firmware_id(), None);
    }
    check_stop(&s, &mut p);
}

#[test]
fn bounded_handshakes_and_retry() {
    for (fault, label) in [
        (F::Sram, Wait::Sram),
        (F::Idle, Wait::CrIdle),
        (F::Patch, Wait::Patch),
        (F::NoAck(0x313e), Wait::CrAck),
        (F::NoAck(0x22), Wait::CrAck),
        (F::Calibration, Wait::Rx),
        (F::Crossbar, Wait::Crossbar),
    ] {
        let (s, mut p) = world();
        s.with_device(|m, _| m.inject(fault));
        let r = s
            .run_within(
                ms(20),
                p.start(&s, Orientation::Cc1, true, &mut resources(&s)),
            )
            .expect("bounded");
        assert!(
            matches!(r,Err(Error::Timeout{waiting_for,..})if waiting_for==label),
            "{fault:?} {r:?}"
        );
        assert_eq!(p.state(), State::Failed);
        s.with_device(|m, _| {
            assert_eq!(m.votes(), 0);
            m.clear();
        });
        check_stop(&s, &mut p);
        bring_up(&s, &mut p);
        check_stop(&s, &mut p);
    }
}

#[test]
fn patch_ack_depends_on_revision() {
    for ack in [Ack::Required, Ack::Posted] {
        let mut cfg = config();
        cfg.boot = Boot::Ram { patch: PATCH, ack };
        let (s, mut p) = world_with(&cfg, ModelConfig::default());
        s.with_device(|m, _| m.inject(F::NoAck(PATCH[0].address)));
        let result = s.run(p.start(&s, Orientation::Cc2, true, &mut resources(&s)));
        if ack == Ack::Required {
            assert!(matches!(
                result,
                Err(Error::Timeout {
                    waiting_for: Wait::CrAck,
                    ..
                })
            ));
        } else {
            result.unwrap();
        }
        check_stop(&s, &mut p);
    }
}

#[test]
fn crossbar_timeout_event_and_unrelated_events() {
    let (s, mut p) = world();
    s.with_device(|m, _| {
        m.set(TCA, t::INTR_STS, 0x100);
        m.inject(F::Timeout);
    });
    assert_eq!(
        s.run(p.start(&s, Orientation::Cc2, true, &mut resources(&s))),
        Err(Fault::Crossbar.into())
    );
    s.with_device(|m, _| {
        assert_eq!(m.get(TCA, t::INTR_STS), 0x100);
        assert_eq!(m.get(TCA, t::INTR_EN), 0);
    });
    check_stop(&s, &mut p);
}

#[test]
fn resource_failure_prefix_and_retry() {
    for res in [
        Resource::Repeater,
        Resource::Utmi,
        Resource::Clocks,
        Resource::ClockMux,
        Resource::Pipe,
    ] {
        let (s, mut p) = world();
        let mut vote = resources(&s);
        s.with_device(|m, _| m.inject(F::Refuse(res, true)));
        let r = s.run(p.start(&s, Orientation::Cc1, true, &mut vote));
        assert_eq!(
            r,
            Err(Fault::Resource {
                resource: res,
                enable: true
            }
            .into())
        );
        s.with_device(|m, _| assert_eq!(m.votes(), 0));
        check_stop(&s, &mut p);
        bring_up(&s, &mut p);
        s.with_device(|m, _| m.inject(F::Refuse(res, false)));
        assert_eq!(
            s.run(p.stop(&s, &mut vote)),
            Err(Fault::Resource {
                resource: res,
                enable: false
            }
            .into())
        );
        assert_eq!(p.state(), State::Failed);
        check_stop(&s, &mut p);
    }
}

#[test]
fn invalid_tuning_and_patch_no_io() {
    let attach = |cfg| Controller::new(windows(ZeroMmio), cfg).err();
    let mut cfg = config();
    cfg.eusb = &[EusbTune::Pre(8)];
    assert_eq!(attach(cfg), Some(Invalid::Tune.into()));
    cfg.eusb = &[];
    cfg.usb = &[UsbTune::Detect(1024)];
    assert_eq!(attach(cfg), Some(Invalid::Tune.into()));
    cfg.usb = &[];
    cfg.boot = Boot::Ram {
        patch: &[],
        ack: Ack::Required,
    };
    assert_eq!(attach(cfg), Some(Invalid::Patch.into()));
    cfg.boot = Boot::Rom;
    cfg.timeouts.tx.poll = us(0);
    assert_eq!(attach(cfg), Some(Invalid::Poll.into()));
}
