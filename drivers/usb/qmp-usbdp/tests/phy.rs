//! USB PCS, external DP handoff, display link and failure paths.
mod common;
use common::{ROUTE, SCRIPT, bring_up, config, world, world_with};
use hw::{Mmio, Reg, time::us};
use probe::{
    fault::{DropWrites, Faulty, FaultyHal},
    query,
};
use qmp_usbdp::{
    Config, Controller, Error, Fault, Invalid, Irq, Level, Mode, Orientation, Rate, Resource,
    Route, State, Unsupported, UsbProgram, Wait, Wake, Write, regs as r,
};
use qmp_usbdp_model::{Fault as Inject, ModelConfig, resources};

#[test]
fn usb_program_never_reaches_common_or_dp() {
    let (s, _) = world();
    for offset in [
        0,
        0x1002,
        0x1a0c,
        0x1c00,
        0x1cd8,
        0x1d74,
        0x2000,
        0x2a00,
        usize::MAX,
    ] {
        let entry = Write {
            reg: Reg::new(offset),
            value: 1,
            delay: us(3),
        };
        let script = [entry];
        assert!(matches!(
            Controller::new(s.mmio(), Config::new(&script)),
            Err(Error::Invalid(Invalid::Register(_)))
        ));
    }
    assert_eq!(s.records(), []);
}

#[test]
fn both_v3_banks_are_programmed_before_start_and_patches_win() {
    let cfg = Config {
        program: UsbProgram::V3(SCRIPT),
        ..Config::V3
    };
    let (s, mut p) = world_with(cfg, ModelConfig::default());
    let mut set = resources(&s);
    let h = FaultyHal::new(&s).early_sleeps(2);
    s.run(p.start(
        &h,
        &mut set,
        Route {
            mode: Mode::Usb,
            ..ROUTE
        },
    ))
    .unwrap();
    assert!(s.now().as_nanos() >= 30_000);
    let m = s.mmio();
    for lane in 0..2 {
        assert_eq!(m.read(r::TX_HIGHZ_DRVR_EN.at(lane, 0x400)), 0x10);
        assert_eq!(m.read(r::RX_RX_EQU_ADAPTOR_CNTRL3.at(lane, 0x400)), 0x4e);
    }
    assert_eq!(m.read(r::COM_PLL_IVCO), 0x1a);
    assert_eq!(m.read(r::PCS_REFGEN_REQ_CONFIG1), 0x47);
    assert_eq!(m.read(r::DP_COM_RESET_OVRD_CTRL), 3);
    assert_eq!(m.read(r::DP_COM_TYPEC_CTRL), 3);
    let trace = s.trace();
    assert_eq!(query::count_writes(&trace, r::DP_PHY_PD_CTL.offset), 0);
    assert_eq!(
        query::writes(&trace, r::COM_PLL_IVCO.offset)
            .map(|(_, v)| v)
            .collect::<Vec<_>>(),
        [7, 0x1a]
    );
    s.run(p.stop(&s, &mut set)).unwrap();
    s.with_device(|m, _| assert_eq!(m.violations(), 0));
}

#[test]
fn an_external_dp_session_never_sees_global_reset_or_mux_writes() {
    for orientation in [Orientation::Normal, Orientation::Reverse] {
        let cfg = ModelConfig {
            external: Some(Orientation::Normal),
            ..ModelConfig::default()
        };
        let (s, mut p) = world_with(config(), cfg);
        let mut set = resources(&s);
        let result = s.run(p.start(
            &s,
            &mut set,
            Route {
                mode: Mode::ExternalDp,
                orientation,
            },
        ));
        if orientation == Orientation::Normal {
            result.unwrap();
            assert_eq!(p.calibrate_aux(), Err(Error::Invalid(Invalid::State)));
            s.run(p.suspend(&s, &mut set, Wake::Receiver)).unwrap();
            s.run(p.resume(&s, &mut set)).unwrap();
        } else {
            assert_eq!(result, Err(Error::Unsupported(Unsupported::Route)));
        }
        s.run(p.stop(&s, &mut set)).unwrap();
        s.with_device(|m, _| {
            assert!(!m.history().iter().any(|(r, _)| *r == Resource::GlobalReset));
            assert_eq!(m.violations(), 0);
            assert_eq!(m.votes(), []);
        });
    }
}

#[test]
fn wake_latches_and_clock_gating() {
    let (s, mut p) = world();
    bring_up(&s, &mut p);
    let mut set = resources(&s);
    for wake in [Wake::SuperSpeed, Wake::Receiver, Wake::HostIdle] {
        s.run(p.suspend(&s, &mut set, wake)).unwrap();
        s.with_device(|m, _| {
            assert_eq!(m.votes(), [Resource::Vdd, Resource::Core]);
            m.wake(true);
        });
        assert_eq!(s.irq_asserted(), wake == Wake::SuperSpeed);
        s.with_device(|m, _| m.wake(false));
        assert_eq!(s.irq_asserted(), wake != Wake::HostIdle);
        let irq = s.run(p.resume(&s, &mut set)).unwrap();
        assert_eq!(
            irq,
            Irq(match wake {
                Wake::SuperSpeed => 3,
                Wake::Receiver => 1,
                Wake::HostIdle => 0,
            })
        );
        assert!(!s.irq_asserted());
        assert!(p.usb_ready().unwrap());
    }
    s.with_device(|m, _| assert_eq!(m.violations(), 0));
}

#[test]
fn live_dp_keeps_clocks_while_usb_sleeps() {
    let (s, mut p) = world();
    let mut set = resources(&s);
    bring_up(&s, &mut p);
    let irq = p.irq_handle();
    let before = s.trace();
    let bad = s.run(p.start_dp(&s, &mut set, Rate::Rbr, &[Level::default(); 4]));
    assert_eq!(bad, Err(Error::Invalid(Invalid::Lanes(4))));
    assert_eq!(s.trace(), before);
    let link = s
        .run(p.start_dp(&s, &mut set, Rate::Hbr, &[Level::default(); 2]))
        .unwrap();
    s.run(p.suspend(&s, &mut set, Wake::SuperSpeed)).unwrap();
    assert_eq!(p.link(), Some(link));
    s.with_device(|m, _| {
        assert_eq!(m.votes().len(), 9);
        assert_eq!(m.clocks(), Some(Rate::Hbr.clocks()));
        m.wake(true);
    });
    assert_eq!(irq.take_irq(), Ok(Irq(2)));
    assert!(!s.irq_asserted());
    assert_eq!(
        p.train(&[Level::default()]),
        Err(Error::Invalid(Invalid::Lanes(1)))
    );
    let before = s.trace();
    let invalid = [Level { swing: 2, pre: 0 }, Level { swing: 0, pre: 2 }];
    assert_eq!(p.train(&invalid), Err(Error::Invalid(Invalid::Drive)));
    assert_eq!(s.trace(), before);
    let drive = p
        .train(&[Level { swing: 1, pre: 0 }, Level { swing: 0, pre: 2 }])
        .unwrap();
    assert_eq!((drive.voltage, drive.emphasis), (0x3f, 0x32));
    for lane in 0..2 {
        assert_eq!(s.mmio().read(r::DP_TX_TX_DRV_LVL.at(lane, 0x400)), 0x3f);
        assert_eq!(
            s.mmio().read(r::DP_TX_TX_EMP_POST1_LVL.at(lane, 0x400)),
            0x32
        );
    }
    s.run(p.resume(&s, &mut set)).unwrap();
    s.run(p.stop_dp(&s, &mut set)).unwrap();
    assert!(p.usb_ready().unwrap());
    s.run(p.stop(&s, &mut set)).unwrap();
    s.with_device(|m, _| assert_eq!(m.violations(), 0));
}

#[test]
fn dp_only_all_rates_and_lane_counts_in_both_orientations() {
    for orientation in [Orientation::Normal, Orientation::Reverse] {
        let (s, mut p) = world();
        let mut set = resources(&s);
        let route = Route {
            mode: Mode::Dp,
            orientation,
        };
        s.run(p.start(&s, &mut set, route)).unwrap();
        assert_eq!(p.usb_ready(), Err(Error::Invalid(Invalid::State)));
        assert_eq!(
            query::count_writes(&s.trace(), r::PCS_START_CONTROL.offset),
            0
        );
        for next in [0x23, 0x1d, 0x13, 0x23] {
            assert_eq!(p.calibrate_aux().unwrap(), next);
        }
        for rate in [Rate::Rbr, Rate::Hbr, Rate::Hbr2, Rate::Hbr3] {
            for lanes in [1usize, 2, 4] {
                let levels = [Level::default(); 4];
                let link = s
                    .run(p.start_dp(&s, &mut set, rate, &levels[..lanes]))
                    .unwrap();
                assert_eq!(link.rate, rate);
                assert_eq!(usize::from(link.lanes), lanes);
                let m = s.mmio();
                let reverse = orientation == Orientation::Reverse;
                let active = if lanes == 4 {
                    0x18
                } else if reverse {
                    8
                } else {
                    16
                };
                assert_eq!(m.read(r::DP_PHY_PD_CTL) & 0x18, active);
                assert_eq!(m.read(r::DP_PHY_MODE), if reverse { 0x4c } else { 0x5c });
                assert_eq!(
                    m.read(r::DP_TX_HIGHZ_DRVR_EN),
                    if lanes == 1 { 0x13 } else { 0x10 }
                );
                s.run(p.stop_dp(&s, &mut set)).unwrap();
                s.with_device(|m, _| {
                    assert_eq!(m.violations(), 0);
                    assert_eq!(m.clocks(), None);
                });
            }
        }
    }
}

#[test]
fn failed_dp_pll_or_port_leaves_usb_available_for_retry() {
    for (fault, label) in [
        (Inject::PllStuck, Wait::DpPll),
        (Inject::DpStuck, Wait::DpReady),
        (Inject::DpRelock, Wait::DpReady),
    ] {
        let (s, mut p) = world();
        let mut set = resources(&s);
        bring_up(&s, &mut p);
        s.with_device(|m, _| m.inject(fault));
        let result = s.run(p.start_dp(&s, &mut set, Rate::Hbr2, &[Level::default(); 2]));
        assert!(matches!(result,Err(Error::Timeout{waiting_for,..}) if waiting_for==label));
        assert!(p.usb_ready().unwrap());
        assert_eq!(p.link(), None);
        s.with_device(|m, _| {
            assert_eq!(m.clocks(), None);
            m.clear_faults();
        });
        s.run(p.start_dp(&s, &mut set, Rate::Rbr, &[Level::default()]))
            .unwrap();
        s.run(p.stop(&s, &mut set)).unwrap();
        s.with_device(|m, _| assert_eq!(m.violations(), 0));
    }
}

#[test]
fn a_stuck_usb_or_lost_mode_write_unwinds_the_resources() {
    let (s, mut p) = world();
    let mut set = resources(&s);
    s.with_device(|m, _| m.inject(Inject::UsbStuck));
    let result = s.run(p.start(&s, &mut set, ROUTE));
    assert!(matches!(
        result,
        Err(Error::Timeout {
            waiting_for: Wait::Usb,
            ..
        })
    ));
    assert_eq!(p.state(), State::Failed);
    s.with_device(|m, _| {
        assert_eq!(m.votes(), []);
        m.clear_faults();
    });
    let mmio = Faulty::new(
        s.mmio(),
        DropWrites {
            offset: r::DP_COM_TYPEC_CTRL.offset,
        },
    );
    let mut dropped = Controller::new(mmio, config()).unwrap();
    let result = s.run(dropped.start(&s, &mut set, ROUTE));
    assert!(matches!(result, Err(Error::Device(Fault::Readback { .. }))));
    s.with_device(|m, _| assert_eq!(m.votes(), []));
}

#[test]
fn power_failure_is_retryable_at_each_transition() {
    let (s, mut p) = world();
    let mut set = resources(&s);
    bring_up(&s, &mut p);
    s.run(p.start_dp(&s, &mut set, Rate::Rbr, &[Level::default()]))
        .unwrap();
    s.run(p.stop(&s, &mut set)).unwrap();
    for (resource, enable) in s.with_device(|m, _| m.history().to_vec()) {
        let (s, mut p) = world();
        let mut set = resources(&s);
        s.with_device(|m, _| m.inject(Inject::Refuse(resource, enable)));
        let result = s.run(async {
            p.start(&s, &mut set, ROUTE).await?;
            p.start_dp(&s, &mut set, Rate::Rbr, &[Level::default()])
                .await?;
            p.stop(&s, &mut set).await
        });
        assert_eq!(
            result,
            Err(Error::Device(Fault::Resource { resource, enable }))
        );
        s.run(p.stop(&s, &mut set)).unwrap();
        s.with_device(|m, _| {
            assert_eq!(m.votes(), []);
            assert_eq!(m.clocks(), None);
            assert_eq!(m.violations(), 0);
        });
    }
}

#[test]
fn vendor_combo_mux_leaves_the_dp_banks_untouched() {
    let (s, mut phy) = world();
    let mut set = resources(&s);
    s.run(phy.start(
        &s,
        &mut set,
        Route {
            mode: Mode::UsbCombo,
            ..ROUTE
        },
    ))
    .unwrap();
    assert_eq!(s.mmio().read(r::DP_COM_PHY_MODE_CTRL), 3);
    assert_eq!(s.mmio().read(r::DP_COM_RESET_OVRD_CTRL), 0);
    assert_eq!(phy.calibrate_aux(), Err(Error::Invalid(Invalid::State)));
    s.run(phy.stop(&s, &mut set)).unwrap();
    let t = s.trace();
    assert_eq!(
        query::writes(&t, r::DP_COM_PHY_MODE_CTRL.offset)
            .map(|(_, v)| v)
            .collect::<Vec<_>>(),
        [3, 1]
    );
    assert_eq!(query::count_writes(&t, r::DP_PHY_PD_CTL.offset), 0);
    s.with_device(|m, _| assert_eq!(m.violations(), 0));
}
