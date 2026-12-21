//! Startup, serial links, CSPL playback, protection and power management.
mod common;
use cirrus_dsp::{Algorithm, Coefficients, Firmware, Register, Space, Transport};
use cirrus_dsp_model::image::{ROOT, Tuning};
use common::{bring_up, config, image, reg, world, world_with};
use cs35l41::{
    Controller, Error, Fault, FirmwareState, Invalid, Level, Output, Sharing, SpiPort, State,
    Unsupported, Wait,
    ctrl::{Gate, Pad},
    dsp::Control,
    irq,
    ramp::Ramp,
    regs,
};
use cs35l41_model::{CLIENT, Fault as Inject, LEVEL, ModelConfig, STREAM, target};
use hw::time::ms;

#[test]
fn revisions_and_otp_maps() {
    for revision in [0xa0, 0xb0, 0xb2] {
        for otp in [1, 2, 3, 6, 8] {
            let (s, mut io, mut ctrl) = world_with(ModelConfig {
                revision,
                otp,
                ..ModelConfig::default()
            });
            let found = s.run(ctrl.start(&mut io, &s)).unwrap();
            assert_eq!(found.revision as u32, revision);
            assert_eq!(ctrl.state(), State::Ready);
            assert_eq!(reg(&s, regs::TEST_3854) == 0x0518_0240, revision == 0xa0);
            assert_eq!(reg(&s, regs::TEST_2084), 0x002f_1aa3);
            assert_eq!(reg(&s, regs::DSP1_RX7_SRC), 0x3a);
            assert_eq!(reg(&s, regs::DSP1_RX1_RATE.at(7, 8)), 1);
            assert_eq!(reg(&s, regs::BSTCVRT_COEFF), 0x6632);
            assert_eq!(reg(&s, regs::BSTCVRT_SLOPE_LBST), 0x3b02);
            assert_eq!(reg(&s, regs::BSTCVRT_PEAK_CUR), 49);
            assert_eq!(reg(&s, regs::BSTCVRT_VCTRL1), 111);
            assert_eq!(
                reg(&s, Register::new(0x0001_7044)),
                reg(&s, regs::OTP_MEM0.at(23, 4)) >> 8
            );
            s.with_device(|amp, _| {
                assert_eq!(amp.device.violations, 0);
                assert!(!amp.device.unlocked());
            });
        }
    }
}

#[test]
fn identity_before_any_write() {
    for (raw, error) in [
        (
            ModelConfig {
                id: 9,
                ..ModelConfig::default()
            },
            Error::Unsupported(Unsupported::Device(9)),
        ),
        (
            ModelConfig {
                revision: 0x90,
                ..ModelConfig::default()
            },
            Error::Unsupported(Unsupported::Revision(0x90)),
        ),
        (
            ModelConfig {
                otp: 5,
                ..ModelConfig::default()
            },
            Error::Unsupported(Unsupported::Otp(5)),
        ),
    ] {
        let (s, mut io, mut ctrl) = world_with(raw);
        assert_eq!(s.run(ctrl.start(&mut io, &s)), Err(error));
        assert_eq!(ctrl.state(), State::Failed);
        s.with_device(|d, _| assert_eq!(d.device.mem.writes, []));
    }
}
#[test]
fn fault_before_playback() {
    for fault in [
        Inject::BootHang,
        Inject::Otp,
        Inject::Drop(regs::BSTCVRT_PEAK_CUR),
        Inject::Drop(Register::new(0x2030)),
    ] {
        let (s, mut io, mut ctrl) = world();
        s.with_device(|d, _| d.device.inject(fault));
        let err = s
            .run_within(ms(200), ctrl.start(&mut io, &s))
            .expect("hung")
            .unwrap_err();
        match fault {
            Inject::BootHang => assert!(matches!(
                err,
                Error::Timeout {
                    waiting_for: Wait::Otp,
                    ..
                }
            )),
            Inject::Otp => assert_eq!(err, Error::Device(Fault::Otp)),
            Inject::Drop(r) => assert_eq!(err, Error::Device(Fault::Readback(r.offset))),
            _ => unreachable!(),
        }
        s.with_device(|amp, _| assert!(!amp.device.unlocked() && !amp.device.audible()));
    }
}

#[test]
fn direct_and_monitor_streams() {
    let (s, mut io, mut ctrl) = bring_up();
    assert_eq!(reg(&s, regs::SP_FORMAT), 0x2020_0200);
    assert_eq!(reg(&s, regs::SP_FRAME_RX_SLOT) & 0x3f3f, 1);
    assert_eq!(reg(&s, regs::SP_FRAME_TX_SLOT), 0x100);
    assert_eq!(reg(&s, regs::SP_RX_WL), 24);
    assert_eq!(reg(&s, regs::PLL_CLK_CTRL), 0x430);
    assert_eq!(reg(&s, regs::TST_FS_MON0), 0x0002_c01c);
    s.run(ctrl.wait_lock(&mut io, &s)).unwrap();
    assert_eq!(
        s.run(ctrl.play(&mut io, &s, Output::Protected, LEVEL)),
        Err(Error::Invalid(Invalid::Route))
    );
    s.run(ctrl.play(&mut io, &s, Output::Direct, LEVEL))
        .unwrap();
    s.with_device(|d, _| assert!(d.device.audible()));
    assert_eq!(reg(&s, regs::SP_ENABLES), 0x0003_0003);
    assert_eq!(reg(&s, regs::DAC_PCM1_SRC), 8);
    s.run(ctrl.mute(&mut io, &s, true)).unwrap();
    s.with_device(|d, _| assert!(!d.device.audible()));
    s.run(ctrl.mute(&mut io, &s, false)).unwrap();
    s.run(ctrl.volume(
        &mut io,
        &s,
        cs35l41::Level {
            volume: None,
            gain: 0,
        },
    ))
    .unwrap();
    assert_eq!(reg(&s, regs::AMP_DIG_VOL_CTRL) & 0x3ff8, 0x2678);
    s.run(ctrl.stop(&mut io, &s)).unwrap();
    assert_eq!(reg(&s, regs::SP_ENABLES), 0);
    assert_eq!(ctrl.state(), State::Configured);
    s.run(ctrl.play(&mut io, &s, Output::Monitor, LEVEL))
        .unwrap();
    assert_eq!(reg(&s, regs::PWR_CTRL2) & 0x3001, 0x3000);
    assert_eq!(
        s.run(ctrl.mute(&mut io, &s, false)),
        Err(Error::Invalid(Invalid::Route))
    );
    s.run(ctrl.shutdown(&mut io, &s)).unwrap();
    assert_eq!(ctrl.state(), State::Stopped);
}

#[test]
fn timeouts_and_readback() {
    let (s, mut io, mut ctrl) = world();
    s.with_device(|d, _| d.device.inject(Inject::Clock));
    s.run(ctrl.start(&mut io, &s)).unwrap();
    s.run(ctrl.configure(&mut io, &s, STREAM)).unwrap();
    assert!(matches!(
        s.run(ctrl.wait_lock(&mut io, &s)),
        Err(Error::Timeout {
            waiting_for: Wait::Lock,
            ..
        })
    ));
    s.with_device(|d, _| d.device.inject(Inject::PowerDown));
    s.run(ctrl.play(&mut io, &s, Output::Direct, LEVEL))
        .unwrap();
    assert!(matches!(
        s.run(ctrl.stop(&mut io, &s)),
        Err(Error::Timeout {
            waiting_for: Wait::PowerDown,
            ..
        })
    ));
    assert_eq!(ctrl.state(), State::Failed);
    let (s, mut io, mut ctrl) = world();
    s.run(ctrl.start(&mut io, &s)).unwrap();
    s.with_device(|d, _| d.device.inject(Inject::Drop(regs::SP_FORMAT)));
    assert_eq!(
        s.run(ctrl.configure(&mut io, &s, STREAM)),
        Err(Error::Device(Fault::Readback(regs::SP_FORMAT.offset)))
    );
}

#[test]
fn protected_playback_and_retune() {
    let (s, mut io, mut ctrl) = bring_up();
    let mut storage = [Algorithm::EMPTY; 1];
    let bytes = image();
    let fw = Firmware::parse(&bytes).unwrap();
    let mut file = Tuning::new(ROOT.version);
    file.add(ROOT, Space::X, 8, &0x1234u32.to_be_bytes());
    let bytes = file.bytes();
    let tuning = Coefficients::parse(&bytes).unwrap();
    let dir = s
        .run(ctrl.boot_dsp(&mut io, &s, fw, &[tuning], &mut storage))
        .unwrap();
    assert_eq!(ctrl.firmware(), Some(ROOT));
    assert_eq!(
        s.run(ctrl.firmware_state(&mut io, &s)),
        Ok(FirmwareState::Paused)
    );
    assert_eq!(reg(&s, regs::DSP1_MPU_LOCK_CONFIG), 0);
    for bank in 0..4 {
        let reg0 = regs::DSP1_MPU_XM_ACCESS0.at(bank, 24);
        assert_eq!(reg(&s, reg0), u32::MAX);
        assert_eq!(reg(&s, reg0.at(4, 4)), 0);
        assert_eq!(reg(&s, reg0.at(5, 4)), u32::MAX);
    }
    let cal = Control {
        algorithm: ROOT.id,
        space: Space::X,
        name: b"CAL",
        firmware: fw,
    };
    let mut data = [0; 4];
    s.run(ctrl.read_control(&mut io, &s, dir, cal, &mut data))
        .unwrap();
    assert_eq!(data, 0x1234u32.to_be_bytes());
    assert_eq!(
        s.run(ctrl.write_control(&mut io, &s, dir, cal, &[42])),
        Err(Error::Invalid(Invalid::Control))
    );
    s.run(ctrl.write_control(&mut io, &s, dir, cal, &[0, 0, 0, 42]))
        .unwrap();
    s.run(ctrl.play(&mut io, &s, Output::Protected, LEVEL))
        .unwrap();
    assert_eq!(reg(&s, regs::DSP_MBOX_2), 0);
    assert_eq!(reg(&s, regs::DAC_PCM1_SRC), 0x32);
    assert_eq!(
        s.run(ctrl.retune(&mut io, &s, dir, tuning)),
        Err(Error::Invalid(Invalid::State))
    );
    s.run(ctrl.stop(&mut io, &s)).unwrap();
    s.run(ctrl.retune(&mut io, &s, dir, tuning)).unwrap();
    s.run(ctrl.read_control(&mut io, &s, dir, cal, &mut data))
        .unwrap();
    assert_eq!(data, 0x1234u32.to_be_bytes());
    s.run(ctrl.shutdown(&mut io, &s)).unwrap();
    assert_eq!(reg(&s, regs::DSP1_CCM_CORE_CTRL) & 1, 0);
}
#[test]
fn hibernate_and_wake() {
    let (s, mut io, mut ctrl) = bring_up();
    assert_eq!(
        s.run(ctrl.hibernate(&mut io, &s)),
        Err(Error::Unsupported(Unsupported::Hibernate))
    );
    let mut storage = [Algorithm::EMPTY; 1];
    let bytes = image();
    let fw = Firmware::parse(&bytes).unwrap();
    s.run(ctrl.boot_dsp(&mut io, &s, fw, &[], &mut storage))
        .unwrap();
    s.run(ctrl.dsp_inputs(
        &mut io,
        &s,
        [cs35l41::Source::Rx2, cs35l41::Source::Voltage],
    ))
    .unwrap();
    assert_eq!(s.run(ctrl.peak_limit(&mut io, &s, 1574)), Ok(1550));
    let regs = [
        regs::SP_RATE_CTRL,
        regs::BSTCVRT_PEAK_CUR,
        regs::DSP1_RX1_SRC,
        regs::DSP1_RX2_SRC,
        regs::SP_FORMAT,
        regs::SP_FRAME_RX_SLOT,
        regs::PLL_CLK_CTRL,
        Register::new(0x208c),
        regs::BSTCVRT_COEFF,
    ];
    let saved = regs.map(|r| reg(&s, r));
    s.run(ctrl.hibernate(&mut io, &s)).unwrap();
    assert_eq!(ctrl.state(), State::Sleeping);
    assert_eq!(regs.map(|r| reg(&s, r)), [0; 9]);
    s.with_device(|d, _| d.device.inject(Inject::Wake(12)));
    s.run(ctrl.wake(&mut io, &s)).unwrap();
    assert_eq!(reg(&s, regs::PWRMGT_CTL), 3);
    assert_eq!(regs.map(|r| reg(&s, r)), saved);
    assert_eq!(ctrl.state(), State::Configured);
    s.run(ctrl.play(&mut io, &s, Output::Protected, LEVEL))
        .unwrap();
    s.run(ctrl.shutdown(&mut io, &s)).unwrap();
}
#[test]
fn bounded_mailbox_and_wake() {
    for wake in [true, false] {
        let (s, mut io, mut ctrl) = bring_up();
        let mut storage = [Algorithm::EMPTY; 1];
        let bytes = image();
        let fw = Firmware::parse(&bytes).unwrap();
        if !wake {
            s.with_device(|d, _| d.device.inject(Inject::Mailbox));
        }
        let boot = s.run(ctrl.boot_dsp(&mut io, &s, fw, &[], &mut storage));
        if wake {
            boot.unwrap();
            s.run(ctrl.hibernate(&mut io, &s)).unwrap();
            s.with_device(|d, _| d.device.inject(Inject::Wake(999)));
            assert!(matches!(
                s.run_within(ms(100), ctrl.wake(&mut io, &s)),
                Some(Err(Error::Timeout {
                    waiting_for: Wait::Wake,
                    ..
                }))
            ));
        } else {
            assert!(matches!(
                boot,
                Err(Error::Timeout {
                    waiting_for: Wait::Mailbox,
                    ..
                })
            ));
        }
        assert_eq!(ctrl.state(), State::Failed);
    }
}
#[test]
fn release_protection_and_process_events() {
    let (s, mut io, mut ctrl) = bring_up();
    s.run(ctrl.play(&mut io, &s, Output::Direct, LEVEL))
        .unwrap();
    assert_eq!(s.run(ctrl.service_irq(&mut io, &s)), Ok(None));
    s.with_device(|d, _| {
        d.device.inject(Inject::Protection(irq::PROTECTION));
        d.device.inject(Inject::Event(0x0466));
    });
    assert!(s.irq_asserted());
    let irq = s.run(ctrl.service_irq(&mut io, &s)).unwrap().unwrap();
    assert_eq!(irq.protection(), irq::PROTECTION);
    assert_eq!(irq.event, Some(irq::Event::Speaker(4)));
    assert_eq!(reg(&s, regs::PWR_CTRL2) & 0x30, 0x20);
    assert!(!s.irq_asserted());
    s.with_device(|d, _| {
        assert!(!d.device.audible());
        let writes = d
            .device
            .mem
            .writes
            .iter()
            .filter(|(r, _)| *r == regs::PROTECT_REL_ERR_IGN)
            .map(|(_, v)| *v)
            .collect::<Vec<_>>();
        assert_eq!(
            writes,
            [0, 2, 0, 0, 32, 0, 0, 64, 0, 0, 8, 0, 0, 16, 0, 0, 4, 0]
        );
    });
}
#[test]
fn passive_boost_and_pad_routing() {
    let (s, mut io, _) = world();
    let mut cfg = config();
    cfg.boost.sharing = Sharing::Passive;
    cfg.options.pads[1] = Some(Pad {
        function: 4,
        output: true,
        inverted: true,
    });
    cfg.options.gate = Some(Gate {
        threshold: 4,
        delay: 2,
    });
    cfg.options.dsp_gate = Some(Gate {
        threshold: 5,
        delay: 10,
    });
    let mut ctrl = Controller::new(cfg).unwrap();
    s.run(ctrl.start(&mut io, &s)).unwrap();
    assert_eq!(reg(&s, regs::GPIO2_CTRL1), 0x1000);
    assert_eq!(reg(&s, regs::NG_CFG), 0x24);
    assert_eq!(reg(&s, regs::MIXER_NGATE_CH2_CFG), 0x0001_0a05);
    s.run(ctrl.configure(&mut io, &s, STREAM)).unwrap();
    assert!(s.irq_asserted());
    s.run(ctrl.service_irq(&mut io, &s)).unwrap();
    assert_eq!(reg(&s, regs::PWR_CTRL3) & 0x100, 0x100);
}
#[test]
fn disconnected_spi_client() {
    let s = sim::Sim::new(sim::FlatRegs::new(0), sim::DMA_BASE);
    let mut bus = spi_model::SimSpi::new(spi_model::TargetBus::default().with(CLIENT.cs, target()));
    let mut ctrl = Controller::new(config()).unwrap();
    assert!(SpiPort::new(&mut bus, CLIENT, 3).is_err());
    {
        let mut io = SpiPort::new(&mut bus, CLIENT, 8).unwrap();
        assert!(s.run(io.read(&s, Register::new(1))).is_err());
        s.run(ctrl.start(&mut io, &s)).unwrap();
    }
    let otp_reads = bus
        .bus
        .messages
        .iter()
        .filter(|(_, msg)| msg[..3] == [128, 0, 4])
        .count();
    assert_eq!(otp_reads, 16);
    bus.vanish();
    let mut io = SpiPort::new(&mut bus, CLIENT, 8).unwrap();
    assert_eq!(s.run(ctrl.configure(&mut io, &s, STREAM)), Err(Error::Gone));
}
#[test]
fn send() {
    let hal = hw::NopHal::new();
    let cfg = exynos_usi::Config {
        input_hz: 16_000_000,
        ..exynos_usi_model::SPI_CONFIG
    };
    let mut bus = exynos_usi::Controller::new(hw::testing::ZeroMmio, cfg).unwrap();
    let mut io = SpiPort::new(&mut bus, CLIENT, 128).unwrap();
    let mut ctrl = Controller::new(config()).unwrap();
    let mut storage = [Algorithm::EMPTY; 1];
    let bytes = image();
    let fw = Firmware::parse(&bytes).unwrap();
    {
        let f = ctrl.start(&mut io, &hal);
        hw::testing::assert_send(&f);
        println!("start {}", size_of_val(&f));
    }
    {
        let f = ctrl.configure(&mut io, &hal, STREAM);
        hw::testing::assert_send(&f);
        println!("configure {}", size_of_val(&f));
    }
    {
        let f = ctrl.boot_dsp(&mut io, &hal, fw, &[], &mut storage);
        hw::testing::assert_send(&f);
        println!("firmware {}", size_of_val(&f));
    }
    {
        let f = ctrl.play(&mut io, &hal, Output::Protected, LEVEL);
        hw::testing::assert_send(&f);
        println!("play {}", size_of_val(&f));
    }
    {
        let plan = RAMP.plan(LEVEL).unwrap();
        let f = ctrl.ramp(&mut io, &hal, plan);
        hw::testing::assert_send(&f);
        println!("ramp {}", size_of_val(&f));
    }
    {
        let f = ctrl.ramp_step(&mut io, &hal, RAMP.plan(LEVEL).unwrap().next().unwrap());
        hw::testing::assert_send(&f);
        println!("ramp_step {}", size_of_val(&f));
    }
    {
        let f = ctrl.service_irq(&mut io, &hal);
        hw::testing::assert_send(&f);
        println!("irq {}", size_of_val(&f));
    }
    {
        let f = ctrl.stop(&mut io, &hal);
        hw::testing::assert_send(&f);
        println!("stop {}", size_of_val(&f));
    }
    {
        let f = ctrl.peak_limit(&mut io, &hal, 2000);
        hw::testing::assert_send(&f);
        println!("peak_limit {}", size_of_val(&f));
    }
    {
        let f = ctrl.dsp_inputs(&mut io, &hal, [cs35l41::Source::Rx1, cs35l41::Source::Rx2]);
        hw::testing::assert_send(&f);
        println!("dsp_inputs {}", size_of_val(&f));
    }
    {
        let f = ctrl.hibernate(&mut io, &hal);
        hw::testing::assert_send(&f);
        println!("hibernate {}", size_of_val(&f));
    }
    {
        let f = ctrl.wake(&mut io, &hal);
        hw::testing::assert_send(&f);
        println!("wake {}", size_of_val(&f));
    }
    let (s, mut port, mut test) = bring_up();
    let dir = s
        .run(test.boot_dsp(&mut port, &s, fw, &[], &mut storage))
        .unwrap();
    {
        let field = Control {
            firmware: fw,
            algorithm: ROOT.id,
            space: Space::X,
            name: b"CAL",
        };
        let f = ctrl.write_control(&mut io, &hal, dir, field, &[0; 4]);
        hw::testing::assert_send(&f);
        println!("write_control {}", size_of_val(&f));
    }
    {
        let ctrl_event = Control {
            firmware: fw,
            algorithm: ROOT.id,
            space: Space::X,
            name: b"EVENT",
        };
        let f = ctrl.acknowledge(&mut io, &hal, dir, ctrl_event, 1);
        hw::testing::assert_send(&f);
        println!("acknowledge {}", size_of_val(&f));
    }
    {
        let mut buf = [0; 8];
        let params = cs35l41::update::Parameters::encode(&[1], &mut buf).unwrap();
        let f = ctrl.fast_switch(&mut io, &hal, dir, fw, params);
        hw::testing::assert_send(&f);
        println!("fast_switch {}", size_of_val(&f));
    }
    {
        let f = ctrl.finish_update(&mut io, &hal);
        hw::testing::assert_send(&f);
        println!("finish_update {}", size_of_val(&f));
    }
    {
        let f = ctrl.unload_dsp(&mut io, &hal, dir, fw);
        hw::testing::assert_send(&f);
        println!("unload_dsp {}", size_of_val(&f));
    }
}

#[test]
fn verify_levels_before_unmute() {
    for r in [
        regs::AMP_GAIN_CTRL,
        regs::AMP_DIG_VOL_CTRL,
        regs::DAC_PCM1_SRC,
    ] {
        let (s, mut io, mut ctrl) = bring_up();
        s.with_device(|d, _| d.device.inject(Inject::Drop(r)));
        let level = cs35l41::Level {
            volume: Some(-120),
            gain: 8,
        };
        assert_eq!(
            s.run(ctrl.play(&mut io, &s, Output::Direct, level)),
            Err(Error::Device(Fault::Readback(r.offset)))
        );
        s.with_device(|d, _| assert!(!d.device.audible()));
    }
    let (s, mut io, mut ctrl) = bring_up();
    s.with_device(|d, _| d.device.inject(Inject::Protection(irq::BST_SHORT)));
    assert_eq!(
        s.run(ctrl.play(&mut io, &s, Output::Direct, LEVEL)),
        Err(Error::Device(Fault::Protection(irq::BST_SHORT)))
    );
    assert_eq!(reg(&s, regs::PWR_CTRL1) & 1, 0);
}

const RAMP: Ramp = Ramp {
    initial_db: 4,
    knee_db: 1,
    knee_ms: 7,
    end_ms: 3,
};

#[test]
fn digital_slope_preserves_gain_and_reaches_exact_end_time() {
    let (s, mut io, mut ctrl) = bring_up();
    let plan = RAMP.plan(LEVEL).unwrap();
    assert_eq!(plan.current().volume, Some(-128));
    s.run(ctrl.play(&mut io, &s, Output::Direct, plan.current()))
        .unwrap();
    let t = s.now();
    let len = s.with_device(|d, _| d.device.mem.writes.len());
    s.run_within(ms(12), ctrl.ramp(&mut io, &s, plan))
        .unwrap()
        .unwrap();
    assert_eq!(s.now() - t, ms(10));
    s.with_device(|d, _| {
        let writes = &d.device.mem.writes[len..];
        assert_eq!(writes.len(), 32);
        for (i, &(r, v)) in writes.iter().enumerate() {
            assert_eq!(r, regs::AMP_DIG_VOL_CTRL);
            let expected = Level {
                volume: Some(-127 + i16::try_from(i).unwrap()),
                ..LEVEL
            }
            .encode()
            .unwrap()
            .0;
            assert_eq!(v & 0x3ff8, expected);
        }
    });
}

#[test]
fn muted_stale_and_faulted_ramps_cannot_raise_output() {
    let (s, mut io, mut ctrl) = bring_up();
    let mut p = RAMP.plan(LEVEL).unwrap();
    s.run(ctrl.play(&mut io, &s, Output::Direct, p.current()))
        .unwrap();
    let first = p.next().unwrap();
    s.run(ctrl.mute(&mut io, &s, true)).unwrap();
    assert_eq!(
        s.run(ctrl.ramp_step(&mut io, &s, first)),
        Err(Error::Invalid(Invalid::Ramp))
    );
    s.run(ctrl.mute(&mut io, &s, false)).unwrap();
    s.run(ctrl.ramp_step(&mut io, &s, first)).unwrap();
    assert_eq!(
        s.run(ctrl.ramp_step(&mut io, &s, first)),
        Err(Error::Invalid(Invalid::Ramp))
    );
    let level = reg(&s, regs::AMP_DIG_VOL_CTRL);
    let next = p.next().unwrap();
    s.with_device(|d, _| d.device.inject(Inject::Protection(irq::TEMP_ERR)));
    assert_eq!(
        s.run(ctrl.ramp_step(&mut io, &s, next)),
        Err(Error::Device(Fault::Protection(irq::TEMP_ERR)))
    );
    s.run(ctrl.service_irq(&mut io, &s)).unwrap().unwrap();
    assert_eq!(
        s.run(ctrl.ramp_step(&mut io, &s, next)),
        Err(Error::Invalid(Invalid::Ramp))
    );
    assert_eq!(reg(&s, regs::AMP_DIG_VOL_CTRL), level);
}

#[test]
fn dropped_ramp_write_never_skips_a_level() {
    let (s, mut io, mut ctrl) = bring_up();
    let plan = RAMP.plan(LEVEL).unwrap();
    s.run(ctrl.play(&mut io, &s, Output::Direct, plan.current()))
        .unwrap();
    let initial = reg(&s, regs::AMP_DIG_VOL_CTRL);
    s.with_device(|d, _| d.device.inject(Inject::Drop(regs::AMP_DIG_VOL_CTRL)));
    let err = s.run(ctrl.ramp(&mut io, &s, plan)).unwrap_err();
    assert_eq!(
        err,
        Error::Device(Fault::Readback(regs::AMP_DIG_VOL_CTRL.offset))
    );
    assert_eq!(reg(&s, regs::AMP_DIG_VOL_CTRL), initial);
}
#[test]
fn digital_attenuation_precedes_an_increase_in_analogue_gain() {
    let (s, mut io, mut ctrl) = bring_up();
    s.run(ctrl.play(&mut io, &s, Output::Direct, LEVEL))
        .unwrap();
    let next = Level {
        volume: Some(-128),
        gain: 7,
    };
    let initial = reg(&s, regs::AMP_GAIN_CTRL);
    s.with_device(|d, _| d.device.inject(Inject::Drop(regs::AMP_DIG_VOL_CTRL)));
    assert!(s.run(ctrl.volume(&mut io, &s, next)).is_err());
    assert_eq!(reg(&s, regs::AMP_GAIN_CTRL), initial);
    s.run(ctrl.volume(&mut io, &s, next)).unwrap();
    s.run(ctrl.volume(&mut io, &s, LEVEL)).unwrap();
    s.with_device(|d, _| {
        let writes = &d.device.mem.writes;
        let changes: Vec<_> = writes[writes.len() - 4..].iter().map(|w| w.0).collect();
        assert_eq!(
            changes,
            [
                regs::AMP_DIG_VOL_CTRL,
                regs::AMP_GAIN_CTRL,
                regs::AMP_GAIN_CTRL,
                regs::AMP_DIG_VOL_CTRL
            ]
        );
    });
}

#[test]
fn serial_bit_rate_and_runtime_current_ceiling() {
    let (s, mut io, mut c) = bring_up();
    assert_eq!(reg(&s, regs::SP_RATE_CTRL) & 0x3f, 0x21);
    for value in [799, cs35l41_model::BOOST.peak_ma + 1] {
        assert_eq!(
            s.run(c.peak_limit(&mut io, &s, value)),
            Err(Error::Invalid(Invalid::Boost))
        );
    }
    assert_eq!(s.run(c.peak_limit(&mut io, &s, 800)), Ok(800));
    assert_eq!(reg(&s, regs::BSTCVRT_PEAK_CUR) & 0x7f, 0);
    let mut stream = STREAM;
    stream.tx[0].as_mut().unwrap().source = cs35l41::Source::Zero;
    s.run(c.configure(&mut io, &s, stream)).unwrap();
    s.run(c.play(&mut io, &s, Output::Monitor, LEVEL)).unwrap();
    assert_eq!(reg(&s, regs::PWR_CTRL2) & 0x3701, 0x2000);
    assert_eq!(reg(&s, regs::SP_ENABLES) & 3, 3);
    assert_eq!(reg(&s, regs::ASP_TX1_SRC) & 0x7f, 0);
    assert_eq!(s.run(c.peak_limit(&mut io, &s, 2034)), Ok(2000));
    assert_eq!(reg(&s, regs::BSTCVRT_PEAK_CUR) & 0x7f, 24);
    assert!(
        s.run(c.dsp_inputs(&mut io, &s, [cs35l41::Source::Zero; 2]))
            .is_err()
    );
}
#[test]
fn slot_and_rate_mismatches_abort_configuration() {
    for r in [
        regs::SP_RATE_CTRL,
        regs::SP_FRAME_RX_SLOT,
        regs::SP_FRAME_TX_SLOT,
        regs::ASP_TX1_SRC,
    ] {
        let (s, mut io, mut c) = world();
        s.run(c.start(&mut io, &s)).unwrap();
        s.with_device(|d, _| d.device.inject(Inject::Drop(r)));
        assert_eq!(
            s.run(c.configure(&mut io, &s, STREAM)),
            Err(Error::Device(Fault::Readback(r.offset)))
        );
        assert_eq!(c.state(), State::Failed);
    }
}
