//! Manual adapter control with real ADC request sequencing.
mod adapter;
mod transport;
use adapter::{ADC, CHANNEL, Meter, SETTINGS};
use charger::{
    Load,
    secondary::{Bus, Role, Supply},
};
use core::{cell::Cell, pin::pin};
use hw::{
    Bound, Kind,
    exec::step,
    time::{ms, us},
};
use qcom_smb5::{
    Controller, Error, Fault, Frequency, Input, Invalid, Wait,
    qc::{Mode, State, frequency},
    regs::{
        AICL_OPTIONS, APSD_STATUS, CMD_IL, FSW_SEL, PULSE_MAX, RT_STS, USB_LIMIT, USB_OPTIONS_1,
    },
};
use qcom_smb5_model::{BANK, CONFIG, Output, PROFILE, Page, Source};
use qcom_vadc::Controller as Adc;
use sim::{DMA_BASE, FlatRegs, Sim};
use spmi_model::TargetBus;
use transport::Cut;
type Hal = Sim<FlatRegs>;
fn setup(source: Source) -> (Hal, TargetBus, Output, Controller, Adc) {
    let h = Sim::new(FlatRegs::new(0), DMA_BASE);
    let (mut b, signal) = qcom_smb5_model::wired();
    adapter::populate(&mut b, signal.clone(), source);
    let mut cfg = CONFIG;
    cfg.cap.charge_ma = 5000;
    let mut ctrl = Controller::new(cfg);
    h.run(ctrl.start(&mut b, &h)).unwrap();
    let mut adc = Adc::new(ADC);
    h.run(adc.start(&mut b, &h)).unwrap();
    (h, b, signal, ctrl, adc)
}
fn usb(b: &mut TargetBus) -> &mut Page {
    b.target(BANK.usb).unwrap()
}
fn fsw(b: &mut TargetBus) -> u8 {
    b.target::<Page>(BANK.dcdc).unwrap().regs[FSW_SEL as usize]
}
fn meter(b: &mut TargetBus) -> &mut Meter {
    b.target(ADC.page).unwrap()
}
fn restored(c: &Controller, b: &mut TargetBus) {
    assert_eq!(c.qc_state(), State::Idle);
    assert_eq!(c.negotiated(), None);
    assert_eq!(usb(b).regs[PULSE_MAX as usize], 0x55);
    assert_eq!(usb(b).regs[AICL_OPTIONS as usize], 0x8c);
    assert_eq!(usb(b).regs[USB_OPTIONS_1 as usize] & 0x6c, 8);
}
#[test]
fn termination_suspension_withdraws_the_measured_budget_before_io() {
    use qcom_smb5::feedback::termination::{Gauge, Policy};
    let (h, mut b, out, mut ctrl, mut adc) = setup(Source::Fixed);
    h.run(ctrl.qc(&mut b, &mut adc, CHANNEL).detect(&h, SETTINGS))
        .unwrap();
    h.run(ctrl.qc(&mut b, &mut adc, CHANNEL).request(&h, 9000, 1500))
        .unwrap();
    assert!(ctrl.negotiated().is_some());
    ctrl.set_termination_guard(Some(Policy::LINUX)).unwrap();
    b.target::<Page>(BANK.charger).unwrap().regs[qcom_smb5::regs::CHG_STATUS as usize] = 5;
    let mut gauge = Gauge {
        percent: 100,
        counter_bp: 10_000,
        learned_uah: 3_500_000,
        battery_uv: 4_099_000,
        float_uv: 4_100_000,
    };
    for _ in 0..2 {
        let decision = h.run(ctrl.monitor_termination(&mut b, &h, gauge)).unwrap();
        h.advance_to(decision.next.unwrap());
    }
    gauge.counter_bp += 90;
    gauge.battery_uv += 3000;
    // Three observations, then the first PMIC operation to suspend USB.
    let mut pause = spmi_model::PauseAfter::new(&mut b, 4);
    assert!(step(pin!(ctrl.monitor_termination(&mut pause, &h, gauge))).is_pending());
    assert!(ctrl.termination_vote().unwrap().pending);
    assert_eq!(ctrl.negotiated(), None);
    assert_eq!(ctrl.qc_state(), State::Failed);
    h.run(ctrl.finish_termination(&mut b, &h)).unwrap();
    assert_eq!(usb(&mut b).regs[CMD_IL as usize] & 1, 1);
    assert_eq!(out.vbus(), 9_000_000);
    h.run(ctrl.qc(&mut b, &mut adc, CHANNEL).release(&h))
        .unwrap();
    assert_eq!(out.vbus(), 5_000_000);
    assert_eq!(ctrl.qc_state(), State::Idle);
    assert_eq!(usb(&mut b).regs[CMD_IL as usize] & 1, 1);
}
#[test]
fn fixed_bands_collapse_and_detach() {
    let (h, mut b, out, mut c, mut adc) = setup(Source::Fixed);
    assert_eq!(
        h.run(c.qc(&mut b, &mut adc, CHANNEL).detect(&h, SETTINGS)),
        Ok(Mode::Fixed)
    );
    assert_eq!(c.qc_state(), State::Ready);
    assert_eq!(usb(&mut b).regs[PULSE_MAX as usize], 0x95);
    assert_eq!(
        h.run(c.qc(&mut b, &mut adc, CHANNEL).request(&h, 8000, 2000)),
        Err(Error::Invalid(Invalid::Range))
    );
    let f = h
        .run(c.qc(&mut b, &mut adc, CHANNEL).request(&h, 12000, 2000))
        .unwrap();
    assert_eq!(f.supply, Supply::QuickCharge2);
    assert_eq!(f.point.ua, 1_900_000);
    assert_eq!(out.vbus(), 12_000_000);
    assert_eq!(usb(&mut b).regs[USB_LIMIT as usize], 38);
    assert_eq!(fsw(&mut b), Frequency::Khz1200.bits());
    assert_eq!(c.negotiated(), Some(f));
    assert_eq!(
        h.run(c.usb(&mut b, &h, Input::Current(2000))),
        Err(Error::Invalid(Invalid::Limit))
    );
    assert_eq!(
        h.run(c.detection(&mut b, &h, true)),
        Err(Error::Invalid(Invalid::Conflict))
    );
    assert!(qcom_smb5::policy::Port::new(&mut c, 100, false).is_err());
    usb(&mut b).regs[RT_STS as usize] |= 4;
    assert!(h.run(c.qc(&mut b, &mut adc, CHANNEL).check(&h)).is_err());
    assert_eq!(c.qc_state(), State::Failed);
    assert_eq!(c.negotiated(), None);
    assert_eq!(usb(&mut b).regs[CMD_IL as usize] & 1, 1);
    assert_eq!(
        h.run(c.qc(&mut b, &mut adc, CHANNEL).collapse(&h)),
        Ok(9000)
    );
    assert_eq!(usb(&mut b).regs[AICL_OPTIONS as usize], 0x0c);
    assert_eq!(usb(&mut b).regs[PULSE_MAX as usize], 0x55);
    assert_eq!(
        h.run(c.qc(&mut b, &mut adc, CHANNEL).request(&h, 12000, 1000)),
        Err(Error::Invalid(Invalid::Range))
    );
    h.run(c.qc(&mut b, &mut adc, CHANNEL).request(&h, 9000, 1000))
        .unwrap();
    usb(&mut b).regs[RT_STS as usize] |= 4;
    assert_eq!(
        h.run(c.qc(&mut b, &mut adc, CHANNEL).collapse(&h)),
        Ok(5000)
    );
    assert_eq!(usb(&mut b).regs[PULSE_MAX as usize], 0x15);
    usb(&mut b).regs[RT_STS as usize] = 0;
    h.run(c.qc(&mut b, &mut adc, CHANNEL).release(&h)).unwrap();
    assert_eq!(out.commands(), [32, 16]);
    restored(&c, &mut b);
}
#[test]
fn pulse_range_and_fresh_observations() {
    let (h, mut b, out, mut c, mut adc) = setup(Source::Pulsed);
    assert_eq!(
        h.run(c.qc(&mut b, &mut adc, CHANNEL).detect(&h, SETTINGS)),
        Ok(Mode::Pulsed)
    );
    let grant = h
        .run(c.qc(&mut b, &mut adc, CHANNEL).request(&h, 12000, 1800))
        .unwrap();
    assert_eq!(grant.supply, Supply::QuickCharge3);
    assert_eq!(grant.point.ua, 1_800_000);
    assert_eq!(out.commands(), [1; 35]);
    assert_eq!(out.vbus(), 12_000_000);
    assert_eq!(fsw(&mut b), frequency(12000).bits());
    let grant = h
        .run(c.qc(&mut b, &mut adc, CHANNEL).request(&h, 8800, 1800))
        .unwrap();
    assert_eq!(grant.point.uv, 8_800_000);
    assert_eq!(out.commands()[35..], [2; 16]);
    assert_eq!(out.vbus(), 8_800_000);
    assert_eq!(fsw(&mut b), Frequency::Khz800.bits());
    assert!(meter(&mut b).adc.conversions.len() >= 102);
    assert!(
        meter(&mut b)
            .adc
            .conversions
            .iter()
            .all(|id| *id == CHANNEL.channel.id)
    );
    assert_eq!(h.run(c.qc(&mut b, &mut adc, CHANNEL).check(&h)), Ok(grant));
    h.run(c.qc(&mut b, &mut adc, CHANNEL).release(&h)).unwrap();
    assert_eq!(out.commands().last(), Some(&8));
    assert_eq!(out.vbus(), 5_000_000);
    restored(&c, &mut b);
}
#[test]
fn authorization_and_feedback_fail_closed() {
    for failure in 0..6 {
        let source = if failure == 0 {
            Source::Dcp
        } else {
            Source::Pulsed
        };
        let (h, mut b, out, mut c, mut adc) = setup(source);
        let detection = h.run(c.qc(&mut b, &mut adc, CHANNEL).detect(&h, SETTINGS));
        if failure == 0 {
            assert!(matches!(
                detection,
                Err(Error::Timeout {
                    waiting_for: Wait::ChargeAdapter,
                    ..
                })
            ));
        } else {
            detection.unwrap();
            match failure {
                1 => usb(&mut b).miss = true,
                2 => usb(&mut b).regs[APSD_STATUS as usize] &= !4,
                3 => meter(&mut b)
                    .adc
                    .inject(Some(qcom_vadc_model::Fault::Conversion)),
                4 => usb(&mut b).regs[USB_OPTIONS_1 as usize] |= 0x20,
                _ => usb(&mut b).regs[RT_STS as usize] = 0,
            }
            let result = h.run(c.qc(&mut b, &mut adc, CHANNEL).request(&h, 6400, 1500));
            assert!(result.is_err());
            if failure == 1 {
                assert!(matches!(
                    result,
                    Err(Error::Timeout {
                        waiting_for: Wait::Vbus,
                        ..
                    })
                ));
                assert_eq!(out.commands(), [1]);
            } else {
                assert_eq!(out.commands(), []);
            }
        }
        assert_eq!(c.qc_state(), State::Failed);
        assert_eq!(h.run(c.start(&mut b, &h)), Err(Invalid::Conflict.into()));
        assert_eq!(c.negotiated(), None);
        assert_eq!(usb(&mut b).regs[CMD_IL as usize] & 1, 1);
        meter(&mut b).adc.inject(None);
        h.run(adc.start(&mut b, &h)).unwrap();
        h.run(c.qc(&mut b, &mut adc, CHANNEL).release(&h)).unwrap();
        restored(&c, &mut b);
    }
}
#[test]
fn release_requires_verified_baseline_or_physical_unplug() {
    let (h, mut b, out, mut c, mut adc) = setup(Source::Fixed);
    let mut link = c.qc(&mut b, &mut adc, CHANNEL);
    h.run(link.detect(&h, SETTINGS)).unwrap();
    h.run(link.request(&h, 9000, 1500)).unwrap();
    usb(&mut b).miss = true;
    assert!(matches!(
        h.run(c.qc(&mut b, &mut adc, CHANNEL).release(&h)),
        Err(Error::Timeout {
            waiting_for: Wait::Vbus,
            ..
        })
    ));
    assert_eq!(out.vbus(), 9_000_000);
    assert_eq!(
        h.run(c.stop(&mut b, &h)),
        Err(Error::Invalid(Invalid::Conflict))
    );
    usb(&mut b).regs[RT_STS as usize] = 0;
    h.run(c.qc(&mut b, &mut adc, CHANNEL).release(&h)).unwrap();
    restored(&c, &mut b);
}
#[test]
fn monitored_supply_and_single_switcher() {
    let (h, mut b, out, mut c, mut adc) = setup(Source::Pulsed);
    let mut link = c.qc(&mut b, &mut adc, CHANNEL);
    h.run(link.detect(&h, SETTINGS)).unwrap();
    let feed = h.run(link.request(&h, 9000, 2000)).unwrap();
    h.run(c.usb(&mut b, &h, Input::Current(300))).unwrap();
    h.run(c.configure(&mut b, &h, PROFILE)).unwrap();
    h.run(c.enable(&mut b, &h, true)).unwrap();
    let g = c
        .allocation(
            Role::Battery,
            feed,
            Load {
                charge_ua: 5_000_000,
                input_ua: 1_850_000,
                float_uv: 4_200_000,
            },
            300,
        )
        .unwrap();
    let (devices, probe) = smb1396_model::bus(smb1396_model::ModelConfig::default());
    let signal = out.clone();
    probe.connect(move || signal.pump());
    let mut dev =
        qcom_i2c_pmic::Controller::new(i2c_model::SimI2c::new(devices), smb1396_model::ROUTING)
            .unwrap();
    let mut pumps = smb1396::Controller::new(smb1396_model::CONFIG).unwrap();
    let mut cp = smb1396::secondary::Converter {
        controller: &mut pumps,
        topology: smb1396::secondary::Topology::Battery,
        paired: true,
        bound: Bound::new(ms(2), us(100)),
    };
    let mut sense = |_| Ok(());
    h.run(
        c.secondary(
            Bus {
                control: &mut b,
                device: &mut dev,
            },
            &mut cp,
            &mut sense,
        )
        .start(&h, g),
    )
    .unwrap();
    assert!(out.pump());
    assert!(!cp.controller.plan().unwrap().dual());
    assert_eq!(
        h.run(c.qc(&mut b, &mut adc, CHANNEL).request(&h, 8000, 900)),
        Err(Invalid::Conflict.into())
    );
    assert_eq!(h.run(c.qc(&mut b, &mut adc, CHANNEL).check(&h)), Ok(feed));
    meter(&mut b).adc.vanish();
    assert_eq!(
        h.run(c.qc(&mut b, &mut adc, CHANNEL).check(&h)),
        Err(Error::Gone)
    );
    assert!(!out.pump());
    assert!(!out.signals().charging);
    assert_eq!(
        c.secondary_state(),
        qcom_smb5::secondary::State::Interrupted
    );
    h.run(
        c.secondary(
            Bus {
                control: &mut b,
                device: &mut dev,
            },
            &mut cp,
            &mut sense,
        )
        .stop(&h),
    )
    .unwrap();
    usb(&mut b).regs[RT_STS as usize] = 0;
    h.run(c.qc(&mut b, &mut adc, CHANNEL).release(&h)).unwrap();
    restored(&c, &mut b);
}
fn cut(at: usize) -> usize {
    let (h, b, _, mut c, mut adc) = setup(Source::Fixed);
    let count = Cell::new(0);
    let mut b = Cut {
        bus: b,
        count: &count,
        at,
    };
    let mut ready = false;
    {
        let mut link = c.qc(&mut b, &mut adc, CHANNEL);
        let mut f = pin!(async {
            link.detect(&h, SETTINGS).await.unwrap();
            link.request(&h, 9000, 1000).await.unwrap();
            link.check(&h).await.unwrap();
            link.release(&h).await.unwrap();
        });
        for _ in 0..1000 {
            if step(f.as_mut()).is_ready() {
                ready = true;
                break;
            }
            if count.get() == at {
                break;
            }
            h.advance(ms(1));
        }
    }
    let transfers = count.get();
    if at == usize::MAX {
        assert!(ready);
    } else {
        assert!(!ready);
        assert_eq!(at, transfers);
        h.run(adc.start(&mut b, &h)).unwrap();
        h.run(c.qc(&mut b, &mut adc, CHANNEL).release(&h)).unwrap();
    }
    restored(&c, &mut b.bus);
    transfers
}
#[test]
fn cancel_each_adc_and_pmic_transfer() {
    let n = cut(usize::MAX);
    println!("QC transfers {n}");
    assert!(n > 120);
    for i in 1..=n {
        cut(i);
    }
}
#[test]
fn send() {
    let mut c = Controller::new(CONFIG);
    let mut adc = Adc::new(ADC);
    let h = hw::NopHal::new();
    let mut bus = qcom_spmi::Controller::new(
        qcom_spmi_model::windows(&hw::testing::ZeroMmio),
        qcom_spmi::Config::HOLI,
    );
    {
        let f = c.qualify(&mut bus, &h, &mut adc, CHANNEL, sweep_request());
        hw::testing::assert_send(&f);
        println!("DCP sweep {}", size_of_val(&f));
    }
    let mut link = c.qc(&mut bus, &mut adc, CHANNEL);
    {
        let f = link.detect(&h, SETTINGS);
        hw::testing::assert_send(&f);
        println!("QC detect {}", size_of_val(&f));
    }
    {
        let f = link.request(&h, 9000, 1000);
        hw::testing::assert_send(&f);
        println!("QC request {}", size_of_val(&f));
    }
    {
        let f = link.check(&h);
        hw::testing::assert_send(&f);
        println!("QC check {}", size_of_val(&f));
    }
    {
        let f = link.release(&h);
        hw::testing::assert_send(&f);
        println!("QC release {}", size_of_val(&f));
    }
}
#[test]
fn voltage_out_of_tolerance_and_provider_errors() {
    for failure in [Ok(10_000_000), Err(Kind::Timeout)] {
        let (h, mut b, _, mut c, mut adc) = setup(Source::Fixed);
        let mut link = c.qc(&mut b, &mut adc, CHANNEL);
        h.run(link.detect(&h, SETTINGS)).unwrap();
        h.run(link.request(&h, 9000, 1500)).unwrap();
        let mut probe = adc_model::Model::new(adc_model::ModelConfig {
            inputs: [9_000_000],
            conversion: ms(1),
        });
        probe.push(0, failure);
        let result = h.run(c.qc(&mut b, &mut probe, 0).check(&h));
        assert!(matches!(
            result,
            Err(Error::Device(Fault::Adc(Kind::Timeout) | Fault::Voltage(_)))
        ));
        assert_eq!(c.negotiated(), None);
        h.run(c.qc(&mut b, &mut adc, CHANNEL).release(&h)).unwrap();
    }
}

// The same DCP and ADC route can be qualified without entering QC.
fn sweep_request() -> qcom_smb5::sweep::Request {
    use qcom_smb5::sweep::{Request, Timing};
    Request {
        target_ma: 1200,
        ceiling_ma: 1500,
        pack: charger::Pack::new(3_800_000, 0, 25000, 5000).unwrap(),
        vbus: adc::Window::around(5_000_000, 500_000),
        timing: Timing {
            settle: [ms(0); 9],
            reset: ms(0),
        },
    }
}

fn interrupt_sweep(at: usize) -> usize {
    use qcom_smb5::State as ChargerState;
    let (h, b, _, mut c, mut adc) = setup(Source::Dcp);
    let count = Cell::new(0);
    let mut b = Cut {
        bus: b,
        count: &count,
        at,
    };
    let request = sweep_request();
    let mut outcome = None;
    {
        let mut f = pin!(c.qualify(&mut b, &h, &mut adc, CHANNEL, request));
        for _ in 0..100 {
            if let core::task::Poll::Ready(v) = step(f.as_mut()) {
                outcome = Some(v.unwrap());
                break;
            }
            if count.get() == at {
                break;
            }
            h.advance(ms(1));
        }
    }
    let n = count.get();
    if at == usize::MAX {
        assert_eq!(outcome.unwrap().current_ma, 1200);
        assert_eq!(c.state(), ChargerState::Running);
    } else {
        assert_eq!(n, at);
        assert_eq!(outcome, None);
        h.run(adc.start(&mut b, &h)).unwrap();
        if c.state() == ChargerState::Configuring {
            assert_eq!(
                h.run(c.start(&mut b, &h)),
                Err(Error::Invalid(Invalid::Conflict))
            );
            assert_eq!(
                h.run(c.usb(&mut b, &h, Input::Current(500))),
                Err(Error::Invalid(Invalid::State))
            );
            h.run(c.stop(&mut b, &h)).unwrap();
            assert_eq!(usb(&mut b.bus).regs[CMD_IL as usize] & 1, 1);
            let handoff = h.run(c.start(&mut b, &h)).unwrap();
            assert!(!handoff.charging);
        } else {
            assert_eq!(usb(&mut b.bus).regs[USB_LIMIT as usize], 10);
        }
    }
    assert_eq!(usb(&mut b.bus).regs[AICL_OPTIONS as usize], 0x8c);
    n
}
#[test]
fn cancel_dcp_sweep_at_each_adc_and_pmic_transfer() {
    let n = interrupt_sweep(usize::MAX);
    for at in 1..=n {
        interrupt_sweep(at);
    }
    eprintln!("{n} qualification transfers");
}
