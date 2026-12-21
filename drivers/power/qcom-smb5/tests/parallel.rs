//! End-to-end parallel buck, PMIC gate, CE and gauge.
mod common;
mod transport;
use charger::{
    Load,
    secondary::{Bus, Grant, Role},
};
use common::{EXTRAS, FEED, PRIMARY, Stack, TOTAL, branch, sense};
use core::{cell::Cell, pin::pin};
use hw::exec::step;
use i2c_model::SimI2c;
use qcom_smb5::{
    Controller, Error, Fault, Input, Invalid, State,
    regs::{CHG_ENABLE, CMD_IL, RT_STS, SMB_EN_CMD, TYPE_C_MISC, TYPE_C_SNK},
    secondary::State as GateState,
};
use qcom_smb5_model::{BANK, Output, PROFILE, Page};
use sim::{DMA_BASE, FlatRegs, Sim};
use spmi::Peripheral;
use spmi_model::TargetBus;
use transport::Cut;
type Hal = Sim<FlatRegs>;
fn setup() -> (Hal, TargetBus, Output, Stack, SimI2c) {
    setup_for(bq25600::Variant::Bq25600)
}
fn setup_for(variant: bq25600::Variant) -> (Hal, TargetBus, Output, Stack, SimI2c) {
    let h = Sim::new(FlatRegs::new(0), DMA_BASE);
    let (mut b, out) = qcom_smb5_model::wired();
    common::populate(&mut b);
    let (stack, dev) = h.run(common::prepare(&mut b, &h, variant)).unwrap();
    (h, b, out, stack, dev)
}
fn charge(dev: &mut SimI2c) -> &mut bq25600_model::Charger {
    dev.bus.target_mut(bq25600_model::CONFIG.addr).unwrap()
}
fn shunt(b: &mut TargetBus) -> bool {
    b.target::<qcom_qg_model::Gauge>(EXTRAS[1]).unwrap().regs[0x43] & 128 != 0
}
fn enabled(b: &mut TargetBus) -> bool {
    b.target::<qpnp_model::Page>(EXTRAS[0]).unwrap().reg(0x10) & 1 == 0
}
fn page(b: &mut TargetBus, p: Peripheral) -> &mut Page {
    b.target(p).unwrap()
}
fn off(main: &Controller, b: &mut TargetBus, out: &Output, dev: &mut SimI2c) {
    assert_eq!(main.grant(), None);
    assert_eq!(main.secondary_state(), GateState::Idle);
    assert!(!out.parallel());
    assert!(!enabled(b));
    assert!(!shunt(b));
    assert!(!charge(dev).enabled());
}
#[test]
fn parallel_switch() {
    let (h, mut b, out, mut s, mut dev) = setup();
    let mut chip = branch(&mut s.chip, &mut s.pin);
    let mut fg = sense(&mut s.fg);
    let load = h
        .run(
            s.main
                .secondary(
                    Bus {
                        control: &mut b,
                        device: &mut dev,
                    },
                    &mut chip,
                    &mut fg,
                )
                .start(&h, s.grant),
        )
        .unwrap();
    assert_eq!(
        load,
        Load {
            input_ua: 1_000_000,
            charge_ua: 900_000,
            float_uv: 4_176_000
        }
    );
    assert!(out.parallel() && !out.pump());
    assert!(enabled(&mut b));
    assert!(shunt(&mut b));
    assert!(charge(&mut dev).enabled());
    assert_eq!(
        h.run(s.main.feedback(&mut b, &h)).unwrap().secondary,
        Some(Role::Parallel)
    );
    assert_eq!(charge(&mut dev).reg[0] & 31, 9);
    assert_eq!(charge(&mut dev).reg[2] & 63, 15);
    b.log.clear();
    for result in [
        h.run(s.main.stop(&mut b, &h)),
        h.run(s.main.usb(&mut b, &h, Input::Current(1500))),
        h.run(s.main.pause(&mut b, &h, true)),
        h.run(s.main.enable(&mut b, &h, false)),
        h.run(s.main.configure(&mut b, &h, PROFILE)),
        h.run(s.main.otg(&mut b, &h, 500)),
    ] {
        assert_eq!(result, Err(Error::Invalid(Invalid::Conflict)));
    }
    assert_eq!(b.log.len(), 0);
    h.run(
        s.main
            .secondary(
                Bus {
                    control: &mut b,
                    device: &mut dev,
                },
                &mut chip,
                &mut fg,
            )
            .check(&h),
    )
    .unwrap();
    assert_eq!(charge(&mut dev).kicks, 2);
    h.run(
        s.main
            .secondary(
                Bus {
                    control: &mut b,
                    device: &mut dev,
                },
                &mut chip,
                &mut fg,
            )
            .stop(&h),
    )
    .unwrap();
    off(&s.main, &mut b, &out, &mut dev);
    assert!(out.signals().charging);
    h.run(s.main.stop(&mut b, &h)).unwrap();
    assert!(!out.signals().charging);
}
#[test]
fn fitted_slave_voltage_and_source_detection() {
    for changed in [false, true] {
        let (h, mut b, out, mut stack, mut dev) = setup_for(bq25600::Variant::Bq25601D);
        let mut chip = branch(&mut stack.chip, &mut stack.pin);
        let mut fg = sense(&mut stack.fg);
        if changed {
            charge(&mut dev).inject(bq25600_model::Fault::Source(23));
        }
        let mut link = stack.main.secondary(
            Bus {
                control: &mut b,
                device: &mut dev,
            },
            &mut chip,
            &mut fg,
        );
        let result = h.run(link.start(&h, stack.grant));
        if changed {
            assert!(matches!(result, Err(Error::Device(Fault::Secondary(_)))));
        } else {
            assert_eq!(result.unwrap().float_uv, 4_199_000);
            h.run(link.check(&h)).unwrap();
            h.run(link.stop(&h)).unwrap();
        }
        assert_eq!(charge(&mut dev).reg[4] >> 3, 11);
        off(&stack.main, &mut b, &out, &mut dev);
    }
}
#[test]
fn invalid_budget_and_unqualified_sources() {
    let (h, mut b, out, mut s, mut dev) = setup();
    for total in [
        Load {
            charge_ua: 2_100_000,
            ..TOTAL
        },
        Load {
            input_ua: 2_050_000,
            ..TOTAL
        },
        Load {
            float_uv: 4_210_000,
            ..TOTAL
        },
        Load {
            float_uv: 4_090_000,
            ..TOTAL
        },
    ] {
        assert_eq!(
            s.main.allocation(Role::Parallel, FEED, total, PRIMARY),
            Err(Error::Invalid(Invalid::Grant))
        );
    }
    let mut chip = branch(&mut s.chip, &mut s.pin);
    let mut fg = sense(&mut s.fg);
    for (misc, snk) in [(9, 4), (9, 8), (9, 1), (9, 16), (1, 2), (0, 2)] {
        let cc = page(&mut b, BANK.typec);
        cc.regs[TYPE_C_MISC as usize] = misc;
        cc.regs[TYPE_C_SNK as usize] = snk;
        b.log.clear();
        assert_eq!(
            h.run(
                s.main
                    .secondary(
                        Bus {
                            control: &mut b,
                            device: &mut dev
                        },
                        &mut chip,
                        &mut fg
                    )
                    .start(&h, s.grant)
            ),
            Err(Error::Invalid(Invalid::Port))
        );
        assert!(!b.log.iter().any(|(_, _, wr, _)| *wr));
        assert_eq!(charge(&mut dev).writes, []);
        assert!(!out.parallel());
    }
}
#[test]
fn failures_at_run_time() {
    for failure in 0..5 {
        let (h, mut b, out, mut s, mut dev) = setup();
        let mut chip = branch(&mut s.chip, &mut s.pin);
        let mut fg = sense(&mut s.fg);
        h.run(
            s.main
                .secondary(
                    Bus {
                        control: &mut b,
                        device: &mut dev,
                    },
                    &mut chip,
                    &mut fg,
                )
                .start(&h, s.grant),
        )
        .unwrap();
        match failure {
            0 => page(&mut b, BANK.misc).regs[SMB_EN_CMD as usize] ^= 4,
            1 => page(&mut b, BANK.battery).regs[RT_STS as usize] |= 0x10,
            2 => b
                .target::<qpnp_model::Page>(EXTRAS[0])
                .unwrap()
                .set(0x10, 1),
            3 => charge(&mut dev).alarm(0, 2),
            _ => page(&mut b, BANK.typec).unplug = Some(0),
        }
        assert!(
            h.run(
                s.main
                    .secondary(
                        Bus {
                            control: &mut b,
                            device: &mut dev
                        },
                        &mut chip,
                        &mut fg
                    )
                    .check(&h)
            )
            .is_err()
        );
        off(&s.main, &mut b, &out, &mut dev);
        assert_eq!(s.main.state(), State::Failed);
        assert!(!out.signals().charging);
        assert_eq!(page(&mut b, BANK.usb).regs[CMD_IL as usize] & 1, 1);
        h.run(s.main.stop(&mut b, &h)).unwrap();
    }
}
#[test]
fn retry_output_inhibition() {
    let (h, mut b, out, mut s, mut dev) = setup();
    let mut chip = branch(&mut s.chip, &mut s.pin);
    let mut fg = sense(&mut s.fg);
    h.run(
        s.main
            .secondary(
                Bus {
                    control: &mut b,
                    device: &mut dev,
                },
                &mut chip,
                &mut fg,
            )
            .start(&h, s.grant),
    )
    .unwrap();
    page(&mut b, BANK.misc).stuck = Some(SMB_EN_CMD);
    assert_eq!(
        h.run(
            s.main
                .secondary(
                    Bus {
                        control: &mut b,
                        device: &mut dev
                    },
                    &mut chip,
                    &mut fg
                )
                .stop(&h)
        ),
        Err(Error::Device(Fault::Readback(SMB_EN_CMD)))
    );
    assert!(out.parallel());
    assert!(!enabled(&mut b));
    assert!(!charge(&mut dev).enabled());
    assert!(s.main.grant().is_some());
    assert_eq!(s.main.secondary_state(), GateState::Interrupted);
    page(&mut b, BANK.misc).stuck = None;
    h.run(
        s.main
            .secondary(
                Bus {
                    control: &mut b,
                    device: &mut dev,
                },
                &mut chip,
                &mut fg,
            )
            .stop(&h),
    )
    .unwrap();
    off(&s.main, &mut b, &out, &mut dev);
    page(&mut b, BANK.misc).fail = Some(SMB_EN_CMD);
    assert!(h.run(s.main.stop(&mut b, &h)).is_err());
    assert_eq!(page(&mut b, BANK.charger).regs[CHG_ENABLE as usize] & 1, 0);
    h.run(s.main.stop(&mut b, &h)).unwrap();
}
fn cut(at: usize) -> usize {
    let (h, b, out, mut s, dev) = setup();
    let count = Cell::new(0);
    let mut b = Cut {
        bus: b,
        count: &count,
        at,
    };
    let mut dev = Cut {
        bus: dev,
        count: &count,
        at,
    };
    let mut chip = branch(&mut s.chip, &mut s.pin);
    let done = {
        let mut fg = sense(&mut s.fg);
        let mut link = s.main.secondary(
            Bus {
                control: &mut b,
                device: &mut dev,
            },
            &mut chip,
            &mut fg,
        );
        let mut f = pin!(async {
            link.start(&h, s.grant).await.unwrap();
            link.check(&h).await.unwrap();
            link.stop(&h).await.unwrap();
        });
        step(f.as_mut()).is_ready()
    };
    let transfers = count.get();
    if at == usize::MAX {
        assert!(done);
    } else {
        assert!(!done);
        assert_eq!(transfers, at);
        if s.fg.state() != qcom_qg::State::Running {
            h.run(s.fg.start(&mut b, &h)).unwrap();
        }
        let mut fg = sense(&mut s.fg);
        h.run(
            s.main
                .secondary(
                    Bus {
                        control: &mut b,
                        device: &mut dev,
                    },
                    &mut chip,
                    &mut fg,
                )
                .stop(&h),
        )
        .unwrap();
    }
    off(&s.main, &mut b.bus, &out, &mut dev.bus);
    transfers
}
#[test]
fn cancellation_at_every_transfer() {
    let transfers = cut(usize::MAX);
    println!("{transfers} total SPMI + I2C");
    assert!(transfers > 150);
    for at in 1..=transfers {
        cut(at);
    }
}
#[test]
fn worker_futures() {
    let hal = hw::NopHal::new();
    let mut ctrl = Controller::new(qcom_smb5_model::CONFIG);
    let mut bus = qcom_spmi::Controller::new(
        qcom_spmi_model::windows(&hw::testing::ZeroMmio),
        qcom_spmi::Config::HOLI,
    );
    let cfg = qcom_geni::Config::holi(qcom_geni::Protocol::I2c { hz: 400_000 }, 19_200_000);
    let mut dev = qcom_geni::Controller::new(
        hw::testing::PresetMmio(&[
            (qcom_geni::regs::GENI_FW_REVISION_RO.offset, 0x300),
            (qcom_geni::regs::SE_HW_PARAM_0.offset, 0x2010_0000),
            (qcom_geni::regs::SE_HW_PARAM_1.offset, 0x2010_0000),
        ]),
        cfg,
    )
    .unwrap();
    let (_, _, _, mut s, _) = setup();
    let mut chip = branch(&mut s.chip, &mut s.pin);
    let mut fg = sense(&mut s.fg);
    let mut link = ctrl.secondary(
        Bus {
            control: &mut bus,
            device: &mut dev,
        },
        &mut chip,
        &mut fg,
    );
    let grant: Grant = s.grant;
    {
        let f = link.start(&hal, grant);
        hw::testing::assert_send(&f);
        println!("branch start {}", size_of_val(&f));
    }
    {
        let f = link.check(&hal);
        hw::testing::assert_send(&f);
        println!("branch check {}", size_of_val(&f));
    }
    {
        let f = link.stop(&hal);
        hw::testing::assert_send(&f);
        println!("branch stop {}", size_of_val(&f));
    }
}
#[test]
fn thermal_alarm_revokes_both_branches() {
    use thermal::Cooling;
    let (h, mut b, out, mut s, mut dev) = setup();
    let mut chip = branch(&mut s.chip, &mut s.pin);
    let mut fg = sense(&mut s.fg);
    h.run(
        s.main
            .secondary(
                Bus {
                    control: &mut b,
                    device: &mut dev,
                },
                &mut chip,
                &mut fg,
            )
            .start(&h, s.grant),
    )
    .unwrap();
    let result = h.run(s.main.governor(&[500]).unwrap().cool(&mut b, &h, 1));
    assert_eq!(result, Err(Invalid::Conflict.into()));
    assert!(!out.parallel() && !out.signals().charging);
    assert_eq!(s.main.secondary_state(), GateState::Interrupted);
    assert_eq!(h.run(s.main.feedback(&mut b, &h)).unwrap().secondary, None);
    h.run(
        s.main
            .secondary(
                Bus {
                    control: &mut b,
                    device: &mut dev,
                },
                &mut chip,
                &mut fg,
            )
            .stop(&h),
    )
    .unwrap();
    off(&s.main, &mut b, &out, &mut dev);
    h.run(s.main.governor(&[500]).unwrap().cool(&mut b, &h, 1))
        .unwrap();
    assert_eq!(s.main.profile().unwrap().current_ma, 500);
    assert!(!out.signals().charging);
}
