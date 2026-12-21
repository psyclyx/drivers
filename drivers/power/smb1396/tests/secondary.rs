//! Independent SMB_EN, battery and input budgets over the I²C bridge.
use charger::{
    Load, Point,
    secondary::{Bus, Device, Feed, Grant, Role, Supply},
};
use core::cell::Cell;
use hw::{
    Bound,
    time::{ms, us},
};
use proptest::prelude::*;
use qcom_i2c_pmic::Controller as Bridge;
use sim::{DMA_BASE, FlatRegs, Sim};
use smb1396::{
    Controller, Error, Fault, Invalid, Limits,
    Pump::{Primary, Secondary},
    State, Wait, regs,
    secondary::{Converter, Topology},
};
use smb1396_model::{CONFIG, Fault as Inject, ModelConfig, Probe, ROUTING, bus, inject};
use std::rc::Rc;
const BOUND: Bound = Bound::new(ms(2), us(50));
fn grant(supply: Supply, role: Role, input: u32, output: u32) -> Grant {
    let primary = Load {
        float_uv: 4_200_000,
        input_ua: 300_000,
        charge_ua: 500_000,
    };
    let total = Load {
        float_uv: 4_300_000,
        input_ua: primary.input_ua + input,
        charge_ua: primary.charge_ua + output,
    };
    Grant::split(
        role,
        Feed {
            supply,
            point: Point {
                uv: 8_500_000,
                ua: total.input_ua,
            },
        },
        total,
        primary,
    )
    .unwrap()
}
fn live() -> Grant {
    grant(Supply::Pps, Role::Battery, 2_600_000, 4_500_000)
}
type World = (
    Sim<FlatRegs>,
    Bridge<i2c_model::SimI2c, 2>,
    Controller,
    Probe,
    Rc<Cell<bool>>,
);
fn world(inputs: u8) -> World {
    let h = Sim::new(FlatRegs::new(0), DMA_BASE);
    let (target, probe) = bus(ModelConfig {
        inputs,
        ..ModelConfig::default()
    });
    let gate = Rc::new(Cell::new(false));
    let line = gate.clone();
    probe.connect(move || line.get());
    let io = Bridge::new(i2c_model::SimI2c::new(target), ROUTING).unwrap();
    (h, io, Controller::new(CONFIG).unwrap(), probe, gate)
}
fn pair(controller: &mut Controller) -> Converter<'_> {
    Converter {
        controller,
        topology: Topology::Battery,
        paired: true,
        bound: BOUND,
    }
}
#[test]
fn negotiated_pump_grants() {
    for (supply, source, topology, paired, total) in [
        (
            Supply::Pps,
            regs::INPUT_USB_IN,
            Topology::Battery,
            true,
            2_200_000,
        ),
        (
            Supply::Pps,
            regs::INPUT_USB_IN,
            Topology::System,
            true,
            2_600_000,
        ),
        (
            Supply::QuickCharge3,
            regs::INPUT_USB_IN,
            Topology::Battery,
            true,
            2_250_000,
        ),
        (
            Supply::QuickCharge3,
            regs::INPUT_USB_IN,
            Topology::System,
            true,
            2_600_000,
        ),
        (
            Supply::Wireless,
            regs::INPUT_WLS_IN,
            Topology::Battery,
            false,
            2_250_000,
        ),
        (
            Supply::Wireless,
            regs::INPUT_WLS_IN,
            Topology::System,
            true,
            2_600_000,
        ),
    ] {
        let (h, mut io, mut c, probe, gate) = world(source);
        let auth = grant(supply, topology.role(), 2_600_000, 4_500_000);
        let (_, plan, load) = topology.plan(Limits::DEVICE, paired, auth).unwrap();
        assert_eq!(load.input_ua, total);
        assert_eq!(
            load.charge_ua,
            if topology == Topology::Battery {
                total * 2
            } else {
                0
            }
        );
        assert_eq!(plan.dual(), supply != Supply::QuickCharge3 && paired);
        let mut adapter = Converter {
            controller: &mut c,
            topology,
            paired,
            bound: BOUND,
        };
        let mut buses = Bus {
            control: &mut (),
            device: &mut io,
        };
        h.run(adapter.prepare(&mut buses, &h, auth)).unwrap();
        assert!(probe.limits().iter().all(|&n| n == 0));
        gate.set(true);
        h.run(adapter.enable(&mut buses, &h, auth)).unwrap();
        assert_eq!(adapter.controller.plan(), Some(plan));
        h.run(adapter.check(&mut buses, &h, auth)).unwrap();
        assert_eq!(probe.limits().last(), Some(&total));
        assert!(probe.limits().iter().all(|&n| n <= total));
        gate.set(false);
        h.run(adapter.stop(&mut buses, &h)).unwrap();
        assert_eq!(probe.limits().last(), Some(&0));
        assert_eq!(c.state(), State::Stopped);
    }
}
#[test]
fn reject_unsupported_topology_and_supply() {
    let (h, mut io, mut c, probe, _) = world(regs::INPUT_USB_IN);
    let mut adapter = pair(&mut c);
    let mut buses = Bus {
        control: &mut (),
        device: &mut io,
    };
    for (role, supply) in [
        (Role::System, Supply::Pps),
        (Role::Parallel, Supply::Pps),
        (Role::Battery, Supply::Usb),
        (Role::Battery, Supply::Pd),
        (Role::Battery, Supply::QuickCharge2),
    ] {
        let bad = grant(supply, role, 2_000_000, 3_000_000);
        assert_eq!(
            h.run(adapter.prepare(&mut buses, &h, bad)),
            Err(Invalid::Source.into())
        );
    }
    assert_eq!(probe.limits(), [] as [u32; 0]);
    h.run(adapter.prepare(&mut buses, &h, live())).unwrap();
    let wrong = grant(Supply::Pps, Role::Battery, 2_600_000, 4_500_001);
    assert_eq!(
        h.run(adapter.enable(&mut buses, &h, wrong)),
        Err(Invalid::State.into())
    );
    assert_eq!(adapter.controller.state(), State::Idle);
}
#[test]
fn external_permission_and_soft_start_are_bounded() {
    for fail in 0..4 {
        let (h, mut io, mut c, probe, gate) = world(regs::INPUT_USB_IN);
        let mut adapter = pair(&mut c);
        let mut buses = Bus {
            control: &mut (),
            device: &mut io,
        };
        gate.set(fail == 0);
        let prepare = h.run(adapter.prepare(&mut buses, &h, live()));
        if fail == 0 {
            assert_eq!(prepare, Err(Invalid::Source.into()));
        } else {
            prepare.unwrap();
            gate.set(fail >= 2);
            inject(
                &mut buses.device.bus_mut().bus,
                Secondary,
                Inject::Stuck(true),
            );
            if fail == 3 {
                assert!(
                    h.run_within(us(20), adapter.enable(&mut buses, &h, live()))
                        .is_none()
                );
                assert_eq!(adapter.controller.state(), State::Enabled);
                gate.set(false);
                h.run(adapter.stop(&mut buses, &h)).unwrap();
            } else {
                let err = h.run(adapter.enable(&mut buses, &h, live())).unwrap_err();
                assert!(
                    matches!(err,Error::Timeout{waiting_for,..} if waiting_for==if fail==1{Wait::Permission}else{Wait::Switching})
                );
            }
        }
        assert_eq!(c.state(), State::Stopped);
        assert_eq!(probe.limits().last(), Some(&0));
    }
}
#[test]
fn verify_hardware_before_grant() {
    for (pump, fail) in [
        (Primary, Inject::LoseLimit),
        (Secondary, Inject::LoseLimit),
        (Primary, Inject::Lost(regs::PERPH0_SSUPPLY_CFG0)),
        (Primary, Inject::Lost(regs::MISC_CFG0)),
        (Secondary, Inject::Lost(regs::NOLOCK_SPARE)),
    ] {
        let (h, mut io, mut c, probe, _) = world(regs::INPUT_USB_IN);
        inject(&mut io.bus_mut().bus, pump, fail);
        let mut adapter = pair(&mut c);
        let mut buses = Bus {
            control: &mut (),
            device: &mut io,
        };
        let err = h.run(adapter.prepare(&mut buses, &h, live())).unwrap_err();
        assert_eq!(err, Error::Device(Fault::Readback(pump as u8)));
        h.run(adapter.stop(&mut buses, &h)).unwrap();
        assert!(probe.limits().iter().all(|&x| x == 0));
    }
}
#[test]
fn incorrect_input_rejected_before_start() {
    for input in [
        0,
        regs::INPUT_WLS_IN,
        regs::INPUT_WLS_IN | regs::INPUT_USB_IN,
    ] {
        let (h, mut io, mut c, probe, gate) = world(input);
        let mut adapter = pair(&mut c);
        let mut buses = Bus {
            control: &mut (),
            device: &mut io,
        };
        h.run(adapter.prepare(&mut buses, &h, live())).unwrap();
        gate.set(true);
        assert_eq!(
            h.run(adapter.enable(&mut buses, &h, live())),
            Err(Invalid::Source.into())
        );
        assert!(probe.limits().iter().all(|&n| n == 0));
    }
}
#[test]
fn revoke_on_alarm_drift_and_disconnect() {
    for (pump, fail) in [
        (Primary, Inject::Unplug),
        (Primary, Inject::Permission(false)),
        (Secondary, Inject::Stuck(true)),
        (Primary, Inject::Register(regs::IIN_SS_DAC_TARGET, 5)),
        (Secondary, Inject::Register(regs::IIN_SS_DAC_TARGET, 5)),
        (
            Primary,
            Inject::Register(regs::SWITCHER_OFF_FAULT, regs::DIV2_IREV_LATCH),
        ),
        (
            Secondary,
            Inject::Register(regs::SWITCHER_OFF_FAULT, regs::TEMP_SHDWN),
        ),
        (
            Secondary,
            Inject::Register(regs::PERPH0_CFG_SDCDC, regs::EN_WIN_UV_BIT),
        ),
        (
            Primary,
            Inject::Register(regs::INPUT_STATUS, regs::INPUT_WLS_IN),
        ),
    ] {
        let (h, mut io, mut c, probe, gate) = world(regs::INPUT_USB_IN);
        let mut adapter = pair(&mut c);
        let mut buses = Bus {
            control: &mut (),
            device: &mut io,
        };
        h.run(adapter.prepare(&mut buses, &h, live())).unwrap();
        gate.set(true);
        h.run(adapter.enable(&mut buses, &h, live())).unwrap();
        inject(&mut buses.device.bus_mut().bus, pump, fail);
        assert!(
            h.run(adapter.check(&mut buses, &h, live())).is_err(),
            "{pump:?} {fail:?}"
        );
        assert_eq!(c.state(), State::Stopped);
        assert_eq!(probe.limits().last(), Some(&0));
    }
}
#[test]
fn futures() {
    let h = hw::NopHal::new();
    let mut i2c = qcom_geni::Controller::new(
        hw::testing::PresetMmio(&[
            (qcom_geni::regs::GENI_FW_REVISION_RO.offset, 0x300),
            (qcom_geni::regs::SE_HW_PARAM_0.offset, 0x2010_0000),
            (qcom_geni::regs::SE_HW_PARAM_1.offset, 0x2010_0000),
        ]),
        qcom_geni::Config::holi(qcom_geni::Protocol::I2c { hz: 400_000 }, 19_200_000),
    )
    .unwrap();
    let mut io = Bridge::new(&mut i2c, ROUTING).unwrap();
    let mut c = Controller::new(CONFIG).unwrap();
    let mut adapter = pair(&mut c);
    let mut buses = Bus {
        control: &mut (),
        device: &mut io,
    };
    {
        let f = adapter.prepare(&mut buses, &h, live());
        hw::testing::assert_send(&f);
        println!("prepare {}", size_of_val(&f));
    }
    {
        let f = adapter.enable(&mut buses, &h, live());
        hw::testing::assert_send(&f);
        println!("permission {}", size_of_val(&f));
    }
    {
        let f = adapter.check(&mut buses, &h, live());
        hw::testing::assert_send(&f);
        println!("monitor {}", size_of_val(&f));
    }
}
proptest! {
    #[test]
    fn grant_split(input in 1u32..11_000_000,battery in 1u32..14_000_000,qc in any::<bool>(),paired in any::<bool>()){
        let g=grant(if qc{Supply::QuickCharge3}else{Supply::Pps},Role::Battery,input,battery);
        let p=Topology::Battery.plan(Limits::DEVICE,paired,g);
        let cap=input.min(battery/2);
        prop_assert_eq!(p.is_ok(),cap>=1_000_000);
        if let Ok((_,p,load))=p{
            prop_assert_eq!(p.dual(),paired&&!qc&&cap>=2_000_000);
            prop_assert!(g.allows(load));
            prop_assert_eq!(load.input_ua,p.primary_ua+p.secondary_ua);
            prop_assert_eq!(load.charge_ua,load.input_ua*2);
        }
    }
}
