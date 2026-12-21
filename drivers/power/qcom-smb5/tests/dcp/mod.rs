//! Exercise ADC5, QG, a USB load step and primary JEITA on one SPMI adapter.
use crate::battery::{CAL, sample};
use crate::{
    adapter::{ADC, CHANNEL, SETTINGS, populate},
    profile::{MITIGATION, PLAN},
    target,
};
use adc::{Voltage, Window};
use core::pin::pin;
use hw::{exec::step, time::s};
use qcom_smb5::{
    Controller, Error, Fault, Input, Invalid, State,
    oplus::{Decision, INTERVAL, Observation, Session, Stop},
    regs::{
        CHG_ENABLE, CHG_STATUS, CHG_TEMP, CMD_IL, FCC, FLOAT_VOLTAGE, JEITA_HARD, TCCC_TERM,
        USB_LIMIT,
    },
    sweep::{Request, Timing},
};
use qcom_smb5_model::{BANK, CONFIG, Page, Source};
use sim::{DMA_BASE, FlatRegs, Sim};
use spmi_model::{PauseAfter, TargetBus};

type Hal = Sim<FlatRegs>;
fn page(bus: &mut TargetBus) -> &mut [u8; 256] {
    &mut bus.target::<Page>(BANK.charger).unwrap().regs
}
fn usb(bus: &mut TargetBus, reg: u8) -> u8 {
    bus.target::<Page>(BANK.usb).unwrap().regs[reg as usize]
}
fn setup() -> (Hal, TargetBus, Controller, Observation) {
    let h = Sim::new(FlatRegs::new(0), DMA_BASE);
    let (mut b, signal) = qcom_smb5_model::wired();
    populate(&mut b, signal, Source::Dcp);
    b.attach(
        qcom_qg_model::PAGE,
        qcom_qg_model::Gauge::new(qcom_qg_model::ModelConfig::default()),
    );
    let mut ctrl = Controller::new(CONFIG);
    h.run(ctrl.start(&mut b, &h)).unwrap();
    h.run(ctrl.thermal(&mut b, &h, MITIGATION, Some(PLAN.trips)))
        .unwrap();
    page(&mut b)[TCCC_TERM as usize] = 0xa0;
    assert_eq!(
        h.run(ctrl.taper_current(&mut b, &h, CAL.termination_ma)),
        Ok(200)
    );
    assert_eq!(page(&mut b)[TCCC_TERM as usize], 0xa4);
    let mut adc = qcom_vadc::Controller::new(ADC);
    h.run(adc.start(&mut b, &h)).unwrap();
    let mut gauge = qcom_qg::Controller::new(qcom_qg_model::CONFIG);
    h.run(gauge.start(&mut b, &h)).unwrap();
    let cell = h.run(gauge.latest(&mut b, &h)).unwrap();
    let charge = qcom_qg::charge::Charge::new(4_100_000, 4800).unwrap();
    let pack = charge.pack(cell, 25_000).unwrap();
    assert!(pack.current_ua > 0);
    let request = Request {
        pack,
        vbus: Window::around(5_000_000, SETTINGS.tolerance_uv),
        target_ma: 1500,
        ceiling_ma: 1800,
        timing: Timing::LINUX,
    };
    let limit = h
        .run(ctrl.qualify(&mut b, &h, &mut adc, CHANNEL, request))
        .unwrap();
    assert_eq!(limit.current_ma, 1500);
    let vbus_uv = h.run(adc.microvolts(&mut b, &h, CHANNEL)).unwrap();
    let mut reading = Observation {
        pack,
        vbus_uv,
        ..sample(h.now())
    };
    reading.authorized.as_mut().unwrap().input_ua = u32::from(limit.current_ma) * 1000;
    b.log.clear();
    (h, b, ctrl, reading)
}
#[test]
fn run_and_refresh() {
    let (h, mut bus, mut ctrl, mut reading) = setup();
    let mut worker = Session::new(&CAL, h.now()).unwrap();
    let apply = |worker: &mut Session<'_>,
                 ctrl: &mut Controller,
                 bus: &mut TargetBus,
                 mut reading: Observation| {
        reading.at = h.now();
        let outcome = h
            .run(worker.dedicated(ctrl, bus, &h, reading, PLAN))
            .unwrap();
        h.advance(INTERVAL);
        outcome
    };
    target(apply(&mut worker, &mut ctrl, &mut bus, reading));
    assert_eq!(page(&mut bus)[CHG_ENABLE as usize] & 1, 1);
    assert_eq!(page(&mut bus)[FCC as usize], 30);
    bus.log.clear();
    target(apply(&mut worker, &mut ctrl, &mut bus, reading));
    assert!(bus.log.iter().all(|e| !e.2));
    reading.activity.call = true;
    target(apply(&mut worker, &mut ctrl, &mut bus, reading));
    assert_eq!(usb(&mut bus, USB_LIMIT), 22);
    reading.activity.call = false;
    reading.pack.temperature_mc = 45_000;
    reading.pack.voltage_uv = 3_900_000;
    page(&mut bus)[CHG_TEMP as usize] = 32;
    target(apply(&mut worker, &mut ctrl, &mut bus, reading));
    assert_eq!(usb(&mut bus, USB_LIMIT), 22);
    assert_eq!(page(&mut bus)[FCC as usize], 13);
    assert_eq!(page(&mut bus)[FLOAT_VOLTAGE as usize], 40);
    reading.pack.temperature_mc = 52_000;
    assert_eq!(
        apply(&mut worker, &mut ctrl, &mut bus, reading),
        Decision::Stop(Stop::Hot)
    );
    assert_eq!(page(&mut bus)[CHG_ENABLE as usize] & 1, 0);
    reading.pack.temperature_mc = 25_000;
    page(&mut bus)[CHG_TEMP as usize] = 0;
    target(apply(&mut worker, &mut ctrl, &mut bus, reading));
    page(&mut bus)[CHG_STATUS as usize] = 5;
    assert_eq!(
        apply(&mut worker, &mut ctrl, &mut bus, reading),
        Decision::Full
    );
    assert_eq!(page(&mut bus)[CHG_ENABLE as usize] & 1, 0);
    reading.authorized = None;
    assert_eq!(
        apply(&mut worker, &mut ctrl, &mut bus, reading),
        Decision::Stop(Stop::Permission)
    );
    assert_eq!(usb(&mut bus, CMD_IL) & 1, 1);
}
#[test]
fn retain_rechecks_trip_registers_and_caps() {
    let (h, mut b, mut c, mut reading) = setup();
    let mut worker = Session::new(&CAL, h.now()).unwrap();
    target(
        h.run(worker.dedicated(&mut c, &mut b, &h, reading, PLAN))
            .unwrap(),
    );
    h.advance(INTERVAL);
    reading.at = h.now();
    page(&mut b)[JEITA_HARD as usize] ^= 1;
    let result = h.run(worker.dedicated(&mut c, &mut b, &h, reading, PLAN));
    assert_eq!(result, Err(Error::Device(Fault::Readback(JEITA_HARD))));
    assert_eq!(c.state(), State::Failed);
    assert_eq!(page(&mut b)[CHG_ENABLE as usize] & 1, 0);
    assert_eq!(usb(&mut b, CMD_IL) & 1, 1);
}

fn cut(at: usize) -> usize {
    let (h, b, mut c, mut reading) = setup();
    let mut b = PauseAfter::new(b, at);
    let mut worker = Session::new(&CAL, h.now()).unwrap();
    reading.activity.call = true;
    {
        let mut command = pin!(worker.dedicated(&mut c, &mut b, &h, reading, PLAN));
        let outcome = step(command.as_mut());
        if at == 0 {
            assert!(matches!(
                outcome,
                core::task::Poll::Ready(Ok(Decision::Charge(_)))
            ));
        } else {
            assert!(outcome.is_pending(), "{at}");
        }
    }
    let mut bus = b.into_inner();
    let n = bus.log.len();
    h.run(c.stop(&mut bus, &h)).unwrap();
    assert_eq!(page(&mut bus)[CHG_ENABLE as usize] & 1, 0);
    assert!(usb(&mut bus, USB_LIMIT) <= 30);
    h.run(c.start(&mut bus, &h)).unwrap();
    n
}

#[test]
fn cancel_before_and_after_enabling() {
    let n = cut(0);
    for i in 1..=n {
        assert_eq!(cut(i), i);
    }
    eprintln!("{n} software charger transfers");
}

#[test]
fn reject_stale_permissions_and_unqualified_input() {
    for stale in [true, false] {
        let (h, mut bus, mut ctrl, reading) = setup();
        let mut worker = Session::new(&CAL, h.now()).unwrap();
        if stale {
            h.advance(s(5));
        } else {
            h.run(ctrl.usb(&mut bus, &h, Input::Automatic(500)))
                .unwrap();
        }
        let result = h.run(worker.dedicated(&mut ctrl, &mut bus, &h, reading, PLAN));
        if stale {
            assert_eq!(result, Err(Error::Invalid(Invalid::State)));
        } else {
            assert!(matches!(result, Err(Error::Device(Fault::Readback(_)))));
        }
        assert_eq!(usb(&mut bus, CMD_IL) & 1, 1);
        assert_eq!(page(&mut bus)[CHG_ENABLE as usize] & 1, 0);
    }
}

#[test]
fn verify_analog_threshold_before_reconfiguration() {
    let (h, mut bus, mut ctrl, _) = setup();
    for invalid in [0, 49, 751] {
        assert_eq!(
            h.run(ctrl.taper_current(&mut bus, &h, invalid)),
            Err(Error::Invalid(Invalid::Limit))
        );
    }
    assert_eq!(bus.log, []);
    bus.target::<Page>(BANK.charger).unwrap().stuck = Some(TCCC_TERM);
    assert_eq!(
        h.run(ctrl.taper_current(&mut bus, &h, 500)),
        Err(Error::Device(Fault::Readback(TCCC_TERM)))
    );
    assert_eq!(ctrl.state(), State::Failed);
}

#[test]
fn send() {
    let h = hw::NopHal::new();
    let mut c = Controller::new(CONFIG);
    let mut bus = qcom_spmi::Controller::new(
        qcom_spmi_model::windows(&hw::testing::ZeroMmio),
        qcom_spmi::Config::HOLI,
    );
    let input = sample(hw::Instant::ZERO);
    let mut worker = Session::new(&CAL, input.at).unwrap();
    let f = worker.dedicated(&mut c, &mut bus, &h, input, PLAN);
    hw::testing::assert_send(&f);
    println!("dedicated charger {}", size_of_val(&f));
}
