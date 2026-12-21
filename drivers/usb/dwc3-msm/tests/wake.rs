//! Combined PHY wake on an MPM parent, and separate D+ and D− lines.
mod common;
use common::{HOST, SLEEP, world};
use dwc3_msm::{
    Link, Request, Resource as R, Suspend, Wake,
    wake::{Pins, Utmi},
};
use hw::Mmio;
use hw::irq::Trigger::{Falling, High, Rising};
use qcom_mpm::{Config, Controller, Pin};
use qcom_mpm_model::{IPC_BASE, Model};
use qmp_usbdp as qmp;
use sim::{DMA_BASE, Sim};

#[test]
fn pdc_lines_select_only_the_expected_edges() {
    let pins = Pins {
        utmi: Some(Utmi::Separate { dp: 7, dm: 8 }),
        pipe: Some(4),
    };
    for (link, first) in [(Link::Low, 8), (Link::High, 7), (Link::Full, 7)] {
        let plan = pins.plan(HOST, Suspend { link, ..SLEEP }).unwrap();
        assert_eq!(plan.collect::<Vec<_>>(), [(first, Falling), (4, High)]);
    }
    for link in [Link::Empty, Link::Super] {
        let plan = pins.plan(HOST, Suspend { link, ..SLEEP }).unwrap();
        assert_eq!(
            plan.collect::<Vec<_>>(),
            [(7, Rising), (8, Rising), (4, High)]
        );
    }
    let mixed = Suspend {
        usb2: Wake::Power,
        ..SLEEP
    };
    assert_eq!(
        pins.plan(HOST, mixed).unwrap().collect::<Vec<_>>(),
        [(4, High)]
    );
    for invalid in [
        Pins { pipe: None, ..pins },
        Pins {
            pipe: Some(7),
            ..pins
        },
        Pins { utmi: None, ..pins },
        Pins {
            utmi: Some(Utmi::Combined(4)),
            ..pins
        },
        Pins {
            utmi: Some(Utmi::Separate { dp: 8, dm: 8 }),
            ..pins
        },
    ] {
        assert!(invalid.plan(HOST, SLEEP).is_err());
    }
}

#[test]
fn combined_and_lfps_wake_stay_pending_until_the_phys_resume() {
    let (s, mut c) = world();
    let parent = Sim::new(Model::default(), DMA_BASE);
    let m = parent.mmio();
    let mut mpm = Controller::new(m.window(0), m.window(IPC_BASE), Config::HOLI);
    mpm.start(&parent).unwrap();
    let hs = Pin::new(17).unwrap();
    let ss = Pin::new(38).unwrap();
    let inputs = Pins {
        utmi: Some(Utmi::Combined(hs)),
        pipe: Some(ss),
    };
    let utmi = Sim::new(
        qusb2_model::Qusb2Model::new(qusb2_model::ModelConfig::default()),
        DMA_BASE,
    );
    let pipe = Sim::new(
        qmp_usbdp_model::QmpModel::new(qmp_usbdp_model::ModelConfig::default()),
        DMA_BASE,
    );
    let mut usb2 = qusb2::Controller::new(utmi.mmio(), qusb2::Config::new(&[])).unwrap();
    let mut usb3 = qmp::Controller::new(pipe.mmio(), qmp::Config::V3).unwrap();
    let mut utmi_ops = qusb2_model::resources(&utmi);
    let mut pipe_ops = qmp_usbdp_model::resources(&pipe);
    let mut provider = dwc3_msm_model::resources(&s);
    let mut op = async |req: Request| {
        assert!(provider(req).await);
        match (req.resource, req.enable) {
            (R::HsPhy, true) => utmi
                .run(usb2.start(
                    &utmi,
                    &mut utmi_ops,
                    qusb2::Role::Host,
                    qusb2::Inputs::default(),
                ))
                .unwrap(),
            (R::SsPhy, true) => pipe
                .run(usb3.start(
                    &pipe,
                    &mut pipe_ops,
                    qmp::Route {
                        mode: qmp::Mode::UsbCombo,
                        orientation: qmp::Orientation::Normal,
                    },
                ))
                .unwrap(),
            (R::HsSleep, true) => utmi
                .run(usb2.suspend(&utmi, &mut utmi_ops, qusb2::Line::Idle))
                .unwrap(),
            (R::SsSleep, true) => pipe
                .run(usb3.suspend(&pipe, &mut pipe_ops, qmp::Wake::SuperSpeed))
                .unwrap(),
            (R::WakeRouting, true) => {
                for (pin, trigger) in inputs.for_request(req).unwrap() {
                    assert_eq!(trigger, High);
                    parent
                        .run(mpm.configure(&parent, pin, trigger, true))
                        .unwrap();
                }
                parent.run(mpm.prepare(&parent, None)).unwrap();
                mpm.enter_sleep(&parent).unwrap();
            }
            (R::WakeRouting, false) => {
                assert!(parent.irq_asserted() && utmi.irq_asserted() && pipe.irq_asserted());
                let raw = mpm.irq_handle().take_irq().unwrap();
                let wake = mpm.on_irq(&parent, raw).unwrap();
                assert!(wake.pending.has(hs) && wake.pending.has(ss));
                assert_eq!(wake.replay().count(), 0);
                for (pin, _) in inputs.for_request(req).unwrap() {
                    parent.run(mpm.enable(&parent, pin, false)).unwrap();
                }
                parent.with_device(|m, _| m.finish());
            }
            (R::SsSleep, false) => {
                assert_eq!(pipe.run(usb3.resume(&pipe, &mut pipe_ops)).unwrap().0, 2);
            }
            (R::HsSleep, false) => utmi.run(usb2.resume(&utmi, &mut utmi_ops)).unwrap(),
            (R::HsPhy, false) => utmi.run(usb2.stop(&utmi, &mut utmi_ops)).unwrap(),
            (R::SsPhy, false) => pipe.run(usb3.stop(&pipe, &mut pipe_ops)).unwrap(),
            _ => {}
        }
        true
    };
    s.run(c.start(&s, &mut op, HOST)).unwrap();
    s.run(c.suspend(&s, &mut op, SLEEP)).unwrap();
    assert!(!parent.irq_asserted());
    utmi.with_device(|m, _| m.set_lines(true, false));
    pipe.with_device(|m, _| m.wake(true));
    parent.with_device(|m, _| {
        m.input(hs, utmi.irq_asserted());
        m.input(ss, pipe.irq_asserted());
    });
    assert!(parent.irq_asserted());
    s.run(c.resume(&s, &mut op)).unwrap();
    assert!(!parent.irq_asserted() && !utmi.irq_asserted() && !pipe.irq_asserted());
    s.run(c.stop(&s, &mut op)).unwrap();
    parent.run(mpm.stop(&parent)).unwrap();
    utmi.with_device(|m, _| assert_eq!(m.violations(), 0));
    pipe.with_device(|m, _| assert_eq!(m.violations(), 0));
    s.with_device(|m, _| assert!(m.violations().is_empty(), "{:?}", m.violations()));
}
