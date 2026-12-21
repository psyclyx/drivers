//! Charger detection, connector isolation and PMIC query paths.
use charger::{Gate, GateMode};
use gpio::Line;
use gpio_model::{Model, ModelConfig};
use hw::{
    Bound,
    time::{ms, us},
};
use i2c::Addr;
use i2c_model::{Indexed, SimI2c};
use max77759::{
    Condition, Controller, Error, Fault, Invalid, Mode, Rp, State, Wait,
    charging::{Config, Connector, Data, Detector, Enumeration},
    connector::{Channels, Raw},
    maxq::{Mailbox, State as MailState, Timeouts},
    regs,
};
use max77759_model::{ADDRESS, CONFIG, Maxq, Port, Target};
use sim::{DMA_BASE, FlatRegs, Sim};
use usb_pd::typec::Charger;

const DEVICE: Data = Data::Device {
    pd: false,
    bypass: false,
};
const PMIC: Addr = Addr::new(0x42);
fn world() -> (Sim<FlatRegs>, SimI2c, Controller) {
    let hal = Sim::new(FlatRegs::new(0), DMA_BASE);
    let mut b = SimI2c::new(
        Port::default()
            .bus()
            .with(PMIC, Indexed::new(Maxq::default())),
    );
    let mut ctrl = Controller::new(CONFIG);
    hal.run(ctrl.start(&mut b, &hal)).unwrap();
    (hal, b, ctrl)
}
fn model(b: &mut SimI2c) -> &mut Port {
    &mut b.bus.target_mut::<Target>(ADDRESS).unwrap().device
}
fn pmic(b: &mut SimI2c) -> &mut Maxq {
    &mut b.bus.target_mut::<Indexed<Maxq>>(PMIC).unwrap().device
}
fn alert(
    hal: &Sim<FlatRegs>,
    b: &mut SimI2c,
    ctrl: &mut Controller,
    d: &mut Detector,
    bits: u16,
    bc: u16,
) {
    let chip = model(b);
    chip.set(regs::VENDOR_ALERT, bits);
    chip.set(regs::VENDOR_BC_STATUS1, bc);
    chip.alert(regs::VENDOR);
    let irq = hal.run(ctrl.take_irq(b, hal)).unwrap();
    hal.run(d.alert(ctrl, b, hal, irq)).unwrap();
}
#[test]
fn retry_then_cdp_pulse_is_single_shot() {
    let (hal, mut b, mut ctrl) = world();
    let mut d = Detector::new(Config::LINUX);
    assert!(!hal.run(d.select(&mut ctrl, &mut b, &hal, DEVICE)).unwrap());
    alert(&hal, &mut b, &mut ctrl, &mut d, 8, 0x40);
    assert_eq!(d.charger(), None);
    for _ in 0..3 {
        alert(&hal, &mut b, &mut ctrl, &mut d, 2, 4);
    }
    assert_eq!(
        model(&mut b)
            .writes
            .iter()
            .filter(|(r, v)| *r == regs::VENDOR_BC_CTRL1 && v & 2 != 0)
            .count(),
        1
    );
    alert(&hal, &mut b, &mut ctrl, &mut d, 0x11, 2);
    assert_eq!(d.charger(), Some(Charger::Cdp));
    let start = hal.now();
    for _ in 0..2 {
        assert!(hal.run(d.select(&mut ctrl, &mut b, &hal, DEVICE)).unwrap());
    }
    assert_eq!(hal.now().since(start), ms(100));
    let chip = model(&mut b);
    assert_eq!(chip.regs[regs::VENDOR_BC_CTRL2 as usize], 0x0c);
    assert_eq!(chip.regs[regs::VENDOR_BC_CTRL1 as usize] & 1, 0);
    assert_eq!(chip.regs[regs::VENDOR_USBSW_CTRL as usize], 9);
    hal.run(d.select(&mut ctrl, &mut b, &hal, Data::Detached))
        .unwrap();
    assert_eq!(d.charger(), None);
}
#[test]
fn cancelled_pulse_requires_release() {
    let (hal, mut b, mut ctrl) = world();
    let mut d = Detector::new(Config::LINUX);
    hal.run(d.select(&mut ctrl, &mut b, &hal, DEVICE)).unwrap();
    alert(&hal, &mut b, &mut ctrl, &mut d, 0x11, 2);
    assert!(
        hal.run_within(ms(20), d.select(&mut ctrl, &mut b, &hal, DEVICE))
            .is_none()
    );
    assert_eq!(ctrl.state(), State::Pulsing);
    assert_eq!(d.path(), None);
    assert_eq!(model(&mut b).regs[regs::VENDOR_BC_CTRL2 as usize], 0x18);
    hal.run(ctrl.stop(&mut b, &hal)).unwrap();
    assert_eq!(model(&mut b).regs[regs::VENDOR_BC_CTRL2 as usize], 0x0c);
    assert_eq!(model(&mut b).regs[regs::VENDOR_USBSW_CTRL as usize], 0);
}
#[test]
fn noncompliant_sdp_needs_explicit_authorization() {
    let (hal, mut b, mut ctrl) = world();
    let mut d = Detector::new(Config {
        enumeration: Some(ms(200)),
        ..Config::LINUX
    });
    hal.run(d.select(&mut ctrl, &mut b, &hal, DEVICE)).unwrap();
    alert(&hal, &mut b, &mut ctrl, &mut d, 0x11, 1);
    hal.run(d.select(&mut ctrl, &mut b, &hal, DEVICE)).unwrap();
    assert!(d.accept_dedicated(hal.now()).is_err());
    hal.advance(ms(201));
    assert!(d.noncompliant(hal.now()));
    assert_eq!(d.ceiling(Rp::Default, 3_000_000), 100_000);
    d.accept_dedicated(hal.now()).unwrap();
    assert_eq!(d.ceiling(Rp::Default, 1_200_000), 1_200_000);
    assert!(!hal.run(d.select(&mut ctrl, &mut b, &hal, DEVICE)).unwrap());
}
#[test]
fn enumerated_current_changes_cancel_timeout() {
    let (hal, mut b, mut ctrl) = world();
    let mut d = Detector::new(Config {
        enumeration: Some(ms(10)),
        ..Config::LINUX
    });
    hal.run(d.select(&mut ctrl, &mut b, &hal, DEVICE)).unwrap();
    alert(&hal, &mut b, &mut ctrl, &mut d, 0x11, 1);
    d.enumeration(Enumeration::Super);
    hal.advance(ms(20));
    assert!(!d.noncompliant(hal.now()));
    assert_eq!(d.ceiling(Rp::Default, u32::MAX), 150_000);
    d.enumeration(Enumeration::Configured(820_000));
    assert_eq!(d.ceiling(Rp::Default, u32::MAX), 820_000);
    d.enumeration(Enumeration::Suspended);
    assert_eq!(d.ceiling(Rp::Default, u32::MAX), 2500);
    assert_eq!(d.ceiling(Rp::A3, u32::MAX), 3_000_000);
}
#[test]
fn gate_isolates_and_probes_without_external_power() {
    let (hal, mut b, mut ctrl) = world();
    let mut out = Model::new(ModelConfig {
        levels: [false],
        delay: us(1),
    });
    let mut inhibits = Vec::new();
    let mut connector = Connector {
        controller: &mut ctrl,
        outputs: &mut out,
        inlet: Some(Line {
            pin: 0usize,
            active_low: true,
        }),
        normal: Mode::Dual {
            rp: Rp::Default,
            source_first: false,
        },
        detect: Mode::Sink,
        inhibit: async |_: &mut SimI2c, on| {
            inhibits.push(on);
            Ok(())
        },
    };
    hal.run(connector.gate(&mut b, &hal, GateMode::Block))
        .unwrap();
    assert!(connector.outputs.levels()[0]);
    assert_eq!(connector.controller.state(), State::Stopped);
    hal.run(connector.gate(&mut b, &hal, GateMode::Detect))
        .unwrap();
    assert!(connector.outputs.levels()[0]);
    assert!(!hal.run(connector.plugged(&mut b, &hal)).unwrap());
    model(&mut b).regs[regs::CC_STATUS as usize] = 0x11;
    assert!(hal.run(connector.plugged(&mut b, &hal)).unwrap());
    hal.run(connector.gate(&mut b, &hal, GateMode::Block))
        .unwrap();
    model(&mut b).regs[regs::CC_STATUS as usize] = 0;
    hal.run(connector.gate(&mut b, &hal, GateMode::Open))
        .unwrap();
    assert!(!connector.outputs.levels()[0]);
    assert_eq!(inhibits, [true, true, true, true, false]);
}
#[test]
fn raw_companion_query_and_late_completion() {
    let (hal, mut b, mut ctrl) = world();
    let chip = model(&mut b);
    chip.adc = [0, 0, 128, 0, 48, 243, 91, 0];
    chip.regs[regs::CC_STATUS2 as usize] = 2;
    let raw = hal.run(ctrl.raw(&mut b, &hal, Channels::All)).unwrap();
    assert_eq!(raw.cc, [128, 48]);
    assert_eq!(raw.sbu, [243, 91]);
    let mut mb = Mailbox::new(
        PMIC,
        Timeouts {
            reply: Bound::new(ms(2), us(200)),
        },
    );
    hal.run(mb.begin(&mut b, &hal, raw)).unwrap();
    assert_eq!(
        pmic(&mut b).request,
        [0x85, 0x10, 1, 0, 0, 128, 48, 243, 91]
    );
    assert_eq!(pmic(&mut b).commits, 1);
    assert!(matches!(
        hal.run(mb.finish(&mut b, &hal, || false)),
        Err(Error::Timeout {
            waiting_for: Wait::Maxq,
            ..
        })
    ));
    assert_eq!(mb.state(), MailState::Waiting);
    assert_eq!(
        hal.run(mb.begin(&mut b, &hal, raw)),
        Err(Error::Invalid(Invalid::Busy))
    );
    pmic(&mut b).response = [0x85, 0x10, 1, 7, 8];
    let reply = hal.run(mb.finish(&mut b, &hal, || true)).unwrap();
    assert_eq!(reply.condition, Condition::Contaminant);
    let dry = hal.run(ctrl.raw(&mut b, &hal, Channels::SbuOnly)).unwrap();
    assert_eq!(dry.measurement(), None);
    hal.run(mb.begin(&mut b, &hal, dry)).unwrap();
    assert_eq!(pmic(&mut b).request, [0x85, 0x30, 0, 0, 0, 0, 0, 243, 91]);
    assert_eq!(
        hal.run(mb.finish(&mut b, &hal, || true)),
        Err(Error::Device(Fault::Reply))
    );
    assert_eq!(mb.state(), MailState::Failed);
}
#[test]
fn interrupted_companion_write_requires_reset() {
    let (hal, mut b, _) = world();
    let mut mb = Mailbox::new(PMIC, Timeouts::LINUX);
    pmic(&mut b).fail = true;
    let raw = Raw {
        channels: Channels::SbuOnly,
        sar: false,
        cc: [42; 2],
        sbu: [32, 77],
        flags: [255; 2],
    };
    assert!(hal.run(mb.begin(&mut b, &hal, raw)).is_err());
    assert_eq!(mb.state(), MailState::Posting);
    assert_eq!(
        hal.run(mb.begin(&mut b, &hal, raw)),
        Err(Error::Invalid(Invalid::Busy))
    );
}
