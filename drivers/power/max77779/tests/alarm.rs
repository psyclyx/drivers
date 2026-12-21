//! Shared INTB during ALRM1 release and interrupted gauge servicing.
use core::{pin::pin, task::Poll};
use hw::{exec::step, time::ms};
use i2c_model::{PauseAfter, SimI2c};
use max77779::{
    Charger, Controller, Error, Fault, Gauge, Invalid, Sense, Source, Timeouts,
    ctrl::alarm::{Alarm, Alerts},
    irq::Causes,
};
use max77779_model::{
    ByteBank, CHG, FG, Fault as Inject, ModelConfig, PMIC, WordBank, Words, intb,
};
use sim::{DMA_BASE, FlatRegs, Sim};

const GAUGE: u8 = Source::Gauge.bit();
const CHARGER: u8 = Source::Charger.bit();
fn bank(b: &mut SimI2c) -> &mut Words {
    &mut b.bus.target_mut::<WordBank>(FG).unwrap().device
}
fn world() -> (Sim<FlatRegs>, SimI2c, Controller, Gauge) {
    let h = Sim::new(FlatRegs::new(0), DMA_BASE);
    let mut b = SimI2c::new(ModelConfig::default().bus());
    let mut pmic = Controller::new(PMIC);
    let gauge = Gauge::new(FG, Sense::new(200).unwrap(), Timeouts::LINUX);
    let bank = bank(&mut b);
    bank.stretch_alarm(ms(351));
    bank.reg[0xe0] = Alerts::SOC.0;
    assert!(b.bus.irq_asserted(FG));
    h.run(pmic.start(&mut b, &h)).unwrap();
    assert!(intb(&mut b.bus));
    assert_eq!(h.run(pmic.pending(&mut b, &h)), Ok(GAUGE));
    (h, b, pmic, gauge)
}

#[test]
fn isolated_hold_and_new_event() {
    let (h, mut b, mut pmic, mut gauge) = world();
    let mut charger = Charger::new(CHG);
    let cause = Causes::COP_WARN;
    h.run(charger.mask(&mut b, &h, !cause.0)).unwrap();
    let a = h.run(gauge.alerts(&mut b, &h)).unwrap();
    assert_eq!(a, Alerts::SOC);
    let until = h.run(pmic.ack_gauge(&mut b, &h, &mut gauge, a)).unwrap();
    assert_eq!(until, h.now() + ms(500));
    assert_eq!(pmic.alarm(), Alarm::Waiting(FG, until));
    assert!(b.bus.irq_asserted(FG));
    assert!(!intb(&mut b.bus));
    assert_eq!(h.run(pmic.pending(&mut b, &h)), Ok(0));

    h.advance(ms(350));
    assert_eq!(
        h.run(pmic.rearm_gauge(&mut b, &h, &mut gauge)),
        Ok(Some(until))
    );
    h.run(pmic.unmask(&mut b, &h, GAUGE | CHARGER)).unwrap();
    b.bus.target_mut::<ByteBank>(CHG).unwrap().device.reg[0xb1] = cause.0.to_le_bytes()[1];
    assert!(intb(&mut b.bus));
    assert!(b.bus.irq_asserted(FG));
    assert_eq!(h.run(pmic.pending(&mut b, &h)), Ok(CHARGER));
    h.run(charger.ack(&mut b, &h, cause.0)).unwrap();
    h.run(pmic.ack(&mut b, &h, u8::MAX)).unwrap();
    assert!(!intb(&mut b.bus));

    h.advance(ms(1));
    b.bus.tick(h.now());
    assert!(!b.bus.irq_asserted(FG));
    bank(&mut b).reg[0xe0] |= Alerts::TEMP_HIGH.0;
    assert!(!intb(&mut b.bus));
    h.advance_to(until);
    assert_eq!(h.run(pmic.rearm_gauge(&mut b, &h, &mut gauge)), Ok(None));
    assert_eq!(pmic.alarm(), Alarm::Ready);
    assert!(intb(&mut b.bus));
    assert_eq!(h.run(pmic.pending(&mut b, &h)), Ok(GAUGE));
    assert_eq!(h.run(gauge.alerts(&mut b, &h)), Ok(Alerts::TEMP_HIGH));
    let mask = b.bus.target_mut::<ByteBank>(PMIC.addr).unwrap().device.reg[0x24];
    assert_eq!(!mask, GAUGE | CHARGER);
}

#[test]
fn mask_readback_and_reserved_status() {
    let (h, mut b, mut pmic, mut gauge) = world();
    bank(&mut b).inject(Some(Inject::Ignore(0xe1)));
    assert_eq!(
        h.run(gauge.mask(&mut b, &h, Alerts::CURRENT_LOW.0)),
        Err(Error::Device(Fault::Mismatch(0xe1)))
    );
    h.run(gauge.mask(&mut b, &h, Alerts::CURRENT_LOW.0))
        .unwrap();
    let raw = Alerts::MASK;
    bank(&mut b).reg[0xe0] = raw.0;
    assert_eq!(
        h.run(gauge.alerts(&mut b, &h)),
        Ok(raw.without(Alerts::CURRENT_LOW))
    );
    for a in [Alerts::ABSENT, Alerts::RESET, Alerts::NONE, Alerts(0x10)] {
        assert_eq!(
            h.run(pmic.ack_gauge(&mut b, &h, &mut gauge, a)),
            Err(Invalid::Mask.into())
        );
        assert_eq!(pmic.alarm(), Alarm::Ready);
    }
    let handled = Alerts::EVENTS.without(Alerts::CURRENT_LOW);
    let until = h
        .run(pmic.ack_gauge(&mut b, &h, &mut gauge, handled))
        .unwrap();
    assert_eq!(bank(&mut b).reg[0xe0], raw.without(handled).0);
    let mut wrong = Gauge::new(CHG, Sense::new(200).unwrap(), Timeouts::LINUX);
    assert_eq!(
        h.run(pmic.rearm_gauge(&mut b, &h, &mut wrong)),
        Err(Invalid::Service.into())
    );
    h.run(pmic.unmask(&mut b, &h, CHARGER)).unwrap();
    h.advance_to(until);
    h.run(pmic.rearm_gauge(&mut b, &h, &mut gauge)).unwrap();
    assert!(!intb(&mut b.bus));
    assert_eq!(h.run(pmic.pending(&mut b, &h)), Ok(0));
}

#[test]
fn recover_every_ack_and_rearm_without_replaying_clear() {
    let mut count = 0;
    for rearm in [false, true] {
        for nth in 1.. {
            assert!(nth < 32);
            let (h, mut b, mut pmic, mut gauge) = world();
            if rearm {
                let until = h
                    .run(pmic.ack_gauge(&mut b, &h, &mut gauge, Alerts::SOC))
                    .unwrap();
                h.advance_to(until);
            }
            let result = {
                let mut slow = PauseAfter::new(&mut b, nth);
                if rearm {
                    step(pin!(pmic.rearm_gauge(&mut slow, &h, &mut gauge))).map(|r| r.map(|_| ()))
                } else {
                    step(pin!(pmic.ack_gauge(&mut slow, &h, &mut gauge, Alerts::SOC)))
                        .map(|r| r.map(|_| ()))
                }
            };
            if let Poll::Ready(r) = result {
                r.unwrap();
                assert!(nth > 1);
                count += nth - 1;
                break;
            }
            // This could be a new occurrence of the same event.
            bank(&mut b).reg[0xe0] |= Alerts::SOC.0;
            if !rearm {
                assert_eq!(pmic.alarm(), Alarm::Interrupted(FG));
                let until = h
                    .run(pmic.rearm_gauge(&mut b, &h, &mut gauge))
                    .unwrap()
                    .unwrap();
                assert_eq!(until, h.now() + ms(500));
                assert_eq!(bank(&mut b).reg[0xff] & 0x0e, 0x0e);
                h.advance_to(until);
            }
            assert_eq!(h.run(pmic.rearm_gauge(&mut b, &h, &mut gauge)), Ok(None));
            assert_eq!(pmic.alarm(), Alarm::Ready);
            assert!(intb(&mut b.bus));
            assert_eq!(h.run(pmic.pending(&mut b, &h)), Ok(GAUGE));
            assert_eq!(h.run(gauge.alerts(&mut b, &h)), Ok(Alerts::SOC));
        }
    }
    println!("{count} interrupted gauge transfers");
}

#[test]
fn replacement_during_hold() {
    let (h, mut b, mut pmic, mut gauge) = world();
    bank(&mut b).battery(false);
    let active = h.run(gauge.alerts(&mut b, &h)).unwrap();
    assert_eq!(active, Alerts::SOC | Alerts::REMOVED | Alerts::ABSENT);
    assert_eq!(h.run(gauge.sample(&mut b, &h)), Err(Fault::Missing.into()));
    let at = h
        .run(pmic.ack_gauge(&mut b, &h, &mut gauge, active.without(Alerts::ABSENT)))
        .unwrap();
    assert_eq!(h.run(gauge.alerts(&mut b, &h)), Ok(Alerts::ABSENT));
    bank(&mut b).battery(true);
    h.advance_to(at);
    assert_eq!(h.run(pmic.rearm_gauge(&mut b, &h, &mut gauge)), Ok(None));
    assert!(intb(&mut b.bus));
    assert_eq!(h.run(gauge.alerts(&mut b, &h)), Ok(Alerts::INSERTED));
}
