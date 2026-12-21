//! Source comparator, delayed ADC, loss of drive and cancellation.
use charger::pd::{Interrupt, Phy};
use core::pin::pin;
use hw::{exec::step, time::ms};
use i2c_model::{PauseAfter, SimI2c};
use max77759::{
    Controller, Error, Fault, Invalid, Orientation, Vbus,
    boost::{Config, State},
    policy::Link,
    regs::*,
};
use max77759_model::{ADDRESS, CONFIG, Port, Target};
use proptest::prelude::*;
use sim::{DMA_BASE, FlatRegs, Sim};

const MONITOR: Config = Config::linux(8250);

fn port(b: &mut SimI2c) -> &mut Port {
    &mut b.bus.target_mut::<Target>(ADDRESS).unwrap().device
}
fn setup() -> (Sim<FlatRegs>, SimI2c, Controller) {
    let s = Sim::new(FlatRegs::new(0), DMA_BASE);
    let mut b = SimI2c::new(Port::new(0x79, 2).bus());
    let mut c = Controller::with_boost_protection(CONFIG, MONITOR).unwrap();
    s.run(c.start(&mut b, &s)).unwrap();
    assert_eq!(port(&mut b).regs[POWER_STATUS_MASK as usize], 0xbf);
    (s, b, c)
}
fn high(port: &mut Port, mv: u16) {
    port.vbus(mv);
    port.source_high(true);
}
fn enabled(b: &mut SimI2c) -> bool {
    port(b).regs[VENDOR_EXTBST_CTRL as usize] & 1 != 0
}

#[test]
fn comparator_must_match_the_external_path() {
    let (s, mut b, mut c) = setup();
    high(port(&mut b), 12500);
    assert!(s.run(c.take_irq(&mut b, &s)).unwrap().power());
    assert_eq!(c.boost_state(), Some(State::Armed));
    assert_eq!(
        s.run(c.boost(&mut b, &s, true)),
        Err(Error::Invalid(Invalid::Sourcing))
    );
    port(&mut b).source_high(false);
    port(&mut b).vbus(0);
    s.run(c.boost(&mut b, &s, true)).unwrap();
    assert_eq!(
        s.run(c.force_discharge(&mut b, &s, true)),
        Err(Error::Invalid(Invalid::Sourcing))
    );
    port(&mut b).vbus(9000);
    s.run(c.take_irq(&mut b, &s)).unwrap();
    assert!(enabled(&mut b));
    assert_eq!(c.boost_state(), Some(State::Armed));
    port(&mut b).source_high(true);
    assert_eq!(port(&mut b).word(ALERT), 2);
    let irq = s.run(c.take_irq(&mut b, &s)).unwrap();
    assert!(irq.power());
    assert!(!enabled(&mut b));
    assert_eq!(c.boost_state(), Some(State::Tripped(9000)));
    let status = s.run(c.status(&mut b, &s)).unwrap();
    assert!(status.present() && !status.sourcing());
    assert_eq!(status.mv, 9000);
}
#[test]
fn recheck_without_new_irq_signals_loss() {
    let (s, mut b, mut c) = setup();
    s.run(c.boost(&mut b, &s, true)).unwrap();
    high(port(&mut b), MONITOR.clear_mv);
    s.run(c.take_irq(&mut b, &s)).unwrap();
    let at = s.now().saturating_add(ms(1000));
    assert_eq!(c.boost_state(), Some(State::Recheck(at)));
    s.advance(ms(999));
    port(&mut b).alert(2);
    s.run(c.take_irq(&mut b, &s)).unwrap();
    assert_eq!(c.boost_state(), Some(State::Recheck(at)));
    port(&mut b).set(VBUS_VOLTAGE, MONITOR.clear_mv / 25 + 1);
    assert_eq!(s.run(c.take_irq(&mut b, &s)).unwrap().bits, 0);
    assert!(enabled(&mut b));
    s.advance_to(at);
    let mut link = Link {
        controller: &mut c,
        line: Orientation::Cc1,
        cable: false,
        notify: |_| panic!(),
    };
    assert_eq!(
        s.run(link.poll(&mut b, &s)).unwrap().interrupt,
        Some(Interrupt::Loss)
    );
    assert_eq!(c.boost_state(), Some(State::Tripped(MONITOR.clear_mv + 25)));
    assert!(!enabled(&mut b));
}
#[test]
fn stale_deadline_and_false_positive() {
    let (s, mut b, mut c) = setup();
    for cancel in 0..3 {
        port(&mut b).source_high(false);
        port(&mut b).vbus(0);
        s.run(c.boost(&mut b, &s, true)).unwrap();
        high(port(&mut b), 6500);
        s.run(c.take_irq(&mut b, &s)).unwrap();
        assert!(matches!(c.boost_state(), Some(State::Recheck(_))));
        match cancel {
            1 => s.run(c.boost(&mut b, &s, false)).unwrap(),
            2 => port(&mut b).source_high(false),
            _ => (),
        }
        s.advance(ms(1000));
        s.run(c.take_irq(&mut b, &s)).unwrap();
        assert_eq!(c.boost_state(), Some(State::Armed));
        port(&mut b).set(VBUS_VOLTAGE, 500);
        s.advance(ms(1000));
        s.run(c.take_irq(&mut b, &s)).unwrap();
        assert_eq!(c.boost_state(), Some(State::Armed));
        assert_eq!(enabled(&mut b), cancel != 1);
        s.run(c.boost(&mut b, &s, false)).unwrap();
    }
}
#[test]
fn trip_survives_restart_and_requires_safe_zero() {
    let (s, mut b, mut c) = setup();
    port(&mut b).regs[VENDOR_EXTBST_CTRL as usize] = 0x81;
    high(port(&mut b), 13500);
    s.run(c.start(&mut b, &s)).unwrap();
    assert_eq!(port(&mut b).regs[VENDOR_EXTBST_CTRL as usize], 0x80);
    assert_eq!(c.boost_state(), Some(State::Tripped(13500)));
    port(&mut b).alert(HARD_RESET);
    s.run(c.take_irq(&mut b, &s)).unwrap();
    assert_eq!(port(&mut b).regs[POWER_STATUS_MASK as usize], 0xbf);
    s.run(c.stop(&mut b, &s)).unwrap();
    s.run(c.start(&mut b, &s)).unwrap();
    assert_eq!(c.boost_state(), Some(State::Tripped(13500)));
    assert_eq!(
        s.run(c.vbus(&mut b, &s, Vbus::Source)),
        Err(Error::Invalid(Invalid::Sourcing))
    );
    assert_eq!(
        s.run(c.fast_swap(&mut b, &s, true)),
        Err(Error::Invalid(Invalid::Sourcing))
    );
    assert_eq!(
        s.run(c.boost(&mut b, &s, true)),
        Err(Error::Invalid(Invalid::Sourcing))
    );
    assert_eq!(
        s.run(c.rearm_boost(&mut b, &s)),
        Err(Error::Invalid(Invalid::Powered))
    );
    port(&mut b).vbus(0);
    assert_eq!(
        s.run(c.rearm_boost(&mut b, &s)),
        Err(Error::Invalid(Invalid::Powered))
    );
    port(&mut b).source_high(false);
    port(&mut b).vbus(1200);
    assert_eq!(
        s.run(c.rearm_boost(&mut b, &s)),
        Err(Error::Invalid(Invalid::Powered))
    );
    port(&mut b).vbus(0);
    s.run(c.rearm_boost(&mut b, &s)).unwrap();
    assert!(!enabled(&mut b));
    s.run(c.boost(&mut b, &s, true)).unwrap();
    assert!(enabled(&mut b));
}
#[test]
fn missing_write_retains_inhibit_and_alert() {
    let (s, mut b, mut c) = setup();
    port(&mut b).ignore = Some(VENDOR_EXTBST_CTRL);
    assert_eq!(
        s.run(c.boost(&mut b, &s, true)),
        Err(Error::Device(Fault::Boost(0)))
    );
    s.run(c.boost(&mut b, &s, true)).unwrap();
    high(port(&mut b), 9500);
    port(&mut b).ignore = Some(VENDOR_EXTBST_CTRL);
    assert_eq!(
        s.run(c.take_irq(&mut b, &s)),
        Err(Error::Device(Fault::Boost(1)))
    );
    assert!(enabled(&mut b));
    assert_eq!(c.boost_state(), Some(State::Clearing(9500)));
    assert_ne!(port(&mut b).word(ALERT) & 2, 0);
    assert_eq!(
        s.run(c.rearm_boost(&mut b, &s)),
        Err(Error::Invalid(Invalid::State))
    );
    port(&mut b).source_high(false);
    port(&mut b).vbus(0);
    s.run(c.take_irq(&mut b, &s)).unwrap();
    assert_eq!(c.boost_state(), Some(State::Tripped(9500)));
    assert!(!enabled(&mut b));
    assert_eq!(port(&mut b).word(ALERT), 0);
}
#[test]
fn cancelled_samples_clear_and_ack() {
    for nth in 1..=7 {
        let (s, mut b, mut c) = setup();
        s.run(c.boost(&mut b, &s, true)).unwrap();
        high(port(&mut b), 9750);
        {
            let mut bus = PauseAfter::new(&mut b, nth);
            let mut op = pin!(c.take_irq(&mut bus, &s));
            assert!(step(op.as_mut()).is_pending());
        }
        if nth >= 5 {
            assert_eq!(
                s.run(c.boost(&mut b, &s, true)),
                Err(Error::Invalid(Invalid::Sourcing))
            );
            port(&mut b).source_high(false);
            port(&mut b).vbus(0);
        }
        s.run(c.take_irq(&mut b, &s)).unwrap();
        assert_eq!(c.boost_state(), Some(State::Tripped(9750)));
        assert!(!enabled(&mut b));
    }
}

proptest! {
    #[test]
    fn adc_sampling(raw in 0u16..=0x3ff, upper in 0u16..=0x3f, high in any::<bool>()) {
        let (s, mut b, mut c) = setup();
        s.run(c.boost(&mut b, &s, true)).unwrap();
        port(&mut b).source_high(high);
        port(&mut b).set(VBUS_VOLTAGE, raw | upper << 10);
        port(&mut b).alert(2);
        s.run(c.take_irq(&mut b, &s)).unwrap();
        let trip = high && raw > MONITOR.clear_mv / 25;
        prop_assert_eq!(enabled(&mut b), !trip);
        prop_assert_eq!(c.boost_state().unwrap().blocked(), trip);
    }
    #[test]
    fn threshold_reachable(mv in any::<u16>(), delay in any::<u16>()) {
        let config = Config { clear_mv: mv, recheck: ms(u64::from(delay)) };
        prop_assert_eq!(Controller::with_boost_protection(CONFIG, config).is_ok(), (1..25575).contains(&mv) && delay > 0);
    }
}
