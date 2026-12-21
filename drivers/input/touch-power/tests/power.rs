//! Power ordering, IRQ delivery and interrupted requests.
use core::{future::Future, pin::pin};
use gpio::{Gpio, Interrupt, Line, Trigger};
use hw::{Instant, Kind, NopHal, exec::step, testing::assert_send, time::us};
use proptest::prelude::*;
use touch::power::{Mode, Platform};
use touch_power::{Controller, Delivery, Error, Invalid, Source, State, Unsupported};
use touch_power_model::{Bank, Fault, ModelConfig, Op, Pin, Supply, Votes, clock, config};

#[test]
fn order_and_level() {
    let h = clock();
    let mut c = Controller::new(config()).unwrap();
    let mut pins = Bank::new(ModelConfig { high: true });
    let mut supplies = [Supply(6), Supply(2)];
    let mut votes = Votes::default();
    let mut drains = 0;
    {
        let mut p = c
            .port(
                &mut pins,
                &mut supplies,
                &mut votes,
                Bank::select,
                async || {
                    drains += 1;
                    Ok(())
                },
            )
            .unwrap();
        let invalid = Err(Error::Invalid(Invalid::State));
        assert_eq!(h.run(p.supplies(&h, true)), invalid);
        assert_eq!(p.select(Mode::Active), invalid);
        h.run(p.quiesce(&h)).unwrap();
        assert_eq!(h.run(p.reset(&h)), invalid);
        h.run(p.supplies(&h, true)).unwrap();
        p.select(Mode::Active).unwrap();
        h.run(p.reset(&h)).unwrap();
        assert_eq!(p.enable(), Ok(false));
        assert_eq!(p.select(Mode::Sleep), invalid);
        assert_eq!(h.run(p.supplies(&h, false)), invalid);
    }
    assert_eq!(c.delivery(), Delivery::Armed);
    assert_eq!(c.held(), 2);
    assert_eq!(h.now().since(Instant::ZERO), us(16));
    assert_eq!(
        pins.log,
        [
            Op::Mask,
            Op::Ack(false),
            Op::Pins(Mode::Active),
            Op::Output(Pin::Reset, false),
            Op::Output(Pin::Reset, true),
            Op::Arm(Trigger::Low)
        ]
    );
    pins.input(false);
    let irq = c.irq_handle();
    assert!(irq.sample(|p| pins.get(p)).unwrap());
    assert!(pins.signaled());
    assert!(pins.take_irq(Pin::Attention).unwrap());
    assert!(pins.signaled());
    {
        let mut p = c
            .port(
                &mut pins,
                &mut supplies,
                &mut votes,
                Bank::select,
                async || {
                    drains += 1;
                    Ok(())
                },
            )
            .unwrap();
        h.run(p.quiesce(&h)).unwrap();
        p.select(Mode::Sleep).unwrap();
        p.select(Mode::Active).unwrap();
        assert!(p.enable().unwrap());
        h.run(p.quiesce(&h)).unwrap();
        p.select(Mode::Released).unwrap();
        h.run(p.supplies(&h, false)).unwrap();
    }
    assert_eq!(drains, 3);
    assert_eq!(votes.writes, [(6, 7), (2, 11), (2, 0), (6, 0)]);
    assert!(!pins.signaled());
    assert_eq!(h.now().since(Instant::ZERO), us(20));
    assert_eq!(c.held(), 0);
    assert_eq!(c.selected(), Some(Mode::Released));
    assert_eq!(c.state(), State::Off);
}

#[test]
fn session_stop_waits_before_releasing_an_interrupted_reset() {
    use touch::power::Session;

    // Active low for 4 us, then 10 us after release.
    for (interrupt, deadline) in [(1, 4), (7, 14)] {
        let h = clock();
        let mut c = Controller::new(config()).unwrap();
        let mut pins = Bank::new(ModelConfig::default());
        let (mut votes, mut supplies) = (Votes::default(), [Supply(1), Supply(2)]);
        let mut release = None;
        let mut session = Session::new();
        let mut p = c
            .port(
                &mut pins,
                &mut supplies,
                &mut votes,
                |bank, mode| {
                    if mode == Mode::Released {
                        assert!(release.replace(h.now()).is_none());
                    }
                    bank.select(mode)
                },
                async || Ok(()),
            )
            .unwrap();
        h.run(session.prepare(&h, &mut p)).unwrap();
        let start = h.now();
        assert!(h.run_within(us(interrupt), p.reset(&h)).is_none());
        assert!(
            h.run_within(us(deadline - interrupt - 1), session.stop(&h, &mut p))
                .is_none()
        );
        h.run(session.stop(&h, &mut p)).unwrap();
        assert_eq!(release, Some(start + us(deadline)));
        assert_eq!(c.state(), State::Off);
        assert_eq!(c.held(), 0);
    }
}

#[test]
fn reset_requires_a_complete_pulse_before_irq_rearm() {
    let h = clock();
    let mut c = Controller::new(config()).unwrap();
    let mut pins = Bank::new(ModelConfig::default());
    let (mut votes, mut supplies) = (Votes::default(), [Supply(1), Supply(2)]);
    let mut p = c
        .port(
            &mut pins,
            &mut supplies,
            &mut votes,
            Bank::select,
            async || Ok(()),
        )
        .unwrap();
    h.run(p.quiesce(&h)).unwrap();
    h.run(p.supplies(&h, true)).unwrap();
    p.select(Mode::Active).unwrap();
    let start = h.now();
    assert!(h.run_within(us(1), p.reset(&h)).is_none());
    assert_eq!(p.enable(), Err(Error::Invalid(Invalid::State)));
    assert_eq!(
        p.select(Mode::Released),
        Err(Error::Invalid(Invalid::State))
    );
    h.run(p.quiesce(&h)).unwrap();
    assert_eq!(h.now(), start + us(4));
    assert_eq!(p.enable(), Err(Error::Invalid(Invalid::State)));
    let retry = h.now();
    assert!(h.run_within(us(7), p.reset(&h)).is_none());
    assert_eq!(p.enable(), Err(Error::Invalid(Invalid::State)));
    h.run(p.reset(&h)).unwrap();
    assert_eq!(h.now(), retry + us(28));
    assert!(p.enable().unwrap());
}

#[test]
fn cancelled_enable_and_withdrawal() {
    let h = clock();
    let mut c = Controller::new(config()).unwrap();
    let mut pins = Bank::new(ModelConfig::default());
    let mut supplies = [Supply(6), Supply(2)];
    let mut votes = Votes {
        settle: us(1),
        ..Votes::default()
    };
    {
        let mut p = c
            .port(
                &mut pins,
                &mut supplies,
                &mut votes,
                Bank::select,
                async || Ok(()),
            )
            .unwrap();
        h.run(p.quiesce(&h)).unwrap();
        assert!(step(pin!(p.supplies(&h, true))).is_pending());
    }
    assert_eq!(c.held(), 1);
    assert_eq!(c.state(), State::Starting);
    assert_eq!(votes.writes, [(6, 7)]);
    {
        let mut p = c
            .port(
                &mut pins,
                &mut supplies,
                &mut votes,
                Bank::select,
                async || Ok(()),
            )
            .unwrap();
        assert_eq!(
            h.run(p.supplies(&h, true)),
            Err(Error::Invalid(Invalid::State))
        );
        p.select(Mode::Released).unwrap();
        {
            let mut f = pin!(p.supplies(&h, false));
            assert!(step(f.as_mut()).is_pending());
            h.run(hw::wait::delay(&h, us(2)));
            assert!(step(f.as_mut()).is_pending());
        }
    }
    assert_eq!(c.held(), 1);
    assert_eq!(c.state(), State::Stopping);
    assert_eq!(votes.writes, [(6, 7), (6, 0)]);
    {
        let mut p = c
            .port(
                &mut pins,
                &mut supplies,
                &mut votes,
                Bank::select,
                async || Ok(()),
            )
            .unwrap();
        h.run(p.supplies(&h, false)).unwrap();
    }
    assert_eq!(c.held(), 0);
    assert_eq!(votes.writes, [(6, 7), (6, 0), (6, 0)]);
}

#[test]
fn rejected_requests_still_withdraw() {
    for fail in 0..4 {
        let h = clock();
        let mut c = Controller::new(config()).unwrap();
        let mut pins = Bank::new(ModelConfig::default());
        let mut supplies = [Supply(1), Supply(2)];
        let mut votes = Votes {
            fail: Some(fail),
            ..Votes::default()
        };
        let mut p = c
            .port(
                &mut pins,
                &mut supplies,
                &mut votes,
                Bank::select,
                async || Ok(()),
            )
            .unwrap();
        h.run(p.quiesce(&h)).unwrap();
        assert_eq!(h.run(p.supplies(&h, true)).is_err(), fail < 2);
        p.select(Mode::Released).unwrap();
        assert_eq!(h.run(p.supplies(&h, false)).is_err(), fail >= 2);
        h.run(p.supplies(&h, false)).unwrap();
        let expected: &[(u8, u16)] = match fail {
            0 => &[(1, 7), (1, 0)],
            1 => &[(1, 7), (2, 11), (2, 0), (1, 0)],
            2 => &[(1, 7), (2, 11), (2, 0), (2, 0), (1, 0)],
            _ => &[(1, 7), (2, 11), (2, 0), (1, 0), (1, 0)],
        };
        assert_eq!(votes.writes, expected);
        assert_eq!(c.held(), 0);
    }
}

#[test]
fn gating() {
    let h = clock();
    let mut cfg = config();
    cfg.reset = None;
    cfg.rails[0].source = Source::Gate(Line {
        pin: Pin::Digital,
        active_low: true,
    });
    let mut c = Controller::new(cfg).unwrap();
    let mut bank = Bank::new(ModelConfig::default());
    let (mut votes, mut supplies) = (Votes::default(), [Supply(9)]);
    {
        let mut p = c
            .port(
                &mut bank,
                &mut supplies,
                &mut votes,
                Bank::select,
                async || Ok(()),
            )
            .unwrap();
        h.run(p.quiesce(&h)).unwrap();
        h.run(p.supplies(&h, true)).unwrap();
        p.select(Mode::Active).unwrap();
        assert_eq!(
            h.run(p.reset(&h)),
            Err(Error::Unsupported(Unsupported::Reset))
        );
        p.select(Mode::Released).unwrap();
        h.run(p.supplies(&h, false)).unwrap();
    }
    assert!(bank.get(Pin::Digital).unwrap());
    assert_eq!(votes.writes, [(9, 11), (9, 0)]);
    assert_eq!(bank.log[2], Op::Output(Pin::Digital, false));
    assert_eq!(bank.log.last(), Some(&Op::Output(Pin::Digital, true)));
}

#[test]
fn mask_drain_and_pins_fail_closed() {
    let h = clock();
    let mut c = Controller::new(config()).unwrap();
    let mut pins = Bank::new(ModelConfig::default());
    let mut supplies = [Supply(1), Supply(2)];
    let mut votes = Votes::default();
    for error in [Some(Fault::Irq), None, Some(Fault::Gone)] {
        if let Some(f) = error {
            pins.inject(f);
        }
        let mut p = c
            .port(
                &mut pins,
                &mut supplies,
                &mut votes,
                Bank::select,
                async || Err(Kind::Timeout),
            )
            .unwrap();
        let e = h.run(p.quiesce(&h)).unwrap_err();
        assert_eq!(e == Error::Gone, error == Some(Fault::Gone));
        assert_eq!(
            h.run(p.supplies(&h, true)),
            Err(Error::Invalid(Invalid::State))
        );
        assert_eq!(c.delivery(), Delivery::Unknown);
    }
    let mut bank = Bank::new(ModelConfig::default());
    bank.inject(Fault::Select);
    let mut p = c
        .port(
            &mut bank,
            &mut supplies,
            &mut votes,
            Bank::select,
            async || Ok(()),
        )
        .unwrap();
    h.run(p.quiesce(&h)).unwrap();
    h.run(p.supplies(&h, true)).unwrap();
    assert!(p.select(Mode::Active).is_err());
    assert_eq!(p.enable(), Err(Error::Invalid(Invalid::State)));
    assert_eq!(c.selected(), None);
}

#[test]
fn invalid_connections() {
    let mut cfg = config();
    cfg.trigger = Trigger::Rising;
    assert!(matches!(
        Controller::new(cfg),
        Err(Error::Invalid(Invalid::Trigger))
    ));
    cfg = config();
    cfg.rails[1].source = Source::Gate(cfg.irq);
    assert!(matches!(
        Controller::new(cfg),
        Err(Error::Invalid(Invalid::Pin))
    ));
    cfg.rails[1].source = Source::Vote(0);
    assert!(matches!(
        Controller::new(cfg),
        Err(Error::Invalid(Invalid::Level))
    ));
    let mut c = Controller::new(config()).unwrap();
    let mut bank = Bank::new(ModelConfig::default());
    assert!(matches!(
        c.port(
            &mut bank,
            &mut [Supply(2)],
            &mut Votes::default(),
            Bank::select,
            async || Ok(())
        ),
        Err(Error::Invalid(Invalid::Providers))
    ));
    assert_eq!(bank.log.len(), 0);
}

fn measure(name: &str, f: impl Future + Send) {
    assert_send(&f);
    println!("{name} {} bytes", size_of_val(&f));
    drop(f);
}
#[test]
fn send() {
    let mut c = Controller::new(config()).unwrap();
    let mut bank = Bank::new(ModelConfig::default());
    let (mut supplies, mut votes) = ([Supply(1), Supply(2)], Votes::default());
    let mut p = c
        .port(
            &mut bank,
            &mut supplies,
            &mut votes,
            Bank::select,
            async || Ok(()),
        )
        .unwrap();
    measure("quiesce", p.quiesce(&NopHal));
    measure("supplies", p.supplies(&NopHal, true));
    measure("reset", p.reset(&NopHal));
}
proptest! {
#[test]
fn polarity(active_low in any::<bool>(), high in any::<bool>()){
let mut cfg=config();
cfg.trigger=Trigger::Both;
cfg.irq.active_low=active_low;
let c=Controller::new(cfg).unwrap();
let irq=c.irq_handle();
prop_assert_eq!(irq.sample(|_|Ok::<_,Kind>(high)),Ok(high^active_low));
prop_assert_eq!(irq.sample(|_|Err(Kind::Gone)),Err(Error::Gone));
}
}
