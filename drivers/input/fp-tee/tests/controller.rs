//! Sideband power, wake, failure and cancellation behavior.
use clock::Demand;
use core::task::{Context, Waker};
use fp_tee::{
    Chip, Clocks, Controller, Error, Event, Fault, Invalid, Power, State, Touch, Unsupported,
    straps,
};
use fp_tee_model::{Gate, Model, Pin, RailModel};
use gpio::Trigger;
use hw::{Instant, Kind, NopHal, time::ms, wait::delay};
use sim::{DMA_BASE, FlatRegs, Sim};
type Client = Controller<'static, Pin, Gate>;
fn setup(chip: Chip) -> (Client, Model, Sim<FlatRegs>) {
    (
        Controller::new(Model::config(chip)).unwrap(),
        Model::default(),
        Sim::new(FlatRegs::new(0), DMA_BASE),
    )
}
fn cancel(future: impl Future) {
    let mut f = core::pin::pin!(future);
    assert!(
        f.as_mut()
            .poll(&mut Context::from_waker(Waker::noop()))
            .is_pending()
    );
}
#[test]
fn goodix_delay_and_vote_order() {
    use Pin::{Enable, Reset};
    let (mut c, mut m, s) = setup(Chip::Goodix);
    let before = s.now();
    s.run_within(ms(300), async {
        c.start(&mut m.power(), &s).await.unwrap();
        assert!(c.armed());
        assert_eq!(
            m.pins.writes,
            [(Reset, false), (Enable, true), (Reset, true)]
        );
        assert_eq!(s.now() - before, ms(52));
        c.reset(&mut m.pins, &s).await.unwrap();
        assert_eq!(s.now() - before, ms(67));
        c.cycle(&mut m.power(), &s).await.unwrap();
        assert_eq!(s.now() - before, ms(187));
        c.shutdown(&mut m.power(), &s).await.unwrap();
        c.shutdown(&mut m.power(), &s).await.unwrap();
        assert_eq!(s.now() - before, ms(217));
        assert_eq!(
            m.pins.writes,
            [
                (Reset, false),
                (Enable, true),
                (Reset, true),
                (Reset, false),
                (Reset, true),
                (Reset, false),
                (Enable, false),
                (Enable, true),
                (Reset, true),
                (Reset, false),
                (Enable, false)
            ]
        );
        assert_eq!(
            m.history,
            [
                (3, before),
                (0, before + ms(67)),
                (3, before + ms(147)),
                (0, before + ms(187))
            ]
        );
        assert_eq!(c.state(), State::Stopped);
        assert!(!c.armed());
        c.start(&mut m.power(), &s).await.unwrap();
        assert!(c.armed());
    })
    .unwrap();
}
#[test]
fn fpc_gated_irq_and_independent_holds() {
    let (mut c, mut m, s) = setup(Chip::Fpc1020);
    s.run_within(ms(2000), async {
        let before = s.now();
        c.start(&mut m.power(), &s).await.unwrap();
        assert_eq!(s.now() - before, ms(7));
        assert!(!c.armed());
        assert!(c.interrupt(s.now()).is_none());
        c.arm(true).unwrap();
        m.pins.irq = true;
        assert!(c.sample(&m.pins).unwrap());
        c.permanent(true).unwrap();
        c.timed(s.now(), true).unwrap();
        assert_eq!(c.interrupt(s.now()), Some(Event::Interrupt));
        let hold = c.wake();
        assert_eq!(hold.command, Some(s.now() + ms(1000)));
        assert_eq!(hold.interrupt, Some(s.now() + ms(500)));
        assert!(hold.held(s.now() + ms(1400)));
        c.timed(s.now(), false).unwrap();
        c.permanent(false).unwrap();
        assert_eq!(c.wake().deadline(s.now()), Some(s.now() + ms(500)));
        assert_eq!(c.suspend(&s), Err(Error::Invalid(Invalid::Busy)));
        delay(&s, ms(500)).await;
        assert!(c.suspend(&s).unwrap());
        assert_eq!(c.interrupt(s.now()), Some(Event::Interrupt));
        assert_eq!(c.arm(false), Err(Error::Invalid(Invalid::State)));
        c.resume(&s).unwrap();
        c.arm(false).unwrap();
        assert!(c.interrupt(s.now()).is_none());
        assert_eq!(
            c.cycle(&mut m.power(), &s).await,
            Err(Error::Unsupported(Unsupported::Optical))
        );
        assert_eq!(
            c.display(false),
            Err(Error::Unsupported(Unsupported::Optical))
        );
        assert_eq!(
            c.clocks(&mut m.clocks, &mut (), &s, true).await,
            Err(Error::Unsupported(Unsupported::Clocks))
        );
        c.shutdown(&mut m.power(), &s).await.unwrap();
        assert!(!c.wake().held(s.now()));
    })
    .unwrap();
}
#[test]
fn optical_duplicate_suppression_and_netlink_abi() {
    let (mut c, mut m, s) = setup(Chip::Goodix);
    s.run_within(ms(100), c.start(&mut m.power(), &s))
        .unwrap()
        .unwrap();
    assert_eq!(
        c.permanent(true),
        Err(Error::Unsupported(Unsupported::Permanent))
    );
    let down = Touch {
        down: true,
        area_rate: 26,
        x: 0x1234,
        y: 0x5678,
    };
    let up = Touch {
        down: false,
        ..down
    };
    assert_eq!(c.touch(s.now(), up), Ok(None));
    let event = c.touch(s.now(), down).unwrap().unwrap();
    let packet = event.encode(true);
    assert_eq!(packet[..8], [4, 0, 1, 26, 0x34, 0x12, 0x78, 0x56]);
    assert_eq!(packet[8..], [0; 24]);
    assert_eq!(event.encode(false)[1..], [0; 31]);
    let wake = c.wake();
    assert_eq!(c.touch(s.now() + ms(30), down), Ok(None));
    assert_eq!(c.wake(), wake);
    let event = c.touch(s.now() + ms(42), up).unwrap().unwrap();
    assert_eq!(event.encode(true)[..4], [5, 0, 0, 26]);
    assert_eq!(c.wake().interrupt, Some(s.now() + ms(542)));
    assert!(c.touch(s.now() + ms(51), down).unwrap().is_some());
    c.clear_touch().unwrap();
    assert!(c.touch(s.now() + ms(52), down).unwrap().is_some());
    assert_eq!(c.display(false).unwrap().code(), 2);
    assert_eq!(c.display(true).unwrap().code(), 3);
    assert_eq!(c.ui_ready().unwrap().code(), 6);
}
#[test]
fn strap_polarities_and_width() {
    let (_, mut m, _) = setup(Chip::Fpc1020);
    m.pins.id = 5;
    let mut b = Pin::Strap(2).line();
    b.active_low = true;
    assert_eq!(
        straps(&m.pins, &[Pin::Strap(0).line(), Pin::Strap(1).line(), b]),
        Ok(1)
    );
    assert_eq!(
        straps(&m.pins, &[b; 4]),
        Err(Error::Invalid(Invalid::Configuration))
    );
    m.pins.gone = true;
    assert_eq!(straps(&m.pins, &[b]), Err(Error::Gone));
}
#[test]
fn invalid_mappings_precede_side_effects() {
    let mut cfg = Model::config(Chip::Goodix);
    assert_eq!(cfg.trigger(), Trigger::Rising);
    cfg.irq.active_low = true;
    assert_eq!(cfg.trigger(), Trigger::Falling);
    let clocks = cfg.clocks.as_mut().unwrap();
    clocks.rate = Some(1_000_001);
    assert!(Controller::new(cfg).is_err());
    cfg.clocks = None;
    cfg.irq.pin = Pin::Reset;
    assert!(Controller::new(cfg).is_err());
    cfg.irq.pin = Pin::Enable;
    assert!(Controller::new(cfg).is_err());
    cfg.reset = None;
    assert!(Controller::new(cfg).is_err());
    let (mut c, mut m, s) = setup(Chip::Goodix);
    let mut p = Power {
        gpio: &mut m.pins,
        regulators: &mut [] as &mut [RailModel],
        bus: &mut m.history,
    };
    assert_eq!(
        s.run_within(ms(50), c.start(&mut p, &s)).unwrap(),
        Err(Error::Invalid(Invalid::Configuration))
    );
    assert_eq!(m.pins.writes.len(), 0);
}
#[test]
fn failed_delivery_is_recoverable_on_every_gpio_write() {
    for i in 1..=5 {
        let (mut c, mut m, s) = setup(Chip::Goodix);
        m.pins.fail_at = Some(i);
        s.run_within(ms(200), async {
            let Err(e) = (async {
                c.start(&mut m.power(), &s).await?;
                c.shutdown(&mut m.power(), &s).await
            })
            .await
            else {
                panic!("missing GPIO fault");
            };
            assert_eq!(e, Error::Device(Fault::Gpio(Kind::Device)));
            assert_eq!(c.state(), State::Failed);
            assert!(!c.armed());
            c.shutdown(&mut m.power(), &s).await.unwrap();
            assert_eq!(m.regulator[0].level, 0);
            assert!(!m.pins.enable && !m.pins.reset);
        })
        .unwrap();
    }
}
#[test]
fn cancelled_power_vote_and_release() {
    let (mut c, mut m, s) = setup(Chip::Goodix);
    m.regulator[0].latency = ms(1);
    cancel(c.start(&mut m.power(), &s));
    assert_eq!(m.regulator[0].level, 3);
    assert_eq!(c.state(), State::Changing);
    assert!(!c.armed());
    // The enable might have completed. Wait from transport recovery
    // through the rail delay and the Goodix power-on hold.
    let recovered = s.now();
    cancel(c.shutdown(&mut m.power(), &s));
    assert_eq!(m.regulator[0].level, 3);
    assert!(
        s.run_within(ms(32), c.shutdown(&mut m.power(), &s))
            .is_none()
    );
    assert_eq!(m.regulator[0].level, 0);
    assert_eq!(m.history[1], (0, recovered + ms(32)));
    s.run_within(ms(50), c.shutdown(&mut m.power(), &s))
        .unwrap()
        .unwrap();
    assert_eq!(m.history.len(), 3);
    assert_eq!(c.state(), State::Stopped);
}
#[test]
fn regulator_posted_failure_releases_vote() {
    let (mut c, mut m, s) = setup(Chip::Goodix);
    m.regulator[0].fault = Some(Kind::Gone);
    m.regulator[0].latency = ms(1);
    s.run_within(ms(100), async {
        assert_eq!(c.start(&mut m.power(), &s).await, Err(Error::Gone));
        assert_eq!(m.regulator[0].level, 3);
        delay(&s, ms(8)).await;
        let recovered = s.now();
        m.regulator[0].fault = Some(Kind::Timeout);
        assert_eq!(
            c.shutdown(&mut m.power(), &s).await,
            Err(Error::Device(Fault::Regulator(Kind::Timeout)))
        );
        assert_eq!(m.history[1], (0, recovered + ms(32)));
        c.shutdown(&mut m.power(), &s).await.unwrap();
        assert_eq!(m.regulator[0].level, 0);
    })
    .unwrap();
}
#[test]
fn interrupted_start_defers_withdrawal_until_the_active_interval_ends() {
    // Model intervals at t=0, 2, 3 and 7 ms, final Goodix settle to
    // 37, release at 42, then 10 ms recovery. FPC only uses the rails.
    for (chip, at, withdraw) in [
        (Chip::Fpc1020, 1, 2),
        (Chip::Fpc1020, 5, 7),
        (Chip::Goodix, 1, 32),
        (Chip::Goodix, 2, 33),
        (Chip::Goodix, 5, 37),
        (Chip::Goodix, 17, 37),
        (Chip::Goodix, 39, 42),
        (Chip::Goodix, 45, 52),
    ] {
        let (mut c, mut m, s) = setup(chip);
        let start = s.now();
        assert!(s.run_within(ms(at), c.start(&mut m.power(), &s)).is_none());
        let writes = m.pins.writes.len();
        assert!(!c.armed());
        assert!(
            s.run_within(ms(withdraw - at - 1), c.shutdown(&mut m.power(), &s))
                .is_none()
        );
        assert_eq!(m.pins.writes.len(), writes);
        assert_eq!(m.regulator[0].level, 3);
        if chip == Chip::Goodix {
            assert!(
                s.run_within(ms(3), c.shutdown(&mut m.power(), &s))
                    .is_none()
            );
            assert_eq!(m.regulator[0].level, 0);
        }
        s.run(c.shutdown(&mut m.power(), &s)).unwrap();
        assert_eq!(m.history[1], (0, start + ms(withdraw)));
        let off = if chip == Chip::Goodix { 30 } else { 0 };
        assert_eq!(s.now(), start + ms(withdraw + off));
        assert_eq!(c.state(), State::Stopped);
    }
}

#[test]
fn interrupted_cycle_retains_the_full_off_interval() {
    for at in [8, 45] {
        let (mut c, mut m, s) = setup(Chip::Goodix);
        s.run(c.start(&mut m.power(), &s)).unwrap();
        let start = s.now();
        assert!(s.run_within(ms(at), c.cycle(&mut m.power(), &s)).is_none());
        assert!(!c.armed());
        assert!(!m.pins.enable && !m.pins.reset);
        let writes = m.pins.writes.len();
        assert!(
            s.run_within(ms(79 - at), c.shutdown(&mut m.power(), &s))
                .is_none()
        );
        s.run(c.shutdown(&mut m.power(), &s)).unwrap();
        assert_eq!(m.pins.writes.len(), writes);
        assert_eq!(s.now(), start + ms(80));
        s.run(c.start(&mut m.power(), &s)).unwrap();
        assert_eq!(m.history[1..], [(0, start), (3, start + ms(80))]);
    }
}

#[test]
fn cycle_waits_from_the_last_confirmed_release_after_retry() {
    for cancel_request in [false, true] {
        let (mut c, mut m, s) = setup(Chip::Goodix);
        s.run(c.start(&mut m.power(), &s)).unwrap();
        m.regulator[0].latency = ms(2);
        if cancel_request {
            cancel(c.cycle(&mut m.power(), &s));
        } else {
            m.regulator[0].fault = Some(Kind::Gone);
            assert_eq!(s.run(c.cycle(&mut m.power(), &s)), Err(Error::Gone));
        }
        assert!(!c.armed());
        assert_eq!(m.regulator[0].level, 0);
        assert!(m.pins.enable);
        let retry = s.now();
        assert!(
            s.run_within(ms(81), c.shutdown(&mut m.power(), &s))
                .is_none()
        );
        assert!(!m.pins.enable);
        s.run(c.shutdown(&mut m.power(), &s)).unwrap();
        assert_eq!(m.history.len(), 3);
        assert_eq!(m.history[2], (0, retry));
        assert_eq!(s.now(), retry + ms(82));
    }
}

#[test]
fn posted_reset_edge_waits_from_recovery() {
    for (write, wait) in [(1, 5), (2, 10)] {
        let (mut c, mut m, s) = setup(Chip::Goodix);
        s.run(c.start(&mut m.power(), &s)).unwrap();
        m.pins.fail_at = Some(m.pins.writes.len() + write);
        assert_eq!(
            s.run(c.reset(&mut m.pins, &s)),
            Err(Error::Device(Fault::Gpio(Kind::Device)))
        );
        s.advance(ms(4));
        let recovered = s.now();
        assert!(!c.armed());
        assert!(
            s.run_within(ms(wait - 1), c.shutdown(&mut m.power(), &s))
                .is_none()
        );
        assert!(m.pins.enable);
        s.run(c.shutdown(&mut m.power(), &s)).unwrap();
        assert_eq!(m.history[1], (0, recovered + ms(wait)));
    }
}

#[test]
fn spi_clock_order_and_idempotence() {
    let (mut c, mut m, s) = setup(Chip::Goodix);
    s.run_within(ms(100), async {
        c.start(&mut m.power(), &s).await.unwrap();
        for _ in 0..2 {
            c.clocks(&mut m.clocks, &mut (), &s, true).await.unwrap();
        }
        assert!(c.voted() && c.clocked());
        assert_eq!(c.suspend(&s), Err(Error::Invalid(Invalid::Busy)));
        assert_eq!(
            c.shutdown(&mut m.power(), &s).await,
            Err(Error::Invalid(Invalid::Busy))
        );
        for _ in 0..2 {
            c.clocks(&mut m.clocks, &mut (), &s, false).await.unwrap();
        }
        assert_eq!(
            m.clocks.requests,
            [
                (Gate::Core, Demand::Rate(500_000)),
                (Gate::Interface, Demand::Gate),
                (Gate::Core, Demand::Off),
                (Gate::Interface, Demand::Off)
            ]
        );
        assert!(!c.voted() && !c.clocked());
    })
    .unwrap();
}
#[test]
fn uncertain_clocks_prevent_power_loss() {
    let (mut c, mut m, s) = setup(Chip::Goodix);
    s.run_within(ms(100), async {
        c.start(&mut m.power(), &s).await.unwrap();
        m.clocks.fault = Some((Gate::Interface, Kind::Gone));
        assert_eq!(
            c.clocks(&mut m.clocks, &mut (), &s, true).await,
            Err(Error::Gone)
        );
        assert!(c.voted() && !c.clocked());
        assert_eq!(
            c.clocks(&mut m.clocks, &mut (), &s, true).await,
            Err(Error::Invalid(Invalid::Busy))
        );
        m.clocks.latency = ms(1);
        cancel(c.clocks(&mut m.clocks, &mut (), &s, false));
        assert_eq!(
            c.shutdown(&mut m.power(), &s).await,
            Err(Error::Invalid(Invalid::Busy))
        );
        c.clocks(&mut m.clocks, &mut (), &s, false).await.unwrap();
        assert!(!c.voted());
        c.shutdown(&mut m.power(), &s).await.unwrap();
    })
    .unwrap();
}
#[test]
fn future_sizes_and_send() {
    let (mut c, mut m, _) = setup(Chip::Goodix);
    let mut p = m.power();
    {
        let f = c.start(&mut p, &NopHal);
        hw::testing::assert_send(&f);
        println!("start {}", size_of_val(&f));
    }
    {
        let f = c.power_up(&mut p, &NopHal);
        hw::testing::assert_send(&f);
        println!("power_up {}", size_of_val(&f));
    }
    {
        let f = c.cycle(&mut p, &NopHal);
        hw::testing::assert_send(&f);
        println!("cycle {}", size_of_val(&f));
    }
    {
        let f = c.shutdown(&mut p, &NopHal);
        hw::testing::assert_send(&f);
        println!("shutdown {}", size_of_val(&f));
    }
    {
        let f = c.reset(&mut m.pins, &NopHal);
        hw::testing::assert_send(&f);
        println!("reset {}", size_of_val(&f));
    }
    {
        let mut bus = ();
        let f = c.clocks(&mut m.clocks, &mut bus, &NopHal, true);
        hw::testing::assert_send(&f);
        println!("clocks {}", size_of_val(&f));
    }
}
proptest::proptest! {
#[test]
fn disclosure_is_explicit(down:bool,x:u16,y:u16,area_rate:u8){
let event=Event::Touch(Touch{down,area_rate,x,y});
let bytes=event.encode(false);
proptest::prop_assert_eq!(bytes[0],if down{4}else{5});
proptest::prop_assert_eq!(&bytes[1..],&[0;31]);
}
#[test]
fn independent_hold_expiry(t:u64,p:bool,a:u64,b:u64){
let now=Instant::from_nanos(t);
let w=fp_tee::Wake{permanent:p,command:Some(Instant::from_nanos(a)),interrupt:Some(Instant::from_nanos(b))};
proptest::prop_assert_eq!(w.held(now),p||a>t||b>t);
}
}

#[test]
fn split_power_clocks_and_reset_order() {
    let (mut c, mut m, s) = setup(Chip::Goodix);
    let start = s.now();
    s.run_within(ms(120), async {
        c.power_up(&mut m.power(), &s).await.unwrap();
        assert_eq!(c.state(), State::Powered);
        assert_eq!(s.now() - start, ms(37));
        assert!(m.pins.enable && !m.pins.reset);
        assert!(!c.armed());
        assert_eq!(c.interrupt(s.now()), None);
        assert_eq!(c.suspend(&s), Err(Error::Invalid(Invalid::State)));
        c.clocks(&mut m.clocks, &mut (), &s, true).await.unwrap();
        assert!(c.clocked() && !c.armed());
        c.reset(&mut m.pins, &s).await.unwrap();
        assert_eq!(s.now() - start, ms(52));
        assert!(c.armed() && m.pins.reset);
        c.arm(false).unwrap();
        c.reset(&mut m.pins, &s).await.unwrap();
        assert!(!c.armed());
        c.clocks(&mut m.clocks, &mut (), &s, false).await.unwrap();
        c.shutdown(&mut m.power(), &s).await.unwrap();
        assert_eq!(m.regulator[0].level, 0);
    })
    .unwrap();
}
#[test]
fn failed_clock_vote_holds_reset_and_supplies_until_recovered() {
    let (mut c, mut m, s) = setup(Chip::Goodix);
    s.run(c.power_up(&mut m.power(), &s)).unwrap();
    m.clocks.fault = Some((Gate::Core, Kind::Gone));
    assert_eq!(
        s.run(c.clocks(&mut m.clocks, &mut (), &s, true)),
        Err(Error::Gone)
    );
    assert_eq!(
        s.run(c.reset(&mut m.pins, &s)),
        Err(Error::Invalid(Invalid::Busy))
    );
    assert_eq!(
        s.run(c.shutdown(&mut m.power(), &s)),
        Err(Error::Invalid(Invalid::Busy))
    );
    assert_eq!(c.state(), State::Powered);
    assert!(!m.pins.reset);
    s.run(c.clocks(&mut m.clocks, &mut (), &s, false)).unwrap();
    s.run(c.shutdown(&mut m.power(), &s)).unwrap();
    assert!(!m.pins.enable);
}
#[test]
fn cancellation_while_holding_reset_never_arms_the_irq() {
    let (mut c, mut m, s) = setup(Chip::Goodix);
    s.run(c.power_up(&mut m.power(), &s)).unwrap();
    let start = s.now();
    cancel(c.reset(&mut m.pins, &s));
    assert_eq!(c.state(), State::Changing);
    assert!(!m.pins.reset && !c.armed());
    s.run(c.shutdown(&mut m.power(), &s)).unwrap();
    assert!(!m.pins.enable);
    assert_eq!(m.history[1], (0, start + ms(5)));
    let (mut fpc, mut m, s) = setup(Chip::Fpc1020);
    assert_eq!(
        s.run(fpc.power_up(&mut m.power(), &s)),
        Err(Error::Unsupported(Unsupported::Optical))
    );
    assert_eq!(m.history.len(), 0);
}
#[test]
fn goodix_rate_table_respects_maximum_and_identity() {
    let select = |rates: &[u64]| Clocks::select(Gate::Core, Gate::Interface, rates);
    assert_eq!(
        select(&[0, 1_000_001]),
        Err(Error::Unsupported(Unsupported::Rate))
    );
    assert_eq!(
        select(&[800_000, 2_000_000, 500_000]).unwrap().rate,
        Some(800_000)
    );
    assert_eq!(select(&[1_000_000, 250_000]).unwrap().rate, Some(1_000_000));
    assert_eq!(
        Clocks::select(1, 1, &[1]),
        Err(Error::Invalid(Invalid::Configuration))
    );
}

#[test]
fn readback_detects_a_silent_lost_edge_and_retains_rails() {
    use gpio::output::Checked;
    for i in 1..=5 {
        let (mut c, mut m, s) = setup(Chip::Goodix);
        // Every one of the five writes changes the observed pin level.
        m.pins.reset = true;
        m.pins.drop_at = Some(i);
        s.run_within(ms(200), async {
            let mut p = Power {
                gpio: &mut Checked(&mut m.pins),
                regulators: &mut m.regulator,
                bus: &mut m.history,
            };
            let operation = async {
                c.start(&mut p, &s).await?;
                c.shutdown(&mut p, &s).await
            };
            assert_eq!(
                operation.await,
                Err(Error::Device(Fault::Gpio(Kind::Device)))
            );
            assert_eq!(c.state(), State::Failed);
            assert!(!c.armed());
            assert_eq!(c.interrupt(s.now()), None);
            assert_eq!(
                p.regulators[0].level,
                if (2..=4).contains(&i) { 3 } else { 0 }
            );
            c.shutdown(&mut p, &s).await.unwrap();
            assert_eq!(m.regulator[0].level, 0);
            assert!(!m.pins.enable && !m.pins.reset);
        })
        .unwrap();
    }
}
#[test]
fn cancelling_after_release_never_arms_pending_interrupts() {
    use gpio::output::Checked;
    let (mut c, mut m, s) = setup(Chip::Goodix);
    let cfg = Model::config(Chip::Goodix);
    s.run(c.power_up(&mut m.power(), &s)).unwrap();
    let start = s.now();
    let pulse = cfg.timeouts.pulse;
    assert!(
        s.run_within(pulse + ms(1), c.reset(&mut Checked(&mut m.pins), &s))
            .is_none()
    );
    assert!(m.pins.reset);
    assert!(!c.armed());
    assert_eq!(c.interrupt(s.now()), None);
    assert_eq!(c.state(), State::Changing);
    assert_eq!(
        s.run(c.reset(&mut m.pins, &s)),
        Err(Error::Invalid(Invalid::State))
    );
    s.run(c.shutdown(&mut m.power(), &s)).unwrap();
    assert_eq!(m.history[1], (0, start + pulse + cfg.timeouts.release));
    assert!(!m.pins.reset && !m.pins.enable);
}
