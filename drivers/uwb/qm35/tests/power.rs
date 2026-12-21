//! Supply ownership, GPIO handshakes, reset budgets and cancellation.
mod common;
use common::*;
use gpio::Gpio;
use hw::{Kind, time::ms};
use qm35::{Controller, Error, Fault, Invalid, Irq, Layer, Rails, State, Wait};
use qm35_model::{Fault as Inject, Model, ModelConfig, Pin};

#[test]
fn power_order_and_partial_failure() {
    let mut cfg = fast();
    cfg.pins.exton = Some(cfg.pins.ready);
    assert!(matches!(Controller::new(cfg),Err(e) if e==Invalid::Wiring.into()));
    let s = world();
    let mut l = Model::default();
    let mut c = Controller::new(fast()).unwrap();
    let mut trace = Vec::new();
    let err = s.run(c.start(&mut l, &s, &mut async |v, on| {
        trace.push((v, on));
        v != Rails::VDD4
    }));
    assert_eq!(err, Err(Fault::Supply(8).into()));
    assert_eq!(c.rails(), Rails::VDD1 | Rails::VDD3);
    assert_eq!(c.state(), State::Failed);
    assert!(!l.get(Pin::Reset).unwrap());
    s.run(c.stop(&mut l, &s, &mut async |v, on| {
        trace.push((v, on));
        true
    }))
    .unwrap();
    assert_eq!(
        trace,
        [
            (Rails::VDD1, true),
            (Rails::VDD3, true),
            (Rails::VDD4, true),
            (Rails::VDD1, false),
            (Rails::VDD3, false)
        ]
    );
    let before = s.now();
    s.run(c.start(&mut l, &s, &mut async |_, _| true)).unwrap();
    assert_eq!(s.now().since(before), ms(5));
    assert!(l.get(Pin::Reset).unwrap());
    assert_eq!(
        s.run(c.stop(&mut l, &s, &mut async |v, _| v != Rails::VDD3)),
        Err(Fault::Supply(4).into())
    );
    assert_eq!(c.rails(), Rails::VDD3 | Rails::VDD4);
    s.run(c.stop(&mut l, &s, &mut async |_, _| true)).unwrap();
    assert_eq!(c.rails(), Rails::NONE);
    assert_eq!(c.state(), State::Stopped);
}
#[test]
fn cancelled_vote_is_retained() {
    let s = world();
    let mut l = Model::default();
    let mut c = Controller::new(fast()).unwrap();
    let r = s.run_within(
        ms(1),
        c.start(&mut l, &s, &mut async |v, _| {
            if v == Rails::VDD3 {
                hw::wait::delay(&s, ms(2)).await;
            }
            true
        }),
    );
    assert_eq!(r, None);
    assert_eq!(c.state(), State::Powering);
    assert_eq!(c.rails(), Rails::VDD1 | Rails::VDD3);
    s.run(c.stop(&mut l, &s, &mut async |_, _| true)).unwrap();
}
#[test]
fn cancelled_settling_delay_survives_retries() {
    let (s, mut l, mut c) = up();
    let before = s.now();
    for _ in 0..3 {
        assert_eq!(
            s.run_within(
                hw::time::us(250),
                c.stop(&mut l, &s, &mut async |_, _| true)
            ),
            None
        );
        assert_eq!(c.rails(), Rails::NONE);
        assert_eq!(c.state(), State::Stopping);
        // Released rails, the GPIO provider may already be inaccessible.
        l.inject(Inject::Pin(Some(Pin::Reset)));
    }
    s.run(c.stop(&mut l, &s, &mut async |_, _| panic!()))
        .unwrap();
    assert_eq!(s.now().since(before), c.config().timeouts.supply);
    c.on_irq(Irq::Output);
    assert!(!c.draining());
    s.run(c.stop(&mut l, &s, &mut async |_, _| panic!()))
        .unwrap();
    assert_eq!(c.state(), State::Stopped);
}
#[test]
fn cancelled_start_settles_before_rail_release() {
    let s = world();
    let mut l = Model::default();
    let mut c = Controller::new(fast()).unwrap();
    let before = s.now();
    assert_eq!(
        s.run_within(
            hw::time::us(100),
            c.start(&mut l, &s, &mut async |_, _| true)
        ),
        None
    );
    assert_eq!(c.rails(), SUPPLIES);
    s.run(c.stop(&mut l, &s, &mut async |_, on| {
        assert!(!on);
        assert_eq!(s.now().since(before), ms(1));
        true
    }))
    .unwrap();
    assert_eq!(s.now().since(before), ms(2));
}
#[test]
fn deferred_ready_does_not_shorten_cs_guard() {
    let s = world();
    let mut spi = Model::default();
    let mut gpio = Model::default();
    let mut l = qm35::Adapter::new(&mut spi, &mut gpio);
    let mut c = Controller::new(fast()).unwrap();
    s.run(c.start(&mut l, &s, &mut async |_, _| true)).unwrap();
    s.run(c.send(&mut l, &s, Layer::Test, &[1])).unwrap();
    let at = s.now();
    c.on_irq(Irq::Ready);
    s.run(c.send(&mut l, &s, Layer::Test, &[2])).unwrap();
    let t = c.config().timeouts;
    assert_eq!(s.now().since(at), t.guard + t.stable);
}
#[test]
fn deep_sleep_wakes_before_exchange() {
    let (s, mut l, mut c) = up();
    let irq = c.irq_handle();
    assert_eq!(irq.take_irq(&l, Irq::Sleep), Ok(None));
    l.inject(Inject::Sleep);
    c.on_irq(irq.take_irq(&l, Irq::Sleep).unwrap().unwrap());
    assert!(irq.take_irq(&l, Irq::Ready).unwrap().is_none());
    l.pins.clear();
    s.run(c.send(&mut l, &s, Layer::Test, &[0, 1])).unwrap();
    assert_eq!(l.pins, [(Pin::Wake, true), (Pin::Wake, false)]);
    assert_eq!(l.writes.len(), 1);
    l.inject(Inject::Asleep(1));
    s.run(c.send(&mut l, &s, Layer::Test, &[2])).unwrap();
    assert_eq!(l.messages.len(), 3);
    assert_eq!(l.writes.len(), 2);
    for event in s.records() {
        if let probe::Record::Waited { outcome, .. } = event.record {
            assert!(matches!(outcome, hw::event::Outcome::Ready));
        }
    }
}
#[test]
fn fresh_edge_required_during_busy() {
    let (s, mut l, mut c) = up();
    l.inject(Inject::NoEdge(true));
    s.run(c.send(&mut l, &s, Layer::Test, &[1])).unwrap();
    let before = s.now();
    let failed = s
        .run_within(ms(3), c.send(&mut l, &s, Layer::Test, &[2]))
        .unwrap();
    assert!(matches!(
        failed,
        Err(Error::Timeout {
            waiting_for: Wait::Ready,
            ..
        })
    ));
    assert_eq!(s.now().since(before), ms(2));
    assert_eq!(l.messages.len(), 1);
    l.ready();
    s.run(c.send(&mut l, &s, Layer::Test, &[2])).unwrap();
    assert_eq!(l.messages.len(), 2);
}
#[test]
fn retained_suspend_and_wake_level() {
    let (s, mut l, mut c) = up();
    c.suspend(&s).unwrap();
    assert_eq!(
        s.run(c.send(&mut l, &s, Layer::Test, &[0])),
        Err(Invalid::State.into())
    );
    l.deliver(5, &[0, 1]);
    let irq = c.irq_handle();
    c.on_irq(irq.take_irq(&l, Irq::Output).unwrap().unwrap());
    assert_eq!(c.resume(&l, &s), Ok(true));
    assert_eq!(c.suspend(&s), Err(Invalid::Pending.into()));
    let mut dst = [0; 8];
    assert_eq!(
        s.run(c.poll(&mut l, &s, &mut dst)).unwrap().unwrap().bytes,
        [0, 1]
    );
    assert!(!c.draining());
    c.suspend(&s).unwrap();
    assert_eq!(c.resume(&l, &s), Ok(false));
}
#[test]
fn ready_timeout_and_reset_limit() {
    let (s, mut l, mut c) = up();
    l.inject(Inject::Stall(true));
    for i in 0..2 {
        for state in [State::Running, State::Failed] {
            let result = s.run(c.send(&mut l, &s, Layer::Uci, &[1]));
            assert!(matches!(result, Err(Error::Timeout { .. })));
            assert_eq!(c.state(), state);
        }
        let result = s.run(c.recover(&mut l, &s));
        assert_eq!(
            result,
            if i == 0 {
                Ok(())
            } else {
                Err(Invalid::State.into())
            }
        );
    }
    assert_eq!(l.messages.len(), 0);
    l.inject(Inject::Stall(false));
    s.run(c.reset(&mut l, &s)).unwrap();
    s.run(c.send(&mut l, &s, Layer::Test, &[0])).unwrap();
    l.inject(Inject::Pin(Some(Pin::Ready)));
    assert_eq!(
        s.run(c.send(&mut l, &s, Layer::Test, &[0])),
        Err(Fault::Gpio(Kind::Device).into())
    );
    l.inject(Inject::Pin(None));
    s.run(c.recover(&mut l, &s)).unwrap();
}
#[test]
fn interrupted_transfer_requires_reset() {
    let (s, mut l, mut c) = up_with(ModelConfig {
        latency: ms(5),
        ..ModelConfig::default()
    });
    assert_eq!(
        s.run_within(ms(1), c.send(&mut l, &s, Layer::Test, &[0])),
        None
    );
    assert_eq!(c.state(), State::Busy);
    assert_eq!(l.writes.len(), 1);
    assert_eq!(
        s.run(c.send(&mut l, &s, Layer::Test, &[1])),
        Err(Invalid::State.into())
    );
    s.run(c.reset(&mut l, &s)).unwrap();
    assert_eq!(c.state(), State::Running);
}

#[test]
fn sample_wake_before_suspend() {
    let (h, mut l, mut c) = up();
    let irq = c.irq_handle();
    assert_eq!(irq.sample(Irq::Ready, |p| l.get(p)), Ok(Some(Irq::Ready)));
    assert_eq!(irq.sample(Irq::Sleep, |p| l.get(p)), Ok(None));
    l.deliver(5, &[1]);
    assert_eq!(c.suspend_on(&l, &h), Err(Invalid::Pending.into()));
    assert!(c.draining());
    assert_eq!(c.state(), State::Running);
    h.run(c.poll(&mut l, &h, &mut [0; 1])).unwrap().unwrap();
    c.suspend_on(&l, &h).unwrap();
    assert_eq!(
        irq.sample(Irq::Output, |_| Err(Kind::Gone)),
        Err(Error::Gone)
    );
    assert_eq!(c.resume(&l, &h), Ok(false));
}
