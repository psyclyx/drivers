//! AUX failures and cancellation at every step.
mod common;
use common::*;
use core::{
    pin::pin,
    task::{Context, Poll},
};
use dp_aux_model::{Fault as Bad, Model, ModelConfig};
use hw::{Kind, time::ms};
use proptest::prelude::*;
use qcom_hdcp::{Config, Controller, Error, Fault, Message, Scratch, State};
use qcom_hdcp_model::{Sink, Trusted};

#[test]
fn aux_failure_at_every_command() {
    let count = {
        let s = world();
        let mut a = wire(true);
        once(&s, &mut trusted(true), &mut a).unwrap();
        a.events.len()
    };
    println!("{count} AUX commands");
    for n in 0..count {
        for bad in [
            Bad::Before(n, Kind::Timeout),
            Bad::After(n, Kind::Device),
            Bad::Gone(n),
        ] {
            let s = world();
            let (mut app, mut a) = (trusted(true), wire(true));
            a.inject(bad);
            let begin = s.with_device(|_, cx| cx.now());
            let r = once(&s, &mut app, &mut a);
            let took = s.with_device(|_, cx| cx.now()).since(begin);
            if matches!(bad, Bad::Gone(_)) {
                assert_eq!(r, Err(Error::Gone));
            } else {
                assert!(matches!(r, Err(Error::Device(Fault::Aux { .. }))), "{r:?}");
                assert!(took >= ms(1000));
                // The next attempt works on the same link.
                once(&s, &mut app, &mut a).unwrap();
            }
            assert!(app.released() && app.errors.is_empty(), "{:?}", app.errors);
        }
    }
}
/// Drop the future after `polls` wakeups, then recover.
fn cancel(polls: usize, repeater: bool) -> bool {
    let s = world();
    let mut app = Trusted {
        latency: ms(1),
        ..trusted(repeater)
    };
    let mut a = Model::new(Sink::new(repeater), ModelConfig { latency: ms(0) });
    let mut scratch = Scratch::EMPTY;
    let mut c = Controller::new(&mut app, &mut scratch, Config::LINUX).unwrap();
    let mut left = polls;
    let ended = {
        let mut f = pin!(async {
            c.start(&s).await?;
            c.authenticate(&s, &mut a).await
        });
        s.run(core::future::poll_fn(|cx: &mut Context<'_>| {
            if left == 0 {
                return Poll::Ready(false);
            }
            left -= 1;
            f.as_mut().poll(cx).map(|r| r.is_ok())
        }))
    };
    if !ended {
        assert_eq!(c.session(), None);
    }
    s.run(c.stop(&s)).unwrap();
    assert!(c.released());
    s.run(async {
        c.start(&s).await.unwrap();
        c.authenticate(&s, &mut a).await.unwrap();
        c.stop(&s).await.unwrap();
    });
    assert_eq!(c.state(), State::Stopped);
    assert!(app.released() && app.errors.is_empty(), "{:?}", app.errors);
    ended
}
#[test]
fn cancellation_at_every_wait() {
    for repeater in [false, true] {
        let mut n = 0;
        while !cancel(n, repeater) {
            n += 1;
            assert!(n < 1000);
        }
        println!("{n} waits");
        assert!(n > 5);
    }
}
/// A lost reply to a release does not block the next attempt.
#[test]
fn cancelled_release() {
    let mut ended = false;
    let mut polls = 1;
    while !ended {
        let s = world();
        let mut app = Trusted {
            latency: ms(1),
            lag: ms(1),
            ..trusted(false)
        };
        let mut a = wire(false);
        let mut scratch = Scratch::EMPTY;
        let mut c = Controller::new(&mut app, &mut scratch, Config::LINUX).unwrap();
        s.run(c.start(&s)).unwrap();
        s.run(c.authenticate(&s, &mut a)).unwrap();
        let mut left = polls;
        ended = {
            let mut f = pin!(c.stop(&s));
            s.run(core::future::poll_fn(|cx: &mut Context<'_>| {
                if left == 0 {
                    return Poll::Ready(false);
                }
                left -= 1;
                f.as_mut().poll(cx).map(|r| r.is_ok())
            }))
        };
        assert_eq!(c.session(), None);
        s.run(c.stop(&s)).unwrap();
        assert!(c.released() && app.released());
        assert!(app.errors.is_empty(), "{:?}", app.errors);
        polls += 1;
        assert!(polls < 100);
    }
    assert!(polls > 6);
}
proptest! {
    #[test]
    fn any_answer_is_bounded(
        id in 0u8..24,
        body in proptest::collection::vec(any::<u8>(), 0..129),
    ) {
        if let Some(m) = Message::parse(id) {
            prop_assert_eq!(m as u8, id);
            if let Some(len) = m.length(&body) {
                prop_assert!(len <= body.len() && len > 0);
            }
        }
    }
    #[test]
    fn sinks_and_applications(
        repeater: bool,
        paired: bool,
        locality in 0u16..20,
        streams in 0u16..5,
        count in 1u16..=61,
        delay in 0usize..20,
    ) {
        let s = world();
        let mut a = wire(repeater);
        a.receiver.delay = delay;
        let mut app = Trusted { paired, locality, streams, count, ..trusted(repeater) };
        let r = once(&s, &mut app, &mut a);
        prop_assert_eq!(r.map(|s| s.topology.is_some()), Ok(repeater));
        prop_assert!(app.released() && app.errors.is_empty());
        prop_assert!(a.receiver.errors.is_empty());
        if repeater {
            prop_assert_eq!(a.receiver.streams.len(), usize::from(count) * 2);
        }
    }
}
