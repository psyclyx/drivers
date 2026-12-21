//! Retry and cancellation boundaries exercised on both functions.
mod common;
use btfm_slim::{Controller, Error, Fault, Interrupts, Invalid, State, Variant, Wait};
use btfm_slim_model::{Fault as Inject, Model, ModelConfig};
use common::*;
use hw::{
    Kind,
    time::{ms, us},
};
use slimbus_model::Fault as Link;

#[test]
fn addresses_arrive_independently() {
    let s = new_world();
    let cfg = config(Variant::Standard);
    let mut c = Controller::new(cfg).unwrap();
    let mut m = model(cfg);
    m.inject(Inject::Pgd(3));
    m.inject(Inject::Ifd(1));
    let start = s.now();
    s.run(c.start(&mut m, &s)).unwrap();
    assert_eq!(s.now().since(start), us(400));
    let results: Vec<_> = s
        .records()
        .into_iter()
        .filter_map(|r| match r.record {
            probe::Record::Waited { outcome, .. } => Some(outcome),
            _ => None,
        })
        .collect();
    assert_eq!(results.len(), 2);
    assert!(
        results
            .into_iter()
            .all(|r| matches!(r, hw::event::Outcome::Ready))
    );
}
#[test]
fn no_identity_times_out_or_aliases() {
    for (fault, what) in [(Inject::Pgd(21), Wait::Pgd), (Inject::Ifd(21), Wait::Ifd)] {
        let s = new_world();
        let cfg = config(Variant::Standard);
        let mut c = Controller::new(cfg).unwrap();
        let mut m = model(cfg);
        m.inject(fault);
        let e = s
            .run_within(ms(3), c.start(&mut m, &s))
            .unwrap()
            .unwrap_err();
        assert!(matches!(e,Error::Timeout{waiting_for,..} if waiting_for==what));
        assert_eq!(c.state(), State::Failed);
        assert!(c.binding().is_none());
        s.run(c.stop(&mut m, &s)).unwrap();
        m.inject(Inject::Alias);
        assert_eq!(s.run(c.start(&mut m, &s)), Err(Fault::Duplicate.into()));
    }
}

#[test]
fn register_retry_excludes_timeout_and_clear() {
    let s = new_world();
    let cfg = config(Variant::Standard);
    let mut c = Controller::new(cfg).unwrap();
    let mut m = model(cfg);
    m.bus.inject(Link::Before(2, Kind::Device));
    let start = s.now();
    s.run(c.start(&mut m, &s)).unwrap();
    assert_eq!(s.now().since(start), us(200));
    m.bus.inject(Link::After(0, Kind::Device));
    s.run(c.open(&mut m, &s, FM)).unwrap();
    assert_eq!(s.now().since(start), us(400));
    m.bus.inject(Link::Before(0, Kind::Timeout));
    assert_eq!(
        s.run(c.interrupts(&mut m, &s)),
        Err(Fault::Bus(Kind::Timeout).into())
    );
    let events = Interrupts {
        interface: 2,
        ..Interrupts::default()
    };
    m.raise(events);
    m.bus.inject(Link::After(0, Kind::Device));
    assert_eq!(
        s.run(c.acknowledge(&mut m, &s, events)),
        Err(Fault::Bus(Kind::Device).into())
    );
    assert_eq!(s.run(c.interrupts(&mut m, &s)), Ok(Interrupts::default()));
    assert_eq!(s.now().since(start), us(400));
    s.run(c.stop(&mut m, &s)).unwrap();
}
fn idle(m: &Model) {
    for &port in Variant::Cherokee3.ports(FM.dai) {
        assert!(!m.enabled(port));
        assert!(m.bus.port(pgd(), port as u8).is_none());
    }
    for ch in CHANNELS.for_dai(FM.dai) {
        assert!(m.bus.channel(pgd(), *ch).is_none());
    }
    assert_eq!(m.bus.used(), 0);
}
#[test]
fn lost_request_or_response_at_each_path_operation() {
    for closing in [false, true] {
        for i in 0..if closing { 6 } else { 10 } {
            for fault in [Link::Before(i, Kind::Device), Link::After(i, Kind::Device)] {
                let s = new_world();
                let mut cfg = config(Variant::Cherokee3);
                cfg.retries.register = 0;
                let mut c = Controller::new(cfg).unwrap();
                let mut m = model(cfg);
                s.run(c.start(&mut m, &s)).unwrap();
                if closing {
                    s.run(c.open(&mut m, &s, FM)).unwrap();
                }
                m.bus.inject(fault);
                let result = if closing {
                    s.run(c.close(&mut m, &s, FM.dai))
                } else {
                    s.run(c.open(&mut m, &s, FM))
                };
                assert!(result.is_err(), "{closing} {fault:?}");
                assert_eq!(c.pending(), Some(FM.dai));
                assert_eq!(s.run(c.open(&mut m, &s, RX)), Err(Invalid::Pending.into()));
                assert_eq!(
                    s.run(c.close(&mut m, &s, TX.dai)),
                    Err(Invalid::Pending.into())
                );
                s.run(c.close(&mut m, &s, FM.dai)).unwrap();
                assert_eq!(c.pending(), None);
                idle(&m);
            }
        }
    }
}
#[test]
fn cancellation_during_vendor_enable_is_recoverable() {
    for i in 0..10 {
        let s = new_world();
        let cfg = config(Variant::Cherokee3);
        let mut c = Controller::new(cfg).unwrap();
        let mut mc = ModelConfig::new(cfg, pgd(), ifd());
        mc.link.latency = ms(2);
        let mut m = Model::new(mc);
        s.run(c.start(&mut m, &s)).unwrap();
        assert_eq!(s.run_within(ms(2 * i + 1), c.open(&mut m, &s, FM)), None);
        assert_eq!(c.pending(), Some(FM.dai));
        if i == 2 {
            assert!(m.enabled(Variant::Cherokee3.ports(FM.dai)[0]));
        }
        s.run(c.stop(&mut m, &s)).unwrap();
        idle(&m);
    }
}
#[test]
fn suspend_failure_and_retryable_stop() {
    let (s, mut m, mut c) = up(Variant::Cherokee3);
    s.run(c.open(&mut m, &s, FM)).unwrap();
    s.run(c.open(&mut m, &s, TX)).unwrap();
    m.bus.inject(Link::After(1, Kind::Device));
    assert!(s.run(c.suspend(&mut m, &s)).is_err());
    assert_eq!(c.state(), State::Failed);
    m.bus.inject(Link::After(0, Kind::Device));
    assert!(s.run(c.stop(&mut m, &s)).is_err());
    s.run(c.stop(&mut m, &s)).unwrap();
    assert_eq!(c.state(), State::Stopped);
    idle(&m);
}
#[test]
fn removal_at_every_transaction_and_reset() {
    for i in 0..20 {
        let s = new_world();
        let cfg = config(Variant::Cherokee3);
        let mut c = Controller::new(cfg).unwrap();
        let mut m = model(cfg);
        m.bus.inject(Link::Gone(i));
        let result = s.run(async {
            c.start(&mut m, &s).await?;
            c.open(&mut m, &s, FM).await?;
            c.stop(&mut m, &s).await
        });
        assert_eq!(result, Err(Error::Gone), "removal after {i}");
        let n = m.bus.events.len();
        c.after_reset(&s);
        assert_eq!(c.state(), State::Stopped);
        assert!(c.pending().is_none() && c.path(FM.dai).is_none());
        assert_eq!(m.bus.events.len(), n);
    }
}
