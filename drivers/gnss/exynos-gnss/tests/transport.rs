//! Kepler GPIO and SPI handshake.
mod common;
use common::*;
use exynos_gnss::{
    BLOCK, BURST, Controller, Error, Fault, Invalid, MAX_TX, State, Tx, Wait, padded,
};
use exynos_gnss_model::{Fault as Inject, Model, ModelConfig};
use hw::{
    Instant, Kind,
    time::{ms, us},
};
use proptest::prelude::*;
use spi::Word;

#[test]
fn one_message_rounded_both_layouts() {
    for (word, wire, reply) in [
        (
            Word::Be32,
            [1, 2, 3, 4, 5, 0, 0, 0],
            [8, 7, 6, 5, 4, 3, 2, 1],
        ),
        (
            Word::Le32,
            [4, 3, 2, 1, 0, 0, 0, 5],
            [5, 6, 7, 8, 1, 2, 3, 4],
        ),
    ] {
        let h = world();
        let mut g = Model::new(ModelConfig {
            host_low: true,
            ready_low: true,
        });
        let mut s = g.spi(SPI.cs);
        let mut cfg = fast(&g);
        cfg.word = word;
        let mut c = Controller::new(cfg).unwrap();
        assert!(!c.start(&mut g, &h).unwrap());
        g.inject(Inject::Delay(3));
        g.reply(&[8, 7, 6, 5, 4, 3, 2, 1]);
        let mut rx = [9; 10];
        let got = h
            .run(c.exchange(&mut s, &mut g, &h, &[1, 2, 3, 4, 5], &mut rx))
            .unwrap();
        assert_eq!(got, 8);
        assert_eq!(s.bus.messages, [(SPI.cs, wire.to_vec())]);
        assert_eq!(rx[..8], reply);
        assert_eq!(rx[8..], [9, 9]);
        assert_eq!(h.now().since(Instant::ZERO), us(150));
        assert_eq!(c.wake_until(), h.now().saturating_add(ms(500)));
        assert_eq!(c.progress().tx, Tx::Complete);
        assert_eq!(c.progress().bytes, 8);
        assert!(!g.host());
        assert_eq!(g.errors(), 0);
        c.stop(&mut g, &h).unwrap();
        assert_eq!(c.wake_until(), Instant::ZERO);
    }
}
#[test]
fn timeout_budget_starts_at_request() {
    let (h, mut s, mut g, mut c) = up();
    g.inject(Inject::Ready(Some(false)));
    c.request(&mut g, &h).unwrap();
    assert!(g.host());
    assert_eq!(c.state(), State::Requesting);
    assert_eq!(c.request_deadline(), Some(h.now().saturating_add(ms(2))));
    h.advance(us(1540));
    let result = h
        .run_within(ms(1), c.finish(&mut s, &mut g, &h, &[1], &mut [0; 4]))
        .unwrap();
    assert!(matches!(
        result,
        Err(Error::Timeout {
            waiting_for: Wait::Ready,
            ..
        })
    ));
    assert!((ms(2)..us(2050)).contains(&h.now().since(Instant::ZERO)));
    assert_eq!(s.bus.messages.len(), 0);
    assert!(!g.host());
    assert_eq!(c.state(), State::Running);
    assert_eq!(c.progress().tx, Tx::Requested);
    g.inject(Inject::Ready(None));
    assert_eq!(
        h.run(c.exchange(&mut s, &mut g, &h, &[1], &mut [0; 4])),
        Ok(4)
    );
}
#[test]
fn interrupts_and_short_buffers() {
    let (h, mut s, mut g, mut c) = up();
    let irq = c.irq_handle();
    assert_eq!(irq.take_irq(&g), Ok(None));
    c.request(&mut g, &h).unwrap();
    let event = irq.take_irq(&g).unwrap().unwrap();
    g.inject(Inject::Ready(Some(false)));
    c.on_irq(event);
    assert_eq!(
        h.run(c.finish(&mut s, &mut g, &h, &[1], &mut [0; 3])),
        Err(Invalid::Buffer(4).into())
    );
    assert_eq!(c.state(), State::Requesting);
    assert_eq!(s.bus.messages.len(), 0);
    assert_eq!(
        h.run(c.finish(&mut s, &mut g, &h, &[1], &mut [0; 4])),
        Ok(4)
    );
    assert_eq!(h.now(), Instant::ZERO);
    g.inject(Inject::Ready(None));
    c.suspend(&g, &h).unwrap();
    assert!(matches!(
        h.run(c.receive(&mut s, &mut g, &h, &mut [0; BLOCK])),
        Err(Error::Invalid(Invalid::State))
    ));
    g.deliver(&[0xab; BLOCK]);
    c.on_irq(irq.take_irq(&g).unwrap().unwrap());
    assert!(c.resume(&g, &h).unwrap());
    assert_eq!(c.suspend(&g, &h), Err(Invalid::Pending.into()));
    assert_eq!(
        h.run(c.receive(&mut s, &mut g, &h, &mut [0; 3])),
        Err(Invalid::Buffer(BLOCK).into())
    );
    assert_eq!(g.pulses(), 0);
    let mut rx = [0; BLOCK];
    assert_eq!(h.run(c.receive(&mut s, &mut g, &h, &mut rx)), Ok(BLOCK));
    assert_eq!(rx, [0xab; BLOCK]);
    assert_eq!(g.pulses(), 1);
    assert!(!c.available(&g).unwrap());
    c.suspend(&g, &h).unwrap();
    assert!(!c.resume(&g, &h).unwrap());
}
#[test]
fn size_checks_precede_io() {
    let (h, mut s, mut g, mut c) = up();
    for n in [0, MAX_TX + 1] {
        assert_eq!(
            h.run(c.exchange(&mut s, &mut g, &h, &vec![0; n], &mut [0; MAX_TX])),
            Err(Invalid::Length(n).into())
        );
    }
    assert_eq!(
        h.run(c.exchange(&mut s, &mut g, &h, &[1; 5], &mut [0; 7])),
        Err(Invalid::Buffer(8).into())
    );
    assert_eq!(s.bus.messages.len(), 0);
    let mut rx = [0; MAX_TX];
    g.reply(&[255; MAX_TX]);
    assert_eq!(
        h.run(c.exchange(&mut s, &mut g, &h, &[0xff; MAX_TX], &mut rx)),
        Ok(MAX_TX)
    );
    assert_eq!(rx, [255; MAX_TX]);
    assert!(!g.host());
    assert_eq!(g.errors(), 0);
    let mut cfg = c.config();
    cfg.word = Word::Be16;
    assert_eq!(cfg.validate(), Err(Invalid::Timing.into()));
    cfg = c.config();
    cfg.pins.host.pin = cfg.pins.ready.pin;
    assert_eq!(cfg.validate(), Err(Invalid::Pins.into()));
}
#[test]
fn bursts_are_pulsed_and_bounded() {
    let (h, mut s, mut g, mut c) = up();
    let mut rx = [0; BURST + BLOCK];
    assert_eq!(h.run(c.receive(&mut s, &mut g, &h, &mut rx)), Ok(0));
    assert_eq!(s.bus.messages.len(), 0);
    g.deliver(&[0x31; BURST]);
    g.deliver(&[0x61; BLOCK]);
    assert_eq!(h.run(c.receive(&mut s, &mut g, &h, &mut rx)), Ok(BURST));
    assert_eq!(rx[..BURST], [0x31; BURST]);
    assert_eq!(rx[BURST..], [0; BLOCK]);
    assert_eq!(g.pulses(), 1);
    assert!(c.available(&g).unwrap());
    assert_eq!(h.run(c.receive(&mut s, &mut g, &h, &mut rx)), Ok(BLOCK));
    assert_eq!(rx[..BLOCK], [0x61; BLOCK]);
    assert_eq!(g.pulses(), 2);
    assert_eq!(h.now().since(Instant::ZERO), us(200));
    assert_eq!(
        s.bus.messages,
        vec![(SPI.cs, vec![0; BLOCK]); BURST / BLOCK + 1]
    );
    g.inject(Inject::Ready(Some(true)));
    assert_eq!(
        h.run_within(ms(1), c.receive(&mut s, &mut g, &h, &mut rx)),
        Some(Ok(BURST))
    );
    assert_eq!(g.pulses(), 3);
    assert_eq!(g.errors(), 0);
}
#[test]
fn transmit_can_preempt_between_blocks() {
    let (h, mut s, mut g, mut c) = up();
    g.deliver(&[7; 2 * BLOCK]);
    g.reply(&[9; 4]);
    let mut rx = [0; BLOCK + 1];
    assert_eq!(h.run(c.receive(&mut s, &mut g, &h, &mut rx)), Ok(BLOCK));
    assert_eq!(h.run(c.exchange(&mut s, &mut g, &h, &[3], &mut rx)), Ok(4));
    assert_eq!(rx[..4], [9; 4]);
    assert_eq!(h.run(c.receive(&mut s, &mut g, &h, &mut rx)), Ok(BLOCK));
    assert_eq!(rx[..BLOCK], [7; BLOCK]);
    assert_eq!(g.pulses(), 2);
    assert_eq!(g.errors(), 0);
}
#[test]
fn cancelled_handshakes_release_on_recovery() {
    let (h, mut s, mut g, mut c) = up();
    g.inject(Inject::Ready(Some(false)));
    assert_eq!(
        h.run_within(ms(1), c.exchange(&mut s, &mut g, &h, &[1], &mut [0; 4])),
        None
    );
    assert!(g.host());
    assert_eq!(c.state(), State::Requesting);
    assert!(!c.recover(&mut g, &h).unwrap());
    assert!(!g.host());
    g.inject(Inject::Ready(None));
    g.deliver(&[4; BLOCK]);
    assert_eq!(
        h.run_within(us(50), c.receive(&mut s, &mut g, &h, &mut [0; BLOCK])),
        None
    );
    assert_eq!(c.state(), State::Receiving);
    assert!(g.host());
    assert!(c.recover(&mut g, &h).unwrap());
    assert!(!g.host());
    assert_eq!(s.bus.messages.len(), 0);
    assert_eq!(
        h.run(c.receive(&mut s, &mut g, &h, &mut [0; BLOCK])),
        Ok(BLOCK)
    );
}
#[test]
fn partial_receive_and_removal() {
    let (h, mut s, mut g, mut c) = up();
    g.deliver(&[0xad; BLOCK * 2]);
    s.inject(spi_model::Fault::FailAfter(BLOCK + 2));
    let mut rx = [0; 2 * BLOCK];
    assert_eq!(
        h.run(c.receive(&mut s, &mut g, &h, &mut rx)),
        Err(Fault::Spi(Kind::Device).into())
    );
    assert_eq!(c.progress().bytes, BLOCK);
    assert_eq!(rx[..BLOCK], [0xad; BLOCK]);
    assert_eq!(c.state(), State::Failed);
    assert!(!g.host());
    assert!(c.recover(&mut g, &h).unwrap());
    g.vanish();
    assert_eq!(c.request(&mut g, &h), Err(Error::Gone));
    assert_eq!(c.stop(&mut g, &h), Err(Error::Gone));
    let (h, mut s, mut g, mut c) = up();
    s.vanish();
    assert_eq!(
        h.run(c.exchange(&mut s, &mut g, &h, &[1], &mut [0; 4])),
        Err(Error::Gone)
    );
    assert!(!g.host());
    assert_eq!(c.progress().tx, Tx::InFlight);
}
proptest! {
    #[test]
    fn every_tx_has_a_zero_tail(body in proptest::collection::vec(any::<u8>(),1..=257)){
        let(h,mut s,mut g,mut c)=up();
        let n=padded(body.len()).unwrap();
        let mut dst=vec![0;n];
        let mut wire=body.clone();
        wire.resize(n,0);
        g.reply(&wire);
        prop_assert_eq!(h.run(c.exchange(&mut s,&mut g,&h,&body,&mut dst)),Ok(n));
        prop_assert_eq!(s.bus.messages,vec![(SPI.cs,wire.clone())]);
        prop_assert_eq!(dst,wire);
        prop_assert_eq!(g.errors(),0);
    }
}

#[test]
fn queued_acknowledgement_cannot_trigger_a_second_receive() {
    let (h, mut s, mut g, mut c) = up();
    let irq = c.irq_handle();
    c.request(&mut g, &h).unwrap();
    let sampled = irq.take_irq(&g).unwrap().unwrap();
    let at = sampled.at(h.now());
    c.on_irq(at);
    h.run(c.finish(&mut s, &mut g, &h, &[1], &mut [0; 4]))
        .unwrap();
    c.on_irq(at);
    assert!(!c.available(&g).unwrap());
    assert_eq!(h.run(c.receive(&mut s, &mut g, &h, &mut [0; BLOCK])), Ok(0));
    c.stop(&mut g, &h).unwrap();
    c.start(&mut g, &h).unwrap();
    c.on_irq(sampled);
    assert!(!c.available(&g).unwrap());
    assert_eq!(g.pulses(), 0);
    assert_eq!(s.bus.messages.len(), 1);
}

#[test]
fn irq_handle_uses_physical_level_and_polarity() {
    for ready_low in [false, true] {
        let radio = Model::new(ModelConfig {
            ready_low,
            ..ModelConfig::default()
        });
        let c = Controller::new(fast(&radio)).unwrap();
        let handle = c.irq_handle();
        assert_eq!(handle.sample(|_| Err(Kind::Gone)), Err(Error::Gone));
        assert_eq!(handle.sample(|_| Ok::<_, Kind>(ready_low)), Ok(None));
        let active = handle.sample(|_| Ok::<_, Kind>(!ready_low)).unwrap();
        assert!(active.is_some());
        radio.deliver(&[8; BLOCK]);
        assert_eq!(handle.take_irq(&radio), Ok(active));
    }
}
