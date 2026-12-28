//! Handshake, messages, faults and sleep.
use clock::{Demand, Provider};
use hw::{Kind, Window, exec::step, time::s};
use proptest::prelude::*;
use qcom_aoss::{
    Controller, DebugClock, Error, Fault, Invalid, State, Unsupported,
    regs::{DOWN, LOCAL_CHANNEL, LOCAL_LINK, LOCAL_OFFSET, LOCAL_SIZE, MAGIC, VERSION},
};
use qcom_aoss_model::{Injection, Model, ModelConfig, controller};
use rpmh::aoss::{Aoss, LENGTH};
use sim::{DMA_BASE, Sim, SimMmio};
use std::pin::pin;

type Dut = Controller<SimMmio<Model>, Window<SimMmio<Model>>, Sim<Model>>;
fn cold(cfg: ModelConfig) -> (Sim<Model>, Dut) {
    let s = Sim::new(Model::new(cfg), DMA_BASE);
    let c = controller(s.mmio(), &s).unwrap();
    (s, c)
}
fn run<T>(sim: &Sim<Model>, f: impl Future<Output = T>) -> T {
    sim.run_within(s(10), f).expect("stalled")
}
fn world() -> (Sim<Model>, Dut) {
    let (s, mut c) = cold(ModelConfig::default());
    run(&s, c.start(&s)).unwrap();
    (s, c)
}
fn messages(s: &Sim<Model>) -> Vec<String> {
    s.with_device(|d, _| {
        assert_eq!(d.violations, [""; 0]);
        d.messages.clone()
    })
}

#[test]
fn messages_arrive() {
    let (s, mut c) = world();
    assert_eq!(c.state(), State::Open);
    let long = "x".repeat(LENGTH);
    for m in ["a", "{class: ddr, action: freqsync}", &long, "b"] {
        run(&s, c.send(&s, m.as_bytes())).unwrap();
    }
    assert_eq!(
        messages(&s),
        ["a", "{class: ddr, action: freqsync}", &long, "b"],
        "nothing left of the long one"
    );
}
#[test]
fn bad_messages_stay_here() {
    let (s, mut c) = world();
    let long = [b'x'; LENGTH + 1];
    for m in [&b""[..], &long, b"a\0b"] {
        assert_eq!(
            run(&s, c.send(&s, m)),
            Err(Error::Invalid(Invalid::Message))
        );
    }
    assert_eq!(messages(&s), [""; 0]);
    // A smaller area holds shorter messages.
    let (s, mut c) = cold(ModelConfig {
        area: 24,
        ..ModelConfig::default()
    });
    run(&s, c.start(&s)).unwrap();
    assert!(run(&s, c.send(&s, &[b'x'; 20])).is_err());
    run(&s, c.send(&s, &[b'x'; 19])).unwrap();
    assert_eq!(messages(&s), ["x".repeat(19)]);
}
#[test]
fn unknown_firmware() {
    let try_with = |offset: usize, v: u32| {
        let (s, mut c) = cold(ModelConfig::default());
        s.with_device(|d, _| d.poke(offset, v));
        run(&s, c.start(&s))
    };
    let no = |e| Err(Error::Unsupported(e));
    assert_eq!(try_with(MAGIC.offset, 5), no(Unsupported::Magic(5)));
    assert_eq!(try_with(VERSION.offset, 2), no(Unsupported::Version(2)));
    for (offset, v) in [
        (LOCAL_SIZE.offset, 0),
        (LOCAL_SIZE.offset, 0x201),
        (LOCAL_OFFSET.offset, 0x20),
        (LOCAL_OFFSET.offset, 0x202),
    ] {
        assert_eq!(try_with(offset, v), no(Unsupported::Layout));
    }
}
#[test]
fn failed_handshakes_close_again() {
    for f in [Injection::Dead, Injection::NoChannel, Injection::NoAck] {
        let (s, mut c) = cold(ModelConfig::default());
        s.with_device(|d, _| d.inject(Some(f)));
        let r = run(&s, c.start(&s)).map_err(|e| e.kind());
        assert_eq!(r, Err(Kind::Timeout), "{f:?}");
        assert_eq!(c.state(), State::Closed);
        s.with_device(|d, _| {
            assert_eq!(d.register(LOCAL_LINK.offset), DOWN);
            assert_ne!(d.register(LOCAL_CHANNEL.offset), 0xffff);
            d.inject(None);
        });
        assert_eq!(
            run(&s, c.send(&s, b"a")),
            Err(Error::Invalid(Invalid::State))
        );
        run(&s, c.start(&s)).unwrap();
        run(&s, c.send(&s, b"a")).unwrap();
        assert_eq!(messages(&s), ["a"]);
    }
}
#[test]
fn an_ignored_message_is_withdrawn() {
    let (s, mut c) = world();
    s.with_device(|d, _| d.inject(Some(Injection::Deaf)));
    let r = run(&s, c.send(&s, b"a")).map_err(|e| e.kind());
    assert_eq!(r, Err(Kind::Timeout));
    s.with_device(|d, _| d.inject(None));
    run(&s, c.send(&s, b"b")).unwrap();
    assert_eq!(messages(&s), ["b"]);
}
#[test]
fn a_dropped_message_goes_first() {
    let (s, mut c) = world();
    {
        let mut f = pin!(c.send(&s, b"first"));
        assert!(step(f.as_mut()).is_pending());
    }
    run(&s, c.send(&s, b"second")).unwrap();
    assert_eq!(messages(&s), ["first", "second"]);
}
#[test]
fn deep_sleep_and_stop() {
    let (s, mut c) = world();
    c.suspend(&s).unwrap();
    assert!(run(&s, c.send(&s, b"a")).is_err());
    s.with_device(|d, _| d.forget());
    // The doorbell window lost its mode too, which belongs to IPCC.
    run(&s, c.start(&s)).unwrap();
    run(&s, c.send(&s, b"a")).unwrap();
    c.stop(&s).unwrap();
    assert_eq!(c.suspend(&s), Err(Error::Invalid(Invalid::State)));
    assert_eq!(messages(&s), ["a"]);
}
#[test]
fn debug_clock() {
    let (s, mut c) = world();
    let mut k = DebugClock::new();
    let mut ask = |c: &mut Dut, d| run(&s, k.request(c, &s, (), d));
    for d in [Demand::Gate, Demand::Gate, Demand::Off] {
        ask(&mut c, d).unwrap();
    }
    assert_eq!(
        ask(&mut c, Demand::Rate(1)),
        Err(Error::Invalid(Invalid::Rate))
    );
    s.with_device(|d, _| d.inject(Some(Injection::Deaf)));
    assert_eq!(
        ask(&mut c, Demand::Gate),
        Err(Error::Device(Fault::Aoss(Kind::Timeout)))
    );
    s.with_device(|d, _| d.inject(None));
    ask(&mut c, Demand::Off).unwrap();
    let want = [1, 0, 0].map(|v| format!("{{class: clock, res: qdss, val: {v}}}"));
    assert_eq!(messages(&s), want, "the state was unknown after the fault");
}
proptest! {
    #[test]
    fn any_text(texts in prop::collection::vec("[ -~]{1,99}", 1..12)) {
        let (s, mut c) = world();
        for t in &texts {
            run(&s, c.send(&s, t.as_bytes())).unwrap();
        }
        prop_assert_eq!(messages(&s), texts);
    }
}
