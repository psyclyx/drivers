//! Session fixtures.
#![allow(dead_code, unreachable_pub)]
use core::time::Duration;
use dp_aux_model::{Model as Adapter, ModelConfig as Timing};
use exynos_hdcp::{Config, Controller, Scratch, Session, State, Timeouts};
use exynos_hdcp_model::{Model, Sink};
use hw::{Bound, time::us};
use sim::{DMA_BASE, FlatRegs, Sim};
pub type S = Sim<FlatRegs>;
pub type A = Adapter<Sink>;
pub type C<'a> = Controller<'a, Model>;
pub fn world() -> S {
    Sim::new(FlatRegs::new(0), DMA_BASE)
}
pub fn aux(sink: Sink) -> A {
    Adapter::new(sink, Timing::default())
}
pub fn fast() -> Config {
    let poll = Bound::new(us(25), us(5));
    let z = Duration::ZERO;
    Config {
        timeouts: Timeouts {
            packet: poll,
            settle: z,
            certificate: z,
            hash: poll,
            pairing: poll,
            locality: z,
            receivers: poll,
            stream: z,
            encryption: z,
            response: z,
            selectors: poll,
        },
        ..Config::LINUX
    }
}
pub fn owner(scratch: &mut Scratch) -> C<'_> {
    Controller::new(Model::default(), scratch, fast()).unwrap()
}
pub fn authenticate(s: &S, c: &mut C<'_>, a: &mut A) -> Session {
    s.run(c.connect(s)).unwrap();
    let session = s.run(c.authenticate(s, a, true)).unwrap().unwrap();
    assert_eq!(c.session(), Some(session));
    assert_eq!(c.state(), State::Protected);
    session
}
pub fn finish(s: &S, mut c: C<'_>) -> Model {
    s.run(c.disconnect(s)).unwrap();
    assert_eq!(c.session(), None);
    assert_eq!(c.state(), State::Detached);
    let p = c.into_port();
    assert_eq!(p.encryption(), None);
    assert!(!p.connected());
    assert_eq!(p.violations, 0);
    p
}
