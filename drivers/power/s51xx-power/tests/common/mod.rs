#![allow(dead_code)]
use s51xx_power::{Boot, Config, Controller, Flags, Operation, Request, Resources, Signal, State};
use s51xx_power_model::{Action, Model, ModelConfig};
use sim::{FlatRegs, Sim};
pub(crate) type Clock = Sim<FlatRegs>;
pub(crate) type Peer = Model<Clock>;
pub(crate) type Host = Controller<Signal>;
pub(crate) type World = (Clock, Host, Peer);
pub(crate) fn world_with(cfg: ModelConfig, settings: &Config<Signal>) -> World {
    let s = Sim::new(FlatRegs::new(0), sim::DMA_BASE);
    let mut m = Model::new(s.clone(), cfg);
    let c = Controller::new(*settings).unwrap();
    c.configure(&mut m).unwrap();
    m.clear();
    (s, c, m)
}
pub(crate) fn world(flags: Flags) -> World {
    let cfg = ModelConfig::default();
    world_with(
        cfg,
        &Config {
            flags,
            ..Config::new(cfg.pins())
        },
    )
}
pub(crate) fn apply(s: &Clock, c: &mut Host, m: &mut Peer, op: Operation) {
    s.run(c.apply(s, m, &mut m.provider(), op)).unwrap();
    assert_eq!(c.operation(), None);
    assert_eq!(m.violations(), 0);
}
pub(crate) fn requests(m: &Peer) -> Vec<Request> {
    m.log()
        .into_iter()
        .filter_map(|e| match e.action {
            Action::Request(v) => Some(v),
            Action::Set(..) => None,
        })
        .collect()
}
pub(crate) fn writes(m: &Peer) -> Vec<(Signal, bool)> {
    m.log()
        .into_iter()
        .filter_map(|e| match e.action {
            Action::Set(p, v) => Some((p, v)),
            Action::Request(_) => None,
        })
        .collect()
}
pub(crate) fn rom(flags: Flags) -> World {
    let (s, mut c, mut m) = world(flags);
    apply(&s, &mut c, &mut m, Operation::Start);
    apply(&s, &mut c, &mut m, Operation::Rom);
    (s, c, m)
}
pub(crate) fn online(flags: Flags) -> World {
    let (s, mut c, mut m) = rom(flags);
    apply(&s, &mut c, &mut m, Operation::Boot(Boot::Normal));
    m.signal(Signal::PeerActive, true);
    c.online(&s, &m).unwrap();
    assert_eq!(c.state(), State::Online);
    (s, c, m)
}
pub(crate) fn idle(s: &Clock, c: &mut Host, m: &mut Peer) {
    m.signal(Signal::PeerWake, false);
    assert_eq!(s.run(c.idle(s, m, &mut m.provider(), || false)), Ok(true));
    assert_eq!(c.state(), State::Asleep);
    assert_eq!(m.violations(), 0);
}
pub(crate) fn shutdown(s: &Clock, c: &mut Host, m: &mut Peer) {
    s.run(c.stop(s, m, &mut m.provider())).unwrap();
    assert_eq!(c.state(), State::Stopped);
    assert_eq!(c.resources(), Resources::default());
    assert_eq!(m.violations(), 0);
    assert!(!m.level(Signal::Power));
    assert!(m.level(Signal::Reset));
    assert!(!m.level(Signal::Active));
}
