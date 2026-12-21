//! Synthetic client and service peer.
#![allow(dead_code)]
use hw::{Bound, time::ms};
use qcom_wds::{Binding, Config, Controller, Data, Event, Family, Map, Timeouts};
use qcom_wds_model::{Modem, Peer};
use qmi::{data::Endpoint, wds};
use sim::{DMA_BASE, FlatRegs, Sim};

pub(crate) const MAP: Map = Map {
    endpoint: Endpoint {
        kind: Endpoint::EMBEDDED,
        interface: 5,
    },
    mux: 8,
};
pub(crate) const TIMEOUTS: Timeouts = Timeouts {
    control: Bound::new(ms(10), ms(1)),
    activate: Bound::new(ms(25), ms(1)),
    deactivate: Bound::new(ms(15), ms(1)),
};
pub(crate) const CFG: Config = Config {
    binding: Binding::Mux(MAP, None),
    family: Family::V4,
    subscription: Some(2),
};
pub(crate) type DataClient = Controller<Data, [u8; 256], [u8; 1024]>;
pub(crate) type Port = Peer<Modem>;
pub(crate) fn world() -> Sim<FlatRegs> {
    Sim::new(FlatRegs::new(4), DMA_BASE)
}
pub(crate) fn ignore(_: Event<'_>) {}
pub(crate) fn client(cfg: Config) -> DataClient {
    Controller::new(Data::new(cfg).unwrap(), [0; 256], [0; 1024], TIMEOUTS).unwrap()
}
pub(crate) fn pair() -> (DataClient, Port) {
    (client(CFG), Peer::new(Modem::default(), 1024))
}
pub(crate) fn ready(s: &Sim<FlatRegs>) -> (DataClient, Port) {
    let (mut c, mut p) = pair();
    s.run(c.configure(&mut p, s, &mut ignore)).unwrap();
    (c, p)
}
pub(crate) fn online(s: &Sim<FlatRegs>) -> (DataClient, Port) {
    let (mut c, mut p) = ready(s);
    s.run(c.activate(&mut p, s, wds::StartSettings::default(), &mut ignore))
        .unwrap();
    s.run(c.refresh(&mut p, s, &mut ignore)).unwrap();
    (c, p)
}
