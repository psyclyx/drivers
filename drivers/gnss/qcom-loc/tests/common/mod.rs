//! Synthetic service client and independent packet peer.
#![allow(dead_code)]
use hw::{Bound, time::ms};
use qcom_loc::{Controller, Event, Timeouts};
use qcom_loc_model::Model;
use qmi::loc::{self, event, fix};
use sim::{DMA_BASE, FlatRegs, Sim};

pub(crate) const LIMITS: Timeouts = Timeouts {
    exchange: Bound::new(ms(8), ms(1)),
};
pub(crate) type Host = Sim<FlatRegs>;
pub(crate) type Client = Controller<[u8; 3072], [u8; 2500], [u8; 2500]>;
pub(crate) fn pair() -> (Host, Client, Model) {
    (
        Sim::new(FlatRegs::new(0), DMA_BASE),
        Controller::new([0; 3072], [0; 2500], [0; 2500], LIMITS).unwrap(),
        Model::default(),
    )
}
pub(crate) fn ignore(_: Event<'_>) {}
pub(crate) fn subscription() -> loc::Registration<'static> {
    loc::Registration {
        mask: event::POSITION
            | event::SATELLITES
            | event::NMEA
            | event::SESSION
            | event::ENGINE
            | event::ORBITS,
        ..Default::default()
    }
}
pub(crate) fn session() -> fix::Criteria<'static> {
    fix::Criteria {
        session: 19,
        share: Some(false),
        recurrence: Some(loc::PERIODIC),
        ..Default::default()
    }
}
pub(crate) fn ready() -> (Host, Client, Model) {
    let (s, mut c, mut p) = pair();
    s.run(c.execute(&mut p, &s, loc::Register, subscription(), &mut ignore))
        .unwrap();
    (s, c, p)
}
pub(crate) fn active() -> (Host, Client, Model) {
    let (s, mut c, mut p) = ready();
    s.run(c.execute(&mut p, &s, loc::Start, session(), &mut ignore))
        .unwrap();
    (s, c, p)
}
