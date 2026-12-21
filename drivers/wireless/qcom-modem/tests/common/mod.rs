//! Synthetic modem fixtures. No live service, card or network.
#![allow(dead_code)]
use hw::{Bound, time::ms};
use qcom_modem::{Command, Controller, Device, Timeouts, accepted};
use qcom_modem_model::{Engine, Model};
use sim::{DMA_BASE, FlatRegs, Sim};

pub(crate) const LIMITS: Timeouts = Timeouts {
    control: Bound::new(ms(12), ms(1)),
    scan: Bound::new(ms(24), ms(1)),
};
pub(crate) type Host = Sim<FlatRegs>;
pub(crate) type Client<D> = Controller<D, [u8; 512], [u8; 2048]>;
pub(crate) fn host() -> Host {
    Sim::new(FlatRegs::new(0), DMA_BASE)
}
pub(crate) fn client<D: Device>(device: D) -> Client<D> {
    Controller::new(device, [0; 512], [0; 2048], LIMITS).unwrap()
}
pub(crate) fn pair<S: Engine + Default>() -> (Host, Client<S::Client>, Model<S>)
where
    S::Client: Device + Default,
{
    (host(), client(S::Client::default()), Model::default())
}
pub(crate) fn call<'a, S: Engine, D: Device, M: Command<D>>(
    h: &Host,
    p: &mut Model<S>,
    c: &'a mut Client<D>,
    m: M,
    arg: M::Input<'_>,
) -> M::Output<'a> {
    accepted(h.run(c.execute(p, h, m, arg, &mut |_| {})).unwrap()).unwrap()
}
pub(crate) fn step<S: Engine, D: Device>(
    h: &Host,
    p: &mut Model<S>,
    c: &mut Client<D>,
) -> qcom_modem::Step {
    c.step(p, h, &mut |_| {}).unwrap()
}
