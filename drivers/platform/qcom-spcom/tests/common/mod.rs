//! One open channel.
#![allow(dead_code)]
use hw::{Bound, time::us};
use qcom_spcom::{Channel, Timeouts};
use sim::{DMA_BASE, FlatRegs, Sim};
pub(crate) const FAST: Timeouts = Timeouts {
    send: Bound::new(us(500), us(50)),
    poll: us(10),
};
pub(crate) fn world() -> (Sim<FlatRegs>, Channel) {
    let s = Sim::new(FlatRegs::new(4096), DMA_BASE);
    let mut c = Channel::new(FAST);
    c.open(&s).unwrap();
    (s, c)
}
