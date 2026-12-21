//! Two secure clients share one aliased clock and a delayed path vote.
use interconnect::Bandwidth;
use qcom_ce_power::{Client, Clock, Clocks, Config, Controller, Timeouts};
use qcom_ce_power_model::Model;
use sim::{DMA_BASE, FlatRegs, Sim};
fn main() {
    let h = Sim::new(FlatRegs::new(0), DMA_BASE);
    let mut m = Model::<u16>::default();
    let clocks = Clocks::branches(Clock::rate(9, 100_000_000), 9, 9);
    let mut c = Controller::new(Config::scaled(
        clocks,
        Bandwidth::kbps(100, 400),
        Timeouts::LINUX,
    ))
    .unwrap();
    let first = Client::new(1).unwrap();
    let second = Client::new(2).unwrap();
    for user in [first, second] {
        c.acquire(&h, user).unwrap();
        h.run(m.apply(&h, &mut c)).unwrap();
        assert!(c.ready(user));
    }
    for user in [first, second] {
        c.release(&h, user).unwrap();
    }
    assert!(c.deadline().is_some());
    h.advance(Timeouts::LINUX.idle);
    c.tick(&h).unwrap();
    h.run(m.apply(&h, &mut c)).unwrap();
    assert!(m.idle());
    println!("{} provider operations", m.trace.len());
}
