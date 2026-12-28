//! Attach a charger and read its contract and offers.
use sim::{DMA_BASE, FlatRegs, Sim};
use ucsi::{Opm, PowerRole, Timeouts};
use ucsi_model::{Model, attached};
fn main() {
    let h = Sim::new(FlatRegs::new(0), DMA_BASE);
    let mut m = Model::default();
    let mut opm = Opm::new(Timeouts::LINUX);
    let cap = h.run(opm.start(&mut m, &h)).unwrap();
    let mut cfg = m.config().connectors[0].clone();
    cfg.pdos = vec![0x0801_912c, 0x0002_d12c];
    let mut m = Model::new(ucsi_model::ModelConfig {
        connectors: vec![cfg],
        ..m.config().clone()
    });
    opm.lost(&h);
    h.run(opm.start(&mut m, &h)).unwrap();
    m.event(1, attached(0x2004_b12c));
    let n = h.run(opm.poll(&mut m, &h)).unwrap().unwrap();
    let s = h.run(opm.change(&mut m, &h, n)).unwrap();
    let mut pdos = [0; 7];
    let count = h
        .run(opm.pdos(&mut m, &h, n, true, PowerRole::Source, &mut pdos))
        .unwrap();
    println!(
        "{} connector, {:?} contract {:#x}, {count} offers",
        cap.connectors,
        s.power(),
        s.request()
    );
}
