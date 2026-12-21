//! Negotiate a fixed contract, run PPS and return to fixed output.
use charger::{
    Mode, Point, Source,
    pd::{Port, Pps},
};
use charger_model::{Model, Partner, config};
use hw::time::s;
use sim::{DMA_BASE, FlatRegs, Sim};
fn main() {
    let h = Sim::new(FlatRegs::new(0), DMA_BASE);
    let mut port = Port::new(config()).unwrap();
    let mut phy = Model::source(Partner::default());
    let mut bus = ();
    let mut worker = port.worker(&mut phy, &mut bus, &h);
    h.run(worker.attach(false, false, false)).unwrap();
    h.run(worker.discover(false)).unwrap();
    let fixed = worker.port().best_fixed(0).unwrap();
    h.run(worker.request(fixed)).unwrap();
    let mut source = Pps::new(&mut port, &mut phy, 3, fixed).unwrap();
    let p = Point {
        uv: 8_640_000,
        ua: 1_750_000,
    };
    assert_eq!(
        h.run(source.set(&mut bus, &h, Mode::Programmable(p))),
        Ok(p)
    );
    h.advance(s(9));
    assert_eq!(h.run(source.check(&mut bus, &h)), Ok(p));
    let safe = h.run(source.set(&mut bus, &h, Mode::Fixed)).unwrap();
    println!("PPS {p:?} refreshed, fixed output restored at {safe:?}");
}
