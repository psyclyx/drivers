//! A shared aggregator input with a 64-bit CMB monitor.
use coresight::TraceId;
use coresight_tpda::{Combined, Config, Controller, Format};
use coresight_tpda_model::{Dataset, Model};
use sim::{DMA_BASE, Sim};
fn main() {
    let s = Sim::new(Model::default(), DMA_BASE);
    let mut cfg = Config::new(TraceId::new(44).unwrap());
    cfg.connect(
        22,
        Format {
            cmb: Combined::Bits64,
            ..Format::DEFAULT
        },
    )
    .unwrap();
    let mut c = Controller::new(s.mmio(), cfg).unwrap();
    c.start(&s).unwrap();
    c.acquire(&s, 22).unwrap();
    c.acquire(&s, 22).unwrap();
    c.release(&s, 22).unwrap();
    let v = s
        .with_device(|m, _| m.sample(22, Dataset::Cmb, 1 << 58))
        .unwrap();
    assert_eq!((v.id, v.bits, v.value), (44, 64, 1 << 58));
    c.release(&s, 22).unwrap();
    c.stop(&s).unwrap();
    println!("TPDA delivered a 64-bit CMB sample on trace ID {}", v.id);
}
