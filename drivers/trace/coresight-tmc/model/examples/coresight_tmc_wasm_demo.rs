//! Two passes through a circular external trace buffer.
use coresight_tmc::{Config, Controller, Storage};
use coresight_tmc_model::{Model, ModelConfig};
use sim::{DMA_BASE, Sim};
fn main() {
    let s = Sim::new(Model::new(ModelConfig::etr600()), DMA_BASE);
    let mut c =
        Controller::external(s.mmio(), Config::CIRCULAR, Storage::Flat(s.alloc(32, 16))).unwrap();
    s.run(c.start(&s)).unwrap();
    let input: Vec<_> = (1..=12).collect();
    s.with_device(|m, cx| assert_eq!(m.offer(cx, &input), 12));
    let snap = s.run(c.freeze(&s)).unwrap();
    assert!(snap.lost);
    let mut data = [0; 32];
    assert_eq!(c.drain(&s, &mut data), Ok(32));
    let words: Vec<_> = data
        .as_chunks::<4>()
        .0
        .iter()
        .copied()
        .map(u32::from_le_bytes)
        .collect();
    assert_eq!(words, &input[4..]);
    s.run(c.stop(&s)).unwrap();
    println!("TMC ETR wrapped with {words:?} in chronological order");
}
